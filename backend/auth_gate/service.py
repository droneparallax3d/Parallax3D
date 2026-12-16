# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D login: sign-in, account status, offline grace, and the "may this PC run?" gate.

Plain-words flow
  1. User signs in (browser OAuth or email + password).
  2. The app calls the database function p3_check_in. The server answers with the
     user's status (pending / approved / revoked), role, and PC / login limits.
  3. The last answer is saved. If the internet is down, an "approved" answer keeps
     working for OFFLINE_GRACE_DAYS. Pending / revoked answers never unlock offline.
"""

from __future__ import annotations

import math
import threading
import time
import webbrowser
from datetime import datetime, timezone
from typing import Any, Dict, Optional, Tuple

from auth_gate import client, config, loopback, machine, store

NetworkError = client.NetworkError
AuthHTTPError = client.AuthHTTPError


class AuthFlowError(Exception):
    """A problem with a message that is safe to show to the user."""

    def __init__(self, message: str):
        super().__init__(message)
        self.message = message


class _Offline(Exception):
    pass


class _SessionInvalid(Exception):
    pass


_lock = threading.RLock()
_next_online_attempt = 0.0       # do not hammer the server while offline
_offline = False                 # did the most recent online attempt fail?
_login: Dict[str, Any] = {"in_progress": False, "provider": None, "error": None, "token": 0, "server": None}
_settings_cache: Dict[str, Any] = {"at": 0.0, "ttl": 0.0, "data": None}

STATE_MESSAGES = {
    "approved": "Signed in.",
    "pending": "Your account is waiting for approval. Parallax3D will unlock as soon as it is approved. "
               "Approval usually takes up to 24 hours. You can close this window and come back later.",
    "needs_purpose": "One last step: tell us what you will use Parallax3D for.",
    "setup": "Your email is confirmed. Create a password and tell us about yourself to finish.",
    "revoked": "Your access has been removed. Please contact support.",
    "device_limit": "This account is already used on the maximum of 2 PCs. "
                    "Please contact support to add this PC.",
    "offline_expired": "Parallax3D needs to check your account online. "
                       "Please connect to the internet and try again.",
    "signed_out": "Sign in to use Parallax3D.",
    "update_required": "Your account is approved. Before you can use it, please install the latest "
                       "version of Parallax3D. Download it, run the installer, then open Parallax3D again.",
    "terms_required": "Our Terms and Conditions have changed. Please read and accept them to continue.",
}


def _app_version() -> str:
    """Version of this installed app (the VERSION file in the app folder)."""
    try:
        from pathlib import Path
        return (Path(__file__).resolve().parents[2] / "VERSION").read_text(encoding="utf-8").strip()[:20]
    except OSError:
        return "0.0.0"


def _open_browser(url: str) -> bool:
    try:
        return bool(webbrowser.open(url))
    except Exception:
        return False


# ----------------------------------------------------------------- settings / providers
def _enabled_providers() -> tuple:
    """Provider buttons to offer: known to Supabase AND switched on in config."""
    return tuple(p for p in config.KNOWN_PROVIDERS if p in config.ENABLED_PROVIDERS)


def _public_settings() -> Dict[str, Any]:
    now = time.time()
    if _settings_cache["data"] is not None and now - _settings_cache["at"] < _settings_cache["ttl"]:
        return _settings_cache["data"]
    try:
        raw = client.get_settings()
        external = raw.get("external") or {}
        data = {
            "providers": [p for p in _enabled_providers() if external.get(p)],
            "email_login": bool(external.get("email", True)),
        }
        ttl = 300.0
    except (NetworkError, AuthHTTPError):
        data = {
            "providers": [p for p in config.FALLBACK_PROVIDERS if p in _enabled_providers()],
            "email_login": True,
        }
        ttl = 30.0
    _settings_cache.update(at=now, ttl=ttl, data=data)
    return data


# ----------------------------------------------------------------- session helpers
def _iso(ts: Optional[float]) -> Optional[str]:
    if not ts:
        return None
    return datetime.fromtimestamp(ts, tz=timezone.utc).isoformat(timespec="seconds")


def _store_new_session(tokens: Dict[str, Any]) -> None:
    """A fresh sign-in always starts clean (old cached answer is dropped)."""
    global _counted_this_run
    user = tokens.get("user") or {}
    expires_at = tokens.get("expires_at") or (time.time() + float(tokens.get("expires_in") or 3600))
    store.save({
        "access_token": tokens.get("access_token", ""),
        "refresh_token": tokens.get("refresh_token", ""),
        "expires_at": float(expires_at),
        "user_id": user.get("id", ""),
        "email": user.get("email", ""),
    })
    _counted_this_run = False


def _update_tokens(tokens: Dict[str, Any]) -> Dict[str, Any]:
    """Save refreshed tokens (refresh tokens rotate) and keep the cached check."""
    sess = store.load()
    sess["access_token"] = tokens.get("access_token", sess.get("access_token", ""))
    sess["refresh_token"] = tokens.get("refresh_token", sess.get("refresh_token", ""))
    sess["expires_at"] = float(tokens.get("expires_at") or (time.time() + float(tokens.get("expires_in") or 3600)))
    store.save(sess)
    return sess


def _ensure_token(sess: Dict[str, Any], *, force_refresh: bool = False) -> str:
    if (not force_refresh) and sess.get("access_token") and float(sess.get("expires_at") or 0) - time.time() > 60:
        return sess["access_token"]
    try:
        tokens = client.refresh(sess.get("refresh_token", ""))
    except AuthHTTPError:
        store.clear()
        raise _SessionInvalid()
    except NetworkError:
        _mark_offline()
        raise _Offline()
    return _update_tokens(tokens)["access_token"]


def _mark_offline() -> None:
    global _offline, _next_online_attempt
    _offline = True
    _next_online_attempt = time.time() + config.OFFLINE_RETRY_SECONDS


def _mark_online() -> None:
    global _offline, _next_online_attempt
    _offline = False
    _next_online_attempt = 0.0


def _short_reason(exc: Exception) -> str:
    """A short technical reason, shown in brackets so the problem can be found quickly."""
    return " ".join(str(exc).split())[:160] or "unknown"


def _friendly_server_error(exc: AuthHTTPError) -> str:
    if exc.status == 404:
        return "The account server is not fully set up yet. Please tell the Parallax3D owner."
    return exc.message or "The account server refused the request."


# ----------------------------------------------------------------- the online check
def _online_check(*, purpose: Optional[str] = None, country: Optional[str] = None,
                  full_name: Optional[str] = None, organization: Optional[str] = None,
                  phone: Optional[str] = None) -> Dict[str, Any]:
    """Ask the server about this user. Saves and returns the answer."""
    with _lock:
        sess = store.load()
        if not sess.get("refresh_token"):
            raise _SessionInvalid()
        token = _ensure_token(sess)
        mid, dname = machine.get_machine_id(), machine.get_device_name()
        result: Optional[Dict[str, Any]] = None
        for attempt in (1, 2):
            try:
                try:  # tell the server our version first; an older server without this function is fine
                    client.report_client(token, _app_version())
                except AuthHTTPError as exc:
                    if exc.status in (401, 403):
                        raise
                result = client.check_in(token, purpose, country, mid, dname, full_name, organization, phone)
                break
            except NetworkError:
                _mark_offline()
                raise _Offline()
            except AuthHTTPError as exc:
                if exc.status in (401, 403):
                    if attempt == 1:
                        token = _ensure_token(store.load(), force_refresh=True)
                        continue
                    store.clear()
                    raise _SessionInvalid()
                raise AuthFlowError(_friendly_server_error(exc))
        if not isinstance(result, dict) or "allowed" not in result:
            raise AuthFlowError("The account server gave an answer the app does not understand.")
        _mark_online()
        sess = store.load()
        sess["last_check"] = {"checked_at": time.time(), "result": result, "machine_id": mid}
        sess["email"] = result.get("email") or sess.get("email", "")
        store.save(sess)
        return result


# ----------------------------------------------------------------- building the status answer
def _state_from(result: Dict[str, Any], *, expired: bool) -> str:
    if result.get("allowed"):
        return "offline_expired" if expired else "approved"
    reason = result.get("reason")
    if reason in ("update_required", "terms_required"):
        return str(reason)
    if reason == "pending":
        return "pending" if (result.get("purpose") or "").strip() else "needs_purpose"
    if reason in ("revoked", "device_limit"):
        return str(reason)
    return "offline_expired" if expired else "pending"


def compose_purpose(use: Optional[str], note: Optional[str] = None) -> str:
    """Turn the user's choice (+ optional note) into the text the admin sees as 'purpose'."""
    key = (use or "").strip().lower()
    if key not in config.USE_LABELS:
        raise AuthFlowError("Please choose Individual use or Organisation use.")
    text = config.USE_LABELS[key]
    note = " ".join((note or "").split())
    if note:
        text += ": " + note
    return text[: config.MAX_PURPOSE_LENGTH]


def clean_country(country: Optional[str]) -> str:
    text = " ".join((country or "").split())
    if not text:
        raise AuthFlowError("Please choose your country.")
    return text[:80]


def requested_use_from(purpose: Optional[str]) -> Optional[str]:
    """Read the choice back from the saved purpose text ('Commercial use: ...')."""
    p = (purpose or "").strip().lower()
    labels = list(config.USE_LABELS.items()) + list(config.OLD_USE_LABELS.items())
    for key, label in labels:
        if p == label.lower() or p.startswith(label.lower() + ":"):
            return key
    return None


def _base_status(state: str) -> Dict[str, Any]:
    mid = machine.get_machine_id()
    pubs = _public_settings()
    return {
        "ok": True,
        "signed_in": state != "signed_out",
        "state": state,
        "allowed": state == "approved",
        "message": STATE_MESSAGES.get(state, ""),
        "email": None,
        "role": None,
        "purpose": None,
        "country": None,
        "device_count": None,
        "max_devices": None,
        "image_limit": None,
        "requested_use": None,
        "offline": False,
        "grace_days_left": None,
        "checked_at": None,
        "machine_id": mid[:12],
        "device_name": machine.get_device_name(),
        "providers": pubs["providers"],
        "email_login": pubs["email_login"],
        "login": {"in_progress": bool(_login["in_progress"]), "provider": _login["provider"], "error": _login["error"]},
    }


def _signed_out_status(note: Optional[str] = None) -> Dict[str, Any]:
    st = _base_status("signed_out")
    if note:
        st["message"] = note
    return st


def _compose(sess: Dict[str, Any]) -> Dict[str, Any]:
    last = sess.get("last_check") or {}
    result = last.get("result")
    if not result:
        st = _base_status("offline_expired")
        st["email"] = sess.get("email")
        st["offline"] = True
        return st
    checked_at = float(last.get("checked_at") or 0)
    now = time.time()
    age = now - checked_at
    grace = config.OFFLINE_GRACE_DAYS * 86400.0
    # An answer from the "future" means the clock was set back: do not trust it.
    expired = bool(result.get("allowed")) and (age < -300 or age > grace)
    state = _state_from(result, expired=expired)
    st = _base_status(state)
    st.update(
        email=result.get("email") or sess.get("email"),
        role=result.get("role"),
        purpose=result.get("purpose"),
        country=result.get("country"),
        device_count=result.get("device_count"),
        max_devices=result.get("max_devices"),
        image_limit=result.get("images"),
        requested_use=requested_use_from(result.get("purpose")),
        checked_at=_iso(checked_at),
        offline=bool(_offline),
    )
    if state == "approved" and _offline:
        st["grace_days_left"] = max(0, int(math.ceil((grace - age) / 86400.0)))
        st["message"] = "Offline mode: Parallax3D will ask the server again when the internet is back."
    return st


# ----------------------------------------------------------------- public API
def get_status(force: bool = False) -> Dict[str, Any]:
    """Current account state. Cheap most of the time; asks the server when stale."""
    with _lock:
        sess = store.load()
        if not sess.get("refresh_token"):
            return _signed_out_status()
        if sess.get("setup"):   # email confirmed by code, account details still to fill in
            st = _base_status("setup")
            st["email"] = sess.get("email")
            return st
        last = sess.get("last_check") or {}
        now = time.time()
        checked_at = float(last.get("checked_at") or 0)
        stale = (not last) or (now - checked_at > config.STATUS_REFRESH_SECONDS) or checked_at > now + 300
        if force or (stale and now >= _next_online_attempt):
            try:
                _online_check()
            except _SessionInvalid:
                return _signed_out_status("Your session ended. Please sign in again.")
            except _Offline:
                pass
            except AuthFlowError as exc:
                st = _compose(store.load())
                st.update(state="error", allowed=False, message=exc.message)
                return st
        return _compose(store.load())


def _friendly_sign_in_error(exc: AuthHTTPError, creating: bool) -> str:
    text = (exc.message or "").lower()
    code = (exc.code or "").lower()
    if "invalid login" in text or code == "invalid_credentials":
        return "Wrong email or password."
    if "already registered" in text or code in ("user_already_exists", "email_exists"):
        return "This email already has an account. Choose Sign in instead."
    if "not confirmed" in text or code == "email_not_confirmed":
        return "This email is not confirmed yet. Please contact support."
    if "password" in text and creating:
        return exc.message
    if exc.status == 429 or "rate limit" in text:
        return "Too many tries. Please wait a few minutes and try again."
    return exc.message or "Sign-in failed."


def sign_in_password(
    email: str,
    password: str,
    create: bool = False,
    use: Optional[str] = None,
    note: Optional[str] = None,
    country: Optional[str] = None,
) -> Dict[str, Any]:
    email = (email or "").strip().lower()
    if "@" not in email or "." not in email.split("@")[-1]:
        raise AuthFlowError("Please type a valid email address.")
    if len(password or "") < 6:
        raise AuthFlowError("The password must be at least 6 characters.")
    # A new account sends its Individual / Commercial choice together with the sign-up.
    purpose = compose_purpose(use, note) if (create and use is not None) else None
    country_text = clean_country(country) if (create and use is not None) else None
    try:
        if create:
            tokens = client.sign_up_password(email, password)
            if not tokens.get("access_token"):
                raise AuthFlowError("Account created, but it needs email confirmation first. Please contact support.")
        else:
            tokens = client.sign_in_password(email, password)
    except AuthHTTPError as exc:
        raise AuthFlowError(_friendly_sign_in_error(exc, create))
    except NetworkError as exc:
        raise AuthFlowError("Cannot reach the sign-in server. Please check your internet connection. (%s)" % _short_reason(exc))
    with _lock:
        _store_new_session(tokens)
        try:
            _online_check(purpose=purpose, country=country_text)
        except _Offline:
            raise AuthFlowError("Signed in, but the account check could not finish. Please try again.")
        except _SessionInvalid:
            raise AuthFlowError("Sign-in did not finish. Please try again.")
    return get_status()


# ----------------------------------------------------------------- new account: code sent by email
def _check_email(email: Optional[str]) -> str:
    email = (email or "").strip().lower()
    if "@" not in email or "." not in email.split("@")[-1] or " " in email:
        raise AuthFlowError("Please type a valid email address.")
    return email


def _friendly_code_error(exc: AuthHTTPError, sending: bool) -> str:
    text = (exc.message or "").lower()
    code = (exc.code or "").lower()
    if exc.status == 429 or "rate limit" in text or code in ("over_email_send_rate_limit", "over_request_rate_limit") \
            or "only request this after" in text:
        if sending:
            return "A code was sent a moment ago. Please wait a minute before asking for a new one."
        return "Too many tries. Please wait a few minutes and try again."
    if code == "email_address_invalid" or "email address" in text and "invalid" in text:
        return "That email address is not accepted. Please check it."
    if code in ("otp_expired", "otp_disabled") or "expired or is invalid" in text or "invalid" in text:
        return "That code is wrong or has expired. Check the newest email, or ask for a new code."
    if "signups not allowed" in text or code == "signup_disabled":
        return "New accounts are switched off right now. Please contact support."
    if "error sending" in text or "smtp" in text or code == "unexpected_failure":
        return "The email could not be sent right now. Please try again in a few minutes."
    return exc.message or "Could not finish this step."


def signup_send_code(email: str) -> Dict[str, Any]:
    """Step 1 of a new account: Supabase emails a code to this address."""
    email = _check_email(email)
    try:
        client.send_otp(email)
    except AuthHTTPError as exc:
        raise AuthFlowError(_friendly_code_error(exc, True))
    except NetworkError as exc:
        if "error sending" in str(exc).lower():
            raise AuthFlowError("The email could not be sent right now. Please try again in a few minutes. (%s)" % _short_reason(exc))
        raise AuthFlowError("Cannot reach the sign-in server. Please check your internet connection. (%s)" % _short_reason(exc))
    return {"ok": True, "email": email, "resend_after": config.OTP_RESEND_SECONDS}


def signup_verify_code(email: str, code: str) -> Dict[str, Any]:
    """Step 2: the user types the code. A correct code proves the email address is theirs."""
    email = _check_email(email)
    digits = "".join(ch for ch in (code or "") if ch.isdigit())
    if len(digits) < 6 or len(digits) > 10:
        raise AuthFlowError("Please type the whole code from the email.")
    try:
        tokens = client.verify_otp(email, digits)
    except AuthHTTPError as exc:
        raise AuthFlowError(_friendly_code_error(exc, False))
    except NetworkError as exc:
        raise AuthFlowError("Cannot reach the sign-in server. Please check your internet connection. (%s)" % _short_reason(exc))
    if not tokens.get("access_token"):
        raise AuthFlowError("The code was accepted but no sign-in came back. Please try again.")
    with _lock:
        cancel_login()
        _store_new_session(tokens)
        sess = store.load()
        sess["setup"] = True          # stays until the password and details are saved
        store.save(sess)
    return get_status()


def _clean_phone(phone: Optional[str]) -> Optional[str]:
    text = " ".join((phone or "").split())
    if not text:
        return None
    if len(text) > 40 or sum(ch.isdigit() for ch in text) < 6 or any(ch not in "0123456789 +-()." for ch in text):
        raise AuthFlowError("Please type a valid phone number, or leave it empty.")
    return text


def signup_finish(
    password: str,
    full_name: str,
    country: str,
    use: Optional[str],
    organization: Optional[str] = None,
    phone: Optional[str] = None,
    note: Optional[str] = None,
    accept_terms: bool = False,
    terms_version: Optional[str] = None,
    privacy_version: Optional[str] = None,
) -> Dict[str, Any]:
    """Step 3: password + details + Individual/Commercial. Then the account waits for the admin."""
    if not accept_terms:
        raise AuthFlowError("Please tick the box to accept the Terms and Conditions and the Privacy Policy.")
    terms_text = (terms_version or "").strip()[:20]
    privacy_text = (privacy_version or "").strip()[:20]
    if not terms_text or not privacy_text:
        raise AuthFlowError("Please tick the box to accept the Terms and Conditions and the Privacy Policy.")
    name = " ".join((full_name or "").split())
    org = " ".join((organization or "").split())
    if len(name) < 2:
        raise AuthFlowError("Please type your full name.")
    if len(password or "") < config.MIN_PASSWORD_LENGTH:
        raise AuthFlowError("The password must be at least %d characters." % config.MIN_PASSWORD_LENGTH)
    purpose = compose_purpose(use, note)
    if (use or "").strip().lower() == "commercial" and len(org) < 2:
        raise AuthFlowError("Please type your organisation or company name.")
    country_text = clean_country(country)
    phone_text = _clean_phone(phone)
    with _lock:
        sess = store.load()
        if not sess.get("refresh_token") or not sess.get("setup"):
            raise AuthFlowError("This step expired. Please enter your email again to get a new code.")
        try:
            token = _ensure_token(sess)
        except _Offline:
            raise AuthFlowError("Cannot reach the server. Please check your internet connection.")
        except _SessionInvalid:
            raise AuthFlowError("This step expired. Please enter your email again to get a new code.")
        try:
            client.set_password(token, password)
        except AuthHTTPError as exc:
            if (exc.code or "").lower() != "same_password":     # same password again = a retry, fine
                text = (exc.message or "").lower()
                if exc.status == 429:
                    raise AuthFlowError("Too many tries. Please wait a few minutes and try again.")
                if exc.status in (401, 403):
                    raise AuthFlowError("This step expired. Please enter your email again to get a new code.")
                raise AuthFlowError(exc.message if "password" in text else "Could not save the password. Please try again.")
        except NetworkError as exc:
            raise AuthFlowError("Cannot reach the sign-in server. Please check your internet connection. (%s)" % _short_reason(exc))
        try:
            _online_check(purpose=purpose, country=country_text, full_name=name[:120],
                          organization=org[:160] or None, phone=phone_text)
        except _Offline:
            raise AuthFlowError("Your password is saved, but the account check could not finish. Please press Finish again.")
        except _SessionInvalid:
            raise AuthFlowError("This step expired. Please enter your email again to get a new code.")
        try:
            token = _ensure_token(store.load())
            client.accept_terms(token, terms_text, privacy_text)
        except (_Offline, NetworkError):
            raise AuthFlowError("Your password is saved, but we could not record your acceptance. Please press Finish again.")
        except _SessionInvalid:
            raise AuthFlowError("This step expired. Please enter your email again to get a new code.")
        except AuthHTTPError:
            raise AuthFlowError("Your password is saved, but we could not record your acceptance. Please press Finish again.")
        sess = store.load()
        sess.pop("setup", None)
        store.save(sess)
    return get_status()


def accept_current_terms() -> Dict[str, Any]:
    """The signed-in user accepts this app's Terms and Privacy Policy (state "terms_required")."""
    with _lock:
        try:
            token = _ensure_token(store.load())
            client.accept_terms(token, config.TERMS_VERSION, config.PRIVACY_VERSION)
        except (_Offline, NetworkError):
            raise AuthFlowError("Cannot reach the server. Please check your internet connection and try again.")
        except _SessionInvalid:
            raise AuthFlowError("Your session ended. Please sign in again.")
        except AuthHTTPError:
            raise AuthFlowError("We could not record your acceptance. Please try again.")
    return get_status(force=True)


def begin_oauth(provider: str) -> Dict[str, Any]:
    """Open the user's browser for sign-in. The result arrives on a local address."""
    provider = (provider or "").strip().lower()
    if provider not in _enabled_providers():
        raise AuthFlowError("This sign-in method is not available.")
    with _lock:
        cancel_login()
        try:
            server = loopback.CallbackServer()
        except OSError as exc:
            raise AuthFlowError("Could not open the sign-in return port. Close other copies of Parallax3D and try again. (%s)" % exc)
        verifier, challenge = client.new_pkce_pair()
        url = client.authorize_url(provider, server.redirect_uri, challenge)
        _login["token"] += 1
        token = _login["token"]
        _login.update(in_progress=True, provider=provider, error=None, server=server)
    threading.Thread(target=_oauth_worker, args=(server, verifier, token), daemon=True).start()
    opened = _open_browser(url)
    return {"ok": True, "url": url, "opened": opened}


def _oauth_worker(server: "loopback.CallbackServer", verifier: str, token: int) -> None:
    error: Optional[str] = None
    try:
        result = server.wait(config.OAUTH_WAIT_SECONDS)
        if server.cancelled:
            return
        if not result:
            error = "Sign-in timed out. Please try again."
        elif "code" not in result or result.get("error"):
            error = result.get("error_description") or result.get("error") or "Sign-in was not completed."
        else:
            tokens = client.exchange_code(result["code"], verifier)
            with _lock:
                if _login["token"] != token:
                    return
                _store_new_session(tokens)
                try:
                    _online_check()
                except _Offline:
                    error = "Signed in, but the account check could not finish. Please try again."
                except _SessionInvalid:
                    error = "Sign-in did not finish. Please try again."
    except AuthFlowError as exc:
        error = exc.message
    except AuthHTTPError as exc:
        error = exc.message or "Sign-in failed."
    except NetworkError:
        error = "Cannot reach the sign-in server. Please check your internet connection."
    except Exception as exc:  # never let the worker die silently
        error = "Sign-in failed: %s" % exc
    finally:
        server.close()
        with _lock:
            if _login["token"] == token:
                _login.update(in_progress=False, server=None)
                if error:
                    _login["error"] = error


def cancel_login() -> None:
    with _lock:
        server = _login.get("server")
        if server is not None:
            server.cancel()
        _login.update(in_progress=False, provider=None, error=None, server=None)
        _login["token"] += 1


def submit_purpose(text: str = "", use: Optional[str] = None, country: Optional[str] = None) -> Dict[str, Any]:
    country_text = None
    if use is not None:
        text = compose_purpose(use, text)
        country_text = clean_country(country)
    else:
        text = (text or "").strip()
        if len(text) < config.MIN_PURPOSE_LENGTH:
            raise AuthFlowError("Please write a few words about how you will use Parallax3D.")
        text = text[: config.MAX_PURPOSE_LENGTH]
    with _lock:
        if not store.load().get("refresh_token"):
            raise AuthFlowError("Please sign in first.")
        try:
            _online_check(purpose=text, country=country_text)
        except _Offline:
            raise AuthFlowError("Cannot reach the server. Please check your internet connection.")
        except _SessionInvalid:
            raise AuthFlowError("Your session ended. Please sign in again.")
    return get_status()


def sign_out() -> Dict[str, Any]:
    with _lock:
        cancel_login()
        token = store.load().get("access_token")
        if token:
            try:
                client.logout(token)
            except (NetworkError, AuthHTTPError):
                pass
        store.clear()
        _login["error"] = None
    return get_status()


def require_access_for_run() -> Tuple[bool, int, str]:
    """Used before starting a processing run. Asks the server again (fresh), because a
    revoke should stop NEW runs right away. Falls back to the offline grace if needed."""
    st = get_status(force=True)
    if st["allowed"]:
        return True, 200, ""
    state = st["state"]
    if state == "signed_out":
        return False, 401, "Please sign in to Parallax3D before starting a run."
    if state == "error":
        return False, 503, st["message"]
    return False, 403, st["message"]


def cached_image_limit() -> Optional[int]:
    """Photos per dataset this account may use (the "images" number the admin set), read
    from the saved answer (no network). None if not approved / expired / signed out / the
    server did not send it (then the role decides: 300 or 7,000)."""
    sess = store.load()
    if not sess.get("refresh_token"):
        return None
    last = sess.get("last_check") or {}
    result = last.get("result") or {}
    if not result.get("allowed"):
        return None
    age = time.time() - float(last.get("checked_at") or 0)
    if age < -300 or age > config.OFFLINE_GRACE_DAYS * 86400.0:
        return None
    value = result.get("images")
    return int(value) if isinstance(value, int) and not isinstance(value, bool) and value > 0 else None


def cached_role() -> Optional[str]:
    """Role of the signed-in, approved user, read from the saved answer (no network).
    Used by the edition limits. Returns None if not approved / expired / signed out."""
    sess = store.load()
    if not sess.get("refresh_token"):
        return None
    last = sess.get("last_check") or {}
    result = last.get("result") or {}
    if not result.get("allowed"):
        return None
    age = time.time() - float(last.get("checked_at") or 0)
    if age < -300 or age > config.OFFLINE_GRACE_DAYS * 86400.0:
        return None
    return result.get("role")



# ----------------------------------------------------------------- admin (Admin tab)
def _admin_call(action):
    """Run one admin database call with a fresh token. The DATABASE decides who is an
    admin (the app only hides the tab), so a normal user always gets "admin only"."""
    sess = store.load()
    if not sess.get("refresh_token"):
        raise AuthFlowError("Please sign in first.")
    try:
        token = _ensure_token(sess)
    except _Offline:
        raise AuthFlowError("No internet connection. The Admin tab needs the internet.")
    except _SessionInvalid:
        raise AuthFlowError("Your sign-in has expired. Please sign in again.")
    try:
        return action(token)
    except NetworkError as exc:
        raise AuthFlowError("Cannot reach the account server. [%s]" % _short_reason(exc))
    except AuthHTTPError as exc:
        text = exc.message or ""
        if "admin only" in text:
            raise AuthFlowError("Only an admin can use this.")
        if exc.status == 404:
            raise AuthFlowError("The admin part is not set up in Supabase yet. Run packaging\\supabase_setup.sql again.")
        for known in ("you cannot change your own account", "user not found", "images must be between 1 and 100000"):
            if known in text:
                raise AuthFlowError(known[0].upper() + known[1:] + ".")
        raise AuthFlowError(text[:200] or "The server refused the request.")


def admin_list() -> Dict[str, Any]:
    """{pending: N, users: [{id, email, purpose, country, role, status, created_at, devices: [...]}]}"""
    return _admin_call(client.admin_list)


def admin_set_user(user_id: str, status: Optional[str] = None, role: Optional[str] = None,
                   images: Optional[int] = None) -> Dict[str, Any]:
    return _admin_call(lambda t: client.admin_set_user(t, user_id, status, role, images))


def admin_free_device(device_id: int) -> Dict[str, Any]:
    return _admin_call(lambda t: client.admin_free_device(t, int(device_id)))
