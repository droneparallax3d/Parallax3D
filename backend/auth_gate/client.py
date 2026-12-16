# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Small Supabase client: Auth calls + the one database function (p3_check_in).

Only the publishable key is used. A signed-in user's token is sent only to
read/write what the database rules allow for that user.
"""

from __future__ import annotations

import base64
import hashlib
import secrets
from typing import Any, Dict, Optional
from urllib.parse import urlencode

import requests

from auth_gate import config


class NetworkError(Exception):
    """Server not reachable (offline, timeout, or a 5xx). Treated as 'offline'."""


class AuthHTTPError(Exception):
    """Server answered with a 4xx error."""

    def __init__(self, status: int, message: str, code: str = ""):
        super().__init__(message)
        self.status = status
        self.message = message
        self.code = code


def new_pkce_pair() -> tuple[str, str]:
    verifier = secrets.token_urlsafe(64)  # 86 chars, within the 43-128 limit
    digest = hashlib.sha256(verifier.encode("ascii")).digest()
    challenge = base64.urlsafe_b64encode(digest).rstrip(b"=").decode("ascii")
    return verifier, challenge


def _error_text(resp: requests.Response) -> tuple[str, str]:
    try:
        body = resp.json()
        if isinstance(body, dict):
            msg = body.get("msg") or body.get("error_description") or body.get("message") or body.get("error")
            code = body.get("error_code") or body.get("code") or ""
            return str(msg or resp.text[:200]), str(code)
    except ValueError:
        pass
    return resp.text[:200], ""


def _request(method: str, path: str, *, body: Optional[dict] = None, token: Optional[str] = None,
             timeout: Optional[float] = None) -> Any:
    headers = {
        "apikey": config.SUPABASE_PUBLISHABLE_KEY,
        "Accept": "application/json",
        "Content-Type": "application/json",
    }
    if token:
        headers["Authorization"] = "Bearer " + token
    try:
        resp = requests.request(method, config.SUPABASE_URL + path, json=body, headers=headers,
                                timeout=timeout or config.HTTP_TIMEOUT)
    except requests.RequestException as exc:
        raise NetworkError(str(exc)) from exc
    if resp.status_code >= 500:
        msg, _code = _error_text(resp)
        raise NetworkError(("server error %d: %s" % (resp.status_code, msg)).strip(": "))
    if resp.status_code >= 400:
        msg, code = _error_text(resp)
        raise AuthHTTPError(resp.status_code, msg, code)
    if not resp.content:
        return {}
    try:
        return resp.json()
    except ValueError as exc:
        raise NetworkError("unreadable answer from server") from exc


def get_settings() -> Dict[str, Any]:
    return _request("GET", "/auth/v1/settings", timeout=config.SETTINGS_TIMEOUT)


def authorize_url(provider: str, redirect_to: str, challenge: str) -> str:
    query = urlencode({
        "provider": provider,
        "redirect_to": redirect_to,
        "code_challenge": challenge,
        "code_challenge_method": "s256",
    })
    return config.SUPABASE_URL + "/auth/v1/authorize?" + query


def exchange_code(code: str, verifier: str) -> Dict[str, Any]:
    return _request("POST", "/auth/v1/token?grant_type=pkce",
                    body={"auth_code": code, "code_verifier": verifier})


def sign_in_password(email: str, password: str) -> Dict[str, Any]:
    return _request("POST", "/auth/v1/token?grant_type=password",
                    body={"email": email, "password": password})


def sign_up_password(email: str, password: str) -> Dict[str, Any]:
    return _request("POST", "/auth/v1/signup", body={"email": email, "password": password})


def refresh(refresh_token: str) -> Dict[str, Any]:
    return _request("POST", "/auth/v1/token?grant_type=refresh_token", body={"refresh_token": refresh_token})


def logout(access_token: str) -> None:
    _request("POST", "/auth/v1/logout", token=access_token, timeout=config.SETTINGS_TIMEOUT)


def report_client(access_token: str, app_version: str) -> Dict[str, Any]:
    """Tell the server which Parallax3D version this PC runs (used for the update rule)."""
    return _request("POST", "/rest/v1/rpc/p3_report_client", token=access_token,
                    body={"p_app_version": app_version})


def check_in(access_token: str, purpose: Optional[str] = None, country: Optional[str] = None,
             machine_id: Optional[str] = None, device_name: Optional[str] = None,
             full_name: Optional[str] = None, organization: Optional[str] = None,
             phone: Optional[str] = None) -> Dict[str, Any]:
    return _request("POST", "/rest/v1/rpc/p3_check_in", token=access_token, body={
        "p_purpose": purpose,
        "p_country": country,
        "p_machine_id": machine_id,
        "p_device_name": device_name,
        "p_full_name": full_name,
        "p_organization": organization,
        "p_phone": phone,
    })


def accept_terms(access_token: str, terms_version: str, privacy_version: str) -> Dict[str, Any]:
    return _request("POST", "/rest/v1/rpc/p3_accept_terms", token=access_token, body={
        "p_terms": terms_version,
        "p_privacy": privacy_version,
    })


# ---- email code (OTP): Supabase sends the code, the user types it into the app
def send_otp(email: str) -> Dict[str, Any]:
    return _request("POST", "/auth/v1/otp", body={"email": email, "create_user": True})


def verify_otp(email: str, code: str) -> Dict[str, Any]:
    return _request("POST", "/auth/v1/verify", body={"type": "email", "email": email, "token": code})


def set_password(access_token: str, password: str) -> Dict[str, Any]:
    return _request("PUT", "/auth/v1/user", token=access_token, body={"password": password})


# ---- admin calls (the database checks that the caller is an admin; no secret key is used)
def admin_list(access_token: str) -> Dict[str, Any]:
    return _request("POST", "/rest/v1/rpc/p3_admin_list", token=access_token, body={})


def admin_set_user(access_token: str, user_id: str, status: Optional[str] = None,
                   role: Optional[str] = None, images: Optional[int] = None) -> Dict[str, Any]:
    return _request("POST", "/rest/v1/rpc/p3_admin_set_user", token=access_token,
                    body={"p_user": user_id, "p_status": status, "p_role": role, "p_images": images})


def admin_free_device(access_token: str, device_id: int) -> Dict[str, Any]:
    return _request("POST", "/rest/v1/rpc/p3_admin_free_device", token=access_token,
                    body={"p_device_id": device_id})
