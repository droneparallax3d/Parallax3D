# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
Parallax3D - update check.

Looks at a small public version.json file (hosted in the GitHub repo)
to see if a newer Parallax3D release exists. If a newer version has
been visible to THIS machine for GRACE_PERIOD_DAYS or more and the
user still has not updated, must_update becomes True and the app
should refuse to run a new processing job until the user updates.

By default updates are mandatory at once (GRACE_PERIOD_DAYS = 0). A
release can allow a grace period by adding "grace_days": N to version.json.

Design rules:
  - FAIL OPEN. If the manifest can't be reached (no internet, GitHub
    down, firewall, etc.) the app keeps working normally. No internet
    is never treated the same as "the user ignored an update".
  - The grace countdown (if a release sets one) starts the first time
    THIS machine sees a given newer version (not the version's
    release_date on GitHub), so a user who was offline for a while
    still gets the full grace once the app can see the new version.
  - State lives outside the install folder (ProgramData) so a
    reinstall/update does not quietly reset the countdown.
"""
from __future__ import annotations

import json
import os
import re
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional, Tuple

import requests

# Days a user may keep running an older version after a newer one is announced.
# 0 = the update is required at once. A release can override this with
# "grace_days" in version.json.
GRACE_PERIOD_DAYS = 0


def _grace_days(source: object) -> int:
    """grace_days from the manifest (or saved state); falls back to GRACE_PERIOD_DAYS."""
    try:
        value = int(source.get("grace_days"))  # type: ignore[union-attr]
        return value if value >= 0 else GRACE_PERIOD_DAYS
    except (AttributeError, TypeError, ValueError):
        return GRACE_PERIOD_DAYS

# Where the latest-version manifest lives. Override with the
# PARALLAX3D_UPDATE_URL environment variable for local testing.
_DEFAULT_VERSION_URL = "https://raw.githubusercontent.com/droneparallax3d/Parallax3D/main/version.json"
_REQUEST_TIMEOUT_SECONDS = 6

_STATE_DIR = os.path.join(os.environ.get("PROGRAMDATA", r"C:\ProgramData"), "Parallax3D")
_STATE_FILE = os.path.join(_STATE_DIR, "update_state.json")

# Cache the remote check in memory so the UI can poll /api/update/status
# often without hitting GitHub on every single poll.
_CACHE_SECONDS = 15 * 60
_cache: dict = {"checked_at": 0.0, "result": None}


def _version_url() -> str:
    return os.environ.get("PARALLAX3D_UPDATE_URL", _DEFAULT_VERSION_URL)


def _parse_version(value: str) -> Tuple[int, int, int, int]:
    """'1.2.10' -> (1, 2, 10, 0). Always 4 ints so differently-sized
    version strings ('1.2' vs '1.2.0') compare equal instead of one
    looking 'smaller' just because it has fewer parts."""
    parts = [int(p) for p in re.findall(r"\d+", value or "")]
    parts = (parts + [0, 0, 0, 0])[:4]
    return tuple(parts)  # type: ignore[return-value]


def _installed_version() -> str:
    version_path = Path(__file__).resolve().parents[2] / "VERSION"
    try:
        return version_path.read_text(encoding="utf-8").strip()
    except OSError:
        return "0.0.0"


def _load_state() -> dict:
    try:
        with open(_STATE_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
            return data if isinstance(data, dict) else {}
    except (OSError, json.JSONDecodeError):
        return {}


def _save_state(state: dict) -> None:
    try:
        os.makedirs(_STATE_DIR, exist_ok=True)
        tmp = _STATE_FILE + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(state, f, indent=2)
        os.replace(tmp, _STATE_FILE)
    except OSError:
        pass  # non-fatal - worst case we just re-derive first_seen_at next check


def _fetch_remote_manifest() -> Optional[dict]:
    try:
        resp = requests.get(_version_url(), timeout=_REQUEST_TIMEOUT_SECONDS)
        resp.raise_for_status()
        data = resp.json()
        if not isinstance(data, dict) or "version" not in data:
            return None
        return data
    except Exception:
        return None


def force_recheck() -> dict:
    """Bypass the in-memory cache and hit the network right now."""
    _cache["checked_at"] = 0.0
    return get_update_status()


def get_update_status() -> dict:
    """Returns a dict describing current vs latest version and whether
    the mandatory update grace period has expired. See module docstring
    for the fail-open and grace-period rules."""
    now = time.time()
    cached = _cache.get("result")
    if cached is not None and (now - _cache["checked_at"]) < _CACHE_SECONDS:
        return cached

    current = _installed_version()
    manifest = _fetch_remote_manifest()
    today = datetime.now(timezone.utc).date()

    if manifest is None:
        state = _load_state()
        # Offline must not be a way around the update rule. If this PC already saw
        # a newer version earlier (state file) and that version is still newer
        # than the installed one, keep counting from first_seen_at.
        known = state.get("latest_known_version")
        offline_pending = False
        offline_must = False
        offline_left = None
        try:
            if known and _parse_version(str(known)) > _parse_version(current):
                first_seen = datetime.fromisoformat(state["first_seen_at"]).date()
                elapsed = (today - first_seen).days
                offline_pending = True
                grace = _grace_days(state)
                offline_must = elapsed >= grace
                offline_left = None if offline_must else max(0, grace - elapsed)
        except (KeyError, ValueError, TypeError):
            offline_pending = False
        result = {
            "ok": False,
            "current_version": current,
            "latest_version": known,
            "update_available": offline_pending,
            "days_remaining": offline_left,
            "must_update": offline_must,
            "download_url": None,
            "release_notes": None,
        }
        _cache.update(checked_at=now, result=result)
        return result

    latest = str(manifest.get("version", current))
    download_url = manifest.get("download_url")
    release_notes = manifest.get("release_notes")
    state = _load_state()

    if _parse_version(latest) <= _parse_version(current):
        if state:
            _save_state({})
        result = {
            "ok": True,
            "current_version": current,
            "latest_version": latest,
            "update_available": False,
            "days_remaining": None,
            "must_update": False,
            "download_url": download_url,
            "release_notes": release_notes,
        }
        _cache.update(checked_at=now, result=result)
        return result

    # A newer version exists. Track since when THIS machine first saw it.
    grace = _grace_days(manifest)
    if state.get("latest_known_version") != latest:
        state = {"latest_known_version": latest, "first_seen_at": today.isoformat(), "grace_days": grace}
        _save_state(state)
    elif state.get("grace_days") != grace:
        state["grace_days"] = grace
        _save_state(state)

    try:
        first_seen = datetime.fromisoformat(state["first_seen_at"]).date()
    except (KeyError, ValueError, TypeError):
        first_seen = today
        state["first_seen_at"] = today.isoformat()
        _save_state(state)

    days_elapsed = (today - first_seen).days
    must_update = days_elapsed >= grace
    days_remaining = None if must_update else max(0, grace - days_elapsed)

    result = {
        "ok": True,
        "current_version": current,
        "latest_version": latest,
        "update_available": True,
        "days_remaining": days_remaining,
        "must_update": must_update,
        "download_url": download_url,
        "release_notes": release_notes,
    }
    _cache.update(checked_at=now, result=result)
    return result
