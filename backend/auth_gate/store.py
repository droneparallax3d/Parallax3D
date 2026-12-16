# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Saves the sign-in session on this PC (per Windows user, not shared with other users)."""

from __future__ import annotations

import json
import os
from typing import Optional

# Tests set this to a temp file. In the real app it stays None.
SESSION_FILE: Optional[str] = None


def _path() -> str:
    if SESSION_FILE:
        return SESSION_FILE
    base = os.environ.get("LOCALAPPDATA") or os.path.join(os.path.expanduser("~"), ".local", "share")
    return os.path.join(base, "Parallax3D", "auth_session.json")


def load() -> dict:
    try:
        with open(_path(), "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save(data: dict) -> None:
    path = _path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f)
    os.replace(tmp, path)


def clear() -> None:
    try:
        os.remove(_path())
    except OSError:
        pass
