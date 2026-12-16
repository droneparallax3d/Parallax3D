# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Stable ID for this PC. Uses the Windows MachineGuid (survives network-card changes)."""

from __future__ import annotations

import hashlib
import platform
import uuid


def _windows_machine_guid() -> str:
    try:
        import winreg  # type: ignore
    except ImportError:
        return ""
    try:
        flags = winreg.KEY_READ | getattr(winreg, "KEY_WOW64_64KEY", 0)
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"SOFTWARE\Microsoft\Cryptography", 0, flags) as key:
            value, _ = winreg.QueryValueEx(key, "MachineGuid")
            return str(value).strip().lower()
    except OSError:
        return ""


def get_machine_id() -> str:
    """32-character hash. The raw Windows GUID itself is never sent anywhere."""
    raw = _windows_machine_guid() or ("mac-%012x" % uuid.getnode())
    return hashlib.sha256(("parallax3d|" + raw).encode("utf-8")).hexdigest()[:32]


def get_device_name() -> str:
    try:
        return (platform.node() or "unknown-pc")[:64]
    except Exception:
        return "unknown-pc"
