# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D - mandatory update check (public package surface)."""
from .checker import (
    GRACE_PERIOD_DAYS,
    force_recheck,
    get_update_status,
)

__all__ = ["GRACE_PERIOD_DAYS", "force_recheck", "get_update_status"]
