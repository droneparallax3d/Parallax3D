# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GNSS service façade used by the HTTP API."""

from __future__ import annotations

from typing import Optional

from gnss.discover import discover_project_files
from gnss.drone_ppk import run_drone_ppk
from gnss.prepare import ensure_ppk_for_gps_folder
from gnss.rtklib import ensure_rtklib, rtklib_status
from gnss.static import run_static
from gnss.trajectory import load_trajectory
from gnss.ubx_to_rinex import ubx_to_rinex

__all__ = [
    "discover_project_files",
    "ensure_ppk_for_gps_folder",
    "ensure_rtklib",
    "rtklib_status",
    "load_trajectory",
    "run_drone_ppk",
    "run_static",
    "ubx_to_rinex",
]
