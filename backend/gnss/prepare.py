# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Ensure every UBX in a gps/ folder has RINEX + PPK .pos (multi-log)."""

from __future__ import annotations

import os
from typing import Dict, List, Optional

from gnss.discover import find_ubx_files
from gnss.drone_ppk import run_drone_ppk
from gnss.ubx_to_rinex import ubx_to_rinex
from geotag.service import find_pos_beside


def ensure_ppk_for_gps_folder(
    gps_or_project_dir: str,
    base_obs: str,
    base_lat: Optional[float] = None,
    base_lon: Optional[float] = None,
    base_alt: Optional[float] = None,
) -> Dict:
    """
    For each .ubx under the folder: convert to RINEX if needed, run PPK if .pos missing.
    Returns list of {ubx, obs, pos, created}.
    """
    root = os.path.abspath(gps_or_project_dir)
    if not os.path.isdir(root):
        raise FileNotFoundError(root)
    if not base_obs or not os.path.isfile(base_obs):
        raise FileNotFoundError(f"Base observation required for PPK: {base_obs}")

    ubx_files = find_ubx_files(root)
    if not ubx_files:
        raise FileNotFoundError(f"No .ubx files under {root}")

    results: List[dict] = []
    for ubx in ubx_files:
        existing = find_pos_beside(ubx)
        if existing and os.path.getsize(existing) > 1024:
            results.append(
                {
                    "ubx": ubx,
                    "pos": existing,
                    "obs": None,
                    "created": False,
                    "message": "PPK .pos already present",
                }
            )
            continue

        rinex = ubx_to_rinex(ubx)
        obs = rinex["obs_file"]
        nav = rinex.get("nav_file")
        ppk = run_drone_ppk(
            rover_obs=obs,
            base_obs=base_obs,
            rover_nav=nav,
            base_lat=base_lat,
            base_lon=base_lon,
            base_alt=base_alt,
        )
        results.append(
            {
                "ubx": ubx,
                "obs": obs,
                "pos": ppk["pos_file"],
                "created": True,
                "epoch_count": ppk.get("epoch_count"),
                "message": ppk.get("message"),
            }
        )

    return {
        "ok": True,
        "root": root,
        "base_obs": base_obs,
        "logs": results,
        "pos_files": [r["pos"] for r in results if r.get("pos")],
        "ubx_files": ubx_files,
    }
