# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Static GNSS processing (rover base + optional CORS) via rnx2rtkp."""

from __future__ import annotations

import math
import os
import re
import subprocess
from typing import Dict, List, Optional, Tuple

from gnss.discover import find_nav_files, find_obs_files, pick_primary_obs
from gnss.rtklib import ensure_rtklib


def _ecef_to_lla(x: float, y: float, z: float) -> Tuple[float, float, float]:
    a = 6378137.0
    e2 = 6.69437999014e-3
    b = a * math.sqrt(1 - e2)
    ep2 = (a * a - b * b) / (b * b)
    p = math.hypot(x, y)
    theta = math.atan2(z * a, p * b)
    lon = math.atan2(y, x)
    lat = math.atan2(
        z + ep2 * b * math.sin(theta) ** 3,
        p - e2 * a * math.cos(theta) ** 3,
    )
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


def read_approx_xyz_from_rinex(obs_path: str) -> Optional[Tuple[float, float, float]]:
    """Parse APPROX POSITION XYZ from a RINEX observation header."""
    try:
        with open(obs_path, "r", encoding="utf-8", errors="ignore") as f:
            for i, line in enumerate(f):
                if i > 120:
                    break
                if "APPROX POSITION XYZ" in line:
                    parts = line[:60].split()
                    if len(parts) >= 3:
                        return float(parts[0]), float(parts[1]), float(parts[2])
                if "END OF HEADER" in line:
                    break
    except OSError:
        return None
    return None


def _parse_pos_solution(pos_path: str) -> Optional[Dict]:
    """Read last valid epoch from RTKLIB .pos (prefer fixed/float)."""
    if not os.path.isfile(pos_path):
        return None
    last = None
    with open(pos_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("%"):
                continue
            # GPST date time lat lon height Q ns sdn ...
            m = re.match(
                r"(\d{4}/\d{2}/\d{2})\s+(\d{1,2}:\d{2}:\d{2}(?:\.\d+)?)\s+"
                r"([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)",
                line,
            )
            if not m:
                continue
            v1, v2, v3 = float(m.group(3)), float(m.group(4)), float(m.group(5))
            # ECEF vs LLA heuristic
            if abs(v1) > 360 and abs(v2) > 360:
                lat, lon, alt = _ecef_to_lla(v1, v2, v3)
            else:
                lat, lon, alt = v1, v2, v3
            rest = line[m.end() :].split()
            q = int(rest[0]) if rest else 0
            last = {
                "time": f"{m.group(1)} {m.group(2)}",
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "q": q,
            }
    return last


def run_static(
    rover_base_dir: str,
    cors_dir: Optional[str] = None,
    output_dir: Optional[str] = None,
    timeout_sec: int = 1800,
) -> Dict:
    """
    Static solution for a base station occupation.

    rover_base_dir: folder with Reach/rover RINEX (.26O / .obs + nav)
    cors_dir: optional CORS/base RINEX folder (acts as reference base)
    """
    rover_base_dir = os.path.abspath(rover_base_dir)
    if not os.path.isdir(rover_base_dir):
        raise FileNotFoundError(f"Rover base folder not found: {rover_base_dir}")

    rover_obs = pick_primary_obs(rover_base_dir)
    if not rover_obs:
        raise FileNotFoundError(f"No RINEX observation (.O/.obs) in {rover_base_dir}")

    rover_navs = find_nav_files(rover_base_dir)
    base_obs = None
    base_navs: List[str] = []
    if cors_dir:
        cors_dir = os.path.abspath(cors_dir)
        if not os.path.isdir(cors_dir):
            raise FileNotFoundError(f"CORS folder not found: {cors_dir}")
        base_obs = pick_primary_obs(cors_dir)
        base_navs = find_nav_files(cors_dir)
        if not base_obs:
            raise FileNotFoundError(f"No RINEX observation in CORS folder: {cors_dir}")

    if output_dir is None:
        output_dir = os.path.join(rover_base_dir, "static_out")
    output_dir = os.path.abspath(output_dir)
    os.makedirs(output_dir, exist_ok=True)
    pos_path = os.path.join(output_dir, "static_solution.pos")

    # Without CORS: prefer RINEX approx header (fast) — no RTKLIB needed.
    if not base_obs:
        approx = read_approx_xyz_from_rinex(rover_obs)
        if approx:
            lat, lon, alt = _ecef_to_lla(*approx)
            return {
                "ok": True,
                "mode": "approx_header",
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "q": 5,
                "rover_obs": rover_obs,
                "base_obs": None,
                "pos_file": None,
                "message": "No CORS provided — used APPROX POSITION XYZ from rover RINEX header.",
            }

    _, rnx2rtkp = ensure_rtklib(download=True)

    if not base_obs:
        # Fall through to single-point rnx2rtkp
        cmd = [
            rnx2rtkp,
            "-p",
            "0",  # single
            "-o",
            pos_path,
            rover_obs,
            *rover_navs[:4],
        ]
    else:
        # Static relative: rover = occupation, base = CORS
        cmd = [
            rnx2rtkp,
            "-p",
            "3",  # static
            "-m",
            "10",
            "-sys",
            "G,R,E,C,J",
            "-o",
            pos_path,
            rover_obs,
            base_obs,
            *rover_navs[:3],
            *base_navs[:3],
        ]

    proc = subprocess.run(
        cmd,
        cwd=output_dir,
        capture_output=True,
        text=True,
        timeout=timeout_sec,
        errors="replace",
    )
    log = (proc.stdout or "") + "\n" + (proc.stderr or "")
    sol = _parse_pos_solution(pos_path)

    if not sol:
        # Fallback to header approx if PPK failed
        approx = read_approx_xyz_from_rinex(rover_obs)
        if approx:
            lat, lon, alt = _ecef_to_lla(*approx)
            return {
                "ok": True,
                "mode": "approx_fallback",
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "q": 5,
                "rover_obs": rover_obs,
                "base_obs": base_obs,
                "pos_file": pos_path if os.path.isfile(pos_path) else None,
                "log": log[-4000:],
                "exit_code": proc.returncode,
                "message": "Static PPK produced no epochs — used RINEX approx position.",
            }
        raise RuntimeError(
            f"Static processing failed.\nCommand: {' '.join(cmd)}\n"
            f"Exit {proc.returncode}\n{log[-2000:]}"
        )

    return {
        "ok": True,
        "mode": "static" if base_obs else "single",
        "lat": sol["lat"],
        "lon": sol["lon"],
        "alt": sol["alt"],
        "q": sol.get("q"),
        "time": sol.get("time"),
        "rover_obs": rover_obs,
        "base_obs": base_obs,
        "pos_file": pos_path,
        "output_dir": output_dir,
        "log": log[-4000:],
        "exit_code": proc.returncode,
        "message": "Static solution ready.",
    }
