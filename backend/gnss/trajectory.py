# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Read RTKLIB POS trajectories for UI preview panels."""

from __future__ import annotations

import math
import os
from typing import Any, Dict, List

from gnss.pos_format import read_layout, to_llh


def _haversine_km(a: Dict[str, Any], b: Dict[str, Any]) -> float:
    radius_km = 6371.0088
    lat1 = math.radians(float(a["lat"]))
    lat2 = math.radians(float(b["lat"]))
    dlat = lat2 - lat1
    dlon = math.radians(float(b["lon"]) - float(a["lon"]))
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * radius_km * math.asin(math.sqrt(h))


def _quality(parts: List[str]) -> int | None:
    for index in (5, 6):
        if index >= len(parts):
            continue
        try:
            value = int(float(parts[index]))
        except ValueError:
            continue
        if 0 <= value <= 9:
            return value
    return None


def _height_reference(path: str, coords: str) -> str | None:
    """Height system of the file's heights, from its header (RTKLIB writes
    "(lat/lon/height=WGS84/ellipsoidal" or ".../geodetic" for geoid heights).
    ECEF / baseline files are turned into ellipsoidal heights by to_llh."""
    if coords in ("xyz", "enu"):
        return "ellipsoidal"
    try:
        with open(path, "r", encoding="utf-8-sig", errors="ignore") as handle:
            for raw in handle:
                line = raw.strip()
                if line and not line.startswith("%"):
                    break
                low = line.lower()
                if "lat/lon/height" in low:
                    if "geodetic" in low or "geoid" in low or "msl" in low:
                        return "orthometric"
                    if "ellipsoid" in low:
                        return "ellipsoidal"
    except OSError:
        pass
    return None


def load_trajectory(pos_path: str, max_points: int = 1200) -> Dict[str, Any]:
    path = os.path.abspath(pos_path)
    if not os.path.isfile(path):
        raise FileNotFoundError(f"POS file not found: {path}")

    # Any RTKLIB layout: lat/lon/height, x/y/z-ECEF or e/n/u baseline, with
    # date-time or GPS week + seconds time (the time is two columns either way).
    layout = read_layout(path)
    points: List[Dict[str, Any]] = []
    with open(path, "r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            text = line.strip()
            if not text or text.startswith("%") or text.startswith("#"):
                continue
            parts = text.replace(",", " ").split()
            if len(parts) < 5:
                continue
            try:
                llh = to_llh(float(parts[2]), float(parts[3]), float(parts[4]), layout)
            except ValueError:
                continue
            if llh is None:
                continue
            lat, lon, alt = llh
            if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                continue
            points.append(
                {
                    "time": f"{parts[0]} {parts[1]}",
                    "lat": lat,
                    "lon": lon,
                    "alt": alt,
                    "quality": _quality(parts),
                }
            )

    distance_km = sum(_haversine_km(points[i - 1], points[i]) for i in range(1, len(points)))
    fix_count = sum(1 for point in points if point.get("quality") == 1)
    float_count = sum(1 for point in points if point.get("quality") == 2)

    display_points = points
    if max_points > 0 and len(points) > max_points:
        step = max(1, math.ceil(len(points) / max_points))
        display_points = points[::step]
        if display_points[-1] != points[-1]:
            display_points.append(points[-1])

    total = len(points)
    return {
        "ok": True,
        "pos_path": path,
        "points": display_points,
        "point_count": total,
        "display_point_count": len(display_points),
        "fix_count": fix_count,
        "float_count": float_count,
        "fix_percent": (fix_count / total * 100) if total else None,
        "float_percent": (float_count / total * 100) if total else None,
        "distance_km": distance_km if total > 1 else None,
        "start_time": points[0]["time"] if points else None,
        "end_time": points[-1]["time"] if points else None,
        # for the map tooltips: which height the "alt" values are, and the time system
        "height_ref": _height_reference(path, layout.get("coords", "llh")),
        "time_system": layout.get("time_system") or "GPST",
    }
