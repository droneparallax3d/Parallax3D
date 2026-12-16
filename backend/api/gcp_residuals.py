# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Per-GCP accuracy of the last processed run, for the app.

Reads what the reconstruction itself wrote: opensfm/stats/ground_control_points.json
(OpenSfM's compute_statistics). For every GCP it holds the error between the
point triangulated from its image marks and the surveyed coordinate, and for
every mark where the solved camera reprojects the surveyed point -- the pixel
distance to the mark is how far off that mark is.
"""
from __future__ import annotations

import json
import math
import os
from opendm import layout_paths as _layout_paths
from typing import Any, Dict, Optional


def _load_json(path: str) -> Any:
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except Exception:
        return None


def _shot_sizes(root: str) -> Dict[str, Any]:
    rec = _load_json(_layout_paths.path(root, "opensfm", "reconstruction.json"))
    if isinstance(rec, list):
        rec = rec[0] if rec else {}
    if not isinstance(rec, dict):
        return {"shots": {}, "default": None}
    cameras = rec.get("cameras") or {}
    sizes = {}
    for shot_id, shot in (rec.get("shots") or {}).items():
        cam = cameras.get(shot.get("camera")) or {}
        if cam.get("width") and cam.get("height"):
            sizes[shot_id] = (float(cam["width"]), float(cam["height"]))
    default = next(iter(sizes.values()), None)
    return {"shots": sizes, "default": default}


def gcp_residuals(root: str, gcp_list_path: Optional[str] = None) -> Optional[Dict[str, Any]]:
    stats_path = _layout_paths.path(root, "opensfm", "stats", "ground_control_points.json")
    data = _load_json(stats_path)
    if not isinstance(data, list) or not data:
        return None
    sizes = _shot_sizes(root)
    per_gcp: Dict[str, Any] = {}
    sq = {"x": [], "y": [], "z": [], "h": [], "d3": []}
    signed = {"x": [], "y": [], "z": []}
    horizontals = []
    all_px = []
    for entry in data:
        label = str(entry.get("id") or "")
        err = entry.get("error") or []
        if len(err) < 3:
            continue
        dx, dy, dz = (float(err[0]), float(err[1]), float(err[2]))
        horizontal = math.hypot(dx, dy)
        d3 = math.sqrt(dx * dx + dy * dy + dz * dz)
        images: Dict[str, float] = {}
        for obs in entry.get("observations") or []:
            shot_id = str(obs.get("shot_id") or "")
            a, r = obs.get("annotated") or [], obs.get("reprojected") or []
            size = sizes["shots"].get(shot_id) or sizes["default"]
            if len(a) < 2 or len(r) < 2 or not size:
                continue
            px = math.hypot((float(r[0]) - float(a[0])) * size[0], (float(r[1]) - float(a[1])) * size[1])
            images[shot_id] = round(px, 2)
            all_px.append(px)
        per_gcp[label] = {
            "dx_m": round(dx, 4),
            "dy_m": round(dy, 4),
            "dz_m": round(dz, 4),
            "horizontal_m": round(horizontal, 4),
            "error_3d_m": round(d3, 4),
            "marks_used": len(images),
            "mean_reprojection_px": round(sum(images.values()) / len(images), 2) if images else None,
            "images": images,
        }
        for key, value in (("x", dx), ("y", dy), ("z", dz), ("h", horizontal), ("d3", d3)):
            sq[key].append(value * value)
        for key, value in (("x", dx), ("y", dy), ("z", dz)):
            signed[key].append(value)
        horizontals.append(horizontal)
    if not per_gcp:
        return None

    def rms(values):
        return round(math.sqrt(sum(values) / len(values)), 4) if values else None

    def mean(values):
        return round(sum(values) / len(values), 6) if values else None

    def sigma(values):
        if not values:
            return None
        m = sum(values) / len(values)
        return round(math.sqrt(sum((v - m) ** 2 for v in values) / len(values)), 6)

    def median(values):
        """The middle GCP. Unlike the mean and the RMS, one bad point cannot
        drag it, so it says what a typical GCP's error really is."""
        if not values:
            return None
        ordered = sorted(values)
        middle = len(ordered) // 2
        if len(ordered) % 2:
            return round(ordered[middle], 6)
        return round((ordered[middle - 1] + ordered[middle]) / 2.0, 6)

    axis_rms = [rms(sq[k]) for k in ("x", "y", "z")]
    stale = False
    if gcp_list_path and os.path.isfile(gcp_list_path):
        # GCPs edited after the run: these numbers describe the old marks.
        stale = os.path.getmtime(gcp_list_path) > os.path.getmtime(stats_path) + 1.0
    return {
        "per_gcp": per_gcp,
        "summary": {
            "count": len(per_gcp),
            "rms_x_m": rms(sq["x"]),
            "rms_y_m": rms(sq["y"]),
            "rms_z_m": rms(sq["z"]),
            "rms_horizontal_m": rms(sq["h"]),
            "rms_3d_m": rms(sq["d3"]),
            "mean_x_m": mean(signed["x"]),
            "mean_y_m": mean(signed["y"]),
            "mean_z_m": mean(signed["z"]),
            "sigma_x_m": sigma(signed["x"]),
            "sigma_y_m": sigma(signed["y"]),
            "sigma_z_m": sigma(signed["z"]),
            "median_x_m": median(signed["x"]),
            "median_y_m": median(signed["y"]),
            "median_z_m": median(signed["z"]),
            "median_horizontal_m": median(horizontals),
            # Average of the X, Y and Z RMS -- the "mean RMS error" figure
            # the reference software's quality check quotes for georeferencing. rms_3d_m is the
            # stricter combined error and is reported next to it.
            "mean_rms_m": round(sum(axis_rms) / 3.0, 4) if all(v is not None for v in axis_rms) else None,
            "mean_reprojection_px": round(sum(all_px) / len(all_px), 2) if all_px else None,
            "stale": stale,
        },
    }
