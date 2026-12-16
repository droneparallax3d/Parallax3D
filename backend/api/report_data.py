# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Everything the in-app Quality report shows, read from files the run wrote.

Read-only. Nothing is estimated: every block is null/empty when the run did not
produce the file it comes from.

Sources
  odm_report/stats.json                      reconstruction, features, cameras,
                                             GPS / GCP error, processing time
  odm_georeferencing/gps_residuals.csv       per-photo GPS offset after solving
  odm_georeferencing/gps_residuals_summary.json
  odm_georeferencing/gcp_residuals.csv       per-GCP error after solving
  odm_georeferencing/gcp_residuals_summary.json
"""

from __future__ import annotations

import csv
import json
import os
from opendm import layout_paths as _layout_paths
from typing import Any, Dict, List, Optional

_STATS_KEYS = (
    "processing_statistics",
    "odm_processing_statistics",
    "features_statistics",
    "reconstruction_statistics",
    "camera_errors",
    "gps_errors",
    "gcp_errors",
    "point_cloud_statistics",
)


def _json(path: str) -> Optional[Any]:
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _num(v: Any) -> Optional[float]:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if f == f else None  # drop NaN


def _bool(v: Any) -> Optional[bool]:
    s = str(v).strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    return None


def _csv(path: str, numeric: List[str], flags: List[str], text: List[str]) -> List[Dict[str, Any]]:
    if not os.path.isfile(path):
        return []
    rows: List[Dict[str, Any]] = []
    try:
        with open(path, "r", newline="", encoding="utf-8", errors="replace") as f:
            for r in csv.DictReader(f):
                row: Dict[str, Any] = {k: (r.get(k) or "") for k in text}
                row.update({k: _num(r.get(k)) for k in numeric})
                row.update({k: _bool(r.get(k)) for k in flags})
                rows.append(row)
    except OSError:
        return []
    return rows


def report_data(project_path: str, dataset_name: str) -> Dict[str, Any]:
    root = os.path.join(project_path, dataset_name)
    stats = _json(_layout_paths.path(root, "odm_report", "stats.json"))
    geo = _layout_paths.path(root, "odm_georeferencing")

    gps_rows = _csv(
        os.path.join(geo, "gps_residuals.csv"),
        ["gps_x", "gps_y", "gps_z", "dx", "dy", "dz", "horizontal_error", "total_3d_error", "inlier_confidence"],
        ["gps_inlier"],
        ["image_name"],
    )
    gcp_rows = _csv(
        os.path.join(geo, "gcp_residuals.csv"),
        ["survey_x", "survey_y", "survey_z", "dx", "dy", "dz", "horizontal_error", "total_3d_error", "observations_count"],
        ["gcp_inlier"],
        ["gcp_id"],
    )
    gps_summary = _json(os.path.join(geo, "gps_residuals_summary.json"))
    gcp_summary = _json(os.path.join(geo, "gcp_residuals_summary.json"))
    for s in (gps_summary, gcp_summary):
        if isinstance(s, dict):  # rows are sent separately
            s.pop("top_gps_outliers", None)
            s.pop("top_gcp_outliers", None)

    return {
        "ok": True,
        "project_path": project_path,
        "dataset_name": dataset_name,
        "stats": {k: stats.get(k) for k in _STATS_KEYS} if isinstance(stats, dict) else None,
        "gps": {"rows": gps_rows, "summary": gps_summary if isinstance(gps_summary, dict) else None},
        "gcp": {"rows": gcp_rows, "summary": gcp_summary if isinstance(gcp_summary, dict) else None},
    }
