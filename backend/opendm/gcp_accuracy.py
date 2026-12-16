# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Survey accuracy of the GCPs, for the camera solve.

OpenSfM weighs every GCP with one horizontal and one vertical standard
deviation from its config (defaults 0.01 m / 0.10 m). The vertical default is
five times looser than the ±2 cm a survey-grade GCP is measured to, so the
solve fits heights much more loosely than the survey allows. The accuracies the
user imported (or typed in the GCP editor) are kept in
parallax3d_preview/gcp_accuracy.json; this turns them into the solve's
standard deviations.
"""
from __future__ import annotations

import json
import os
from opendm import layout_paths as _lp
from typing import Dict

DEFAULT_M = 0.02
MIN_M = 0.005
MAX_M = 1.0


def path(root: str) -> str:
    return _lp.find(root, "parallax3d_preview", "gcp_accuracy.json")


def read(root: str) -> Dict[str, Dict[str, float]]:
    try:
        with open(path(root), "r", encoding="utf-8") as handle:
            data = json.load(handle) or {}
        return {str(k): v for k, v in data.items() if isinstance(v, dict)}
    except Exception:
        return {}


def write(root: str, data: Dict[str, Dict[str, float]]) -> None:
    os.makedirs(os.path.dirname(path(root)), exist_ok=True)
    with open(path(root), "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)


def _median(values):
    values = sorted(v for v in values if v is not None and v > 0)
    if not values:
        return None
    mid = len(values) // 2
    return values[mid] if len(values) % 2 else 0.5 * (values[mid - 1] + values[mid])


def solve_config(root: str) -> Dict[str, float]:
    """gcp_horizontal_sd / gcp_vertical_sd for OpenSfM from the survey."""
    data = read(root).values()
    h = _median(float(item["h"]) for item in data if item.get("h") is not None)
    v = _median(float(item["v"]) for item in data if item.get("v") is not None)
    h = DEFAULT_M if h is None else min(MAX_M, max(MIN_M, h))
    v = DEFAULT_M if v is None else min(MAX_M, max(MIN_M, v))
    return {"gcp_horizontal_sd": round(h, 4), "gcp_vertical_sd": round(v, 4)}
