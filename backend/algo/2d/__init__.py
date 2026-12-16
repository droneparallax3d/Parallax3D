# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""2D map products (DEM + orthophoto).

Edit files in this folder to improve orthophoto / DEM quality.
"""

from __future__ import annotations

import importlib
from typing import Any

__all__ = [
    "ODMDEMStage",
    "ODMOrthoPhotoStage",
]

_EXPORTS = {
    "ODMDEMStage": "algo.2d.dem",
    "ODMOrthoPhotoStage": "algo.2d.orthophoto",
}


def __getattr__(name: str) -> Any:
    mod_name = _EXPORTS.get(name)
    if mod_name is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    return getattr(importlib.import_module(mod_name), name)
