# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""3D reconstruction algorithms (sparse → dense → mesh → texture → georef).

Edit files in this folder to improve 3D quality.
"""

from __future__ import annotations

import importlib
from typing import Any

__all__ = [
    "ODMOpenSfMStage",
    "ODMOpenMVSStage",
    "ODMFilterPoints",
    "ODMeshingStage",
    "ODMMvsTexStage",
    "ODMGeoreferencingStage",
]

_EXPORTS = {
    "ODMOpenSfMStage": "algo.3d.opensfm",
    "ODMOpenMVSStage": "algo.3d.openmvs",
    "ODMFilterPoints": "algo.3d.filterpoints",
    "ODMeshingStage": "algo.3d.meshing",
    "ODMMvsTexStage": "algo.3d.texturing",
    "ODMGeoreferencingStage": "algo.3d.georeferencing",
}


def __getattr__(name: str) -> Any:
    mod_name = _EXPORTS.get(name)
    if mod_name is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    return getattr(importlib.import_module(mod_name), name)
