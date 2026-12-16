# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D reconstruction algorithms.

Edit here for mapping quality — not the UI / API:

- ``algo/3d/`` — sparse SfM, dense cloud, mesh, texture, georef
- ``algo/2d/`` — DSM/DTM and orthophoto

Folder names ``2d`` / ``3d`` are loaded with importlib (digits are not
valid in ``from algo.2d`` syntax). Prefer:

    import importlib
    dem = importlib.import_module("algo.2d.dem")
"""

from __future__ import annotations

import importlib
from types import ModuleType


def load(name: str) -> ModuleType:
    """Load ``algo.2d.*`` or ``algo.3d.*`` by dotted name after ``algo.``."""
    if not name.startswith("algo."):
        name = "algo." + name
    return importlib.import_module(name)
