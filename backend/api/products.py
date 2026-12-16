# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compatibility shim — products live in backend/mapping/products/."""

from mapping.products.scene import *  # noqa: F401,F403
from mapping.products.scene import (  # noqa: F401
    dataset_root,
    discover_products,
    export_sparse_ply,
    get_scene,
    load_camera_path,
    load_geo_txt_path,
    make_ortho_preview,
)
