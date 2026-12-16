# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Mapping products — discover orthophoto / point cloud / scene for viewers."""

from mapping.products.scene import (  # noqa: F401
    DENSE_PREVIEW_MAX_POINTS,
    attach_camera_map_positions,
    compute_dtm_statistics,
    dataset_root,
    describe_dense_preview,
    describe_raster_preview,
    discover_products,
    export_sparse_ply,
    get_scene,
    load_camera_path,
    load_geo_txt_path,
    make_area_preview,
    make_dense_preview_ply,
    make_dsm_preview,
    make_hillshade_preview,
    make_ortho_preview,
    read_contours_stats,
    sample_elevation,
)

__all__ = [
    "DENSE_PREVIEW_MAX_POINTS",
    "attach_camera_map_positions",
    "compute_dtm_statistics",
    "dataset_root",
    "describe_dense_preview",
    "describe_raster_preview",
    "discover_products",
    "export_sparse_ply",
    "get_scene",
    "load_camera_path",
    "load_geo_txt_path",
    "make_area_preview",
    "make_dense_preview_ply",
    "make_dsm_preview",
    "make_hillshade_preview",
    "make_ortho_preview",
    "read_contours_stats",
    "sample_elevation",
]
