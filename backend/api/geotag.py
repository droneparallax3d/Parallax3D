# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compatibility shim — geotag lives in backend/geotag/."""

from geotag.service import *  # noqa: F401,F403
from geotag.service import (  # noqa: F401
    ClickEvent,
    ImageInfo,
    MatchResult,
    TrackPoint,
    apply_geotags,
    find_sidecar_files,
    list_image_paths,
    load_track,
    match_geotags,
    match_geotags_by_order,
    parse_clicks_csv,
    parse_pos_file,
    parse_ubx,
    preview_geotag,
    scan_image,
    scan_images,
    write_exif_gps,
    write_geo_txt,
)
