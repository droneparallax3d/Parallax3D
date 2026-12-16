# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Geotag preview / match for the New Project wizard."""

from geotag.service import (  # noqa: F401
    MatchResult,
    match_geotags,
    match_geotags_by_order,
    preview_geotag,
    scan_image,
    scan_images,
)
