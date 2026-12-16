# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Coordinate engine: what coordinate system and height system do the photos use?

Run when photos are added (Images screen coordinate card). It only *reads*:
photo EXIF/XMP, the project's saved records, the geoid grids in data/geoid and
(optionally) a reference DEM. It never writes to photos, never changes the
solve, and never saves a setting by itself -- the result is a suggestion with
a confidence and the reasons, and the user confirms it through the existing
project CRS / photo height endpoints.

  horizontal.py  UTM zone (+ zone split warning) and national / local
                 projected CRS candidates from the EPSG database
  vertical.py    ellipsoidal vs orthometric (geoid) from evidence
  dem.py         reference elevation lookup (local raster, or opt-in online)
  engine.py      analyse(): combines the above into one result
"""

from .engine import analyse

__all__ = ["analyse"]
