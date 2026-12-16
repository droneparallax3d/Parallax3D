# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Check that SuperBuild tools get a PROJ database they can read.

Imports the venv's osgeo FIRST (that is what the API server does, and it sets
PROJ_LIB to its own older proj.db), then runs `pdal info` through the pipeline's
own opendm.system.run, exactly like the server and pipeline do.

  backend\\venv\\Scripts\\python.exe tools\\check_geo_env.py ^
      <projects folder>\\<dataset>\\odm_georeferencing\\odm_georeferenced_model.laz

PASS = no PROJ database error and an EPSG:4326 bounding box came back.
"""
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "backend"))

from osgeo import gdal  # noqa: E402,F401  (import first on purpose)

print("osgeo GDAL:", gdal.__version__)
print("PROJ_LIB after osgeo import:", os.environ.get("PROJ_LIB"))

from opendm import system  # noqa: E402

laz = sys.argv[1]
out = os.path.join(tempfile.gettempdir(), "parallax3d_check_geo_env.json")
ok = True
try:
    system.run('pdal info "{0}" > "{1}"'.format(laz, out))
except Exception as exc:  # system.run raises on non-zero exit
    print("pdal info failed:", exc)
    ok = False

text = Path(out).read_text(encoding="utf-8", errors="replace") if os.path.isfile(out) else ""
bad = "proj_create_from_database" in text or "LAYOUT.VERSION" in text
has_wgs84 = False
try:
    info = json.loads(text)
    has_wgs84 = "EPSG:4326" in json.dumps(info.get("stats", {}).get("bbox", {}))
except Exception:
    pass
print("EPSG:4326 bbox present:", has_wgs84)
print("RESULT:", "PASS" if ok and has_wgs84 and not bad else "FAIL")
