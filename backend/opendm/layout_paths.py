# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Where every output file of a project lives: ONE place that answers it.

Two layouts exist:

* NEW (every project made from Dec 2026): only the four step folders and stored_data
      1. Initial processing/   2. Dense cloud & mesh/   3. DSM & orthomosaic/
      4. Log console/          stored_data/
* LEGACY (older projects): native/, odm_dem/, odm_orthophoto/, opensfm/ ... as before.

Code never builds those paths by hand. It asks for the legacy-style relative path and gets
the real path of the project's own layout:

    layout_paths.path(root, "odm_dem", "dsm.tif")
        new project    -> <root>/3. DSM & orthomosaic/dsm_dtm/dsm.tif
        legacy project -> <root>/odm_dem/dsm.tif

so a legacy project keeps working exactly as it did, and a new project never gets the old folders.
To move a file, change TABLE / FILES / DIRS below; nothing else needs to change.
"""

from __future__ import annotations

import os
from typing import Dict, List, Optional, Tuple

FOLDERS: Dict[str, str] = {
    "initial": "1. Initial processing",
    "dense": "2. Dense cloud & mesh",
    "dsm": "3. DSM & orthomosaic",
    "log": "4. Log console",
    "stored": "stored_data",
}

# where the engine's internal data sits in stored_data (sfm.json, depth/ ... = "native/" before)
APP_DATA = "app_data"      # small json files the screens read (stats.json, residual summaries ...)

# exact legacy file -> (step, path inside the step folder)
FILES: Dict[str, Tuple[str, str]] = {
    "odm_contours.geojson": ("dsm", "contours/contours.geojson"),
    "odm_contours.json": ("stored", APP_DATA + "/contours.json"),
    "benchmark.txt": ("log", "benchmark.txt"),
    "native/run_options.json": ("log", "run_options.json"),
    "native/state.json": ("stored", "state.json"),
    "odm_georeferencing/coords.txt": ("dense", "point_cloud/coords.txt"),
    "odm_georeferencing/gps_residuals.csv": ("initial", "accuracy/gps_residuals.csv"),
    "odm_georeferencing/gcp_residuals.csv": ("initial", "accuracy/gcp_residuals.csv"),
    "parallax3d_project.json": ("stored", APP_DATA + "/project.json"),        # the project marker
    ".p3d_license_meta.json": ("stored", APP_DATA + "/license_meta.json"),
    "odm_report/parallax3d_report.pdf": ("dsm", "report/parallax3d_report.pdf"),
    "odm_report/report.pdf": ("dsm", "report/report.pdf"),
    "parallax3d_preview/general_engine_point_cloud.ply": ("dense", "point_cloud/general_engine_point_cloud.ply"),
    "parallax3d_preview/general_engine_point_cloud.json": ("stored", APP_DATA + "/general_engine_point_cloud.json"),
}

# legacy file-name prefix (inside a folder) -> new prefix, step, sub-folder
#   odm_georeferencing/odm_georeferenced_model.laz -> 2. Dense cloud & mesh/point_cloud/georeferenced_model.laz
PREFIXES: List[Tuple[str, str, str, str]] = [
    ("odm_georeferencing", "odm_georeferenced_model", "georeferenced_model", "dense:point_cloud"),
    ("odm_meshing", "odm_mesh", "mesh", "dense:mesh"),
    ("odm_orthophoto", "odm_orthophoto", "orthophoto", "dsm:orthomosaic"),
]

# legacy folder -> (step, sub-folder inside it) for everything not named above
DIRS: List[Tuple[str, str, str]] = [
    ("odm_dem", "dsm", "dsm_dtm"),
    ("odm_orthophoto", "dsm", "orthomosaic"),
    ("odm_filterpoints", "dense", "point_cloud"),
    ("odm_meshing", "dense", "mesh"),
    ("odm_texturing", "stored", "texturing"),
    ("odm_georeferencing", "stored", APP_DATA),
    ("odm_report", "stored", APP_DATA),
    ("parallax3d_preview", "stored", APP_DATA + "/preview"),     # app settings / caches (was parallax3d_preview/)
    ("opensfm", "stored", "opensfm"),
    ("native", "stored", ""),
]

REPORT_PUBLIC = ("thumb_",)        # odm_report/thumb_*.png are shown in step 3


def _norm(*parts: str) -> str:
    return "/".join(p.strip("/\\").replace("\\", "/") for p in parts if p).strip("/")


def is_new(root: str) -> bool:
    """True for a project that uses the four step folders (no native/, odm_* ...)."""
    stored = os.path.join(root, FOLDERS["stored"])
    # an older project keeps its engine files in native/ and gets hard links of them in stored_data/
    # (output_layout); those links must not turn it into a new-layout project half way
    if os.path.isfile(os.path.join(root, "native", "sfm.json")) or os.path.isfile(os.path.join(root, "native", "state.json")):
        return False
    if os.path.isfile(os.path.join(stored, "sfm.json")) or os.path.isfile(os.path.join(stored, "state.json")):
        return True
    if os.path.isdir(os.path.join(root, "native")):
        return False
    if any(os.path.isdir(os.path.join(root, d)) for d in ("odm_dem", "odm_orthophoto", "opensfm", "odm_report")):
        return False
    return True


def to_new(rel: str) -> Optional[str]:
    """Legacy relative path -> relative path in the new layout (None: it has no place there)."""
    rel = _norm(rel)
    if rel in FILES:
        step, sub = FILES[rel]
        return _norm(FOLDERS[step], sub)
    head, _, tail = rel.partition("/")
    for folder, old, new, where in PREFIXES:
        if head == folder and tail.startswith(old) and "/" not in tail:
            step, sub = where.split(":")
            return _norm(FOLDERS[step], sub, new + tail[len(old):])
    if head == "odm_report" and tail.startswith(REPORT_PUBLIC) and "/" not in tail:
        return _norm(FOLDERS["dsm"], "report", tail)
    for folder, step, sub in DIRS:
        if head == folder:
            return _norm(FOLDERS[step], sub, tail)
    return None


def path(root: str, *rel: str) -> str:
    """Real path of a file/folder for this project (see module doc)."""
    r = _norm(*rel)
    if is_new(root):
        mapped = to_new(r)
        if mapped:
            return os.path.join(root, *mapped.split("/"))
    return os.path.join(root, *r.split("/")) if r else root


def exists(root: str, *rel: str) -> bool:
    return os.path.exists(path(root, *rel))


def find(root: str, *rel: str) -> str:
    """The path to READ: the layout's own path, else (old files left in a changed project) the other one."""
    r = _norm(*rel)
    p = path(root, r)
    if os.path.exists(p):
        return p
    mapped = to_new(r)
    alt = os.path.join(root, *mapped.split("/")) if mapped else None
    legacy = os.path.join(root, *r.split("/")) if r else root
    for cand in (alt, legacy):
        if cand and os.path.exists(cand):
            return cand
    return p


def prepare(root: str, *rel: str) -> str:
    """path() and make sure the folder for a file exists, for writing."""
    p = path(root, *rel)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    return p


def folder(root: str, step: str) -> str:
    return os.path.join(root, FOLDERS[step])
