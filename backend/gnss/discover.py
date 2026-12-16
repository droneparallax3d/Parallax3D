# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Discover typical GNSS / image sidecars in a project tree."""

from __future__ import annotations

import os
from typing import Dict, List, Optional

IMAGE_EXTS = {".jpg", ".jpeg", ".tif", ".tiff", ".png"}
OBS_EXTS = {".obs", ".26o", ".25o", ".24o", ".23o", ".o"}
NAV_EXTS = {".nav", ".26n", ".25n", ".24n", ".23n", ".26p", ".25p", ".p", ".26g", ".26l", ".26c", ".26j"}


def _is_obs(name: str) -> bool:
    lower = name.lower()
    if lower.endswith(".obs"):
        return True
    # RINEX 2/3: .YYo (case-insensitive) — Windows often has .26O
    _base, ext = os.path.splitext(lower)
    if len(ext) == 4 and ext[1:3].isdigit() and ext[-1] == "o":
        return True
    return False


def _is_nav(name: str) -> bool:
    lower = name.lower()
    if lower.endswith(".nav"):
        return True
    # .YYp GPS nav, .YYn, plus mixed .YYg/.YYl/.YYc/.YYj etc.
    _base, ext = os.path.splitext(lower)
    if len(ext) == 4 and ext[1:3].isdigit() and ext[-1] in ("n", "p", "g", "l", "c", "h", "q", "j"):
        return True
    return False


def _is_rinex_any(name: str) -> bool:
    """Observation, nav, or broadcast (.YYB) under a base folder."""
    lower = name.lower()
    if _is_obs(name) or _is_nav(name):
        return True
    _base, ext = os.path.splitext(lower)
    if len(ext) == 4 and ext[1:3].isdigit() and ext[-1] in ("b", "o", "p", "n", "g", "l", "c", "j"):
        return True
    return False


def list_rinex_files(folder: str) -> List[str]:
    return list_files_recursive(folder, _is_rinex_any)


def list_files_recursive(root: str, predicate) -> List[str]:
    out: List[str] = []
    if not root or not os.path.isdir(root):
        return out
    for dirpath, _dirnames, filenames in os.walk(root):
        for fn in filenames:
            if predicate(fn):
                out.append(os.path.join(dirpath, fn))
    return sorted(out)


def find_obs_files(folder: str) -> List[str]:
    return list_files_recursive(folder, _is_obs)


def find_nav_files(folder: str) -> List[str]:
    return list_files_recursive(folder, _is_nav)


def find_ubx_files(folder: str) -> List[str]:
    return list_files_recursive(folder, lambda n: n.lower().endswith(".ubx"))


def find_clicks_csv(folder: str) -> List[str]:
    return list_files_recursive(
        folder, lambda n: n.lower().endswith(".clicks.csv") or n.lower().endswith("clicks.csv")
    )


def find_image_folders(root: str) -> List[str]:
    """Folders that look like image stores (Camera Raw, images, DCIM, …)."""
    hits: List[str] = []
    if not root or not os.path.isdir(root):
        return hits
    for dirpath, dirnames, filenames in os.walk(root):
        base = os.path.basename(dirpath).lower()
        imgs = [f for f in filenames if os.path.splitext(f)[1].lower() in IMAGE_EXTS]
        if imgs and (
            base in ("camera raw", "images", "dcim", "jpg", "jpeg")
            or len(imgs) >= 5
            or any(d.lower() == "gps" for d in dirnames)
        ):
            hits.append(dirpath)
    return sorted(set(hits))


def split_rover_base_obs(obs_files: List[str], ubx_files: List[str]):
    """Separate the aircraft's own observation files from base-station ones.

    RINEX conversion keeps the log's name, so <flight>.ubx becomes <flight>.obs.
    Any observation file sharing a stem with a UBX log in the project is
    therefore the rover's; anything else is a base-station candidate. Matching
    on the stem rather than the extension is what makes this reliable -- both
    kinds are ordinary RINEX observation files and look identical otherwise.
    """
    ubx_stems = {
        os.path.splitext(os.path.basename(u))[0].lower() for u in (ubx_files or [])
    }
    rover, base = [], []
    for p in obs_files or []:
        stem = os.path.splitext(os.path.basename(p))[0].lower()
        (rover if stem in ubx_stems else base).append(p)
    return rover, base


def discover_project_files(root: str) -> Dict:
    """Scan a project/mission folder for GNSS + image inputs."""
    root = os.path.abspath(root) if root else ""
    ubx = find_ubx_files(root)
    clicks = find_clicks_csv(root)
    obs = find_obs_files(root)
    nav = find_nav_files(root)
    images = find_image_folders(root)
    rover_obs, base_obs = split_rover_base_obs(obs, ubx)

    # Heuristic folders
    gps_dir = None
    rov_base = None
    cors_base = None
    for dirpath, dirnames, _files in os.walk(root):
        name = os.path.basename(dirpath).lower()
        if name == "gps" and gps_dir is None:
            gps_dir = dirpath
        if name in ("rov_base", "rover_base", "base", "reach") and rov_base is None:
            rov_base = dirpath
        if name in ("soi_base", "cors", "cors_base", "base_cors") and cors_base is None:
            cors_base = dirpath

    return {
        "root": root,
        "gps_dir": gps_dir,
        "rov_base_dir": rov_base,
        "cors_dir": cors_base,
        "ubx_files": ubx,
        "clicks_csv_files": clicks,
        "obs_files": obs,
        # Split so callers never offer the drone's own observation as a base
        # station: converting <flight>.ubx produces <flight>.obs beside it, and
        # an extension-only test cannot tell that apart from a real base file.
        # Pairing a rover against itself yields no usable PPK solution.
        "rover_obs_files": rover_obs,
        "base_obs_files": base_obs,
        "nav_files": nav,
        "rinex_files": list_rinex_files(root),
        "pos_files": list_files_recursive(root, lambda n: n.lower().endswith(".pos")),
        "image_folders": images,
        "image_count_guess": sum(
            len([f for f in os.listdir(d) if os.path.splitext(f)[1].lower() in IMAGE_EXTS])
            for d in images
            if os.path.isdir(d)
        ),
    }


def pick_primary_obs(folder: str) -> Optional[str]:
    files = find_obs_files(folder)
    if not files:
        return None
    # Prefer larger observation files (likely the main OBS)
    files.sort(key=lambda p: os.path.getsize(p), reverse=True)
    return files[0]
