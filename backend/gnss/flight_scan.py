# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Find a drone flight's files in ANY folder layout -- one detector for the whole software.

The user may give the tidy layout Utilities -> Create folder makes
(CORS / GEOTAG / IMAGES / IMU / PPK/BASE / PPK/ROVER) or just a folder with
everything thrown in, in sub-folders with any names. Nothing is moved, copied
or renamed here: every file is recognised by what it IS, not where it sits:

    *.ubx                               drone GNSS log (rover)
    *.clicks.csv / csv with ImageNumber + GPSTime    camera trigger log
    *.jpg / *.jpeg                      photos (the folder holding most of them)
    RINEX observation (read from the header, not the extension):
        made by convbin from a u-blox log / same name as the .ubx -> rover RINEX
        IGS / CORS style name, or in a folder called CORS         -> CORS
        the rest (e.g. RTK receiver_raw_...)                       -> base
    RINEX navigation (.26P .26N .26B .nav .rnx ...)  -> with the base (same name first)
    BaseCoordinates.txt                 base station antenna height / coordinate

When the base cannot be told apart from another station, every candidate is
returned (``base_choices``) so the window can let the user pick.
"""

from __future__ import annotations

import os
import re
from datetime import datetime
from typing import Dict, List, Optional, Tuple

IMAGE_EXTS = (".jpg", ".jpeg")
# Folders that hold results or work files, never inputs.
SKIP_DIRS = {"geotag", "_ppk_work", "__pycache__", "trajectory", "$recycle.bin", "system volume information"}
MAX_FILES = 200000
_IGS_SHORT = re.compile(r"^[a-z0-9]{4}\d{3}[a-z0-9]\.\d{2}[od]$", re.IGNORECASE)        # HALD290E.26o
_IGS_LONG = re.compile(r"^[a-z0-9]{9}_[a-z]_\d{11}_\d{2}[a-z]_\d{2}[a-z]_[a-z]o\.(rnx|crx)", re.IGNORECASE)


def _stem(path: str) -> str:
    """File name without extension and without a Windows copy suffix ("x (1).26O" -> "x")."""
    return re.sub(r"\s*\(\d+\)$", "", os.path.splitext(os.path.basename(path))[0]).strip().lower()


def _skip_dir(name: str) -> bool:
    lower = name.lower()
    return lower.startswith(".") or lower in SKIP_DIRS or lower.endswith("_post") or lower.endswith(" _post")


def walk_files(folder: str) -> List[str]:
    out: List[str] = []
    for root, dirs, files in os.walk(folder):
        dirs[:] = sorted(d for d in dirs if not _skip_dir(d))
        for f in sorted(files):
            out.append(os.path.join(root, f))
            if len(out) >= MAX_FILES:
                return out
    return out


def _rinex_header(path: str, max_lines: int = 300) -> Optional[Dict]:
    """Type and the few header fields that tell stations apart, or None if not RINEX."""
    info: Dict = {"comments": []}
    try:
        with open(path, "r", encoding="latin-1", errors="ignore") as handle:
            for k, line in enumerate(handle):
                if k >= max_lines:
                    break
                label = line[60:].strip()
                if k == 0:
                    if "RINEX VERSION" not in label:
                        return None
                    info["version"] = line[:9].strip()
                    info["type"] = line[20:21].upper()  # O observation, N/G/... navigation
                elif label == "PGM / RUN BY / DATE":
                    info["program"] = line[:20].strip()
                elif label == "COMMENT":
                    info["comments"].append(line[:60].strip())
                elif label == "MARKER NAME":
                    info["marker"] = line[:60].strip()
                elif label == "REC # / TYPE / VERS":
                    info["receiver"] = line[20:40].strip()
                elif label == "ANT # / TYPE":
                    info["antenna"] = line[20:40].strip()
                elif label == "TIME OF FIRST OBS":
                    info["first"] = _hdr_time(line)
                elif label == "TIME OF LAST OBS":
                    info["last"] = _hdr_time(line)
                elif label == "END OF HEADER":
                    break
    except OSError:
        return None
    return info if info.get("type") else None


def _hdr_time(line: str) -> Optional[datetime]:
    try:
        y, mo, d, h, mi = (int(v) for v in line[:30].split()[:5])
        return datetime(y, mo, d, h, mi, int(float(line[30:43])))
    except (ValueError, IndexError):
        return None


def _is_clicks(path: str) -> bool:
    name = os.path.basename(path).lower()
    if name.endswith(".clicks.csv"):
        return True
    if not name.endswith(".csv"):
        return False
    try:
        with open(path, "r", encoding="utf-8-sig", errors="ignore") as handle:
            head = (handle.readline() + handle.readline()).lower().replace(" ", "")
    except OSError:
        return False
    return "imagenumber" in head and "gpstime" in head


def _maybe_rinex(name: str) -> bool:
    lower = name.lower()
    ext = os.path.splitext(lower)[1]
    return (lower.endswith((".obs", ".nav", ".rnx", ".crx")) or (len(ext) == 4 and ext[1:3].isdigit())
            or ext in (".o", ".n", ".p", ".g"))


def _overlaps(info: Dict, start: Optional[datetime], end: Optional[datetime]) -> Optional[bool]:
    if not (start and end and info.get("first") and info.get("last")):
        return None
    return info["first"] <= end and info["last"] >= start


def _ubx_span(obs_infos: List[Tuple[str, Dict]], ubx: Optional[str]) -> Tuple[Optional[datetime], Optional[datetime]]:
    """Flight time from the rover RINEX (when one exists beside the log)."""
    stem = os.path.splitext(os.path.basename(ubx))[0].lower() if ubx else None
    for path, info in obs_infos:
        if stem and os.path.splitext(os.path.basename(path))[0].lower() == stem:
            return info.get("first"), info.get("last")
    return None, None


def scan_folder(folder: str) -> Dict:
    """Every input of one drone flight found inside ``folder`` (any layout)."""
    folder = os.path.abspath(folder)
    files = walk_files(folder)
    ubx = sorted((p for p in files if p.lower().endswith(".ubx")), key=lambda p: -os.path.getsize(p))
    clicks = [p for p in files if p.lower().endswith(".csv") and _is_clicks(p)]
    clicks.sort(key=lambda p: (not p.lower().endswith(".clicks.csv"), -os.path.getsize(p)))
    coords = [p for p in files if os.path.basename(p).lower() == "basecoordinates.txt"]

    # photos: the folder holding the most of them
    by_dir: Dict[str, List[str]] = {}
    for p in files:
        if p.lower().endswith(IMAGE_EXTS):
            by_dir.setdefault(os.path.dirname(p), []).append(p)
    images_dir = max(by_dir, key=lambda d: len(by_dir[d])) if by_dir else None
    other_photo_dirs = [d for d in by_dir if d != images_dir]

    obs: List[Tuple[str, Dict]] = []
    nav: List[str] = []
    for p in files:
        if not _maybe_rinex(os.path.basename(p)):
            continue
        info = _rinex_header(p)
        if not info:
            continue
        if info["type"] == "O":
            obs.append((p, info))
        else:
            nav.append(p)

    ubx_stems = {_stem(u) for u in ubx}
    rover_obs, base_cands, cors = [], [], []
    for p, info in obs:
        stem = _stem(p)
        name = os.path.basename(p)
        in_cors_dir = any(part.lower() == "cors" for part in os.path.relpath(p, folder).split(os.sep)[:-1])
        rel = os.path.relpath(p, folder).lower()
        # The drone's own RINEX: same name as its .ubx, in a ROVER folder, or a convbin
        # conversion with no receiver named (a base / CORS file names its receiver).
        from_ubx = (stem in ubx_stems or "rover" in rel or any(u and u in rel for u in ubx_stems)
                    or (info.get("program", "").upper().startswith("CONVBIN") and not info.get("receiver")
                        and "base" not in rel))
        if from_ubx:
            rover_obs.append(p)
        elif in_cors_dir or _IGS_SHORT.match(name) or _IGS_LONG.match(name):
            cors.append(p)
        else:
            base_cands.append(p)
    start, end = _ubx_span(obs, ubx[0] if ubx else None)
    infos = dict(obs)
    # A base must have logged during the flight (when the flight time is known).
    covering = [p for p in base_cands if _overlaps(infos[p], start, end) is not False]
    base_cands = covering or base_cands
    base_cands.sort(key=lambda p: (not any(k in os.path.relpath(p, folder).lower() for k in ("base", "reach")),
                                   -os.path.getsize(p)))
    ambiguous = len(base_cands) > 1
    if not base_cands and cors:  # only CORS data: the CORS station is the base
        base_cands = list(cors)
        cors = []
    base = base_cands[0] if base_cands else None

    def nav_for(obs_path: Optional[str]) -> List[str]:
        if not obs_path:
            return []
        stem = os.path.splitext(os.path.basename(obs_path))[0].lower()
        same = [n for n in nav if os.path.splitext(os.path.basename(n))[0].lower() == stem]
        near = [n for n in nav if os.path.dirname(n) == os.path.dirname(obs_path) and n not in same]
        return same + near

    rover_stems = {os.path.splitext(os.path.basename(p))[0].lower() for p in rover_obs} | ubx_stems
    base_nav = nav_for(base)
    if not base_nav:  # navigation anywhere that is not the drone's own
        base_nav = [n for n in nav if os.path.splitext(os.path.basename(n))[0].lower() not in rover_stems]
    rover_nav = [n for n in nav if os.path.splitext(os.path.basename(n))[0].lower() in rover_stems]

    warnings: List[str] = []
    ubx_dirs = {os.path.dirname(u) for u in ubx}
    if len(ubx) > 1:
        warnings.append("%d drone logs (.ubx) found%s; the largest is used: %s" % (
            len(ubx), " in different folders -- this may be more than one flight" if len(ubx_dirs) > 1 else "",
            os.path.relpath(ubx[0], folder)))
    if other_photo_dirs:
        warnings.append("Photos are also in %d other folder(s); only %s is used (%d photos)." % (
            len(other_photo_dirs), os.path.relpath(images_dir, folder) or ".", len(by_dir[images_dir])))
    if ambiguous:
        warnings.append("More than one base station file was found -- check that the right one is chosen.")

    def describe(p: str) -> Dict:
        info = infos.get(p, {})
        return {"path": p, "file": os.path.relpath(p, folder), "marker": info.get("marker", ""),
                "receiver": info.get("receiver", ""), "first": str(info.get("first") or ""),
                "last": str(info.get("last") or ""), "size_mb": round(os.path.getsize(p) / 1e6, 1)}

    return {
        "folder": folder,
        "rover_ubx": ubx[0] if ubx else None,
        "rover_obs": rover_obs[0] if rover_obs and not ubx else None,
        "rover_nav": rover_nav,
        "base_obs": base,
        "base_choices": [describe(p) for p in base_cands + [c for c in cors if c not in base_cands]],
        "base_ambiguous": ambiguous,
        "base_nav": base_nav,
        "cors_files": cors,
        "clicks": clicks[0] if clicks else None,
        "base_coordinates_file": coords[0] if coords else None,
        "images_dir": images_dir,
        "images": sorted(by_dir.get(images_dir, [])) if images_dir else [],
        "warnings": warnings,
    }
