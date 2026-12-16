# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Where a project's photos live.

Layout (names chosen by the user, Nov 2026):
  <dataset>/All_Geotagged_Images/  the ONE photo folder of a project (Dec 2026): photos are
                                   imported straight into it, no separate Images/ copy
  <dataset>/Images/                older projects: photos imported, not geotagged yet; renamed
                                   to All_Geotagged_Images/ after Parallax3D geotagged them
                                   (renamed in place: no copy, the photos are the
                                   project's own copies, raw photos are never touched)
  <dataset>/images/                older projects: still read as before
Every reader resolves the folder here, so all three layouts keep working.
Light module: no heavy imports, safe from the API, the engine and the ODM stages.
"""

from __future__ import annotations

import json
import os
from typing import Optional, Set, Tuple

GEOTAGGED = "All_Geotagged_Images"
UNTAGGED = "Images"
LEGACY = "images"
NAMES = (GEOTAGGED, UNTAGGED, LEGACY)


def _real_name(root: str, wanted: Tuple[str, ...]) -> Optional[str]:
    """The folder as it is spelled on disk (Windows ignores case: an old
    'images' folder must come back as 'images', not 'Images')."""
    try:
        names = [e for e in os.listdir(root) if os.path.isdir(os.path.join(root, e))]
    except OSError:
        return None
    for want in wanted:
        if want in names:
            return want
    lower = {e.lower(): e for e in names}
    for want in wanted:
        if want.lower() in lower:
            return lower[want.lower()]
    return None


def find_local(root: str) -> Optional[str]:
    """The photo folder INSIDE the project (geotagged first); None when there is none.
    Everything that adds, removes, moves or renames photos works on this one only."""
    name = _real_name(root, NAMES)
    return os.path.join(root, name) if name else None


# Dec 2026: geotagging no longer copies the photos into the project. The project remembers where
# they are (the folder the user picked) and which of them were kept; readers (engine, viewers,
# counts) get that folder, writers never do (they use find_local / local_dir).
_SOURCE_REL = ("parallax3d_preview", "photos_source.json")


def _source_file(root: str, make: bool = False) -> str:
    from opendm import layout_paths
    return layout_paths.prepare(root, *_SOURCE_REL) if make else layout_paths.find(root, *_SOURCE_REL)


def _read_raw(root: str) -> dict:
    try:
        with open(_source_file(root), "r", encoding="utf-8") as fh:
            data = json.load(fh)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_raw(root: str, data: dict) -> str:
    path = _source_file(root, make=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=1)
    os.replace(tmp, path)
    return path


def set_source(root: str, folder: str, names=None) -> str:
    """Project photos stay in `folder`; `names` = the kept photos (None: every photo in it)."""
    data = _read_raw(root)
    data["dir"] = os.path.abspath(folder)
    data["names"] = sorted(set(names)) if names is not None else None
    return _write_raw(root, data)


_PHOTO_EXTS = (".jpg", ".jpeg", ".png", ".tif", ".tiff", ".dng")


def _kept(root: str) -> Tuple[Optional[str], Set[str]]:
    folder, names = source(root)
    if folder is None:
        return None, set()
    if names is None:
        names = {n for n in os.listdir(folder) if n.lower().endswith(_PHOTO_EXTS)}
    return folder, set(names)


def drop_names(root: str, names, record=None) -> int:
    """Take photos out of the project's list (the photo files are never touched).
    `record` (dicts with name/reason/...) is kept so they can be put back."""
    folder, kept = _kept(root)
    if folder is None:
        return 0
    gone = {n for n in names if n in kept}
    data = _read_raw(root)
    data["names"] = sorted(kept - gone)
    if record:
        data.setdefault("excluded", []).extend(record)
    _write_raw(root, data)
    return len(gone)


def excluded_records(root: str) -> list:
    return list(_read_raw(root).get("excluded") or [])


def restore_names(root: str, names=None) -> list:
    """Put excluded photos back in the list (all, or the given names); returns the names."""
    folder, kept = _kept(root)
    if folder is None:
        return []
    data = _read_raw(root)
    left, back = [], []
    for rec in data.get("excluded") or []:
        if names is None or rec.get("name") in names:
            if os.path.isfile(os.path.join(folder, str(rec.get("name")))):
                back.append(str(rec["name"]))
                continue
        left.append(rec)
    data["names"] = sorted(kept | set(back))
    data["excluded"] = left
    _write_raw(root, data)
    return back


def source(root: str) -> Tuple[Optional[str], Optional[Set[str]]]:
    """(folder, kept names or None) of a project whose photos stay where they were; (None, None) otherwise."""
    try:
        with open(_source_file(root), "r", encoding="utf-8") as fh:
            data = json.load(fh) or {}
    except (OSError, ValueError):
        return None, None
    folder = data.get("dir")
    if not folder or not os.path.isdir(folder):
        return None, None
    names = data.get("names")
    return folder, (set(names) if isinstance(names, list) else None)


def allowed_names(root: str) -> Optional[Set[str]]:
    """Only these photos belong to the project (None: all of them). Applies when the photos
    stay in their own folder; a photo folder inside the project is used whole."""
    if find_local(root):
        return None
    return source(root)[1]


def find(root: str) -> Optional[str]:
    """The folder to READ the project's photos from: its own photo folder, else the folder the
    photos stay in; None when there is none."""
    return find_local(root) or source(root)[0]


def images_dir(root: str) -> str:
    """The folder to READ photos from; for a project without any, where new photos would go."""
    return find(root) or os.path.join(root, GEOTAGGED)


def local_dir(root: str) -> str:
    """The folder photos are ADDED to / removed from: always inside the project, never the
    user's own photo folder."""
    return find_local(root) or os.path.join(root, GEOTAGGED)


def is_images_dirname(name: str) -> bool:
    return str(name).lower() in {n.lower() for n in NAMES}


def promote_geotagged(root: str) -> Tuple[Optional[str], Optional[str]]:
    """After geotagging: rename Images/ (or old images/) to All_Geotagged_Images/.

    Returns (photo folder now, None) or (photo folder unchanged, reason). A
    folder that cannot be renamed (e.g. a photo open in another program on
    Windows) stays where it is and keeps working."""
    dst = os.path.join(root, GEOTAGGED)
    if os.path.isdir(dst):
        return dst, None
    name = _real_name(root, (UNTAGGED, LEGACY))
    src = os.path.join(root, name) if name else None
    if src is None:
        return None, "no photo folder in the project"
    try:
        os.rename(src, dst)
    except OSError as exc:
        return src, str(exc)
    return dst, None


def remap(root: str, path: str) -> str:
    """A photo path from before the folder was renamed -> the same photo now."""
    if not path or os.path.isfile(path):
        return path
    cur = find(root)
    if not cur:
        return path
    cand = os.path.join(cur, os.path.basename(path))
    return cand if os.path.isfile(cand) else path


def fresh(path: str) -> str:
    """Any photo or photo-folder path a screen still holds from before the
    rename (.../Images/x.JPG or .../Images) -> where it is now. Paths that
    exist, or are not in a project photo folder, come back unchanged."""
    if not path or os.path.exists(path):
        return path
    norm = os.path.normpath(path)
    if is_images_dirname(os.path.basename(norm)):          # the folder itself
        return find(os.path.dirname(norm)) or path
    folder = os.path.dirname(norm)
    if is_images_dirname(os.path.basename(folder)):        # a photo inside it
        return remap(os.path.dirname(folder), norm)
    return path
