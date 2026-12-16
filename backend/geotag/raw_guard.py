# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Raw photos are never moved, renamed, changed or deleted by geotagging.

Every geotagging path in Parallax3D writes geotagged COPIES. This module is the
software-wide check of that rule: a snapshot of the raw photo folder(s) is taken
before geotagging and compared after it. If any raw photo is missing, renamed or
its size / modified time changed, the run stops with an error naming the files.
"""

from __future__ import annotations

import os
from typing import Dict, Iterable, List, Sequence

IMAGE_EXTS = (".jpg", ".jpeg", ".tif", ".tiff", ".png", ".dng")


class RawPhotosChanged(RuntimeError):
    pass


def _photos(folder: str) -> Dict[str, tuple]:
    out: Dict[str, tuple] = {}
    if not folder or not os.path.isdir(folder):
        return out
    for name in os.listdir(folder):
        path = os.path.join(folder, name)
        if name.lower().endswith(IMAGE_EXTS) and os.path.isfile(path):
            st = os.stat(path)
            out[name] = (st.st_size, int(st.st_mtime))
    return out


def snapshot(folders: Iterable[str]) -> Dict[str, Dict[str, tuple]]:
    """{folder: {photo name: (size, modified time)}} of the raw photo folders."""
    snap: Dict[str, Dict[str, tuple]] = {}
    for folder in folders:
        if folder:
            folder = os.path.abspath(folder)
            if folder not in snap:
                snap[folder] = _photos(folder)
    return snap


def folders_of(paths: Sequence[str]) -> List[str]:
    return sorted({os.path.dirname(os.path.abspath(p)) for p in paths if p})


def verify(snap: Dict[str, Dict[str, tuple]]) -> Dict:
    """Compare with the snapshot; raise RawPhotosChanged if any raw photo moved / changed."""
    problems: List[str] = []
    total = 0
    for folder, before in snap.items():
        after = _photos(folder)
        total += len(before)
        missing = [n for n in before if n not in after]
        changed = [n for n in before if n in after and after[n] != before[n]]
        if missing:
            problems.append("%d raw photo(s) missing from %s (e.g. %s)" % (len(missing), folder, ", ".join(missing[:3])))
        if changed:
            problems.append("%d raw photo(s) changed in %s (e.g. %s)" % (len(changed), folder, ", ".join(changed[:3])))
    if problems:
        raise RawPhotosChanged("Raw photos were not left as they were: " + "; ".join(problems))
    return {"raw_photos_checked": total, "raw_folders": list(snap), "raw_untouched": True}


def ensure_not_raw(output_dir: str, raw_folders: Iterable[str]) -> None:
    """Geotagged copies must never be written into a raw photo folder."""
    out = os.path.normcase(os.path.abspath(output_dir))
    for folder in raw_folders:
        if folder and os.path.normcase(os.path.abspath(folder)) == out:
            raise ValueError("The results folder is the raw photo folder (%s). Geotagged copies must go to a "
                             "separate folder so the raw photos stay untouched." % folder)
