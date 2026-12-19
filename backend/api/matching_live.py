# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Live view of the feature-matching stage (Process screen).

COLMAP writes every matched pair into <dataset>/native/sfm/database.db while the
matcher is still running, so the pairs done so far can be read without touching the
engine. This module only READS that file (read-only connection) and keeps a small
in-memory list of the pairs in the order they first appeared, so the screen can ask
"what is new since I last looked" with a cursor.

Pair kinds (same rule as stats/image_pair_matches.csv):
  failed  no verified matches
  strong  verified / raw match ratio >= 0.9
  weak    anything else with verified matches
"""

from __future__ import annotations

import os
import sqlite3
import threading
from typing import Any, Dict, List, Optional


MAX_CANDIDATES = 6000        # candidate (not yet matched) pairs sent for the dim background lines
_LOCK = threading.Lock()
_CACHE: Dict[str, Dict[str, Any]] = {}
_PAIR_MOD = 2147483647


def _paths(project_path: str, dataset_name: str) -> tuple:
    root = os.path.join(project_path.strip(), dataset_name.strip())
    # new projects keep this in stored_data/sfm, older ones in native/sfm (opendm/layout_paths.py)
    from opendm import layout_paths
    sfm = layout_paths.path(root, "native", "sfm")
    return os.path.join(sfm, "database.db"), os.path.join(sfm, "pairs.txt")


def _candidates(pairs_file: str, index: Dict[str, int]) -> List[List[int]]:
    out: List[List[int]] = []
    total = 0
    try:
        with open(pairs_file, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                parts = line.split()
                if len(parts) < 2:
                    continue
                total += 1
                a, b = index.get(parts[0]), index.get(parts[1])
                if a is not None and b is not None and len(out) < MAX_CANDIDATES:
                    out.append([a, b])
    except OSError:
        pass
    return out if total <= MAX_CANDIDATES else []


def read(project_path: str, dataset_name: str, cursor: int = 0, epoch: int = 0) -> Dict[str, Any]:
    db, pairs_file = _paths(project_path, dataset_name)
    empty = {"ok": True, "available": False, "epoch": epoch, "cursor": 0, "total_pairs": 0, "images": None,
             "candidates": None, "pairs": [], "strong": 0, "weak": 0, "failed": 0, "busy": False}
    if not os.path.isfile(db):
        return empty
    total_pairs = 0
    try:
        with open(pairs_file, encoding="utf-8", errors="replace") as fh:
            total_pairs = sum(1 for line in fh if line.strip())
    except OSError:
        pass
    try:
        con = sqlite3.connect("file:%s?mode=ro" % db.replace("\\", "/"), uri=True, timeout=0.4)
    except sqlite3.Error:
        return dict(empty, available=True, busy=True, total_pairs=total_pairs)
    try:
        ids = con.execute("select image_id, name from images").fetchall()
        raw = dict(con.execute("select pair_id, rows from matches").fetchall())
        ver = con.execute("select pair_id, rows from two_view_geometries").fetchall()
    except sqlite3.Error:
        return dict(empty, available=True, busy=True, total_pairs=total_pairs)   # locked or not created yet
    finally:
        con.close()

    # The GPU matcher fills `matches` pair by pair but only writes `two_view_geometries`
    # once every pair is matched (geometric verification runs at the end). While that
    # table is still empty, follow the raw matches so the live view keeps moving; the
    # colours are then final only after verification (the cache restarts the view then).
    mode = "ver" if ver else "raw"
    src = ver if ver else list(raw.items())
    names = sorted(n for _, n in ids)
    index = {n: i for i, n in enumerate(names)}
    idn = {i: n for i, n in ids}
    with _LOCK:
        c = _CACHE.get(db)
        if c is None or len(src) < len(c["seen"]) or c["names"] != names or c.get("mode") != mode:
            c = {"epoch": (c["epoch"] + 1) if c else 1, "seen": set(), "order": [], "names": names,
                 "counts": {"strong": 0, "weak": 0, "failed": 0}, "cand": None, "mode": mode}
            _CACHE[db] = c
        for pid, nr in src:
            if pid in c["seen"]:
                continue
            i2 = pid % _PAIR_MOD
            i1 = (pid - i2) // _PAIR_MOD
            a, b = idn.get(i1), idn.get(i2)
            if a is None or b is None:
                continue
            nv = int(nr or 0)
            nraw = int(raw.get(pid) or 0)
            if mode == "raw":
                nraw = nv
                kind = "failed" if nv == 0 else "strong"
            else:
                kind = "failed" if nv == 0 else ("strong" if nraw and nv / float(nraw) >= 0.9 else "weak")
            c["seen"].add(pid)
            c["order"].append([index[a], index[b], nv, nraw])
            c["counts"][kind] += 1
        fresh = epoch != c["epoch"]
        start = 0 if fresh else max(0, min(int(cursor), len(c["order"])))
        if c["cand"] is None:
            c["cand"] = _candidates(pairs_file, index)
        return {
            "ok": True, "available": True, "busy": False, "epoch": c["epoch"],
            "cursor": len(c["order"]), "total_pairs": max(total_pairs, len(c["order"])),
            "images": names if fresh else None, "candidates": c["cand"] if fresh else None,
            "pairs": c["order"][start:], "strong": c["counts"]["strong"], "weak": c["counts"]["weak"],
            "failed": c["counts"]["failed"],
        }
