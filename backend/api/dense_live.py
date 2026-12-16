# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Live dense cloud for the Process 3D view, while the point cloud is being filtered.

Read only, nothing recomputed. The engine's fusion step (native_engine/fuse.py) already
writes each photo's kept points to <dataset>/native/fuse/<photo>.bin as soon as that photo
is done (x, y, z float32 relative to dense_cfg.json "origin", then r, g, b), and deletes
those files itself when it merges them into the final cloud. This module reads the files
that are complete (fixed-size records, not touched for a moment), takes an even sample of
each, and returns the points in the 3D view's frame (map coordinates minus frame.json
"ref" x, y and "ground", the frame of /api/viewer/*).

The dense-matching step before it only writes per-photo depth maps; turning those into
points would mean recomputing, so no positions are sent for that step.
"""

from __future__ import annotations

import json
import os
import time
from typing import Any, Dict, List, Optional, Sequence

REC_BYTES = 15                 # fuse.REC: 3 x float32 + 3 x uint8
TOTAL_SAMPLE = 200_000         # points sent over the whole step (spread over the photos)
MAX_FILES_PER_CALL = 8
SETTLE_SECONDS = 1.0           # a file not modified for this long has been written completely


def _read_json(path: str) -> Optional[dict]:
    try:
        with open(path, "rb") as fh:
            return json.loads(fh.read())
    except (OSError, ValueError):
        return None


def read(project_path: str, dataset_name: str, seen: Sequence[str] = ()) -> Dict[str, Any]:
    import numpy as np

    from opendm import layout_paths     # new projects: stored_data/, older ones: native/
    work = layout_paths.path(os.path.join(project_path.strip(), dataset_name.strip()), "native")
    fdir = os.path.join(work, "fuse")
    out: Dict[str, Any] = {"ok": True, "available": False, "photos": [], "pending": 0}
    cfg = _read_json(os.path.join(work, "dense_cfg.json"))
    frame = _read_json(os.path.join(work, "frame.json"))
    if not cfg or not frame or not os.path.isdir(fdir):
        return out
    origin = np.array((cfg.get("origin") or [0, 0, 0])[:3], float)
    ref = np.array((frame.get("ref") or [0, 0, 0])[:3], float)
    if frame.get("ground") is not None:     # same frame as /api/viewer/*: map - [ref x, ref y, ground]
        ref[2] = float(frame["ground"])
    shift = origin - ref                    # fuse-relative -> 3D-view frame
    n_photos = max(1, len(cfg.get("size") or {}))
    per_photo = max(1000, TOTAL_SAMPLE // n_photos)

    seen_set = set(seen or ())
    now = time.time()
    ready: List[str] = []
    pending = 0
    try:
        entries = list(os.scandir(fdir))
    except OSError:
        return out
    for e in entries:
        if not e.name.endswith(".bin") or e.name in seen_set:
            continue
        try:
            st = e.stat()
        except OSError:
            continue
        if st.st_size % REC_BYTES or now - st.st_mtime < SETTLE_SECONDS:
            pending += 1
            continue
        ready.append(e.name)
    ready.sort()
    out["available"] = True
    rec = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    for name in ready[:MAX_FILES_PER_CALL]:
        path = os.path.join(fdir, name)
        try:
            n = os.path.getsize(path) // REC_BYTES
            if n:
                mm = np.memmap(path, dtype=rec, mode="r", shape=(n,))
                step = max(1, int(np.ceil(n / per_photo)))
                s = np.array(mm[::step])
                del mm
                xyz = np.stack([s["x"], s["y"], s["z"]], 1).astype(np.float64) + shift
                rgb = np.stack([s["r"], s["g"], s["b"]], 1)
            else:
                xyz = np.zeros((0, 3)); rgb = np.zeros((0, 3), np.uint8)
        except (OSError, ValueError):
            continue            # removed by the engine meanwhile (merge started)
        out["photos"].append({
            "file": name,
            "points": int(n),                    # real kept points of this photo
            "xyz": np.round(xyz, 2).ravel().tolist(),
            "rgb": rgb.astype(int).ravel().tolist(),
        })
    out["pending"] = pending + max(0, len(ready) - MAX_FILES_PER_CALL)
    return out
