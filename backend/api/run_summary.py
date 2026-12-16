# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""What a FINISHED project can still tell us about its own run.

The Results / Outputs panel was reading processing time, completion date and
status out of the live session -- fields that only exist while a run is
happening in this window. Reopening a project that finished yesterday (or in
another session) therefore showed "Unavailable" everywhere, even though every
one of those numbers is sitting in the project's own output files.

Nothing here is estimated. Each field is read from a real artefact of the run
and is simply absent when that artefact was not produced.
"""

from __future__ import annotations

import json
import os
from opendm import layout_paths as _layout_paths
import re
import subprocess
from typing import Dict, List, Optional

from api import timing as timing_mod
from mapping.products.scene import (
    dataset_root,
    discover_products,
    shutil_which_pdal,
)

# Bumped when the cached shape changes, so a stale cache is recomputed rather
# than silently served.
_CACHE_VERSION = 1
_GROUND_CLASS = 2  # ASPRS "Ground"; what ODM's smrf classifier writes.


def _stats_json(root: str) -> Optional[Dict]:
    path = _layout_paths.path(root, "odm_report", "stats.json")
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _human_seconds(seconds: float) -> str:
    seconds = int(round(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return "%02d:%02d:%02d" % (h, m, s)


def _processing_time(root: str, project_path: str, dataset_name: str) -> Dict:
    """Measured wall clock of the run that produced these outputs."""
    stats = _stats_json(root)
    if stats:
        total = (stats.get("odm_processing_statistics") or {}).get("total_time")
        if isinstance(total, (int, float)) and total > 0:
            return {
                "seconds": float(total),
                "human": _human_seconds(float(total)),
                "source": "odm_report/stats.json",
            }

    # No report (a run stopped before odm_report) -- the stage timings written
    # as each stage finished still add up to the real elapsed time.
    history = timing_mod.stage_time_history(project_path, dataset_name)
    total = history.get("last_run_total_seconds") or history.get("total_seconds")
    if isinstance(total, (int, float)) and total > 0:
        return {
            "seconds": float(total),
            "human": _human_seconds(float(total)),
            "source": "benchmark.txt",
        }
    return {"seconds": None, "human": None, "source": None}


def _completed_at(root: str, products: Dict) -> Dict:
    """When the run actually finished: the newest real output it wrote."""
    candidates: List[str] = [
        p for p in products.values() if isinstance(p, str) and os.path.isfile(p)
    ]
    for name in ("benchmark.txt", "log.json"):
        path = os.path.join(root, name)
        if os.path.isfile(path):
            candidates.append(path)

    newest = None
    source = None
    for path in candidates:
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            continue
        if newest is None or mtime > newest:
            newest = mtime
            source = os.path.basename(path)
    return {"epoch": newest, "source": source}


def _mesh_faces(products: Dict) -> Dict:
    """Triangle count, read straight out of the mesh's own PLY header."""
    path = products.get("mesh")
    if not path or not os.path.isfile(path) or not path.lower().endswith(".ply"):
        return {"faces": None, "source": None}
    try:
        with open(path, "rb") as f:
            for _ in range(80):
                line = f.readline().decode("ascii", "ignore").strip()
                if line.startswith("element face"):
                    return {"faces": int(line.split()[-1]), "source": os.path.basename(path)}
                if line == "end_header":
                    break
    except (OSError, ValueError):
        pass
    return {"faces": None, "source": None}


def _classification_cache_path(root: str) -> str:
    return _layout_paths.path(root, "parallax3d_preview", "point_classification.json")


def _classification_counts_pdal(cloud: str, timeout_sec: int) -> Dict[int, int]:
    """Per-class point counts via the PDAL binary the pipeline ships."""
    pdal = shutil_which_pdal()
    if not pdal:
        return {}
    try:
        out = subprocess.check_output(
            [pdal, "info", cloud, "--stats", "--enumerate=Classification"],
            text=True,
            errors="replace",
            timeout=timeout_sec,
        )
        data = json.loads(out)
    except Exception:
        return {}

    counts: Dict[int, int] = {}
    for stat_entry in (data.get("stats", {}) or {}).get("statistic", []) or []:
        if str(stat_entry.get("name", "")).lower() != "classification":
            continue
        # PDAL reports enumerated values as "<value>/<count>" strings.
        for item in stat_entry.get("counts", []) or []:
            try:
                value, count = str(item).split("/")
                counts[int(float(value))] = int(float(count))
            except (TypeError, ValueError):
                continue
    return counts


def _classification_counts_laspy(cloud: str) -> Dict[int, int]:
    """Same counts read directly from the LAZ, chunked so a ten-million-point
    cloud never has to be held in memory at once."""
    try:
        import laspy
    except ImportError:
        return {}
    counts: Dict[int, int] = {}
    try:
        with laspy.open(cloud) as reader:
            for chunk in reader.chunk_iterator(2_000_000):
                classification = getattr(chunk, "classification", None)
                if classification is None:
                    return {}
                for value, count in zip(*_unique_counts(classification)):
                    counts[int(value)] = counts.get(int(value), 0) + int(count)
    except Exception:
        return {}
    return counts


def _unique_counts(values):
    try:
        import numpy as np

        return np.unique(np.asarray(values), return_counts=True)
    except ImportError:
        tally: Dict[int, int] = {}
        for v in values:
            tally[int(v)] = tally.get(int(v), 0) + 1
        return list(tally.keys()), list(tally.values())


def _classification(root: str, products: Dict, timeout_sec: int = 300) -> Dict:
    """Ground / non-ground split of the classified point cloud.

    ODM classifies the georeferenced cloud with smrf and records that it did so
    in odm_georeferencing/pc_classify_done.txt, but it never writes the counts
    anywhere -- they only exist inside the LAZ. Reading them means a full pass
    over ten million points, so the result is cached against the cloud's own
    size and mtime and recomputed only when the cloud itself changes.
    """
    empty = {"ground": None, "non_ground": None, "total": None, "classified": False, "source": None}

    cloud = products.get("point_cloud")
    if not cloud or not os.path.isfile(cloud):
        return empty
    if not cloud.lower().endswith((".laz", ".las")):
        return empty

    try:
        stat = os.stat(cloud)
        key = {"version": _CACHE_VERSION, "size": stat.st_size, "mtime": int(stat.st_mtime)}
    except OSError:
        return empty

    cache_path = _classification_cache_path(root)
    try:
        with open(cache_path, "r", encoding="utf-8") as f:
            cached = json.load(f)
        if cached.get("key") == key:
            return cached.get("value", empty)
    except (OSError, ValueError):
        pass

    counts = _classification_counts_pdal(cloud, timeout_sec)
    if not counts:
        # PDAL is what the pipeline itself uses, but a source checkout may not
        # have built it. laspy reads the same LAZ without it, so the panel does
        # not go blank just because one optional binary is missing.
        counts = _classification_counts_laspy(cloud)
    if not counts:
        return empty

    total = sum(counts.values())
    ground = counts.get(_GROUND_CLASS, 0)
    value = {
        "ground": ground,
        "non_ground": total - ground,
        "total": total,
        "classified": True,
        "source": os.path.basename(cloud),
    }

    try:
        os.makedirs(os.path.dirname(cache_path), exist_ok=True)
        with open(cache_path, "w", encoding="utf-8") as f:
            json.dump({"key": key, "value": value}, f, indent=2)
    except OSError:
        pass

    return value


def run_summary(project_path: str, dataset_name: str) -> Dict:
    """Everything the Results panel needs about an already-finished run."""
    project_path = (project_path or "").strip()
    dataset_name = (dataset_name or "").strip()
    root = dataset_root(project_path, dataset_name)
    products = discover_products(project_path, dataset_name) or {}

    deliverables = [
        products.get(key)
        for key in ("orthophoto", "dsm", "dtm", "point_cloud", "mesh", "textured_model", "contours")
    ]
    has_outputs = any(p and os.path.isfile(p) for p in deliverables)

    return {
        "ok": True,
        "project_path": project_path,
        "dataset_name": dataset_name,
        "has_outputs": has_outputs,
        "status": "completed" if has_outputs else "not_processed",
        "processing_time": _processing_time(root, project_path, dataset_name),
        "completed_at": _completed_at(root, products),
        "mesh": _mesh_faces(products),
        "classification": _classification(root, products),
    }
