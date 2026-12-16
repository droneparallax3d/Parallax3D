# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Processing-time history for a project, used to estimate how long a run takes.

Every finished run already leaves a real record behind: ODM writes
``benchmark.txt`` at the project root with the wall-clock seconds each stage
took. That file -- not a guess, not a fixed table -- is what this module reads,
so an estimate reflects this machine, this dataset and these settings.
"""

from __future__ import annotations

import os
from opendm import layout_paths as _layout_paths
import re
from typing import Dict, List, Optional

import json

BENCHMARK_NAME = "benchmark.txt"
# ODM writes "opensfm runtime: 400.1 seconds"; the native engine writes "cameras (SfM) runtime: 400.1 s".
_LINE = re.compile(r"^(?P<stage>.+?)\s+runtime:\s*(?P<seconds>[0-9.]+)\s*(?:seconds|s)\b", re.I)

# native engine step name (as written in benchmark.txt) -> the stage name the screens use
NATIVE_STAGE = {
    "cameras (sfm)": "opensfm",
    "dense matching": "openmvs",
    "point cloud fusion": "odm_filterpoints",
    "dsm / dtm": "odm_dem",
    "orthophoto": "odm_orthophoto",
    "point cloud products": "odm_georeferencing",
    "textured mesh": "odm_meshing",   # split into mesh + texturing below
    "contours": "odm_contours",
}
KNOWN_STAGES = {
    "dataset", "split", "merge", "opensfm", "openmvs", "odm_filterpoints", "odm_meshing", "mvs_texturing",
    "odm_georeferencing", "odm_dem", "odm_orthophoto", "odm_contours", "odm_report", "odm_postprocess",
}


def _mesh_split(path: str):
    """Share of the native 'textured mesh' step that was the mesh (the rest is texturing), from mesh_times.json."""
    root = os.path.dirname(path)
    for cand in (_layout_paths.path(root, "native", "mesh_times.json"), os.path.join(root, "mesh_times.json")):
        try:
            with open(cand, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            mesh, tex = float(data.get("odm_meshing") or 0.0), float(data.get("mvs_texturing") or 0.0)
            if mesh + tex > 0:
                return mesh / (mesh + tex)
        except (OSError, ValueError, TypeError):
            continue
    return None


def read_benchmark(path: str) -> Dict[str, float]:
    """Parse one benchmark.txt into {stage: seconds}."""
    stages: Dict[str, float] = {}
    if not path or not os.path.isfile(path):
        return stages
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            for line in handle:
                match = _LINE.match(line.strip())
                if not match:
                    continue
                try:
                    seconds = float(match.group("seconds"))
                except ValueError:
                    continue
                # Stages that did nothing (split/merge on a single-block
                # dataset) report 0 and would drag an average down for no
                # reason -- they cost no time and predict none.
                if seconds <= 0:
                    continue
                raw = match.group("stage").strip().lower()
                name = NATIVE_STAGE.get(raw, raw)
                if name not in KNOWN_STAGES:
                    continue   # e.g. "GCP update": not a pipeline stage, would only distort totals and estimates
                if raw == "textured mesh":
                    share = _mesh_split(path)
                    if share is not None:
                        stages["odm_meshing"] = seconds * share
                        stages["mvs_texturing"] = seconds * (1 - share)
                        continue
                stages[name] = seconds
    except OSError:
        return {}
    return stages


def _candidate_benchmarks(root: str) -> List[str]:
    """This project's own benchmark plus any kept from earlier runs."""
    found: List[str] = []
    current = os.path.join(root, BENCHMARK_NAME)
    if os.path.isfile(current):
        found.append(current)
    try:
        for name in sorted(os.listdir(root)):
            if not name.startswith("_previous_run"):
                continue
            older = os.path.join(root, name, BENCHMARK_NAME)
            if os.path.isfile(older):
                found.append(older)
    except OSError:
        pass
    return found


def stage_time_history(project_path: str, dataset_name: str) -> Dict:
    """Average per-stage seconds across every run recorded for this project.

    Returns runs=0 and no stages when the project has never completed a run;
    callers should present that as "not known yet" rather than inventing a
    number, since nothing here has been measured on this machine.
    """
    root = os.path.join(project_path or "", dataset_name or "")
    files = _candidate_benchmarks(root)

    totals: Dict[str, float] = {}
    counts: Dict[str, int] = {}
    per_run_totals: List[float] = []

    for path in files:
        stages = read_benchmark(path)
        if not stages:
            continue
        per_run_totals.append(sum(stages.values()))
        for stage, seconds in stages.items():
            totals[stage] = totals.get(stage, 0.0) + seconds
            counts[stage] = counts.get(stage, 0) + 1

    averaged = {stage: totals[stage] / counts[stage] for stage in totals}
    return {
        "ok": True,
        "project_path": project_path,
        "dataset_name": dataset_name,
        "runs": len(per_run_totals),
        "stages": {k: round(v, 3) for k, v in averaged.items()},
        "total_seconds": round(sum(averaged.values()), 3),
        "last_run_total_seconds": round(per_run_totals[0], 3) if per_run_totals else None,
        "source": "measured" if averaged else "none",
    }
