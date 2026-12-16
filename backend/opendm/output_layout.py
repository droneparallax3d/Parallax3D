# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Project output layout: ONE place that decides which file goes in which folder.

The engine keeps writing where it always did (native/, odm_*, opensfm/ ...), so
nothing that reads those paths changes. After a run, organize() builds four
step folders in the dataset folder and puts every output in its step:

  1. Initial processing/     camera solution, matching, accuracy, inputs
  2. Dense cloud & mesh/     point clouds, mesh, textured model
  3. DSM & orthomosaic/      DSM, DTM, orthomosaic, contours, report
  4. Log console/            the full processing log of every run
  stored_data/               what a GCP change needs so the whole run is not done again

Files are placed as HARD LINKS: the same file under a second name, so no
copy and no extra disk space (like parallax3d_products/). Deleting a file in
a step folder does not delete the engine's file. Only links this module made
(listed in parallax3d_preview/output_layout.json) are ever replaced or removed.
To change the structure, edit FOLDERS / RULES below; nothing else needs to change.
"""

from __future__ import annotations

import glob
import json
import os
import time
from typing import Dict, List, Optional, Tuple

from opendm import layout_paths
from opendm.layout_paths import FOLDERS   # the folder names live next to the path map

# Decided by the user on the "Dhyan Suggested Structure" whiteboard (Dec 2026).
# (step, source relative to the dataset folder (glob allowed), sub-folder in the step folder[, new file name])
# A source ending in "/" takes every file under that folder (keeping its sub-folders).
# PHOTOS is the project's photo folder (All_Geotagged_Images/, Images/ or old images/).
RULES: List[Tuple] = [
    # ---- 1. Initial processing --------------------------------------------------
    ("initial", "geo.txt", "inputs"),
    ("initial", "gcp_list.txt", "inputs"),
    ("initial", "native/sfm/database.db", "matching"),
    ("initial", "native/sfm/pairs.txt", "matching"),
    ("initial", "native/sfm/model/", "matching/model"),
    ("initial", "odm_georeferencing/gcp_residuals.csv", "accuracy"),
    ("initial", "odm_georeferencing/gps_residuals.csv", "accuracy"),
    ("initial", "opensfm/stats/image_pair_matches.csv", "accuracy"),
    ("initial", "opensfm/stats/matchgraph.png", "accuracy"),
    ("initial", "opensfm/stats/overlap.png", "accuracy"),
    ("initial", "opensfm/stats/overlap_diagram_legend.png", "accuracy"),
    ("initial", "opensfm/stats/p3d_initial_positions.png", "accuracy"),
    ("initial", "opensfm/stats/p3d_computed_positions.png", "accuracy"),
    ("initial", "native/sparse.npz", "camera_solution"),
    ("initial", "native/sfm/images/", "working_photos"),
    ("initial", "parallax3d_preview/height_datum.json", "settings"),
    ("initial", "parallax3d_preview/photo_heights.json", "settings"),
    ("initial", "odm_report/parallax3d_report.pdf", ""),
    # ---- 2. Dense cloud & mesh --------------------------------------------------
    ("dense", "odm_georeferencing/odm_georeferenced_model.laz", "point_cloud", "georeferenced_model.laz"),
    ("dense", "odm_filterpoints/point_cloud.ply", "point_cloud"),
    ("dense", "parallax3d_preview/general_engine_point_cloud.ply", "point_cloud"),
    ("dense", "odm_georeferencing/coords.txt", "point_cloud"),
    ("dense", "odm_meshing/odm_mesh.ply", "mesh", "mesh.ply"),
    ("dense", "odm_meshing/odm_mesh.mvs", "mesh", "mesh.mvs"),
    ("dense", "odm_texturing/*textured_model_geo.obj", "textured_model", "textured_model_geo.obj"),
    ("dense", "odm_texturing/*textured_model_geo.mtl", "textured_model"),
    ("dense", "odm_texturing/*textured_model_geo_material*_map_Kd.png", "textured_model"),
    # ---- 3. DSM & orthomosaic ---------------------------------------------------
    ("dsm", "odm_dem/dsm.tif", "dsm_dtm"),
    ("dsm", "odm_dem/dtm.tif", "dsm_dtm"),
    ("dsm", "odm_dem/dem_generation_summary.json", "dsm_dtm"),
    ("dsm", "odm_report/parallax3d_report.pdf", "report"),
    ("dsm", "odm_report/thumb_dsm.png", "report"),
    ("dsm", "odm_report/thumb_dtm.png", "report"),
    ("dsm", "odm_report/thumb_orthophoto.png", "report"),
    ("dsm", "opensfm/stats/dsm.png", "report"),
    ("dsm", "opensfm/stats/dtm.png", "report"),
    ("dsm", "opensfm/stats/dsm_gradient.png", "report"),
    ("dsm", "opensfm/stats/ortho.png", "report"),
    ("dsm", "opensfm/stats/p3d_contours_sample.png", "report"),
    ("dsm", "odm_orthophoto/odm_orthophoto.tif", "orthomosaic", "orthophoto.tif"),
    ("dsm", "odm_orthophoto/odm_orthophoto.kmz", "orthomosaic", "orthophoto.kmz"),
    ("dsm", "odm_contours.geojson", "contours", "contours.geojson"),
    # ---- 4. Log console (+ one log file per run, save_log) ----------------------
    ("log", "benchmark.txt", ""),
    ("log", "native/state.json", ""),
    ("log", "native/run_options.json", ""),
    # ---- stored_data: what a GCP change needs so the run is NOT done again -------
    ("stored", "native/sfm.json", ""),
    ("stored", "native/frame.json", ""),
    ("stored", "native/state.json", ""),
    ("stored", "native/dense_cloud.npz", ""),
    ("stored", "native/surface.npz", ""),
    ("stored", "native/dtm_surface.npy", ""),
    ("stored", "native/dense_cfg.json", ""),
    ("stored", "native/depth/", "depth"),
    ("stored", "native/dense_images_*/", "dense_images"),
    ("stored", "odm_texturing/*.mtl", "texturing"),
    ("stored", "odm_texturing/*_map_Kd.png", "texturing"),
    ("stored", "odm_texturing/offset.txt", "texturing"),
]

MANIFEST = os.path.join("parallax3d_preview", "output_layout.json")          # older projects
MANIFEST_NEW = os.path.join("stored_data", "app_data", "output_layout.json")  # new layout: no parallax3d_preview


def manifest_path(root: str) -> str:
    return os.path.join(root, MANIFEST_NEW if layout_paths.is_new(root) else MANIFEST)

# 1 Dec 2026: the step folders show Parallax3D names; the engine's own files keep theirs.
# (old engine name prefix -> name shown in the step folder). Textured models made before 1 Dec 2026
# keep their old names: their .obj / .mtl point at each other by name.
SHOWN_NAMES: List[Tuple[str, str]] = [
    ("odm_georeferenced_model", "parallax3d_point_cloud"),
    ("odm_orthophoto", "parallax3d_orthomosaic"),
    ("odm_mesh", "parallax3d_mesh"),
    ("odm_contours", "parallax3d_contours"),
]


def shown_name(rel: str) -> str:
    """File name as shown in a step folder."""
    head, base = os.path.split(rel)
    for old, new in SHOWN_NAMES:
        if base.startswith(old):
            return os.path.join(head, new + base[len(old):])
    return rel


def _sources(root: str, pattern: str) -> List[Tuple[str, str]]:
    """(absolute source file, path relative to the matched folder / file name)."""
    out: List[Tuple[str, str]] = []
    if not pattern.startswith("PHOTOS/") and layout_paths.is_new(root):
        # a new project: the engine already wrote there; look where the file really is
        mapped = layout_paths.to_new(pattern.rstrip("/"))
        if mapped:
            pattern = mapped + ("/" if pattern.endswith("/") else "")
    if pattern.startswith("PHOTOS/"):
        from opendm import project_images

        found = project_images.find(root)
        if not found:
            return out
        pattern = os.path.relpath(found, root).replace(os.sep, "/") + "/"
    if pattern.endswith("/"):
        for folder in sorted(glob.glob(os.path.join(root, pattern.rstrip("/")))):
            if not os.path.isdir(folder):
                continue
            for dirpath, _dirs, files in os.walk(folder):
                for name in sorted(files):
                    src = os.path.join(dirpath, name)
                    out.append((src, os.path.relpath(src, folder)))
    else:
        for src in sorted(glob.glob(os.path.join(root, pattern))):
            if os.path.isfile(src):
                out.append((src, shown_name(os.path.basename(src))))
    return out


def plan(root: str) -> List[Dict[str, str]]:
    """Every output that exists now and where it belongs (nothing is written)."""
    rows: List[Dict[str, str]] = []
    seen = set()
    for rule in RULES:
        step, pattern, sub = rule[0], rule[1], rule[2]
        rename = rule[3] if len(rule) > 3 else None
        for src, rel in _sources(root, pattern):
            if rename:
                rel = rename
            dst = os.path.join(root, FOLDERS[step], sub, rel) if sub else os.path.join(root, FOLDERS[step], rel)
            if dst in seen:
                continue
            seen.add(dst)
            rows.append({"step": step, "src": src, "dst": dst})
    return rows


def _same(a: str, b: str) -> bool:
    try:
        return os.path.samefile(a, b)
    except OSError:
        return False


def _read_manifest(root: str) -> List[str]:
    try:
        with open(manifest_path(root), "r", encoding="utf-8") as fh:
            data = json.load(fh) or {}
        return [os.path.join(root, p) for p in data.get("links", [])]
    except (OSError, ValueError, TypeError):
        return []


def _write_manifest(root: str, links: List[str], skipped: List[str]) -> None:
    path = manifest_path(root)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump({"folders": FOLDERS, "updated_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                   "links": sorted(os.path.relpath(p, root) for p in links),
                   "not_linked": sorted(os.path.relpath(p, root) for p in skipped)}, fh, indent=1)
    os.replace(tmp, path)


def organize(root: str, log=None) -> Dict[str, object]:
    """Build / refresh the four step folders with hard links. Never copies,
    never touches the engine's files, removes only links it made earlier."""
    say = log or (lambda msg: None)
    rows = plan(root)
    wanted = {r["dst"] for r in rows}
    linked, kept, skipped = [], 0, []
    for r in rows:
        src, dst = r["src"], r["dst"]
        if os.path.exists(dst) and _same(src, dst):
            linked.append(dst)
            kept += 1
            continue
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        tmp = dst + ".linking"
        try:
            if os.path.exists(tmp):
                os.remove(tmp)
            os.link(src, tmp)
            os.replace(tmp, dst)      # an older link of the last run is swapped for the new file
            linked.append(dst)
        except OSError as exc:
            skipped.append(dst)
            try:
                if os.path.exists(tmp):
                    os.remove(tmp)
            except OSError:
                pass
            say("Output folders: could not link %s (%s)" % (os.path.relpath(src, root), exc))
    # links this module made for files the engine no longer has
    removed = 0
    for old in _read_manifest(root):
        if old not in wanted and os.path.isfile(old):
            try:
                os.remove(old)
                removed += 1
            except OSError:
                pass
    for step in FOLDERS.values():               # drop sub-folders left empty by that
        top = os.path.join(root, step)
        for dirpath, dirs, files in sorted(os.walk(top), key=lambda t: -len(t[0])):
            if dirpath != top and not dirs and not files:
                try:
                    os.rmdir(dirpath)
                except OSError:
                    pass
    _write_manifest(root, linked, skipped)
    say("Output folders: %d files in %s (%d new, %d already there, %d old removed%s)"
        % (len(linked), ", ".join(FOLDERS[k] for k in ("initial", "dense", "dsm", "stored")),
           len(linked) - kept, kept, removed, (", %d could not be linked" % len(skipped)) if skipped else ""))
    return {"ok": True, "linked": len(linked), "new": len(linked) - kept, "removed": removed,
            "not_linked": len(skipped), "folders": {k: os.path.join(root, v) for k, v in FOLDERS.items()}}


def save_log(root: str, lines: List[str], status: str) -> Optional[str]:
    """Everything the log console showed for this run -> 4. Log console/<date time>_<status>.txt.
    One file per run, older runs are kept."""
    if not lines:
        return None
    folder = os.path.join(root, FOLDERS["log"])
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, "%s_%s.txt" % (time.strftime("%Y-%m-%d_%H-%M-%S"), status))
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(str(l) for l in lines))
        fh.write("\n")
    return path


class LiveLog:
    """4. Log console/Log.txt: the current run's console, written line by line while it runs
    (flushed per line, so it can be opened mid-run). Started fresh for each run; the finished
    copy of every run is also kept by save_log(). Never raises: a log that cannot be written
    must not stop processing."""

    NAME = "Log.txt"

    def __init__(self, root: str):
        self.fh = None
        self.path = os.path.join(root, FOLDERS["log"], self.NAME)
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            self.fh = open(self.path, "w", encoding="utf-8", newline="\n")
            self.fh.write("Parallax3D processing log, started %s\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
            self.fh.flush()
        except OSError:
            self.fh = None

    def write(self, line: str) -> None:
        if self.fh is None:
            return
        try:
            self.fh.write(str(line) + "\n")
            self.fh.flush()
        except (OSError, ValueError):
            self.fh = None

    def close(self) -> None:
        if self.fh is not None:
            try:
                self.fh.close()
            except OSError:
                pass
            self.fh = None


if __name__ == "__main__":      # python -m opendm.output_layout <dataset folder> [--plan]
    import sys
    target = os.path.abspath(sys.argv[1])
    if "--plan" in sys.argv:
        for r in plan(target):
            print("%-8s %s -> %s" % (r["step"], os.path.relpath(r["src"], target), os.path.relpath(r["dst"], target)))
    else:
        print(organize(target, log=print))
