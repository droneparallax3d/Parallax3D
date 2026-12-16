# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Reveal a product in the OS file manager, and package one for download.

The Results / Outputs cards used to send all three buttons through
/api/products/file, which hands the raw file to the system browser. A .laz,
.tif or .obj is not something a browser renders, so every button opened a
blank tab. The two actions that are not "show it inside the app" need the
desktop, not a URL: one asks the file manager to reveal the file where it
actually lives, the other packages it for the user to keep.
"""

from __future__ import annotations

import json
import os
from opendm import layout_paths as _layout_paths
import platform
import subprocess
import time
import zipfile
from typing import Dict, List, Optional

from api import products as products_mod


# Files that belong WITH a deliverable: georeferencing sidecars, projection
# definitions, statistics written beside the raster, and (for meshes) the
# material and texture files without which the model opens untextured.
_SIDECAR_EXTS = {
    ".tfw", ".wld", ".prj", ".aux.xml", ".xml", ".json", ".cpg", ".dbf",
    ".shx", ".qmd", ".ovr", ".msk",
}
_MESH_COMPANION_EXTS = {".mtl", ".png", ".jpg", ".jpeg", ".tif", ".tiff"}


def resolve_product(project_path: str, dataset_name: str, rel: str) -> Optional[str]:
    """Map a card's `rel` to the real file on disk.

    Mirrors /api/products/file so a card's three buttons can never disagree
    about which file they are acting on.
    """
    project_path = (project_path or "").strip()
    dataset_name = (dataset_name or "").strip()
    root = products_mod.dataset_root(project_path, dataset_name)

    rel = (rel or "").replace("\\", "/").lstrip("/")
    if not rel or ".." in rel.split("/"):
        return None

    products = products_mod.discover_products(project_path, dataset_name)
    mapping = {
        "orthophoto": products.get("orthophoto"),
        "point_cloud": products.get("point_cloud"),
        "dense_ply": products.get("dense_ply"),
        "reconstruction": products.get("reconstruction"),
        "dsm": products.get("dsm"),
        "dtm": products.get("dtm"),
        "mesh": products.get("mesh"),
        "textured_model": products.get("textured_model"),
        "contours": products.get("contours"),
        "report": products.get("report"),
    }
    for extra_rel, extra_name in (
        ("contours_gpkg", "odm_contours.gpkg"),
        ("contours_meta", "odm_contours.json"),
    ):
        extra_path = os.path.join(root, extra_name)
        if os.path.isfile(extra_path):
            mapping[extra_rel] = extra_path

    target = mapping.get(rel) or os.path.join(root, rel)
    return target if target and os.path.isfile(target) else None


def reveal_path(path: str) -> Dict:
    """Open the file manager with this file selected.

    Selecting the file rather than just opening the folder is the difference
    between "here is your orthophoto" and "here are forty files, find it".
    """
    if not path or not os.path.exists(path):
        raise FileNotFoundError(path or "(empty path)")

    path = os.path.abspath(path)
    folder = os.path.dirname(path)
    system = platform.system()

    selected = True
    try:
        if system == "Windows":
            # explorer returns a non-zero exit code even when it succeeds, so
            # its status says nothing -- don't check it.
            subprocess.Popen(["explorer", "/select,", path])
        elif system == "Darwin":
            subprocess.Popen(["open", "-R", path])
        else:
            subprocess.Popen(["xdg-open", folder])
            selected = False
    except OSError:
        # No file manager, or it could not be launched. Opening the folder is
        # still better than reporting failure, so fall back before giving up.
        selected = False
        if system == "Windows" and hasattr(os, "startfile"):
            os.startfile(folder)  # type: ignore[attr-defined]
        else:
            raise

    return {"ok": True, "path": path, "folder": folder, "selected": selected}


def downloads_dir() -> str:
    """The user's Downloads folder, created if this machine lacks one."""
    candidate = os.path.join(os.path.expanduser("~"), "Downloads")
    try:
        os.makedirs(candidate, exist_ok=True)
        return candidate
    except OSError:
        return os.path.expanduser("~")


def _companions(main_path: str) -> List[str]:
    """Files that must travel with `main_path` for it to open correctly."""
    folder = os.path.dirname(main_path)
    base = os.path.basename(main_path)
    stem = os.path.splitext(base)[0]
    found: List[str] = []

    try:
        names = os.listdir(folder)
    except OSError:
        return found

    for name in names:
        candidate = os.path.join(folder, name)
        if not os.path.isfile(candidate) or name == base:
            continue
        lower = name.lower()
        # Two shapes only: "dsm.tif" -> "dsm.tif.aux.xml" (appended to the full
        # file name) and "dsm.tif" -> "dsm.tfw" (same stem, sidecar extension).
        # Matching the stem loosely would drag in unrelated neighbours such as
        # "dsm.preview.tif.aux.xml", which belongs to the preview, not to this.
        if lower.startswith(base.lower() + "."):
            if lower.endswith(".aux.xml") or os.path.splitext(lower)[1] in _SIDECAR_EXTS:
                found.append(candidate)
        elif os.path.splitext(lower)[0] == stem.lower():
            if os.path.splitext(lower)[1] in _SIDECAR_EXTS:
                found.append(candidate)

    # A textured mesh is useless without its material and texture files, and
    # those are named by the material, not by the model.
    if os.path.splitext(base)[1].lower() == ".obj":
        for name in names:
            candidate = os.path.join(folder, name)
            if not os.path.isfile(candidate) or candidate in found or name == base:
                continue
            if os.path.splitext(name)[1].lower() in _MESH_COMPANION_EXTS:
                found.append(candidate)

    return sorted(set(found))


def _details_text(project_path: str, dataset_name: str, rel: str,
                  main_path: str, companions: List[str]) -> str:
    root = products_mod.dataset_root(project_path, dataset_name)
    lines: List[str] = []
    add = lines.append

    add("Parallax3D export")
    add("=" * 48)
    add("")
    add("Project        : %s" % dataset_name)
    add("Project folder : %s" % root)
    add("Product        : %s" % rel)
    add("File           : %s" % os.path.basename(main_path))
    add("Source path    : %s" % main_path)
    try:
        add("File size      : %.2f MB" % (os.path.getsize(main_path) / (1024 * 1024)))
        add("File modified  : %s" % time.strftime("%Y-%m-%d %H:%M:%S",
                                                  time.localtime(os.path.getmtime(main_path))))
    except OSError:
        pass
    add("Exported at    : %s" % time.strftime("%Y-%m-%d %H:%M:%S"))
    add("")

    if companions:
        add("Included alongside the main file")
        add("-" * 48)
        for c in companions:
            add("  %s" % os.path.basename(c))
        add("")

    # Everything below is READ from the run's own outputs -- never estimated,
    # and simply omitted when the run did not produce it.
    stats_path = _layout_paths.path(root, "odm_report", "stats.json")
    if os.path.isfile(stats_path):
        try:
            with open(stats_path, "r", encoding="utf-8", errors="replace") as f:
                stats = json.load(f)
            add("Processing results (from odm_report/stats.json)")
            add("-" * 48)
            rec = stats.get("reconstruction_statistics", {}) or {}
            odm = stats.get("odm_processing_statistics", {}) or {}
            proc = stats.get("processing_statistics", {}) or {}
            for label, value in (
                ("Images calibrated", "%s / %s" % (rec.get("reconstructed_shots_count"),
                                                   rec.get("initial_shots_count"))),
                ("Reconstruction components", rec.get("components")),
                ("Sparse points", rec.get("reconstructed_points_count")),
                ("Average track length", rec.get("average_track_length")),
                ("Reprojection error (px)", rec.get("reprojection_error_pixels")),
                ("Average GSD (cm)", odm.get("average_gsd")),
                ("Area covered (m2)", proc.get("area")),
                ("Total processing time", odm.get("total_time_human")),
            ):
                if value not in (None, "None / None"):
                    add("  %-26s %s" % (label, value))
            add("")
        except (OSError, ValueError):
            pass

    gps_summary = _layout_paths.path(root, "odm_georeferencing", "gps_residuals_summary.json")
    if os.path.isfile(gps_summary):
        try:
            with open(gps_summary, "r", encoding="utf-8", errors="replace") as f:
                gps = json.load(f)
            rms = ((gps.get("accepted_images") or {}).get("rms")) or {}
            add("Georeferencing accuracy (from gps_residuals_summary.json)")
            add("-" * 48)
            add("  %-26s %s" % ("GPS accepted", gps.get("gps_accepted")))
            add("  %-26s %s" % ("GPS rejected", gps.get("gps_rejected")))
            for key, label in (("horizontal", "Horizontal RMS (m)"), ("total_3d", "3D RMS (m)")):
                if rms.get(key) is not None:
                    add("  %-26s %s" % (label, rms[key]))
            add("")
        except (OSError, ValueError):
            pass

    proj_txt = _layout_paths.path(root, "odm_georeferencing", "proj.txt")
    if os.path.isfile(proj_txt):
        try:
            with open(proj_txt, "r", encoding="utf-8", errors="replace") as f:
                add("Coordinate reference system (odm_georeferencing/proj.txt)")
                add("-" * 48)
                add("  %s" % f.read().strip())
                add("")
        except OSError:
            pass

    return "\n".join(lines) + "\n"


def export_product(project_path: str, dataset_name: str, rel: str,
                   out_dir: Optional[str] = None) -> Dict:
    """Zip a product with its sidecars and a details file into Downloads."""
    main_path = resolve_product(project_path, dataset_name, rel)
    if not main_path:
        raise FileNotFoundError("Product '%s' has not been produced for this project." % rel)

    companions = _companions(main_path)
    target_dir = out_dir or downloads_dir()
    os.makedirs(target_dir, exist_ok=True)

    stem = "%s_%s_%s" % (
        (dataset_name or "project").strip().replace(" ", "_"),
        rel,
        time.strftime("%Y%m%d_%H%M%S"),
    )
    zip_path = os.path.join(target_dir, stem + ".zip")

    written: List[str] = []
    # Written to a .part first so a half-finished archive is never left
    # sitting in Downloads looking like a finished download.
    partial = zip_path + ".part"
    try:
        with zipfile.ZipFile(partial, "w", zipfile.ZIP_DEFLATED, allowZip64=True) as zf:
            zf.write(main_path, os.path.basename(main_path))
            written.append(os.path.basename(main_path))
            for c in companions:
                zf.write(c, os.path.basename(c))
                written.append(os.path.basename(c))
            zf.writestr(
                "details.txt",
                _details_text(project_path, dataset_name, rel, main_path, companions),
            )
            written.append("details.txt")
        if os.path.exists(zip_path):
            os.remove(zip_path)
        os.replace(partial, zip_path)
    finally:
        if os.path.exists(partial):
            try:
                os.remove(partial)
            except OSError:
                pass

    return {
        "ok": True,
        "zip_path": zip_path,
        "folder": target_dir,
        "file_name": os.path.basename(zip_path),
        "size_bytes": os.path.getsize(zip_path),
        "files": written,
        "source_path": main_path,
    }
