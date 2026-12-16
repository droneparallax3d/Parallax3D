# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Pipeline integration hooks for vendor-neutral Parallax3D workers."""

from __future__ import annotations

import os
import shutil
from typing import Callable, Dict, Optional

from opendm import layout_paths as _lp
from general_engine.runtime import first_gpu_opencl_device
from general_engine.workers.pointcloud_filter import PointCloudFilterOptions, filter_ply


LogFn = Optional[Callable[[str], None]]


def _truthy_env(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in {"1", "true", "yes", "on"}


def _int_env(name: str, default: int) -> int:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        return max(1, int(raw))
    except ValueError:
        return default


def _engine_mode() -> str:
    mode = os.environ.get("PARALLAX3D_GENERAL_ENGINE_MODE", "auto").strip().lower()
    return mode if mode in {"auto", "cpu", "gpu"} else "auto"


def _dataset_root(project_path: str, dataset_name: str) -> str:
    return os.path.join(project_path, dataset_name)


def _first_existing(*paths: str) -> Optional[str]:
    for path in paths:
        if path and os.path.isfile(path):
            return path
    return None


def find_source_ply(project_path: str, dataset_name: str) -> Optional[str]:
    """Find the best dense PLY emitted by the reconstruction pipeline."""
    root = _dataset_root(project_path, dataset_name)
    geo = _lp.find(root, "odm_georeferencing")
    opensfm = _lp.find(root, "opensfm")
    return _first_existing(
        _lp.find(root, "odm_filterpoints", "point_cloud.ply"),
        _lp.find(root, "odm_georeferencing", "odm_georeferenced_model.ply"),
        os.path.join(opensfm, "undistorted", "depthmaps", "merged.ply"),
        os.path.join(opensfm, "undistorted", "openmvs", "scene_dense.ply"),
        os.path.join(root, "odm_openmvs", "scene_dense.ply"),
        os.path.join(opensfm, "reconstruction.ply"),
    )


def preview_cloud_path(project_path: str, dataset_name: str) -> str:
    return _lp.find(_dataset_root(project_path, dataset_name),
                    "parallax3d_preview", "general_engine_point_cloud.ply")


def _same_file(a: str, b: str) -> bool:
    try:
        return os.path.samefile(a, b)
    except OSError:
        return False


def _publish_file(source: Optional[str], destination: str, on_line: LogFn = None) -> Optional[str]:
    """Put ``source`` at ``destination`` (a hard link, or a copy).

    The new file is created under a temporary name first and then swapped in.
    If the old product cannot be replaced -- on Windows, because it is open
    in another program (QGIS, Google Earth, a photo viewer) -- the old file
    used to be kept without a word, so the project folder kept showing the
    previous run's result. That is now reported, and the new file is left
    next to it so the result is never lost.
    """
    if not source or not os.path.isfile(source):
        return None
    os.makedirs(os.path.dirname(destination), exist_ok=True)
    if os.path.exists(destination) and _same_file(source, destination):
        return destination
    tmp = destination + ".publishing"
    try:
        if os.path.exists(tmp):
            os.remove(tmp)
        try:
            os.link(source, tmp)
        except OSError:
            shutil.copy2(source, tmp)
        os.replace(tmp, destination)
        return destination
    except OSError as exc:
        base, ext = os.path.splitext(destination)
        fallback = base + "_new" + ext
        try:
            if os.path.exists(tmp):
                os.replace(tmp, fallback)
            else:
                shutil.copy2(source, fallback)
        except OSError:
            fallback = ""
        if on_line:
            on_line(
                "WARNING: could not update %s (%s). It is probably open in another program, so it still "
                "holds the PREVIOUS result.%s Close it and reprocess, or use the new file."
                % (destination, exc, (" The new result was saved as %s." % fallback) if fallback else "")
            )
        return fallback or None


def _publish_orthophoto_kml(ortho_dir: str, out_dir: str, on_line: LogFn = None) -> Dict[str, Optional[str]]:
    """Publish the orthomosaic's Google Earth files with the product name.

    The KML points to its overlay picture by file name, so the picture is
    published under the matching product name and the KML is rewritten to
    point to it.
    """
    result: Dict[str, Optional[str]] = {}
    result["kmz"] = _publish_file(os.path.join(ortho_dir, "odm_orthophoto.kmz"),
                                  os.path.join(out_dir, "parallax3d_orthomosaic.kmz"), on_line)
    kml_src = os.path.join(ortho_dir, "odm_orthophoto.kml")
    png_src = os.path.join(ortho_dir, "odm_orthophoto_kml.png")
    if os.path.isfile(kml_src) and os.path.isfile(png_src):
        png_dst = _publish_file(png_src, os.path.join(out_dir, "parallax3d_orthomosaic_kml.png"), on_line)
        if png_dst:
            try:
                with open(kml_src, "r", encoding="utf-8") as fh:
                    text = fh.read()
                text = text.replace("odm_orthophoto_kml.png", os.path.basename(png_dst))
                text = text.replace("<name>odm_orthophoto</name>", "<name>parallax3d_orthomosaic</name>")
                kml_dst = os.path.join(out_dir, "parallax3d_orthomosaic.kml")
                tmp = kml_dst + ".publishing"
                with open(tmp, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(text)
                os.replace(tmp, kml_dst)
                result["kml"] = kml_dst
            except OSError as exc:
                if on_line:
                    on_line("WARNING: could not update %s (%s); it may be open in another program."
                            % (os.path.join(out_dir, "parallax3d_orthomosaic.kml"), exc))
        # An overlay picture from an earlier hand-made KML would sit next to
        # the new one, out of date and confusing.
        legacy = os.path.join(out_dir, "parallax3d_orthomosaic_overlay.png")
        if os.path.isfile(legacy):
            try:
                os.remove(legacy)
            except OSError:
                pass
    return result


def publish_parallax_products(project_path: str, dataset_name: str, on_line: LogFn = None) -> Dict[str, object]:
    """Publish user-facing product names under a Parallax3D folder."""
    root = _dataset_root(project_path, dataset_name)
    if _lp.is_new(root):
        # new layout: the finished files already sit in the step folders; no second folder of copies
        return {"ok": True, "output_dir": None, "products": {}, "skipped": "step folders hold the products"}
    out_dir = os.path.join(root, "parallax3d_products")
    geo = os.path.join(root, "odm_georeferencing")
    ortho = os.path.join(root, "odm_orthophoto")
    report = os.path.join(root, "odm_report", "parallax3d_report.pdf")
    ortho_source = _first_existing(
        os.path.join(ortho, "odm_orthophoto.tif"),
        os.path.join(ortho, "odm_orthophoto.png"),
    )
    georef_source = _first_existing(
        os.path.join(geo, "odm_georeferenced_model.laz"),
        os.path.join(geo, "odm_georeferenced_model.las"),
    )
    products = {
        "report": _publish_file(report, os.path.join(out_dir, "parallax3d_report.pdf"), on_line),
        "orthomosaic": _publish_file(
            ortho_source,
            os.path.join(out_dir, "parallax3d_orthomosaic" + (os.path.splitext(ortho_source or ".tif")[1])),
            on_line,
        ),
        "dense_cloud": _publish_file(
            _first_existing(
                preview_cloud_path(project_path, dataset_name),
                find_source_ply(project_path, dataset_name),
                os.path.join(geo, "odm_georeferenced_model.ply"),
            ),
            os.path.join(out_dir, "parallax3d_dense_cloud.ply"),
            on_line,
        ),
        "georeferenced_cloud": _publish_file(
            georef_source,
            os.path.join(out_dir, "parallax3d_georeferenced_cloud" + (os.path.splitext(georef_source or ".laz")[1])),
            on_line,
        ),
    }
    for key, value in _publish_orthophoto_kml(ortho, out_dir, on_line).items():
        products["orthomosaic_" + key] = value
    created = {key: value for key, value in products.items() if value}
    if created and on_line:
        on_line(f"Published {len(created)} Parallax3D product(s): {out_dir}")
    return {"ok": True, "output_dir": out_dir, "products": created}


def run_pointcloud_preview_hook(
    project_path: str,
    dataset_name: str,
    on_line: LogFn = None,
) -> Dict[str, object]:
    """
    Build a Parallax3D preview PLY using the general engine.

    The hook runs automatically after a successful reconstruction. OpenCL GPU is
    preferred for Intel/AMD/NVIDIA systems. CPU fallback is opt-in because large
    clouds can be expensive to rewrite after the main pipeline already finished.
    """
    source = find_source_ply(project_path, dataset_name)
    output = preview_cloud_path(project_path, dataset_name)
    if not source:
        message = "General engine skipped: no source PLY was found."
        if on_line:
            on_line(message)
        return {"ok": True, "ran": False, "backend": None, "source": None, "output": output, "message": message}

    mode = _engine_mode()
    gpu = None if mode == "cpu" else first_gpu_opencl_device()
    allow_cpu = _truthy_env("PARALLAX3D_GENERAL_ENGINE_CPU_FALLBACK")
    if gpu is None and not allow_cpu:
        message = (
            "General engine skipped: no OpenCL GPU runtime is available or GPU was not selected. "
            "The original dense PLY remains available."
        )
        if on_line:
            on_line(message)
        return {"ok": True, "ran": False, "backend": None, "source": source, "output": output, "message": message}

    stride = _int_env("PARALLAX3D_GENERAL_ENGINE_STRIDE", 1)
    if on_line:
        if gpu is not None:
            on_line(f"[GENERAL_ENGINE] Using OpenCL GPU: {gpu.name}")
        else:
            on_line("[GENERAL_ENGINE] Using CPU fallback.")
        on_line(f"[GENERAL_ENGINE] Source PLY: {source}")

    result = filter_ply(
        PointCloudFilterOptions(
            input_path=source,
            output_path=output,
            stride=stride,
            prefer_gpu=mode != "cpu",
        )
    )
    message = (
        f"General engine wrote Parallax3D preview cloud: "
        f"{result.output_points:,}/{result.input_points:,} points via {result.backend}."
    )
    if on_line:
        on_line(message)
    data = result.to_dict()
    data.update({"ran": True, "source": source, "output": output})
    return data
