# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Contours domain service for the local API.

Sits between the HTTP layer (api/server.py) and the generator
(opendm/dem/contours.py): resolves which elevation rasters a dataset actually
has, describes them for the Contours screen, and runs on-demand generation
with the parameters the user chose.

The generator is imported lazily inside each call. It only needs osgeo, but
keeping the import out of module scope means a GDAL problem surfaces as a
clear API error on the one request that needed it, instead of preventing the
whole API server from starting.
"""

from __future__ import annotations

import os
import threading
from typing import Any, Dict, List, Optional

import mapping.products as products_mod


class ContourRequestError(Exception):
    """A problem the user can act on — reported as HTTP 400 with this text."""


# Contour generation is CPU-bound and writes files into the dataset folder.
# One lock per dataset keeps two overlapping Generate presses (or a Generate
# racing the pipeline's own contour step) from writing the same outputs.
_locks: Dict[str, threading.Lock] = {}
_locks_guard = threading.Lock()


def _dataset_lock(root: str) -> threading.Lock:
    key = os.path.normcase(os.path.abspath(root))
    with _locks_guard:
        lock = _locks.get(key)
        if lock is None:
            lock = threading.Lock()
            _locks[key] = lock
        return lock


def _engine():
    try:
        from opendm.dem import contours as contours_engine
    except Exception as exc:  # pragma: no cover - environment specific
        raise ContourRequestError(
            "Contour generation needs GDAL, which could not be loaded in this environment: %s" % exc
        )
    return contours_engine


def _dataset_root(project_path: str, dataset_name: str) -> str:
    root = products_mod.dataset_root(project_path.strip(), dataset_name.strip())
    if not root or not os.path.isdir(root):
        raise ContourRequestError("Project folder not found: %s" % root)
    return root


def list_sources(project_path: str, dataset_name: str) -> Dict[str, Any]:
    """Describe the elevation rasters this project actually produced.

    Returns one entry per existing raster (DTM first, since bare-earth is the
    correct source for topographic contours), each carrying the real stats the
    Contours screen shows and needs to suggest an interval: elevation range,
    CRS, pixel size, NoData coverage. A project with neither raster returns an
    empty list, not an error — the screen shows that state itself.
    """
    engine = _engine()
    root = _dataset_root(project_path, dataset_name)
    products = products_mod.discover_products(project_path.strip(), dataset_name.strip())

    sources: List[Dict[str, Any]] = []
    for key, label in (("dtm", "DTM"), ("dsm", "DSM")):
        path = products.get(key)
        if not path or not os.path.isfile(path):
            continue
        entry: Dict[str, Any] = {"key": key, "label": label, "path": path}
        try:
            info = engine.inspect_raster(path)
            entry.update(
                {
                    "available": True,
                    "width": info["width"],
                    "height": info["height"],
                    "pixel_width": info["pixel_width"],
                    "pixel_height": info["pixel_height"],
                    "nodata": info["nodata"],
                    "valid_percent": info["valid_percent"],
                    "min_elevation": info["min_elevation"],
                    "max_elevation": info["max_elevation"],
                    "mean_elevation": info["mean_elevation"],
                    "std_elevation": info["std_elevation"],
                    "elevation_range": info["elevation_range"],
                    "crs": info["crs"],
                    "extent": info["extent"],
                    "extent_wgs84": info["extent_wgs84"],
                    "suggested_interval": engine.nice_interval(info["elevation_range"])
                    if info["elevation_range"] > 0
                    else None,
                    "file_size_bytes": info["file_size_bytes"],
                    "modified_at": info["modified_at"],
                }
            )
        except Exception as exc:
            # A raster that exists but cannot be read is worth showing as
            # unusable with its real reason, rather than hiding.
            entry.update({"available": False, "error": str(exc)})
        sources.append(entry)

    return {
        "ok": True,
        "dataset_root": root,
        "sources": sources,
        "existing": engine.read_metadata(root),
        "contours_path": products.get("contours"),
    }


def read_metadata(project_path: str, dataset_name: str) -> Optional[Dict[str, Any]]:
    """Metadata sidecar for contours already on disk (None when there are none)."""
    try:
        engine = _engine()
        root = products_mod.dataset_root(project_path.strip(), dataset_name.strip())
    except Exception:
        return None
    if not root or not os.path.isdir(root):
        return None
    return engine.read_metadata(root)


def read_metadata_for_root(root: str) -> Optional[Dict[str, Any]]:
    """Same, for callers that already resolved the dataset root."""
    if not root or not os.path.isdir(root):
        return None
    try:
        engine = _engine()
    except ContourRequestError:
        return None
    return engine.read_metadata(root)


def generate(
    project_path: str,
    dataset_name: str,
    source: str = "auto",
    interval: Optional[float] = None,
    base_elevation: float = 0.0,
    index_interval: Optional[float] = None,
    min_length: Optional[float] = None,
    smoothing: int = 0,
    units: str = "m",
) -> Dict[str, Any]:
    """Run real contour generation for this dataset and return its metadata.

    source: "auto" (DTM if present, else DSM), "dtm", or "dsm".
    interval / index_interval / min_length: None means "let the generator pick
    from this raster's own elevation range" — that is the Automatic mode the
    screen offers, and it is computed per dataset, never a fixed number.
    """
    engine = _engine()
    root = _dataset_root(project_path, dataset_name)
    products = products_mod.discover_products(project_path.strip(), dataset_name.strip())

    requested = (source or "auto").strip().lower()
    if requested not in ("auto", "dtm", "dsm"):
        raise ContourRequestError("Unknown elevation source '%s' (expected auto, dtm or dsm)." % source)

    if requested == "auto":
        chosen_key = "dtm" if products.get("dtm") else ("dsm" if products.get("dsm") else None)
    else:
        chosen_key = requested

    if not chosen_key:
        raise ContourRequestError(
            "This project has no DSM or DTM yet. Run processing with DSM (and ideally DTM) enabled first."
        )

    raster_path = products.get(chosen_key)
    if not raster_path or not os.path.isfile(raster_path):
        raise ContourRequestError(
            "This project has no %s raster (expected odm_dem/%s.tif). "
            "Run processing with %s enabled, or pick the other source."
            % (chosen_key.upper(), chosen_key, chosen_key.upper())
        )

    lock = _dataset_lock(root)
    if not lock.acquire(blocking=False):
        raise ContourRequestError("Contours are already being generated for this project. Wait for that to finish.")
    try:
        try:
            result = engine.generate(
                raster_path,
                root,
                source_label=chosen_key.upper(),
                interval=interval,
                base_elevation=base_elevation,
                index_interval=index_interval,
                min_length=min_length,
                smoothing=smoothing,
                units=units,
            )
        except engine.ContourError as exc:
            raise ContourRequestError(str(exc))
    finally:
        lock.release()

    return {"ok": True, "result": result}


def sample_point_elevation(
    project_path: str,
    dataset_name: str,
    x: float,
    y: float,
    source: str = "auto",
) -> Dict[str, Any]:
    """Real elevation at one projected coordinate, straight off the DEM pixel.

    Backs the Contours map's cursor readout. Returns elevation=None (not an
    error) when the point falls outside the raster or on NoData, so the map can
    simply show nothing there.
    """
    products = products_mod.discover_products(project_path.strip(), dataset_name.strip())
    requested = (source or "auto").strip().lower()
    if requested not in ("auto", "dtm", "dsm"):
        raise ContourRequestError("Unknown elevation source '%s' (expected auto, dtm or dsm)." % source)

    key = requested
    if key == "auto":
        key = "dtm" if products.get("dtm") else ("dsm" if products.get("dsm") else None)
    raster = products.get(key) if key else None
    if not raster or not os.path.isfile(raster):
        raise ContourRequestError("This project has no elevation raster to sample.")

    try:
        elevation = products_mod.sample_elevation(raster, float(x), float(y))
    except Exception as exc:
        raise ContourRequestError("Could not read the elevation raster: %s" % exc)

    return {"ok": True, "elevation": elevation, "source": (key or "").upper(), "x": x, "y": y}
