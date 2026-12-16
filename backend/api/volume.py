# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Volume measurement on the project's elevation raster (Results -> Volume tool).

The user draws a polygon (map coordinates of the raster). Every DEM cell inside it
is compared with a base surface:

  triangulated  a surface through the polygon corners (their DEM heights), like a
                stockpile's natural ground                         (default)
  lowest        a flat plane at the lowest corner height
  average       a flat plane at the average corner height
  custom        a flat plane at the height the user gives

cut  = volume above the base, fill = volume below it, net = cut - fill.
Only real DEM cells are used: NoData cells are skipped and reported as coverage.
Large polygons are read at a coarser grid (averaged) so memory stays bounded on
any machine; the cell size used is returned.
"""

from __future__ import annotations

import math
import os
from typing import Any, Dict, List, Optional, Sequence

import mapping.products as products_mod

# Cells read at once; beyond this the window is read averaged to a coarser grid.
MAX_CELLS = 16_000_000
BASES = ("triangulated", "lowest", "average", "custom")


class VolumeRequestError(Exception):
    """A user-actionable problem (no DEM, bad polygon, ...) -> HTTP 400."""


def _raster(project_path: str, dataset_name: str, source: str) -> tuple:
    products = products_mod.discover_products(project_path.strip(), dataset_name.strip())
    key = (source or "dsm").strip().lower()
    if key == "auto":
        key = "dsm" if products.get("dsm") else ("dtm" if products.get("dtm") else "")
    if key not in ("dsm", "dtm"):
        raise VolumeRequestError("Unknown elevation source '%s' (expected dsm or dtm)." % source)
    path = products.get(key)
    if not path or not os.path.isfile(path):
        raise VolumeRequestError("This project has no %s to measure a volume on." % key.upper())
    return key, path


def measure(
    project_path: str,
    dataset_name: str,
    polygon: Sequence[Sequence[float]],
    source: str = "dsm",
    base: str = "triangulated",
    base_elevation: Optional[float] = None,
) -> Dict[str, Any]:
    import numpy as np
    import rasterio
    from rasterio.features import geometry_mask
    from affine import Affine
    from rasterio.windows import Window, from_bounds
    from shapely.geometry import Polygon, mapping

    base = (base or "triangulated").strip().lower()
    if base not in BASES:
        raise VolumeRequestError("Unknown base surface '%s' (expected %s)." % (base, ", ".join(BASES)))
    if base == "custom" and (base_elevation is None or not math.isfinite(float(base_elevation))):
        raise VolumeRequestError("Enter the base height for a custom base.")

    pts = [(float(p[0]), float(p[1])) for p in polygon if len(p) >= 2]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3:
        raise VolumeRequestError("Draw at least 3 points around the volume.")
    poly = Polygon(pts)
    if not poly.is_valid:
        poly = poly.buffer(0)
    if poly.is_empty or poly.area <= 0:
        raise VolumeRequestError("The polygon has no area (its lines cross or the points are in a line).")

    key, path = _raster(project_path, dataset_name, source)
    with rasterio.open(path) as ds:
        if ds.crs is not None and ds.crs.is_geographic:
            raise VolumeRequestError("The %s is in degrees, not metres; volume needs a projected raster." % key.upper())
        full = Window(0, 0, ds.width, ds.height)
        try:
            win = from_bounds(*poly.bounds, transform=ds.transform).round_offsets(op="floor").round_lengths(op="ceil")
            win = win.intersection(full)
        except Exception:
            raise VolumeRequestError("The polygon is outside the %s." % key.upper())
        if win.width <= 0 or win.height <= 0:
            raise VolumeRequestError("The polygon is outside the %s." % key.upper())

        cells = int(win.width) * int(win.height)
        step = max(1, int(math.ceil(math.sqrt(cells / MAX_CELLS))))
        out_h = max(1, int(math.ceil(win.height / step)))
        out_w = max(1, int(math.ceil(win.width / step)))
        resampling = rasterio.enums.Resampling.average if step > 1 else rasterio.enums.Resampling.nearest
        z = ds.read(1, window=win, out_shape=(out_h, out_w), masked=True, resampling=resampling).astype("float64")
        wt = ds.window_transform(win)
        tr = wt * Affine.scale(win.width / out_w, win.height / out_h)
        cell_area = abs(tr.a * tr.e - tr.b * tr.d)

        inside = geometry_mask([mapping(poly)], out_shape=(out_h, out_w), transform=tr, invert=True)
        zmask = np.ma.getmaskarray(z)
        zdata = np.ma.getdata(z)
        valid = inside & ~zmask & np.isfinite(zdata)
        n_inside = int(inside.sum())
        n_valid = int(valid.sum())
        if n_valid == 0:
            raise VolumeRequestError("No elevation data inside the polygon.")

        # Corner heights for the base, read straight off the full-resolution DEM.
        corner = []
        for x, y in pts:
            r, c = ds.index(x, y)
            if 0 <= r < ds.height and 0 <= c < ds.width:
                v = ds.read(1, window=Window(c, r, 1, 1), masked=True)
                if not np.ma.is_masked(v[0, 0]) and math.isfinite(float(v[0, 0])):
                    corner.append((x, y, float(v[0, 0])))

    rows, cols = np.nonzero(valid)
    zs = zdata[rows, cols]
    note = None
    if base == "custom":
        plane = float(base_elevation)
        bz = np.full(zs.shape, plane)
    else:
        if len(corner) < 3:
            raise VolumeRequestError("Fewer than 3 polygon corners have elevation data; move the corners onto the model or use a custom base.")
        cz = np.array([c[2] for c in corner])
        plane = None
        if base == "lowest":
            plane = float(cz.min())
        elif base == "average":
            plane = float(cz.mean())
        if plane is not None:
            bz = np.full(zs.shape, plane)
        else:
            # Linear surface through the corners (triangulated irregular network).
            xs = tr.c + (cols + 0.5) * tr.a + (rows + 0.5) * tr.b
            ys = tr.f + (cols + 0.5) * tr.d + (rows + 0.5) * tr.e
            bz = None
            try:
                from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator

                cxy = np.array([(c[0], c[1]) for c in corner])
                bz = LinearNDInterpolator(cxy, cz)(xs, ys)
                gap = ~np.isfinite(bz)
                if gap.any():  # cells just outside the corners' hull (non-convex edges)
                    bz[gap] = NearestNDInterpolator(cxy, cz)(xs[gap], ys[gap])
            except Exception:
                bz = None
            if bz is None:
                plane = float(cz.mean())
                bz = np.full(zs.shape, plane)
                note = "The corners are in a line, so the base is flat at their average height."

    d = zs - bz
    cut = float(d[d > 0].sum() * cell_area)
    fill = float(-d[d < 0].sum() * cell_area)
    covered = n_valid * cell_area
    res = abs(tr.a) if tr.b == 0 else math.sqrt(cell_area)
    return {
        "ok": True,
        "source": key.upper(),
        "base": base,
        "base_elevation": plane if base != "triangulated" or note else None,
        "cut_m3": cut,
        "fill_m3": fill,
        "net_m3": cut - fill,
        "area_m2": float(poly.area),
        "covered_area_m2": float(covered),
        "coverage_percent": float(100.0 * n_valid / n_inside) if n_inside else 0.0,
        "cell_size_m": float(res),
        "cells": n_valid,
        "downsampled": step > 1,
        "corners_with_height": len(corner),
        "corner_count": len(pts),
        "min_elevation": float(zs.min()),
        "max_elevation": float(zs.max()),
        "note": note,
    }
