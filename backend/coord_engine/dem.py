# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Reference ground elevation at a few photo positions.

Used only as evidence for the height-system check (vertical.py). Sources, in
order:
  1. <dataset>/parallax3d_preview/reference_dem.tif   (the user's own DEM)
  2. backend/data/dem/*.tif                           (a DEM shipped with the app)
  3. Copernicus GLO-30 over HTTPS -- ONLY when the caller passes allow_online
     (nothing is sent anywhere by default; the request is a public tile file).
DEM heights are taken as orthometric (above sea level), true for SRTM,
Copernicus and nearly all national DEMs.
"""

from __future__ import annotations

import glob
import math
import os
from opendm import layout_paths as _lp
from typing import Any, Dict, List, Optional, Sequence, Tuple

_BACKEND = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _sample_raster(path: str, lonlats: Sequence[Tuple[float, float]]) -> Optional[List[Optional[float]]]:
    import rasterio
    from pyproj import Transformer

    with rasterio.open(path) as ds:
        if ds.crs is None:
            return None
        tr = Transformer.from_crs("EPSG:4326", ds.crs, always_xy=True)
        pts = [tr.transform(lon, lat) for lon, lat in lonlats]
        b = ds.bounds
        vals: List[Optional[float]] = []
        nodata = ds.nodata
        for (x, y) in pts:
            if not (b.left <= x <= b.right and b.bottom <= y <= b.top):
                vals.append(None)
                continue
            v = float(next(ds.sample([(x, y)]))[0])
            if not math.isfinite(v) or (nodata is not None and v == nodata) or v < -500 or v > 9000:
                vals.append(None)
            else:
                vals.append(v)
    return vals


def _tile_url(lon: float, lat: float) -> str:
    la, lo = int(math.floor(lat)), int(math.floor(lon))
    ns = "N" if la >= 0 else "S"
    ew = "E" if lo >= 0 else "W"
    name = "Copernicus_DSM_COG_10_%s%02d_00_%s%03d_00_DEM" % (ns, abs(la), ew, abs(lo))
    return "https://copernicus-dem-30m.s3.amazonaws.com/%s/%s.tif" % (name, name)


def ground(root: str, lonlats: Sequence[Tuple[float, float]], allow_online: bool = False) -> Optional[Dict[str, Any]]:
    """{'source', 'values'} with one orthometric ground height (or None) per
    point, or None when no DEM covers at least half of the points."""
    if not lonlats:
        return None
    local = [_lp.find(root, "parallax3d_preview", "reference_dem.tif")]
    local += sorted(glob.glob(os.path.join(_BACKEND, "data", "dem", "*.tif")))
    for path in local:
        if not os.path.isfile(path):
            continue
        try:
            vals = _sample_raster(path, lonlats)
        except Exception:  # noqa: BLE001
            continue
        if vals and sum(v is not None for v in vals) * 2 >= len(vals):
            return {"source": os.path.basename(path), "online": False, "values": vals}
    if allow_online:
        try:
            import rasterio

            url = _tile_url(*lonlats[0])
            with rasterio.Env(GDAL_HTTP_TIMEOUT="8", GDAL_HTTP_CONNECTTIMEOUT="5",
                              CPL_VSIL_CURL_ALLOWED_EXTENSIONS=".tif", GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR"):
                vals = _sample_raster("/vsicurl/" + url, lonlats)
            if vals and sum(v is not None for v in vals) * 2 >= len(vals):
                return {"source": "Copernicus GLO-30", "online": True, "values": vals}
        except Exception:  # noqa: BLE001 - offline is normal
            return None
    return None
