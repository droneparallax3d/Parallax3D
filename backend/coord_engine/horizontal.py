# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Horizontal side: UTM zone of the photos and local projected CRS candidates."""

from __future__ import annotations

import functools
from typing import Any, Dict, List, Optional, Sequence


def utm_zone(lon: float, lat: float) -> Dict[str, Any]:
    """Same rule as native_engine/geo.py utm_epsg (WGS 84 / UTM)."""
    zone = min(max(int((lon + 180) // 6) + 1, 1), 60)
    north = lat >= 0
    return {"zone": zone, "hemisphere": "N" if north else "S", "epsg": (32600 if north else 32700) + zone}


def zone_split(lonlats: Sequence[Sequence[float]]) -> Optional[Dict[str, Any]]:
    """Share of photos per UTM zone. None when all photos are in one zone.
    The solve uses the zone of the mean position, so photos in another zone
    are projected outside their own zone (still valid, with more distortion)."""
    counts: Dict[int, int] = {}
    for lon, lat in lonlats:
        z = utm_zone(lon, lat)["epsg"]
        counts[z] = counts.get(z, 0) + 1
    if len(counts) < 2:
        return None
    total = float(sum(counts.values()))
    zones = [{"epsg": e, "share": round(c / total, 3)} for e, c in sorted(counts.items(), key=lambda kv: -kv[1])]
    return {"zones": zones,
            "note": "The photos cross a UTM zone border. The zone of their mean position is used for the "
                    "whole project; a local projected CRS may suit this area better."}


def _area(aou: Any) -> float:
    west, east = float(aou.west), float(aou.east)
    if east < west:
        east += 360.0
    return max(east - west, 1e-6) * max(float(aou.north) - float(aou.south), 1e-6)


@functools.lru_cache(maxsize=32)
def _projected(west: float, south: float, east: float, north: float) -> tuple:
    from pyproj.aoi import AreaOfInterest
    from pyproj.database import query_crs_info
    from pyproj.enums import PJType

    infos = query_crs_info(auth_name="EPSG", pj_types=PJType.PROJECTED_CRS,
                           area_of_interest=AreaOfInterest(west, south, east, north),
                           contains=True, allow_deprecated=False)
    rows = []
    for i in infos:
        aou = i.area_of_use
        if aou is None:
            continue
        code = int(i.code) if str(i.code).isdigit() else 0
        if 32601 <= code <= 32660 or 32701 <= code <= 32760:
            continue  # WGS 84 / UTM is the automatic zone already
        low = i.name.lower()
        if "pseudo-mercator" in low or "web mercator" in low or "world" in (aou.name or "").lower():
            continue
        rows.append((_area(aou), code, i.name, aou.name))
    rows.sort()
    return tuple(rows[:8])


def local_candidates(west: float, south: float, east: float, north: float) -> List[Dict[str, Any]]:
    """Projected CRSs of the EPSG database whose area of use contains the whole
    survey, most local first (national grids before regional zones). Nothing is
    hardcoded per country: it is the database's area of use."""
    try:
        rows = _projected(round(west, 3), round(south, 3), round(east, 3), round(north, 3))
    except Exception:  # noqa: BLE001 - suggestions are optional
        return []
    out: List[Dict[str, Any]] = []
    from pyproj import CRS, Transformer

    for _area_size, code, name, area_name in rows[:5]:
        item: Dict[str, Any] = {"epsg": code, "name": name, "area": area_name}
        try:
            crs = CRS.from_epsg(code)
            datum = crs.datum.name if crs.datum else None
            item["datum"] = datum
            item["wgs84_datum"] = bool(datum and "WGS 84" in datum)
            if not item["wgs84_datum"]:
                acc = Transformer.from_crs("EPSG:4326", crs, always_xy=True).accuracy
                item["transform_accuracy_m"] = round(float(acc), 3) if acc is not None and acc >= 0 else None
        except Exception:  # noqa: BLE001
            pass
        out.append(item)
    return out


@functools.lru_cache(maxsize=32)
def _vertical(west: float, south: float, east: float, north: float) -> tuple:
    from pyproj.aoi import AreaOfInterest
    from pyproj.database import query_crs_info
    from pyproj.enums import PJType

    infos = query_crs_info(auth_name="EPSG", pj_types=PJType.VERTICAL_CRS,
                           area_of_interest=AreaOfInterest(west, south, east, north),
                           contains=True, allow_deprecated=False)
    rows = sorted((_area(i.area_of_use), int(i.code) if str(i.code).isdigit() else 0, i.name)
                  for i in infos if i.area_of_use is not None)
    return tuple(rows[:8])


def vertical_candidates(west: float, south: float, east: float, north: float) -> List[Dict[str, Any]]:
    """Vertical CRSs (national height systems, geoid heights) that cover the survey.
    `supported` = the engine can convert it with a geoid grid it ships."""
    try:
        rows = _vertical(round(west, 3), round(south, 3), round(east, 3), round(north, 3))
    except Exception:  # noqa: BLE001
        return []
    out = []
    for _size, code, name in rows[:6]:
        up = name.upper()
        model = "EGM2008" if "EGM2008" in up else ("EGM96" if "EGM96" in up else None)
        out.append({"epsg": code, "name": name, "supported": bool(model), "geoid_model": model})
    return out
