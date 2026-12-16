# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""analyse(): one result for the Images screen coordinate card (suggestions only)."""

from __future__ import annotations

import os
import statistics
from typing import Any, Dict, List, Optional, Sequence

from . import dem as dem_mod
from . import horizontal, vertical

MAX_SAMPLES = 12
_CONF_RANK = {"high": 3, "medium": 2, "low": 1}


def _spread(items: Sequence[Any], k: int) -> List[Any]:
    if len(items) <= k:
        return list(items)
    step = len(items) / float(k)
    return [items[int(i * step)] for i in range(k)]


def _xmp_number(blob: bytes, key: bytes) -> Optional[float]:
    from geotag.coordinate_info import _xmp_value

    raw = _xmp_value(blob, key)
    try:
        return float(raw) if raw is not None else None
    except ValueError:
        return None


def _undulation(lon: float, lat: float, model: str) -> Optional[float]:
    try:
        from opendm import photo_heights

        got = photo_heights.undulations([(lon, lat)], model)
        return round(got[0], 2) if got else None
    except Exception:  # noqa: BLE001
        return None


def _horizontal(gps: Sequence[Any]) -> Dict[str, Any]:
    lonlats = [(i.lon, i.lat) for i in gps]
    lon = statistics.fmean(p[0] for p in lonlats)
    lat = statistics.fmean(p[1] for p in lonlats)
    pad = 0.0005
    west, east = min(p[0] for p in lonlats) - pad, max(p[0] for p in lonlats) + pad
    south, north = min(p[1] for p in lonlats) - pad, max(p[1] for p in lonlats) + pad
    auto = horizontal.utm_zone(lon, lat)
    return {
        "auto_utm": auto,
        "zone_split": horizontal.zone_split(lonlats),
        "local_candidates": horizontal.local_candidates(west, south, east, north),
        "recommended": {"epsg": auto["epsg"],
                        "reason": "WGS 84 / UTM zone %d%s of the photos' mean position -- the system the "
                                  "processing supports." % (auto["zone"], auto["hemisphere"])},
        "local_supported_by_engine": False,
        "bbox": {"west": round(west, 6), "south": round(south, 6), "east": round(east, 6), "north": round(north, 6)},
    }


def _vertical(root: str, gps: Sequence[Any], ev: Dict[str, Any], bbox: Dict[str, float],
              allow_online_dem: bool) -> Dict[str, Any]:
    lon = statistics.fmean(i.lon for i in gps)
    lat = statistics.fmean(i.lat for i in gps)
    n08, n96 = _undulation(lon, lat, "EGM2008"), _undulation(lon, lat, "EGM96")
    out: Dict[str, Any] = {
        "verdict": None, "confidence": None, "geoid_model": None, "needs_confirmation": True,
        "undulation_m": {"EGM2008": n08, "EGM96": n96}, "checks": [], "reasons": [], "dem": None,
        "vertical_crs_candidates": horizontal.vertical_candidates(bbox["west"], bbox["south"], bbox["east"], bbox["north"]),
    }
    checks: List[Dict[str, Any]] = out["checks"]

    # 1. what the project already knows
    try:
        from opendm import photo_heights

        rec = photo_heights.detect_source(root)
    except Exception:  # noqa: BLE001
        rec = {"known": False}
    if rec.get("known"):
        checks.append({"check": "record", "verdict": rec["system"], "confidence": "high", "detail": rec.get("source")})

    # 2. reference DEM checks
    withalt = [i for i in gps if i.alt is not None]
    samples = _spread(withalt, MAX_SAMPLES)
    if samples and n08 is not None and not rec.get("known"):
        g = dem_mod.ground(root, [(i.lon, i.lat) for i in samples], allow_online=allow_online_dem)
        if g:
            from geotag.coordinate_info import _head

            rows = []
            for i in samples:
                blob = _head(i.path)
                rows.append({"alt": float(i.alt), "rel": _xmp_number(blob, b"drone-dji:RelativeAltitude")})
            out["dem"] = {"source": g["source"], "online": g["online"],
                          "covered": sum(v is not None for v in g["values"]), "of": len(g["values"])}
            for fn in (vertical.takeoff_check, vertical.agl_check):
                r = fn(rows, g["values"], n08)
                if r:
                    checks.append(r)
        else:
            out["dem"] = None
            out["reasons"].append("No reference DEM covers this site, so the ground checks were skipped "
                                  "(put a DEM at <project>/parallax3d_preview/reference_dem.tif to enable them).")

    # 3. vendor hint
    if not rec.get("known") and ev.get("suggested"):
        checks.append({"check": "hint", "verdict": ev["suggested"], "confidence": "low", "detail": ev.get("note"),
                       "source": ev.get("source")})

    # decide: record > takeoff > agl > hint
    for name in ("record", "takeoff", "agl", "hint"):
        pick = next((c for c in checks if c["check"] == name and c.get("verdict")), None)
        if pick:
            out["verdict"], out["confidence"] = pick["verdict"], pick["confidence"]
            out["reasons"].append("%s: %s" % (name, pick.get("detail")))
            others = {c["verdict"] for c in checks if c.get("verdict") and c["check"] != "hint"}
            if len(others) > 1:
                out["confidence"] = "low"
                out["reasons"].append("The checks disagree with each other, so confidence is lowered.")
            break
    else:
        for c in checks:
            if c.get("detail"):
                out["reasons"].append("%s: %s" % (c["check"], c["detail"]))
        if not checks:
            out["reasons"].append(ev.get("note") or "Nothing in the photos or project says which height system is used.")

    if out["verdict"] == "orthometric":
        out["geoid_model"] = (rec.get("geoid_model") if rec.get("known") else None) or \
            ("EGM96" if ev.get("source") in ("dji", "dji_rtk") else "EGM2008")
    out["needs_confirmation"] = out["confidence"] != "high"
    return out


def analyse(root: str, gps: Sequence[Any], ev: Optional[Dict[str, Any]] = None, *,
            allow_online_dem: bool = False) -> Dict[str, Any]:
    """gps: photo infos with .lat .lon .alt .path (only those with GPS).
    ev: coordinate_info._evidence() result (vendor hints), optional."""
    gps = [i for i in gps if i.lat is not None and i.lon is not None]
    if not gps:
        return {"ok": False, "reason": "no photo with GPS"}
    h = _horizontal(gps)
    v = _vertical(root, gps, ev or {}, h["bbox"], allow_online_dem)
    return {"ok": True, "horizontal": h, "vertical": v, "applies_settings": False}
