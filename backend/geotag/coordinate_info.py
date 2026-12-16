# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Coordinate summary of a project's photos for the Images screen: where the EXIF
GPS puts them (WGS 84), the UTM zone the processing will use, and what the photos
themselves say about their altitude (ellipsoidal or above sea level).

Nothing here guesses silently: the height system is only suggested when the
photos carry evidence for it, and the evidence is returned as text.

The project's map coordinate system can be fixed by the user
(parallax3d_preview/project_crs.json, read by the native engine); without that
file the engine uses the UTM zone of the photos' mean position -- the same rule
as `auto_zone` below.
"""
from __future__ import annotations

import json
import os
from opendm import layout_paths as _lp
import statistics
import time
from typing import Any, Dict, List, Optional, Sequence

CRS_FILE = os.path.join("parallax3d_preview", "project_crs.json")
SAMPLE = 300


def auto_zone(lon: float, lat: float) -> Dict[str, Any]:
    """UTM zone of the photos' mean position (native engine rule: geo.utm_epsg)."""
    zone = int((lon + 180) // 6) + 1
    zone = min(max(zone, 1), 60)
    hemisphere = "N" if lat >= 0 else "S"
    return {"zone": zone, "hemisphere": hemisphere, "epsg": (32600 if hemisphere == "N" else 32700) + zone}


def read_crs(root: str) -> Optional[Dict[str, Any]]:
    try:
        with open(_lp.find(root, CRS_FILE), "r", encoding="utf-8") as handle:
            data = json.load(handle) or {}
        epsg = int(data.get("epsg"))
        if 32601 <= epsg <= 32660 or 32701 <= epsg <= 32760:
            return {"epsg": epsg, "zone": epsg % 100, "hemisphere": "N" if epsg < 32700 else "S",
                    "updated_at": data.get("updated_at")}
    except (OSError, ValueError, TypeError):
        pass
    return None


def write_crs(root: str, epsg: Optional[int]) -> Optional[Dict[str, Any]]:
    """Save the user's UTM zone; None (or the automatic zone, decided by the caller)
    removes the file so the engine goes back to the automatic zone."""
    path = _lp.find(root, CRS_FILE)
    if epsg is None:
        if os.path.exists(path):
            os.remove(path)
        return None
    epsg = int(epsg)
    if not (32601 <= epsg <= 32660 or 32701 <= epsg <= 32760):
        raise ValueError("Only WGS 84 / UTM zones (EPSG 32601-32660, 32701-32760) can be chosen")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump({"epsg": epsg, "source": "user", "updated_at": time.strftime("%Y-%m-%dT%H:%M:%S")}, handle, indent=1)
    os.replace(tmp, path)
    return read_crs(root)


def _head(path: str, size: int = 262144) -> bytes:
    try:
        with open(path, "rb") as handle:
            return handle.read(size)
    except OSError:
        return b""


def _xmp_value(blob: bytes, key: bytes) -> Optional[str]:
    """value of an XMP attribute (key="...") or element (<key>...</key>)"""
    for pat in (key + b'="', key + b"='"):
        i = blob.find(pat)
        if i >= 0:
            j = blob.find(pat[-1:], i + len(pat))
            if j > i:
                return blob[i + len(pat):j].decode("utf-8", "replace").strip()
    i = blob.find(b"<" + key + b">")
    if i >= 0:
        j = blob.find(b"</" + key + b">", i)
        if j > i:
            return blob[i + len(key) + 2:j].decode("utf-8", "replace").strip()
    return None


def _evidence(paths: Sequence[str]) -> Dict[str, Any]:
    """What the photo files say about their GPS datum and altitude."""
    import piexif

    map_datum = None
    parallax = dji = rtk = 0
    for path in paths[:5]:
        try:
            exif = piexif.load(path)
        except Exception:  # noqa: BLE001
            exif = {}
        gps = exif.get("GPS") or {}
        raw = gps.get(piexif.GPSIFD.GPSMapDatum)
        if raw and not map_datum:
            map_datum = (raw.decode("ascii", "replace") if isinstance(raw, bytes) else str(raw)).strip("\x00 ").strip()
        desc = (exif.get("0th") or {}).get(piexif.ImageIFD.ImageDescription) or b""
        if b"Parallax3D" in (desc if isinstance(desc, bytes) else str(desc).encode()):
            parallax += 1
        blob = _head(path)
        if b"drone-dji:" in blob:
            dji += 1
            flag = _xmp_value(blob, b"drone-dji:RtkFlag")
            try:
                if flag is not None and int(float(flag)) >= 34:
                    rtk += 1
            except ValueError:
                pass
    n = min(5, len(paths))
    if parallax and parallax >= n / 2:
        return {"map_datum": map_datum, "source": "parallax3d",
                "suggested": None,
                "note": "Positions were written by Parallax3D geotagging from the PPK solution. Their height "
                        "system is the one chosen in the Geotagging step (PPK output is WGS 84 ellipsoidal)."}
    if dji and dji >= n / 2:
        if rtk:
            return {"map_datum": map_datum, "source": "dji_rtk", "suggested": "ellipsoidal",
                    "note": "DJI photos with an RTK fix (XMP RtkFlag). DJI RTK drones usually write ellipsoidal "
                            "(WGS 84) heights -- check the drone's RTK setting."}
        return {"map_datum": map_datum, "source": "dji", "suggested": "orthometric",
                "note": "DJI photos without an RTK fix. DJI usually writes these altitudes above mean sea level "
                        "(EGM96 geoid) -- check against a known height."}
    return {"map_datum": map_datum, "source": "exif", "suggested": None,
            "note": "The EXIF GPS does not say whether the altitude is ellipsoidal or above sea level. "
                    "Choose the height system your GPS/PPK used."}


def image_coordinate_info(root: str, image_paths: Sequence[str], allow_online_dem: bool = False) -> Dict[str, Any]:
    from geotag.service import scan_images

    paths: List[str] = list(image_paths)
    total = len(paths)
    if total > SAMPLE:
        step = total / float(SAMPLE)
        paths = [paths[int(i * step)] for i in range(SAMPLE)]
    infos = scan_images(paths) if paths else []
    gps = [i for i in infos if getattr(i, "has_gps", False) and i.lat is not None and i.lon is not None]
    out: Dict[str, Any] = {
        "ok": True,
        "image_count": total,
        "sampled": len(paths),
        "with_gps": len(gps),
        "with_altitude": sum(1 for i in gps if i.alt is not None),
        "datum": "WGS 84",
        "map_datum": None,
        "centre": None,
        "altitude": None,
        "auto": None,
        "selected": read_crs(root),
        "height": None,
    }
    if not gps:
        return out
    lat = statistics.fmean(i.lat for i in gps)
    lon = statistics.fmean(i.lon for i in gps)
    out["centre"] = {"lat": lat, "lon": lon}
    out["auto"] = auto_zone(lon, lat)
    alts = [i.alt for i in gps if i.alt is not None]
    if alts:
        out["altitude"] = {"min": min(alts), "median": statistics.median(alts), "max": max(alts)}
    ev = _evidence([i.path for i in gps])
    out["map_datum"] = ev.pop("map_datum")
    if out["map_datum"]:
        md = out["map_datum"].upper().replace("-", "").replace(" ", "")
        out["datum"] = "WGS 84" if md in ("WGS84", "") else out["map_datum"]
    out["height"] = ev
    # Coordinate engine: suggestions only (nothing is saved or applied here); extra key,
    # the fields above are unchanged. A failure here must never break the card.
    try:
        from coord_engine import analyse

        out["engine"] = analyse(root, gps, ev, allow_online_dem=allow_online_dem)
    except Exception as exc:  # noqa: BLE001
        out["engine"] = {"ok": False, "reason": "coordinate engine failed: %s" % exc}
    return out
