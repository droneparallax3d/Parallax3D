# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Inputs of Static processing: what a log is, which navigation files belong to
it, and whether the receiver and the reference station can be solved together.

* A raw u-blox ``.ubx`` log is converted to RINEX 3.04 (``<name>_RINEX_3_04/<name>.<yy>O`` + ``.<yy>P``)
  next to the log, the way standard GNSS software lays it out. A RINEX observation file is used as it is.
* Navigation files are found beside the observation file: first the ones that share its
  name (``HALD290E.26o`` -> ``HALD290E.26n/.26g/.26l/.26c/.26j``), then any RINEX navigation
  file in the folder. Only real RINEX navigation files count -- the receiver's ``.26B`` is a raw SBAS
  message dump and is skipped.

Read-only helpers plus the UBX conversion; nothing here touches the drone / kinematic code.
"""

from __future__ import annotations

import math
import os
import re
from datetime import datetime
from typing import Dict, List, Optional, Tuple

from gnss import antex as antex_mod
from gnss.convert import convert_to_rinex
from gnss.discover import _is_nav, _is_obs
from gnss.drone_ppk import read_rinex_station
from gnss.obs_span import ObsSpanError, observation_span
from gnss.pos_format import ecef_to_llh

RAW_LOG_EXTS = (".ubx", ".rtcm3", ".rtcm", ".rtc")

_SYSTEMS = {"G": "GPS", "R": "GLONASS", "E": "Galileo", "C": "BeiDou", "J": "QZSS", "I": "IRNSS", "S": "SBAS", "M": "Mixed"}
# RINEX 3 / 2 navigation letter -> constellation, used when the header is unreadable.
_EXT_SYSTEM = {"n": "GPS", "g": "GLONASS", "l": "Galileo", "c": "BeiDou", "j": "QZSS", "i": "IRNSS", "h": "SBAS", "p": "Mixed"}


def is_raw_log(path: str) -> bool:
    return os.path.splitext(path or "")[1].lower() in RAW_LOG_EXTS


def para_ppk_stem(receiver_path: str) -> str:
    """Result file name of a receiver log: its own name with the receiver brand
    ("Reach") replaced by "Para-PPK"; other names get a "Para-PPK_" prefix.
    Reach_raw_20261017070040.UBX -> Para-PPK_raw_20261017070040"""
    stem = os.path.splitext(os.path.basename(receiver_path or ""))[0] or "static"
    if re.search(r"reach", stem, flags=re.IGNORECASE):
        return re.sub(r"reach", "Para-PPK", stem, count=1, flags=re.IGNORECASE)
    return "Para-PPK_" + stem


def default_output_dir(receiver_path: str, version: str = "3.04") -> str:
    """Where Static results go by default: beside the receiver's RINEX observation file
    (for a raw log, the RINEX folder it is converted into), as standard GNSS software does."""
    receiver_path = os.path.abspath(receiver_path or "")
    if is_raw_log(receiver_path):
        stem = os.path.splitext(os.path.basename(receiver_path))[0]
        return os.path.join(os.path.dirname(receiver_path), "%s_RINEX_%s" % (stem, version.replace(".", "_")))
    return os.path.dirname(receiver_path)


def time_window(receiver_obs: str, reference_obs: str, start: Optional[str] = None,
                end: Optional[str] = None) -> Tuple[Optional[datetime], Optional[datetime]]:
    """GPST time span both files cover, narrowed by the user's From / To."""
    a, b = _span_of(receiver_obs), _span_of(reference_obs)
    starts = [s["start_dt"] for s in (a, b) if s and s.get("start_dt")]
    ends = [s["end_dt"] for s in (a, b) if s and s.get("end_dt")]
    t0 = max(starts) if starts else None
    t1 = min(ends) if ends else None
    for raw, which in ((start, 0), (end, 1)):
        if not raw:
            continue
        try:
            value = datetime.strptime(str(raw).strip().replace("-", "/").replace("T", " ")[:19], "%Y/%m/%d %H:%M:%S")
        except ValueError:
            continue
        if which == 0:
            t0 = max(t0, value) if t0 else value
        else:
            t1 = min(t1, value) if t1 else value
    return t0, t1


def _rinex_nav_system(path: str) -> Optional[str]:
    """Constellation of a RINEX navigation file from its first header line,
    None when the file is not a RINEX navigation file at all."""
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as handle:
            first = handle.readline()
    except OSError:
        return None
    label = first[60:].strip().upper()
    if not label.startswith("RINEX VERSION / TYPE"):
        return None
    kind = first[20:40].upper()
    if "NAV" not in kind:
        return None
    # RINEX 3: "N: GNSS NAV DATA    G: GPS"; RINEX 2: "N: GPS NAV DATA" / "G: GLONASS NAV DATA".
    letter = first[40:41].strip().upper()
    if letter in _SYSTEMS:
        return _SYSTEMS[letter]
    if "GLONASS" in kind:
        return "GLONASS"
    if "GALILEO" in kind:
        return "Galileo"
    return "GPS"


def _stem(path: str) -> str:
    return os.path.splitext(os.path.basename(path))[0].lower()


def detect_navigation(obs_path: str) -> List[Dict]:
    """Navigation files that belong to ``obs_path`` (same folder), best match first."""
    obs_path = os.path.abspath(obs_path or "")
    folder = os.path.dirname(obs_path)
    if not os.path.isdir(folder):
        return []
    stem = _stem(obs_path)
    found: List[Dict] = []
    for name in sorted(os.listdir(folder)):
        full = os.path.join(folder, name)
        if not os.path.isfile(full) or not _is_nav(name):
            continue
        system = _rinex_nav_system(full)
        if system is None:
            continue
        same = _stem(full) == stem
        found.append({
            "path": full, "name": name, "system": system,
            "match": "same name" if same else "same folder",
            "_rank": 0 if same else 1,
        })
    same_name = [f for f in found if f["_rank"] == 0]
    chosen = same_name or found
    for f in chosen:
        f.pop("_rank", None)
    return chosen


def describe_nav_file(path: str) -> Dict:
    system = _rinex_nav_system(path) or _EXT_SYSTEM.get(os.path.splitext(path)[1][-1:].lower(), "Unknown")
    return {"path": path, "name": os.path.basename(path), "system": system, "match": "added by you"}


def _station(path: str) -> Dict:
    info = read_rinex_station(path)
    xyz = info.get("xyz")
    out: Dict = {"has_position": bool(xyz), "receiver": info.get("receiver") or "", "antenna": info.get("antenna") or "",
                 "marker": info.get("marker") or "", "antenna_height": float((info.get("delta_hen") or (0.0,))[0])}
    try:
        out["calibration"] = antex_mod.describe(out["antenna"])
    except OSError:
        out["calibration"] = None
    if xyz:
        lat, lon, h = ecef_to_llh(*xyz)
        out.update({"lat": lat, "lon": lon, "height": h})
    return out


def _horizontal_m(a: Dict, b: Dict) -> Optional[float]:
    if not (a.get("has_position") and b.get("has_position")):
        return None
    lat = math.radians((a["lat"] + b["lat"]) / 2.0)
    w = 1.0 - 0.00669437999014 * math.sin(lat) ** 2
    m = 6378137.0 * (1.0 - 0.00669437999014) / w ** 1.5
    n = 6378137.0 / math.sqrt(w)
    return math.hypot(math.radians(b["lat"] - a["lat"]) * m, math.radians(b["lon"] - a["lon"]) * n * math.cos(lat))


def _span_of(path: str) -> Optional[Dict]:
    try:
        span = observation_span(path)
    except (ObsSpanError, OSError):
        return None
    start, end = span.get("start"), span.get("end")
    return {
        "start": start.strftime("%Y/%m/%d %H:%M:%S") if start else None,
        "end": end.strftime("%Y/%m/%d %H:%M:%S") if end else None,
        "start_dt": start, "end_dt": end,
        "duration_sec": round((end - start).total_seconds(), 1) if start and end else None,
    }


def _clean_span(span: Optional[Dict]) -> Optional[Dict]:
    if not span:
        return None
    return {k: v for k, v in span.items() if not k.endswith("_dt")}


def convert_raw_log(log_path: str, version: str = "3.04") -> Dict:
    """Raw log -> RINEX in ``<log folder>/<name>_RINEX_<version>/`` named ``<name>.<yy>O`` / ``.<yy>P``.
    An up-to-date earlier conversion is reused."""
    log_path = os.path.abspath(log_path)
    stem = os.path.splitext(os.path.basename(log_path))[0]
    out_dir = os.path.join(os.path.dirname(log_path), "%s_RINEX_%s" % (stem, version.replace(".", "_")))
    span = _span_of(log_path)
    year = (span["start_dt"].year if span and span.get("start_dt") else datetime.utcnow().year) % 100
    obs_final = os.path.join(out_dir, "%s.%02dO" % (stem, year))
    nav_final = os.path.join(out_dir, "%s.%02dP" % (stem, year))
    if (os.path.isfile(obs_final) and os.path.getsize(obs_final) > 64 and os.path.isfile(nav_final)
            and os.path.getmtime(obs_final) >= os.path.getmtime(log_path)):
        return {"obs_file": obs_final, "nav_files": [nav_final], "output_dir": out_dir, "cached": True}
    result = convert_to_rinex(log_path, output_dir=out_dir, version=version, create_obs=True, create_nav=True)
    obs_tmp = result["obs_file"]
    os.replace(obs_tmp, obs_final)
    navs: List[str] = []
    for i, nav in enumerate(result.get("nav_files") or []):
        dest = nav_final if i == 0 else os.path.join(out_dir, "%s.%02d%s" % (stem, year, "NGLCJ"[(i - 1) % 5]))
        os.replace(nav, dest)
        navs.append(dest)
    return {"obs_file": obs_final, "nav_files": navs, "output_dir": out_dir, "cached": False,
            "log": result.get("log", "")[-600:]}


def inspect_receiver(path: str, convert: bool = False) -> Dict:
    """The receiver whose position is wanted: raw log or RINEX observation."""
    path = os.path.abspath(path or "")
    if not os.path.isfile(path):
        raise FileNotFoundError("File not found: %s" % path)
    raw = is_raw_log(path)
    info: Dict = {"path": path, "name": os.path.basename(path), "kind": "ubx" if raw else "rinex",
                  "size_mb": round(os.path.getsize(path) / 1048576.0, 1), "obs_file": None, "converted": False,
                  "navigation": []}
    span = _span_of(path)
    info["span"] = _clean_span(span)
    if raw:
        if convert:
            conv = convert_raw_log(path)
            info.update(obs_file=conv["obs_file"], converted=True, convert_cached=conv.get("cached", False),
                        converted_dir=conv["output_dir"])
            info["navigation"] = [describe_nav_file(p) | {"match": "from the log"} for p in conv["nav_files"]]
            info["station"] = _station(conv["obs_file"])
        else:
            info["station"] = None
    else:
        if not _is_obs(os.path.basename(path)) and not path.lower().endswith((".rnx", ".obs")):
            raise ValueError("%s is not a RINEX observation file or a raw .ubx log." % os.path.basename(path))
        info["obs_file"] = path
        info["station"] = _station(path)
        info["navigation"] = detect_navigation(path)
    return info


def inspect_reference(path: str) -> Dict:
    """The reference station (CORS): RINEX observation + its navigation files."""
    path = os.path.abspath(path or "")
    if not os.path.isfile(path):
        raise FileNotFoundError("File not found: %s" % path)
    if is_raw_log(path):
        raise ValueError("The reference station needs a RINEX observation file (e.g. HALD290E.26o), not a raw log.")
    return {
        "path": path, "name": os.path.basename(path), "kind": "rinex",
        "size_mb": round(os.path.getsize(path) / 1048576.0, 1),
        "span": _clean_span(_span_of(path)), "station": _station(path), "navigation": detect_navigation(path),
    }


def prepare_static_inputs(receiver: Optional[str], reference: Optional[str], nav_files: Optional[List[str]] = None,
                          convert: bool = False, nav_exclude: Optional[List[str]] = None) -> Dict:
    """Everything the Static screen shows before Process: what each file is,
    the navigation set that will be used, the time overlap and the baseline.

    Navigation is taken from the base (reference) station: its files found
    automatically plus the ones added by the user. The receiver's own navigation
    is used only when the base brings none. ``nav_exclude`` are files the user removed."""
    warnings: List[str] = []
    rec = inspect_receiver(receiver, convert=convert) if receiver else None
    ref = inspect_reference(reference) if reference else None
    extra = [describe_nav_file(os.path.abspath(p)) for p in (nav_files or []) if p and os.path.isfile(p)]
    excluded = {os.path.normcase(os.path.abspath(p)) for p in (nav_exclude or []) if p}

    def collect(groups) -> List[Dict]:
        out: List[Dict] = []
        seen = set()
        for group in groups:
            for item in group:
                key = os.path.normcase(item["path"])
                if key not in seen and key not in excluded:
                    seen.add(key)
                    out.append(item)
        return out

    nav = collect([(ref or {}).get("navigation") or [], extra])
    receiver_nav_used = False
    if not nav:
        nav = collect([(rec or {}).get("navigation") or []])
        receiver_nav_used = bool(nav)
        for item in nav:
            item["match"] = "from the receiver"

    overlap = None
    baseline = None
    if rec and ref:
        a, b = (rec.get("span") or {}), (ref.get("span") or {})
        if a.get("start") and b.get("start"):
            fmt = "%Y/%m/%d %H:%M:%S"
            s = max(datetime.strptime(a["start"], fmt), datetime.strptime(b["start"], fmt))
            e = min(datetime.strptime(a["end"], fmt), datetime.strptime(b["end"], fmt))
            secs = (e - s).total_seconds()
            overlap = {"start": s.strftime(fmt), "end": e.strftime(fmt), "seconds": max(secs, 0.0)}
            if secs <= 0:
                warnings.append("The receiver and the base station were not logging at the same time.")
            elif secs < 600:
                warnings.append("Only %.0f minutes overlap: a short occupation may stay float." % (secs / 60.0))
        if rec.get("station") and ref.get("station"):
            baseline = _horizontal_m(rec["station"], ref["station"])
            if baseline is not None and baseline > 30000.0:
                warnings.append("The base station is %.0f km away; accuracy drops beyond about 30 km." % (baseline / 1000.0))
    systems = sorted({n["system"] for n in nav})
    if ref and not nav:
        warnings.append("No navigation file found with the base station. Add one.")
    elif receiver_nav_used:
        warnings.append("No navigation file with the base station: the receiver's own navigation file is used.")
    ready = bool(rec and ref and nav and not (overlap and overlap["seconds"] <= 0))
    return {
        "ok": True, "receiver": rec, "reference": ref, "navigation": nav, "systems": systems,
        "overlap": overlap, "baseline_m": round(baseline, 1) if baseline is not None else None,
        "warnings": warnings, "ready": ready,
        "output_dir": default_output_dir(receiver) if receiver else None,
        "output_name": para_ppk_stem(receiver) if receiver else None,
    }
