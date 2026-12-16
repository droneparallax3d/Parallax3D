# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Drone / kinematic PPK via rnx2rtkp.

Output layout matches standard GNSS software, written to a ``trajectory`` folder beside
the drone log:

    <ubx folder>/trajectory/
        rinex_<stem>/<stem>.obs, <stem>.nav   (from ubx_to_rinex)
        <stem>.pos                             full flown trajectory
        <stem>_events.pos                      one row per camera trigger

rnx2rtkp (demo5) writes ``<out>_events.pos`` by itself when the rover
observation carries event marks (u-blox TIM-TM2), so naming the main output
``<stem>.pos`` is what produces the GNSS pair.
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Dict, List, Optional, Sequence

from gnss.discover import find_nav_files
from gnss.pos_format import SOLUTION_FORMATS, TIME_FORMATS, write_formatted
from gnss.rtklib import ensure_rnx2rtkp, ensure_rtklib  # noqa: F401

TRAJECTORY_DIRNAME = "trajectory"


def default_trajectory_dir(rover_obs: str) -> str:
    """trajectory/ folder for a rover observation.

    A rover RINEX made by ubx_to_rinex lives in trajectory/rinex_<stem>/, so its
    trajectory folder is the parent. Any other rover file gets trajectory/
    beside it.
    """
    folder = os.path.dirname(os.path.abspath(rover_obs))
    parent = os.path.dirname(folder)
    if os.path.basename(folder).lower().startswith("rinex_") and os.path.basename(parent).lower() == TRAJECTORY_DIRNAME:
        return parent
    if os.path.basename(folder).lower() == TRAJECTORY_DIRNAME:
        return folder
    return os.path.join(folder, TRAJECTORY_DIRNAME)


def _count_epochs(path: str) -> int:
    if not path or not os.path.isfile(path):
        return 0
    n = 0
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.strip() and not line.startswith("%"):
                n += 1
    return n


def _fix_stats(path: str) -> Dict:
    total = fix = flt = 0
    if path and os.path.isfile(path):
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                if not line.strip() or line.startswith("%"):
                    continue
                parts = line.split()
                if len(parts) < 6:
                    continue
                total += 1
                q = parts[5]
                if q == "1":
                    fix += 1
                elif q == "2":
                    flt += 1
    return {
        "fix_count": fix,
        "float_count": flt,
        "fix_percent": round(fix / total * 100, 1) if total else None,
    }


def _header_inputs(path: str) -> List[str]:
    """Input files RTKLIB recorded in the .pos header ('% inp file : ...')."""
    out: List[str] = []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if not line.startswith("%"):
                break
            if "inp file" in line and ":" in line:
                out.append(os.path.normcase(os.path.abspath(line.split(":", 1)[1].strip())))
    return out


def _cache_matches(pos_path: str, rover_obs: str, base_obs: Optional[str]) -> bool:
    """Reuse a .pos only when it was solved from these same rover + base files
    (rover only when base observations are off)."""
    if not os.path.isfile(pos_path) or os.path.getsize(pos_path) <= 64:
        return False
    try:
        inputs = _header_inputs(pos_path)
    except OSError:
        return False
    want = {os.path.normcase(rover_obs)}
    if base_obs:
        want.add(os.path.normcase(base_obs))
    return want.issubset(set(inputs))


def _result(pos_path: str, events_path: Optional[str], output_dir: str, rover_obs: str,
            base_obs: Optional[str], log: str, exit_code: int, cached: bool) -> Dict:
    epochs = _count_epochs(pos_path)
    events = _count_epochs(events_path) if events_path else 0
    msg = f"PPK {'reused' if cached else 'ready'} - {epochs} epoch(s) in {os.path.basename(pos_path)}"
    if events_path:
        msg += f", {events} camera event(s) in {os.path.basename(events_path)}"
    return {
        "ok": True,
        "cached": cached,
        "pos_file": pos_path,
        "events_file": events_path,
        "events_count": events,
        "output_dir": output_dir,
        "rover_obs": rover_obs,
        "base_obs": base_obs,
        "epoch_count": epochs,
        **_fix_stats(pos_path),
        "log": log,
        "exit_code": exit_code,
        "message": msg,
    }


# --------------------------------------------------------------------------
# Kinematic PPK solve
#
# rnx2rtkp run from the command line with only "-p 2 -m 10 -sys ..." gives a
# FORWARD-only Kalman filter -- after every cycle slip or turn the ambiguities
# float until the filter re-converges, and camera events land in those gaps --
# and takes the base position as the AVERAGE OF THE BASE'S OWN SINGLE-POINT
# FIXES, metres from where the base antenna really was. So the solve is:
#
#   1. base position from, in order: the coordinate the user entered (CORS /
#      surveyed), the base file's RINEX header marker + antenna height, or (with
#      a warning) RTKLIB's single-point average;
#   2. the rover solved FORWARD and BACKWARD in parallel with standard AR
#      validation (ratio 3, fix-and-hold) -- the fix rate is never bought by
#      loosening the acceptance test;
#   3. the two directions combined here, per epoch:
#        both fixed and within 5 cm horizontally / 10 cm vertically -> FIX
#                                                          (their average)
#        both fixed but further apart  -> FLOAT (one of them fixed wrongly)
#        only one fixed                -> that fix (a re-convergence gap is
#                                         covered from the other direction)
#        neither fixed                 -> the better-quality / lower-variance one
#      RTKLIB's own "combined" mode demotes two fixes that differ by more than
#      4 sigma of their millimetre-level formal error -- i.e. by 1-2 cm -- so
#      it can report far fewer fixes than either direction while every
#      position is centimetre-good; the explicit tolerance above avoids that
#      while still catching a wrong integer fix (>= one wavelength, ~19 cm);
#   4. when the camera events (or the trajectory, if the log has no events)
#      are still below the target fix rate, alternative profiles for the usual
#      causes (low-elevation multipath, inter-brand GLONASS / BeiDou biases
#      between a drone receiver and a CORS) are solved the same way, and one is
#      adopted only if it fixes more AND its fixed positions agree with the
#      primary solution's fixed positions.
# --------------------------------------------------------------------------

PPK_PIPELINE_VERSION = "parallax3d-ppk-5"
PPK_TARGET_FIX_PERCENT = 90.0
# Forward and backward fixes of one epoch are the same fix if this close; the
# epoch then keeps the AVERAGE of the two (the filters lean opposite ways in
# height, so the mean is closer to the true position than either one -- on
# real flights ~1 cm versus ~6 cm for a single direction).
# Horizontal agreement is tight (a real ambiguity error shows up there first).
# Vertical is wider because RTK height jitters ~10-15 cm between the two
# passes without either being a wrong integer (one L1 cycle is ~19 cm).
# Anything beyond these stays float. Same rule for every data type.
PPK_FB_AGREEMENT_H_M = 0.05
PPK_FB_AGREEMENT_V_M = 0.25
# Pairs inside the old 10 cm vertical limit count as plain agreement; pairs
# between 10 cm and PPK_FB_AGREEMENT_V_M are counted separately in the report.
PPK_FB_STRICT_V_M = 0.10
# An alternative profile's fixes must agree with the primary's this well
# (95th percentile) to be trusted.
PPK_FIX_AGREEMENT_H_M = 0.10
PPK_FIX_AGREEMENT_V_M = 0.15
PPK_MIN_COMMON_FIXES = 30

_NAVSYS = {"G": 1, "S": 2, "R": 4, "E": 8, "J": 16, "C": 32, "I": 64}

# Base position without CORS. A RINEX header position is whatever the
# receiver wrote when logging started -- sometimes a surveyed coordinate typed
# in, sometimes a single early fix tens of metres off (seen: 8 m horizontal,
# 23 m vertical), which shifts the whole trajectory and every output by the
# same amount. The base's own single-point fixes averaged over the session
# (GPS + Galileo + QZSS, 15 deg mask) land within ~1-3 m horizontally and
# ~2-5 m vertically. When the header disagrees with that average by more than
# the average's own uncertainty could explain, the header is not trusted.
BASE_AVG_NAVSYS = "GEJ"
BASE_AVG_ELMASK = 15
BASE_AVG_MIN_EPOCHS = 120
BASE_AVG_MIN_SPAN_MIN = 5.0       # a shorter log averages too little sky geometry
BASE_HEADER_MAX_H_M = 5.0
BASE_HEADER_MAX_V_M = 10.0

PPK_PROFILES = [
    {
        "name": "standard",
        "label": "all constellations, 10 deg mask, GLONASS AR on",
        "options": {"pos1-navsys": "GREJC", "pos1-elmask": "10", "pos2-gloarmode": "on"},
    },
    {
        "name": "glonass-ar-off",
        "label": "GLONASS not used for ambiguity fixing (mixed receiver brands)",
        "options": {"pos1-navsys": "GREJC", "pos1-elmask": "10", "pos2-gloarmode": "off"},
    },
    {
        "name": "gps-galileo",
        "label": "GPS + Galileo + QZSS only (inter-system biases)",
        "options": {"pos1-navsys": "GEJ", "pos1-elmask": "10", "pos2-gloarmode": "off"},
    },
    {
        "name": "elevation-15",
        "label": "15 deg elevation mask (low-elevation multipath)",
        "options": {"pos1-navsys": "GREJC", "pos1-elmask": "15", "pos2-gloarmode": "on"},
    },
    {
        # RTKLIB's own smoother: its backward pass starts from the forward
        # pass's converged state, which can fix data a cold backward run
        # cannot. Strict (demotes fixes that differ by > 4 formal sigma).
        "name": "rtklib-combined",
        "label": "RTKLIB combined forward/backward smoother",
        "mode": "combined",
        "options": {"pos1-navsys": "GREJC", "pos1-elmask": "10", "pos2-gloarmode": "on"},
    },
]


# --------------------------------------------------------------------------
# Processing settings from the UI (standard GNSS software "Processing settings" panel)
#
# When the caller passes settings, they ARE the primary solve: filter type,
# elevation mask, SNR mask, constellations, integer ambiguity resolution
# (GPS / GLONASS / BeiDou), time range and interval. With filter type
# "combined" the forward and backward passes are combined here exactly as
# above, and the fallback attempts vary one thing at a time from the user's
# settings (adopted only when they fix more AND agree). "forward" / "backward"
# run that one direction only, with no fallbacks -- what was asked for.
# --------------------------------------------------------------------------

_ARMODE = {"fix and hold": "fix-and-hold", "fix-and-hold": "fix-and-hold", "continuous": "continuous",
           "instantaneous": "instantaneous", "off": "off"}
_GLOARMODE = {"fix and hold": "fix-and-hold", "fix-and-hold": "fix-and-hold", "continuous": "on",
              "instantaneous": "on", "on": "on", "off": "off", "autocal": "autocal"}
# Output layout (Kinematic Settings "Solution format" / "Time format").
_SOLUTION_FORMAT = {"llh": "llh", "lat/lon/height": "llh", "xyz": "xyz", "x/y/z-ecef": "xyz", "ecef": "xyz",
                    "enu": "enu", "e/n/u-baseline": "enu"}
_TIME_FORMAT = {"gpst_hms": "gpst_hms", "hh:mm:ss gpst": "gpst_hms", "utc_hms": "utc_hms", "utc": "utc_hms",
                "hh:mm:ss utc": "utc_hms", "gpst_tow": "gpst_tow", "gps week seconds": "gpst_tow",
                "tow": "gpst_tow"}
assert set(_SOLUTION_FORMAT.values()) <= set(SOLUTION_FORMATS) and set(_TIME_FORMAT.values()) <= set(TIME_FORMATS)
_TIME_RE = re.compile(r"^\s*(\d{4})[/-](\d{1,2})[/-](\d{1,2})[ T]+(\d{1,2}):(\d{2})(?::(\d{2}(?:\.\d+)?))?\s*$")


def _ppk_time_args(flag: str, raw) -> List[str]:
    if not raw:
        return []
    m = _TIME_RE.match(str(raw))
    if not m:
        raise ValueError("Processing time must look like 2026/05/25 10:20:00 (GPST), got %r" % raw)
    y, mo, d, hh, mm, ss = m.groups()
    return [flag, "%s/%02d/%02d" % (y, int(mo), int(d)), "%02d:%02d:%s" % (int(hh), int(mm), ss or "00")]


def normalize_ppk_settings(settings: Optional[Dict]) -> Optional[Dict]:
    """Validated, canonical form of the UI processing settings (None = use the
    built-in automatic profiles)."""
    if not settings:
        return None
    filter_type = str(settings.get("filter_type") or "combined").strip().lower()
    if filter_type not in ("forward", "backward", "combined"):
        raise ValueError("Filter type must be forward, backward or combined.")
    elmask = float(settings.get("elevation_mask", 15))
    if not 0.0 <= elmask <= 90.0:
        raise ValueError("Elevation mask must be between 0 and 90 degrees.")
    snr_l1 = max(0.0, float(settings.get("snr_mask_l1") or 0))
    snr_l2 = max(0.0, float(settings.get("snr_mask_l2") or 0))
    navsys = "".join(ch for ch in str(settings.get("navsys") or "GREJC").upper() if ch in _NAVSYS)
    navsys = "".join(sorted(set(navsys), key="GSREJCI".index))
    if not any(ch in navsys for ch in "GREC"):
        raise ValueError("Select at least one of GPS, GLONASS, Galileo or BeiDou.")
    armode = _ARMODE.get(str(settings.get("ar_mode") or "fix and hold").strip().lower())
    gloar = _GLOARMODE.get(str(settings.get("glonass_ar") or "off").strip().lower())
    bdsar = "off" if str(settings.get("bds_ar") or "on").strip().lower() in ("off", "0", "false") else "on"
    if not armode or not gloar:
        raise ValueError("Unknown integer ambiguity resolution mode.")
    interval = settings.get("interval")
    interval = float(interval) if interval not in (None, "", 0, "0") else None
    if interval is not None and interval <= 0:
        raise ValueError("Interval must be greater than zero.")
    start = (settings.get("time_start") or "").strip() or None
    end = (settings.get("time_end") or "").strip() or None
    _ppk_time_args("-ts", start)
    _ppk_time_args("-te", end)
    # Output layout. Callers that do not send these keep the old layout
    # (lat/lon/height, GPS week + seconds).
    solution_format = _SOLUTION_FORMAT.get(str(settings.get("solution_format") or "llh").strip().lower())
    if not solution_format:
        raise ValueError("Solution format must be Lat/Lon/Height, XYZ or ENU.")
    time_format = _TIME_FORMAT.get(str(settings.get("time_format") or "gpst_tow").strip().lower())
    if not time_format:
        raise ValueError("Time format must be hh:mm:ss GPST, UTC or GPS week seconds.")
    use_base = settings.get("use_base_observations", True)
    if isinstance(use_base, str):
        use_base = use_base.strip().lower() not in ("off", "0", "false", "no")
    use_base = bool(use_base)
    if solution_format == "enu" and not use_base:
        raise ValueError("ENU (baseline) output needs base observations: turn Use base observations On, "
                         "or choose Lat/Lon/Height or XYZ.")
    return {
        "filter_type": filter_type,
        "elevation_mask": elmask,
        "snr_mask_l1": snr_l1,
        "snr_mask_l2": snr_l2,
        "navsys": navsys,
        "ar_mode": armode,
        "glonass_ar": gloar,
        "bds_ar": bdsar,
        "time_start": start,
        "time_end": end,
        "interval": interval,
        "solution_format": solution_format,
        "time_format": time_format,
        "use_base_observations": use_base,
    }


def _settings_options(n: Dict) -> Dict[str, str]:
    opts = {
        "pos1-navsys": n["navsys"],
        "pos1-elmask": "%g" % n["elevation_mask"],
        "pos2-armode": n["ar_mode"],
        "pos2-gloarmode": n["glonass_ar"],
        "pos2-bdsarmode": n["bds_ar"],
    }
    if n["snr_mask_l1"] or n["snr_mask_l2"]:
        opts["pos1-snrmask_r"] = "on"
        opts["pos1-snrmask_b"] = "on"
        opts["pos1-snrmask_L1"] = ",".join(["%g" % n["snr_mask_l1"]] * 9)
        opts["pos1-snrmask_L2"] = ",".join(["%g" % n["snr_mask_l2"]] * 9)
    return opts


def _gpst_seconds(raw) -> Optional[float]:
    """'2026/05/25 10:20:00' (GPST) -> seconds since the GPS epoch, the key
    _read_rows uses (week * 604800 + tow)."""
    if not raw:
        return None
    m = _TIME_RE.match(str(raw))
    y, mo, d, hh, mm, ss = m.groups()
    import datetime as _dt

    when = _dt.datetime(int(y), int(mo), int(d), int(hh), int(mm)) + _dt.timedelta(seconds=float(ss or 0))
    return (when - _dt.datetime(1980, 1, 6)).total_seconds()


def _apply_time_settings(pos_path: str, events_path: Optional[str], n: Dict) -> Dict:
    """Logs duration + interval, applied to the solved files.

    demo5 rnx2rtkp writes no _events.pos at all when it is given -ts / -te /
    -ti (checked: 161 events -> 0), so the whole log is solved and the
    trajectory is cut to the window here; the filter also converges before the
    window instead of inside it. Camera events inside the window are all kept
    -- the interval thins the trajectory, never the photo positions."""
    start, end = _gpst_seconds(n.get("time_start")), _gpst_seconds(n.get("time_end"))
    interval = n.get("interval")
    if start is None and end is None and not interval:
        return {}
    kept = {}
    for path, thin in ((pos_path, True), (events_path, False)):
        if not path or not os.path.isfile(path):
            continue
        header, rows = _read_rows(path)
        out: Dict[float, Dict] = {}
        last = None
        for key in sorted(rows):
            if start is not None and key < start - 1e-3:
                continue
            if end is not None and key > end + 1e-3:
                continue
            if thin and interval and last is not None and key - last < interval - 1e-3:
                continue
            out[key] = rows[key]
            last = key
        note = "time window %s - %s GPST%s" % (n.get("time_start") or "start", n.get("time_end") or "end",
                                               ", interval %g s" % interval if interval and thin else "")
        _write_rows(path, header, out, note)
        kept["events" if not thin else "trajectory"] = {"before": len(rows), "after": len(out)}
    if kept.get("trajectory", {}).get("after") == 0:
        raise RuntimeError("No PPK epochs fall inside the processing time range %s - %s GPST."
                           % (n.get("time_start") or "start", n.get("time_end") or "end"))
    return kept


def _settings_label(n: Dict) -> str:
    return "your settings: %s, %g deg mask, SNR %g/%g dB-Hz, %s, AR %s, GLONASS AR %s" % (
        n["filter_type"], n["elevation_mask"], n["snr_mask_l1"], n["snr_mask_l2"], n["navsys"],
        n["ar_mode"], n["glonass_ar"])


def _settings_profiles(n: Dict) -> List[Dict]:
    """Primary profile from the user's settings, then (combined only) the
    fallbacks, each changing one thing from those settings."""
    base_opts = _settings_options(n)
    primary = {"name": "user", "label": _settings_label(n), "options": base_opts}
    if n["filter_type"] != "combined":
        primary["mode"] = n["filter_type"]
        return [primary]
    alts: List[Dict] = []
    if base_opts["pos2-gloarmode"] != "off" and "R" in n["navsys"]:
        alts.append({"name": "glonass-ar-off", "label": "your settings, GLONASS not used for ambiguity fixing",
                     "options": dict(base_opts, **{"pos2-gloarmode": "off"})})
    reduced = "".join(ch for ch in n["navsys"] if ch in "GEJ")
    if reduced and reduced != n["navsys"]:
        alts.append({"name": "gps-galileo", "label": "your settings, GPS + Galileo + QZSS only",
                     "options": dict(base_opts, **{"pos1-navsys": reduced, "pos2-gloarmode": "off"})})
    higher = max(15.0, n["elevation_mask"] + 5.0)
    if higher <= 30.0:
        alts.append({"name": "elevation-%g" % higher, "label": "your settings, %g deg elevation mask" % higher,
                     "options": dict(base_opts, **{"pos1-elmask": "%g" % higher})})
    alts.append({"name": "rtklib-combined", "label": "your settings, RTKLIB combined smoother",
                 "mode": "combined", "options": dict(base_opts)})
    return [primary] + alts


def _sidecar_path(pos_path: str) -> str:
    return os.path.splitext(pos_path)[0] + ".ppk.json"


def _read_sidecar(pos_path: str) -> Optional[Dict]:
    try:
        with open(_sidecar_path(pos_path), "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def _ecef_to_llh(x: float, y: float, z: float):
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = f * (2.0 - f)
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - e2))
    h = 0.0
    for _ in range(10):
        n = a / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - e2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def read_rinex_station(obs_path: str) -> Dict:
    """Marker position (APPROX POSITION XYZ), antenna delta (ANTENNA: DELTA
    H/E/N), receiver and antenna type from a RINEX observation header."""
    info: Dict = {"xyz": None, "delta_hen": (0.0, 0.0, 0.0), "receiver": "", "antenna": "", "marker": ""}
    try:
        with open(obs_path, "r", encoding="utf-8", errors="ignore") as handle:
            for _ in range(400):
                line = handle.readline()
                if not line:
                    break
                label = line[60:].strip().upper()
                body = line[:60]
                if label.startswith("END OF HEADER"):
                    break
                try:
                    if label.startswith("APPROX POSITION XYZ"):
                        xyz = tuple(float(v) for v in body.split()[:3])
                        if len(xyz) == 3 and math.sqrt(sum(v * v for v in xyz)) > 6.0e6:
                            info["xyz"] = xyz
                    elif label.startswith("ANTENNA: DELTA H/E/N"):
                        hen = tuple(float(v) for v in body.split()[:3])
                        if len(hen) == 3 and all(abs(v) < 100.0 for v in hen):
                            info["delta_hen"] = hen
                    elif label.startswith("REC # / TYPE / VERS"):
                        info["receiver"] = body[20:40].strip()
                    elif label.startswith("ANT # / TYPE"):
                        info["antenna"] = body[20:40].strip()
                    elif label.startswith("MARKER NAME"):
                        info["marker"] = body.strip()
                except ValueError:
                    continue
    except OSError:
        pass
    return info


def resolve_base_position(base_obs: str, base_lat=None, base_lon=None, base_alt=None, antenna_height=None) -> Dict:
    """Base antenna position for the solve, best source first:
    1. a coordinate the user entered (CORS / surveyed point),
    2. the base file's RINEX header marker position + antenna height,
    3. RTKLIB's average of the base's own single-point fixes (metres off --
       reported as a warning)."""
    station = read_rinex_station(base_obs)
    if base_lat is not None and base_lon is not None and base_alt is not None:
        lat, lon, h = float(base_lat), float(base_lon), float(base_alt)
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0 and -500.0 < h < 9000.0):
            raise ValueError("Base coordinate out of range: lat %s, lon %s, height %s m." % (lat, lon, h))
        entered = {
            "source": "user",
            "lat": lat, "lon": lon, "height": h,
            "description": "surveyed / CORS base coordinate entered by the user (%.8f, %.8f, %.3f m ellipsoidal)"
                           % (lat, lon, h),
        }
        # The entered coordinate must be this base file's station: a typo or
        # a coordinate from another site would move the whole trajectory.
        xyz = station.get("xyz")
        if xyz:
            hlat, hlon, hh = _ecef_to_llh(*xyz)
            north = math.radians(lat - hlat) * 6378137.0
            east = math.radians(lon - hlon) * 6378137.0 * math.cos(math.radians(hlat))
            horizontal = math.hypot(north, east)
            vertical = h - (hh + (station.get("delta_hen") or (0.0,))[0])
            if horizontal > 1000.0 or abs(vertical) > 300.0:
                raise ValueError(
                    "The entered base coordinate is %.0f m horizontally and %.0f m vertically from the position "
                    "recorded in the base file (%s). Check the latitude/longitude/height and that the height is "
                    "the WGS84 ellipsoidal height of the antenna." % (horizontal, vertical, os.path.basename(base_obs)))
            entered["difference_from_header_m"] = {"horizontal": round(horizontal, 3), "vertical": round(vertical, 3)}
            entered["description"] += "; %.2f m horizontally / %+.2f m vertically from the base file's own position" % (
                horizontal, vertical)
        return entered
    xyz = station.get("xyz")
    if xyz:
        lat, lon, h = _ecef_to_llh(*xyz)
        dh, de, dn = station.get("delta_hen") or (0.0, 0.0, 0.0)
        if antenna_height is not None:  # entered tripod + offset replaces the file's antenna height (added upwards)
            dh = float(antenna_height)
        # Antenna reference point = marker + delta (up/east/north).
        rlat = math.radians(lat)
        lat += math.degrees(dn / 6378137.0)
        lon += math.degrees(de / (6378137.0 * max(math.cos(rlat), 1e-6)))
        h += dh
        return {
            "source": "rinex_header",
            "lat": lat, "lon": lon, "height": h,
            "antenna_height_m": dh,
            "receiver": station.get("receiver"), "antenna": station.get("antenna"),
            "description": "base RINEX header position + %.3f m antenna height" % dh,
            "note": "antenna phase-centre offset (receiver specific, ~0.1 m vertical) is not applied",
        }
    return {
        "source": "single_average",
        "description": "average of the base's own single-point positions (no position in the RINEX header)",
        "warning": (
            "The base file has no position in its header, so the base was placed at the average of its own "
            "single-point fixes -- typically 1-3 m off. Enter the surveyed / CORS base coordinate for "
            "survey-grade absolute accuracy."
        ),
    }


def _base_average_cache(output_dir: str, base_obs: str) -> str:
    return os.path.join(output_dir, os.path.splitext(os.path.basename(base_obs))[0] + ".base_average.json")


def average_base_position(rnx2rtkp: str, base_obs: str, nav_files: List[str], output_dir: str,
                          timeout_sec: int = 900) -> Optional[Dict]:
    """Median of the base's own single-point positions over the whole log
    (antenna position, WGS84 ellipsoidal height), with its scatter. None when
    the log is too short or RTKLIB gives nothing. Cached beside the PPK output
    (never in the user's raw data folder)."""
    try:
        stamp = {"base_obs": base_obs, "size": os.path.getsize(base_obs),
                 "mtime": int(os.path.getmtime(base_obs)), "nav": sorted(nav_files),
                 "navsys": BASE_AVG_NAVSYS, "elmask": BASE_AVG_ELMASK}
    except OSError:
        return None
    cache = _base_average_cache(output_dir, base_obs)
    try:
        with open(cache, "r", encoding="utf-8") as handle:
            saved = json.load(handle)
        if saved.get("stamp") == stamp and saved.get("result"):
            return saved["result"]
    except (OSError, ValueError):
        pass
    navsys = 0
    for letter in BASE_AVG_NAVSYS:
        navsys |= _NAVSYS.get(letter, 0)
    work = tempfile.mkdtemp(prefix="parallax3d_base_avg_")
    try:
        conf = os.path.join(work, "single.conf")
        with open(conf, "w", encoding="utf-8") as handle:
            handle.write("\n".join([
                "pos1-posmode=single", "pos1-frequency=l1+l2", "pos1-navsys=%d" % navsys,
                "pos1-elmask=%d" % BASE_AVG_ELMASK, "pos1-ionoopt=brdc", "pos1-tropopt=saas",
                "out-solformat=llh", "out-height=ellipsoidal", "out-timeform=tow", "out-timendec=3",
            ]) + "\n")
        pos = os.path.join(work, "base_single.pos")
        try:
            subprocess.run([rnx2rtkp, "-k", conf, "-o", pos, base_obs, *nav_files], cwd=work,
                           capture_output=True, text=True, timeout=timeout_sec, errors="replace")
        except (OSError, subprocess.TimeoutExpired):
            return None
        _, rows = _read_rows(pos)
        pts = [(r["lat"], r["lon"], r["h"]) for r in rows.values() if r.get("q") in (1, 2, 4, 5)]
        times_all = sorted(rows)
        if len(pts) < BASE_AVG_MIN_EPOCHS or len(times_all) < 2 \
                or (times_all[-1] - times_all[0]) / 60.0 < BASE_AVG_MIN_SPAN_MIN:
            return None
        pts.sort()
        lats = sorted(p[0] for p in pts)
        lons = sorted(p[1] for p in pts)
        hs = sorted(p[2] for p in pts)
        mid = len(pts) // 2
        lat, lon, h = lats[mid], lons[mid], hs[mid]

        def spread(values, scale):
            m = sum(values) / len(values)
            return math.sqrt(sum((v - m) ** 2 for v in values) / len(values)) * scale

        rad = math.pi / 180.0 * 6378137.0
        times = sorted(rows)
        result = {
            "lat": lat, "lon": lon, "height": h, "epochs": len(pts),
            "span_minutes": round((times[-1] - times[0]) / 60.0, 1) if len(times) > 1 else 0.0,
            "scatter_m": {"east": round(spread(lons, rad * math.cos(math.radians(lat))), 2),
                          "north": round(spread(lats, rad), 2), "up": round(spread(hs, 1.0), 2)},
            "navsys": BASE_AVG_NAVSYS,
        }
        try:
            with open(cache, "w", encoding="utf-8") as handle:
                json.dump({"stamp": stamp, "result": result}, handle, indent=2)
        except OSError:
            pass
        return result
    finally:
        shutil.rmtree(work, ignore_errors=True)


def check_base_against_average(base: Dict, average: Optional[Dict]) -> Dict:
    """Keep a believable header position; replace one that the base's own
    averaged fixes contradict (or a missing one) with that average."""
    if not average or base.get("source") not in ("rinex_header", "single_average"):
        return base
    if base.get("source") == "rinex_header":
        north = math.radians(base["lat"] - average["lat"]) * 6378137.0
        east = math.radians(base["lon"] - average["lon"]) * 6378137.0 * math.cos(math.radians(average["lat"]))
        horizontal = math.hypot(north, east)
        vertical = base["height"] - average["height"]
        base = dict(base)
        base["difference_from_average_m"] = {"east": round(east, 2), "north": round(north, 2),
                                             "horizontal": round(horizontal, 2), "vertical": round(vertical, 2)}
        # A noisy average (short log, poor sky) must not overrule the header:
        # the limits grow with the average's own scatter.
        scatter = average.get("scatter_m") or {}
        limit_h = max(BASE_HEADER_MAX_H_M, 3.0 * math.hypot(scatter.get("east") or 0.0, scatter.get("north") or 0.0))
        limit_v = max(BASE_HEADER_MAX_V_M, 3.0 * (scatter.get("up") or 0.0))
        if horizontal <= limit_h and abs(vertical) <= limit_v:
            base["description"] += "; agrees with the base's own averaged position (%.1f m horizontally, %+.1f m vertically)" % (
                horizontal, vertical)
            return base
        # The header is the base's recorded coordinate (what standard GNSS post-processing tools and the Ideaforge Q6
        # flow use). The base's own single-point average can be tens of metres off in
        # height (a code bias), so it never replaces a header position -- it only warns.
        base["description"] += "; %.1f m horizontally / %+.1f m vertically from the base's own averaged fixes (header kept)" % (
            horizontal, vertical)
        base["warning"] = (
            "The base file's header position is %.1f m horizontally and %+.1f m vertically from the average of the "
            "base's own single-point fixes. The header position was kept. If it is not the true base coordinate, "
            "enter the surveyed / CORS coordinate in Kinematic Settings." % (horizontal, vertical))
        return base
        why = "the RINEX header position is %.1f m horizontally and %+.1f m vertically from where the base's own " \
              "fixes put it" % (horizontal, vertical)
    else:
        why = "the base file has no position in its header"
    return {
        "source": "base_average",
        "lat": average["lat"], "lon": average["lon"], "height": average["height"],
        "average": average,
        "header": {k: base.get(k) for k in ("lat", "lon", "height")} if base.get("source") == "rinex_header" else None,
        "difference_from_average_m": base.get("difference_from_average_m"),
        "description": "average of the base's own single-point positions over %.0f min (%d epochs) -- %s" % (
            average.get("span_minutes") or 0, average.get("epochs") or 0, why),
        "warning": (
            "Base placed from its own averaged GNSS fixes because %s. Expect about 1-3 m horizontal and 2-5 m "
            "vertical absolute error (relative accuracy is not affected). Enter the surveyed / CORS base coordinate "
            "in Kinematic Settings, or use GCPs, for survey-grade absolute accuracy." % why
        ),
    }


def tie_base_to_cors(base: Dict, base_obs: str, rover_obs: Optional[str], nav_files: List[str], rnx2rtkp: str,
                     output_dir: str) -> Dict:
    """Replace an approximate base position (RINEX header / own average) by a CORS-tied one
    when the data allows it (gnss.base_tie): a static result of this base against a CORS, or
    RTK points measured against a CORS during the base log. A user-entered coordinate is never
    replaced. Never blocks the PPK: on any problem the base stays as it was, with a note."""
    if base.get("source") not in ("rinex_header", "base_average", "single_average") or base.get("lat") is None:
        return base
    try:
        from gnss.base_tie import cors_base
        tied = cors_base(base_obs, base, rover_obs, nav_files, rnx2rtkp, output_dir)
    except Exception as exc:  # noqa: BLE001
        base = dict(base)
        base["note"] = (base.get("note") or "") + " (CORS tie not possible: %s)" % exc
        return base
    if not tied:
        return base
    if base.get("warning") and tied.get("source"):
        tied.setdefault("replaced_warning", base["warning"])
    return tied


def _write_config(path: str, profile: Dict, base: Dict, direction: str) -> None:
    opts = dict(profile["options"])
    navsys = 0
    for letter in opts.pop("pos1-navsys", "GREJC"):
        navsys |= _NAVSYS.get(letter, 0)
    # "single" = rover-only point positioning (Use base observations: Off).
    posmode = opts.pop("pos1-posmode", "kinematic")
    lines = [
        "# generated by Parallax3D (%s) -- profile %s, %s" % (PPK_PIPELINE_VERSION, profile["name"], direction),
        "pos1-posmode=%s" % posmode,
        "pos1-soltype=%s" % direction,
        "pos1-navsys=%d" % navsys,
        "pos2-armode=fix-and-hold",
        "pos2-arthres=3",
        "out-solformat=llh",
        "out-outhead=on",
        "out-outopt=on",
        "out-timeform=tow",
        "out-timendec=3",
        "out-height=ellipsoidal",
    ]
    for key, value in opts.items():
        lines.append("%s=%s" % (key, value))
    if posmode == "single":
        pass  # no base station in a rover-only solution
    elif base.get("source") in ("user", "rinex_header", "base_average", "cors_static", "cors_rtk_tie"):
        lines += [
            "ant2-postype=llh",
            "ant2-pos1=%.10f" % base["lat"],
            "ant2-pos2=%.10f" % base["lon"],
            "ant2-pos3=%.4f" % base["height"],
        ]
    else:
        lines.append("ant2-postype=single")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def _run_direction(rnx2rtkp: str, profile: Dict, base: Dict, folder: str, stem: str, direction: str,
                   rover_obs: str, base_obs: Optional[str], nav_files: List[str], timeout_sec: int,
                   extra_args: Sequence[str] = ()) -> Dict:
    sub = os.path.join(folder, direction)
    os.makedirs(sub, exist_ok=True)
    conf = os.path.join(sub, "ppk.conf")
    _write_config(conf, profile, base, direction)
    pos = os.path.join(sub, f"{stem}.pos")
    # rnx2rtkp takes the first observation file as the rover and the second as
    # the base; with base observations off only the rover (+ navigation) goes in.
    cmd = [rnx2rtkp, "-k", conf, *extra_args, "-o", pos, rover_obs, *([base_obs] if base_obs else []), *nav_files]
    try:
        proc = subprocess.run(cmd, cwd=sub, capture_output=True, text=True,
                              timeout=timeout_sec, errors="replace")
        log = (proc.stdout or "") + "\n" + (proc.stderr or "")
        code = proc.returncode
    except subprocess.TimeoutExpired:
        log, code = "timed out", -1
    events = os.path.join(sub, f"{stem}_events.pos")
    return {"pos": pos, "events": events if os.path.isfile(events) else None,
            "exit_code": code, "log": log[-1500:], "command": " ".join(cmd)}


def _read_rows(path: Optional[str]):
    """Header lines and {time_key: row} of an RTKLIB llh .pos file
    (GPS week + seconds-of-week time format)."""
    header: List[str] = []
    rows: Dict[float, Dict] = {}
    if not path or not os.path.isfile(path):
        return header, rows
    with open(path, "r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            if line.startswith("%"):
                header.append(line.rstrip("\n"))
                continue
            parts = line.split()
            if len(parts) < 10:
                continue
            try:
                week, tow = int(parts[0]), float(parts[1])
                row = {
                    "week": week, "tow": tow,
                    "lat": float(parts[2]), "lon": float(parts[3]), "h": float(parts[4]),
                    "q": int(parts[5]), "ns": int(parts[6]),
                    "sd": [float(v) for v in parts[7:13]] if len(parts) >= 13 else [0.0] * 6,
                    "age": float(parts[13]) if len(parts) > 13 else 0.0,
                    "ratio": float(parts[14]) if len(parts) > 14 else 0.0,
                }
            except ValueError:
                continue
            rows[round(week * 604800.0 + tow, 2)] = row
    return header, rows


def _q_rank(q: int) -> int:
    # RTKLIB quality: 1 fix, 2 float, 3 sbas, 4 dgps, 5 single, 6 ppp
    return {1: 0, 2: 1, 6: 2, 4: 3, 3: 4, 5: 5}.get(q, 9)


def _fb_separation(a: Dict, b: Dict):
    dn = (a["lat"] - b["lat"]) * 110574.0
    de = (a["lon"] - b["lon"]) * 111320.0 * math.cos(math.radians(a["lat"]))
    return math.hypot(dn, de), abs(a["h"] - b["h"])


def _mean_row(a: Dict, b: Dict, q: int) -> Dict:
    row = dict(a)
    row["lat"] = 0.5 * (a["lat"] + b["lat"])
    row["lon"] = 0.5 * (a["lon"] + b["lon"])
    row["h"] = 0.5 * (a["h"] + b["h"])
    row["q"] = q
    row["ratio"] = max(a.get("ratio", 0.0), b.get("ratio", 0.0))
    return row


def _combine_rows(fwd: Dict[float, Dict], bwd: Dict[float, Dict]):
    out: Dict[float, Dict] = {}
    stats = {"both_fixed_agree": 0, "both_fixed_agree_wide_vertical": 0,
             "both_fixed_disagree": 0, "single_direction_fix": 0}
    for key in set(fwd) | set(bwd):
        f, b = fwd.get(key), bwd.get(key)
        if f is None or b is None:
            out[key] = f or b
            continue
        if f["q"] == 1 and b["q"] == 1:
            dh, dv = _fb_separation(f, b)
            if dh <= PPK_FB_AGREEMENT_H_M and dv <= PPK_FB_AGREEMENT_V_M:
                out[key] = _mean_row(f, b, 1)
                if dv > PPK_FB_STRICT_V_M:
                    stats["both_fixed_agree_wide_vertical"] += 1
                else:
                    stats["both_fixed_agree"] += 1
            else:
                out[key] = _mean_row(f, b, 2)
                stats["both_fixed_disagree"] += 1
        elif f["q"] == 1 or b["q"] == 1:
            out[key] = f if f["q"] == 1 else b
            stats["single_direction_fix"] += 1
        elif _q_rank(f["q"]) != _q_rank(b["q"]):
            out[key] = f if _q_rank(f["q"]) < _q_rank(b["q"]) else b
        else:
            vf = sum(v * v for v in f["sd"][:3]) or 1e-6
            vb = sum(v * v for v in b["sd"][:3]) or 1e-6
            out[key] = f if vf <= vb else b
    return out, stats


POS_PROGRAM_NAME = "Para GPS-PPK"


def _brand(line: str) -> str:
    """The solver names itself in the .pos header ("% program   : ..."); Parallax3D files carry Parallax3D's name."""
    if line.lstrip("%").lstrip().lower().startswith("program"):
        return "%% program   : %s" % POS_PROGRAM_NAME
    return line


def _write_rows(path: str, header: List[str], rows: Dict[float, Dict], note: str) -> None:
    with open(path, "w", encoding="utf-8") as handle:
        for line in header:
            line = _brand(line)
            if line.startswith("%  GPST") or line.startswith("%  UTC") or line.startswith("%  JST"):
                handle.write("%% parallax3d: %s\n" % note)
            handle.write(line + "\n")
        for key in sorted(rows):
            r = rows[key]
            sd = (r["sd"] + [0.0] * 6)[:6]
            handle.write(
                "%4d %10.3f %14.9f %14.9f %10.4f %3d %3d %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f %6.2f %6.1f\n"
                % (r["week"], r["tow"], r["lat"], r["lon"], r["h"], r["q"], r["ns"],
                   sd[0], sd[1], sd[2], sd[3], sd[4], sd[5], r["age"], r["ratio"])
            )


def _solve_profile(pool: ThreadPoolExecutor, rnx2rtkp: str, profile: Dict, base: Dict, work_dir: str,
                   stem: str, rover_obs: str, base_obs: Optional[str], nav_files: List[str], timeout_sec: int,
                   extra_args: Sequence[str] = ()):
    """Submit the forward and backward runs of one profile; returns a callable
    that waits for both and combines them."""
    folder = os.path.join(work_dir, profile["name"])
    started = time.time()
    if profile.get("mode") in ("combined", "forward", "backward"):
        single = pool.submit(_run_direction, rnx2rtkp, profile, base, folder, stem, profile["mode"],
                             rover_obs, base_obs, nav_files, timeout_sec, extra_args)

        def finish_single() -> Dict:
            run = single.result()
            traj = dict(_fix_stats(run["pos"]), epochs=_count_epochs(run["pos"]))
            ev = None
            if run["events"]:
                ev = dict(_fix_stats(run["events"]), epochs=_count_epochs(run["events"]))
            return {
                "profile": profile["name"],
                "label": profile["label"],
                "pos": run["pos"],
                "events": run["events"] if ev and ev["epochs"] else None,
                "trajectory": traj,
                "camera_events": ev,
                "seconds": round(time.time() - started, 1),
                "exit_code": run["exit_code"],
                "command": run["command"],
                "log": run["log"],
            }

        return finish_single
    futures = {
        d: pool.submit(_run_direction, rnx2rtkp, profile, base, folder, stem, d,
                       rover_obs, base_obs, nav_files, timeout_sec, extra_args)
        for d in ("forward", "backward")
    }

    def finish() -> Dict:
        runs = {d: f.result() for d, f in futures.items()}
        fh, frows = _read_rows(runs["forward"]["pos"])
        # RTKLIB wrote "solution : Forward" into the forward run's header; the file
        # written below is the forward + backward combination, so say so.
        fh = [("% solution : Combined (forward + backward)" if l.startswith("% solution") else l) for l in fh]
        _, brows = _read_rows(runs["backward"]["pos"])
        rows, fb = _combine_rows(frows, brows)
        pos = os.path.join(folder, f"{stem}.pos")
        note = ("forward+backward combined (fix agreement %.2f m h / %.2f m v)"
                % (PPK_FB_AGREEMENT_H_M, PPK_FB_AGREEMENT_V_M))
        _write_rows(pos, fh, rows, note)
        _, fev = _read_rows(runs["forward"]["events"])
        eh, _ = _read_rows(runs["forward"]["events"])
        _, bev = _read_rows(runs["backward"]["events"])
        events = None
        ev_stats = None
        if fev or bev:
            erows, efb = _combine_rows(fev, bev)
            events = os.path.join(folder, f"{stem}_events.pos")
            _write_rows(events, [("% solution : Combined (forward + backward)" if l.startswith("% solution") else l)
                                 for l in (eh or fh)], erows, note)
            ev_stats = dict(_fix_stats(events), epochs=len(erows),
                            forward_fix_percent=_fix_stats(runs["forward"]["events"])["fix_percent"],
                            backward_fix_percent=_fix_stats(runs["backward"]["events"])["fix_percent"],
                            **efb)
        traj = dict(_fix_stats(pos), epochs=len(rows),
                    forward_fix_percent=_fix_stats(runs["forward"]["pos"])["fix_percent"],
                    backward_fix_percent=_fix_stats(runs["backward"]["pos"])["fix_percent"],
                    **fb)
        return {
            "profile": profile["name"],
            "label": profile["label"],
            "pos": pos,
            "events": events if ev_stats and ev_stats["epochs"] else None,
            "trajectory": traj,
            "camera_events": ev_stats,
            "seconds": round(time.time() - started, 1),
            "exit_code": runs["forward"]["exit_code"],
            "command": runs["forward"]["command"],
            "log": runs["forward"]["log"],
        }

    return finish


def _read_fixed(path: str) -> Dict[float, tuple]:
    _, rows = _read_rows(path)
    return {k: (r["lat"], r["lon"], r["h"]) for k, r in rows.items() if r["q"] == 1}


def _agreement(reference: Dict, candidate: Dict) -> Dict:
    common = [k for k in candidate if k in reference]
    if len(common) < PPK_MIN_COMMON_FIXES:
        return {"common_fixes": len(common), "checked": False}
    dh: List[float] = []
    dv: List[float] = []
    for k in common:
        a, b = reference[k], candidate[k]
        dn = (a[0] - b[0]) * 110574.0
        de = (a[1] - b[1]) * 111320.0 * math.cos(math.radians(a[0]))
        dh.append(math.hypot(dn, de))
        dv.append(abs(a[2] - b[2]))
    dh.sort()
    dv.sort()
    i95 = min(len(dh) - 1, int(0.95 * len(dh)))
    return {
        "common_fixes": len(common),
        "checked": True,
        "h95_m": round(dh[i95], 4),
        "v95_m": round(dv[i95], 4),
        "agrees": dh[i95] <= PPK_FIX_AGREEMENT_H_M and dv[i95] <= PPK_FIX_AGREEMENT_V_M,
    }


def _score(attempt: Dict) -> tuple:
    """Camera-event fix rate first (those are the photo positions), then the
    trajectory's."""
    ev = attempt.get("camera_events") or {}
    tr = attempt.get("trajectory") or {}
    if not tr.get("epochs"):
        return (-1.0, -1.0)
    ev_fix = ev.get("fix_percent") if ev.get("epochs") else tr.get("fix_percent")
    return (float(ev_fix or 0.0), float(tr.get("fix_percent") or 0.0))


def _public(attempt: Dict) -> Dict:
    return {k: v for k, v in attempt.items() if k not in ("pos", "events", "log", "command")}


_BAD_NAME_CHARS = re.compile(r'[<>:"/\\|?*\x00-\x1f]')


def _output_stem(output_name: Optional[str], rover_obs: str) -> str:
    """Kinematic Settings "File name" (without .pos), else the rover file's own
    name. Path separators and characters Windows forbids are not allowed."""
    name = (output_name or "").strip()
    if name.lower().endswith(".pos"):
        name = name[:-4].rstrip()
    if name:
        if _BAD_NAME_CHARS.search(name) or name in (".", ".."):
            raise ValueError('File name %r contains characters a file name cannot have (\\ / : * ? " < > |).' % name)
        return name
    return os.path.splitext(os.path.basename(rover_obs))[0]


def _rover_only_profile(n: Dict) -> Dict:
    """Use base observations: Off -- the rover alone, single-point positioning
    (metre-level, no ambiguity fixing), as standard GNSS software does."""
    opts = {k: v for k, v in _settings_options(n).items() if k.startswith("pos1-")}
    opts["pos1-posmode"] = "single"
    return {"name": "rover-only", "mode": "forward",
            "label": "rover only (base observations off): single-point positioning, %g deg mask, %s"
                     % (n["elevation_mask"], n["navsys"]),
            "options": opts}


def _write_output_format(paths: Sequence[Optional[str]], n: Optional[Dict], base: Dict) -> Optional[Dict]:
    """Rewrite the delivered .pos files in the Solution / Time format chosen in
    Kinematic Settings (the solve itself always runs lat/lon/height + week/tow)."""
    if not n:
        return None
    fmt = {"solution_format": n["solution_format"], "time_format": n["time_format"]}
    if fmt == {"solution_format": "llh", "time_format": "gpst_tow"}:
        return fmt
    ref = None
    if base.get("lat") is not None and base.get("lon") is not None and base.get("height") is not None:
        ref = (float(base["lat"]), float(base["lon"]), float(base["height"]))
    for path in paths:
        if not path or not os.path.isfile(path):
            continue
        header, rows = _read_rows(path)
        write_formatted(path, header, rows, n["solution_format"], n["time_format"], ref_llh=ref)
    return fmt


ALGORITHM_NOTES = [
    "RTKLIB demo5 rnx2rtkp, kinematic PPK (rover + base, double-difference, integer ambiguity fix-and-hold)",
    "every profile is solved forward AND backward, then combined epoch by epoch "
    "(both fixed and agreeing within %.2f m h / %.2f m v = averaged fix; one direction fixed = that fix; "
    "otherwise the better quality)" % (PPK_FB_AGREEMENT_H_M, PPK_FB_AGREEMENT_V_M),
    "the best profile is chosen by camera-event fix rate, then trajectory fix rate, and must agree with another "
    "profile's fixed positions",
]


def annotate_pos(path: Optional[str], lines: Sequence[str]) -> None:
    """Add "% parallax3d: ..." header lines (which algorithm and profile made this file)."""
    if not path or not os.path.isfile(path) or not lines:
        return
    with open(path, "r", encoding="utf-8", errors="replace", newline="") as h:
        text = h.read()
    out, done = [], False
    for line in text.split("\n"):
        line = _brand(line) if line.startswith("%") else line
        if not done and (line.startswith("%  GPST") or line.startswith("%  UTC") or line.startswith("%  JST")):
            out.extend("%% parallax3d: %s" % l for l in lines)
            done = True
        out.append(line)
    with open(path, "w", encoding="utf-8", newline="") as h:
        h.write("\n".join(out))


def choose_best_profile(results: List[Dict]):
    """The Ideaforge selection, shared with Custom: the usable profiles ranked by camera-event
    fix rate, then trajectory fix rate; the best one that agrees with another profile's fixes wins.
    Returns (best, usable)."""
    usable = [r for r in results if (r.get("trajectory") or {}).get("epochs")]
    if not usable:
        return None, []
    fixed = {r["profile"]: _read_fixed(r["pos"]) for r in usable}
    ranked = sorted(usable, key=_score, reverse=True)
    best = None
    for cand in ranked:
        checks = [_agreement(fixed[o["profile"]], fixed[cand["profile"]]) for o in usable if o is not cand]
        checked = [c for c in checks if c.get("checked")]
        cand["agreement"] = checked
        if not checked or any(c.get("agrees") for c in checked):
            best = cand
            break
    return best or ranked[0], usable


def run_drone_ppk(
    rover_obs: str,
    base_obs: Optional[str],
    output_dir: Optional[str] = None,
    base_lat: Optional[float] = None,
    base_lon: Optional[float] = None,
    base_alt: Optional[float] = None,
    rover_nav: Optional[str] = None,
    base_nav: Optional[str] = None,
    timeout_sec: int = 3600,
    settings: Optional[Dict] = None,
    output_name: Optional[str] = None,
    base_antenna_height: Optional[float] = None,
) -> Dict:
    """
    Kinematic PPK: drone rover observation + base observation -> .pos track
    (+ _events.pos when the log has camera event marks). See the block comment
    above for how the solve is configured, combined and checked.
    """
    rover_obs = os.path.abspath(rover_obs)
    if not os.path.isfile(rover_obs):
        raise FileNotFoundError(f"Rover observation not found: {rover_obs}")

    user_settings = normalize_ppk_settings(settings)
    use_base = user_settings["use_base_observations"] if user_settings else True
    if use_base:
        if not base_obs:
            raise FileNotFoundError("Base observation file is required (or set Use base observations to Off).")
        base_obs = os.path.abspath(base_obs)
        if not os.path.isfile(base_obs):
            raise FileNotFoundError(f"Base observation not found: {base_obs}")
    else:
        base_obs = None

    if output_dir is None:
        output_dir = default_trajectory_dir(rover_obs)
    output_dir = os.path.abspath(output_dir)
    os.makedirs(output_dir, exist_ok=True)

    # Combined filter (the default) = the Ideaforge algorithm: the same four profiles, each forward +
    # backward, the same choice of the best one and the same camera events. Forward-only / backward-only
    # (or base observations off) still do exactly what was asked.
    ideaforge_mode = bool(use_base and (not user_settings or user_settings["filter_type"] == "combined"))
    if ideaforge_mode:
        from gnss.q6 import Q6_PROFILES
        profiles = list(Q6_PROFILES)
        if user_settings:
            # The satellites / masks / ambiguity modes set in Processing settings are one more
            # candidate; the best-fixed profile still wins, so they can only help.
            profiles.append({"name": "user", "label": _settings_label(user_settings),
                             "options": _settings_options(user_settings)})
        extra_args = []
    elif not use_base:
        profiles = [_rover_only_profile(user_settings)]
        extra_args = []
    elif user_settings:
        profiles = _settings_profiles(user_settings)
        extra_args = []  # time range / interval: see _apply_time_settings
    else:
        profiles = PPK_PROFILES
        extra_args = []

    stem = _output_stem(output_name, rover_obs)
    pos_path = os.path.join(output_dir, f"{stem}.pos")
    events_path = os.path.join(output_dir, f"{stem}_events.pos")
    if use_base:
        base = resolve_base_position(base_obs, base_lat, base_lon, base_alt, base_antenna_height)
    else:
        base = {"source": "none", "lat": None, "lon": None, "height": None,
                "description": "no base observations (rover-only single-point solution)"}
    rnx2rtkp, solver = ensure_rnx2rtkp(download=True)

    nav_files: List[str] = []
    if rover_nav and os.path.isfile(rover_nav):
        nav_files.append(os.path.abspath(rover_nav))
    else:
        nav_files.extend(find_nav_files(os.path.dirname(rover_obs))[:3])
    if base_nav and os.path.isfile(base_nav):
        nav_files.append(os.path.abspath(base_nav))
    elif base_obs:
        nav_files.extend(find_nav_files(os.path.dirname(base_obs))[:3])
    nav_unique: List[str] = []
    for n in nav_files:
        if n not in nav_unique:
            nav_unique.append(n)
    nav_unique = nav_unique[:6]

    if base.get("source") in ("rinex_header", "single_average"):
        try:
            base = check_base_against_average(base, average_base_position(rnx2rtkp, base_obs, nav_unique, output_dir))
        except Exception as exc:  # never block PPK over this check
            base = dict(base)
            base.setdefault("note", "")
            base["note"] += " (could not average the base's own fixes: %s)" % exc
    if use_base:
        base = tie_base_to_cors(base, base_obs, rover_obs, nav_unique, rnx2rtkp, output_dir)

    sidecar = _read_sidecar(pos_path)
    if (
        sidecar
        and sidecar.get("version") == PPK_PIPELINE_VERSION
        and sidecar.get("solver") == solver
        and sidecar.get("base_position", {}).get("source") == base.get("source")
        and all(abs(float(sidecar.get("base_position", {}).get(k) or 0.0) - float(base.get(k) or 0.0)) < 1e-7
                for k in ("lat", "lon"))
        and abs(float(sidecar.get("base_position", {}).get("height") or 0.0) - float(base.get("height") or 0.0)) < 1e-3
        and sidecar.get("settings") == user_settings
        and _cache_matches(pos_path, rover_obs, base_obs)
    ):
        result = _result(
            pos_path,
            events_path if os.path.isfile(events_path) else None,
            output_dir, rover_obs, base_obs,
            f"Reused existing PPK: {pos_path}", 0, cached=True,
        )
        result["ppk_report"] = sidecar
        result.update(_report_summary(sidecar))
        return result


    # Attempts are solved in a private temp folder; only the chosen solution
    # is copied into the trajectory folder.
    work_dir = tempfile.mkdtemp(prefix=f"parallax3d_ppk_{stem}_")
    workers = max(2, min(8, (os.cpu_count() or 2)))
    try:
        if ideaforge_mode:
            with ThreadPoolExecutor(max_workers=max(2, min(8, (os.cpu_count() or 2) // 2))) as pool:
                finishers = [_solve_profile(pool, rnx2rtkp, prof, base, work_dir, stem, rover_obs, base_obs,
                                            nav_unique, timeout_sec, extra_args) for prof in profiles]
                attempts = []
                for finish in finishers:
                    try:
                        attempts.append(finish())
                    except Exception as exc:  # noqa: BLE001  one failed profile never stops the others
                        attempts.append({"profile": "failed", "label": str(exc), "trajectory": {}, "camera_events": None})
            best, usable = choose_best_profile(attempts)
            if not usable:
                best = attempts[0]
        else:
          with ThreadPoolExecutor(max_workers=workers) as pool:
            primary = _solve_profile(pool, rnx2rtkp, profiles[0], base, work_dir, stem,
                                     rover_obs, base_obs, nav_unique, timeout_sec, extra_args)()
            attempts = [primary]
            best = primary
            if (_score(primary)[0] < PPK_TARGET_FIX_PERCENT and primary["trajectory"].get("epochs")
                    and len(profiles) > 1):
                pending = [
                    _solve_profile(pool, rnx2rtkp, prof, base, work_dir, stem,
                                   rover_obs, base_obs, nav_unique, timeout_sec, extra_args)
                    for prof in profiles[1:]
                ]
                reference = _read_fixed(primary["pos"])
                for finish in pending:
                    alt = finish()
                    agreement = _agreement(reference, _read_fixed(alt["pos"]))
                    alt["agreement_with_primary"] = agreement
                    alt["trusted"] = bool(agreement.get("agrees") or not agreement.get("checked"))
                    attempts.append(alt)
                    if alt["trusted"] and _score(alt) > _score(best):
                        best = alt

        if not best["trajectory"].get("epochs"):
            raise RuntimeError(
                "PPK did not produce a usable .pos file (no epoch solved -- check that the base "
                "observation covers the flight time).\n"
                f"Command: {best['command']}\nExit {best['exit_code']}\n{best['log']}"
            )

        for stale in (pos_path, events_path):
            if os.path.isfile(stale):
                os.remove(stale)
        shutil.copyfile(best["pos"], pos_path)
        if ideaforge_mode:
            from gnss.q6 import write_event_pos
            annotate_pos(pos_path, ["profile used: %s (%s)" % (best["profile"], best["label"])] + ALGORITHM_NOTES)
            has_events = False
            try:
                evs, ev_fix, ev_float = write_event_pos(pos_path, events_path, rover_obs)
                has_events = bool(evs)
                if has_events:
                    best["camera_events"] = {"epochs": len(evs), "fix_percent": round(100.0 * ev_fix / len(evs), 2),
                                             "float_percent": round(100.0 * ev_float / len(evs), 2)}
                else:
                    best["camera_events"] = None
                    if os.path.isfile(events_path):
                        os.remove(events_path)
            except Exception:  # noqa: BLE001  no event marks in this log: the trajectory is still valid
                has_events = False
        else:
            has_events = bool(best.get("events"))
            if has_events:
                shutil.copyfile(best["events"], events_path)
        time_trim = _apply_time_settings(pos_path, events_path if has_events else None, user_settings) \
            if user_settings else {}
        output_format = _write_output_format([pos_path, events_path if has_events else None], user_settings, base)

        score = _score(best)
        warnings: List[str] = []
        if base.get("warning"):
            warnings.append(base["warning"])
        if not use_base:
            warnings.append(
                "Base observations are off: rover-only single-point solution (about 1-5 m, no PPK fix). "
                "Turn Use base observations On for centimetre positions."
            )
        elif score[0] < PPK_TARGET_FIX_PERCENT:
            warnings.append(
                "Best PPK solution fixes %.1f%% of the %s (target %.0f%%). Usual causes: base far from the "
                "flight (long baseline), base data not covering the whole flight, or a single-frequency "
                "receiver." % (score[0], "camera events" if has_events else "trajectory", PPK_TARGET_FIX_PERCENT)
            )
        report = {
            "version": PPK_PIPELINE_VERSION,
            "solver": solver,
            "rover_obs": rover_obs,
            "base_obs": base_obs,
            "nav_files": nav_unique,
            "base_position": base,
            "settings": user_settings,
            "time_trim": time_trim,
            "output_format": output_format,
            "target_fix_percent": PPK_TARGET_FIX_PERCENT,
            "algorithm": (["Ideaforge algorithm (4 profiles)"] if ideaforge_mode else ["single profile, as set"]) + ALGORITHM_NOTES,
            "chosen_profile": best["profile"],
            "chosen_label": best["label"],
            "trajectory": best["trajectory"],
            "camera_events": best["camera_events"],
            "attempts": [_public(a) for a in attempts],
            "warnings": warnings,
        }
        try:
            with open(_sidecar_path(pos_path), "w", encoding="utf-8") as handle:
                json.dump(report, handle, indent=2, default=str)
        except OSError:
            pass
        result = _result(
            pos_path,
            events_path if has_events else None,
            output_dir, rover_obs, base_obs,
            best["log"], best["exit_code"], cached=False,
        )
        result["ppk_report"] = report
        result.update(_report_summary(report))
        return result
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)


def _report_summary(report: Dict) -> Dict:
    ev = report.get("camera_events") or {}
    base = report.get("base_position") or {}
    return {
        "events_fix_percent": ev.get("fix_percent") if ev.get("epochs") else None,
        "ppk_profile": report.get("chosen_profile"),
        "ppk_solver": report.get("solver"),
        "ppk_profile_label": report.get("chosen_label"),
        "base_position_source": base.get("source"),
        "base_position_description": base.get("description"),
        "ppk_warnings": report.get("warnings") or [],
        "ppk_attempts": len(report.get("attempts") or []),
        "ppk_algorithm": report.get("algorithm") or [],
    }
