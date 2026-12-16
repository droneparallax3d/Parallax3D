# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Drone -- drone GPS processing (PPK) and geotagging.

The flight folder is the one Utilities -> Create folder makes, filled by hand
(for example ``Flight1_Pre``)::

    CORS/                      optional CORS files
    IMAGES/                    the camera's photos (never changed)
    IMU/<log>.clicks.csv       BFLog camera trigger log (one row per photo)
    PPK/BASE/                  base RINEX (.26O + .26P/.26N ...), BaseCoordinates.txt
    PPK/ROVER/<log>.ubx        drone GNSS log (u-blox, with camera event marks)

Results go to a new folder beside it (``Flight1_Post``), laid out the way
the drone maker's own software lays out its output, so both can be compared and
used the same way::

    GEOTAG/IMAGES/             renamed copies of the photos, GPS in EXIF (optional)
    GEOTAG/processed_data.csv, geotagged_photos.csv, geotagged_agisoft.csv,
           events_rinex.csv, filelist.txt, IMU_data.csv, outputLog.txt
    IMU/  PPK/BASE/  PPK/ROVER/  (inputs copied, rover RINEX + .pos + _events.pos)

Step 1, ``run_gps``: .ubx -> RINEX, then kinematic PPK against the base with
several drone profiles (constellations, process noise for a multirotor's
accelerations), each solved forward and backward and combined by
gnss.drone_ppk; the profile with the most fixed camera events whose fixes agree
with another profile is kept.

Step 2, ``run_geotag``: every photo is paired with its trigger click (order /
camera clock), every click with its GNSS event mark (UTC click time vs GPST
mark), the antenna position at the mark is interpolated from the trajectory and
moved to the camera with the drone's attitude and the model's lever arm.
Pre-flight test shots (leading clicks logged with click rate 0) are copied but
not tagged, as the drone maker's software does. Every photo keeps its raw file name.
"""

from __future__ import annotations

import bisect
import csv
import io
import json
import math
import os
import re
import shutil
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta
from typing import Callable, Dict, List, Optional, Sequence, Tuple

# --------------------------------------------------------------------------
# Drone model data
# --------------------------------------------------------------------------

MODELS: Dict[str, Dict] = {
    "Drone": {
        # Camera relative to the GNSS antenna, body frame (x forward, y right,
        # z down), metres. Fitted to the drone maker's lever-arm corrected positions
        # (1244 photos, residual < 1.2 mm).
        "lever_arm_frd": (0.28866, -0.00229, 0.19107),
        "make": "ideaForge Technology Ltd.",
        "uav_type": "Q6-V2",
    },
}
DEFAULT_MODEL = "Drone"

IMAGE_EXTS = (".jpg", ".jpeg")
GPS_EPOCH = datetime(1980, 1, 6)
EVENT_DUPLICATE_SEC = 0.05     # u-blox can mark one shutter twice, a few ms apart: the first is kept
CLICK_EVENT_WINDOW = (-0.6, 1.6)  # event (UTC) - click second: clicks are logged truncated to the second
CAMERA_CLICK_TOL_SEC = 1.6

# PPK profiles for a multirotor. RTKLIB's default process noise for the
# dynamics model (0.1 m/s^2 horizontal, 0.01 vertical) is a car's; a drone
# turning at the end of each line needs ~1 m/s^2, or the filter rejects the
# carrier phase and loses its fix in every turn.
DRONE_DYNAMICS = {"stats-prnaccelh": "1", "stats-prnaccelv": "1"}
Q6_PROFILES = [
    {"name": "gps", "label": "GPS, drone dynamics",
     "options": {"pos1-navsys": "G", "pos1-elmask": "15", "pos2-gloarmode": "off", **DRONE_DYNAMICS}},
    {"name": "gps-galileo", "label": "GPS + Galileo + QZSS, drone dynamics",
     "options": {"pos1-navsys": "GEJ", "pos1-elmask": "15", "pos2-gloarmode": "off", **DRONE_DYNAMICS}},
    {"name": "gps-strong-dynamics", "label": "GPS, strong drone dynamics",
     "options": {"pos1-navsys": "G", "pos1-elmask": "15", "pos2-gloarmode": "off",
                 "stats-prnaccelh": "3", "stats-prnaccelv": "1"}},
    {"name": "all-glonass-ar-off", "label": "all constellations (GLONASS not fixed), drone dynamics",
     "options": {"pos1-navsys": "GREJC", "pos1-elmask": "15", "pos2-gloarmode": "off", **DRONE_DYNAMICS}},
    # The usual survey-software setup: GPS + Galileo + QZSS + BeiDou (+ SBAS), no GLONASS,
    # weak signals (< 35 dB-Hz) left out, BeiDou ambiguities fixed, dynamics model on.
    {"name": "multi-gnss-snr35", "label": "GPS + Galileo + QZSS + BeiDou + SBAS, SNR mask 35 dB-Hz",
     "options": {"pos1-navsys": "GSEJC", "pos1-elmask": "15", "pos2-gloarmode": "off", "pos2-bdsarmode": "on",
                 "pos1-snrmask_r": "on", "pos1-snrmask_b": "on",
                 "pos1-snrmask_L1": ",".join(["35"] * 9), "pos1-snrmask_L2": ",".join(["35"] * 9),
                 "pos1-dynamics": "on", **DRONE_DYNAMICS}},
]

Progress = Optional[Callable[[Dict], None]]


class Cancelled(Exception):
    pass


def _check(cancel: Optional[threading.Event]) -> None:
    if cancel is not None and cancel.is_set():
        raise Cancelled("Cancelled.")


def _say(progress: Progress, **update) -> None:
    if progress:
        progress(update)


# --------------------------------------------------------------------------
# Folder
# --------------------------------------------------------------------------

def flight_label(folder: str) -> str:
    """'Flight1_Pre' -> 'Flight1'."""
    name = os.path.basename(os.path.normpath(folder)).strip()
    name = re.sub(r"[\s_-]*(pre|post)$", "", name, flags=re.IGNORECASE).strip(" _-")
    return name or "Flight"


def default_output_dir(folder: str) -> str:
    folder = os.path.abspath(folder)
    return os.path.join(os.path.dirname(folder), flight_label(folder) + "_Post")


def _files(folder: str, test) -> List[str]:
    if not os.path.isdir(folder):
        return []
    return sorted(os.path.join(folder, f) for f in os.listdir(folder)
                  if os.path.isfile(os.path.join(folder, f)) and test(f.lower()))


def _rinex_kind(name: str) -> Optional[str]:
    lower = name.lower()
    if lower.endswith(".obs"):
        return "obs"
    if lower.endswith(".nav"):
        return "nav"
    ext = os.path.splitext(lower)[1]
    if len(ext) == 4 and ext[1:3].isdigit():
        return "obs" if ext[3] == "o" else "nav" if ext[3] in "pngcljhqib" else None
    if lower.endswith(".rnx"):
        return "obs" if "_mo." in lower or "_go." in lower or "_ro." in lower or "_eo." in lower else "nav"
    return None


def _find_dir(folder: str, *names: str) -> str:
    """Case-insensitive sub-folder lookup ('PPK', 'BASE')."""
    here = folder
    for name in names:
        hit = None
        if os.path.isdir(here):
            for entry in os.listdir(here):
                if entry.lower() == name.lower() and os.path.isdir(os.path.join(here, entry)):
                    hit = os.path.join(here, entry)
                    break
        here = hit or os.path.join(here, name)
    return here


def read_base_coordinates(path: str) -> Dict:
    """BaseCoordinates.txt (INI-like, as written by the drone maker's software / the Create-folder template)."""
    out: Dict = {}
    if not path or not os.path.isfile(path):
        return out
    section = ""
    with open(path, "r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            line = line.strip()
            if line.startswith("[") and line.endswith("]"):
                section = line[1:-1].strip().lower()
                continue
            if "=" not in line:
                continue
            key, value = [p.strip() for p in line.split("=", 1)]
            try:
                number = float(value)
            except ValueError:
                number = None
            if section == "antenna height":
                if key.lower().startswith("tripod"):
                    out["antenna_height"] = number
                elif key.lower().startswith("base"):
                    out["antenna_offset"] = number
            elif section == "degree decimal":
                out[{"latitude": "lat", "longitude": "lon", "altitude": "height"}.get(key.lower(), key)] = number
            elif section == "project" and key.lower() == "projectid":
                out["project_id"] = value
    if not any(out.get(k) for k in ("lat", "lon")):
        for k in ("lat", "lon", "height"):
            out.pop(k, None)
    return out


def _image_files(folder: str) -> List[str]:
    return _files(folder, lambda n: n.endswith(IMAGE_EXTS))


def _pair_flights(sources: List[str], clicks: List[str]):
    """One flight = one drone log + its clicks file. A clicks file belongs to the log whose
    name it starts with (261017_113637.ubx <-> 261017_113637.clicks.csv); logs left without
    one take the leftover clicks files in order when the counts line up. Returns
    (flights, clicks files that belong to no log)."""
    flights, used = [], set()
    for src in sources:
        stem = os.path.splitext(os.path.basename(src))[0].lower()
        mine = next((c for c in clicks if c not in used and os.path.basename(c).lower().startswith(stem)), None)
        if mine:
            used.add(mine)
        flights.append({"rover": src, "clicks": mine})
    free = [c for c in clicks if c not in used]
    lonely = [f for f in flights if not f["clicks"]]
    if lonely and len(lonely) == len(free):
        for f, c in zip(lonely, free):
            f["clicks"] = c
        free = []
    return flights, free


def scan_flight(folder: str) -> Dict:
    """What the flight folder holds, for the window's checklist."""
    folder = os.path.abspath(os.path.expanduser((folder or "").strip().strip('"')))
    if not os.path.isdir(folder):
        raise FileNotFoundError("Folder not found: %s" % folder)
    base_dir = _find_dir(folder, "PPK", "BASE")
    rover_dir = _find_dir(folder, "PPK", "ROVER")
    imu_dir = _find_dir(folder, "IMU")
    img_dir = _find_dir(folder, "IMAGES")
    cors_dir = _find_dir(folder, "CORS")

    base_files = _files(base_dir, lambda n: _rinex_kind(n) is not None)
    base_obs = [p for p in base_files if _rinex_kind(os.path.basename(p)) == "obs"]
    base_nav = [p for p in base_files if _rinex_kind(os.path.basename(p)) == "nav"]
    base_obs.sort(key=lambda p: -os.path.getsize(p))
    rover_ubx = _files(rover_dir, lambda n: n.endswith(".ubx"))
    rover_obs = [p for p in _files(rover_dir, lambda n: _rinex_kind(n) == "obs")]
    rover_nav = [p for p in _files(rover_dir, lambda n: _rinex_kind(n) == "nav")]
    clicks = _files(imu_dir, lambda n: n.endswith(".clicks.csv")) or _files(imu_dir, lambda n: n.endswith(".csv"))
    flights, unused_clicks = _pair_flights(rover_ubx or rover_obs, clicks)
    images = _image_files(img_dir)
    coords_file = os.path.join(base_dir, "BaseCoordinates.txt")
    coords = read_base_coordinates(coords_file)
    click_meta: Dict = {}
    click_count = 0
    for path in clicks:
        try:
            meta, rows = parse_clicks(path)
            click_count += len(rows)
            if not click_meta:
                click_meta = meta
        except Exception as exc:  # noqa: BLE001
            click_meta = click_meta or {"error": str(exc)}
    image_bytes = sum(os.path.getsize(p) for p in images)

    def item(key, label, paths, detail=None, required=True):
        return {"key": key, "label": label, "ok": bool(paths), "required": required,
                "files": [os.path.relpath(p, folder) for p in paths], "detail": detail}

    items = [
        item("base_obs", "Base RINEX", base_obs),
        item("base_nav", "Base navigation", base_nav, required=False),
        item("rover", "Drone GPS log", rover_ubx or rover_obs[:1],
             "%d flights" % len(flights) if len(flights) > 1 else None),
        item("clicks", "Camera clicks", clicks, "%d clicks" % click_count if clicks else None),
        item("images", "Photos", images[:1], "%d JPG · %.1f GB" % (len(images), image_bytes / 1e9) if images else None),
    ]
    missing = [i["label"] for i in items if i["required"] and not i["ok"]]
    warnings = []
    for f in flights:
        if not f["clicks"]:
            warnings.append("%s has no clicks file of its own: its photos cannot be geotagged." % os.path.basename(f["rover"]))
    for c in unused_clicks:
        warnings.append("%s does not belong to any drone log and is not used." % os.path.basename(c))
    previous = load_gps_result(default_output_dir(folder), folder)
    return {
        "base_header": base_header_position(base_obs[0]) if base_obs else None,
        "previous_gps": previous,
        "folder": folder,
        "flight": flight_label(folder),
        "output_dir": default_output_dir(folder),
        "items": items,
        "missing": missing,
        "ready": not missing,
        "warnings": warnings,
        "flights": [{"rover": f["rover"], "clicks": f["clicks"]} for f in flights],
        "base_files": base_obs,
        "base_obs": base_obs[0] if base_obs else None,
        "base_nav": base_nav,
        "rover_ubx": rover_ubx[0] if rover_ubx else None,
        "rover_obs": rover_obs[0] if rover_obs and not rover_ubx else None,
        "rover_nav": rover_nav,
        "clicks": (flights[0]["clicks"] if flights and flights[0]["clicks"] else (clicks[0] if clicks else None)),
        "click_count": click_count,
        "uav_id": click_meta.get("UavID"),
        "images_dir": img_dir,
        "image_count": len(images),
        "image_bytes": image_bytes,
        "cors_files": [os.path.relpath(p, folder) for p in _files(cors_dir, lambda n: True)],
        "base_coordinates": coords,
        "base_coordinates_file": coords_file if os.path.isfile(coords_file) else None,
    }


# --------------------------------------------------------------------------
# Inputs
# --------------------------------------------------------------------------

def base_header_position(obs_path: str) -> Optional[Dict]:
    """The base file's own idea of where it is (RINEX header APPROX POSITION, the
    marker) and its antenna height (ANTENNA: DELTA H) -- approximate, metres."""
    try:
        from gnss.drone_ppk import _ecef_to_llh, read_rinex_station

        st = read_rinex_station(obs_path)
    except Exception:  # noqa: BLE001
        return None
    xyz = st.get("xyz")
    if not xyz or not any(xyz):
        return None
    lat, lon, h = _ecef_to_llh(*xyz)
    dh = (st.get("delta_hen") or (0.0, 0.0, 0.0))[0]
    return {"lat": round(lat, 9), "lon": round(lon, 9), "height": round(h, 4), "antenna_height": round(float(dh), 4),
            "receiver": st.get("receiver") or "", "antenna": st.get("antenna") or "", "marker": st.get("marker") or "",
            "xyz": [round(v, 4) for v in xyz], "file": os.path.basename(obs_path)}


def parse_clicks(path: str) -> Tuple[Dict[str, str], List[Dict]]:
    """BFLog .clicks.csv: a metadata line (key,value,...), a header, one row per trigger."""
    with open(path, "r", encoding="utf-8-sig", errors="ignore") as handle:
        lines = [l.strip() for l in handle if l.strip()]
    if len(lines) < 2:
        raise ValueError("The clicks file has no trigger rows: %s" % path)
    meta: Dict[str, str] = {}
    start = 0
    first = [c.strip() for c in lines[0].split(",")]
    if first and not first[0].replace(".", "").lstrip("-").isdigit() and "imagenumber" not in lines[0].lower().replace(" ", ""):
        for k in range(0, len(first) - 1, 2):
            meta[first[k]] = first[k + 1]
        start = 1
    header = [c.strip().lower() for c in lines[start].split(",")]
    col = {name: i for i, name in enumerate(header)}
    need = ("psi", "the", "phi", "imagenumber", "gpstime")
    if not all(n in col for n in need):
        raise ValueError("Unexpected clicks header in %s (need %s)." % (os.path.basename(path), ", ".join(need)))
    rows: List[Dict] = []
    for line in lines[start + 1:]:
        parts = [c.strip() for c in line.split(",")]
        if len(parts) < len(header) - 1:
            continue
        try:
            gt = parts[col["gpstime"]].split(".")[0].zfill(6)
            rows.append({
                "health": parts[col.get("camerahealth", 0)],
                "psi": int(float(parts[col["psi"]])), "the": int(float(parts[col["the"]])),
                "phi": int(float(parts[col["phi"]])),
                "number": int(float(parts[col["imagenumber"]])),
                "gpstime": gt,
                "tod": int(gt[0:2]) * 3600 + int(gt[2:4]) * 60 + int(gt[4:6]),
                "systick": parts[col["systick"]] if "systick" in col else "",
                "clickrate": int(float(parts[col["clickrate"]])) if "clickrate" in col and parts[col["clickrate"]] else 1,
                "reserved": parts[col["reserved"]] if "reserved" in col and col["reserved"] < len(parts) else "",
            })
        except (ValueError, IndexError):
            continue
    # times of day -> seconds since the log's first day (a flight across midnight keeps counting)
    day = 0
    prev = None
    for r in rows:
        if prev is not None and r["tod"] + day < prev - 43200:
            day += 86400
        r["utc_sod"] = r["tod"] + day
        prev = r["utc_sod"]
    return meta, rows


def _gpst(week: int, tow: float) -> float:
    return week * 604800.0 + tow


def _gpst_from_datetime(t: datetime) -> float:
    return (t - GPS_EPOCH).total_seconds()


def read_event_marks(obs_path: str) -> List[float]:
    """Camera event marks (RINEX epoch flag 5) as GPST seconds since 1980-01-06,
    duplicates (two marks a few ms apart for one shutter) reduced to the first."""
    marks: List[float] = []
    with open(obs_path, "r", encoding="latin-1", errors="ignore") as handle:
        for line in handle:
            if line.startswith(">") and len(line) > 32 and line[31:32] == "5":
                try:
                    y, mo, d, h, mi = (int(line[2:6]), int(line[7:9]), int(line[10:12]), int(line[13:15]), int(line[16:18]))
                    s = float(line[18:29])
                except ValueError:
                    continue
                marks.append(_gpst_from_datetime(datetime(y, mo, d, h, mi)) + s)
    marks.sort()
    out: List[float] = []
    for t in marks:
        if out and t - out[-1] < EVENT_DUPLICATE_SEC:
            continue
        out.append(t)
    return out


def _read_pos(path: str):
    """Trajectory rows (sorted) from a week/tow llh .pos file."""
    from gnss.drone_ppk import _read_rows

    header, rows = _read_rows(path)
    keys = sorted(rows)
    return header, keys, [rows[k] for k in keys]


def _interpolate(keys: List[float], rows: List[Dict], t: float, max_gap: float = 1.5) -> Optional[Dict]:
    """Antenna position at time t, linear between the two trajectory epochs around it
    (how RTKLIB places its own _events.pos rows)."""
    i = bisect.bisect_left(keys, t)
    if i < len(keys) and abs(keys[i] - t) < 1e-4:
        r = dict(rows[i])
        return r
    if i == 0 or i >= len(keys):
        return None
    a, b = rows[i - 1], rows[i]
    t0, t1 = keys[i - 1], keys[i]
    if t1 - t0 > max_gap:
        return None
    w = (t - t0) / (t1 - t0)
    from gnss.drone_ppk import _q_rank

    worse = a if _q_rank(a["q"]) >= _q_rank(b["q"]) else b
    near = a if w < 0.5 else b
    return {
        "lat": a["lat"] + w * (b["lat"] - a["lat"]), "lon": a["lon"] + w * (b["lon"] - a["lon"]),
        "h": a["h"] + w * (b["h"] - a["h"]), "q": worse["q"], "ns": min(a["ns"], b["ns"]),
        "sd": list(near["sd"]), "age": near.get("age", 0.0), "ratio": min(a.get("ratio", 0.0), b.get("ratio", 0.0)),
    }


# --------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------

_A = 6378137.0
_F = 1 / 298.257223563
_E2 = _F * (2 - _F)


def _ecef(lat: float, lon: float, h: float) -> Tuple[float, float, float]:
    la, lo = math.radians(lat), math.radians(lon)
    n = _A / math.sqrt(1 - _E2 * math.sin(la) ** 2)
    return ((n + h) * math.cos(la) * math.cos(lo), (n + h) * math.cos(la) * math.sin(lo), (n * (1 - _E2) + h) * math.sin(la))


def _llh(x: float, y: float, z: float) -> Tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1 - _E2))
    h = 0.0
    for _ in range(8):
        n = _A / math.sqrt(1 - _E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1 - _E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def lever_arm_correct(lat: float, lon: float, h: float, yaw: float, pitch: float, roll: float,
                      lever_frd: Sequence[float]) -> Tuple[float, float, float]:
    """Camera position from the antenna position: lever arm (body x fwd, y right,
    z down) rotated by yaw / pitch / roll (degrees, ZYX) into north-east-down."""
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    bx, by, bz = lever_frd
    n = cy * cp * bx + (cy * sp * sr - sy * cr) * by + (cy * sp * cr + sy * sr) * bz
    e = sy * cp * bx + (sy * sp * sr + cy * cr) * by + (sy * sp * cr - cy * sr) * bz
    d = -sp * bx + cp * sr * by + cp * cr * bz
    la, lo = math.radians(lat), math.radians(lon)
    east = (-math.sin(lo), math.cos(lo), 0.0)
    north = (-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la))
    up = (math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la))
    x, y, z = _ecef(lat, lon, h)
    x += e * east[0] + n * north[0] - d * up[0]
    y += e * east[1] + n * north[1] - d * up[1]
    z += e * east[2] + n * north[2] - d * up[2]
    return _llh(x, y, z)


# --------------------------------------------------------------------------
# Step 1: GPS processing
# --------------------------------------------------------------------------

def _rtk_tools():
    from gnss.rtklib import ensure_rnx2rtkp

    return ensure_rnx2rtkp(download=True)


def _sidecar(output_dir: str) -> str:
    return os.path.join(output_dir, "PPK", "ROVER", "parallax3d_q6_gps.json")


def load_gps_result(output_dir: str, folder: Optional[str] = None) -> Optional[Dict]:
    """The last GPS processing of this flight (so the window can continue at step 2)."""
    path = _sidecar(output_dir)
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return None
    if folder and os.path.normcase(os.path.abspath(data.get("folder") or "")) != os.path.normcase(os.path.abspath(folder)):
        return None
    if not (os.path.isfile(data.get("pos_file") or "") and os.path.isfile(data.get("rover_obs") or "")):
        return None
    return data


def _pick_base(base_files: List[str], rover_src: str) -> str:
    """The base file that covers most of this drone log's time (the largest file when
    times cannot be read), so several base files and several flights go together."""
    if len(base_files) <= 1:
        return base_files[0]
    from gnss.obs_span import observation_span

    try:
        rs = observation_span(rover_src)
        r0, r1 = rs.get("start"), rs.get("end")
    except Exception:  # noqa: BLE001
        r0 = r1 = None
    best, best_overlap = base_files[0], -1.0
    for path in base_files:
        overlap = 0.0
        if r0 is not None and r1 is not None:
            try:
                bs = observation_span(path)
                b0, b1 = bs.get("start"), bs.get("end")
                if b0 is not None and b1 is not None:
                    overlap = max(0.0, (min(r1, b1) - max(r0, b0)).total_seconds())
            except Exception:  # noqa: BLE001
                overlap = 0.0
        if overlap > best_overlap:
            best, best_overlap = path, overlap
    return best


def _scaled(progress: Progress, i: int, n: int) -> Progress:
    """Progress of flight i of n as a share of the whole job."""
    if progress is None or n <= 1:
        return progress

    def inner(update: Dict) -> None:
        update = dict(update)
        if update.get("fraction") is not None:
            update["fraction"] = (i + float(update["fraction"])) / n
        if update.get("text"):
            update["text"] = "Flight %d of %d: %s" % (i + 1, n, update["text"])
        progress(update)
    return inner


def run_gps(folder: str, antenna_height: float, antenna_offset: float, lat: float, lon: float, height: float,
            output_dir: Optional[str] = None, base_mode: Optional[str] = None, progress: Progress = None,
            cancel: Optional[threading.Event] = None, settings: Optional[Dict] = None) -> Dict:
    """Every drone log in PPK/ROVER -> RINEX -> PPK against the base file that covers it;
    several flights are merged into one trajectory. Writes into <output>/PPK/ROVER."""
    started = time.time()
    scan = scan_flight(folder)
    if not scan["base_obs"]:
        raise FileNotFoundError("No base RINEX observation (.26O) in PPK\\BASE.")
    if not (scan["rover_ubx"] or scan["rover_obs"]):
        raise FileNotFoundError("No drone GPS log (.ubx) in PPK\\ROVER.")
    for name, value in (("Antenna height", antenna_height), ("Offset", antenna_offset),
                        ("Latitude", lat), ("Longitude", lon), ("Height", height)):
        if value is None or not isinstance(value, (int, float)) or math.isnan(float(value)):
            raise ValueError("%s is required." % name)
    if not (0.0 <= antenna_height < 10.0 and -1.0 < antenna_offset < 1.0):
        raise ValueError("Antenna height must be 0-10 m and offset within ±1 m.")
    out = os.path.abspath(output_dir or scan["output_dir"])
    os.makedirs(os.path.join(out, "PPK", "ROVER"), exist_ok=True)
    flights = scan.get("flights") or [{"rover": scan["rover_ubx"] or scan["rover_obs"], "clicks": scan.get("clicks")}]
    bases = scan.get("base_files") or [scan["base_obs"]]
    results: List[Dict] = []
    for i, fl in enumerate(flights):
        _check(cancel)
        one = _gps_one(scan, fl["rover"], _pick_base(bases, fl["rover"]), antenna_height, antenna_offset,
                       lat, lon, height, out, _scaled(progress, i, len(flights)), cancel, settings=settings)
        one["clicks"] = fl.get("clicks")
        results.append(one)
    result = results[0] if len(results) == 1 else _merge_flights(results, scan, out)
    result["flights"] = [{"rover_obs": r["rover_obs"], "clicks": r.get("clicks"), "pos_file": r["pos_file"],
                          "events_file": r["events_file"], "base_obs": r["base_obs"], "epochs": r["epochs"],
                          "fix_percent": r["fix_percent"], "events": r["events"]} for r in results]
    result["seconds"] = round(time.time() - started, 1)
    result["inputs"] = {"antenna_height": antenna_height, "antenna_offset": antenna_offset,
                        "lat": lat, "lon": lon, "height": height, "base_mode": base_mode or "dd",
                        "settings": settings or None}
    with open(_sidecar(out), "w", encoding="utf-8") as handle:
        json.dump(result, handle, default=str)
    _say(progress, phase="done", fraction=1.0,
         text="GPS processed" if len(results) == 1 else "GPS processed (%d flights)" % len(results))
    return result


def _gps_one(scan: Dict, rover_src: str, base_obs: str, antenna_height: float, antenna_offset: float,
             lat: float, lon: float, height: float, out: str, progress: Progress,
             cancel: Optional[threading.Event], settings: Optional[Dict] = None) -> Dict:
    """One drone log: RINEX -> PPK against `base_obs`. Writes <stem>.pos / <stem>_events.pos in PPK/ROVER."""
    import importlib
    import gnss.drone_ppk as dp

    rover_dir = os.path.join(out, "PPK", "ROVER")
    os.makedirs(rover_dir, exist_ok=True)

    # 1. Rover RINEX
    _say(progress, phase="convert", text="Converting the drone log to RINEX…", fraction=0.02)
    if rover_src.lower().endswith(".ubx"):
        u2r = importlib.import_module("gnss.ubx_to_rinex")
        stem = os.path.splitext(os.path.basename(rover_src))[0]
        for stale in (os.path.join(rover_dir, stem + ".obs"), os.path.join(rover_dir, stem + ".nav")):
            if os.path.isfile(stale) and os.path.getmtime(stale) < os.path.getmtime(rover_src):
                os.remove(stale)
        conv = u2r.ubx_to_rinex(rover_src, output_dir=rover_dir)
        rover_obs, rover_nav = conv["obs_file"], conv.get("nav_file")
    else:
        stem = os.path.splitext(os.path.basename(rover_src))[0]
        rover_obs = rover_src
        rover_nav = scan["rover_nav"][0] if scan["rover_nav"] else None
    _check(cancel)

    # 2. Base antenna position = entered ground mark + tripod height + antenna offset
    ant_total = float(antenna_height) + float(antenna_offset)
    base = dp.resolve_base_position(base_obs, float(lat), float(lon), float(height) + ant_total)
    base["ground_height"] = float(height)
    base["antenna_height"] = float(antenna_height)
    base["antenna_offset"] = float(antenna_offset)
    navs = ([rover_nav] if rover_nav else []) + list(scan["base_nav"])
    navs = [n for i, n in enumerate(navs) if n and n not in navs[:i]][:6]
    rnx2rtkp, solver = _rtk_tools()

    # 3. Profiles, in parallel
    work = os.path.join(rover_dir, "_ppk_work")
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work, exist_ok=True)
    done = [0]
    # Processing settings from the window (None = the built-in Q6 profiles). The
    # user's settings become the primary profile (+ its one-change fallbacks),
    # each still with the multirotor process noise.
    user = dp.normalize_ppk_settings(settings) if settings else None
    profiles = ([dict(p, options={**DRONE_DYNAMICS, **p["options"]}) for p in dp._settings_profiles(user)]
                if user else Q6_PROFILES)
    total = len(profiles)
    _say(progress, phase="ppk", text="Solving PPK (%d profiles, forward + backward)…" % total, fraction=0.08)
    results: List[Dict] = []
    try:
        # Half the cores at most: PPK must not take the whole PC.
        with ThreadPoolExecutor(max_workers=max(2, min(8, (os.cpu_count() or 2) // 2))) as pool:
            finishers = [dp._solve_profile(pool, rnx2rtkp, prof, base, work, stem, rover_obs, base_obs,
                                           navs, 3600) for prof in profiles]
            for finish in finishers:
                try:
                    res = finish()
                except Exception as exc:  # noqa: BLE001  one failed profile never stops the others
                    res = {"profile": "failed", "label": str(exc), "trajectory": {}, "camera_events": None}
                results.append(res)
                done[0] += 1
                _say(progress, phase="ppk", fraction=0.08 + 0.8 * done[0] / total,
                     text="Solving PPK… %d of %d profiles done" % (done[0], total))
                _check(cancel)
        best, usable = dp.choose_best_profile(results)
        if not usable:
            raise RuntimeError("PPK produced no solution. Check that the base file covers the flight time.\n%s"
                               % ((results[0].get("log") or "")[-800:] if results else ""))

        pos_path = os.path.join(rover_dir, stem + ".pos")
        events_path = os.path.join(rover_dir, stem + "_events.pos")
        shutil.copyfile(best["pos"], pos_path)
        dp.annotate_pos(pos_path, ["profile used: %s (%s)" % (best["profile"], best["label"])] + dp.ALGORITHM_NOTES)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    _check(cancel)

    # 4. Camera events at the shutter marks, interpolated on the trajectory
    _say(progress, phase="events", text="Placing the camera events…", fraction=0.92)
    header, keys, rows = _read_pos(pos_path)
    events, ev_fix, ev_float = write_event_pos(pos_path, events_path, rover_obs)

    q_count: Dict[int, int] = {}
    for r in rows:
        q_count[r["q"]] = q_count.get(r["q"], 0) + 1
    n = len(rows) or 1
    step = max(1, len(rows) // 1500)  # enough for the map; every non-fixed epoch is kept
    points = [{"lat": round(r["lat"], 9), "lon": round(r["lon"], 9), "q": r["q"], "alt": round(r["h"], 3)}
              for i, r in enumerate(rows) if i % step == 0 or r["q"] != 1]
    first, last = (keys[0], keys[-1]) if keys else (0.0, 0.0)
    result = {
        "folder": scan["folder"], "output_dir": out, "flight": scan["flight"],
        "rover_obs": rover_obs, "rover_nav": rover_nav, "base_obs": base_obs, "nav_files": navs,
        "pos_file": pos_path, "events_file": events_path,
        "base": base, "solver": solver,
        "profile": best["profile"], "profile_label": best["label"],
        "attempts": [{"profile": r["profile"], "label": r["label"], "trajectory": r.get("trajectory"),
                      "camera_events": r.get("camera_events"), "seconds": r.get("seconds")} for r in results],
        "epochs": len(rows),
        "fix_percent": round(100.0 * q_count.get(1, 0) / n, 2),
        "float_percent": round(100.0 * q_count.get(2, 0) / n, 2),
        "single_percent": round(100.0 * sum(v for k, v in q_count.items() if k not in (1, 2)) / n, 2),
        "events": len(events), "events_fix_percent": round(100.0 * ev_fix / len(events), 2) if events else None,
        "events_float_percent": round(100.0 * ev_float / len(events), 2) if events else None,
        "events_single_percent": round(100.0 * (len(events) - ev_fix - ev_float) / len(events), 2) if events else None,
        "start_gpst": _fmt_gpst(first), "end_gpst": _fmt_gpst(last), "duration_sec": round(last - first, 1),
        "points": points,
    }
    return result


def _data_lines(path: str) -> List[Tuple[Tuple[int, float], str]]:
    rows = []
    with open(path, "r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            if line.startswith("%") or not line.strip():
                continue
            parts = line.split()
            try:
                rows.append(((int(parts[0]), float(parts[1])), line.rstrip("\n")))
            except (ValueError, IndexError):
                continue
    return rows


def _merge_flights(results: List[Dict], scan: Dict, out: str) -> Dict:
    """One trajectory and one event file from several flights (each solved on its own)."""
    rover_dir = os.path.join(out, "PPK", "ROVER")
    stem = "%s_all_flights" % scan["flight"]
    pos_path = os.path.join(rover_dir, stem + ".pos")
    events_path = os.path.join(rover_dir, stem + "_events.pos")
    names = ", ".join(os.path.basename(r["rover_obs"]) for r in results)
    for kind, path in (("pos_file", pos_path), ("events_file", events_path)):
        lines = []
        for r in results:
            lines.extend(_data_lines(r[kind]))
        lines.sort(key=lambda x: x[0])
        with open(results[0][kind], "r", encoding="utf-8", errors="ignore") as handle:
            header = [l.rstrip("\n") for l in handle if l.startswith("%")]
        with open(path, "w", encoding="utf-8") as handle:
            for line in header:
                if line.startswith("%  GPST") or line.startswith("%  UTC") or line.startswith("%  JST"):
                    handle.write("%% parallax3d: %d flights merged (%s)\n" % (len(results), names))
                handle.write(line + "\n")
            for _, line in lines:
                handle.write(line + "\n")
    _, keys, rows = _read_pos(pos_path)
    ev_q = [int(l.split()[5]) for _, l in _data_lines(events_path)]
    q_count: Dict[int, int] = {}
    for r in rows:
        q_count[r["q"]] = q_count.get(r["q"], 0) + 1
    n = len(rows) or 1
    step = max(1, len(rows) // 1500)
    points = [{"lat": round(r["lat"], 9), "lon": round(r["lon"], 9), "q": r["q"], "alt": round(r["h"], 3)}
              for i, r in enumerate(rows) if i % step == 0 or r["q"] != 1]
    first, last = (keys[0], keys[-1]) if keys else (0.0, 0.0)
    ne = len(ev_q)
    merged = dict(results[0])
    merged.update({
        "pos_file": pos_path, "events_file": events_path,
        "rover_obs_list": [r["rover_obs"] for r in results],
        "attempts": [a for r in results for a in r["attempts"]],
        "epochs": len(rows),
        "fix_percent": round(100.0 * q_count.get(1, 0) / n, 2),
        "float_percent": round(100.0 * q_count.get(2, 0) / n, 2),
        "single_percent": round(100.0 * sum(v for k, v in q_count.items() if k not in (1, 2)) / n, 2),
        "events": ne,
        "events_fix_percent": round(100.0 * sum(1 for q in ev_q if q == 1) / ne, 2) if ne else None,
        "events_float_percent": round(100.0 * sum(1 for q in ev_q if q == 2) / ne, 2) if ne else None,
        "events_single_percent": round(100.0 * sum(1 for q in ev_q if q not in (1, 2)) / ne, 2) if ne else None,
        "start_gpst": _fmt_gpst(first), "end_gpst": _fmt_gpst(last), "duration_sec": round(last - first, 1),
        "points": points,
    })
    return merged


def _fmt_gpst(t: float) -> str:
    return (GPS_EPOCH + timedelta(seconds=t)).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3] if t else ""


def write_event_pos(pos_path: str, events_path: str, rover_obs: str):
    """Camera events at the shutter marks of the rover log, interpolated on the trajectory
    (the Drone way; Custom uses it too). Returns (events, fixed count, float count)."""
    header, keys, rows = _read_pos(pos_path)
    marks = read_event_marks(rover_obs)
    events = []
    for t in marks:
        r = _interpolate(keys, rows, t)
        if r is not None:
            r["t"] = t
            events.append(r)
    _write_pos_rows(events_path, header, events, "camera events (first of each shutter's marks), "
                    "interpolated on the trajectory")
    return events, sum(1 for r in events if r["q"] == 1), sum(1 for r in events if r["q"] == 2)


def _write_pos_rows(path: str, header: List[str], rows: List[Dict], note: str) -> None:
    with open(path, "w", encoding="utf-8") as handle:
        for line in header:
            if line.startswith("%  GPST"):
                handle.write("%% parallax3d: %s\n" % note)
            handle.write(line + "\n")
        for r in rows:
            week = int(r["t"] // 604800)
            tow = r["t"] - week * 604800
            sd = (list(r["sd"]) + [0.0] * 6)[:6]
            handle.write("%4d %10.3f %14.9f %14.9f %10.4f %3d %3d %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f %6.2f %6.1f\n"
                         % (week, tow, r["lat"], r["lon"], r["h"], r["q"], r["ns"], *sd, r.get("age", 0.0), r.get("ratio", 0.0)))


# --------------------------------------------------------------------------
# Step 2: geotagging
# --------------------------------------------------------------------------

def _camera_time(path: str) -> Optional[datetime]:
    try:
        from PIL import Image

        with Image.open(path) as img:
            exif = img.getexif()
            sub = exif.get_ifd(0x8769) if hasattr(exif, "get_ifd") else {}
            raw = sub.get(0x9003) or exif.get(0x0132)
            frac = sub.get(0x9291) or ""
        if not raw:
            return None
        t = datetime.strptime(str(raw).strip()[:19], "%Y:%m:%d %H:%M:%S")
        if frac and str(frac).strip().isdigit():
            t += timedelta(seconds=float("0." + str(frac).strip()))
        return t
    except Exception:  # noqa: BLE001
        return None


def _pair_images_clicks(images: List[Dict], clicks: List[Dict]) -> Tuple[List[Optional[int]], str]:
    """Index of the click for each photo (None = the photo has no click).

    Same count and same rhythm -> one-to-one in order. Otherwise (a shot the
    camera missed, or a photo the log missed) the two sequences are aligned on
    the camera clock: the clock offset is the most common photo-minus-click
    difference, then the best monotonic pairing is found over the whole flight
    (most pairs, smallest residuals), so neighbouring clicks one second apart
    cannot swap photos the way a nearest-click search can."""
    n_img, n_clk = len(images), len(clicks)
    times = [im["camera_time"] for im in images]
    have_times = all(t is not None for t in times)
    if have_times and n_img and n_clk:
        cam = [(t - times[0]).total_seconds() for t in times]
        clk = [c["utc_sod"] - clicks[0]["utc_sod"] for c in clicks]
        # The flight controller's tick times each click to the millisecond (the
        # logged UTC second is truncated). On that clock a photo's whole-second
        # camera time sits inside a fixed one-second window, so shots one second
        # apart cannot be confused.
        ticks = [_tick(c) for c in clicks]
        precise = all(t is not None for t in ticks) and n_clk >= 10
        if precise:
            t0 = ticks[0]
            rel = [t - t0 for t in ticks]
            mx, my = sum(rel) / n_clk, sum(clk) / n_clk
            sxx = sum((x - mx) ** 2 for x in rel)
            b = sum((x - mx) * (y - my) for x, y in zip(rel, clk)) / sxx if sxx else 1.0
            if 0.95 < b < 1.05 and all(rel[k + 1] >= rel[k] for k in range(n_clk - 1)):
                fit = [my + b * (x - mx) for x in rel]
                if max(abs(f - c) for f, c in zip(fit, clk)) < 3.0:
                    clk = fit
                else:
                    precise = False
            else:
                precise = False
        if n_img == n_clk:
            ok = sum(1 for a, b in zip(cam, clk) if abs(a - b) <= 2.5)
            if ok >= 0.95 * n_img:
                return list(range(n_img)), "one photo per click, in order (camera clock agrees)"
        # Clock offset by cross-correlating the two shot rhythms: at the true
        # offset nearly every photo has a click within a second; one or two
        # clicks off, the irregular intervals leave many photos without one.
        def hits(off: float, tol: float = 1.1) -> int:
            n = 0
            for c in cam:
                k = bisect.bisect_left(clk, c - off - tol)
                if k < n_clk and clk[k] <= c - off + tol:
                    n += 1
            return n

        span = int(max(cam[-1], clk[-1])) + 1
        coarse = max(range(-span, span + 1, 1) if span <= 3000 else range(-3000, 3001), key=hits)
        best_off = coarse
        best_pairs, _score = _align([c - best_off for c in cam], clk, 1.2)
        # The camera clock drifts against the flight controller's (about 1 s per
        # 40 min here): fit camera = a + b * click on the first pairing, then
        # pair again on the corrected clock with a tight tolerance.
        rate = 1.0
        for _round in range(2):
            pts = [(clk[j], cam[i]) for i, j in enumerate(best_pairs or []) if j is not None]
            if len(pts) < 10:
                break
            mx = sum(x for x, _ in pts) / len(pts)
            my = sum(y for _, y in pts) / len(pts)
            sxx = sum((x - mx) ** 2 for x, _ in pts)
            b = sum((x - mx) * (y - my) for x, y in pts) / sxx if sxx else 1.0
            if not 0.98 < b < 1.02:
                break
            a = my - b * mx
            rate, best_off = b, a
            targets = [(c - a) / b for c in cam]
            if precise:
                # whole-second camera times: residuals fill a one-second band; centre on it
                res = sorted(targets[i] - clk[j] for i, j in enumerate(best_pairs) if j is not None)
                centre = res[len(res) // 2]
                targets = [t - centre for t in targets]
                best_pairs, _score = _align(targets, clk, 0.65)
            else:
                best_pairs, _score = _align(targets, clk, CAMERA_CLICK_TOL_SEC)
        return best_pairs or [None] * n_img, "matched on the camera clock (offset %+.0f s, drift %+.0f ppm)" % (
            best_off, (rate - 1.0) * 1e6)
    if n_img == n_clk:
        return list(range(n_img)), "one photo per click, in order (photos have no capture time)"
    raise ValueError("%d photos but %d clicks, and the photos have no capture time to match them." % (n_img, n_clk))


def _align(targets: List[float], clk: List[float], tol: float) -> Tuple[List[Optional[int]], float]:
    """Best order-preserving pairing of photos (their expected click times) to clicks.

    Score of a chain = pairs - sum(|residual|) / (2 * tolerance): every pair
    counts, closer pairs count more. A Fenwick tree of the best chain ending at
    each click keeps it O(n log n)."""
    n_img, n_clk = len(targets), len(clk)
    tree = [(-1.0, -1, -1)] * (n_clk + 1)  # (score, image, click) of the best chain ending at click <= j

    def query(j: int):
        best = (0.0, -1, -1)
        j += 1
        while j > 0:
            if tree[j][0] > best[0]:
                best = tree[j]
            j -= j & -j
        return best

    def update(j: int, value) -> None:
        j += 1
        while j <= n_clk:
            if value[0] > tree[j][0]:
                tree[j] = value
            j += j & -j

    back: Dict[Tuple[int, int], Tuple[int, int]] = {}
    best_end = (0.0, -1, -1)
    for i in range(n_img):
        target = targets[i]
        lo = bisect.bisect_left(clk, target - tol)
        hi = bisect.bisect_right(clk, target + tol)
        found = []
        for j in range(lo, hi):
            prev = query(j - 1) if j > 0 else (0.0, -1, -1)
            score = prev[0] + 1.0 - abs(clk[j] - target) / (2 * tol)
            found.append((j, (score, i, j), (prev[1], prev[2])))
        for j, value, prev in found:  # after all queries of this photo: one click per photo
            back[(i, j)] = prev
            update(j, value)
            if value[0] > best_end[0]:
                best_end = value
    out: List[Optional[int]] = [None] * n_img
    i, j = best_end[1], best_end[2]
    while i >= 0 and j >= 0:
        out[i] = j
        i, j = back.get((i, j), (-1, -1))
    return out, best_end[0]


def _tick(click: Dict) -> Optional[float]:
    """Flight-controller time of the click, seconds (BFLog SysTick is milliseconds)."""
    try:
        return float(click["systick"]) / 1000.0
    except (TypeError, ValueError, KeyError):
        return None


EVENT_TICK_TOL_SEC = 0.06  # how far an event may sit from the time the flight-controller tick predicts
NEIGHBOURS = 4             # paired clicks on each side used to predict a click's event time


def _predict_from_ticks(clicks: List[Dict], pairs: List[Optional[int]], events: List[float], k: int,
                        skip: Sequence[int] = ()) -> Optional[float]:
    """Event time of click k from its tick and the ticks of paired neighbours: the
    flight controller's clock runs at its own (slightly wrong) rate, so each pair of
    neighbours, one before and one after, gives a local linear prediction; the
    median of those is used (one wrong neighbour cannot move it)."""
    tk = _tick(clicks[k])
    if tk is None:
        return None
    before, after = [], []
    i = k - 1
    while i >= 0 and len(before) < NEIGHBOURS:
        if pairs[i] is not None and i not in skip and _tick(clicks[i]) is not None:
            before.append(i)
        i -= 1
    i = k + 1
    while i < len(clicks) and len(after) < NEIGHBOURS:
        if pairs[i] is not None and i not in skip and _tick(clicks[i]) is not None:
            after.append(i)
        i += 1
    preds = []
    for a in before:
        for b in after:
            ta, tb = _tick(clicks[a]), _tick(clicks[b])
            if tb != ta:
                ea, eb = events[pairs[a]], events[pairs[b]]
                preds.append(ea + (tk - ta) * (eb - ea) / (tb - ta))
    if not preds:
        side = before or after
        preds = [events[pairs[a]] + (tk - _tick(clicks[a])) for a in side[:2]]
    if not preds:
        return None
    preds.sort()
    return preds[len(preds) // 2]


def _pair_clicks_events(clicks: List[Dict], events_utc: List[float]) -> List[Optional[int]]:
    """Event for each click.

    First pass: the click's logged UTC second (truncated) should hold the mark.
    That alone can pair a click with its neighbour's mark when a mark is missing
    (clicks one second apart), so a second pass re-pairs every click with the mark
    its flight-controller tick predicts (to a few milliseconds) and leaves a click
    without a mark when none is there -- missing marks and extra marks (case 1 and
    case 2) are then found exactly."""
    out: List[Optional[int]] = []
    j = 0
    lo, hi = CLICK_EVENT_WINDOW
    for c in clicks:
        s = c["utc_full"]
        while j < len(events_utc) and events_utc[j] < s + lo:
            j += 1
        best, best_d = None, None
        k = j
        while k < len(events_utc) and events_utc[k] <= s + hi:
            d = abs(events_utc[k] - (s + 0.5))
            if best_d is None or d < best_d:
                best, best_d = k, d
            k += 1
        out.append(best)
        if best is not None:
            j = best + 1
    if sum(1 for c in clicks if _tick(c) is not None) < 0.9 * len(clicks) or sum(1 for p in out if p is not None) < 8:
        return out
    for _round in range(3):
        claims: Dict[int, Tuple[float, int]] = {}
        new: List[Optional[int]] = [None] * len(clicks)
        for k in range(len(clicks)):
            t = _predict_from_ticks(clicks, out, events_utc, k, skip=(k,))
            if t is None:
                new[k] = out[k]
                continue
            i = bisect.bisect_left(events_utc, t)
            best, best_d = None, EVENT_TICK_TOL_SEC
            for e in (i - 1, i):
                if 0 <= e < len(events_utc) and abs(events_utc[e] - t) <= best_d:
                    best, best_d = e, abs(events_utc[e] - t)
            if best is not None:
                if best in claims and claims[best][0] <= best_d:
                    continue
                if best in claims:
                    new[claims[best][1]] = None
                claims[best] = (best_d, k)
            new[k] = best
        if new == out:
            break
        out = new
    return out


def _clean_stem(stem: str) -> str:
    return re.sub(r"_UT$", "", stem, flags=re.IGNORECASE)


_RATIONAL_MAX = 4294967295  # EXIF rationals are two unsigned 32-bit numbers


def _rational(value: float, limit: Optional[float] = None) -> Tuple[int, int]:
    """Closest EXIF rational to ``value`` (full double precision, no decimal rounding):
    the largest denominator that keeps the numerator inside 32 bits."""
    from fractions import Fraction
    value = abs(float(value))
    top = max(1.0, limit if limit is not None else value)
    den = max(1, int(_RATIONAL_MAX // math.ceil(top + 1)))
    f = Fraction(value).limit_denominator(den)
    return (f.numerator, f.denominator)


def _deg_dms(deg: float):
    deg = abs(deg)
    d = int(deg)
    m = int((deg - d) * 60)
    s = (deg - d - m / 60.0) * 3600
    if s < 0:
        s = 0.0
    return ((d, 1), (m, 1), _rational(s, 60.0))


def _tagged_bytes(data: bytes, lat: float, lon: float, alt: float, make: Optional[str]) -> bytes:
    import piexif

    exif = piexif.load(data)
    gps = exif.get("GPS") or {}
    gps[piexif.GPSIFD.GPSVersionID] = (2, 3, 0, 0)
    gps[piexif.GPSIFD.GPSLatitudeRef] = b"N" if lat >= 0 else b"S"
    gps[piexif.GPSIFD.GPSLatitude] = _deg_dms(lat)
    gps[piexif.GPSIFD.GPSLongitudeRef] = b"E" if lon >= 0 else b"W"
    gps[piexif.GPSIFD.GPSLongitude] = _deg_dms(lon)
    gps[piexif.GPSIFD.GPSAltitudeRef] = 0 if alt >= 0 else 1
    gps[piexif.GPSIFD.GPSAltitude] = _rational(alt)  # full precision, not rounded
    gps[piexif.GPSIFD.GPSMapDatum] = b"WGS-84"
    exif["GPS"] = gps
    if make:
        exif.setdefault("0th", {})[piexif.ImageIFD.Make] = make.encode("ascii", "ignore")
    try:
        blob = piexif.dump(exif)
    except Exception:  # noqa: BLE001  (unusual maker notes): keep the GPS, drop the maker note
        exif.get("Exif", {}).pop(piexif.ExifIFD.MakerNote, None)
        blob = piexif.dump(exif)
    out = io.BytesIO()
    piexif.insert(blob, data, out)
    return out.getvalue()


def _image_list(folder: str) -> List[str]:
    paths = _image_files(_find_dir(folder, "IMAGES"))
    return paths


def estimate_geotag(folder: str, output_dir: Optional[str] = None) -> Dict:
    """Time to geotag, measured on this PC: two photos are read and written to the
    results folder, the rate is scaled to all photos."""
    scan = scan_flight(folder)
    paths = _image_list(scan["folder"])
    if not paths:
        raise FileNotFoundError("No photos in IMAGES.")
    out = os.path.abspath(output_dir or scan["output_dir"])
    os.makedirs(out, exist_ok=True)
    sample = paths[len(paths) // 2: len(paths) // 2 + 2] or paths[:1]
    t0 = time.time()
    moved = 0
    for k, p in enumerate(sample):
        tmp = os.path.join(out, ".p3d-speedtest-%d" % k)
        with open(p, "rb") as src:
            data = src.read()
        with open(tmp, "wb") as dst:
            dst.write(data)
            dst.flush()
            os.fsync(dst.fileno())
        moved += len(data)
        os.remove(tmp)
    rate = moved / max(time.time() - t0, 1e-3)
    seconds = scan["image_bytes"] / max(rate, 1.0) * 1.15 + 0.02 * len(paths)
    return {"photos": len(paths), "bytes": scan["image_bytes"], "rate_mb_s": round(rate / 1e6, 1),
            "seconds": round(seconds)}


MISSED_OPTIONS = ("none", "interpolate", "delete")  # none: missed photos are copied as UT_ (not tagged)
SYSTICK_SIGMA_SEC = 0.01   # flight-controller millisecond tick, checked against the neighbouring events
CAMERA_SIGMA_SEC = 0.5     # camera clock: whole seconds only


def _speed_at(keys: List[float], rows: List[Dict], t: float) -> float:
    """Ground speed (m/s) around time t, from the trajectory."""
    i = bisect.bisect_left(keys, t)
    a, b = max(0, i - 3), min(len(keys) - 1, i + 3)
    if b <= a or keys[b] - keys[a] <= 0:
        return 0.0
    ra, rb = rows[a], rows[b]
    dn = (rb["lat"] - ra["lat"]) * 110574.0
    de = (rb["lon"] - ra["lon"]) * 111320.0 * math.cos(math.radians(ra["lat"]))
    return math.hypot(dn, de) / (keys[b] - keys[a])


def _angle_lerp(a: float, b: float, w: float) -> float:
    d = (b - a + 180.0) % 360.0 - 180.0
    return a + w * d


def _prepare(folder: str, output_dir: Optional[str], progress: Progress, cancel: Optional[threading.Event]) -> Dict:
    """Everything geotagging needs, and the plan for each photo: which click, which
    GNSS event, or why there is none."""
    from geotag.time_systems import gps_minus_utc_seconds

    scan = scan_flight(folder)
    out = os.path.abspath(output_dir or scan["output_dir"])
    side = _sidecar(out)
    if not os.path.isfile(side):
        raise FileNotFoundError("Process GPS first (step 1).")
    with open(side, "r", encoding="utf-8") as handle:
        gps = json.load(handle)
    if not scan["clicks"]:
        raise FileNotFoundError("No .clicks.csv in IMU.")

    _say(progress, phase="read", text="Reading clicks, events and photos…", fraction=0.0)
    _, keys, rows = _read_pos(gps["pos_file"])
    sources = [f for f in (gps.get("flights") or []) if f.get("clicks") and f.get("rover_obs")]
    if not sources:
        sources = [{"rover_obs": gps["rover_obs"], "clicks": scan["clicks"]}]
    parts = []
    for src in sources:
        meta_i, clicks_i = parse_clicks(src["clicks"])
        try:
            day_i = datetime.strptime(meta_i.get("GPSDate", ""), "%d%m%y")
        except ValueError:
            day_i = None
        if day_i is None and keys:
            day_i = (GPS_EPOCH + timedelta(seconds=keys[0])).replace(hour=0, minute=0, second=0, microsecond=0)
        leap_i = gps_minus_utc_seconds(day_i or datetime.utcnow())
        day_gpst_i = _gpst_from_datetime(day_i) if day_i else 0.0
        for c in clicks_i:
            c["utc_full"] = day_gpst_i + c["utc_sod"]  # UTC seconds on the GPS-time axis
        marks_i = read_event_marks(src["rover_obs"])
        marks_utc_i = [t - leap_i for t in marks_i]
        ce_i = _pair_clicks_events(clicks_i, marks_utc_i)
        ground_i = set()
        for k, c in enumerate(clicks_i):
            if c["clickrate"] != 0:
                break
            ground_i.add(k)
        if clicks_i:
            parts.append({"meta": meta_i, "clicks": clicks_i, "marks": marks_i, "ce": ce_i, "ground": ground_i,
                          "leap": leap_i, "day_gpst": day_gpst_i, "first": clicks_i[0]["utc_full"]})
    if not parts:
        raise FileNotFoundError("The clicks files hold no clicks.")
    parts.sort(key=lambda x: x["first"])
    # One list for all flights: indices shifted, clock made continuous.
    meta, leap, day_gpst = parts[0]["meta"], parts[0]["leap"], parts[0]["day_gpst"]
    clicks, marks, click_event, ground = [], [], [], set()
    tick_shift = 0.0
    for part in parts:
        c_off, m_off = len(clicks), len(marks)
        ticks = [_tick(c) for c in part["clicks"]]
        if len(parts) > 1 and all(t is not None for t in ticks):
            if clicks:
                last = _tick(clicks[-1])
                tick_shift = (last if last is not None else 0.0) + 1.0 - ticks[0]
            else:
                tick_shift = 0.0
            for c, t in zip(part["clicks"], ticks):
                c["systick"] = str((t + tick_shift) * 1000.0)
        for c in part["clicks"]:
            c["utc_sod"] = c["utc_full"] - day_gpst
        clicks.extend(part["clicks"])
        marks.extend(part["marks"])
        click_event.extend(None if e is None else e + m_off for e in part["ce"])
        ground.update(k + c_off for k in part["ground"])

    paths = _image_list(scan["folder"])
    images = []
    for k, p in enumerate(paths):
        images.append({"path": p, "camera_time": _camera_time(p), "size": os.path.getsize(p)})
        if k % 50 == 0:
            _check(cancel)
            _say(progress, phase="read", text="Reading photo times… %d of %d" % (k, len(paths)),
                 fraction=0.03 * k / max(len(paths), 1))
    img_click, how = _pair_images_clicks(images, clicks)

    plan: List[Dict] = []
    for i, im in enumerate(images):
        ci = img_click[i]
        p = {"i": i, "click": ci, "event": None, "reason": None}
        if ci is None:
            p["reason"] = "no_click"
        elif ci in ground:
            p["reason"] = "ground"
        elif click_event[ci] is None:
            p["reason"] = "no_event"
        else:
            p["event"] = marks[click_event[ci]]
            if _interpolate(keys, rows, p["event"]) is None:
                p["reason"] = "no_position"
        plan.append(p)

    used_events = {e for e in click_event if e is not None}
    clicks_with_photo = {p["click"] for p in plan if p["click"] is not None}
    return {
        "scan": scan, "out": out, "gps": gps, "meta": meta, "clicks": clicks, "keys": keys, "rows": rows,
        "leap": leap, "marks": marks, "images": images, "plan": plan, "how": how, "ground": ground,
        "click_event": click_event,
        "extra_events": len(marks) - len(used_events),
        "clicks_without_photo": [k for k in range(len(clicks)) if k not in clicks_with_photo and k not in ground],
    }


def _missed_summary(ctx: Dict) -> Dict:
    plan, images = ctx["plan"], ctx["images"]
    missed = [p for p in plan if p["reason"] in ("no_click", "no_event", "no_position")]
    count = lambda r: sum(1 for p in plan if p["reason"] == r)  # noqa: E731
    return {
        "photos": len(images), "clicks": len(ctx["clicks"]), "events": len(ctx["marks"]),
        "ground": count("ground"),
        "matched": sum(1 for p in plan if p["reason"] is None),
        "missed": len(missed),
        "photo_no_event": count("no_event"), "photo_no_click": count("no_click"), "no_position": count("no_position"),
        "extra_events": ctx["extra_events"], "clicks_without_photo": len(ctx["clicks_without_photo"]),
        "clicks_without_event": sum(1 for e in ctx["click_event"] if e is None),
        "pairing": ctx["how"],
        "missed_photos": [{"name": os.path.basename(images[p["i"]]["path"]), "reason": p["reason"]} for p in missed[:200]],
    }


def check_geotag(folder: str, output_dir: Optional[str] = None) -> Dict:
    """Before geotagging: do photos, clicks and GNSS events match? (case 1: more
    events than photos -- the extra events are simply not used; case 2: photos
    without an event -- they need the Missed photos choice.) Also every photo
    with its status and position, for the photo list in the window."""
    ctx = _prepare(folder, output_dir, None, None)
    out = _missed_summary(ctx)
    out["photo_list"] = _photo_list(ctx)
    return out


def _photo_list(ctx: Dict) -> List[Dict]:
    """Status, times and camera position of every photo (what geotagging would write;
    missed photos get the interpolated estimate)."""
    keys, rows, clicks, images = ctx["keys"], ctx["rows"], ctx["clicks"], ctx["images"]
    lever = MODELS[DEFAULT_MODEL]["lever_arm_frd"]
    items = []
    for p in ctx["plan"]:
        im = images[p["i"]]
        click = clicks[p["click"]] if p["click"] is not None else None
        item = {"name": os.path.basename(im["path"]), "path": im["path"], "size": im["size"],
                "camera_time": im["camera_time"].strftime("%H:%M:%S") if im["camera_time"] else None,
                "click": click["number"] if click else None,
                "click_time": "%s:%s:%s" % (click["gpstime"][0:2], click["gpstime"][2:4], click["gpstime"][4:6]) if click else None,
                "reason": p["reason"], "event": None, "estimated": False}
        # The click this photo belongs to has no GNSS event mark of its own
        # (ground test shots included, which are not tagged but still show it).
        ev_i = ctx["click_event"][p["click"]] if p["click"] is not None else None
        item["no_event"] = bool(click) and ev_i is None
        if p["reason"] == "ground" and ev_i is not None:
            item["event"] = _gpst_dt(ctx["marks"][ev_i]).strftime("%H:%M:%S.%f")[:-3]
        t, sigma = p["event"], 0.0
        if p["reason"] in ("no_event", "no_click"):
            est = _estimate_event(ctx, p)
            if est:
                t, sigma = est[0], est[1]
                item["estimated"] = True
                item["method"] = est[2]
        pos = _interpolate(keys, rows, t) if t is not None and p["reason"] != "ground" else None
        if t is not None:
            item["event"] = _gpst_dt(t).strftime("%H:%M:%S.%f")[:-3]
        if pos:
            yaw, pitch, roll = _attitude(ctx, p)
            lat, lon, alt = lever_arm_correct(pos["lat"], pos["lon"], pos["h"], yaw, pitch, roll, lever)
            sdn, sde, sdu = (list(pos["sd"]) + [0.0, 0.0, 0.0])[:3]
            item.update({"lat": round(lat, 9), "lon": round(lon, 9), "alt": round(alt, 4), "q": pos["q"],
                         "yaw": round(yaw, 2), "pitch": round(pitch, 2), "roll": round(roll, 2),
                         "hacc": round(math.hypot(math.hypot(sdn, sde), _speed_at(keys, rows, t) * sigma), 4),
                         "vacc": round(sdu, 4)})
        elif click:
            yaw, pitch, roll = _attitude(ctx, p)
            item.update({"yaw": round(yaw, 2), "pitch": round(pitch, 2), "roll": round(roll, 2)})
        if p["reason"] is None:
            item["status"] = "fix" if item.get("q") == 1 else "float"
        elif p["reason"] == "ground":
            item["status"] = "ground"
        else:
            item["status"] = "missed"
        items.append(item)
    return items


def photo_preview(path: str, size: str = "view") -> bytes:
    """A small JPEG of a flight photo for the window (the photo itself is only read).
    thumb: the preview stored inside the JPEG when there is one; view: about 1200 px."""
    from PIL import Image

    path = os.path.abspath(path or "")
    if not (os.path.isfile(path) and path.lower().endswith(IMAGE_EXTS)):
        raise FileNotFoundError("Photo not found: %s" % path)
    box = (320, 214) if size == "thumb" else (1200, 800)
    with Image.open(path) as img:
        img.draft("RGB", box)  # JPEG decodes straight at reduced size: fast
        img = img.convert("RGB")
        img.thumbnail(box)
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=82)
    return buf.getvalue()


def _estimate_event(ctx: Dict, p: Dict) -> Optional[Tuple[float, float, str]]:
    """Time (GPST), its 1-sigma (s) and how it was found, for a photo whose
    event mark is missing."""
    clicks, marks, plan = ctx["clicks"], ctx["marks"], ctx["plan"]
    click_event = ctx["click_event"]
    ci = p["click"]
    if ci is not None:
        # Missing mark: the flight controller's millisecond tick against the paired neighbours.
        marks_utc = [t - ctx["leap"] for t in marks]
        t = _predict_from_ticks(clicks, click_event, marks_utc, ci)
        if t is not None and -1.0 <= t - clicks[ci]["utc_full"] <= 2.0:  # inside the click's own logged second
            return t + ctx["leap"], SYSTICK_SIGMA_SEC, "flight-controller clock"
        # no usable tick: middle of the click's logged second
        return clicks[ci]["utc_full"] + ctx["leap"] + 0.5, 0.3, "click time"
    # Photo the log does not have: camera clock between the neighbouring photos that have events.
    i = p["i"]
    t_cam = ctx["images"][i]["camera_time"]
    if t_cam is None:
        return None
    nb = [q for q in (next((q for q in reversed(plan[:i]) if q["event"] is not None and q["reason"] is None), None),
                      next((q for q in plan[i + 1:] if q["event"] is not None and q["reason"] is None), None)) if q]
    if not nb:
        return None
    ests = []
    for q in nb:
        tq = ctx["images"][q["i"]]["camera_time"]
        if tq is not None:
            ests.append(q["event"] + (t_cam - tq).total_seconds())
    if not ests:
        return None
    t = sum(ests) / len(ests)
    # The GNSS receiver may still have marked this shutter (only the log row is
    # missing): an unpaired mark within a second of the camera-clock estimate,
    # and the only one there, is this photo's exact time.
    used = {e for e in click_event if e is not None}
    lo = bisect.bisect_left(marks, t - 1.0)
    hi = bisect.bisect_right(marks, t + 1.0)
    free = [k for k in range(lo, hi) if k not in used]
    if len(free) == 1:
        return marks[free[0]], 0.0, "unpaired event mark"
    return t, CAMERA_SIGMA_SEC, "camera clock"


def _attitude(ctx: Dict, p: Dict) -> Tuple[float, float, float]:
    """Yaw, pitch, roll (deg) of a photo: its click, or for a photo without a click the
    nearest clicks around it."""
    to_deg = lambda v: v / 1000.0 * 180.0 / math.pi  # noqa: E731  BFLog angles are milliradians
    clicks = ctx["clicks"]
    if p["click"] is not None:
        c = clicks[p["click"]]
        return to_deg(c["psi"]), to_deg(c["the"]), to_deg(c["phi"])
    plan, i = ctx["plan"], p["i"]
    a = next((q for q in reversed(plan[:i]) if q["click"] is not None), None)
    b = next((q for q in plan[i + 1:] if q["click"] is not None), None)
    if a and b:
        ca, cb = clicks[a["click"]], clicks[b["click"]]
        return (_angle_lerp(to_deg(ca["psi"]), to_deg(cb["psi"]), 0.5),
                0.5 * (to_deg(ca["the"]) + to_deg(cb["the"])), 0.5 * (to_deg(ca["phi"]) + to_deg(cb["phi"])))
    c = clicks[(a or b)["click"]] if (a or b) else None
    return (to_deg(c["psi"]), to_deg(c["the"]), to_deg(c["phi"])) if c else (0.0, 0.0, 0.0)


def run_geotag(folder: str, write_exif: bool = True, missed: str = "interpolate", output_dir: Optional[str] = None,
               removed: Optional[Sequence[str]] = None,
               camera_offset: Optional[Sequence[float]] = None, model: str = DEFAULT_MODEL,
               progress: Progress = None, cancel: Optional[threading.Event] = None) -> Dict:
    """Geotag every photo. ``missed``: what to do with photos that have no GNSS
    event (or no click) -- "interpolate" their position, or "delete" them from
    the results (the original photo stays in the flight folder)."""
    missed = (missed or "interpolate").strip().lower()
    if missed not in MISSED_OPTIONS:
        raise ValueError("Missed photos must be 'none', 'interpolate' or 'delete'.")
    removed_names = {os.path.basename(n).lower() for n in (removed or []) if n}
    started = time.time()
    ctx = _prepare(folder, output_dir, progress, cancel)
    scan, out, gps, meta, clicks = ctx["scan"], ctx["out"], ctx["gps"], ctx["meta"], ctx["clicks"]
    keys, rows, marks, images, plan = ctx["keys"], ctx["rows"], ctx["marks"], ctx["images"], ctx["plan"]
    spec = MODELS.get(model) or MODELS[DEFAULT_MODEL]
    lever = tuple(camera_offset) if camera_offset else spec["lever_arm_frd"]
    gpsdate = meta.get("GPSDate", "")
    uav = meta.get("UavID") or "UAV"
    flight = scan["flight"]

    geo = os.path.join(out, "GEOTAG")
    img_out = os.path.join(geo, "IMAGES")
    # Raw photos are only read, never moved or changed: checked before and after.
    from geotag import raw_guard

    raw_dir = _find_dir(scan["folder"], "IMAGES")
    raw_guard.ensure_not_raw(img_out, [raw_dir])
    raw_before = raw_guard.snapshot([raw_dir])
    os.makedirs(img_out, exist_ok=True)
    for sub in ("CORS", "IMAGES", "IMU", os.path.join("PPK", "BASE"), os.path.join("PPK", "ROVER")):
        os.makedirs(os.path.join(out, sub), exist_ok=True)

    earlier = set(os.listdir(img_out))  # photos a previous run left here
    records: List[Dict] = []
    missed_rows: List[Dict] = []
    used_names: Dict[str, int] = {}
    total_bytes = sum(im["size"] for im in images) or 1
    done_bytes = 0
    t_copy = time.time()
    skipped = {"ground": 0, "no_click": 0, "no_event": 0, "no_position": 0}
    estimated = 0
    deleted = 0
    user_removed = 0
    for p in plan:
        _check(cancel)
        im = images[p["i"]]
        if os.path.basename(im["path"]).lower() in removed_names:
            # Removed by the user in the photo list: left out of the results (raw photo untouched).
            missed_rows.append({"name": os.path.basename(im["path"]), "reason": "removed_by_user",
                                "action": "removed by user"})
            user_removed += 1
            done_bytes += im["size"]
            continue
        click = clicks[p["click"]] if p["click"] is not None else None
        event_t, sigma_t, source = p["event"], 0.0, "event mark"
        reason = p["reason"]
        if reason in ("no_click", "no_event", "no_position"):
            row = {"name": os.path.basename(im["path"]), "reason": reason, "action": missed}
            if missed == "interpolate" and reason != "no_position":
                est = _estimate_event(ctx, p)
                if est and _interpolate(keys, rows, est[0]) is not None:
                    event_t, sigma_t, source = est
                    reason = None
                    estimated += 1
                    row.update({"action": "interpolated", "method": source, "time_sigma_s": sigma_t})
                else:
                    row["action"] = "not tagged (no position to interpolate)"
            elif missed == "delete":
                row["action"] = "deleted from results"
            else:
                row["action"] = "copied, not tagged (UT_)"
            missed_rows.append(row)
            if missed == "delete":
                deleted += 1
                skipped[p["reason"]] += 1
                done_bytes += im["size"]
                continue
        pos = _interpolate(keys, rows, event_t) if (reason is None and event_t is not None) else None
        if pos is None and reason is None:
            reason = "no_position"

        # Raw file name with T_ (geotagged) or UT_ (not tagged, e.g. ground test shots) in front.
        dest = os.path.join(img_out, ("T_" if pos else "UT_") + os.path.basename(im["path"]))
        with open(im["path"], "rb") as handle:
            data = handle.read()
        rec = {"image": dest, "old": im["path"], "camera_time": im["camera_time"], "click": click}
        if pos:
            yaw, pitch, roll = _attitude(ctx, p)
            clat, clon, calt = lever_arm_correct(pos["lat"], pos["lon"], pos["h"], yaw, pitch, roll, lever)
            sdn, sde, sdu = (list(pos["sd"]) + [0.0, 0.0, 0.0])[:3]
            timing = _speed_at(keys, rows, event_t) * sigma_t  # position error from an estimated time
            rec.update({"event_gpst": event_t, "yaw": yaw, "pitch": pitch, "roll": roll, "pos": pos,
                        "lat": clat, "lon": clon, "alt": calt, "sdn": sdn, "sde": sde, "sdu": sdu,
                        "hacc": math.hypot(math.hypot(sdn, sde), timing), "vacc": sdu,
                        "source": source, "time_sigma": sigma_t})
            if write_exif:
                try:
                    data = _tagged_bytes(data, clat, clon, calt, spec.get("make"))
                except Exception as exc:  # noqa: BLE001
                    rec["exif_error"] = str(exc)
        else:
            skipped[reason or "no_position"] += 1
            rec["reason"] = reason
        tmp = dest + ".p3d-tmp"
        with open(tmp, "wb") as handle:
            handle.write(data)
        os.replace(tmp, dest)
        try:
            os.utime(dest, (os.path.getatime(im["path"]), os.path.getmtime(im["path"])))
        except OSError:
            pass
        records.append(rec)
        done_bytes += im["size"]
        elapsed = time.time() - t_copy
        rate = done_bytes / max(elapsed, 1e-3)
        left = (total_bytes - done_bytes) / max(rate, 1.0)
        _say(progress, phase="tag", fraction=0.03 + 0.95 * done_bytes / total_bytes, done=p["i"] + 1,
             total=len(images), tagged=sum(1 for r in records if "lat" in r), left_sec=round(left),
             text="Tagging photo %d of %d" % (p["i"] + 1, len(images)))

    # A previous run's copies that this run did not write (for example photos now
    # deleted as missed) must not stay in the results.
    produced = {os.path.basename(r["image"]) for r in records}
    inputs = {_clean_stem(os.path.splitext(os.path.basename(im["path"]))[0]).lower() for im in images}
    for name in earlier - produced:
        stem = re.sub(r"(_UT)?(_\d+)?$", "", os.path.splitext(name)[0], flags=re.IGNORECASE)
        stem = re.sub(r"^(T|UT)_", "", stem, flags=re.IGNORECASE).lower()
        if name.lower().endswith(IMAGE_EXTS) and (stem in inputs or stem.startswith(uav.lower() + "_")):
            try:
                os.remove(os.path.join(img_out, name))
            except OSError:
                pass

    raw_check = raw_guard.verify(raw_before)  # raises if a raw photo was moved or changed

    _say(progress, phase="files", text="Writing CSV files and copying inputs…", fraction=0.985)
    tagged = [r for r in records if "lat" in r]
    summary = _missed_summary(ctx)
    summary["raw_check"] = raw_check
    _write_outputs(out, scan, gps, meta, clicks, marks, ctx["leap"], images, records, tagged, lever, write_exif,
                   ctx["how"], skipped, started, missed=missed, missed_rows=missed_rows, estimated=estimated,
                   deleted=deleted, summary=summary)
    q1 = sum(1 for r in tagged if r["pos"]["q"] == 1)
    result = {
        "output_dir": out, "images_dir": img_out, "photos": len(images), "tagged": len(tagged),
        "tagged_percent": round(100.0 * len(tagged) / max(1, len(images) - skipped["ground"] - deleted - user_removed), 2),
        "fix_percent": round(100.0 * q1 / len(tagged), 2) if tagged else None,
        "skipped": skipped, "events": len(marks), "clicks": len(clicks), "pairing": ctx["how"],
        "raw_photos_untouched": raw_check["raw_photos_checked"], "raw_folder": raw_dir,
        "removed_by_user": user_removed,
        "missed_option": missed, "missed": summary["missed"], "estimated": estimated, "deleted": deleted,
        "extra_events": summary["extra_events"],
        "exif": bool(write_exif), "seconds": round(time.time() - started, 1),
        "exif_errors": sum(1 for r in records if r.get("exif_error")),
        "points": [{"lat": round(r["lat"], 9), "lon": round(r["lon"], 9), "q": r["pos"]["q"]} for r in tagged],
    }
    _say(progress, phase="done", text="Geotagging complete", fraction=1.0)
    return result


def _hms(t: Optional[datetime], ms: bool = True) -> str:
    if t is None:
        return ""
    return t.strftime("%H.%M.%S") + (".%03d" % (t.microsecond // 1000) if ms else "")


def _gpst_dt(t: float) -> datetime:
    return GPS_EPOCH + timedelta(seconds=t)


def _copy_inputs(src_dir: str, dst_dir: str) -> None:
    if not os.path.isdir(src_dir):
        return
    os.makedirs(dst_dir, exist_ok=True)
    for name in os.listdir(src_dir):
        src = os.path.join(src_dir, name)
        dst = os.path.join(dst_dir, name)
        if os.path.isfile(src) and not (os.path.isfile(dst) and os.path.getsize(dst) == os.path.getsize(src)
                                        and os.path.getmtime(dst) >= os.path.getmtime(src)):
            shutil.copy2(src, dst)


def _write_outputs(out, scan, gps, meta, clicks, marks, leap, images, records, tagged, lever, write_exif,
                   how, skipped, started, missed="interpolate", missed_rows=(), estimated=0, deleted=0,
                   summary=None) -> None:
    geo = os.path.join(out, "GEOTAG")
    folder = scan["folder"]

    # inputs copied as they are (originals untouched)
    _copy_inputs(_find_dir(folder, "IMU"), os.path.join(out, "IMU"))
    _copy_inputs(_find_dir(folder, "CORS"), os.path.join(out, "CORS"))
    _copy_inputs(_find_dir(folder, "PPK", "BASE"), os.path.join(out, "PPK", "BASE"))
    if scan.get("rover_ubx"):
        dst = os.path.join(out, "PPK", "ROVER", os.path.basename(scan["rover_ubx"]))
        if not os.path.isfile(dst):
            shutil.copy2(scan["rover_ubx"], dst)
    _write_base_coordinates(os.path.join(out, "PPK", "BASE", "BaseCoordinates.txt"),
                            scan.get("base_coordinates_file"), gps["inputs"])

    # Photos without a GNSS event (or without a click), and what was done with them.
    with open(os.path.join(geo, "missed_photos.csv"), "w", encoding="utf-8", newline="") as h:
        w = csv.writer(h, lineterminator="\r\n")
        w.writerow(["Image", "Reason", "Action", "Method", "Time sigma (s)"])
        labels = {"no_event": "no GNSS event mark", "no_click": "no click in the IMU log",
                  "no_position": "outside the GPS trajectory", "removed_by_user": "removed by user"}
        for r in missed_rows:
            w.writerow([r["name"], labels.get(r["reason"], r["reason"]), r["action"], r.get("method", ""),
                        r.get("time_sigma_s", "")])

    with open(os.path.join(geo, "events_rinex.csv"), "w", encoding="utf-8", newline="") as h:
        h.write("Date,Time\r\n")
        for t in marks:
            d = _gpst_dt(t)
            h.write("%s,%s\r\n" % (d.strftime("%Y-%m-%d"), _hms(d)))

    with open(os.path.join(geo, "filelist.txt"), "w", encoding="utf-8", newline="") as h:
        for im in images:
            t = im["camera_time"]
            h.write("%s,%s,%s\r\n" % (im["path"], t.strftime("%Y.%m.%d") if t else "", _hms(t, ms=False)))

    with open(os.path.join(geo, "IMU_data.csv"), "w", encoding="utf-8", newline="") as h:
        h.write("SystTickCount,flag,yaw,roll,pitch,imageCount,gpsEventCount,clickInterval,res1,res2,"
                "gpsWeekNumber,UTCSeconds,UTC_time\r\n")
        for c in clicks:
            h.write("%s,1,%s,%s,%s,%d,0,%d,%s,%s,%s,%s,%s.%s.%s.000\r\n" % (
                c["systick"], repr(c["psi"] / 1000.0 * 180 / math.pi), repr(c["phi"] / 1000.0 * 180 / math.pi),
                repr(c["the"] / 1000.0 * 180 / math.pi), c["number"], c["clickrate"],
                meta.get("CameraType", ""), meta.get("UAVType", ""), meta.get("GPSDate", ""), c["gpstime"],
                c["gpstime"][0:2], c["gpstime"][2:4], c["gpstime"][4:6]))

    with open(os.path.join(geo, "processed_data.csv"), "w", encoding="utf-8", newline="") as h:
        w = csv.writer(h, lineterminator="\r\n")
        w.writerow(["Image", "Image Time", "Event Time", "IMU Time", "Yaw", "Roll", "Pitch", "EventfromIMU",
                    "Lat", "Long", "Alt", "Q", "LAC-Lat/Northing", "LAC-Lon/Easting", "LAC-Alt",
                    "Horizontal Accuracy", "Vertical Accuracy", "OldPath", "GpsTime"])
        for r in tagged:
            c, p = r["click"] or {"systick": "", "gpstime": ""}, r["pos"]
            w.writerow([r["image"], _hms(r["camera_time"]), _hms(_gpst_dt(r["event_gpst"])), c["systick"],
                        repr(r["yaw"]), repr(r["roll"]), repr(r["pitch"]),
                        "%s.%s.%s.000" % (c["gpstime"][0:2], c["gpstime"][2:4], c["gpstime"][4:6]) if c["gpstime"] else "",
                        "%.11f" % p["lat"], "%.11f" % p["lon"], "%.7f" % p["h"], p["q"],
                        repr(r["lat"]), repr(r["lon"]), repr(r["alt"]),
                        "%.4f" % r["hacc"], "%.4f" % r["vacc"], r["old"], c["gpstime"]])

    with open(os.path.join(geo, "geotagged_photos.csv"), "w", encoding="utf-8", newline="") as h:
        for r in tagged:
            h.write("%s,%r,%r,%r,0,0,0,%.4f,%.4f\r\n" % (os.path.basename(r["image"]), r["lat"], r["lon"], r["alt"],
                                                      r["hacc"], r["vacc"]))
    with open(os.path.join(geo, "geotagged_agisoft.csv"), "w", encoding="utf-8", newline="") as h:
        for r in tagged:
            h.write("%s,%r,%r,%r,0,0,0,%.4f,%.4f,%.4f\r\n" % (os.path.basename(r["image"]), r["lon"], r["lat"],
                                                           r["alt"], r["sde"], r["sdn"], r["sdu"]))

    base = gps["base"]
    hdr = read_rinex_header_position(gps["base_obs"])
    q1 = sum(1 for r in tagged if r["pos"]["q"] == 1)
    flight_t = clicks[0]["gpstime"] if clicks else ""
    rows = [
        ("ProjectID", (scan.get("base_coordinates") or {}).get("project_id", "")),
        ("UAV_ID", meta.get("UavID", "")),
        ("Software", "Parallax3D (Para-PPK)"),
        ("Flight Time", gps.get("start_gpst", "") + " GPST"),
        ("Processing Date", datetime.now().strftime("%Y-%m-%d %H.%M.%S")),
        ("Camera Type", meta.get("CameraType", "")),
        ("BFLog Firmware Version", meta.get("BFLogVersion", "")),
        ("Firmware Version", meta.get("FirmwareVersion", "")),
        ("UAV Type", MODELS[DEFAULT_MODEL]["uav_type"]),
        ("Processing Type", "PPK"),
        ("PPK Profile", gps.get("profile_label", "")),
        ("Base Observation File Path", gps["base_obs"]),
        ("Rover Observation File Path", gps["rover_obs"]),
        ("Position File Path", gps["pos_file"]),
        ("IMU File Path", scan.get("clicks") or ""),
        ("Output Folder Path", geo),
        ("Total Number Of Images", len(images)),
        ("Total Number Of Events", len(marks)),
        ("Total Number Of IMU", len(clicks)),
        ("Rover Observation Start Time", gps.get("start_gpst", "")),
        ("Rover Observation End Time", gps.get("end_gpst", "")),
        ("Photo / Click Pairing", how),
        ("Leap Seconds (GPST - UTC)", leap),
        # Shown the way the drone gives them (y positive = left); used internally as
        # x forward, y right, z down, so y changes sign there.
        ("xOffset", "%.5f   (m, camera forward of the GPS antenna)" % lever[0]),
        ("yOffset", "%.5f   (m, camera left of the antenna; used as %.5f in x-forward / y-right / z-down axes)"
         % (-lever[1], lever[1])),
        ("zOffset", "%.5f   (m, camera below the antenna)" % lever[2]),
        ("Tripod Height Entered", "%.3f" % float(gps["inputs"]["antenna_height"])),
        ("Base Antenna Offset", "%.4f" % float(gps["inputs"]["antenna_offset"])),
        ("Base Antenna Height", "%.4f" % (float(gps["inputs"]["antenna_height"]) + float(gps["inputs"]["antenna_offset"]))),
        ("Base Reference Position Entered", "%.10f\t\t%.10f\t\t%.10f" % (float(gps["inputs"]["lat"]),
                                                                       float(gps["inputs"]["lon"]),
                                                                       float(gps["inputs"]["height"]))),
        ("Base Observation Coordinates", "%.10f\t\t%.10f\t\t%.10f" % hdr if hdr else ""),
        ("Base And Observation Distance Difference (m)",
         "%.10f" % _distance_h(hdr, (float(gps["inputs"]["lat"]), float(gps["inputs"]["lon"]),
                                     float(gps["inputs"]["height"]))) if hdr else ""),
        ("Lat/Long/Alt", "WGS84/ellipsoidal"),
        ("PPK Fix Percentage (Q1)", "%.2f%%" % gps.get("fix_percent", 0)),
        ("Camera Events Fixed (Q1)", "%.2f%%" % (100.0 * q1 / len(tagged)) if tagged else "0%"),
        ("Skipped Ground Images", skipped["ground"]),
        ("Skipped (No Click / No Event / No Position)", "%d / %d / %d" % (skipped["no_click"], skipped["no_event"],
                                                                         skipped["no_position"])),
        ("Photos Without GNSS Event", (summary or {}).get("photo_no_event", "")),
        ("Photos Without Click", (summary or {}).get("photo_no_click", "")),
        ("Extra Events (no photo)", (summary or {}).get("extra_events", "")),
        ("Missed Photos Option", "Interpolate" if missed == "interpolate" else "Delete"),
        ("Missed Photos Interpolated", estimated),
        ("Missed Photos Deleted From Results", deleted),
        ("Total Number Of Geotagged", len(tagged)),
        ("Geotagged Percentage", "%.0f%%" % (100.0 * len(tagged) / max(1, len(images) - skipped["ground"] - deleted))),
        ("EXIF Written", "True" if write_exif else "False"),
        ("Raw Photos Untouched", "%s   (%d checked before and after in %s; geotagged copies only)" % (
            "True" if (summary or {}).get("raw_check", {}).get("raw_untouched") else "Not checked",
            (summary or {}).get("raw_check", {}).get("raw_photos_checked", 0),
            ", ".join((summary or {}).get("raw_check", {}).get("raw_folders", [])))),
        ("Processing Duration", str(timedelta(seconds=round(time.time() - started)))),
    ]
    with open(os.path.join(geo, "outputLog.txt"), "w", encoding="utf-8", newline="") as h:
        for k, v in rows:
            h.write("%-50s\t:\t%s\r\n" % (k, v))


def read_rinex_header_position(obs_path: str) -> Optional[Tuple[float, float, float]]:
    try:
        from gnss.drone_ppk import _ecef_to_llh, read_rinex_station

        xyz = read_rinex_station(obs_path).get("xyz")
        return tuple(_ecef_to_llh(*xyz)) if xyz else None
    except Exception:  # noqa: BLE001
        return None


def _distance_h(a, b) -> float:
    """Horizontal distance (m) between two lat/lon(/h) points (the header height is only approximate)."""
    pa, pb = _ecef(a[0], a[1], 0.0), _ecef(b[0], b[1], 0.0)
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(pa, pb)))


def _write_base_coordinates(dest: str, template: Optional[str], inputs: Dict) -> None:
    """The flight's BaseCoordinates.txt with the entered antenna height / offset / coordinate."""
    text = ""
    if template and os.path.isfile(template):
        with open(template, "r", encoding="utf-8", errors="ignore", newline="") as h:
            text = h.read()
    if not text:
        text = ("[Antenna Height]\r\nTripod=0\r\nBase (For Non-if base station)=0\r\n[Degree Decimal]\r\n"
                "Latitude=0\r\nLongitude=0\r\nAltitude=0\r\n")
    values = {
        ("antenna height", "tripod"): "%.3f" % float(inputs["antenna_height"]),
        ("antenna height", "base"): "%.3f" % float(inputs["antenna_offset"]),
        ("degree decimal", "latitude"): "%.9f" % float(inputs["lat"]),
        ("degree decimal", "longitude"): "%.9f" % float(inputs["lon"]),
        ("degree decimal", "altitude"): "%.4f" % float(inputs["height"]),
    }
    out_lines = []
    section = ""
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("[") and s.endswith("]"):
            section = s[1:-1].strip().lower()
        elif "=" in s:
            key = s.split("=", 1)[0].strip()
            for (sec, prefix), value in values.items():
                if section == sec and key.lower().startswith(prefix):
                    line = "%s=%s" % (key, value)
                    break
        out_lines.append(line)
    tmp = dest + ".p3d-tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as h:
        h.write("\r\n".join(out_lines))
    os.replace(tmp, dest)


# --------------------------------------------------------------------------
# Background jobs (the window polls them)
# --------------------------------------------------------------------------

_JOBS: Dict[str, Dict] = {}
_LOCK = threading.Lock()


def start_job(kind: str, **kwargs) -> Dict:
    fn = {"gps": run_gps, "geotag": run_geotag}[kind]
    job_id = uuid.uuid4().hex[:12]
    cancel = threading.Event()
    job = {"id": job_id, "kind": kind, "state": "running", "started": time.time(), "finished": None,
           "progress": {"phase": "starting", "fraction": 0.0, "text": "Starting…"}, "result": None, "error": None,
           "_cancel": cancel}

    def on_progress(update: Dict) -> None:
        with _LOCK:
            merged = dict(job["progress"])
            merged.update(update)
            job["progress"] = merged

    def work() -> None:
        try:
            result = fn(**kwargs, progress=on_progress, cancel=cancel)
            with _LOCK:
                job["result"], job["state"] = result, "done"
        except Cancelled:
            with _LOCK:
                job["state"], job["error"] = "cancelled", "Cancelled."
        except Exception as exc:  # noqa: BLE001  shown in the window
            with _LOCK:
                job["state"], job["error"] = ("cancelled" if cancel.is_set() else "error"), str(exc)
        finally:
            with _LOCK:
                job["finished"] = time.time()

    with _LOCK:
        now = time.time()
        for k in [k for k, j in _JOBS.items() if j["finished"] and now - j["finished"] > 3600]:
            _JOBS.pop(k, None)
        _JOBS[job_id] = job
    threading.Thread(target=work, name="q6-%s-%s" % (kind, job_id), daemon=True).start()
    return {"job_id": job_id}


def job_status(job_id: str) -> Optional[Dict]:
    with _LOCK:
        job = _JOBS.get(job_id)
        if not job:
            return None
        end = job["finished"] or time.time()
        return {"job_id": job["id"], "kind": job["kind"], "state": job["state"],
                "elapsed_sec": round(end - job["started"], 1), "progress": dict(job["progress"]),
                "result": job["result"], "error": job["error"]}


def cancel_job(job_id: str) -> bool:
    with _LOCK:
        job = _JOBS.get(job_id)
        if not job or job["state"] != "running":
            return False
        job["_cancel"].set()
        return True


# --------------------------------------------------------------------------
# After geotagging: the geotagged photos into a project (Images screen)
# --------------------------------------------------------------------------

def _link_or_fail(src: str, dst: str) -> None:
    """A second name for the same photo (hard link): no extra disk space, and the
    project keeps its photos even if the results folder is moved or deleted."""
    try:
        os.link(src, dst)
    except OSError as exc:
        raise OSError(
            "Could not add %s to the project without copying (%s). The project and the results folder "
            "must be on the same drive." % (os.path.basename(src), exc)) from exc


def link_to_project(images_dir: str, project_path: Optional[str] = None, dataset_name: Optional[str] = None,
                    flight: Optional[str] = None) -> Dict:
    """Put the geotagged photos (T_*) of a Q6 run into a project's images folder
    without copying them. No project open: a new one is made beside the results
    folder (<flight>_Project). Ground shots (UT_*) are left out."""
    import api.projects as projects_mod

    images_dir = os.path.abspath(images_dir or "")
    if not os.path.isdir(images_dir):
        raise FileNotFoundError("Geotagged photos folder not found: %s" % images_dir)
    tagged = sorted(n for n in os.listdir(images_dir)
                    if n.upper().startswith("T_") and n.lower().endswith(IMAGE_EXTS))
    if not tagged:
        raise ValueError("No geotagged (T_) photos in %s." % images_dir)
    created = False
    if not (project_path and dataset_name):
        post = os.path.dirname(os.path.dirname(images_dir))          # ...\Flight5_Post
        parent = os.path.dirname(post)
        base = (flight or re.sub(r"_post$", "", os.path.basename(post), flags=re.IGNORECASE) or "Flight") + "_Project"
        name, k = base, 2
        while os.path.exists(os.path.join(parent, name)):
            name, k = "%s_%d" % (base, k), k + 1
        info = projects_mod.create_project(parent, name)["project"]
        project_path, dataset_name = info["project_path"], info["dataset_name"]
        created = True
    root = projects_mod.dataset_root(project_path, dataset_name)
    from opendm import project_images

    added = skipped = 0
    if project_images.find_local(root):
        # an older project that already has its own photo folder: add to it with hard links, as before
        dst_dir, _why = project_images.promote_geotagged(root)
        dst_dir = dst_dir or project_images.local_dir(root)
        for name in tagged:
            src = os.path.join(images_dir, name)
            dst = os.path.join(dst_dir, name)
            if os.path.exists(dst):
                try:
                    if os.path.samefile(src, dst):
                        skipped += 1
                        continue
                except OSError:
                    pass
                # an older run's T_ photo of this flight: the new geotagged one takes its place
                os.remove(dst)
            _link_or_fail(src, dst)
            added += 1
    else:
        # no photo folder in the project: the geotagged photos stay in the results folder (nothing is
        # linked or copied); the project remembers that folder and which photos belong to it
        dst_dir = images_dir
        project_images.set_source(root, images_dir, tagged)
        added = len(tagged)
    # the flight's trajectory too, so the Processing Pipeline map can show it
    pos_in_project = None
    gps = load_gps_result(os.path.dirname(os.path.dirname(images_dir)))
    if gps:
        gps_dir = os.path.join(root, "gps")
        os.makedirs(gps_dir, exist_ok=True)
        for src in (gps.get("pos_file"), gps.get("events_file")):
            if not src or not os.path.isfile(src):
                continue
            dst = os.path.join(gps_dir, os.path.basename(src))
            try:
                if os.path.exists(dst):
                    if os.path.samefile(src, dst):
                        pass
                    else:
                        os.remove(dst)
                        _link_or_fail(src, dst)
                else:
                    _link_or_fail(src, dst)
            except OSError:
                shutil.copy2(src, dst)  # a small text file: copying is fine
            if src == gps.get("pos_file"):
                pos_in_project = dst
    opened = projects_mod.open_project(project_path, dataset_name)
    return {"ok": True, "project": opened["project"], "created_project": created, "added": added,
            "already_there": skipped, "images_dir": dst_dir, "source": images_dir, "pos_file": pos_in_project}
