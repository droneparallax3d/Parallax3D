# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Tie the PPK base station to a CORS, automatically.

A base whose coordinate comes from its own RINEX header (or from averaging its
own fixes) is only good to a few metres; the whole drone trajectory -- and so
the whole map -- moves with that error. This module finds a survey-grade
coordinate for the base, without anything typed in, from data that is often
already on disk:

1. **Static result against a CORS** (``gnss.static_ppk`` output for this very
   base file, fixed solution). Used as it is. When there is none yet but a CORS /
   reference-station RINEX file covering the base log lies next to the data, the
   base is processed against it automatically (``gnss.static_ppk``, cached).
2. **RTK points measured against a CORS / NTRIP network during the base log**
   (GNSS ``.LLH`` solution logs, Parallax3D / RTKLIB ``.pos`` RTK logs) together
   with the rover's raw observations of the same occupations (RINEX or UBX). Every
   occupation is solved again in static mode against the base (RTKLIB, no antenna
   offsets on either side, exactly as the drone PPK treats the base). The CORS-RTK
   position minus that static position is the base's offset from the CORS frame;
   the corrected base = the base used + that offset. Two or more fixed points that
   agree make it "confirmed"; one fixed point is used with a note.

Nothing in the user's data folders is written: converted logs, work files and the
cached result live in the PPK output folder.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import subprocess
import tempfile
from datetime import datetime, timedelta
from typing import Callable, Dict, List, Optional, Sequence, Tuple

TIE_VERSION = 1
GPS_EPOCH = datetime(1980, 1, 6)

# discovery limits (keep the search fast on big drives)
SEARCH_UP_LEVELS = 3          # folders above the base / rover logs that are searched
SEARCH_DEPTH = 5              # how deep below each of them
SEARCH_MAX_DIRS = 8000
SKIP_DIRS = {
    "dcim", "images", "image", "native", "opensfm", "odm_orthophoto", "odm_dem", "odm_texturing", "odm_meshing",
    "odm_georeferencing", "odm_filterpoints", "odm_report", "parallax3d_preview", "parallax3d_products",
    "stored_data", "1. initial processing", "2. dense cloud & mesh", "3. dsm & orthomosaic", "4. log console",
    "node_modules", "venv", ".git", "__pycache__", "system volume information", "$recycle.bin", "private",
    "mp_root", "avf_info", "thumbnails", "texturing", "dense", "undistorted",
}
SOLUTION_EXTS = (".llh",)                       # GNSS RTK solution logs
RAW_OBS_EXTS = (".obs", ".ubx")                 # + RINEX .YYo

# what counts as one static RTK occupation
MIN_FIXED_EPOCHS = 10
OCCUPATION_JUMP_M = 0.05       # a larger jump starts a new occupation
OCCUPATION_GAP_S = 5.0
OCCUPATION_MAX_SD_M = 0.03     # horizontal scatter of a point that is really standing still
# agreement between points for a "confirmed" tie
AGREE_H_M = 0.05
AGREE_V_M = 0.10
MAX_OFFSET_H_M = 200.0         # larger: wrong site / wrong data
MAX_OFFSET_V_M = 100.0

_NAVSYS_BITS = {"G": 1, "S": 2, "R": 4, "E": 8, "J": 16, "C": 32, "I": 64}

Log = Callable[[str], None]


# ---------------------------------------------------------------------------
# geodesy
# ---------------------------------------------------------------------------
_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def _ecef(lat: float, lon: float, h: float) -> Tuple[float, float, float]:
    la, lo = math.radians(lat), math.radians(lon)
    n = _A / math.sqrt(1.0 - _E2 * math.sin(la) ** 2)
    return ((n + h) * math.cos(la) * math.cos(lo), (n + h) * math.cos(la) * math.sin(lo),
            (n * (1.0 - _E2) + h) * math.sin(la))


def _llh(x: float, y: float, z: float) -> Tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _E2))
    h = 0.0
    for _ in range(10):
        n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def _enu_rows(lat: float, lon: float):
    la, lo = math.radians(lat), math.radians(lon)
    return ((-math.sin(lo), math.cos(lo), 0.0),
            (-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)),
            (math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)))


def enu_difference(a: Dict, b: Dict) -> Tuple[float, float, float]:
    """east/north/up of point a relative to point b (dicts with lat, lon, height)"""
    xa, xb = _ecef(a["lat"], a["lon"], a["height"]), _ecef(b["lat"], b["lon"], b["height"])
    d = [xa[i] - xb[i] for i in range(3)]
    R = _enu_rows(b["lat"], b["lon"])
    return tuple(sum(R[k][i] * d[i] for i in range(3)) for k in range(3))


def shift_enu(p: Dict, e: float, n: float, u: float) -> Dict:
    x = _ecef(p["lat"], p["lon"], p["height"])
    R = _enu_rows(p["lat"], p["lon"])
    d = (e, n, u)
    y = [x[i] + sum(R[k][i] * d[k] for k in range(3)) for i in range(3)]
    lat, lon, h = _llh(*y)
    return {"lat": lat, "lon": lon, "height": h}


def _gpst(date: str, clock: str) -> Optional[datetime]:
    try:
        d = datetime.strptime(date.replace("-", "/"), "%Y/%m/%d")
        hh, mm, ss = clock.split(":")
        return d + timedelta(hours=int(hh), minutes=int(mm), seconds=float(ss))
    except (ValueError, IndexError):
        return None


# ---------------------------------------------------------------------------
# RTK solution logs
# ---------------------------------------------------------------------------
def read_solution(path: str) -> List[Dict]:
    """Epochs of an GNSS .LLH / RTKLIB .pos solution (GPST). Both 'yyyy/mm/dd hh:mm:ss'
    and 'week tow' time columns are read; Q = 1 fix, 2 float, 5 single."""
    rows: List[Dict] = []
    try:
        handle = open(path, "r", encoding="utf-8", errors="ignore")
    except OSError:
        return rows
    with handle:
        for line in handle:
            if not line.strip() or line.startswith("%"):
                continue
            p = line.split()
            try:
                if "/" in p[0] or "-" in p[0][4:]:
                    t = _gpst(p[0], p[1]); k = 2
                else:
                    t = GPS_EPOCH + timedelta(weeks=int(p[0]), seconds=float(p[1])); k = 2
                if t is None:
                    continue
                rows.append({"t": t, "lat": float(p[k]), "lon": float(p[k + 1]), "height": float(p[k + 2]),
                             "q": int(p[k + 3]), "ns": int(p[k + 4]) if len(p) > k + 4 else 0})
            except (ValueError, IndexError):
                continue
    rows.sort(key=lambda r: r["t"])
    return rows


def _median(values: Sequence[float]) -> float:
    s = sorted(values)
    m = len(s) // 2
    return s[m] if len(s) % 2 else 0.5 * (s[m - 1] + s[m])


def occupations(rows: List[Dict], t0: Optional[datetime] = None, t1: Optional[datetime] = None) -> List[Dict]:
    """Static occupations in a solution log: runs of fixed epochs that stay on one spot."""
    out: List[Dict] = []
    cur: List[Dict] = []

    def close():
        if len(cur) >= MIN_FIXED_EPOCHS:
            lat = _median([r["lat"] for r in cur]); lon = _median([r["lon"] for r in cur])
            h = _median([r["height"] for r in cur])
            c = {"lat": lat, "lon": lon, "height": h}
            de = [enu_difference(r, c) for r in cur]
            sd_h = math.sqrt(sum(d[0] ** 2 + d[1] ** 2 for d in de) / len(de))
            sd_v = math.sqrt(sum(d[2] ** 2 for d in de) / len(de))
            if sd_h <= OCCUPATION_MAX_SD_M:
                out.append({"lat": lat, "lon": lon, "height": h, "epochs": len(cur), "start": cur[0]["t"],
                            "end": cur[-1]["t"], "sd_h_m": round(sd_h, 4), "sd_v_m": round(sd_v, 4)})

    for r in rows:
        if r["q"] != 1 or (t0 and r["t"] < t0) or (t1 and r["t"] > t1):
            continue
        if cur:
            gap = (r["t"] - cur[-1]["t"]).total_seconds()
            ref = {"lat": _median([x["lat"] for x in cur[-30:]]), "lon": _median([x["lon"] for x in cur[-30:]]),
                   "height": _median([x["height"] for x in cur[-30:]])}
            e, n, _u = enu_difference(r, ref)
            if gap > OCCUPATION_GAP_S or math.hypot(e, n) > OCCUPATION_JUMP_M:
                close(); cur = []
        cur.append(r)
    close()
    return out


# ---------------------------------------------------------------------------
# RTCM 3 (reference station of the correction stream)
# ---------------------------------------------------------------------------
def _crc24q(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def rtcm_station(path: str, max_bytes: int = 4 * 1024 * 1024) -> Optional[Dict]:
    """Reference-station id, ARP (1005/1006) and antenna (1007/1008/1033) of an RTCM 3 log."""
    try:
        with open(path, "rb") as handle:
            raw = handle.read(max_bytes)
    except OSError:
        return None
    info: Dict = {}
    types: Dict[int, int] = {}
    i = 0
    while i + 6 <= len(raw):
        if raw[i] != 0xD3:
            i += 1
            continue
        ln = ((raw[i + 1] & 0x03) << 8) | raw[i + 2]
        if i + 6 + ln > len(raw):
            break
        if _crc24q(raw[i:i + 3 + ln]) != int.from_bytes(raw[i + 3 + ln:i + 6 + ln], "big"):
            i += 1
            continue
        p = raw[i + 3:i + 3 + ln]
        i += 6 + ln
        v, nbits, pos = int.from_bytes(p, "big"), len(p) * 8, 0

        def u(k):
            nonlocal pos
            x = (v >> (nbits - pos - k)) & ((1 << k) - 1)
            pos += k
            return x

        def s(k):
            x = u(k)
            return x - (1 << k) if x & (1 << (k - 1)) else x
        mt = u(12)
        types[mt] = types.get(mt, 0) + 1
        if mt in (1005, 1006) and "lat" not in info:
            sid = u(12); u(6); u(4)
            x = s(38) * 1e-4; u(2); y = s(38) * 1e-4; u(2); z = s(38) * 1e-4
            ah = u(16) * 1e-4 if mt == 1006 else 0.0
            lat, lon, h = _llh(x, y, z)
            info.update(station_id=sid, lat=lat, lon=lon, height=h, antenna_height_m=ah)
        elif mt in (1007, 1008, 1033) and "antenna" not in info:
            u(12)
            n = u(8)
            info["antenna"] = bytes(u(8) for _ in range(n)).decode("ascii", "replace").strip()
    if not info and not types:
        return None
    info["message_types"] = sorted(types)
    info["network_rtk"] = any(t in types for t in (1014, 1015, 1016, 1017, 1037, 1038, 1039))
    info["path"] = path
    return info


# ---------------------------------------------------------------------------
# discovery
# ---------------------------------------------------------------------------
def _is_rinex_obs(name: str) -> bool:
    lower = name.lower()
    if lower.endswith(".obs") or lower.endswith(".rnx") and "_mo" in lower:
        return True
    ext = os.path.splitext(lower)[1]
    return len(ext) == 4 and ext[1:3].isdigit() and ext[-1] == "o"


def _walk(root: str, depth: int, budget: List[int]):
    try:
        entries = list(os.scandir(root))
    except OSError:
        return
    budget[0] -= 1
    files = [e for e in entries if e.is_file()]
    yield root, files
    if depth <= 0 or budget[0] <= 0:
        return
    for e in entries:
        if e.is_dir() and e.name.lower() not in SKIP_DIRS and not e.name.startswith("."):
            yield from _walk(e.path, depth - 1, budget)
            if budget[0] <= 0:
                return


def search_roots(paths: Sequence[str]) -> List[str]:
    roots: List[str] = []
    for p in paths:
        if not p:
            continue
        d = os.path.dirname(os.path.abspath(p))
        for _ in range(SEARCH_UP_LEVELS + 1):
            if d not in roots:
                roots.append(d)
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
    # search from the top: a root inside another one is covered by it
    top = []
    for r in sorted(roots, key=len):
        if not any(os.path.commonpath([r, t]) == t for t in top):
            top.append(r)
    return top


def find_solution_logs(roots: Sequence[str], exclude: Sequence[str] = ()) -> List[str]:
    ex = {os.path.normcase(os.path.abspath(p)) for p in exclude if p}
    out: List[str] = []
    budget = [SEARCH_MAX_DIRS]
    for root in roots:
        for _d, files in _walk(root, SEARCH_DEPTH, budget):
            for f in files:
                if f.name.lower().endswith(SOLUTION_EXTS) and os.path.normcase(f.path) not in ex:
                    out.append(f.path)
    return sorted(set(out))


def _span(path: str, cache: Dict) -> Optional[Tuple[datetime, datetime]]:
    if path in cache:
        return cache[path]
    from gnss.obs_span import observation_span
    try:
        s = observation_span(path)
        val = (s["start"], s["end"] or s["start"]) if s.get("start") else None
    except Exception:  # noqa: BLE001 -- unreadable log: not a candidate
        val = None
    cache[path] = val
    return val


def find_raw_log(occ: Dict, near: str, exclude: Sequence[str], span_cache: Dict) -> Optional[str]:
    """Raw observations (RINEX preferred, else UBX) covering the occupation, searched
    in the solution log's folder (and two levels below)."""
    ex = {os.path.normcase(os.path.abspath(p)) for p in exclude if p}
    best = None
    budget = [500]
    for _d, files in _walk(os.path.dirname(near), 2, budget):
        for f in files:
            name = f.name.lower()
            if os.path.normcase(f.path) in ex:
                continue
            kind = "rinex" if _is_rinex_obs(name) else ("ubx" if name.endswith(".ubx") else None)
            if not kind:
                continue
            sp = _span(f.path, span_cache)
            if not sp or sp[0] > occ["start"] + timedelta(seconds=30) or sp[1] < occ["end"] - timedelta(seconds=30):
                continue
            score = (0 if kind == "rinex" else 1, (sp[1] - sp[0]).total_seconds())
            if best is None or score < best[0]:
                best = (score, f.path, kind)
    return best[1] if best else None


# ---------------------------------------------------------------------------
# static solve of one occupation against the base
# ---------------------------------------------------------------------------
def _write_static_conf(path: str, base: Dict, navsys: str = "GREJC") -> None:
    nv = 0
    for ch in navsys:
        nv |= _NAVSYS_BITS.get(ch, 0)
    lines = [
        "# generated by Parallax3D base tie",
        "pos1-posmode=static", "pos1-soltype=forward", "pos1-frequency=l1+l2",
        "pos1-navsys=%d" % nv, "pos1-elmask=15", "pos1-tropopt=saas", "pos1-ionoopt=brdc",
        "pos2-armode=fix-and-hold", "pos2-gloarmode=off", "pos2-bdsarmode=on", "pos2-arthres=3",
        # no antenna offsets on either side: the base position is used exactly as the drone PPK uses it
        "ant1-anttype=", "ant1-antdele=0", "ant1-antdeln=0", "ant1-antdelu=0",
        "ant2-anttype=", "ant2-antdele=0", "ant2-antdeln=0", "ant2-antdelu=0",
        "ant2-postype=llh", "ant2-pos1=%.10f" % base["lat"], "ant2-pos2=%.10f" % base["lon"],
        "ant2-pos3=%.4f" % base["height"],
        "out-solformat=llh", "out-outhead=on", "out-outopt=on", "out-timeform=tow", "out-timendec=3",
        "out-height=ellipsoidal",
    ]
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def static_solve(rnx2rtkp: str, point_obs: str, base_obs: str, nav_files: Sequence[str], base: Dict,
                 t0: datetime, t1: datetime, work: str, timeout_sec: int = 600) -> Optional[Dict]:
    os.makedirs(work, exist_ok=True)
    conf = os.path.join(work, "tie.conf")
    out = os.path.join(work, "tie.pos")
    _write_static_conf(conf, base)
    ts = ["-ts", t0.strftime("%Y/%m/%d"), t0.strftime("%H:%M:%S")]
    te = ["-te", t1.strftime("%Y/%m/%d"), t1.strftime("%H:%M:%S")]
    cmd = [rnx2rtkp, "-k", conf, *ts, *te, "-o", out, point_obs, base_obs, *nav_files]
    try:
        subprocess.run(cmd, cwd=work, capture_output=True, text=True, timeout=timeout_sec, errors="replace")
    except (OSError, subprocess.TimeoutExpired):
        return None
    rows = read_solution(out)
    fixed = [r for r in rows if r["q"] == 1]
    if not fixed:
        return {"q": rows[-1]["q"] if rows else 0, "epochs": len(rows)}
    last = fixed[-1]           # the static filter has used every observation by then
    return {"lat": last["lat"], "lon": last["lon"], "height": last["height"], "q": 1, "ns": last["ns"],
            "epochs": len(rows), "fixed_epochs": len(fixed)}


# ---------------------------------------------------------------------------
# combination
# ---------------------------------------------------------------------------
def combine(base: Dict, points: List[Dict]) -> Optional[Dict]:
    """points: [{'rtk': {lat,lon,height}, 'static': {lat,lon,height,q}, ...}] -> corrected base"""
    good = []
    for p in points:
        st = p.get("static") or {}
        if st.get("q") != 1:
            p["used"] = False; p["why"] = "static solution not fixed"
            continue
        e, n, u = enu_difference(p["rtk"], st)
        p["offset_enu_m"] = [round(e, 4), round(n, 4), round(u, 4)]
        if math.hypot(e, n) > MAX_OFFSET_H_M or abs(u) > MAX_OFFSET_V_M:
            p["used"] = False; p["why"] = "offset too large (another site?)"
            continue
        good.append((e, n, u, p))
    if not good:
        return None
    # robust centre, then drop points that disagree with it
    me = _median([g[0] for g in good]); mn = _median([g[1] for g in good]); mu = _median([g[2] for g in good])
    keep = [g for g in good if math.hypot(g[0] - me, g[1] - mn) <= max(AGREE_H_M, 0.0) * 3 and abs(g[2] - mu) <= AGREE_V_M * 3]
    if not keep:
        keep = good
    for g in good:
        g[3]["used"] = g in keep
        if g not in keep:
            g[3]["why"] = "disagrees with the other points"
    e = sum(g[0] for g in keep) / len(keep); n = sum(g[1] for g in keep) / len(keep); u = sum(g[2] for g in keep) / len(keep)
    spread_h = max(math.hypot(g[0] - e, g[1] - n) for g in keep)
    spread_v = max(abs(g[2] - u) for g in keep)
    confirmed = len(keep) >= 2 and spread_h <= AGREE_H_M and spread_v <= AGREE_V_M
    new = shift_enu(base, e, n, u)
    return {"offset_enu_m": [round(e, 4), round(n, 4), round(u, 4)], "points_used": len(keep),
            "spread_h_m": round(spread_h, 4), "spread_v_m": round(spread_v, 4), "confirmed": confirmed, **new}


# ---------------------------------------------------------------------------
# 1. static result of this base against a CORS
# ---------------------------------------------------------------------------
def static_result_for(base_obs: str, folders: Sequence[str]) -> Optional[Dict]:
    """A Parallax3D static .pos (gnss.static_ppk) solved for this base file, fixed."""
    want = os.path.normcase(os.path.abspath(base_obs))
    want_name = os.path.basename(base_obs).lower()
    best = None
    for folder in folders:
        if not folder or not os.path.isdir(folder):
            continue
        for name in os.listdir(folder):
            if not name.lower().endswith(".pos"):
                continue
            path = os.path.join(folder, name)
            head, rows = [], []
            try:
                with open(path, "r", encoding="utf-8", errors="ignore") as handle:
                    for line in handle:
                        (head if line.startswith("%") else rows).append(line.rstrip("\n"))
            except OSError:
                continue
            if not any("Parallax3D static" in h for h in head[:2]):
                continue
            inputs = [h.split(":", 1)[1].strip() for h in head if h.startswith("% inp file")]
            if not inputs:
                continue
            first = inputs[0]
            if os.path.normcase(os.path.abspath(first)) != want and os.path.basename(first).lower() != want_name:
                continue
            sol = read_solution(path)
            fixed = [r for r in sol if r["q"] == 1]
            if not fixed:
                continue
            r = fixed[-1]
            ref = next((h for h in head if h.startswith("% ref pos")), "")
            cand = {"lat": r["lat"], "lon": r["lon"], "height": r["height"], "file": path,
                    "cors_file": inputs[1] if len(inputs) > 1 else None, "ref": ref[11:].strip(),
                    "mtime": os.path.getmtime(path)}
            if best is None or cand["mtime"] > best["mtime"]:
                best = cand
    return best


# ---------------------------------------------------------------------------
# entry point used by drone PPK
# ---------------------------------------------------------------------------
def _stamp(paths: Sequence[str]) -> List:
    out = []
    for p in paths:
        try:
            out.append([os.path.abspath(p), os.path.getsize(p), int(os.path.getmtime(p))])
        except OSError:
            out.append([p, 0, 0])
    return out


CORS_MIN_OVERLAP = 0.8         # a CORS file must cover this share of the base log
CORS_MIN_DIST_M = 50.0         # closer: the same station (or a GCP rover next to it)
CORS_MAX_DIST_M = 100000.0


def find_cors_rinex(roots: Sequence[str], base_obs: str, base: Dict, exclude: Sequence[str],
                    span_cache: Dict, bspan: Tuple[datetime, datetime]) -> List[str]:
    """RINEX observation files of another fixed station that cover the base log:
    a CORS / reference station (header position, 50 m - 100 km away)."""
    from gnss.drone_ppk import read_rinex_station
    ex = {os.path.normcase(os.path.abspath(p)) for p in exclude if p}
    dur = max((bspan[1] - bspan[0]).total_seconds(), 1.0)
    out = []
    budget = [SEARCH_MAX_DIRS]
    for root in roots:
        for _d, files in _walk(root, SEARCH_DEPTH, budget):
            for f in files:
                if not _is_rinex_obs(f.name) or os.path.normcase(f.path) in ex:
                    continue
                try:
                    if f.stat().st_size < 100 * 1024:
                        continue
                except OSError:
                    continue
                sp = _span(f.path, span_cache)
                if not sp:
                    continue
                overlap = (min(sp[1], bspan[1]) - max(sp[0], bspan[0])).total_seconds()
                if overlap < CORS_MIN_OVERLAP * dur:
                    continue
                st = read_rinex_station(f.path)
                if not st.get("xyz"):
                    continue
                lat, lon, h = _llh(*st["xyz"])
                e, n, _u = enu_difference({"lat": lat, "lon": lon, "height": h}, base)
                dist = math.hypot(e, n)
                if CORS_MIN_DIST_M < dist < CORS_MAX_DIST_M:
                    out.append((dist, f.path))
    return [p for _d, p in sorted(set(out))]


def cors_base(base_obs: str, base: Dict, rover_obs: Optional[str], nav_files: Sequence[str], rnx2rtkp: str,
              cache_dir: str, log: Log = print) -> Optional[Dict]:
    """Survey-grade position for the base (CORS frame) or None. ``base`` is the
    position the PPK would otherwise use (header / average)."""
    base_obs = os.path.abspath(base_obs)
    span_cache: Dict = {}
    bspan = _span(base_obs, span_cache)
    roots = search_roots([base_obs, rover_obs])
    # 1. a static result of this base against a CORS (made by the user, or automatically below)
    auto_dir = os.path.join(cache_dir, "cors_static")
    st = static_result_for(base_obs, [os.path.join(os.path.dirname(base_obs), "static"), auto_dir])
    if not st and bspan:
        # 1b. a CORS RINEX file next to the data: process the base against it now
        for cors in find_cors_rinex(roots, base_obs, base, [base_obs, rover_obs], span_cache, bspan)[:2]:
            try:
                from gnss.static_ppk import run_static_processing
                log("[gnss] CORS file found (%s): processing the base against it (static)" % os.path.basename(cors))
                res = run_static_processing(base_obs, cors, nav_files=list(nav_files), output_dir=auto_dir)
            except Exception as exc:  # noqa: BLE001
                log("[gnss] Static processing against %s failed: %s" % (os.path.basename(cors), exc))
                continue
            if res.get("q") == 1:
                st = static_result_for(base_obs, [auto_dir])
                break
            log("[gnss] Static processing against %s gave no fixed solution (Q=%s); not used." % (
                os.path.basename(cors), res.get("q")))
    if st:
        d = enu_difference(st, base)
        log("[gnss] Base tied to CORS by static processing: %s (%.2f m horizontally, %+.2f m vertically from the "
            "base file's position)" % (os.path.basename(st["file"]), math.hypot(d[0], d[1]), d[2]))
        return {"source": "cors_static", "lat": st["lat"], "lon": st["lon"], "height": st["height"],
                "description": "static processing of this base against a CORS (%s; %s)" % (
                    os.path.basename(st.get("cors_file") or "?"), os.path.basename(st["file"])),
                "reference_base": {k: base.get(k) for k in ("source", "lat", "lon", "height")},
                "shift_from_reference_m": [round(v, 4) for v in d]}

    # 2. RTK points measured against a CORS during the base log
    if not bspan:
        return None
    logs = find_solution_logs(roots, exclude=[base_obs, rover_obs])
    occs = []
    for path in logs:
        for occ in occupations(read_solution(path), bspan[0], bspan[1]):
            occ["solution_log"] = path
            occs.append(occ)
    if not occs:
        return None
    raw = []
    for occ in occs:
        r = find_raw_log(occ, occ["solution_log"], [base_obs, rover_obs], span_cache)
        if r:
            occ["raw_log"] = r
            raw.append(r)
    occs = [o for o in occs if o.get("raw_log")]
    if not occs:
        log("[gnss] RTK points found near the base log, but none has its raw observations (RINEX/UBX); "
            "the base cannot be tied to the CORS.")
        return None
    stamp = {"v": TIE_VERSION, "base": _stamp([base_obs]), "logs": _stamp(sorted({o["solution_log"] for o in occs})),
             "raw": _stamp(sorted(set(raw))), "nav": _stamp(nav_files),
             "base_used": [round(float(base.get(k) or 0.0), 9) for k in ("lat", "lon", "height")]}
    key = hashlib.md5(json.dumps(stamp, sort_keys=True, default=str).encode()).hexdigest()[:12]
    os.makedirs(cache_dir, exist_ok=True)
    cache = os.path.join(cache_dir, os.path.splitext(os.path.basename(base_obs))[0] + ".base_tie.json")
    try:
        with open(cache, "r", encoding="utf-8") as handle:
            saved = json.load(handle)
        if saved.get("key") == key:
            return saved.get("result")
    except (OSError, ValueError):
        pass

    work = tempfile.mkdtemp(prefix="parallax3d_base_tie_")
    try:
        points = []
        converted: Dict[str, Optional[str]] = {}
        for k, occ in enumerate(occs):
            obs = occ["raw_log"]
            navs = list(nav_files)
            if obs.lower().endswith(".ubx"):
                if obs not in converted:
                    try:
                        from gnss.convert import convert_to_rinex
                        res = convert_to_rinex(obs, output_dir=os.path.join(cache_dir, "base_tie_rinex"), version="3.04")
                        converted[obs] = res.get("obs_file")
                        navs += res.get("nav_files") or []
                    except Exception as exc:  # noqa: BLE001
                        log("[gnss] Could not convert %s to RINEX (%s)" % (os.path.basename(obs), exc))
                        converted[obs] = None
                obs = converted[obs]
                if not obs:
                    continue
            t0 = occ["start"] - timedelta(seconds=1)
            t1 = occ["end"] + timedelta(seconds=1)
            stc = static_solve(rnx2rtkp, obs, base_obs, navs, base, t0, t1, os.path.join(work, "p%02d" % k))
            station = None
            for f in os.listdir(os.path.dirname(occ["solution_log"])):
                if f.lower().endswith((".rtcm3", ".rtcm", ".rtc")):
                    station = rtcm_station(os.path.join(os.path.dirname(occ["solution_log"]), f))
                    if station:
                        station = {k2: station.get(k2) for k2 in ("station_id", "lat", "lon", "height", "antenna",
                                                                   "network_rtk")}
                        break
            points.append({"solution_log": occ["solution_log"], "raw_log": occ["raw_log"],
                           "rtk": {k2: occ[k2] for k2 in ("lat", "lon", "height")}, "epochs": occ["epochs"],
                           "start": occ["start"].strftime("%Y/%m/%d %H:%M:%S"), "end": occ["end"].strftime("%H:%M:%S"),
                           "rtk_sd_h_m": occ["sd_h_m"], "static": stc, "reference_station": station})
        res = combine(base, points)
        result = None
        if res:
            stations = sorted({(p["reference_station"] or {}).get("station_id") for p in points
                               if p.get("reference_station")} - {None})
            e, n, u = res["offset_enu_m"]
            desc = ("tied to the CORS through %d RTK point%s measured during the base log (%s): base moved "
                    "E %+.3f N %+.3f Up %+.3f m from %s" % (
                        res["points_used"], "s" if res["points_used"] != 1 else "",
                        ("station %s" % ", ".join(str(s) for s in stations)) if stations else "correction stream",
                        e, n, u, base.get("source")))
            result = {"source": "cors_rtk_tie", "lat": res["lat"], "lon": res["lon"], "height": res["height"],
                      "description": desc, "confirmed": res["confirmed"],
                      "tie": {"offset_enu_m": res["offset_enu_m"], "points_used": res["points_used"],
                              "spread_h_m": res["spread_h_m"], "spread_v_m": res["spread_v_m"], "points": points},
                      "reference_base": {k: base.get(k) for k in ("source", "lat", "lon", "height")}}
            if not res["confirmed"]:
                result["warning"] = (
                    "Base tied to the CORS through only %d fixed RTK point%s%s; it could not be cross-checked. "
                    "Measure two or more points (or process the base against a CORS file) to confirm it." % (
                        res["points_used"], "s" if res["points_used"] != 1 else "",
                        "" if res["points_used"] < 2 else " that disagree by %.2f m / %.2f m" % (
                            res["spread_h_m"], res["spread_v_m"])))
            log("[gnss] %s" % desc)
        else:
            log("[gnss] RTK points found (%d) but none could be solved (fixed) against the base; base not tied."
                % len(points))
        try:
            with open(cache, "w", encoding="utf-8") as handle:
                json.dump({"key": key, "stamp": stamp, "result": result}, handle, indent=2, default=str)
        except OSError:
            pass
        return result
    finally:
        shutil.rmtree(work, ignore_errors=True)
