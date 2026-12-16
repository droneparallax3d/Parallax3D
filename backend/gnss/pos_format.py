# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""RTKLIB .pos solution formats: writing the user's chosen format, reading any.

The PPK solver always works internally in RTKLIB's lat/lon/height layout with
GPS week + seconds-of-week time (that is what the forward/backward combiner
reads). The files handed to the user are then written in the Solution format
and Time format chosen in Kinematic Settings, exactly as rnx2rtkp would write
them with out-solformat / out-timeform / out-timesys:

    solution format  llh  latitude(deg) longitude(deg) height(m)   (WGS84, ellipsoidal)
                     xyz  x-ecef(m) y-ecef(m) z-ecef(m)
                     enu  e/n/u-baseline(m) from the base position (header "ref pos")
    time format      gpst_hms  2026/05/25 10:23:35.600  (GPST)
                     utc_hms   2026/05/25 10:23:17.600  (UTC)
                     gpst_tow  2420 123815.600          (GPS week, seconds of week)

`read_layout` + `to_llh` let every reader in the app (trajectory preview,
geotagging) take a .pos in any of these layouts back to lat/lon/height.
"""

from __future__ import annotations

import math
import os
import re
from datetime import datetime, timedelta
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

GPS_EPOCH = datetime(1980, 1, 6)
WEEK_SEC = 604800.0

_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)

SOLUTION_FORMATS = ("llh", "xyz", "enu")
TIME_FORMATS = ("gpst_hms", "utc_hms", "gpst_tow")

_LEGEND_TAIL = ",Q=1:fix,2:float,3:sbas,4:dgps,5:single,6:ppp,ns=# of satellites)"
_LEGENDS = {
    "llh": "% (lat/lon/height=WGS84/ellipsoidal" + _LEGEND_TAIL,
    "xyz": "% (x/y/z-ecef=WGS84" + _LEGEND_TAIL,
    "enu": "% (e/n/u-baseline=WGS84" + _LEGEND_TAIL,
}
_COLUMNS = {
    "llh": "%14s %14s %10s %3s %3s %8s %8s %8s %8s %8s %8s %6s %6s" % (
        "latitude(deg)", "longitude(deg)", "height(m)", "Q", "ns",
        "sdn(m)", "sde(m)", "sdu(m)", "sdne(m)", "sdeu(m)", "sdun(m)", "age(s)", "ratio"),
    "xyz": "%14s %14s %14s %3s %3s %8s %8s %8s %8s %8s %8s %6s %6s" % (
        "x-ecef(m)", "y-ecef(m)", "z-ecef(m)", "Q", "ns",
        "sdx(m)", "sdy(m)", "sdz(m)", "sdxy(m)", "sdyz(m)", "sdzx(m)", "age(s)", "ratio"),
    "enu": "%14s %14s %14s %3s %3s %8s %8s %8s %8s %8s %8s %6s %6s" % (
        "e-baseline(m)", "n-baseline(m)", "u-baseline(m)", "Q", "ns",
        "sde(m)", "sdn(m)", "sdu(m)", "sden(m)", "sdnu(m)", "sdue(m)", "age(s)", "ratio"),
}


# ---------------------------------------------------------------- geometry
def llh_to_ecef(lat_deg: float, lon_deg: float, h: float) -> Tuple[float, float, float]:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
    return ((n + h) * math.cos(lat) * math.cos(lon),
            (n + h) * math.cos(lat) * math.sin(lon),
            (n * (1.0 - _E2) + h) * math.sin(lat))


def ecef_to_llh(x: float, y: float, z: float) -> Tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _E2))
    h = 0.0
    for _ in range(10):
        n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def _enu_matrix(lat_deg: float, lon_deg: float) -> List[List[float]]:
    """Rows = east, north, up unit vectors in ECEF (RTKLIB xyz2enu)."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sl, cl, sp, cp = math.sin(lon), math.cos(lon), math.sin(lat), math.cos(lat)
    return [[-sl, cl, 0.0], [-sp * cl, -sp * sl, cp], [cp * cl, cp * sl, sp]]


def ecef_to_enu(dx: float, dy: float, dz: float, ref_lat: float, ref_lon: float) -> Tuple[float, float, float]:
    e = _enu_matrix(ref_lat, ref_lon)
    return tuple(r[0] * dx + r[1] * dy + r[2] * dz for r in e)  # type: ignore[return-value]


def enu_to_llh(e: float, n: float, u: float, ref: Sequence[float]) -> Tuple[float, float, float]:
    m = _enu_matrix(ref[0], ref[1])
    bx, by, bz = llh_to_ecef(ref[0], ref[1], ref[2])
    # inverse of an orthonormal matrix = transpose
    dx = m[0][0] * e + m[1][0] * n + m[2][0] * u
    dy = m[0][1] * e + m[1][1] * n + m[2][1] * u
    dz = m[0][2] * e + m[1][2] * n + m[2][2] * u
    return ecef_to_llh(bx + dx, by + dy, bz + dz)


def _sq(v: float) -> float:
    """RTKLIB stores covariances as sign(c)*sqrt(|c|); undo that."""
    return -v * v if v < 0 else v * v


def _sqvar(c: float) -> float:
    return -math.sqrt(-c) if c < 0 else math.sqrt(c)


def _enu_cov(sd: Sequence[float]) -> List[List[float]]:
    """3x3 E/N/U covariance from RTKLIB llh sd columns
    (sdn, sde, sdu, sdne, sdeu, sdun)."""
    sdn, sde, sdu, sdne, sdeu, sdun = (list(sd) + [0.0] * 6)[:6]
    ee, nn, uu = sde * sde, sdn * sdn, sdu * sdu
    en, eu, nu = _sq(sdne), _sq(sdeu), _sq(sdun)
    return [[ee, en, eu], [en, nn, nu], [eu, nu, uu]]


def _xyz_sd(sd: Sequence[float], lat: float, lon: float) -> List[float]:
    q = _enu_cov(sd)
    m = _enu_matrix(lat, lon)  # enu = m * xyz  ->  P_xyz = m^T Q m
    p = [[sum(m[k][i] * q[k][l] * m[l][j] for k in range(3) for l in range(3)) for j in range(3)]
         for i in range(3)]
    return [math.sqrt(max(p[0][0], 0.0)), math.sqrt(max(p[1][1], 0.0)), math.sqrt(max(p[2][2], 0.0)),
            _sqvar(p[0][1]), _sqvar(p[1][2]), _sqvar(p[2][0])]


# ---------------------------------------------------------------- time
def _gpst_datetime(week: int, tow: float) -> Tuple[datetime, int]:
    """GPST datetime rounded to whole milliseconds, and those milliseconds."""
    ms = int(round((week * WEEK_SEC + tow) * 1000.0))
    return GPS_EPOCH + timedelta(milliseconds=ms), ms


def _leap(when: datetime) -> int:
    try:
        from geotag.time_systems import gps_minus_utc_seconds
        return int(gps_minus_utc_seconds(when))
    except Exception:  # pragma: no cover - geotag always ships with the backend
        return 18


def format_time(week: int, tow: float, time_format: str) -> str:
    if time_format == "gpst_tow":
        return "%4d %10.3f" % (week, tow)
    t, ms = _gpst_datetime(week, tow)
    if time_format == "utc_hms":
        t = t - timedelta(seconds=_leap(t))
    return "%s.%03d" % (t.strftime("%Y/%m/%d %H:%M:%S"), ms % 1000)


def _time_label(time_format: str) -> str:
    # Same width RTKLIB uses: 20 chars for date-time, 12 for week+tow (3 decimals).
    name = "UTC" if time_format == "utc_hms" else "GPST"
    width = 20 if time_format in ("gpst_hms", "utc_hms") else 12
    return "%  " + name.ljust(width) + " "


# ---------------------------------------------------------------- write
def write_formatted(path: str, header: Iterable[str], rows: Dict[float, Dict], solution_format: str,
                    time_format: str, ref_llh: Optional[Sequence[float]] = None,
                    note: Optional[str] = None) -> None:
    """Write canonical rows (week/tow + lat/lon/h, RTKLIB llh sd columns) in
    the chosen solution + time format. `header` is the RTKLIB header of the
    run (its legend and column lines are replaced)."""
    if solution_format not in SOLUTION_FORMATS:
        raise ValueError("Unknown solution format %r" % solution_format)
    if time_format not in TIME_FORMATS:
        raise ValueError("Unknown time format %r" % time_format)
    if solution_format == "enu" and not ref_llh:
        raise ValueError("E/N/U baseline output needs the base position.")
    keep: List[str] = []
    for line in header:
        body = line.lstrip("%").strip().lower()
        if body.startswith("(lat/lon/height") or body.startswith("(x/y/z-ecef") or body.startswith("(e/n/u-baseline"):
            continue
        if body.startswith(("gpst ", "utc ", "jst ")) or body in ("gpst", "utc", "jst"):
            continue
        keep.append(line)
    # The trailing "%" spacer RTKLIB writes before the legend stays where it was.
    if ref_llh is not None and solution_format == "enu":
        bx, by, bz = llh_to_ecef(ref_llh[0], ref_llh[1], ref_llh[2])
    with open(path, "w", encoding="utf-8") as handle:
        for line in keep:
            handle.write(line + "\n")
        if note:
            handle.write("%% parallax3d: %s\n" % note)
        handle.write(_LEGENDS[solution_format] + "\n")
        handle.write(_time_label(time_format) + _COLUMNS[solution_format] + "\n")
        for key in sorted(rows):
            r = rows[key]
            sd = (list(r.get("sd") or []) + [0.0] * 6)[:6]
            t = format_time(r["week"], r["tow"], time_format)
            if solution_format == "llh":
                body = "%14.9f %14.9f %10.4f" % (r["lat"], r["lon"], r["h"])
                sds = sd
            elif solution_format == "xyz":
                body = "%14.4f %14.4f %14.4f" % llh_to_ecef(r["lat"], r["lon"], r["h"])
                sds = _xyz_sd(sd, r["lat"], r["lon"])
            else:
                x, y, z = llh_to_ecef(r["lat"], r["lon"], r["h"])
                e, n, u = ecef_to_enu(x - bx, y - by, z - bz, ref_llh[0], ref_llh[1])
                body = "%14.4f %14.4f %14.4f" % (e, n, u)
                sdn, sde, sdu, sdne, sdeu, sdun = sd
                sds = [sde, sdn, sdu, sdne, sdun, sdeu]
            handle.write("%s %s %3d %3d %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f %6.2f %6.1f\n" % (
                t, body, r["q"], r["ns"], sds[0], sds[1], sds[2], sds[3], sds[4], sds[5],
                r.get("age", 0.0), r.get("ratio", 0.0)))


# ---------------------------------------------------------------- read
_REF_RE = re.compile(r"ref pos\s*:\s*([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)")


def read_layout(path: str) -> Dict:
    """Coordinates (llh / xyz / enu), base reference position and time system
    of an RTKLIB-style .pos file, from its header."""
    info: Dict = {"coords": "llh", "ref_llh": None, "time_system": "GPST", "coords_source": "default"}
    try:
        with open(path, "r", encoding="utf-8-sig", errors="ignore") as handle:
            for raw in handle:
                line = raw.strip()
                if not line:
                    continue
                if not line.startswith("%"):
                    break
                low = line.lower()
                m = _REF_RE.search(low)
                if m:
                    try:
                        vals = [float(v) for v in m.groups()]
                        # RTKLIB writes the ref pos as lat lon height; an ECEF ref
                        # (|x| > 1000 km) is converted.
                        if abs(vals[0]) > 1000.0:
                            vals = list(ecef_to_llh(*vals))
                        info["ref_llh"] = tuple(vals)
                    except ValueError:
                        pass
                if "(x/y/z-ecef" in low or "x-ecef" in low:
                    info["coords"], info["coords_source"] = "xyz", "header"
                elif "(e/n/u-baseline" in low or "e-baseline" in low:
                    info["coords"], info["coords_source"] = "enu", "header"
                elif "(lat/lon/height" in low or "latitude" in low:
                    info["coords"], info["coords_source"] = "llh", "header"
                if "latitude" in low or "x-ecef" in low or "e-baseline" in low:
                    first = line.lstrip("%").split()[0].upper()
                    if first in ("GPST", "UTC", "JST"):
                        info["time_system"] = first
    except OSError:
        pass
    return info


def to_llh(v1: float, v2: float, v3: float, layout: Dict) -> Optional[Tuple[float, float, float]]:
    """lat/lon/height of one row's three coordinate columns."""
    coords = layout.get("coords", "llh")
    if coords == "enu":
        ref = layout.get("ref_llh")
        if not ref:
            return None
        return enu_to_llh(v1, v2, v3, ref)
    if coords == "xyz" or (abs(v1) > 360 and abs(v2) > 360):
        return ecef_to_llh(v1, v2, v3)
    return v1, v2, v3
