# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Stop & Go.

the field app records survey points with timestamps. Here the rover log is solved
by PPK against the base, every point's solution epochs are averaged over its
timestamps, and a corrected CSV is written (``<name>_corrected.csv``).

  1. PPK on base + rover                       (gnss.drone_ppk.run_drone_ppk, unchanged)
  2. match the Flow CSV timestamps to the PPK epochs (UTC -> GPST)
  3. average the positions of each point
  4. write the corrected CSV

The Flow CSV is read by column name, so exports with different column sets
work: a point needs a name and either an averaging start/end or one time.
"""

from __future__ import annotations

import csv
import datetime
import math
import os
import re
from typing import Dict, List, Optional, Tuple

from gnss.drone_ppk import run_drone_ppk

GPS_EPOCH = datetime.datetime(1980, 1, 6)
# A survey point whose averaged epochs scatter more than this was not held still.
MOVING_SIGMA_H_M = 0.10

# GPS time minus UTC (seconds) from each date on.
_LEAP = [
    ((1981, 7, 1), 1), ((1982, 7, 1), 2), ((1983, 7, 1), 3), ((1985, 7, 1), 4), ((1988, 1, 1), 5),
    ((1990, 1, 1), 6), ((1991, 1, 1), 7), ((1992, 7, 1), 8), ((1993, 7, 1), 9), ((1994, 7, 1), 10),
    ((1996, 1, 1), 11), ((1997, 7, 1), 12), ((1999, 1, 1), 13), ((2006, 1, 1), 14), ((2009, 1, 1), 15),
    ((2012, 7, 1), 16), ((2015, 7, 1), 17), ((2017, 1, 1), 18),
]

_NAME_KEYS = ("name", "point name", "pointname", "point", "point id", "id", "label", "point number")
_START_KEYS = ("averaging start", "average start", "avg start", "start", "start time", "time start", "begin", "from")
_END_KEYS = ("averaging end", "average end", "avg end", "end", "end time", "time end", "stop", "to")
_TIME_KEYS = ("time", "timestamp", "time (utc)", "utc", "utc time", "datetime", "date time", "date and time", "gps time")
_LAT_KEYS = ("latitude", "lat")
_LON_KEYS = ("longitude", "lon", "long", "lng")
_HGT_KEYS = ("ellipsoidal height", "ellipsoid height", "height", "ellipsoidal elevation", "h")
_ELEV_KEYS = ("elevation", "orthometric height", "altitude")
_EAST_KEYS = ("easting", "x")
_NORTH_KEYS = ("northing", "y")
_ANT_KEYS = ("antenna height", "pole height", "rod height", "ant height")


def gps_minus_utc(day: datetime.datetime) -> int:
    seconds = 0
    for (y, m, d), value in _LEAP:
        if day >= datetime.datetime(y, m, d):
            seconds = value
    return seconds


def _norm(text: str) -> str:
    return re.sub(r"\s+", " ", re.sub(r"[_\-]+", " ", (text or "").strip().lower()))


def _find(headers: List[str], keys: Tuple[str, ...], exclude: Tuple[str, ...] = ()) -> Optional[int]:
    normed = [_norm(h) for h in headers]
    for key in keys:  # exact first, so "Time" never grabs "Time zone"
        for i, h in enumerate(normed):
            if h == key and not any(x in h for x in exclude):
                return i
    for key in keys:
        if len(key) < 4:
            continue
        for i, h in enumerate(normed):
            if key in h and not any(x in h for x in exclude):
                return i
    return None


_TIME_FORMATS = (
    "%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S", "%Y/%m/%d %H:%M:%S.%f", "%Y/%m/%d %H:%M:%S",
    "%d/%m/%Y %H:%M:%S.%f", "%d/%m/%Y %H:%M:%S", "%d-%m-%Y %H:%M:%S.%f", "%d-%m-%Y %H:%M:%S",
    "%m/%d/%Y %H:%M:%S.%f", "%m/%d/%Y %H:%M:%S", "%d.%m.%Y %H:%M:%S.%f", "%d.%m.%Y %H:%M:%S",
)


_TZ_SUFFIX = re.compile(r"\s*(?:UTC|GMT)?\s*([+-])(\d{1,2}):?(\d{2})$", re.I)


def parse_time_tz(raw: str, default_date: Optional[datetime.date] = None):
    """(naive datetime, UTC offset or None) from a CSV time cell. A cell that carries its own
    zone ("2026-05-25 15:54:16.2 UTC+05:30", "...+05:30", "...Z", "... UTC") gives that offset,
    so the time can be turned into UTC without the screen's UTC offset."""
    text = (raw or "").strip()
    if not text:
        return None, None
    tz = None
    m = _TZ_SUFFIX.search(text)
    if m and re.search(r"\d", text[:m.start()] or ""):
        sign = 1 if m.group(1) == "+" else -1
        tz = sign * datetime.timedelta(hours=int(m.group(2)), minutes=int(m.group(3)))
        text = text[:m.start()].strip()
    elif re.search(r"(Z|\s(UTC|GMT))$", text, flags=re.I):
        tz = datetime.timedelta(0)
    return parse_time(text, default_date), tz


def parse_time(raw: str, default_date: Optional[datetime.date] = None) -> Optional[datetime.datetime]:
    """A naive datetime from a CSV time cell, or None. Time-only cells take
    ``default_date``; numbers are unix seconds / milliseconds."""
    text = (raw or "").strip()
    if not text:
        return None
    m = _TZ_SUFFIX.search(text)
    if m and re.search(r"\d", text[:m.start()] or ""):
        text = text[:m.start()].strip()
    if re.fullmatch(r"\d{9,13}(\.\d+)?", text):
        value = float(text)
        if value > 1e11:
            value /= 1000.0
        return datetime.datetime(1970, 1, 1) + datetime.timedelta(seconds=value)
    cleaned = re.sub(r"(\d)T(\d)", r"\1 \2", text)  # ISO "T" only (never the T of "UTC")
    cleaned = re.sub(r"(\d)Z$", r"\1", cleaned).strip()
    cleaned = re.sub(r"\s*(UTC|GMT)$", "", cleaned, flags=re.I)
    cleaned = re.sub(r"([+-]\d{2}:?\d{2})$", "", cleaned).strip() if re.search(r"\d[+-]\d{2}:?\d{2}$", cleaned) else cleaned
    for fmt in _TIME_FORMATS:
        try:
            return datetime.datetime.strptime(cleaned, fmt)
        except ValueError:
            pass
    m = re.fullmatch(r"(\d{1,2}):(\d{2}):(\d{2}(?:\.\d+)?)", cleaned)
    if m and default_date:
        return datetime.datetime.combine(
            default_date, datetime.time(int(m.group(1)), int(m.group(2)))) + datetime.timedelta(seconds=float(m.group(3)))
    return None


def _utc_to_gps_seconds(utc: datetime.datetime) -> float:
    return (utc - GPS_EPOCH).total_seconds() + gps_minus_utc(utc)


def read_flow_csv(path: str) -> Dict:
    """Header names and rows (as lists) of an survey-point CSV, plus the column
    positions this module understands."""
    with open(path, "r", encoding="utf-8-sig", errors="replace", newline="") as handle:
        sample = handle.read(4096)
        handle.seek(0)
        try:
            dialect = csv.Sniffer().sniff(sample, delimiters=",;\t")
        except csv.Error:
            dialect = csv.excel
        rows = [r for r in csv.reader(handle, dialect) if any(c.strip() for c in r)]
    if len(rows) < 2:
        raise ValueError("The survey-point CSV has no points.")
    headers = rows[0]
    cols = {
        "name": _find(headers, _NAME_KEYS),
        "start": _find(headers, _START_KEYS, exclude=("elevation",)),
        "end": _find(headers, _END_KEYS, exclude=("elevation",)),
        "time": _find(headers, _TIME_KEYS, exclude=("zone", "offset")),
        "lat": _find(headers, _LAT_KEYS, exclude=("rms", "std", "accuracy")),
        "lon": _find(headers, _LON_KEYS, exclude=("rms", "std", "accuracy")),
        "h": _find(headers, _HGT_KEYS, exclude=("rms", "std", "accuracy", "antenna", "pole")),
        "elev": _find(headers, _ELEV_KEYS, exclude=("rms", "std", "accuracy", "antenna", "pole")),
        "east": _find(headers, _EAST_KEYS, exclude=("rms", "std", "accuracy")),
        "north": _find(headers, _NORTH_KEYS, exclude=("rms", "std", "accuracy")),
        "ant": _find(headers, _ANT_KEYS),
    }
    if cols["start"] is None and cols["time"] is None:
        raise ValueError(
            "No timestamp column found in the CSV (expected 'Averaging start' / 'Averaging end' or a 'Time' column). "
            "Columns: %s" % ", ".join(h.strip() for h in headers))
    if cols["start"] is not None and cols["end"] is None and cols["time"] is None:
        cols["time"] = cols["start"]
    return {"headers": headers, "rows": rows[1:], "cols": cols, "dialect": dialect}


def _read_pos(path: str) -> List[Dict]:
    rows: List[Dict] = []
    with open(path, "r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            if line.startswith("%") or not line.strip():
                continue
            p = line.split()
            if len(p) < 10:
                continue
            try:
                rows.append({"t": int(p[0]) * 604800.0 + float(p[1]), "lat": float(p[2]), "lon": float(p[3]),
                             "h": float(p[4]), "q": int(p[5]), "ns": int(p[6])})
            except ValueError:
                continue
    rows.sort(key=lambda r: r["t"])
    return rows


def _to_float(cell: str) -> Optional[float]:
    try:
        return float((cell or "").strip().replace(",", ".")) if (cell or "").strip() else None
    except ValueError:
        return None


def _local_xy(lat: float, lon: float, ref_lat: float, ref_lon: float) -> Tuple[float, float]:
    return (math.radians(lon - ref_lon) * 6378137.0 * math.cos(math.radians(ref_lat)),
            math.radians(lat - ref_lat) * 6378137.0)


def _average(epochs: List[Dict]) -> Dict:
    """Mean position of the epochs with a 3-sigma clean-up of stray ones."""
    pts = list(epochs)
    for _ in range(2):
        if len(pts) < 4:
            break
        lat0 = sum(p["lat"] for p in pts) / len(pts)
        lon0 = sum(p["lon"] for p in pts) / len(pts)
        h0 = sum(p["h"] for p in pts) / len(pts)
        dist = [math.hypot(*_local_xy(p["lat"], p["lon"], lat0, lon0)) for p in pts]
        sig = math.sqrt(sum(d * d for d in dist) / len(dist))
        keep = [p for p, d in zip(pts, dist) if d <= max(3.0 * sig, 0.02) and abs(p["h"] - h0) <= max(3.0 * 2 * sig, 0.04)]
        if len(keep) == len(pts) or len(keep) < 3:
            break
        pts = keep
    n = len(pts)
    lat = sum(p["lat"] for p in pts) / n
    lon = sum(p["lon"] for p in pts) / n
    h = sum(p["h"] for p in pts) / n
    xy = [_local_xy(p["lat"], p["lon"], lat, lon) for p in pts]
    sh = math.sqrt(sum(x * x + y * y for x, y in xy) / n) if n > 1 else 0.0
    sv = math.sqrt(sum((p["h"] - h) ** 2 for p in pts) / n) if n > 1 else 0.0
    return {"lat": lat, "lon": lon, "h": h, "n": n, "sigma_h": sh, "sigma_v": sv}


def _utm_projector(lat: float, lon: float, east: float, north: float):
    """pyproj transformer WGS84 -> the UTM zone the file's own coordinates are
    in, or None when pyproj is missing or the coordinates are not UTM."""
    try:
        from pyproj import Transformer
    except Exception:
        return None
    zone = int((lon + 180.0) // 6) + 1
    epsg = (32600 if lat >= 0 else 32700) + zone
    try:
        tr = Transformer.from_crs(4326, epsg, always_xy=True)
        e, n = tr.transform(lon, lat)
    except Exception:
        return None
    return tr if math.hypot(e - east, n - north) < 1.0 else None


def run_stop_and_go(
    rover_obs: str,
    base_obs: str,
    flow_csv: str,
    output_dir: Optional[str] = None,
    output_name: Optional[str] = None,
    base_lat: Optional[float] = None,
    base_lon: Optional[float] = None,
    base_alt: Optional[float] = None,
    base_antenna_height: Optional[float] = None,
    rover_antenna_height: Optional[float] = None,
    rover_nav: Optional[str] = None,
    base_nav: Optional[str] = None,
    settings: Optional[Dict] = None,
    single_time_window_s: float = 5.0,
    utc_offset_hours: float = 0.0,
) -> Dict:
    """Corrected the field app points.

    ``base_lat/lon/alt`` is the base mark (ellipsoidal) and ``base_antenna_height``
    lifts it to the antenna; blank = the base file's header position. The rover
    antenna height comes from the CSV's antenna-height column, else
    ``rover_antenna_height`` (default 0): the corrected point is the ground
    point under the pole. A point with one time only is averaged over
    ``single_time_window_s`` seconds around it.
    """
    flow_csv = os.path.abspath(flow_csv or "")
    if not os.path.isfile(flow_csv):
        raise FileNotFoundError(f"survey-point CSV not found: {flow_csv}")
    flow = read_flow_csv(flow_csv)
    cols, headers = flow["cols"], flow["headers"]

    stem = (output_name or "").strip() or os.path.splitext(os.path.basename(flow_csv))[0]
    stem = "".join("_" if ch in '<>:"/\\|?*' else ch for ch in stem).strip(" .") or "points"
    output_dir = os.path.abspath(output_dir) if output_dir else os.path.dirname(flow_csv)
    os.makedirs(output_dir, exist_ok=True)

    # 1. PPK on base + rover (written as a plain lat/lon/height, GPS week/seconds file).
    ppk_settings = dict(settings or {})
    ppk_settings.update({"solution_format": "llh", "time_format": "gpst_tow", "use_base_observations": True})
    ppk_settings.setdefault("filter_type", "combined")
    ppk_settings.setdefault("elevation_mask", 15)
    ppk_settings.setdefault("navsys", "GREC")
    ppk_settings.setdefault("ar_mode", "fix-and-hold")
    ppk_settings.setdefault("glonass_ar", "fix-and-hold")
    ppk_settings.setdefault("bds_ar", "on")
    for key in ("time_start", "time_end", "interval"):  # the points are matched by time; never trim the trajectory
        ppk_settings[key] = None
    ppk = run_drone_ppk(
        rover_obs, base_obs, output_dir=os.path.join(output_dir, "stopgo_ppk"), output_name=stem + "_ppk",
        base_lat=base_lat, base_lon=base_lon,
        base_alt=(float(base_alt) + float(base_antenna_height or 0.0)) if base_alt is not None else None,
        rover_nav=rover_nav, base_nav=base_nav, settings=ppk_settings)
    pos_path = ppk["pos_file"]
    epochs = _read_pos(pos_path)
    if not epochs:
        raise RuntimeError("PPK produced no epochs; nothing to match the points to.")
    first_utc = GPS_EPOCH + datetime.timedelta(seconds=epochs[0]["t"])
    default_date = first_utc.date()
    t_min, t_max = epochs[0]["t"], epochs[-1]["t"]
    times = [e["t"] for e in epochs]

    import bisect

    def window(t0: float, t1: float) -> List[Dict]:
        return epochs[bisect.bisect_left(times, t0):bisect.bisect_right(times, t1)]

    # 2-3. match + average.
    results: List[Dict] = []
    warnings: List[str] = []
    offset = datetime.timedelta(hours=float(utc_offset_hours or 0.0))
    for index, row in enumerate(flow["rows"]):
        row = row + [""] * (len(headers) - len(row))
        name = row[cols["name"]].strip() if cols["name"] is not None else str(index + 1)
        def utc_of(col: Optional[int]) -> Optional[datetime.datetime]:
            # A zone written in the cell wins over the screen's UTC offset.
            if col is None:
                return None
            when, tz = parse_time_tz(row[col], default_date)
            if when is None:
                return None
            return when - (tz if tz is not None else offset)

        start, end, single = utc_of(cols["start"]), utc_of(cols["end"]), utc_of(cols["time"])
        if start is None and end is None and single is None:
            results.append({"name": name, "status": "NO TIME", "samples": 0})
            continue
        if start is not None and end is not None:
            t0, t1 = _utc_to_gps_seconds(start), _utc_to_gps_seconds(end)
        else:
            centre = _utc_to_gps_seconds(single or start or end)
            t0, t1 = centre - single_time_window_s / 2.0, centre + single_time_window_s / 2.0
        if t1 < t0:
            t0, t1 = t1, t0
        epoch_set = window(t0, t1)
        fixed = [e for e in epoch_set if e["q"] == 1]
        used = fixed or [e for e in epoch_set if e["q"] == 2]
        if not used:
            reason = "outside the PPK trajectory" if (t1 < t_min or t0 > t_max) else "no solution epochs in the window"
            results.append({"name": name, "status": "NO DATA", "samples": 0, "reason": reason})
            continue
        avg = _average(used)
        ant = _to_float(row[cols["ant"]]) if cols["ant"] is not None else None
        if ant is None:
            ant = float(rover_antenna_height or 0.0)
        results.append({
            "name": name, "status": "FIX" if fixed else "FLOAT", "samples": avg["n"], "window_epochs": len(epoch_set),
            "fix_percent": round(100.0 * len(fixed) / len(epoch_set), 1) if epoch_set else 0.0,
            "lat": avg["lat"], "lon": avg["lon"], "h_antenna": avg["h"], "h": avg["h"] - ant, "antenna": ant,
            "sigma_h": round(avg["sigma_h"], 4), "sigma_v": round(avg["sigma_v"], 4),
            "row": index,
        })

    # 4. corrected CSV: the original columns, coordinates replaced where the PPK point exists.
    out_headers = list(headers) + ["PPK status", "PPK samples", "PPK fix %", "PPK sigma H (m)", "PPK sigma V (m)"]
    projector = None
    for res in results:
        if res.get("lat") is None:
            continue
        r = flow["rows"][res["row"]]
        r = r + [""] * (len(headers) - len(r))
        if cols["east"] is not None and cols["north"] is not None and cols["lat"] is not None and cols["lon"] is not None:
            lat0, lon0 = _to_float(r[cols["lat"]]), _to_float(r[cols["lon"]])
            e0, n0 = _to_float(r[cols["east"]]), _to_float(r[cols["north"]])
            if None not in (lat0, lon0, e0, n0):
                projector = _utm_projector(lat0, lon0, e0, n0)
                break
    skipped_grid = cols["east"] is not None and cols["north"] is not None and projector is None
    if skipped_grid:
        warnings.append("Easting/Northing were left as in the Flow file (the file's projection is not UTM, or pyproj is "
                        "not installed). Latitude/Longitude are corrected.")

    by_row = {res["row"]: res for res in results if res.get("lat") is not None}
    out_rows: List[List[str]] = []
    for index, row in enumerate(flow["rows"]):
        row = list(row) + [""] * (len(headers) - len(row))
        res = by_row.get(index)
        status_cells = ["", "", "", "", ""]
        if res:
            old_h = _to_float(row[cols["h"]]) if cols["h"] is not None else None
            if cols["lat"] is not None:
                row[cols["lat"]] = "%.9f" % res["lat"]
            if cols["lon"] is not None:
                row[cols["lon"]] = "%.9f" % res["lon"]
            if cols["h"] is not None:
                row[cols["h"]] = "%.4f" % res["h"]
            if cols["elev"] is not None and old_h is not None:
                old_elev = _to_float(row[cols["elev"]])
                if old_elev is not None:
                    row[cols["elev"]] = "%.4f" % (old_elev + (res["h"] - old_h))
            if projector is not None:
                e, n = projector.transform(res["lon"], res["lat"])
                row[cols["east"]], row[cols["north"]] = "%.4f" % e, "%.4f" % n
            status_cells = [res["status"], str(res["samples"]), "%.1f" % res["fix_percent"],
                            "%.4f" % res["sigma_h"], "%.4f" % res["sigma_v"]]
        else:
            res = results[index] if index < len(results) else {}
            status_cells[0] = res.get("status", "")
        out_rows.append(row + status_cells)

    corrected = os.path.join(output_dir, stem + "_corrected.csv")
    with open(corrected, "w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(out_headers)
        writer.writerows(out_rows)

    ok = [r for r in results if r.get("status") == "FIX"]
    float_pts = [r for r in results if r.get("status") == "FLOAT"]
    missing = [r for r in results if r.get("status") in ("NO DATA", "NO TIME")]
    if float_pts:
        warnings.append("%d point(s) have no fixed epochs in their averaging window (float solution used): %s" % (
            len(float_pts), ", ".join(r["name"] for r in float_pts[:12])))
    if missing:
        warnings.append("%d point(s) could not be matched (%s): %s" % (
            len(missing), "; ".join(sorted({r.get('reason', r['status']) for r in missing})),
            ", ".join(r["name"] for r in missing[:12])))
    moving = [r for r in ok + float_pts if r.get("sigma_h", 0.0) > MOVING_SIGMA_H_M]
    if moving:
        warnings.append("%d point(s) have a scatter above %.0f cm in their averaging window (the pole moved or the fix "
                        "was unstable): %s" % (len(moving), MOVING_SIGMA_H_M * 100.0, ", ".join(r["name"] for r in moving[:12])))
    warnings += [w for w in (ppk.get("ppk_warnings") or []) if w not in warnings]

    return {
        "ok": True,
        "corrected_csv": corrected,
        "pos_file": pos_path,
        "output_dir": output_dir,
        "points": [{k: v for k, v in r.items() if k != "row"} for r in results],
        "point_count": len(results), "fixed_count": len(ok), "float_count": len(float_pts), "unmatched_count": len(missing),
        "ppk_fix_percent": ppk.get("fix_percent"),
        "columns": {k: (headers[v].strip() if v is not None else None) for k, v in cols.items()},
        "warnings": warnings,
    }
