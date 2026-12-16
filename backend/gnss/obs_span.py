# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""First and last observation time of a GNSS log, in GPST.

Kinematic Settings shows these as "Logs duration" (standard GNSS software fills the same
fields from the rover file). Works for every kind of rover input the app takes:

    RINEX observation 2.x / 3.x / 4.x  (.obs .YYo .rnx, any name; .gz too)
    Hatanaka-compressed RINEX (.crx / .YYd)  -- header times only
    u-blox UBX raw log (RXM-RAWX, else NAV-TIMEGPS / NAV-PVT)
    RTKLIB / GNSS solution files (.pos, .LLH)  -- first / last solution

Only the start and the end of the file are read, so a 300 MB log answers in
milliseconds (a .gz is streamed once).
"""

from __future__ import annotations

import gzip
import io
import os
import re
import struct
from datetime import datetime, timedelta
from typing import Dict, Iterable, List, Optional, Tuple

GPS_EPOCH = datetime(1980, 1, 6)
_HEAD_BYTES = 4 * 1024 * 1024
_TAIL_BYTES = 2 * 1024 * 1024


class ObsSpanError(ValueError):
    pass


def _leap(when: datetime) -> int:
    try:
        from geotag.time_systems import gps_minus_utc_seconds
        return int(gps_minus_utc_seconds(when))
    except Exception:  # pragma: no cover
        return 18


def _to_gpst(t: datetime, system: str) -> datetime:
    """Convert a time in `system` to GPST."""
    system = (system or "GPS").upper()
    if system in ("GPS", "GPST", "GAL", "GST", "QZS", "IRN", ""):
        return t
    if system == "BDT":
        return t + timedelta(seconds=14)
    if system in ("UTC",):
        return t + timedelta(seconds=_leap(t))
    if system == "GLO":  # GLONASS time = UTC(SU) + 3 h
        utc = t - timedelta(hours=3)
        return utc + timedelta(seconds=_leap(utc))
    if system == "JST":
        utc = t - timedelta(hours=9)
        return utc + timedelta(seconds=_leap(utc))
    return t


# ------------------------------------------------------------------ helpers
def _read_head(path: str, n: int = _HEAD_BYTES) -> bytes:
    with open(path, "rb") as handle:
        return handle.read(n)


def _read_tail(path: str, n: int = _TAIL_BYTES) -> bytes:
    size = os.path.getsize(path)
    with open(path, "rb") as handle:
        handle.seek(max(0, size - n))
        return handle.read()


def _is_gzip(path: str) -> bool:
    with open(path, "rb") as handle:
        return handle.read(2) == b"\x1f\x8b"


def _text_lines(blob: bytes) -> List[str]:
    return blob.decode("latin-1", errors="ignore").splitlines()


# ------------------------------------------------------------------ RINEX
def _rinex_header(lines: Iterable[str]) -> Tuple[Dict, int]:
    info: Dict = {"version": None, "type": "", "first": None, "last": None, "system": "GPS",
                  "hatanaka": False}
    count = 0
    for line in lines:
        count += 1
        label = line[60:].strip().upper()
        if "CRINEX VERS" in label:
            info["hatanaka"] = True
        elif label.startswith("RINEX VERSION / TYPE"):
            try:
                info["version"] = float(line[:9])
            except ValueError:
                info["version"] = None
            info["type"] = line[20:21].upper()
        elif label.startswith("TIME OF FIRST OBS") or label.startswith("TIME OF LAST OBS"):
            parts = line[:43].split()
            try:
                y, mo, d, hh, mm = (int(v) for v in parts[:5])
                ss = float(parts[5])
                t = datetime(y, mo, d, hh, mm) + timedelta(seconds=ss)
                sys_name = line[48:51].strip().upper() or info["system"]
                info["system"] = sys_name
                info["first" if "FIRST" in label else "last"] = t
            except (ValueError, IndexError):
                pass
        elif label.startswith("END OF HEADER"):
            return info, count
    return info, count


_EPOCH3 = re.compile(r"^>\s*(\d{4})\s+(\d{1,2})\s+(\d{1,2})\s+(\d{1,2})\s+(\d{1,2})\s+(\d+(?:\.\d*)?)\s+(\d)")
_EPOCH2 = re.compile(r"^ (\d{2}| \d) ( \d|\d{2}) ( \d|\d{2}) ( \d|\d{2}) ( \d|\d{2}) ([ \d]\d\.\d{7})  (\d)")


def _epoch(line: str, version: float) -> Optional[datetime]:
    """Time of a RINEX observation epoch line (flags 0/1 only: real epochs,
    not event or header-change records)."""
    if version and version >= 3:
        m = _EPOCH3.match(line)
        if not m:
            return None
        y, mo, d, hh, mm = (int(v) for v in m.groups()[:5])
        ss, flag = float(m.group(6)), int(m.group(7))
    else:
        m = _EPOCH2.match(line)
        if not m:
            return None
        yy, mo, d, hh, mm = (int(v) for v in m.groups()[:5])
        ss, flag = float(m.group(6)), int(m.group(7))
        y = yy + (1900 if yy >= 80 else 2000)
    if flag > 1:
        return None
    try:
        return datetime(y, mo, d, hh, mm) + timedelta(seconds=ss)
    except ValueError:
        return None


def _rinex_span(path: str) -> Dict:
    gz = _is_gzip(path)
    if gz:
        with gzip.open(path, "rb") as handle:
            head = handle.read(_HEAD_BYTES)
    else:
        head = _read_head(path)
    lines = _text_lines(head)
    info, header_lines = _rinex_header(lines)
    if info["type"] and info["type"] != "O":
        raise ObsSpanError("%s is a RINEX %s file, not an observation file." % (
            os.path.basename(path), {"N": "navigation", "G": "GLONASS navigation", "M": "meteo"}.get(info["type"], info["type"])))
    version = info["version"] or 3.0
    first = last = None
    source = "epochs"
    if not info["hatanaka"]:
        for line in lines[header_lines:]:
            first = _epoch(line, version)
            if first:
                break
        if gz:
            # stream the whole file once, keeping the last epoch line seen
            with gzip.open(path, "rb") as handle:
                wrapper = io.TextIOWrapper(handle, encoding="latin-1", errors="ignore")
                for line in wrapper:
                    if (line.startswith(">") if version >= 3 else line.startswith(" ")):
                        t = _epoch(line, version)
                        if t:
                            last = t
        else:
            tail = _text_lines(_read_tail(path))
            for line in reversed(tail):
                t = _epoch(line, version)
                if t:
                    last = t
                    break
    if first is None:
        first, source = info["first"], "header"
    if last is None:
        last = info["last"]
        source = "header" if last else source
    if first is None:
        raise ObsSpanError("No observation epochs found in %s." % os.path.basename(path))
    system = info["system"]
    return {
        "format": "RINEX %s observation%s" % (("%g" % info["version"]) if info["version"] else "",
                                             " (Hatanaka)" if info["hatanaka"] else ""),
        "start": _to_gpst(first, system),
        "end": _to_gpst(last, system) if last else None,
        "source": source,
        "file_time_system": system,
    }


# ------------------------------------------------------------------ UBX
def _ubx_messages(blob: bytes):
    """(class, id, payload) of every checksum-valid UBX frame in blob."""
    i, n = 0, len(blob)
    while True:
        i = blob.find(b"\xb5\x62", i)
        if i < 0 or i + 8 > n:
            return
        cls, mid = blob[i + 2], blob[i + 3]
        length = blob[i + 4] | (blob[i + 5] << 8)
        end = i + 6 + length
        if end + 2 > n:
            return
        ck_a = ck_b = 0
        for b in blob[i + 2:end]:
            ck_a = (ck_a + b) & 0xFF
            ck_b = (ck_b + ck_a) & 0xFF
        if ck_a == blob[end] and ck_b == blob[end + 1]:
            yield cls, mid, blob[i + 6:end]
            i = end + 2
        else:
            i += 2


def _ubx_time(cls: int, mid: int, p: bytes) -> Optional[Tuple[datetime, str]]:
    try:
        if cls == 0x02 and mid == 0x15 and len(p) >= 16:  # RXM-RAWX
            tow, week = struct.unpack_from("<dH", p, 0)
            if week > 0:
                return GPS_EPOCH + timedelta(weeks=week, seconds=tow), "RXM-RAWX"
        if cls == 0x01 and mid == 0x20 and len(p) >= 16:  # NAV-TIMEGPS
            itow, ftow, week = struct.unpack_from("<Iih", p, 0)
            valid = p[11]
            if week > 0 and valid & 0x03 == 0x03:
                return GPS_EPOCH + timedelta(weeks=week, milliseconds=itow, microseconds=ftow / 1000.0), "NAV-TIMEGPS"
        if cls == 0x01 and mid == 0x07 and len(p) >= 92:  # NAV-PVT (UTC)
            year, month, day, hour, minute, sec, valid = struct.unpack_from("<HBBBBBB", p, 4)
            nano = struct.unpack_from("<i", p, 16)[0]
            if valid & 0x03 == 0x03 and year >= 1980:
                utc = datetime(year, month, day, hour, minute, sec) + timedelta(microseconds=nano / 1000.0)
                return utc + timedelta(seconds=_leap(utc)), "NAV-PVT"
    except (struct.error, ValueError, OverflowError):
        return None
    return None


def _ubx_first_last(blob: bytes, last: bool) -> Optional[Tuple[datetime, str]]:
    best: Dict[str, Tuple[datetime, str]] = {}
    for cls, mid, payload in _ubx_messages(blob):
        hit = _ubx_time(cls, mid, payload)
        if not hit:
            continue
        kind = hit[1]
        if not last and kind not in best:
            best[kind] = hit
            if kind == "RXM-RAWX":
                break
        elif last:
            best[kind] = hit
    for kind in ("RXM-RAWX", "NAV-TIMEGPS", "NAV-PVT"):
        if kind in best:
            return best[kind]
    return None


def _ubx_span(path: str) -> Dict:
    size = os.path.getsize(path)
    first = _ubx_first_last(_read_head(path), last=False)
    last = None
    n = _TAIL_BYTES
    while last is None and n <= max(_TAIL_BYTES, size) * 2:
        last = _ubx_first_last(_read_tail(path, n), last=True)
        if n >= size:
            break
        n *= 4
    if not first:
        raise ObsSpanError("No timed UBX messages (RXM-RAWX / NAV-TIMEGPS / NAV-PVT) in %s." % os.path.basename(path))
    return {
        "format": "u-blox UBX (%s)" % first[1],
        "start": first[0],
        "end": last[0] if last else None,
        "source": "epochs",
        "file_time_system": "GPST" if first[1] != "NAV-PVT" else "UTC",
    }


# ------------------------------------------------------------------ solutions
_SOL_HMS = re.compile(r"^(\d{4})[/-](\d{1,2})[/-](\d{1,2})\s+(\d{1,2}):(\d{2}):(\d{2}(?:\.\d+)?)\s")
_SOL_TOW = re.compile(r"^(\d{4})\s+(\d+(?:\.\d+)?)\s+[-+\d.]")


def _solution_time(line: str) -> Optional[datetime]:
    m = _SOL_HMS.match(line)
    if m:
        y, mo, d, hh, mm = (int(v) for v in m.groups()[:5])
        return datetime(y, mo, d, hh, mm) + timedelta(seconds=float(m.group(6)))
    m = _SOL_TOW.match(line)
    if m:
        week, tow = int(m.group(1)), float(m.group(2))
        if 500 < week < 5000:
            return GPS_EPOCH + timedelta(weeks=week, seconds=tow)
    return None


def _solution_span(path: str) -> Dict:
    head = _text_lines(_read_head(path, 256 * 1024))
    system = "GPST"
    first = None
    for line in head:
        if line.startswith("%"):
            low = line.lower()
            if "latitude" in low or "x-ecef" in low or "e-baseline" in low:
                tok = line.lstrip("%").split()
                if tok and tok[0].upper() in ("GPST", "UTC", "JST"):
                    system = tok[0].upper()
            continue
        first = _solution_time(line.strip())
        if first:
            break
    last = None
    for line in reversed(_text_lines(_read_tail(path, 256 * 1024))):
        if line.startswith("%"):
            continue
        last = _solution_time(line.strip())
        if last:
            break
    if not first:
        raise ObsSpanError("No solution epochs found in %s." % os.path.basename(path))
    return {
        "format": "RTKLIB / GNSS solution",
        "start": _to_gpst(first, system),
        "end": _to_gpst(last, system) if last else None,
        "source": "epochs",
        "file_time_system": system,
    }


# ------------------------------------------------------------------ public
def _sniff(path: str) -> str:
    head = _read_head(path, 4096)
    if head[:2] == b"\x1f\x8b":
        return "rinex"  # gzip: RINEX logs are the only gzipped input taken
    if b"\xb5\x62" in head[:2048] and head.count(b"\xb5\x62") >= 2:
        return "ubx"
    text = head.decode("latin-1", errors="ignore")
    first = text.splitlines()[0] if text else ""
    if "RINEX VERSION" in first.upper() or "CRINEX VERS" in first.upper():
        return "rinex"
    if text.lstrip().startswith("%") or _solution_time(first.strip() + " "):
        return "solution"
    ext = os.path.splitext(path)[1].lower()
    if ext in (".ubx",):
        return "ubx"
    if ext in (".pos", ".llh"):
        return "solution"
    if re.match(r"^\.(\d{2}[od]|obs|rnx|crx)$", ext):
        return "rinex"
    return "unknown"


def _fmt(t: Optional[datetime], round_up: bool = False) -> Dict:
    """Exact text, plus whole-second date/time for the From / To fields: the
    start rounded down and the end rounded up, so the window never cuts off
    the first or last epoch."""
    if t is None:
        return {"text": None, "date": None, "time": None}
    ms = int(round(t.microsecond / 1000.0))
    t = t.replace(microsecond=0) + timedelta(milliseconds=ms)
    text = t.strftime("%Y/%m/%d %H:%M:%S") + (".%03d" % (t.microsecond // 1000) if t.microsecond else "")
    whole = t.replace(microsecond=0)
    if round_up and t.microsecond:
        whole += timedelta(seconds=1)
    return {"text": text, "date": whole.strftime("%Y-%m-%d"), "time": whole.strftime("%H:%M:%S")}


def observation_span(path: str) -> Dict:
    """{start, end} in GPST of one GNSS log."""
    path = os.path.abspath(path)
    if not os.path.isfile(path):
        raise ObsSpanError("File not found: %s" % path)
    kind = _sniff(path)
    if kind == "ubx":
        span = _ubx_span(path)
    elif kind == "rinex":
        span = _rinex_span(path)
    elif kind == "solution":
        span = _solution_span(path)
    else:
        raise ObsSpanError("Unsupported log format: %s (RINEX observation, UBX, .pos or .LLH expected)."
                           % os.path.basename(path))
    span["path"] = path
    return span


def observation_spans(paths: List[str]) -> Dict:
    """Earliest start and latest end over several logs (all GPST)."""
    files: List[Dict] = []
    errors: List[Dict] = []
    for p in paths:
        if not p:
            continue
        try:
            files.append(observation_span(p))
        except Exception as exc:  # report per file, keep the others
            errors.append({"path": p, "error": str(exc)})
    starts = [f["start"] for f in files if f.get("start")]
    ends = [f["end"] for f in files if f.get("end")]
    start = min(starts) if starts else None
    end = max(ends) if ends else None
    return {
        "ok": bool(start),
        "time_system": "GPST",
        "start": _fmt(start),
        "end": _fmt(end, round_up=True),
        "duration_sec": round((end - start).total_seconds(), 1) if start and end else None,
        "files": [
            {"path": f["path"], "format": f["format"], "source": f["source"],
             "file_time_system": f["file_time_system"],
             "start": _fmt(f["start"])["text"], "end": _fmt(f.get("end"))["text"]}
            for f in files
        ],
        "errors": errors,
    }
