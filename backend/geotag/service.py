# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Geotag service — Euclid-style clicks.csv + UBX → EXIF GPS / geo.txt.

Domain home: backend/geotag/. Work-named modules (ubx_parser, clicks, apply_exif,
preview) re-export sections of this service for discoverability.
"""

from __future__ import annotations

import csv
import math
import os
import re
import concurrent.futures
import threading
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from typing import Dict, List, Optional, Sequence, Tuple

try:
    from . import time_systems as _ts
except ImportError:  # loaded as a top-level module
    import time_systems as _ts  # type: ignore

IMAGE_EXTS = {".jpg", ".jpeg", ".tif", ".tiff", ".png"}


@dataclass
class ImageInfo:
    path: str
    name: str
    has_gps: bool
    datetime_utc: Optional[datetime]
    lat: Optional[float] = None
    lon: Optional[float] = None
    alt: Optional[float] = None
    error: Optional[str] = None
    file_size: Optional[int] = None
    width: Optional[int] = None
    height: Optional[int] = None
    make: Optional[str] = None
    camera: Optional[str] = None
    focal_length: Optional[float] = None
    sharpness_score: Optional[float] = None
    sharpness_status: Optional[str] = None


@dataclass
class ClickEvent:
    index: int
    image_number: Optional[int]
    time_utc: datetime
    gps_time_raw: str
    # Euclid BFLog attitude (degrees after normalize)
    yaw: Optional[float] = None  # Psi
    pitch: Optional[float] = None  # The
    roll: Optional[float] = None  # Phi


@dataclass
class TrackPoint:
    time_utc: datetime
    lat: float
    lon: float
    alt: float


@dataclass
class MatchResult:
    path: str
    name: str
    click_index: int
    click_time: str
    image_time: str
    delta_sec: float
    lat: float
    lon: float
    alt: float
    yaw: Optional[float] = None
    pitch: Optional[float] = None
    roll: Optional[float] = None
    # camera_event | trajectory_at_click_time | trajectory
    position_source: str = "trajectory"


def _normalize_attitude_deg(raw: Optional[float]) -> Optional[float]:
    """Euclid BFLog often stores Psi/The/Phi in 0.1° units (e.g. 2332 → 233.2°)."""
    if raw is None:
        return None
    v = float(raw)
    if abs(v) > 360:
        return v / 10.0
    return v


def list_image_paths(folder_or_files: Sequence[str]) -> List[str]:
    """Expand a folder path and/or explicit file paths into image file paths."""
    out: List[str] = []
    seen = set()
    for item in folder_or_files:
        if not item:
            continue
        p = os.path.abspath(item)
        if os.path.isdir(p):
            for name in sorted(os.listdir(p)):
                fp = os.path.join(p, name)
                if os.path.isfile(fp) and os.path.splitext(name)[1].lower() in IMAGE_EXTS:
                    if fp not in seen:
                        seen.add(fp)
                        out.append(fp)
        elif os.path.isfile(p) and os.path.splitext(p)[1].lower() in IMAGE_EXTS:
            if p not in seen:
                seen.add(p)
                out.append(p)
    return out


def find_sidecar_files(images_dir: str) -> Dict[str, Optional[str]]:
    """Auto-detect .ubx, .clicks.csv, and .pos next to images, parent, or sibling gps/."""
    dirs = []
    if images_dir and os.path.isdir(images_dir):
        dirs.append(images_dir)
        parent = os.path.dirname(images_dir)
        if parent and parent not in dirs:
            dirs.append(parent)
            for name in ("gps", "GPS"):
                cand = os.path.join(parent, name)
                if os.path.isdir(cand) and cand not in dirs:
                    dirs.append(cand)

    ubx = clicks = pos = None
    for d in dirs:
        try:
            names = os.listdir(d)
        except OSError:
            continue
        for name in names:
            low = name.lower()
            fp = os.path.join(d, name)
            if not os.path.isfile(fp):
                continue
            if ubx is None and low.endswith(".ubx"):
                ubx = fp
            if clicks is None and (low.endswith(".clicks.csv") or "clicks.csv" in low):
                clicks = fp
            if clicks is None and low.endswith(".csv") and "click" in low:
                clicks = fp
            if pos is None and low.endswith("_events.pos"):
                pos = fp
        if pos is None:
            for name in names:
                low = name.lower()
                fp = os.path.join(d, name)
                if os.path.isfile(fp) and low.endswith(".pos"):
                    pos = fp
                    break
    return {"ubx": ubx, "clicks_csv": clicks, "pos": pos}



def _dms_to_deg(dms, ref) -> Optional[float]:
    try:
        d = dms[0][0] / dms[0][1]
        m = dms[1][0] / dms[1][1]
        s = dms[2][0] / dms[2][1]
        val = d + m / 60.0 + s / 3600.0
        if ref in (b"S", b"W", "S", "W"):
            val = -val
        return val
    except Exception:
        return None


def _parse_exif_datetime(raw) -> Optional[datetime]:
    if raw is None:
        return None
    if isinstance(raw, bytes):
        raw = raw.decode("utf-8", errors="ignore")
    text = str(raw).strip().split("\x00")[0].strip()
    for fmt in ("%Y:%m:%d %H:%M:%S", "%Y-%m-%d %H:%M:%S", "%Y:%m:%d %H:%M:%S.%f"):
        try:
            # Camera clocks are usually local; treat as naive → assume UTC-equivalent for matching
            return datetime.strptime(text[:26], fmt.replace(".%f", "") if len(text) <= 19 else fmt)
        except ValueError:
            continue
    try:
        return datetime.strptime(text[:19], "%Y:%m:%d %H:%M:%S")
    except ValueError:
        return None


def _decode_exif_str(raw) -> Optional[str]:
    if raw is None:
        return None
    if isinstance(raw, bytes):
        raw = raw.decode("utf-8", errors="ignore")
    raw = str(raw).replace("\x00", "").strip()
    return raw or None


def _compute_sharpness(path: str) -> Tuple[Optional[float], Optional[str]]:
    """Laplacian-variance sharpness estimate. Returns (score, status) or (None, None)
    when the image can't be decoded for analysis (missing optional deps, unsupported
    format, corrupt file, etc.) — callers must tolerate that instead of failing the scan.
    """
    try:
        import cv2
    except ImportError:
        return None, None

    try:
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return None, None
        # CV_32F, not CV_64F: the variance comes out identical to the digit
        # the thresholds below use, while the Laplacian of a 24 MP photo takes
        # 96 MB instead of 192 MB and about a third less time. The decode stays
        # full resolution, so scores (and the thresholds) are unchanged.
        score = float(cv2.Laplacian(gray, cv2.CV_32F).var())
    except Exception:  # noqa: BLE001
        return None, None

    if score < 60:
        status = "VERY_BLURRY"
    elif score < 150:
        status = "BLUR_SUSPECTED"
    else:
        status = "GOOD"
    return score, status


# Sharpness scores, remembered per photo. Scoring decodes the full photo, so
# opening the Images screen used to re-score every photo each time (the screen
# stayed empty until all were done). A score is reused only while the file's
# size and modification time are unchanged, and is kept on disk in the
# project's parallax3d_preview folder so it also survives an app restart.
_SHARPNESS_CACHE: Dict[str, Tuple[int, int, Optional[float], Optional[str]]] = {}
_SHARPNESS_LOCK = threading.Lock()
_SHARPNESS_CACHE_FILE = "sharpness_cache.json"


def _file_stamp(path: str) -> Optional[Tuple[int, int]]:
    try:
        st = os.stat(path)
    except OSError:
        return None
    return int(st.st_size), int(st.st_mtime_ns)


def _sharpness_cache_file(folder: str) -> Optional[str]:
    from opendm import layout_paths as _lp
    preview = _lp.find(os.path.dirname(os.path.abspath(folder)), "parallax3d_preview")
    return os.path.join(preview, _SHARPNESS_CACHE_FILE) if os.path.isdir(preview) else None


def _load_sharpness_cache(folders: Sequence[str]) -> None:
    import json

    for folder in folders:
        cache_file = _sharpness_cache_file(folder)
        if not cache_file or not os.path.isfile(cache_file):
            continue
        try:
            with open(cache_file, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except (OSError, ValueError):
            continue
        entries = data.get("images") if isinstance(data, dict) else None
        if not isinstance(entries, dict):
            continue
        with _SHARPNESS_LOCK:
            for name, entry in entries.items():
                try:
                    size, mtime, score, status = entry
                except (TypeError, ValueError):
                    continue
                key = os.path.normcase(os.path.abspath(os.path.join(folder, name)))
                _SHARPNESS_CACHE.setdefault(key, (int(size), int(mtime), score, status))


def _save_sharpness_cache(paths: Sequence[str]) -> None:
    import json

    by_folder: Dict[str, Dict[str, list]] = {}
    with _SHARPNESS_LOCK:
        for path in paths:
            key = os.path.normcase(os.path.abspath(path))
            entry = _SHARPNESS_CACHE.get(key)
            if entry is None or entry[2] is None:
                continue
            folder = os.path.dirname(os.path.abspath(path))
            by_folder.setdefault(folder, {})[os.path.basename(path)] = list(entry)
    for folder, images in by_folder.items():
        cache_file = _sharpness_cache_file(folder)
        if not cache_file:
            continue
        try:
            existing: Dict[str, list] = {}
            if os.path.isfile(cache_file):
                with open(cache_file, "r", encoding="utf-8") as fh:
                    loaded = json.load(fh)
                if isinstance(loaded, dict) and isinstance(loaded.get("images"), dict):
                    existing = loaded["images"]
            existing.update(images)
            tmp = cache_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump({"version": 1, "images": existing}, fh)
            os.replace(tmp, cache_file)
        except (OSError, ValueError):
            pass  # the cache is only a speed-up


def _sharpness_cached(path: str) -> Tuple[Optional[float], Optional[str]]:
    stamp = _file_stamp(path)
    key = os.path.normcase(os.path.abspath(path))
    if stamp is not None:
        with _SHARPNESS_LOCK:
            entry = _SHARPNESS_CACHE.get(key)
        if entry is not None and (entry[0], entry[1]) == stamp and entry[2] is not None:
            return entry[2], entry[3]
    score, status = _compute_sharpness(path)
    if stamp is not None and score is not None:
        with _SHARPNESS_LOCK:
            _SHARPNESS_CACHE[key] = (stamp[0], stamp[1], score, status)
    return score, status


def scan_image(path: str, *, include_sharpness: bool = False) -> ImageInfo:
    name = os.path.basename(path)
    try:
        import piexif
    except ImportError as exc:
        return ImageInfo(path, name, False, None, error=f"piexif not installed: {exc}")

    try:
        exif_dict = piexif.load(path)
    except Exception as exc:  # noqa: BLE001
        return ImageInfo(path, name, False, None, error=str(exc))

    gps = exif_dict.get("GPS") or {}
    has_gps = False
    lat = lon = alt = None
    if gps:
        try:
            if piexif.GPSIFD.GPSLatitude in gps and piexif.GPSIFD.GPSLongitude in gps:
                lat = _dms_to_deg(
                    gps[piexif.GPSIFD.GPSLatitude],
                    gps.get(piexif.GPSIFD.GPSLatitudeRef, b"N"),
                )
                lon = _dms_to_deg(
                    gps[piexif.GPSIFD.GPSLongitude],
                    gps.get(piexif.GPSIFD.GPSLongitudeRef, b"E"),
                )
                has_gps = lat is not None and lon is not None
            if piexif.GPSIFD.GPSAltitude in gps:
                num, den = gps[piexif.GPSIFD.GPSAltitude]
                if den:
                    alt = float(num) / float(den)
                    if gps.get(piexif.GPSIFD.GPSAltitudeRef, 0) == 1:
                        alt = -alt
        except Exception:
            has_gps = False

    dt = None
    exif = exif_dict.get("Exif") or {}
    zeroth = exif_dict.get("0th") or {}
    for key in (
        piexif.ExifIFD.DateTimeOriginal,
        piexif.ExifIFD.DateTimeDigitized,
    ):
        if key in exif:
            dt = _parse_exif_datetime(exif[key])
            if dt:
                break
    if dt is None and piexif.ImageIFD.DateTime in zeroth:
        dt = _parse_exif_datetime(zeroth[piexif.ImageIFD.DateTime])

    file_size = None
    try:
        file_size = os.path.getsize(path)
    except OSError:
        pass

    width = height = None
    try:
        from PIL import Image
        with Image.open(path) as im:
            width, height = im.size
    except Exception:  # noqa: BLE001
        pass

    make = _decode_exif_str(zeroth.get(piexif.ImageIFD.Make))
    camera = _decode_exif_str(zeroth.get(piexif.ImageIFD.Model))

    focal_length = None
    if piexif.ExifIFD.FocalLength in exif:
        try:
            num, den = exif[piexif.ExifIFD.FocalLength]
            focal_length = float(num) / float(den) if den else None
        except Exception:  # noqa: BLE001
            focal_length = None

    sharpness_score = sharpness_status = None
    if include_sharpness:
        sharpness_score, sharpness_status = _sharpness_cached(path)

    return ImageInfo(
        path, name, has_gps, dt, lat, lon, alt,
        file_size=file_size,
        width=width,
        height=height,
        make=make,
        camera=camera,
        focal_length=focal_length,
        sharpness_score=sharpness_score,
        sharpness_status=sharpness_status,
    )


def _sharpness_workers(max_workers: int, sample_path: str) -> int:
    """How many photos the sharpness pass can hold at once.

    Reading EXIF costs nothing, but scoring sharpness decodes the whole photo
    and builds a float Laplacian of it -- for a 24 MP image about 120 MB per
    worker. Running one per core then asks for more memory than the machine
    has and the scan starts paging, which costs far more than the extra
    threads save. So the pool is sized to the free memory and the photo's own
    resolution, with no fixed numbers for either.
    """
    try:
        from PIL import Image

        with Image.open(sample_path) as probe:  # header only, not a decode
            pixels = probe.size[0] * probe.size[1]
    except Exception:  # noqa: BLE001
        return max_workers
    per_worker = pixels * 5  # grey copy + float Laplacian, with room to spare
    if per_worker <= 0:
        return max_workers
    try:
        import psutil

        free = int(psutil.virtual_memory().available)
    except Exception:  # noqa: BLE001
        return max_workers
    return max(2, min(max_workers, int(free * 0.5 // per_worker)))


_scan_progress: Dict[str, Dict] = {}
_scan_progress_lock = threading.Lock()


class ScanCancelled(Exception):
    pass


_scan_cancelled: set = set()


def cancel_scan(scan_id: str) -> None:
    with _scan_progress_lock:
        _scan_cancelled.add(scan_id)


def scan_progress(scan_id: str) -> Optional[Dict]:
    """Live counters of a running/finished scan_images call (None if unknown id)."""
    with _scan_progress_lock:
        info = _scan_progress.get(scan_id)
        return dict(info) if info else None


def progress_start(scan_id: Optional[str], total: int, phase: str) -> None:
    """Register/reset a progress entry (used by the photo import for its copy phase)."""
    if not scan_id:
        return
    import time as _time

    with _scan_progress_lock:
        _scan_progress[scan_id] = {
            "total": total, "done": 0, "with_gps": 0, "no_gps": 0, "unreadable": 0,
            "current": "", "finished": False, "started": _time.time(), "phase": phase,
        }


def progress_set_phase(scan_id: Optional[str], phase: str, total: Optional[int] = None) -> None:
    if not scan_id:
        return
    with _scan_progress_lock:
        st = _scan_progress.get(scan_id)
        if st:
            st["phase"] = phase
            if total is not None:
                st["total"] = total

def progress_advance(scan_id: Optional[str], name: str = "") -> None:
    if not scan_id:
        return
    with _scan_progress_lock:
        st = _scan_progress.get(scan_id)
        if st:
            st["done"] += 1
            if name:
                st["current"] = name


def progress_finish(scan_id: Optional[str]) -> None:
    if not scan_id:
        return
    with _scan_progress_lock:
        st = _scan_progress.get(scan_id)
        if st:
            st["finished"] = True


def _scan_tick(scan_id: Optional[str], info: ImageInfo) -> None:
    if not scan_id:
        return
    with _scan_progress_lock:
        st = _scan_progress.get(scan_id)
        if not st:
            return
        st["done"] += 1
        if info.error:
            st["unreadable"] += 1
        elif info.has_gps:
            st["with_gps"] += 1
        else:
            st["no_gps"] += 1
        st["current"] = info.name


def scan_images(paths: Sequence[str], *, include_sharpness: bool = False,
                scan_id: Optional[str] = None) -> List[ImageInfo]:
    """Scan every image's EXIF/GPS (and optionally its sharpness score).

    Each image is decoded/parsed independently, so for a real dataset of
    dozens-to-hundreds of images this is scanned concurrently across worker
    threads instead of one file at a time -- same exact per-image result
    (EXIF parsing, sharpness score/threshold are untouched), just computed
    in parallel so "Add Images"/"Add Folder" doesn't sit on a single core
    while cv2/PIL decode each file in turn. Order of results matches the
    input order regardless of which worker finishes first.
    """
    image_paths = list_image_paths(paths)
    if scan_id:
        import time as _time

        with _scan_progress_lock:
            if len(_scan_progress) > 20:
                for k in sorted(_scan_progress, key=lambda k: _scan_progress[k].get("started", 0))[:-10]:
                    _scan_progress.pop(k, None)
            _scan_progress[scan_id] = {
                "total": len(image_paths), "done": 0, "with_gps": 0, "no_gps": 0,
                "unreadable": 0, "current": "", "finished": False, "started": _time.time(),
                "phase": "exif",
            }

    def _one(p: str) -> ImageInfo:
        if scan_id and scan_id in _scan_cancelled:
            raise ScanCancelled()
        info = scan_image(p, include_sharpness=include_sharpness)
        _scan_tick(scan_id, info)
        return info

    try:
        if len(image_paths) <= 1:
            return [_one(p) for p in image_paths]

        max_workers = min(16, max(4, (os.cpu_count() or 4) * 2))
        if include_sharpness:
            _load_sharpness_cache(sorted({os.path.dirname(os.path.abspath(p)) for p in image_paths}))
            max_workers = _sharpness_workers(max_workers, image_paths[0])
        with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as executor:
            results = list(executor.map(_one, image_paths))
        if include_sharpness:
            _save_sharpness_cache(image_paths)
        return results
    finally:
        if scan_id:
            with _scan_progress_lock:
                _scan_cancelled.discard(scan_id)
                if scan_id in _scan_progress:
                    _scan_progress[scan_id]["finished"] = True


def _parse_gps_date(raw: str, *, ddmmyy: bool = False) -> Optional[datetime]:
    """Parse YYMMDD or DDMMYY (Euclid BFLog) or YYYYMMDD → date at midnight."""
    raw = re.sub(r"\D", "", str(raw))
    if len(raw) == 5:
        # Logged as a number, so a leading zero is dropped: "70926" is 07-09-26
        # (DDMMYY) -- the same way GPSTime "55022" is 05:50:22.
        raw = raw.zfill(6)
    if len(raw) == 6:
        if ddmmyy:
            dd, mm, yy = int(raw[0:2]), int(raw[2:4]), int(raw[4:6])
        else:
            yy, mm, dd = int(raw[0:2]), int(raw[2:4]), int(raw[4:6])
        year = 2000 + yy if yy < 80 else 1900 + yy
        try:
            return datetime(year, mm, dd)
        except ValueError:
            return None
    if len(raw) == 8:
        try:
            return datetime(int(raw[0:4]), int(raw[4:6]), int(raw[6:8]))
        except ValueError:
            return None
    return None


def _parse_gps_time_of_day(raw) -> Optional[timedelta]:
    """HHMMSS or HHMMSS.sss or seconds-of-day → timedelta."""
    if raw is None:
        return None
    s = str(raw).strip()
    if not s:
        return None
    if re.fullmatch(r"\d{5,6}", s):
        s = s.zfill(6)
        hh, mm, ss = int(s[0:2]), int(s[2:4]), int(s[4:6])
        return timedelta(hours=hh, minutes=mm, seconds=ss)
    if re.fullmatch(r"\d+(\.\d+)?", s):
        val = float(s)
        if val >= 10000:
            s2 = str(int(val)).zfill(6)
            hh, mm, ss = int(s2[0:2]), int(s2[2:4]), int(s2[4:6])
            frac = val - int(val)
            return timedelta(hours=hh, minutes=mm, seconds=ss + frac)
        return timedelta(seconds=val)
    return None


def parse_clicks_csv(path: str) -> Tuple[List[ClickEvent], Dict[str, str]]:
    """Parse Euclid-style .clicks.csv (metadata row + header + data)."""
    meta: Dict[str, str] = {}
    events: List[ClickEvent] = []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.reader(f))

    if not rows:
        return [], meta

    first = rows[0]
    for i in range(0, len(first) - 1, 2):
        key = first[i].strip()
        if key:
            meta[key] = first[i + 1].strip() if i + 1 < len(first) else ""

    # Euclid BFLog stores GPSDate as DDMMYY
    ddmmyy = "BFLogVersion" in meta or "CameraType" in meta
    gps_date = _parse_gps_date(meta.get("GPSDate", ""), ddmmyy=ddmmyy)
    if gps_date is None:
        gps_date = _parse_gps_date(meta.get("GPSDate", ""), ddmmyy=not ddmmyy)

    header_idx = None
    for i, row in enumerate(rows):
        lowered = [c.strip().lower() for c in row]
        if "gpstime" in lowered or "gps_time" in lowered:
            header_idx = i
            break
    if header_idx is None:
        header_idx = 1 if len(rows) > 1 else 0

    headers = [h.strip() for h in rows[header_idx]]
    col = {h.lower(): i for i, h in enumerate(headers)}

    def cell(row, *names, default=None):
        for n in names:
            i = col.get(n.lower())
            if i is not None and i < len(row):
                return row[i]
        return default

    idx = 0
    for row in rows[header_idx + 1 :]:
        if not row or all(not c.strip() for c in row):
            continue
        gps_time_raw = cell(row, "GPSTime", "gps_time", "time", default="")
        tod = _parse_gps_time_of_day(gps_time_raw)
        if tod is None or gps_date is None:
            continue
        t = gps_date + tod
        img_no_raw = cell(row, "ImageNumber", "image_number", "image")
        try:
            img_no = int(float(img_no_raw)) if img_no_raw not in (None, "") else None
        except ValueError:
            img_no = None

        # Euclid BFLog stores Psi/The/Phi in 0.1° units
        scale = 0.1 if ("BFLogVersion" in meta or "CameraType" in meta) else 1.0

        def _f(names) -> Optional[float]:
            raw = cell(row, *names)
            if raw in (None, ""):
                return None
            try:
                return float(raw) * scale
            except ValueError:
                return None

        psi = _f(["Psi", "psi", "yaw"])
        the = _f(["The", "the", "Theta", "theta", "pitch"])
        phi = _f(["Phi", "phi", "roll"])

        events.append(
            ClickEvent(
                index=idx,
                image_number=img_no,
                time_utc=t,
                gps_time_raw=str(gps_time_raw),
                yaw=psi,
                pitch=the,
                roll=phi,
            )
        )
        idx += 1

    return events, meta


def _ecef_to_lla(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """WGS84 ECEF → lat, lon (deg), alt (m)."""
    a = 6378137.0
    e2 = 6.69437999014e-3
    b = a * math.sqrt(1 - e2)
    ep2 = (a * a - b * b) / (b * b)
    p = math.hypot(x, y)
    theta = math.atan2(z * a, p * b)
    lon = math.atan2(y, x)
    lat = math.atan2(
        z + ep2 * b * math.sin(theta) ** 3,
        p - e2 * a * math.cos(theta) ** 3,
    )
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    alt = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), alt


def _gps_week_tow_to_datetime(week: int, tow: float) -> datetime:
    """GPST week + seconds-of-week → naive datetime (GPS timescale, no leap-second adjust)."""
    gps_epoch = datetime(1980, 1, 6)
    return gps_epoch + timedelta(weeks=int(week), seconds=float(tow))


def parse_pos_file(path: str) -> List[TrackPoint]:
    """Parse RTKLIB / Euclid .pos (date-time ECEF/LLA, or GPS week + SoW LLA)."""
    points: List[TrackPoint] = []
    # YYYY/MM/DD HH:MM:SS.sss  x y z   OR   lat lon height
    re_datetime = re.compile(
        r"^(\d{4}/\d{2}/\d{2})\s+(\d{1,2}:\d{2}:\d{2}(?:\.\d+)?)\s+"
        r"([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)"
    )
    # GPS week  SoW  lat  lon  height  Q  ns ...
    re_week = re.compile(
        r"^(\d{4})\s+(\d+(?:\.\d+)?)\s+"
        r"([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)"
    )
    with open(path, "r", encoding="utf-8-sig", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("%"):
                continue
            m = re_datetime.match(line)
            if m:
                try:
                    t = datetime.strptime(m.group(1) + " " + m.group(2)[:15], "%Y/%m/%d %H:%M:%S.%f")
                except ValueError:
                    try:
                        t = datetime.strptime(
                            m.group(1) + " " + m.group(2).split(".")[0], "%Y/%m/%d %H:%M:%S"
                        )
                    except ValueError:
                        continue
                v1, v2, v3 = float(m.group(3)), float(m.group(4)), float(m.group(5))
            else:
                m = re_week.match(line)
                if not m:
                    continue
                try:
                    week = int(m.group(1))
                    tow = float(m.group(2))
                    # Guard: week numbers are ~1000–4000 in modern data; reject lat-looking first cols
                    if week < 1000 or week > 4000:
                        continue
                    t = _gps_week_tow_to_datetime(week, tow)
                    v1, v2, v3 = float(m.group(3)), float(m.group(4)), float(m.group(5))
                except (ValueError, OverflowError):
                    continue

            if abs(v1) > 360 and abs(v2) > 360:
                lat, lon, alt = _ecef_to_lla(v1, v2, v3)
            else:
                lat, lon, alt = v1, v2, v3
            # Sanity: reject garbage
            if abs(lat) > 90 or abs(lon) > 180:
                continue
            points.append(TrackPoint(t, lat, lon, alt))
    # Every time in the geotagger is UTC (see geotag/time_systems.py). .pos
    # files are normally GPST, which runs 18 s ahead of UTC -- left as-is it
    # puts each photo 100+ m along the flight line from where it was taken.
    info = _ts.detect_pos_time_system(path)
    system = info["system"]
    shift_sec = 0.0
    if points and system != "UTC":
        converted = _ts.to_utc(points[0].time_utc, system)
        shift_sec = (converted - points[0].time_utc).total_seconds()
        points = [TrackPoint(_ts.to_utc(p.time_utc, system), p.lat, p.lon, p.alt) for p in points]
    _POS_TIME_INFO[os.path.normcase(os.path.abspath(path))] = {
        "path": os.path.abspath(path),
        "time_system": system,
        "time_system_source": info["source"],
        "converted_to_utc_sec": round(shift_sec, 3),
        "epochs": len(points),
    }
    points.sort(key=lambda p: p.time_utc)
    return points


# What parse_pos_file decided about each file's clock, for the geotag report.
_POS_TIME_INFO: Dict[str, Dict] = {}


def pos_time_info(path: str) -> Optional[Dict]:
    return _POS_TIME_INFO.get(os.path.normcase(os.path.abspath(path)))


def find_pos_beside(ubx_path: str) -> Optional[str]:
    """Find PPK .pos for this UBX stem under trajectory/ / gps/ / rinex/ / ppk_out/."""
    if not ubx_path:
        return None
    folder = os.path.dirname(os.path.abspath(ubx_path))
    stem = os.path.splitext(os.path.basename(ubx_path))[0]
    search_dirs = [
        folder,
        os.path.join(folder, "rinex"),
        os.path.join(folder, "trajectory"),
        os.path.join(folder, "ppk_out"),
        os.path.join(folder, "rinex", "ppk_out"),
    ]
    parent = os.path.dirname(folder)
    if parent:
        search_dirs.extend(
            [
                os.path.join(parent, "rinex", "ppk_out"),
                os.path.join(parent, "ppk_out"),
            ]
        )

    # Prefer exact stem match first (do NOT grab another log's .pos)
    preferred_names = [
        f"{stem}_events.pos",
        f"{stem}.pos",
    ]
    stem_hits: List[str] = []
    other_hits: List[str] = []
    for d in search_dirs:
        if not os.path.isdir(d):
            continue
        for name in preferred_names:
            fp = os.path.join(d, name)
            if os.path.isfile(fp) and fp not in stem_hits:
                stem_hits.append(fp)
        try:
            for name in os.listdir(d):
                low = name.lower()
                if not low.endswith(".pos"):
                    continue
                fp = os.path.join(d, name)
                if stem.lower() in low and fp not in stem_hits:
                    stem_hits.append(fp)
                elif fp not in other_hits and fp not in stem_hits:
                    other_hits.append(fp)
        except OSError:
            pass

    if stem_hits:
        # RTKLIB writes the continuous trajectory to "<solution>.pos" and, when
        # the log carries camera-trigger records, the per-shutter positions to
        # "<solution>_events.pos" beside it. The event file is what images must
        # be matched against -- one row per photo -- while the trajectory is a
        # dense time series at the receiver's rate. Picking the largest file
        # (the previous behaviour) therefore selected the trajectory and every
        # image was tied to whatever the aircraft was doing at that row instead
        # of to its own shutter.
        event_sidecars = [
            p for p in stem_hits
            if p.lower().endswith("_events.pos")
            and os.path.isfile(p[: -len("_events.pos")] + ".pos")
        ]
        if event_sidecars:
            event_sidecars.sort(key=lambda p: os.path.getsize(p))
            return event_sidecars[0]
        stem_hits.sort(key=lambda p: os.path.getsize(p), reverse=True)
        return stem_hits[0]
    return None  # never silently reuse another UBX's solution


def parse_ubx(path: str) -> List[TrackPoint]:
    """Parse u-blox UBX log NAV-PVT into a GPS track."""
    try:
        from pyubx2 import UBXReader
    except ImportError as exc:
        raise RuntimeError(
            "pyubx2 is required for UBX parsing. Install with: pip install pyubx2"
        ) from exc

    points: List[TrackPoint] = []
    with open(path, "rb") as stream:
        ubr = UBXReader(stream, quitonerror=0)
        for raw, parsed in ubr:
            if parsed is None:
                continue
            if getattr(parsed, "identity", "") != "NAV-PVT":
                continue
            try:
                if getattr(parsed, "lat", None) is None:
                    continue
                year = int(parsed.year)
                month = int(parsed.month)
                day = int(parsed.day)
                hour = int(parsed.hour)
                minute = int(parsed.min)
                second = int(parsed.second)
                nano = int(getattr(parsed, "nano", 0) or 0)
                t = datetime(year, month, day, hour, minute, second) + timedelta(
                    microseconds=max(0, nano) / 1000.0
                )
                lat = float(parsed.lat)
                lon = float(parsed.lon)
                alt = float(getattr(parsed, "hMSL", None) or getattr(parsed, "height", 0) or 0)
                if abs(lat) > 90:
                    lat *= 1e-7
                    lon *= 1e-7
                if abs(alt) > 100000:
                    alt /= 1000.0
                points.append(TrackPoint(t, lat, lon, alt))
            except Exception:
                continue

    points.sort(key=lambda p: p.time_utc)
    dedup: List[TrackPoint] = []
    for p in points:
        if dedup and dedup[-1].time_utc == p.time_utc:
            dedup[-1] = p
        else:
            dedup.append(p)
    return dedup


def load_track(ubx_path: str, pos_path: Optional[str] = None) -> Tuple[List[TrackPoint], str]:
    """Prefer sibling .pos (PPK) when UBX has no NAV-PVT (raw RXM logs)."""
    track: List[TrackPoint] = []
    source = ""
    resolved_pos = pos_path or find_pos_beside(ubx_path)
    if resolved_pos and os.path.isfile(resolved_pos):
        track = parse_pos_file(resolved_pos)
        if track:
            source = resolved_pos
    if not track and ubx_path and os.path.isfile(ubx_path):
        track = parse_ubx(ubx_path)
        if track:
            source = ubx_path
    return track, source



def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def interpolate_track(track: Sequence[TrackPoint], t: datetime) -> Optional[Tuple[float, float, float]]:
    if not track:
        return None
    if t <= track[0].time_utc:
        p = track[0]
        if abs((t - p.time_utc).total_seconds()) > 30:
            return None
        return p.lat, p.lon, p.alt
    if t >= track[-1].time_utc:
        p = track[-1]
        if abs((t - p.time_utc).total_seconds()) > 30:
            return None
        return p.lat, p.lon, p.alt

    lo, hi = 0, len(track) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if track[mid].time_utc <= t:
            lo = mid
        else:
            hi = mid
    a, b = track[lo], track[hi]
    span = (b.time_utc - a.time_utc).total_seconds()
    if span <= 0:
        return a.lat, a.lon, a.alt
    u = (t - a.time_utc).total_seconds() / span
    return _lerp(a.lat, b.lat, u), _lerp(a.lon, b.lon, u), _lerp(a.alt, b.alt, u)


def nearest_track_point(
    track: Sequence[TrackPoint], t: datetime, max_delta_sec: float = 60.0
) -> Optional[Tuple[float, float, float, float]]:
    """Return (lat, lon, alt, delta_sec) for nearest epoch, or None if too far."""
    if not track:
        return None
    best = None
    best_dt = None
    # Binary search neighborhood
    lo, hi = 0, len(track) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if track[mid].time_utc < t:
            lo = mid + 1
        else:
            hi = mid
    for i in range(max(0, lo - 2), min(len(track), lo + 3)):
        dt = abs((track[i].time_utc - t).total_seconds())
        if best_dt is None or dt < best_dt:
            best_dt = dt
            best = track[i]
    if best is None or best_dt is None or best_dt > max_delta_sec:
        return None
    return best.lat, best.lon, best.alt, best_dt


def _interpolate_within(
    track: Sequence[TrackPoint], t: datetime, max_gap_sec: float = 5.0
) -> Optional[Tuple[float, float, float]]:
    """Track position at `t` only when `t` lies inside the track and between
    two epochs no more than `max_gap_sec` apart -- never an extrapolation."""
    if not track or t < track[0].time_utc or t > track[-1].time_utc:
        return None
    lo, hi = 0, len(track) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if track[mid].time_utc <= t:
            lo = mid
        else:
            hi = mid
    a, b = track[lo], track[hi]
    span = (b.time_utc - a.time_utc).total_seconds()
    if span > max_gap_sec:
        return None
    if span <= 0:
        return a.lat, a.lon, a.alt
    u = (t - a.time_utc).total_seconds() / span
    return _lerp(a.lat, b.lat, u), _lerp(a.lon, b.lon, u), _lerp(a.alt, b.alt, u)


def match_geotags_by_clicks(
    images: Sequence[ImageInfo],
    clicks: Sequence[ClickEvent],
    track: Sequence[TrackPoint],
    trajectory: Optional[Sequence[TrackPoint]] = None,
    event_track: Optional[bool] = None,
) -> Dict:
    """
    standard: each click is a shutter event.
    Position = PPK track at click time; image paired by ImageNumber or filename order.
    Does not rely on EXIF DateTime (often wrong on drone cameras).

    All times are UTC (positions are converted when read). When `track` holds
    per-shutter camera events, the click log's clock is measured against them
    and corrected (time_systems.estimate_click_offset), each click is paired
    with its own event one-to-one, and a click the receiver recorded no event
    for takes the continuous `trajectory` at its time -- or no position at all
    -- instead of borrowing a neighbouring photo's event.
    """
    n_click = len(clicks)
    if event_track is None:
        event_track = 0 < len(track) <= max(n_click * 3, n_click + 10)
    alignment: Dict = {"event_track": bool(event_track), "warnings": []}
    shift = 0.0
    assigned: List[Optional[int]] = [None] * n_click
    event_mode = False
    if event_track and n_click:
        estimate = _ts.estimate_click_offset([c.time_utc for c in clicks], [p.time_utc for p in track])
        alignment["click_offset"] = estimate
        if estimate.get("estimated"):
            shift = float(estimate["offset_sec"])
            event_mode = True
            alignment["click_offset_meaning"] = _ts.describe_offset(shift, clicks[0].time_utc)
            if abs(shift) > _ts.SHUTTER_DELAY_MAX_SEC:
                alignment["warnings"].append(
                    "Click log time disagreed with the camera events by %.1f s; corrected from the events (%s)."
                    % (shift, alignment["click_offset_meaning"])
                )
            shifted = [c.time_utc + timedelta(seconds=shift) for c in clicks]
            assigned = _ts.assign_clicks_to_events(shifted, [p.time_utc for p in track])
        else:
            alignment["warnings"].append(
                "Could not verify the click log clock against the camera events: %s." % estimate.get("reason", "unknown")
            )
    alignment["click_shift_applied_sec"] = round(shift, 3)
    alignment["event_pairing"] = event_mode
    clicks_without_event: List[dict] = []
    trajectory_fallback = 0

    usable = sorted(images, key=lambda x: x.name.lower())
    by_number: Dict[int, ImageInfo] = {}
    for i, im in enumerate(usable):
        by_number[i + 1] = im

    # Multiple .clicks.csv files restart ImageNumber at 1 — use sequential pairing then.
    numbers = [c.image_number for c in clicks if c.image_number is not None]
    duplicate_numbers = len(numbers) != len(set(numbers))
    sequential = duplicate_numbers or len(numbers) < len(clicks) // 2

    matched: List[MatchResult] = []
    used: set = set()
    orphan_clicks: List[dict] = []
    next_seq = 0

    for k, click in enumerate(clicks):
        t = click.time_utc + timedelta(seconds=shift)
        delta = 0.0
        source = "trajectory"
        pos = None
        if event_mode:
            j = assigned[k]
            if j is not None:
                p = track[j]
                pos = (p.lat, p.lon, p.alt)
                delta = abs((p.time_utc - t).total_seconds())
                source = "camera_event"
            else:
                clicks_without_event.append(
                    {"click_index": click.index, "image_number": click.image_number, "click_time": t.isoformat(sep=" ")}
                )
                if trajectory:
                    pos = _interpolate_within(trajectory, t)
                    if pos is not None:
                        source = "trajectory_at_click_time"
                        trajectory_fallback += 1
            if pos is None:
                orphan_clicks.append(
                    {
                        "click_index": click.index,
                        "image_number": click.image_number,
                        "click_time": t.isoformat(sep=" "),
                        "gps_time_raw": click.gps_time_raw,
                        "has_gps": False,
                        "lat": None,
                        "lon": None,
                        "alt": None,
                        "reason": "no_camera_event_for_click",
                    }
                )
                continue
        else:
            pos = interpolate_track(track, t)
            if pos is None:
                near = nearest_track_point(track, t, max_delta_sec=120.0)
                if near is None:
                    orphan_clicks.append(
                        {
                            "click_index": click.index,
                            "image_number": click.image_number,
                            "click_time": t.isoformat(sep=" "),
                            "gps_time_raw": click.gps_time_raw,
                            "has_gps": False,
                            "lat": None,
                            "lon": None,
                            "alt": None,
                            "reason": "no_ppk_at_click_time",
                        }
                    )
                    continue
                lat, lon, alt, delta = near
                pos = (lat, lon, alt)
        lat, lon, alt = pos

        im: Optional[ImageInfo] = None
        if not sequential and click.image_number is not None and click.image_number in by_number:
            cand = by_number[click.image_number]
            if cand.path not in used:
                im = cand
        if im is None:
            while next_seq < len(usable) and usable[next_seq].path in used:
                next_seq += 1
            if next_seq < len(usable):
                im = usable[next_seq]
                next_seq += 1
        if im is None:
            orphan_clicks.append(
                {
                    "click_index": click.index,
                    "image_number": click.image_number,
                    "click_time": t.isoformat(sep=" "),
                    "gps_time_raw": click.gps_time_raw,
                    "has_gps": True,
                    "lat": lat,
                    "lon": lon,
                    "alt": alt,
                    "reason": "gps_without_image",
                }
            )
            continue

        used.add(im.path)
        matched.append(
            MatchResult(
                path=im.path,
                name=im.name,
                click_index=click.index,
                click_time=t.isoformat(sep=" "),
                image_time=im.datetime_utc.isoformat(sep=" ") if im.datetime_utc else "",
                delta_sec=delta,
                lat=lat,
                lon=lon,
                alt=alt,
                yaw=click.yaw,
                pitch=click.pitch,
                roll=click.roll,
                position_source=source,
            )
        )

    sources: Dict[str, int] = {}
    for m in matched:
        sources[m.position_source] = sources.get(m.position_source, 0) + 1
    alignment["position_sources"] = sources
    alignment["clicks_without_event"] = len(clicks_without_event)
    alignment["clicks_without_event_list"] = clicks_without_event[:50]
    alignment["trajectory_fallback"] = trajectory_fallback
    if clicks_without_event:
        alignment["warnings"].append(
            "%d click(s) have no camera event in the GNSS log; %d took the PPK trajectory at the click time "
            "(whole-second click stamps: a few metres along track), %d got no position."
            % (len(clicks_without_event), trajectory_fallback, len(clicks_without_event) - trajectory_fallback)
        )

    unmatched_images = [
        {
            "path": im.path,
            "name": im.name,
            "reason": "no_click",
            "image_time": im.datetime_utc.isoformat(sep=" ") if im.datetime_utc else None,
            "nearest_delta_sec": None,
        }
        for im in usable
        if im.path not in used
    ]

    return {
        "matched": [
            {
                "path": m.path,
                "name": m.name,
                "click_index": m.click_index,
                "click_time": m.click_time,
                "image_time": m.image_time,
                "delta_sec": round(m.delta_sec, 3),
                "lat": m.lat,
                "lon": m.lon,
                "alt": m.alt,
                "yaw": m.yaw,
                "pitch": m.pitch,
                "roll": m.roll,
                "position_source": m.position_source,
            }
            for m in matched
        ],
        "unmatched_images": unmatched_images,
        "orphan_clicks": orphan_clicks,
        "stats": {
            "images": len(images),
            "clicks": len(clicks),
            "track_points": len(track),
            "matched": len(matched),
            "unmatched_images": len(unmatched_images),
            "orphan_clicks": len(orphan_clicks),
        },
        "match_mode": "clicks_sequential" if sequential else "clicks",
        "time_alignment": alignment,
    }


def match_geotags(
    images: Sequence[ImageInfo],
    clicks: Sequence[ClickEvent],
    track: Sequence[TrackPoint],
    time_offset_sec: float = 0.0,
    max_delta_sec: float = 2.0,
) -> Dict:
    """
    Match images to click events by time (image_time + offset ≈ click_time),
    then sample UBX position at click time.
    """
    usable = [im for im in images if im.datetime_utc is not None]
    no_time = [im for im in images if im.datetime_utc is None]

    # Greedy nearest matching
    remaining_clicks = list(clicks)
    matched: List[MatchResult] = []
    unmatched_images: List[dict] = []

    for im in sorted(usable, key=lambda x: x.datetime_utc or datetime.min):
        img_t = im.datetime_utc + timedelta(seconds=time_offset_sec)
        best_i = None
        best_dt = None
        for i, click in enumerate(remaining_clicks):
            dt = abs((img_t - click.time_utc).total_seconds())
            if best_dt is None or dt < best_dt:
                best_dt = dt
                best_i = i
        if best_i is None or best_dt is None or best_dt > max_delta_sec:
            unmatched_images.append(
                {
                    "path": im.path,
                    "name": im.name,
                    "reason": "no_click",
                    "image_time": im.datetime_utc.isoformat(sep=" "),
                    "nearest_delta_sec": best_dt,
                }
            )
            continue

        click = remaining_clicks.pop(best_i)
        pos = interpolate_track(track, click.time_utc)
        if pos is None:
            unmatched_images.append(
                {
                    "path": im.path,
                    "name": im.name,
                    "reason": "no_gps",
                    "image_time": im.datetime_utc.isoformat(sep=" "),
                    "click_time": click.time_utc.isoformat(sep=" "),
                    "nearest_delta_sec": best_dt,
                }
            )
            # Put click back so it can become an orphan or match another image
            remaining_clicks.insert(best_i, click)
            continue

        lat, lon, alt = pos
        matched.append(
            MatchResult(
                path=im.path,
                name=im.name,
                click_index=click.index,
                click_time=click.time_utc.isoformat(sep=" "),
                image_time=im.datetime_utc.isoformat(sep=" "),
                delta_sec=best_dt,
                lat=lat,
                lon=lon,
                alt=alt,
                yaw=click.yaw,
                pitch=click.pitch,
                roll=click.roll,
            )
        )

    for im in no_time:
        unmatched_images.append(
            {
                "path": im.path,
                "name": im.name,
                "reason": "no_datetime",
                "image_time": None,
                "nearest_delta_sec": None,
            }
        )

    orphan_clicks = []
    for click in remaining_clicks:
        pos = interpolate_track(track, click.time_utc)
        orphan_clicks.append(
            {
                "click_index": click.index,
                "image_number": click.image_number,
                "click_time": click.time_utc.isoformat(sep=" "),
                "gps_time_raw": click.gps_time_raw,
                "has_gps": pos is not None,
                "lat": pos[0] if pos else None,
                "lon": pos[1] if pos else None,
                "alt": pos[2] if pos else None,
                "reason": "gps_without_image",
            }
        )

    return {
        "matched": [
            {
                "path": m.path,
                "name": m.name,
                "click_index": m.click_index,
                "click_time": m.click_time,
                "image_time": m.image_time,
                "delta_sec": round(m.delta_sec, 3),
                "lat": m.lat,
                "lon": m.lon,
                "alt": m.alt,
                "yaw": m.yaw,
                "pitch": m.pitch,
                "roll": m.roll,
            }
            for m in matched
        ],
        "unmatched_images": unmatched_images,
        "orphan_clicks": orphan_clicks,
        "stats": {
            "images": len(images),
            "clicks": len(clicks),
            "track_points": len(track),
            "matched": len(matched),
            "unmatched_images": len(unmatched_images),
            "orphan_clicks": len(orphan_clicks),
        },
    }


_RATIONAL_MAX = 4294967295  # EXIF rationals are two unsigned 32-bit numbers


def _exif_rational(value: float, limit: Optional[float] = None) -> Tuple[int, int]:
    """Closest EXIF rational to ``value`` at full precision (no decimal rounding): the
    largest denominator that keeps the numerator inside 32 bits."""
    from fractions import Fraction

    value = abs(float(value))
    top = max(1.0, limit if limit is not None else value)
    den = max(1, int(_RATIONAL_MAX // math.ceil(top + 1)))
    f = Fraction(value).limit_denominator(den)
    return (f.numerator, f.denominator)


def _deg_to_dms_rational(deg: float):
    sign = 1 if deg >= 0 else -1
    deg = abs(deg)
    d = int(deg)
    m = int((deg - d) * 60)
    s = max(0.0, (deg - d - m / 60.0) * 3600)
    # piexif rationals, seconds at full precision
    return ((d, 1), (m, 1), _exif_rational(s, 60.0)), sign


def write_exif_gps(
    image_path: str,
    lat: float,
    lon: float,
    alt: Optional[float] = None,
    yaw: Optional[float] = None,
    pitch: Optional[float] = None,
    roll: Optional[float] = None,
) -> None:
    import piexif

    try:
        exif_dict = piexif.load(image_path)
    except Exception:
        exif_dict = {"0th": {}, "Exif": {}, "GPS": {}, "1st": {}, "thumbnail": None}

    if "GPS" not in exif_dict or exif_dict["GPS"] is None:
        exif_dict["GPS"] = {}
    if "0th" not in exif_dict or exif_dict["0th"] is None:
        exif_dict["0th"] = {}
    if "Exif" not in exif_dict or exif_dict["Exif"] is None:
        exif_dict["Exif"] = {}

    lat_dms, lat_sign = _deg_to_dms_rational(lat)
    lon_dms, lon_sign = _deg_to_dms_rational(lon)
    gps = exif_dict["GPS"]
    gps[piexif.GPSIFD.GPSVersionID] = (2, 3, 0, 0)
    gps[piexif.GPSIFD.GPSLatitudeRef] = b"N" if lat_sign >= 0 else b"S"
    gps[piexif.GPSIFD.GPSLatitude] = lat_dms
    gps[piexif.GPSIFD.GPSLongitudeRef] = b"E" if lon_sign >= 0 else b"W"
    gps[piexif.GPSIFD.GPSLongitude] = lon_dms
    if alt is not None and not math.isnan(alt):
        gps[piexif.GPSIFD.GPSAltitudeRef] = 0 if alt >= 0 else 1
        gps[piexif.GPSIFD.GPSAltitude] = _exif_rational(alt)

    if yaw is not None or pitch is not None or roll is not None:
        comment = (
            "Parallax3D attitude "
            f"Psi={yaw if yaw is not None else ''}; "
            f"The={pitch if pitch is not None else ''}; "
            f"Phi={roll if roll is not None else ''}"
        )
        exif_dict["0th"][piexif.ImageIFD.ImageDescription] = comment.encode("utf-8", errors="ignore")
        exif_dict["0th"][piexif.ImageIFD.XPComment] = comment.encode("utf-16le", errors="ignore")
        exif_dict["Exif"][piexif.ExifIFD.UserComment] = b"ASCII\x00\x00\x00" + comment.encode("ascii", errors="ignore")

    exif_bytes = piexif.dump(exif_dict)
    piexif.insert(exif_bytes, image_path)


def write_geo_txt(dataset_dir: str, matches: Sequence[dict]) -> str:
    """Write ODM geo.txt (EPSG:4326 lon lat [alt] [yaw pitch roll])."""
    os.makedirs(dataset_dir, exist_ok=True)
    path = os.path.join(dataset_dir, "geo.txt")
    # ODM parse_srs_header accepts EPSG:xxxx or WGS84 UTM ##N — not bare "WGS84"
    lines = ["EPSG:4326"]
    for m in matches:
        name = m.get("name") or os.path.basename(m["path"])
        lat = m["lat"]
        lon = m["lon"]
        alt = m.get("alt")
        yaw, pitch, roll = m.get("yaw"), m.get("pitch"), m.get("roll")
        if alt is None:
            lines.append(f"{name} {lon} {lat}")
        elif yaw is None or pitch is None or roll is None:
            lines.append(f"{name} {lon} {lat} {alt}")
        else:
            lines.append(f"{name} {lon} {lat} {alt} {yaw} {pitch} {roll}")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    return path


class GeotagVerificationError(Exception):
    """Raised when the image-to-position pairing cannot be verified.

    Writing geotags anyway is worse than failing: a wrong position is not
    visible in the images, survives into every downstream product, and is only
    discovered after a full processing run has been spent on it.
    """


def verify_matches(matches: Sequence[dict]) -> Dict:
    """Public check on a set of matches about to be written."""
    return _verify_matched_result({"matched": list(matches)})


def _guard_matches(matches: Sequence[dict], allow_unverified: bool) -> Dict:
    check = verify_matches(matches)
    # Only refuse when the check actually ran. A handful of images, or images
    # with no capture time at all, cannot be verified this way -- that is not
    # evidence of a bad match and must not block a legitimate dataset.
    if check.get("checked_pairs", 0) >= 3 and not check.get("ok") and not allow_unverified:
        raise GeotagVerificationError(
            "Image-to-position matching failed verification: %s. "
            "The photos appear to be paired with positions from the wrong moments "
            "in the flight, which would give every output the wrong location. "
            "Check that the camera-event file belongs to this flight and covers "
            "exactly these images." % check.get("reason", "unknown reason")
        )
    return check


def apply_geotags(
    matches: Sequence[dict],
    dataset_dir: Optional[str] = None,
    write_geotxt: bool = True,
    allow_unverified: bool = False,
) -> Dict:
    """Write GPS EXIF into the project's own photos (the copies made on import).

    Raw photos are never changed: every path must be inside dataset_dir, the
    project folder. Geotagging photos anywhere else goes through
    export_tagged_dataset, which writes geotagged copies."""
    verification = _guard_matches(matches, allow_unverified)
    root = os.path.normcase(os.path.abspath(dataset_dir)) if dataset_dir else None
    outside = [m["path"] for m in matches
               if not root or not os.path.normcase(os.path.abspath(m["path"])).startswith(root + os.sep)]
    if outside:
        raise ValueError(
            "Raw photos are never changed by Parallax3D: %d photo(s) are outside the project folder (e.g. %s). "
            "Geotagged copies are written instead." % (len(outside), outside[0]))
    written = []
    errors = []
    for m in matches:
        path = m["path"]
        try:
            write_exif_gps(
                path,
                float(m["lat"]),
                float(m["lon"]),
                m.get("alt"),
                m.get("yaw"),
                m.get("pitch"),
                m.get("roll"),
            )
            written.append(path)
        except Exception as exc:  # noqa: BLE001
            errors.append({"path": path, "error": str(exc)})
    geo_path = None
    if write_geotxt and dataset_dir and written:
        ok = [m for m in matches if m["path"] in written]
        try:
            geo_path = write_geo_txt(dataset_dir, ok)
        except Exception as exc:  # noqa: BLE001
            errors.append({"path": dataset_dir, "error": f"geo.txt: {exc}"})
    return {
        "written": len(written),
        "paths": written,
        "errors": errors,
        "geo_txt": geo_path,
        "verification": verification,
    }


def _register_photos_in_place(matches, output_dataset_dir, write_geotxt, allow_unverified) -> Dict:
    """No copy: the photos stay where they are. geo.txt carries the positions, and the project
    remembers the photo folder and which photos were kept (opendm/project_images.set_source).
    Photos from more than one folder are hard-linked (instant, same drive) into one folder."""
    from opendm import project_images

    verification = _guard_matches(matches, allow_unverified)
    output_dataset_dir = os.path.abspath(output_dataset_dir)
    errors: List[dict] = []
    rows: List[dict] = []
    for m in matches:
        src = m["path"]
        if not os.path.isfile(src):
            errors.append({"path": src, "error": "source file missing"})
            continue
        row = dict(m)
        row["name"] = os.path.basename(src)
        rows.append(row)
    folders = sorted({os.path.dirname(os.path.abspath(r["path"])) for r in rows})
    images_dir = folders[0] if folders else None
    if len(folders) > 1:      # several flights: one folder in the project, hard links (no copy, no extra space)
        images_dir = project_images.local_dir(output_dataset_dir)
        os.makedirs(images_dir, exist_ok=True)
        for r in rows:
            dst = os.path.join(images_dir, r["name"])
            try:
                if not os.path.exists(dst):
                    os.link(r["path"], dst)
                r["path"] = dst
            except OSError as exc:
                errors.append({"path": r["path"], "error": "could not link (%s); the photo folders must be on one drive" % exc})
    elif images_dir:
        project_images.set_source(output_dataset_dir, images_dir, [r["name"] for r in rows])
    geo_path = None
    if write_geotxt and rows:
        try:
            geo_path = write_geo_txt(output_dataset_dir, rows)
        except Exception as exc:  # noqa: BLE001
            errors.append({"path": output_dataset_dir, "error": f"geo.txt: {exc}"})
    return {
        "raw_check": {"changed": 0, "note": "no photo was copied or changed"},
        "written": len(rows),
        "paths": [r["path"] for r in rows],
        "errors": errors,
        "geo_txt": geo_path,
        "dataset_dir": output_dataset_dir,
        "images_dir": images_dir,
        "copied": False,
        "project_path": os.path.dirname(output_dataset_dir),
        "dataset_name": os.path.basename(output_dataset_dir),
        "verification": verification,
    }


def export_tagged_dataset(
    matches: Sequence[dict],
    output_dataset_dir: str,
    write_geotxt: bool = True,
    allow_unverified: bool = False,
    copy_photos: bool = False,
) -> Dict:
    """
    By default NOTHING is copied (Dec 2026): geo.txt gets the positions and the project remembers
    where the photos are (_register_photos_in_place). copy_photos=True keeps the old behaviour:

    Copy kept images into a new ODM dataset folder and geotag the copies only.

    Layout:
      output_dataset_dir/
        All_Geotagged_Images/   # tagged JPG copies
        geo.txt   # lon lat alt yaw pitch roll
    Never modifies or deletes source (raw) files.
    """
    import shutil

    from geotag import raw_guard

    if not copy_photos:
        return _register_photos_in_place(matches, output_dataset_dir, write_geotxt, allow_unverified)
    verification = _guard_matches(matches, allow_unverified)
    output_dataset_dir = os.path.abspath(output_dataset_dir)
    images_out = os.path.join(output_dataset_dir, "All_Geotagged_Images")
    raw_folders = raw_guard.folders_of([m["path"] for m in matches])
    raw_guard.ensure_not_raw(images_out, raw_folders)
    raw_before = raw_guard.snapshot(raw_folders)
    os.makedirs(images_out, exist_ok=True)

    written: List[str] = []
    errors: List[dict] = []
    tagged_matches: List[dict] = []

    for m in matches:
        src = m["path"]
        if not os.path.isfile(src):
            errors.append({"path": src, "error": "source file missing"})
            continue
        name = m.get("name") or os.path.basename(src)
        dest = os.path.join(images_out, name)
        # Avoid clobbering if duplicate names
        if os.path.exists(dest) and os.path.abspath(dest) != os.path.abspath(src):
            stem, ext = os.path.splitext(name)
            n = 1
            while os.path.exists(dest):
                dest = os.path.join(images_out, f"{stem}_{n}{ext}")
                n += 1
            name = os.path.basename(dest)
        try:
            shutil.copy2(src, dest)
            write_exif_gps(
                dest,
                float(m["lat"]),
                float(m["lon"]),
                m.get("alt"),
                m.get("yaw"),
                m.get("pitch"),
                m.get("roll"),
            )
            row = dict(m)
            row["path"] = dest
            row["name"] = name
            tagged_matches.append(row)
            written.append(dest)
        except Exception as exc:  # noqa: BLE001
            errors.append({"path": src, "error": str(exc)})
            if os.path.isfile(dest):
                try:
                    os.remove(dest)
                except OSError:
                    pass

    geo_path = None
    if write_geotxt and tagged_matches:
        try:
            geo_path = write_geo_txt(output_dataset_dir, tagged_matches)
        except Exception as exc:  # noqa: BLE001
            errors.append({"path": output_dataset_dir, "error": f"geo.txt: {exc}"})

    raw_check = raw_guard.verify(raw_before)  # raises if a raw photo was moved or changed
    return {
        "raw_check": raw_check,
        "written": len(written),
        "paths": written,
        "errors": errors,
        "geo_txt": geo_path,
        "dataset_dir": output_dataset_dir,
        "images_dir": images_out,
        "project_path": os.path.dirname(output_dataset_dir),
        "dataset_name": os.path.basename(output_dataset_dir),
        "verification": verification,
    }


def _local_xy_m(lat, lon, lat0, lon0):
    """Metres east/north of (lat0, lon0). Flat-earth approximation -- accurate
    to well under a metre over a single survey site, which is all these checks
    need."""
    return (
        (lon - lon0) * 111320.0 * math.cos(math.radians(lat0)),
        (lat - lat0) * 111320.0,
    )


def _median(values):
    ordered = sorted(values)
    n = len(ordered)
    if not n:
        return 0.0
    mid = n // 2
    return ordered[mid] if n % 2 else (ordered[mid - 1] + ordered[mid]) / 2.0


def filter_capture_events(
    track: Sequence[TrackPoint],
    gap_factor: float = 10.0,
    min_gap_sec: float = 30.0,
    stationary_radius_m: float = 2.0,
    below_flight_m: float = 20.0,
) -> Tuple[List[TrackPoint], List[Dict]]:
    """Drop track points that are not camera captures taken during the flight.

    A PPK camera-event solution routinely carries triggers fired before the
    aircraft took off -- a shutter test on the ground, the camera cycling on
    the bench. They sit at a single spot, at ground level, separated from the
    flight by a long pause. Pairing images against the raw list without
    removing them shifts *every* image by however many extra events there are,
    which silently corrupts the entire georeferencing while still producing a
    plausible-looking result.

    Detection is entirely relative to the flight's own statistics -- its median
    trigger interval, its own height band, its own spread -- so nothing here is
    tuned to one dataset, site or aircraft.

    Returns (kept_points, dropped_info).
    """
    points = list(track)
    if len(points) < 3:
        return points, []

    gaps = [
        (points[i + 1].time_utc - points[i].time_utc).total_seconds()
        for i in range(len(points) - 1)
    ]
    median_gap = _median([g for g in gaps if g > 0]) or 0.0
    if median_gap <= 0:
        return points, []

    threshold = max(gap_factor * median_gap, min_gap_sec)
    bounds = [0] + [i + 1 for i, g in enumerate(gaps) if g > threshold] + [len(points)]
    segments = [(a, b) for a, b in zip(bounds[:-1], bounds[1:]) if b > a]
    if len(segments) < 2:
        return points, []

    main_a, main_b = max(segments, key=lambda s: s[1] - s[0])
    main_alt = _median([p.alt for p in points[main_a:main_b]])

    kept: List[TrackPoint] = []
    dropped: List[Dict] = []
    for a, b in segments:
        seg = points[a:b]
        lat0 = sum(p.lat for p in seg) / len(seg)
        lon0 = sum(p.lon for p in seg) / len(seg)
        spread = 0.0
        for p in seg:
            x, y = _local_xy_m(p.lat, p.lon, lat0, lon0)
            spread = max(spread, math.hypot(x, y))
        seg_alt = _median([p.alt for p in seg])

        is_main = (a, b) == (main_a, main_b)
        stationary = (not is_main) and len(seg) > 1 and spread < stationary_radius_m
        below_flight = (not is_main) and (main_alt - seg_alt) > below_flight_m

        if stationary or below_flight:
            reasons = []
            if stationary:
                reasons.append("stationary")
            if below_flight:
                reasons.append("below_flight_altitude")
            dropped.append(
                {
                    "first_index": a,
                    "last_index": b - 1,
                    "count": len(seg),
                    "median_altitude": round(seg_alt, 2),
                    "spread_m": round(spread, 2),
                    "flight_median_altitude": round(main_alt, 2),
                    "first_time": seg[0].time_utc.isoformat(sep=" "),
                    "reason": "+".join(reasons),
                }
            )
        else:
            kept.extend(seg)

    return (kept, dropped) if dropped else (points, [])


def verify_interval_match(
    image_times: Sequence[datetime],
    point_times: Sequence[datetime],
    min_correlation: float = 0.9,
    max_drift_sec: float = 5.0,
    max_interval_error_sec: float = 2.0,
) -> Dict:
    """Check that images were paired with the right positions.

    Camera clocks are frequently wrong -- unset, in local time, or drifting --
    so absolute agreement with GPS time proves nothing. What does hold, even
    with a badly wrong clock, is the *spacing* between consecutive shots: if
    image i and image i+1 are 3 seconds apart, their two positions must be
    about 3 seconds apart too. Comparing the two interval sequences therefore
    verifies the pairing itself without trusting the clock.

    A camera that writes whole-second timestamps quantises each interval by up
    to a second, which is why a per-interval tolerance is allowed while the
    accumulated drift across the whole flight must stay near zero.
    """
    n = min(len(image_times), len(point_times))
    result = {
        "checked_pairs": n,
        "correlation": None,
        "drift_sec": None,
        "max_interval_error_sec": None,
        "ok": False,
        "reason": "",
    }
    if n < 3:
        result["reason"] = "too few pairs to verify"
        return result

    img = [
        (image_times[i + 1] - image_times[i]).total_seconds() for i in range(n - 1)
    ]
    pos = [
        (point_times[i + 1] - point_times[i]).total_seconds() for i in range(n - 1)
    ]

    drift = sum(pos) - sum(img)
    max_err = max(abs(p - q) for p, q in zip(pos, img))

    mi = sum(img) / len(img)
    mp = sum(pos) / len(pos)
    vi = sum((v - mi) ** 2 for v in img)
    vp = sum((v - mp) ** 2 for v in pos)
    if vi > 0 and vp > 0:
        cov = sum((a - mp) * (b - mi) for a, b in zip(pos, img))
        corr = cov / math.sqrt(vi * vp)
        result["correlation"] = round(corr, 4)
        corr_ok = corr >= min_correlation
    else:
        # A perfectly constant capture interval has no variance to correlate;
        # drift and per-interval error still decide it.
        corr_ok = True

    result["drift_sec"] = round(drift, 3)
    result["max_interval_error_sec"] = round(max_err, 3)

    problems = []
    if not corr_ok:
        problems.append("interval pattern does not match (correlation %s)" % result["correlation"])
    if abs(drift) > max_drift_sec:
        problems.append("timing drifts by %.1fs across the flight" % drift)
    if max_err > max_interval_error_sec:
        problems.append("one interval is off by %.1fs" % max_err)

    result["ok"] = not problems
    result["reason"] = "; ".join(problems) if problems else "intervals agree"
    return result


def _best_order_offset(image_times, points, max_offset_candidates=200):
    """Pick where in the point list the images start.

    Used when filtering still leaves more positions than images (a trailing
    trigger after landing, a missed shot). Every viable starting offset is
    scored by how well the two interval sequences agree, so the alignment is
    chosen on evidence rather than assumed to be zero.
    """
    spare = len(points) - len(image_times)
    if spare <= 0:
        return 0, verify_interval_match(image_times, [p.time_utc for p in points])

    best_offset, best_check, best_key = 0, None, None
    for offset in range(0, min(spare, max_offset_candidates) + 1):
        window = [p.time_utc for p in points[offset : offset + len(image_times)]]
        check = verify_interval_match(image_times, window)
        key = (
            0 if check["ok"] else 1,
            check["max_interval_error_sec"] if check["max_interval_error_sec"] is not None else 1e9,
            abs(check["drift_sec"]) if check["drift_sec"] is not None else 1e9,
        )
        if best_key is None or key < best_key:
            best_offset, best_check, best_key = offset, check, key
        if check["ok"] and offset == 0:
            break
    return best_offset, best_check


def match_geotags_by_order(
    images: Sequence[ImageInfo],
    track: Sequence[TrackPoint],
    clicks: Sequence[ClickEvent],
) -> Dict:
    """Pair sorted images to sorted track points 1:1 (Euclid events.pos style).

    Two safeguards sit in front of the pairing, because a wrong pairing here is
    silent and ruins everything downstream:

    * non-capture triggers (pre-take-off, stationary, at ground level) are
      removed first, so extra events cannot shift every image along the list;
    * where positions still outnumber images, the starting offset is chosen by
      comparing the image and position interval patterns rather than assumed to
      be zero, and the resulting pairing is verified and reported.
    """
    usable = sorted(
        [im for im in images if im.datetime_utc is not None],
        key=lambda x: x.datetime_utc or datetime.min,
    )
    no_time = [im for im in images if im.datetime_utc is None]

    track, dropped_events = filter_capture_events(track)

    image_times = [im.datetime_utc for im in usable]
    offset, verification = _best_order_offset(image_times, track)
    if offset:
        track = list(track[offset:])

    n = min(len(usable), len(track))
    matched: List[MatchResult] = []
    for i in range(n):
        im = usable[i]
        p = track[i]
        click_idx = clicks[i].index if i < len(clicks) else i
        click_time = p.time_utc
        delta = abs((im.datetime_utc - p.time_utc).total_seconds()) if im.datetime_utc else 0.0
        click = clicks[i] if i < len(clicks) else None
        matched.append(
            MatchResult(
                path=im.path,
                name=im.name,
                click_index=click_idx,
                click_time=click_time.isoformat(sep=" "),
                image_time=im.datetime_utc.isoformat(sep=" ") if im.datetime_utc else "",
                delta_sec=delta,
                lat=p.lat,
                lon=p.lon,
                alt=p.alt,
                yaw=click.yaw if click else None,
                pitch=click.pitch if click else None,
                roll=click.roll if click else None,
            )
        )

    unmatched_images = [
        {
            "path": im.path,
            "name": im.name,
            "reason": "extra_image",
            "image_time": im.datetime_utc.isoformat(sep=" ") if im.datetime_utc else None,
            "nearest_delta_sec": None,
        }
        for im in usable[n:]
    ]
    for im in no_time:
        unmatched_images.append(
            {
                "path": im.path,
                "name": im.name,
                "reason": "no_datetime",
                "image_time": None,
                "nearest_delta_sec": None,
            }
        )

    orphan_clicks = []
    for i, p in enumerate(track[n:]):
        idx = n + i
        orphan_clicks.append(
            {
                "click_index": clicks[idx].index if idx < len(clicks) else idx,
                "image_number": clicks[idx].image_number if idx < len(clicks) else idx + 1,
                "click_time": p.time_utc.isoformat(sep=" "),
                "gps_time_raw": "",
                "has_gps": True,
                "lat": p.lat,
                "lon": p.lon,
                "alt": p.alt,
                "reason": "gps_without_image",
            }
        )
    # Also orphan clicks beyond track if any
    for click in clicks[max(n, len(track)) :]:
        orphan_clicks.append(
            {
                "click_index": click.index,
                "image_number": click.image_number,
                "click_time": click.time_utc.isoformat(sep=" "),
                "gps_time_raw": click.gps_time_raw,
                "has_gps": False,
                "lat": None,
                "lon": None,
                "alt": None,
                "reason": "gps_without_image",
            }
        )

    return {
        "matched": [
            {
                "path": m.path,
                "name": m.name,
                "click_index": m.click_index,
                "click_time": m.click_time,
                "image_time": m.image_time,
                "delta_sec": round(m.delta_sec, 3),
                "lat": m.lat,
                "lon": m.lon,
                "alt": m.alt,
                "yaw": m.yaw,
                "pitch": m.pitch,
                "roll": m.roll,
            }
            for m in matched
        ],
        "unmatched_images": unmatched_images,
        "orphan_clicks": orphan_clicks,
        "stats": {
            "images": len(images),
            "clicks": len(clicks),
            "track_points": len(track),
            "matched": len(matched),
            "unmatched_images": len(unmatched_images),
            "orphan_clicks": len(orphan_clicks),
            "dropped_events": len(dropped_events),
            "start_offset": offset,
        },
        "dropped_events": dropped_events,
        "verification": verification,
        "match_mode": "order",
    }


def merge_clicks_files(paths: Sequence[str]) -> Tuple[List[ClickEvent], Dict[str, str], List[str]]:
    """Load and merge multiple Euclid clicks.csv (sorted by GPS time).

    Each flight/log can restart ImageNumber at 1. Offset image numbers per file
    so a missing shutter event marks that image as unmatched instead of shifting
    every later image in sequential matching.
    """
    all_events: List[ClickEvent] = []
    meta: Dict[str, str] = {}
    used: List[str] = []
    image_offset = 0
    for path in paths:
        if not path or not os.path.isfile(path):
            continue
        ev, m = parse_clicks_csv(path)
        if not meta:
            meta = m
        max_number = 0
        for event in ev:
            if event.image_number is not None:
                event.image_number += image_offset
                max_number = max(max_number, event.image_number)
        all_events.extend(ev)
        used.append(os.path.abspath(path))
        if max_number > image_offset:
            image_offset = max_number
    all_events.sort(key=lambda e: e.time_utc)
    for i, e in enumerate(all_events):
        e.index = i
    return all_events, meta, used


def select_event_pos_files(pos_files: Sequence[str]) -> Tuple[List[str], List[str]]:
    """Split .pos inputs into the CAMERA-EVENT files and the flight paths.

    RTKLIB writes its solution to whatever output name it was given and, when
    the rover log carries camera-trigger records, writes the per-shutter
    positions beside it with "_events" appended to that name. Parallax3D asks
    rnx2rtkp for "<stem>.pos" in the trajectory/ folder (see gnss/drone_ppk.py),
    so what lands on disk is the standard PAIR:

        <stem>.pos                 the continuous trajectory, every epoch
        <stem>_events.pos          one row per photo

    (Older runs named the trajectory "<stem>_events.pos", giving
    "<stem>_events_events.pos" for photos; the structural test below handles
    both.)

    Both were being handed to merge_pos_files(), which time-sorts and then
    collapses points closer together than 0.05 s. At a 5 Hz trajectory rate
    that is every shutter row, so each camera position was replaced by
    whichever trajectory epoch happened to sit beside it -- the exact
    positions we need are destroyed by the merge, and the damage is invisible
    because a full track still comes out.

    So a trajectory is dropped from matching whenever its own event sidecar is
    available; the sidecar is used alone. Detection is structural (file X.pos
    is a trajectory if X_events.pos exists next to it), not based on names,
    sizes or row counts, so it holds for any dataset, camera or flight. A
    sidecar sitting on disk but missing from the caller's list is pulled in,
    and when no pair is found every input is kept exactly as before.
    """
    ordered: List[str] = []
    seen = set()
    for p in pos_files:
        if not p:
            continue
        absolute = os.path.abspath(p)
        key = os.path.normcase(absolute)
        if key not in seen:
            seen.add(key)
            ordered.append(absolute)

    def sidecar_of(path: str) -> str:
        return path[:-4] + "_events.pos" if path.lower().endswith(".pos") else ""

    # An event sidecar beside a given trajectory counts even if the caller
    # (the PPK step returns only the trajectory) never passed it in.
    for path in list(ordered):
        side = sidecar_of(path)
        if side and os.path.normcase(side) not in seen and os.path.isfile(side):
            seen.add(os.path.normcase(side))
            ordered.append(side)

    events: List[str] = []
    trajectories: List[str] = []
    for path in ordered:
        side = sidecar_of(path)
        if side and os.path.normcase(side) in seen:
            trajectories.append(path)
        else:
            events.append(path)

    # No pair anywhere -> nothing to choose between; behave exactly as before.
    if not trajectories:
        return ordered, []
    return events, trajectories


def merge_pos_files(paths: Sequence[str]) -> Tuple[List[TrackPoint], str]:
    """Merge multiple RTKLIB .pos tracks into one time-sorted track."""
    track: List[TrackPoint] = []
    used: List[str] = []
    for path in paths:
        if not path or not os.path.isfile(path):
            continue
        pts = parse_pos_file(path)
        if not pts:
            continue
        track.extend(pts)
        used.append(os.path.abspath(path))
    track.sort(key=lambda p: p.time_utc)
    dedup: List[TrackPoint] = []
    for p in track:
        if dedup and abs((dedup[-1].time_utc - p.time_utc).total_seconds()) < 0.05:
            dedup[-1] = p
        else:
            dedup.append(p)
    return dedup, "; ".join(used)


def _verify_matched_result(result: Dict) -> Dict:
    """Verify whatever pairing the matchers produced, whichever one ran.

    Every matcher records, per image, the time the photo was taken and the time
    of the position it was given. Those two sequences must advance in step; if
    they do not, the images have been paired with the wrong positions. Checking
    the final matched list -- rather than trusting each matcher -- means a bad
    pairing is caught no matter which path produced it, instead of travelling
    silently into the reconstruction.
    """
    matched = result.get("matched") or []
    image_times: List[datetime] = []
    point_times: List[datetime] = []
    for m in matched:
        try:
            it = datetime.fromisoformat(str(m.get("image_time") or "").strip())
            pt = datetime.fromisoformat(str(m.get("click_time") or "").strip())
        except (TypeError, ValueError):
            continue
        image_times.append(it)
        point_times.append(pt)

    check = verify_interval_match(image_times, point_times)
    check["matched_images"] = len(matched)
    if not check["ok"]:
        check["warning"] = (
            "Image-to-position matching could not be verified (%s). Processing "
            "with these geotags will produce wrong georeferencing -- check that "
            "the camera-event file belongs to this flight and this image set."
            % check["reason"]
        )
    return check


# --- Shots that should not go into the reconstruction ----------------------
#
# Drone cameras fire on the ground (power-on / test shots before take-off,
# after landing) and sometimes two or three times at one spot in the air
# (hover, a turn, a trigger glitch). Ground shots look at a different scene
# from a different height and confuse matching; repeats add nothing. A new
# user does not know to remove them, so the geotagger finds them itself:
#
#   ground     -- photo height within a few metres of take-off level (the
#                 lowest GNSS heights of the flight), on a flight that clearly
#                 climbs well above it;
#   duplicate  -- within 1 m horizontally and vertically of the previous kept
#                 photo, taken within a few seconds of it;
#   no_position-- no camera event and no PPK solution at its click time.
#
# Nothing is deleted: the project's COPY of each photo is moved to
# <dataset>/excluded_images/ with the reason (api/projects.exclude_images) and
# can be restored. The raw photos are never touched. If the rules would remove
# an unusually large share of a dataset, nothing is excluded automatically.

EXCLUDE_GROUND_MARGIN_M = 5.0
EXCLUDE_MIN_FLIGHT_HEIGHT_M = 15.0
EXCLUDE_DUPLICATE_RADIUS_M = 1.0
EXCLUDE_DUPLICATE_DZ_M = 1.0
EXCLUDE_DUPLICATE_MAX_GAP_SEC = 5.0
EXCLUDE_MAX_FRACTION = 0.30
EXCLUDE_MAX_NO_POSITION_FRACTION = 0.10


def suggest_shot_exclusions(result: Dict, height_track: Sequence[TrackPoint], image_count: int) -> Dict:
    matched = result.get("matched") or []
    unmatched = result.get("unmatched_images") or []
    report: Dict = {"items": [], "auto_exclude": False, "notes": [],
                    "ground_reference_m": None, "flight_height_m": None}
    items: List[Dict] = []

    alts = [float(m["alt"]) for m in matched if m.get("alt") is not None]
    heights = sorted(float(p.alt) for p in height_track) if height_track else sorted(alts)
    ground_paths = set()
    if alts and heights:
        # 2nd percentile, not the minimum: one bad epoch must not set the level.
        ground = heights[min(len(heights) - 1, int(0.02 * len(heights)))]
        flight = _median(alts)
        report["ground_reference_m"] = round(ground, 3)
        report["flight_height_m"] = round(flight, 3)
        climb = flight - ground
        if climb >= EXCLUDE_MIN_FLIGHT_HEIGHT_M:
            limit = ground + min(EXCLUDE_GROUND_MARGIN_M, 0.3 * climb)
            for m in matched:
                if m.get("alt") is not None and float(m["alt"]) < limit:
                    items.append({
                        "path": m["path"], "name": m.get("name") or os.path.basename(m["path"]),
                        "reason": "ground",
                        "detail": "taken %.1f m above take-off level (flight at %.0f m above it)"
                                  % (float(m["alt"]) - ground, climb),
                    })
                    ground_paths.add(m["path"])
        else:
            report["notes"].append(
                "Flight height could not be separated from take-off level (%.1f m apart); ground check skipped." % climb
            )

    def _t(m):
        try:
            return datetime.fromisoformat(str(m.get("click_time") or ""))
        except ValueError:
            return None

    airborne = [m for m in matched if m["path"] not in ground_paths and _t(m) is not None and m.get("alt") is not None]
    airborne.sort(key=_t)
    kept = None
    for m in airborne:
        if kept is not None:
            gap = abs((_t(m) - _t(kept)).total_seconds())
            de, dn = _local_xy_m(float(m["lat"]), float(m["lon"]), float(kept["lat"]), float(kept["lon"]))
            dz = abs(float(m["alt"]) - float(kept["alt"]))
            if (gap <= EXCLUDE_DUPLICATE_MAX_GAP_SEC and math.hypot(de, dn) <= EXCLUDE_DUPLICATE_RADIUS_M
                    and dz <= EXCLUDE_DUPLICATE_DZ_M):
                items.append({
                    "path": m["path"], "name": m.get("name") or os.path.basename(m["path"]),
                    "reason": "duplicate",
                    "detail": "%.2f m from %s, %.1f s later" % (math.hypot(de, dn), kept.get("name"), gap),
                })
                continue
        kept = m

    n = max(1, image_count or len(matched) + len(unmatched))

    # Photos without a position that were taken BEFORE the first geotagged photo
    # are the pre-take-off test shots (drone on the ground, no GNSS event yet).
    # Photos without a position after / between geotagged ones stay "missed".
    def _lead_key(x):
        t = x.get("image_time")
        return (0, str(t)) if t else (1, str(x.get("name") or os.path.basename(x.get("path", ""))).lower())

    first_matched = min((_lead_key(m) for m in matched), default=None)

    def _is_leading(u):
        if first_matched is None:
            return False
        k = _lead_key(u)
        return k[0] == first_matched[0] and k < first_matched

    def _is_ground(u):
        return u.get("reason") == "ground_test_shot" or _is_leading(u)

    no_position = [{
        "path": u["path"], "name": u.get("name") or os.path.basename(u["path"]),
        "reason": "ground" if _is_ground(u) else "no_position",
        "detail": ("ground test shot (click rate 0, before take-off): not tagged"
                   if u.get("reason") == "ground_test_shot"
                   else "ground test shot (taken before the first geotagged photo, before take-off): not tagged"
                   if _is_leading(u)
                   else "no camera event and no PPK solution at its click time"),
    } for u in unmatched]
    if no_position and len(no_position) / n <= EXCLUDE_MAX_NO_POSITION_FRACTION:
        items.extend(no_position)
    elif no_position:
        report["notes"].append(
            "%d of %d images have no position -- too many to set aside automatically; check the GNSS / click files."
            % (len(no_position), n)
        )

    report["items"] = items
    if not items:
        return report
    if len(items) / n > EXCLUDE_MAX_FRACTION:
        report["notes"].append(
            "The checks would set aside %d of %d images -- more than expected, so nothing is excluded "
            "automatically. Review the list." % (len(items), n)
        )
        return report
    report["auto_exclude"] = True
    return report


def _time_alignment_report(
    alignment: Dict, pos_files: Sequence[str], clicks: Sequence[ClickEvent], track_source: str, match_mode
) -> Dict:
    """Everything the geotagger decided about clocks, in one place: each
    position file's time system and its conversion to UTC, the click log's
    time system, the measured click-to-event offset and what it means."""
    report = dict(alignment or {})
    report.setdefault("warnings", [])
    report["reference_time"] = "UTC"
    files = []
    for path in pos_files:
        info = pos_time_info(path)
        if info:
            files.append(info)
    report["position_files"] = files
    if not files and track_source and track_source.lower().endswith(".ubx"):
        report["position_files"] = [
            {"path": track_source, "time_system": "UTC", "time_system_source": "u-blox NAV-PVT", "converted_to_utc_sec": 0.0}
        ]
    first = clicks[0].time_utc if clicks else None
    report["gps_minus_utc_sec"] = _ts.gps_minus_utc_seconds(first) if first else None
    report["click_log_time_system"] = "UTC"
    report["click_log_time_system_source"] = (
        "flight-log GPSTime column (Euclid/BFLog logs keep UTC); "
        + ("checked against the camera events" if report.get("event_pairing") else "not checked -- no camera events")
    )
    report["match_mode"] = match_mode
    return report


def preview_geotag(
    image_paths: Sequence[str],
    ubx_path: str,
    clicks_csv_path: str,
    time_offset_sec: float = 0.0,
    max_delta_sec: float = 2.0,
    pos_path: Optional[str] = None,
    clicks_csv_paths: Optional[Sequence[str]] = None,
    pos_paths: Optional[Sequence[str]] = None,
    ubx_paths: Optional[Sequence[str]] = None,
) -> Dict:
    """
    Preview geotag matches. Like standard tools: pass multiple clicks/UBX/pos to cover a full flight
    that was split across several GNSS logs.
    """
    images = scan_images(image_paths)

    click_files = [p for p in (clicks_csv_paths or []) if p]
    if clicks_csv_path and clicks_csv_path not in click_files:
        click_files.insert(0, clicks_csv_path)
    if not click_files:
        raise ValueError("No click events CSV provided.")

    clicks, meta, click_used = merge_clicks_files(click_files)
    if not clicks:
        raise ValueError("No click events found in CSV. Expected Euclid-style .clicks.csv")

    pos_files = [p for p in (pos_paths or []) if p]
    if pos_path and pos_path not in pos_files:
        pos_files.insert(0, pos_path)

    # Auto-collect .pos for each UBX (stem-matched only)
    ubxs = [p for p in (ubx_paths or []) if p]
    if ubx_path and ubx_path not in ubxs:
        ubxs.insert(0, ubx_path)
    for u in ubxs:
        auto = find_pos_beside(u)
        if auto and auto not in pos_files:
            pos_files.append(auto)

    # Keep the per-shutter event file and leave the flight path out of the
    # matching track -- merging the two destroys the camera positions.
    pos_files, trajectory_files = select_event_pos_files(pos_files)

    track: List[TrackPoint] = []
    track_source = ""
    if pos_files:
        track, track_source = merge_pos_files(pos_files)
    if not track and ubx_path:
        track, track_source = load_track(ubx_path, pos_path=None)
    # The continuous flight path beside the event files: positions for any
    # shot the receiver logged no camera event for.
    trajectory_track: List[TrackPoint] = []
    if trajectory_files:
        trajectory_track, _ = merge_pos_files(trajectory_files)

    if not track:
        raise ValueError(
            "No GPS positions found. Need PPK .pos for every UBX log (standard tools do the same). "
            f"UBX logs: {len(ubxs)}, clicks files: {len(click_used)}. "
            "Re-run Drone step 3 (PPK) for each UBX, or use Match which auto-PPKs missing logs."
        )

    # Prefer click-driven matching for PPK tracks (standard): ignore bad EXIF times.
    n_track, n_click = len(track), len(clicks)
    continuous_ppk = n_track > max(n_click * 3, n_click + 10)
    clicks_alignment: Optional[Dict] = None

    # Same pairing algorithm as the Ideaforge Q6 window (geotag/ideaforge_match.py): photos <-> clicks
    # <-> camera events, missing events estimated, ground test shots left untagged. Used whenever the
    # click log is a BFLog file and the track holds per-shutter camera events; any other input (or any
    # failure) keeps the generic matching below, exactly as before.
    result = None
    if not continuous_ppk and track and len(click_used) == 1 and images:
        try:
            from geotag.ideaforge_match import match_geotags_ideaforge

            result = match_geotags_ideaforge(images, click_used[0], track, trajectory_files)
            if result["stats"]["matched"] == 0:
                result = None
        except Exception as exc:  # noqa: BLE001 -- the generic matcher below still runs
            print("[geotag] Ideaforge matching not used: %s" % exc)
            result = None
    if result is not None:
        clicks_alignment = result.get("time_alignment")
    elif continuous_ppk or pos_files or (track_source and ".pos" in track_source.lower()):
        result = match_geotags_by_clicks(
            images, clicks, track, trajectory=trajectory_track, event_track=not continuous_ppk
        )
        clicks_alignment = result.get("time_alignment")
        if result["stats"]["matched"] == 0:
            result = match_geotags(images, clicks, track, time_offset_sec, max_delta_sec)
        # A per-shutter track carries one row per photo, so the images can also
        # be paired positionally -- and unlike click matching that pairing can
        # be checked, by comparing capture intervals against position
        # intervals. Click matching depends on the clicks file and the camera
        # clock agreeing with the receiver; when either is off it places some
        # images and silently leaves the rest, which is how a run ends up
        # half-georeferenced. So when images are left unplaced on an
        # event-rate track, the positional pairing is tried as well and is
        # adopted ONLY if it verifies and places more images. An unverified
        # alternative is never swapped in.
        current_check = _verify_matched_result(result)
        if (
            not continuous_ppk
            and images
            and (
                result["stats"]["matched"] < len(images)
                or not current_check.get("ok")
            )
        ):
            fallback = match_geotags_by_order(images, track, clicks)
            fallback_ok = (fallback.get("verification") or {}).get("ok")
            if fallback_ok and fallback["stats"]["matched"] >= result["stats"]["matched"]:
                result = fallback
            else:
                result["verification"] = current_check
    else:
        use_order = n_click > 0 and n_track > 0 and n_track <= max(n_click * 3, n_click + 10)
        if use_order:
            result = match_geotags_by_order(images, track, clicks)
        else:
            result = match_geotags(images, clicks, track, time_offset_sec, max_delta_sec)
            if result["stats"]["matched"] == 0 and len(track) > 0 and len(images) > 0:
                result = match_geotags_by_clicks(images, clicks, track, trajectory=trajectory_track)

    result["verification"] = _verify_matched_result(result)
    result["exclusions"] = suggest_shot_exclusions(result, trajectory_track or track, len(images))
    result["time_alignment"] = _time_alignment_report(
        result.get("time_alignment") or clicks_alignment or {},
        list(pos_files) + list(trajectory_files),
        clicks,
        track_source,
        result.get("match_mode"),
    )

    result["meta"] = meta
    result["ubx_path"] = ubx_path
    result["ubx_paths"] = ubxs
    result["clicks_csv_path"] = click_used[0] if click_used else clicks_csv_path
    result["clicks_csv_paths"] = click_used
    result["pos_paths"] = pos_files
    result["pos_paths_trajectory"] = trajectory_files
    result["track_source"] = track_source
    return result
