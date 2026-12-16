# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Robust read-only image timestamp parsing and diagnostics helpers."""

from __future__ import annotations

import csv
import json
import os
import re
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from opendm.jsonutil import json_default, make_json_safe


PLACEHOLDER_YEARS = {0, 1900, 1970, 1980, 2000, 2014}
TIMESTAMP_GAP_WARNING_SECONDS = 300.0


@dataclass
class ParsedTimestamp:
    selected: Optional[datetime] = None
    selected_utc: Optional[datetime] = None
    source: str = ""
    status: str = "MISSING"
    timezone_known: bool = False
    timezone_unknown: bool = True
    warnings: List[str] = field(default_factory=list)
    raw: Dict[str, str] = field(default_factory=dict)

    def to_json(self) -> Dict[str, Any]:
        return {
            "selected_capture_time": self.selected.isoformat() if self.selected else None,
            "selected_capture_time_utc": self.selected_utc.isoformat() if self.selected_utc else None,
            "timestamp_source": self.source,
            "timestamp_status": self.status,
            "timezone_known": self.timezone_known,
            "timezone_unknown": self.timezone_unknown,
            "warnings": list(self.warnings or []),
            "raw": dict(self.raw or {}),
            "selected": self.selected.isoformat() if self.selected else None,
            "selected_utc": self.selected_utc.isoformat() if self.selected_utc else None,
            "source": self.source,
            "status": self.status,
            "fallback_used": self.status == "FALLBACK",
            "ordering_method": "capture_time" if self.selected_utc else "filename",
        }


def _tag_value(tags: Dict[str, Any], key: str) -> str:
    tag = tags.get(key)
    if tag is None:
        return ""
    value = getattr(tag, "values", tag)
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="ignore").strip("\x00 ")
    if isinstance(value, (list, tuple)):
        if len(value) == 1:
            return str(value[0]).strip("\x00 ")
        return " ".join(str(v) for v in value).strip("\x00 ")
    return str(value).strip("\x00 ")


def _clean_subsec(value: str) -> str:
    digits = re.sub(r"\D", "", str(value or ""))
    return digits[:6]


def _normalize_datetime_text(value: str, subsec: str = "", offset: str = "") -> str:
    text = str(value or "").strip().strip("\x00")
    if not text:
        return ""
    text = text.replace("T", " ")
    if re.match(r"^\d{4}:\d{2}:\d{2}", text):
        text = text[:4] + "-" + text[5:7] + "-" + text[8:]
    if subsec and "." not in text:
        text = f"{text}.{_clean_subsec(subsec)}"
    if offset and not re.search(r"(Z|[+-]\d{2}:?\d{2})$", text):
        text = f"{text}{offset}"
    return text


def _parse_datetime_text(value: str, subsec: str = "", offset: str = "") -> Tuple[Optional[datetime], bool]:
    text = _normalize_datetime_text(value, subsec, offset)
    if not text:
        return None, False

    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    text = re.sub(r"([+-]\d{2})(\d{2})$", r"\1:\2", text)

    for fmt in (
        "%Y-%m-%d %H:%M:%S.%f%z",
        "%Y-%m-%d %H:%M:%S%z",
        "%Y-%m-%d %H:%M:%S.%f",
        "%Y-%m-%d %H:%M:%S",
    ):
        try:
            dt = datetime.strptime(text, fmt)
            return dt, dt.tzinfo is not None
        except ValueError:
            continue
    try:
        dt = datetime.fromisoformat(text)
        return dt, dt.tzinfo is not None
    except ValueError:
        return None, False


def _is_placeholder(dt: datetime) -> bool:
    return dt.year in PLACEHOLDER_YEARS or dt.year < 1990


def _with_utc(dt: datetime) -> Tuple[datetime, bool]:
    if dt.tzinfo is None:
        return dt.replace(tzinfo=timezone.utc), False
    return dt.astimezone(timezone.utc), True


def parse_exifread_timestamp(tags: Dict[str, Any], file_mtime: Optional[float] = None) -> ParsedTimestamp:
    """Parse capture time from exifread tags without modifying the source image."""
    candidates = [
        ("EXIF DateTimeOriginal", "EXIF SubSecTimeOriginal", "EXIF OffsetTimeOriginal", "EXIF DateTimeOriginal"),
        ("EXIF DateTimeOriginal", "EXIF SubSecTime", "EXIF OffsetTime", "EXIF DateTimeOriginal"),
        ("EXIF CreateDate", "EXIF SubSecCreateDate", "EXIF OffsetTimeOriginal", "EXIF CreateDate"),
        ("EXIF DateTimeDigitized", "EXIF SubSecTimeDigitized", "EXIF OffsetTimeDigitized", "EXIF DateTimeDigitized"),
        ("Image DateTime", "Image SubSecTime", "Image OffsetTime", "Image DateTime"),
        ("XMP CreateDate", "", "", "XMP CreateDate"),
        ("Image XMP", "", "", "XMP CreateDate"),
    ]
    raw = {
        "exif_datetime_original": _tag_value(tags, "EXIF DateTimeOriginal"),
        "subsec_datetime_original": _tag_value(tags, "EXIF SubSecTimeOriginal") or _tag_value(tags, "EXIF SubSecTime"),
        "xmp_create_date": _tag_value(tags, "XMP CreateDate"),
    }
    result = ParsedTimestamp(raw=raw)

    for dt_key, subsec_key, offset_key, source in candidates:
        value = _tag_value(tags, dt_key)
        if dt_key == "Image XMP":
            match = re.search(r"<(?:[^:>]+:)?CreateDate>([^<]+)</", value)
            if not match:
                match = re.search(r"(?:xmp:)?CreateDate=[\"']([^\"']+)[\"']", value)
            value = match.group(1) if match else ""
        dt, timezone_known = _parse_datetime_text(
            value,
            _tag_value(tags, subsec_key) if subsec_key else "",
            _tag_value(tags, offset_key) if offset_key else "",
        )
        if not dt:
            continue
        selected_utc, known = _with_utc(dt)
        warnings: List[str] = []
        status = "VALID"
        if not known:
            warnings.append("TIMESTAMP_TIMEZONE_UNKNOWN")
        if _is_placeholder(dt):
            warnings.append("EXIF_TIMESTAMP_PLACEHOLDER")
            status = "PLACEHOLDER"
        return ParsedTimestamp(
            selected=dt,
            selected_utc=selected_utc,
            source=source,
            status=status,
            timezone_known=known,
            timezone_unknown=not known,
            warnings=warnings,
            raw=raw,
        )

    if file_mtime:
        dt = datetime.fromtimestamp(file_mtime)
        selected_utc = datetime.fromtimestamp(file_mtime, timezone.utc)
        return ParsedTimestamp(
            selected=dt,
            selected_utc=selected_utc,
            source="FILE_MODIFIED_TIME",
            status="FALLBACK",
            timezone_known=False,
            timezone_unknown=True,
            warnings=["EXIF_TIMESTAMP_MISSING", "TIMESTAMP_TIMEZONE_UNKNOWN"],
            raw=raw,
        )
    result.warnings.append("EXIF_TIMESTAMP_MISSING")
    return result


def parse_piexif_timestamp(exif: Dict[int, Any], zeroth: Dict[int, Any], path: str = "") -> ParsedTimestamp:
    """Parse capture time from piexif dictionaries."""
    try:
        import piexif
    except ImportError:
        return ParsedTimestamp(status="MISSING", warnings=["EXIF_TIMESTAMP_MISSING"])

    tags: Dict[str, Any] = {}

    def put(name: str, value: Any) -> None:
        if value is not None:
            tags[name] = value

    put("EXIF DateTimeOriginal", exif.get(piexif.ExifIFD.DateTimeOriginal))
    put("EXIF DateTimeDigitized", exif.get(piexif.ExifIFD.DateTimeDigitized))
    put("Image DateTime", zeroth.get(piexif.ImageIFD.DateTime))
    put("EXIF SubSecTimeOriginal", exif.get(getattr(piexif.ExifIFD, "SubSecTimeOriginal", 37521), None))
    put("EXIF SubSecTimeDigitized", exif.get(getattr(piexif.ExifIFD, "SubSecTimeDigitized", 37522), None))
    put("EXIF SubSecTime", exif.get(piexif.ExifIFD.SubSecTime))
    put("EXIF OffsetTimeOriginal", exif.get(getattr(piexif.ExifIFD, "OffsetTimeOriginal", 36881), None))
    put("EXIF OffsetTimeDigitized", exif.get(getattr(piexif.ExifIFD, "OffsetTimeDigitized", 36882), None))
    put("EXIF OffsetTime", exif.get(getattr(piexif.ExifIFD, "OffsetTime", 36880), None))
    file_mtime = os.path.getmtime(path) if path and os.path.exists(path) else None
    return parse_exifread_timestamp(tags, file_mtime=file_mtime)


def timestamp_to_unix_seconds(parsed: ParsedTimestamp) -> Optional[float]:
    if not parsed.selected_utc:
        return None
    return parsed.selected_utc.timestamp()


def _iso(dt: Optional[datetime]) -> str:
    if dt is None:
        return ""
    return dt.isoformat(sep=" ")


def export_timestamp_diagnostics(photos: Sequence[Any], stats_dir: str) -> None:
    os.makedirs(stats_dir, exist_ok=True)
    rows: List[Dict[str, Any]] = []
    warnings: List[str] = []
    valid_times: List[Tuple[str, datetime]] = []
    source_counts: Dict[str, int] = {}

    by_filename = sorted(photos, key=lambda p: getattr(p, "filename", ""))
    previous_time: Optional[datetime] = None
    seen: Dict[str, int] = {}
    out_of_order = 0
    duplicates = 0

    for photo in by_filename:
        parsed = getattr(photo, "timestamp_info", None)
        if parsed is None:
            parsed = ParsedTimestamp()
        selected_utc = parsed.selected_utc
        row_warnings = list(parsed.warnings)
        if selected_utc is not None:
            valid_times.append((getattr(photo, "filename", ""), selected_utc))
            if previous_time is not None and selected_utc < previous_time:
                row_warnings.append("TIMESTAMP_OUT_OF_ORDER")
                out_of_order += 1
            previous_time = selected_utc
            key = selected_utc.isoformat()
            seen[key] = seen.get(key, 0) + 1
            if seen[key] == 2:
                duplicates += 1
        source_counts[parsed.source or "NONE"] = source_counts.get(parsed.source or "NONE", 0) + 1
        warnings.extend(row_warnings)
        rows.append(
            {
                "image_name": getattr(photo, "filename", ""),
                "exif_datetime_original": parsed.raw.get("exif_datetime_original", ""),
                "subsec_datetime_original": parsed.raw.get("subsec_datetime_original", ""),
                "xmp_create_date": parsed.raw.get("xmp_create_date", ""),
                "file_modified_time": _iso(datetime.fromtimestamp(os.path.getmtime(photo.path_file))) if hasattr(photo, "path_file") and os.path.exists(photo.path_file) else "",
                "selected_capture_time": _iso(parsed.selected),
                "selected_capture_time_utc": _iso(selected_utc),
                "timezone_known": parsed.timezone_known,
                "timestamp_source": parsed.source,
                "timestamp_status": parsed.status,
                "gps_event_time": "",
                "gps_event_delta_seconds": "",
                "warning": ";".join(sorted(set(row_warnings))),
            }
        )

    first_time = min((t for _, t in valid_times), default=None)
    last_time = max((t for _, t in valid_times), default=None)
    summary = {
        "total_images": len(photos),
        "valid_exif_timestamps": sum(1 for row in rows if row["timestamp_status"] == "VALID"),
        "missing_timestamps": sum(1 for row in rows if row["timestamp_status"] == "MISSING"),
        "placeholder_timestamps": sum(1 for row in rows if row["timestamp_status"] == "PLACEHOLDER"),
        "timezone_known_count": sum(1 for row in rows if row["timezone_known"]),
        "timezone_unknown_count": sum(1 for row in rows if not row["timezone_known"]),
        "first_capture_time": _iso(first_time),
        "last_capture_time": _iso(last_time),
        "capture_duration_seconds": (last_time - first_time).total_seconds() if first_time and last_time else None,
        "out_of_order_count": out_of_order,
        "duplicate_timestamp_count": duplicates,
        "gps_event_match_count": 0,
        "gps_event_mismatch_count": 0,
        "timestamp_sources": source_counts,
        "warnings": sorted(set(warnings)),
    }

    with open(os.path.join(stats_dir, "timestamp_summary.json"), "w", encoding="utf-8") as f:
        json.dump(make_json_safe(summary), f, indent=2, default=json_default)
    with open(os.path.join(stats_dir, "image_timestamps.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else [
            "image_name", "exif_datetime_original", "subsec_datetime_original", "xmp_create_date",
            "file_modified_time", "selected_capture_time", "selected_capture_time_utc",
            "timezone_known", "timestamp_source", "timestamp_status", "gps_event_time",
            "gps_event_delta_seconds", "warning",
        ])
        writer.writeheader()
        writer.writerows(rows)
