# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Per-image metadata decisions for Stage 1 (images & metadata).

Writes metadata_summary.json (+ image_metadata.csv) next to
timestamp_summary.json so a wrong metadata prior -- a focal length
computed from the rounded 35mm-equivalent instead of the sensor, an
image with no GPS accuracy tag silently getting the default sigma, an
oblique flight that looks nadir because there is no gimbal telemetry --
is visible before it costs anything in a later stage.

This module is read-only: it never touches EXIF/XMP and never changes
processing behaviour. It only reads back what opendm.photo.ODM_Photo
already parsed/decided for each image.
"""
import csv
import os

from opendm.jsonutil import make_json_safe, json_default


def _safe_json_dump(obj, path):
    import json
    with open(path, "w", encoding="utf-8") as f:
        json.dump(make_json_safe(obj), f, indent=2, default=json_default)


def _orientation_label(photo):
    classify = getattr(photo, "classify_orientation", None)
    if classify is None:
        return "unknown", "no_pose_metadata"
    try:
        return classify()
    except Exception:
        return "unknown", "classification_error"


def _gps_source(photo):
    source = getattr(photo, "gps_accuracy_source", None)
    if source:
        return source
    get_dop = getattr(photo, "get_gps_dop", None)
    if get_dop is not None:
        try:
            if get_dop() is None:
                return "default_fallback"
        except Exception:
            pass
    return "unknown"


IMAGE_ROW_FIELDS = [
    "image_name", "camera_make", "camera_model", "width", "height",
    "focal_ratio", "focal_ratio_source", "gps_xy_stddev_m", "gps_z_stddev_m",
    "gps_accuracy_source", "orientation_class", "orientation_basis",
    "is_portrait", "has_pose",
]


def export_metadata_summary(photos, stats_dir):
    os.makedirs(stats_dir, exist_ok=True)
    rows = []
    orientation_counts = {}
    focal_source_counts = {}
    gps_source_counts = {}
    portrait_count = 0

    for photo in sorted(photos, key=lambda p: getattr(p, "filename", "")):
        orientation, orientation_basis = _orientation_label(photo)
        focal_source = getattr(photo, "focal_ratio_source", None) or "unknown"
        gps_source = _gps_source(photo)
        is_portrait = bool(getattr(photo, "is_portrait", lambda: False)())
        has_pose = bool(getattr(photo, "has_ypr", lambda: False)())

        orientation_counts[orientation] = orientation_counts.get(orientation, 0) + 1
        focal_source_counts[focal_source] = focal_source_counts.get(focal_source, 0) + 1
        gps_source_counts[gps_source] = gps_source_counts.get(gps_source, 0) + 1
        if is_portrait:
            portrait_count += 1

        rows.append({
            "image_name": getattr(photo, "filename", ""),
            "camera_make": getattr(photo, "camera_make", ""),
            "camera_model": getattr(photo, "camera_model", ""),
            "width": getattr(photo, "width", None),
            "height": getattr(photo, "height", None),
            "focal_ratio": getattr(photo, "focal_ratio", None),
            "focal_ratio_source": focal_source,
            "gps_xy_stddev_m": getattr(photo, "gps_xy_stddev", None),
            "gps_z_stddev_m": getattr(photo, "gps_z_stddev", None),
            "gps_accuracy_source": gps_source,
            "orientation_class": orientation,
            "orientation_basis": orientation_basis,
            "is_portrait": is_portrait,
            "has_pose": has_pose,
        })

    summary = {
        "total_images": len(photos),
        "focal_ratio_sources": focal_source_counts,
        "gps_accuracy_sources": gps_source_counts,
        "orientation_classes": orientation_counts,
        "portrait_image_count": portrait_count,
        "images_without_pose_metadata": orientation_counts.get("unknown", 0),
        "note": (
            "orientation_class only uses gimbal/XMP yaw-pitch-roll tags when "
            "present. A dataset flown obliquely with a camera that writes no "
            "pose telemetry (most compact cameras on a manual orbit) will show "
            "'unknown' here even though the flight was oblique -- that is a "
            "known limitation of a pre-reconstruction check, not a bug. "
            "opendm/footprint_boundary.py's off-nadir check, computed from the "
            "solved camera poses after Stage 2-3, is the authoritative answer "
            "once a sparse reconstruction exists."
        ),
    }

    _safe_json_dump(summary, os.path.join(stats_dir, "metadata_summary.json"))

    with open(os.path.join(stats_dir, "image_metadata.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=IMAGE_ROW_FIELDS)
        writer.writeheader()
        writer.writerows(rows)
