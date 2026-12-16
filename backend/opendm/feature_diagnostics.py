# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
import csv
import glob
import json
import os
from statistics import mean, median

from opendm import log
from opendm import system
from opendm.jsonutil import json_default, make_json_safe


CSV_COLUMNS = [
    "image_name",
    "width",
    "height",
    "megapixels",
    "feature_type",
    "feature_scale",
    "raw_features_detected",
    "selected_features",
    "target_features",
    "feature_density_per_mp",
    "coverage_percentage",
    "min_tile_features",
    "mean_tile_features",
    "max_tile_features",
    "tile_detection_enabled",
    "tile_detector",
    "tile_grid_cols",
    "tile_grid_rows",
    "tile_overlap",
    "tile_total_candidates",
    "tile_after_dedupe",
    "tile_final_used",
    "tile_candidates_per_tile",
    "tile_final_per_tile",
    "difficult_region_processing_enabled",
    "difficult_region_processing_triggered",
    "difficult_regions_triggered",
    "difficult_region_tiles",
    "difficult_region_original_keypoints",
    "difficult_region_additional_keypoints",
    "difficult_region_duplicate_keypoints_removed",
    "difficult_region_final_keypoints",
    "sift_octave_layers",
    "sift_sigma",
    "sift_octave_distribution",
    "sift_layer_distribution",
    "sift_size_distribution",
    "sift_duplicate_keypoints_removed",
    "sift_detection_time_seconds",
    "extraction_status",
]


def _safe_report(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception as e:
        log.ODM_WARNING("Cannot read feature report %s: %s" % (path, str(e)))
        return None


def _stats(values):
    values = [float(v) for v in values if v is not None]
    if not values:
        return {"min": 0, "max": 0, "mean": 0, "median": 0}
    return {
        "min": min(values),
        "max": max(values),
        "mean": round(mean(values), 3),
        "median": round(median(values), 3),
    }


def _distribution_totals(rows, key):
    totals = {}
    for row in rows:
        try:
            values = json.loads(row.get(key, "{}") or "{}")
        except Exception:
            values = {}
        for bucket, count in values.items():
            totals[str(bucket)] = totals.get(str(bucket), 0) + int(count or 0)
    return dict(sorted(totals.items(), key=lambda item: item[0]))


def export_feature_diagnostics(opensfm_project_path):
    reports_dir = os.path.join(opensfm_project_path, "reports", "features")
    stats_dir = os.path.join(opensfm_project_path, "stats")
    system.mkdir_p(stats_dir)
    details_path = os.path.join(stats_dir, "feature_details.csv")
    summary_path = os.path.join(stats_dir, "feature_summary.json")

    rows = []
    for report_path in sorted(glob.glob(os.path.join(reports_dir, "*.json"))):
        report = _safe_report(report_path)
        if not report:
            continue
        row = {
            "image_name": report.get("image", os.path.splitext(os.path.basename(report_path))[0]),
            "width": report.get("width", 0),
            "height": report.get("height", 0),
            "megapixels": report.get("megapixels", 0),
            "feature_type": report.get("feature_type", ""),
            "feature_scale": report.get("feature_scale", ""),
            "raw_features_detected": report.get("raw_features_detected", report.get("num_features", 0)),
            "selected_features": report.get("selected_features", report.get("num_features", 0)),
            "target_features": report.get("target_features", 0),
            "feature_density_per_mp": report.get("feature_density_per_mp", 0),
            "coverage_percentage": report.get("coverage_percentage", 0),
            "min_tile_features": report.get("min_tile_features", 0),
            "mean_tile_features": report.get("mean_tile_features", 0),
            "max_tile_features": report.get("max_tile_features", 0),
            "tile_detection_enabled": report.get("tile_detection_enabled", False),
            "tile_detector": report.get("tile_detector", ""),
            "tile_grid_cols": report.get("tile_grid_cols", 0),
            "tile_grid_rows": report.get("tile_grid_rows", 0),
            "tile_overlap": report.get("tile_overlap", 0),
            "tile_total_candidates": report.get("tile_total_candidates", 0),
            "tile_after_dedupe": report.get("tile_after_dedupe", 0),
            "tile_final_used": report.get("tile_final_used", 0),
            "tile_candidates_per_tile": json.dumps(report.get("tile_candidates_per_tile", [])),
            "tile_final_per_tile": json.dumps(report.get("tile_final_per_tile", [])),
            "difficult_region_processing_enabled": report.get("difficult_region_processing_enabled", False),
            "difficult_region_processing_triggered": report.get("difficult_region_processing_triggered", False),
            "difficult_regions_triggered": report.get("difficult_regions_triggered", 0),
            "difficult_region_tiles": json.dumps(report.get("difficult_region_tiles", [])),
            "difficult_region_original_keypoints": report.get("difficult_region_original_keypoints", 0),
            "difficult_region_additional_keypoints": report.get("difficult_region_additional_keypoints", 0),
            "difficult_region_duplicate_keypoints_removed": report.get("difficult_region_duplicate_keypoints_removed", 0),
            "difficult_region_final_keypoints": report.get("difficult_region_final_keypoints", 0),
            "sift_octave_layers": report.get("sift_octave_layers", 0),
            "sift_sigma": report.get("sift_sigma", 0),
            "sift_octave_distribution": json.dumps(report.get("sift_octave_distribution", {})),
            "sift_layer_distribution": json.dumps(report.get("sift_layer_distribution", {})),
            "sift_size_distribution": json.dumps(report.get("sift_size_distribution", {})),
            "sift_duplicate_keypoints_removed": report.get("sift_duplicate_keypoints_removed", 0),
            "sift_detection_time_seconds": report.get("sift_detection_time_seconds", 0),
            "extraction_status": report.get("extraction_status", "UNKNOWN"),
        }
        rows.append(row)

    if not rows and os.path.isfile(summary_path):
        try:
            with open(summary_path, "r", encoding="utf-8") as f:
                earlier = json.load(f)
        except Exception:
            earlier = {}
        if earlier.get("total_images"):
            log.ODM_INFO("No per-image feature reports in this run; keeping the earlier feature diagnostics.")
            return earlier

    with open(details_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)

    selected = [r["selected_features"] for r in rows]
    raw = [r["raw_features_detected"] for r in rows]
    reconstructed = selected
    summary = {
        "total_images": len(rows),
        "feature_type": rows[0]["feature_type"] if rows else "",
        "feature_scale": rows[0]["feature_scale"] if rows else "",
        "target_features": rows[0]["target_features"] if rows else 0,
        "feature_density_per_mp": rows[0]["feature_density_per_mp"] if rows else 0,
        "detected_features": _stats(selected),
        "raw_detected_features": _stats(raw),
        "reconstructed_features": _stats(reconstructed),
        "coverage_percentage": _stats([r["coverage_percentage"] for r in rows]),
        "tile_detection_enabled": bool(rows[0]["tile_detection_enabled"]) if rows else False,
        "tile_grid": {
            "cols": rows[0]["tile_grid_cols"] if rows else 0,
            "rows": rows[0]["tile_grid_rows"] if rows else 0,
            "overlap": rows[0]["tile_overlap"] if rows else 0,
        },
        "tile_total_candidates": _stats([r["tile_total_candidates"] for r in rows]),
        "tile_after_dedupe": _stats([r["tile_after_dedupe"] for r in rows]),
        "tile_final_used": _stats([r["tile_final_used"] for r in rows]),
        "difficult_region_processing_enabled": bool(rows[0]["difficult_region_processing_enabled"]) if rows else False,
        "difficult_region_triggered_images": [
            r["image_name"] for r in rows if r["difficult_region_processing_triggered"]
        ],
        "difficult_regions_triggered": _stats([r["difficult_regions_triggered"] for r in rows]),
        "difficult_region_additional_keypoints": _stats([
            r["difficult_region_additional_keypoints"] for r in rows
        ]),
        "difficult_region_duplicate_keypoints_removed": _stats([
            r["difficult_region_duplicate_keypoints_removed"] for r in rows
        ]),
        "sift_octave_layers": rows[0]["sift_octave_layers"] if rows else 0,
        "sift_sigma": rows[0]["sift_sigma"] if rows else 0,
        "sift_duplicate_keypoints_removed": _stats([
            r["sift_duplicate_keypoints_removed"] for r in rows
        ]),
        "sift_detection_time_seconds": _stats([
            r["sift_detection_time_seconds"] for r in rows
        ]),
        "sift_octave_distribution": _distribution_totals(
            rows, "sift_octave_distribution"
        ),
        "sift_layer_distribution": _distribution_totals(
            rows, "sift_layer_distribution"
        ),
        "sift_size_distribution": _distribution_totals(rows, "sift_size_distribution"),
        "low_feature_images": [r["image_name"] for r in rows if r["extraction_status"] == "LOW_FEATURES"],
    }

    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(make_json_safe(summary), f, indent=2, default=json_default)

    log.ODM_INFO("Feature diagnostics: mean %s, median %s selected features/image" % (
        summary["detected_features"]["mean"],
        summary["detected_features"]["median"],
    ))
    if summary["difficult_region_processing_enabled"]:
        log.ODM_INFO(
            "Difficult-region feature support: triggered on %s/%s images, mean additional %.3f keypoints/image"
            % (
                len(summary["difficult_region_triggered_images"]),
                summary["total_images"],
                summary["difficult_region_additional_keypoints"]["mean"],
            )
        )
    log.ODM_INFO("Wrote %s" % summary_path)
    log.ODM_INFO("Wrote %s" % details_path)
    return summary
