# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
import csv
import json
import os
import shutil
from collections import Counter
from statistics import mean

from opendm import log
from opendm import system
from opendm.jsonutil import json_default, make_json_safe


PAIR_COLUMNS = [
    "image_a",
    "image_b",
    "matching_backend",
    "raw_matches",
    "raw_flann_matches",
    "ratio_test_matches",
    "ransac_inliers",
    "verified_matches",
    "rejected_outliers",
    "inlier_ratio",
    "geometric_error",
    "geometric_error_max",
    "spatial_coverage",
    "spatial_cells",
    "spatial_check_passed",
    "geometric_model",
    "recovery_used",
    "pair_status",
]

RECOVERY_COLUMNS = [
    "image_name",
    "candidate_pair",
    "reason_for_recovery",
    "backend_used",
    "verified_matches",
    "success",
    "status",
]


def _read_json(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return None


def _read_config(path):
    config_path = os.path.join(path, "config.yaml")
    config = {}
    try:
        import yaml
        with open(config_path, "r", encoding="utf-8") as f:
            config = yaml.safe_load(f) or {}
    except Exception as e:
        log.ODM_WARNING("Cannot read OpenSfM config for matching diagnostics: %s" % str(e))
    return config


def _write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def _pair_rows_from_report(report):
    rows = []
    for _, pair in sorted((report.get("pair_reports") or {}).items()):
        rows.append({
            "image_a": pair.get("image_a", ""),
            "image_b": pair.get("image_b", ""),
            "matching_backend": pair.get("matching_backend", "classic"),
            "raw_matches": int(pair.get("raw_matches", 0) or 0),
            "raw_flann_matches": int(pair.get("raw_flann_matches", pair.get("raw_matches", 0)) or 0),
            "ratio_test_matches": int(pair.get("ratio_test_matches", pair.get("raw_matches", 0)) or 0),
            "ransac_inliers": int(pair.get("ransac_inliers", pair.get("verified_matches", 0)) or 0),
            "verified_matches": int(pair.get("verified_matches", 0) or 0),
            "rejected_outliers": int(pair.get("rejected_outliers", 0) or 0),
            "inlier_ratio": float(pair.get("inlier_ratio", 0) or 0),
            "geometric_error": pair.get("geometric_error"),
            "geometric_error_max": pair.get("geometric_error_max"),
            "spatial_coverage": float(pair.get("spatial_coverage", 0) or 0),
            "spatial_cells": int(pair.get("spatial_cells", 0) or 0),
            "spatial_check_passed": bool(pair.get("spatial_check_passed", False)),
            "geometric_model": pair.get("geometric_model", ""),
            "recovery_used": bool(pair.get("recovery_used", False)),
            "pair_status": pair.get("pair_status", "UNKNOWN"),
        })
    return rows


def _feature_summary(opensfm_project_path):
    path = os.path.join(opensfm_project_path, "stats", "feature_summary.json")
    return _read_json(path) or {}


def _track_summary(opensfm_project_path):
    path = os.path.join(opensfm_project_path, "stats", "track_summary.json")
    return _read_json(path) or {}


def export_matching_diagnostics(opensfm_project_path):
    stats_dir = os.path.join(opensfm_project_path, "stats")
    system.mkdir_p(stats_dir)
    matches_report_path = os.path.join(opensfm_project_path, "reports", "matches.json")
    report = _read_json(matches_report_path) or {}
    config = _read_config(opensfm_project_path)
    rows = _pair_rows_from_report(report)

    pair_path = os.path.join(stats_dir, "image_pair_matches.csv")
    recovery_path = os.path.join(stats_dir, "recovery_matching_report.csv")
    summary_path = os.path.join(stats_dir, "feature_matching_summary.json")

    if not rows and os.path.isfile(summary_path):
        earlier = _read_json(summary_path) or {}
        if earlier.get("total_image_pairs_attempted"):
            log.ODM_INFO("No matching report in this run (matches were reused); keeping the earlier matching diagnostics.")
            return earlier

    _write_csv(pair_path, PAIR_COLUMNS, rows)

    recovery_rows = []
    for row in rows:
        if row["recovery_used"] or row["pair_status"] != "OK":
            recovery_rows.append({
                "image_name": row["image_a"],
                "candidate_pair": row["image_b"],
                "reason_for_recovery": row["pair_status"],
                "backend_used": row["matching_backend"],
                "verified_matches": row["verified_matches"],
                "success": row["pair_status"] == "OK",
                "status": "OPTIONAL_BACKEND_UNAVAILABLE" if row["recovery_used"] and row["matching_backend"] == "classic" else row["pair_status"],
            })
    _write_csv(recovery_path, RECOVERY_COLUMNS, recovery_rows)

    feature_details = os.path.join(stats_dir, "feature_details.csv")
    feature_extraction_details = os.path.join(stats_dir, "feature_extraction_details.csv")
    if os.path.exists(feature_details):
        try:
            shutil.copyfile(feature_details, feature_extraction_details)
        except Exception as e:
            log.ODM_WARNING("Cannot copy feature extraction diagnostics: %s" % str(e))

    verified_pairs = [r for r in rows if r["verified_matches"] > 0]
    statuses = Counter(r["pair_status"] for r in rows)
    failed_pairs = [r for r in rows if r["pair_status"] == "LOW_RAW_MATCHES"]
    rejected_pairs = [r for r in rows if r["verified_matches"] == 0
                      and r["pair_status"] not in {"LOW_RAW_MATCHES", "UNKNOWN"}]
    recovery_success = [r for r in recovery_rows if r["success"]]
    weak_images = sorted({
        r["image_a"] for r in rows if r["pair_status"] != "OK"
    } | {
        r["image_b"] for r in rows if r["pair_status"] != "OK"
    })
    feature = _feature_summary(opensfm_project_path)
    tracks = _track_summary(opensfm_project_path)
    summary = {
        "feature_backend_used": config.get("feature_type", feature.get("feature_type", "")),
        "matcher_backend_used": config.get("matcher_backend", "classic"),
        "descriptor_matcher_used": config.get("matcher_type", ""),
        "learned_matching_enabled": bool(config.get("learned_matching", False)),
        "recovery_matching_enabled": bool(config.get("recovery_matching", False)),
        "total_images": int(feature.get("total_images", 0) or 0),
        "pair_selection": {
            "total_images": int(report.get("total_images", 0) or 0),
            "total_possible_pairs": int(report.get("total_possible_pairs", 0) or 0),
            "candidate_pairs_generated": int(report.get("candidate_pairs_generated", len(rows)) or 0),
            "pairs_rejected_before_matching": int(report.get("pairs_rejected_before_matching", 0) or 0),
            "pairs_selected_for_matching": int(report.get("pairs_selected_for_matching", len(rows)) or 0),
            "average_candidate_pairs_per_image": report.get("average_candidate_pairs_per_image", 0),
            "minimum_candidate_pairs_per_image": report.get("minimum_candidate_pairs_per_image", 0),
            "maximum_candidate_pairs_per_image": report.get("maximum_candidate_pairs_per_image", 0),
            "connected_components": report.get("candidate_connected_components", 0),
            "largest_component_images": report.get("candidate_largest_component_images", 0),
            "isolated_images": report.get("candidate_isolated_images", []),
            "basis": report.get("candidate_selection_basis", {}),
            "num_pairs_sequence": int(report.get("num_pairs_sequence", 0) or 0),
            "num_pairs_distance": int(report.get("num_pairs_distance", 0) or 0),
            "num_pairs_graph": int(report.get("num_pairs_graph", 0) or 0),
            "num_pairs_time": int(report.get("num_pairs_time", 0) or 0),
            "num_pairs_order": int(report.get("num_pairs_order", 0) or 0),
            "num_pairs_bow": int(report.get("num_pairs_bow", 0) or 0),
            "num_pairs_vlad": int(report.get("num_pairs_vlad", 0) or 0),
            "far_pair_pruning_enabled": bool(config.get("matching_prune_far_pairs", False)),
            "num_pairs_pruned_far": int(report.get("num_pairs_pruned_far", 0) or 0),
        },
        "total_image_pairs_attempted": len(rows),
        "total_verified_pairs": len(verified_pairs),
        "total_failed_pairs": len(failed_pairs),
        "total_rejected_pairs": len(rejected_pairs),
        "pair_status_counts": dict(sorted(statuses.items())),
        "pair_diagnostics_available": bool(report.get("pair_reports")),
        "success_rate_percent": round(100.0 * len(verified_pairs) / len(rows), 2) if rows else None,
        "matching_wall_time_seconds": report.get("wall_time"),
        "average_raw_matches": round(mean([r["raw_matches"] for r in rows]), 3) if rows else 0,
        "average_ratio_test_matches": round(mean([r["ratio_test_matches"] for r in rows]), 3) if rows else 0,
        "average_ransac_inliers": round(mean([r["ransac_inliers"] for r in rows]), 3) if rows else 0,
        "average_verified_matches": round(mean([r["verified_matches"] for r in rows]), 3) if rows else 0,
        "average_rejected_outliers": round(mean([r["rejected_outliers"] for r in rows]), 3) if rows else 0,
        "average_inlier_ratio": round(mean([r["inlier_ratio"] for r in rows]), 6) if rows else 0,
        "average_geometric_error": round(mean([r["geometric_error"] for r in rows if r["geometric_error"] is not None]), 8) if any(r["geometric_error"] is not None for r in rows) else None,
        "average_spatial_coverage": round(mean([r["spatial_coverage"] for r in rows]), 6) if rows else 0,
        "clustered_inlier_pairs": len([r for r in rows if r["pair_status"] == "CLUSTERED_INLIERS"]),
        "low_inlier_ratio_pairs": len([r for r in rows if r["pair_status"] == "LOW_INLIER_RATIO"]),
        "recovery_pairs_attempted": len(recovery_rows),
        "recovery_pairs_successful": len(recovery_success),
        "disconnected_images_before_recovery": tracks.get("weakly_connected_images", []),
        "disconnected_images_after_recovery": tracks.get("weakly_connected_images", []),
        "weak_or_failed_images": weak_images,
        "geometric_verification": "OpenSfM robust_match using fundamental matrix RANSAC for undistorted perspective pairs or calibrated essential matrix RANSAC otherwise",
        "notes": [
            "Track building consumes only verified matches saved under matches/.",
            "Optional learned backends are explicit hooks; if LightGlue/LoFTR/RoMa are not installed, no synthetic matches are generated.",
        ],
    }
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(make_json_safe(summary), f, indent=2, default=json_default)

    log.ODM_INFO("Matching diagnostics: %s pairs attempted, %s verified pairs" % (
        summary["total_image_pairs_attempted"],
        summary["total_verified_pairs"],
    ))
    log.ODM_INFO("Wrote %s" % summary_path)
    log.ODM_INFO("Pair selection diagnostics: selected=%s, far-pruned=%s, components=%s" % (
        summary["pair_selection"]["pairs_selected_for_matching"],
        summary["pair_selection"]["num_pairs_pruned_far"],
        summary["pair_selection"]["connected_components"],
    ))
    log.ODM_INFO("Pair outcomes: successful=%s rejected=%s failed=%s success_rate=%s%%" % (
        len(verified_pairs), len(rejected_pairs), len(failed_pairs),
        summary["success_rate_percent"] if rows else "unavailable",
    ))
    log.ODM_INFO("Wrote %s" % pair_path)
    log.ODM_INFO("Wrote %s" % recovery_path)
    return summary
