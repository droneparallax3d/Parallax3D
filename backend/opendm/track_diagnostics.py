# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
import csv
import json
import math
import os
from collections import deque
from statistics import mean, median

from opendm import log
from opendm import system
from opendm.jsonutil import json_default, make_json_safe

try:
    from opensfm.dataset import DataSet
    from opensfm import pymap
except Exception:
    DataSet = None
    pymap = None


TRACK_COLUMNS = [
    "track_id",
    "track_length",
    "observing_images",
    "mean_reprojection_error",
    "max_reprojection_error",
    "triangulation_angle",
    "status",
]

PAIR_COLUMNS = [
    "image_a",
    "image_b",
    "raw_matches",
    "verified_matches",
    "inlier_ratio",
    "shared_tracks",
    "pair_status",
]

WEAK_PAIR_SHARED_TRACKS = 20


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


def _components(images, edges):
    adjacency = {image: set() for image in images}
    for a, b, weight in edges:
        if weight <= 0:
            continue
        adjacency.setdefault(a, set()).add(b)
        adjacency.setdefault(b, set()).add(a)
    remaining = set(adjacency)
    components = []
    while remaining:
        start = remaining.pop()
        q = deque([start])
        component = []
        while q:
            image = q.popleft()
            component.append(image)
            for other in adjacency.get(image, []):
                if other in remaining:
                    remaining.remove(other)
                    q.append(other)
        components.append(sorted(component))
    components.sort(key=len, reverse=True)
    weak = [
        image for image, neighbors in adjacency.items()
        if len(neighbors) > 0 and len(neighbors) < 2
    ]
    return components, weak


def _verified_match_counts(data, images):
    counts = {}
    for image in images:
        try:
            if not data.matches_exists(image):
                continue
            matches = data.load_matches(image)
        except Exception:
            continue
        for other, pair_matches in matches.items():
            if other not in images:
                continue
            key = tuple(sorted((image, other)))
            counts[key] = max(counts.get(key, 0), int(len(pair_matches)))
    return counts


def _reprojection_errors_by_track(data, tracks_manager):
    errors_by_track = {}
    if pymap is None:
        return errors_by_track, set()
    reconstructed_tracks = set()
    try:
        if not data.reconstruction_exists():
            return errors_by_track, reconstructed_tracks
        reconstructions = data.load_reconstruction()
        for rec in reconstructions:
            shot_errors = rec.map.compute_reprojection_errors(tracks_manager, pymap.ErrorType.Pixel)
            for shot_id, track_errors in shot_errors.items():
                shot = rec.get_shot(shot_id)
                normalizer = max(shot.camera.width, shot.camera.height)
                for track_id, error in track_errors.items():
                    err = math.sqrt(float(error[0]) * float(error[0]) + float(error[1]) * float(error[1])) * normalizer
                    errors_by_track.setdefault(track_id, []).append(err)
            reconstructed_tracks.update(rec.points.keys())
    except Exception as e:
        log.ODM_WARNING("Cannot compute track reprojection diagnostics: %s" % str(e))
    return errors_by_track, reconstructed_tracks


def _reconstructed_track_ids(data):
    reconstructed_tracks = set()
    try:
        if not data.reconstruction_exists():
            return reconstructed_tracks
        for rec in data.load_reconstruction():
            reconstructed_tracks.update(rec.points.keys())
    except Exception as e:
        log.ODM_WARNING("Cannot read reconstructed track IDs for diagnostics: %s" % str(e))
    return reconstructed_tracks


def _write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def export_track_diagnostics(opensfm_project_path, include_details=True):
    if DataSet is None:
        log.ODM_WARNING("OpenSfM DataSet is unavailable; cannot export track diagnostics")
        return None

    stats_dir = os.path.join(opensfm_project_path, "stats")
    system.mkdir_p(stats_dir)
    summary_path = os.path.join(stats_dir, "track_summary.json")
    details_path = os.path.join(stats_dir, "track_details.csv")
    graph_path = os.path.join(stats_dir, "image_pair_graph.csv")

    data = DataSet(opensfm_project_path)
    images = list(data.images())
    if not data.tracks_exists():
        log.ODM_WARNING("Cannot export track diagnostics; tracks.csv is missing")
        return None
    tracks_manager = data.load_tracks_manager()
    max_reprojection = float(data.config.get("track_max_reprojection_error", 4.0))
    if include_details:
        errors_by_track, reconstructed_tracks = _reprojection_errors_by_track(data, tracks_manager)
    else:
        errors_by_track = {}
        reconstructed_tracks = _reconstructed_track_ids(data)

    track_rows = []
    lengths = []
    reconstructed_lengths = []
    observations_count = 0
    for track_id in sorted(tracks_manager.get_track_ids(), key=lambda t: str(t)):
        observations = tracks_manager.get_track_observations(track_id)
        observing_images = sorted(observations.keys())
        track_length = len(observing_images)
        observations_count += track_length
        lengths.append(track_length)
        if track_id in reconstructed_tracks:
            reconstructed_lengths.append(track_length)
        if include_details:
            errors = errors_by_track.get(track_id, [])
            mean_error = round(mean(errors), 3) if errors else ""
            max_error = round(max(errors), 3) if errors else ""
            if track_length < 2:
                status = "REJECTED_SHORT"
            elif errors and max(errors) > max_reprojection:
                status = "HIGH_REPROJECTION_ERROR"
            elif track_id in reconstructed_tracks:
                status = "RECONSTRUCTED"
            else:
                status = "NOT_RECONSTRUCTED"
            track_rows.append({
                "track_id": track_id,
                "track_length": track_length,
                "observing_images": ";".join(observing_images),
                "mean_reprojection_error": mean_error,
                "max_reprojection_error": max_error,
                "triangulation_angle": "",
                "status": status,
            })

    connectivity = tracks_manager.get_all_pairs_connectivity()
    verified_counts = _verified_match_counts(data, images)
    pair_rows = []
    edges = []
    pair_keys = set(connectivity.keys()) | set(verified_counts.keys())
    for a, b in sorted(pair_keys):
        shared_tracks = int(connectivity.get((a, b), connectivity.get((b, a), 0)))
        verified = int(verified_counts.get(tuple(sorted((a, b))), 0))
        raw = verified
        inlier_ratio = 1.0 if raw and verified else 0.0
        status = "OK" if shared_tracks >= WEAK_PAIR_SHARED_TRACKS else ("WEAK" if shared_tracks > 0 else "NO_SHARED_TRACKS")
        pair_rows.append({
            "image_a": a,
            "image_b": b,
            "raw_matches": raw,
            "verified_matches": verified,
            "inlier_ratio": round(inlier_ratio, 3),
            "shared_tracks": shared_tracks,
            "pair_status": status,
        })
        edges.append((a, b, shared_tracks))

    components, weak_images = _components(images, edges)
    total_tracks = len(lengths)
    length_2 = sum(1 for length in lengths if length == 2)
    length_3_plus = sum(1 for length in lengths if length >= 3)
    length_5_plus = sum(1 for length in lengths if length >= 5)
    summary = {
        "total_tracks": total_tracks,
        "reconstructed_tracks": len(reconstructed_tracks),
        "average_track_length": round(mean(lengths), 3) if lengths else 0,
        "average_track_length_over_two": round(mean([l for l in lengths if l > 2]), 3) if any(l > 2 for l in lengths) else 0,
        "median_track_length": round(median(lengths), 3) if lengths else 0,
        "percent_tracks_length_2": round(100.0 * length_2 / total_tracks, 3) if total_tracks else 0,
        "percent_tracks_length_3_plus": round(100.0 * length_3_plus / total_tracks, 3) if total_tracks else 0,
        "percent_tracks_length_5_plus": round(100.0 * length_5_plus / total_tracks, 3) if total_tracks else 0,
        "observations_count": observations_count,
        "connected_components": len(components),
        "component_sizes": [len(c) for c in components],
        "weakly_connected_images": weak_images,
        "track_length_histogram": {str(i): lengths.count(i) for i in sorted(set(lengths))},
        "track_length_stats": _stats(lengths),
        "reconstructed_track_length_stats": _stats(reconstructed_lengths),
        "weak_image_pairs": [r for r in pair_rows if r["pair_status"] != "OK"],
        "geometric_verification": "OpenSfM robust_match: fundamental matrix RANSAC or calibrated essential matrix RANSAC before save_matches/create_tracks",
        "raw_matches_note": "OpenSfM stores verified robust matches in matches/*.pkl.gz; raw descriptor matches are not persisted by the current matcher.",
    }

    if include_details:
        _write_csv(details_path, TRACK_COLUMNS, track_rows)
    _write_csv(graph_path, PAIR_COLUMNS, pair_rows)
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(make_json_safe(summary), f, indent=2, default=json_default)

    log.ODM_INFO(
        "Track diagnostics: %s tracks, average length %s, %s%% tracks with 3+ views"
        % (total_tracks, summary["average_track_length"], summary["percent_tracks_length_3_plus"])
    )
    log.ODM_INFO("Wrote %s" % summary_path)
    if include_details:
        log.ODM_INFO("Wrote %s" % details_path)
    else:
        log.ODM_INFO("Skipped full track_details.csv until final diagnostics export")
    log.ODM_INFO("Wrote %s" % graph_path)
    return summary
