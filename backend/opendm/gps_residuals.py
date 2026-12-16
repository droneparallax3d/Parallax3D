# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
import csv
import json
import math
import os
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np
from pyproj import CRS

from opendm import io, location, log
from opendm.jsonutil import json_default, make_json_safe

DEFAULT_GPS_XY_SIGMA = 5.0
DEFAULT_GPS_Z_SIGMA = 10.0
DEFAULT_GCP_XY_SIGMA = 0.02
DEFAULT_GCP_Z_SIGMA = 0.02
DEFAULT_EGM96_OFFSET_M = None


def _as_float(value, default: Optional[float] = None) -> Optional[float]:
    try:
        if value is None:
            return default
        return float(value)
    except (TypeError, ValueError):
        return default


def _egm96_offset_m(lat: float, lon: float) -> Optional[float]:
    """Geoid (EGM96) separation to subtract from EXIF altitude, in metres.

    Geoid undulation is location-dependent (it varies by tens of metres across
    a country), so there is deliberately NO built-in constant here: a fixed
    number is only ever correct for the one dataset it was measured on, and
    silently shifts every other dataset's vertical residuals by that amount.
    Supply it per-project via PARALLAX3D_EGM96_GEOID_OFFSET_M when the value
    is actually known for the survey area; otherwise no geoid correction is
    applied and the systematic vertical offset shows up honestly in the
    reported mean dz / bias instead of being pre-subtracted."""
    env_value = _as_float(os.environ.get("PARALLAX3D_EGM96_GEOID_OFFSET_M"))
    if env_value is not None:
        return env_value
    return DEFAULT_EGM96_OFFSET_M


def _project_exif_gps(
    photo,
    target_srs: CRS,
    offset_x: float,
    offset_y: float,
    apply_egm96: bool,
) -> Optional[Tuple[float, float, float]]:
    if photo.latitude is None or photo.longitude is None:
        return None
    lat = float(photo.latitude)
    lon = float(photo.longitude)
    z = float(photo.altitude if photo.altitude is not None else 0.0)
    if apply_egm96:
        geoid_offset = _egm96_offset_m(lat, lon)
        if geoid_offset is not None:
            z -= geoid_offset
    x, y, z = location.transform3(CRS.from_epsg(4326), target_srs, lon, lat, z)
    return x - offset_x, y - offset_y, z


def _rotation_matrix_from_angle_axis(rotation: Iterable[float]) -> np.ndarray:
    r = np.asarray(list(rotation), dtype=float)
    theta = float(np.linalg.norm(r))
    if theta < 1e-12:
        return np.eye(3)
    axis = r / theta
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(theta) * k + (1.0 - math.cos(theta)) * np.dot(k, k)


def _shot_origin(shot: Dict) -> Optional[Tuple[float, float, float]]:
    rotation = shot.get("rotation")
    translation = shot.get("translation")
    if rotation is None or translation is None:
        return None
    r = _rotation_matrix_from_angle_axis(rotation)
    t = np.asarray(translation, dtype=float)
    origin = -np.dot(r.T, t)
    return float(origin[0]), float(origin[1]), float(origin[2])


def _load_first_reconstruction(reconstruction_json: str) -> Optional[Dict]:
    if not io.file_exists(reconstruction_json):
        return None
    with open(reconstruction_json, "r", encoding="utf8") as f:
        data = json.load(f)
    if isinstance(data, list):
        return data[0] if data else None
    return data if isinstance(data, dict) else None


def _stats(rows: List[Dict], accepted_only: bool = False) -> Dict:
    sample = [r for r in rows if (r["gps_inlier"] or not accepted_only)]
    if not sample:
        return {}
    dx = np.asarray([r["dx"] for r in sample], dtype=float)
    dy = np.asarray([r["dy"] for r in sample], dtype=float)
    dz = np.asarray([r["dz"] for r in sample], dtype=float)
    horizontal = np.asarray([r["horizontal_error"] for r in sample], dtype=float)
    total = np.asarray([r["total_3d_error"] for r in sample], dtype=float)
    return {
        "count": len(sample),
        "mean": {"x": float(np.mean(dx)), "y": float(np.mean(dy)), "z": float(np.mean(dz))},
        "sigma": {"x": float(np.std(dx)), "y": float(np.std(dy)), "z": float(np.std(dz))},
        "rms": {
            "x": float(math.sqrt(np.mean(dx * dx))),
            "y": float(math.sqrt(np.mean(dy * dy))),
            "z": float(math.sqrt(np.mean(dz * dz))),
            "horizontal": float(math.sqrt(np.mean(horizontal * horizontal))),
            "total_3d": float(math.sqrt(np.mean(total * total))),
        },
    }


def _gcp_stats(rows: List[Dict]) -> Dict:
    if not rows:
        return {}
    dx = np.asarray([r["dx"] for r in rows], dtype=float)
    dy = np.asarray([r["dy"] for r in rows], dtype=float)
    dz = np.asarray([r["dz"] for r in rows], dtype=float)
    horizontal = np.asarray([r["horizontal_error"] for r in rows], dtype=float)
    total = np.asarray([r["total_3d_error"] for r in rows], dtype=float)
    return {
        "count": len(rows),
        "mean": {"x": float(np.mean(dx)), "y": float(np.mean(dy)), "z": float(np.mean(dz))},
        "sigma": {"x": float(np.std(dx)), "y": float(np.std(dy)), "z": float(np.std(dz))},
        "rms": {
            "x": float(math.sqrt(np.mean(dx * dx))),
            "y": float(math.sqrt(np.mean(dy * dy))),
            "z": float(math.sqrt(np.mean(dz * dz))),
            "horizontal": float(math.sqrt(np.mean(horizontal * horizontal))),
            "total_3d": float(math.sqrt(np.mean(total * total))),
        },
    }


def _write_gcp_image_observations(tree, reconstruction) -> Optional[str]:
    gcp_file = getattr(reconstruction, "gcp", None)
    if not gcp_file or not gcp_file.exists():
        return None

    out_dir = tree.path("odm_georeferencing")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "gcp_image_observations.csv")
    with open(path, "w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "gcp_id",
                "image_name",
                "pixel_x",
                "pixel_y",
                "survey_x",
                "survey_y",
                "survey_z",
            ],
        )
        writer.writeheader()
        for index, entry in enumerate(gcp_file.iter_entries(), start=1):
            writer.writerow({
                "gcp_id": entry.extras or "GCP-%03d" % index,
                "image_name": entry.filename,
                "pixel_x": entry.px,
                "pixel_y": entry.py,
                "survey_x": entry.x,
                "survey_y": entry.y,
                "survey_z": entry.z,
            })
    return path


def export_gcp_residuals(
    tree,
    reconstruction,
    gcp_xy_sigma: float = DEFAULT_GCP_XY_SIGMA,
    gcp_z_sigma: float = DEFAULT_GCP_Z_SIGMA,
) -> Optional[Dict]:
    stats_path = tree.path("opensfm", "stats", "ground_control_points.json")
    observations_path = _write_gcp_image_observations(tree, reconstruction)
    if not io.file_exists(stats_path):
        return None

    with open(stats_path, "r", encoding="utf8") as f:
        gcps = json.load(f)
    if not gcps:
        return None

    out_dir = tree.path("odm_georeferencing")
    os.makedirs(out_dir, exist_ok=True)
    rows: List[Dict] = []
    for gcp in gcps:
        coords = gcp.get("coordinates") or [None, None, None]
        error = gcp.get("error") or [None, None, None]
        if len(coords) < 3 or len(error) < 3:
            continue
        try:
            sx, sy, sz = float(coords[0]), float(coords[1]), float(coords[2])
            dx, dy, dz = float(error[0]), float(error[1]), float(error[2])
        except (TypeError, ValueError):
            continue
        horizontal_error = math.hypot(dx, dy)
        total_3d_error = math.sqrt(dx * dx + dy * dy + dz * dz)
        observations = gcp.get("observations") or []
        rows.append({
            "gcp_id": gcp.get("id", ""),
            "survey_x": sx,
            "survey_y": sy,
            "survey_z": sz,
            "opt_x": sx + dx,
            "opt_y": sy + dy,
            "opt_z": sz + dz,
            "dx": dx,
            "dy": dy,
            "dz": dz,
            "horizontal_error": horizontal_error,
            "total_3d_error": total_3d_error,
            "observations_count": len(observations),
            "observed_images": ",".join(str(obs.get("shot_id", "")) for obs in observations),
            "gcp_inlier": horizontal_error <= 3.0 * gcp_xy_sigma and abs(dz) <= 3.0 * gcp_z_sigma,
        })

    if not rows:
        return None

    csv_path = os.path.join(out_dir, "gcp_residuals.csv")
    summary_path = os.path.join(out_dir, "gcp_residuals_summary.json")
    fieldnames = [
        "gcp_id", "survey_x", "survey_y", "survey_z", "opt_x", "opt_y", "opt_z",
        "dx", "dy", "dz", "horizontal_error", "total_3d_error",
        "observations_count", "observed_images", "gcp_inlier",
    ]
    with open(csv_path, "w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    rejected = [r for r in rows if not r["gcp_inlier"]]
    summary = {
        "csv": csv_path,
        "image_observations_csv": observations_path,
        "total_gcps": len(rows),
        "gcp_accepted": len(rows) - len(rejected),
        "gcp_rejected": len(rejected),
        "gcp_xy_sigma_m": gcp_xy_sigma,
        "gcp_z_sigma_m": gcp_z_sigma,
        "all_gcps": _gcp_stats(rows),
        "top_gcp_outliers": sorted(rejected, key=lambda r: r["total_3d_error"], reverse=True)[:10],
    }
    with open(summary_path, "w", encoding="utf8") as f:
        json.dump(make_json_safe(summary), f, indent=2, default=json_default)

    log.ODM_INFO(
        "GCP residuals: accepted %s, rejected %s, horizontal RMS %.3fm, 3D RMS %.3fm"
        % (
            summary["gcp_accepted"],
            summary["gcp_rejected"],
            summary["all_gcps"]["rms"]["horizontal"],
            summary["all_gcps"]["rms"]["total_3d"],
        )
    )
    log.ODM_INFO("Wrote GCP residual CSV: %s" % csv_path)
    if observations_path:
        log.ODM_INFO("Wrote raw-image GCP observation CSV: %s" % observations_path)
    return summary


def export_gps_residuals(
    tree,
    reconstruction,
    xy_sigma: float = DEFAULT_GPS_XY_SIGMA,
    z_sigma: float = DEFAULT_GPS_Z_SIGMA,
    gcp_xy_sigma: float = DEFAULT_GCP_XY_SIGMA,
    gcp_z_sigma: float = DEFAULT_GCP_Z_SIGMA,
    apply_egm96: bool = True,
) -> Optional[Dict]:
    rec = _load_first_reconstruction(tree.opensfm_reconstruction)
    if not rec or not rec.get("shots"):
        return None

    target_srs = CRS.from_proj4(reconstruction.georef.proj4())
    offset_x, offset_y = reconstruction.georef.utm_offset()
    photos_by_name = {p.filename: p for p in reconstruction.photos}
    rows: List[Dict] = []
    for image_name, shot in rec.get("shots", {}).items():
        photo = photos_by_name.get(image_name)
        if photo is None:
            continue
        gps = _project_exif_gps(photo, target_srs, offset_x, offset_y, apply_egm96)
        opt = _shot_origin(shot)
        if gps is None or opt is None:
            continue
        dx = opt[0] - gps[0]
        dy = opt[1] - gps[1]
        dz = opt[2] - gps[2]
        horizontal_error = math.hypot(dx, dy)
        total_3d_error = math.sqrt(dx * dx + dy * dy + dz * dz)
        confidence = math.exp(-0.5 * ((horizontal_error / xy_sigma) ** 2 + (dz / z_sigma) ** 2))
        gps_inlier = horizontal_error <= 3.0 * xy_sigma and abs(dz) <= 3.0 * z_sigma and confidence >= 0.02
        rows.append({
            "image_name": image_name,
            "gps_x": gps[0],
            "gps_y": gps[1],
            "gps_z": gps[2],
            "opt_x": opt[0],
            "opt_y": opt[1],
            "opt_z": opt[2],
            "dx": dx,
            "dy": dy,
            "dz": dz,
            "horizontal_error": horizontal_error,
            "total_3d_error": total_3d_error,
            "gps_inlier": gps_inlier,
            "inlier_confidence": confidence,
        })

    if not rows:
        return None

    # When GCPs control the solution, the drone GPS differs from it by a
    # systematic bias (antenna offset, vertical datum, receiver drift) that is
    # the same for every photo. Judging each photo on the raw residual then
    # rejects every image as an outlier. Remove the common bias first and
    # test what is left -- the raw residuals and their mean are still reported.
    gcp_controlled = False
    try:
        gcp_controlled = bool(reconstruction.has_gcp()) or os.path.isfile(tree.path("opensfm", "gcp_list.txt"))
    except Exception:
        gcp_controlled = False
    bias = {"x": 0.0, "y": 0.0, "z": 0.0}
    if gcp_controlled:
        bias = {
            "x": float(np.median([r["dx"] for r in rows])),
            "y": float(np.median([r["dy"] for r in rows])),
            "z": float(np.median([r["dz"] for r in rows])),
        }
        for r in rows:
            rx, ry, rz = r["dx"] - bias["x"], r["dy"] - bias["y"], r["dz"] - bias["z"]
            h = math.hypot(rx, ry)
            confidence = math.exp(-0.5 * ((h / xy_sigma) ** 2 + (rz / z_sigma) ** 2))
            r["inlier_confidence"] = confidence
            r["gps_inlier"] = h <= 3.0 * xy_sigma and abs(rz) <= 3.0 * z_sigma and confidence >= 0.02 

    out_dir = tree.path("odm_georeferencing")
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, "gps_residuals.csv")
    summary_path = os.path.join(out_dir, "gps_residuals_summary.json")
    fieldnames = [
        "image_name", "gps_x", "gps_y", "gps_z", "opt_x", "opt_y", "opt_z",
        "dx", "dy", "dz", "horizontal_error", "total_3d_error", "gps_inlier",
        "inlier_confidence",
    ]
    with open(csv_path, "w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    rejected = [r for r in rows if not r["gps_inlier"]]
    summary = {
        "csv": csv_path,
        "total_images": len(rows),
        "gps_accepted": len(rows) - len(rejected),
        "gps_rejected": len(rejected),
        "xy_sigma_m": xy_sigma,
        "z_sigma_m": z_sigma,
        "gcp_xy_sigma_m": gcp_xy_sigma,
        "gcp_z_sigma_m": gcp_z_sigma,
        "gcp_controlled": gcp_controlled,
        "outlier_test": "bias-removed (GCP-controlled solution)" if gcp_controlled else "absolute",
        "gps_bias_m": bias if gcp_controlled else None,
        "egm96_geoid_correction_applied": apply_egm96,
        "egm96_offset_m_applied": (_egm96_offset_m(0.0, 0.0) or 0.0) if apply_egm96 else 0.0,
        "all_images": _stats(rows),
        "accepted_images": _stats(rows, accepted_only=True),
        "top_gps_outliers": sorted(rejected, key=lambda r: r["total_3d_error"], reverse=True)[:10],
    }
    with open(summary_path, "w", encoding="utf8") as f:
        json.dump(make_json_safe(summary), f, indent=2, default=json_default)

    log.ODM_INFO(
        "GPS residuals: accepted %s, rejected %s, horizontal RMS %.3fm, 3D RMS %.3fm"
        % (
            summary["gps_accepted"],
            summary["gps_rejected"],
            summary["all_images"]["rms"]["horizontal"],
            summary["all_images"]["rms"]["total_3d"],
        )
    )
    log.ODM_INFO("Wrote GPS residual CSV: %s" % csv_path)
    return summary
