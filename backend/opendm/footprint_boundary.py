# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Footprint-aware processing boundary for the dense point cloud.

Points far outside the flight area are only seen by the outer edge of the
outermost photos (usually by just 2 images at a grazing angle). They form
the ragged fringe and the floating fragments around the reconstruction.

The boundary computed here is the convex hull of the GPS-tagged camera
positions buffered by half of the short side of the ground footprint of a
photo. Everything used is measured from the current reconstruction
(camera height above the sparse ground, focal length, image aspect), so it
adapts to any camera, flight height and dataset.

It is only applied to near-nadir surveys with a perspective/brown camera;
for oblique, fisheye or spherical datasets None is returned and nothing is
cropped.
"""
import json
import os

import numpy as np

from opendm import log
from opendm.shots import get_origin

SUPPORTED_PROJECTIONS = ("perspective", "brown", "simple_radial", "radial")
MAX_MEDIAN_OFF_NADIR_DEG = 25.0
GROUND_PERCENTILE = 25.0
GROUND_NEIGHBORS = 200
MIN_SPARSE_POINTS = 50


def _view_down_angle_deg(shot):
    from scipy.spatial.transform import Rotation

    R = Rotation.from_rotvec(np.asarray(shot["rotation"], dtype=float)).as_matrix()
    view_dir = R.T.dot(np.array([0.0, 0.0, 1.0]))
    return float(np.degrees(np.arccos(np.clip(-view_dir[2], -1.0, 1.0))))


def compute_footprint_buffer(reconstruction_json, factor=1.0):
    """Return (buffer_m, info) or (None, info) when it cannot/should not be used."""
    info = {"method": "camera hull + half short-side photo footprint", "factor": factor}
    if factor is None or factor <= 0:
        info["skipped"] = "disabled (factor <= 0)"
        return None, info
    if not os.path.isfile(reconstruction_json):
        info["skipped"] = "reconstruction.json missing"
        return None, info

    with open(reconstruction_json) as f:
        rec = json.load(f)[0]

    points = np.array([p["coordinates"] for p in rec.get("points", {}).values()], dtype=float)
    if len(points) < MIN_SPARSE_POINTS:
        info["skipped"] = "too few sparse points (%d)" % len(points)
        return None, info

    from scipy.spatial import cKDTree

    tree = cKDTree(points[:, :2])
    k = min(GROUND_NEIGHBORS, len(points))
    halves, angles, agls = [], [], []
    for shot in rec.get("shots", {}).values():
        if shot.get("gps_dop", 999999) >= 999999:
            continue
        camera = rec["cameras"].get(shot["camera"], {})
        if camera.get("projection_type", "perspective") not in SUPPORTED_PROJECTIONS:
            info["skipped"] = "unsupported camera projection %s" % camera.get("projection_type")
            return None, info
        focal = camera.get("focal", camera.get("focal_x"))
        w, h = camera.get("width"), camera.get("height")
        if not focal or not w or not h:
            continue
        origin = get_origin(shot)
        _, idx = tree.query(origin[:2], k=k)
        ground_z = float(np.percentile(points[np.atleast_1d(idx), 2], GROUND_PERCENTILE))
        agl = float(origin[2]) - ground_z
        if agl <= 0:
            continue
        short_ratio = float(min(w, h)) / float(max(w, h))
        halves.append(agl * 0.5 * short_ratio / float(focal))
        agls.append(agl)
        angles.append(_view_down_angle_deg(shot))

    if len(halves) < 3:
        info["skipped"] = "fewer than 3 GPS-tagged shots with usable geometry"
        return None, info

    info["shots_used"] = len(halves)
    info["median_height_above_ground_m"] = round(float(np.median(agls)), 3)
    info["median_off_nadir_deg"] = round(float(np.median(angles)), 2)
    if info["median_off_nadir_deg"] > MAX_MEDIAN_OFF_NADIR_DEG:
        info["skipped"] = "oblique survey (median off-nadir %.1f deg)" % info["median_off_nadir_deg"]
        return None, info

    buffer_m = float(np.median(halves)) * float(factor)
    info["half_short_footprint_m"] = round(float(np.median(halves)), 3)
    info["buffer_m"] = round(buffer_m, 3)
    return buffer_m, info


def write_info(path, info):
    try:
        with open(path, "w") as f:
            json.dump(info, f, indent=2)
    except Exception as e:
        log.ODM_WARNING("Cannot write %s: %s" % (path, e))
