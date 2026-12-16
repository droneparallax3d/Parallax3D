# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Image-matched placement of the marks that follow the user's GCP marks.

When the user marks a GCP in a photo or two, the other photos get the same
ground point projected through the solved cameras. That projection is only as
good as the camera solution (typically 0.5-2 px off). This puts each
projected mark on the target itself: the user's photo is re-drawn into the
other photo's view through the ground plane at the GCP (so rotation, scale and
tilt between the two photos are taken out), and the patch around the user's
mark is matched there with normalised cross-correlation, to a fraction of a
pixel.

A matched position is used only when the match is clear (high correlation,
a textured patch, a single distinct peak, and agreement between all the
user's marks); otherwise the projected position is kept unchanged.
"""
from __future__ import annotations

import os
from collections import OrderedDict
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

import api.gcp_detect as gd

# Template is (2*HALF+1) px square in the target photo; the target is searched
# SEARCH px either side of the projected position.
HALF = 24
SEARCH = 24
MIN_NCC = 0.80
MIN_PEAK_MARGIN = 0.08      # best peak vs the best one at least 4 px away
MIN_TEMPLATE_STD = 6.0      # grey levels: a flat patch cannot be matched
MAX_DISAGREE_PX = 1.5       # matches from different marks must agree

_GRAY_CACHE: "OrderedDict[str, np.ndarray]" = OrderedDict()
_GRAY_CACHE_SIZE = 6


def _gray(path: str) -> Optional[np.ndarray]:
    key = "%s|%s" % (path, os.path.getmtime(path) if os.path.isfile(path) else 0)
    img = _GRAY_CACHE.get(key)
    if img is not None:
        _GRAY_CACHE.move_to_end(key)
        return img
    try:
        # np.fromfile + imdecode: cv2.imread cannot open non-ASCII Windows paths.
        data = np.fromfile(path, dtype=np.uint8)
        img = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE)
    except Exception:
        img = None
    if img is None:
        return None
    _GRAY_CACHE[key] = img
    while len(_GRAY_CACHE) > _GRAY_CACHE_SIZE:
        _GRAY_CACHE.popitem(last=False)
    return img


def _target_to_ref(shot_t, cam_t, shot_r, cam_r, centre, z, span) -> Optional[np.ndarray]:
    """Homography: target-photo pixels -> reference-photo pixels, through the
    horizontal plane at height z, valid around `centre` (+- span px)."""
    src, dst = [], []
    for du, dv in ((-span, -span), (span, -span), (span, span), (-span, span)):
        u, v = centre[0] + du, centre[1] + dv
        ground = gd.pixel_to_ground(u, v, shot_t, cam_t, z)
        if ground is None:
            return None
        res = gd.project(ground, shot_r, cam_r)
        if res is None:
            return None
        src.append((u, v))
        dst.append((res[0], res[1]))
    return cv2.getPerspectiveTransform(np.float32(src), np.float32(dst))


def _subpixel(res: np.ndarray, x: int, y: int) -> Tuple[float, float]:
    def fit(a, b, c):
        den = a - 2.0 * b + c
        return 0.0 if abs(den) < 1e-12 else max(-0.5, min(0.5, 0.5 * (a - c) / den))

    dx = fit(res[y, x - 1], res[y, x], res[y, x + 1]) if 0 < x < res.shape[1] - 1 else 0.0
    dy = fit(res[y - 1, x], res[y, x], res[y + 1, x]) if 0 < y < res.shape[0] - 1 else 0.0
    return dx, dy


def _match_one(target_img, ref_img, shot_t, cam_t, shot_r, cam_r, mark, predicted, z) -> Optional[Dict[str, float]]:
    """Where the reference mark's patch sits in the target photo."""
    # The reference mark carried into the target through the ground plane.
    ground = gd.pixel_to_ground(mark[0], mark[1], shot_r, cam_r, z)
    if ground is None:
        return None
    res = gd.project(ground, shot_t, cam_t)
    if res is None:
        return None
    qm = np.array(res[:2])
    H = _target_to_ref(shot_t, cam_t, shot_r, cam_r, qm, z, HALF + 8)
    if H is None:
        return None
    # Template pixel (i, j) <-> target pixel qm + (i - HALF, j - HALF).
    shift = np.array([[1, 0, qm[0] - HALF], [0, 1, qm[1] - HALF], [0, 0, 1]], dtype=np.float64)
    size = 2 * HALF + 1
    template = cv2.warpPerspective(ref_img, H.dot(shift), (size, size),
                                   flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    if float(template.std()) < MIN_TEMPLATE_STD:
        return None

    cx, cy = int(round(predicted[0])), int(round(predicted[1]))
    x0, y0 = cx - HALF - SEARCH, cy - HALF - SEARCH
    x1, y1 = cx + HALF + SEARCH + 1, cy + HALF + SEARCH + 1
    if x0 < 0 or y0 < 0 or x1 > target_img.shape[1] or y1 > target_img.shape[0]:
        return None
    region = target_img[y0:y1, x0:x1]
    score = cv2.matchTemplate(region, template, cv2.TM_CCOEFF_NORMED)
    _, best, _, (bx, by) = cv2.minMaxLoc(score)
    if best < MIN_NCC or bx in (0, score.shape[1] - 1) or by in (0, score.shape[0] - 1):
        return None
    masked = score.copy()
    cv2.circle(masked, (bx, by), 4, -1.0, -1)
    if best - float(masked.max()) < MIN_PEAK_MARGIN:
        return None
    dx, dy = _subpixel(score, bx, by)
    return {"x": x0 + bx + dx + HALF, "y": y0 + by + dy + HALF, "ncc": float(best)}


def refine_marks(
    point: Any,
    manual: List[Dict[str, Any]],
    propagated: List[Dict[str, Any]],
    shots: Dict[str, Any],
    cameras: Dict[str, Any],
    shot_for_image: Dict[str, Any],
    image_path_for: Any,
) -> int:
    """Moves each propagated mark (in place) onto the target matched from the
    user's marks. Returns how many were image-matched."""
    z = float(point[2])
    refs = []
    for obs in manual:
        shot_id = shot_for_image.get(str(obs.get("image_name") or ""))
        shot = shots.get(shot_id) if shot_id is not None else None
        cam = cameras.get(shot.get("camera")) if shot else None
        path = image_path_for(str(obs.get("image_name") or ""))
        img = _gray(path) if path else None
        if isinstance(cam, dict) and img is not None:
            refs.append((img, shot, cam, (float(obs["pixel_x"]), float(obs["pixel_y"]))))
    if not refs:
        return 0
    matched = 0
    for obs in propagated:
        name = str(obs.get("image_name") or "")
        shot_id = shot_for_image.get(name)
        shot = shots.get(shot_id) if shot_id is not None else None
        cam = cameras.get(shot.get("camera")) if shot else None
        path = image_path_for(name)
        img = _gray(path) if path and isinstance(cam, dict) else None
        if img is None:
            continue
        predicted = (float(obs["pixel_x"]), float(obs["pixel_y"]))
        hits = []
        for ref_img, ref_shot, ref_cam, mark in refs:
            try:
                hit = _match_one(img, ref_img, shot, cam, ref_shot, ref_cam, mark, predicted, z)
            except Exception:
                hit = None
            if hit:
                hits.append(hit)
        if not hits:
            continue
        xs = np.array([h["x"] for h in hits])
        ys = np.array([h["y"] for h in hits])
        if len(hits) > 1 and (np.ptp(xs) > MAX_DISAGREE_PX or np.ptp(ys) > MAX_DISAGREE_PX):
            continue
        obs["pixel_x"] = round(float(xs.mean()), 2)
        obs["pixel_y"] = round(float(ys.mean()), 2)
        obs["match_ncc"] = round(float(np.mean([h["ncc"] for h in hits])), 3)
        matched += 1
    return matched
