# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GCP mark-quality meter.

While the user clicks a GCP target in photos, this tells them two things:

1. Do the clicks agree? Every click is checked against where the user's OTHER
   clicks say the target must appear in that photo (the target is located from
   the other clicks through the solved cameras and projected back). A click
   within TOLERANCE_PX (3 px) of that spot agrees; one further away is
   reported with its distance, and it does not raise the meter.

2. Are there enough of them? From the agreeing clicks the target's 3D position
   is located, and its uncertainty is computed from the camera geometry and
   the click scatter. A GCP far from the cameras, seen at narrow angles, or
   clicked loosely needs more photos; one seen steeply from several flight
   lines needs few. The number of photos still needed is the one that brings
   the uncertainty down to the target accuracy (max of 2 cm and half the
   ground pixel size), assuming the next clicks are as careful as the
   current ones (uncertainty falls as 1/sqrt(photos)).

The meter is 100% only when at least MIN_MARKS clicks all agree within
TOLERANCE_PX and the position is located to the target accuracy. It does not
ask the user to click every photo: it says when enough is enough.

Works on the project's last camera solution (the GPS-only run is enough). It
reads files only; nothing is written.
"""
from __future__ import annotations

import math
import os
from typing import Any, Dict, List, Optional

import numpy as np

TOLERANCE_PX = 3.0
MIN_MARKS = 3
PIXEL_NOISE_FLOOR = 0.7       # a careful click is still ~0.5-1 px off
MIN_TARGET_M = 0.02           # survey-grade GCP accuracy
JACOBIAN_STEP_M = 0.01


def _project(gd, point: np.ndarray, mark: Dict[str, Any]):
    res = gd.project(np.asarray(point, dtype=np.float64), mark["shot"], mark["camera"])
    return None if res is None else np.array(res[:2])


def _locate(gd, marks: List[Dict[str, Any]]) -> Optional[np.ndarray]:
    return gd.triangulate([m["ray"] for m in marks]) if len(marks) >= 2 else None


def _jacobian(gd, point: np.ndarray, mark: Dict[str, Any]) -> Optional[np.ndarray]:
    """d(pixel)/d(point) of one click's photo at the point (2x3)."""
    base = _project(gd, point, mark)
    if base is None:
        return None
    J = np.zeros((2, 3))
    for k in range(3):
        step = np.zeros(3)
        step[k] = JACOBIAN_STEP_M
        moved = _project(gd, point + step, mark)
        if moved is None:
            return None
        J[:, k] = (moved - base) / JACOBIAN_STEP_M
    return J


def _covariance(gd, point: np.ndarray, marks: List[Dict[str, Any]], sigma_px: float) -> Optional[np.ndarray]:
    """Covariance (m^2) of the point located from these clicks."""
    normal = np.zeros((3, 3))
    for m in marks:
        J = _jacobian(gd, point, m)
        if J is not None:
            normal += J.T.dot(J)
    if np.linalg.cond(normal) > 1e12:
        return None
    return sigma_px ** 2 * np.linalg.inv(normal)


def _check_click(gd, mark: Dict[str, Any], others: List[Dict[str, Any]]):
    """(distance px, allowed px) of one click from where the other clicks put
    the target. The allowance is TOLERANCE_PX plus what the other clicks'
    own geometry leaves uncertain in this photo (two nearly parallel views
    pin the target loosely, so their prediction is loose too)."""
    ref = _locate(gd, others)
    if ref is None:
        return float("inf"), TOLERANCE_PX
    proj = _project(gd, ref, mark)
    if proj is None:
        return float("inf"), TOLERANCE_PX
    err = float(np.linalg.norm(proj - mark["uv"]))
    allowed = TOLERANCE_PX
    cov = _covariance(gd, ref, others, PIXEL_NOISE_FLOOR)
    J = _jacobian(gd, ref, mark)
    if cov is not None and J is not None:
        allowed += 2.0 * float(math.sqrt(max(0.0, np.trace(J.dot(cov).dot(J.T)))))
    return err, allowed


def _uncertainty(gd, point: np.ndarray, marks: List[Dict[str, Any]], sigma_px: float) -> Optional[Dict[str, float]]:
    """1-sigma position uncertainty (metres) of the point located from these
    clicks, by linearising each click's projection around the point."""
    cov = _covariance(gd, point, marks, sigma_px)
    if cov is None:
        return None
    return {
        "total": float(math.sqrt(max(0.0, np.trace(cov)))),
        "horizontal": float(math.sqrt(max(0.0, cov[0, 0] + cov[1, 1]))),
        "vertical": float(math.sqrt(max(0.0, cov[2, 2]))),
    }


def mark_meter(project_path: str, dataset_name: str, label: str,
               observations: List[Dict[str, Any]], target_accuracy_m: Optional[float] = None) -> Dict[str, Any]:
    """Meter for one GCP from the photos the USER clicked (not the automatic
    marks). observations: [{image_name, pixel_x, pixel_y}] in the editor's
    pixels (EXIF-corrected, as marks are stored)."""
    import api.gcps as gcps
    import api.gcp_detect as gd

    root = gcps.dataset_root(project_path, dataset_name)
    images_path = gcps.images_dir(project_path, dataset_name)
    result: Dict[str, Any] = {
        "label": label, "percent": 0, "marks": len(observations or []), "agreeing": 0,
        "more_needed": MIN_MARKS, "tolerance_px": TOLERANCE_PX, "per_mark": [], "available": True,
    }
    ctx = gcps._cached_reconstruction(root)
    if not ctx:
        result.update(available=False, message="Process the project once (GPS only is enough) to use the meter.")
        return result
    recon = ctx["recon"]
    shots = recon.get("shots") or {}
    cameras = recon.get("cameras") or {}
    by_image = gcps._shot_lookup(shots, images_path)

    marks: List[Dict[str, Any]] = []
    for obs in observations or []:
        name = str(obs.get("image_name") or "")
        shot_id = by_image.get(name)
        shot = shots.get(shot_id) if shot_id is not None else None
        camera = cameras.get(shot.get("camera")) if shot else None
        u, v = gcps._to_float(obs.get("pixel_x")), gcps._to_float(obs.get("pixel_y"))
        if not isinstance(camera, dict) or u is None or v is None:
            result["per_mark"].append({"image_name": name, "error_px": None, "agrees": None,
                                       "note": "photo not in the camera solution"})
            continue
        ray = gd.ray_from_pixel(u, v, shot, camera)
        if ray is None:
            continue
        marks.append({"name": name, "uv": np.array([u, v]), "shot": shot, "camera": camera, "ray": ray})

    n = len(marks)
    if n == 0:
        result["message"] = "Click the GCP target in one photo to start."
        return result
    if n == 1:
        result.update(percent=10, more_needed=MIN_MARKS - 1,
                      message="Good start. Click the same target in %d more photos." % (MIN_MARKS - 1))
        result["per_mark"] = [{"image_name": marks[0]["name"], "error_px": None, "agrees": None}]
        return result

    point = _locate(gd, marks)
    if point is None:
        result.update(percent=10, message="These photos look at the target from almost the same spot -- "
                                          "click it in a photo from another flight line.")
        return result

    # Each click against where the OTHER clicks put the target. A click that
    # clearly disagrees is set aside one at a time (worst first), so one bad
    # click cannot make all the good ones look wrong.
    active = list(range(n))
    while len(active) > 2:
        checks = {i: _check_click(gd, marks[i], [marks[j] for j in active if j != i]) for i in active}
        worst = max(active, key=lambda i: checks[i][0] - checks[i][1])
        if checks[worst][0] > checks[worst][1]:
            active.remove(worst)
            continue
        break
    final = {}
    for i in range(n):
        others = [marks[j] for j in active if j != i]
        if len(others) >= 2:
            final[i] = _check_click(gd, marks[i], others)
        else:
            # Two clicks only: each against the target the pair locates.
            proj = _project(gd, point, marks[i])
            final[i] = (float(np.linalg.norm(proj - marks[i]["uv"])) if proj is not None else float("inf"),
                        TOLERANCE_PX)
    agree = [marks[i] for i in range(n) if final[i][0] <= final[i][1]]
    for i, m in enumerate(marks):
        err, allowed = final[i]
        result["per_mark"].append({
            "image_name": m["name"],
            "error_px": None if not math.isfinite(err) else round(err, 1),
            "allowed_px": round(allowed, 1),
            "agrees": bool(err <= allowed),
        })
    result["agreeing"] = len(agree)

    if len(agree) >= 2:
        point = _locate(gd, agree) if _locate(gd, agree) is not None else point
    used = agree if len(agree) >= 2 else marks
    residuals = []
    for m in used:
        proj = _project(gd, point, m)
        if proj is not None:
            residuals.append(float(np.linalg.norm(proj - m["uv"])))
    sigma_px = max(PIXEL_NOISE_FLOOR, float(math.sqrt(np.mean(np.square(residuals)))) if residuals else 1.0)
    unc = _uncertainty(gd, point, used, sigma_px)

    depths, gsds = [], []
    for m in used:
        res = gd.project(point, m["shot"], m["camera"])
        if res is not None:
            g = gd.gsd_at(res[2], m["camera"])
            if g:
                gsds.append(float(g))
    gsd = float(np.median(gsds)) if gsds else None
    target = float(target_accuracy_m) if target_accuracy_m else max(MIN_TARGET_M, 0.5 * gsd if gsd else MIN_TARGET_M)

    visible = len(gcps._project_into_photos(point, ctx, images_path, limit=500))
    n_ok = len(agree)
    if unc is None:
        precision = 0.0
        needed_total = max(MIN_MARKS, n_ok + 2)
    else:
        precision = min(1.0, target / max(unc["total"], 1e-6))
        needed_total = max(MIN_MARKS, int(math.ceil(len(used) * (unc["total"] / target) ** 2)))
    more = max(0, needed_total - n_ok)
    capped = False
    if visible and n_ok + more > visible:
        more = max(0, visible - n_ok)
        capped = True

    count_factor = min(1.0, n_ok / float(MIN_MARKS))
    consistency = n_ok / float(n)
    percent = 100.0 * precision * count_factor * consistency
    if n_ok < n or n_ok < MIN_MARKS or precision < 1.0:
        percent = min(percent, 95.0)
    percent = int(round(percent))

    bad = [p for p in result["per_mark"] if p.get("agrees") is False]
    if bad:
        worst = max(bad, key=lambda p: p["error_px"] or 0)
        message = ("Click in %s is %s px from where your other clicks put the target -- re-check it "
                   "(it counts once it is within %s px)."
                   % (worst["image_name"], worst["error_px"], worst.get("allowed_px", TOLERANCE_PX)))
    elif more > 0:
        message = "Clicks agree. Click the target in about %d more photo%s for a %.0f cm result." % (
            more, "" if more == 1 else "s", target * 100)
        if capped:
            message += " (that is every photo that sees it -- prefer photos from other flight lines)"
    else:
        message = "Enough: %d clicks agree within %.0f px; the target is located to about %.1f cm." % (
            n_ok, TOLERANCE_PX, (unc["total"] if unc else 0) * 100)

    result.update({
        "percent": percent,
        "more_needed": more,
        "message": message,
        "uncertainty_m": None if unc is None else {k: round(v, 4) for k, v in unc.items()},
        "target_m": round(target, 4),
        "gsd_m": None if gsd is None else round(gsd, 4),
        "click_scatter_px": round(sigma_px, 2),
        "photos_seeing_target": visible,
    })
    return result
