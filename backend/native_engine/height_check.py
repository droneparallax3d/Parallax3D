# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Drone-height check for straight-down flights (runs right after camera solving, before georeferencing).

Over flat ground photographed straight down, the photos cannot tell a longer lens from higher up apart
from a shorter lens from lower down: the solved focal can drift (measured on public DJI Phantom 3 flights:
15-37 % off the lens spec) and every height in the model is then stretched by the same factor, so the
ground lands metres too high or too low. Drones that record their height above the take-off point
(DJI XMP RelativeAltitude) settle it:

    model height  = cameras above the ground plane of the tie points, in metres (scale from photo GPS)
    drone height  = median RelativeAltitude
    if the ground is flat (relief < 15 % of the height) and the two differ by more than 5 %:
        stretch all heights by drone/model about the ground plane, scale the focal by the same factor
        (the exact ambiguity), then bundle adjustment with the focal held; distortion and poses refine.
    The fix is kept only if afterwards the model height matches and the reprojection error did not grow.

Skipped when: GCPs are given (they fix heights properly), photos carry no RelativeAltitude, the flight
is not straight down, the ground is not flat, more than one camera model, or processing option
height_check is false. Nothing is written to photos; the result goes to sfm.json 'height_check'.
"""
import os
import re

import numpy as np

from .common import log, warn

MAX_DIFF = 0.05          # model vs drone height: larger relative difference = focal drift
MAX_RELIEF = 0.15        # ground relief / height: above this the take-off height is no good reference
MAX_TILT_DEG = 15.0      # median camera tilt from straight down


def _relalt(path):
    try:
        with open(path, 'rb') as fh:
            blob = fh.read(400000)
    except OSError:
        return None
    m = (re.search(rb'RelativeAltitude="([+\-0-9.]+)"', blob)
         or re.search(rb'RelativeAltitude>([+\-0-9.]+)<', blob))
    try:
        return float(m.group(1)) if m else None
    except ValueError:
        return None


def _centres(rec):
    out = {}
    for im in rec.images.values():
        out[im.name] = np.asarray(im.projection_center(), float)
    return out


def _measure(rec, names, pos, rel):
    """(model height m, drone height m, relief m, median tilt deg, plane point, plane normal, scale)"""
    X = np.array([p.xyz for p in rec.points3D.values()], float)
    if len(X) > 200000:
        X = X[np.random.default_rng(0).choice(len(X), 200000, replace=False)]
    cen = _centres(rec)
    keys = [n for n in names if n in cen]
    C = np.array([cen[n] for n in keys])
    m = np.median(X, 0)
    _, _, Vt = np.linalg.svd(X - m, full_matrices=False)
    nrm = Vt[2]
    if np.dot(C.mean(0) - m, nrm) < 0:
        nrm = -nrm
    tilts = []
    for im in rec.images.values():
        if im.name in rel:
            Rm = im.cam_from_world().rotation.matrix()
            tilts.append(np.degrees(np.arccos(np.clip(-Rm[2] @ nrm, -1, 1))))
    # metres per model unit from the photo GPS (horizontal distances)
    proj = C - np.outer((C - m) @ nrm, nrm)
    G = np.array([pos[n][:2] for n in keys], float)
    rng = np.random.default_rng(1)
    i = rng.integers(0, len(keys), 4000); j = rng.integers(0, len(keys), 4000)
    dm = np.linalg.norm(proj[i] - proj[j], axis=1); dg = np.linalg.norm(G[i] - G[j], axis=1)
    ok = (dm > 1e-9) & (dg > 5.0)
    if ok.sum() < 20:
        return None
    s = float(np.median(dg[ok] / dm[ok]))
    hmod = s * float(np.median((C - m) @ nrm))
    hdr = float(np.median([rel[n] for n in keys]))
    h = (X - m) @ nrm
    relief = s * float(np.percentile(h, 95) - np.percentile(h, 5))
    return hmod, hdr, relief, float(np.median(tilts)) if tilts else 90.0, m, nrm, s


def check_and_fix(pycolmap, rec, folder, pos, has_gcps, P):
    """Returns (reconstruction, info dict or None). The reconstruction is changed in place only when the
    fix is kept."""
    if P.get('height_check') is False:
        return rec, None
    if has_gcps:
        return rec, dict(action='skipped: GCPs fix the heights')
    names = [im.name for im in rec.images.values() if im.name in pos]
    rel = {}
    for n in names:
        v = _relalt(os.path.join(folder, n))
        if v is not None and v > 5:
            rel[n] = v
    if len(rel) < max(10, 0.8 * len(names)):
        return rec, None                       # not a drone with a recorded take-off height
    info = dict(photos_with_height=len(rel))
    if len(rec.cameras) != 1:
        info['action'] = 'skipped: more than one camera'
        log('Drone height check: skipped (more than one camera model)')
        return rec, info
    if rec.num_points3D() < 200:
        info['action'] = 'skipped: too few tie points'
        return rec, info
    got = _measure(rec, list(rel), pos, rel)
    if got is None:
        info['action'] = 'skipped: photo positions too close together'
        return rec, info
    hmod, hdr, relief, tilt, m, nrm, s = got
    info.update(model_height_m=round(hmod, 2), drone_height_m=round(hdr, 2), ground_relief_m=round(relief, 1),
                tilt_deg=round(tilt, 1), difference_pct=round((hmod / hdr - 1) * 100, 1))
    base = 'Drone height check: model %.1f m above ground, drone recorded %.1f m (%+.1f %%), ground relief %.1f m, tilt %.0f deg' \
           % (hmod, hdr, (hmod / hdr - 1) * 100, relief, tilt)
    if tilt > MAX_TILT_DEG:
        info['action'] = 'skipped: photos not straight down'
        log(base + ' - not a straight-down flight, nothing changed')
        return rec, info
    if relief > MAX_RELIEF * hdr:
        info['action'] = 'skipped: ground not flat enough'
        log(base + ' - ground not flat enough to use the take-off height, nothing changed')
        return rec, info
    if abs(hmod / hdr - 1) <= MAX_DIFF:
        info['action'] = 'ok'
        log(base + ' - agrees')
        return rec, info

    # ---- fix: stretch heights about the ground plane by k, focal by k, then BA with the focal held ----
    k = hdr / hmod
    cam = next(iter(rec.cameras.values()))
    f0 = float(cam.mean_focal_length())
    try:
        backup = pycolmap.Reconstruction(rec)
    except Exception as exc:  # noqa: BLE001
        info['action'] = 'skipped: could not copy the solution (%s)' % exc
        log(base + ' - not corrected (no safe copy of the solution)')
        return rec, info
    err0 = float(rec.compute_mean_reprojection_error())
    def stretch(k, m, nrm):
        for p in rec.points3D.values():
            x = np.asarray(p.xyz, float)
            p.xyz = x + (k - 1.0) * float((x - m) @ nrm) * nrm
        for im in rec.images.values():
            Rm = im.cam_from_world().rotation.matrix()
            Cn = np.asarray(im.projection_center(), float)
            Cn = Cn + (k - 1.0) * float((Cn - m) @ nrm) * nrm
            im.frame.rig_from_world = pycolmap.Rigid3d(pycolmap.Rotation3d(Rm), -Rm @ Cn)
        cam_ = next(iter(rec.cameras.values()))
        par = np.array(cam_.params, float)
        for i in cam_.focal_length_idxs():
            par[i] *= k
        cam_.params = par
        o = pycolmap.BundleAdjustmentOptions()
        o.refine_focal_length = False
        o.refine_principal_point = False
        o.refine_extra_params = True
        pycolmap.bundle_adjustment(rec, o)

    again = None
    try:
        for _ in range(3):          # each pass lands within a few % of the drone height; repeat to settle
            stretch(k, m, nrm)
            again = _measure(rec, list(rel), pos, rel)
            if again is None or abs(again[0] / hdr - 1) <= 0.01:
                break
            k, m, nrm = hdr / again[0], again[4], again[5]
        err1 = float(rec.compute_mean_reprojection_error())
        ok = again is not None and abs(again[0] / hdr - 1) <= 0.02 and err1 <= max(err0 * 1.25, err0 + 0.1)
    except Exception as exc:  # noqa: BLE001
        warn('drone height fix failed (%s); camera solution kept as solved' % exc)
        ok, err1, again = False, float('nan'), None
    f1 = float(next(iter(rec.cameras.values())).mean_focal_length())
    info.update(focal_before_px=round(f0, 2), focal_after_px=round(f1, 2), reprojection_before_px=round(err0, 4),
                reprojection_after_px=round(err1, 4), model_height_after_m=round(again[0], 2) if again else None)
    if ok:
        info['action'] = 'focal corrected'
        log(base + ' - focal corrected %.1f -> %.1f px (%+.1f %%), reprojection %.3f -> %.3f px'
            % (f0, f1, (f1 / f0 - 1) * 100, err0, err1))
        return rec, info
    info['action'] = 'fix rejected, solution kept'
    log(base + ' - correction did not hold (reprojection %.3f -> %.3f px), camera solution kept as solved' % (err0, err1))
    return backup, info
