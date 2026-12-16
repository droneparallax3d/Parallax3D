# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GCPs inside the camera solution (bundle adjustment), as the old Parallax3D /
OpenSfM pipeline did: the photo GPS keeps the block's shape (with its constant
offset estimated as a bias), each GCP is a 3D point held to its surveyed
coordinate within a few cm, and its image marks pull the cameras that see it.
Intrinsics stay as the first solve calibrated them.

Small and dependency-light: scipy least_squares on the cameras, a subset of
the tie points, the GCPs and the GPS bias, with a sparse finite-difference
Jacobian (each residual touches one camera and one point)."""
import os
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

from .common import log, warn

MAX_TIE_POINTS = 12000
SIGMA_PX = 1.0           # tie-point reprojection (SfM working photo pixels)
SIGMA_MARK_PX = 1.5      # a hand-placed GCP mark is looser than a SIFT match
SIGMA_GCP_XY = 0.02
SIGMA_GCP_Z = 0.02
MIN_GPS_SIGMA = 0.03


def _rot(w):
    """Rodrigues for many vectors (n, 3) -> (n, 3, 3)."""
    th = np.linalg.norm(w, axis=1)[:, None, None]
    k = np.where(th[..., 0] > 1e-12, w / np.maximum(th[..., 0], 1e-12), 0.0)
    K = np.zeros((len(w), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 2] = -k[:, 2], k[:, 1], -k[:, 0]
    K[:, 1, 0], K[:, 2, 0], K[:, 2, 1] = k[:, 2], -k[:, 1], k[:, 0]
    I = np.eye(3)[None]
    return I + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def _project(R, C, K, dist, X, fish=None):
    """per-observation camera R (n,3,3), C (n,3), K (n,3,3), dist (n,4) or (n,5) with k3, points X (n,3);
    fish (n,) True where the camera is a fisheye (dist = k1 k2 k3 k4)."""
    Xc = np.einsum('nij,nj->ni', R, X - C)
    z = np.where(np.abs(Xc[:, 2]) < 1e-9, 1e-9, Xc[:, 2])
    x, y = Xc[:, 0] / z, Xc[:, 1] / z
    k1, k2, p1, p2 = dist[:, 0], dist[:, 1], dist[:, 2], dist[:, 3]
    k3 = dist[:, 4] if dist.shape[1] > 4 else 0.0
    r2 = x * x + y * y
    rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    if fish is not None and np.any(fish):
        r = np.sqrt(r2); th = np.arctan(r); t2 = th * th
        thd = th * (1 + t2 * (k1 + t2 * (k2 + t2 * (p1 + t2 * p2))))
        s = np.where(r > 1e-12, thd / np.where(r > 1e-12, r, 1.0), 1.0)
        xd = np.where(fish, x * s, xd); yd = np.where(fish, y * s, yd)
    return np.column_stack([K[:, 0, 0] * xd + K[:, 0, 2], K[:, 1, 1] * yd + K[:, 1, 2]])


def load_ties(sfm_dir, cams, max_points=MAX_TIE_POINTS):
    """Tie points + their observations from the COLMAP model, in the map frame of `cams`
    (the model is placed by the exact similarity between its camera centres and cams)."""
    import pycolmap
    from . import geo
    model = os.path.join(sfm_dir, 'model')
    if not os.path.isdir(model):
        best, best_n = None, -1
        sp = os.path.join(sfm_dir, 'sparse')
        for d in (sorted(os.listdir(sp)) if os.path.isdir(sp) else []):
            try:
                r = pycolmap.Reconstruction(os.path.join(sp, d))
            except Exception:  # noqa: BLE001
                continue
            if r.num_reg_images() > best_n:
                best, best_n = r, r.num_reg_images()
        rec = best
    else:
        rec = pycolmap.Reconstruction(model)
    if rec is None:
        return None
    names = {im.name: iid for iid, im in rec.images.items()}
    common = [n for n in cams if n in names]
    if len(common) < 3:
        return None
    A = np.array([rec.images[names[n]].projection_center() for n in common])
    B = np.array([cams[n]['C'] for n in common])
    s, R, t = geo.umeyama(A, B)
    if np.abs((s * (R @ A.T)).T + t - B).max() > 0.05:
        return None                     # the model on disk is not the solution in sfm.json
    pts = []
    for pid, p in rec.points3D.items():
        if p.track.length() >= 3:
            pts.append((p.error, pid))
    pts.sort()
    if len(pts) > max_points:
        step = len(pts) / float(max_points)
        pts = [pts[int(i * step)] for i in range(max_points)]
    idn = {iid: im.name for iid, im in rec.images.items()}
    X, obs_p, obs_c, obs_xy = [], [], [], []
    for k, (_, pid) in enumerate(pts):
        p = rec.points3D[pid]
        X.append(s * (R @ p.xyz) + t)
        for el in p.track.elements:
            n = idn[el.image_id]
            if n not in cams:
                continue
            obs_p.append(k); obs_c.append(n); obs_xy.append(rec.images[el.image_id].points2D[el.point2D_idx].xy)
    return dict(X=np.array(X), p=np.array(obs_p), c=obs_c, xy=np.array(obs_xy, float))


def adjust(cams, ties, gps, gcps, marks, exclude=(), sigma_gps=(1.0, 1.0)):
    """cams: name -> cam (map frame, SfM working size). gps: name -> GPS map position.
    gcps: label -> surveyed map XYZ. marks: list of (label, image, u, v) in working pixels.
    Returns (new cams, estimated GCP points, info)."""
    names = sorted(cams)
    ci = {n: i for i, n in enumerate(names)}
    ref = np.round(np.mean([cams[n]['C'] for n in names], 0))
    R0 = np.array([cams[n]['R'] for n in names])
    C0 = np.array([cams[n]['C'] for n in names]) - ref
    Kc = np.array([cams[n]['K'] for n in names])
    Dc = np.array([np.r_[np.asarray(cams[n]['dist'], float).ravel(), np.zeros(5)][:5] for n in names])
    Dc[np.array([str(cams[n].get('model') or '') == 'fisheye' for n in names]), 4] = 0.0   # fisheye: k1..k4 only
    Fc = np.array([str(cams[n].get('model') or '') == 'fisheye' for n in names])
    labels = sorted(l for l in gcps if l not in exclude)
    gi = {l: i for i, l in enumerate(labels)}
    G0 = np.array([gcps[l] for l in labels]) - ref if labels else np.zeros((0, 3))
    nc, npnt, ng = len(names), len(ties['X']), len(labels)
    X0 = ties['X'] - ref
    tc = np.array([ci[n] for n in ties['c']]); tp = ties['p']; txy = ties['xy']
    mk = [(gi[l], ci[im], u, v) for l, im, u, v in marks if l in gi and im in ci]
    mg = np.array([m[0] for m in mk], int); mc = np.array([m[1] for m in mk], int)
    mxy = np.array([[m[2], m[3]] for m in mk], float).reshape(-1, 2)
    gn = [n for n in names if n in gps]
    gc = np.array([ci[n] for n in gn], int)
    gp = np.array([gps[n] for n in gn], float) - ref
    sxy, sz = max(sigma_gps[0], MIN_GPS_SIGMA), max(sigma_gps[1], MIN_GPS_SIGMA)
    gsig = np.array([sxy, sxy, sz])
    bias0 = np.mean(C0[gc] - gp, 0) if len(gc) else np.zeros(3)
    o_cam, o_pt, o_g, o_b = 0, 6 * nc, 6 * nc + 3 * npnt, 6 * nc + 3 * npnt + 3 * ng
    nparam = o_b + 3

    def unpack(x):
        w = x[:6 * nc].reshape(nc, 6)
        R = R0 @ _rot(w[:, :3])
        return R, C0 + w[:, 3:], X0 + x[o_pt:o_g].reshape(npnt, 3), G0 + x[o_g:o_b].reshape(ng, 3), bias0 + x[o_b:]

    def fun(x):
        R, C, X, G, b = unpack(x)
        r1 = ((_project(R[tc], C[tc], Kc[tc], Dc[tc], X[tp], Fc[tc]) - txy) / SIGMA_PX).ravel()
        r2 = ((_project(R[mc], C[mc], Kc[mc], Dc[mc], G[mg], Fc[mc]) - mxy) / SIGMA_MARK_PX).ravel() if len(mg) else np.zeros(0)
        r3 = ((G - G0) / np.array([SIGMA_GCP_XY, SIGMA_GCP_XY, SIGMA_GCP_Z])).ravel()
        r4 = ((C[gc] - gp - b) / gsig).ravel()
        return np.concatenate([r1, r2, r3, r4])

    n1, n2, n3, n4 = 2 * len(tc), 2 * len(mg), 3 * ng, 3 * len(gc)
    J = lil_matrix((n1 + n2 + n3 + n4, nparam), dtype=np.int8)
    rows = np.arange(len(tc))
    for d in range(2):
        r = 2 * rows + d
        for k in range(6):
            J[r, 6 * tc + k] = 1
        for k in range(3):
            J[r, o_pt + 3 * tp + k] = 1
    rows = np.arange(len(mg))
    for d in range(2):
        r = n1 + 2 * rows + d
        for k in range(6):
            J[r, 6 * mc + k] = 1
        for k in range(3):
            J[r, o_g + 3 * mg + k] = 1
    for i in range(ng):
        for k in range(3):
            J[n1 + n2 + 3 * i + k, o_g + 3 * i + k] = 1
    for j, c in enumerate(gc):
        for k in range(3):
            J[n1 + n2 + n3 + 3 * j + k, 6 * c + 3 + k] = 1
            J[n1 + n2 + n3 + 3 * j + k, o_b + k] = 1
    t0 = time.time()
    sol = least_squares(fun, np.zeros(nparam), jac_sparsity=J.tocsr(), method='trf', loss='soft_l1', f_scale=3.0,
                        x_scale='jac', max_nfev=60, xtol=1e-10, ftol=1e-8)
    R, C, X, G, b = unpack(sol.x)
    from .camera import make_cam
    out = {n: make_cam(cams[n]['K'], cams[n]['dist'], R[i], C[i] + ref, cams[n]['w'], cams[n]['h'], cams[n].get('model'))
           for i, n in enumerate(names)}
    rp = sol.fun[:n1].reshape(-1, 2) * SIGMA_PX
    info = dict(seconds=time.time() - t0, nfev=sol.nfev, tie_rms_px=float(np.sqrt((rp ** 2).sum(1).mean())) if len(rp) else 0.0,
                gps_bias=(b).tolist(), status=int(sol.status))
    return out, {l: G[i] + ref for l, i in gi.items()}, info


# ---------------------------------------------------------------------------
def _work_px(c, W, H, u, v):
    """full-resolution pixel -> SfM working-photo pixel (same convention as camera.scaled)"""
    return (u + 0.5) * c['w'] / W - 0.5, (v + 0.5) * c['h'] / H - 0.5


def _triangulate(cams, full_size, observations):
    from . import geo
    from .camera import scaled, rays_world
    O, D = [], []
    for o in observations:
        if o['image'] not in cams:
            continue
        c = scaled(cams[o['image']], *full_size[o['image']])
        d = rays_world(c, [[o['x'], o['y']]])[0]
        O.append(c['C']); D.append(d / np.linalg.norm(d))
    if len(O) < 2:
        return None
    return geo.triangulate(O, D)[0]


def candidate(sfm_dir, cams, gps, residuals, full_size):
    """Bundle adjustment with the GCPs, plus its check points (each GCP left out of
    its own adjustment). `residuals` are gcp_correction's per-GCP entries (surveyed
    coordinate + raw-pixel marks). None when it cannot be done."""
    gcps = {r['label']: np.asarray(r['surveyed'], float) for r in residuals}
    obs = {r['label']: r['observations'] for r in residuals}
    if len(gcps) < 3:
        return None
    ties = load_ties(sfm_dir, cams)
    if not ties or len(ties['X']) < 100:
        return None
    marks = []
    for l, ob in obs.items():
        for o in ob:
            if o['image'] in cams:
                W, H = full_size[o['image']]
                u, v = _work_px(cams[o['image']], W, H, o['x'], o['y'])
                marks.append((l, o['image'], u, v))
    gn = [n for n in cams if n in gps]
    res = np.array([cams[n]['C'] - np.asarray(gps[n], float) for n in gn])
    rc = res - res.mean(0)
    keep = np.linalg.norm(rc, axis=1) <= 3 * max(float(np.median(np.linalg.norm(rc, axis=1))), 1e-6)
    sig = (float(np.sqrt((rc[keep, :2] ** 2).sum(1).mean() / 2)), float(np.sqrt((rc[keep, 2] ** 2).mean())))
    gps_in = {n: gps[n] for n, k in zip(gn, keep) if k}
    t0 = time.time()
    # the full adjustment and one per left-out GCP, side by side
    jobs = [()] + [(l,) for l in sorted(gcps)]
    from .common import cpu_count
    nw = max(1, min(len(jobs), cpu_count()))
    results = {}
    if nw > 1:
        import multiprocessing as mp
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(nw, mp_context=mp.get_context('spawn')) as ex:
            futs = {ex.submit(adjust, cams, ties, gps_in, gcps, marks, ex_, sig): ex_ for ex_ in jobs}
            for f in futs:
                results[futs[f]] = f.result()
    else:
        for ex_ in jobs:
            results[ex_] = adjust(cams, ties, gps_in, gcps, marks, exclude=ex_, sigma_gps=sig)
    new, _, info = results[()]
    fit, loo = {}, {}
    for l in gcps:
        X = _triangulate(new, full_size, obs[l])
        if X is not None:
            fit[l] = X - gcps[l]
        X = _triangulate(results[(l,)][0], full_size, obs[l])
        if X is not None:
            loo[l] = X - gcps[l]
    if len(loo) < len(gcps) or len(fit) < len(gcps):
        return None
    L = np.array(list(loo.values()))
    info.update(seconds_total=time.time() - t0, gps_sigma=list(sig), tie_points=int(len(ties['X'])))
    return dict(cams=new, fit=fit, loo=loo, loo_rms3=float(np.sqrt((L ** 2).sum(1).mean())), info=info)
