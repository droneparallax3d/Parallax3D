# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""True orthomosaic from my DSM:
- each ground cell looked at from every photo; hidden views rejected (z-buffer)
- best (most vertical) view per cell, seams moved through areas where photos agree
- global exposure gains + smooth local colour fields (vignetting / sun hot-spot)
- full-resolution pixels from the original photos, multiband blending, parallel tiles
- straight building edges (default, 20 Nov 2026): around height steps (walls, roof edges) the photo is
  draped on a smooth ramp, the occlusion rule is relaxed and seams are kept off the edges, so a whole
  building edge comes from one photo (no torn walls); seam masks are bilinear (no blocky seam steps).
  PARALLAX3D_ORTHO_EDGES=classic gives the previous behaviour."""
import os
import warnings
import time
import math
import zipfile
import multiprocessing as mp
from collections import OrderedDict

import numpy as np
import cv2
import rasterio
from rasterio.transform import from_origin
from rasterio.windows import Window

from .common import log, warn, read_json, write_json, workers_for, imread_raw, imwrite, cpu_count, safe_replace
from .common import set_worker_threads, worker_cv_threads
from .camera import make_cam, scaled, project, undistort_px

KC = 5            # candidate photos kept per coarse cell
TILE = 2048
PAD = 192
LEVELS = 6
_G = {}
# cells no candidate photo sees give an all-NaN median: expected, not an error (it filled the log before)
warnings.filterwarnings('ignore', message='All-NaN slice encountered', category=RuntimeWarning)

# straight building edges (see the module note); sizes in metres so every preset behaves the same
EDGES = os.environ.get('PARALLAX3D_ORTHO_EDGES', 'straight').strip().lower() != 'classic'
EDGE_STEP_M = 0.5        # height jump that marks a building edge / wall
EDGE_SEAM_BAND_M = 0.9   # seams are kept this far away from an edge
EDGE_SEAM_COST = 30.0    # extra cost of a seam inside that band
EDGE_RAMP_BAND_M = 0.6   # half-width of the smooth draping ramp around an edge
EDGE_RAMP_SIGMA_M = 1.5  # smoothness of that ramp
EDGE_MIN_PATCH_M2 = 1.0  # one-photo patches smaller than this take a neighbouring photo
EDGE_MEASURED_MIN = 0.6  # only where at least this share of the surface nearby was measured by stereo
EDGE_MEASURED_WIN_M = 1.5


# ---------------------------------------------------------------------------
def _reliable(measured, res):
    """share of measured surface cells around each cell (window EDGE_MEASURED_WIN_M)"""
    k = max(3, int(round(EDGE_MEASURED_WIN_M / res)) | 1)
    return cv2.blur(measured.astype(np.float32), (k, k))


def _smooth_surface(D, res=None, measured=None, with_ramp=False):
    raw = D.astype(np.float32)
    D = raw
    for _ in range(2):
        D = cv2.bilateralFilter(D, 15, 0.35, 5.0)
    wt = None
    if EDGES and res:
        # smooth ramp inside a band around height steps: straight edges instead of torn ones
        k3 = np.ones((3, 3), np.uint8)
        step = ((cv2.dilate(D, k3) - cv2.erode(D, k3)) > EDGE_STEP_M).astype(np.uint8)
        wid = max(1.0, EDGE_RAMP_BAND_M / res)
        k = int(2 * round(wid) + 1)
        band = cv2.dilate(step, np.ones((k, k), np.uint8)).astype(np.float32)
        wt = np.clip(cv2.GaussianBlur(band, (0, 0), max(1.0, wid / 2)) * 1.5, 0, 1)
        if measured is not None:
            # only where the stereo measured the surface; interpolated gaps keep the previous draping
            rel = np.clip((_reliable(measured, res) - (EDGE_MEASURED_MIN - 0.15)) / 0.3, 0, 1)
            wt *= cv2.GaussianBlur(rel, (0, 0), max(1.0, wid / 2))
        G = cv2.GaussianBlur(raw, (0, 0), max(1.0, EDGE_RAMP_SIGMA_M / res))
        D = (D * (1 - wt) + G * wt).astype(np.float32)
    if with_ramp:
        return D, wt
    return D


def _dsm_at(D, x0, y1, res, X, Y):
    c = ((X - x0) / res - 0.5).astype(np.float32)
    r = ((y1 - Y) / res - 0.5).astype(np.float32)
    return cv2.remap(D, c, r, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def _cams_full(sfm):
    cams = {}
    for n, c in sfm['cams'].items():
        cam = make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model'))
        cams[n] = dict(sfm=cam, full=scaled(cam, *sfm['full_size'][n]))
    return cams


def flight_gsd(sfm, ground):
    g = (sfm.get('gsd') or {}).get('average_m')     # from the tie points (sfm.py, T4.3): right for oblique photos too
    if g and g > 0:
        return float(g)
    vals = []
    for n, c in sfm['cams'].items():
        f_full = c['K'][0][0] * sfm['full_size'][n][0] / c['w']
        h = c['C'][2] - ground
        if h > 1:
            vals.append(h / f_full)
    return float(np.median(vals)) if vals else 0.02


# ---------------------------------------------------------------------------
def prepare(paths, P, sfm):
    """coarse view selection, colour balance and seams (main process)"""
    t0 = time.time()
    s = np.load(os.path.join(paths.work, 'surface.npz'))
    x0, y1, R = float(s['x0']), float(s['y1']), float(s['res'])
    meas = s['measured'] if 'measured' in s.files else None
    D, ramp = _smooth_surface(s['dsm'], R, meas, with_ramp=True); FP = s['footprint']
    DH, DW = D.shape
    ground = float(np.median(D[FP])) if FP.any() else float(np.median(D))
    gsd = flight_gsd(sfm, ground)
    GSD = round(max(gsd * P['ortho_factor'], 0.005), 3)
    if P.get('ortho_res_abs'):
        # Processing options > Resolution Custom (cm/px)
        GSD = round(max(float(P['ortho_res_abs']), 0.005), 3)
    COARSE = max(8 * GSD, 0.10)
    f = max(1, int(round(COARSE / GSD))); COARSE = f * GSD
    OW = int(DW * R / GSD); OH = int(DH * R / GSD)
    CW, CH = OW // f + 1, OH // f + 1
    log('Building 2D map: orthophoto generation at %.1f cm (flight GSD %.1f cm), %d x %d px' % (GSD * 100, gsd * 100, OW, OH))
    cams = _cams_full(sfm)
    names = sorted(cams)
    N = len(names)
    cr = np.arange(CH); cc = np.arange(CW)
    cfoot = cv2.resize(FP.astype(np.uint8), (CW, CH), interpolation=cv2.INTER_NEAREST) > 0
    eband = None
    if EDGES:
        # building-edge band on the coarse grid, from the unsmoothed surface
        k3 = np.ones((3, 3), np.uint8)
        Draw = s['dsm'].astype(np.float32)
        stp_f = ((cv2.dilate(Draw, k3) - cv2.erode(Draw, k3)) > EDGE_STEP_M).astype(np.float32)
        eb = cv2.resize(stp_f, (CW, CH), interpolation=cv2.INTER_AREA) > 0.05
        kd = 2 * max(1, int(round(EDGE_SEAM_BAND_M / COARSE))) + 1
        eband = cv2.dilate(eb.astype(np.uint8), np.ones((kd, kd), np.uint8)) > 0
        erel = eband
        if meas is not None:
            rel_c = cv2.resize(_reliable(meas, R), (CW, CH), interpolation=cv2.INTER_AREA) >= EDGE_MEASURED_MIN
            erel = eband & rel_c
        log('orthophoto: straight building edges on (%.0f%% of the area near a height step)' % (100 * eband[cfoot].mean() if cfoot.any() else 0))
    TOPA = np.full((KC, CH, CW), 90.0, np.float16)
    TOPI = np.full((KC, CH, CW), -1, np.int16)
    TOPC = np.zeros((KC, CH, CW, 3), np.uint8)
    step = 2
    gr, gc = np.mgrid[0:DH:step, 0:DW:step]
    gm = FP[::step, ::step]
    GX = x0 + (gc[gm] + 0.5) * R; GY = y1 - (gr[gm] + 0.5) * R; GZ = D[::step, ::step][gm]
    del gr, gc
    # T12.15: the per-photo part (footprint, z-buffer, angles, colours) does not depend on the other photos,
    # so it runs in parallel threads; the top-K merge stays in photo order, so the result is the same
    def _view_one(i):
        n = names[i]
        c = cams[n]['sfm']
        # ground footprint of this photo (bbox), to work on a small window only
        corners = np.array([[0, 0], [c['w'], 0], [0, c['h']], [c['w'], c['h']]], float)
        und = undistort_px(c, corners.reshape(-1, 2))
        rays = np.column_stack([und, np.ones(4)]) @ c['R']
        ok = rays[:, 2] < -1e-3
        if not ok.all():
            return None
        lam = (ground - c['C'][2]) / rays[:, 2]
        fx = c['C'][0] + lam * rays[:, 0]; fy = c['C'][1] + lam * rays[:, 1]
        m = 0.35 * max(fx.max() - fx.min(), fy.max() - fy.min())
        bx0, bx1, by0, by1 = fx.min() - m, fx.max() + m, fy.min() - m, fy.max() + m
        c0 = max(0, int((bx0 - x0) / COARSE)); c1 = min(CW, int((bx1 - x0) / COARSE) + 1)
        r0 = max(0, int((y1 - by1) / COARSE)); r1 = min(CH, int((y1 - by0) / COARSE) + 1)
        if c1 <= c0 or r1 <= r0:
            return None
        # z-buffer of the surface seen by this photo
        sel = (GX >= bx0) & (GX <= bx1) & (GY >= by0) & (GY <= by1)
        u, v, z = project(c, np.column_stack([GX[sel], GY[sel], GZ[sel]]))
        zs = 0.5
        zw, zh = int(c['w'] * zs), int(c['h'] * zs)
        ui = (u * zs).astype(np.int64); vi = (v * zs).astype(np.int64)
        okz = (z > 0) & (ui >= 0) & (vi >= 0) & (ui < zw) & (vi < zh)
        zb = np.full(zh * zw, np.inf, np.float32)
        np.minimum.at(zb, vi[okz] * zw + ui[okz], z[okz].astype(np.float32))
        zb = cv2.erode(zb.reshape(zh, zw), np.ones((3, 3), np.uint8))
        # coarse cells in the window
        CX = x0 + (cc[c0:c1][None, :] + 0.5) * COARSE + 0 * cr[r0:r1][:, None]
        CY = y1 - (cr[r0:r1][:, None] + 0.5) * COARSE + 0 * cc[c0:c1][None, :]
        CZ = _dsm_at(D, x0, y1, R, CX, CY)
        Pw = np.stack([CX, CY, CZ], -1)
        u, v, z = project(c, Pw)
        inside = (z > 0) & (u >= 2) & (v >= 2) & (u < c['w'] - 3) & (v < c['h'] - 3) & cfoot[r0:r1, c0:c1]
        zu = np.clip((u * zs).astype(int), 0, zw - 1); zv = np.clip((v * zs).astype(int), 0, zh - 1)
        vis = inside & (z <= zb[zv, zu] + 0.25 + 0.004 * z)
        if eband is not None:
            # near building edges keep the photo even where the wall hides the ground (the wall leans,
            # as in a classic orthomosaic) instead of filling those cells from other photos
            vis |= inside & erel[r0:r1, c0:c1]
        d = Pw - c['C']
        ang = np.degrees(np.arccos(np.clip(-d[..., 2] / np.linalg.norm(d, axis=-1), -1, 1)))
        a_ = np.where(vis, ang, np.where(inside & (ang < 40), 75.0 + 0.1 * ang, 90.0)).astype(np.float16)
        if not (a_ < 89).any():
            return None
        col = cv2.remap(_sfm_image(paths, n), u.astype(np.float32), v.astype(np.float32), cv2.INTER_LINEAR)
        return r0, r1, c0, c1, a_, col

    wins = {}
    from concurrent.futures import ThreadPoolExecutor
    nthr = max(1, cpu_count())
    with ThreadPoolExecutor(nthr) as ex:
        for i, res in enumerate(ex.map(_view_one, range(N))):
            if res is None:
                continue
            r0, r1, c0, c1, a_, col = res
            wins[i] = (r0, r1, c0, c1)
            # merge into top-K
            allA = np.concatenate([TOPA[:, r0:r1, c0:c1], a_[None]])
            allI = np.concatenate([TOPI[:, r0:r1, c0:c1], np.full((1,) + a_.shape, i, np.int16)])
            allC = np.concatenate([TOPC[:, r0:r1, c0:c1], col[None]])
            o = np.argsort(allA, axis=0, kind='stable')[:KC]
            TOPA[:, r0:r1, c0:c1] = np.take_along_axis(allA, o, 0)
            TOPI[:, r0:r1, c0:c1] = np.take_along_axis(allI, o, 0)
            TOPC[:, r0:r1, c0:c1] = np.take_along_axis(allC, o[..., None], 0)
            del res, a_, col
            if (i + 1) % 10 == 0:
                log('orthophoto: view selection %d/%d photos' % (i + 1, N))
    del GX, GY, GZ
    log('orthophoto: view selection done (%.0fs)' % (time.time() - t0))
    t1 = time.time()
    gains = _gains(TOPA, TOPI, TOPC, N)
    t2 = time.time()
    LC, LF = _local_fields(TOPA, TOPI, TOPC, gains, N, COARSE, wins=wins, threads=nthr)
    t3 = time.time()
    lab = _seams(TOPA, TOPI, TOPC, gains, edge=eband, threads=nthr)
    t4 = time.time()
    if EDGES:
        lab = _merge_patches(lab, TOPA, TOPI, max(2, int(round(EDGE_MIN_PATCH_M2 / (COARSE * COARSE)))))
    log('orthophoto: exposure %.0fs, local colour %.0fs, seams %.0fs, small patches %.0fs' % (t2 - t1, t3 - t2, t4 - t3, time.time() - t4))
    st = dict(x0=x0, y1=y1, R=R, GSD=GSD, COARSE=COARSE, f=f, OW=OW, OH=OH, CW=CW, CH=CH, names=names)
    extra = {}
    if ramp is not None:
        extra['ramp'] = (ramp > 0.5).astype(np.uint8)   # cells draped on the smooth ramp (no top/bottom snap)
    np.savez(os.path.join(paths.work, 'ortho_state.npz'), lab=lab, gains=gains, LF=LF, LC=LC, D=D, FP=FP, **extra)
    write_json(os.path.join(paths.work, 'ortho_state.json'), st)
    log('orthophoto: seams and colour balance ready (%.0fs)' % (time.time() - t0))
    return st


def _sfm_image(paths, n):
    p = os.path.join(paths.work, 'sfm', 'images', n)
    return imread_raw(p)


def _gains(TOPA, TOPI, TOPC, N, sig_n=10.0, sig_g=0.1):
    """Brown & Lowe gain compensation from overlaps between candidate photos"""
    ok = TOPA < 60
    sums = np.zeros((N, N, 3)); cnts = np.zeros((N, N))
    K = TOPA.shape[0]
    for a in range(K):
        for b in range(K):
            if a == b:
                continue
            m = ok[a] & ok[b]
            if not m.any():
                continue
            ia = TOPI[a][m].astype(np.int64); ib = TOPI[b][m].astype(np.int64)
            key = ia * N + ib
            # T12.15: bincount instead of add.at (same sums: they are whole numbers, exact in float64)
            cnts += np.bincount(key, minlength=N * N).reshape(N, N)
            ca = TOPC[a][m]
            for ch in range(3):
                sums[..., ch] += np.bincount(key, weights=ca[:, ch].astype(np.float64), minlength=N * N).reshape(N, N)
    with np.errstate(all='ignore'):
        Imean = sums / cnts[..., None]
    gains = np.ones((N, 3))
    for ch in range(3):
        A = np.zeros((N, N)); bvec = np.zeros(N)
        for i in range(N):
            for j in range(N):
                if i == j or cnts[i, j] < 200 or cnts[j, i] < 200:
                    continue
                Nij = cnts[i, j]
                A[i, i] += Nij * (Imean[i, j, ch] ** 2 / sig_n ** 2 + 1 / sig_g ** 2)
                A[i, j] -= Nij * Imean[i, j, ch] * Imean[j, i, ch] / sig_n ** 2
                bvec[i] += Nij / sig_g ** 2
        for i in range(N):
            if A[i, i] == 0:
                A[i, i] = 1; bvec[i] = 1
        try:
            gains[:, ch] = np.linalg.solve(A, bvec)
        except np.linalg.LinAlgError:
            pass
    gains[~np.isfinite(gains)] = 1.0
    gains = np.clip(gains, 0.6, 1.6)
    log('orthophoto: exposure gains %.3f - %.3f' % (gains.min(), gains.max()))
    return gains.astype(np.float32)


def _local_fields(TOPA, TOPI, TOPC, gains, N, COARSE, LC_m=1.0, sigma_m=8.0, wins=None, threads=1):
    K, CH, CW = TOPA.shape
    lf = max(1, int(round(LC_m / COARSE))); LC = lf * COARSE
    LH, LW = (CH + lf - 1) // lf, (CW + lf - 1) // lf
    ok = TOPA < 60
    gcols = np.where(ok[..., None], TOPC.astype(np.float32) * gains[np.clip(TOPI, 0, None).astype(np.int64)], np.nan)
    from concurrent.futures import ThreadPoolExecutor
    # T12.15: the median is per cell, so it is made in row blocks on parallel threads (same values)
    rb = max(16, -(-CH // max(1, 4 * threads)))
    cons = np.empty((CH, CW, 3), np.float32)

    def _med(r0):
        with np.errstate(all='ignore'):
            cons[r0:r0 + rb] = np.nanmedian(gcols[:, r0:r0 + rb], 0)
    with ThreadPoolExecutor(max(1, threads)) as ex:
        list(ex.map(_med, range(0, CH, rb)))
    cons_ok = np.isfinite(cons[..., 0]) & (ok.sum(0) >= 2)
    cons = np.nan_to_num(cons)
    LF = np.ones((N, LH, LW, 3), np.float32)
    SIG = sigma_m / LC

    def _photo(i):
        # T12.15: photo i can only be a candidate inside its own view-selection window, so the block sums
        # are made over that window (rounded out to whole blocks) instead of the whole map; the cells
        # outside it are zero in both cases, so the sums are the same
        if wins is not None:
            if i not in wins:
                return
            r0, r1, c0, c1 = wins[i]
            R0, C0 = (r0 // lf) * lf, (c0 // lf) * lf
            R1, C1 = min(LH * lf, -(-r1 // lf) * lf), min(LW * lf, -(-c1 // lf) * lf)
        else:
            R0, C0, R1, C1 = 0, 0, LH * lf, LW * lf
        rr, cw = min(R1, CH) - R0, min(C1, CW) - C0
        m_i = np.zeros((R1 - R0, C1 - C0), bool); col_i = np.zeros((R1 - R0, C1 - C0, 3), np.float32)
        for k in range(K):
            mk = (TOPI[k, R0:R0 + rr, C0:C0 + cw] == i) & ok[k, R0:R0 + rr, C0:C0 + cw] & cons_ok[R0:R0 + rr, C0:C0 + cw]
            m_i[:rr, :cw] |= mk
            col_i[:rr, :cw][mk] = gcols[k, R0:R0 + rr, C0:C0 + cw][mk]
        if m_i.sum() < 200:
            return
        nb_r, nb_c = (R1 - R0) // lf, (C1 - C0) // lf
        cwin = np.zeros((R1 - R0, C1 - C0, 3), np.float32); cwin[:rr, :cw] = cons[R0:R0 + rr, C0:C0 + cw]
        isum = np.zeros((LH, LW, 3), np.float32); icnt = np.zeros((LH, LW), np.float32); csum = np.zeros((LH, LW, 3), np.float32)
        b0, b1 = R0 // lf, C0 // lf
        isum[b0:b0 + nb_r, b1:b1 + nb_c] = (col_i * m_i[..., None]).reshape(nb_r, lf, nb_c, lf, 3).sum((1, 3))
        icnt[b0:b0 + nb_r, b1:b1 + nb_c] = m_i.astype(np.float32).reshape(nb_r, lf, nb_c, lf).sum((1, 3))
        csum[b0:b0 + nb_r, b1:b1 + nb_c] = (cwin * m_i[..., None]).reshape(nb_r, lf, nb_c, lf, 3).sum((1, 3))
        num = cv2.GaussianBlur(csum, (0, 0), SIG); den = cv2.GaussianBlur(isum, (0, 0), SIG)
        wgt = cv2.GaussianBlur(icnt, (0, 0), SIG)
        ratio = np.where(den > 1e-3, num / np.maximum(den, 1e-3), 1.0)
        conf = np.clip(wgt / (wgt.max() + 1e-6) * 4, 0, 1)[..., None]
        LF[i] = np.clip(1.0 + conf * (ratio - 1.0), 0.75, 1.33)
    with ThreadPoolExecutor(max(1, threads)) as ex:
        list(ex.map(_photo, range(N)))
    return LC, LF


def _seams(TOPA, TOPI, TOPC, gains, lam=1.5, iters=8, edge=None, threads=1):
    K, CH, CW = TOPA.shape
    ok = TOPA < 89
    cand = TOPI.astype(np.int64)
    gcol = TOPC.astype(np.float32) * gains[np.clip(cand, 0, None)]
    data = np.where(ok, TOPA.astype(np.float32) / 8.0, 1e3)
    lab_k = np.zeros((CH, CW), np.int64)          # index into the K candidates
    lab = cand[0].copy()
    ecost = None
    if edge is not None:
        iters = max(iters, 20)
        ecost = edge.astype(np.float32)
    dirs = ((0, 1), (0, -1), (1, 0), (-1, 0))
    # seams are expensive inside the building-edge band; this cost does not change between iterations
    extras = [0.0 if ecost is None else EDGE_SEAM_COST * np.maximum(ecost, np.roll(ecost, d, (0, 1))) for d in dirs]
    # T12.15: every cell is scored from its own candidates and its 4 neighbours' labels only, so after the
    # neighbour labels are shifted (whole map, as before) the scoring runs in row blocks on parallel threads;
    # the neighbour colour is looked up once per direction (not once per candidate). Same labels as before.
    rb = max(16, -(-CH // max(1, 4 * threads)))
    blocks = [(r, min(CH, r + rb)) for r in range(0, CH, rb)]
    from concurrent.futures import ThreadPoolExecutor
    ex = ThreadPoolExecutor(max(1, threads))
    try:
        for it in range(iters):
            NL = [np.roll(lab, d, (0, 1)) for d in dirs]
            best = np.empty((CH, CW), np.int64)

            def _block(b):
                r0, r1 = b
                cb = cand[:, r0:r1]; gb = gcol[:, r0:r1]
                NLb, HAS, COLN = [], [], []
                for j in range(4):
                    nl = NL[j][r0:r1]
                    eq = cb == nl[None]
                    # colour of the neighbour's photo at this cell, if it is one of our candidates
                    # (the last matching candidate, as before)
                    last = (K - 1) - np.argmax(eq[::-1], 0)
                    NLb.append(nl); HAS.append(eq.any(0))
                    COLN.append(np.take_along_axis(gb, last[None, ..., None], 0)[0])
                best_cost = None; bk = None
                for k in range(K):
                    L = cb[k]
                    colL = gb[k]
                    s = np.zeros((r1 - r0, CW), np.float32)
                    for j in range(4):
                        diff = np.where(HAS[j], np.abs(colL - COLN[j]).mean(-1), 60.0)
                        extra = extras[j] if isinstance(extras[j], float) else extras[j][r0:r1]
                        s += np.where(NLb[j] != L, 1.0 + diff / 12.0 + extra, 0.0)
                    cost = data[k, r0:r1] + lam * s
                    if best_cost is None:
                        best_cost = cost; bk = np.zeros((r1 - r0, CW), np.int64)
                    else:
                        better = cost < best_cost
                        best_cost = np.where(better, cost, best_cost); bk = np.where(better, k, bk)
                best[r0:r1] = bk
            list(ex.map(_block, blocks))
            changed = (best != lab_k).mean()
            lab_k = best
            lab = np.take_along_axis(cand, lab_k[None], 0)[0]
            if changed < 0.002 and (ecost is None or it >= 15):
                break
    finally:
        ex.shutdown()
    lab = np.where(ok[0], lab, -1)
    return lab.astype(np.int32)


def _merge_patches(lab, TOPA, TOPI, min_cells, rounds=30):
    """one-photo patches smaller than min_cells take a neighbouring photo, where that photo sees the cells"""
    lab = lab.copy()
    ok = TOPA < 89
    todo = np.zeros(lab.shape, bool)
    for v in np.unique(lab):
        if v < 0:
            continue
        n, cc, stats, _ = cv2.connectedComponentsWithStats((lab == v).astype(np.uint8), connectivity=4)
        tiny = np.nonzero(stats[1:, cv2.CC_STAT_AREA] < min_cells)[0] + 1
        if len(tiny):
            todo |= np.isin(cc, tiny)
    for _ in range(rounds):
        if not todo.any():
            break
        moved = False
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            nl = np.roll(lab, (dy, dx), (0, 1)); nt = np.roll(todo, (dy, dx), (0, 1))
            sees = np.zeros(lab.shape, bool)
            for k in range(TOPI.shape[0]):
                sees |= (TOPI[k] == nl) & ok[k]
            take = todo & ~nt & (nl >= 0) & sees
            if take.any():
                lab[take] = nl[take]; todo &= ~take; moved = True
        if not moved:
            break
    return lab


# ---------------------------------------------------------------------------
# full-resolution tiles (worker processes)
# ---------------------------------------------------------------------------
def _init_tiles(work, images_dir, src_dir, src_size_json):
    cv2.setNumThreads(worker_cv_threads())
    st = read_json(os.path.join(work, 'ortho_state.json'))
    z = np.load(os.path.join(work, 'ortho_state.npz'))
    sfm = read_json(os.path.join(work, 'sfm.json'))
    D = z['D'].astype(np.float32)
    k3 = np.ones((3, 3), np.uint8)
    _G.update(st=st, lab=z['lab'], gains=z['gains'], LF=z['LF'], LC=float(z['LC']), D=D,
              Dmax=cv2.dilate(D, k3), Dmin=cv2.erode(D, k3),
              ramp=(z['ramp'].astype(np.float32) if 'ramp' in z.files else None),
              cams=_cams_full(sfm), images=images_dir, src_dir=src_dir,
              src_size=read_json(src_size_json) if src_size_json else None, cache=OrderedDict())


def _surface_z(X, Y, x0, y1, R, jump_m=0.5):
    """surface height for ortho pixels; at near-vertical steps (tree crowns, roof edges) the
    height is snapped to the top or the bottom so the step stays a sharp edge instead of a
    squeezed band of photo pixels"""
    Z = _dsm_at(_G['D'], x0, y1, R, X, Y)
    Zmax = _dsm_at(_G['Dmax'], x0, y1, R, X, Y)
    Zmin = _dsm_at(_G['Dmin'], x0, y1, R, X, Y)
    step = (Zmax - Zmin) > jump_m
    if _G.get('ramp') is not None:
        # edges draped on the smooth ramp keep it (see _smooth_surface); elsewhere the old snap
        step &= _dsm_at(_G['ramp'], x0, y1, R, X, Y) < 0.5
    snapped = np.where(Z > 0.5 * (Zmax + Zmin), Zmax, Zmin)
    return np.where(step, snapped, Z)


def _src(n):
    cache = _G['cache']
    if n in cache:
        cache.move_to_end(n); return cache[n]
    if _G['src_dir']:
        p = os.path.join(_G['src_dir'], os.path.splitext(n)[0] + '.jpg')
    else:
        p = os.path.join(_G['images'], n)
    img = imread_raw(p)
    cache[n] = img
    while len(cache) > 6:
        cache.popitem(last=False)
    return img


def _gpyr(a, L):
    p = [a]
    for _ in range(L - 1):
        p.append(cv2.pyrDown(p[-1]))
    return p


def _lpyr(a, L):
    g = _gpyr(a, L)
    return [g[i] - cv2.pyrUp(g[i + 1], dstsize=(g[i].shape[1], g[i].shape[0])) for i in range(L - 1)] + [g[-1]]


def tile_job(args):
    tr0, tc0, out_path = args
    st = _G['st']
    GSD, f, OW, OH, CH, CW = st['GSD'], st['f'], st['OW'], st['OH'], st['CH'], st['CW']
    x0, y1, R = st['x0'], st['y1'], st['R']
    th, tw = min(TILE, OH - tr0), min(TILE, OW - tc0)
    pr0, pc0 = tr0 - PAD, tc0 - PAD
    m = 2 ** LEVELS
    ph2 = (th + 2 * PAD + m - 1) // m * m; pw2 = (tw + 2 * PAD + m - 1) // m * m
    rr_, cc_ = np.mgrid[0:ph2, 0:pw2]
    lr = np.clip((pr0 + rr_) // f, 0, CH - 1); lc = np.clip((pc0 + cc_) // f, 0, CW - 1)
    L = _G['lab'][lr, lc]
    if EDGES:
        # coarse labels around the tile, sampled bilinearly per photo: smooth seams, no blocky steps
        r_lo = max(0, (pr0 // f) - 2); r_hi = min(CH, (pr0 + ph2) // f + 3)
        c_lo = max(0, (pc0 // f) - 2); c_hi = min(CW, (pc0 + pw2) // f + 3)
        LW = _G['lab'][r_lo:r_hi, c_lo:c_hi]
        frl = ((pr0 + rr_ + 0.5) / f - 0.5 - r_lo).astype(np.float32)
        fcl = ((pc0 + cc_ + 0.5) / f - 0.5 - c_lo).astype(np.float32)
    used = [int(v) for v in np.unique(L) if v >= 0]
    if not used:
        return tr0, tc0, None
    X = x0 + (pc0 + cc_ + 0.5) * GSD
    Y = y1 - (pr0 + rr_ + 0.5) * GSD
    Z = _surface_z(X, Y, x0, y1, R).astype(np.float64)
    del rr_, cc_, lr, lc
    acc = [np.zeros((ph2 >> i, pw2 >> i, 3), np.float32) for i in range(LEVELS)]
    wacc = [np.zeros((ph2 >> i, pw2 >> i), np.float32) for i in range(LEVELS)]
    names = st['names']
    LC = _G['LC']
    fcx = ((X - x0) / LC - 0.5).astype(np.float32); fcy = ((y1 - Y) / LC - 0.5).astype(np.float32)
    for li in used:
        n = names[li]
        img_src = _src(n)
        c = scaled(_G['cams'][n]['full'], img_src.shape[1], img_src.shape[0])
        u, v, z = project(c, np.stack([X, Y, Z], -1))
        valid = ((z > 0) & (u >= 0) & (v >= 0) & (u < c['w'] - 1) & (v < c['h'] - 1)).astype(np.float32)
        img = cv2.remap(img_src, u.astype(np.float32), v.astype(np.float32), cv2.INTER_CUBIC,
                        borderMode=cv2.BORDER_REFLECT).astype(np.float32)
        img *= _G['gains'][li][::-1]
        img *= cv2.remap(_G['LF'][li], fcx, fcy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)[..., ::-1]
        if EDGES:
            mask = cv2.remap((LW == li).astype(np.float32), fcl, frl, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        else:
            mask = (L == li).astype(np.float32)
        lp = _lpyr(img, LEVELS); gm = _gpyr(mask, LEVELS); gv = _gpyr(valid, LEVELS)
        for i in range(LEVELS):
            w = gm[i] * (gv[i] > 0.999)
            acc[i] += lp[i] * w[..., None]
            wacc[i] += w
    out = None
    for i in reversed(range(LEVELS)):
        lev = acc[i] / np.maximum(wacc[i], 1e-6)[..., None]
        out = lev if out is None else cv2.pyrUp(out, dstsize=(lev.shape[1], lev.shape[0])) + lev
    rgb = np.clip(out, 0, 255).astype(np.uint8)[PAD:PAD + th, PAD:PAD + tw][..., ::-1]
    alpha = ((L[PAD:PAD + th, PAD:PAD + tw] >= 0) * 255).astype(np.uint8)
    np.save(out_path, np.concatenate([rgb.transpose(2, 0, 1), alpha[None]]))
    return tr0, tc0, out_path


OBLIQUE_TILT_DEG = 25.0   # T10.2: median camera tilt above this = oblique / orbit flight


def _median_tilt(sfm):
    """median angle (deg) between each camera's viewing direction and straight down"""
    a = []
    for c in sfm['cams'].values():
        v = np.asarray(c['R'], float)[2]
        a.append(math.degrees(math.acos(max(-1.0, min(1.0, -v[2])))))
    return float(np.median(a)) if a else 0.0


def run(paths, P, sfm, out_tif=None):
    t0 = time.time()
    # T10.2 (1 Dec 2026): the straight-edge rules (keep a photo where a wall hides the ground, drape edges on a
    # ramp) assume photos looking straight down. On an oblique / orbit flight (Building: every photo 41-44 deg)
    # they pulled facades and stretched roofs into the orthophoto, so such flights use the strict visibility
    # (classic) rules: each ground cell only from photos that really see it.
    global EDGES
    tilt = _median_tilt(sfm)
    if EDGES and tilt > OBLIQUE_TILT_DEG:
        EDGES = False
        os.environ['PARALLAX3D_ORTHO_EDGES'] = 'classic'
        log('orthophoto: oblique flight (median camera tilt %.0f deg): strict visibility, no edge draping' % tilt)
    st = prepare(paths, P, sfm)
    # source photos at the preset resolution
    src_dir, src_size = None, None
    target = P['ortho_src_size']
    if target is not None:
        src_dir = os.path.join(paths.work, 'ortho_images_%d' % target)
        os.makedirs(src_dir, exist_ok=True)
        from concurrent.futures import ThreadPoolExecutor

        def prep(n):
            W, H = sfm['full_size'][n]
            dst = os.path.join(src_dir, os.path.splitext(n)[0] + '.jpg')
            if not os.path.exists(dst):
                img = imread_raw(os.path.join(paths.images, n))
                if max(W, H) > target:
                    s_ = target / float(max(W, H))
                    img = cv2.resize(img, (int(round(W * s_)), int(round(H * s_))), interpolation=cv2.INTER_AREA)
                imwrite(dst, img, 95)
        with ThreadPoolExecutor(cpu_count()) as ex:
            list(ex.map(prep, st['names']))
    out_tif = out_tif or paths.pw('odm_orthophoto', 'odm_orthophoto.tif')
    os.makedirs(os.path.dirname(out_tif), exist_ok=True)
    tdir = os.path.join(paths.work, 'ortho_tiles'); os.makedirs(tdir, exist_ok=True)
    jobs = [(r, c, os.path.join(tdir, 't_%d_%d.npy' % (r, c))) for r in range(0, st['OH'], TILE) for c in range(0, st['OW'], TILE)]
    full_px = max(w * h for w, h in sfm['full_size'].values())
    src_px = full_px if target is None else full_px * (target / float(max(max(s) for s in sfm['full_size'].values()))) ** 2
    nw = workers_for(1.0 + 6 * src_px * 3 / 1e9)
    log('Building 2D map: %d tiles, %d parallel workers' % (len(jobs), nw))
    prof = dict(driver='GTiff', width=st['OW'], height=st['OH'], count=4, dtype='uint8', crs=sfm['work_crs'],
                transform=from_origin(st['x0'], st['y1'], st['GSD'], st['GSD']), tiled=True, blockxsize=512,
                blockysize=512, compress='deflate', predictor=2, BIGTIFF='IF_SAFER', photometric='RGB')
    tmp_tif = out_tif + '.tmp.tif'
    ctx = mp.get_context('spawn')
    with rasterio.open(tmp_tif, 'w', **prof) as dst:
        dst.colorinterp = [rasterio.enums.ColorInterp.red, rasterio.enums.ColorInterp.green,
                           rasterio.enums.ColorInterp.blue, rasterio.enums.ColorInterp.alpha]
        set_worker_threads(nw)
        with ctx.Pool(nw, initializer=_init_tiles, initargs=(paths.work, paths.images, src_dir, None)) as pool:
            for k, (r, c, pth) in enumerate(pool.imap_unordered(tile_job, jobs), 1):
                if pth:
                    a = np.load(pth)
                    dst.write(a, window=Window(c, r, a.shape[2], a.shape[1]))
                    os.remove(pth)
                if k % 4 == 0 or k == len(jobs):
                    log('orthophoto: %d/%d tiles (%.0fs)' % (k, len(jobs), time.time() - t0))
    with rasterio.open(tmp_tif, 'r+') as dst:
        dst.build_overviews([2, 4, 8, 16, 32, 64], rasterio.enums.Resampling.average)
    safe_replace(tmp_tif, out_tif)
    log('Orthophoto written: %s (%.1f cm, %.1f min)' % (out_tif, st['GSD'] * 100, (time.time() - t0) / 60))
    try:
        write_kmz(out_tif, paths.pw('odm_orthophoto', 'odm_orthophoto.kmz'))
    except Exception as exc:
        warn('KMZ not written: %s' % exc)
    return out_tif, st


def write_kmz(tif, kmz, max_px=8192):
    from rasterio.warp import calculate_default_transform, reproject, Resampling
    with rasterio.open(tif) as src:
        tr, w, h = calculate_default_transform(src.crs, 'EPSG:4326', src.width, src.height, *src.bounds)
        s = min(1.0, max_px / float(max(w, h)))
        w2, h2 = max(1, int(w * s)), max(1, int(h * s))
        tr2 = tr * rasterio.Affine.scale(w / float(w2), h / float(h2))
        out = np.zeros((4, h2, w2), np.uint8)
        for b in range(4):
            reproject(rasterio.band(src, b + 1), out[b], src_transform=src.transform, src_crs=src.crs,
                      dst_transform=tr2, dst_crs='EPSG:4326', resampling=Resampling.average)
    west, north = tr2.c, tr2.f
    east, south = west + tr2.a * w2, north + tr2.e * h2
    ok, png = cv2.imencode('.png', np.dstack([out[2], out[1], out[0], out[3]]))
    kml = ('<?xml version="1.0" encoding="UTF-8"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
           '<GroundOverlay><name>Parallax3D orthophoto</name><Icon><href>orthophoto.png</href></Icon>'
           '<LatLonBox><north>%.9f</north><south>%.9f</south><east>%.9f</east><west>%.9f</west></LatLonBox>'
           '</GroundOverlay></Document></kml>' % (north, south, east, west))
    with zipfile.ZipFile(kmz, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('doc.kml', kml)
        z.writestr('orthophoto.png', png.tobytes())
