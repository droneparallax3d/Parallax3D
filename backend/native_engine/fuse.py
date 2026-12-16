# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Fuse depth maps into one dense cloud: every pixel is back-projected, confirmed
by >= SUPPORT other photos' depth maps, coloured, and merged on a voxel grid."""
import os
import glob
import time
import multiprocessing as mp

import numpy as np
import cv2

from .common import log, read_json, workers_for, imread_raw, remap_big, sparse_xyz_for_geometry
from .camera import make_cam, scaled, project, undistort_px

REC = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
# T6.6: same record + quality weight of the observation (dense_density optimal / high)
RECW = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1'), ('w', '<f2')])
DENSITY_GSD = {'optimal': 3.0, 'high': 2.0}     # point spacing in GSD; 'full' = the preset's own grid (as before)
# T6.10 (1 Dec 2026): like reference software (1/2 image scale, Optimal = one point every 4 px of the half-size photo), only one
# depth pixel per SAMPLE_PX x SAMPLE_PX pixels of the ORIGINAL photo goes into fusion. The number of points then
# follows photos x camera pixels (reference software keeps ~45 %: Building 36 x 14 MP / 64 = 7.9 M -> 3.44 M, Village
# 100 x 24 MP / 64 = 37.5 M -> 17.3 M). 'full' keeps every pixel.
SAMPLE_PX = {'optimal': 8, 'high': 4}
_G = {}


def _init(work, images_dir, support, cross_tol, colour_full, depth_limit=False, average=False, quality=False, stride=1):
    cv2.setNumThreads(1)
    sfm = read_json(os.path.join(work, 'sfm.json'))
    cfg = read_json(os.path.join(work, 'dense_cfg.json'))
    origin = np.array(cfg['origin'])
    cams = {}
    for n, c in sfm['cams'].items():
        cams[n] = scaled(make_cam(c['K'], c['dist'], c['R'], np.array(c['C']) - origin, c['w'], c['h'], c.get('model')), *cfg['size'][n])
    _G.update(work=work, cams=cams, cfg=cfg, images=images_dir, support=support, tol=cross_tol,
              full=colour_full, sfm=sfm, max_depth={}, average=average, quality=quality, stride=int(stride))
    if depth_limit:
        # Processing options > Limit camera depth automatically: a pixel deeper than the
        # scene the camera's own tie points show (98th percentile + 50 %) is background
        sp = sparse_xyz_for_geometry(os.path.join(work, 'sparse.npz')) - origin
        for n, c in cams.items():
            u, v, z = project(c, sp)
            ok = (z > 0) & (u >= 0) & (v >= 0) & (u < c['w']) & (v < c['h'])
            if ok.sum() >= 20:
                _G['max_depth'][n] = float(np.percentile(z[ok], 98)) * 1.5


def _depth(n):
    p = os.path.join(_G['work'], 'depth', n + '.npy')
    if not os.path.exists(p):
        return None
    d = np.load(p, mmap_mode='r')
    return d if d.ndim == 2 else None


def fuse_one(n):
    D = _depth(n)
    out = os.path.join(_G['work'], 'fuse', n + '.bin')
    if D is None:
        open(out, 'wb').close()
        return n, 0, 0
    D = np.asarray(D)
    c = _G['cams'][n]
    s_ = _G.get('stride', 1)
    if s_ > 1:
        # T6.10: one depth pixel per s_ x s_ (the neighbours' checks still use their full depth maps)
        g = np.zeros(D.shape, bool); g[s_ // 2::s_, s_ // 2::s_] = True
        v, u = np.nonzero(g & np.isfinite(D))
    else:
        v, u = np.nonzero(np.isfinite(D))
    if len(v) == 0:
        open(out, 'wb').close()
        return n, 0, 0
    z = D[v, u].astype(np.float64)
    lim = _G['max_depth'].get(n)
    if lim:
        near_ = z <= lim
        v, u, z = v[near_], u[near_], z[near_]
        if len(v) == 0:
            open(out, 'wb').close()
            return n, 0, 0
    und = undistort_px(c, np.stack([u, v], -1).astype(np.float64).reshape(-1, 2))
    X = (np.column_stack([und * z[:, None], z]) @ c['R']) + c['C']
    del und
    near = sorted((np.linalg.norm(_G['cams'][m]['C'][:2] - c['C'][:2]), m) for m in _G['cams'] if m != n)
    support = np.zeros(len(X), np.int16)
    avg = _G.get('average')
    if avg:
        zsum = z.copy()
    qual = _G.get('quality')
    if qual:
        sq = np.zeros(len(X), np.float32)       # T6.6: squared relative depth differences of the confirming photos
    for _, m in near[:16]:
        Dm = _depth(m)
        if Dm is None:
            continue
        cm = _G['cams'][m]
        uu, vv, zz = project(cm, X)
        # T12.20: same numbers as before, without boolean-mask copies: one flat gather of the
        # neighbour's depth (pixel = rounded projection; outside the photo / behind it -> NaN)
        ui = np.round(uu).astype(np.int32); vi = np.round(vv).astype(np.int32)
        del uu, vv
        ok = (zz > 0) & (ui >= 0) & (vi >= 0) & (ui < cm['w']) & (vi < cm['h'])
        flat = np.asarray(Dm).reshape(-1)
        idx = vi.astype(np.intp)
        idx *= int(cm['w'])
        idx += ui
        idx[~ok] = 0
        dm = flat[idx]
        dm[~ok] = np.nan
        del idx, ui, vi
        with np.errstate(invalid='ignore'):
            agree = np.abs(dm - zz) <= _G['tol'] * zz
        support += agree
        if qual:
            with np.errstate(invalid='ignore', divide='ignore'):
                sq += np.where(agree, ((dm - zz) / zz) ** 2, 0.0).astype(np.float32)
        if avg:
            # T6.2: the confirming photo's depth, carried back onto this pixel's ray
            with np.errstate(invalid='ignore', divide='ignore'):
                zsum += np.where(agree, z * dm / zz, 0.0)
    keep = support >= _G['support']
    if avg:
        # T6.2 (cloud, 26 Nov 2026): each point takes the mean depth of the photos that confirm it,
        # not only its own photo's. Village flat ground, 3 photos: noise 2.70 -> 2.07 cm (reference software 1.9).
        # Single depth maps were already 2.0-2.3 cm; the extra noise was photo-to-photo disagreement.
        zf = zsum / (support.astype(np.float64) + 1.0)
        X = (np.column_stack([undistort_px(c, np.stack([u, v], -1).astype(np.float64).reshape(-1, 2)) * zf[:, None], zf])
             @ c['R']) + c['C']
    X = X[keep]; u = u[keep]; v = v[keep]
    if qual:
        wq = _quality(n, D, c, u, v, support[keep], sq[keep])
    if _G['full']:
        img = imread_raw(os.path.join(_G['images'], n))
        sx = img.shape[1] / c['w']; sy = img.shape[0] / c['h']
        col = remap_big(img, (u + 0.5) * sx - 0.5, (v + 0.5) * sy - 0.5, cv2.INTER_LINEAR, cv2.BORDER_REPLICATE)
    else:
        img = imread_raw(_G['cfg']['image_path'][n])
        col = img[v, u]
    rec = np.empty(len(X), RECW if qual else REC)
    rec['x'], rec['y'], rec['z'] = X[:, 0], X[:, 1], X[:, 2]
    rec['r'], rec['g'], rec['b'] = col[:, 2], col[:, 1], col[:, 0]
    if qual:
        rec['w'] = wq
    rec.tofile(out)
    return n, len(v), len(X)


def _quality(n, D, c, u, v, support, sq):
    """T6.6: weight of each kept observation = photos agreeing x depth agreement x view angle x sharpness"""
    tol = _G['tol']
    photos = support.astype(np.float32) + 1.0
    rel = np.sqrt(sq / np.maximum(support, 1).astype(np.float32))
    agree = 1.0 / (1.0 + (rel / tol) ** 2)                          # 0.5 .. 1
    # view angle from the depth map slope: 1 = surface faces the camera
    with np.errstate(invalid='ignore', divide='ignore'):
        gy, gx = np.gradient(np.asarray(D, np.float32))
        z = np.asarray(D, np.float32)[v, u]
        sx = gx[v, u] * c['K'][0, 0] / z
        sy = gy[v, u] * c['K'][1, 1] / z
        cosv = 1.0 / np.sqrt(1.0 + sx * sx + sy * sy)
    cosv = np.where(np.isfinite(cosv), np.clip(cosv, 0.2, 1.0), 0.6).astype(np.float32)
    # sharpness: local edge strength against this photo's median (blurred photo -> lower weight)
    try:
        g = cv2.cvtColor(imread_raw(_G['cfg']['image_path'][n]), cv2.COLOR_BGR2GRAY)
        if g.shape[1] != c['w'] or g.shape[0] != c['h']:
            g = cv2.resize(g, (c['w'], c['h']), interpolation=cv2.INTER_AREA)
        L = cv2.GaussianBlur(np.abs(cv2.Laplacian(g, cv2.CV_32F, ksize=3)), (0, 0), 2.0)
        med = float(np.median(L)) or 1.0
        sharp = np.clip(L[v, u] / (2.0 * med), 0.25, 1.0)
    except Exception:
        sharp = np.ones(len(u), np.float32)
    w = photos * agree * cosv * sharp
    return np.clip(w, 0, 6e4).astype(np.float16)


def _reduce_tile_q(args):
    """T6.6 merge: coarse cells (spacing from GSD) on flat ground, the preset's fine cells where the height
    changes inside a column (edges, walls, poles); per cell only the better half of the observations,
    averaged by weight; then points with no neighbours (floating) are removed."""
    fn, vox_f, vox_c = args[:3]
    min_cnt = args[3] if len(args) > 3 else 2
    r_float = args[4] if len(args) > 4 else None
    rec = np.fromfile(fn, RECW)
    if len(rec) == 0:
        return None
    X = np.stack([rec['x'], rec['y'], rec['z']], -1).astype(np.float64)
    C = np.stack([rec['r'], rec['g'], rec['b']], -1).astype(np.float32)
    w = rec['w'].astype(np.float32)
    del rec
    lo = X.min(0)
    # height range per column (vox_c x vox_c): > 2 coarse cells = detail column
    qc = np.floor((X[:, :2] - lo[:2]) / vox_c).astype(np.int64)
    ck = qc[:, 0] * 2000003 + qc[:, 1]
    o = np.lexsort((X[:, 2], ck)); cks = ck[o]; zs = X[o, 2]
    st = np.r_[0, np.nonzero(np.diff(cks))[0] + 1]
    en = np.r_[st[1:], len(cks)]
    n = en - st
    lo_i = st + (0.05 * (n - 1)).astype(np.int64)
    hi_i = st + (0.95 * (n - 1)).astype(np.int64)
    rng = zs[hi_i] - zs[lo_i]
    det_col = np.zeros(len(ck), bool)
    det_col[o] = np.repeat(rng > 2.0 * vox_c, n)
    del o, cks, zs, qc, ck
    # voxel keys: fine where detail, coarse elsewhere (separate key spaces)
    vs = np.where(det_col, vox_f, vox_c)
    q = np.floor((X - lo) / vs[:, None]).astype(np.int64)
    key = ((q[:, 0] * 200003 + q[:, 1]) * 2000003 + q[:, 2]) * 2 + det_col
    del q, vs
    o = np.argsort(key, kind='stable'); key = key[o]; X = X[o]; C = C[o]; w = w[o]; det_col = det_col[o]
    st = np.r_[0, np.nonzero(np.diff(key))[0] + 1]
    cnt = np.diff(np.r_[st, len(key)])
    wmax = np.maximum.reduceat(w, st)
    good_obs = w >= 0.5 * np.repeat(wmax, cnt)
    ww = np.where(good_obs, w, 0.0).astype(np.float64)
    wsum = np.add.reduceat(ww, st)
    P = np.add.reduceat(X * ww[:, None], st) / wsum[:, None]
    col = np.add.reduceat(C * ww[:, None], st) / wsum[:, None]
    detail = det_col[st]
    good = (cnt >= min_cnt) & (wsum > 0)
    P = P[good]; col = col[good]; cnt = cnt[good]; detail = detail[good]
    # floating points: fewer than 2 other points within 2.5 coarse cells (tile border strip exempt)
    if len(P) > 10:
        from scipy.spatial import cKDTree
        r = r_float or 2.5 * vox_c
        nb = cKDTree(P).query_ball_point(P, r, return_length=True) - 1
        pmin, pmax = P[:, :2].min(0), P[:, :2].max(0)
        border = np.any((P[:, :2] - pmin < r) | (pmax - P[:, :2] < r), 1)
        keep = (nb >= 2) | border
        P = P[keep]; col = col[keep]; cnt = cnt[keep]; detail = detail[keep]
    os.remove(fn)
    return P.astype(np.float32), col.astype(np.uint8), np.minimum(cnt, 32000).astype(np.int16), int(detail.sum())


TILE_MAX_OBS = 6e6
TILE_SIZES = (40.0, 30.0, 20.0, 15.0, 10.0, 7.5, 5.0)


def _tile_size(fdir, names, rtype, start):
    """T6.9: largest tile size (from `start` down to 5 m) whose fullest tile holds <= TILE_MAX_OBS observations,
    from a 2.5 m count grid of all observations (one extra read of the per-photo files)."""
    g = 2.5
    keys = []
    for n in names:
        fn = os.path.join(fdir, n + '.bin')
        if not os.path.exists(fn):
            continue
        rec = np.fromfile(fn, rtype)
        if len(rec) == 0:
            continue
        ix = np.floor(rec['x'] / g).astype(np.int64)
        iy = np.floor(rec['y'] / g).astype(np.int64)
        u, c = np.unique(ix * 4000037 + iy, return_counts=True)
        keys.append(np.stack([u, c], -1))
        del rec, ix, iy
    if not keys:
        return start
    a = np.concatenate(keys)
    u, inv = np.unique(a[:, 0], return_inverse=True)
    cnt = np.bincount(inv, weights=a[:, 1].astype(np.float64))
    ix = np.floor_divide(u + 2000018, 4000037)
    iy = u - ix * 4000037
    sizes = [t for t in TILE_SIZES if t <= start] or [start]
    if start not in sizes:
        sizes = [start] + sizes
    for t in sizes:
        k = int(round(t / g))
        tk = np.floor_divide(ix, k) * 1000003 + np.floor_divide(iy, k)
        _, ti = np.unique(tk, return_inverse=True)
        if np.bincount(ti, weights=cnt).max() <= TILE_MAX_OBS:
            return t
    return sizes[-1]


def _reduce_tile(args):
    fn, vox = args
    rec = np.fromfile(fn, REC)
    if len(rec) == 0:
        return None
    X = np.stack([rec['x'], rec['y'], rec['z']], -1).astype(np.float64)
    C = np.stack([rec['r'], rec['g'], rec['b']], -1).astype(np.float32)
    del rec
    q = np.floor((X - X.min(0)) / vox).astype(np.int64)
    key = (q[:, 0] * 200003 + q[:, 1]) * 2000003 + q[:, 2]
    o = np.argsort(key, kind='stable'); key = key[o]; X = X[o]; C = C[o]
    st = np.r_[0, np.nonzero(np.diff(key))[0] + 1]
    cnt = np.diff(np.r_[st, len(key)])
    good = cnt >= 2
    P = (np.add.reduceat(X, st) / cnt[:, None])[good].astype(np.float32)
    col = (np.add.reduceat(C, st) / cnt[:, None])[good].astype(np.uint8)
    os.remove(fn)
    return P, col, np.minimum(cnt[good], 32000).astype(np.int16)


def run(paths, P, images_dir):
    work = paths.work
    fdir = os.path.join(work, 'fuse'); os.makedirs(fdir, exist_ok=True)
    for f in glob.glob(os.path.join(fdir, '*')):
        os.remove(f)
    names = sorted(read_json(os.path.join(work, 'sfm.json'))['cams'])
    cfg = read_json(os.path.join(work, 'dense_cfg.json'))
    px = max(w * h for w, h in cfg['size'].values())
    colour_full = P['name'] in ('high', 'ultra')
    nw = workers_for(max(0.8, px / 6e6 * 1.6 + (0.4 if colour_full else 0)))
    log('Filtering point cloud: cross-checking every depth map against its neighbours (%d workers)' % nw)
    if {'support', 'vox_scale', 'depth_limit'} & set(P.get('_options', ())):
        log('Processing options: points need %d confirming photos, %.1f cm merge grid%s'
            % (P['support'], P['vox'] * 100, ', camera depth limited' if P.get('depth_limit') else ''))
    # T6.6 (30 Nov 2026): refined cloud - point spacing from the GSD, best observations per cell
    dens = str(P.get('dense_density') or 'full').strip().lower()
    quality = dens in DENSITY_GSD
    vox_c = P['vox']
    stride, min_cnt, r_float = 1, 2, None
    if quality:
        sfm = read_json(os.path.join(work, 'sfm.json'))
        from .ortho import flight_gsd
        try:
            sp = sparse_xyz_for_geometry(os.path.join(work, 'sparse.npz'))
            ground = float(np.median(sp[:, 2])) if len(sp) else 0.0
        except Exception:
            ground = 0.0
        try:
            gsd = flight_gsd(sfm, ground)      # the GSD from the camera step (gsd_summary) when there is one
        except Exception:
            gsd = 0.0
        dsm_cell = float(P.get('dsm_res_abs') or P.get('dsm_res') or 0.05)
        # T6.6 test (30 Nov 2026, Village 14 photos, High): 3 x GSD (7 cm) cells -> points -52 %, DSM vs reference software
        # |diff| median 3.2 -> 3.5 cm, p90 19.6 -> 18.9 cm, walls 42.7 -> 43.2 %, flat noise same; DSM holes filled
        # as before (98 %). Cap: optimal <= 1.5 x DSM cell, high <= 0.8 x DSM cell
        cap = (1.5 if dens == 'optimal' else 0.8) * dsm_cell
        vox_c = max(P['vox'], min(DENSITY_GSD[dens] * gsd if gsd > 0 else P['vox'], cap))
        # T6.10: sample the depth maps like reference software, then merge only near-duplicates on the fine grid
        full_side = max(max(v_) for v_ in sfm['full_size'].values())
        work_side = max(max(v_) for v_ in cfg['size'].values())
        stride = max(1, int(round(SAMPLE_PX[dens] * work_side / float(full_side))))
        vox_c = P['vox']
        min_cnt = 1                         # sampled pixels rarely share a 2.5 cm cell, so one confirmed observation is enough
        r_float = 2.5 * max(SAMPLE_PX[dens] * gsd, P['vox']) if gsd > 0 else None
        log('Point cloud density %s: one point per %d x %d pixels of the original photos (every %d px of the %d px'
            ' dense photo, GSD %.2f cm), near-duplicates merged on a %.1f cm grid; best observations weighted by'
            ' photos agreeing, depth agreement, view angle and sharpness'
            % (dens, SAMPLE_PX[dens], SAMPLE_PX[dens], stride, work_side, gsd * 100, P['vox'] * 100))
    rtype = RECW if quality else REC
    t0 = time.time()
    raw = 0
    ctx = mp.get_context('spawn')
    with ctx.Pool(nw, initializer=_init, initargs=(work, images_dir, P['support'], 0.003, colour_full,
                                                              bool(P.get('depth_limit')),
                                                              bool(P.get('fuse_average')), quality, stride)) as pool:
        for k, (n, a, b) in enumerate(pool.imap_unordered(fuse_one, names), 1):
            raw += b
            if k % 5 == 0 or k == len(names):
                log('filterpoints: %d/%d photos, %.1fM points kept so far' % (k, len(names), raw / 1e6))
    # ---- split into tiles on disk, then merge each tile on a voxel grid ----
    # T6.9 (1 Dec 2026): tile size from the observation count. Fixed 40 m tiles put 26-36 M observations each
    # into 4 tiles of Building (1 ha, close range) and the merge ran out of RAM (78.6 min). Now the largest
    # tile that keeps every tile under TILE_MAX_OBS is used (Village stays at 40 m).
    tile_m = _tile_size(fdir, names, rtype, max(20.0, 1600 * P['vox']))
    tdir = os.path.join(work, 'fuse_tiles'); os.makedirs(tdir, exist_ok=True)
    for f in glob.glob(os.path.join(tdir, '*')):
        os.remove(f)
    for n in names:
        fn = os.path.join(fdir, n + '.bin')
        rec = np.fromfile(fn, rtype) if os.path.exists(fn) else np.zeros(0, rtype)
        if len(rec):
            tid = np.floor(rec['x'] / tile_m).astype(np.int64) * 100000 + np.floor(rec['y'] / tile_m).astype(np.int64)
            o = np.argsort(tid, kind='stable'); tid = tid[o]; rec = rec[o]
            st = np.r_[0, np.nonzero(np.diff(tid))[0] + 1, len(tid)]
            for k in range(len(st) - 1):
                with open(os.path.join(tdir, '%d.bin' % tid[st[k]]), 'ab') as fh:
                    rec[st[k]:st[k + 1]].tofile(fh)
        if os.path.exists(fn):
            os.remove(fn)
    tiles = sorted(glob.glob(os.path.join(tdir, '*.bin')))
    biggest = max([os.path.getsize(t) for t in tiles] + [1]) / rtype.itemsize
    # T6.9: real peak memory of a merge worker per observation (sorts and copies), measured ~200 B
    nw2 = workers_for(max(0.5, biggest * (260 if quality else 200) / 1e9))
    log('Point cloud merge: %d tiles of %.0f m, largest %.1f M observations, %d workers'
        % (len(tiles), tile_m, biggest / 1e6, nw2))
    outP, outC, outN = [], [], []
    ndet = 0
    with ctx.Pool(nw2) as pool:
        it = (pool.imap_unordered(_reduce_tile_q, [(t, P['vox'], vox_c, min_cnt, r_float) for t in tiles]) if quality
              else pool.imap_unordered(_reduce_tile, [(t, P['vox']) for t in tiles]))
        for r in it:
            if r is not None:
                outP.append(r[0]); outC.append(r[1]); outN.append(r[2])
                if quality:
                    ndet += r[3]
    Pt = np.concatenate(outP) if outP else np.zeros((0, 3), np.float32)
    Ct = np.concatenate(outC) if outC else np.zeros((0, 3), np.uint8)
    Nt = np.concatenate(outN) if outN else np.zeros(0, np.int16)
    if P.get('convex_outline') and len(Pt) > 1000:
        # T6.4: cut to one convex outline like reference software (sparse, noisy edge fringe left out)
        from .dem import convex_area, inside_polygon
        hull = convex_area(Pt[:, :2])
        if hull is not None:
            keep = inside_polygon(Pt[:, :2], hull)
            area = 0.5 * abs(np.dot(hull[:, 0], np.roll(hull[:, 1], 1)) - np.dot(hull[:, 1], np.roll(hull[:, 0], 1)))
            log('Survey outline: one convex shape, %.2f ha; %d edge-fringe points outside it removed (%.2f %%)'
                % (area / 1e4, int((~keep).sum()), 100.0 * (~keep).mean()))
            Pt, Ct, Nt = Pt[keep], Ct[keep], Nt[keep]
    np.savez(os.path.join(work, 'dense_cloud.npz'), xyz=Pt, origin=np.array(cfg['origin']), rgb=Ct, cnt=Nt)
    if quality:
        log('Dense point cloud: %d points (%d raw observations; %.1f cm cells, %d points on edges/walls/poles'
            ' at %.1f cm) in %.1f min' % (len(Pt), raw, vox_c * 100, ndet, P['vox'] * 100, (time.time() - t0) / 60))
    else:
        log('Dense point cloud: %d points (%d raw observations, %.1f cm voxels) in %.1f min'
            % (len(Pt), raw, P['vox'] * 100, (time.time() - t0) / 60))
    return len(Pt)
