# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Dense matching: for every photo, the best neighbour photos are rectified onto a
common virtual camera (baseline = x axis), matched with semi-global matching
(+ left-right check), and turned into a depth map in the reference photo.
Where the full-resolution match fails (leaf canopy, weak texture) a half-resolution pass
fills that pair (presets Balanced/High/Ultra). Stereo partners are chosen so that every part
of the photo is covered by at least two of them. A pixel is kept only where >= 2 pairs agree."""
import os
import time
import warnings
import multiprocessing as mp

import numpy as np
import cv2

from .common import log, warn, imread_raw, imwrite, read_json, workers_for, cpu_count, safe_replace
from .common import set_worker_threads, worker_cv_threads, sparse_xyz_for_geometry
from .camera import make_cam, scaled, project, project_cam_coords, undistort_px

_G = {}


def _load_state(work):
    sfm = read_json(os.path.join(work, 'sfm.json'))
    dense_cfg = read_json(os.path.join(work, 'dense_cfg.json'))
    sp = sparse_xyz_for_geometry(os.path.join(work, 'sparse.npz'))
    origin = np.array(dense_cfg['origin'])
    cams = {}
    for n, c in sfm['cams'].items():
        cam = make_cam(c['K'], c['dist'], c['R'], np.array(c['C']) - origin, c['w'], c['h'], c.get('model'))
        w2, h2 = dense_cfg['size'][n]
        cams[n] = scaled(cam, w2, h2)
    return dict(work=work, cams=cams, SP=sp - origin, cfg=dense_cfg)


def _init_worker(work, gpu=None):
    cv2.setNumThreads(worker_cv_threads())
    _G.update(_load_state(work))
    _G['VIS'] = {}
    _G['gpu'] = None
    if gpu is not None:
        # T12.17: the first ngpu workers do their semi-global matching on the NVIDIA GPU
        counter, ngpu, slots = gpu
        with counter.get_lock():
            idx = counter.value
            counter.value += 1
        if idx < ngpu:
            try:
                from . import gpu_sgm
                if gpu_sgm.available() and gpu_sgm.select_variant():
                    _G['gpu'] = dict(on=True, checked=[], n=0, cpu=0, why='', idx=idx, slots=slots, mod=gpu_sgm)
            except Exception:
                _G['gpu'] = None


def _vis(n):
    if n not in _G['VIS']:
        c = _G['cams'][n]
        u, v, z = project(c, _G['SP'])
        _G['VIS'][n] = (z > 0) & (u >= 0) & (v >= 0) & (u < c['w']) & (v < c['h'])
    return _G['VIS'][n]


def neighbours(cams, SP, n, npair, ground, VIS, rmax=0.5, shared_min=0.35):
    c = cams[n]
    H = max(c['C'][2] - ground, 1.0)
    zi = c['R'][2]
    vn = VIS[n]
    out = []
    for m in cams:
        if m == n:
            continue
        d = cams[m]
        b = np.linalg.norm(d['C'] - c['C'])
        ratio = b / H
        if ratio < 0.08 or ratio > rmax:
            continue
        ang = np.degrees(np.arccos(np.clip(zi @ d['R'][2], -1, 1)))
        if ang > 30:
            continue
        shared = (vn & VIS[m]).sum() / max(vn.sum(), 1)
        if shared < shared_min:
            continue
        out.append((shared * np.exp(-((ratio - 0.2) / 0.2) ** 2), m))
    out.sort(reverse=True)
    return [m for _, m in out[:npair]]


def _ground_grid(c, zg, nx=32, ny=24):
    """ground points of a regular grid of image rays (plane at the photo's ground height)"""
    u, v = np.meshgrid(np.linspace(0, c['w'] - 1, nx), np.linspace(0, c['h'] - 1, ny))
    und = undistort_px(c, np.stack([u, v], -1).reshape(-1, 2)).reshape(-1, 2)
    rays = np.column_stack([und, np.ones(len(und))]) @ c['R']
    down = rays[:, 2] < -1e-6
    lam = np.where(down, (zg - c['C'][2]) / np.where(down, rays[:, 2], -1.0), np.nan)
    P = c['C'] + lam[:, None] * rays
    P[~(down & (lam > 0))] = np.nan
    return P


def neighbours_coverage(cams, SP, VIS, npair, ground, edge_pairs=0, edge_out=None, edge_rmax=0.85):
    """choose stereo partners so that every part of the photo is seen by at least two of them
    (the old choice took the best-scoring partners, which often all sat on one side and left
    one edge of the photo without depth); same number of partners, so no extra time"""
    names = sorted(cams)
    zg = {}
    for n in names:
        z = SP[VIS[n], 2]
        zg[n] = float(np.median(z)) if len(z) >= 30 else ground
    grid = {n: _ground_grid(cams[n], zg[n]) for n in names}
    out = {}
    state = {}
    for n in names:
        c = cams[n]
        Hn = max(c['C'][2] - zg[n], 1.0)
        G = grid[n]
        okg = np.isfinite(G[:, 0])
        vn = VIS[n]
        cand = []
        for m in names:
            if m == n:
                continue
            d = cams[m]
            ratio = np.linalg.norm(d['C'] - c['C']) / Hn
            if ratio < 0.08 or ratio > 0.5:
                continue
            if np.degrees(np.arccos(np.clip(c['R'][2] @ d['R'][2], -1, 1))) > 30:
                continue
            shared = (vn & VIS[m]).sum() / max(vn.sum(), 1)
            if shared < 0.1:
                continue
            u, v, z = project(d, np.where(okg[:, None], G, 0.0))
            seen = okg & (z > 0) & (u >= 0) & (v >= 0) & (u < d['w']) & (v < d['h'])
            if seen.mean() < 0.2:
                continue
            q = float(np.exp(-((ratio - 0.2) / 0.2) ** 2))
            cand.append((m, seen.astype(np.int32), q, shared * q))
        chosen, cnt = [], np.zeros(len(G), np.int32)
        while cand and len(chosen) < npair:
            def key(t):
                gain = (np.minimum(cnt + t[1], 2) - np.minimum(cnt, 2)).sum()
                return (gain * (0.5 + 0.5 * t[2]), t[3])
            best = max(cand, key=key)
            cand.remove(best)
            chosen.append(best[0]); cnt += best[1]
        out[n] = chosen
        if edge_pairs > 0 and edge_out is not None:
            state[n] = (G, okg, cnt.copy(), Hn)
    if edge_pairs > 0 and edge_out is not None and state:
        _edge_partners(cams, names, out, state, edge_pairs, edge_out, edge_rmax)
    return out


def _edge_partners(cams, names, out, state, edge_pairs, edge_out, edge_rmax, need_views=4):
    """T6.5: extra stereo partners only where the dense cloud would otherwise miss ground: parts of a photo
    that its partners see less than twice AND that fewer than need_views photos (the fusion needs a point
    in 3 depth maps) can give depth for. That is the block edge. Their depth is used only where the normal
    partners give none, so the rest of every depth map stays as it was."""
    nx, ny = 32, 24
    for n in names:
        G, okg, cnt, Hn = state[n]
        need = okg & (cnt < 2)
        min_gain = max(8, int(0.02 * okg.sum()))
        if need.sum() < min_gain:
            continue
        # how many photos give depth there already (their own partners see it twice)
        P = np.where(need[:, None], G, 0.0)
        views = np.zeros(len(G), np.int32)
        for m in names:
            if m == n:
                continue
            d = cams[m]
            u, v, z = project(d, P)
            ins = need & (z > 0) & (u >= 0) & (v >= 0) & (u < d['w']) & (v < d['h'])
            if not ins.any():
                continue
            Gm, okm, cm_, _ = state[m]
            ii = np.nonzero(ins)[0]
            gi = np.clip(np.round(u[ii] / max(d['w'] - 1, 1) * (nx - 1)).astype(int), 0, nx - 1)
            gj = np.clip(np.round(v[ii] / max(d['h'] - 1, 1) * (ny - 1)).astype(int), 0, ny - 1)
            k = gj * nx + gi
            views[ii] += okm[k] & (cm_[k] >= 2)
        need = need & (views < need_views)
        if need.sum() < min_gain:
            continue
        c = cams[n]
        chosen = out[n]
        ecand = []
        for m in names:
            if m == n or m in chosen:
                continue
            d = cams[m]
            ratio = np.linalg.norm(d['C'] - c['C']) / Hn
            if ratio < 0.08 or ratio > edge_rmax:
                continue
            if np.degrees(np.arccos(np.clip(c['R'][2] @ d['R'][2], -1, 1))) > 30:
                continue
            u, v, z = project(d, np.where(okg[:, None], G, 0.0))
            seen = okg & (z > 0) & (u >= 0) & (v >= 0) & (u < d['w']) & (v < d['h'])
            if (seen & need).sum() < min_gain:
                continue
            ecand.append((m, seen.astype(np.int32), float(np.exp(-((ratio - 0.2) / 0.3) ** 2))))
        extra = []
        cnt = cnt.copy()
        while ecand and len(extra) < edge_pairs:
            def gain(t):
                return int(((np.minimum(cnt + t[1], 2) - np.minimum(cnt, 2)) * need).sum())
            best = max(ecand, key=lambda t: (gain(t) * (0.5 + 0.5 * t[2]), t[2]))
            if gain(best) < min_gain:
                break
            ecand.remove(best)
            extra.append(best[0]); cnt += best[1]
        if extra:
            edge_out[n] = extra


def visibility(cams, SP):
    VIS = {}
    for n, c in cams.items():
        u, v, z = project(c, SP)
        VIS[n] = (z > 0) & (u >= 0) & (v >= 0) & (u < c['w']) & (v < c['h'])
    return VIS


def _load_work_image(n):
    cfg = _G['cfg']
    p = cfg['image_path'][n]
    return imread_raw(p)


def _rays(n):
    c = _G['cams'][n]
    u, v = np.meshgrid(np.arange(c['w'], dtype=np.float64), np.arange(c['h'], dtype=np.float64))
    und = undistort_px(c, np.stack([u, v], -1).reshape(-1, 2)).reshape(c['h'], c['w'], 2)
    return (np.concatenate([und, np.ones((c['h'], c['w'], 1))], -1) @ c['R']).astype(np.float32)


_CLAHE = None


def _cv_sgbm(a, b, mind, num, bs, P1, P2):
    return cv2.StereoSGBM_create(minDisparity=mind, numDisparities=num, blockSize=bs, P1=P1, P2=P2, disp12MaxDiff=-1,
                                 uniquenessRatio=0, speckleWindowSize=0, speckleRange=2,
                                 mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY).compute(a, b)


GPU_SLOT_WAIT_S = 120          # longest wait for a free GPU slot before matching on the CPU
STALL_MIN_S = 600              # dense stage: no photo finished for this long -> restart the rest on the CPU


def _sgbm(a, b, mind, num, bs, P1, P2):
    """one SGBM 3-way matching (CV_16S disparity). T12.17: on the GPU when this worker has one; the GPU
    code does OpenCV's integer maths, and its first matching of every disparity range size is compared
    with OpenCV: any difference (or any GPU error) and this worker stays on OpenCV from then on."""
    g = _G.get('gpu')
    if not g or not g['on']:
        if g:
            g['cpu'] += 1
        return _cv_sgbm(a, b, mind, num, bs, P1, P2)
    K = (int(num) + 31) // 32, int(bs)
    sem = g['slots']
    if not sem.acquire(block=False):
        # T12.21 (30 Nov 2026): GPU busy with another worker's matching -> this one on the CPU right away.
        # Waiting (up to 120 s) left the GPU workers idle in a queue for 1-2 GPU slots and made dense
        # slower than CPU only; now the GPU only adds speed.
        g['cpu'] += 1
        g['busy'] = g.get('busy', 0) + 1
        _gpu_note()
        return _cv_sgbm(a, b, mind, num, bs, P1, P2)
    try:
        try:
            # only if this matching fits in the GPU memory free right now (Windows would otherwise page
            # GPU memory to RAM and crawl); else the CPU does this one
            need = g['mod'].mem_needed(a.shape[0], a.shape[1], num, bs) / 2.0 ** 20
            free = g['mod'].free_mb()
            if free is not None and need > free - 300:
                raise MemoryError('matching needs ~%.0f MB, GPU has %.0f MB free' % (need, free))
            d = g['mod'].compute(a, b, mind, num, bs, P1, P2)
        finally:
            sem.release()
    except Exception as e:                     # out of GPU memory, driver error, ...: CPU for this matching
        g['cpu'] += 1
        g['why'] = ('%s: %s' % (type(e).__name__, e))[:300]
        if 'memory' not in g['why'].lower():
            g['on'] = False
        _gpu_note()
        return _cv_sgbm(a, b, mind, num, bs, P1, P2)
    if K not in g['checked']:
        g['checked'].append(K)
        mark = os.path.join(_G['work'], 'gpu_sgm', 'equal_%d_%d' % K)
        if os.path.exists(mark):               # another worker already found this size equal to OpenCV
            g['n'] += 1
            return d
        ref = _cv_sgbm(a, b, mind, num, bs, P1, P2)
        if np.array_equal(d, ref):
            try:
                os.makedirs(os.path.dirname(mark), exist_ok=True)
                open(mark, 'w').close()
            except OSError:
                pass
        else:
            g['on'] = False
            g['why'] = 'GPU result differs from OpenCV on %.4f %% of pixels (D %d, block %d)' % (
                100.0 * float((d != ref).mean()), num, bs)
            g['cpu'] += 1
            _gpu_note()
            return ref
    g['n'] += 1
    return d


def _gpu_note():
    """per-worker GPU count for the summary line (written by GPU workers only)"""
    g = _G.get('gpu')
    if not g:
        return
    try:
        from .common import write_json
        d = os.path.join(_G['work'], 'gpu_sgm')
        os.makedirs(d, exist_ok=True)
        write_json(os.path.join(d, 'worker_%d.json' % g['idx']),
                   dict(gpu=g['n'], cpu=g['cpu'], busy=g.get('busy', 0), on=g['on'], why=g['why'],
                        checked=[list(k) for k in g['checked']]))
    except Exception:
        pass


def _sgbm_lr(ga, gb, va, vb, mind, num, bs, p2, want_b=False):
    """semi-global matching a->b and b->a with a left-right check; disparity (NaN = rejected).
    want_b (T12.11): also return photo b's disparity from the same two matchings, checked the same
    way, so the pair is matched once and serves both photos."""
    H, W = ga.shape
    P1, P2 = 8 * bs * bs, p2 * bs * bs
    disp = _sgbm(ga, gb, mind, num, bs, P1, P2).astype(np.float32) / 16.0
    dr = -_sgbm(gb, ga, -(mind + num) + 1, num, bs, P1, P2).astype(np.float32) / 16.0
    xs = np.broadcast_to(np.arange(W, dtype=np.float32)[None, :], (H, W))
    ys = np.ascontiguousarray(np.broadcast_to(np.arange(H, dtype=np.float32)[:, None], (H, W)))
    mxb = (xs - disp).astype(np.float32)
    back = cv2.remap(dr, mxb, ys, cv2.INTER_NEAREST, borderValue=-1e6)
    vbm = cv2.remap(vb.astype(np.uint8), mxb, ys, cv2.INTER_NEAREST).astype(bool)
    ok = (disp > mind) & (np.abs(back - disp) <= 1.0) & va & vbm
    out_a = np.where(ok, disp, np.nan).astype(np.float32)
    if not want_b:
        return out_a
    mxa = (xs + dr).astype(np.float32)
    fwd = cv2.remap(disp, mxa, ys, cv2.INTER_NEAREST, borderValue=-1e6)
    vam = cv2.remap(va.astype(np.uint8), mxa, ys, cv2.INTER_NEAREST).astype(bool)
    okb = (dr > mind) & (np.abs(fwd - dr) <= 1.0) & vb & vam
    return out_a, np.where(okb, dr, np.nan).astype(np.float32)


def _pair_depth(a, b, ia, ib, rays_a, rays_b=None):
    global _CLAHE
    if _CLAHE is None:
        _CLAHE = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    ca, cb = _G['cams'][a], _G['cams'][b]
    B = np.linalg.norm(cb['C'] - ca['C'])
    e1 = (cb['C'] - ca['C']) / B
    zavg = ca['R'][2] + cb['R'][2]; zavg /= np.linalg.norm(zavg)
    e2 = np.cross(zavg, e1); e2 /= np.linalg.norm(e2)
    e3 = np.cross(e1, e2)
    Rr = np.stack([e1, e2, e3])
    f = float(ca['K'][0, 0])
    pts = []
    for c in (ca, cb):
        cs = np.array([[0, 0], [c['w'], 0], [0, c['h']], [c['w'], c['h']], [c['w'] / 2, 0], [c['w'] / 2, c['h']],
                       [0, c['h'] / 2], [c['w'], c['h'] / 2]], float)
        und = undistort_px(c, cs.reshape(-1, 2))
        rr = (np.column_stack([und, np.ones(len(und))]) @ c['R']) @ Rr.T
        pts.append(rr[:, :2] / rr[:, 2:3])
    pts = np.concatenate(pts)
    lo, hi = pts.min(0), pts.max(0)
    maxside = 1.7 * max(ca['w'], ca['h'])
    scale = min(1.0, maxside / (f * (hi - lo).max()))
    fr = f * scale
    W = int(np.ceil(fr * (hi[0] - lo[0]))); H = int(np.ceil(fr * (hi[1] - lo[1])))
    cx, cy = -lo[0] * fr, -lo[1] * fr
    rect = [np.zeros((H, W), np.uint8), np.zeros((H, W), np.uint8)]
    ga_src = cv2.cvtColor(ia, cv2.COLOR_BGR2GRAY); gb_src = cv2.cvtColor(ib, cv2.COLOR_BGR2GRAY)
    xs_row = ((np.arange(W, dtype=np.float32) - cx) / fr)
    Rr32 = Rr.astype(np.float32)
    for r0 in range(0, H, 256):
        rows = ((np.arange(r0, min(H, r0 + 256), dtype=np.float32) - cy) / fr)
        uu, vv = np.meshgrid(xs_row, rows)
        dirs_w = np.stack([uu, vv, np.ones_like(uu)], -1) @ Rr32
        for k, (c, img) in enumerate(((ca, ga_src), (cb, gb_src))):
            Xc = dirs_w @ c['R'].T.astype(np.float32)
            mx, my = project_cam_coords(c, Xc)
            mx[Xc[..., 2] <= 0] = -1
            rect[k][r0:r0 + len(rows)] = cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    ga, gb = rect
    both = _vis(a) & _vis(b)
    if both.sum() < 30:
        return None
    Zs = ((_G['SP'][both] - ca['C']) @ Rr.T)[:, 2]
    Zs = Zs[Zs > 0]
    if len(Zs) < 30:
        return None
    d = fr * B / Zs
    lo_d, hi_d = np.percentile(d, 0.5) - 20, np.percentile(d, 99.5) + 20
    mind = int(np.floor(lo_d)); num = int(np.ceil((hi_d - lo_d) / 16.0)) * 16
    if num <= 0 or num > 2048:
        return None
    va, vb = ga > 0, gb > 0
    ga = np.where(va, _CLAHE.apply(ga), 0).astype(np.uint8); gb = np.where(vb, _CLAHE.apply(gb), 0).astype(np.uint8)
    want_b = rays_b is not None
    dispv = _sgbm_lr(ga, gb, va, vb, mind, num, bs=int(_G['cfg'].get('block', 7)), p2=64, want_b=want_b)
    if want_b:
        dispv, dispb = dispv
    if _G['cfg'].get('half_fill'):
        # second pass at half resolution, used only where the full-resolution pass failed
        # (leaf canopy and weak texture match far more reliably at the coarser scale)
        k3 = np.ones((3, 3), np.uint8)
        gah, gbh = cv2.pyrDown(ga), cv2.pyrDown(gb)
        hsz = (gah.shape[1], gah.shape[0])
        vah = cv2.erode(cv2.resize(va.astype(np.uint8), hsz, interpolation=cv2.INTER_NEAREST), k3) > 0
        vbh = cv2.erode(cv2.resize(vb.astype(np.uint8), hsz, interpolation=cv2.INTER_NEAREST), k3) > 0
        mind_h = int(np.floor(mind / 2.0))
        num_h = int(np.ceil(((mind + num) / 2.0 + 1 - mind_h) / 16.0)) * 16
        dh = _sgbm_lr(gah, gbh, vah, vbh, mind_h, num_h, bs=5, p2=64, want_b=want_b)
        if want_b:
            dh, dhb = dh
            dhb = cv2.resize(dhb * 2.0, (W, H), interpolation=cv2.INTER_NEAREST)
            dispb = np.where(np.isfinite(dispb), dispb, dhb).astype(np.float32)
            del dhb
        dh = cv2.resize(dh * 2.0, (W, H), interpolation=cv2.INTER_NEAREST)
        dispv = np.where(np.isfinite(dispv), dispv, dh).astype(np.float32)
        del gah, gbh, vah, vbh, dh
    def _to_photo(rays, disp_r):
        r = rays @ Rr32.T
        ur = (fr * r[..., 0] / r[..., 2] + cx).astype(np.float32)
        vr = (fr * r[..., 1] / r[..., 2] + cy).astype(np.float32)
        dd = cv2.remap(disp_r, ur, vr, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=float('nan'))
        return (fr * B / dd / r[..., 2]).astype(np.float32)
    lam = _to_photo(rays_a, dispv)
    if want_b:
        return lam, _to_photo(rays_b, dispb)
    return lam


def _pair_file(n, m):
    return os.path.join(_G['work'], 'depth_pairs', '%s__%s.npz' % (n, m))


def _cache_take(n, m):
    """depth of photo n already matched together with m (in m's job), or None; the file is used once"""
    f = _pair_file(n, m)
    if not os.path.exists(f):
        return None
    try:
        z = np.load(f)
        q = z['q']; lo = float(z['lo']); st = float(z['step'])
        D = np.where(q == 65535, np.nan, lo + q.astype(np.float32) * st).astype(np.float32)
    except Exception:  # noqa: BLE001
        return None
    try:
        os.remove(f)
    except OSError:
        pass
    return D


def _cache_put(n, m, D):
    """keep photo n's depth from pair (m, n) until n's own job takes it (16-bit, < 1 mm steps)"""
    ok = np.isfinite(D)
    if ok.sum() < 100:
        return
    lo, hi = float(D[ok].min()), float(D[ok].max())
    st = max((hi - lo) / 65000.0, 1e-6)
    q = np.full(D.shape, 65535, np.uint16)
    q[ok] = np.clip(np.round((D[ok] - lo) / st), 0, 65000).astype(np.uint16)
    f = _pair_file(n, m)
    tmp = f + '.tmp.npz'
    np.savez(tmp, q=q, lo=lo, step=st)
    safe_replace(tmp, f)


def _match(n, m, ia, rays, lists_m):
    """depth of photo n from pair (n, m); T12.11: matched once for both photos when m will need it too"""
    D = _cache_take(n, m)              # this pair was already matched in m's job
    if D is not None:
        return D
    dep = os.path.join(_G['work'], 'depth')
    want_b = (n in lists_m and not os.path.exists(os.path.join(dep, m + '.npy'))
              and not os.path.exists(_pair_file(m, n)))
    try:
        if want_b:
            res = _pair_depth(n, m, ia, _load_work_image(m), rays, _rays(m))
            D, Db = res if res is not None else (None, None)
            if Db is not None:
                _cache_put(m, n, Db)
            del Db
        else:
            D = _pair_depth(n, m, ia, _load_work_image(m), rays)
    except (cv2.error, TypeError):
        D = None
    return D


def _combine(S, rel_tol):
    with np.errstate(all='ignore'), warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)      # all-NaN pixels are expected (no overlap there)
        med = np.nanmedian(S, 0)
        agree = np.abs(S - med) <= rel_tol * med
        cnt = agree.sum(0)
        good = cnt >= 2
        fused = np.where(good, np.nansum(np.where(agree, S, 0), 0) / np.maximum(cnt, 1), np.nan).astype(np.float32)
    return fused, good


def dense_one(n):
    t = time.time()
    cfg = _G['cfg']
    out = os.path.join(_G['work'], 'depth', n + '.npy')
    if os.path.exists(out):
        return n, -1.0, 0.0
    nb = cfg['neighbours'].get(n, [])
    eb = (cfg.get('edge_neighbours') or {}).get(n, [])
    if len(nb) + len(eb) < 2:
        np.save(out, np.zeros((0,), np.float32))
        return n, 0.0, time.time() - t
    ia = _load_work_image(n)
    rays = _rays(n)
    edge_all = cfg.get('edge_neighbours') or {}

    def lists(m):
        return list(cfg['neighbours'].get(m, [])) + list(edge_all.get(m, []))
    Ds = [D for D in (_match(n, m, ia, rays, lists(m)) for m in nb) if D is not None]
    Es = [D for D in (_match(n, m, ia, rays, lists(m)) for m in eb) if D is not None]
    del rays
    if len(Ds) + len(Es) < 2:
        np.save(out, np.zeros((0,), np.float32))
        return n, 0.0, time.time() - t
    if len(Ds) >= 2:
        S = np.stack(Ds)
        fused, good = _combine(S, cfg['rel_tol'])
    else:
        S = np.stack(Ds) if Ds else None
        fused = np.full(ia.shape[:2], np.nan, np.float32); good = np.zeros(ia.shape[:2], bool)
    del Ds
    if Es:
        # T6.5: pixels the normal partners leave without depth, from all pairs together
        S2 = np.concatenate([S, np.stack(Es)]) if S is not None else np.stack(Es)
        del Es, S
        f2, g2 = _combine(S2, cfg['rel_tol'])
        del S2
        fill = g2 & ~good
        fused = np.where(fill, f2, fused).astype(np.float32)
        good = good | fill
    tmp = out + '.tmp.npy'
    np.save(tmp, fused)
    safe_replace(tmp, out)
    _gpu_note()
    return n, float(good.mean()), time.time() - t


def _gpu_plan(nw, size):
    """T12.17: how many dense workers match on the NVIDIA GPU and how many may use it at once.
    Off in compute mode CPU, with PARALLAX3D_GPU_SGM=0, without an NVIDIA GPU or without Numba CUDA."""
    mode = (os.environ.get('PARALLAX3D_GENERAL_ENGINE_MODE') or 'auto').strip().lower()
    if mode == 'cpu' or os.environ.get('PARALLAX3D_GPU_SGM', '1').strip().lower() in ('0', 'off', 'false', 'no'):
        return 0, 0, ''
    try:
        from . import gpu_sgm
    except Exception:
        return 0, 0, ''
    if not gpu_sgm._HAVE_NUMBA:
        info = gpu_sgm.nvidia_gpu()
        return 0, 0, (', GPU matching off: NVIDIA %s found but Numba CUDA is not installed' % info[0]) if info else ''
    info = gpu_sgm.nvidia_gpu()
    if info is None:
        return 0, 0, ''
    name, free_mb = info
    # the GPU code must give OpenCV's numbers on test pairs here first (also catches driver / toolkit problems)
    variant = gpu_sgm.select_variant()
    gpu_sgm.release()
    if not variant:
        return 0, 0, ', GPU matching off: %s (%s)' % (name, gpu_sgm._VARIANT.get('why') or 'CUDA not usable from Python')
    # largest matching: rectified pairs are up to ~1.6x the photo side, disparity range up to ~192
    side = max(max(s) for s in size.values())
    need = gpu_sgm.mem_needed(int(side * 1.2), int(side * 1.6), 192) / 2.0 ** 20
    ctx_mb = 450.0                              # CUDA context + Numba kernels per worker process
    nslot = 2 if free_mb >= 2 * need + 4 * ctx_mb + 1024 else 1
    ngpu = int((free_mb - 1024 - nslot * need) // ctx_mb)
    ngpu = max(0, min(nw, 8, ngpu))
    if ngpu == 0:
        return 0, 0, ', GPU matching off: %s has %.0f MB free, one matching needs ~%.0f MB' % (name, free_mb, need)
    return ngpu, nslot, ', semi-global matching on the GPU in %d of them (%s, %.0f MB free)' % (ngpu, name, free_mb)


def _gpu_summary(gdir):
    import glob
    gpu = cpu = busy = 0
    whys = []
    for p in sorted(glob.glob(os.path.join(gdir, 'worker_*.json'))):
        try:
            d = read_json(p)
        except Exception:
            continue
        gpu += int(d.get('gpu', 0)); cpu += int(d.get('cpu', 0)); busy += int(d.get('busy', 0))
        if d.get('why'):
            whys.append(d['why'])
    if gpu + cpu == 0:
        warn('GPU matching: no GPU worker reported back (GPU not usable, or a GPU worker stopped) - matchings done on the CPU')
    else:
        log('GPU matching: %d matchings on the GPU (each size checked equal to the CPU result), %d on the CPU in GPU workers'
            ' (%d of them because the GPU was busy)' % (gpu, cpu, busy))
    for w in sorted(set(whys))[:3]:
        warn('GPU matching fell back to the CPU: %s' % w)


DEPTH_VERSION = 4       # bump when the matching itself changes (3: working photos kept per size, 4: pairs matched once)


def depth_key(sfm, size, nbrs, P, edge=None):
    import hashlib
    import json
    key = dict(v=DEPTH_VERSION, cams=sfm['cams'], size=size, nbrs=nbrs, rel_tol=P['rel_tol'],
               half=bool(P.get('dense_half_fill')))
    if edge:
        key['edge'] = edge
    if int(P.get('sgm_block') or 7) != 7:          # Processing options: matching window (7 x 7 by default)
        key['block'] = int(P['sgm_block'])
    if P.get('_dense_engine', 'sgm') != 'sgm':      # T6.7: depth maps from another engine are not reused by SGBM
        key['engine'] = P['_dense_engine']
    return hashlib.md5(json.dumps(key, sort_keys=True, default=str).encode('utf-8')).hexdigest()


def rekey_depth(paths, P, old_sfm, new_sfm, scale=1.0):
    """After a GCP update moved the cameras as one rigid block (times `scale`), the
    depth maps stay valid: depth along each camera's own axis only scales. Rescale
    them and record them as made for the new cameras. False when the maps on disk
    were not made for the old cameras (they are then left to the normal check)."""
    ddir = os.path.join(paths.work, 'depth')
    cfg = read_json(os.path.join(paths.work, 'dense_cfg.json'))
    if not cfg or not os.path.isdir(ddir):
        return False
    kfile = os.path.join(ddir, '_key.txt')
    try:
        with open(kfile, 'r', encoding='utf-8') as f:
            old = f.read().strip()
    except OSError:
        return False
    if old != depth_key(old_sfm, cfg['size'], cfg['neighbours'], P, cfg.get('edge_neighbours')):
        return False
    if abs(scale - 1.0) > 1e-12:
        for f in os.listdir(ddir):
            if not f.endswith('.npy') or f.endswith('.tmp.npy'):
                continue
            pth = os.path.join(ddir, f)
            d = np.load(pth)
            if d.ndim == 2:
                tmp = pth[:-4] + '.tmp.npy'
                np.save(tmp, (d * np.float32(scale)).astype(np.float32))
                safe_replace(tmp, pth)
    with open(kfile, 'w', encoding='utf-8') as f:
        f.write(depth_key(new_sfm, cfg['size'], cfg['neighbours'], P, cfg.get('edge_neighbours')))
    return True


def _reset_depth_if_stale(work, sfm, size, nbrs, P, edge=None):
    """depth maps on disk are reused only if they were made from the same cameras, photo sizes,
    partners and settings (lets an interrupted run resume; a rerun after new cameras/GCPs or
    another preset starts the depth maps from scratch)"""
    key = depth_key(sfm, size, nbrs, P, edge)
    ddir = os.path.join(work, 'depth')
    kfile = os.path.join(ddir, '_key.txt')
    old = None
    try:
        with open(kfile, 'r', encoding='utf-8') as f:
            old = f.read().strip()
    except OSError:
        pass
    if old != key:
        n_old = 0
        for f in os.listdir(ddir):
            if f.endswith('.npy'):
                try:
                    os.remove(os.path.join(ddir, f)); n_old += 1
                except OSError as exc:
                    warn('could not remove old depth map %s (%s)' % (f, exc))
        if n_old:
            log('Generating point cloud: %d depth maps from an earlier run do not match the current cameras/settings, rebuilding them' % n_old)
        with open(kfile, 'w', encoding='utf-8') as f:
            f.write(key)


def run(paths, P, sfm):
    work = paths.work
    os.makedirs(os.path.join(work, 'depth'), exist_ok=True)
    origin = np.r_[np.mean([c['C'][:2] for c in sfm['cams'].values()], 0), 0.0]
    names = sorted(sfm['cams'])
    # working images at the preset resolution (raw sensor orientation)
    size, image_path = {}, {}
    target = P['dense_size']
    if P.get('dense_scale'):
        # Processing options: point cloud image scale relative to the photos (1 = original size)
        sc = float(P['dense_scale'])
        long_side = max(max(v) for v in sfm['full_size'].values())
        target = None if sc >= 1 else max(256, int(round(long_side * sc)))
        log('Processing options: dense matching on photos at %g of their size' % min(1.0, sc))
    # one folder per working size: a folder left by another preset holds photos of another
    # size, and reusing them with this preset's cameras broke the dense matching
    img_dir = os.path.join(work, 'dense_images_%s' % (target or 'full'))
    import shutil
    for old in os.listdir(work):
        if old.startswith('dense_images') and os.path.join(work, old) != img_dir and os.path.isdir(os.path.join(work, old)):
            shutil.rmtree(os.path.join(work, old), ignore_errors=True)
    os.makedirs(img_dir, exist_ok=True)
    from concurrent.futures import ThreadPoolExecutor

    def prep(n):
        W, H = sfm['full_size'][n]
        if target is None or max(W, H) <= target:
            return n, (W, H), os.path.join(paths.images, n)
        s = target / float(max(W, H))
        w2, h2 = int(round(W * s)), int(round(H * s))
        dst = os.path.join(img_dir, os.path.splitext(n)[0] + '.jpg')
        if not os.path.exists(dst):
            img = imread_raw(os.path.join(paths.images, n))
            imwrite(dst, cv2.resize(img, (w2, h2), interpolation=cv2.INTER_AREA), 95)
        return n, (w2, h2), dst
    with ThreadPoolExecutor(cpu_count()) as ex:
        for n, sz, p in ex.map(prep, names):
            size[n] = sz; image_path[n] = p
    # neighbour choice (in the main process, cheap)
    sp = sparse_xyz_for_geometry(os.path.join(work, 'sparse.npz'))
    cams = {}
    for n, c in sfm['cams'].items():
        cams[n] = scaled(make_cam(c['K'], c['dist'], c['R'], np.array(c['C']) - origin, c['w'], c['h'], c.get('model')), *size[n])
    SP = sp - origin
    ground = float(np.median(SP[:, 2])) if len(SP) else 0.0
    VIS = visibility(cams, SP)
    # T6.5 (cloud, 27 Nov 2026, SODA 30 photos): ground seen by only 3-4 photos at the block edge got no
    # depth (its photos were not stereo partners). Extra partners there: reference software ground covered 81 -> 93 %,
    # area 2.25 -> 2.57 ha, the rest of the cloud unchanged (0.0 cm); full SODA +10 % photo pairs.
    edge = {}
    try:
        nbrs = neighbours_coverage(cams, SP, VIS, P['npair'], ground, edge_pairs=int(P.get('dense_edge_pairs') or 0),
                                   edge_out=edge)
    except Exception as e:                       # never block processing on the partner choice
        warn('coverage-based stereo partner choice failed (%s); using the simple choice' % e)
        nbrs = {}; edge = {}
    if edge:
        log('Stereo partners: %d photos get %d extra partners for parts the normal partners see less than twice '
            '(block edges)' % (len(edge), sum(len(v) for v in edge.values())))
    wide = 0
    for n in names:
        if len(nbrs.get(n, [])) < 2:
            nbrs[n] = neighbours(cams, SP, n, P['npair'], ground, VIS)
        if len(nbrs[n]) < 2:
            # photos far apart for their height (wide-angle / fisheye flights): no partner within the usual
            # baseline, so allow wider pairs for this photo only (photos that found partners are unchanged)
            more = neighbours(cams, SP, n, P['npair'], ground, VIS, rmax=0.8, shared_min=0.2)
            if len(more) > len(nbrs[n]):
                nbrs[n] = more; wide += 1
    if wide:
        log('Stereo partners: %d of %d photos had no partner within the usual baseline; wider pairs used for them'
            % (wide, len(names)))
    from .common import write_json
    write_json(os.path.join(work, 'dense_cfg.json'), dict(origin=origin.tolist(), size=size, image_path=image_path,
                                                          neighbours=nbrs, rel_tol=P['rel_tol'],
                                                          **({'edge_neighbours': edge} if edge else {}),
                                                          half_fill=bool(P.get('dense_half_fill', False)),
                                                          **({'block': int(P['sgm_block'])} if P.get('sgm_block') else {})))
    # T6.7: dense engine chosen from this PC (NVIDIA GPU + COLMAP CUDA build -> COLMAP PatchMatch, else SGBM)
    from . import dense_colmap
    try:
        engine, why = dense_colmap.choose(P, size, cams)
    except Exception as e:
        engine, why = 'sgm', 'engine check failed (%s): semi-global matching (SGBM)' % e
    P['_dense_engine'] = engine
    log('Dense matching engine: %s' % why)
    _reset_depth_if_stale(work, sfm, size, nbrs, P, edge)
    if engine == 'colmap':
        t_c = time.time()
        try:
            got = dense_colmap.run(work, names, cams, size, image_path, nbrs, edge, SP, os.path.join(work, 'depth'))
        except Exception as e:
            warn('COLMAP PatchMatch failed (%s: %s); semi-global matching does the depth maps' % (type(e).__name__, e))
            got = 0
        log('COLMAP PatchMatch: %d of %d depth maps in %.1f min%s' % (
            got, len(names), (time.time() - t_c) / 60,
            '' if got >= len(names) else '; the other %d photos with semi-global matching' % (len(names) - got)))
    px = max(w * h for w, h in size.values())
    gb = max(0.6, px / 6e6 * 1.0)      # measured peak: 3.65 GB per worker at 24 MP
    nw = workers_for(gb)
    ctx = mp.get_context('spawn')
    ngpu, nslot, gpu_txt = _gpu_plan(nw, size)
    log('Generating point cloud: dense matching %d photos at %d px, %d neighbours each, %d parallel workers%s%s'
        % (len(names), max(max(s) for s in size.values()), P['npair'], nw,
           ', half-resolution fill on' if P.get('dense_half_fill') else '', gpu_txt))
    t0 = time.time()
    done = 0
    gdir = os.path.join(work, 'gpu_sgm')
    shutil.rmtree(gdir, ignore_errors=True)
    gpu_args = (ctx.Value('i', 0), ngpu, ctx.BoundedSemaphore(nslot)) if ngpu > 0 else None
    set_worker_threads(nw)
    pdir = os.path.join(work, 'depth_pairs')
    shutil.rmtree(pdir, ignore_errors=True)
    os.makedirs(pdir, exist_ok=True)
    # T12.11: photos are started in a spread order (every k-th photo first), so the photos matched at the
    # same time are seldom partners of each other and most pairs are matched once for both photos
    k = max(2, nw + 1)
    order = [n for j in range(k) for n in names[j::k]]
    ddir = os.path.join(work, 'depth')
    pending = [n for n in order if not os.path.exists(os.path.join(ddir, n + '.npy'))]
    done = len(order) - len(pending)
    if not pending:
        log('Dense matching finished in %.1f min' % ((time.time() - t0) / 60))
        return dict(origin=origin, size=size, image_path=image_path, neighbours=nbrs)
    slowest = 0.0
    for attempt in range(2):
        # attempt 0: as planned (GPU workers if any); attempt 1: photos left after a stall, CPU only
        args = gpu_args if attempt == 0 else None
        with ctx.Pool(nw, initializer=_init_worker, initargs=(work, args)) as pool:
            jobs = {n: pool.apply_async(dense_one, (n,)) for n in pending}
            left = set(pending)
            last = time.time()
            while left:
                moved = False
                for n in list(left):
                    r = jobs[n]
                    if not r.ready():
                        continue
                    left.discard(n)
                    moved = True
                    nn, valid, dt = r.get()          # a Python error in a photo still stops the stage, as before
                    slowest = max(slowest, dt)
                    done += 1
                    if valid >= 0:
                        log('densify point cloud: %d/%d photos (%s: %.0f%% of pixels, %.0fs)' % (done, len(names), nn, 100 * valid, dt))
                if moved:
                    last = time.time()
                elif attempt == 0 and args is not None and time.time() - last > max(STALL_MIN_S, 4 * slowest):
                    break                                # only GPU workers can hang; the CPU retry just waits
                else:
                    time.sleep(1)
            if left:
                pool.terminate()
        if not left:
            break
        warn('densify point cloud: no photo finished for %.0f min (%d left: %s) - a worker stopped answering; '
             'redoing them on the CPU' % ((time.time() - last) / 60, len(left), ', '.join(sorted(left)[:5])))
        pending = sorted(left)
        gpu_args = None
    else:
        raise RuntimeError('dense matching stopped: %d photos could not be finished' % len(left))
    shutil.rmtree(pdir, ignore_errors=True)
    if ngpu > 0:
        _gpu_summary(gdir)
    log('Dense matching finished in %.1f min' % ((time.time() - t0) / 60))
    return dict(origin=origin, size=size, image_path=image_path, neighbours=nbrs)
