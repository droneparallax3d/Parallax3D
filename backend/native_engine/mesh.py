# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Textured 2.5D surface mesh from my DSM.
Grid triangulation along the flatter diagonal, quadric decimation, then texture:
upward faces from my orthophoto, steep faces (walls) from the photo that looks
most squarely at them (z-buffer checked), packed into 4096 px atlas pages."""
import os
import math
import time

import numpy as np
import cv2
import rasterio
from rasterio.windows import from_bounds

from .common import log, warn, read_json, imread_raw
from .camera import make_cam, scaled, project
from . import geo

WALL_NZ = 0.45
PAGE = 4096


def _cams(sfm, off):
    cams = {}
    for n, c in sfm['cams'].items():
        cam = make_cam(c['K'], c['dist'], c['R'], np.array(c['C']) - off, c['w'], c['h'], c.get('model'))
        cams[n] = scaled(cam, *sfm['full_size'][n])
    return cams


FS_BYTES_PER_FACE = 330      # measured: decimation peak ~4.8 GB for 14.6 M input triangles


def _simplify_worker(inp, out, target):
    import fast_simplification
    z = np.load(inp)
    V, F = fast_simplification.simplify(z['V'], z['F'], target_count=int(target), agg=5)
    np.save(out + '_V.npy', np.asarray(V, np.float64))
    np.save(out + '_F.npy', np.asarray(F, np.int64))


def _simplify(V, F, target, work):
    """quadric decimation in a child process: the library keeps its working memory until the
    process ends, so running it separately gives that memory back for texturing"""
    import multiprocessing as mp
    inp = os.path.join(work, 'mesh_decimate_in.npz')
    out = os.path.join(work, 'mesh_decimate_out')
    np.savez(inp, V=V, F=F)
    ctx = mp.get_context('spawn')
    p = ctx.Process(target=_simplify_worker, args=(inp, out, target))
    p.start(); p.join()
    try:
        if p.exitcode != 0:
            raise RuntimeError('mesh decimation stopped (exit code %s) - not enough free memory?' % p.exitcode)
        V2, F2 = np.load(out + '_V.npy'), np.load(out + '_F.npy')
    finally:
        for f in (inp, out + '_V.npy', out + '_F.npy'):
            try:
                os.remove(f)
            except OSError:
                pass
    return V2, F2


def run(paths, P, sfm, ortho_tif):
    from .common import free_ram_gb
    t0 = time.time()
    s = np.load(os.path.join(paths.work, 'surface.npz'))
    D, FP, x0, y1, R = s['dsm'].astype(np.float32), s['footprint'], float(s['x0']), float(s['y1']), float(s['res'])
    for _ in range(2):
        D = cv2.bilateralFilter(D, 9, 0.30, 3.0)
    res = P['mesh_res']
    # grid triangles before decimation, limited by the free memory of this computer
    n_in = 2.0 * FP.sum() * (R / res) ** 2
    max_in = min(6.0 * P['mesh_faces'], max(2.0 * P['mesh_faces'], (free_ram_gb() - 1.5) * 1e9 / FS_BYTES_PER_FACE))
    if n_in > max_in:
        res = res * math.sqrt(n_in / max_in)
        log('Building 3D mesh: grid widened to %.1f cm to fit the free memory' % (res * 100))
    f = res / R
    H, W = int(D.shape[0] / f), int(D.shape[1] / f)
    gx = ((np.arange(W) + 0.5) * f - 0.5).astype(np.float32); gy = ((np.arange(H) + 0.5) * f - 0.5).astype(np.float32)
    mx, my = np.meshgrid(gx, gy)
    Z = cv2.remap(D, mx, my, cv2.INTER_LINEAR)
    M = cv2.remap(FP.astype(np.uint8), mx, my, cv2.INTER_NEAREST) > 0
    del mx, my
    fr = read_json(os.path.join(paths.work, 'frame.json'))
    frame = geo.export_frame(sfm['work_crs'], fr)
    if isinstance(frame, geo.OffsetFrame):
        OFF = frame.ref.copy()          # same offset as coords.txt / reconstruction.json (ODM)
    else:
        OFF = np.array([math.floor(x0 / 100) * 100, math.floor((y1 - H * res) / 100) * 100, 0.0])
    X = (x0 + (np.arange(W) + 0.5) * res) - OFF[0]
    Y = (y1 - (np.arange(H) + 0.5) * res) - OFF[1]
    vid = -np.ones((H, W), np.int64); vid[M] = np.arange(M.sum())
    XX, YY = np.meshgrid(X, Y)
    V = np.column_stack([XX[M], YY[M], Z[M]]).astype(np.float64)
    del XX, YY
    a, b, c, d = vid[:-1, :-1], vid[:-1, 1:], vid[1:, :-1], vid[1:, 1:]
    za, zb, zc, zd = Z[:-1, :-1], Z[:-1, 1:], Z[1:, :-1], Z[1:, 1:]
    ok = (a >= 0) & (b >= 0) & (c >= 0) & (d >= 0)
    diag = np.abs(za - zd) <= np.abs(zb - zc)
    F1 = np.where(diag[..., None], np.stack([a, c, d], -1), np.stack([a, c, b], -1))[ok]
    F2 = np.where(diag[..., None], np.stack([a, d, b], -1), np.stack([b, c, d], -1))[ok]
    F = np.concatenate([F1, F2]).astype(np.int32)
    del F1, F2, a, b, c, d, za, zb, zc, zd, vid
    log('Building 3D mesh: %d vertices, %d triangles on a %.0f cm grid' % (len(V), len(F), res * 100))
    del D
    if len(F) > P['mesh_faces']:
        V, F = _simplify(V, F, P['mesh_faces'], paths.work)
    F = F.astype(np.int64)
    log('Building 3D mesh: decimated to %d triangles (%.0fs)' % (len(F), time.time() - t0))
    e1 = V[F[:, 1]] - V[F[:, 0]]; e2 = V[F[:, 2]] - V[F[:, 0]]
    Nn = np.cross(e1, e2); ar = np.linalg.norm(Nn, axis=1)
    keep = ar > 1e-10
    F, Nn, ar = F[keep], Nn[keep], ar[keep]
    Nn /= ar[:, None]
    flip = Nn[:, 2] < 0
    F[flip] = F[flip][:, [0, 2, 1]]; Nn[flip] *= -1
    CEN = V[F].mean(1)
    wall = Nn[:, 2] < WALL_NZ

    # ---- local frame for the viewer copy (frame read above) ----

    # ---- untextured mesh (PLY, local frame) ----
    os.makedirs(paths.meshing, exist_ok=True)
    VL = frame.to_local(V + OFF)
    hdr = ('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n'
           'element face %d\nproperty list uchar int vertex_indices\nend_header\n' % (len(V), len(F)))
    with open(paths.pw('odm_meshing', 'odm_mesh.ply'), 'wb') as fh:
        fh.write(hdr.encode())
        VL.astype('<f4').tofile(fh)
        fa = np.empty(len(F), dtype=[('n', 'u1'), ('i', '<i4', 3)]); fa['n'] = 3; fa['i'] = F
        fa.tofile(fh)

    # ---- wall views ----
    cams = _cams(sfm, OFF)
    names = sorted(cams)
    widx = np.nonzero(wall)[0]
    best_cam = -np.ones(len(F), np.int32)
    if len(widx):
        ZS = 0.125
        gsel = np.zeros_like(M); gsel[::2, ::2] = True; gsel &= M
        GXg, GYg = np.meshgrid(X, Y)
        GP = np.column_stack([GXg[gsel], GYg[gsel], Z[gsel]]); del GXg, GYg
        # best KTOP photos per wall triangle (score + photo index); memory stays
        # proportional to the wall count, not wall count x photo count
        KTOP = 8
        nwl = len(widx)
        TS = np.zeros((nwl, KTOP), np.float32); TI = np.zeros((nwl, KTOP), np.int32)
        rows = np.arange(nwl)
        Pw = CEN[widx]; Nw = Nn[widx]
        for ci, n in enumerate(names):
            c = cams[n]
            u, v, z = project(c, GP)
            zw, zh = int(c['w'] * ZS), int(c['h'] * ZS)
            ui = np.clip(np.nan_to_num(u * ZS, nan=-1.0), -1, 1e9).astype(np.int64); vi = np.clip(np.nan_to_num(v * ZS, nan=-1.0), -1, 1e9).astype(np.int64)
            m = (z > 0) & (ui >= 0) & (vi >= 0) & (ui < zw) & (vi < zh)
            zb = np.full(zh * zw, np.inf, np.float32)
            np.minimum.at(zb, vi[m] * zw + ui[m], z[m].astype(np.float32))
            zb = cv2.erode(zb.reshape(zh, zw), np.ones((3, 3), np.uint8))
            u, v, z = project(c, Pw)
            inside = (z > 0) & (u > 20) & (v > 20) & (u < c['w'] - 20) & (v < c['h'] - 20)
            zu = np.clip(np.nan_to_num(u * ZS, posinf=0.0, neginf=0.0), -1, zw).astype(np.int64).clip(0, zw - 1)
            zv = np.clip(np.nan_to_num(v * ZS, posinf=0.0, neginf=0.0), -1, zh).astype(np.int64).clip(0, zh - 1)
            vis = inside & (z <= zb[zv, zu] + 0.6)
            dirn = c['C'] - Pw; dist = np.linalg.norm(dirn, axis=1); dirn /= dist[:, None]
            cosang = (Nw * dirn).sum(1)
            sc = np.where(vis & (cosang > 0.15), cosang * (80.0 / dist), 0).astype(np.float32)
            slot = TS.argmin(1)
            upd = sc > TS[rows, slot]
            TS[rows[upd], slot[upd]] = sc[upd]; TI[rows[upd], slot[upd]] = ci
        # one photo per 2 m wall patch and facing direction (fewer texture seams), chosen by the
        # summed scores of the patch's triangles; a triangle the chosen photo cannot see keeps its own best
        az = np.floor((np.degrees(np.arctan2(Nw[:, 1], Nw[:, 0])) + 180) / 45).astype(np.int64) % 8
        key = (np.floor(Pw[:, 0] / 2).astype(np.int64) * 100003 + np.floor(Pw[:, 1] / 2).astype(np.int64)) * 8 + az
        uk, inv = np.unique(key, return_inverse=True)
        pos = TS > 0
        pk = np.repeat(inv, KTOP)[pos.ravel()].astype(np.int64)
        pc = TI.ravel()[pos.ravel()].astype(np.int64)
        pw = (TS.ravel()[pos.ravel()] + 0.05).astype(np.float64)
        pair, pinv = np.unique(pk * len(names) + pc, return_inverse=True)
        tot = np.bincount(pinv, weights=pw)
        p_patch, p_cam = pair // len(names), pair % len(names)
        o = np.lexsort((-tot, p_patch))                    # per patch, highest total first
        first = np.ones(len(o), bool); first[1:] = p_patch[o][1:] != p_patch[o][:-1]
        patch_cam = np.full(len(uk), -1, np.int64); patch_cam[p_patch[o][first]] = p_cam[o][first]
        choice = patch_cam[inv]
        okc = ((TI == choice[:, None]) & pos).any(1)
        own = TI[rows, TS.argmax(1)]
        sel_cam = np.where(okc, choice, own)
        has = TS.max(1) > 0
        best_cam[widx[has]] = sel_cam[has]
        del TS, TI, pk, pc, pw, pair, pinv, tot
    wall_tex = wall & (best_cam >= 0)
    log('Texturing model: %d wall triangles textured from photos' % int(wall_tex.sum()))

    # ---- tiles + textures ----
    ortho = rasterio.open(ortho_tif) if ortho_tif and os.path.exists(ortho_tif) else None
    tgsd = abs(ortho.transform.a) if ortho else 0.05
    TILE_M = min(100.0, 8000 * tgsd)
    tx = np.floor(CEN[:, 0] / TILE_M).astype(int); ty = np.floor(CEN[:, 1] / TILE_M).astype(int)
    os.makedirs(paths.texturing, exist_ok=True)
    out_dir = paths.texturing
    mtl = open(os.path.join(out_dir, 'parallax3d_textured_model_geo.mtl'), 'w')
    objg = open(os.path.join(out_dir, 'parallax3d_textured_model_geo.obj'), 'w')
    objl = open(os.path.join(out_dir, 'parallax3d_textured_model.obj'), 'w')
    for o_ in (objg, objl):
        o_.write('# Parallax3D native engine textured mesh\nmtllib parallax3d_textured_model_geo.mtl\n')
    vbase = tbase = 0
    cache = {}

    def photo(n):
        if n not in cache:
            if len(cache) > 3:
                cache.pop(next(iter(cache)))
            cache[n] = imread_raw(os.path.join(paths.images, n))
        return cache[n]

    for (i, j) in sorted(set(zip(tx.tolist(), ty.tolist()))):
        sel = np.nonzero((tx == i) & (ty == j))[0]
        Ft = F[sel]
        used, inv = np.unique(Ft, return_inverse=True)
        Vt = V[used]; Fl = inv.reshape(-1, 3)
        name = 't%d_%d' % (i - tx.min(), j - ty.min())
        bx0, by0 = Vt[:, 0].min() - 0.1, Vt[:, 1].min() - 0.1
        bx1, by1 = Vt[:, 0].max() + 0.1, Vt[:, 1].max() + 0.1
        tw, th = int(round((bx1 - bx0) / tgsd)), int(round((by1 - by0) / tgsd))
        if ortho is not None:
            win = from_bounds(bx0 + OFF[0], by0 + OFF[1], bx1 + OFF[0], by1 + OFF[1], ortho.transform)
            arr = ortho.read([1, 2, 3, 4], window=win, out_shape=(4, th, tw), boundless=True, fill_value=0)
            top = arr[:3].transpose(1, 2, 0)[..., ::-1].copy(); top[arr[3] < 128] = (110, 120, 110)
        else:
            top = np.full((max(th, 1), max(tw, 1), 3), 128, np.uint8)
        ok_, buf = cv2.imencode('.jpg', top, [cv2.IMWRITE_JPEG_QUALITY, 92]); buf.tofile(os.path.join(out_dir, name + '_top.jpg'))
        del top
        uv_top = np.column_stack([(Vt[:, 0] - bx0) / (bx1 - bx0), (Vt[:, 1] - by0) / (by1 - by0)])
        mtl.write('newmtl %s_top\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\nmap_Kd %s_top.jpg\n\n' % (name, name))
        VtL = frame.to_local(Vt + OFF)
        objg.write('o %s\n' % name); objl.write('o %s\n' % name)
        objg.write(''.join('v %.3f %.3f %.3f\n' % tuple(p) for p in Vt))
        objl.write(''.join('v %.3f %.3f %.3f\n' % tuple(p) for p in VtL))
        vt_txt = ''.join('vt %.6f %.6f\n' % tuple(t) for t in uv_top)
        wsel = np.nonzero(wall_tex[sel])[0]
        is_w = np.zeros(len(Fl), bool); is_w[wsel] = True
        ft = Fl[~is_w] + 1
        f_txt = 'usemtl %s_top\n' % name + ''.join('f %d/%d %d/%d %d/%d\n' % (a_ + vbase, a_ + tbase, b_ + vbase, b_ + tbase, c_ + vbase, c_ + tbase) for a_, b_, c_ in ft)
        for o_ in (objg, objl):
            o_.write(vt_txt); o_.write(f_txt)
        tnext = tbase + len(uv_top)
        if len(wsel):
            fv = Vt[Fl[wsel]]
            la = np.linalg.norm(fv[:, 1] - fv[:, 0], axis=1); lb = np.linalg.norm(fv[:, 2] - fv[:, 0], axis=1)
            sa = np.clip(np.ceil(la / P['texel']) + 2, 4, 96).astype(int)
            sb = np.clip(np.ceil(lb / P['texel']) + 2, 4, 96).astype(int)
            order = np.argsort(-sb, kind='stable')
            nw = len(wsel)
            ox = np.zeros(nw, int); oy = np.zeros(nw, int); pg = np.zeros(nw, int)
            x_ = y_ = shelf = p_ = 0
            for k in order:
                if x_ + sa[k] > PAGE:
                    x_, y_ = 0, y_ + shelf; shelf = 0
                if y_ + sb[k] > PAGE:
                    p_ += 1; x_ = y_ = shelf = 0
                ox[k], oy[k], pg[k] = x_, y_, p_
                x_ += sa[k]; shelf = max(shelf, sb[k])
            camall = best_cam[sel[wsel]]
            for p in range(p_ + 1):
                mem = np.nonzero(pg == p)[0]
                AH = int((oy[mem] + sb[mem]).max()); AW = PAGE
                fid = -np.ones((AH, AW), np.int32)
                for k in mem:
                    fid[oy[k]:oy[k] + sb[k], ox[k]:ox[k] + sa[k]] = k
                py_, px_ = np.nonzero(fid >= 0); kk = fid[py_, px_]; del fid
                atlas = np.zeros((AH, AW, 3), np.uint8)
                camsel = camall[kk]
                for ci in np.unique(camsel):
                    g = np.nonzero(camsel == ci)[0]
                    img = photo(names[ci])
                    cimg = scaled(cams[names[ci]], img.shape[1], img.shape[0])
                    for g0 in range(0, len(g), 400000):
                        gg = g[g0:g0 + 400000]; k_ = kk[gg]
                        aa = np.clip((px_[gg] - ox[k_] + 0.5 - 1.0) / np.maximum(sa[k_] - 2, 1), 0, 1)
                        bb = np.clip((py_[gg] - oy[k_] + 0.5 - 1.0) / np.maximum(sb[k_] - 2, 1), 0, 1)
                        over = np.maximum(aa + bb - 1, 0) / 2; aa -= over; bb -= over
                        Pp = fv[k_, 0] + aa[:, None] * (fv[k_, 1] - fv[k_, 0]) + bb[:, None] * (fv[k_, 2] - fv[k_, 0])
                        u, v, _ = project(cimg, Pp)
                        n_ = len(u); wd = 16; pad = (-n_) % wd
                        uu = np.pad(u.astype(np.float32), (0, pad)).reshape(-1, wd)
                        vv = np.pad(v.astype(np.float32), (0, pad)).reshape(-1, wd)
                        atlas[py_[gg], px_[gg]] = cv2.remap(img, uu, vv, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(-1, 3)[:n_]
                tname = '%s_walls%d' % (name, p)
                ok_, buf = cv2.imencode('.jpg', atlas, [cv2.IMWRITE_JPEG_QUALITY, 90]); buf.tofile(os.path.join(out_dir, tname + '.jpg'))
                del atlas, py_, px_, kk
                mtl.write('newmtl %s\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\nmap_Kd %s.jpg\n\n' % (tname, tname))
                cxw = np.stack([ox[mem] + 1.0, ox[mem] + 1.0 + (sa[mem] - 2), ox[mem] + 1.0], 1)
                cyw = np.stack([oy[mem] + 1.0, oy[mem] + 1.0, oy[mem] + 1.0 + (sb[mem] - 2)], 1)
                uvw = np.stack([cxw / AW, 1 - cyw / AH], -1).reshape(-1, 2)
                wt = tnext + np.arange(len(mem) * 3).reshape(-1, 3) + 1
                fw = Fl[wsel[mem]] + 1
                txt = (''.join('vt %.6f %.6f\n' % tuple(t) for t in uvw) + 'usemtl %s\n' % tname +
                       ''.join('f %d/%d %d/%d %d/%d\n' % (fw[q, 0] + vbase, wt[q, 0], fw[q, 1] + vbase, wt[q, 1], fw[q, 2] + vbase, wt[q, 2]) for q in range(len(mem))))
                for o_ in (objg, objl):
                    o_.write(txt)
                tnext += len(mem) * 3
        vbase += len(Vt); tbase = tnext
        cache.clear()
        log('Texturing model: tile %s, %d triangles (%d walls) (%.0fs)' % (name, len(Fl), len(wsel), time.time() - t0))
    for o_ in (objg, objl, mtl):
        o_.close()
    with open(os.path.join(out_dir, 'offset.txt'), 'w') as fh:
        fh.write('%.3f %.3f %.3f\n' % tuple(OFF))
    log('Textured model written: %d triangles, parallax3d_textured_model_geo.obj = map coordinates minus offset.txt (%.1f min)'
        % (len(F), (time.time() - t0) / 60))
    return OFF
