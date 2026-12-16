# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Final dense point cloud products.
- measured stereo points, top surface re-coloured from my orthophoto (balanced colour)
- holes on the top surface (pale roofs, uniform courts, shade) filled from the DSM
  with ortho colour: classification 64 + LAS 'synthetic' flag, so they can be hidden
- LAZ (map CRS) for GIS, PLY (local frame) for the Parallax3D viewer"""
import os
import time

import numpy as np
import cv2
import rasterio
from rasterio.windows import Window

from .common import log, warn, read_json, remap_big, safe_replace
from . import geo

CHUNK = 4_000_000


def _ortho_colour(ortho, x, y):
    col = np.zeros((len(x), 3), np.uint8); alpha = np.zeros(len(x), bool)
    if ortho is None or len(x) == 0:
        return col, alpha
    T = ortho.transform
    cc = (x - T.c) / T.a - 0.5; rr = (y - T.f) / T.e - 0.5
    B = 2048
    bid = np.clip(np.floor(rr / B), 0, 99999).astype(np.int64) * 100000 + np.clip(np.floor(cc / B), 0, 99999).astype(np.int64)
    o = np.argsort(bid, kind='stable'); bs = bid[o]
    st = np.r_[0, np.nonzero(np.diff(bs))[0] + 1, len(bs)]
    for k in range(len(st) - 1):
        idx = o[st[k]:st[k + 1]]
        br, bc = int(bs[st[k]] // 100000), int(bs[st[k]] % 100000)
        r0, c0 = br * B - 2, bc * B - 2
        a = ortho.read([1, 2, 3, 4], window=Window(c0, r0, B + 4, B + 4), boundless=True, fill_value=0)
        img = np.ascontiguousarray(a[:3].transpose(1, 2, 0)); al = np.ascontiguousarray(a[3])
        col[idx] = remap_big(img, cc[idx] - c0, rr[idx] - r0, cv2.INTER_LINEAR)
        alpha[idx] = remap_big(al, cc[idx] - c0, rr[idx] - r0, cv2.INTER_NEAREST) > 128
    return col, alpha


def run(paths, P, sfm, ortho_tif, densify=True):
    import laspy
    from pyproj import CRS
    t0 = time.time()
    d = np.load(os.path.join(paths.work, 'dense_cloud.npz'))
    rel, origin, rgb = d['xyz'], d['origin'], d['rgb'].copy()
    s = np.load(os.path.join(paths.work, 'surface.npz'))
    D, FP, x0, y1, R = s['dsm'], s['footprint'], float(s['x0']), float(s['y1']), float(s['res'])
    H, W = D.shape
    ortho = rasterio.open(ortho_tif) if ortho_tif and os.path.exists(ortho_tif) else None
    n = len(rel)
    log('Georeferencing: %d measured points' % n)
    # ---- re-colour the top surface from the orthophoto ----
    occ = np.zeros((H, W), bool)
    if ortho is not None:
        ntop = 0
        for s0 in range(0, n, CHUNK):
            Pc = rel[s0:s0 + CHUNK].astype(np.float64) + origin
            ci = np.clip(((Pc[:, 0] - x0) / R).astype(np.int64), 0, W - 1)
            ri = np.clip(((y1 - Pc[:, 1]) / R).astype(np.int64), 0, H - 1)
            top = Pc[:, 2] >= D[ri, ci] - 0.25
            occ[ri[top], ci[top]] = True
            col, al = _ortho_colour(ortho, Pc[top, 0], Pc[top, 1])
            idx = np.nonzero(top)[0][al] + s0
            rgb[idx] = col[al]                      # ortho bands are R, G, B; the cloud stores R, G, B
            ntop += len(idx)
        log('Top-surface points coloured from the orthophoto: %d (%.0f%%)' % (ntop, 100 * ntop / max(n, 1)))
    # ---- fill points on flat, empty top surface ----
    fills = []
    nfill = 0
    if densify and ortho is not None:
        step = P['fill_step']
        Dm = D.astype(np.float32)
        mean = cv2.blur(Dm, (9, 9)); sq = cv2.blur(Dm * Dm, (9, 9))
        rough = np.sqrt(np.maximum(sq - mean * mean, 0))
        gy, gx = np.gradient(cv2.GaussianBlur(Dm, (0, 0), 2), R)
        slope = np.degrees(np.arctan(np.hypot(gx, gy)))
        k = max(1, int(round(0.25 / R)))
        okf = (slope < 70) & FP          # everything except near-vertical steps
        occ_d = cv2.dilate(occ.astype(np.uint8), np.ones((max(1, int(round(step / R))),) * 2, np.uint8)) > 0
        need = okf & ~occ_d
        sub = max(1, int(round(R / step)))
        offs = (np.arange(sub) + 0.5) / sub
        rr, cc = np.nonzero(need)
        for s0 in range(0, len(rr), 2_000_000):
            r_, c_ = rr[s0:s0 + 2_000_000], cc[s0:s0 + 2_000_000]
            fx = (x0 + (c_[:, None, None] + offs[None, None, :]) * R + 0 * offs[None, :, None]).ravel()
            fy = (y1 - (r_[:, None, None] + offs[None, :, None]) * R + 0 * offs[None, None, :]).ravel()
            fz = remap_big(Dm, (fx - x0) / R - 0.5, (y1 - fy) / R - 0.5, cv2.INTER_LINEAR,
                            cv2.BORDER_REPLICATE)   # not 0 beyond the grid edge: that pulled edge points tens of metres down
            col, al = _ortho_colour(ortho, fx, fy)
            fills.append((np.column_stack([fx, fy, fz])[al], col[al]))
            nfill += int(al.sum())
        log('Filled %d points on flat surfaces the stereo left empty (classification 64, synthetic)' % nfill)
    # ---- LAZ in map coordinates ----
    crs = CRS.from_wkt(sfm['work_crs'])
    h = laspy.LasHeader(point_format=7, version='1.4')
    mins = rel.min(0).astype(np.float64) + origin if n else np.array([x0, y1, 0.0])
    h.offsets = np.floor(np.minimum(mins, [x0, y1 - H * R, mins[2] - 100])); h.scales = [0.001, 0.001, 0.001]
    h.add_crs(crs)

    def recs(Pc, C, cls):
        r = laspy.ScaleAwarePointRecord.zeros(len(Pc), header=h)
        r.x, r.y, r.z = Pc[:, 0], Pc[:, 1], Pc[:, 2]
        C16 = C.astype(np.uint16) * 257
        r.red, r.green, r.blue = C16[:, 0], C16[:, 1], C16[:, 2]
        r.classification = np.full(len(Pc), cls, np.uint8)
        if cls == 64:
            r.synthetic = np.ones(len(Pc), bool)
        return r
    laz = paths.pw('odm_georeferencing', 'odm_georeferenced_model.laz')
    with laspy.open(laz + '.tmp', mode='w', header=h, do_compress=True) as wr:
        for s0 in range(0, n, CHUNK):
            wr.write_points(recs(rel[s0:s0 + CHUNK].astype(np.float64) + origin, rgb[s0:s0 + CHUNK], 1))
        for Pf, Cf in fills:
            wr.write_points(recs(Pf, Cf, 64))
    safe_replace(laz + '.tmp', laz)
    # ---- PLY in the local frame (viewer) ----
    fr = read_json(os.path.join(paths.work, 'frame.json'))
    frame = geo.export_frame(sfm['work_crs'], fr)
    os.makedirs(paths.filterpoints, exist_ok=True)
    ply = os.path.join(paths.filterpoints, 'point_cloud.ply')
    total = n + nfill
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'), ('green', 'u1'), ('blue', 'u1'), ('class', 'u1')])
    with open(ply + '.tmp', 'wb') as fh:
        fh.write(('ply\nformat binary_little_endian 1.0\ncomment Parallax3D native engine, map coordinates minus odm_georeferencing/coords.txt offset\n'
                  'element vertex %d\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\n'
                  'property uchar green\nproperty uchar blue\nproperty uchar class\nend_header\n' % total).encode())
        def put(Pc, C, cls):
            a = np.empty(len(Pc), dt)
            L = frame.to_local(Pc)
            a['x'], a['y'], a['z'] = L[:, 0], L[:, 1], L[:, 2]
            a['red'], a['green'], a['blue'] = C[:, 0], C[:, 1], C[:, 2]
            a['class'] = cls
            a.tofile(fh)
        for s0 in range(0, n, CHUNK):
            put(rel[s0:s0 + CHUNK].astype(np.float64) + origin, rgb[s0:s0 + CHUNK], 1)
        for Pf, Cf in fills:
            put(Pf, Cf, 64)
    safe_replace(ply + '.tmp', ply)
    # ODM-style offset file: the same offset as the PLY / reconstruction.json frame
    if isinstance(frame, geo.OffsetFrame):
        geo.write_coords_txt(os.path.dirname(paths.pw('odm_georeferencing', 'coords.txt')), crs, frame.ref)
    else:
        with open(paths.pw('odm_georeferencing', 'coords.txt'), 'w') as fh:
            fh.write('%s\n%d %d\n' % (geo.coords_header(crs), int(h.offsets[0]), int(h.offsets[1])))
    log('Point cloud written: %d points (%d measured + %d filled) -> %s and %s (%.1f min)'
        % (total, n, nfill, laz, ply, (time.time() - t0) / 60))
    return dict(measured=n, filled=nfill, laz=laz, ply=ply)
