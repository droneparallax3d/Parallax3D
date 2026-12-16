# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""DSM (top surface) and DTM (bare ground) from my dense cloud."""
import os
import warnings

import numpy as np
import cv2
import rasterio
from rasterio.transform import from_origin

from .common import log, write_json, safe_replace


def _odd(n):
    n = max(1, int(round(n)))
    return n if n % 2 else n + 1


def push_pull(a):
    """fill NaNs with a coarse-to-fine average of valid neighbours"""
    levels = [a.astype(np.float32)]
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        while min(levels[-1].shape) > 4:
            x = levels[-1]
            h, w = x.shape
            h2, w2 = (h + 1) // 2, (w + 1) // 2
            xp = np.full((h2 * 2, w2 * 2), np.nan, np.float32); xp[:h, :w] = x
            levels.append(np.nanmean(xp.reshape(h2, 2, w2, 2), axis=(1, 3)))
        out = levels[-1]
        if np.isnan(out).all():
            return np.zeros_like(a, dtype=np.float32)
        out = np.where(np.isfinite(out), out, np.nanmean(out))
        for x in reversed(levels[:-1]):
            up = cv2.resize(out, (x.shape[1], x.shape[0]), interpolation=cv2.INTER_LINEAR)
            out = np.where(np.isfinite(x), x, up)
    return out.astype(np.float32)


TOP_LAYER_M = 0.3


def rasterize(P, x0, y1, res, W, H):
    c = ((P[:, 0] - x0) / res).astype(np.int64)
    r = ((y1 - P[:, 1]) / res).astype(np.int64)
    ok = (c >= 0) & (r >= 0) & (c < W) & (r < H)
    idx = r[ok] * W + c[ok]
    z = P[ok, 2].astype(np.float64)
    cnt = np.bincount(idx, minlength=W * H).reshape(H, W)
    zs = np.bincount(idx, z, minlength=W * H).reshape(H, W)
    zmax = np.full(W * H, -np.inf); np.maximum.at(zmax, idx, z)
    # T9.1 (1 Dec 2026): mean of the TOP layer only (points within TOP_LAYER_M of the cell's highest point).
    # A cell at a roof edge also holds wall points from oblique photos (under the eaves); the plain mean dropped
    # those cells ~3 m below the roof and drew a 1 m halo round Building's roofs. On flat ground every point
    # is in the top layer, so the value there is the same as before.
    top = z >= zmax[idx] - TOP_LAYER_M
    tcnt = np.bincount(idx[top], minlength=W * H)
    tsum = np.bincount(idx[top], z[top], minlength=W * H)
    zmax = zmax.reshape(H, W)
    with np.errstate(all='ignore'):
        mean = np.where(cnt > 0, (tsum / np.maximum(tcnt, 1)).reshape(H, W), np.nan)
        dsm = np.where(cnt > 0, 0.5 * (mean + zmax), np.nan).astype(np.float32)
    return dsm, cnt


def despike(dsm, res, spike_m=1.0):
    H, W = dsm.shape
    valid = np.isfinite(dsm)
    pad = np.pad(dsm, 2, constant_values=np.nan)
    med = np.empty_like(dsm); nval = np.empty(dsm.shape, np.int16)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        for r0 in range(0, H, 256):
            r1 = min(H, r0 + 256)
            st = np.stack([pad[r0 + i:r1 + i, j:j + W] for i in range(5) for j in range(5)])
            med[r0:r1] = np.nanmedian(st, 0)
            nval[r0:r1] = np.isfinite(st).sum(0)
    bad = valid & ((np.abs(dsm - med) > spike_m) | (nval < 4))
    out = dsm.copy(); out[bad] = np.nan
    return out, int(bad.sum())


def close_holes(dsm, res, close_m=1.1):
    valid = np.isfinite(dsm)
    k = _odd(close_m / res)
    if k <= 1:
        return dsm
    d2 = np.where(valid, dsm, -1e4).astype(np.float32)
    cl = cv2.morphologyEx(d2, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    add = ~valid & (cl > -1e3)
    out = dsm.copy(); out[add] = cl[add]
    return out


def footprint_of(valid, res):
    k = _odd(3.0 / res)
    area = cv2.morphologyEx(valid.astype(np.uint8), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    area = cv2.dilate(area, np.ones((_odd(1.0 / res),) * 2, np.uint8))
    ff = np.pad(area, 1).copy()
    mask = np.zeros((ff.shape[0] + 2, ff.shape[1] + 2), np.uint8)
    cv2.floodFill(ff, mask, (0, 0), 2)
    fp = ff[1:-1, 1:-1] != 2
    return drop_small_islands(fp, res)


def convex_area(xy, cell=1.0, drop=0.015):
    """T6.4: the survey outline the way reference software draws it - one convex shape around the dense
    points, after the sparsest edge fringe (cells holding the thinnest `drop` share of the
    points, density smoothed over 5 m) is left out. reference software Village: its DSM outline is convex
    (area / hull 0.999) and equals the hull of its cloud less ~1.5 % sparsest points (12.34 ha
    vs 12.25-12.45). Returns the hull corners in map units, or None."""
    xy = np.asarray(xy, np.float64)
    if len(xy) < 100:
        return None
    lo = xy.min(0)
    ij = np.floor((xy - lo) / cell).astype(np.int64)
    W, H = int(ij[:, 0].max()) + 1, int(ij[:, 1].max()) + 1
    cnt = np.zeros((W, H), np.float64)
    np.add.at(cnt, (ij[:, 0], ij[:, 1]), 1.0)
    k = max(1, int(round(5.0 / cell)))
    sm = cv2.blur(cnt.astype(np.float32), (k, k))
    occ = cnt > 0
    if drop > 0:
        order = np.argsort(sm[occ])
        cum = np.cumsum(cnt[occ][order]) / cnt[occ].sum()
        thr = sm[occ][order][min(np.searchsorted(cum, drop), len(order) - 1)]
        occ &= sm >= thr
    cells = np.argwhere(occ).astype(np.float64)
    if len(cells) < 3:
        return None
    corners = np.concatenate([cells + d for d in ((0, 0), (1, 0), (0, 1), (1, 1))]) * cell + lo
    hull = cv2.convexHull(corners.astype(np.float32))[:, 0, :].astype(np.float64)
    return hull


def inside_polygon(xy, poly, cell=0.5):
    """bool per point: inside the polygon (rasterised at `cell`, fast for tens of millions of points)"""
    xy = np.asarray(xy, np.float64)
    lo = poly.min(0) - cell
    W = int(np.ceil((poly[:, 0].max() - lo[0]) / cell)) + 2
    H = int(np.ceil((poly[:, 1].max() - lo[1]) / cell)) + 2
    m = np.zeros((H, W), np.uint8)
    cv2.fillPoly(m, [np.round((poly - lo) / cell).astype(np.int32)], 1)
    c = np.floor((xy - lo) / cell).astype(np.int64)
    ok = (c[:, 0] >= 0) & (c[:, 1] >= 0) & (c[:, 0] < W) & (c[:, 1] < H)
    out = np.zeros(len(xy), bool)
    out[ok] = m[c[ok, 1], c[ok, 0]] > 0
    return out


def convex_footprint(valid, res):
    """footprint = the convex shape around the measured cells (T6.4, reference-style outline)"""
    pts = np.argwhere(valid)
    if len(pts) < 3:
        return valid.copy()
    hull = cv2.convexHull(pts[:, ::-1].astype(np.int32))
    fp = np.zeros(valid.shape, np.uint8)
    cv2.fillPoly(fp, [hull], 1)
    return fp > 0


def drop_small_islands(fp, res, rel=0.001, min_m2=4.0):
    """remove detached scraps along the survey edge (pieces < 0.1% of the main block);
    separate blocks of real size are kept"""
    n, lab, st, _ = cv2.connectedComponentsWithStats(fp.astype(np.uint8), connectivity=8)
    if n <= 2:
        return fp
    area = st[1:, cv2.CC_STAT_AREA].astype(np.float64)
    keep_px = max(min_m2 / (res * res), rel * area.max())
    keep = np.zeros(n, bool)
    keep[1:] = area >= keep_px
    dropped = int((~keep[1:]).sum())
    if dropped:
        log('Footprint: removed %d detached edge scraps (%.0f m2 total)' % (dropped, area[~keep[1:]].sum() * res * res))
    return keep[lab]


def tri_fill(dsm, ring_px=3, max_pts=2_000_000):
    """fill NaN cells by linear interpolation across a triangulation of the valid cells
    that border the gaps (Processing options > DSM method Triangulation); cells outside
    every triangle are left NaN for the usual fill"""
    from scipy.interpolate import LinearNDInterpolator
    valid = np.isfinite(dsm)
    if valid.all() or not valid.any():
        return dsm
    near = cv2.dilate((~valid).astype(np.uint8), np.ones((2 * ring_px + 1,) * 2, np.uint8)) > 0
    ring = valid & near
    rr, cc = np.nonzero(ring)
    if len(rr) < 3:
        return dsm
    if len(rr) > max_pts:
        keep = np.random.default_rng(0).choice(len(rr), max_pts, replace=False)
        rr, cc = rr[keep], cc[keep]
    hr, hc = np.nonzero(~valid)
    out = dsm.copy()
    try:
        f = LinearNDInterpolator(np.column_stack([cc, rr]).astype(np.float64), dsm[rr, cc].astype(np.float64))
    except Exception:  # noqa: BLE001  (all ring cells on one line)
        return dsm
    for s0 in range(0, len(hr), 4_000_000):
        out[hr[s0:s0 + 4_000_000], hc[s0:s0 + 4_000_000]] = f(hc[s0:s0 + 4_000_000], hr[s0:s0 + 4_000_000]).astype(np.float32)
    return out


def surface(P, res, bounds=None, opts=None):
    """filled top surface + footprint on a regular grid (absolute map coords).
    opts (Processing options, None = the defaults): despike (True), smooth ('sharp' =
    3 px median, 'medium' = 5 px, 'smooth' = 5 px + soft blur, 'none'), method
    ('idw' = average of the points per cell + neighbour fill, 'triangulation' =
    gaps filled across a triangulation)"""
    opts = opts or {}
    if bounds is None:
        lo = np.percentile(P, 0.02, axis=0) - 1; hi = np.percentile(P, 99.98, axis=0) + 1
        P = P[np.all((P >= lo) & (P <= hi), axis=1)]
        x0, y0 = np.floor(P[:, 0].min()), np.floor(P[:, 1].min())
        x1, y1 = np.ceil(P[:, 0].max()), np.ceil(P[:, 1].max())
    else:
        x0, y0, x1, y1 = bounds
    W = int(round((x1 - x0) / res)) + 1; H = int(round((y1 - y0) / res)) + 1
    dsm, cnt = rasterize(P, x0, y1, res, W, H)
    if opts.get('despike', True):
        dsm, nbad = despike(dsm, res)
    dsm = close_holes(dsm, res)
    valid = np.isfinite(dsm)
    if opts.get('method') == 'triangulation':
        dsm = tri_fill(dsm)
    smooth = opts.get('smooth', 'sharp')
    filled = push_pull(dsm)
    if smooth == 'sharp':
        filled = cv2.medianBlur(filled, 3)
    elif smooth in ('medium', 'smooth'):
        filled = cv2.medianBlur(filled, 5)
        if smooth == 'smooth':
            filled = cv2.GaussianBlur(filled, (0, 0), 1.0)
    fp = convex_footprint(valid, res) if opts.get('convex') else footprint_of(valid, res)
    return dict(dsm=filled, footprint=fp, measured=valid, x0=float(x0), y1=float(y1), res=float(res),
                bounds=(float(x0), float(y0), float(x1), float(y1)))


def dtm_from(surf, ground_res=0.5):
    """progressive morphological ground filter on the top surface"""
    res = surf['res']
    f = max(1, int(round(ground_res / res)))
    Z = surf['dsm']
    H, W = Z.shape
    Zc = cv2.erode(Z, np.ones((f, f), np.uint8))[::f, ::f] if f > 1 else Z.copy()   # lowest value per cell
    fp = surf['footprint'][::f, ::f]
    gres = res * f
    nonground = np.zeros(Zc.shape, bool)
    Zp = Zc.copy()
    prev = 0.0
    for wm in (1, 2, 4, 8, 16, 32, 48, 64, 96):
        k = _odd(wm / gres)
        if k < 3:
            prev = wm
            continue
        ker = np.ones((k, k), np.uint8)
        Zo = cv2.dilate(cv2.erode(Zp, ker), ker)
        dh = min(0.25 + 0.15 * (wm - prev), 2.5) if prev else 0.25
        nonground |= (Zp - Zo) > dh
        Zp = Zo
        prev = wm
    meas = surf.get('measured')
    if meas is not None:
        mc = (cv2.dilate(meas.astype(np.uint8), np.ones((f, f), np.uint8))[::f, ::f] > 0) if f > 1 else meas
    else:
        mc = np.ones_like(fp)
    ground = fp & ~nonground & mc          # only cells the stereo actually measured
    G = np.where(ground, Zc, np.nan).astype(np.float32)
    D = push_pull(G)
    D = cv2.GaussianBlur(D, (0, 0), max(1.0, 1.0 / gres))
    D = cv2.resize(D, (W, H), interpolation=cv2.INTER_LINEAR)
    D = np.minimum(D, Z)
    log('DTM generation: %.0f%% of the area classified as ground' % (100 * ground.sum() / max(fp.sum(), 1)))
    return D


def write_tif(path, arr, x0, y1, res, crs_wkt, mask=None, nodata=-9999.0):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = arr.astype(np.float32)
    if mask is not None:
        data = np.where(mask, data, nodata).astype(np.float32)
    prof = dict(driver='GTiff', width=data.shape[1], height=data.shape[0], count=1, dtype='float32',
                crs=crs_wkt, transform=from_origin(x0, y1, res, res), nodata=nodata,
                compress='deflate', tiled=True, blockxsize=256, blockysize=256, predictor=3, BIGTIFF='IF_SAFER')
    tmp = path + '.tmp.tif'
    with rasterio.open(tmp, 'w', **prof) as f:
        f.write(data, 1)
    safe_replace(tmp, path)


def _flight_gsd(sfm, surf):
    """ground sample distance of the flight (m/px): camera height above the ground / focal in pixels"""
    g = (sfm.get('gsd') or {}).get('average_m')     # from the tie points (sfm.py, T4.3) when available
    if g and g > 0:
        return float(g)
    fp = surf['footprint']
    ground = float(np.median(surf['dsm'][fp])) if fp.any() else float(np.median(surf['dsm']))
    vals = []
    for n, c in sfm['cams'].items():
        f_full = c['K'][0][0] * sfm['full_size'][n][0] / c['w']
        h = c['C'][2] - ground
        if h > 1:
            vals.append(h / f_full)
    return float(np.median(vals)) if vals else None


def run(paths, P, sfm, want_dsm=True, want_dtm=True):
    d = np.load(os.path.join(paths.work, 'dense_cloud.npz'))
    pts = d['xyz'].astype(np.float64) + d['origin']
    crs = sfm['work_crs']
    log('Building elevation model from %d dense points' % len(pts))
    log('DSM generation: surface grid %.0f cm' % (P['surf_res'] * 100))
    sopts = None
    if {'dsm_despike', 'dsm_smooth', 'dsm_method'} & set(P.get('_options', ())):
        sopts = dict(despike=P.get('dsm_despike', True), smooth=P.get('dsm_smooth', 'sharp'),
                     method=P.get('dsm_method', 'idw'))
        log('Processing options: DSM noise filter %s, smoothing %s, method %s'
            % ('on' if sopts['despike'] else 'off', sopts['smooth'], sopts['method']))
    if P.get('convex_outline'):
        sopts = dict(sopts or {}, convex=True)      # T6.4: one convex outline for DSM, ortho, mesh
    surf = surface(pts, P['surf_res'], opts=sopts)
    gsd = None
    if P.get('dsm_gsd_mult') or P.get('dtm_gsd_mult'):
        gsd = _flight_gsd(sfm, surf)
    dsm_res = P['dsm_res']
    if P.get('dsm_res_abs'):
        dsm_res = max(0.005, float(P['dsm_res_abs']))
    elif P.get('dsm_gsd_mult') and gsd:
        dsm_res = max(0.005, gsd * float(P['dsm_gsd_mult']))
    if dsm_res != P['dsm_res']:
        log('Processing options: DSM at %.1f cm%s' % (dsm_res * 100, (' (%g x GSD %.1f cm)' % (P['dsm_gsd_mult'], gsd * 100)) if gsd and not P.get('dsm_res_abs') else ''))
    np.savez(os.path.join(paths.work, 'surface.npz'), dsm=surf['dsm'], footprint=surf['footprint'],
             measured=surf['measured'], x0=surf['x0'], y1=surf['y1'], res=surf['res'])
    out = {}
    if want_dsm:
        if abs(dsm_res - P['surf_res']) > 1e-6:
            prod = surface(pts, dsm_res, bounds=surf['bounds'], opts=sopts)
        else:
            prod = surf
        write_tif(os.path.join(paths.dem, 'dsm.tif'), prod['dsm'], prod['x0'], prod['y1'], prod['res'], crs, prod['footprint'])
        out['dsm'] = os.path.join(paths.dem, 'dsm.tif')
        log('DSM written: %s (%.0f cm)' % (out['dsm'], prod['res'] * 100))
        del prod
    D = dtm_from(surf)
    np.save(os.path.join(paths.work, 'dtm_surface.npy'), D)
    if want_dtm:
        dtm_res = max(0.005, gsd * float(P['dtm_gsd_mult'])) if (P.get('dtm_gsd_mult') and gsd) else None
        if dtm_res and abs(dtm_res - surf['res']) > 1e-6:
            # Processing options: DTM resolution as a multiple of the GSD
            H0, W0 = D.shape
            W2 = max(1, int(round(W0 * surf['res'] / dtm_res))); H2 = max(1, int(round(H0 * surf['res'] / dtm_res)))
            D2 = cv2.resize(D, (W2, H2), interpolation=cv2.INTER_AREA if dtm_res > surf['res'] else cv2.INTER_LINEAR)
            F2 = cv2.resize(surf['footprint'].astype(np.uint8), (W2, H2), interpolation=cv2.INTER_NEAREST) > 0
            write_tif(os.path.join(paths.dem, 'dtm.tif'), D2, surf['x0'], surf['y1'], surf['res'] * W0 / W2, crs, F2)
            log('Processing options: DTM at %.1f cm (%g x GSD)' % (surf['res'] * W0 / W2 * 100, P['dtm_gsd_mult']))
        else:
            write_tif(os.path.join(paths.dem, 'dtm.tif'), D, surf['x0'], surf['y1'], surf['res'], crs, surf['footprint'])
        out['dtm'] = os.path.join(paths.dem, 'dtm.tif')
        log('DTM written: %s' % out['dtm'])
    write_json(os.path.join(paths.dem, 'dem_generation_summary.json'),
               dict(engine='parallax3d-native', dsm_resolution_m=dsm_res, surface_resolution_m=P['surf_res'],
                    points=int(len(pts)), measured_cells_pct=float(100 * surf['measured'].mean())))
    return out
