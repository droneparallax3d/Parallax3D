# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The old Parallax3D quality report (opendm/parallax_report.py, standard layout)
for native-engine runs. That report reads the files the old ODM pipeline left behind
(OpenSfM statistics, GPS residuals, figures); this module writes the same files from
the native engine's own results, then calls the old report generator unchanged.

Every number is taken from this run's data: keypoints and matches from the COLMAP
database, tracks from the sparse cloud, cameras from sfm.json, rasters from the
DSM / DTM / orthophoto. Nothing is estimated."""
import csv
import math
import os
import sqlite3
import time

import numpy as np
import cv2

from .common import log, warn, read_json, write_json, cpu_count
from . import geo

# native step name in benchmark.txt -> ODM stage name the old report looks up
STAGE_NAMES = [('cameras (SfM)', 'opensfm'), ('dense matching', 'openmvs'),
               ('point cloud fusion', 'odm_filterpoints'), ('DSM / DTM', 'odm_dem'),
               ('orthophoto', 'odm_orthophoto'), ('point cloud products', 'odm_georeferencing'),
               ('textured mesh', 'odm_meshing'), ('contours', 'odm_contours')]
FIG_PX = 1400
GPS_XY_SIGMA, GPS_Z_SIGMA = 5.0, 10.0          # old opendm/gps_residuals.py defaults
GCP_XY_SIGMA, GCP_Z_SIGMA = 0.02, 0.02


def _backend_dir():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _stats(v):
    v = np.asarray(v, float)
    if not len(v):
        return None
    return dict(min=float(v.min()), max=float(v.max()), mean=float(v.mean()), median=float(np.median(v)))


# ---------------------------------------------------------------------------
# SfM figures from the COLMAP database + sparse model
# ---------------------------------------------------------------------------
def _db_stats(paths):
    db = os.path.join(paths.work, 'sfm', 'database.db')
    out = dict(keypoints={}, pairs=[], attempted=None)
    if not os.path.exists(db):
        return out
    con = sqlite3.connect('file:%s?mode=ro' % db.replace('\\', '/'), uri=True)
    try:
        idn = dict(con.execute('select image_id, name from images').fetchall())
        out['keypoints'] = {idn[i]: int(r) for i, r in
                            con.execute('select image_id, rows from keypoints').fetchall() if i in idn}
        raw = dict(con.execute('select pair_id, rows from matches').fetchall())
        for pid, nr in con.execute('select pair_id, rows from two_view_geometries').fetchall():
            i2 = pid % 2147483647
            i1 = (pid - i2) // 2147483647
            out['pairs'].append((idn.get(i1, str(i1)), idn.get(i2, str(i2)), int(nr or 0), int(raw.get(pid) or 0)))
    finally:
        con.close()
    pf = os.path.join(paths.work, 'sfm', 'pairs.txt')
    if os.path.exists(pf):
        with open(pf, encoding='utf-8') as fh:
            out['attempted'] = sum(1 for line in fh if line.strip())
    return out


def _reconstructed_per_image(paths):
    """3D points each image observes (sparse model), or {}."""
    try:
        import pycolmap
        d = os.path.join(paths.work, 'sfm', 'sparse')
        best = None
        for sub in sorted(os.listdir(d)):
            rec = pycolmap.Reconstruction(os.path.join(d, sub))
            if best is None or rec.num_reg_images() > best.num_reg_images():
                best = rec
        if best is None:
            return {}
        return {im.name: int(im.num_points3D) for im in best.images.values()}
    except Exception:  # noqa: BLE001
        return {}


# ---------------------------------------------------------------------------
# figures
# ---------------------------------------------------------------------------
def _write_png(path, bgr):
    ok, buf = cv2.imencode('.png', bgr)
    if ok:
        buf.tofile(path)
    return ok


def _ortho_png(tif, out):
    import rasterio
    from rasterio.enums import Resampling
    with rasterio.open(tif) as src:
        s = min(1.0, FIG_PX / float(max(src.width, src.height)))
        h, w = max(1, int(src.height * s)), max(1, int(src.width * s))
        a = src.read(out_shape=(src.count, h, w), resampling=Resampling.average)
    img = np.ascontiguousarray(a[:3].transpose(1, 2, 0)[..., ::-1])
    alpha = a[3] if a.shape[0] > 3 else np.full((h, w), 255, np.uint8)
    bgra = np.dstack([img, alpha]).astype(np.uint8)
    return _write_png(out, bgra)


def _dem_png(tif, out):
    """Elevation colours with hillshade (old report: colored hillshade), transparent outside."""
    import rasterio
    from rasterio.enums import Resampling
    with rasterio.open(tif) as src:
        s = min(1.0, FIG_PX / float(max(src.width, src.height)))
        h, w = max(1, int(src.height * s)), max(1, int(src.width * s))
        a = src.read(1, out_shape=(h, w), resampling=Resampling.average).astype(np.float64)
        nod = src.nodata
        px = abs(src.transform.a) / s
    valid = np.isfinite(a) & ((a != nod) if nod is not None else True) & (a > -9000)
    if not valid.any():
        return None
    vals = a[valid]
    st = dict(min=float(vals.min()), max=float(vals.max()), mean=float(vals.mean()), stddev=float(vals.std()))
    fill = np.where(valid, a, np.median(vals))
    gy, gx = np.gradient(fill, px)
    az, alt = math.radians(315), math.radians(45)
    slope = np.arctan(np.hypot(gx, gy))
    aspect = np.arctan2(-gx, gy)
    hs = np.clip(np.sin(alt) * np.cos(slope) + np.cos(alt) * np.sin(slope) * np.cos(az - aspect), 0, 1)
    lo, hi = np.percentile(vals, [2, 98])
    t = ((fill - lo) / max(hi - lo, 1e-3)).clip(0, 1)
    import matplotlib
    rgb = (matplotlib.colormaps['viridis'](t)[..., :3] * 255.0)
    rgb = rgb * (0.45 + 0.55 * hs[..., None])
    bgra = np.dstack([rgb[..., ::-1].clip(0, 255), np.where(valid, 255, 0)]).astype(np.uint8)
    _write_png(out, bgra)
    return st


def _overlap_png(paths, sfm, dsm_tif, out, colour_map):
    """Number of photos that see each ground cell (camera footprints on the DSM)."""
    import rasterio
    from rasterio.enums import Resampling
    from .camera import make_cam, scaled, project
    with rasterio.open(dsm_tif) as src:
        s = min(1.0, 700.0 / float(max(src.width, src.height)))
        h, w = max(1, int(src.height * s)), max(1, int(src.width * s))
        z = src.read(1, out_shape=(h, w), resampling=Resampling.average).astype(np.float64)
        nod = src.nodata
        tr = src.transform
    valid = np.isfinite(z) & ((z != nod) if nod is not None else True) & (z > -9000)
    if not valid.any():
        return False
    ex, ey = tr.a / s, tr.e / s
    xs = tr.c + (np.arange(w) + 0.5) * ex
    ys = tr.f + (np.arange(h) + 0.5) * ey
    XX, YY = np.meshgrid(xs, ys)
    P = np.column_stack([XX[valid], YY[valid], z[valid]])
    cnt = np.zeros(len(P), np.int32)
    for n, c in sfm['cams'].items():
        cam = scaled(make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model')), *sfm['full_size'][n])
        C = np.asarray(c['C'], float)
        reach = (C[2] - np.median(P[:, 2])) * 1.5 * max(cam['w'], cam['h']) / cam['K'][0, 0]
        near = np.nonzero((np.abs(P[:, 0] - C[0]) < reach) & (np.abs(P[:, 1] - C[1]) < reach))[0]
        if not len(near):
            continue
        u, v, d = project(cam, P[near])
        ok = (d > 0) & (u >= 0) & (v >= 0) & (u < cam['w']) & (v < cam['h'])
        cnt[near[ok]] += 1
    grid = np.zeros((h, w), np.int32)
    grid[valid] = cnt
    # colours exactly as opendm/report/overlap_color_map.txt (1 red ... 5+ green)
    stops = []
    try:
        with open(colour_map, encoding='utf-8') as fh:
            for line in fh:
                p = line.strip().split(',')
                if len(p) >= 5 and p[0] not in ('nv',) and not line.startswith('#'):
                    stops.append((float(p[0]), [int(p[1]), int(p[2]), int(p[3])]))
    except OSError:
        stops = [(1, [215, 25, 28]), (2, [255, 140, 0]), (3, [255, 220, 0]), (4, [125, 220, 40]), (5, [0, 220, 0])]
    rgba = np.zeros((h, w, 4), np.uint8)
    for k in range(1, int(grid.max()) + 1 if grid.max() > 0 else 1):
        col = next((c for v, c in stops if k <= v), stops[-1][1])
        m = grid == k
        rgba[m, :3] = col
        rgba[m, 3] = 255
    big = np.maximum(grid, 0) > stops[-2][0] if len(stops) > 1 else grid > 5
    rgba[big & valid, :3] = stops[-1][1]
    rgba[big & valid, 3] = 255
    rgba[(grid == 0) & valid] = [215, 25, 28, 255]
    bgra = rgba[..., [2, 1, 0, 3]]
    scale = FIG_PX / float(max(h, w))
    if scale > 1:
        bgra = cv2.resize(bgra, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_NEAREST)
    return _write_png(out, bgra)


def _matchgraph_png(sfm, pairs, out):
    try:
        import matplotlib
        matplotlib.use('Agg', force=True)
        import matplotlib.pyplot as plt
    except Exception:  # noqa: BLE001
        return False
    C = {n: np.asarray(c['C'], float) for n, c in sfm['cams'].items()}
    if not C:
        return False
    good = [(a, b, n) for a, b, n, _ in pairs if a in C and b in C and n >= 15]
    fig, ax = plt.subplots(figsize=(8, 8), dpi=150)
    if good:
        top = max(n for _, _, n in good)
        for a, b, n in sorted(good, key=lambda t: t[2]):
            k = n / float(top)
            ax.plot([C[a][0], C[b][0]], [C[a][1], C[b][1]], color=(0.1, 0.35 + 0.3 * (1 - k), 0.75), alpha=0.25 + 0.7 * k,
                    linewidth=0.4 + 1.6 * k, zorder=1)
    xy = np.array(list(C.values()))
    ax.scatter(xy[:, 0], xy[:, 1], s=14, c='#1f9e4a', edgecolors='white', linewidths=0.5, zorder=2)
    ax.set_aspect('equal')
    ax.set_xlabel('Easting [m]'); ax.set_ylabel('Northing [m]')
    ax.ticklabel_format(useOffset=False, style='plain')
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)
    return True


# ---------------------------------------------------------------------------
def _gps_residual_files(paths, sfm, has_gcp):
    rows = []
    for n, r in sorted((sfm.get('gps_residuals') or {}).items()):
        if n not in sfm['cams']:
            continue
        opt = np.asarray(sfm['cams'][n]['C'], float)
        d = np.asarray(r, float)
        if not np.all(np.isfinite(d)):
            continue
        gps = opt - d
        rows.append(dict(image_name=n, gps_x=gps[0], gps_y=gps[1], gps_z=gps[2], opt_x=opt[0], opt_y=opt[1],
                         opt_z=opt[2], dx=d[0], dy=d[1], dz=d[2], horizontal_error=float(math.hypot(d[0], d[1])),
                         total_3d_error=float(np.linalg.norm(d))))
    if not rows:
        return None
    bias = dict(x=0.0, y=0.0, z=0.0)
    if has_gcp:
        bias = dict(x=float(np.median([r['dx'] for r in rows])), y=float(np.median([r['dy'] for r in rows])),
                    z=float(np.median([r['dz'] for r in rows])))
    for r in rows:
        rx, ry, rz = r['dx'] - bias['x'], r['dy'] - bias['y'], r['dz'] - bias['z']
        hh = math.hypot(rx, ry)
        conf = math.exp(-0.5 * ((hh / GPS_XY_SIGMA) ** 2 + (rz / GPS_Z_SIGMA) ** 2))
        r['inlier_confidence'] = conf
        r['gps_inlier'] = hh <= 3 * GPS_XY_SIGMA and abs(rz) <= 3 * GPS_Z_SIGMA and conf >= 0.02

    def st(sample):
        if not sample:
            return {}
        a = np.array([[r['dx'], r['dy'], r['dz']] for r in sample])
        hz = np.array([r['horizontal_error'] for r in sample]); t3 = np.array([r['total_3d_error'] for r in sample])
        return dict(count=len(sample), mean=dict(zip('xyz', a.mean(0).tolist())), sigma=dict(zip('xyz', a.std(0).tolist())),
                    rms=dict(x=float(np.sqrt((a[:, 0] ** 2).mean())), y=float(np.sqrt((a[:, 1] ** 2).mean())),
                             z=float(np.sqrt((a[:, 2] ** 2).mean())), horizontal=float(np.sqrt((hz ** 2).mean())),
                             total_3d=float(np.sqrt((t3 ** 2).mean()))))
    csv_path = paths.pw('odm_georeferencing', 'gps_residuals.csv')
    fields = ['image_name', 'gps_x', 'gps_y', 'gps_z', 'opt_x', 'opt_y', 'opt_z', 'dx', 'dy', 'dz',
              'horizontal_error', 'total_3d_error', 'gps_inlier', 'inlier_confidence']
    with open(csv_path, 'w', newline='', encoding='utf-8') as fh:
        wr = csv.DictWriter(fh, fieldnames=fields)
        wr.writeheader()
        wr.writerows(rows)
    rejected = [r for r in rows if not r['gps_inlier']]
    summary = dict(csv=csv_path, total_images=len(rows), gps_accepted=len(rows) - len(rejected), gps_rejected=len(rejected),
                   xy_sigma_m=GPS_XY_SIGMA, z_sigma_m=GPS_Z_SIGMA, gcp_xy_sigma_m=GCP_XY_SIGMA, gcp_z_sigma_m=GCP_Z_SIGMA,
                   gcp_controlled=has_gcp, outlier_test='bias-removed (GCP-controlled solution)' if has_gcp else 'absolute',
                   gps_bias_m=bias if has_gcp else None, all_images=st(rows), accepted_images=st([r for r in rows if r['gps_inlier']]),
                   top_gps_outliers=sorted(rejected, key=lambda r: r['total_3d_error'], reverse=True)[:10])
    write_json(paths.pw('odm_georeferencing', 'gps_residuals_summary.json'), summary)
    return summary


def _working_gsd_cm(sfm, gsd_cm):
    """Average GSD at the SfM working photo size (full-size GSD x full width / working width)."""
    try:
        ratios = [float(sfm['full_size'][n][0]) / float(sfm['sfm_size'][n][0])
                  for n in sfm['cams'] if n in sfm.get('full_size', {}) and n in sfm.get('sfm_size', {})]
        if gsd_cm and ratios:
            return float(gsd_cm) * max(1.0, float(np.median(ratios)))
    except (KeyError, TypeError, ValueError, ZeroDivisionError):
        pass
    return None


def _benchmark(paths, timings):
    latest = {}
    try:
        with open(paths.pf('benchmark.txt'), encoding='utf-8', errors='replace') as fh:
            for line in fh:
                if 'runtime:' in line:
                    name, _, rest = line.partition('runtime:')
                    try:
                        latest[name.strip()] = float(rest.split()[0])
                    except (ValueError, IndexError):
                        pass
    except OSError:
        pass
    saved = read_json(os.path.join(paths.work, 'stage_times.json'), {}) or {}
    for k, v in saved.items():              # times saved when each stage ended (runs that were stopped / reused stages)
        try:
            latest[k] = float(v)
        except (TypeError, ValueError):
            pass
    latest.update(timings or {})
    mesh_t = read_json(os.path.join(paths.work, 'mesh_times.json'), {}) or {}
    out = []
    for native, odm in STAGE_NAMES:
        if native not in latest:
            continue
        if native == 'textured mesh' and mesh_t.get('odm_meshing') is not None:
            out.append(('odm_meshing', float(mesh_t['odm_meshing'])))
            out.append(('mvs_texturing', float(mesh_t.get('mvs_texturing') or 0.0)))
        else:
            out.append((odm, float(latest[native])))
    return out


def run(paths, P, sfm, timings, products, args=None):
    t0 = time.time()
    stats_dir = os.path.join(paths.opensfm, 'stats')
    os.makedirs(stats_dir, exist_ok=True)
    assets = os.path.join(_backend_dir(), 'opendm', 'report')
    base = read_json(paths.pf('odm_report', 'stats.json'), {}) or {}
    has_gcp = bool(sfm.get('gcp'))

    # ---- features / matches ----
    db = _db_stats(paths)
    recon_per_img = _reconstructed_per_image(paths)
    kp = db['keypoints']
    pairs = db['pairs']
    verified = [p for p in pairs if p[2] >= 15]
    with open(os.path.join(stats_dir, 'image_pair_matches.csv'), 'w', newline='', encoding='utf-8') as fh:
        wr = csv.writer(fh)
        wr.writerow(['image_a', 'image_b', 'raw_matches', 'verified_matches', 'inlier_ratio'])
        for a, b, nv, nr in pairs:
            wr.writerow([a, b, nr, nv, '%.4f' % (nv / float(nr)) if nr else ''])
    ratios = [nv / float(nr) for _, _, nv, nr in verified if nr]
    write_json(os.path.join(stats_dir, 'feature_matching_summary.json'), dict(
        matcher_backend_used='COLMAP SIFT matcher (CPU)', descriptor_matcher_used='SIFT ratio test + geometric verification',
        total_image_pairs_attempted=db['attempted'] or len(pairs), total_verified_pairs=len(verified),
        average_inlier_ratio=float(np.mean(ratios)) if ratios else None))
    write_json(os.path.join(stats_dir, 'feature_summary.json'), dict(
        feature_scale='%d px (long side)' % P['sfm_size'], target_features=P['sfm_features'],
        images=len(kp), detected=_stats(list(kp.values()))))

    # ---- tracks ----
    sp = np.load(os.path.join(paths.work, 'sparse.npz'))
    tl = np.asarray(sp['obs'], int) if 'obs' in sp.files else np.zeros(0, int)
    hist = {}
    if len(tl):
        vals, cnts = np.unique(tl, return_counts=True)
        hist = {str(int(v)): int(c) for v, c in zip(vals, cnts)}

    # ---- cameras: initial (EXIF prior) vs optimized, normalised by the long side ----
    cam_err = {}
    for n, c in sfm['cams'].items():
        ex = (sfm.get('exif') or {}).get(n) or {}
        w, h = int(c['w']), int(c['h'])
        key = '%s %s %dx%d' % (ex.get('make') or 'unknown', ex.get('model') or 'unknown', *sfm['full_size'][n])
        if key in cam_err:
            continue
        m = float(max(w, h))
        K = np.asarray(c['K'], float); d = list(np.asarray(c['dist'], float).ravel()) + [0.0] * 5
        f0 = geo.focal_prior_px(ex, w, h)
        init = dict(focal=f0 / m, cx=0.0, cy=0.0, k1=0.0, k2=0.0, k3=0.0, p1=0.0, p2=0.0)
        st = (sfm.get('camera_start') or {}).get('%s|%s|%dx%d' % (ex.get('make'), ex.get('model'), *sfm['full_size'][n]))
        fish = str(c.get('model') or '') == 'fisheye'
        if st:      # the start values SfM really used (camera database or EXIF); older runs keep the EXIF start
            init.update(focal=float(st['focal']), k1=float(st.get('k1') or 0), k2=float(st.get('k2') or 0))
            if fish:
                init.update(k3=float(st.get('k3') or 0), k4=float(st.get('k4') or 0))
            else:
                init.update(p1=float(st.get('p1') or 0), p2=float(st.get('p2') or 0))
        opt = dict(focal=0.5 * (K[0, 0] + K[1, 1]) / m, cx=(K[0, 2] - (w - 1) / 2.0) / m,
                   cy=(K[1, 2] - (h - 1) / 2.0) / m, k1=d[0], k2=d[1], k3=d[4], p1=d[2], p2=d[3])
        if fish:    # fisheye lens: dist = k1 k2 k3 k4 (OpenCV fisheye), no tangential terms
            init['k4'] = init.get('k4', 0.0)
            opt.update(k3=d[2], k4=d[3], p1=0.0, p2=0.0)
        cam_err[key] = dict(initial_values=init, optimized_values=opt,
                            projection_type='fisheye_opencv' if fish else 'brown')

    # ---- GSD and area ----
    fr = read_json(os.path.join(paths.work, 'frame.json'), {}) or {}
    ground = fr.get('ground')
    gsds = []
    for n, c in sfm['cams'].items():
        if ground is None:
            break
        fw = sfm['full_size'][n][0]
        fpx = float(np.asarray(c['K'], float)[0, 0]) * fw / float(c['w'])
        hgt = float(c['C'][2]) - float(ground)
        if hgt > 0 and fpx > 0:
            gsds.append(hgt / fpx)
    gsd_cm = float(np.median(gsds) * 100) if gsds else None
    if (sfm.get('gsd') or {}).get('average_m'):    # from the tie points (sfm.py, T4.3): right for oblique photos too
        gsd_cm = float(sfm['gsd']['average_m']) * 100
    dsm_tif, dtm_tif = os.path.join(paths.dem, 'dsm.tif'), os.path.join(paths.dem, 'dtm.tif')
    ortho_tif = paths.pf('odm_orthophoto', 'odm_orthophoto.tif')
    area = None
    try:
        s = np.load(os.path.join(paths.work, 'surface.npz'))
        area = float(np.asarray(s['footprint']).sum()) * float(s['res']) ** 2
    except Exception:  # noqa: BLE001
        pass
    if (sfm.get('gsd') or {}).get('area_covered_m2'):    # tie-point coverage (sfm.py, T4.4), like reference software
        area = float(sfm['gsd']['area_covered_m2'])

    # ---- figures ----
    stats_extra = {}
    for fn, tif, kind in (('ortho.png', ortho_tif, 'ortho'), ('dsm.png', dsm_tif, 'dsm'), ('dtm.png', dtm_tif, 'dtm')):
        out = os.path.join(stats_dir, fn)
        if os.path.exists(out):
            os.remove(out)
        if not os.path.exists(tif):
            continue
        if kind == 'ortho' and P.get('report_ortho_preview') is False:
            continue        # Processing options: report without the orthomosaic preview
        try:
            if kind == 'ortho':
                _ortho_png(tif, out)
            else:
                st = _dem_png(tif, out)
                if st:
                    stats_extra['%s_statistics' % kind] = st
        except Exception as exc:  # noqa: BLE001
            warn('report figure %s: %s' % (fn, exc))
    try:
        if os.path.exists(dsm_tif) or os.path.exists(dtm_tif):
            _overlap_png(paths, sfm, dsm_tif if os.path.exists(dsm_tif) else dtm_tif,
                         os.path.join(stats_dir, 'overlap.png'), os.path.join(assets, 'overlap_color_map.txt'))
    except Exception as exc:  # noqa: BLE001
        warn('report overlap figure: %s' % exc)
    try:
        _matchgraph_png(sfm, pairs, os.path.join(stats_dir, 'matchgraph.png'))
    except Exception as exc:  # noqa: BLE001
        warn('report match graph: %s' % exc)
    for asset in ('overlap_diagram_legend.png', 'dsm_gradient.png'):
        try:
            import shutil
            shutil.copy(os.path.join(assets, asset), os.path.join(stats_dir, asset))
        except OSError:
            pass

    gps_summary = _gps_residual_files(paths, sfm, has_gcp)
    bench = _benchmark(paths, timings)
    total = sum(v for _, v in bench)
    sfm_t = dict(bench).get('opensfm')

    # ---- stats.json: old OpenSfM/ODM fields added next to the native ones ----
    obs_total = int(tl.sum()) if len(tl) else None
    stats = dict(base)
    stats.update(
        application=dict(name='Parallax3D', report_title='Parallax3D Quality Report'),
        processing_statistics=dict(date=time.strftime('%d/%m/%Y at %H:%M:%S'), area=area,
                                   steps_times={'Total Time': sfm_t}),
        odm_processing_statistics=dict(average_gsd=gsd_cm, total_time=total,
                                       # GSD of the photos the cameras were solved on (the preset's
                                       # working size): the scale GCP accuracy is judged against
                                       working_gsd=_working_gsd_cm(sfm, gsd_cm)),
        reconstruction_statistics=dict(
            reconstructed_shots_count=len(sfm['cams']), initial_shots_count=len(sfm['cams']) + len(sfm.get('missing', [])),
            components=1, has_gps=bool(sfm.get('gps_residuals')), has_gcp=has_gcp,
            observations_count=obs_total, reconstructed_points_count=int(len(tl)) if len(tl) else int(products.get('sparse_points', 0)),
            reprojection_error_pixels=sfm.get('reprojection_px'),
            average_track_length=float(tl.mean()) if len(tl) else None,
            average_track_length_over_two=float(tl[tl > 2].mean()) if (tl > 2).any() else None,
            histogram_track_length=hist),
        features_statistics=dict(detected_features=_stats(list(kp.values())),
                                 reconstructed_features=_stats(list(recon_per_img.values()))),
        camera_errors=cam_err,
        **stats_extra)
    try:        # self quality check, limits from this project's own GSD and GPS accuracy
        from . import quality
        stats['quality_check'] = quality.run(paths, sfm, gsd_cm, dsm_tif, ortho_tif)
    except Exception as exc:  # noqa: BLE001
        warn('quality check skipped (%s)' % exc)
    write_json(paths.pw('odm_report', 'stats.json'), stats)

    # ---- the old report ----
    from opendm import parallax_report as old
    rep = old.ParallaxReport(paths.root, stats_dir, stats)
    rep.benchmark, rep.benchmark_reused = bench, set()
    if gps_summary is not None:
        rep.geo_summary = gps_summary
    try:
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            rep.proj = geo.CRS.from_user_input(sfm['work_crs']).to_proj4()
    except Exception:  # noqa: BLE001
        rep.proj = None
    n_pts = None
    if products.get('measured') is not None:
        n_pts = int(products.get('measured') or 0) + int(products.get('filled') or 0)
    else:
        try:
            import laspy
            with laspy.open(paths.pf('odm_georeferencing', 'odm_georeferenced_model.laz')) as fh:
                n_pts = int(fh.header.point_count)
        except Exception:  # noqa: BLE001
            n_pts = None
    rep.pc_info = {'stats': {'statistic': [{'count': n_pts}]}} if n_pts else {}
    ortho_res = None
    try:
        import rasterio
        with rasterio.open(ortho_tif) as src:
            ortho_res = abs(src.transform.a) * 100
    except Exception:  # noqa: BLE001
        pass
    rep.options = dict(
        max_concurrency=cpu_count(), feature_type='SIFT', feature_quality=P['label'],
        matcher_type='GPS-neighbour pairs, geometric verification', gps_accuracy=GPS_XY_SIGMA,
        pc_quality=P['label'], pc_filter=None, fast_orthophoto=False,
        use_3dmesh=not bool(getattr(args, 'skip_3dmodel', False)),
        dem_resolution=P['dsm_res'] * 100, orthophoto_resolution=ortho_res,
        dsm=os.path.exists(dsm_tif), dtm=os.path.exists(dtm_tif), dem_gapfill_steps=None, dem_decimation=None)
    rep.generate()
    out = paths.pw('odm_report', 'parallax3d_report.pdf')
    rep.save(out)
    log('Wrote Parallax3D quality report (full layout) to %s (%.0fs)' % (out, time.time() - t0))
    return stats
