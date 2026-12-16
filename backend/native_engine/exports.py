# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Extra files picked on the Processing options screen, written after the products
into <project>/exports/. Each export is independent: a failure is reported as a
warning and the run carries on. Nothing here changes a product.

    export_cameras        camera internals / externals (text files, map coordinates)
    export_undistorted    undistorted copies of the photos (full size)
    export_las            point cloud as LAS (uncompressed)
    export_xyz            point cloud as XYZ text ("space" / "tab" / "comma" / "semicolon")
    export_mesh_dxf       3D mesh as DXF 3DFACEs (map coordinates)
    export_ortho_noalpha  orthomosaic GeoTIFF without the transparency band
    export_tiles          orthomosaic as Google Maps (XYZ) tiles
    export_grid_dsm       DSM sampled on a regular grid: {'formats': [xyz|las|laz], 'spacing_m'}
    export_contours       contour lines as [shp|dxf|pdf] (GeoJSON is always written)
    export_indices        VARI / GLI / TGI maps from the orthomosaic: {'indices', 'tif', 'grid', 'grid_m'}
"""
import json
import math
import os
import time

import numpy as np
import cv2

from .common import log, warn, read_json, imread_raw, imwrite, cpu_count
from .camera import make_cam, scaled, is_fisheye, undistort_maps

CHUNK = 2_000_000
DELIMS = {'space': ' ', 'tab': '\t', 'comma': ',', 'semicolon': ';'}


def _dir(paths, *sub):
    d = os.path.join(paths.root, 'exports', *sub)
    os.makedirs(d, exist_ok=True)
    return d


def _crs_wkt(sfm):
    return sfm.get('work_crs')


def _write_prj(path, sfm):
    try:
        from pyproj import CRS
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(CRS.from_wkt(_crs_wkt(sfm)).to_wkt('WKT1_ESRI'))
    except Exception:  # noqa: BLE001
        pass


# ---------------------------------------------------------------------------
# cameras
# ---------------------------------------------------------------------------
def opk_deg(R):
    """omega, phi, kappa (degrees) of a world->camera rotation (x right, y down, z viewing),
    in the photogrammetric convention (camera z backwards, R = Rx(w) Ry(p) Rz(k))"""
    M = (np.diag([1.0, -1.0, -1.0]) @ np.asarray(R, float)).T
    w = math.degrees(math.atan2(-M[1, 2], M[2, 2]))
    p = math.degrees(math.asin(max(-1.0, min(1.0, M[0, 2]))))
    k = math.degrees(math.atan2(-M[0, 1], M[0, 0]))
    return w, p, k


def export_cameras(paths, sfm):
    d = _dir(paths, 'cameras')
    ext = os.path.join(d, 'calibrated_external_camera_parameters.txt')
    inn = os.path.join(d, 'calibrated_internal_camera_parameters.txt')
    full = os.path.join(d, 'calibrated_camera_parameters.txt')
    names = sorted(sfm['cams'])
    with open(ext, 'w', encoding='utf-8') as fe, open(full, 'w', encoding='utf-8') as ff:
        fe.write('imageName X Y Z Omega Phi Kappa\n')
        ff.write('fileName imageWidth imageHeight\ncamera matrix K [3x3]\nradial distortion [3x1]\n'
                 'tangential distortion [2x1]\ncamera position t [3x1]\ncamera rotation R [3x3] (world to camera, '
                 'x right, y down, z viewing direction)\n\n')
        for n in names:
            c = sfm['cams'][n]
            W, H = sfm['full_size'][n]
            cam = scaled(make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model')), W, H)
            C = np.asarray(cam['C'], float)
            w, p, k = opk_deg(cam['R'])
            fe.write('%s %.6f %.6f %.6f %.6f %.6f %.6f\n' % (n, C[0], C[1], C[2], w, p, k))
            K = np.asarray(cam['K'], float); dist = list(cam['dist']) + [0.0] * 5
            if is_fisheye(cam):
                ff.write('# %s: fisheye lens (OpenCV fisheye model); the two distortion lines hold k1 k2 0 / k3 k4\n' % n)
            ff.write('%s %d %d\n' % (n, W, H))
            for r in K:
                ff.write('%.12f %.12f %.12f\n' % tuple(r))
            ff.write('%.12f %.12f %.12f\n' % (dist[0], dist[1], dist[4]))
            ff.write('%.12f %.12f\n' % (dist[2], dist[3]))
            ff.write('%.6f %.6f %.6f\n' % tuple(C))
            for r in np.asarray(cam['R'], float):
                ff.write('%.12f %.12f %.12f\n' % tuple(r))
    # one block per camera model (same make / model / size share a lens)
    seen = {}
    for n in names:
        e = (sfm.get('exif') or {}).get(n, {})
        key = (e.get('make', ''), e.get('model', ''), tuple(sfm['full_size'][n]))
        seen.setdefault(key, n)
    with open(inn, 'w', encoding='utf-8') as fi:
        fi.write('# camera  width height  fx fy cx cy (pixels, full photo)  k1 k2 k3 p1 p2\n')
        fi.write('# a camera named *_fisheye uses the OpenCV fisheye model: its last five values are k1 k2 0 k3 k4\n')
        for (make, model, (W, H)), n in seen.items():
            c = sfm['cams'][n]
            cam = scaled(make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model')), W, H)
            K = np.asarray(cam['K'], float); dist = list(cam['dist']) + [0.0] * 5
            fi.write('%s %d %d  %.4f %.4f %.4f %.4f  %.10f %.10f %.10f %.10f %.10f\n'
                     % ((('%s_%s' % (make, model)).strip('_').replace(' ', '_') or 'camera') + ('_fisheye' if is_fisheye(cam) else ''), W, H,
                        K[0, 0], K[1, 1], K[0, 2], K[1, 2], dist[0], dist[1], dist[4], dist[2], dist[3]))
    _write_prj(os.path.join(d, 'calibrated_external_camera_parameters.prj'), sfm)
    log('Export: camera internals and externals -> %s' % d)


def _undistort_job(a):
    src, dst, K, dist, W, H = a[:6]
    model = a[6] if len(a) > 6 else None
    img = imread_raw(src)
    if img.shape[1] != W or img.shape[0] != H:
        img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
    if model == 'fisheye':      # same camera matrix, fisheye lens removed
        m1, m2 = undistort_maps(dict(K=np.asarray(K, float), dist=np.asarray(dist, float), model=model), K, (W, H))
        out = cv2.remap(img, m1, m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    else:
        out = cv2.undistort(img, np.asarray(K, float), np.asarray(dist, float))
    imwrite(dst, out, 95)
    return dst


def export_undistorted(paths, sfm):
    from concurrent.futures import ThreadPoolExecutor
    d = _dir(paths, 'undistorted_images')
    jobs = []
    for n, c in sorted(sfm['cams'].items()):
        W, H = sfm['full_size'][n]
        cam = scaled(make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model')), W, H)
        jobs.append((os.path.join(paths.images, n), os.path.join(d, os.path.splitext(n)[0] + '.jpg'),
                     np.asarray(cam['K'], float).tolist(), list(cam['dist'])[:5], W, H, cam.get('model')))
    with ThreadPoolExecutor(max(1, min(8, cpu_count()))) as ex:
        list(ex.map(_undistort_job, jobs))
    with open(os.path.join(d, 'cameras.txt'), 'w', encoding='utf-8') as fh:
        fh.write('# undistorted photos keep their camera matrix K and have no lens distortion\n')
        for j in jobs:
            K = j[2]
            fh.write('%s %d %d %.4f %.4f %.4f %.4f\n' % (os.path.basename(j[1]), j[4], j[5], K[0][0], K[1][1], K[0][2], K[1][2]))
    log('Export: %d undistorted photos -> %s' % (len(jobs), d))


# ---------------------------------------------------------------------------
# point cloud
# ---------------------------------------------------------------------------
def _laz(paths):
    p = paths.pf('odm_georeferencing', 'odm_georeferenced_model.laz')
    if not os.path.exists(p):
        raise RuntimeError('the point cloud has not been made')
    return p


def export_las(paths):
    import laspy
    src = _laz(paths)
    out = os.path.join(_dir(paths, 'point_cloud'), 'parallax3d_point_cloud.las')
    with laspy.open(src) as rd:
        with laspy.open(out + '.tmp', mode='w', header=rd.header, do_compress=False) as wr:
            for pts in rd.chunk_iterator(CHUNK):
                wr.write_points(pts)
    os.replace(out + '.tmp', out)
    log('Export: point cloud LAS -> %s' % out)


def export_xyz(paths, delim_name):
    import laspy
    sep = DELIMS.get(str(delim_name), ' ')
    src = _laz(paths)
    out = os.path.join(_dir(paths, 'point_cloud'), 'parallax3d_point_cloud.xyz')
    n = 0
    with laspy.open(src) as rd, open(out + '.tmp', 'w', encoding='utf-8', newline='\n') as fh:
        for pts in rd.chunk_iterator(CHUNK):
            x, y, z = np.asarray(pts.x), np.asarray(pts.y), np.asarray(pts.z)
            r, g, b = (np.asarray(pts.red) // 257, np.asarray(pts.green) // 257, np.asarray(pts.blue) // 257)
            fmt = sep.join(['%.3f', '%.3f', '%.3f', '%d', '%d', '%d'])
            np.savetxt(fh, np.column_stack([x, y, z, r, g, b]), fmt=fmt)
            n += len(x)
    os.replace(out + '.tmp', out)
    log('Export: point cloud XYZ (%d points, %s separated) -> %s' % (n, delim_name, out))


# ---------------------------------------------------------------------------
# mesh
# ---------------------------------------------------------------------------
def export_mesh_dxf(paths, sfm):
    import trimesh
    from . import geo
    ply = paths.pf('odm_meshing', 'odm_mesh.ply')
    if not os.path.exists(ply):
        raise RuntimeError('the 3D mesh has not been made')
    fr = read_json(os.path.join(paths.work, 'frame.json')) or {}
    if fr.get('kind') != geo.OffsetFrame.kind:
        raise RuntimeError('the mesh of this project is in an older frame; run the mesh again first')
    ref = np.array([float(fr['ref'][0]), float(fr['ref'][1]), 0.0])
    m = trimesh.load(ply, process=False, force='mesh')
    V = np.asarray(m.vertices, np.float64) + ref
    F = np.asarray(m.faces, np.int64)
    out = os.path.join(_dir(paths, 'mesh'), 'parallax3d_mesh.dxf')
    with open(out + '.tmp', 'w', encoding='ascii', newline='\r\n') as fh:
        fh.write('0\nSECTION\n2\nENTITIES\n')
        for s0 in range(0, len(F), 200_000):
            T = V[F[s0:s0 + 200_000]]
            buf = []
            for t in T:
                a, b, c = t
                buf.append('0\n3DFACE\n8\nMESH\n10\n%.3f\n20\n%.3f\n30\n%.3f\n11\n%.3f\n21\n%.3f\n31\n%.3f\n'
                           '12\n%.3f\n22\n%.3f\n32\n%.3f\n13\n%.3f\n23\n%.3f\n33\n%.3f\n'
                           % (a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], c[0], c[1], c[2]))
            fh.write(''.join(buf))
        fh.write('0\nENDSEC\n0\nEOF\n')
    os.replace(out + '.tmp', out)
    log('Export: 3D mesh DXF (%d triangles) -> %s' % (len(F), out))


# ---------------------------------------------------------------------------
# orthomosaic
# ---------------------------------------------------------------------------
def _ortho(paths):
    p = paths.pf('odm_orthophoto', 'odm_orthophoto.tif')
    if not os.path.exists(p):
        raise RuntimeError('the orthomosaic has not been made')
    return p


def export_ortho_noalpha(paths):
    import rasterio
    from rasterio.windows import Window
    src_p = _ortho(paths)
    out = os.path.join(_dir(paths, 'orthophoto'), 'parallax3d_orthomosaic_rgb.tif')
    with rasterio.open(src_p) as src:
        prof = src.profile.copy()
        prof.update(count=3, photometric='RGB', nodata=None)
        prof.pop('alpha', None)
        with rasterio.open(out + '.tmp.tif', 'w', **prof) as dst:
            for r0 in range(0, src.height, 2048):
                h = min(2048, src.height - r0)
                a = src.read(window=Window(0, r0, src.width, h))
                rgb = a[:3]
                if a.shape[0] >= 4:
                    rgb = np.where(a[3:4] > 0, rgb, 0).astype(np.uint8)
                dst.write(rgb, window=Window(0, r0, src.width, h))
    os.replace(out + '.tmp.tif', out)
    log('Export: orthomosaic without transparency -> %s' % out)


def export_tiles(paths, max_tiles=60000):
    """XYZ (Google Maps) tiles, 256 px PNG, z/x/y.png, from the whole-area zoom to the ortho's own resolution"""
    import rasterio
    from rasterio.warp import reproject, transform_bounds
    from rasterio.enums import Resampling
    from rasterio.transform import from_bounds as tf_from_bounds
    src_p = _ortho(paths)
    d = _dir(paths, 'orthophoto_tiles')
    world = 2 * math.pi * 6378137.0
    with rasterio.open(src_p) as src:
        left, bottom, right, top = transform_bounds(src.crs, 'EPSG:3857', *src.bounds)
        res = abs(src.res[0])
        zmax = int(max(0, min(23, math.floor(math.log2(world / (256 * res))))))
        zmin = int(max(0, min(zmax, math.floor(math.log2(world / max(right - left, top - bottom, 1e-6))))))

        def tiles_at(z):
            size = world / 2 ** z
            return (int((left + world / 2) // size), int((right + world / 2) // size),
                    int((world / 2 - top) // size), int((world / 2 - bottom) // size), size)
        total = 0
        for z in range(zmin, zmax + 1):
            x0, x1, y0, y1, _ = tiles_at(z)
            total += (x1 - x0 + 1) * (y1 - y0 + 1)
            if total > max_tiles:
                zmax = max(zmin, z - 1)
                break
        bands = list(range(1, src.count + 1))
        count = 0
        for z in range(zmin, zmax + 1):
            x0, x1, y0, y1, size = tiles_at(z)
            for x in range(x0, x1 + 1):
                for y in range(y0, y1 + 1):
                    tl = x * size - world / 2
                    tt = world / 2 - y * size
                    dst = np.zeros((len(bands), 256, 256), np.uint8)
                    reproject(rasterio.band(src, bands), dst, dst_transform=tf_from_bounds(tl, tt - size, tl + size, tt, 256, 256),
                              dst_crs='EPSG:3857', resampling=Resampling.bilinear, dst_nodata=0)
                    if len(bands) >= 4 and not dst[3].any():
                        continue
                    img = np.dstack([dst[2], dst[1], dst[0], dst[3]]) if len(bands) >= 4 else np.dstack([dst[2], dst[1], dst[0]])
                    os.makedirs(os.path.join(d, str(z), str(x)), exist_ok=True)
                    cv2.imwrite(os.path.join(d, str(z), str(x), '%d.png' % y), img)
                    count += 1
    with open(os.path.join(d, 'README.txt'), 'w', encoding='utf-8') as fh:
        fh.write('Google Maps / XYZ tiles of the orthomosaic: {z}/{x}/{y}.png, zoom %d to %d.\n'
                 'The KML / KMZ of the orthomosaic is in "3. DSM & orthomosaic/orthomosaic".\n' % (zmin, zmax))
    log('Export: %d orthomosaic map tiles (zoom %d-%d) -> %s' % (count, zmin, zmax, d))


# ---------------------------------------------------------------------------
# grid DSM
# ---------------------------------------------------------------------------
def export_grid_dsm(paths, sfm, cfg):
    import rasterio
    from rasterio.windows import Window
    dsm = os.path.join(paths.dem, 'dsm.tif')
    if not os.path.exists(dsm):
        raise RuntimeError('the DSM has not been made')
    spacing = max(0.01, float(cfg.get('spacing_m') or 1.0))
    fmts = [f for f in cfg.get('formats') or [] if f in ('xyz', 'las', 'laz')]
    xs, ys, zs = [], [], []
    with rasterio.open(dsm) as src:
        T = src.transform
        step = max(1, int(round(spacing / abs(T.a))))
        nd = src.nodata
        cols = np.arange(0, src.width, step)
        for r in range(0, src.height, step):
            row = src.read(1, window=Window(0, r, src.width, 1))[0, cols]
            ok = np.isfinite(row) & ((row != nd) if nd is not None else True)
            if ok.any():
                c = cols[ok]
                xs.append(T.c + (c + 0.5) * T.a); ys.append(np.full(len(c), T.f + (r + 0.5) * T.e)); zs.append(row[ok])
    X = np.concatenate(xs) if xs else np.zeros(0); Y = np.concatenate(ys) if ys else np.zeros(0)
    Z = np.concatenate(zs).astype(np.float64) if zs else np.zeros(0)
    d = _dir(paths, 'grid_dsm')
    if 'xyz' in fmts:
        np.savetxt(os.path.join(d, 'grid_dsm.xyz'), np.column_stack([X, Y, Z]), fmt='%.3f %.3f %.3f')
    for f in ('las', 'laz'):
        if f in fmts:
            import laspy
            from pyproj import CRS
            h = laspy.LasHeader(point_format=6, version='1.4')
            h.offsets = [np.floor(X.min()) if len(X) else 0, np.floor(Y.min()) if len(Y) else 0, 0.0]
            h.scales = [0.001, 0.001, 0.001]
            h.add_crs(CRS.from_wkt(_crs_wkt(sfm)))
            r = laspy.ScaleAwarePointRecord.zeros(len(X), header=h)
            r.x, r.y, r.z = X, Y, Z
            r.classification = np.full(len(X), 1, np.uint8)
            with laspy.open(os.path.join(d, 'grid_dsm.' + f), mode='w', header=h, do_compress=(f == 'laz')) as wr:
                wr.write_points(r)
    log('Export: grid DSM every %.2f m (%d points) as %s -> %s' % (spacing, len(X), ', '.join(fmts), d))


# ---------------------------------------------------------------------------
# contour lines
# ---------------------------------------------------------------------------
def export_contours(paths, sfm, fmts):
    gj_p = paths.pf('odm_contours.geojson')
    if not os.path.exists(gj_p):
        raise RuntimeError('the contour lines have not been made')
    with open(gj_p, 'r', encoding='utf-8') as fh:
        gj = json.load(fh)
    lines = []
    for f in gj.get('features', []):
        g = f.get('geometry') or {}
        z = float((f.get('properties') or {}).get('elevation', 0.0))
        if g.get('type') == 'LineString':
            lines.append((z, g['coordinates']))
        elif g.get('type') == 'MultiLineString':
            lines.extend((z, c) for c in g['coordinates'])
    d = _dir(paths, 'contours')
    done = []
    if 'shp' in fmts:
        import fiona
        from fiona.crs import CRS as FCRS
        schema = {'geometry': 'LineString', 'properties': {'elevation': 'float'}}
        crs = FCRS.from_wkt(_crs_wkt(sfm))
        with fiona.open(os.path.join(d, 'contours.shp'), 'w', driver='ESRI Shapefile', schema=schema, crs=crs) as dst:
            for z, c in lines:
                dst.write({'geometry': {'type': 'LineString', 'coordinates': [tuple(p[:2]) for p in c]},
                           'properties': {'elevation': z}})
        done.append('SHP')
    if 'dxf' in fmts:
        with open(os.path.join(d, 'contours.dxf'), 'w', encoding='ascii', newline='\r\n') as fh:
            fh.write('0\nSECTION\n2\nENTITIES\n')
            for z, c in lines:
                fh.write('0\nPOLYLINE\n8\nCONTOURS\n66\n1\n70\n8\n10\n0.0\n20\n0.0\n30\n%.3f\n' % z)
                for p in c:
                    fh.write('0\nVERTEX\n8\nCONTOURS\n10\n%.3f\n20\n%.3f\n30\n%.3f\n70\n32\n' % (p[0], p[1], z))
                fh.write('0\nSEQEND\n8\nCONTOURS\n')
            fh.write('0\nENDSEC\n0\nEOF\n')
        done.append('DXF')
    if 'pdf' in fmts:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.collections import LineCollection
        fig, ax = plt.subplots(figsize=(11.69, 8.27))
        if lines:
            zs = np.array([z for z, _ in lines])
            lc = LineCollection([np.asarray(c)[:, :2] for _, c in lines], array=zs, cmap='terrain', linewidths=0.5)
            ax.add_collection(lc)
            ax.autoscale()
            fig.colorbar(lc, ax=ax, label='Elevation (m)')
        ax.set_aspect('equal')
        ax.set_title('Contour lines')
        ax.set_xlabel('Easting (m)'); ax.set_ylabel('Northing (m)')
        fig.tight_layout()
        fig.savefig(os.path.join(d, 'contours.pdf'))
        plt.close(fig)
        done.append('PDF')
    log('Export: contour lines (%d) as %s -> %s' % (len(lines), ', '.join(done), d))


# ---------------------------------------------------------------------------
# vegetation / colour indices from the orthomosaic (RGB)
# ---------------------------------------------------------------------------
def _index(name, R, G, B):
    with np.errstate(all='ignore'):
        if name == 'vari':
            return (G - R) / (G + R - B)
        if name == 'gli':
            return (2 * G - R - B) / (2 * G + R + B)
        if name == 'tgi':
            # normalised TGI (RGB cameras): G - 0.39 R - 0.61 B, divided by the brightness scale
            return (G - 0.39 * R - 0.61 * B) / 255.0
    raise ValueError(name)


def export_indices(paths, sfm, cfg):
    import rasterio
    from rasterio.windows import Window
    src_p = _ortho(paths)
    d = _dir(paths, 'indices')
    names = [n for n in cfg.get('indices') or [] if n in ('vari', 'gli', 'tgi')]
    grid_m = max(0.01, float(cfg.get('grid_m') or 1.0))
    sums = {}
    with rasterio.open(src_p) as src:
        T = src.transform
        gstep = max(1, int(round(grid_m / abs(T.a))))
        gw, gh = (src.width + gstep - 1) // gstep, (src.height + gstep - 1) // gstep
        outs = {}
        if cfg.get('tif'):
            prof = src.profile.copy()
            prof.update(count=1, dtype='float32', nodata=np.nan, photometric='MINISBLACK', predictor=3)
            prof.pop('alpha', None)
            for n in names:
                outs[n] = rasterio.open(os.path.join(d, '%s.tif' % n), 'w', **prof)
        for n in names:
            sums[n] = (np.zeros((gh, gw)), np.zeros((gh, gw)))
        band_h = gstep * max(1, 2048 // gstep)
        for r0 in range(0, src.height, band_h):
            h = min(band_h, src.height - r0)
            a = src.read(window=Window(0, r0, src.width, h)).astype(np.float32)
            valid = a[3] > 0 if a.shape[0] >= 4 else np.ones(a.shape[1:], bool)
            for n in names:
                v = _index(n, a[0], a[1], a[2]).astype(np.float32)
                v[~valid | ~np.isfinite(v)] = np.nan
                if n in outs:
                    outs[n].write(v[None], window=Window(0, r0, src.width, h))
                if cfg.get('grid'):
                    s, c = sums[n]
                    rr = (np.arange(h) + r0) // gstep
                    ok = np.isfinite(v)
                    rows, cols = np.nonzero(ok)
                    np.add.at(s, (rr[rows], cols // gstep), v[rows, cols])
                    np.add.at(c, (rr[rows], cols // gstep), 1)
        for f in outs.values():
            f.close()
    if cfg.get('grid'):
        import fiona
        from fiona.crs import CRS as FCRS
        schema = {'geometry': 'Polygon', 'properties': {n: 'float' for n in names}}
        with fiona.open(os.path.join(d, 'index_grid.shp'), 'w', driver='ESRI Shapefile', schema=schema,
                        crs=FCRS.from_wkt(_crs_wkt(sfm))) as dst:
            first = sums[names[0]][1]
            for gy, gx in zip(*np.nonzero(first > 0)):
                x0 = T.c + gx * gstep * T.a; y0 = T.f + gy * gstep * T.e
                x1 = x0 + gstep * T.a; y1 = y0 + gstep * T.e
                props = {n: float(sums[n][0][gy, gx] / max(sums[n][1][gy, gx], 1)) for n in names}
                dst.write({'geometry': {'type': 'Polygon', 'coordinates': [[(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]]},
                           'properties': props})
    log('Export: index maps %s%s -> %s' % (', '.join(n.upper() for n in names),
                                           ' with a %.2f m grid' % grid_m if cfg.get('grid') else '', d))


# ---------------------------------------------------------------------------
def run(paths, P, sfm, args=None):
    t0 = time.time()
    jobs = [
        ('export_cameras', lambda v: export_cameras(paths, sfm)),
        ('export_undistorted', lambda v: export_undistorted(paths, sfm)),
        ('export_las', lambda v: export_las(paths)),
        ('export_xyz', lambda v: export_xyz(paths, v)),
        ('export_mesh_dxf', lambda v: export_mesh_dxf(paths, sfm)),
        ('export_ortho_noalpha', lambda v: export_ortho_noalpha(paths)),
        ('export_tiles', lambda v: export_tiles(paths)),
        ('export_grid_dsm', lambda v: export_grid_dsm(paths, sfm, v)),
        ('export_contours', lambda v: export_contours(paths, sfm, v)),
        ('export_indices', lambda v: export_indices(paths, sfm, v)),
    ]
    n = 0
    for key, fn in jobs:
        val = P.get(key)
        if not val:
            continue
        try:
            fn(val)
            n += 1
        except Exception as exc:  # noqa: BLE001
            warn('Export %s not written: %s' % (key[len('export_'):], exc))
    if n:
        log('Extra exports finished in %.1f min (%s)' % ((time.time() - t0) / 60, os.path.join(paths.root, 'exports')))
