# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Fast GCP update: when only gcp_list.txt changed, the photos, their matches, the
camera solution and the depth maps of the last run are still right -- the GCPs
only move the whole model (a shift by default, a 7-parameter similarity when
that clearly fits the GCPs better). This moves what is already on disk instead
of rebuilding it:

  shift (scale 1, no rotation): dense cloud, surface grids, DSM/DTM, orthophoto
      and textured mesh are moved exactly; the point cloud files, contours and
      report are rewritten from them (about a minute).
  similarity: the dense cloud is moved exactly and the depth maps rescaled; the
      DSM/DTM, orthophoto, point cloud files, mesh and contours are rebuilt from it.
"""
import os
import shutil
import time

import numpy as np

from .common import log, warn, read_json

APPROX_SHIFT_M = 0.01    # a rotation/scale moving no product point more than this is applied as a shift


def safe_replace(src, dst, tries=40):
    """os.replace that waits for a viewer holding the old file; unlike the common helper it
    never leaves the old file in place silently -- the caller then rebuilds that output"""
    for _ in range(tries):
        try:
            os.replace(src, dst)
            return
        except PermissionError:
            time.sleep(0.5)
    try:
        os.remove(src)
    except OSError:
        pass
    raise RuntimeError('%s is open in another program' % dst)

SHIFT_TOL_ROT_DEG = 1e-6
SHIFT_TOL_SCALE = 1e-9
NO_MOVE_M = 1e-4


def _is_shift(delta):
    s, R, t = delta
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2.0, -1.0, 1.0)))
    return abs(s - 1.0) <= SHIFT_TOL_SCALE and ang <= SHIFT_TOL_ROT_DEG


# ---------------------------------------------------------------------------
def _move_dense_cloud(paths, delta):
    p = os.path.join(paths.work, 'dense_cloud.npz')
    with np.load(p) as d:          # closed before the file is replaced (Windows)
        data = {k: d[k] for k in d.files}
    s, R, t = delta
    origin = np.asarray(data['origin'], np.float64)
    if _is_shift(delta):
        data['origin'] = origin + t
    else:
        xyz = data['xyz']
        out = np.empty_like(xyz)
        off = s * (R @ origin) + t - origin
        for a in range(0, len(xyz), 2_000_000):
            q = xyz[a:a + 2_000_000].astype(np.float64)
            out[a:a + 2_000_000] = ((s * (R @ q.T)).T + off).astype(np.float32)
        data['xyz'] = out
    tmp = p[:-4] + '.tmp.npz'
    np.savez(tmp, **data)
    safe_replace(tmp, p)


def _shift_surfaces(paths, t):
    p = os.path.join(paths.work, 'surface.npz')
    with np.load(p) as s:
        data = {k: s[k] for k in s.files}
    data['dsm'] = (data['dsm'] + np.float32(t[2])).astype(data['dsm'].dtype)
    data['x0'] = np.asarray(float(data['x0']) + t[0])
    data['y1'] = np.asarray(float(data['y1']) + t[1])
    tmp = p[:-4] + '.tmp.npz'
    np.savez(tmp, **data)
    safe_replace(tmp, p)
    q = os.path.join(paths.work, 'dtm_surface.npy')
    if os.path.exists(q):
        D = np.load(q)
        tmp = q[:-4] + '.tmp.npy'
        np.save(tmp, (D + np.float32(t[2])).astype(D.dtype))
        safe_replace(tmp, q)


def _shift_raster(path, t, add_z):
    """Copy of a GeoTIFF moved by t (geotransform; heights + t_z when add_z)."""
    import rasterio
    from rasterio.transform import Affine
    tmp = path + '.gcp.tmp.tif'
    if os.path.exists(tmp):
        os.remove(tmp)
    with rasterio.open(path) as src:
        tr = src.transform
        new_tr = Affine(tr.a, tr.b, tr.c + t[0], tr.d, tr.e, tr.f + t[1])
        if add_z:
            prof = src.profile.copy()
            prof.update(transform=new_tr)
            nod = src.nodata
            with rasterio.open(tmp, 'w', **prof) as dst:
                for _, win in src.block_windows(1):
                    a = src.read(1, window=win)
                    ok = np.isfinite(a) if nod is None else (a != nod) & np.isfinite(a)
                    a = np.where(ok, a + t[2], a).astype(a.dtype)
                    dst.write(a, 1, window=win)
                try:
                    dst.update_tags(**src.tags())
                except Exception:  # noqa: BLE001
                    pass
    if not add_z:
        shutil.copyfile(path, tmp)
        with rasterio.open(tmp, 'r+') as dst:
            dst.transform = new_tr
    safe_replace(tmp, path)
    aux = path + '.aux.xml'          # cached statistics of the old file
    if os.path.exists(aux):
        try:
            os.remove(aux)
        except OSError:
            pass


def _shift_ply_vertices(path, d, sR=None):
    """binary little-endian PLY whose first element is the vertices (float x, y, z)"""
    with open(path, 'rb') as f:
        head = b''
        while True:
            line = f.readline()
            if not line:
                raise ValueError('bad PLY header')
            head += line
            if line.strip() == b'end_header':
                break
    lines = head.decode('ascii', 'replace').splitlines()
    if 'format binary_little_endian' not in head.decode('ascii', 'replace'):
        raise ValueError('only binary PLY meshes can be moved')
    props, n, in_vertex, first = [], 0, False, None
    for ln in lines:
        w = ln.split()
        if w[:1] == ['element']:
            if first is None:
                first = w[1]
            in_vertex = w[1] == 'vertex'
            if in_vertex:
                n = int(w[2])
        elif w[:1] == ['property'] and in_vertex:
            if w[1] == 'list':
                raise ValueError('list property in PLY vertices')
            props.append((w[2], w[1]))
    if first != 'vertex':
        raise ValueError('PLY vertices are not the first element')
    tmap = {'float': '<f4', 'float32': '<f4', 'double': '<f8', 'float64': '<f8', 'uchar': 'u1', 'uint8': 'u1',
            'char': 'i1', 'int8': 'i1', 'short': '<i2', 'int16': '<i2', 'ushort': '<u2', 'uint16': '<u2',
            'int': '<i4', 'int32': '<i4', 'uint': '<u4', 'uint32': '<u4'}
    dt = np.dtype([(nm, tmap[ty]) for nm, ty in props])
    v = np.memmap(path, dtype=dt, mode='r+', offset=len(head), shape=(n,))
    if sR is None:
        for k, ax in zip('xyz', range(3)):
            v[k] = (v[k].astype(np.float64) + d[ax]).astype(v.dtype[k])
    else:
        for a in range(0, n, 1_000_000):
            P = np.column_stack([v[k][a:a + 1_000_000].astype(np.float64) for k in 'xyz'])
            P = P @ np.asarray(sR, float).T + d
            for k, ax in zip('xyz', range(3)):
                v[k][a:a + 1_000_000] = P[:, ax].astype(v.dtype[k])
        names = [nm for nm, _ in props]
        if all(k in names for k in ('nx', 'ny', 'nz')):
            Rn = np.asarray(sR, float) / np.cbrt(np.linalg.det(sR))
            for a in range(0, n, 1_000_000):
                N = np.column_stack([v[k][a:a + 1_000_000].astype(np.float64) for k in ('nx', 'ny', 'nz')]) @ Rn.T
                for k, ax in zip(('nx', 'ny', 'nz'), range(3)):
                    v[k][a:a + 1_000_000] = N[:, ax].astype(v.dtype[k])
    v.flush()
    del v


def _shift_obj_vertices(path, d, sR=None):
    """Text OBJ: every 'v x y z' line moved (v -> sR v + d, or v + d); with a rotation the
    'vn' normals turn with it. Everything else is copied byte for byte."""
    tmp = path + '.gcp.tmp'
    Rn = None if sR is None else np.asarray(sR, float) / np.cbrt(np.linalg.det(sR))
    with open(path, 'rb') as src, open(tmp, 'wb') as dst:
        buf, kind = [], [None]

        def flush():
            if not buf:
                return
            a = np.array(b' '.join(buf).split(), dtype=np.float64).reshape(len(buf), -1)
            if kind[0] == b'v ':
                a[:, :3] = (a[:, :3] if sR is None else a[:, :3] @ np.asarray(sR, float).T) + d
                fmt, tag = ' '.join(['%.6f'] * a.shape[1]), 'v '
            else:
                a[:, :3] = a[:, :3] @ Rn.T
                fmt, tag = ' '.join(['%.6f'] * a.shape[1]), 'vn '
            dst.write(('\n'.join(tag + fmt % tuple(r) for r in a) + '\n').encode('ascii'))
            buf.clear()
        for line in src:
            k = b'v ' if line.startswith(b'v ') else (b'vn ' if (Rn is not None and line.startswith(b'vn ')) else None)
            if k is not None:
                if kind[0] != k:
                    flush()
                    kind[0] = k
                buf.append(line[len(k):].strip())
                if len(buf) >= 500_000:
                    flush()
            else:
                flush()
                dst.write(line)
        flush()
    safe_replace(tmp, path)


def _move_mesh(paths, d_local, ref_new, sR=None):
    mesh_ply = paths.pf('odm_meshing', 'odm_mesh.ply')
    obj = os.path.join(paths.texturing, 'parallax3d_textured_model_geo.obj')
    if not os.path.exists(obj):                     # projects processed before 1 Dec 2026
        obj = os.path.join(paths.texturing, 'odm_textured_model_geo.obj')
    if not (os.path.exists(mesh_ply) and os.path.exists(obj)):
        raise RuntimeError('mesh files missing')
    _shift_ply_vertices(mesh_ply, d_local, sR)
    _shift_obj_vertices(obj, d_local, sR)
    with open(os.path.join(paths.texturing, 'offset.txt'), 'w') as fh:
        fh.write('%.3f %.3f %.3f\n' % tuple(ref_new))


# ---------------------------------------------------------------------------
def apply(paths, P, upd, old_sfm, new_sfm, done):
    """Move or rebuild the products of the last run for the new GCP correction.
    `done` (stages finished in the last run) is updated in place: a stage whose
    output could not be moved is dropped so the pipeline rebuilds it."""
    from . import dense as dense_mod
    t0 = time.time()
    s, R, t = upd['delta']
    shift = _is_shift(upd['delta'])
    if not shift:
        # a tiny rotation/scale (e.g. from the GCP bundle adjustment) that moves no point of
        # the site by more than 1 cm: apply it as the shift of the site centre
        C = np.array([c['C'] for c in new_sfm['cams'].values()], float)
        ctr = C.mean(0)
        radius = 1.5 * float(np.max(np.linalg.norm(C[:, :2] - ctr[:2], axis=1))) + 20.0
        ang = np.arccos(np.clip((np.trace(R) - 1) / 2.0, -1, 1))
        if radius * (ang + abs(s - 1.0)) <= APPROX_SHIFT_M:
            t = s * (R @ ctr) + t - ctr
            upd = dict(upd, delta=(1.0, np.eye(3), t))
            s, R = 1.0, np.eye(3)
            shift = True
            log('GCP update: rotation/scale of the correction moves the site by under %.0f cm; applied as a shift'
                % (APPROX_SHIFT_M * 100))
    moved = float(np.linalg.norm(t)) if shift else None
    if shift:
        log('GCP update: the model moves by %.3f %.3f %.3f m (E N Up)' % tuple(t))
    else:
        log('GCP update: the model is rotated %.4f deg, scaled %.6f and moved by %.3f %.3f %.3f m'
            % (np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2.0, -1, 1))), s, *t))

    # depth maps follow the cameras (only a scale changes them)
    if 'dense' in done:
        try:
            if not dense_mod.rekey_depth(paths, P, old_sfm, new_sfm, scale=s):
                log('GCP update: depth maps on disk were not made for the last camera solution; they are rebuilt')
                done.discard('dense')
        except Exception as exc:  # noqa: BLE001
            warn('GCP update: depth maps could not be updated (%s); they are rebuilt' % exc)
            done.discard('dense')
    if 'dense' not in done:
        for st in ('fuse', 'dem', 'ortho', 'cloud', 'mesh', 'contours'):
            done.discard(st)
        return

    # cheap products always follow the new solution
    for st in ('cloud', 'contours'):
        done.discard(st)

    if shift and moved is not None and moved < NO_MOVE_M:
        log('GCP update: the correction did not change; products are kept')
        return

    if 'fuse' in done:
        try:
            _move_dense_cloud(paths, upd['delta'])
        except Exception as exc:  # noqa: BLE001
            warn('GCP update: dense cloud could not be moved (%s); it is rebuilt' % exc)
            done.discard('fuse')
    if 'fuse' not in done:
        for st in ('dem', 'ortho', 'cloud', 'mesh', 'contours'):
            done.discard(st)
        return

    if not shift:
        for st in ('dem', 'ortho'):
            done.discard(st)
        if 'mesh' in done:
            try:
                ref_old = upd.get('ref_old')
                if ref_old is None:
                    raise RuntimeError('the mesh frame of the last run is unknown')
                sR = s * R
                d_local = sR @ np.asarray(ref_old, float) + t - np.asarray(upd['ref_new'], float)
                _move_mesh(paths, d_local, upd['ref_new'], sR)
                log('GCP update: mesh and textured model moved')
            except Exception as exc:  # noqa: BLE001
                warn('GCP update: mesh could not be moved (%s); it is rebuilt' % exc)
                done.discard('mesh')
        log('GCP update: dense cloud moved; DSM/DTM and orthophoto are rebuilt from it')
        return

    if 'dem' in done:
        try:
            _shift_surfaces(paths, t)
            for k in ('dsm', 'dtm'):
                pth = os.path.join(paths.dem, k + '.tif')
                if os.path.exists(pth):
                    _shift_raster(pth, t, add_z=True)
            log('GCP update: DSM/DTM moved')
        except Exception as exc:  # noqa: BLE001
            warn('GCP update: DSM/DTM could not be moved (%s); they are rebuilt' % exc)
            for st in ('dem', 'ortho'):
                done.discard(st)
    if 'ortho' in done:
        try:
            tif = paths.pf('odm_orthophoto', 'odm_orthophoto.tif')
            if os.path.exists(tif):
                _shift_raster(tif, t, add_z=False)
                log('GCP update: orthophoto moved (its KMZ is rewritten)')
            else:
                done.discard('ortho')
        except Exception as exc:  # noqa: BLE001
            warn('GCP update: orthophoto could not be moved (%s); it is rebuilt' % exc)
            done.discard('ortho')
    if 'mesh' in done:
        try:
            ref_old = upd.get('ref_old')
            if ref_old is None:
                raise RuntimeError('the mesh frame of the last run is unknown')
            d_local = np.asarray(t, float) + np.asarray(ref_old, float) - np.asarray(upd['ref_new'], float)
            _move_mesh(paths, d_local, upd['ref_new'])
            log('GCP update: mesh and textured model moved')
        except Exception as exc:  # noqa: BLE001
            warn('GCP update: mesh could not be moved (%s); it is rebuilt' % exc)
            done.discard('mesh')
    log('GCP update: products moved in %.1f s' % (time.time() - t0))
