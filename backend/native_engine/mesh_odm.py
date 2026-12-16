# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""3D mesh the way the old Parallax3D (ODM) pipeline made it, for every preset:
1. Screened Poisson surface (PoissonRecon, octree depth 11, point weight 4,
   1 sample per node, --bType 2 --linearFit) on the dense point cloud,
2. cleaned and decimated with OpenMVS ReconstructMesh (--remove-spurious 20),
   to the old Parallax3D face budget per preset (opendm/delaunay_mesh.py),
3. textured from the photos with mvs-texturing (texrecon -d gmi -o gauss_clamping
   -t none, 8192 px pages), using undistorted copies of the photos.
Same binaries and settings as algo/3d/meshing.py + algo/3d/texturing.py.
The dense cloud has no normals, so they are estimated here (PCA of the 12 nearest
points, turned towards the nearest camera that saw the area)."""
import os
import sys
import time
import shutil
import subprocess
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import cv2

from .common import log, warn, read_json, imread_raw, imwrite, cpu_count, safe_replace, free_ram_gb
from .camera import make_cam, scaled, undistort_maps
from . import geo

# old Parallax3D face budget (opendm/delaunay_mesh.py): dense points per face, (min, max) faces
POINTS_PER_FACE = {'ultra': 3.0, 'high': 3.0, 'medium': 2.0, 'low': 4.5}
FACE_LIMITS = {'ultra': (3_000_000, 6_000_000), 'high': (3_000_000, 6_000_000),
               'medium': (1_500_000, 7_000_000), 'low': (600_000, 3_000_000)}
OCTREE_DEPTH = 11          # old --mesh-octree-depth default
POINT_WEIGHT = 4.0
SAMPLES = 1.0
MAX_TEXTURE_SIZE = 8 * 1024
BYTES_PER_POISSON_POINT = 250      # PoissonRecon input + octree, generous
MAX_POISSON_POINTS = 15_000_000


def face_target(quality, points):
    q = quality if quality in POINTS_PER_FACE else 'medium'
    lo, hi = FACE_LIMITS[q]
    return int(min(hi, max(lo, points / POINTS_PER_FACE[q]))) if points > 0 else lo


# ---------------------------------------------------------------------------
# binaries (SuperBuild, as the old pipeline used them)
# ---------------------------------------------------------------------------
def _bin_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    for d in (os.environ.get('PARALLAX3D_SUPERBUILD_BIN'),
              os.path.join(os.path.dirname(here), 'SuperBuild', 'install', 'bin')):
        if d and os.path.isdir(d):
            return d
    return None


def _exe(name):
    d = _bin_dir()
    for cand in ([os.path.join(d, name + '.exe'), os.path.join(d, name)] if d else []):
        if os.path.isfile(cand):
            return cand
    w = shutil.which(name)
    if w:
        return w
    raise RuntimeError('%s was not found (looked in %s). The 3D mesh needs the SuperBuild tools.' % (name, d))


def _run(cmd, label, cwd):
    env = dict(os.environ)
    d = _bin_dir()
    if d:
        env['PATH'] = d + os.pathsep + env.get('PATH', '')
    log('%s: %s' % (label, ' '.join('"%s"' % c if ' ' in c else c for c in cmd)))
    t = time.time()
    flags = 0x08000000 if sys.platform == 'win32' else 0      # CREATE_NO_WINDOW
    p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, errors='replace', creationflags=flags)
    tail = deque(maxlen=40)
    for line in p.stdout:
        for part in line.replace('\r', '\n').split('\n'):
            part = part.strip()
            if part:
                tail.append(part)
    code = p.wait()
    if code != 0:
        raise RuntimeError('%s failed (exit code %s): %s' % (label, code, ' | '.join(list(tail)[-6:])))
    log('%s finished (%.0fs)' % (label, time.time() - t))
    return list(tail)


# ---------------------------------------------------------------------------
# dense points with normals for PoissonRecon
# ---------------------------------------------------------------------------
def _points_with_normals(paths, sfm, frame, threads, divider=1):
    from scipy.spatial import cKDTree
    d = np.load(os.path.join(paths.work, 'dense_cloud.npz'))
    xyz, origin = d['xyz'], np.asarray(d['origin'], float)
    n_all = len(xyz)
    budget = int(max(1e6, (free_ram_gb() - 1.5) * 1e9 / BYTES_PER_POISSON_POINT))
    keep = min(n_all, MAX_POISSON_POINTS, budget)
    if divider > 1:
        # Processing options > sample density divider: fewer dense points for the surface
        keep = min(keep, max(1000, n_all // int(divider)))
    if keep < n_all:
        idx = np.sort(np.random.default_rng(0).choice(n_all, keep, replace=False))
        xyz = xyz[idx]
    L = frame.to_local(xyz.astype(np.float64) + origin)
    del xyz
    cams = np.array([frame.to_local(np.asarray(c['C'], float)[None])[0] for c in sfm['cams'].values()])
    tree = cKDTree(L)
    ctree = cKDTree(cams)
    N = np.empty(L.shape, np.float32)
    CH = 500_000
    for s0 in range(0, len(L), CH):
        q = L[s0:s0 + CH]
        _, nb = tree.query(q, k=12, workers=threads)
        P = L[nb]
        P -= P.mean(1, keepdims=True)
        cov = np.einsum('mki,mkj->mij', P, P)
        _, vec = np.linalg.eigh(cov)
        nrm = vec[:, :, 0]
        _, ci = ctree.query(q, k=1, workers=threads)
        flip = np.einsum('ij,ij->i', nrm, cams[ci] - q) < 0
        nrm[flip] *= -1
        N[s0:s0 + CH] = nrm
    del tree
    log('Building 3D mesh: %d of %d dense points with normals for the Poisson surface' % (len(L), n_all))
    return L.astype(np.float32), N, n_all


def _write_ply_normals(path, L, N):
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('nx', '<f4'), ('ny', '<f4'), ('nz', '<f4')])
    a = np.empty(len(L), dt)
    a['x'], a['y'], a['z'] = L[:, 0], L[:, 1], L[:, 2]
    a['nx'], a['ny'], a['nz'] = N[:, 0], N[:, 1], N[:, 2]
    with open(path, 'wb') as fh:
        fh.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\n'
                  'property float z\nproperty float nx\nproperty float ny\nproperty float nz\nend_header\n' % len(L)).encode())
        a.tofile(fh)


# ---------------------------------------------------------------------------
# undistorted photos + NVM (what OpenSfM's undistort step gave texrecon before)
# ---------------------------------------------------------------------------
def _quat(R):
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def _undistort_one(args):
    src, dst, cam, W, H = args
    if os.path.exists(dst):
        return dst
    img = imread_raw(src)
    if img.shape[1] != W or img.shape[0] != H:
        img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
    K = cam['K']
    f = 0.5 * (K[0, 0] + K[1, 1])
    Kn = np.array([[f, 0, (W - 1) / 2.0], [0, f, (H - 1) / 2.0], [0, 0, 1]])
    m1, m2 = undistort_maps(cam, Kn, (W, H))
    out = cv2.remap(img, m1, m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    imwrite(dst + '.tmp.jpg', out, 95)
    os.replace(dst + '.tmp.jpg', dst)
    return dst


def _undistorted_nvm(paths, P, sfm, frame, threads):
    size = P.get('ortho_src_size')
    img_dir = paths.w('mesh_images_%s' % (size or 'full'), '.keep')
    img_dir = os.path.dirname(img_dir)
    jobs, lines = [], []
    for n, c in sorted(sfm['cams'].items()):
        fw, fh = sfm['full_size'][n]
        s = min(1.0, float(size) / max(fw, fh)) if size else 1.0
        W, H = int(round(fw * s)), int(round(fh * s))
        cam = scaled(make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model')), W, H)
        name = os.path.splitext(n)[0] + '.jpg'
        jobs.append((os.path.join(paths.images, n), os.path.join(img_dir, name), cam, W, H))
        Rl = frame.rot_to_local(cam['R'])
        Cl = frame.to_local(np.asarray(cam['C'], float)[None])[0]
        f = 0.5 * (cam['K'][0, 0] + cam['K'][1, 1])
        q = _quat(Rl)
        lines.append('%s %.6f %.12f %.12f %.12f %.12f %.6f %.6f %.6f 0 0'
                     % (name, f, q[0], q[1], q[2], q[3], Cl[0], Cl[1], Cl[2]))
    t = time.time()
    with ThreadPoolExecutor(max(1, threads)) as ex:
        list(ex.map(_undistort_one, jobs))
    log('Texturing model: %d undistorted photos at %s px (%.0fs)' % (len(jobs), size or 'full', time.time() - t))
    nvm = os.path.join(img_dir, 'reconstruction.nvm')
    with open(nvm, 'w', encoding='utf-8') as fh:
        fh.write('NVM_V3\n\n%d\n' % len(lines))
        fh.write('\n'.join(lines) + '\n\n0\n')
    return nvm


# ---------------------------------------------------------------------------
def run(paths, P, sfm, ortho_tif=None):
    t0 = time.time()
    threads = cpu_count()
    fr = read_json(os.path.join(paths.work, 'frame.json'))
    frame = geo.export_frame(sfm['work_crs'], fr)
    os.makedirs(paths.meshing, exist_ok=True)
    poisson, rmesh, texrecon = _exe('PoissonRecon'), _exe('ReconstructMesh'), _exe('texrecon')

    # 1 Poisson surface
    L, N, n_dense = _points_with_normals(paths, sfm, frame, threads, int(P.get('mesh_density_divider') or 1))
    octree = int(P.get('mesh_octree') or OCTREE_DEPTH)
    tex_size = int(P.get('texture_size') or MAX_TEXTURE_SIZE)
    if {'mesh_octree', 'mesh_face_scale', 'mesh_faces', 'texture_size', 'texture_color_balance',
        'mesh_density_divider'} & set(P.get('_options', ())):
        log('Processing options: mesh octree depth %d, texture pages %d px%s%s'
            % (octree, tex_size, ', colour balancing off' if P.get('texture_color_balance') is False else '',
               (', 1/%d of the dense points' % int(P['mesh_density_divider'])) if P.get('mesh_density_divider') else ''))
    pts_ply = os.path.join(paths.work, 'mesh_poisson_points.ply')
    _write_ply_normals(pts_ply, L, N)
    del L, N
    dirty = paths.pw('odm_meshing', 'odm_mesh.dirty.ply')
    mesh_ply = paths.pw('odm_meshing', 'odm_mesh.ply')
    for f in (dirty, mesh_ply):
        if os.path.exists(f):
            os.remove(f)
    th = max(1, threads - 1)       # old pipeline: PoissonRecon can stall with --threads == all cores
    while True:
        try:
            _run([poisson, '--in', pts_ply, '--out', dirty, '--depth', str(octree),
                  '--pointWeight', str(POINT_WEIGHT), '--samplesPerNode', str(SAMPLES),
                  '--threads', str(th), '--bType', '2', '--linearFit'], 'Building 3D mesh: Poisson surface', paths.work)
        except RuntimeError as exc:
            warn(str(exc))
        if os.path.isfile(dirty):
            break
        th //= 2
        if th < 1:
            raise RuntimeError('PoissonRecon wrote no mesh')
        warn('PoissonRecon failed; retrying with %d threads' % th)
    try:
        os.remove(pts_ply)
    except OSError:
        pass

    # 2 clean + decimate (ReconstructMesh, as before)
    faces = face_target(P['name'], n_dense)
    if P.get('mesh_faces'):
        faces = max(10000, int(P['mesh_faces']))
    elif P.get('mesh_face_scale'):
        faces = max(10000, int(faces * float(P['mesh_face_scale'])))
    _run([rmesh, '-i', dirty, '-o', mesh_ply, '--archive-type', '3', '--remove-spikes', '0',
          '--remove-spurious', '20', '--smooth', '0', '--target-face-num', str(faces), '-v', '0'],
         'Building 3D mesh: cleaning and decimating to %d triangles' % faces, paths.work)
    if not os.path.isfile(mesh_ply):
        raise RuntimeError('ReconstructMesh wrote no mesh')
    try:
        os.remove(dirty)
    except OSError:
        pass

    t_mesh = time.time() - t0
    # 3 texture from the photos (mvs-texturing)
    t_tex = time.time()
    nvm = _undistorted_nvm(paths, P, sfm, frame, threads)
    tex_dir = paths.texturing
    if os.path.isdir(tex_dir):
        shutil.rmtree(tex_dir, ignore_errors=True)
    os.makedirs(tex_dir, exist_ok=True)
    _run([texrecon, nvm, mesh_ply, os.path.join(tex_dir, 'parallax3d_textured_model_geo'),
          '-d', 'gmi', '-o', 'gauss_clamping', '-t', 'none', '--no_intermediate_results',
          '--num_threads=%d' % threads, '--max_texture_size=%d' % tex_size]
         + (['--skip_global_seam_leveling'] if P.get('texture_color_balance') is False else []),
         'Texturing model: mvs-texturing', tex_dir)
    obj = os.path.join(tex_dir, 'parallax3d_textured_model_geo.obj')
    if not os.path.isfile(obj):
        raise RuntimeError('texrecon wrote no textured model')
    shutil.rmtree(os.path.join(tex_dir, 'tmp'), ignore_errors=True)
    try:
        from .common import write_json
        write_json(os.path.join(paths.work, 'mesh_times.json'),
                   dict(odm_meshing=t_mesh, mvs_texturing=time.time() - t_tex, faces=faces))
    except Exception:  # noqa: BLE001
        pass
    with open(os.path.join(tex_dir, 'offset.txt'), 'w') as fh:
        fh.write('%.3f %.3f %.3f\n' % tuple(frame.ref))
    log('Textured model written (Poisson + mvs-texturing, %d target triangles): %s (%.1f min)'
        % (faces, obj, (time.time() - t0) / 60))
    return frame.ref
