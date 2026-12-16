# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""T6.7 (30 Nov 2026): COLMAP PatchMatch stereo as a second dense-matching engine.

PatchMatch checks every pixel in several photos at once and estimates the surface slope
(normal), so sloped roofs, walls and edges come out better than with pair-wise SGBM.
It needs an NVIDIA GPU (CUDA) and the COLMAP CUDA build that ships in
SuperBuild/install/colmap_cuda.

Only the depth maps come from COLMAP. They are written in the same format as the SGBM
ones (depth/<photo>.npy, depth along the camera axis, NaN = no depth, on the working
photo's own pixel grid), so fusion, DSM, orthophoto and mesh are unchanged.

Engine choice (Processing option `dense_engine` or env PARALLAX3D_DENSE_ENGINE):
  auto   (default) SGBM (GPU SGM on NVIDIA). T12.23 (30 Nov 2026, GPU PC V2R, 68 photos, RTX 2000 Ada):
         COLMAP took ~23 s/photo photometric + ~32 s/photo geometric (~63 min) vs ~8 min for SGBM,
         so COLMAP is no longer picked automatically
  colmap COLMAP if it can run (NVIDIA + COLMAP CUDA build + memory), else SGBM
  sgm    SGBM
Any photo COLMAP leaves without a depth map is matched with SGBM afterwards."""
import os
import re
import shutil
import subprocess
import time

import numpy as np
import cv2

from .common import log, warn, imread_raw, imwrite
from .camera import undistort_maps, undistort_px, is_fisheye

MIN_GPU_MB = 4000          # free GPU memory needed for 3000 px photos with ~10 source photos
MIN_RAM_GB = 8.0
MAX_SOURCES = 10           # source photos per reference photo given to PatchMatch
TRACK_POINTS = 40000       # tie points written to the model (COLMAP uses them for the depth range)


def colmap_exe():
    p = os.environ.get('PARALLAX3D_COLMAP', '').strip()
    if p and os.path.isfile(p):
        return p
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))      # backend/
    for c in (os.path.join(here, 'SuperBuild', 'install', 'colmap_cuda', 'bin', 'colmap.exe'),
              os.path.join(here, 'SuperBuild', 'install', 'colmap_cuda', 'bin', 'colmap')):
        if os.path.isfile(c):
            return c
    return shutil.which('colmap')


def _free_ram_gb():
    try:
        import psutil
        return psutil.virtual_memory().available / 2.0 ** 30
    except Exception:
        return None


def choose(P, size, cams):
    """('colmap' | 'sgm', reason text for the log)"""
    want = (os.environ.get('PARALLAX3D_DENSE_ENGINE') or P.get('dense_engine') or 'auto').strip().lower()
    if want in ('sgm', 'sgbm', 'cpu'):
        return 'sgm', 'semi-global matching (SGBM) selected'
    if want != 'colmap':
        return 'sgm', 'semi-global matching (SGBM); COLMAP PatchMatch only when chosen (dense_engine = colmap)'
    mode = (os.environ.get('PARALLAX3D_GENERAL_ENGINE_MODE') or 'auto').strip().lower()
    if mode == 'cpu':
        return 'sgm', 'compute mode CPU: semi-global matching (SGBM)'
    if any(is_fisheye(c) for c in cams.values()):
        return 'sgm', 'fisheye lens: semi-global matching (SGBM)'
    exe = colmap_exe()
    if not exe:
        return 'sgm', 'COLMAP CUDA build not found: semi-global matching (SGBM)'
    try:
        from .gpu_sgm import nvidia_gpu
        gpu = nvidia_gpu()
    except Exception:
        gpu = None
    if gpu is None:
        return 'sgm', 'no NVIDIA GPU: semi-global matching (SGBM)'
    name, free_mb = gpu
    side = max(max(s) for s in size.values())
    need = MIN_GPU_MB * max(1.0, (side / 3000.0) ** 2)
    if free_mb < need:
        return 'sgm', '%s has %.0f MB free, PatchMatch needs ~%.0f MB: semi-global matching (SGBM)' % (name, free_mb, need)
    ram = _free_ram_gb()
    if ram is not None and ram < MIN_RAM_GB:
        return 'sgm', 'only %.1f GB RAM free: semi-global matching (SGBM)' % ram
    return 'colmap', 'COLMAP PatchMatch on %s (%.0f MB free%s)' % (
        name, free_mb, ', %.0f GB RAM free' % ram if ram is not None else '')


def _qvec(R):
    """rotation matrix -> COLMAP quaternion (w, x, y, z)"""
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q) * (1 if q[0] >= 0 else -1)


def _pin_K(c):
    """pinhole matrix of the undistorted photo: same focal and centre, same size"""
    K = np.asarray(c['K'], float).copy()
    K[0, 1] = 0.0
    return K


def write_workspace(ws, names, cams, image_path, sources, SP):
    """COLMAP dense workspace: undistorted photos, PINHOLE model (text), patch-match.cfg"""
    for d in ('images', 'sparse', 'stereo', os.path.join('stereo', 'depth_maps'),
              os.path.join('stereo', 'normal_maps'), os.path.join('stereo', 'consistency_graphs')):
        os.makedirs(os.path.join(ws, d), exist_ok=True)
    from concurrent.futures import ThreadPoolExecutor

    def undist(n):
        dst = os.path.join(ws, 'images', n)
        if os.path.exists(dst):
            return
        c = cams[n]
        img = imread_raw(image_path[n])
        if img.shape[1] != c['w'] or img.shape[0] != c['h']:
            img = cv2.resize(img, (c['w'], c['h']), interpolation=cv2.INTER_AREA)
        mx, my = undistort_maps(c, _pin_K(c), (c['w'], c['h']))
        out = cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        tmp = dst + '.tmp' + os.path.splitext(n)[1]
        imwrite(tmp, out, 95)
        os.replace(tmp, dst)
    with ThreadPoolExecutor(max(1, min(8, os.cpu_count() or 1))) as ex:
        list(ex.map(undist, names))
    # tie points (subsampled) projected into every photo: COLMAP takes each photo's depth range from them
    rng = np.random.default_rng(0)
    pts = SP if len(SP) <= TRACK_POINTS else SP[rng.choice(len(SP), TRACK_POINTS, replace=False)]
    ids = {n: i + 1 for i, n in enumerate(names)}
    obs2d = {n: [] for n in names}
    tracks = [[] for _ in range(len(pts))]
    for n in names:
        c = cams[n]
        Xc = (pts - c['C']) @ c['R'].T
        z = Xc[:, 2]
        K = _pin_K(c)
        with np.errstate(divide='ignore', invalid='ignore'):
            u = K[0, 0] * Xc[:, 0] / z + K[0, 2]
            v = K[1, 1] * Xc[:, 1] / z + K[1, 2]
        ok = np.nonzero((z > 0) & (u >= 0) & (v >= 0) & (u <= c['w'] - 1) & (v <= c['h'] - 1))[0]
        for j in ok:
            tracks[j].append((ids[n], len(obs2d[n])))
            obs2d[n].append((u[j] + 0.5, v[j] + 0.5, j + 1))     # COLMAP pixel centres are at +0.5
    sp = os.path.join(ws, 'sparse')
    with open(os.path.join(sp, 'cameras.txt'), 'w') as f:
        for n in names:
            c = cams[n]; K = _pin_K(c)
            f.write('%d PINHOLE %d %d %.10f %.10f %.10f %.10f\n' % (ids[n], c['w'], c['h'], K[0, 0], K[1, 1],
                                                                    K[0, 2] + 0.5, K[1, 2] + 0.5))
    with open(os.path.join(sp, 'images.txt'), 'w') as f:
        for n in names:
            c = cams[n]
            q = _qvec(c['R']); t = -c['R'] @ c['C']
            f.write('%d %.12f %.12f %.12f %.12f %.9f %.9f %.9f %d %s\n' % (ids[n], q[0], q[1], q[2], q[3],
                                                                         t[0], t[1], t[2], ids[n], n))
            f.write(' '.join('%.3f %.3f %d' % (o[0], o[1], o[2] if len(tracks[o[2] - 1]) >= 2 else -1)
                             for o in obs2d[n]) + '\n')
    with open(os.path.join(sp, 'points3D.txt'), 'w') as f:
        for j, X in enumerate(pts):
            if len(tracks[j]) < 2:
                continue
            f.write('%d %.6f %.6f %.6f 128 128 128 0.5 %s\n' % (j + 1, X[0], X[1], X[2],
                                                               ' '.join('%d %d' % t for t in tracks[j])))
    with open(os.path.join(ws, 'stereo', 'patch-match.cfg'), 'w') as f:
        for n in names:
            f.write(n + '\n' + ', '.join(sources[n]) + '\n')


def read_colmap_array(path):
    """COLMAP .bin depth/normal map -> (H, W) or (H, W, C) float32"""
    with open(path, 'rb') as fh:
        head = b''
        amp = 0
        while amp < 3:
            ch = fh.read(1)
            if not ch:
                raise ValueError('bad COLMAP array header: %s' % path)
            head += ch
            if ch == b'&':
                amp += 1
        w, h, ch_ = [int(v) for v in head.decode('ascii').strip('&').split('&')]
        data = np.fromfile(fh, np.float32)
    data = data.reshape((w, h, ch_), order='F')
    return np.transpose(data, (1, 0, 2)).squeeze()


def to_our_grid(c, Dp):
    """COLMAP depth map of the undistorted photo -> depth map on the working photo's own pixels"""
    H, W = c['h'], c['w']
    vv, uu = np.mgrid[0:H, 0:W]
    nrm = undistort_px(c, np.stack([uu.ravel(), vv.ravel()], -1).astype(np.float64))
    K = _pin_K(c)
    up = np.round(K[0, 0] * nrm[:, 0] + K[0, 2]).astype(np.int64)
    vp = np.round(K[1, 1] * nrm[:, 1] + K[1, 2]).astype(np.int64)
    ok = (up >= 0) & (vp >= 0) & (up < Dp.shape[1]) & (vp < Dp.shape[0])
    out = np.full(H * W, np.nan, np.float32)
    d = Dp[vp[ok], up[ok]]
    out[np.nonzero(ok)[0]] = np.where(d > 0, d, np.nan)
    return out.reshape(H, W)


def run(work, names, cams, size, image_path, nbrs, edge, SP, depth_dir):
    """depth maps for as many photos as COLMAP manages; returns the number written"""
    exe = colmap_exe()
    ws = os.path.join(work, 'colmap_mvs')
    # sources: the SGBM partners first (they are chosen for coverage), then the nearest photos
    sources = {}
    for n in names:
        s = list(dict.fromkeys(list(nbrs.get(n, [])) + list((edge or {}).get(n, []))))
        if len(s) < MAX_SOURCES:
            near = sorted((float(np.linalg.norm(cams[m]['C'] - cams[n]['C'])), m) for m in names if m != n)
            for _, m in near:
                if len(s) >= MAX_SOURCES:
                    break
                if m not in s:
                    s.append(m)
        sources[n] = s[:max(MAX_SOURCES, len(nbrs.get(n, [])))]
    t0 = time.time()
    write_workspace(ws, names, cams, image_path, sources, SP)
    log('COLMAP PatchMatch: workspace ready (%d undistorted photos, %d source photos each) in %.1f min'
        % (len(names), MAX_SOURCES, (time.time() - t0) / 60))
    side = max(max(s) for s in size.values())
    ram = _free_ram_gb()
    cache_gb = int(max(4, min(32, (ram or 16) * 0.5)))
    cmd = [exe, 'patch_match_stereo', '--workspace_path', ws, '--workspace_format', 'COLMAP',
           '--PatchMatchStereo.max_image_size', str(int(side)),
           '--PatchMatchStereo.geom_consistency', 'true',
           '--PatchMatchStereo.filter', 'true',
           '--PatchMatchStereo.cache_size', str(cache_gb)]
    env = dict(os.environ)
    bindir = os.path.dirname(exe)
    env['PATH'] = bindir + os.pathsep + env.get('PATH', '')
    plug = os.path.join(os.path.dirname(bindir), 'plugins')
    if os.path.isdir(plug):
        env['QT_PLUGIN_PATH'] = plug
    flags = 0x08000000 if os.name == 'nt' else 0          # CREATE_NO_WINDOW
    log('COLMAP PatchMatch: matching %d photos at %d px (2 passes: photometric, then geometric check)'
        % (len(names), side))
    t1 = time.time()
    pat = re.compile(r'Processing view (\d+) / (\d+)')
    passno, lastv, tail = 1, 0, []
    try:
        pr = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env, cwd=ws,
                              creationflags=flags, text=True, errors='replace')
        for line in pr.stdout:
            line = line.rstrip()
            tail = (tail + [line])[-15:]
            m = pat.search(line)
            if m:
                v, tot = int(m.group(1)), int(m.group(2))
                if v < lastv:
                    passno += 1
                lastv = v
                if v % 5 == 0 or v == tot:
                    log('densify point cloud: COLMAP pass %d/2, %d/%d photos (%.1f min)'
                        % (passno, v, tot, (time.time() - t1) / 60))
        rc = pr.wait()
    except OSError as e:
        warn('COLMAP PatchMatch could not start (%s)' % e)
        return 0
    if rc != 0:
        warn('COLMAP PatchMatch stopped with code %s; last lines: %s' % (rc, ' | '.join(tail[-5:])))
    log('COLMAP PatchMatch finished in %.1f min' % ((time.time() - t1) / 60))
    n_ok = 0
    for n in names:
        out = os.path.join(depth_dir, n + '.npy')
        if os.path.exists(out):
            n_ok += 1
            continue
        src = None
        for kind in ('geometric', 'photometric'):
            p = os.path.join(ws, 'stereo', 'depth_maps', '%s.%s.bin' % (n, kind))
            if os.path.exists(p):
                src = p
                break
        if src is None or not src.endswith('geometric.bin'):
            continue                                  # SGBM does this photo (photometric-only maps are unfiltered)
        try:
            D = to_our_grid(cams[n], read_colmap_array(src))
        except Exception as e:
            warn('COLMAP depth map of %s unreadable (%s)' % (n, e))
            continue
        tmp = out + '.tmp.npy'
        np.save(tmp, D)
        os.replace(tmp, out)
        n_ok += 1
    return n_ok
