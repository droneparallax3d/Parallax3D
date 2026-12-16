# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Shared helpers for the Parallax3D native engine (logging, presets, paths, images)."""
import json
import math
import os
import sys
import time

import numpy as np

# ---------------------------------------------------------------------------
# logging: the Parallax3D UI follows progress through these exact phrases
# ---------------------------------------------------------------------------
_T0 = time.time()


def log(msg, level='INFO'):
    sys.stdout.write('[%s]    %s\n' % (level, msg))
    sys.stdout.flush()


def warn(msg):
    log(msg, 'WARNING')


def error(msg):
    log(msg, 'ERROR')


class Stage:
    """'Running <name> stage' ... 'Finished <name> stage' around a block, with timing."""

    def __init__(self, name, *ui_lines):
        # 1 Dec 2026: the log shows Parallax3D stage names ('dem', not 'odm_dem'); the screens map them back
        self.name = name[4:] if name.startswith('odm_') else name
        self.ui_lines = ui_lines

    def __enter__(self):
        self.t = time.time()
        log('Running %s stage' % self.name)
        for line in self.ui_lines:
            log(line)
        return self

    def __exit__(self, et, ev, tb):
        if et is None:
            log('Finished %s stage (%.1fs)' % (self.name, time.time() - self.t))
        return False


# ---------------------------------------------------------------------------
# quality presets
#   size values are the long side of the working images in pixels
#   (None = the original photo resolution)
#   dense_half_fill: where full-resolution stereo fails (tree canopy, weak texture),
#   fill that photo pair from a half-resolution stereo pass
# ---------------------------------------------------------------------------
# 1 Dec 2026: preset values edited by the user in the presets sheet (Low/Balanced keypoints, DSM, ortho 1 x GSD,
# mesh faces, texel; Ultra keypoint photo size 3500 px, 80,000 keypoints); Low/Balanced ortho from full-size photos
# so 1 x GSD has real detail
# 1 Dec 2026: Low and Balanced also keep two-photo tie points (sfm_two_view_points, as High / Ultra)
# 8 Dec 2026: every preset uses High's stereo-partner rule (npair=5 partners per photo + dense_edge_pairs=2 extra partners at block edges); was Low 4 / Ultra 6, edge pairs only High / Ultra
# 3 Dec 2026: Low and Balanced also cut the survey to one convex outline (convex_outline, as High / Ultra): a Low run
# (cadastre2) kept the ragged, sparse edge fringe that the High run (V2K) of the same photos had cut off
PRESETS = {
    'low': dict(label='Low', camera_db_prior=True, sfm_two_view_points=True, convex_outline=True, sfm_size=1600, sfm_features=20000, dense_size=1500, npair=5, dense_edge_pairs=2,
                rel_tol=0.004, support=1, vox=0.06, dsm_res=0.07, surf_res=0.15,
                ortho_factor=1.0, ortho_src_size=None, mesh_res=0.25, mesh_faces=1_000_000,
                texel=0.035, fill_step=0.08, dense_half_fill=False),
    'medium': dict(label='Balanced', camera_db_prior=True, sfm_two_view_points=True, convex_outline=True, sfm_size=2000, sfm_features=30000, dense_size=2000, npair=5, dense_edge_pairs=2,
                   rel_tol=0.003, support=1, vox=0.04, dsm_res=0.06, surf_res=0.10,
                   ortho_factor=1.0, ortho_src_size=None, mesh_res=0.15, mesh_faces=2_000_000,
                   texel=0.03, fill_step=0.06, dense_half_fill=True),
    # High / Ultra SfM: 3000 px working photos, up to 65,000 SIFT keypoints per photo, camera
    # start values from the camera database. Demo_3D, Village 100 photos (measured, not estimated):
    # keypoints/photo 11,677 -> 72,993 (reference software 63,415), matched keypoints 5,393 -> 24,879 (reference software 23,388),
    # 3D points 71,359 -> 335,214, full-res reprojection 1.43 -> 0.72 px; SfM time about 4x.
    # sfm_two_view_points (23 Nov 2026, Village measured on the solved High cameras): second triangulation
    # keeps two-photo tie points -> 354,636 -> 761,701 tie points (reference software 862,528), observations
    # 1.77 M -> 2.59 M (reference software 2.33 M), cameras unchanged, 3+ photo reprojection 0.826 -> 0.837 px, +40 s.
    # Dense steps keep using only the 3+ photo points (common.sparse_xyz_for_geometry).
    # sfm_brown_refine (24 Nov 2026, Village, confirmed on the user's PC): Brown lens k1 k2 k3 p1 p2 + remove
    # observations > 2 px / > 1 px with a bundle adjustment after each -> 3+ point error 0.836 -> 0.578 px
    # full-res, GPS RMS 0.130 / 0.032 -> 0.079 / 0.027 m, about 4 min. Needs pyceres; without it one more
    # global adjustment with the OPENCV lens (GPS 0.119 / 0.030 m).
    # sfm_keypoint_refine (25 Nov 2026, test T3.4, Cadastre + Village on the same cameras, fresh errors): each tie
    # point's 11x11 patch aligned to sub-pixel across its photos, then adjustment -> 3+ point error full-res
    # Cadastre 0.475 -> 0.396 px, Village 0.573 -> 0.484 px, tie points -0.2 %, Village PPK GPS fit unchanged.
    # sfm_lens_centre (25 Nov 2026, test T4.2): principal point freed after the keypoint refinement, kept only if the
    # error drops >= 5 % and the photo-GPS fit is not worse -> Building 0.445 -> 0.375 px, Cadastre 0.393 -> 0.355 px,
    # focal within 0.1 / 0.4 % of reference software; Village (flat, straight down) is left unchanged by the GPS check.
    # sfm_gps_prior (25 Nov 2026, tests 5a/5b): photo GPS inside the bundle adjustment as a robust prior, sigma from
    # the GPS scatter -> Village (PPK) 3+ point error 0.484 -> 0.423 px, GPS fit 8.0/2.9 -> 7.7/2.7 cm; phone GPS unchanged.
    'high': dict(label='High', sfm_size=3000, sfm_features=65000, camera_db_prior=True, sfm_two_view_points=True,
                 sfm_brown_refine=True, sfm_keypoint_refine=True, sfm_gps_delay=True, sfm_gps_prior=True, sfm_lens_centre=True, dense_size=3000, npair=5,
                 rel_tol=0.003, support=2, vox=0.025, dsm_res=0.05, surf_res=0.10,
                 ortho_factor=1.0, ortho_src_size=None, mesh_res=0.10, mesh_faces=3_000_000,
                 texel=0.025, fill_step=0.04, dense_half_fill=True, fuse_average=True, convex_outline=True, sfm_fast_mapper=True, dense_edge_pairs=2,
                 dense_density='optimal'),
    'ultra': dict(label='Ultra High', sfm_size=3500, sfm_features=80000, camera_db_prior=True, sfm_two_view_points=True,
                  sfm_brown_refine=True, sfm_keypoint_refine=True, sfm_gps_delay=True, sfm_gps_prior=True, sfm_lens_centre=True, dense_size=None, npair=5,
                  rel_tol=0.0025, support=2, vox=0.015, dsm_res=0.04, surf_res=0.08,
                  ortho_factor=1.0, ortho_src_size=None, mesh_res=0.10, mesh_faces=6_000_000,
                  texel=0.02, fill_step=0.025, dense_half_fill=True, fuse_average=True, convex_outline=True, sfm_fast_mapper=True, dense_edge_pairs=2,
                  dense_density='optimal'),
}


def preset(name):
    q = (name or 'medium').strip().lower().replace('_', '-')
    q = {'ultra-high': 'ultra', 'balanced': 'medium', 'lowest': 'low'}.get(q, q)
    if q not in PRESETS:
        q = 'medium'
    p = dict(PRESETS[q])
    p['name'] = q
    return p


# ---------------------------------------------------------------------------
# Processing options (the Processing options screen, via --options-file).
# Only options the user changed reach the engine; an empty dict = the preset as is.
# Each key belongs to the stage that uses it, so a change rebuilds that stage and
# the stages built from it, and nothing earlier.
# ---------------------------------------------------------------------------
OPTION_STAGE = {
    'sfm_scale': 'sfm', 'sfm_features': 'sfm', 'pair_mode': 'sfm', 'pair_use_time': 'sfm',
    'pair_time_neighbours': 'sfm', 'pair_use_geo': 'sfm', 'pair_use_distance': 'sfm',
    'pair_rel_distance': 'sfm', 'pair_similarity': 'sfm', 'pair_multicam_time': 'sfm', 'pair_gps_k': 'sfm',
    'sfm_two_view_points': 'sfm', 'sfm_brown_refine': 'sfm', 'sfm_keypoint_refine': 'sfm', 'sfm_lens_centre': 'sfm', 'sfm_gps_prior': 'sfm', 'sfm_gps_delay': 'sfm', 'sfm_fast_mapper': 'sfm',
    'mapper_relaxed': 'sfm', 'refine_focal': 'sfm', 'refine_extra': 'sfm', 'lens_model': 'sfm', 'height_check': 'sfm', 'auto_retry': 'sfm',
    'dense_scale': 'dense', 'dense_half_fill': 'dense', 'sgm_block': 'dense', 'dense_engine': 'dense',
    'vox_scale': 'fuse', 'support': 'fuse', 'depth_limit': 'fuse', 'dense_density': 'fuse',
    'dsm_res_abs': 'dem', 'dsm_gsd_mult': 'dem', 'dsm_despike': 'dem', 'dsm_smooth': 'dem',
    'dsm_method': 'dem', 'dtm_gsd_mult': 'dem',
    'ortho_factor': 'ortho', 'ortho_res_abs': 'ortho',
    'mesh_octree': 'mesh', 'mesh_face_scale': 'mesh', 'mesh_faces': 'mesh', 'texture_size': 'mesh',
    'texture_color_balance': 'mesh', 'mesh_density_divider': 'mesh',
    'contour_interval': 'contours', 'contour_res_m': 'contours', 'contour_min_vertices': 'contours',
}
# what has to be rebuilt when a stage's options change (the stage and everything made from it)
OPTION_REBUILDS = {
    'sfm': ('sfm', 'dense', 'fuse', 'dem', 'ortho', 'cloud', 'mesh', 'contours'),
    'dense': ('dense', 'fuse', 'dem', 'ortho', 'cloud', 'mesh', 'contours'),
    'fuse': ('fuse', 'dem', 'ortho', 'cloud', 'mesh', 'contours'),
    'dem': ('dem', 'ortho', 'cloud', 'contours'),
    'ortho': ('ortho', 'cloud'),
    'mesh': ('mesh',),
    'contours': ('contours',),
}


def apply_options(P, opts):
    """Preset P with the user's processing options laid over it (a new dict)."""
    P = dict(P)
    for k, v in (opts or {}).items():
        if k == 'vox_scale':
            P['vox'] = P['vox'] * float(v)
        P[k] = v
    P['_options'] = sorted(opts or {})
    return P


def stages_to_rebuild(old_opts, new_opts):
    """Stages whose options differ between the last run and this one."""
    old_opts, new_opts = old_opts or {}, new_opts or {}
    out = set()
    for k in set(old_opts) | set(new_opts):
        st = OPTION_STAGE.get(k)
        if st and old_opts.get(k) != new_opts.get(k):
            out.update(OPTION_REBUILDS[st])
    return out


def stage_options(opts):
    """The options that change a product (exports and run controls left out)."""
    return {k: v for k, v in (opts or {}).items() if k in OPTION_STAGE}


# ---------------------------------------------------------------------------
# project layout (ODM-compatible output folders so the Parallax3D UI finds them)
# ---------------------------------------------------------------------------
class Paths:
    def __init__(self, project_path, dataset):
        self.root = os.path.join(project_path, dataset)
        try:
            from opendm import project_images   # All_Geotagged_Images/, Images/ or old images/
            self.images = project_images.images_dir(self.root)
        except ImportError:
            self.images = os.path.join(self.root, 'images')
        # Where each folder really is depends on the project (opendm/layout_paths.py):
        # new projects: the four step folders + stored_data; older projects: native/, odm_* ...
        from opendm import layout_paths as LP
        self.new_layout = LP.is_new(self.root)
        self.work = LP.path(self.root, 'native')
        self.opensfm = LP.path(self.root, 'opensfm')
        self.filterpoints = LP.path(self.root, 'odm_filterpoints')
        self.georef = LP.path(self.root, 'odm_georeferencing')
        self.dem = LP.path(self.root, 'odm_dem')
        self.ortho = LP.path(self.root, 'odm_orthophoto')
        self.meshing = LP.path(self.root, 'odm_meshing')
        self.texturing = LP.path(self.root, 'odm_texturing')
        self.report = LP.path(self.root, 'odm_report')
        self.products = os.path.join(self.root, 'parallax3d_products')

    def photo_names(self):
        """The project's photos: every image in its photo folder, or only the kept ones when the
        photos stay in the user's own folder (opendm/project_images.py)."""
        from opendm import project_images
        names = list_images(self.images)
        allow = project_images.allowed_names(self.root)
        return [n for n in names if n in allow] if allow else names

    def photo_signature(self):
        """Photo list that decides whether a finished run is still valid: exactly what it always was
        (every file in the photo folder) unless only some photos of the user's own folder are kept."""
        from opendm import project_images
        if project_images.allowed_names(self.root):
            return sorted(self.photo_names())
        return sorted(os.listdir(self.images))

    # file-level paths: name the file the old way, get the real place (and for pw the folder is made)
    def p(self, *rel):
        from opendm import layout_paths as LP
        return LP.path(self.root, *rel)

    def pw(self, *rel):
        from opendm import layout_paths as LP
        return LP.prepare(self.root, *rel)

    def pf(self, *rel):
        from opendm import layout_paths as LP
        return LP.find(self.root, *rel)

    def w(self, *p):
        path = os.path.join(self.work, *p)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        return path


def ensure(*dirs):
    for d in dirs:
        os.makedirs(d, exist_ok=True)


def safe_replace(src, dst, tries=40):
    """os.replace that survives the viewer holding the old file open for a moment (Windows)."""
    for i in range(tries):
        try:
            os.replace(src, dst)
            return
        except PermissionError:
            time.sleep(0.5)
    # last resort: keep the new file next to the locked one
    alt = os.path.splitext(dst)[0] + '.new' + os.path.splitext(dst)[1]
    os.replace(src, alt)
    warn('%s is locked by another program; new file written as %s' % (dst, alt))


def write_json(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=1, default=_json_default)
    safe_replace(tmp, path)


def read_json(path, default=None):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f)
    except Exception:
        return default


def _json_default(o):
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.floating):
        return float(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


# ---------------------------------------------------------------------------
# machine resources
# ---------------------------------------------------------------------------
def cpu_count():
    try:
        n = len(os.sched_getaffinity(0))
    except Exception:
        n = os.cpu_count() or 2
    env = os.environ.get('PARALLAX3D_NATIVE_THREADS', '').strip()
    if env.isdigit() and int(env) > 0:
        n = min(n, int(env))
    return max(1, n)


def free_ram_gb():
    try:
        import psutil
        free = psutil.virtual_memory().available / 1e9
    except Exception:
        free = 4.0
    # Processing options > Resources > Memory: the run never plans for more than this
    cap = os.environ.get('PARALLAX3D_RAM_CAP_GB', '').strip()
    try:
        if cap and float(cap) > 0:
            free = min(free, float(cap))
    except ValueError:
        pass
    return free


def threads_per_worker(nw):
    """OpenCV threads inside each worker process, so workers x threads stays
    within the engine's thread limit (--max-concurrency)."""
    return max(1, cpu_count() // max(1, int(nw)))


def set_worker_threads(nw):
    """Call before starting a worker pool; spawned workers read it at start."""
    os.environ['PARALLAX3D_CV_THREADS'] = str(threads_per_worker(nw))


def worker_cv_threads():
    v = os.environ.get('PARALLAX3D_CV_THREADS', '').strip()
    return int(v) if v.isdigit() and int(v) > 0 else 1


def workers_for(gb_per_worker, max_workers=None):
    n = cpu_count()
    if max_workers:
        n = min(n, max_workers)
    by_ram = int(max(1.0, free_ram_gb() - 1.5) // max(gb_per_worker, 0.1))
    return max(1, min(n, by_ram))


# ---------------------------------------------------------------------------
# images
# ---------------------------------------------------------------------------
IMAGE_EXTS = ('.jpg', '.jpeg', '.tif', '.tiff', '.png')


def sparse_xyz_for_geometry(npz_path):
    """Tie points for the dense steps (stereo partners, visibility, depth limits).
    When the camera solution also kept two-photo tie points (option sfm_two_view_points, many
    rows with obs == 2), only the points seen in 3+ photos are used here, so the dense steps get
    the same, better-checked points as before. Projects without that option are unchanged:
    their few two-photo points (well under 5 %) stay in."""
    with np.load(npz_path) as d:
        xyz = d['xyz']
        obs = d['obs'] if 'obs' in d.files else None
    if obs is not None and len(obs) == len(xyz) and len(xyz):
        keep = obs >= 3
        if (~keep).mean() > 0.05 and keep.sum() >= 100:
            return xyz[keep]
    return xyz


def list_images(folder):
    if not os.path.isdir(folder):
        return []
    return sorted(f for f in os.listdir(folder) if f.lower().endswith(IMAGE_EXTS))


def imread_raw(path):
    """Pixels exactly as the sensor stored them (EXIF orientation ignored)."""
    import cv2
    data = np.fromfile(path, dtype=np.uint8)          # works with any Windows path
    img = cv2.imdecode(data, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if img is None:
        raise IOError('cannot read image %s' % path)
    return img


def imwrite(path, img, quality=95):
    import cv2
    ext = os.path.splitext(path)[1].lower()
    params = [cv2.IMWRITE_JPEG_QUALITY, quality] if ext in ('.jpg', '.jpeg') else []
    ok, buf = cv2.imencode(ext, img, params)
    if not ok:
        raise IOError('cannot encode %s' % path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    buf.tofile(path)


def fmt_time(s):
    s = int(s)
    return '%dh%02dm%02ds' % (s // 3600, (s % 3600) // 60, s % 60) if s >= 3600 else '%dm%02ds' % (s // 60, s % 60)


def elapsed():
    return time.time() - _T0


def remap_big(img, mx, my, interp, border=None, border_value=0):
    """cv2.remap for any number of points (OpenCV limits maps to 32767 rows/cols)."""
    import cv2
    mx = np.asarray(mx, np.float32).ravel(); my = np.asarray(my, np.float32).ravel()
    n = len(mx); w = 256; pad = (-n) % w
    mx = np.pad(mx, (0, pad)).reshape(-1, w); my = np.pad(my, (0, pad)).reshape(-1, w)
    out = []
    bm = cv2.BORDER_CONSTANT if border is None else border
    for r0 in range(0, len(mx), 16000):
        out.append(cv2.remap(img, mx[r0:r0 + 16000], my[r0:r0 + 16000], interp,
                             borderMode=bm, borderValue=border_value))
    res = np.concatenate(out)
    if img.ndim == 3:
        return res.reshape(-1, img.shape[2])[:n]
    return res.reshape(-1)[:n]


# ---------------------------------------------------------------------------
# CUDA (NVIDIA) for feature detection and matching - C1, 26 Nov 2026
# ---------------------------------------------------------------------------
_CUDA = {}


def cuda_colmap():
    """The CUDA build of COLMAP, when this PC can use it; else None (everything stays on the CPU).

    Used only for keypoint detection and matching (the slowest CPU steps); the rest of the engine
    is unchanged. Looked for in PARALLAX3D_COLMAP_CUDA (folder or exe), then in
    backend/SuperBuild/install/colmap_cuda. Off when the compute mode is CPU or PARALLAX3D_CUDA=0.
    Needs an NVIDIA GPU (nvidia-smi) and a COLMAP that reports 'with CUDA'."""
    if 'res' in _CUDA:
        return _CUDA['res']
    import shutil
    import subprocess
    res, why = None, ''
    try:
        mode = (os.environ.get('PARALLAX3D_GENERAL_ENGINE_MODE') or 'auto').strip().lower()
        if os.environ.get('PARALLAX3D_CUDA', '1').strip() in ('0', 'off', 'false', 'no') or mode == 'cpu':
            why = 'switched off (compute mode %s)' % mode
            raise RuntimeError
        smi = shutil.which('nvidia-smi') or os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), 'System32', 'nvidia-smi.exe')
        if not os.path.exists(smi):
            why = 'no NVIDIA GPU / driver (nvidia-smi not found)'
            raise RuntimeError
        out = subprocess.run([smi, '--query-gpu=name,memory.total,memory.free', '--format=csv,noheader,nounits'],
                             capture_output=True, text=True, timeout=20).stdout.strip().splitlines()
        if not out:
            why = 'nvidia-smi found no GPU'
            raise RuntimeError
        name, total, free = [v.strip() for v in out[0].split(',')[:3]]
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))     # backend
        cands = []
        env = os.environ.get('PARALLAX3D_COLMAP_CUDA', '').strip().strip('"')
        for base in ([env] if env else []) + [os.path.join(here, 'SuperBuild', 'install', 'colmap_cuda')]:
            if base.lower().endswith('.exe'):
                cands.append(base)
            else:
                cands += [os.path.join(base, 'bin', 'colmap.exe'), os.path.join(base, 'colmap.exe'),
                          os.path.join(base, 'bin', 'colmap'), os.path.join(base, 'colmap')]
        exe = next((c for c in cands if os.path.isfile(c)), None)
        if exe is None:
            why = 'NVIDIA %s found, but no CUDA COLMAP (put it in backend\\SuperBuild\\install\\colmap_cuda)' % name
            raise RuntimeError
        envp = cuda_env(exe)
        txt = subprocess.run([exe, '-h'], capture_output=True, text=True, timeout=60, env=envp)
        head = (txt.stdout + txt.stderr)[:400]
        if 'with cuda' not in head.lower():
            why = 'COLMAP at %s is not a CUDA build' % exe
            raise RuntimeError
        res = dict(exe=exe, gpu=name, mem_total_mb=float(total), mem_free_mb=float(free),
                   version=head.strip().splitlines()[0] if head.strip() else '')
    except Exception:  # noqa: BLE001
        res = None
        why = why or 'CUDA check failed'
    _CUDA['res'] = res
    _CUDA['why'] = why
    if res:
        log('CUDA: ON - %s (%.0f MB free), %s' % (res['gpu'], res['mem_free_mb'], res['version']))
    else:
        log('CUDA: OFF - %s; keypoints and matching on the CPU' % why)
    return res


def cuda_env(exe):
    """environment for the COLMAP exe: its own bin / lib folders first on PATH"""
    env = dict(os.environ)
    d = os.path.dirname(os.path.abspath(exe))
    extra = [d, os.path.join(os.path.dirname(d), 'lib')]
    env['PATH'] = os.pathsep.join([p for p in extra if os.path.isdir(p)] + [env.get('PATH', '')])
    return env
