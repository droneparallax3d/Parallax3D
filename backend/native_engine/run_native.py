# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D native processing engine (own code, no ODM / OpenSfM / OpenMVS).

    python run_native.py --project-path <projects folder> <dataset> --quality high [--dsm] [--dtm] ...

Stages (ODM-compatible output folders so the Parallax3D screens find everything):
  opensfm            photos -> cameras + tie points (COLMAP SfM) + georeferencing / GCPs
  openmvs            dense matching (semi-global matching on rectified photo pairs)
  odm_filterpoints   depth-map fusion -> dense cloud
  odm_dem            DSM + DTM
  odm_orthophoto     true orthophoto (seam optimised, colour balanced, multiband)
  odm_georeferencing point cloud LAZ / PLY (+ ortho-assisted fill, class 64)
  odm_meshing / mvs_texturing   textured 2.5D mesh
  odm_report         stats.json + PDF
"""
import os
import sys
import time
import json
import argparse
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
BACKEND = os.path.dirname(HERE)
VENDOR = os.path.join(HERE, '_vendor')
# _vendor holds Windows (cp312 win_amd64) wheels of the libraries the backend venv lacks
_paths = ([VENDOR] if sys.platform == 'win32' else []) + [BACKEND]
for p in reversed(_paths):
    if os.path.isdir(p) and p not in sys.path:
        sys.path.insert(0, p)
_pp = [p for p in os.environ.get('PYTHONPATH', '').split(os.pathsep) if p and (sys.platform == 'win32' or p != VENDOR)]
os.environ['PYTHONPATH'] = os.pathsep.join(_paths + [p for p in _pp if p not in _paths])
if sys.platform == 'win32' and os.path.isdir(VENDOR):
    for sub in os.listdir(VENDOR):
        d = os.path.join(VENDOR, sub)
        if sub.endswith('.libs') and os.path.isdir(d):
            try:
                os.add_dll_directory(d)
            except Exception:
                pass



def _library_env():
    """GDAL / PROJ data folders and BLAS threads, set before any of those libraries loads.
    The launcher clears the old ODM values; here the venv's own data is used instead
    (rasterio's, else GDAL's osgeo package, else pyproj's), so coordinate conversions
    (KMZ, CRS look-ups) work. OpenBLAS runs one thread per process: the engine already
    parallelises itself, and many BLAS threads per process exhaust OpenBLAS's buffers
    ("Bad memory unallocation")."""
    import importlib.util

    def pkg_dir(name):
        try:
            spec = importlib.util.find_spec(name)
        except Exception:
            return None
        locs = list(spec.submodule_search_locations or []) if spec else []
        return locs[0] if locs else None
    gdal_dirs, proj_dirs = [], []
    for name, g, p in (('rasterio', 'gdal_data', 'proj_data'),
                       ('osgeo', os.path.join('data', 'gdal'), os.path.join('data', 'proj')),
                       ('fiona', 'gdal_data', 'proj_data')):
        d = pkg_dir(name)
        if d:
            gdal_dirs.append(os.path.join(d, g)); proj_dirs.append(os.path.join(d, p))
    d = pkg_dir('pyproj')
    if d:
        proj_dirs.append(os.path.join(d, 'proj_dir', 'share', 'proj'))
    cur = os.environ.get('GDAL_DATA')
    if not (cur and os.path.isfile(os.path.join(cur, 'gdalvrt.xsd'))):
        for g in gdal_dirs:
            if os.path.isfile(os.path.join(g, 'gdalvrt.xsd')):
                os.environ['GDAL_DATA'] = g
                break
    cur = os.environ.get('PROJ_DATA') or os.environ.get('PROJ_LIB')
    if not (cur and os.path.isfile(os.path.join(cur, 'proj.db'))):
        for p in proj_dirs:
            if os.path.isfile(os.path.join(p, 'proj.db')):
                os.environ['PROJ_DATA'] = p
                os.environ['PROJ_LIB'] = p
                break
    # one BLAS thread per process: the engine runs its own worker processes
    for k in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
        os.environ.setdefault(k, '1')


_library_env()

STAGES = ['sfm', 'dense', 'fuse', 'dem', 'ortho', 'cloud', 'mesh', 'contours', 'report']
# bumped when a stage's output changes; a project made by an older version rebuilds that stage
STAGE_VERSIONS = {'cloud': 4,      # 2: R, G, B colours; 3: ODM frame; 4: no fill points below the grid edge
                  'mesh': 3,       # 2: ODM frame; 3: old Parallax3D mesh (Poisson + mvs-texturing)
                  'ortho': 2}      # 2: straight building edges + smooth seams (20 Nov 2026)
ODM_TO_STAGE = {'dataset': 'sfm', 'split': 'sfm', 'merge': 'sfm', 'opensfm': 'sfm', 'openmvs': 'dense',
                'odm_filterpoints': 'fuse', 'odm_meshing': 'mesh', 'mvs_texturing': 'mesh',
                'odm_georeferencing': 'cloud', 'odm_dem': 'dem', 'odm_orthophoto': 'ortho',
                'odm_report': 'report', 'odm_postprocess': 'report'}
ODM_TO_STAGE.update({k[4:]: v for k, v in list(ODM_TO_STAGE.items()) if k.startswith('odm_')})   # log names since 1 Dec 2026


def _dense_images_ok(paths):
    """The working photos the depth maps were made from have the size dense_cfg.json says."""
    try:
        from PIL import Image
        cfg = json.load(open(os.path.join(paths.work, 'dense_cfg.json'), encoding='utf-8'))
        checked = 0
        for n, p in sorted(cfg.get('image_path', {}).items()):
            if os.path.normcase(os.path.dirname(os.path.abspath(p))) == os.path.normcase(os.path.abspath(paths.images)):
                continue                        # full-size originals: always right
            if not os.path.exists(p):
                return False
            with Image.open(p) as im:
                if list(im.size) != list(cfg['size'][n]):
                    return False
            checked += 1
            if checked >= 3:
                break
        return True
    except Exception:  # noqa: BLE001
        return True


def check_dependencies():
    missing = []
    for mod in ('numpy', 'cv2', 'rasterio', 'pyproj', 'pycolmap', 'laspy', 'lazrs', 'fast_simplification', 'skimage', 'psutil', 'scipy'):
        try:
            __import__(mod)
        except Exception as exc:  # noqa: BLE001
            missing.append('%s (%s)' % (mod, exc))
    return missing


def parse(argv):
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument('dataset')
    ap.add_argument('--project-path', required=True)
    ap.add_argument('--quality', '--pc-quality', dest='quality', default='medium')
    ap.add_argument('--dsm', action='store_true')
    ap.add_argument('--dtm', action='store_true')
    ap.add_argument('--skip-orthophoto', action='store_true')
    ap.add_argument('--skip-3dmodel', action='store_true')
    ap.add_argument('--skip-texturing', action='store_true')
    ap.add_argument('--skip-dense', action='store_true')
    ap.add_argument('--skip-contours', action='store_true')
    ap.add_argument('--skip-report', action='store_true')
    ap.add_argument('--no-fill', action='store_true', help='no ortho-assisted fill points in the cloud')
    ap.add_argument('--max-concurrency', type=int, default=0)
    ap.add_argument('--rerun-from', default=None)
    ap.add_argument('--rerun-all', action='store_true')
    ap.add_argument('--end-with', default=None, help='stop after this stage (sfm, dense, fuse, dem, ortho, cloud, mesh)')
    ap.add_argument('--options-file', default=None,
                    help='JSON with the processing options the user changed (Processing options screen)')
    args, unknown = ap.parse_known_args(argv)
    return args, unknown


def main(argv=None):
    args, unknown = parse(sys.argv[1:] if argv is None else argv)
    from native_engine.common import log, warn, error, Paths, preset, write_json, read_json, ensure, fmt_time
    from native_engine.common import apply_options, stages_to_rebuild, stage_options, OPTION_STAGE
    log('Starting engine: Parallax3D native engine (own SfM, dense matching, DEM, orthophoto and mesh)')
    if args.max_concurrency > 0:
        os.environ['PARALLAX3D_NATIVE_THREADS'] = str(args.max_concurrency)
        # OpenMP (COLMAP) and OpenCV in this process stay inside the same limit
        os.environ.setdefault('OMP_NUM_THREADS', str(args.max_concurrency))
        try:
            import cv2
            cv2.setNumThreads(int(args.max_concurrency))
        except Exception:  # noqa: BLE001
            pass
        log('CPU limit: up to %d threads (keeps cores free for Windows and other apps)' % args.max_concurrency)
    missing = check_dependencies()
    if missing:
        error('Native engine cannot start, missing Python modules: ' + '; '.join(missing))
        error('The legacy engine is NOT used as a fallback. Run tools/fetch_third_party.py --only native, or install backend/native_engine/requirements.txt into the backend venv.')
        return 2
    import numpy as np
    from native_engine import sfm as sfm_mod, dense as dense_mod, fuse as fuse_mod, dem as dem_mod
    from native_engine import ortho as ortho_mod, cloud as cloud_mod
    from native_engine import mesh_odm as mesh_mod   # old Parallax3D mesh: Poisson + mvs-texturing
    from native_engine import contours as contours_mod, report as report_mod

    P = preset(args.quality)
    paths = Paths(args.project_path, args.dataset)
    ensure(paths.work, paths.opensfm)
    log('Preset: %s (%s); output folder %s' % (P['label'], P['name'], paths.root))
    if unknown:
        log('Ignoring engine options the native engine does not need: %s' % ' '.join(unknown))
    # processing options the user changed on the Processing options screen (none = the preset as is)
    opts = {}
    if args.options_file:
        opts = read_json(args.options_file, None)
        if not isinstance(opts, dict):
            error('Processing options file could not be read: %s' % args.options_file)
            return 2
    if opts:
        P = apply_options(P, opts)
        log('Processing options changed from the defaults: %s'
            % ', '.join('%s=%s' % (k, opts[k]) for k in sorted(opts)))

    # ---- what to (re)build -------------------------------------------------
    state_path = os.path.join(paths.work, 'state.json')
    state = read_json(state_path, {}) or {}
    # GCP reprocess: only gcp_list.txt changed since the last finished camera solution. The run keeps
    # the preset and processing options of the run that made the results (the Reprocess button may
    # send other screen defaults) so the quick GCP update is used instead of processing everything again.
    _old = state.get('sig') or {}
    _gcp_now = os.path.getmtime(os.path.join(paths.root, 'gcp_list.txt')) if os.path.exists(os.path.join(paths.root, 'gcp_list.txt')) else 0
    _rs = ODM_TO_STAGE.get(args.rerun_from, args.rerun_from) if args.rerun_from else None
    if (_old and _old.get('gcp') != _gcp_now and 'sfm' in (state.get('done') or []) and not args.rerun_all
            and _rs in (None, 'sfm', 'cloud') and os.path.exists(os.path.join(paths.work, 'sfm.json'))
            and os.environ.get('PARALLAX3D_GCP_UPDATE', 'quick').strip().lower() != 'full'):
        _keep_opts = dict(state.get('options') or {})
        _cur_stage = stage_options(opts)
        if _old.get('preset') and (_old.get('preset') != P['name'] or _cur_stage != _keep_opts):
            log('GCPs changed: keeping the preset (%s) and processing options of the last run, so only the GCP '
                'correction is applied (change the preset in a separate run).' % _old['preset'])
            args.quality = _old['preset']
            opts = dict({k: v for k, v in opts.items() if k not in OPTION_STAGE}, **_keep_opts)
            P = apply_options(preset(args.quality), opts) if opts else preset(args.quality)
    sig = dict(preset=P['name'], images=paths.photo_signature() if os.path.isdir(paths.images) else [],
               geo=os.path.getmtime(os.path.join(paths.root, 'geo.txt')) if os.path.exists(os.path.join(paths.root, 'geo.txt')) else 0,
               gcp=os.path.getmtime(os.path.join(paths.root, 'gcp_list.txt')) if os.path.exists(os.path.join(paths.root, 'gcp_list.txt')) else 0)
    user_epsg = sfm_mod.project_crs_epsg(paths)
    if user_epsg:        # only present when chosen, so projects without a choice keep their signature
        sig['crs'] = user_epsg
    done = set(state.get('done', [])) if state.get('sig') == sig else set()
    versions = dict(state.get('versions') or {}) if state.get('sig') == sig else {}
    # Only gcp_list.txt changed since the last run: keep its camera solution and depth
    # maps and move the products by the new GCP correction (see gcp_update.py) instead
    # of starting again. PARALLAX3D_GCP_UPDATE=full turns this off.
    old_sig = state.get('sig') or {}
    rerun_stage = ODM_TO_STAGE.get(args.rerun_from, args.rerun_from) if args.rerun_from else None
    fast_gcp = (bool(old_sig) and old_sig.get('gcp') != sig['gcp']
                and all(old_sig.get(k) == v for k, v in sig.items() if k != 'gcp')
                and 'sfm' in (state.get('done') or []) and not args.rerun_all
                and rerun_stage in (None, 'sfm', 'cloud')
                and os.path.exists(os.path.join(paths.work, 'sfm.json'))
                and os.environ.get('PARALLAX3D_GCP_UPDATE', 'quick').strip().lower() != 'full')
    if fast_gcp:
        done = set(state.get('done', []))
        versions = dict(state.get('versions') or {})
        if rerun_stage in ('sfm', 'cloud'):
            args.rerun_from = None       # the GCP update below does what the re-solve was asked for
    for st_, v_ in STAGE_VERSIONS.items():
        if st_ in done and int(versions.get(st_, 1)) < v_:
            done.discard(st_)
            log('The %s step of this project was made by an older engine version; it is rebuilt.' % st_)
    # steps whose processing options differ from the run that made them are rebuilt
    run_opts = stage_options(opts)
    prev_opts = dict(state.get('options') or {}) if (state.get('sig') == sig or fast_gcp) else {}
    reuse_sfm = bool(opts.get('reuse_sfm'))
    if reuse_sfm:
        # Initial processing is switched off: the camera solution of the last run stays,
        # with the keypoint / matching / calibration options it was made with
        sfm_keys = [k for k in set(run_opts) | set(prev_opts) if OPTION_STAGE.get(k) == 'sfm']
        if 'sfm' in done and any(run_opts.get(k) != prev_opts.get(k) for k in sfm_keys):
            log('Initial processing is switched off: the camera solution of the last run is kept, '
                'so the changed keypoint / matching / calibration options are not applied.')
        run_opts = {k: v for k, v in run_opts.items() if OPTION_STAGE.get(k) != 'sfm'}
        run_opts.update({k: v for k, v in prev_opts.items() if OPTION_STAGE.get(k) == 'sfm'})
    P = apply_options(preset(args.quality), dict({k: v for k, v in opts.items() if k not in OPTION_STAGE}, **run_opts))
    redo = stages_to_rebuild(prev_opts, run_opts) & done
    if redo:
        done -= redo
        log('Processing options changed since the last run: rebuilding %s.'
            % ', '.join(st for st in STAGES if st in redo))
    if reuse_sfm and not ('sfm' in done and os.path.exists(os.path.join(paths.work, 'sfm.json'))):
        error('Initial processing is switched off, but this project has no camera solution for its current photos. '
              'Tick "1. Initial processing" in Processing options and start again.')
        return 2
    gcp_seconds = None
    if fast_gcp:
        t_gcp = time.time()
        old_sfm = read_json(os.path.join(paths.work, 'sfm.json'))
        try:
            upd = sfm_mod.reapply_gcps(paths)
        except Exception as exc:  # noqa: BLE001
            upd = 'the GCP update failed (%s)' % exc
        if isinstance(upd, str):
            log('GCPs changed: full run needed because %s' % upd)
            done, versions = set(), {}
        else:
            # until the products are moved, a stopped run must not reuse them
            write_json(state_path, dict(sig=sig, done=['sfm'], preset=P['name'],
                                        versions={k: v for k, v in versions.items() if k == 'sfm'}, options=run_opts))
            from native_engine import gcp_update
            gcp_update.apply(paths, P, upd, old_sfm, read_json(os.path.join(paths.work, 'sfm.json')), done)
            versions = {k: v for k, v in versions.items() if k in done}
            write_json(state_path, dict(sig=sig, done=sorted(done), preset=P['name'], versions=versions, options=run_opts))
            gcp_seconds = time.time() - t_gcp
            keep = [st for st in STAGES if st in done]
            log('GCPs changed: fast GCP update done in %.1f s; kept: %s; rebuilt next: %s'
                % (gcp_seconds, ', '.join(keep) or 'none',
                   ', '.join(st for st in STAGES if st not in done) or 'none'))
    # camera solution made with other keypoint settings (e.g. before the 23 Nov 2026 High preset):
    # solve again, and everything after it follows
    if ('sfm' in done and not reuse_sfm and gcp_seconds is None
            and os.path.exists(os.path.join(paths.work, 'sfm.json'))):
        try:
            if sfm_mod.sfm_params_changed(read_json(os.path.join(paths.work, 'sfm.json')), P):
                done.discard('sfm')
                log('The camera solution of this project was made with other keypoint settings than the %s '
                    'preset uses now; it is solved again (and the products after it are rebuilt).' % P['label'])
        except Exception as exc:  # noqa: BLE001
            warn('could not compare the keypoint settings of the last run (%s)' % exc)
    if args.rerun_all:
        done = set()
    if args.rerun_from:
        st = ODM_TO_STAGE.get(args.rerun_from, args.rerun_from)
        if st in STAGES:
            done -= set(STAGES[STAGES.index(st):])
    if 'sfm' not in done or 'fuse' not in done or gcp_seconds is not None:
        # products of an earlier run that the viewers would prefer over the new ones
        stale = [paths.p('parallax3d_preview', 'general_engine_point_cloud.ply'),
                 paths.p('parallax3d_preview', 'general_engine_point_cloud.json'),
                 paths.p('odm_orthophoto', 'odm_orthophoto.original.tif')]
        if os.path.isdir(paths.products):
            stale += [os.path.join(paths.products, f) for f in os.listdir(paths.products)]
        for f in stale:
            try:
                if os.path.isfile(f):
                    os.remove(f)
            except OSError as exc:
                warn('could not remove old product %s (%s)' % (f, exc))
    end_with = ODM_TO_STAGE.get(args.end_with, args.end_with) if args.end_with else None

    class _Stop(Exception):
        pass

    def mark(stage):
        done.add(stage)
        versions[stage] = STAGE_VERSIONS.get(stage, 1)
        write_json(state_path, dict(sig=sig, done=sorted(done), preset=P['name'], versions=versions, options=run_opts))
        if end_with and stage == end_with:
            log('Stopping after the %s stage as requested (--end-with).' % stage)
            raise _Stop()

    timings = {}
    if gcp_seconds is not None:
        timings['GCP update'] = gcp_seconds
    products = {}
    try:
        return _pipeline(args, P, paths, done, mark, timings, products, sfm_mod, dense_mod, fuse_mod, dem_mod,
                         ortho_mod, cloud_mod, mesh_mod, contours_mod, report_mod, np, log, warn, read_json, fmt_time)
    except _Stop:
        return 0


def _pipeline(args, P, paths, done, mark, timings, products, sfm_mod, dense_mod, fuse_mod, dem_mod,
              ortho_mod, cloud_mod, mesh_mod, contours_mod, report_mod, np, log, warn, read_json, fmt_time):

    def timed(name, fn, *a, **k):
        t = time.time()
        r = fn(*a, **k)
        timings[name] = time.time() - t
        # keep the time the moment the stage ends: a later crash or a re-run that reuses this
        # stage must not lose it (the report reads stage_times.json)
        try:
            tf = os.path.join(paths.work, 'stage_times.json')
            cur = read_json(tf, {}) or {}
            cur[name] = timings[name]
            with open(tf + '.tmp', 'w', encoding='utf-8') as fh:
                json.dump(cur, fh)
            os.replace(tf + '.tmp', tf)
        except Exception:  # noqa: BLE001
            pass
        return r

    # ---- 1 SfM -----------------------------------------------------------------
    if 'sfm' in done and os.path.exists(os.path.join(paths.work, 'sfm.json')):
        log('Running opensfm stage (reusing the camera solution from the previous run)')
        log('Finished opensfm stage')
    else:
        done -= set(STAGES)
        timed('cameras (SfM)', sfm_mod.run, paths, P, P['name'])
        mark('sfm')
    fr = read_json(os.path.join(paths.work, 'frame.json'), {}) or {}
    if fr.get('kind') != 'utm_offset' or int(fr.get('version', 0)) < sfm_mod.FRAME_VERSION \
            or not os.path.exists(paths.pf('odm_georeferencing', 'coords.txt')):
        new_fr = sfm_mod.write_frame_files(paths)
        if fr.get('kind') != 'utm_offset' or [round(v, 3) for v in (fr.get('ref') or [])] != [round(float(v), 3) for v in new_fr.ref]:
            done.discard('cloud'); done.discard('mesh')
            log('Camera files rewritten in the ODM frame (map coordinates minus the coords.txt offset), '
                'so the GCP tool and the viewers line up; point cloud and mesh files follow.')
        else:
            log('Camera files updated for the GCP tool (photo orientation); point cloud and mesh are unchanged.')
    sfm = read_json(os.path.join(paths.work, 'sfm.json'))
    sparse_n = len(np.load(os.path.join(paths.work, 'sparse.npz'))['xyz'])
    products['sparse_points'] = sparse_n

    if 'dense' in done and not _dense_images_ok(paths):
        for st_ in ('dense', 'fuse', 'dem', 'ortho', 'cloud', 'mesh', 'contours'):
            done.discard(st_)
        log('The depth maps of this project were made from working photos of another size '
            '(left by an earlier preset); the point cloud and the products after it are rebuilt.')
    from native_engine.common import Stage   # module level of this function: the report/finish stages need it even when dense is skipped
    if args.skip_dense:
        log('Output selection: dense point cloud is not selected; stopping after the camera solution.')
    else:
        # ---- 2 dense ----
        if 'dense' not in done:
            from native_engine.common import Stage
            with Stage('openmvs', 'Generating point cloud', 'densify point cloud'):
                timed('dense matching', dense_mod.run, paths, P, sfm)
            mark('dense')
        else:
            log('Running openmvs stage (reusing depth maps)'); log('Finished openmvs stage')
        # ---- 3 fusion ----
        from native_engine.common import Stage
        if 'fuse' not in done:
            with Stage('odm_filterpoints', 'Filtering point cloud'):
                timed('point cloud fusion', fuse_mod.run, paths, P, paths.images)
            mark('fuse')
        # ---- 4 DSM / DTM ----
        if 'dem' not in done:
            with Stage('odm_dem', 'Building elevation model'):
                out = timed('DSM / DTM', dem_mod.run, paths, P, sfm, args.dsm, args.dtm)
            mark('dem')
        for k in ('dsm', 'dtm'):
            pth = os.path.join(paths.dem, k + '.tif')
            if os.path.exists(pth):
                products[k] = pth
        # ---- 5 orthophoto ----
        need_ortho_internal = (not args.skip_3dmodel) or (not args.no_fill)
        ortho_tif = paths.pw('odm_orthophoto', 'odm_orthophoto.tif')
        if args.skip_orthophoto:
            log('--skip-orthophoto is set: no orthophoto product.')
            ortho_tif = os.path.join(paths.work, 'ortho_internal.tif')
        if (not args.skip_orthophoto) or need_ortho_internal:
            if 'ortho' not in done or not os.path.exists(ortho_tif):
                with Stage('odm_orthophoto', 'Building 2D map', 'orthophoto generation'):
                    P2 = dict(P)
                    if args.skip_orthophoto:
                        P2['ortho_factor'] = P['ortho_factor'] * 2
                    _, st = timed('orthophoto', ortho_mod.run, paths, P2, sfm, ortho_tif)
                    products['ortho_gsd'] = st['GSD']
                mark('ortho')
            if not args.skip_orthophoto:
                products['ortho'] = ortho_tif
                kmz = paths.pw('odm_orthophoto', 'odm_orthophoto.kmz')
                if os.path.exists(ortho_tif) and (not os.path.exists(kmz) or os.path.getmtime(kmz) < os.path.getmtime(ortho_tif)):
                    try:
                        ortho_mod.write_kmz(ortho_tif, kmz)
                        log('Orthophoto KMZ written: %s' % kmz)
                    except Exception as exc:  # noqa: BLE001
                        warn('KMZ not written: %s' % exc)
        # ---- 6 point cloud products ----
        if 'cloud' not in done:
            with Stage('odm_georeferencing', 'Georeferencing point cloud'):
                r = timed('point cloud products', cloud_mod.run, paths, P, sfm,
                          ortho_tif if os.path.exists(ortho_tif) else None, densify=not args.no_fill)
                products.update(measured=r['measured'], filled=r['filled'])
            mark('cloud')
        # ---- 7 mesh ----
        if args.skip_3dmodel:
            log('Output selection: 3D mesh is not selected.')
        elif 'mesh' not in done:
            if args.skip_texturing:
                log('Output selection: textured model is not selected (mesh is still textured from the photos).')
            mesh_ok = False
            try:
                with Stage('odm_meshing', 'Building 3D mesh'):
                    log('Running mvs_texturing stage: texturing model')
                    timed('textured mesh', mesh_mod.run, paths, P, sfm, ortho_tif if os.path.exists(ortho_tif) else None)
                mesh_ok = True
            except Exception as exc:  # noqa: BLE001
                # the point cloud, DSM/DTM and 2D map are already finished; keep them and report
                warn('3D mesh failed: %s. The other outputs are kept; press Start again to retry the mesh.' % exc)
            if mesh_ok:
                mark('mesh')
        # ---- 8 contours ----
        if args.skip_contours:
            log('Contours not selected.')
        elif 'contours' not in done:
            try:
                timed('contours', contours_mod.run, paths, sfm, interval=P.get('contour_interval'),
                      res_m=P.get('contour_res_m'), min_vertices=P.get('contour_min_vertices'))
                mark('contours')
            except Exception as exc:  # noqa: BLE001
                warn('Contours failed: %s' % exc)

    # ---- extra exports picked on the Processing options screen (never stop the run) ----
    if any(k.startswith('export_') for k in P):
        try:
            from native_engine import exports as exports_mod
            exports_mod.run(paths, P, sfm, args)
        except Exception as exc:  # noqa: BLE001
            warn('Extra exports failed: %s' % exc)

    # ---- 9 report ----
    if args.skip_report:
        log('Skipping report generation as requested')
    else:
        with Stage('odm_report', 'Generating quality report'):
            report_mod.run(paths, P, sfm, timings, products)
            try:
                # the full Parallax3D report layout (opendm/parallax_report.py); the short
                # native PDF written just above stays if the full one cannot be made
                from native_engine import report_odm
                report_odm.run(paths, P, sfm, timings, products, args)
            except Exception as exc:  # noqa: BLE001
                warn('Full-layout report failed (%s); the short native report was kept.' % exc)
    with Stage('odm_postprocess', 'Finishing outputs'):
        bench = paths.pw('benchmark.txt')
        with open(bench, 'a', encoding='utf-8') as fh:
            fh.write('native engine %s %s\n' % (P['name'], time.strftime('%Y-%m-%d %H:%M:%S')))
            for k, v in timings.items():
                fh.write('%s runtime: %.1f s\n' % (k, v))
    log('Native engine finished in %s' % fmt_time(sum(timings.values())))
    return 0


if __name__ == '__main__':
    try:
        code = main()
    except Exception as exc:  # noqa: BLE001
        sys.stdout.write('[ERROR]    Native engine failed: %s\n' % exc)
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        code = 1
    sys.exit(code)
