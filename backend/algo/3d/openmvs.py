# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM), file stages/openmvs.py,
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
# SPDX-License-Identifier: AGPL-3.0-or-later
import shutil, os, glob, math, sys, json

from opendm import log
from opendm import io
from opendm import system
from opendm import context
from opendm import point_cloud
from opendm import types
from opendm.gpu import has_gpu
from opendm.utils import get_depthmap_resolution
from opendm.osfm import OSFMContext
from opendm.multispectral import get_primary_band_name
from opendm.point_cloud import fast_merge_ply

# Windows NTSTATUS / Linux signals that usually mean OpenMVS ran out of memory
# or crashed while fusing a huge dense cloud.
_OPENMVS_RETRY_TILE_CODES = {
    137,  # SIGKILL (often OOM killer)
    143,  # SIGTERM
    3221225725,   # STATUS_STACK_OVERFLOW (0xC00000FD)
    3221226505,   # STATUS_STACK_BUFFER_OVERRUN (0xC0000409)
    3221225477,   # STATUS_ACCESS_VIOLATION (0xC0000005)
    -1073741571,  # signed 0xC00000FD
    -1073740791,  # signed 0xC0000409
    -1073741819,  # signed 0xC0000005
}


def _densify_threads(args, use_gpu: bool) -> int:
    """Threads for OpenMVS densification, which is the one stage that is not
    safe at the pipeline's full concurrency.

    Dense depthmap estimation and fusion on Windows CPU throws ACCESS_VIOLATION
    (0xC0000005) with many threads. That used to be handled by pinning the
    WHOLE pipeline to four workers, which also throttled feature extraction,
    matching, meshing and texturing -- stages that have no such problem and
    together account for most of a run. The limit belongs here, on the stage
    that needs it, so everything else can use the machine.

    Override with PARALLAX3D_DENSIFY_THREADS when a host proves it can take
    more (or needs less).
    """
    requested = max(1, int(getattr(args, "max_concurrency", 4) or 4))

    raw = os.environ.get("PARALLAX3D_DENSIFY_THREADS", "").strip()
    if raw:
        try:
            return max(1, min(requested, int(raw)))
        except ValueError:
            pass

    if sys.platform == "win32" and not use_gpu:
        return max(2, min(requested, 12))
    return requested


def _env_int(name, lo, hi):
    """Optional integer override from the environment; None when unset/invalid.

    Used for A/B testing densify settings without editing code. Unset means the
    pipeline behaves exactly as before.
    """
    raw = os.environ.get(name, "").strip()
    if not raw:
        return None
    try:
        return max(lo, min(hi, int(raw)))
    except ValueError:
        return None


def _should_tile_after_openmvs_error(error_code: int) -> bool:
    if error_code in _OPENMVS_RETRY_TILE_CODES:
        return True
    # Any NTSTATUS abort (high bit set) on Windows → try tiled fusion.
    try:
        unsigned = error_code & 0xFFFFFFFF
    except Exception:
        return False
    return unsigned >= 0xC0000000


def _write_openmvs_dense_summary(tree, args, output_model, densify_settings):
    try:
        info = point_cloud.ply_info(output_model) if os.path.isfile(output_model) else {}
        summary = {
            "status": "OK" if os.path.isfile(output_model) else "MISSING_OUTPUT",
            "dense_point_cloud_path": output_model,
            "point_count": int(info.get("vertex_count", 0) or 0),
            "has_normals": bool(info.get("has_normals", False)),
            "has_views": bool(info.get("has_views", False)),
            "pc_quality": getattr(args, "pc_quality", None),
            "densify_settings": densify_settings,
            "next_stage_note": "This raw OpenMVS cloud is the input to filtering and then DSM/DTM raster generation.",
        }
        path = os.path.join(tree.openmvs, "openmvs_dense_summary.json")
        with open(path, "w") as f:
            f.write(json.dumps(summary, indent=2))
        log.ODM_INFO("Wrote OpenMVS dense summary: %s" % path)
    except Exception as e:
        log.ODM_WARNING("Cannot write OpenMVS dense summary: %s" % str(e))


class ODMOpenMVSStage(types.ODM_Stage):
    def process(self, args, outputs):
        # get inputs
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']
        photos = reconstruction.photos
        octx = OSFMContext(tree.opensfm)
        pc_tile = False

        if not photos:
            raise system.ExitException('Not enough photos in photos array to start OpenMVS')

        # check if reconstruction was done before
        if not io.file_exists(tree.openmvs_model) or self.rerun():
            if self.rerun():
                if io.dir_exists(tree.openmvs):
                    shutil.rmtree(tree.openmvs)

            # export reconstruction from opensfm
            openmvs_scene_file = os.path.join(tree.openmvs, "scene.mvs")
            if not io.file_exists(openmvs_scene_file) or self.rerun():
                cmd = 'export_openmvs'
                octx.run(cmd)
            else:
                log.ODM_WARNING("Found existing %s" % openmvs_scene_file)
            
            self.update_progress(10)

            depthmaps_dir = os.path.join(tree.openmvs, "depthmaps")

            if io.dir_exists(depthmaps_dir) and self.rerun():
                shutil.rmtree(depthmaps_dir)

            if not io.dir_exists(depthmaps_dir):
                os.mkdir(depthmaps_dir)

            depthmap_resolution = get_depthmap_resolution(args, photos)
            log.ODM_INFO("Depthmap resolution set to: %spx" % depthmap_resolution)

            # OpenMVS only downsamples by powers of two (--resolution-level) and
            # then caps at --max-resolution. Pick the level that stays at or
            # above the target and let --max-resolution land on it exactly;
            # rounding the level alone snapped Medium and High to the same size.
            if outputs["undist_image_max_size"] <= depthmap_resolution:
                resolution_level = 0
            else:
                resolution_level = int(math.floor(math.log(outputs['undist_image_max_size'] / float(depthmap_resolution)) / math.log(2)))

            log.ODM_INFO("Running dense reconstruction. This might take a while.")
            
            log.ODM_INFO("Estimating depthmaps")
            # Ultra keeps a point only when 3 views agree (the reference software's "minimum number
            # of matches = 3"): fewer floating / noisy points; the higher ultra
            # depthmap resolution makes up the count.
            number_views_fuse = 3 if str(args.pc_quality).lower() in ("high", "ultra") else 2
            # Optional test overrides (unset = unchanged behaviour):
            #   PARALLAX3D_DENSIFY_NUMBER_VIEWS      neighbour views per depth map (OpenMVS default 5)
            #   PARALLAX3D_DENSIFY_NUMBER_VIEWS_FUSE min views that must agree to keep a point
            number_views_override = _env_int("PARALLAX3D_DENSIFY_NUMBER_VIEWS", 1, 8)
            _fuse_override = _env_int("PARALLAX3D_DENSIFY_NUMBER_VIEWS_FUSE", 1, 6)
            if _fuse_override is not None:
                number_views_fuse = _fuse_override
            if number_views_override is not None or _fuse_override is not None:
                log.ODM_INFO("Densify overrides: number-views=%s number-views-fuse=%s"
                             % (number_views_override if number_views_override is not None else "default", number_views_fuse))
            views_args = ["--number-views %s" % number_views_override] if number_views_override is not None else []
            densify_ini_file = os.path.join(tree.openmvs, 'Densify.ini')
            densify_settings_file = os.path.join(tree.openmvs, 'parallax_densify_settings.txt')
            subres_levels = 2 # The number of lower resolutions to process before estimating output resolution depthmap.
            filter_point_th = -20
            min_resolution = 320 if args.pc_quality in ["lowest"] else 640  # low now = old medium

            # Cap densify resolution on CPU — huge max-resolution + no ROI often
            # ACCESS_VIOLATIONs while fusing (WinError 0xC0000005).
            densify_max_res = int(outputs['undist_image_max_size'])
            use_gpu_early = has_gpu(args)
            if not use_gpu_early:
                # Prefer finishing over max density on iGPU/CPU hosts.
                cpu_cap = {
                    "ultra": 3000,   # industry-standard 1/2 scale (meant for a CUDA machine)
                    "high": 1800,    # old ultra
                    "medium": 1600,  # old high
                    "low": 1152,     # old medium
                    "lowest": 800,
                }.get(args.pc_quality, 1600)
                densify_max_res = min(densify_max_res, cpu_cap)
                if densify_max_res < int(outputs['undist_image_max_size']):
                    log.ODM_INFO(
                        "CPU densify: capping max-resolution at %spx (was %s) for one-shot stability"
                        % (densify_max_res, int(outputs['undist_image_max_size']))
                    )

            # Exact depthmap size for the chosen quality (see get_depthmap_resolution).
            densify_max_res = max(min_resolution, min(densify_max_res, int(depthmap_resolution)))
            log.ODM_INFO(
                "Dense quality %s: depthmap %spx (resolution-level %s, max-resolution %s)"
                % (args.pc_quality, densify_max_res, int(resolution_level), densify_max_res)
            )

            # Large CPU jobs: tile from the start (avoids one giant in-memory fuse).
            if (not use_gpu_early) and len(photos) >= 60:
                pc_tile = True
                log.ODM_INFO(
                    "CPU densify with %s images — using tiled OpenMVS fusion for stability"
                    % len(photos)
                )

            # CPU: skip geometric consistency by default — the second pass often
            # ACCESS_VIOLATIONs on Windows after depth-maps complete.
            # PARALLAX3D_DENSIFY_GEOMETRIC=1 runs it on the CPU anyway (experimental).
            # Ultra runs it by default; PARALLAX3D_DENSIFY_GEOMETRIC=0 turns it off, =1 forces it on.
            _geo_env = os.environ.get("PARALLAX3D_DENSIFY_GEOMETRIC", "").strip().lower()
            geometric_opt_in = _geo_env in {"1", "true", "yes", "on"} or (
                _geo_env not in {"0", "false", "no", "off"} and str(args.pc_quality).lower() in ("high", "ultra"))
            skip_geometric = bool(args.pc_skip_geometric) or (not use_gpu_early and not geometric_opt_in)
            if skip_geometric and not args.pc_skip_geometric:
                log.ODM_INFO("CPU densify: disabling geometric-consistency pass for stability")
            elif not skip_geometric and not use_gpu_early:
                log.ODM_INFO("CPU densify: geometric-consistency pass ON (Ultra default / PARALLAX3D_DENSIFY_GEOMETRIC) "
                             "-- if OpenMVS crashes, the stage retries without it")

            densify_fingerprint = "maxres=%s;minres=%s;level=%s;tile=%s;geom=%s;images=%s;nv=%s;nvf=%s" % (
                densify_max_res,
                min_resolution,
                int(resolution_level),
                int(pc_tile),
                int(not skip_geometric),
                len(photos),
                number_views_override,
                number_views_fuse,
            )

            def _wipe_depthmaps(reason):
                if io.dir_exists(depthmaps_dir):
                    log.ODM_WARNING("%s — clearing OpenMVS depthmaps" % reason)
                    shutil.rmtree(depthmaps_dir, ignore_errors=True)
                os.makedirs(depthmaps_dir, exist_ok=True)
                for stale in glob.glob(os.path.join(tree.openmvs, "scene_*")):
                    try:
                        if os.path.isfile(stale):
                            os.remove(stale)
                    except OSError:
                        pass

            # Stale depthmaps from an earlier resolution/settings run crash OpenMVS.
            prev_fp = None
            if os.path.isfile(densify_settings_file):
                try:
                    with open(densify_settings_file, "r", encoding="utf-8") as f:
                        prev_fp = f.read().strip()
                except OSError:
                    prev_fp = None
            dmap_count = len(glob.glob(os.path.join(depthmaps_dir, "*.dmap")))
            if dmap_count and prev_fp != densify_fingerprint:
                _wipe_depthmaps(
                    "Depthmaps don't match current densify settings (%s dmaps, old=%s new=%s)"
                    % (dmap_count, prev_fp, densify_fingerprint)
                )
            elif dmap_count and dmap_count < len(photos) and prev_fp == densify_fingerprint:
                # Same settings as the interrupted run (power cut, crash, stop):
                # OpenMVS reuses every depth map that is already on disk and
                # only computes the missing images, so keep them and carry on
                # from where the run stopped. The files written last may be cut
                # short (several images are written in parallel), so those, and
                # any empty file, are dropped and recomputed.
                try:
                    dmap_files = sorted(
                        glob.glob(os.path.join(depthmaps_dir, "*.dmap")), key=os.path.getmtime
                    )
                    broken = [f for f in dmap_files if os.path.getsize(f) < 1024]
                    good = [f for f in dmap_files if f not in broken]
                    drop = max(3, int(_densify_threads(args, use_gpu_early)) + 2)
                    suspect = good[-drop:]
                    for f in broken + suspect:
                        try:
                            os.remove(f)
                        except OSError:
                            pass
                    log.ODM_INFO(
                        "Resuming densify: keeping %s of %s depth maps from the interrupted run "
                        "(%s last-written ones are recomputed)"
                        % (len(good) - len(suspect), len(photos), len(suspect) + len(broken))
                    )
                except OSError as e:
                    _wipe_depthmaps("Could not check the old depthmaps (%s)" % e)
            elif dmap_count and dmap_count != len(photos):
                _wipe_depthmaps(
                    "Incomplete depthmaps (%s/%s) from a crashed densify run" % (dmap_count, len(photos))
                )

            densify_threads = _densify_threads(args, use_gpu_early)
            if densify_threads != int(args.max_concurrency):
                log.ODM_INFO(
                    "Densify threads capped at %s (pipeline concurrency is %s) for stability"
                    % (densify_threads, args.max_concurrency)
                )

            config = [
                "--resolution-level %s" % int(resolution_level),
                '--dense-config-file "%s"' % densify_ini_file,
                "--max-resolution %s" % densify_max_res,
                "--min-resolution %s" % min_resolution,
                "--max-threads %s" % densify_threads,
                "--number-views-fuse %s" % number_views_fuse,
                "--sub-resolution-levels %s" % subres_levels,
                "--archive-type 3",
                # Drone nadir surveys are often flagged "unbounded"; ROI crop then
                # deletes tens of millions of valid points (e.g. 39M → 271).
                "--estimate-roi 0",
                "--crop-to-roi 0",
                '-w "%s"' % depthmaps_dir, 
                "-v 1"
            ] + views_args
            if pc_tile:
                config.append("--fusion-mode 1")

            gpu_config = []
            use_gpu = use_gpu_early
            if use_gpu:
                gpu_config.append("--cuda-device -1")
            else:
                gpu_config.append("--cuda-device -2")

            extra_config = []

            if skip_geometric:
                extra_config.append("--geometric-iters 0")

            masks_dir = os.path.join(tree.opensfm, "undistorted", "masks")
            masks = os.path.exists(masks_dir) and len(os.listdir(masks_dir)) > 0
            if masks:
                extra_config.append("--ignore-mask-label 0")

            with open(densify_ini_file, 'w+') as f:
                f.write("Optimize = 7\nMin Views Filter = 1\n")
            with open(densify_settings_file, "w", encoding="utf-8") as f:
                f.write(densify_fingerprint + "\n")

            def run_densify():
                system.run('"%s" "%s" %s' % (context.omvs_densify_path, 
                                        openmvs_scene_file,
                                        ' '.join(config + gpu_config + extra_config)))
            
            try:
                run_densify()
            except system.SubprocessException as e:
                # If the GPU was enabled and the program failed,
                # try to run it again without GPU
                if e.errorCode == 1 and use_gpu:
                    log.ODM_WARNING("OpenMVS failed with GPU, is your graphics card driver up to date? Falling back to CPU.")
                    gpu_config = ["--cuda-device -2"]
                    run_densify()
                elif _should_tile_after_openmvs_error(e.errorCode) and not pc_tile:
                    log.ODM_WARNING(
                        "OpenMVS crashed/ran out of memory (code %s) — retrying with tiled fusion."
                        % e.errorCode
                    )
                    pc_tile = True
                    if "--fusion-mode 1" not in config:
                        config.append("--fusion-mode 1")
                    # Drop resolution further on retry
                    for i, c in enumerate(config):
                        if c.startswith("--max-resolution "):
                            config[i] = "--max-resolution %s" % min(densify_max_res, 1600)
                            break
                    _wipe_depthmaps("OpenMVS crash before tiling")
                    run_densify()
                elif _should_tile_after_openmvs_error(e.errorCode) and pc_tile:
                    # First keep the depth maps already computed and retry at the
                    # same resolution with half the threads (less allocator
                    # pressure). OpenMVS reuses every finished .dmap, so only the
                    # missing images are recomputed. The files written last may be
                    # cut short, so those are dropped. Only if that crashes too are
                    # all depth maps wiped and the resolution lowered.
                    resumed = False
                    try:
                        dmap_files = sorted(glob.glob(os.path.join(depthmaps_dir, "*.dmap")), key=os.path.getmtime)
                        if dmap_files:
                            threads_now = _densify_threads(args, use_gpu_early)
                            broken = [f for f in dmap_files if os.path.getsize(f) < 1024]
                            good = [f for f in dmap_files if f not in broken]
                            suspect = good[-max(3, threads_now + 2):]
                            for f in broken + suspect:
                                try:
                                    os.remove(f)
                                except OSError:
                                    pass
                            half = max(2, threads_now // 2)
                            if "--geometric-iters 0" not in extra_config:
                                # The geometric pass is the usual crash point on
                                # Windows CPU; finish the run without it, keeping
                                # every depth map already computed.
                                extra_config.append("--geometric-iters 0")
                            for i, c in enumerate(config):
                                if c.startswith("--max-threads "):
                                    config[i] = "--max-threads %s" % half
                                    break
                            log.ODM_WARNING(
                                "OpenMVS crashed during tiled densify (code %s) -- keeping %s finished depth maps "
                                "and retrying at %spx with %s threads"
                                % (e.errorCode, max(0, len(good) - len(suspect)), densify_max_res, half)
                            )
                            run_densify()
                            resumed = True
                    except system.SubprocessException as e2:
                        log.ODM_WARNING("Retry with the kept depth maps crashed again (code %s)" % e2.errorCode)
                    if not resumed:
                        # Already tiling — usually stale/corrupt depthmaps or geometric pass.
                        log.ODM_WARNING(
                            "OpenMVS crashed during tiled densify (code %s) — wiping depthmaps and retrying safer settings"
                            % e.errorCode
                        )
                        _wipe_depthmaps("OpenMVS tiled densify crash")
                        densify_max_res = min(densify_max_res, 1600)
                        for i, c in enumerate(config):
                            if c.startswith("--max-resolution "):
                                config[i] = "--max-resolution %s" % densify_max_res
                                break
                        if "--geometric-iters 0" not in extra_config:
                            extra_config.append("--geometric-iters 0")
                        # fewer threads reduces allocator pressure on Windows
                        for i, c in enumerate(config):
                            if c.startswith("--max-threads "):
                                config[i] = "--max-threads %s" % max(2, min(4, int(args.max_concurrency)))
                                break
                        with open(densify_settings_file, "w", encoding="utf-8") as f:
                            f.write(
                                "maxres=%s;minres=%s;level=%s;tile=1;geom=0;images=%s\n"
                                % (densify_max_res, min_resolution, int(resolution_level), len(photos))
                            )
                        run_densify()
                else:
                    raise e

            self.update_progress(85)
            files_to_remove = []
            scene_dense = os.path.join(tree.openmvs, 'scene_dense.mvs')

            if pc_tile:
                log.ODM_INFO("Computing sub-scenes")

                subscene_densify_ini_file = os.path.join(tree.openmvs, 'subscene-config.ini')
                with open(subscene_densify_ini_file, 'w+') as f:
                    f.write("Optimize = 0\nEstimation Geometric Iters = 0\nMin Views Filter = 1\n")

                subscene_split_failed = False
                config = [
                    "--sub-scene-area 660000", # 8000
                    # No automatic ROI: an estimated box is stored in the sub-scenes and
                    # ReconstructMesh later crops the surface to it (half the site lost).
                    "--estimate-roi 0",
                    "--max-threads %s" % _densify_threads(args, use_gpu_early),
                    '-w "%s"' % depthmaps_dir, 
                    "-v 0",
                ]
                try:
                    system.run('"%s" "%s" %s' % (context.omvs_densify_path, 
                                            openmvs_scene_file,
                                            ' '.join(config + gpu_config)))
                except system.SubprocessException as e:
                    if not _should_tile_after_openmvs_error(e.errorCode):
                        raise e
                    log.ODM_WARNING(
                        "OpenMVS sub-scene split crashed (code %s) — retrying with safer CPU/thread settings."
                        % e.errorCode
                    )
                    safe_gpu_config = ["--cuda-device -2"]
                    # Genuinely change the retry from the first attempt: force
                    # single-threaded execution (the crash above happened at
                    # args.max_concurrency threads, so re-running at the same
                    # thread count would just crash again the same way).
                    safe_config = [
                        "--sub-scene-area 660000",
                        "--estimate-roi 0",
                        "--max-threads 1",
                        '-w "%s"' % depthmaps_dir,
                        "-v 0",
                    ]
                    try:
                        system.run('"%s" "%s" %s' % (context.omvs_densify_path,
                                                openmvs_scene_file,
                                                ' '.join(safe_config + safe_gpu_config)))
                        gpu_config = safe_gpu_config
                    except system.SubprocessException as retry_error:
                        if not _should_tile_after_openmvs_error(retry_error.errorCode):
                            raise retry_error
                        log.ODM_WARNING(
                            "OpenMVS sub-scene split failed again (code %s) — falling back to a lower-resolution single-scene fuse."
                            % retry_error.errorCode
                        )
                        subscene_split_failed = True
                
                scene_files = glob.glob(os.path.join(tree.openmvs, "scene_[0-9][0-9][0-9][0-9].mvs"))
                if len(scene_files) == 0:
                    log.ODM_WARNING(
                        "No OpenMVS sub-scenes were produced; a safer single-scene dense fallback will be attempted."
                    )

                log.ODM_INFO("Fusing depthmaps for %s scenes" % len(scene_files))
                
                scene_ply_files = []

                for sf in scene_files:
                    p, _ = os.path.splitext(sf)
                    scene_ply_unfiltered = p + "_dense.ply"
                    scene_ply = p + "_dense_dense_filtered.ply"
                    scene_dense_mvs = p + "_dense.mvs"

                    files_to_remove += [scene_ply, sf, scene_dense_mvs, scene_ply_unfiltered]
                    scene_ply_files.append(scene_ply)

                    if not io.file_exists(scene_ply) or self.rerun():
                        # Fuse — do not hardcode --geometric-iters here; extra_config
                        # already carries it when skip_geometric is set (duplicate flags
                        # make OpenMVS abort: "option '--geometric-iters' cannot be specified more than once").
                        config = [
                            '--resolution-level %s' % int(resolution_level),
                            '--max-resolution %s' % densify_max_res,
                            "--sub-resolution-levels %s" % subres_levels,
                            '--dense-config-file "%s"' % subscene_densify_ini_file,
                            '--number-views-fuse %s' % number_views_fuse,
                            '--max-threads %s' % _densify_threads(args, use_gpu_early),
                            '--archive-type 3',
                            '--postprocess-dmaps 0',
                            '--estimate-roi 0',
                            '--crop-to-roi 0',
                            '-w "%s"' % depthmaps_dir,
                            '-v 0',
                        ] + views_args

                        try:
                            system.run('"%s" "%s" %s' % (context.omvs_densify_path, sf, ' '.join(config + gpu_config + extra_config)))
                        except Exception as ex:
                            log.ODM_WARNING("Sub-scene %s could not be reconstructed, skipping... (%s)" % (sf, ex))

                        if not io.file_exists(scene_ply_unfiltered):
                            scene_ply_files.pop()
                            log.ODM_WARNING("Could not compute PLY for subscene %s" % sf)
                        else:
                            # Filter
                            if args.pc_filter > 0:
                                system.run('"%s" "%s" --filter-point-cloud %s --estimate-roi 0 --crop-to-roi 0 -v 0 --archive-type 3 %s' % (context.omvs_densify_path, scene_dense_mvs, filter_point_th, ' '.join(gpu_config)))
                                # If ROI/filter wiped the cloud, keep the unfiltered dense PLY.
                                try:
                                    from opendm.point_cloud import ply_info
                                    uf = ply_info(scene_ply_unfiltered)
                                    ff = ply_info(scene_ply) if io.file_exists(scene_ply) else {"vertex_count": 0}
                                    if ff.get("vertex_count", 0) < max(1000, int(uf.get("vertex_count", 0) * 0.05)):
                                        log.ODM_WARNING(
                                            "Filtered subscene %s kept only %s/%s points — using unfiltered dense PLY"
                                            % (sf, ff.get("vertex_count", 0), uf.get("vertex_count", 0))
                                        )
                                        if io.file_exists(scene_ply):
                                            os.remove(scene_ply)
                                        os.replace(scene_ply_unfiltered, scene_ply)
                                except Exception as ex:
                                    log.ODM_WARNING("Could not compare filtered/unfiltered PLY: %s" % ex)
                            else:
                                # Just rename
                                log.ODM_INFO("Skipped filtering, %s --> %s" % (scene_ply_unfiltered, scene_ply))
                                os.rename(scene_ply_unfiltered, scene_ply)
                    else:
                        log.ODM_WARNING("Found existing dense scene file %s" % scene_ply)

                # Merge
                log.ODM_INFO("Merging %s scene files" % len(scene_ply_files))
                if len(scene_ply_files) == 0:
                    # Fallback: fuse the full scene without tiling (depthmaps already estimated).
                    log.ODM_WARNING(
                        "Tiled dense fusion produced no PLY — retrying a single-scene fuse "
                        "(depthmaps from the previous pass will be reused when possible)."
                    )
                    fallback_config = [
                        "--resolution-level %s" % int(resolution_level),
                        '--dense-config-file "%s"' % densify_ini_file,
                        "--max-resolution %s" % (min(densify_max_res, 1024) if subscene_split_failed else densify_max_res),
                        "--min-resolution %s" % min_resolution,
                        "--max-threads %s" % max(2, min(4, int(args.max_concurrency))),
                        "--number-views-fuse %s" % number_views_fuse,
                        "--sub-resolution-levels %s" % subres_levels,
                        "--archive-type 3",
                        "--estimate-roi 0",
                        "--crop-to-roi 0",
                        '-w "%s"' % depthmaps_dir,
                        "-v 1",
                    ]
                    try:
                        system.run(
                            '"%s" "%s" %s'
                            % (
                                context.omvs_densify_path,
                                openmvs_scene_file,
                                " ".join(fallback_config + gpu_config + extra_config),
                            )
                        )
                    except Exception as ex:
                        if not _should_tile_after_openmvs_error(getattr(ex, "errorCode", 0) or 0):
                            raise system.ExitException(
                                "Could not compute dense point cloud (tiled fuse and fallback both failed: %s)."
                                % ex
                            ) from ex
                        # One more, safer attempt: drop resolution further and
                        # fuse from only the single strongest view before giving up.
                        log.ODM_WARNING(
                            "Single-scene fallback fuse crashed (%s) — retrying once more at "
                            "a lower resolution before giving up." % ex
                        )
                        last_resort_config = [
                            "--resolution-level %s" % int(resolution_level),
                            '--dense-config-file "%s"' % densify_ini_file,
                            "--max-resolution 640",
                            "--min-resolution %s" % min_resolution,
                            "--max-threads 1",
                            "--number-views-fuse 1",
                            "--sub-resolution-levels %s" % subres_levels,
                            "--archive-type 3",
                            "--estimate-roi 0",
                            "--crop-to-roi 0",
                            '-w "%s"' % depthmaps_dir,
                            "-v 1",
                        ]
                        last_resort_gpu_config = ["--cuda-device -2"]
                        try:
                            system.run(
                                '"%s" "%s" %s'
                                % (
                                    context.omvs_densify_path,
                                    openmvs_scene_file,
                                    " ".join(last_resort_config + last_resort_gpu_config + extra_config),
                                )
                            )
                        except Exception as ex2:
                            raise system.ExitException(
                                "Could not compute dense point cloud (tiled fuse and both fallback "
                                "attempts failed: %s)." % ex2
                            ) from ex2
                    scene_dense_ply = os.path.join(tree.openmvs, "scene_dense.ply")
                    if not io.file_exists(scene_dense_ply):
                        raise system.ExitException(
                            "Could not compute dense point cloud (no PLY files available)."
                        )
                    os.replace(scene_dense_ply, tree.openmvs_model)
                    log.ODM_INFO("Fallback dense cloud: %s --> %s" % (scene_dense_ply, tree.openmvs_model))
                elif len(scene_ply_files) == 1:
                    # Simply rename
                    os.replace(scene_ply_files[0], tree.openmvs_model)
                    log.ODM_INFO("%s --> %s"% (scene_ply_files[0], tree.openmvs_model))
                else:
                    # Merge
                    fast_merge_ply(scene_ply_files, tree.openmvs_model)
            else:
                def skip_filtering():
                    # Just rename
                    scene_dense_ply = os.path.join(tree.openmvs, 'scene_dense.ply')
                    if not os.path.exists(scene_dense_ply):
                        raise system.ExitException("Dense reconstruction failed. This could be due to poor georeferencing or insufficient image overlap.")

                    log.ODM_INFO("Skipped filtering, %s --> %s" % (scene_dense_ply, tree.openmvs_model))
                    os.rename(scene_dense_ply, tree.openmvs_model)

                # Filter all at once
                if args.pc_filter > 0:
                    if os.path.exists(scene_dense):
                        config = [
                            "--filter-point-cloud %s" % filter_point_th,
                            '--estimate-roi 0',
                            '--crop-to-roi 0',
                            '-i "%s"' % scene_dense,
                            "-v 0"
                        ]
                        try:
                            # Filter must not inherit densify-only flags like --geometric-iters.
                            system.run('"%s" %s' % (context.omvs_densify_path, ' '.join(config + gpu_config)))
                        except system.SubprocessException as e:
                            if _should_tile_after_openmvs_error(e.errorCode):
                                log.ODM_WARNING("OpenMVS filtering crashed/OOM, visibility checks will be skipped.")
                                skip_filtering()
                            else:
                                raise e
                    else:
                        raise system.ExitException("Cannot find scene_dense.mvs, dense reconstruction probably failed. Exiting...")
                else:
                    skip_filtering()

            _write_openmvs_dense_summary(tree, args, tree.openmvs_model, {
                "depthmap_resolution": int(depthmap_resolution),
                "resolution_level": int(resolution_level),
                "densify_max_resolution": int(densify_max_res),
                "min_resolution": int(min_resolution),
                "tiled_fusion": bool(pc_tile),
                "geometric_consistency_enabled": not bool(skip_geometric),
                "gpu_enabled_for_openmvs": bool(use_gpu),
                "densify_threads": int(densify_threads),
                "number_views_fuse": int(number_views_fuse),
                "number_views": number_views_override,
                "sub_resolution_levels": int(subres_levels),
            })

            self.update_progress(95)

            if args.optimize_disk_space:
                files = [scene_dense,
                         os.path.join(tree.openmvs, 'scene_dense.ply'),
                         os.path.join(tree.openmvs, 'scene_dense_dense_filtered.mvs'),
                         octx.path("undistorted", "tracks.csv"),
                         octx.path("undistorted", "reconstruction.json")
                        ] + files_to_remove
                for f in files:
                    if os.path.exists(f):
                        os.remove(f)
                shutil.rmtree(depthmaps_dir)
        else:
            log.ODM_WARNING('Found a valid OpenMVS reconstruction file in: %s' %
                            tree.openmvs_model)
