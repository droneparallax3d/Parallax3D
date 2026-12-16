# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
"""
OpenSfM related utils
"""

import os, shutil, sys, json, argparse, copy
import yaml
import numpy as np
import pyproj
from pyproj import CRS
from opendm import io
from opendm import feature_diagnostics
from opendm import log
from opendm import system
from opendm import context
from opendm import camera
from opendm import location
from opendm.photo import find_largest_photo_dims, find_largest_photo
from opensfm.large import metadataset
from opensfm.large import tools
from opensfm.actions import undistort
from opensfm.dataset import DataSet
from opensfm.types import Reconstruction
from opensfm import report
from opendm.multispectral import get_photos_by_band
from opendm.gpu import has_popsift_and_can_handle_texsize, has_gpu
from opensfm import multiview, exif
from opensfm.actions.export_geocoords import _transform

# Qualities that use one full-image DSP-SIFT pass + weak-cell retries instead of tiled detection.
# Tier shift 2026-10-22: low<-old medium, medium<-old high, high<-old ultra, ultra<-industry-standard.
FEATURE_SINGLE_PASS_QUALITIES = {"low", "high", "ultra"}

# FLANN search effort per descriptor. OpenSfM's default 20 is tuned for ~8k
# features; with 50k DSP-SIFT features it misses true neighbours (measured on
# Dhyan_ultra DSC00588-90: 20 checks -> 820 matches, 100 -> 994, 400 -> 1018).
FEATURE_QUALITY_FLANN_CHECKS = {"high": 100, "ultra": 100}  # everything else keeps 20

FEATURE_QUALITY_TARGETS = {
    "lowest": 10000,
    "low": 14000,     # old medium
    "medium": 30000,  # old high
    "high": 50000,    # old ultra
    "ultra": 72000,   # industry-standard (reference run: median 71,430 keypoints/image, full scale)
}

FEATURE_QUALITY_PROCESS_SCALE = {
    "lowest": 0.40,
    "low": 0.475,     # old medium
    "medium": 0.75,   # old high
    "high": 1.0,      # old ultra
    "ultra": 1.0,     # reference software "Keypoint scale: Full"
}

FEATURE_QUALITY_PAIR_SETTINGS = {
    "lowest": {"gps": 4, "sequence": 5, "connectivity": 1, "graph_rounds": 1},
    "low": {"gps": 5, "sequence": 6, "connectivity": 2, "graph_rounds": 1},      # old medium
    "medium": {"gps": 8, "sequence": 8, "connectivity": 2, "graph_rounds": 3},   # old high
    # Ultra: sequence 12 -> 4. Pairs 5+ apart in capture order matched poorly
    # (Dhyan_ultra: 35% of gap-6 pairs failed); the pose-based rematch after the
    # first solve adds the ones that really overlap (algo/3d/opensfm.py).
    "high": {"gps": 12, "sequence": 4, "connectivity": 3, "graph_rounds": 8},   # old ultra
    # reference software AutoAerial: Sequential 2 + triangle (GPS) pairs, then rematch.
    "ultra": {"gps": 12, "sequence": 2, "connectivity": 3, "graph_rounds": 8},
}

FEATURE_QUALITY_RANSAC_SETTINGS = {
    "lowest": {"confidence": 0.995, "max_iterations": 1000},
    "low": {"confidence": 0.995, "max_iterations": 1000},      # old medium
    "medium": {"confidence": 0.999, "max_iterations": 2000},   # old high
    "high": {"confidence": 0.999, "max_iterations": 2000},     # old ultra
    "ultra": {"confidence": 0.999, "max_iterations": 2000},
}


def feature_target_for_quality(feature_quality):
    return FEATURE_QUALITY_TARGETS.get((feature_quality or "medium").lower(), FEATURE_QUALITY_TARGETS["medium"])


def feature_quality_label(feature_quality):
    quality = (feature_quality or "medium").lower()
    if quality == "ultra":
        return "ULTRA HIGH"
    if quality == "lowest":
        return "LOW"
    return quality.upper()


class OSFMContext:
    def __init__(self, opensfm_project_path):
        self.opensfm_project_path = opensfm_project_path
    
    def run(self, command):
        # Prefer the current interpreter + opensfm_main.py so Windows gets a real
        # exit code (the extensionless bash wrapper does not).
        main_py = os.path.join(context.opensfm_path, 'bin', 'opensfm_main.py')
        if os.path.isfile(main_py):
            system.run('"%s" -X utf8 "%s" %s "%s"' %
                       (sys.executable, main_py, command, self.opensfm_project_path))
            return
        osfm_bin = os.path.join(context.opensfm_path, 'bin', 'opensfm')
        if sys.platform == 'win32':
            bat = osfm_bin + '.bat'
            if os.path.isfile(bat):
                osfm_bin = bat
        system.run('"%s" %s "%s"' %
                    (osfm_bin, command, self.opensfm_project_path))

    def is_reconstruction_done(self):
        tracks_file = os.path.join(self.opensfm_project_path, 'tracks.csv')
        reconstruction_file = os.path.join(self.opensfm_project_path, 'reconstruction.json')

        return io.file_exists(tracks_file) and io.file_exists(reconstruction_file)

    def create_tracks(self, rerun=False):
        tracks_file = os.path.join(self.opensfm_project_path, 'tracks.csv')
        rs_file = self.path('rs_done.txt')

        if not io.file_exists(tracks_file) or rerun:
            self.run('create_tracks')
        else:
            log.ODM_WARNING('Found a valid OpenSfM tracks file in: %s' % tracks_file)

    def reconstruct(self, rolling_shutter_correct=False, merge_partial=False, rerun=False):
        reconstruction_file = os.path.join(self.opensfm_project_path, 'reconstruction.json')
        if not io.file_exists(reconstruction_file) or rerun:
            self.run('reconstruct')
            if merge_partial:
                self.check_merge_partial_reconstructions()
        else:
            log.ODM_WARNING('Found a valid OpenSfM reconstruction file in: %s' % reconstruction_file)

        # Check that a reconstruction file has been created
        if not self.reconstructed():
            raise system.ExitException("The program could not process this dataset using the current settings. "
                            "Check that the images have enough overlap, "
                            "that there are enough recognizable features "
                            "and that the images are in focus. "
                            "The program will now exit.")

        if rolling_shutter_correct:
            rs_file = self.path('rs_done.txt')

            if not io.file_exists(rs_file) or rerun:
                self.run('rs_correct')

                log.ODM_INFO("Re-running the reconstruction pipeline")

                self.match_features(True)
                self.create_tracks(True)
                self.reconstruct(rolling_shutter_correct=False, merge_partial=merge_partial, rerun=True)

                self.touch(rs_file)
            else:
                log.ODM_WARNING("Rolling shutter correction already applied")

    def check_merge_partial_reconstructions(self):
        if self.reconstructed():
            data = DataSet(self.opensfm_project_path)
            reconstructions = data.load_reconstruction()
            tracks_manager = data.load_tracks_manager()

            if len(reconstructions) > 1:
                log.ODM_WARNING("Multiple reconstructions detected (%s), this might be an indicator that some areas did not have sufficient overlap" % len(reconstructions))
                log.ODM_INFO("Attempting merge")

                merged = Reconstruction()
                merged.set_reference(reconstructions[0].reference)

                for ix_r, rec in enumerate(reconstructions):
                    if merged.reference != rec.reference:
                        # Should never happen
                        continue

                    log.ODM_INFO("Merging reconstruction %s" % ix_r)

                    for camera in rec.cameras.values():
                        merged.add_camera(camera)

                    for point in rec.points.values():
                        try:
                            new_point = merged.create_point(point.id, point.coordinates)
                            new_point.color = point.color
                        except RuntimeError as e:
                            log.ODM_WARNING("Cannot merge point id %s (%s)" % (point.id, str(e)))
                            continue

                    for shot in rec.shots.values():
                        merged.add_shot(shot)
                        try:
                            obsdict = tracks_manager.get_shot_observations(shot.id)
                        except RuntimeError:
                            log.ODM_WARNING("Shot id %s missing from tracks_manager!" % shot.id)
                            continue
                        for track_id, obs in obsdict.items():
                            if track_id in merged.points:
                                merged.add_observation(shot.id, track_id, obs)

                data.save_reconstruction([merged])

    # Config keys that decide what features and matches look like. If any of
    # them differs, kept features/matches would not match the new settings.
    _FEATURE_CONFIG_PREFIXES = ("feature_", "sift_", "matching_", "matcher_", "lowes_ratio", "hahog_",
                                "flann_", "bow_", "vlad_", "processes", "read_processes", "depthmap_")

    def _feature_config_lines(self):
        # Compared as parsed values, not text: a config rewritten by
        # update_config() (yaml.dump) spells the same settings differently
        # ("true" vs "yes", float formatting, key order).
        try:
            with open(self.get_config_file_path(), "r", encoding="utf-8", errors="replace") as f:
                cfg = yaml.safe_load(f) or {}
        except Exception:
            return None
        keep = {}
        for key, value in cfg.items():
            key = str(key)
            if key.startswith(self._FEATURE_CONFIG_PREFIXES) and not key.startswith(("processes", "read_processes", "depthmap_")):
                if isinstance(value, float) and value.is_integer():
                    value = int(value)
                keep[key] = value
        return keep

    def _restore_kept_features(self, kept, old_feature_config):
        """Put parked features/matches back if the rebuilt config still
        describes the same features; otherwise drop them so they are redone."""
        if not kept:
            return
        park = os.path.dirname(next(iter(kept.values())))
        new_feature_config = self._feature_config_lines()
        same = old_feature_config is not None and old_feature_config == new_feature_config
        if not same and old_feature_config is not None and new_feature_config is not None:
            changed = sorted(k for k in set(old_feature_config) | set(new_feature_config)
                             if old_feature_config.get(k) != new_feature_config.get(k))
            log.ODM_INFO("Feature settings that changed: %s" % ", ".join(changed[:12]))
        if same and "features" in kept:
            for name, src in kept.items():
                target = self.path(*name.split("/"))
                system.mkdir_p(os.path.dirname(target))
                shutil.move(src, target)
            self.kept_features = True
            log.ODM_INFO("Reusing features and matches from the previous run (only the GCPs changed)")
        else:
            log.ODM_WARNING("Feature settings changed since the previous run -- features and matches will be recomputed")
        shutil.rmtree(park, ignore_errors=True)

    def setup(self, args, images_path, reconstruction, append_config = [], rerun=False, keep_features=False):
        """
        Setup a OpenSfM project
        """
        self.kept_features = False
        kept = {}
        old_feature_config = None
        if rerun and keep_features and io.dir_exists(self.opensfm_project_path):
            # Re-solve with the same photos: park features + matches while the
            # project is rebuilt, and put them back once the new config agrees.
            old_feature_config = self._feature_config_lines()
            park = self.opensfm_project_path.rstrip("/\\") + "_kept"
            if io.dir_exists(park):
                shutil.rmtree(park, ignore_errors=True)
            for name in ("features", "matches"):
                src = self.path(name)
                if io.dir_exists(src):
                    system.mkdir_p(park)
                    dst = os.path.join(park, name)
                    shutil.move(src, dst)
                    kept[name] = dst
            # The reports that describe those features and matches (keypoints
            # per image, pairs attempted/verified) are what the report and the
            # diagnostics are built from. They must travel with them, or the
            # reused run shows 0 keypoints and 0 pairs.
            if "features" in kept:
                for rel in ("reports/features", "reports/matches.json"):
                    src = self.path(*rel.split("/"))
                    if os.path.exists(src):
                        dst = os.path.join(park, rel.replace("/", "__"))
                        shutil.move(src, dst)
                        kept[rel] = dst

        if rerun and io.dir_exists(self.opensfm_project_path):
            shutil.rmtree(self.opensfm_project_path)

        if not io.dir_exists(self.opensfm_project_path):
            system.mkdir_p(self.opensfm_project_path)

        list_path = os.path.join(self.opensfm_project_path, 'image_list.txt')
        # Stale lists from Docker (/datasets/...) or moved folders break feature extraction.
        if io.file_exists(list_path) and not rerun:
            if not self._image_list_paths_valid(list_path, images_path, reconstruction):
                log.ODM_WARNING(
                    "OpenSfM image_list.txt has invalid/outdated image paths — regenerating"
                )
                rerun_list = True
                for stale in ("exif", "features", "matches"):
                    stale_path = self.path(stale)
                    if io.dir_exists(stale_path):
                        shutil.rmtree(stale_path, ignore_errors=True)
                for stale_file in ("tracks.csv", "reconstruction.json", "reference_lla.json"):
                    p = self.path(stale_file)
                    if io.file_exists(p):
                        try:
                            os.remove(p)
                        except OSError:
                            pass
            else:
                rerun_list = False
        else:
            rerun_list = False

        if not io.file_exists(list_path) or rerun or rerun_list:

            if reconstruction.multi_camera:
                photos = get_photos_by_band(reconstruction.multi_camera, args.primary_band)
                if len(photos) < 1:
                    raise Exception("Not enough images in selected band %s" % args.primary_band.lower())
                log.ODM_INFO("Reconstruction will use %s images from %s band" % (len(photos), args.primary_band.lower()))
            else:
                photos = reconstruction.photos

            # create file list
            num_zero_alt = 0
            has_alt = True
            has_gps = False
            with open(list_path, 'w') as fout:
                for photo in photos:
                    if photo.altitude is None:
                        has_alt = False
                    elif photo.altitude == 0:
                        num_zero_alt += 1
                    if photo.latitude is not None and photo.longitude is not None:
                        has_gps = True

                    fout.write('%s\n' % os.path.join(images_path, photo.filename))
            
            # check 0 altitude images percentage when has_alt is True
            if has_alt and num_zero_alt / len(photos) > 0.05:
                log.ODM_WARNING("More than 5% of images have zero altitude, this might be an indicator that the images have no altitude information")
                has_alt = False

            # check for image_groups.txt (split-merge)
            image_groups_file = os.path.join(args.project_path, "image_groups.txt")
            if 'split_image_groups_is_set' in args:
                image_groups_file = os.path.abspath(args.split_image_groups)

            if io.file_exists(image_groups_file):
                dst_groups_file = os.path.join(self.opensfm_project_path, "image_groups.txt")
                io.copy(image_groups_file, dst_groups_file)
                log.ODM_INFO("Copied %s to %s" % (image_groups_file, dst_groups_file))
        
            # check for cameras
            if args.cameras:
                try:
                    camera_overrides = camera.get_opensfm_camera_models(args.cameras)
                    with open(os.path.join(self.opensfm_project_path, "camera_models_overrides.json"), 'w') as f:
                        f.write(json.dumps(camera_overrides))
                    log.ODM_INFO("Wrote camera_models_overrides.json to OpenSfM directory")
                except Exception as e:
                    log.ODM_WARNING("Cannot set camera_models_overrides.json: %s" % str(e))

            # Check image masks
            masks = []
            for p in photos:
                if p.mask is not None:
                    masks.append((p.filename, os.path.join(images_path, p.mask)))
            
            if masks:
                log.ODM_INFO("Found %s image masks" % len(masks))
                with open(os.path.join(self.opensfm_project_path, "mask_list.txt"), 'w') as f:
                    for fname, mask in masks:
                        f.write("{} {}\n".format(fname, mask))
            
            # Compute feature_process_size
            feature_process_size = 2048 # default

            feature_quality = (args.feature_quality or "medium").lower()
            target_keypoints = feature_target_for_quality(feature_quality)

            max_dims = find_largest_photo_dims(photos)

            if max_dims is not None:
                w, h = max_dims
                max_dim = max(w, h)
                log.ODM_INFO("Maximum photo dimensions: %spx" % str(max_dim))

                lower_limit = 320
                upper_limit = max_dim if feature_quality in ("high", "ultra") else min(4480, max_dim)
                megapixels = (w * h) / 1e6
                multiplier = 1
                    
                if megapixels < 2:
                    multiplier = 2
                elif megapixels > 42:
                    multiplier = 0.5
                
                factor = min(1, FEATURE_QUALITY_PROCESS_SCALE.get(feature_quality, FEATURE_QUALITY_PROCESS_SCALE["medium"]) * multiplier)
                feature_process_size = min(upper_limit, max(lower_limit, int(max_dim * factor)))
                log.ODM_INFO("Photo dimensions for feature extraction: %ipx" % feature_process_size)
            else:
                log.ODM_WARNING("Cannot compute max image dimensions, going with defaults")

            # create config file for OpenSfM
            pair_settings = FEATURE_QUALITY_PAIR_SETTINGS.get(
                feature_quality,
                FEATURE_QUALITY_PAIR_SETTINGS["medium"],
            )
            if args.matcher_neighbors > 0:
                matcher_graph_rounds = 0
                matcher_neighbors = args.matcher_neighbors
            else:
                matcher_graph_rounds = pair_settings["graph_rounds"]
                matcher_neighbors = pair_settings["gps"]
            sequence_neighbors = pair_settings["sequence"]
            connectivity_neighbors = pair_settings["connectivity"]
            
            # Always use matcher-neighbors if less than 4 pictures
            if len(photos) <= 3:
                matcher_graph_rounds = 0
                matcher_neighbors = 3
                sequence_neighbors = 3
                connectivity_neighbors = 1

            config = [
                "use_exif_size: no",
                "flann_algorithm: KDTREE", # more stable, faster than KMEANS
                "flann_checks: %s" % FEATURE_QUALITY_FLANN_CHECKS.get(feature_quality, 20),
                "feature_process_size: %s" % feature_process_size,
                "feature_min_frames: %s" % target_keypoints,
                "feature_target_frames: %s" % target_keypoints,
                "feature_max_frames: %s" % max(target_keypoints, int(target_keypoints * 1.25)),
                "feature_grid_selection: yes",
                "feature_grid_cols: 8",
                "feature_grid_rows: 6",
                "feature_tile_detection: yes",
                "feature_single_pass_detection: %s" % ("yes" if feature_quality in FEATURE_SINGLE_PASS_QUALITIES else "no"),
                "feature_tile_overlap: 0.08",
                "feature_tile_candidate_multiplier: 1.5",
                "feature_difficult_region_detection: yes",
                "feature_difficult_region_min_tile_ratio: 0.35",
                "feature_difficult_region_max_extra_fraction: 0.25",
                "feature_difficult_region_clahe_clip_limit: 1.6",
                "feature_difficult_region_clahe_grid_size: 8",
                "feature_difficult_region_min_stddev: 4.0",
                "feature_difficult_region_min_laplacian: 2.0",
                "feature_difficult_region_dedupe_radius: 2.0",
                "processes: %s" % args.max_concurrency,
                "matching_gps_neighbors: %s" % matcher_neighbors,
                "matching_gps_distance: 0",
                "matching_sequence_neighbors: %s" % sequence_neighbors,
                "matching_connectivity_neighbors: %s" % connectivity_neighbors,
                "matching_graph_rounds: %s" % matcher_graph_rounds,
                # Pruning preserves GPS neighbours and candidate-graph connectivity;
                # OpenSfM skips it when complete GPS metadata is unavailable.
                "matching_prune_far_pairs: %s" % ("yes" if feature_quality in {"low", "medium", "high", "ultra"} else "no"),
                "optimize_camera_parameters: %s" % ('no' if args.use_fixed_camera_params else 'yes'),
                "reconstruction_algorithm: %s" % (args.sfm_algorithm),
                "undistorted_image_format: tif",
                "bundle_outlier_filtering_type: AUTO",
                "sift_peak_threshold: 0.066",
                "sift_octave_layers: 4",
                "sift_sigma: 1.6",
                "align_orientation_prior: vertical",
                "triangulation_type: ROBUST",
                "retriangulation_ratio: 2",
                "robust_matching_confidence: %s" % FEATURE_QUALITY_RANSAC_SETTINGS.get(feature_quality, FEATURE_QUALITY_RANSAC_SETTINGS["medium"])["confidence"],
                "robust_matching_max_iterations: %s" % FEATURE_QUALITY_RANSAC_SETTINGS.get(feature_quality, FEATURE_QUALITY_RANSAC_SETTINGS["medium"])["max_iterations"],
                "robust_matching_min_inlier_ratio: 0.08",
                "robust_matching_spatial_check: yes",
                "robust_matching_spatial_grid_cols: 4",
                "robust_matching_spatial_grid_rows: 4",
                "robust_matching_min_spatial_coverage: 0.08",
                "robust_matching_min_spatial_cells: 2",
                # --gps-accuracy (args.gps_accuracy, default 3m) was being parsed
                # and stored in options.json but never actually written into
                # OpenSfM's own config.yaml, so bundle adjustment fell back to
                # OpenSfM's own internal default GPS sigma instead of ours --
                # this is a real config-passthrough bug, not a tuning choice.
                # Without it, GPS barely constrains camera positions, which is
                # exactly what produced ~110m GPS RMS (up to ~200m per shot)
                # against a genuine ODM run's ~14m RMS on the same dataset.
                "gps_accuracy: %s" % args.gps_accuracy,
            ]
            
            if args.matcher_order > 0:
                if not reconstruction.is_georeferenced():
                    config.append("matching_order_neighbors: %s" % args.matcher_order)
                else:
                    log.ODM_WARNING("Georeferenced reconstruction, ignoring --matcher-order")

            if args.camera_lens != 'auto':
                config.append("camera_projection_type: %s" % args.camera_lens.upper())

            matcher_type = args.matcher_type
            feature_type = args.feature_type.upper()

            osfm_matchers = {
                "bow": "WORDS",
                "flann": "FLANN",
                "bruteforce": "BRUTEFORCE"
            }

            if not has_gps and not 'matcher_type_is_set' in args:
                log.ODM_INFO("No GPS information, using BOW matching by default (you can override this by setting --matcher-type explicitly)")
                matcher_type = "bow"

            if matcher_type == "bow":
                # Cannot use anything other than HAHOG with BOW
                if feature_type != "HAHOG":
                    log.ODM_WARNING("Using BOW matching, will use HAHOG feature type, not SIFT")
                    feature_type = "HAHOG"
            
            config.append("matcher_type: %s" % osfm_matchers[matcher_type])

            # GPU acceleration?
            if feature_type == "SIFT":
                log.ODM_INFO("Checking for GPU as using SIFT for extracting features")
                if has_gpu(args) and max_dims is not None:
                    w, h = max_dims
                    if w > h:
                        h = int((h / w) * feature_process_size)
                        w = int(feature_process_size)
                    else:
                        w = int((w / h) * feature_process_size)
                        h = int(feature_process_size)
                    
                    if has_popsift_and_can_handle_texsize(w, h):
                        log.ODM_INFO("Using GPU for extracting SIFT features")
                        feature_type = "SIFT_GPU"
                        self.gpu_sift_feature_extraction = True
                    else:
                        log.ODM_INFO("Using CPU for extracting SIFT features as texture size is too large or GPU SIFT is not available")
            
            config.append("feature_type: %s" % feature_type)

            log.ODM_INFO("Feature Quality: %s" % feature_quality_label(feature_quality))
            log.ODM_INFO("Target Keypoints/Image: %s" % target_keypoints)
            log.ODM_INFO("Feature Type: %s" % ("DSP-SIFT" if feature_type == "DSPSIFT" else feature_type))
            log.ODM_INFO("Matcher Type: %s" % osfm_matchers[matcher_type])
            log.ODM_INFO("SfM Algorithm: %s" % args.sfm_algorithm)
            log.ODM_INFO(
                "Difficult Region Feature Support: conservative CLAHE second-pass on low-density SIFT tiles"
            )
            log.ODM_INFO(
                "Pair Selection: sequence_neighbors=%s, gps_soft_neighbors=%s, graph_rounds=%s, connectivity_neighbors=%s"
                % (sequence_neighbors, matcher_neighbors, matcher_graph_rounds, connectivity_neighbors)
            )

            if has_alt:
                log.ODM_INFO("Altitude data detected, enabling it for GPS alignment")
                config.append("use_altitude_tag: yes")

            gcp_path = reconstruction.gcp.gcp_path
            if has_alt or gcp_path:
                config.append("align_method: auto")
            else:
                config.append("align_method: orientation_prior")
            
            if args.use_hybrid_bundle_adjustment:
                log.ODM_INFO("Enabling hybrid bundle adjustment")
                config.append("bundle_interval: 100")          # Bundle after adding 'bundle_interval' cameras
                config.append("bundle_new_points_ratio: 1.2")  # Bundle when (new points) / (bundled points) > bundle_new_points_ratio
                config.append("local_bundle_radius: 1")        # Max image graph distance for images to be included in local bundle adjustment
            else:
                # Keep incremental reconstruction locally optimized as each
                # camera is added. Final staged global BA still runs below in
                # OpenSfM; this only restores OpenSfM's local BA neighborhood
                # instead of letting newly added poses drift until a sparse
                # retriangulation or final global solve.
                config.append("local_bundle_radius: 3")
                config.append("local_bundle_min_common_points: 20")
                config.append("local_bundle_max_shots: 30")

            log.ODM_INFO(
                "Bundle Adjustment: staged=%s, local_radius=%s, outlier_filter=AUTO, loss=OpenSfM default, gps_accuracy=%s"
                % (
                    "yes",
                    "1" if args.use_hybrid_bundle_adjustment else "3",
                    args.gps_accuracy,
                )
            )
                
            if gcp_path:
                config.append("bundle_use_gcp: yes")
                try:
                    from opendm import gcp_accuracy

                    for key, value in gcp_accuracy.solve_config(os.path.dirname(self.opensfm_project_path)).items():
                        config.append("%s: %s" % (key, value))
                except Exception as e:
                    log.ODM_WARNING("GCP accuracy not applied: %s" % str(e))
                # GCPs fix WHERE the model sits, but a few GCPs (often all in
                # one part of the site) cannot hold its SHAPE: with the photo
                # GPS switched off, the block bends away from the GCPs, so the
                # GPS-only run was relatively right and the GCP run is wrong
                # both ways. The photo GPS is therefore kept in the bundle,
                # through OpenSfM's GPS-bias compensation: the constant
                # offset between the GPS frame and the GCP frame (a different
                # base coordinate, an ellipsoidal/orthometric height mix-up,
                # tens of metres) is estimated as a similarity and removed, so
                # the GPS only constrains the shape and no longer fights the
                # GCPs over the position. PARALLAX3D_GCP_GPS=off restores the
                # old GCP-only bundle.
                gcp_gps = os.environ.get("PARALLAX3D_GCP_GPS", "bias").strip().lower()
                if args.force_gps or (has_gps and gcp_gps != "off"):
                    config.append("bundle_use_gps: yes")
                    config.append("bundle_compensate_gps_bias: yes")
                    log.ODM_INFO("GCP run: photo GPS kept in the bundle with GPS-bias compensation "
                                 "(GPS holds the block's shape, GCPs hold its position)")
                else:
                    config.append("bundle_use_gps: no")
                    
                # Marks are stored the way the GCP editor shows a photo (EXIF
                # applied); OpenSfM reads raw image pixels. Turn the marks of
                # EXIF-rotated photos on the way in, or they land far from the
                # target and that GCP is dropped from the solve as an outlier.
                from opendm import gcp_orientation

                gcp_orientation.write_for_opensfm(gcp_path, self.path("gcp_list.txt"),
                                                  getattr(reconstruction, "photos", None))
            
            config = config + append_config

            # write config file
            log.ODM_INFO(config)
            config_filename = self.get_config_file_path()
            with open(config_filename, 'w') as fout:
                fout.write("\n".join(config))
            
            # We impose our own reference_lla
            if reconstruction.is_georeferenced():
                self.write_reference_lla(reconstruction.georef.utm_east_offset, reconstruction.georef.utm_north_offset, reconstruction.georef.proj4())

            self._restore_kept_features(kept, old_feature_config)
        else:
            log.ODM_WARNING("%s already exists, not rerunning OpenSfM setup" % list_path)
            # Keep runtime-sensitive config in sync even when setup is skipped
            # (a rerun on the same project can otherwise keep the old heavy
            # Medium settings and spend 30+ minutes in matching again).
            try:
                feature_quality = (args.feature_quality or "medium").lower()
                photos = (
                    get_photos_by_band(reconstruction.multi_camera, args.primary_band)
                    if reconstruction.multi_camera
                    else reconstruction.photos
                )
                target_keypoints = feature_target_for_quality(feature_quality)
                max_dims = find_largest_photo_dims(photos)
                feature_process_size = 2048
                if max_dims is not None:
                    w, h = max_dims
                    max_dim = max(w, h)
                    lower_limit = 320
                    upper_limit = max_dim if feature_quality in ("high", "ultra") else min(4480, max_dim)
                    megapixels = (w * h) / 1e6
                    multiplier = 2 if megapixels < 2 else (0.5 if megapixels > 42 else 1)
                    factor = min(
                        1,
                        FEATURE_QUALITY_PROCESS_SCALE.get(feature_quality, FEATURE_QUALITY_PROCESS_SCALE["medium"])
                        * multiplier,
                    )
                    feature_process_size = min(upper_limit, max(lower_limit, int(max_dim * factor)))
                pair_settings = FEATURE_QUALITY_PAIR_SETTINGS.get(
                    feature_quality,
                    FEATURE_QUALITY_PAIR_SETTINGS["medium"],
                )
                matcher_neighbors = args.matcher_neighbors if args.matcher_neighbors > 0 else pair_settings["gps"]
                matcher_graph_rounds = 0 if args.matcher_neighbors > 0 else pair_settings["graph_rounds"]
                sequence_neighbors = pair_settings["sequence"]
                connectivity_neighbors = pair_settings["connectivity"]
                ransac_settings = FEATURE_QUALITY_RANSAC_SETTINGS.get(
                    feature_quality,
                    FEATURE_QUALITY_RANSAC_SETTINGS["medium"],
                )
                self.update_config({
                    'processes': int(args.max_concurrency),
                    'feature_process_size': int(feature_process_size),
                    'feature_min_frames': int(target_keypoints),
                    'feature_target_frames': int(target_keypoints),
                    'feature_max_frames': max(int(target_keypoints), int(target_keypoints * 1.25)),
                    'feature_single_pass_detection': feature_quality in FEATURE_SINGLE_PASS_QUALITIES,
                    'flann_checks': int(FEATURE_QUALITY_FLANN_CHECKS.get(feature_quality, 20)),
                    'matching_gps_neighbors': int(matcher_neighbors),
                    'matching_sequence_neighbors': int(sequence_neighbors),
                    'matching_connectivity_neighbors': int(connectivity_neighbors),
                    'matching_graph_rounds': int(matcher_graph_rounds),
                    'robust_matching_confidence': float(ransac_settings["confidence"]),
                    'robust_matching_max_iterations': int(ransac_settings["max_iterations"]),
                })
            except Exception as e:
                log.ODM_WARNING("Could not update OpenSfM runtime config: %s" % e)

    @staticmethod
    def _parse_image_list_line(line: str) -> str:
        """
        One absolute/relative image path per line (ODM writes full paths).
        Do NOT split on whitespace — Windows folders often contain spaces
        (e.g. 'Camera Raw_tagged'), which would truncate to '…\\Camera'.
        """
        return (line or "").strip()

    def _image_list_paths_valid(self, list_path, images_path, reconstruction):
        """False when image_list.txt points at missing files (e.g. old Docker /datasets paths)."""
        try:
            checked = 0
            with open(list_path, "r", encoding="utf-8", errors="ignore") as fin:
                for line in fin:
                    rel = self._parse_image_list_line(line)
                    if not rel:
                        continue
                    checked += 1
                    # OpenSfM opens this path as written — basename fallback is not enough.
                    if not os.path.isfile(rel):
                        log.ODM_WARNING("Missing image from image_list.txt: %s" % rel)
                        return False
            if checked == 0:
                return False
            # Prefer lists that live under the current dataset images folder.
            images_norm = os.path.normcase(os.path.normpath(images_path))
            with open(list_path, "r", encoding="utf-8", errors="ignore") as fin:
                first_line = self._parse_image_list_line(fin.readline())
            if first_line:
                first_dir = os.path.normcase(os.path.normpath(os.path.dirname(first_line)))
                if first_dir != images_norm:
                    log.ODM_WARNING(
                        "image_list.txt points to %s but dataset images are in %s"
                        % (first_dir, images_norm)
                    )
                    return False
            return True
        except Exception as e:
            log.ODM_WARNING("Could not validate image_list.txt: %s" % e)
            return False

    def get_config_file_path(self):
        return os.path.join(self.opensfm_project_path, 'config.yaml')

    def reconstructed(self):
        if not io.file_exists(self.path("reconstruction.json")):
            return False
        
        with open(self.path("reconstruction.json"), 'r') as f:
            return f.readline().strip() != "[]"

    def extract_metadata(self, rerun=False):
        metadata_dir = self.path("exif")
        if not io.dir_exists(metadata_dir) or rerun:
            self.run('extract_metadata')
    
    def photos_to_metadata(self, photos, rolling_shutter, rolling_shutter_readout, rerun=False):
        metadata_dir = self.path("exif")

        if io.dir_exists(metadata_dir) and not rerun:
            log.ODM_WARNING("%s already exists, not rerunning photo to metadata" % metadata_dir)
            return
        
        if io.dir_exists(metadata_dir):
            shutil.rmtree(metadata_dir)
        
        os.makedirs(metadata_dir, exist_ok=True)
        
        camera_models = {}
        data = DataSet(self.opensfm_project_path)

        for p in photos:
            d = p.to_opensfm_exif(rolling_shutter, rolling_shutter_readout)
            with open(os.path.join(metadata_dir, "%s.exif" % p.filename), 'w') as f:
                f.write(json.dumps(d, indent=4))

            camera_id = p.camera_id()
            if camera_id not in camera_models:
                camera = exif.camera_from_exif_metadata(d, data)
                camera_models[camera_id] = camera

        # Override any camera specified in the camera models overrides file.
        if data.camera_models_overrides_exists():
            overrides = data.load_camera_models_overrides()
            if "all" in overrides:
                for key in camera_models:
                    camera_models[key] = copy.copy(overrides["all"])
                    camera_models[key].id = key
            else:
                for key, value in overrides.items():
                    camera_models[key] = value
        data.save_camera_models(camera_models)

    def is_feature_matching_done(self):
        features_dir = self.path("features")
        matches_dir = self.path("matches")

        return io.dir_exists(features_dir) and io.dir_exists(matches_dir)

    def _features_complete(self, features_dir):
        """Return True when every image in image_list.txt has a .features.npz file."""
        list_path = self.path("image_list.txt")
        if not io.file_exists(list_path) or not io.dir_exists(features_dir):
            return False
        missing = 0
        total = 0
        with open(list_path, "r", encoding="utf-8", errors="ignore") as fin:
            for line in fin:
                image = self._parse_image_list_line(line)
                if not image:
                    continue
                total += 1
                name = os.path.basename(image)
                feat = os.path.join(features_dir, name + ".features.npz")
                if not os.path.isfile(feat):
                    missing += 1
        if total == 0:
            return False
        if missing:
            log.ODM_WARNING(
                "Incomplete OpenSfM features: %s/%s images missing feature files — will re-extract"
                % (missing, total)
            )
            return False
        return True

    def feature_matching(self, rerun=False):
        features_dir = self.path("features")

        features_ok = io.dir_exists(features_dir) and self._features_complete(features_dir)
        if io.dir_exists(features_dir) and not features_ok and not rerun:
            log.ODM_WARNING("Removing incomplete features directory: %s" % features_dir)
            shutil.rmtree(features_dir, ignore_errors=True)
            # Matches that referenced missing features are also invalid.
            matches_dir = self.path("matches")
            if io.dir_exists(matches_dir):
                shutil.rmtree(matches_dir, ignore_errors=True)

        if not io.dir_exists(features_dir) or rerun or not features_ok:
            try:
                self.run('detect_features')
            except system.SubprocessException as e:
                # Sometimes feature extraction by GPU can fail
                # for various reasons, so before giving up
                # we try to fallback to CPU
                if hasattr(self, 'gpu_sift_feature_extraction'):
                    log.ODM_WARNING("GPU SIFT extraction failed, maybe the graphics card is not supported? Attempting fallback to CPU")
                    self.update_config({'feature_type': "SIFT"})
                    if os.path.exists(features_dir):
                        shutil.rmtree(features_dir)
                    self.run('detect_features')
                else:
                    raise e
            if not self._features_complete(features_dir):
                raise system.ExitException(
                    "Feature extraction failed or incomplete. Check that image paths in "
                    "opensfm/image_list.txt point to real files, then try again."
                )
            self._export_feature_diagnostics()
        else:
            log.ODM_WARNING('Detect features already done: %s exists' % features_dir)
            self._export_feature_diagnostics()

        self.match_features(rerun)

    def _export_feature_diagnostics(self):
        """Write feature_summary.json / feature_details.csv (detected + retained
        keypoints per image). Pure instrumentation -- never fail a run over it."""
        try:
            feature_diagnostics.export_feature_diagnostics(self.opensfm_project_path)
        except Exception as e:
            log.ODM_WARNING("Could not export feature diagnostics: %s" % str(e))

    def match_features(self, rerun=False):
        matches_dir = self.path("matches")
        if not io.dir_exists(matches_dir) or rerun:
            self.run('match_features')
        else:
            log.ODM_WARNING('Match features already done: %s exists' % matches_dir)

    def align_reconstructions(self, rerun):
        alignment_file = self.path('alignment_done.txt')
        if not io.file_exists(alignment_file) or rerun:
            log.ODM_INFO("Aligning submodels...")
            meta_data = metadataset.MetaDataSet(self.opensfm_project_path)
            reconstruction_shots = tools.load_reconstruction_shots(meta_data)
            transformations = tools.align_reconstructions(reconstruction_shots,
                                            tools.partial_reconstruction_name,
                                            False)
            tools.apply_transformations(transformations)

            self.touch(alignment_file)
        else:
            log.ODM_WARNING('Found a alignment done progress file in: %s' % alignment_file)

    def touch(self, file):
        with open(file, 'w') as fout:
            fout.write("Done!\n")

    def path(self, *paths):
        return os.path.join(self.opensfm_project_path, *paths)

    def extract_cameras(self, output, rerun=False):
        if not os.path.exists(output) or rerun:
            try:
                reconstruction_file = self.path("reconstruction.json")
                with open(output, 'w') as fout:
                    fout.write(json.dumps(camera.get_cameras_from_opensfm(reconstruction_file), indent=4))
            except Exception as e:
                log.ODM_WARNING("Cannot export cameras to %s. %s." % (output, str(e)))
        else:
            log.ODM_INFO("Already extracted cameras")
    
    def convert_and_undistort(self, rerun=False, imageFilter=None, image_list=None, runId="nominal"):
        log.ODM_INFO("Undistorting %s ..." % self.opensfm_project_path)
        done_flag_file = self.path("undistorted", "%s_done.txt" % runId)

        if not io.file_exists(done_flag_file) or rerun:
            ds = DataSet(self.opensfm_project_path)

            if image_list is not None:
                ds._set_image_list(image_list)

            undistort.run_dataset(ds, "reconstruction.json", 
                                  0, None, "undistorted", imageFilter)
            
            self.touch(done_flag_file)
        else:
            log.ODM_WARNING("Already undistorted (%s)" % runId)

    def restore_reconstruction_backup(self):
        if os.path.exists(self.recon_backup_file()):
            # This time export the actual reconstruction.json
            # (containing only the primary band)
            if os.path.exists(self.recon_file()):
                os.remove(self.recon_file())
            os.replace(self.recon_backup_file(), self.recon_file())
            log.ODM_INFO("Restored reconstruction.json")

    def backup_reconstruction(self):
        if os.path.exists(self.recon_backup_file()):
            os.remove(self.recon_backup_file())
            
        log.ODM_INFO("Backing up reconstruction")
        shutil.copyfile(self.recon_file(), self.recon_backup_file())

    def recon_backup_file(self):
        return self.path("reconstruction.backup.json")
    
    def recon_file(self):
        return self.path("reconstruction.json")

    def add_shots_to_reconstruction(self, p2s):
        with open(self.recon_file()) as f:
            reconstruction = json.loads(f.read())

        # Augment reconstruction.json
        for recon in reconstruction:
            shots = recon['shots']
            sids = list(shots)
            
            for shot_id in sids:
                secondary_photos = p2s.get(shot_id)
                if secondary_photos is None:
                    log.ODM_WARNING("Cannot find secondary photos for %s" % shot_id)
                    continue

                for p in secondary_photos:
                    shots[p.filename] = shots[shot_id]

        with open(self.recon_file(), 'w') as f:
            f.write(json.dumps(reconstruction))


    def update_config(self, cfg_dict):
        cfg_file = self.get_config_file_path()
        log.ODM_INFO("Updating %s" % cfg_file)
        if os.path.exists(cfg_file):
            try:
                with open(cfg_file) as fin:
                    cfg = yaml.safe_load(fin)
                for k, v in cfg_dict.items():
                    cfg[k] = v
                    log.ODM_INFO("%s: %s" % (k, v))
                with open(cfg_file, 'w') as fout:
                    fout.write(yaml.dump(cfg, default_flow_style=False))
            except Exception as e:
                log.ODM_WARNING("Cannot update configuration file %s: %s" % (cfg_file, str(e)))
        else:
            log.ODM_WARNING("Tried to update configuration, but %s does not exist." % cfg_file)

    def export_stats(self, rerun=False):
        log.ODM_INFO("Export reconstruction stats")
        stats_path = self.path("stats", "stats.json")
        if not os.path.exists(stats_path) or rerun:
            self.run("compute_statistics --diagram_max_points 100000")
        else:
            log.ODM_WARNING("Found existing reconstruction stats %s" % stats_path)

    def export_report(self, report_path, odm_stats, rerun=False):
        log.ODM_INFO("Exporting report to %s" % report_path)

        osfm_report_path = self.path("stats", "report.pdf")
        if not os.path.exists(report_path) or rerun:
            data = DataSet(self.opensfm_project_path)
            pdf_report = report.Report(data, odm_stats)
            pdf_report.generate_report()
            pdf_report.save_report("report.pdf")
            
            if os.path.exists(osfm_report_path):
                if os.path.exists(report_path):
                    os.unlink(report_path)
                shutil.move(osfm_report_path, report_path)
            else:
                log.ODM_WARNING("Report could not be generated")
        else:
            log.ODM_WARNING("Report %s already exported" % report_path)
    
    def write_reference_lla(self, offset_x, offset_y, proj4):
        reference_lla = self.path("reference_lla.json")

        longlat = CRS.from_epsg("4326")
        lon, lat = location.transform2(CRS.from_proj4(proj4), longlat, offset_x, offset_y)

        with open(reference_lla, 'w') as f:
            f.write(json.dumps({
                'latitude': lat,
                'longitude': lon,
                'altitude': 0.0
            }, indent=4))
        
        log.ODM_INFO("Wrote reference_lla.json")

    def ground_control_points(self, proj4):
        """
        Load ground control point information.
        """
        gcp_stats_file = self.path("stats", "ground_control_points.json")

        if not io.file_exists(gcp_stats_file):
            return []
        
        gcps_stats = {}
        try:
            with open(gcp_stats_file) as f:
                gcps_stats = json.loads(f.read())
        except:
            log.ODM_INFO("Cannot parse %s" % gcp_stats_file)

        if not gcps_stats:
            return []
        
        ds = DataSet(self.opensfm_project_path)
        reference = ds.load_reference()
        projection = pyproj.Proj(proj4)

        result = []
        for gcp in gcps_stats:
            geocoords = _transform(gcp['coordinates'], reference, projection)
            result.append({
                'id': gcp['id'],
                'observations': gcp['observations'],
                'coordinates': geocoords,
                'error': gcp['error']
            })

        return result
    

    def name(self):
        return os.path.basename(os.path.abspath(self.path("..")))

def get_submodel_argv(args, submodels_path = None, submodel_name = None):
    """
    Gets argv for a submodel starting from the args passed to the application startup.
    Additionally, if project_name, submodels_path and submodel_name are passed, the function
    handles the <project name> value and --project-path detection / override.
    When all arguments are set to None, --project-path and project name are always removed.

    :return the same as argv, but removing references to --split, 
        setting/replacing --project-path and name
        removing --rerun-from, --rerun, --rerun-all, --sm-cluster
        removing --pc-las, --pc-csv, --pc-ept, --tiles flags (processing these is wasteful)
        adding --orthophoto-cutline
        adding --dem-euclidean-map
        adding --skip-3dmodel (split-merge does not support 3D model merging)
        tweaking --crop if necessary (DEM merging makes assumption about the area of DEMs and their euclidean maps that require cropping. If cropping is skipped, this leads to errors.)
        removing --gcp (the GCP path if specified is always "gcp_list.txt")
        reading the contents of --cameras
        reading the contents of --boundary
    """
    assure_always = ['orthophoto_cutline', 'dem_euclidean_map', 'skip_3dmodel', 'skip_report']
    remove_always = ['split', 'split_overlap', 'rerun_from', 'rerun', 'gcp', 'end_with', 'sm_cluster', 'rerun_all', 'pc_csv', 'pc_las', 'pc_ept', 'tiles', 'copy-to', 'cog']
    read_json_always = ['cameras', 'boundary']

    argv = sys.argv

    # Startup script (/path/to/run.py)
    startup_script = argv[0]

    # On Windows, make sure we always invoke the "run.bat" file
    if sys.platform == 'win32':
        startup_script_dir = os.path.dirname(startup_script)
        startup_script = os.path.join(startup_script_dir, "run")

    result = [startup_script] 

    args_dict = vars(args).copy()
    set_keys = [k[:-len("_is_set")] for k in args_dict.keys() if k.endswith("_is_set")]

    # Handle project name and project path (special case)
    if "name" in set_keys:
        del args_dict["name"]
        set_keys.remove("name")

    if "project_path" in set_keys:
        del args_dict["project_path"]
        set_keys.remove("project_path")

    # Remove parameters
    set_keys = [k for k in set_keys if k not in remove_always]

    # Assure parameters
    for k in assure_always:
        if not k in set_keys:
            set_keys.append(k)
            args_dict[k] = True
    
    # Read JSON always
    for k in read_json_always:
        if k in set_keys:
            try:
                if isinstance(args_dict[k], str):
                    args_dict[k] = io.path_or_json_string_to_dict(args_dict[k])
                if isinstance(args_dict[k], dict):
                    args_dict[k] = json.dumps(args_dict[k])
            except ValueError as e:
                log.ODM_WARNING("Cannot parse/read JSON: {}".format(str(e)))

    # Handle crop (cannot be zero for split/merge)
    if "crop" in set_keys:
        crop_value = float(args_dict["crop"])
        if crop_value == 0:
            crop_value = 0.015625
        args_dict["crop"] = crop_value

    # Populate result
    for k in set_keys:
        result.append("--%s" % k.replace("_", "-"))
        
        # No second value for booleans
        if isinstance(args_dict[k], bool) and args_dict[k] == True:
            continue
        
        result.append(str(args_dict[k]))
    
    if submodels_path:
        result.append("--project-path")
        result.append(submodels_path)

    if submodel_name:
        result.append(submodel_name)

    return result

def get_submodel_args_dict(args):
    submodel_argv = get_submodel_argv(args)
    result = {}

    i = 0
    while i < len(submodel_argv):
        arg = submodel_argv[i]
        next_arg = None if i == len(submodel_argv) - 1 else submodel_argv[i + 1]

        if next_arg and arg.startswith("--"):
            if next_arg.startswith("--"):
                result[arg[2:]] = True
            else:
                result[arg[2:]] = next_arg
                i += 1
        elif arg.startswith("--"):
            result[arg[2:]] = True
        i += 1

    return result


def get_submodel_paths(submodels_path, *paths):
    """
    :return Existing paths for all submodels
    """
    result = []
    if not os.path.exists(submodels_path):
        return result

    for f in os.listdir(submodels_path):
        if f.startswith('submodel'):
            p = os.path.join(submodels_path, f, *paths) 
            if os.path.exists(p):
                result.append(p)
            else:
                log.ODM_WARNING("Missing %s from submodel %s" % (p, f))

    return result

def get_all_submodel_paths(submodels_path, *all_paths):
    """
    :return Existing, multiple paths for all submodels as a nested list (all or nothing for each submodel)
        if a single file is missing from the submodule, no files are returned for that submodel.

        (i.e. get_multi_submodel_paths("path/", "odm_orthophoto.tif", "dem.tif")) -->
                [["path/submodel_0000/odm_orthophoto.tif", "path/submodel_0000/dem.tif"],
                 ["path/submodel_0001/odm_orthophoto.tif", "path/submodel_0001/dem.tif"]]
    """
    result = []
    if not os.path.exists(submodels_path):
        return result

    for f in os.listdir(submodels_path):
        if f.startswith('submodel'):
            all_found = True

            for ap in all_paths:
                p = os.path.join(submodels_path, f, ap) 
                if not os.path.exists(p):
                    log.ODM_WARNING("Missing %s from submodel %s" % (p, f))
                    all_found = False

            if all_found:
                result.append([os.path.join(submodels_path, f, ap) for ap in all_paths])

    return result

def is_submodel(opensfm_root):
    # A bit hackish, but works without introducing additional markers / flags
    # Look at the path of the opensfm directory and see if "submodel_" is part of it
    parts = os.path.abspath(opensfm_root).split(os.path.sep)

    return (len(parts) >= 2 and parts[-2][:9] == "submodel_") or \
           os.path.isfile(os.path.join(opensfm_root, "split_merge_stop_at_reconstruction.txt")) or \
           os.path.isfile(os.path.join(opensfm_root, "features", "empty"))
