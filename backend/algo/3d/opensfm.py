# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM), file stages/run_opensfm.py,
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
# SPDX-License-Identifier: AGPL-3.0-or-later
import sys
import os
import shutil
import glob

from opendm import log
from opendm import io
from opendm import system
from opendm import context
from opendm import gsd
from opendm import point_cloud
from opendm import types
from opendm.utils import get_depthmap_resolution
from opendm.osfm import OSFMContext
from opendm import multispectral
from opendm import thermal
from opendm import nvm
from opendm.photo import find_largest_photo
from opendm import track_diagnostics
from opendm import matching_diagnostics
from opendm import gps_residuals

from opensfm.undistort import add_image_format_extension

def _export_diagnostics(label, fn):
    """Run a diagnostics exporter. Instrumentation must never abort a run."""
    try:
        fn()
    except Exception as e:
        log.ODM_WARNING("Could not export %s diagnostics: %s" % (label, str(e)))



def _rematch_enabled(args):
    """Rematch runs for High/Ultra feature quality; PARALLAX3D_REMATCH=0/1 overrides."""
    value = os.environ.get("PARALLAX3D_REMATCH", "").strip().lower()
    if value in ("0", "false", "no", "off"):
        return False
    if value in ("1", "true", "yes", "on"):
        return True
    return str(getattr(args, "feature_quality", "") or "").lower() in ("medium", "high", "ultra")

class ODMOpenSfMStage(types.ODM_Stage):
    def process(self, args, outputs):
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']
        photos = reconstruction.photos

        if not photos:
            raise system.ExitException('Not enough photos in photos array to start OpenSfM')

        octx = OSFMContext(tree.opensfm)
        # Only the GCPs changed (launcher, PARALLAX3D_GEOREF_RERUN): same
        # photos, so their features and matches are kept; the cameras are
        # re-solved with the GCPs from here on.
        keep_features = self.rerun() and os.environ.get("PARALLAX3D_GEOREF_RERUN") == "1"
        octx.setup(args, tree.dataset_raw, reconstruction=reconstruction, rerun=self.rerun(),
                   keep_features=keep_features)
        octx.photos_to_metadata(photos, args.rolling_shutter, args.rolling_shutter_readout, self.rerun())
        # Start known cameras from their calibration learned on earlier projects
        # (opendm/camera_db.py), instead of the EXIF focal and zero distortion.
        try:
            from opendm import camera_db
            camera_db.apply(tree.opensfm, args)
        except Exception as e:
            log.ODM_WARNING("Camera calibration database not applied: %s" % str(e))
        self.update_progress(20)
        octx.feature_matching(self.rerun() and not octx.kept_features)
        _export_diagnostics("matching (pre-reconstruction)",
                            lambda: matching_diagnostics.export_matching_diagnostics(tree.opensfm))
        self.update_progress(30)
        octx.create_tracks(self.rerun())
        _export_diagnostics("track (pre-reconstruction)",
                            lambda: track_diagnostics.export_track_diagnostics(tree.opensfm, include_details=False))
        recon_file = octx.path("reconstruction.json")
        recon_before = os.path.getmtime(recon_file) if os.path.isfile(recon_file) else None
        octx.reconstruct(args.rolling_shutter, reconstruction.is_georeferenced() and (not args.sfm_no_partial), self.rerun())
        solved_now = os.path.isfile(recon_file) and os.path.getmtime(recon_file) != recon_before
        if solved_now and _rematch_enabled(args):
            # Pose-based rematch: match the pairs the solved cameras show
            # overlapping but the first round never tried, then re-triangulate
            # and bundle adjust (opensfm/actions/parallax_rematch.py). It keeps
            # the previous solution if the new one is not at least as good.
            try:
                octx.run('parallax_rematch')
            except Exception as e:
                log.ODM_WARNING("Rematch step failed, keeping the first solution: %s" % str(e))
        if solved_now:
            try:
                from opendm import camera_db
                camera_db.record(tree.opensfm, args.name)
            except Exception as e:
                log.ODM_WARNING("Camera calibration database not updated: %s" % str(e))
        if solved_now and reconstruction.has_gcp():
            # GCP heights whose system was not known were used as given: tell
            # it from this solve and bring GCPs and model into the project's
            # height system (opendm/photo_heights.py).
            try:
                from opendm import photo_heights

                photo_heights.resolve_gcp_system_after_solve(
                    tree.root_path, tree.opensfm,
                    [octx.path("gcp_list.txt"), tree.odm_georeferencing_gcp_utm], log)
            except Exception as e:
                log.ODM_WARNING("GCP height system check after the solve failed: %s" % str(e))
        # GCPs are marked by hand in the GCP editor; nothing is detected
        # automatically. The first run is placed by drone GPS (relative
        # accuracy); "Reprocess with GCPs" re-solves with the user's marks.
        from opendm import gcp_quick
        if gcp_quick.enabled():
            # GCPs were edited after a finished run: re-solve the cameras with
            # them and move the existing products instead of rebuilding them.
            gcp_quick.update(tree, args, reconstruction, octx)
        octx.extract_cameras(tree.path("cameras.json"), self.rerun())

        # Track + matching diagnostics (track_summary.json, track_details.csv,
        # image_pair_graph.csv, matching summary) -- these are the numbers that
        # let a run be compared stage-by-stage against a reference report.
        _export_diagnostics("track",
                            lambda: track_diagnostics.export_track_diagnostics(tree.opensfm))
        _export_diagnostics("matching",
                            lambda: matching_diagnostics.export_matching_diagnostics(tree.opensfm))
        self.update_progress(70)

        def cleanup_disk_space():
            if args.optimize_disk_space:
                for folder in ["features", "matches", "reports"]:
                    folder_path = octx.path(folder)
                    if os.path.exists(folder_path):
                        if os.path.islink(folder_path):
                            os.unlink(folder_path)
                        else:
                            shutil.rmtree(folder_path)

        # If we find a special flag file for split/merge we stop right here
        if os.path.exists(octx.path("split_merge_stop_at_reconstruction.txt")):
            log.ODM_INFO("Stopping OpenSfM early because we found: %s" % octx.path("split_merge_stop_at_reconstruction.txt"))
            self.next_stage = None
            cleanup_disk_space()
            return

        # Stats are computed in the local CRS (before geoprojection)
        if not args.skip_report:

            # TODO: this will fail to compute proper statistics if
            # the pipeline is run with --skip-report and is subsequently
            # rerun without --skip-report a --rerun-* parameter (due to the reconstruction.json file)
            # being replaced below. It's an isolated use case.

            octx.export_stats(self.rerun())
        
        self.update_progress(75)

        # We now switch to a geographic CRS
        if reconstruction.is_georeferenced() and (not io.file_exists(tree.opensfm_topocentric_reconstruction) or self.rerun()):
            octx.run('export_geocoords --reconstruction --proj "%s" --offset-x %s --offset-y %s' % 
                (reconstruction.georef.proj4(), reconstruction.georef.utm_east_offset, reconstruction.georef.utm_north_offset))
            io.safe_move(tree.opensfm_reconstruction, tree.opensfm_topocentric_reconstruction)
            io.safe_move(tree.opensfm_geocoords_reconstruction, tree.opensfm_reconstruction)
        else:
            log.ODM_WARNING("Will skip exporting %s" % tree.opensfm_geocoords_reconstruction)

        # GPS / GCP residual diagnostics: optimized camera centre vs the image's
        # own EXIF GPS, per image, with inlier/outlier flags at the configured
        # sigmas. Measurement only -- it reports the georeferencing error, it
        # does not alter the reconstruction.
        if reconstruction.is_georeferenced():
            _export_diagnostics("GPS residual",
                                lambda: gps_residuals.export_gps_residuals(tree, reconstruction))
            _export_diagnostics("GCP residual",
                                lambda: gps_residuals.export_gcp_residuals(tree, reconstruction))

        self.update_progress(80)

        updated_config_flag_file = octx.path('updated_config.txt')

        # Make sure it's capped by the depthmap-resolution arg,
        # since the undistorted images are used for MVS
        outputs['undist_image_max_size'] = max(
            gsd.image_max_size(photos, args.orthophoto_resolution, tree.opensfm_reconstruction, ignore_gsd=args.ignore_gsd, has_gcp=reconstruction.has_gcp()),
            get_depthmap_resolution(args, photos)
        )

        if not io.file_exists(updated_config_flag_file) or self.rerun():
            octx.update_config({'undistorted_image_max_size': outputs['undist_image_max_size']})
            octx.touch(updated_config_flag_file)

        # Undistorted images will be used for texturing / MVS

        alignment_info = None
        primary_band_name = None
        largest_photo = None
        undistort_pipeline = []

        def undistort_callback(shot_id, image):
            for func in undistort_pipeline:
                image = func(shot_id, image)
            return image

        def resize_thermal_images(shot_id, image):
            photo = reconstruction.get_photo(shot_id)
            if photo.is_thermal():
                return thermal.resize_to_match(image, largest_photo)
            else:
                return image

        def radiometric_calibrate(shot_id, image):
            photo = reconstruction.get_photo(shot_id)
            if photo.is_thermal():
                return thermal.dn_to_temperature(photo, image, tree.dataset_raw)
            else:
                return multispectral.dn_to_reflectance(photo, image, use_sun_sensor=args.radiometric_calibration=="camera+sun")


        def align_to_primary_band(shot_id, image):
            photo = reconstruction.get_photo(shot_id)

            # No need to align if requested by user
            if args.skip_band_alignment:
                return image

            # No need to align primary
            if photo.band_name == primary_band_name:
                return image

            ainfo = alignment_info.get(photo.band_name)
            if ainfo is not None:
                return multispectral.align_image(image, ainfo['warp_matrix'], ainfo['dimension'])
            else:
                log.ODM_WARNING("Cannot align %s, no alignment matrix could be computed. Band alignment quality might be affected." % (shot_id))
                return image

        if reconstruction.multi_camera:
            largest_photo = find_largest_photo([p for p in photos])
            undistort_pipeline.append(resize_thermal_images)

        if args.radiometric_calibration != "none":
            undistort_pipeline.append(radiometric_calibrate)
        
        image_list_override = None

        if reconstruction.multi_camera:
            
            # Undistort only secondary bands
            primary_band_name = multispectral.get_primary_band_name(reconstruction.multi_camera, args.primary_band)
            image_list_override = [os.path.join(tree.dataset_raw, p.filename) for p in photos if p.band_name.lower() != primary_band_name.lower()]

            # We backup the original reconstruction.json, tracks.csv
            # then we augment them by duplicating the primary band
            # camera shots with each band, so that exports, undistortion,
            # etc. include all bands
            # We finally restore the original files later

            added_shots_file = octx.path('added_shots_done.txt')
            s2p, p2s = None, None

            if not io.file_exists(added_shots_file) or self.rerun():
                s2p, p2s = multispectral.compute_band_maps(reconstruction.multi_camera, primary_band_name)
                
                if not args.skip_band_alignment:
                    alignment_info = multispectral.compute_alignment_matrices(reconstruction.multi_camera, primary_band_name, tree.dataset_raw, s2p, p2s, max_concurrency=args.max_concurrency)
                else:
                    log.ODM_WARNING("Skipping band alignment")
                    alignment_info = {}
                    
                log.ODM_INFO("Adding shots to reconstruction")
                
                octx.backup_reconstruction()
                octx.add_shots_to_reconstruction(p2s)
                octx.touch(added_shots_file)

            undistort_pipeline.append(align_to_primary_band)

        octx.convert_and_undistort(self.rerun(), undistort_callback, image_list_override)

        self.update_progress(95)

        if reconstruction.multi_camera:
            octx.restore_reconstruction_backup()

            # Undistort primary band and write undistorted 
            # reconstruction.json, tracks.csv
            octx.convert_and_undistort(self.rerun(), undistort_callback, runId='primary')

        if not io.file_exists(tree.opensfm_reconstruction_nvm) or self.rerun():
            octx.run('export_visualsfm --points')
        else:
            log.ODM_WARNING('Found a valid OpenSfM NVM reconstruction file in: %s' %
                            tree.opensfm_reconstruction_nvm)
        
        if reconstruction.multi_camera:
            log.ODM_INFO("Multiple bands found")

            # Write NVM files for the various bands
            for band in reconstruction.multi_camera:
                nvm_file = octx.path("undistorted", "reconstruction_%s.nvm" % band['name'].lower())

                if not io.file_exists(nvm_file) or self.rerun():
                    img_map = {}

                    if primary_band_name is None:
                        primary_band_name = multispectral.get_primary_band_name(reconstruction.multi_camera, args.primary_band)
                    if p2s is None:
                        s2p, p2s = multispectral.compute_band_maps(reconstruction.multi_camera, primary_band_name)
                    
                    for fname in p2s:
                        
                        # Primary band maps to itself
                        if band['name'] == primary_band_name:
                            img_map[add_image_format_extension(fname, 'tif')] = add_image_format_extension(fname, 'tif')
                        else:
                            band_filename = next((p.filename for p in p2s[fname] if p.band_name == band['name']), None)

                            if band_filename is not None:
                                img_map[add_image_format_extension(fname, 'tif')] = add_image_format_extension(band_filename, 'tif')
                            else:
                                log.ODM_WARNING("Cannot find %s band equivalent for %s" % (band, fname))

                    nvm.replace_nvm_images(tree.opensfm_reconstruction_nvm, img_map, nvm_file)
                else:
                    log.ODM_WARNING("Found existing NVM file %s" % nvm_file)
                    
        # Skip dense reconstruction if necessary and export
        # sparse reconstruction instead
        if args.fast_orthophoto:
            output_file = octx.path('reconstruction.ply')

            if not io.file_exists(output_file) or self.rerun():
                octx.run('export_ply --no-cameras --point-num-views')
            else:
                log.ODM_WARNING("Found a valid PLY reconstruction in %s" % output_file)

        cleanup_disk_space()

        if args.optimize_disk_space:
            os.remove(octx.path("tracks.csv"))
            if io.file_exists(octx.recon_backup_file()):
                os.remove(octx.recon_backup_file())

            if io.dir_exists(octx.path("undistorted", "depthmaps")):
                files = glob.glob(octx.path("undistorted", "depthmaps", "*.npz"))
                for f in files:
                    os.remove(f)

            # Keep these if using OpenMVS
            if args.fast_orthophoto:
                files = [octx.path("undistorted", "tracks.csv"),
                         octx.path("undistorted", "reconstruction.json")
                        ]
                for f in files:
                    if os.path.exists(f):
                        os.remove(f)
