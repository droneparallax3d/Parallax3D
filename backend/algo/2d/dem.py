# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM), file stages/odm_dem.py,
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
# SPDX-License-Identifier: AGPL-3.0-or-later
import os, json, math
from shutil import copyfile

from opendm import io
from opendm import log
from opendm import system
from opendm import context
from opendm import types
from opendm import gsd
from opendm.dem import commands, utils
from opendm.cropper import Cropper
from opendm import pseudogeo
from opendm.tiles.tiler import generate_dem_tiles
from opendm.cogeo import convert_to_cogeo
from opendm.utils import add_raster_meta_tags


class ODMDEMStage(types.ODM_Stage):
    def process(self, args, outputs):
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']

        dem_input = tree.odm_georeferencing_model_laz
        pc_model_found = io.file_exists(dem_input)
        ignore_resolution = False
        pseudo_georeference = False
        
        if not reconstruction.is_georeferenced():
            log.ODM_WARNING("Not georeferenced, using ungeoreferenced point cloud...")
            ignore_resolution = True
            pseudo_georeference = True

        resolution = gsd.cap_resolution(args.dem_resolution, tree.opensfm_reconstruction, 
                                        gsd_scaling=1.0,
                                        ignore_gsd=args.ignore_gsd,
                                        ignore_resolution=ignore_resolution and args.ignore_gsd,
                                        has_gcp=reconstruction.has_gcp())

        log.ODM_INFO('Create DSM: ' + str(args.dsm))
        log.ODM_INFO('Create DTM: ' + str(args.dtm))
        log.ODM_INFO('DEM input file {0} found: {1}'.format(dem_input, str(pc_model_found)))

        # define paths and create working directories
        odm_dem_root = tree.path('odm_dem')
        if not io.dir_exists(odm_dem_root):
            system.mkdir_p(odm_dem_root)

        progress = 20
        self.update_progress(progress)

        # Do we need to process anything here?
        if (args.dsm or args.dtm) and pc_model_found:
            dsm_output_filename = os.path.join(odm_dem_root, 'dsm.tif')
            dtm_output_filename = os.path.join(odm_dem_root, 'dtm.tif')
            dem_summary = {
                "status": "RUNNING",
                "input_point_cloud": dem_input,
                "resolution_cm_per_pixel": resolution,
                "requested_resolution_cm_per_pixel": args.dem_resolution,
                "gapfill_steps": args.dem_gapfill_steps,
                "decimation": args.dem_decimation,
                "products_requested": {
                    "dsm": bool(args.dsm),
                    "dtm": bool(args.dtm),
                },
                "products": {},
                "warnings": [],
            }

            if (args.dtm and not io.file_exists(dtm_output_filename)) or \
                (args.dsm and not io.file_exists(dsm_output_filename)) or \
                self.rerun():

                products = []

                if args.dsm or (args.dtm and args.dem_euclidean_map): products.append('dsm')
                if args.dtm: products.append('dtm')

                radius_steps = commands.get_dem_radius_steps(tree.filtered_point_cloud_stats, args.dem_gapfill_steps, resolution)
                dem_summary["radius_steps_m"] = radius_steps

                for product in products:
                    try:
                        commands.create_dem(
                            dem_input,
                            product,
                            output_type='idw' if product == 'dtm' else 'max',
                            radiuses=list(map(str, radius_steps)),
                            gapfill=args.dem_gapfill_steps > 0,
                            outdir=odm_dem_root,
                            resolution=resolution / 100.0,
                            decimation=args.dem_decimation,
                            max_workers=args.max_concurrency,
                            with_euclidean_map=args.dem_euclidean_map,
                            max_tiles=None if reconstruction.has_geotagged_photos() else math.ceil(len(reconstruction.photos) / 2)
                        )
                    except Exception as e:
                        # DTM with no class-2 ground points must not kill orthophoto / DSM.
                        if product == 'dtm':
                            log.ODM_WARNING(
                                "Skipping DTM (%s). Turn DTM off in settings, or fix point-cloud "
                                "ground classification (--pc-classify). Continuing with DSM/orthophoto."
                                % e
                            )
                            continue
                        raise

                    dem_geotiff_path = os.path.join(odm_dem_root, "{}.tif".format(product))
                    bounds_file_path = os.path.join(tree.odm_georeferencing, 'odm_georeferenced_model.bounds.gpkg')

                    if not io.file_exists(dem_geotiff_path):
                        log.ODM_WARNING("Expected DEM missing after create_dem: %s" % dem_geotiff_path)
                        continue

                    if args.crop > 0 or args.boundary:
                        # Crop DEM
                        Cropper.crop(bounds_file_path, dem_geotiff_path, utils.get_dem_vars(args), keep_original=not args.optimize_disk_space)

                    if pseudo_georeference:
                        pseudogeo.add_pseudo_georeferencing(dem_geotiff_path)
                    
                    add_raster_meta_tags(dem_geotiff_path, reconstruction, tree, embed_gcp_meta=not outputs['large'])
                    product_diag = commands.write_dem_diagnostics(
                        dem_geotiff_path,
                        odm_dem_root,
                        product,
                        parameters={
                            "input_point_cloud": dem_input,
                            "output_type": "idw" if product == "dtm" else "max",
                            "radiuses_m": radius_steps,
                            "gapfill": args.dem_gapfill_steps > 0,
                            "resolution_m_per_pixel": resolution / 100.0,
                            "decimation": args.dem_decimation,
                            "cropped": bool(args.crop > 0 or args.boundary),
                            "pseudo_georeference": bool(pseudo_georeference),
                        },
                    )
                    dem_summary["products"][product] = product_diag
                    for warning in product_diag.get("raster", {}).get("warnings", []) or []:
                        dem_summary["warnings"].append("%s:%s" % (product.upper(), warning))

                    if args.tiles:
                        generate_dem_tiles(dem_geotiff_path, tree.path("%s_tiles" % product), args.max_concurrency, resolution)
                    
                    if args.cog:
                        convert_to_cogeo(dem_geotiff_path, max_workers=args.max_concurrency)

                    progress += 40
                    self.update_progress(progress)
            else:
                log.ODM_WARNING('Found existing outputs in: %s' % odm_dem_root)
                for product, path in (("dsm", dsm_output_filename), ("dtm", dtm_output_filename)):
                    if (product == "dsm" and args.dsm) or (product == "dtm" and args.dtm):
                        if io.file_exists(path):
                            dem_summary["products"][product] = commands.write_dem_diagnostics(
                                path,
                                odm_dem_root,
                                product,
                                parameters={
                                    "input_point_cloud": dem_input,
                                    "reused_existing_output": True,
                                    "resolution_m_per_pixel": resolution / 100.0,
                                },
                            )

            # Topographic contour lines, traced from whichever elevation
            # raster this run actually produced. Bare-earth DTM is preferred
            # because that is what topographic contours are supposed to
            # describe; the DSM is used only when no DTM exists, and the
            # source is recorded in the output so the Contours screen can say
            # which one the lines came from rather than implying bare earth.
            #
            # This runs independently of the DSM/DTM (re)generation branch
            # above, so a project whose rasters already exist from an earlier
            # run still gets its contours the next time this stage runs,
            # without needing a full reprocess. Interval and index interval
            # are left to the generator's adaptive defaults here; the Contours
            # screen can regenerate on demand with user-chosen values.
            contour_source_path = None
            contour_source_label = None
            if args.dtm and io.file_exists(dtm_output_filename):
                contour_source_path = dtm_output_filename
                contour_source_label = "DTM"
            elif args.dsm and io.file_exists(dsm_output_filename):
                contour_source_path = dsm_output_filename
                contour_source_label = "DSM"

            if getattr(args, "skip_contours", False):
                log.ODM_INFO("Contours are pending for this run; DSM/DTM rasters were generated without contour tracing.")
                dem_summary["contours"] = {"generated": False, "reason": "SKIP_CONTOURS"}
            elif contour_source_path:
                contours_output_path = tree.path("odm_contours.geojson")
                if not io.file_exists(contours_output_path) or self.rerun():
                    try:
                        contour_result = commands.create_contours(
                            contour_source_path,
                            contours_output_path,
                            source_label=contour_source_label,
                        )
                        dem_summary["contours"] = {
                            "source": contour_source_label,
                            "path": contour_result,
                            "generated": bool(contour_result),
                        }
                    except Exception as e:
                        # Never let a contour problem take down a run that has
                        # already produced its DSM/DTM/orthophoto.
                        log.ODM_WARNING("Could not generate contours: %s" % str(e))
                        dem_summary.setdefault("warnings", []).append("CONTOUR_GENERATION_FAILED")
            else:
                log.ODM_WARNING("No DSM/DTM available, skipping contour generation")
                dem_summary["contours"] = {"generated": False, "reason": "NO_DSM_OR_DTM_AVAILABLE"}

            dem_summary["status"] = "OK_WITH_WARNINGS" if dem_summary.get("warnings") else "OK"
            summary_path = os.path.join(odm_dem_root, "dem_generation_summary.json")
            try:
                with open(summary_path, "w", encoding="utf-8") as f:
                    json.dump(dem_summary, f, indent=2)
                log.ODM_INFO("Wrote DEM generation summary: %s" % summary_path)
            except Exception as e:
                log.ODM_WARNING("Cannot write DEM generation summary: %s" % str(e))
        else:
            log.ODM_WARNING('DEM will not be generated')
