# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
import os
import json
import math
import shutil

import cv2
import numpy as np

from opendm import log
from opendm import io
from opendm import system
from opendm import types
from opendm.shots import get_origin
from opendm.shots import get_geojson_shots_from_opensfm
from opendm.osfm import OSFMContext
from opendm import gsd
from opendm.point_cloud import export_info_json
from opendm.cropper import Cropper
from opendm.orthophoto import get_orthophoto_vars, get_max_memory, generate_png
from opendm.tiles.tiler import generate_colored_hillshade
from opendm.utils import get_raster_stats, np_from_json
from opendm.feature_count_experiment import export_feature_count_experiment


def _camera_footprint_polygon(shot, camera, ground_z):
    """Project the image corners onto a local ground plane."""
    focal = camera.get("focal", camera.get("focal_x"))
    width = camera.get("width")
    height = camera.get("height")
    if not focal or not width or not height:
        return None

    origin = get_origin(shot)
    rotation = cv2.Rodrigues(np.asarray(shot["rotation"], dtype=float))[0]
    normalizer = float(max(width, height))
    corners = [
        (0.0, 0.0),
        (float(width), 0.0),
        (float(width), float(height)),
        (0.0, float(height)),
    ]
    polygon = []
    for u, v in corners:
        x = (u - width * 0.5) / normalizer
        y = (v - height * 0.5) / normalizer
        ray_camera = np.array([x, y, float(focal)], dtype=float)
        ray_world = rotation.T.dot(ray_camera)
        if abs(ray_world[2]) < 1e-9:
            return None
        scale = (float(ground_z) - float(origin[2])) / float(ray_world[2])
        if scale <= 0:
            return None
        point = origin + scale * ray_world
        polygon.append(point)
    return np.asarray(polygon, dtype=float)


def _write_camera_overlap_png(reconstruction_json, utm_offset, bounds, out_png, a_matrix=None, image_target_size=1400):
    """Write a standard image-footprint overlap map.

    This counts how many camera ground footprints cover each output pixel.
    It intentionally avoids dense point cloud view counts, which create noisy
    speckles in holes, trees and reconstruction fringes.
    """
    if not os.path.isfile(reconstruction_json):
        return False

    with open(reconstruction_json, "r") as f:
        reconstructions = json.load(f)
    if not reconstructions:
        return False
    rec = reconstructions[0]
    points = np.asarray([p["coordinates"] for p in rec.get("points", {}).values()], dtype=float)
    if points.shape[0] < 50:
        return False

    minx, maxx = float(bounds["minx"]), float(bounds["maxx"])
    miny, maxy = float(bounds["miny"]), float(bounds["maxy"])
    width_m = maxx - minx
    height_m = maxy - miny
    if width_m <= 0 or height_m <= 0:
        return False

    if width_m >= height_m:
        img_w = int(image_target_size)
        img_h = max(1, int(round(image_target_size * height_m / width_m)))
    else:
        img_h = int(image_target_size)
        img_w = max(1, int(round(image_target_size * width_m / height_m)))
    res_x = width_m / float(img_w)
    res_y = height_m / float(img_h)

    from scipy.spatial import cKDTree

    tree = cKDTree(points[:, :2])
    k = min(120, points.shape[0])
    count = np.zeros((img_h, img_w), dtype=np.uint16)
    used = 0
    cameras = rec.get("cameras", {})
    offset = np.asarray(utm_offset or [0.0, 0.0], dtype=float)
    matrix = np.asarray(a_matrix, dtype=float) if a_matrix is not None else None

    for shot in rec.get("shots", {}).values():
        camera = cameras.get(shot.get("camera"))
        if not camera:
            continue
        origin = get_origin(shot)
        _, idx = tree.query(origin[:2], k=k)
        ground_z = float(np.percentile(points[np.atleast_1d(idx), 2], 25.0))
        polygon = _camera_footprint_polygon(shot, camera, ground_z)
        if polygon is None:
            continue

        polygon[:, 0] += offset[0]
        polygon[:, 1] += offset[1]
        if matrix is not None:
            hom = np.hstack([polygon, np.ones((polygon.shape[0], 1))])
            polygon = matrix.dot(hom.T).T[:, :3]

        pixels = np.column_stack([
            (polygon[:, 0] - minx) / res_x,
            (maxy - polygon[:, 1]) / res_y,
        ]).round().astype(np.int32)
        mask = np.zeros_like(count, dtype=np.uint8)
        cv2.fillPoly(mask, [pixels], 1)
        count += mask
        used += 1

    if used < 3 or int(count.max()) == 0:
        return False

    rgba = np.zeros((img_h, img_w, 4), dtype=np.uint8)
    colours = {
        1: (215, 25, 28, 255),     # red
        2: (255, 140, 0, 255),     # orange
        3: (255, 220, 0, 255),     # yellow
        4: (125, 220, 40, 255),    # light green
        5: (0, 220, 0, 255),       # green
    }
    for value, colour in colours.items():
        selector = (count == value) if value < 5 else (count >= value)
        rgba[selector] = colour

    try:
        from PIL import Image, ImageDraw, ImageFont

        map_img = Image.fromarray(rgba, "RGBA")
        margin = 26
        legend_h = 92
        canvas = Image.new("RGBA", (img_w + margin * 2, img_h + margin * 2 + legend_h), (255, 255, 255, 255))
        draw = ImageDraw.Draw(canvas)
        canvas.paste(map_img, (margin, margin), map_img)
        draw.rectangle([margin, margin, margin + img_w - 1, margin + img_h - 1], outline=(80, 80, 80, 255), width=2)

        font = ImageFont.load_default()
        y = margin + img_h + 24
        x = margin + max(0, (img_w - 520) // 2)
        draw.text((x, y), "Number of overlapping images:", fill=(0, 0, 0, 255), font=font)
        x += 185
        for label, colour in [("1", colours[1]), ("2", colours[2]), ("3", colours[3]), ("4", colours[4]), ("5+", colours[5])]:
            draw.rectangle([x, y - 2, x + 24, y + 12], fill=colour, outline=(0, 0, 0, 255))
            draw.text((x + 30, y), label, fill=(0, 0, 0, 255), font=font)
            x += 62
        note = "Red/yellow areas indicate low overlap. Green areas indicate overlap of 5+ images."
        draw.text((margin, y + 34), note, fill=(0, 0, 0, 255), font=font)
        canvas.convert("RGB").save(out_png)
    except Exception:
        cv2.imwrite(out_png, cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))

    info_path = io.related_file_path(out_png, postfix=".json")
    with open(info_path, "w") as f:
        json.dump({
            "method": "camera footprint raster overlap",
            "shots_used": used,
            "max_overlap": int(count.max()),
            "mean_overlap_covered_pixels": float(count[count > 0].mean()),
            "width": img_w,
            "height": img_h,
        }, f, indent=2)
    return True

def hms(seconds):
    h = seconds // 3600
    m = seconds % 3600 // 60
    s = seconds % 3600 % 60
    if h > 0:
        return '{}h:{}m:{}s'.format(h, m, round(s, 0))
    elif m > 0:
        return '{}m:{}s'.format(m, round(s, 0))
    else:
        return '{}s'.format(round(s, 0))


def generate_point_cloud_stats(input_point_cloud, pc_info_file, rerun=False):
    if not os.path.exists(pc_info_file) or rerun:
        export_info_json(input_point_cloud, pc_info_file)

    if os.path.exists(pc_info_file):
        with open(pc_info_file, 'r') as f:
            return json.loads(f.read())

class ODMReport(types.ODM_Stage):
    def process(self, args, outputs):
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']

        if not os.path.exists(tree.odm_report): system.mkdir_p(tree.odm_report)

        log.ODM_INFO("Exporting shots.geojson")

        shots_geojson = os.path.join(tree.odm_report, "shots.geojson")
        if not io.file_exists(shots_geojson) or self.rerun():
            # Extract geographical camera shots
            if reconstruction.is_georeferenced():
                # Check if alignment has been performed (we need to transform our shots if so)
                a_matrix = None
                if io.file_exists(tree.odm_georeferencing_alignment_matrix):
                    with open(tree.odm_georeferencing_alignment_matrix, 'r') as f:
                        a_matrix = np_from_json(f.read())
                        log.ODM_INFO("Aligning shots to %s" % a_matrix)

                shots = get_geojson_shots_from_opensfm(tree.opensfm_reconstruction, utm_srs=reconstruction.get_proj_srs(), utm_offset=reconstruction.georef.utm_offset(), a_matrix=a_matrix)
            else:
                # Pseudo geo
                shots = get_geojson_shots_from_opensfm(tree.opensfm_reconstruction, pseudo_geotiff=tree.odm_orthophoto_tif)

            if shots:
                with open(shots_geojson, "w") as fout:
                    fout.write(json.dumps(shots))

                log.ODM_INFO("Wrote %s" % shots_geojson)
            else:
                log.ODM_WARNING("Cannot extract shots")
        else:
            log.ODM_WARNING('Found a valid shots file in: %s' % shots_geojson)

        camera_mappings = os.path.join(tree.odm_report, "camera_mappings.npz")
        if not io.file_exists(camera_mappings) or self.rerun():
            src_cm = os.path.join(tree.opensfm, "camera_mappings.npz")
            if io.file_exists(src_cm):
                shutil.copy(src_cm, camera_mappings)
                log.ODM_INFO("Copied %s --> %s" % (src_cm, camera_mappings))
            else:
                log.ODM_WARNING("Cannot copy camera mappings")
        else:
            log.ODM_WARNING("Found a valid camera mappings file in: %s" % camera_mappings)
        
        
        if args.skip_report:
            # Stop right here
            log.ODM_WARNING("Skipping report generation as requested")
            return

        # Augment OpenSfM stats file with our own stats
        odm_stats_json = os.path.join(tree.odm_report, "stats.json")
        octx = OSFMContext(tree.opensfm)
        osfm_stats_json = octx.path("stats", "stats.json")
        codem_stats_json = octx.path("stats", "codem", "registration.json")
        odm_stats = None
        point_cloud_file = None
        views_dimension = None

        if not os.path.exists(odm_stats_json) or self.rerun():
            if os.path.exists(osfm_stats_json):
                with open(osfm_stats_json, 'r') as f:
                    odm_stats = json.loads(f.read())

                # Add point cloud stats
                if os.path.exists(tree.odm_georeferencing_model_laz):
                    point_cloud_file = tree.odm_georeferencing_model_laz
                    views_dimension = "UserData"

                    # pc_info_file should have been generated by cropper
                    pc_info_file = os.path.join(tree.odm_georeferencing, "odm_georeferenced_model.info.json")
                    odm_stats['point_cloud_statistics'] = generate_point_cloud_stats(tree.odm_georeferencing_model_laz, pc_info_file, self.rerun())
                else:
                    ply_pc = os.path.join(tree.odm_filterpoints, "point_cloud.ply")
                    if os.path.exists(ply_pc):
                        point_cloud_file = ply_pc
                        views_dimension = "views"

                        pc_info_file = os.path.join(tree.odm_filterpoints, "point_cloud.info.json")
                        odm_stats['point_cloud_statistics'] = generate_point_cloud_stats(ply_pc, pc_info_file, self.rerun())
                    else:
                        log.ODM_WARNING("No point cloud found")

                # No dense cloud when it was not selected for this run.
                if 'point_cloud_statistics' in odm_stats:
                    odm_stats['point_cloud_statistics']['dense'] = not args.fast_orthophoto

                # Add runtime stats
                total_time = (system.now_raw() - outputs['start_time']).total_seconds()
                odm_stats['odm_processing_statistics'] = {
                    'total_time': total_time,
                    'total_time_human': hms(total_time),
                    'average_gsd': gsd.opensfm_reconstruction_average_gsd(octx.recon_file(), use_all_shots=reconstruction.has_gcp()),
                }
                odm_stats['application'] = {
                    'name': 'Parallax3D',
                    'report_title': 'Parallax3D Quality Report',
                }

                # Add CODEM stats
                if os.path.exists(codem_stats_json):
                    with open(codem_stats_json, 'r') as f:
                        odm_stats['align'] = json.loads(f.read())

                with open(odm_stats_json, 'w') as f:
                    f.write(json.dumps(odm_stats))
            else:
                log.ODM_WARNING("Cannot generate report, OpenSfM stats are missing")
        else:
            log.ODM_WARNING("Reading existing stats %s" % odm_stats_json)
            with open(odm_stats_json, 'r') as f:
                odm_stats = json.loads(f.read())

        # Generate overlap diagram
        if odm_stats.get('point_cloud_statistics') and point_cloud_file and views_dimension:
            bounds = odm_stats['point_cloud_statistics'].get('stats', {}).get('bbox', {}).get('native', {}).get('bbox')
            if bounds:
                image_target_size = 1400 # pixels
                osfm_stats_dir = os.path.join(tree.opensfm, "stats")
                diagram_tiff = os.path.join(osfm_stats_dir, "overlap.tif")
                diagram_png = os.path.join(osfm_stats_dir, "overlap.png")

                width = bounds.get('maxx') - bounds.get('minx')
                height = bounds.get('maxy') - bounds.get('miny')
                max_dim = max(width, height)
                resolution = float(max_dim) / float(image_target_size)
                radius = resolution * math.sqrt(2)

                # Larger radius for sparse point cloud diagram
                if not odm_stats['point_cloud_statistics']['dense']:
                    radius *= 10

                report_assets = os.path.abspath(os.path.join(os.path.dirname(__file__), "../opendm/report"))
                overlap_color_map = os.path.join(report_assets, "overlap_color_map.txt")

                bounds_file_path = os.path.join(tree.odm_georeferencing, 'odm_georeferenced_model.bounds.gpkg')
                footprint_overlap = False
                try:
                    a_matrix = None
                    if io.file_exists(tree.odm_georeferencing_alignment_matrix):
                        with open(tree.odm_georeferencing_alignment_matrix, 'r') as f:
                            a_matrix = np_from_json(f.read())
                    footprint_overlap = _write_camera_overlap_png(
                        tree.opensfm_reconstruction,
                        reconstruction.georef.utm_offset(),
                        bounds,
                        diagram_png,
                        a_matrix=a_matrix,
                        image_target_size=image_target_size,
                    )
                except Exception as e:
                    log.ODM_WARNING("Cannot generate camera-footprint overlap diagram (%s); falling back to point-cloud views." % str(e))

                if footprint_overlap:
                    log.ODM_INFO("Wrote camera-footprint overlap diagram to %s" % diagram_png)
                else:
                    system.run("pdal translate -i \"{}\" "
                                "-o \"{}\" "
                                "--writer gdal "
                                "--writers.gdal.resolution={} "
                                "--writers.gdal.data_type=uint8_t "
                                "--writers.gdal.dimension={} "
                                "--writers.gdal.output_type=max "
                                "--writers.gdal.radius={} ".format(point_cloud_file, diagram_tiff,
                                                                        resolution, views_dimension, radius))
                    if (args.crop > 0 or args.boundary) and os.path.isfile(bounds_file_path):
                        Cropper.crop(bounds_file_path, diagram_tiff, get_orthophoto_vars(args), keep_original=False)

                    system.run("gdaldem color-relief \"{}\" \"{}\" \"{}\" -of PNG -alpha".format(diagram_tiff, overlap_color_map, diagram_png))

                # Copy assets
                for asset in ["overlap_diagram_legend.png", "dsm_gradient.png"]:
                    shutil.copy(os.path.join(report_assets, asset), os.path.join(osfm_stats_dir, asset))

                # Generate previews of ortho/dsm
                if os.path.isfile(tree.odm_orthophoto_tif):
                    osfm_ortho = os.path.join(osfm_stats_dir, "ortho.png")
                    generate_png(tree.odm_orthophoto_tif, osfm_ortho, image_target_size)
                
                dems = []
                if args.dsm:
                    dems.append("dsm")
                if args.dtm:
                    dems.append("dtm")

                for dem in dems:
                    dem_file = tree.path("odm_dem", "%s.tif" % dem)
                    if os.path.isfile(dem_file):
                        # Resize first (faster)
                        resized_dem_file = io.related_file_path(dem_file, postfix=".preview")
                        for stale in (resized_dem_file + ".aux.xml",):
                            if os.path.isfile(stale):
                                try:
                                    os.remove(stale)
                                except OSError:
                                    pass
                        system.run("gdal_translate -outsize {} 0 \"{}\" \"{}\" --config GDAL_CACHEMAX {}%".format(image_target_size, dem_file, resized_dem_file, get_max_memory()))

                        log.ODM_INFO("Computing raster stats for %s" % resized_dem_file)
                        dem_stats = get_raster_stats(resized_dem_file)
                        if len(dem_stats) > 0:
                            odm_stats[dem + '_statistics'] = dem_stats[0]

                        osfm_dem = os.path.join(osfm_stats_dir, "%s.png" % dem)
                        colored_dem, hillshade_dem, colored_hillshade_dem = generate_colored_hillshade(resized_dem_file)
                        system.run("gdal_translate -outsize {} 0 -of png \"{}\" \"{}\" --config GDAL_CACHEMAX {}%".format(image_target_size, colored_hillshade_dem, osfm_dem, get_max_memory()))
                        for f in [resized_dem_file, resized_dem_file + ".aux.xml", colored_dem, hillshade_dem, colored_hillshade_dem]:
                            if os.path.isfile(f):
                                os.remove(f)
            else:
                log.ODM_WARNING("Cannot generate overlap diagram, cannot compute point cloud bounds")
        else:
            log.ODM_WARNING("Cannot generate overlap diagram, point cloud stats missing")

        if odm_stats is not None:
            odm_stats['application'] = {
                'name': 'Parallax3D',
                'report_title': 'Parallax3D Quality Report',
            }
            export_feature_count_experiment(tree, args, odm_stats)

        parallax_report = os.path.join(tree.odm_report, "parallax3d_report.pdf")
        # Parallax3D's own report generator. The previous one lived inside
        # SuperBuild/install/bin/opensfm and was therefore replaced by every
        # rebuild, and it reported a thinner set of figures than a survey
        # deliverable needs. If it fails for any reason, fall back to the
        # OpenSfM report rather than finishing a run with no report at all.
        try:
            from opendm import parallax_report as p3d_report

            p3d_report.export_report(
                tree.root_path,
                os.path.join(tree.opensfm, "stats"),
                parallax_report,
                odm_stats,
            )
            log.ODM_INFO("Wrote Parallax3D quality report to %s" % parallax_report)
        except Exception as e:
            log.ODM_WARNING("Parallax3D report failed (%s); using the OpenSfM report instead." % str(e))
            octx.export_report(parallax_report, odm_stats, self.rerun())

        legacy_report = os.path.join(tree.odm_report, "report.pdf")
        if os.path.exists(legacy_report):
            try:
                os.remove(legacy_report)
            except OSError:
                pass
