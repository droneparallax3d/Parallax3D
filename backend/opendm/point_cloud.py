# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
import os, sys, shutil, tempfile, math, json
from osgeo import gdal
from opendm import system
from opendm import log
from opendm import context
from opendm.system import run
from opendm import entwine
from opendm import io
from opendm.concurrency import parallel_map
from opendm.utils import double_quote
from opendm.boundary import as_polygon, as_geojson
from opendm.dem.pdal import run_pipeline
from opendm.opc import classify
from opendm.dem import commands

def is_las_healthy(input_las):
    """Cheap sanity check for a LAS/LAZ point cloud file before a caller trusts
    it as a valid, already-computed output and skips regenerating it.

    Every stage in this pipeline decides whether to reuse a previous output
    purely by file existence (opendm.io.file_exists = os.path.isfile), with no
    integrity check at all. A file left behind by an interrupted/crashed run
    (partially written, or a truncated copy) still passes that check and gets
    reused forever -- the next run's later stages (e.g. odm_dem's PDAL reader)
    then fail on it every single time with something like:
        "readers.las: VLR N(...) size too large -- flows into point data."
    This does not fully parse the file (a corrupt VLR or point-data section
    only surfaces once PDAL/laspy actually reads it), it only rules out the
    common "empty or truncated file" failure mode cheaply: a real LAS/LAZ
    file's public header always starts with the 4-byte "LASF" signature and
    is at least 227 bytes (the smallest valid LAS 1.2 header).
    """
    try:
        if not os.path.isfile(input_las) or os.path.getsize(input_las) < 227:
            return False
        with open(input_las, "rb") as f:
            return f.read(4) == b"LASF"
    except OSError:
        return False

def ply_info(input_ply):
    if not os.path.exists(input_ply):
        raise IOError("%s does not exist" % input_ply)

    # Read PLY header, check if point cloud has normals
    has_normals = False
    has_views = False
    vertex_count = 0

    with open(input_ply, 'r', errors='ignore') as f:
        line = f.readline().strip().lower()
        i = 0
        while line != "end_header":
            line = f.readline().strip().lower()
            props = line.split(" ")
            if len(props) == 3:
                if props[0] == "property" and props[2] in ["nx", "normalx", "normal_x"]:
                    has_normals = True
                if props[0] == "property" and props[2] in ["views"]:
                    has_views = True
                elif props[0] == "element" and props[1] == "vertex":
                    vertex_count = int(props[2])
            i += 1
            if i > 100:
                raise IOError("Cannot find end_header field. Invalid PLY?")
            

    return {
        'has_normals': has_normals,
        'vertex_count': vertex_count,
        'has_views': has_views,
        'header_lines': i + 1
    }


def split(input_point_cloud, outdir, filename_template, capacity, dims=None):
    log.ODM_INFO("Splitting point cloud filtering in chunks of {} vertices".format(capacity))

    if not os.path.exists(input_point_cloud):
        log.ODM_ERROR("{} does not exist, cannot split point cloud. The program will now exit.".format(input_point_cloud))
        sys.exit(1)

    if not os.path.exists(outdir):
        system.mkdir_p(outdir)

    if len(os.listdir(outdir)) != 0:
        log.ODM_ERROR("%s already contains some files. The program will now exit.".format(outdir))
        sys.exit(1)

    cmd = 'pdal split -i "%s" -o "%s" --capacity %s ' % (input_point_cloud, os.path.join(outdir, filename_template), capacity)
    
    if filename_template.endswith(".ply"):
        cmd += ("--writers.ply.sized_types=false "
                "--writers.ply.storage_mode=\"little endian\" ")
    if dims is not None:
        cmd += '--writers.ply.dims="%s"' % dims
    system.run(cmd)

    return [os.path.join(outdir, f) for f in os.listdir(outdir)]


def _point_count(point_cloud):
    if not os.path.exists(point_cloud):
        return 0
    if point_cloud.lower().endswith(".ply"):
        try:
            return int(ply_info(point_cloud).get("vertex_count", 0))
        except Exception:
            return 0

    fd, json_file = tempfile.mkstemp(suffix='.json')
    os.close(fd)
    try:
        run('pdal info --summary "{0}" > "{1}"'.format(point_cloud, json_file))
        with open(json_file, 'r') as f:
            result = json.loads(f.read())
        summary = result.get("summary", {})
        return int(summary.get("num_points", summary.get("points", 0)) or 0)
    except Exception:
        try:
            export_info_json(point_cloud, json_file)
            with open(json_file, 'r') as f:
                result = json.loads(f.read())
            stats = result.get("stats", {}).get("statistic", {})
            return int(stats.get("count", 0) or 0)
        except Exception:
            return 0
    finally:
        if os.path.exists(json_file):
            os.remove(json_file)


def _bbox_area(bounds):
    if not bounds:
        return 0.0
    width = float(bounds.get("maxx", 0) or 0) - float(bounds.get("minx", 0) or 0)
    height = float(bounds.get("maxy", 0) or 0) - float(bounds.get("miny", 0) or 0)
    return max(0.0, width) * max(0.0, height)


def _point_cloud_basic_stats(point_cloud):
    count = _point_count(point_cloud)
    bounds = {}
    try:
        bounds = get_extent(point_cloud)
    except Exception as e:
        log.ODM_WARNING("Cannot compute point cloud extent for diagnostics: %s" % str(e))
    area = _bbox_area(bounds)
    return {
        "path": point_cloud,
        "exists": os.path.exists(point_cloud),
        "point_count": int(count),
        "bbox": bounds,
        "bbox_area_xy": area,
        "density_points_per_square_meter": round(float(count) / area, 6) if area > 0 else None,
    }


def _largest_empty_regions(occupied):
    if occupied is None:
        return {"major_empty_regions": None, "largest_empty_region_cells": None}
    height, width = occupied.shape
    empty = occupied == 0
    seen = [[False] * width for _ in range(height)]
    min_component = max(25, int(0.001 * width * height))
    major = 0
    largest = 0
    for y in range(height):
        for x in range(width):
            if not empty[y, x] or seen[y][x]:
                continue
            stack = [(x, y)]
            seen[y][x] = True
            size = 0
            touches_edge = False
            while stack:
                cx, cy = stack.pop()
                size += 1
                if cx == 0 or cy == 0 or cx == width - 1 or cy == height - 1:
                    touches_edge = True
                for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
                    if 0 <= nx < width and 0 <= ny < height and empty[ny, nx] and not seen[ny][nx]:
                        seen[ny][nx] = True
                        stack.append((nx, ny))
            if not touches_edge and size >= min_component:
                major += 1
                largest = max(largest, size)
    return {"major_empty_regions": major, "largest_empty_region_cells": largest}


def _point_cloud_coverage(point_cloud, bounds, target_pixels=600):
    if not os.path.exists(point_cloud) or not bounds:
        return {"coverage_available": False}
    width = float(bounds.get("maxx", 0) or 0) - float(bounds.get("minx", 0) or 0)
    height = float(bounds.get("maxy", 0) or 0) - float(bounds.get("miny", 0) or 0)
    max_dim = max(width, height)
    if max_dim <= 0:
        return {"coverage_available": False}

    resolution = max_dim / float(target_pixels)
    radius = resolution * math.sqrt(2)
    fd, raster = tempfile.mkstemp(suffix='.tif')
    os.close(fd)
    try:
        system.run(
            'pdal translate -i "{0}" -o "{1}" --writer gdal '
            '--writers.gdal.resolution={2} --writers.gdal.dimension=Z '
            '--writers.gdal.output_type=count --writers.gdal.radius={3}'.format(
                point_cloud, raster, resolution, radius
            )
        )
        ds = gdal.Open(raster)
        if ds is None:
            return {"coverage_available": False, "coverage_warning": "GDAL_OPEN_FAILED"}
        band = ds.GetRasterBand(1)
        occupied = band.ReadAsArray()
        ds = None
        if occupied is None:
            return {"coverage_available": False, "coverage_warning": "EMPTY_RASTER"}
        total = int(occupied.size)
        valid = int((occupied > 0).sum())
        coverage = {
            "coverage_available": True,
            "grid_width": int(occupied.shape[1]),
            "grid_height": int(occupied.shape[0]),
            "grid_resolution": resolution,
            "occupied_cells": valid,
            "empty_cells": int(total - valid),
            "occupied_area_percentage": round(100.0 * valid / total, 3) if total else 0,
            "empty_area_percentage": round(100.0 * (total - valid) / total, 3) if total else 0,
        }
        coverage.update(_largest_empty_regions(occupied))
        return coverage
    except Exception as e:
        return {"coverage_available": False, "coverage_warning": str(e)}
    finally:
        if os.path.exists(raster):
            os.remove(raster)


def _filter_diagnostics_path(output_stats):
    directory = os.path.dirname(output_stats)
    return os.path.join(directory, "point_cloud_filter_diagnostics.json")


def _dense_summary_path(output_stats):
    directory = os.path.dirname(output_stats)
    return os.path.join(directory, "dense_point_cloud_summary.json")


def _write_filter_diagnostics(path, diagnostics):
    try:
        with open(path, "w") as f:
            f.write(json.dumps(diagnostics, indent=2))
        log.ODM_INFO("Wrote dense point cloud filtering diagnostics: %s" % path)
    except Exception as e:
        log.ODM_WARNING("Cannot write dense point cloud filtering diagnostics: %s" % str(e))


def _write_dense_summary(path, diagnostics):
    before = diagnostics.get("before", {}) or {}
    after = diagnostics.get("after", {}) or {}
    warnings = list(diagnostics.get("warnings", []) or [])
    before_count = int(before.get("point_count", 0) or 0)
    after_count = int(after.get("point_count", 0) or 0)
    before_cov = (before.get("coverage", {}) or {}).get("occupied_area_percentage")
    after_cov = (after.get("coverage", {}) or {}).get("occupied_area_percentage")
    removed_pct = diagnostics.get("removed_percentage", 0)
    status = diagnostics.get("status", "UNKNOWN")
    if after_count <= 0:
        warnings.append("EMPTY_FILTERED_POINT_CLOUD")
    if before_count and after_count < before_count * 0.4:
        warnings.append("FILTER_REMOVED_MORE_THAN_60_PERCENT")
    if diagnostics.get("coverage_loss_percentage_points") is not None and diagnostics.get("coverage_loss_percentage_points") > 0:
        warnings.append("FILTER_REDUCED_XY_COVERAGE")

    summary = {
        "status": status,
        "dense_input_path": diagnostics.get("input_point_cloud"),
        "filtered_output_path": diagnostics.get("output_point_cloud"),
        "point_count_before_filter": before_count,
        "point_count_after_filter": after_count,
        "removed_points": diagnostics.get("removed_points", 0),
        "removed_percentage": removed_pct,
        "density_before_points_per_square_meter": before.get("density_points_per_square_meter"),
        "density_after_points_per_square_meter": after.get("density_points_per_square_meter"),
        "coverage_before_percentage": before_cov,
        "coverage_after_percentage": after_cov,
        "coverage_loss_percentage_points": diagnostics.get("coverage_loss_percentage_points"),
        "major_empty_regions_before": (before.get("coverage", {}) or {}).get("major_empty_regions"),
        "major_empty_regions_after": (after.get("coverage", {}) or {}).get("major_empty_regions"),
        "parameters": diagnostics.get("parameters", {}),
        "warnings": sorted(set(warnings)),
        "next_stage_note": "DSM/DTM quality depends on this filtered point cloud being dense, continuous, and not over-filtered.",
    }
    try:
        with open(path, "w") as f:
            f.write(json.dumps(summary, indent=2))
        log.ODM_INFO("Wrote dense point cloud summary: %s" % path)
    except Exception as e:
        log.ODM_WARNING("Cannot write dense point cloud summary: %s" % str(e))


def filter(input_point_cloud, output_point_cloud, output_stats, standard_deviation=2.5, sample_radius=0, boundary=None, max_concurrency=1, meank=16, coverage_loss_threshold=5.0):
    """
    Filters a point cloud
    """
    if not os.path.exists(input_point_cloud):
        log.ODM_ERROR("{} does not exist. The program will now exit.".format(input_point_cloud))
        sys.exit(1)

    args = [
        '--input "%s"' % input_point_cloud,
        '--output "%s"' % output_point_cloud,
        '--concurrency %s' % max_concurrency
    ]

    if sample_radius > 0:
        log.ODM_INFO("Sampling points around a %sm radius" % sample_radius)
        args.append('--radius %s' % sample_radius)

    meank = max(1, int(meank or 16))
    standard_deviation = float(standard_deviation or 0)
    coverage_loss_threshold = max(0.0, float(coverage_loss_threshold or 0.0))
    diagnostics = {
        "input_point_cloud": input_point_cloud,
        "output_point_cloud": output_point_cloud,
        "output_stats": output_stats,
        "method": "fpcfilter statistical outlier removal with optional radius sampling and boundary crop",
        "parameters": {
            "statistical_stddev_threshold": standard_deviation,
            "mean_k_neighbors": meank,
            "sample_radius": sample_radius,
            "boundary_enabled": boundary is not None,
            "max_concurrency": max_concurrency,
            "coverage_loss_warning_threshold_percent": coverage_loss_threshold,
        },
        "before": _point_cloud_basic_stats(input_point_cloud),
    }
    diagnostics["before"]["coverage"] = _point_cloud_coverage(
        input_point_cloud, diagnostics["before"].get("bbox")
    )

    log.ODM_INFO("Filtering {} (statistical, meanK {}, standard deviation {})".format(input_point_cloud, meank, standard_deviation))
    args.append('--meank %s' % meank)
    args.append('--std %s' % standard_deviation)
    args.append('--stats "%s"' % output_stats)
    
    if boundary is not None:
        log.ODM_INFO("Boundary {}".format(boundary))
        fd, boundary_json_file = tempfile.mkstemp(suffix='.boundary.json')
        os.close(fd)
        with open(boundary_json_file, 'w') as f:
            f.write(as_geojson(boundary))
        args.append('--boundary "%s"' % boundary_json_file)

    if standard_deviation <= 0 and sample_radius <= 0 and boundary is None:
        log.ODM_INFO("Point cloud statistical filtering disabled; copying dense cloud unchanged")
        shutil.copyfile(input_point_cloud, output_point_cloud)
        diagnostics["status"] = "FILTER_DISABLED_COPY_UNCHANGED"
    else:
        system.run('"%s" %s' % (context.fpcfilter_path, " ".join(args)))

    if not os.path.exists(output_point_cloud):
        log.ODM_WARNING("{} not found, filtering has failed.".format(output_point_cloud))
        diagnostics["status"] = "FAILED_OUTPUT_MISSING"
        _write_filter_diagnostics(_filter_diagnostics_path(output_stats), diagnostics)
        _write_dense_summary(_dense_summary_path(output_stats), diagnostics)
        return

    diagnostics["after"] = _point_cloud_basic_stats(output_point_cloud)
    diagnostics["after"]["coverage"] = _point_cloud_coverage(
        output_point_cloud, diagnostics["after"].get("bbox")
    )
    before_count = int(diagnostics["before"].get("point_count", 0) or 0)
    after_count = int(diagnostics["after"].get("point_count", 0) or 0)
    removed = max(0, before_count - after_count)
    before_cov = diagnostics["before"].get("coverage", {}).get("occupied_area_percentage")
    after_cov = diagnostics["after"].get("coverage", {}).get("occupied_area_percentage")
    coverage_loss = None
    if before_cov is not None and after_cov is not None:
        coverage_loss = round(float(before_cov) - float(after_cov), 3)
    diagnostics["removed_points"] = removed
    diagnostics["removed_percentage"] = round(100.0 * removed / before_count, 3) if before_count else 0
    diagnostics["coverage_loss_percentage_points"] = coverage_loss
    diagnostics["criteria"] = {
        "statistical_outlier_or_radius_or_boundary_removed_points": removed,
        "isolated_points_removed": removed if sample_radius <= 0 and boundary is None else None,
    }
    diagnostics["status"] = diagnostics.get("status", "OK")
    diagnostics["warnings"] = []
    if coverage_loss is not None and coverage_loss > coverage_loss_threshold:
        diagnostics["warnings"].append("COVERAGE_LOSS_EXCEEDED_THRESHOLD")
        log.ODM_WARNING(
            "Dense point cloud filtering reduced occupied coverage by %.3f percentage points (threshold %.3f)."
            % (coverage_loss, coverage_loss_threshold)
        )

    # DSM/DTM holes usually start here: statistical filtering can occasionally
    # delete a spatially important slice of the dense cloud. If there is no
    # intentional boundary crop and no user-requested radius sampling, prefer a
    # complete dense cloud over a damaged filtered cloud. The candidate filtered
    # result is kept next to the output for inspection.
    destructive_statistical_filter = (
        boundary is None
        and float(sample_radius or 0) <= 0
        and before_count > 0
        and (
            (coverage_loss is not None and coverage_loss > coverage_loss_threshold)
            or after_count < before_count * 0.4
        )
    )
    if destructive_statistical_filter:
        candidate = io.related_file_path(output_point_cloud, postfix="_filtered_candidate")
        try:
            if os.path.exists(candidate):
                os.remove(candidate)
            os.replace(output_point_cloud, candidate)
            shutil.copyfile(input_point_cloud, output_point_cloud)
            diagnostics["warnings"].append("FILTER_OUTPUT_REPLACED_WITH_UNFILTERED_DENSE_CLOUD")
            diagnostics["filtered_candidate_path"] = candidate
            diagnostics["status"] = "PROTECTED_UNFILTERED_DENSE_CLOUD"
            diagnostics["after"] = _point_cloud_basic_stats(output_point_cloud)
            diagnostics["after"]["coverage"] = _point_cloud_coverage(
                output_point_cloud, diagnostics["after"].get("bbox")
            )
            after_count = int(diagnostics["after"].get("point_count", 0) or 0)
            diagnostics["removed_points"] = max(0, before_count - after_count)
            diagnostics["removed_percentage"] = round(100.0 * diagnostics["removed_points"] / before_count, 3) if before_count else 0
            diagnostics["coverage_loss_percentage_points"] = 0.0
            log.ODM_WARNING(
                "Dense point cloud filtering looked destructive; using the unfiltered dense cloud for DSM/DTM input. Candidate kept at %s"
                % candidate
            )
        except Exception as e:
            diagnostics["warnings"].append("FILTER_PROTECTION_FAILED")
            log.ODM_WARNING("Dense point cloud protection failed: %s" % str(e))
    _write_filter_diagnostics(_filter_diagnostics_path(output_stats), diagnostics)
    _write_dense_summary(_dense_summary_path(output_stats), diagnostics)


def get_spacing(stats_file, resolution_fallback=5.0):
    def fallback():
        log.ODM_WARNING("Cannot read %s, falling back to resolution estimate" % stats_file)
        return (resolution_fallback / 100.0) / 2.0

    if not os.path.isfile(stats_file):
        return fallback()
    
    with open(stats_file, 'r') as f:
        j = json.loads(f.read())
        if "spacing" in j:
            d = j["spacing"]
            if d > 0:
                return round(d, 3)
            else:
                return fallback()
        else:
            return fallback()

def export_info_json(pointcloud_path, info_file_path):
    system.run('pdal info --dimensions "X,Y,Z" "{0}" > "{1}"'.format(pointcloud_path, info_file_path))


def export_summary_json(pointcloud_path, summary_file_path):
    system.run('pdal info --summary "{0}" > "{1}"'.format(pointcloud_path, summary_file_path))

def get_extent(input_point_cloud):
    fd, json_file = tempfile.mkstemp(suffix='.json')
    os.close(fd)
    
    # Get point cloud extent
    fallback = False

    # We know PLY files do not have --summary support
    if input_point_cloud.lower().endswith(".ply"):
        fallback = True
        run('pdal info "{0}" > "{1}"'.format(input_point_cloud, json_file))

    try:
        if not fallback:
            run('pdal info --summary "{0}" > "{1}"'.format(input_point_cloud, json_file))
    except:
        fallback = True
        run('pdal info "{0}" > "{1}"'.format(input_point_cloud, json_file))

    bounds = {}
    with open(json_file, 'r') as f:
        result = json.loads(f.read())
        
        if not fallback:
            summary = result.get('summary')
            if summary is None: raise Exception("Cannot compute summary for %s (summary key missing)" % input_point_cloud)
            bounds = summary.get('bounds')
        else:
            stats = result.get('stats')
            if stats is None: raise Exception("Cannot compute bounds for %s (stats key missing)" % input_point_cloud)
            bbox = stats.get('bbox')
            if bbox is None: raise Exception("Cannot compute bounds for %s (bbox key missing)" % input_point_cloud)
            native = bbox.get('native')
            if native is None: raise Exception("Cannot compute bounds for %s (native key missing)" % input_point_cloud)
            bounds = native.get('bbox')

        if bounds is None: raise Exception("Cannot compute bounds for %s (bounds key missing)" % input_point_cloud)
        
        if bounds.get('maxx', None) is None or \
            bounds.get('minx', None) is None or \
            bounds.get('maxy', None) is None or \
            bounds.get('miny', None) is None or \
            bounds.get('maxz', None) is None or \
            bounds.get('minz', None) is None:
            raise Exception("Cannot compute bounds for %s (invalid keys) %s" % (input_point_cloud, str(bounds)))
            
    os.remove(json_file)
    return bounds


def merge(input_point_cloud_files, output_file, rerun=False):
    num_files = len(input_point_cloud_files)
    if num_files == 0:
        log.ODM_WARNING("No input point cloud files to process")
        return

    if io.file_exists(output_file):
        log.ODM_WARNING("Removing previous point cloud: %s" % output_file)
        os.remove(output_file)

    kwargs = {
        'all_inputs': " ".join(map(double_quote, input_point_cloud_files)),
        'output': output_file
    }

    system.run('lasmerge -i {all_inputs} -o "{output}"'.format(**kwargs))
   

def fast_merge_ply(input_point_cloud_files, output_file):
    # Assumes that all input files share the same header/content format
    # As the merge is a naive byte stream copy

    num_files = len(input_point_cloud_files)
    if num_files == 0:
        log.ODM_WARNING("No input point cloud files to process")
        return
    
    if io.file_exists(output_file):
        log.ODM_WARNING("Removing previous point cloud: %s" % output_file)
        os.remove(output_file)
    
    vertex_count = sum([ply_info(pcf)['vertex_count'] for pcf in input_point_cloud_files])
    master_file = input_point_cloud_files[0]
    with open(output_file, "wb") as out:
        with open(master_file, "r", errors="ignore") as fhead:
            # Copy header
            line = fhead.readline()
            out.write(line.encode('utf8'))

            i = 0
            while line.strip().lower() != "end_header":
                line = fhead.readline()
                
                # Intercept element vertex field
                if line.lower().startswith("element vertex "):
                    out.write(("element vertex %s\n" % vertex_count).encode('utf8'))
                else:
                    out.write(line.encode('utf8'))

                i += 1
                if i > 100:
                    raise IOError("Cannot find end_header field. Invalid PLY?")
            
        for ipc in input_point_cloud_files:
            i = 0
            with open(ipc, "rb") as fin:
                # Skip header
                line = fin.readline()
                while line.strip().lower() != b"end_header":
                    line = fin.readline()

                    i += 1
                    if i > 100:
                        raise IOError("Cannot find end_header field. Invalid PLY?")
                
                # Write fields
                out.write(fin.read())
    
    return output_file


def merge_ply(input_point_cloud_files, output_file, dims=None):
    num_files = len(input_point_cloud_files)
    if num_files == 0:
        log.ODM_WARNING("No input point cloud files to process")
        return

    cmd = [
        'pdal',
        'merge',
        '--writers.ply.sized_types=false',
        '--writers.ply.storage_mode="little endian"',
        ('--writers.ply.dims="%s"' % dims) if dims is not None else '',
        ' '.join(map(double_quote, input_point_cloud_files + [output_file])),
    ]

    system.run(' '.join(cmd))

def post_point_cloud_steps(args, tree, rerun=False):
    # Classify and rectify before generating derivate files
    if args.pc_classify:
        pc_classify_marker = os.path.join(tree.odm_georeferencing, 'pc_classify_done.txt')

        if not io.file_exists(pc_classify_marker) or rerun:
            log.ODM_INFO("Classifying {} using Simple Morphological Filter (1/2)".format(tree.odm_georeferencing_model_laz))
            commands.classify(tree.odm_georeferencing_model_laz,
                                args.smrf_scalar, 
                                args.smrf_slope, 
                                args.smrf_threshold, 
                                args.smrf_window
                            )

            log.ODM_INFO("Classifying {} using OpenPointClass (2/2)".format(tree.odm_georeferencing_model_laz))
            classify(tree.odm_georeferencing_model_laz, args.max_concurrency)

            ground_n = commands.count_classification(tree.odm_georeferencing_model_laz, 2)
            if ground_n < 1:
                log.ODM_WARNING(
                    "Point-cloud classification finished but no ground points (class 2) were found. "
                    "DTM will be skipped; DSM/orthophoto can still run. Check SMRF/OpenPointClass logs."
                )
            else:
                log.ODM_INFO("Ground classification OK — sample contains class-2 points")

            with open(pc_classify_marker, 'w') as f:
                f.write('Classify: smrf\n')
                f.write('Scalar: {}\n'.format(args.smrf_scalar))
                f.write('Slope: {}\n'.format(args.smrf_slope))
                f.write('Threshold: {}\n'.format(args.smrf_threshold))
                f.write('Window: {}\n'.format(args.smrf_window))
                f.write('GroundSampleHits: {}\n'.format(ground_n))
    
    if args.pc_rectify:
        commands.rectify(tree.odm_georeferencing_model_laz)

    # XYZ point cloud output
    if args.pc_csv:
        log.ODM_INFO("Creating CSV file (XYZ format)")
        
        if not io.file_exists(tree.odm_georeferencing_xyz_file) or rerun:
            system.run("pdal translate -i \"{}\" "
                "-o \"{}\" "
                "--writers.text.format=csv "
                "--writers.text.order=\"X,Y,Z\" "
                "--writers.text.keep_unspecified=false ".format(
                    tree.odm_georeferencing_model_laz,
                    tree.odm_georeferencing_xyz_file))
        else:
            log.ODM_WARNING("Found existing CSV file %s" % tree.odm_georeferencing_xyz_file)

    # LAS point cloud output
    if args.pc_las:
        log.ODM_INFO("Creating LAS file")
        
        if not io.file_exists(tree.odm_georeferencing_model_las) or rerun:
            system.run("pdal translate -i \"{}\" "
                "-o \"{}\" ".format(
                    tree.odm_georeferencing_model_laz,
                    tree.odm_georeferencing_model_las))
        else:
            log.ODM_WARNING("Found existing LAS file %s" % tree.odm_georeferencing_model_las)

    # EPT point cloud output
    if args.pc_ept:
        log.ODM_INFO("Creating Entwine Point Tile output")
        entwine.build([tree.odm_georeferencing_model_laz], tree.entwine_pointcloud, max_concurrency=args.max_concurrency, rerun=rerun)

    # COPC point clouds
    if args.pc_copc:
        log.ODM_INFO("Creating Cloud Optimized Point Cloud (COPC)")

        copc_output = io.related_file_path(tree.odm_georeferencing_model_laz, postfix=".copc")
        entwine.build_copc([tree.odm_georeferencing_model_laz], copc_output, convert_rgb_8_to_16=True)
