# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
import os
import json
import subprocess
import rasterio
import math
import shutil
import glob
import re
from collections import deque
from opendm.system import run
from opendm import point_cloud
from opendm import io
from opendm import system
from opendm.concurrency import get_max_memory
from datetime import datetime
from opendm.vendor.gdal_fillnodata import main as gdal_fillnodata
from opendm import log

from . import pdal

gdal_proximity = None

try:
    # GDAL >= 3.3
    from osgeo_utils.gdal_proximity import main as gdal_proximity
except ModuleNotFoundError:
    # GDAL <= 3.2
    try:
        from osgeo.utils.gdal_proximity import main as gdal_proximity
    except ModuleNotFoundError:
        # GDAL <= 3.0
        gdal_proximity_script = shutil.which("gdal_proximity.py")
        if gdal_proximity_script is not None:
            def gdal_proximity(args):
                subprocess.run([gdal_proximity_script] + args[1:], check=True)


def classify(lasFile, scalar, slope, threshold, window):
    start = datetime.now()

    try:
        pdal.run_pdaltranslate_smrf(lasFile, lasFile, scalar, slope, threshold, window)
    except:
        log.ODM_WARNING("Error creating classified file %s" % lasFile)

    log.ODM_INFO('Created %s in %s' % (lasFile, datetime.now() - start))
    return lasFile

def rectify(lasFile, reclassify_threshold=5, min_area=750, min_points=500):
    start = datetime.now()

    try:
        from .ground_rectification.rectify import run_rectification

        log.ODM_INFO("Rectifying {} using with [reclassify threshold: {}, min area: {}, min points: {}]".format(lasFile, reclassify_threshold, min_area, min_points))
        run_rectification(
            input=lasFile, output=lasFile, \
            reclassify_plan='median', reclassify_threshold=reclassify_threshold, \
            extend_plan='surrounding', extend_grid_distance=5, \
            min_area=min_area, min_points=min_points)

        log.ODM_INFO('Created %s in %s' % (lasFile, datetime.now() - start))
    except Exception as e:
        log.ODM_WARNING("Error rectifying ground in file %s: %s" % (lasFile, str(e)))

    return lasFile

error = None


def _sample_mask_holes(mask_band, width, height, sample_max=700):
    if width <= 0 or height <= 0:
        return {"major_hole_count": 0, "largest_hole_pixels_sampled": 0}
    scale = max(float(width) / sample_max, float(height) / sample_max, 1.0)
    sample_w = max(1, int(round(width / scale)))
    sample_h = max(1, int(round(height / scale)))
    try:
        mask = mask_band.read(
            1,
            out_shape=(sample_h, sample_w),
            resampling=rasterio.enums.Resampling.nearest,
        )
    except Exception:
        return {"major_hole_count": None, "largest_hole_pixels_sampled": None}
    if mask is None:
        return {"major_hole_count": None, "largest_hole_pixels_sampled": None}

    holes = mask == 0
    seen = [[False] * sample_w for _ in range(sample_h)]
    min_component = max(25, int(0.001 * sample_w * sample_h))
    major = 0
    largest = 0
    for y in range(sample_h):
        for x in range(sample_w):
            if not holes[y, x] or seen[y][x]:
                continue
            q = deque([(x, y)])
            seen[y][x] = True
            size = 0
            touches_edge = False
            while q:
                cx, cy = q.popleft()
                size += 1
                if cx == 0 or cy == 0 or cx == sample_w - 1 or cy == sample_h - 1:
                    touches_edge = True
                for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
                    if 0 <= nx < sample_w and 0 <= ny < sample_h and holes[ny, nx] and not seen[ny][nx]:
                        seen[ny][nx] = True
                        q.append((nx, ny))
            if not touches_edge and size >= min_component:
                major += 1
                largest = max(largest, size)
    return {"major_hole_count": major, "largest_hole_pixels_sampled": largest}


def raster_coverage_stats(path):
    result = {
        "path": path,
        "exists": os.path.isfile(path),
        "width": 0,
        "height": 0,
        "bands": 0,
        "valid_pixel_count": 0,
        "nodata_pixel_count": 0,
        "valid_percentage": None,
        "nodata_percentage": None,
        "major_hole_count": None,
        "largest_hole_pixels_sampled": None,
        "resolution_x": None,
        "resolution_y": None,
        "nodata": None,
        "warnings": [],
    }
    if not os.path.isfile(path):
        result["warnings"].append("RASTER_MISSING")
        return result

    try:
        with rasterio.open(path) as ds:
            width = int(ds.width)
            height = int(ds.height)
            result.update({"width": width, "height": height, "bands": int(ds.count)})
            result["resolution_x"] = abs(float(ds.transform.a))
            result["resolution_y"] = abs(float(ds.transform.e))
            result["nodata"] = ds.nodatavals[0] if ds.nodatavals else None
            total = width * height
            valid = 0
            for _, window in ds.block_windows(1):
                mask = ds.read_masks(1, window=window)
                valid += int((mask > 0).sum())
            nodata = max(0, total - valid)
            result["valid_pixel_count"] = valid
            result["nodata_pixel_count"] = nodata
            result["valid_percentage"] = round(100.0 * valid / total, 3) if total else 0
            result["nodata_percentage"] = round(100.0 * nodata / total, 3) if total else 0
            result.update(_sample_mask_holes(ds, width, height))
    except Exception as e:
        result["warnings"].append("RASTER_READ_FAILED")
        result["error"] = str(e)
        return result

    if result["valid_percentage"] is not None and result["valid_percentage"] < 90:
        result["warnings"].append("LOW_VALID_RASTER_COVERAGE")
    if result["major_hole_count"]:
        result["warnings"].append("INTERIOR_NODATA_HOLES")
    return result


def write_dem_diagnostics(dem_path, outdir, dem_type, parameters=None):
    diagnostics = {
        "dem_type": dem_type,
        "raster": raster_coverage_stats(dem_path),
        "parameters": parameters or {},
    }
    path = os.path.join(outdir, "%s_diagnostics.json" % dem_type)
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(diagnostics, f, indent=2)
        log.ODM_INFO("Wrote %s diagnostics: %s" % (dem_type.upper(), path))
    except Exception as e:
        log.ODM_WARNING("Cannot write %s diagnostics: %s" % (dem_type.upper(), str(e)))
    return diagnostics

def count_classification(las_file: str, classification: int = 2, sample_points: int = 250000) -> int:
    """
    Estimate how many points have the given ASPRS class (2 = ground).
    Samples up to sample_points for speed; returns 0 if none found in the sample.
    """
    if not las_file or not os.path.isfile(las_file):
        return 0
    try:
        import tempfile
        import json as _json

        meta_path = tempfile.mktemp(suffix="_cls_meta.json")
        pipe_path = tempfile.mktemp(suffix="_cls_pipe.json")
        pipe = {
            "pipeline": [
                {
                    "type": "readers.las",
                    "filename": las_file.replace("\\", "/"),
                    "count": int(sample_points),
                },
                {
                    "type": "filters.stats",
                    "dimensions": "Classification",
                    "enumerate": "Classification",
                },
                {"type": "writers.null"},
            ]
        }
        with open(pipe_path, "w", encoding="utf-8") as f:
            _json.dump(pipe, f)
        try:
            system.run(
                'pdal pipeline "%s" --metadata "%s"' % (pipe_path, meta_path),
                quiet=True,
            )
        except Exception:
            return 0
        finally:
            try:
                os.remove(pipe_path)
            except OSError:
                pass
        if not os.path.isfile(meta_path):
            return 0
        with open(meta_path, "r", encoding="utf-8", errors="ignore") as f:
            meta = _json.load(f)
        try:
            os.remove(meta_path)
        except OSError:
            pass
        stages = meta.get("stages") or {}
        stats = stages.get("filters.stats") or {}
        # enumerated counts: {"1": N, "2": M, ...}
        enumerated = stats.get("enumeration") or stats.get("counts") or {}
        if isinstance(enumerated, dict):
            # nested under Classification
            cls_map = enumerated.get("Classification") if "Classification" in enumerated else enumerated
            if isinstance(cls_map, dict):
                key = str(classification)
                if key in cls_map:
                    return int(cls_map[key])
                # some pdal versions use int keys serialized as strings already
                for k, v in cls_map.items():
                    if str(k) == key:
                        return int(v)
        for s in stats.get("statistic") or []:
            if str(s.get("name", "")).lower() == "classification":
                # If min==max==classification, all sampled points match
                if int(s.get("minimum", -1)) == classification and int(s.get("maximum", -1)) == classification:
                    return int(s.get("count") or 0)
                if int(s.get("minimum", -1)) <= classification <= int(s.get("maximum", -1)):
                    # Present somewhere in range but unknown count — treat as unknown>0
                    # so we don't block DTM; renderdem will still fail hard if empty.
                    return 1
        return 0
    except Exception as e:
        log.ODM_WARNING("Could not count classification %s in %s: %s" % (classification, las_file, e))
        return 0


def create_dem(input_point_cloud, dem_type, output_type='max', radiuses=['0.56'], gapfill=True,
                outdir='', resolution=0.1, max_workers=1, max_tile_size=4096,
                decimation=None, with_euclidean_map=False,
                apply_smoothing=True, max_tiles=None):
    """ Create DEM from multiple radii, and optionally gapfill """
    
    start = datetime.now()

    # DTM keeps only ASPRS class 2 (ground). If classify failed, renderdem sees
    # empty bounds → DEM size 2^31 and "bad allocation". Bail early with a clear error.
    if dem_type == 'dtm':
        ground = count_classification(input_point_cloud, 2)
        if ground < 1:
            raise system.ExitException(
                "DTM needs ground-classified points (ASPRS class 2), but none were found. "
                "Point-cloud classification did not mark ground — turn DTM off, or re-run "
                "with --pc-classify after fixing SMRF/OpenPointClass. DSM can still be used."
            )

    kwargs = {
        'input': input_point_cloud,
        'outdir': outdir,
        'outputType': output_type,
        'radiuses': ",".join(map(str, radiuses)),
        'resolution': resolution,
        'maxTiles': 0 if max_tiles is None else max_tiles,
        'decimation': 1 if decimation is None else decimation,
        'classification': 2 if dem_type == 'dtm' else -1,
        'tileSize': max_tile_size
    }
    system.run('renderdem "{input}" '
                '--outdir "{outdir}" '
                '--output-type {outputType} '
                '--radiuses {radiuses} '
                '--resolution {resolution} '
                '--max-tiles {maxTiles} '
                '--decimation {decimation} '
                '--classification {classification} '
                '--tile-size {tileSize} '
                '--force '.format(**kwargs), env_vars={'OMP_NUM_THREADS': max_workers})

    output_file = "%s.tif" % dem_type
    output_path = os.path.abspath(os.path.join(outdir, output_file))

    # Fetch tiles
    tiles = []
    for p in glob.glob(os.path.join(os.path.abspath(outdir), "*.tif")):
        filename = os.path.basename(p)
        m = re.match(r"^r([\d\.]+)_x\d+_y\d+\.tif", filename)
        if m is not None:
            tiles.append({'filename': p, 'radius': float(m.group(1))})

    if len(tiles) == 0:
        raise system.ExitException("No DEM tiles were generated, something went wrong")

    log.ODM_INFO("Generated %s tiles" % len(tiles))

    # Sort tiles by decreasing radius
    tiles.sort(key=lambda t: float(t['radius']), reverse=True)

    # Create virtual raster
    tiles_vrt_path = os.path.abspath(os.path.join(outdir, "tiles.vrt"))
    tiles_file_list = os.path.abspath(os.path.join(outdir, "tiles_list.txt"))
    with open(tiles_file_list, 'w') as f:
        for t in tiles:
            f.write(t['filename'] + '\n')

    run('gdalbuildvrt -input_file_list "%s" "%s" ' % (tiles_file_list, tiles_vrt_path))

    merged_vrt_path = os.path.abspath(os.path.join(outdir, "merged.vrt"))
    geotiff_small_path = os.path.abspath(os.path.join(outdir, 'tiles.small.tif'))
    geotiff_small_filled_path = os.path.abspath(os.path.join(outdir, 'tiles.small_filled.tif'))
    geotiff_path = os.path.abspath(os.path.join(outdir, 'tiles.tif'))

    # Build GeoTIFF
    kwargs = {
        'max_memory': get_max_memory(),
        'threads': max_workers if max_workers else 'ALL_CPUS',
        'tiles_vrt': tiles_vrt_path,
        'merged_vrt': merged_vrt_path,
        'geotiff': geotiff_path,
        'geotiff_small': geotiff_small_path,
        'geotiff_small_filled': geotiff_small_filled_path
    }

    if gapfill:
        # Sometimes, for some reason gdal_fillnodata.py
        # behaves strangely when reading data directly from a .VRT
        # so we need to convert to GeoTIFF first.
        # Scale to 10% size
        run('gdal_translate '
                '-co NUM_THREADS={threads} '
                '-co BIGTIFF=IF_SAFER '
                '-co COMPRESS=DEFLATE '
                '--config GDAL_CACHEMAX {max_memory}% '
                '-outsize 10% 0 '
                '"{tiles_vrt}" "{geotiff_small}"'.format(**kwargs))

        # Fill scaled
        gdal_fillnodata(['.', 
                        '-co', 'NUM_THREADS=%s' % kwargs['threads'], 
                        '-co', 'BIGTIFF=IF_SAFER',
                        '-co', 'COMPRESS=DEFLATE',
                        '--config', 'GDAL_CACHE_MAX', str(kwargs['max_memory']) + '%',
                        '-b', '1',
                        '-of', 'GTiff',
                        kwargs['geotiff_small'], kwargs['geotiff_small_filled']])
        
        # Merge filled scaled DEM with unfilled DEM using bilinear interpolation
        run('gdalbuildvrt -resolution highest -r bilinear "%s" "%s" "%s"' % (merged_vrt_path, geotiff_small_filled_path, tiles_vrt_path))
        run('gdal_translate '
            '-co NUM_THREADS={threads} '
            '-co TILED=YES '
            '-co BIGTIFF=IF_SAFER '
            '-co COMPRESS=DEFLATE '
            '--config GDAL_CACHEMAX {max_memory}% '
            '"{merged_vrt}" "{geotiff}"'.format(**kwargs))
    else:
        run('gdal_translate '
                '-co NUM_THREADS={threads} '
                '-co TILED=YES '
                '-co BIGTIFF=IF_SAFER '
                '-co COMPRESS=DEFLATE '
                '--config GDAL_CACHEMAX {max_memory}% '
                '"{tiles_vrt}" "{geotiff}"'.format(**kwargs))

    if apply_smoothing:
        median_smoothing(geotiff_path, output_path, num_workers=max_workers)
        os.remove(geotiff_path)
    else:
        os.replace(geotiff_path, output_path)

    diagnostics = write_dem_diagnostics(output_path, outdir, dem_type, parameters={
        "input_point_cloud": input_point_cloud,
        "output_type": output_type,
        "radiuses_m": [float(r) for r in radiuses],
        "gapfill": bool(gapfill),
        "resolution_m_per_pixel": float(resolution),
        "decimation": 1 if decimation is None else int(decimation),
        "classification": 2 if dem_type == 'dtm' else -1,
        "tile_size": max_tile_size,
        "smoothing": bool(apply_smoothing),
    })
    raster_warnings = diagnostics.get("raster", {}).get("warnings", [])
    if raster_warnings:
        log.ODM_WARNING(
            "%s raster diagnostics warning(s): %s"
            % (dem_type.upper(), ", ".join(raster_warnings))
        )

    if os.path.exists(tiles_vrt_path):
        if with_euclidean_map:
            emap_path = io.related_file_path(output_path, postfix=".euclideand")
            compute_euclidean_map(tiles_vrt_path, emap_path, overwrite=True)
    
    for cleanup_file in [tiles_vrt_path, tiles_file_list, merged_vrt_path, geotiff_small_path, geotiff_small_filled_path]:
        if os.path.exists(cleanup_file): os.remove(cleanup_file)

    for t in tiles:
        if os.path.exists(t['filename']): os.remove(t['filename'])

    log.ODM_INFO('Completed %s in %s' % (output_file, datetime.now() - start))


def compute_euclidean_map(geotiff_path, output_path, overwrite=False):
    if not os.path.exists(geotiff_path):
        log.ODM_WARNING("Cannot compute euclidean map (file does not exist: %s)" % geotiff_path)
        return

    nodata = -9999
    with rasterio.open(geotiff_path) as f:
        nodata = f.nodatavals[0]

    if not os.path.isfile(output_path) or overwrite:
        if os.path.isfile(output_path):
            os.remove(output_path)

        log.ODM_INFO("Computing euclidean distance: %s" % output_path)

        if gdal_proximity is not None:
            try:
                gdal_proximity(['gdal_proximity.py', 
                                geotiff_path, output_path, '-values', str(nodata),
                                '-co', 'TILED=YES',
                                '-co', 'BIGTIFF=IF_SAFER',
                                '-co', 'COMPRESS=DEFLATE',
                            ])
            except Exception as e:
                log.ODM_WARNING("Cannot compute euclidean distance: %s" % str(e))

            if os.path.exists(output_path):
                return output_path
            else:
                log.ODM_WARNING("Cannot compute euclidean distance file: %s" % output_path)
        else:
            log.ODM_WARNING("Cannot compute euclidean map, gdal_proximity is missing")
            
    else:
        log.ODM_INFO("Found a euclidean distance map: %s" % output_path)
        return output_path


def median_smoothing(geotiff_path, output_path, window_size=512, num_workers=1, radius=4):
    """ Apply median smoothing """
    start = datetime.now()

    if not os.path.exists(geotiff_path):
        raise Exception('File %s does not exist!' % geotiff_path)

    kwargs = {
        'input': geotiff_path,
        'output': output_path,
        'window': window_size,
        'radius': radius,
    }
    system.run('fastrasterfilter "{input}" '
                '--output "{output}" '
                '--window-size {window} '
                '--radius {radius} '
                '--co TILED=YES '
                '--co BIGTIFF=IF_SAFER '
                '--co COMPRESS=DEFLATE '.format(**kwargs), env_vars={'OMP_NUM_THREADS': num_workers})

    log.ODM_INFO('Completed smoothing to create %s in %s' % (output_path, datetime.now() - start))
    return output_path


def get_dem_radius_steps(stats_file, steps, resolution, multiplier = 1.0):
    resolution_m = max(0.001, float(resolution or 0) / 100.0)
    spacing_m = point_cloud.get_spacing(stats_file, resolution)
    # renderdem's radius is in meters. A radius smaller than the output pixel
    # size creates pinholes even with a healthy dense cloud, while a radius
    # based only on point spacing can be too small for high-resolution DEMs.
    # Use both signals so DSM/DTM gridding adapts to the cloud density and the
    # requested raster resolution without dataset-specific constants.
    base_radius = max(float(spacing_m), resolution_m * 1.5) * float(multiplier or 1.0)
    radius_steps = [base_radius]
    for _ in range(steps - 1):
        radius_steps.append(radius_steps[-1] * math.sqrt(2))

    log.ODM_INFO(
        "DEM radius steps: %s (point spacing %.3fm, raster resolution %.3fm/px)"
        % (", ".join("%.3f" % r for r in radius_steps), float(spacing_m), resolution_m)
    )
    return radius_steps




def create_contours(dem_path, output_path, interval=None, source_label=None, **options):
    """
    Generate real contour lines from an elevation raster produced by this
    pipeline (odm_dem/dtm.tif, or dsm.tif when no DTM was produced).

    The actual work lives in opendm.dem.contours, which is deliberately free
    of this module's heavy imports (PDAL and friends) so the API server can
    reuse the exact same generator for on-demand regeneration from the
    Contours screen -- one implementation, one set of outputs, one set of
    validation rules, whether contours come out of a pipeline run or out of a
    user pressing Generate.

    output_path names the GeoJSON the viewer reads; the GeoPackage and the
    metadata sidecar are written alongside it under the same basename.

    Returns the GeoJSON path on success and None on failure (logging the real
    reason as a warning) -- a contour problem must never abort a run that has
    already produced its DSM/DTM/orthophoto.
    """
    from opendm.dem import contours as contours_engine

    output_dir = os.path.dirname(output_path) or "."
    basename = os.path.splitext(os.path.basename(output_path))[0]

    try:
        result = contours_engine.generate(
            dem_path,
            output_dir,
            source_label=source_label,
            interval=interval,
            basename=basename,
            logger=log.ODM_INFO,
            **options
        )
    except contours_engine.ContourError as e:
        log.ODM_WARNING("Contours: %s" % str(e))
        return None
    except Exception as e:
        log.ODM_WARNING("Contours: unexpected failure generating contours from %s: %s" % (dem_path, str(e)))
        return None

    summary = result.get("result", {})
    validation = result.get("validation", {})
    if not validation.get("ok"):
        log.ODM_WARNING(
            "Contours: generated %s lines but validation did not pass (%s)"
            % (summary.get("total_contours"), json.dumps(validation)[:400])
        )

    return result.get("outputs", {}).get("geojson")
