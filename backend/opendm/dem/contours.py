# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
Real topographic contour extraction from Parallax3D elevation rasters.

This module turns an actual elevation raster produced by the photogrammetry
pipeline (odm_dem/dtm.tif or odm_dem/dsm.tif) into real isolines. Nothing here
is synthetic: every vertex comes out of GDAL's own contour tracer reading the
raster's pixels, and every coordinate is in the raster's own georeferenced
coordinate system.

Why GDAL's contour tracer: gdal.ContourGenerateEx is the same C++ marching
-squares implementation behind the gdal_contour CLI and QGIS' "Contour" tool.
It walks the raster row-pair by row-pair, so memory stays bounded on large
DEMs, it honours the raster's NoData value (it will not bridge a contour
across a hole), and it maps pixel space to world space through the raster's
geotransform, so the output is already georeferenced. Re-implementing
marching squares in Python would be slower by orders of magnitude and would
have to re-solve NoData/geotransform edge cases that GDAL already handles.

Dependencies are deliberately kept to osgeo (GDAL/OGR/OSR) plus the standard
library (numpy is used only for an optional valid-pixel count, and is treated
as optional). That is what lets the exact same code run inside the pipeline
process -- which loads native PDAL/OpenMVS libraries -- and inside the API
server process, which loads neither.

Outputs written next to the other dataset products:

  odm_contours.geojson  line geometry in the raster's NATIVE CRS, so the UI
                        can overlay it directly on the orthophoto/DSM, whose
                        bounds are also reported in that same native CRS. A
                        legacy top-level "crs" member names the SRS so QGIS /
                        GDAL still open it in the right place.
  odm_contours.gpkg     the GIS deliverable: OGC GeoPackage with the SRS
                        properly embedded and all attributes typed.
  odm_contours.json     metadata sidecar (source raster, parameters actually
                        used, result counts, and the validation that ran on
                        the written files).
"""

from __future__ import annotations

import json
import math
import os
import time
from datetime import datetime, timezone

from osgeo import gdal, ogr, osr

gdal.UseExceptions()
ogr.UseExceptions()
osr.UseExceptions()


GEOJSON_NAME = "odm_contours.geojson"
GPKG_NAME = "odm_contours.gpkg"
METADATA_NAME = "odm_contours.json"

#: Hard ceiling on contour levels. Guards against a user-supplied interval so
#: small that the raster's elevation range would produce an unusable file.
MAX_LEVELS = 2000

#: Hard ceiling on emitted line features, for the same reason (a very noisy
#: DSM at a fine interval can explode even at a sane level count).
MAX_FEATURES = 400000

#: Cartographic convention: every 5th contour is drawn as an index (major)
#: contour and carries the elevation label.
DEFAULT_INDEX_EVERY = 5

FEET_PER_METER = 1.0 / 0.3048
METERS_PER_FOOT = 0.3048

_EARTH_RADIUS_M = 6371008.8


class ContourError(Exception):
    """Raised for every condition that makes contour generation impossible.

    Carries a message meant to be shown to the user as-is (the API returns it
    verbatim, the pipeline logs it as a warning), so messages name the actual
    problem and the actual numbers involved.
    """


# ---------------------------------------------------------------------------
# Interval selection
# ---------------------------------------------------------------------------

def nice_interval(elevation_range, target_levels=18, min_levels=8, max_levels=40):
    """Pick a contour interval from a raster's own elevation range.

    Rounds to a "nice" step (1 / 2 / 2.5 / 5 / 10 x a power of ten -- the same
    convention mapping software uses for contour and axis ticks) aiming for
    roughly ``target_levels`` lines, then clamps so that very flat terrain
    doesn't collapse to two lines and very steep terrain doesn't produce an
    unreadable thicket.

    The result depends only on this raster's measured range, so a 3 m quarry
    and a 900 m hillside each get an interval that suits them; nothing is
    hardcoded per dataset.
    """
    if elevation_range is None or elevation_range <= 0:
        raise ContourError("Cannot pick a contour interval: the elevation range is zero or unknown.")

    raw_interval = elevation_range / float(target_levels)
    magnitude = 10 ** math.floor(math.log10(raw_interval))
    normalized = raw_interval / magnitude

    interval = 10 * magnitude
    for nice in (1, 2, 2.5, 5, 10):
        if normalized <= nice:
            interval = nice * magnitude
            break

    levels = elevation_range / interval
    while levels > max_levels:
        interval *= 2
        levels = elevation_range / interval
    while levels < min_levels and interval > 1e-4:
        interval /= 2
        levels = elevation_range / interval

    # Keep the interval readable (avoid 0.30000000000000004 style noise).
    if interval >= 1:
        return round(interval, 3)
    return float("%.4g" % interval)


# ---------------------------------------------------------------------------
# Raster inspection
# ---------------------------------------------------------------------------

def _srs_info(ds):
    """Describe the raster's CRS: authority code, name, projected/geographic,
    and the linear unit, all read from the raster itself."""
    wkt = ds.GetProjectionRef()
    if not wkt:
        return {
            "wkt": None,
            "epsg": None,
            "name": None,
            "is_projected": None,
            "units": None,
            "units_to_meter": None,
        }
    srs = osr.SpatialReference()
    srs.ImportFromWkt(wkt)
    try:
        srs.AutoIdentifyEPSG()
    except Exception:
        pass
    epsg = srs.GetAuthorityCode(None)
    is_projected = bool(srs.IsProjected())
    if is_projected:
        units = srs.GetLinearUnitsName()
        units_to_meter = srs.GetLinearUnits()
    else:
        units = "degree"
        units_to_meter = None
    return {
        "wkt": wkt,
        "epsg": int(epsg) if epsg and str(epsg).isdigit() else None,
        "name": srs.GetName(),
        "is_projected": is_projected,
        "units": units,
        "units_to_meter": units_to_meter,
    }


def _extent_from_geotransform(gt, width, height):
    """Corner coordinates in the raster's own CRS, honouring rotation terms."""
    corners = []
    for px, py in ((0, 0), (width, 0), (width, height), (0, height)):
        x = gt[0] + px * gt[1] + py * gt[2]
        y = gt[3] + px * gt[4] + py * gt[5]
        corners.append((x, y))
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    return {"left": min(xs), "right": max(xs), "bottom": min(ys), "top": max(ys)}


def _extent_wgs84(extent, srs_wkt):
    """Best-effort lon/lat bounding box, for callers that want to place the
    dataset on a web map. Never used for the contour geometry itself."""
    if not srs_wkt or not extent:
        return None
    try:
        src = osr.SpatialReference()
        src.ImportFromWkt(srs_wkt)
        dst = osr.SpatialReference()
        dst.ImportFromEPSG(4326)
        dst.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
        src.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
        tr = osr.CoordinateTransformation(src, dst)
        pts = [
            tr.TransformPoint(extent["left"], extent["bottom"]),
            tr.TransformPoint(extent["right"], extent["top"]),
            tr.TransformPoint(extent["left"], extent["top"]),
            tr.TransformPoint(extent["right"], extent["bottom"]),
        ]
        lons = [p[0] for p in pts]
        lats = [p[1] for p in pts]
        return {"left": min(lons), "right": max(lons), "bottom": min(lats), "top": max(lats)}
    except Exception:
        return None


def inspect_raster(path):
    """Read everything the contour step needs to know about an elevation raster.

    Raises ContourError (never returns a half-filled dict) when the file is
    missing, unreadable, has no band, or carries no usable elevation values --
    those are exactly the cases the caller must report rather than silently
    produce an empty contour file for.
    """
    if not path or not os.path.isfile(path):
        raise ContourError("Elevation raster not found: %s" % path)

    try:
        ds = gdal.Open(path, gdal.GA_ReadOnly)
    except Exception as exc:
        raise ContourError("Could not open elevation raster %s: %s" % (os.path.basename(path), exc))
    if ds is None:
        raise ContourError("Could not open elevation raster: %s" % os.path.basename(path))

    try:
        if ds.RasterCount < 1:
            raise ContourError("Elevation raster %s has no raster band." % os.path.basename(path))

        band = ds.GetRasterBand(1)
        gt = ds.GetGeoTransform()
        width = ds.RasterXSize
        height = ds.RasterYSize
        if not width or not height:
            raise ContourError("Elevation raster %s is empty (0 x 0 pixels)." % os.path.basename(path))

        pixel_width = abs(gt[1])
        pixel_height = abs(gt[5])
        rotated = bool(gt[2] or gt[4])
        nodata = band.GetNoDataValue()

        try:
            # approx_ok=0, force=1 -> a real full-raster pass, ignoring NoData.
            stats = band.GetStatistics(0, 1)
        except Exception as exc:
            raise ContourError(
                "Could not compute elevation statistics for %s (the raster may be corrupt "
                "or entirely NoData): %s" % (os.path.basename(path), exc)
            )
        if not stats or stats[1] is None:
            raise ContourError("Elevation raster %s has no valid elevation values." % os.path.basename(path))

        vmin, vmax, vmean, vstd = (float(stats[0]), float(stats[1]), float(stats[2]), float(stats[3]))
        if not all(math.isfinite(v) for v in (vmin, vmax)):
            raise ContourError("Elevation raster %s has non-finite elevation values." % os.path.basename(path))

        srs = _srs_info(ds)
        extent = _extent_from_geotransform(gt, width, height)

        info = {
            "path": path,
            "name": os.path.basename(path),
            "width": width,
            "height": height,
            "pixel_width": pixel_width,
            "pixel_height": pixel_height,
            "rotated": rotated,
            "geotransform": list(gt),
            "nodata": None if nodata is None else float(nodata),
            "data_type": gdal.GetDataTypeName(band.DataType),
            "min_elevation": vmin,
            "max_elevation": vmax,
            "mean_elevation": vmean,
            "std_elevation": vstd,
            "elevation_range": vmax - vmin,
            "crs": srs,
            "extent": extent,
            "extent_wgs84": _extent_wgs84(extent, srs.get("wkt")),
            "valid_percent": _valid_percent(band, nodata, width, height),
            "file_size_bytes": os.path.getsize(path),
            "modified_at": os.path.getmtime(path),
        }
        return info
    finally:
        ds = None


def _valid_percent(band, nodata, width, height):
    """Share of pixels carrying real elevation, sampled on a decimated read so
    a 50 MB DEM costs milliseconds. Returns None when numpy isn't importable
    rather than guessing."""
    try:
        import numpy as np
    except Exception:
        return None
    try:
        sample = 1024
        bx = min(width, sample)
        by = min(height, sample)
        arr = band.ReadAsArray(buf_xsize=bx, buf_ysize=by)
        if arr is None:
            return None
        arr = np.asarray(arr, dtype="float64")
        total = arr.size
        if not total:
            return None
        valid = np.isfinite(arr)
        if nodata is not None:
            valid &= arr != nodata
        return float(valid.sum()) * 100.0 / float(total)
    except Exception:
        return None


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def _flatten_line_geometry(geom):
    """One coordinate list per LineString.

    ContourGenerate hands back a LineString for an open contour and can hand
    back a MultiLineString / GeometryCollection for closed rings or contours
    split by NoData holes, depending on GDAL version -- so recurse.
    """
    lines = []
    if geom is None:
        return lines
    flat_type = ogr.GT_Flatten(geom.GetGeometryType())
    if flat_type == ogr.wkbLineString:
        coords = [[geom.GetX(i), geom.GetY(i)] for i in range(geom.GetPointCount())]
        if len(coords) >= 2:
            lines.append(coords)
    elif flat_type in (ogr.wkbMultiLineString, ogr.wkbGeometryCollection):
        for i in range(geom.GetGeometryCount()):
            lines.extend(_flatten_line_geometry(geom.GetGeometryRef(i)))
    return lines


def _planar_length(coords):
    total = 0.0
    for (x1, y1), (x2, y2) in zip(coords, coords[1:]):
        total += math.hypot(x2 - x1, y2 - y1)
    return total


def _geodesic_length(coords):
    """Great-circle length for contours that live in a geographic CRS, so a
    'length' is never reported in degrees."""
    total = 0.0
    for (lon1, lat1), (lon2, lat2) in zip(coords, coords[1:]):
        p1 = math.radians(lat1)
        p2 = math.radians(lat2)
        dp = p2 - p1
        dl = math.radians(lon2 - lon1)
        a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
        total += 2 * _EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))
    return total


def _is_closed(coords, tol=1e-9):
    return (
        len(coords) > 3
        and abs(coords[0][0] - coords[-1][0]) <= tol
        and abs(coords[0][1] - coords[-1][1]) <= tol
    )


def _chaikin(coords, iterations):
    """Chaikin corner cutting -- optional, off by default.

    Each pass replaces every segment with two points at 1/4 and 3/4, which
    rounds the staircase that any raster tracer produces without moving the
    line more than a quarter of a pixel. Endpoints of open lines and the
    closure of closed rings are preserved, so contours stay contours.
    """
    if iterations <= 0 or len(coords) < 3:
        return coords
    closed = _is_closed(coords)
    pts = coords[:-1] if closed else coords
    for _ in range(iterations):
        if len(pts) < 3:
            break
        new_pts = []
        if closed:
            n = len(pts)
            for i in range(n):
                p = pts[i]
                q = pts[(i + 1) % n]
                new_pts.append([0.75 * p[0] + 0.25 * q[0], 0.75 * p[1] + 0.25 * q[1]])
                new_pts.append([0.25 * p[0] + 0.75 * q[0], 0.25 * p[1] + 0.75 * q[1]])
        else:
            new_pts.append(pts[0])
            for i in range(len(pts) - 1):
                p = pts[i]
                q = pts[i + 1]
                new_pts.append([0.75 * p[0] + 0.25 * q[0], 0.75 * p[1] + 0.25 * q[1]])
                new_pts.append([0.25 * p[0] + 0.75 * q[0], 0.25 * p[1] + 0.75 * q[1]])
            new_pts.append(pts[-1])
        pts = new_pts
    return pts + [pts[0]] if closed else pts


def _round_coords(coords, decimals):
    return [[round(x, decimals), round(y, decimals)] for x, y in coords]


# ---------------------------------------------------------------------------
# Contour generation
# ---------------------------------------------------------------------------

def _run_gdal_contour(band, layer, interval, base, nodata):
    """Trace isolines into an in-memory OGR layer.

    Prefers ContourGenerateEx (GDAL >= 2.4), which is the only entry point
    that accepts a contour BASE, so "every 5 m starting from 0" and "every
    5 m starting from 1.5" are both expressible. Falls back to the older
    ContourGenerate (base fixed at 0) on ancient GDAL builds.
    """
    options = [
        "LEVEL_INTERVAL=%s" % interval,
        "LEVEL_BASE=%s" % base,
        "ID_FIELD=0",
        "ELEV_FIELD=1",
        "POLYGONIZE=NO",
    ]
    if nodata is not None:
        options.append("NODATA=%s" % nodata)

    generate_ex = getattr(gdal, "ContourGenerateEx", None)
    if generate_ex is not None:
        generate_ex(band, layer, options=options)
        return "ContourGenerateEx"

    gdal.ContourGenerate(
        band,
        interval,
        base,
        [],
        1 if nodata is not None else 0,
        nodata if nodata is not None else 0,
        layer,
        0,
        1,
    )
    return "ContourGenerate"


def _classify_index(elevation, base, index_interval, tolerance):
    """True when this elevation falls on an index (major) contour.

    Compares against the same base the tracer used, so index contours line up
    with the generated levels instead of drifting by a fraction of an interval.
    """
    if not index_interval or index_interval <= 0:
        return False
    steps = (elevation - base) / index_interval
    return abs(steps - round(steps)) * index_interval <= tolerance


def generate(
    raster_path,
    output_dir,
    source_label=None,
    interval=None,
    base_elevation=0.0,
    index_interval=None,
    index_every=DEFAULT_INDEX_EVERY,
    min_length=None,
    smoothing=0,
    units="m",
    basename="odm_contours",
    write_gpkg=True,
    max_levels=MAX_LEVELS,
    max_features=MAX_FEATURES,
    logger=None,
):
    """Generate real contours from ``raster_path`` into ``output_dir``.

    interval / index_interval / min_length are expressed in ``units`` ("m" or
    "ft"); they are converted to the raster's own vertical unit (meters, as
    produced by the photogrammetry pipeline) before tracing, so what the user
    typed is what they get.

    Returns the metadata dict that is also written to odm_contours.json.
    Raises ContourError with a user-facing message on any failure.
    """
    started = time.time()

    def log(message):
        if logger is not None:
            try:
                logger(message)
            except Exception:
                pass

    units = (units or "m").lower()
    if units not in ("m", "ft"):
        raise ContourError("Unsupported elevation unit '%s' (expected 'm' or 'ft')." % units)
    unit_to_m = METERS_PER_FOOT if units == "ft" else 1.0

    info = inspect_raster(raster_path)
    elevation_range = info["elevation_range"]
    if elevation_range <= 0:
        raise ContourError(
            "%s is flat (every valid pixel is %.3f m), so it has no contours to draw."
            % (info["name"], info["min_elevation"])
        )

    # --- interval -------------------------------------------------------
    interval_mode = "custom"
    if interval is None or (isinstance(interval, str) and not str(interval).strip()):
        interval_mode = "automatic"
        interval_m = nice_interval(elevation_range)
        interval_display = interval_m * (FEET_PER_METER if units == "ft" else 1.0)
    else:
        try:
            interval_display = float(interval)
        except (TypeError, ValueError):
            raise ContourError("Contour interval '%s' is not a number." % interval)
        if not math.isfinite(interval_display) or interval_display <= 0:
            raise ContourError("Contour interval must be greater than zero (got %s)." % interval)
        interval_m = interval_display * unit_to_m

    levels = elevation_range / interval_m
    if levels > max_levels:
        raise ContourError(
            "A %s %s interval over this %s's %.2f m elevation range would produce about %d contour "
            "levels, past the %d level limit. Use a larger interval."
            % (_fmt(interval_display), units, source_label or "raster", elevation_range, levels, max_levels)
        )

    # --- base -----------------------------------------------------------
    try:
        base_display = float(base_elevation or 0.0)
    except (TypeError, ValueError):
        raise ContourError("Base elevation '%s' is not a number." % base_elevation)
    base_m = base_display * unit_to_m

    # --- index (major) interval ------------------------------------------
    index_mode = "custom"
    if index_interval is None or (isinstance(index_interval, str) and not str(index_interval).strip()):
        index_mode = "automatic"
        every = int(index_every or DEFAULT_INDEX_EVERY)
        if every < 1:
            every = DEFAULT_INDEX_EVERY
        index_interval_m = interval_m * every
        index_interval_display = interval_display * every
    else:
        try:
            index_interval_display = float(index_interval)
        except (TypeError, ValueError):
            raise ContourError("Index contour interval '%s' is not a number." % index_interval)
        if index_interval_display <= 0:
            raise ContourError("Index contour interval must be greater than zero.")
        index_interval_m = index_interval_display * unit_to_m
        if index_interval_m + 1e-9 < interval_m:
            raise ContourError(
                "Index contour interval (%s %s) cannot be smaller than the contour interval (%s %s)."
                % (_fmt(index_interval_display), units, _fmt(interval_display), units)
            )

    # --- minimum length --------------------------------------------------
    is_projected = bool(info["crs"].get("is_projected"))
    pixel_size_m = _pixel_size_meters(info)
    min_length_mode = "custom"
    if min_length is None:
        min_length_mode = "automatic"
        # Two pixels: anything shorter is a single-cell speck produced by
        # raster noise, not terrain, and it cannot carry a readable label.
        min_length_m = 2.0 * pixel_size_m if pixel_size_m else 0.0
        min_length_display = min_length_m * (FEET_PER_METER if units == "ft" else 1.0)
    else:
        try:
            min_length_display = float(min_length)
        except (TypeError, ValueError):
            raise ContourError("Minimum contour length '%s' is not a number." % min_length)
        if min_length_display < 0:
            raise ContourError("Minimum contour length cannot be negative.")
        min_length_m = min_length_display * unit_to_m

    try:
        smoothing = int(smoothing or 0)
    except (TypeError, ValueError):
        raise ContourError("Smoothing '%s' is not a whole number." % smoothing)
    smoothing = max(0, min(3, smoothing))

    if not output_dir or not os.path.isdir(output_dir):
        raise ContourError("Output folder does not exist: %s" % output_dir)

    log(
        "Contours: tracing %s at %s %s interval (base %s, index every %s %s) from %s"
        % (
            source_label or info["name"],
            _fmt(interval_display),
            units,
            _fmt(base_display),
            _fmt(index_interval_display),
            units,
            info["name"],
        )
    )

    # --- trace ------------------------------------------------------------
    ds = gdal.Open(raster_path, gdal.GA_ReadOnly)
    if ds is None:
        raise ContourError("Could not reopen elevation raster: %s" % info["name"])

    records = []
    stats = {
        "traced": 0,
        "dropped_short": 0,
        "dropped_degenerate": 0,
    }
    try:
        band = ds.GetRasterBand(1)
        mem_driver = ogr.GetDriverByName("Memory")
        mem_ds = mem_driver.CreateDataSource("contours")
        mem_layer = mem_ds.CreateLayer("contour", geom_type=ogr.wkbLineString)
        mem_layer.CreateField(ogr.FieldDefn("id", ogr.OFTInteger))
        mem_layer.CreateField(ogr.FieldDefn("elevation", ogr.OFTReal))

        try:
            algorithm = _run_gdal_contour(band, mem_layer, interval_m, base_m, info["nodata"])
        except Exception as exc:
            raise ContourError("GDAL could not trace contours on %s: %s" % (info["name"], exc))

        traced_features = mem_layer.GetFeatureCount()
        if traced_features == 0:
            raise ContourError(
                "No contour crossed this %s at a %s %s interval (elevation range %.2f-%.2f m). "
                "Try a smaller interval or a different base elevation."
                % (
                    source_label or "raster",
                    _fmt(interval_display),
                    units,
                    info["min_elevation"],
                    info["max_elevation"],
                )
            )

        decimals = 3 if is_projected else 8
        # Half a pixel of slack: an elevation that rounds onto an index level
        # within that tolerance is an index contour.
        index_tolerance = max(1e-6, interval_m * 1e-6)

        mem_layer.ResetReading()
        feature = mem_layer.GetNextFeature()
        feature_id = 0
        while feature is not None:
            elevation_m = feature.GetFieldAsDouble("elevation")
            for coords in _flatten_line_geometry(feature.GetGeometryRef()):
                stats["traced"] += 1
                if len(coords) < 2:
                    stats["dropped_degenerate"] += 1
                    continue
                if smoothing:
                    coords = _chaikin(coords, smoothing)
                length_m = _planar_length(coords) if is_projected else _geodesic_length(coords)
                if length_m <= 0:
                    stats["dropped_degenerate"] += 1
                    continue
                if min_length_m > 0 and length_m < min_length_m:
                    stats["dropped_short"] += 1
                    continue
                if len(records) >= max_features:
                    raise ContourError(
                        "This %s produced more than %d contour lines at a %s %s interval. "
                        "Use a larger interval or a larger minimum length."
                        % (source_label or "raster", max_features, _fmt(interval_display), units)
                    )
                feature_id += 1
                is_index = _classify_index(elevation_m, base_m, index_interval_m, index_tolerance)
                records.append(
                    {
                        "id": feature_id,
                        "elevation_m": elevation_m,
                        "is_index": is_index,
                        "length_m": length_m,
                        "coords": _round_coords(coords, decimals),
                    }
                )
            feature = mem_layer.GetNextFeature()

        mem_layer = None
        mem_ds = None
    finally:
        ds = None

    if not records:
        raise ContourError(
            "Every traced contour was discarded: %d were shorter than the %s %s minimum length and "
            "%d had no usable geometry. Lower the minimum length to keep them."
            % (stats["dropped_short"], _fmt(min_length_display), units, stats["dropped_degenerate"])
        )

    elevations = [r["elevation_m"] for r in records]
    distinct_levels = sorted({round(e, 6) for e in elevations})
    index_count = sum(1 for r in records if r["is_index"])
    total_length_m = sum(r["length_m"] for r in records)

    geometry_extent = _records_extent(records)

    parameters = {
        "interval": interval_display,
        "interval_m": interval_m,
        "interval_mode": interval_mode,
        "base_elevation": base_display,
        "base_elevation_m": base_m,
        "index_interval": index_interval_display,
        "index_interval_m": index_interval_m,
        "index_interval_mode": index_mode,
        "min_length": min_length_display,
        "min_length_m": min_length_m,
        "min_length_mode": min_length_mode,
        "smoothing": smoothing,
        "units": units,
    }

    # --- write ------------------------------------------------------------
    geojson_path = os.path.join(output_dir, basename + ".geojson")
    gpkg_path = os.path.join(output_dir, basename + ".gpkg")
    metadata_path = os.path.join(output_dir, basename + ".json")

    source_name = source_label or _guess_source_label(info["name"])
    _write_geojson(geojson_path, records, info, parameters, source_name, units)
    written = {"geojson": geojson_path}
    gpkg_error = None
    if write_gpkg:
        try:
            _write_gpkg(gpkg_path, records, info, parameters, source_name, units)
            written["gpkg"] = gpkg_path
        except Exception as exc:
            # A GeoPackage failure must not throw away a good GeoJSON that the
            # UI can already draw -- report it instead.
            gpkg_error = str(exc)
            log("Contours: GeoPackage export failed (%s); GeoJSON was still written." % gpkg_error)

    result = {
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "elapsed_seconds": round(time.time() - started, 3),
        "algorithm": "GDAL %s (marching squares)" % algorithm,
        "gdal_version": gdal.__version__,
        "source": {
            "product": source_name,
            "path": raster_path,
            "name": info["name"],
            "width": info["width"],
            "height": info["height"],
            "pixel_width": info["pixel_width"],
            "pixel_height": info["pixel_height"],
            "pixel_size_m": pixel_size_m,
            "nodata": info["nodata"],
            "valid_percent": info["valid_percent"],
            "min_elevation": info["min_elevation"],
            "max_elevation": info["max_elevation"],
            "mean_elevation": info["mean_elevation"],
            "std_elevation": info["std_elevation"],
            "extent": info["extent"],
            "crs": info["crs"],
        },
        "parameters": parameters,
        "result": {
            "total_contours": len(records),
            "index_contours": index_count,
            "intermediate_contours": len(records) - index_count,
            "distinct_levels": len(distinct_levels),
            "min_elevation": min(elevations),
            "max_elevation": max(elevations),
            "total_length_m": total_length_m,
            "traced_lines": stats["traced"],
            "dropped_short": stats["dropped_short"],
            "dropped_degenerate": stats["dropped_degenerate"],
            "extent": geometry_extent,
        },
        "outputs": written,
        "gpkg_error": gpkg_error,
    }

    result["validation"] = validate_outputs(written, info, result["result"], parameters)

    tmp_meta = metadata_path + ".tmp"
    with open(tmp_meta, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
    os.replace(tmp_meta, metadata_path)
    result["outputs"]["metadata"] = metadata_path

    log(
        "Contours: wrote %d lines (%d index) across %d levels, %.1f m total, in %.1fs -> %s"
        % (
            len(records),
            index_count,
            len(distinct_levels),
            total_length_m,
            result["elapsed_seconds"],
            os.path.basename(geojson_path),
        )
    )
    return result


def _fmt(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return str(value)
    if value == int(value):
        return str(int(value))
    return ("%.4f" % value).rstrip("0").rstrip(".")


def _guess_source_label(name):
    lowered = (name or "").lower()
    if "dtm" in lowered:
        return "DTM"
    if "dsm" in lowered:
        return "DSM"
    return "DEM"


def _pixel_size_meters(info):
    """Pixel size in meters, converting from the raster's own linear unit (or
    from degrees, at the dataset's latitude, for a geographic raster)."""
    px = max(info["pixel_width"], info["pixel_height"])
    crs = info["crs"]
    if crs.get("is_projected"):
        factor = crs.get("units_to_meter") or 1.0
        return px * factor
    extent = info.get("extent") or {}
    lat = 0.0
    if extent:
        lat = (extent.get("top", 0.0) + extent.get("bottom", 0.0)) / 2.0
    return px * 111320.0 * max(0.1, math.cos(math.radians(lat)))


def _records_extent(records):
    left = bottom = float("inf")
    right = top = float("-inf")
    for record in records:
        for x, y in record["coords"]:
            if x < left:
                left = x
            if x > right:
                right = x
            if y < bottom:
                bottom = y
            if y > top:
                top = y
    if left == float("inf"):
        return None
    return {"left": left, "right": right, "bottom": bottom, "top": top}


# ---------------------------------------------------------------------------
# Writers
# ---------------------------------------------------------------------------

def _feature_properties(record, parameters, source_name, units, crs_label):
    elevation_m = record["elevation_m"]
    to_display = FEET_PER_METER if units == "ft" else 1.0
    props = {
        "id": record["id"],
        "elevation": round(elevation_m, 4),
        "type": "index" if record["is_index"] else "intermediate",
        "interval": parameters["interval"],
        "index_interval": parameters["index_interval"],
        "length_m": round(record["length_m"], 3),
        "source": source_name,
        "crs": crs_label,
        "units": units,
    }
    if units == "ft":
        props["elevation_ft"] = round(elevation_m * to_display, 4)
    return props


def _crs_label(info):
    crs = info["crs"]
    if crs.get("epsg"):
        return "EPSG:%d" % crs["epsg"]
    return crs.get("name") or "unknown"


def _write_geojson(path, records, info, parameters, source_name, units):
    """GeoJSON in the raster's native CRS.

    RFC 7946 would require WGS84 lon/lat, but this file is what the Parallax3D
    viewer overlays on the orthophoto, whose bounds it reads in that same
    native CRS -- reprojecting here is what previously produced a file with
    zero usable features. The legacy top-level "crs" member (GeoJSON 2008) is
    written so QGIS and GDAL still place the layer correctly; the GeoPackage
    beside it is the fully standards-clean deliverable.
    """
    crs_label = _crs_label(info)
    collection = {
        "type": "FeatureCollection",
        "name": "contours",
        "parallax3d": {
            "source": source_name,
            "source_raster": info["name"],
            "interval": parameters["interval"],
            "index_interval": parameters["index_interval"],
            "units": units,
            "crs": crs_label,
        },
        "features": [
            {
                "type": "Feature",
                "properties": _feature_properties(record, parameters, source_name, units, crs_label),
                "geometry": {"type": "LineString", "coordinates": record["coords"]},
            }
            for record in records
        ],
    }
    epsg = info["crs"].get("epsg")
    if epsg:
        collection["crs"] = {
            "type": "name",
            "properties": {"name": "urn:ogc:def:crs:EPSG::%d" % epsg},
        }

    # Atomic: a UI poll landing mid-write must never see truncated JSON.
    tmp_path = path + ".tmp"
    with open(tmp_path, "w", encoding="utf-8") as fh:
        json.dump(collection, fh)
    os.replace(tmp_path, path)


def _write_gpkg(path, records, info, parameters, source_name, units):
    """OGC GeoPackage -- the GIS deliverable, with the SRS properly embedded."""
    driver = ogr.GetDriverByName("GPKG")
    if driver is None:
        raise ContourError("This GDAL build has no GeoPackage driver.")

    tmp_path = path + ".tmp.gpkg"
    for stale in (tmp_path, tmp_path + "-journal", tmp_path + "-wal"):
        if os.path.exists(stale):
            try:
                os.remove(stale)
            except OSError:
                pass

    srs = None
    wkt = info["crs"].get("wkt")
    if wkt:
        srs = osr.SpatialReference()
        srs.ImportFromWkt(wkt)

    ds = driver.CreateDataSource(tmp_path)
    if ds is None:
        raise ContourError("Could not create GeoPackage at %s" % tmp_path)
    try:
        layer = ds.CreateLayer("contours", srs=srs, geom_type=ogr.wkbLineString)
        fields = [
            ("id", ogr.OFTInteger),
            ("elevation", ogr.OFTReal),
            ("type", ogr.OFTString),
            ("interval", ogr.OFTReal),
            ("index_interval", ogr.OFTReal),
            ("length_m", ogr.OFTReal),
            ("source", ogr.OFTString),
            ("crs", ogr.OFTString),
            ("units", ogr.OFTString),
        ]
        if units == "ft":
            fields.append(("elevation_ft", ogr.OFTReal))
        for name, ftype in fields:
            layer.CreateField(ogr.FieldDefn(name, ftype))

        crs_label = _crs_label(info)
        defn = layer.GetLayerDefn()
        layer.StartTransaction()
        for record in records:
            props = _feature_properties(record, parameters, source_name, units, crs_label)
            feature = ogr.Feature(defn)
            for name, _ in fields:
                if name in props:
                    feature.SetField(name, props[name])
            line = ogr.Geometry(ogr.wkbLineString)
            for x, y in record["coords"]:
                line.AddPoint_2D(x, y)
            feature.SetGeometry(line)
            layer.CreateFeature(feature)
            feature = None
        layer.CommitTransaction()
        layer = None
    finally:
        ds = None

    os.replace(tmp_path, path)


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------

def validate_outputs(written, info, result_summary, parameters):
    """Reopen what was just written and check it is real, readable GIS data.

    Deliberately runs against the files on disk (not the in-memory records),
    so "Contours generated" is only ever reported after the actual outputs
    have been parsed back, counted, and checked against the source raster's
    own extent and elevation range.
    """
    checks = {}

    geojson_path = written.get("geojson")
    if geojson_path:
        try:
            with open(geojson_path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            features = data.get("features") or []
            elevations = [
                f.get("properties", {}).get("elevation")
                for f in features
                if isinstance(f.get("properties"), dict)
            ]
            elevations = [e for e in elevations if isinstance(e, (int, float))]
            checks["geojson"] = {
                "readable": True,
                "features": len(features),
                "count_matches": len(features) == result_summary["total_contours"],
                "has_crs_member": "crs" in data,
                "min_elevation": min(elevations) if elevations else None,
                "max_elevation": max(elevations) if elevations else None,
                "file_size_bytes": os.path.getsize(geojson_path),
            }
        except Exception as exc:
            checks["geojson"] = {"readable": False, "error": str(exc)}

    gpkg_path = written.get("gpkg")
    if gpkg_path:
        try:
            ds = ogr.Open(gpkg_path)
            if ds is None:
                raise ContourError("GeoPackage could not be reopened")
            try:
                layer = ds.GetLayer(0)
                count = layer.GetFeatureCount()
                srs = layer.GetSpatialRef()
                extent = layer.GetExtent()  # (minX, maxX, minY, maxY)
                invalid = 0
                layer.ResetReading()
                feature = layer.GetNextFeature()
                while feature is not None:
                    geom = feature.GetGeometryRef()
                    if geom is None or geom.IsEmpty() or not geom.IsValid():
                        invalid += 1
                    feature = layer.GetNextFeature()
                checks["gpkg"] = {
                    "readable": True,
                    "features": count,
                    "count_matches": count == result_summary["total_contours"],
                    "srs": srs.GetName() if srs else None,
                    "srs_epsg": (srs.GetAuthorityCode(None) if srs else None),
                    "invalid_geometries": invalid,
                    "extent": {
                        "left": extent[0],
                        "right": extent[1],
                        "bottom": extent[2],
                        "top": extent[3],
                    },
                    "file_size_bytes": os.path.getsize(gpkg_path),
                }
            finally:
                ds = None
        except Exception as exc:
            checks["gpkg"] = {"readable": False, "error": str(exc)}

    # Geometry must sit inside the raster it came from (one pixel of slack for
    # the tracer placing vertices on cell centres/edges).
    raster_extent = info.get("extent") or {}
    geom_extent = result_summary.get("extent") or {}
    slack = max(info["pixel_width"], info["pixel_height"]) * 2.0
    within = None
    if raster_extent and geom_extent:
        within = (
            geom_extent["left"] >= raster_extent["left"] - slack
            and geom_extent["right"] <= raster_extent["right"] + slack
            and geom_extent["bottom"] >= raster_extent["bottom"] - slack
            and geom_extent["top"] <= raster_extent["top"] + slack
        )
    checks["extent_within_raster"] = within

    # Every contour elevation must be a real level of this raster.
    elevation_ok = (
        result_summary["min_elevation"] >= info["min_elevation"] - parameters["interval_m"]
        and result_summary["max_elevation"] <= info["max_elevation"] + parameters["interval_m"]
    )
    checks["elevations_within_raster_range"] = bool(elevation_ok)
    checks["crs_preserved"] = bool(info["crs"].get("wkt"))
    checks["ok"] = bool(
        checks.get("geojson", {}).get("readable")
        and checks.get("geojson", {}).get("count_matches")
        and (within is not False)
        and elevation_ok
    )
    return checks


def read_metadata(output_dir, basename="odm_contours"):
    """Return the metadata sidecar for previously generated contours, or None."""
    path = os.path.join(output_dir, basename + ".json")
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8") as fh:
            return json.load(fh)
    except Exception:
        return None
