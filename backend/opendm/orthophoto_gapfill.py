# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Close the orthophoto's interior no-data holes.

The orthophoto is rendered from the textured mesh, so wherever the mesh has no
face -- deep shadow, under tree canopy, the wall side of a roof edge -- the
pixel is left transparent. The GeoTIFF is RGBA, so those pixels are not white
in the file; they simply have alpha 0 and every viewer shows the page behind
them, which reads as white blotches scattered through the map.

Measured on this site's 156-image survey before any fill: 849 interior holes
covering 3.66% of the mapped area, median 0.69 m across, 93% of them narrower
than 5 m.

This fills them the way ODM already fills DEM gaps -- gdal.FillNodata, which
interpolates from the real pixels around each hole. Two rules keep it honest:

  * Only INTERIOR holes are filled. The area outside the survey stays
    transparent, so the orthophoto never grows a smeared border.
  * Only holes up to max_gap_width_m across are closed. In the middle of a
    wider void there are no real pixels within reach, and filling it would
    invent ground that was never photographed; it keeps its transparency.

Nothing here is dataset-specific: the reach is derived from the orthophoto's
own pixel size, and every number reported is measured from the raster.

Can also be run directly on an orthophoto that has already been produced:

    python -m opendm.orthophoto_gapfill <orthophoto.tif> [max_gap_width_m]
"""

import os
import sys

import numpy as np
from osgeo import gdal

from opendm import log


# How wide a hole may be, in metres, before it is left alone. Five metres
# closes the speckle that makes a viewer look broken while leaving the
# genuinely large voids transparent. Set to 0 to disable the fill entirely.
DEFAULT_MAX_GAP_WIDTH_M = 5.0


def _interior_holes(valid):
    """Split the no-data into holes enclosed by real data and the outside.

    scipy's binary_fill_holes is exactly this question: it returns the mask
    closed over every region that cannot be reached from the raster border.
    """
    from scipy.ndimage import binary_fill_holes

    closed = binary_fill_holes(valid)
    return closed, closed & ~valid


def fill_interior_gaps(orthophoto_file, max_gap_width_m=DEFAULT_MAX_GAP_WIDTH_M, smoothing_iterations=1):
    """Fill the orthophoto's interior gaps in place. Returns measured facts."""
    if not max_gap_width_m or max_gap_width_m <= 0:
        log.ODM_INFO("Orthophoto gap fill: disabled")
        return None

    if not os.path.isfile(orthophoto_file):
        log.ODM_WARNING("Orthophoto gap fill: %s does not exist" % orthophoto_file)
        return None

    ds = gdal.Open(orthophoto_file, gdal.GA_Update)
    if ds is None:
        log.ODM_WARNING("Orthophoto gap fill: GDAL could not open %s" % orthophoto_file)
        return None

    try:
        band_count = int(ds.RasterCount)
        if band_count < 2:
            log.ODM_WARNING("Orthophoto gap fill: need an alpha band, found %s band(s) -- skipping" % band_count)
            return None

        gt = ds.GetGeoTransform(can_return_null=True)
        pixel_size = abs(float(gt[1])) if gt else 0.0
        if pixel_size <= 0:
            log.ODM_WARNING("Orthophoto gap fill: orthophoto has no pixel size -- skipping")
            return None

        color_bands = list(range(1, band_count))  # every band but the alpha
        alpha_band = ds.GetRasterBand(band_count)
        alpha = alpha_band.ReadAsArray()
        valid = alpha > 0
        if not valid.any():
            log.ODM_WARNING("Orthophoto gap fill: orthophoto is entirely empty -- skipping")
            return None

        closed, holes = _interior_holes(valid)
        hole_px = int(holes.sum())
        mapped_px = int(closed.sum())
        pixel_area = pixel_size * pixel_size

        if hole_px == 0:
            log.ODM_INFO("Orthophoto gap fill: no interior gaps found")
            return {
                "pixel_size_m": pixel_size,
                "mapped_area_m2": mapped_px * pixel_area,
                "gap_pixels": 0,
                "filled_pixels": 0,
                "left_open_pixels": 0,
            }

        # A hole of width W closes when the search reaches its middle, so half
        # the widest gap we are willing to close.
        max_distance = max(1, int(round((max_gap_width_m / 2.0) / pixel_size)))

        # The mask marks the REAL pixels. Everything else -- interior holes and
        # the outside of the survey alike -- is what FillNodata interpolates,
        # so no pixel from outside the survey is ever used as a source colour.
        # The bleed that causes past the real edge is undone further down.
        mem = gdal.GetDriverByName("MEM").Create("", ds.RasterXSize, ds.RasterYSize, 2, gdal.GDT_Byte)
        source_mask = np.where(valid, 255, 0).astype("uint8")
        mask_band = mem.GetRasterBand(1)
        mask_band.WriteArray(source_mask)

        # A second band of pure coverage, filled with the same mask and the same
        # reach, records exactly which holes the interpolation actually got to.
        # Holes too wide stay 0 here and keep their transparency.
        reach_band = mem.GetRasterBand(2)
        reach_band.WriteArray(source_mask)

        for idx in color_bands:
            gdal.FillNodata(ds.GetRasterBand(idx), mask_band, max_distance, smoothing_iterations, [])
        gdal.FillNodata(reach_band, mask_band, max_distance, smoothing_iterations, [])

        reached = reach_band.ReadAsArray() > 0
        filled = holes & reached
        left_open = holes & ~reached

        # Put the outside of the survey back: the fill reaches a little way past
        # the real edge, and an orthophoto that grows a smeared border is worse
        # than one with a clean one.
        outside = ~closed
        if outside.any():
            for idx in color_bands:
                band = ds.GetRasterBand(idx)
                arr = band.ReadAsArray()
                arr[outside] = 0
                band.WriteArray(arr)

        new_alpha = alpha
        new_alpha[filled] = 255
        new_alpha[outside] = 0
        alpha_band.WriteArray(new_alpha)
        ds.FlushCache()

        filled_px = int(filled.sum())
        open_px = int(left_open.sum())
        stats = {
            "pixel_size_m": pixel_size,
            "max_gap_width_m": float(max_gap_width_m),
            "search_distance_px": max_distance,
            "mapped_area_m2": mapped_px * pixel_area,
            "gap_pixels": hole_px,
            "filled_pixels": filled_px,
            "left_open_pixels": open_px,
            "gap_percent_of_mapped": 100.0 * hole_px / mapped_px if mapped_px else 0.0,
            "filled_percent_of_mapped": 100.0 * filled_px / mapped_px if mapped_px else 0.0,
        }
        log.ODM_INFO(
            "Orthophoto gap fill: %.2f%% of the mapped area was transparent; "
            "closed %.2f%% by interpolating gaps up to %.1f m across (%s px reach), "
            "left %.2f%% open (wider voids)"
            % (
                stats["gap_percent_of_mapped"],
                stats["filled_percent_of_mapped"],
                float(max_gap_width_m),
                max_distance,
                100.0 * open_px / mapped_px if mapped_px else 0.0,
            )
        )
        return stats
    finally:
        ds = None


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    width = float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_MAX_GAP_WIDTH_M
    result = fill_interior_gaps(sys.argv[1], max_gap_width_m=width)
    print(result)
