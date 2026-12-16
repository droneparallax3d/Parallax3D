# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Make the orthophoto read clearly, without changing its resolution.

An orthomosaic built from aerial imagery is radiometrically flat: the camera
exposes for the whole scene, so roofs sit near the top of the range and
everything in shadow -- under trees, beside walls, inside courtyards -- is
squashed into the bottom few levels. The detail is in the file; it is just
compressed into a range the eye cannot separate. Measured on this project's
orthophoto at 5 cm/px: the spatial power spectrum falls off smoothly all the
way to Nyquist, so the image is NOT blurred and nothing is missing. Only the
contrast is.

Two steps, in this order:

  * CLAHE on the L channel of LAB, so only lightness moves and colours are
    left alone. Contrast-limited means a tile whose pixels are already spread
    out is barely touched, while a crushed shadow tile is opened up; the clip
    limit stops it from turning noise into texture.
  * A mild unsharp mask, which sharpens edges that are genuinely there.

Neither step invents detail -- they redistribute what the orthophoto already
holds. Nothing here is a substitute for resolution: if more real detail is
wanted, that comes from orthophoto_resolution, not from here.

No-data is excluded from the histograms. Without that, the transparent area
around and inside the survey would be read as a huge block of black and would
drag every tile it touches.

Can also be run on an orthophoto that already exists:

    python -m opendm.orthophoto_clarity <orthophoto.tif> [clip_limit] [unsharp_amount]
"""

import os
import sys

import numpy as np
from osgeo import gdal

from opendm import log


# How hard CLAHE may stretch one tile. 2.0 opens shadows without turning grain
# into texture; above ~4 an orthophoto starts to look processed.
DEFAULT_CLIP_LIMIT = 2.0
# CLAHE works on a grid of tiles; 8 x 8 over a survey this size puts each tile
# at roughly 50 m, which is the scale a shadow actually covers.
DEFAULT_TILE_GRID = 8
# Unsharp strength. 0.5 is a nudge; past ~1.0 edges start to halo.
DEFAULT_UNSHARP_AMOUNT = 0.5
DEFAULT_UNSHARP_SIGMA = 1.0


def _measure(rgb, valid):
    """Edge energy and global contrast over the real pixels only."""
    g = rgb.astype(np.float32).mean(axis=2)
    g[~valid] = np.nan
    gx = np.abs(np.diff(g, axis=1))
    gy = np.abs(np.diff(g, axis=0))
    with np.errstate(invalid="ignore"):
        edge = float(np.nanmean([np.nanmean(gx), np.nanmean(gy)]))
        contrast = float(np.nanstd(g))
    return edge, contrast


def enhance_clarity(orthophoto_file,
                    clip_limit=DEFAULT_CLIP_LIMIT,
                    tile_grid=DEFAULT_TILE_GRID,
                    unsharp_amount=DEFAULT_UNSHARP_AMOUNT,
                    unsharp_sigma=DEFAULT_UNSHARP_SIGMA):
    """Raise the orthophoto's local contrast in place. Returns measured facts."""
    if clip_limit is None or clip_limit <= 0:
        log.ODM_INFO("Orthophoto clarity: disabled")
        return None

    if not os.path.isfile(orthophoto_file):
        log.ODM_WARNING("Orthophoto clarity: %s does not exist" % orthophoto_file)
        return None

    import cv2

    ds = gdal.Open(orthophoto_file, gdal.GA_Update)
    if ds is None:
        log.ODM_WARNING("Orthophoto clarity: GDAL could not open %s" % orthophoto_file)
        return None

    try:
        band_count = int(ds.RasterCount)
        if band_count < 3:
            log.ODM_WARNING("Orthophoto clarity: needs at least 3 colour bands, found %s -- skipping" % band_count)
            return None

        has_alpha = band_count >= 4
        colour_bands = [1, 2, 3]
        rgb = np.dstack([ds.GetRasterBand(i).ReadAsArray() for i in colour_bands])
        if rgb.dtype != np.uint8:
            log.ODM_WARNING("Orthophoto clarity: expected 8-bit bands, found %s -- skipping" % rgb.dtype)
            return None

        if has_alpha:
            valid = ds.GetRasterBand(band_count).ReadAsArray() > 0
        else:
            valid = rgb.any(axis=2)
        if not valid.any():
            log.ODM_WARNING("Orthophoto clarity: orthophoto is entirely empty -- skipping")
            return None

        before = _measure(rgb, valid)

        lab = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB)
        del rgb
        lightness = lab[:, :, 0]

        # Stand the no-data pixels in at the median of the real ones so they
        # neither darken nor brighten the tile histograms they fall in. They
        # are put back to nothing at the end regardless.
        hole = ~valid
        if hole.any():
            stand_in = np.uint8(np.median(lightness[valid]))
            lightness[hole] = stand_in

        clahe = cv2.createCLAHE(clipLimit=float(clip_limit),
                                tileGridSize=(int(tile_grid), int(tile_grid)))
        lab[:, :, 0] = clahe.apply(lightness)
        out = cv2.cvtColor(lab, cv2.COLOR_LAB2RGB)
        del lab

        if unsharp_amount and unsharp_amount > 0:
            blurred = cv2.GaussianBlur(out, (0, 0), float(unsharp_sigma))
            out = cv2.addWeighted(out, 1.0 + float(unsharp_amount),
                                  blurred, -float(unsharp_amount), 0)
            del blurred

        # The stand-in colour and any halo the blur pushed across the edge go
        # back to nothing, so the transparent area stays exactly transparent.
        if hole.any():
            out[hole] = 0

        after = _measure(out, valid)

        for offset, idx in enumerate(colour_bands):
            ds.GetRasterBand(idx).WriteArray(out[:, :, offset])
        ds.FlushCache()

        stats = {
            "clip_limit": float(clip_limit),
            "tile_grid": int(tile_grid),
            "unsharp_amount": float(unsharp_amount),
            "edge_energy_before": before[0],
            "edge_energy_after": after[0],
            "contrast_before": before[1],
            "contrast_after": after[1],
        }
        log.ODM_INFO(
            "Orthophoto clarity: local contrast raised (CLAHE clip %.1f, %dx%d tiles, "
            "unsharp %.2f) -- edge detail %.2f -> %.2f, contrast %.1f -> %.1f"
            % (float(clip_limit), int(tile_grid), int(tile_grid), float(unsharp_amount),
               before[0], after[0], before[1], after[1])
        )
        return stats
    finally:
        ds = None


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    clip = float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_CLIP_LIMIT
    amount = float(sys.argv[3]) if len(sys.argv) > 3 else DEFAULT_UNSHARP_AMOUNT
    print(enhance_clarity(sys.argv[1], clip_limit=clip, unsharp_amount=amount))
