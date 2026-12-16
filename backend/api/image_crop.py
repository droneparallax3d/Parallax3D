# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Zoomed views of a source photo for GCP marking.

Marks are stored in ORIGINAL image pixels (EXIF orientation applied, which is
also how the reconstruction reads the photos), so the marking view needs the
real image size and crops of the full-resolution photo -- a thumbnail cannot
place a ~20 px target to the pixel.
"""
from __future__ import annotations

import io
import os
import threading
from collections import OrderedDict
from typing import Dict, Tuple

from PIL import Image, ImageOps

_CACHE_SIZE = 4
_cache: "OrderedDict[Tuple[str, float, int], Image.Image]" = OrderedDict()
# Orientation and stored size are a few bytes each, so many more are kept
# than decoded images: every mark of every GCP asks for them.
_frames: "OrderedDict[Tuple[str, float, int], Tuple[int, int, int]]" = OrderedDict()
_lock = threading.Lock()


def _stamp(path: str) -> Tuple[str, float, int]:
    return (path, os.path.getmtime(path), os.path.getsize(path))


def _full_image(path: str) -> Image.Image:
    """Full-resolution decode, kept for the few photos being marked right now
    so zooming and re-clicking in the same photo does not decode it again."""
    key = _stamp(path)
    with _lock:
        img = _cache.get(key)
        if img is not None:
            _cache.move_to_end(key)
            return img
    with Image.open(path) as src:
        img = ImageOps.exif_transpose(src)
        img = img.convert("RGB")
        img.load()
    with _lock:
        _cache[key] = img
        _cache.move_to_end(key)
        while len(_cache) > _CACHE_SIZE:
            _cache.popitem(last=False)
    return img


def exif_frame(path: str) -> Tuple[int, int, int]:
    """(raw width, raw height, EXIF orientation) of the photo as stored --
    what a mark has to be turned against. image_info() below gives the size
    the photo is shown and marked at, which for a turned photo is swapped."""
    key = _stamp(path)
    with _lock:
        frame = _frames.get(key)
    if frame is not None:
        return frame
    with Image.open(path) as src:
        width, height = src.size
        try:
            orientation = int(src.getexif().get(0x0112, 1) or 1)
        except Exception:
            orientation = 1
    if not 1 <= orientation <= 8:
        orientation = 1
    frame = (int(width), int(height), orientation)
    with _lock:
        _frames[key] = frame
        while len(_frames) > 512:
            _frames.popitem(last=False)
    return frame


def image_info(path: str) -> Dict[str, int]:
    with Image.open(path) as src:
        width, height = src.size
        orientation = 1
        try:
            orientation = int(src.getexif().get(0x0112, 1) or 1)
        except Exception:
            orientation = 1
    if orientation in (5, 6, 7, 8):
        width, height = height, width
    return {"width": int(width), "height": int(height)}


def crop_jpeg(path: str, cx: float, cy: float, window: float, out: int) -> bytes:
    """Square `window` x `window` original pixels centred on (cx, cy), scaled to
    `out` x `out`. Area outside the photo is filled dark so the centre of the
    view is always the requested point.

    Coordinates use the reconstruction's pixel convention (OpenSfM/OpenCV,
    also used by gcp_detect): integer x is the CENTRE of pixel column x. PIL
    places pixel x over [x, x+1), so the crop box is shifted by half a pixel;
    otherwise a click on a pixel's centre would be stored half a pixel off.
    Deep zooms show the real pixels as sharp squares (nearest neighbour) so a
    mark can be placed on one exact pixel."""
    out = max(64, min(int(out), 1200))
    window = max(4.0, float(window))
    info = image_info(path)
    scale = out / window
    # Wide views do not need every source pixel: decode at reduced size.
    if scale < 0.5:
        with Image.open(path) as src:
            src.draft("RGB", (max(1, int(src.size[0] * scale * 2)), max(1, int(src.size[1] * scale * 2))))
            img = ImageOps.exif_transpose(src).convert("RGB")
            img.load()
    else:
        img = _full_image(path)
    fx = img.size[0] / float(info["width"])
    fy = img.size[1] / float(info["height"])
    left = (cx + 0.5 - window / 2.0) * fx
    top = (cy + 0.5 - window / 2.0) * fy
    box = (left, top, left + window * fx, top + window * fy)
    pixel_view = scale >= 10
    if pixel_view:
        resample = Image.Resampling.NEAREST
    elif scale >= 1:
        resample = Image.Resampling.BICUBIC
    else:
        resample = Image.Resampling.BILINEAR
    region = img.transform(
        (out, out),
        Image.Transform.EXTENT,
        box,
        resample=resample,
        fill=1,
        fillcolor=(11, 31, 47),
    )
    buf = io.BytesIO()
    region.save(buf, "JPEG", quality=95 if pixel_view else 88)
    return buf.getvalue()
