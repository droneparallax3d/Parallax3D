# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""One pixel convention for GCP image marks, and the turn between the two.

A photo taken with the camera turned stores its pixels un-rotated; only an
EXIF orientation tag (1 = none, 2-8 = a flip or a 90 degree turn) says which
way up it is. Two conventions follow from that, and mixing them is what makes
a GCP marked on a rotated photo land metres off and get dropped by the solve:

* RAW  -- the pixels as stored. OpenSfM works in these everywhere: features,
  camera models, and its reading of gcp_list.txt, which normalises a mark
  against the photo's raw width/height with no regard for orientation
  (see opensfm/io.py, _read_gcp_list_lines). ODM and any other tool that
  reads a gcp_list.txt expects the same.
* DISPLAY -- the pixels of the photo turned the right way up, which is what
  the GCP editor shows and what the user's click means (api/image_crop.py
  applies PIL's exif_transpose).

For a photo with no rotation the two are identical, which is why this only
ever shows up on rotated photos, and only on some of them.

The rule in this codebase: **gcp_list.txt always holds RAW pixels**, marked
by the PIXEL_SPACE_MARKER line, so every consumer -- OpenSfM, the split-merge
submodels, a remote node, the quick GCP update, any future one -- is right
without converting anything. The single place that converts is the GCP
editor, which turns marks into DISPLAY on the way out and back to RAW on the
way in. Files written before this rule carry no marker and are migrated once.

Nothing here is tied to a dataset, camera, image count or CRS.
"""
import shutil

PIXEL_SPACE_MARKER = "# pixel_space: raw"
ROTATED = (5, 6, 7, 8)


def turns(orientation) -> bool:
    """True when this orientation makes the two conventions differ."""
    try:
        return int(orientation or 1) != 1
    except (TypeError, ValueError):
        return False


def swaps_sides(orientation) -> bool:
    """True when the EXIF turn also swaps the photo's width and height."""
    try:
        return int(orientation or 1) in ROTATED
    except (TypeError, ValueError):
        return False


def corrected_to_raw(x, y, width, height, orientation):
    """DISPLAY pixel -> RAW pixel. `width`/`height` are the RAW ones.
    The inverse of what PIL's exif_transpose does to the image."""
    o = int(orientation or 1)
    if o == 2:
        return (width - 1) - x, y
    if o == 3:
        return (width - 1) - x, (height - 1) - y
    if o == 4:
        return x, (height - 1) - y
    if o == 5:
        return y, x
    if o == 6:
        return y, (height - 1) - x
    if o == 7:
        return (width - 1) - y, (height - 1) - x
    if o == 8:
        return (width - 1) - y, x
    return x, y


def raw_to_corrected(x, y, width, height, orientation):
    """RAW pixel -> DISPLAY pixel. `width`/`height` are the RAW ones."""
    o = int(orientation or 1)
    if o == 2:
        return (width - 1) - x, y
    if o == 3:
        return (width - 1) - x, (height - 1) - y
    if o == 4:
        return x, (height - 1) - y
    if o == 5:
        return y, x
    if o == 6:
        return (height - 1) - y, x
    if o == 7:
        return (height - 1) - y, (width - 1) - x
    if o == 8:
        return y, (width - 1) - x
    return x, y


def file_is_raw(path) -> bool:
    """Whether a gcp_list.txt already follows the raw-pixel rule."""
    try:
        with open(path, "r", encoding="utf-8-sig", errors="replace") as handle:
            for line in handle:
                if line.strip() == PIXEL_SPACE_MARKER:
                    return True
    except OSError:
        return False
    return False


def rotated_photo_frames(photos):
    """{file name: (raw width, raw height, orientation)} for the photos the
    EXIF turns -- the only ones whose marks differ between the conventions."""
    frames = {}
    for photo in photos or []:
        name = getattr(photo, "filename", None)
        width = getattr(photo, "width", None)
        height = getattr(photo, "height", None)
        orientation = getattr(photo, "orientation", 1)
        if name and width and height and turns(orientation):
            frames[str(name)] = (float(width), float(height), int(orientation))
    return frames


def convert_lines(lines, frames, to_raw=True):
    """gcp_list.txt lines with the marks of rotated photos turned into the
    other convention. Returns (lines, number turned). The SRS header, comments
    and coordinates-only GCP lines pass through untouched."""
    turn = corrected_to_raw if to_raw else raw_to_corrected
    out = []
    converted = 0
    for line in lines:
        parts = line.split()
        frame = frames.get(parts[5]) if len(parts) >= 6 and not line.lstrip().startswith("#") else None
        if frame is not None:
            try:
                px, py = float(parts[3]), float(parts[4])
            except ValueError:
                out.append(line)
                continue
            width, height, orientation = frame
            if to_raw and swaps_sides(orientation) and (px > height or py > width) \
                    and 0 <= px <= width and 0 <= py <= height:
                # Cannot be a display pixel of this turned photo (the display
                # is height x width) but fits the raw frame: already raw.
                out.append(line)
                continue
            nx, ny = turn(px, py, width, height, orientation)
            parts[3] = "%.2f" % nx
            parts[4] = "%.2f" % ny
            line = " ".join(parts)
            converted += 1
        out.append(line)
    return out, converted


def write_for_opensfm(src_path, dst_path, photos):
    """Put the project's gcp_list.txt where OpenSfM reads it. A file that
    already follows the raw-pixel rule is copied as is; one written before the
    rule has the marks of its rotated photos turned on the way in."""
    from opendm import log

    if file_is_raw(src_path):
        shutil.copyfile(src_path, dst_path)
        return 0
    frames = rotated_photo_frames(photos)
    if not frames:
        shutil.copyfile(src_path, dst_path)
        return 0
    with open(src_path, "r", encoding="utf-8-sig", errors="replace") as handle:
        lines = handle.read().replace("﻿", "").rstrip("\n").split("\n")
    lines, converted = convert_lines(lines, frames, to_raw=True)
    with open(dst_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("\n".join(lines) + "\n")
    if converted:
        log.ODM_INFO("GCP marks on %s EXIF-rotated photo(s) turned into raw image pixels for OpenSfM" % converted)
    return converted
