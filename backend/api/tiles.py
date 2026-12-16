# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Map tile cache/proxy for the desktop UI's flight-path map.

Why this exists: the React UI needs a real satellite background behind the GPS + live
trajectory overlay. This module proxies Esri World Imagery satellite tiles so they can
be cached on disk after a successful fetch.

Tile failures intentionally return HTTP errors instead of generated placeholder
images. That lets Leaflet report real tileerror events and prevents provider failure
tiles from being cached or displayed as if they were valid map imagery.

This module does not touch anything in the photogrammetry pipeline (geotag / gnss /
pipelines / opendm) -- it is purely an API-layer concern, wired into server.py the same
way api.projects / api.gcps etc. are.
"""

from __future__ import annotations

import io
import os
import urllib.error
import urllib.request
from pathlib import Path
from typing import Tuple

# Same convention as api/projects.py's APP_DIR: a per-user, per-app data directory
# that survives across runs and isn't part of the git-tracked source tree.
APP_DIR = Path(os.environ.get("APPDATA") or Path.home() / ".parallax3d") / "Parallax3D"
TILE_CACHE_DIR = APP_DIR / "tile_cache"

USER_AGENT = "Parallax3D-Desktop/1.0 (offline tile cache for a local desktop application)"
FETCH_TIMEOUT_SECONDS = 6
MAX_ZOOM = 19

# Free, key-free ArcGIS Online basemap tiles. Attribution is added on the frontend map
# control, as required by Esri's terms of use.
#
# Cache path includes CACHE_VERSION so stale tile behavior is not reused after tile
# loading changes.
CACHE_VERSION = "v3"

TILE_SOURCES = {
    "satellite": {
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "ext": "jpg",
        "content_type": "image/jpeg",
    },
    # Light street map (GPS - PPK screen's default background).
    "streets": {
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}",
        "ext": "jpg",
        "content_type": "image/jpeg",
    },
}

class TileFetchError(RuntimeError):
    pass


def valid_tile_coords(z: int, x: int, y: int) -> bool:
    if z < 0 or z > MAX_ZOOM:
        return False
    span = 2 ** z
    return 0 <= x < span and 0 <= y < span


def _is_esri_not_available_tile(data: bytes) -> bool:
    """Detect Esri's rendered "Map Data Not Yet Available" error tile.

    The imagery service returns that tile as HTTP 200, so HTTP error handling alone
    cannot distinguish it from real imagery.
    """
    try:
        from PIL import Image

        with Image.open(io.BytesIO(data)) as img:
            pixels = list(img.convert("L").resize((32, 32)).getdata())
    except Exception:
        return False
    if not pixels:
        return False

    total = len(pixels)
    dark = sum(1 for value in pixels if value < 90)
    light = sum(1 for value in pixels if value > 205)
    mid = total - dark - light

    # Original check: a near-white background plus a solid chunk of dark caption
    # text landed in this one 256x256 tile.
    if dark > 18 and light > 500 and mid > 180:
        return True

    # The caption ("Map Data Not Yet Available" + icon) wraps differently depending
    # on which tile in the grid it lands on, so some tiles carry very little of the
    # dark text -- the check above alone can miss those (seen in practice: a whole
    # requested area comes back with the placeholder, but only some of that area's
    # tiles get flagged, so real satellite imagery and placeholder tiles end up
    # mixed in the same view). Real satellite photography is never a flat, almost
    # entirely pale tile -- there is always texture (roads/roofs/vegetation) at this
    # resolution. Catch the placeholder by how dominated by flat pale background a
    # tile is, backed by file size: a mostly-flat image compresses far smaller than
    # a genuinely detailed photo at the same dimensions/quality.
    light_ratio = light / total
    if light_ratio > 0.55 and len(data) < 15000:
        return True

    return False


def get_tile(style: str, z: int, x: int, y: int) -> Tuple[bytes, str, bool]:
    """Returns (bytes, content_type, from_cache_or_live). Raises ValueError for an
    unknown style or out-of-range tile coordinates; raises TileFetchError for network
    and provider failures so Leaflet can handle a real tile error instead of receiving
    a fake placeholder as a successful tile.
    """
    source = TILE_SOURCES.get(style)
    if not source:
        raise ValueError(f"Unknown map style: {style}")
    if not valid_tile_coords(z, x, y):
        raise ValueError(f"Tile coordinates out of range: z={z} x={x} y={y}")

    ext = source["ext"]
    content_type = source["content_type"]
    cache_dir = TILE_CACHE_DIR / CACHE_VERSION / style / str(z) / str(x)
    cache_path = cache_dir / f"{y}.{ext}"

    if cache_path.is_file():
        try:
            cached_data = cache_path.read_bytes()
        except OSError:
            cached_data = None
        if cached_data is not None:
            if style == "satellite" and _is_esri_not_available_tile(cached_data):
                try:
                    cache_path.unlink()
                except OSError:
                    pass
            else:
                return cached_data, content_type, True

    url = source["url"].format(z=z, x=x, y=y)
    try:
        request = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(request, timeout=FETCH_TIMEOUT_SECONDS) as response:
            data = response.read()
    except (urllib.error.URLError, urllib.error.HTTPError, TimeoutError, OSError) as exc:
        raise TileFetchError(f"Failed to fetch {style} tile {url}: {exc}") from exc

    if style == "satellite" and _is_esri_not_available_tile(data):
        raise TileFetchError(f"Esri imagery is not available for {url}")

    try:
        cache_path.parent.mkdir(parents=True, exist_ok=True)
        cache_path.write_bytes(data)
    except OSError:
        pass  # cache write failing shouldn't fail the tile response
    return data, content_type, True


def cache_stats() -> dict:
    """Lightweight info for a future settings/debug screen -- not required for the
    map to work, but cheap to expose."""
    if not TILE_CACHE_DIR.is_dir():
        return {"cache_dir": str(TILE_CACHE_DIR), "cached_tiles": 0, "cache_bytes": 0}
    total_files = 0
    total_bytes = 0
    for path in TILE_CACHE_DIR.rglob("*"):
        if path.is_file():
            total_files += 1
            try:
                total_bytes += path.stat().st_size
            except OSError:
                pass
    return {"cache_dir": str(TILE_CACHE_DIR), "cached_tiles": total_files, "cache_bytes": total_bytes}
