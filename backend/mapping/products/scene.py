# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Discover and prepare processing products for 2D/3D viewers."""

from __future__ import annotations

import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Tuple

from pipelines.dataset import images_dir
from opendm import layout_paths as _lp

# Avoid re-opening huge reconstruction.json on every map poll (Windows file locks).
_RECON_CACHE: Dict[str, Tuple[float, Dict[str, Any]]] = {}

# Raw EXIF GPS per image, cached by (path -> (mtime, (lat, lon, alt) | None)) so
# repeated reconstruction.json updates during a run (OpenSfM rewrites it several
# times) don't re-open every source image's EXIF on each poll -- the images
# themselves don't change after import.
_GPS_CACHE: Dict[str, Tuple[float, Optional[Tuple[float, float, float]]]] = {}

# WGS84 ellipsoid semi-major/semi-minor axes (meters).
_WGS84_A = 6378137.0
_WGS84_B = 6356752.314245


def _ecef_from_lla(lat_deg: float, lon_deg: float, alt_m: float) -> Tuple[float, float, float]:
    a2 = _WGS84_A * _WGS84_A
    b2 = _WGS84_B * _WGS84_B
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    coslat = math.cos(lat)
    sinlat = math.sin(lat)
    L = 1.0 / math.sqrt(a2 * coslat * coslat + b2 * sinlat * sinlat)
    x = (a2 * L + alt_m) * coslat * math.cos(lon)
    y = (a2 * L + alt_m) * coslat * math.sin(lon)
    z = (b2 * L + alt_m) * sinlat
    return x, y, z


def _topocentric_offset_from_lla(
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    ref_lat: float,
    ref_lon: float,
    ref_alt: float,
) -> Tuple[float, float, float]:
    """Real WGS84 ECEF -> local East/North/Up offset from a reference point --
    the same reference_lla.json + topocentric convention OpenSfM uses for the
    reconstruction.json coordinate frame (see osfm.py's write_reference_lla),
    so a raw EXIF GPS position converted this way lands in the same local
    space as the bundle-adjusted camera centers already computed above."""
    x, y, z = _ecef_from_lla(lat_deg, lon_deg, alt_m)
    rx, ry, rz = _ecef_from_lla(ref_lat, ref_lon, ref_alt)
    dx, dy, dz = x - rx, y - ry, z - rz
    sa = math.sin(math.radians(ref_lat))
    ca = math.cos(math.radians(ref_lat))
    so = math.sin(math.radians(ref_lon))
    co = math.cos(math.radians(ref_lon))
    east = -so * dx + co * dy
    north = -sa * co * dx - sa * so * dy + ca * dz
    up = ca * co * dx + ca * so * dy + sa * dz
    return east, north, up


def _find_reference_lla(reconstruction_path: str) -> Optional[Tuple[float, float, float]]:
    """reference_lla.json lives in the OpenSfM working directory (see
    osfm.py's write_reference_lla) -- reconstruction.json can be directly in
    that folder or one level down (undistorted/), so check both."""
    candidates = []
    d = os.path.dirname(reconstruction_path)
    candidates.append(os.path.join(d, "reference_lla.json"))
    parent = os.path.dirname(d)
    if parent:
        candidates.append(os.path.join(parent, "reference_lla.json"))
    for path in candidates:
        if os.path.isfile(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                lat = float(data.get("latitude"))
                lon = float(data.get("longitude"))
                alt = float(data.get("altitude") or 0.0)
                return lat, lon, alt
            except (OSError, ValueError, TypeError, json.JSONDecodeError):
                continue
    return None


def attach_camera_map_positions(
    cameras: List[Dict[str, Any]],
    reconstruction_path: Optional[str],
    georeferenced_raster: Optional[str],
) -> None:
    """Give each camera its position in the RASTER's own coordinate system.

    camera["x"]/["y"] come straight out of reconstruction.json, which is
    OpenSfM's local topocentric (East/North/Up metres from reference_lla).
    The DSM/orthophoto rasters, on the other hand, are georeferenced -- their
    GeoTransform bounds are in the project CRS (UTM easting/northing for this
    pipeline). Plotting a topocentric metre value against a UTM bound puts
    every camera hundreds of kilometres outside the map, which is why the
    DSM/DTM screen's "Image Locations" layer drew nothing.

    The two frames differ only by the origin here: reference_lla projected
    into the raster's CRS. Over a survey-sized footprint the residual rotation
    between topocentric North and grid North (meridian convergence) is far
    below one pixel, so the offset alone is the correct mapping.

    Cameras get "map_x"/"map_y" only when the transform really resolves; the
    keys stay absent otherwise so the viewer can tell "unknown" from "0".
    """
    if not cameras or not reconstruction_path or not georeferenced_raster:
        return
    try:
        ref_lla = _find_reference_lla(reconstruction_path)
    except Exception:
        ref_lla = None
    if not ref_lla:
        return
    ref_lat, ref_lon = float(ref_lla[0]), float(ref_lla[1])

    try:
        from osgeo import gdal, osr
    except Exception:
        return

    ds = gdal.Open(georeferenced_raster)
    if ds is None:
        return
    try:
        wkt = ds.GetProjection()
        if not wkt:
            return
        target = osr.SpatialReference()
        if target.ImportFromWkt(wkt) != 0:
            return
        source = osr.SpatialReference()
        source.ImportFromEPSG(4326)
        # GDAL 3 honours the authority's axis order, so EPSG:4326 feeds in as
        # (lat, lon). Force traditional lon/lat where the API exists so the
        # same call works on both GDAL 2 and 3.
        for srs in (source, target):
            try:
                srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
            except AttributeError:
                pass
        transform = osr.CoordinateTransformation(source, target)
        origin = transform.TransformPoint(ref_lon, ref_lat)
    except Exception:
        return
    finally:
        ds = None

    if not origin:
        return
    origin_x, origin_y = float(origin[0]), float(origin[1])
    for cam in cameras:
        try:
            cam["map_x"] = origin_x + float(cam["x"])
            cam["map_y"] = origin_y + float(cam["y"])
        except (KeyError, TypeError, ValueError):
            continue


def _raw_gps_for_image(image_path: str) -> Optional[Tuple[float, float, float]]:
    """Real EXIF GPS lat/lon/alt straight from the source image file (the
    drone's original onboard GPS fix) -- reuses the same piexif-based parser
    already used by the Images gallery / geotag scan, cached by file mtime so
    repeated calls across reconstruction.json updates don't re-parse EXIF for
    images that haven't changed."""
    try:
        mtime = os.path.getmtime(image_path)
    except OSError:
        return None
    cached = _GPS_CACHE.get(image_path)
    if cached and cached[0] == mtime:
        return cached[1]
    result: Optional[Tuple[float, float, float]] = None
    try:
        from geotag.service import scan_image

        info = scan_image(image_path)
        if info.has_gps and info.lat is not None and info.lon is not None:
            result = (info.lat, info.lon, info.alt or 0.0)
    except Exception:
        result = None
    _GPS_CACHE[image_path] = (mtime, result)
    return result


def dataset_root(project_path: str, dataset_name: str) -> str:
    return os.path.join(project_path, dataset_name)


def _first_existing(*paths: str) -> Optional[str]:
    for p in paths:
        if p and os.path.isfile(p):
            return p
    return None


def _first_dir_file(folder: str, names: List[str]) -> Optional[str]:
    if not folder or not os.path.isdir(folder):
        return None
    for name in names:
        p = os.path.join(folder, name)
        if os.path.isfile(p):
            return p
    # fallback: any matching extension
    try:
        for fn in os.listdir(folder):
            low = fn.lower()
            for name in names:
                if low.endswith(os.path.splitext(name)[1].lower()) and name.split(".")[0] in low:
                    return os.path.join(folder, fn)
    except OSError:
        pass
    return None


def _first_matching_file(folder: str, extensions: Tuple[str, ...], keywords: Tuple[str, ...] = ()) -> Optional[str]:
    if not folder or not os.path.isdir(folder):
        return None
    try:
        for fn in os.listdir(folder):
            path = os.path.join(folder, fn)
            if not os.path.isfile(path):
                continue
            low = fn.lower()
            if not low.endswith(extensions):
                continue
            if keywords and not any(keyword in low for keyword in keywords):
                continue
            return path
    except OSError:
        return None
    return None


def _count_points(path: Optional[str]) -> Optional[int]:
    """Read vertex/point count from PLY header or LAZ via PDAL (best-effort)."""
    if not path or not os.path.isfile(path):
        return None
    low = path.lower()
    try:
        if low.endswith(".ply"):
            with open(path, "rb") as f:
                for _ in range(80):
                    line = f.readline().decode("ascii", "ignore").strip()
                    if line.startswith("element vertex"):
                        return int(line.split()[-1])
                    if line == "end_header":
                        break
        elif low.endswith((".laz", ".las")):
            import json
            import subprocess

            pdal = shutil_which_pdal()
            if not pdal:
                return None
            out = subprocess.check_output(
                [pdal, "info", path, "--summary"],
                text=True,
                errors="replace",
                timeout=60,
            )
            data = json.loads(out)
            return int(data.get("summary", {}).get("num_points") or 0) or None
    except Exception:
        return None
    return None


def shutil_which_pdal() -> Optional[str]:
    """Locate the PDAL binary this install ships.

    The bundled copy lives at backend/SuperBuild/install/bin/. This file sits
    at backend/mapping/products/scene.py, so reaching the backend root takes
    THREE dirname() hops -- it previously took two and pointed at
    backend/mapping/SuperBuild/, a path that has never existed. PDAL was
    therefore only ever found when it happened to be on PATH, and every LAZ
    read silently returned nothing on a normal install.
    """
    import shutil

    found = shutil.which("pdal")
    if found:
        return found

    backend_root = os.path.dirname(  # backend/
        os.path.dirname(  # backend/mapping/
            os.path.dirname(os.path.abspath(__file__))  # backend/mapping/products/
        )
    )
    for name in ("pdal.exe", "pdal"):
        cand = os.path.join(backend_root, "SuperBuild", "install", "bin", name)
        if os.path.isfile(cand):
            return cand
    return None


def _is_likely_sparse_only(root: str) -> bool:
    """True when OpenMVS dense stage was skipped (fast-orthophoto)."""
    if os.path.isdir(_lp.path(root, "odm_openmvs")):
        return False
    # Local/Windows ODM keeps OpenMVS under opensfm/undistorted/openmvs
    if os.path.isdir(os.path.join(root, "opensfm", "undistorted", "openmvs")):
        return False
    laz = _lp.path(root, "odm_georeferencing", "odm_georeferenced_model.laz")
    # Dense georeferenced clouds are typically tens of MB+
    if os.path.isfile(laz) and os.path.getsize(laz) > 2_000_000:
        return False
    return True


def discover_products(project_path: str, dataset_name: str) -> Dict[str, Any]:
    root = dataset_root(project_path, dataset_name)
    geo = _lp.path(root, "odm_georeferencing")
    _REL_geo = "odm_georeferencing"
    ortho = _lp.path(root, "odm_orthophoto")
    _REL_ortho = "odm_orthophoto"
    parallax = os.path.join(root, "parallax3d_products")
    opensfm = _lp.path(root, "opensfm")
    _REL_opensfm = "opensfm"
    entwine = os.path.join(root, "entwine_pointcloud")
    dem_dir = _lp.path(root, "odm_dem")
    _REL_dem_dir = "odm_dem"
    texturing = _lp.path(root, "odm_texturing")
    _REL_texturing = "odm_texturing"
    texturing_25d = _lp.path(root, "odm_texturing_25d")
    _REL_texturing_25d = "odm_texturing_25d"
    meshing = _lp.path(root, "odm_meshing")
    _REL_meshing = "odm_meshing"
    report_dir = _lp.path(root, "odm_report")
    _REL_report_dir = "odm_report"

    point_cloud = _first_existing(
        os.path.join(parallax, "parallax3d_georeferenced_cloud.laz"),
        os.path.join(parallax, "parallax3d_georeferenced_cloud.las"),
        _first_matching_file(parallax, (".laz", ".las"), ("georef", "cloud")) or "",
        _lp.path(root, _REL_geo, "odm_georeferenced_model.laz"),
        _lp.path(root, _REL_geo, "odm_georeferenced_model.ply"),
        _lp.path(root, _REL_geo, "odm_georeferenced_model.las"),
        _first_dir_file(geo, ["odm_georeferenced_model.laz", "odm_georeferenced_model.ply"]) or "",
        _first_matching_file(root, (".laz", ".las"), ("cloud", "georef", "point")) or "",
    )
    dense = _first_existing(
        os.path.join(parallax, "parallax3d_dense_cloud.ply"),
        _first_matching_file(parallax, (".ply",), ("dense", "cloud", "point")) or "",
        _lp.path(root, "parallax3d_preview", "general_engine_point_cloud.ply"),
        _lp.path(root, "odm_filterpoints", "point_cloud.ply"),
        _lp.path(root, _REL_geo, "odm_georeferenced_model.ply"),
        _lp.path(root, _REL_opensfm, "undistorted", "depthmaps", "merged.ply"),
        _lp.path(root, _REL_opensfm, "undistorted", "openmvs", "scene_dense.ply"),
        _lp.path(root, "odm_openmvs", "scene_dense.ply"),
        _lp.path(root, _REL_opensfm, "reconstruction.ply"),
        _first_matching_file(root, (".ply",), ("dense", "cloud", "point", "parallax")) or "",
        _first_matching_file(root, (".ply",)) or "",
    )
    orthophoto = _first_existing(
        os.path.join(parallax, "parallax3d_orthomosaic.tif"),
        os.path.join(parallax, "parallax3d_orthomosaic.png"),
        _first_matching_file(parallax, (".tif", ".tiff", ".png", ".jpg", ".jpeg"), ("ortho", "mosaic")) or "",
        _lp.path(root, _REL_ortho, "odm_orthophoto.tif"),
        _lp.path(root, _REL_ortho, "odm_orthophoto.png"),
        _lp.path(root, _REL_ortho, "odm_orthophoto.tif.original.tif"),
        _first_matching_file(root, (".tif", ".tiff", ".png", ".jpg", ".jpeg"), ("ortho", "mosaic")) or "",
    )
    reconstruction = _first_existing(
        _lp.path(root, _REL_opensfm, "reconstruction.json"),
        _lp.path(root, _REL_opensfm, "reconstruction.topocentric.json"),
        _lp.path(root, _REL_opensfm, "undistorted", "reconstruction.json"),
    )
    geo_txt = _first_existing(os.path.join(root, "geo.txt"))
    cameras = _first_existing(os.path.join(root, "cameras.json"))

    dsm = _first_existing(_lp.path(root, _REL_dem_dir, "dsm.tif"))
    dtm = _first_existing(_lp.path(root, _REL_dem_dir, "dtm.tif"))
    # Full 3D textured model (odm_texturing) is preferred; fall back to the
    # 2.5D one (odm_texturing_25d) if that's the only one this run produced.
    textured_model = _first_existing(
        _lp.find(root, _REL_texturing, "parallax3d_textured_model_geo.obj"),
        _lp.find(root, _REL_texturing, "parallax3d_textured_model.obj"),
        _lp.find(root, _REL_texturing, "odm_textured_model_geo.obj"),
        _lp.find(root, _REL_texturing, "odm_textured_model.obj"),
        _lp.find(root, _REL_texturing_25d, "odm_textured_model_geo.obj"),
        _lp.find(root, _REL_texturing_25d, "odm_textured_model.obj"),
    )
    if not textured_model:
        _tm = os.path.join(root, "2. Dense cloud & mesh", "textured_model")
        textured_model = _first_existing(
            os.path.join(_tm, "textured_model_geo.obj"), os.path.join(_tm, "textured_model.obj"))
    mesh = _first_existing(
        _lp.path(root, _REL_meshing, "odm_mesh.ply"),
        _lp.path(root, _REL_meshing, "odm_25dmesh.ply"),
    )
    report = _first_existing(
        _lp.path(root, _REL_report_dir, "parallax3d_report.pdf"),
        _lp.path(root, _REL_report_dir, "report.pdf"),
    )
    contours = _first_existing(
        _lp.path(root, "odm_contours.geojson"),
        _lp.path(root, "odm_contours.dxf"),
    )

    return {
        "dataset_root": root,
        "images_path": images_dir(project_path, dataset_name),
        "point_cloud": point_cloud,
        "dense_ply": dense,
        "orthophoto": orthophoto,
        "reconstruction": reconstruction,
        "geo_txt": geo_txt,
        "cameras_json": cameras,
        "entwine": entwine if os.path.isdir(entwine) else None,
        "dsm": dsm,
        "dtm": dtm,
        "textured_model": textured_model,
        "mesh": mesh,
        "contours": contours,
        "report": report,
        "has_3d": bool(point_cloud or dense or reconstruction),
        "has_2d": bool(orthophoto or geo_txt or reconstruction),
        "has_path": bool(reconstruction or geo_txt),
        "point_count": _count_points(point_cloud) or _count_points(dense) or _count_points(
            os.path.join(root, "odm_filterpoints", "point_cloud.ply")
        ),
        "dense": bool(point_cloud or dense) and not _is_likely_sparse_only(root),
    }


def _mat_from_Rodrigues(rotation: List[float]) -> List[List[float]]:
    """OpenSfM stores angle-axis rotation vector."""
    rx, ry, rz = rotation
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    kx, ky, kz = rx / theta, ry / theta, rz / theta
    c = math.cos(theta)
    s = math.sin(theta)
    v = 1 - c
    return [
        [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]


def _camera_center(rotation: List[float], translation: List[float]) -> Tuple[float, float, float]:
    """OpenSfM: X_cam = R * X_world + t  =>  C = -R^T t"""
    R = _mat_from_Rodrigues(rotation)
    tx, ty, tz = translation
    # C = -R^T * t
    cx = -(R[0][0] * tx + R[1][0] * ty + R[2][0] * tz)
    cy = -(R[0][1] * tx + R[1][1] * ty + R[2][1] * tz)
    cz = -(R[0][2] * tx + R[1][2] * ty + R[2][2] * tz)
    return cx, cy, cz


def _optical_axis(rotation: List[float], length: float = 1.0) -> Tuple[float, float, float]:
    """Camera looks along +Z in camera frame → world direction R^T * [0,0,1]."""
    R = _mat_from_Rodrigues(rotation)
    dx = R[2][0] * length
    dy = R[2][1] * length
    dz = R[2][2] * length
    return dx, dy, dz


def load_camera_path(reconstruction_path: str, images_path: Optional[str] = None) -> Dict[str, Any]:
    try:
        mtime = os.path.getmtime(reconstruction_path)
    except OSError:
        mtime = -1.0
    cache_key = f"{reconstruction_path}|{images_path or ''}"
    cached = _RECON_CACHE.get(cache_key)
    if cached and cached[0] == mtime:
        return cached[1]

    raw = None
    last_err: Optional[Exception] = None
    for _ in range(8):
        try:
            # Close the handle before JSON parse so Windows can rename the file.
            with open(reconstruction_path, "rb") as f:
                raw = f.read()
            break
        except (PermissionError, OSError) as e:
            last_err = e
            time.sleep(0.25)
    if raw is None:
        if cached:
            return cached[1]
        if last_err:
            raise last_err
        raise FileNotFoundError(reconstruction_path)

    data = json.loads(raw)
    if isinstance(data, list):
        recon = data[0] if data else {}
    else:
        recon = data

    shots = recon.get("shots") or {}
    points = recon.get("points") or {}

    # Real raw-GPS-vs-optimized comparison (RayCloud blue/green dots): the
    # reference point OpenSfM itself used to build this reconstruction's local
    # topocentric frame, so each image's own EXIF GPS can be converted into
    # the exact same space as the bundle-adjusted camera centers below.
    try:
        ref_lla = _find_reference_lla(reconstruction_path)
    except Exception:
        ref_lla = None

    cameras = []
    for name, shot in shots.items():
        rot = shot.get("rotation") or [0, 0, 0]
        trans = shot.get("translation") or [0, 0, 0]
        cx, cy, cz = _camera_center(rot, trans)
        dx, dy, dz = _optical_axis(rot, length=2.0)
        camera: Dict[str, Any] = {
            "id": name,
            "x": cx,
            "y": cy,
            "z": cz,
            "dir": [dx, dy, dz],
            # Full angle-axis rotation (not just the optical axis): the viewer
            # needs the complete orientation to place an image plane with the
            # camera's real roll, not a guessed up-vector.
            "rotation": rot,
            # Which calibrated camera model this shot used -- the key into the
            # camera_models dict returned below.
            "camera": shot.get("camera"),
        }

        # Best-effort real-data enrichment (thumbnail image path + raw GPS vs
        # optimized position) -- this is a visualization extra on top of the
        # camera pose above, which is the part every viewer actually depends
        # on. Any failure here (bad path, corrupt EXIF, a malformed
        # reference_lla.json, a degenerate GPS value) must skip just this
        # camera's extra fields, never abort the whole reconstruction load --
        # that would silently break RayCloud/3D Model/Results for every
        # camera just because one image's GPS couldn't be resolved.
        if images_path:
            try:
                image_path = os.path.join(images_path, name)
                if os.path.isfile(image_path):
                    camera["image_path"] = image_path
                    if ref_lla:
                        raw_gps = _raw_gps_for_image(image_path)
                        if raw_gps:
                            lat, lon, alt = raw_gps
                            gx, gy, gz = _topocentric_offset_from_lla(lat, lon, alt, *ref_lla)
                            if all(math.isfinite(v) for v in (gx, gy, gz)):
                                camera["gps_x"] = gx
                                camera["gps_y"] = gy
                                camera["gps_z"] = gz
                                camera["gps_lat"] = lat
                                camera["gps_lon"] = lon
                                camera["gps_alt"] = alt
            except Exception:
                pass

        cameras.append(camera)

    # Sort cameras roughly by capture order (filename) for path polyline
    cameras.sort(key=lambda c: c["id"])

    sparse = []
    # Downsample sparse points for preview
    keys = list(points.keys())
    step = max(1, len(keys) // 25000)
    for i, key in enumerate(keys):
        if i % step != 0:
            continue
        pt = points[key]
        coords = pt.get("coordinates") if isinstance(pt, dict) else None
        if not coords or len(coords) < 3:
            continue
        color = pt.get("color") if isinstance(pt, dict) else None
        sparse.append(
            {
                "x": coords[0],
                "y": coords[1],
                "z": coords[2],
                "r": int(color[0]) if color else 180,
                "g": int(color[1]) if color else 180,
                "b": int(color[2]) if color else 180,
            }
        )

    # Calibrated intrinsics as the reconstruction actually solved them
    # (focal/principal point are OpenSfM-normalised: multiply by max(width,
    # height) for pixels). This is what lets the viewer build each camera's
    # real frustum instead of one arbitrary cone for every shot.
    camera_models: Dict[str, Any] = {}
    for key, model in (recon.get("cameras") or {}).items():
        if not isinstance(model, dict):
            continue
        width = model.get("width")
        height = model.get("height")
        camera_models[key] = {
            "projection_type": model.get("projection_type"),
            "width": width,
            "height": height,
            "focal_x": model.get("focal_x", model.get("focal")),
            "focal_y": model.get("focal_y", model.get("focal")),
            "c_x": model.get("c_x", 0.0),
            "c_y": model.get("c_y", 0.0),
            "aspect": (float(width) / float(height)) if width and height else None,
        }

    path = [[c["x"], c["y"], c["z"]] for c in cameras]
    result = {
        "cameras": cameras,
        "camera_models": camera_models,
        "path": path,
        "sparse_points": sparse,
        "count_cameras": len(cameras),
        "count_points": len(sparse),
        "source": reconstruction_path,
    }
    if mtime >= 0:
        _RECON_CACHE[cache_key] = (mtime, result)
    return result


def load_geo_txt_path(geo_txt: str) -> Dict[str, Any]:
    """Fallback 2D/3D path from geo.txt (lon lat [alt])."""
    cameras = []
    with open(geo_txt, "r", encoding="utf-8") as f:
        lines = [ln.strip() for ln in f if ln.strip() and not ln.strip().startswith("#")]
    for i, line in enumerate(lines[1:] if lines else []):
        parts = line.split()
        if len(parts) < 3:
            continue
        name = parts[0]
        try:
            x = float(parts[1])
            y = float(parts[2])
            z = float(parts[3]) if len(parts) >= 4 else 0.0
        except ValueError:
            continue
        # geo.txt WGS84: x=lon y=lat — convert to local ENU-ish meters around first point
        cameras.append({"id": name, "lon": x, "lat": y, "alt": z, "i": i})

    if not cameras:
        return {"cameras": [], "path": [], "sparse_points": [], "count_cameras": 0, "count_points": 0}

    lat0 = sum(c["lat"] for c in cameras) / len(cameras)
    lon0 = sum(c["lon"] for c in cameras) / len(cameras)
    m_per_deg_lat = 111320.0
    m_per_deg_lon = 111320.0 * math.cos(math.radians(lat0))
    out = []
    path = []
    for c in cameras:
        east = (c["lon"] - lon0) * m_per_deg_lon
        north = (c["lat"] - lat0) * m_per_deg_lat
        up = c["alt"]
        out.append(
            {
                "id": c["id"],
                "x": east,
                "y": up,
                "z": -north,  # three.js Y-up; keep Z as -north for map-like feel
                "dir": [0, -1, 0],
                "lon": c["lon"],
                "lat": c["lat"],
                "alt": c["alt"],
            }
        )
        path.append([east, up, -north])

    return {
        "cameras": out,
        "path": path,
        "sparse_points": [],
        "count_cameras": len(out),
        "count_points": 0,
        "source": geo_txt,
        "geo_origin": {"lat": lat0, "lon": lon0},
    }


def _load_quality_stats(project_path: str, dataset_name: str) -> Optional[Dict[str, Any]]:
    """Best-effort read of odm_report/stats.json (written by the report stage).
    Never raises — a missing/partial/locked file just means no quality data yet.
    """
    stats_path = os.path.join(dataset_root(project_path, dataset_name), "odm_report", "stats.json")
    if not os.path.isfile(stats_path):
        return None
    try:
        with open(stats_path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, json.JSONDecodeError):
        return None

    recon = data.get("reconstruction_statistics") or {}
    quality = {
        "reprojection_error_pixels": recon.get("reprojection_error_pixels"),
        "reprojection_error_normalized": recon.get("reprojection_error_normalized"),
        "has_gcp": recon.get("has_gcp"),
        "reconstructed_points_count": recon.get("reconstructed_points_count"),
        "reconstructed_shots_count": recon.get("reconstructed_shots_count"),
    }
    if recon.get("has_gcp"):
        try:
            import api.gcp_residuals as gcp_residuals_mod

            residuals = gcp_residuals_mod.gcp_residuals(dataset_root(project_path, dataset_name))
        except Exception:
            residuals = None
        if residuals:
            summary = residuals["summary"]
            quality.update(
                {
                    "gcp_count": summary.get("count"),
                    "gcp_rms_3d_m": summary.get("rms_3d_m"),
                    "gcp_rms_horizontal_m": summary.get("rms_horizontal_m"),
                    "gcp_rms_z_m": summary.get("rms_z_m"),
                }
            )
    return quality


def get_scene(project_path: str, dataset_name: str) -> Dict[str, Any]:
    products = discover_products(project_path, dataset_name)
    scene: Dict[str, Any] = {"products": products, "cameras": [], "path": [], "sparse_points": []}
    if products.get("reconstruction"):
        try:
            loaded = load_camera_path(products["reconstruction"], images_dir(project_path, dataset_name))
            scene.update(loaded)
        except (PermissionError, OSError, json.JSONDecodeError, ValueError):
            # File locked/being rewritten mid-process — fall back to GPS path.
            if products.get("geo_txt"):
                scene.update(load_geo_txt_path(products["geo_txt"]))
    elif products.get("geo_txt"):
        loaded = load_geo_txt_path(products["geo_txt"])
        scene.update(loaded)
    scene["quality"] = _load_quality_stats(project_path, dataset_name)
    return scene


_TERRAIN_STOPS = [
    (0.00, (24, 82, 168)),    # low elevation - blue
    (0.18, (20, 150, 170)),   # blue-green
    (0.38, (48, 178, 82)),    # green
    (0.58, (182, 205, 70)),   # yellow-green
    (0.76, (242, 190, 52)),   # orange
    (0.92, (232, 92, 42)),    # red-orange
    (1.00, (170, 38, 44)),    # high elevation - red, never white
]


def _apply_terrain_colormap(norm):
    """Map a 0..1 float array to an (H, W, 3) uint8 hypsometric-tint RGB array."""
    import numpy as np

    h, w = norm.shape
    rgb = np.zeros((h, w, 3), dtype="float64")
    stops = _TERRAIN_STOPS
    for i in range(len(stops) - 1):
        t0, c0 = stops[i]
        t1, c1 = stops[i + 1]
        mask = (norm >= t0) & (norm <= t1)
        if not np.any(mask):
            continue
        span = (t1 - t0) or 1.0
        frac = ((norm[mask] - t0) / span)[:, None]
        c0a = np.array(c0, dtype="float64")
        c1a = np.array(c1, dtype="float64")
        rgb[mask] = c0a + (c1a - c0a) * frac
    return np.clip(rgb, 0, 255).astype("uint8")


def _soft_fill_for_preview(arr, valid, iterations=4):
    """Fill preview-only nodata gaps from nearby real pixels.

    The source GeoTIFF is untouched. This prevents small transparent/white
    speckles in the UI while preserving the real raster mask in diagnostics.
    """
    import numpy as np

    filled = arr.copy()
    mask = valid.copy()
    if mask.all() or not mask.any():
        return filled, mask
    for _ in range(max(1, int(iterations))):
        missing = ~mask
        if not missing.any():
            break
        acc = np.zeros_like(filled, dtype="float64")
        cnt = np.zeros(mask.shape, dtype="float64")
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            shifted_values = np.roll(np.roll(filled, dy, axis=0), dx, axis=1)
            shifted_mask = np.roll(np.roll(mask, dy, axis=0), dx, axis=1)
            if dy < 0:
                shifted_mask[dy:, :] = False
            elif dy > 0:
                shifted_mask[:dy, :] = False
            if dx < 0:
                shifted_mask[:, dx:] = False
            elif dx > 0:
                shifted_mask[:, :dx] = False
            acc += np.where(shifted_mask, shifted_values, 0.0)
            cnt += shifted_mask.astype("float64")
        fillable = missing & (cnt > 0)
        if not fillable.any():
            break
        filled[fillable] = acc[fillable] / cnt[fillable]
        mask[fillable] = True
    return filled, mask


def _hillshade_from_array(arr, valid, pixel_size_m):
    import numpy as np

    safe = arr.copy()
    if valid.any():
        safe[~valid] = float(np.nanmedian(safe[valid]))
    gy, gx = np.gradient(safe, max(float(pixel_size_m or 1.0), 0.001))
    slope = np.pi / 2.0 - np.arctan(np.hypot(gx, gy))
    aspect = np.arctan2(-gx, gy)
    azimuth = np.deg2rad(315.0)
    altitude = np.deg2rad(45.0)
    shaded = (
        np.sin(altitude) * np.sin(slope)
        + np.cos(altitude) * np.cos(slope) * np.cos(azimuth - aspect)
    )
    return np.clip((shaded + 1.0) / 2.0, 0.0, 1.0)


def make_dsm_preview(dsm_path: str, out_path: str, max_size: int = 2048) -> Dict[str, Any]:
    """Write a colorized (hypsometric-tint) PNG preview of a DSM/DTM GeoTIFF —
    an actual visualization of the elevation data, not the RGB orthophoto.
    """
    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    import numpy as np
    from osgeo import gdal
    from PIL import Image

    ds = gdal.Open(dsm_path)
    if ds is None:
        raise RuntimeError("GDAL could not open DSM/DTM raster")
    try:
        w = int(ds.RasterXSize)
        h = int(ds.RasterYSize)
        scale = min(1.0, max_size / max(h, w))
        new_w = max(1, int(w * scale))
        new_h = max(1, int(h * scale))

        band = ds.GetRasterBand(1)
        nodata = band.GetNoDataValue()
        arr = band.ReadAsArray(buf_xsize=new_w, buf_ysize=new_h).astype("float64")
        gt = ds.GetGeoTransform(can_return_null=True)
        pixel_size_m = abs(float(gt[1])) if gt else None

        valid = np.isfinite(arr)
        if nodata is not None:
            valid &= arr != nodata
        preview_arr, preview_valid = _soft_fill_for_preview(arr, valid, iterations=6)
        is_dtm_preview = "dtm" in os.path.basename(dsm_path).lower()
        finite = preview_arr[preview_valid]

        if finite.size:
            lo, hi = np.percentile(finite, [2, 98])
            if hi <= lo:
                hi = lo + 1.0
        else:
            lo, hi = 0.0, 1.0

        norm = np.clip((preview_arr - lo) / (hi - lo), 0, 1)
        rgb = _apply_terrain_colormap(norm).astype("float64")
        shade = _hillshade_from_array(preview_arr, preview_valid, pixel_size_m)
        relief = 0.62 + 0.48 * (shade - 0.5)
        rgb = np.clip(rgb * relief[:, :, None], 0, 255).astype("uint8")

        alpha = np.where(preview_valid, 255, 0).astype("uint8")
        rgba = np.dstack([rgb, alpha])
        Image.fromarray(rgba, mode="RGBA").save(out_path, format="PNG", optimize=True)

        bounds = None
        if gt:
            left = float(gt[0])
            top = float(gt[3])
            right = left + float(gt[1]) * w
            bottom = top + float(gt[5]) * h
            bounds = {
                "left": min(left, right),
                "right": max(left, right),
                "top": max(top, bottom),
                "bottom": min(top, bottom),
            }
            # Real ground sample distance of this raster's own pixels (not
            # the orthophoto's GSD) -- the DSM/DTM can be generated at a
            # different resolution than the orthomosaic.

        return {
            "path": out_path,
            "width": w,
            "height": h,
            "preview_width": new_w,
            "preview_height": new_h,
            "min_elevation": float(lo),
            "max_elevation": float(hi),
            "bounds": bounds,
            "has_alpha": True,
            "pixel_size_m": pixel_size_m,
            "rendering": "hypsometric_relief",
        }
    finally:
        ds = None


def make_hillshade_preview(
    dem_path: str,
    out_path: str,
    max_size: int = 1600,
    azimuth: float = 315.0,
    altitude: float = 45.0,
    z_factor: float = 1.0,
) -> Dict[str, Any]:
    """Write a shaded-relief (hillshade) PNG of a real DEM/DSM GeoTIFF.

    This is the base layer a topographic contour map is normally drawn over:
    it shows the terrain's own shape, so the contour lines read clearly
    instead of competing with the orthophoto's buildings and vegetation.

    The shading comes from GDAL's own hillshade algorithm (the one behind
    gdal_dem / QGIS' Hillshade) run on this raster's actual elevations, with
    the sun placed at the given azimuth/altitude -- no texture, no synthetic
    relief. NoData pixels stay fully transparent so the layer can sit over
    (or under) anything else on the map.

    The raster is downsampled into memory first so a 50 MB DEM renders in
    well under a second; the shading is still computed from real elevation
    samples, just decimated -- the same approach make_dsm_preview already
    takes for its color ramp.
    """
    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    import numpy as np
    from osgeo import gdal
    from PIL import Image

    ds = gdal.Open(dem_path)
    if ds is None:
        raise RuntimeError("GDAL could not open DEM raster for hillshade")

    # Unique in-memory names so concurrent scene polls can't collide.
    token = "%d_%d" % (os.getpid(), int(time.time() * 1000) % 1000000)
    src_mem = "/vsimem/hs_src_%s.tif" % token
    out_mem = "/vsimem/hs_out_%s.tif" % token

    try:
        w = int(ds.RasterXSize)
        h = int(ds.RasterYSize)
        scale = min(1.0, max_size / max(h, w, 1))
        new_w = max(1, int(w * scale))
        new_h = max(1, int(h * scale))

        band = ds.GetRasterBand(1)
        nodata = band.GetNoDataValue()

        # Downsample with averaging: keeps real terrain shape, drops per-pixel
        # noise that would otherwise dominate the shading at preview scale.
        small = gdal.Translate(
            src_mem,
            ds,
            width=new_w,
            height=new_h,
            resampleAlg="average",
        )
        if small is None:
            raise RuntimeError("GDAL could not downsample the DEM for hillshade")

        try:
            shaded = gdal.DEMProcessing(
                out_mem,
                small,
                "hillshade",
                azimuth=azimuth,
                altitude=altitude,
                zFactor=z_factor,
                computeEdges=True,
            )
            if shaded is None:
                raise RuntimeError("GDAL hillshade returned no result")
            try:
                gray = shaded.GetRasterBand(1).ReadAsArray()
            finally:
                shaded = None

            elevations = small.GetRasterBand(1).ReadAsArray().astype("float64")
        finally:
            small = None

        if gray is None or elevations is None:
            raise RuntimeError("GDAL hillshade produced no raster data")

        valid = np.isfinite(elevations)
        if nodata is not None:
            valid &= elevations != nodata

        gray = np.nan_to_num(gray, nan=0.0).astype("uint8")
        alpha = np.where(valid, 255, 0).astype("uint8")
        rgba = np.dstack([gray, gray, gray, alpha])
        # optimize=True costs ~13s on a 6k x 5k DEM and buys little here; a low
        # compress_level keeps the whole render under a second so the scene
        # endpoint that triggers it stays responsive.
        Image.fromarray(rgba, mode="RGBA").save(out_path, format="PNG", optimize=False, compress_level=3)

        gt = ds.GetGeoTransform(can_return_null=True)
        bounds = None
        pixel_size_m = None
        if gt:
            left = float(gt[0])
            top = float(gt[3])
            right = left + float(gt[1]) * w
            bottom = top + float(gt[5]) * h
            bounds = {
                "left": min(left, right),
                "right": max(left, right),
                "top": max(top, bottom),
                "bottom": min(top, bottom),
            }
            pixel_size_m = abs(float(gt[1]))

        return {
            "path": out_path,
            "source": dem_path,
            "width": w,
            "height": h,
            "preview_width": new_w,
            "preview_height": new_h,
            "azimuth": azimuth,
            "altitude": altitude,
            "z_factor": z_factor,
            "bounds": bounds,
            "has_alpha": True,
            "pixel_size_m": pixel_size_m,
        }
    finally:
        ds = None
        for mem_path in (src_mem, out_mem):
            try:
                gdal.Unlink(mem_path)
            except Exception:
                pass


def describe_raster_preview(source_path: str, preview_path: str) -> Dict[str, Any]:
    """Describe an already-rendered preview PNG without redoing the render.

    Lets the scene endpoint reuse a cached hillshade (the expensive part) while
    still reporting the real georeferencing the map needs to place it.
    """
    from osgeo import gdal
    from PIL import Image

    info: Dict[str, Any] = {"path": preview_path, "source": source_path, "cached": True, "has_alpha": True}

    try:
        with Image.open(preview_path) as img:
            info["preview_width"], info["preview_height"] = img.size
    except Exception:
        info["preview_width"] = None
        info["preview_height"] = None

    ds = gdal.Open(source_path)
    if ds is None:
        return info
    try:
        w = int(ds.RasterXSize)
        h = int(ds.RasterYSize)
        info["width"] = w
        info["height"] = h
        gt = ds.GetGeoTransform(can_return_null=True)
        if gt:
            left = float(gt[0])
            top = float(gt[3])
            right = left + float(gt[1]) * w
            bottom = top + float(gt[5]) * h
            info["bounds"] = {
                "left": min(left, right),
                "right": max(left, right),
                "top": max(top, bottom),
                "bottom": min(top, bottom),
            }
            info["pixel_size_m"] = abs(float(gt[1]))
        return info
    finally:
        ds = None


def sample_elevation(dem_path: str, x: float, y: float) -> Optional[float]:
    """Read the DEM's real elevation at one projected coordinate.

    Used by the Contours map's cursor readout: it returns the actual pixel
    value under that point (None outside the raster or on NoData), never an
    interpolation of the contour lines.
    """
    from osgeo import gdal

    ds = gdal.Open(dem_path)
    if ds is None:
        raise RuntimeError("GDAL could not open DEM raster")
    try:
        gt = ds.GetGeoTransform(can_return_null=True)
        if not gt:
            return None
        det = gt[1] * gt[5] - gt[2] * gt[4]
        if not det:
            return None
        dx = x - gt[0]
        dy = y - gt[3]
        px = int((dx * gt[5] - dy * gt[2]) / det)
        py = int((dy * gt[1] - dx * gt[4]) / det)
        if px < 0 or py < 0 or px >= ds.RasterXSize or py >= ds.RasterYSize:
            return None
        band = ds.GetRasterBand(1)
        arr = band.ReadAsArray(px, py, 1, 1)
        if arr is None:
            return None
        value = float(arr[0][0])
        nodata = band.GetNoDataValue()
        if nodata is not None and value == nodata:
            return None
        if value != value or value in (float("inf"), float("-inf")):
            return None
        return value
    finally:
        ds = None


_PLY_TYPES = {
    "char": "i1", "int8": "i1",
    "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2",
    "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4",
    "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4",
    "double": "f8", "float64": "f8",
}


def _parse_ply_header(path: str) -> Dict[str, Any]:
    """Read a binary PLY header: vertex count, property names/types, data offset.

    Written generically because the pipeline's own dense cloud does not use a
    textbook property order (FPCFilter writes red, BLUE, green), so assuming
    xyz+rgb layout would silently swap colour channels.
    """
    with open(path, "rb") as fh:
        raw = fh.read(65536)
    end = raw.find(b"end_header")
    if end < 0:
        raise RuntimeError("Not a PLY file (no end_header): %s" % os.path.basename(path))
    offset = end + len("end_header")
    while offset < len(raw) and raw[offset : offset + 1] in (b"\r", b"\n"):
        offset += 1

    lines = raw[:end].decode("ascii", "replace").splitlines()
    fmt = None
    count = 0
    properties: List[Tuple[str, str]] = []
    comments: List[str] = []
    in_vertex = False
    for line in lines:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "comment":
            comments.append(line.strip()[len("comment"):].strip())
        elif parts[0] == "format":
            fmt = parts[1]
        elif parts[0] == "element":
            in_vertex = parts[1] == "vertex"
            if in_vertex:
                count = int(parts[2])
        elif parts[0] == "property" and in_vertex:
            if parts[1] == "list":
                raise RuntimeError("PLY vertex list properties are not supported")
            properties.append((parts[2], parts[1]))

    if fmt != "binary_little_endian":
        raise RuntimeError("Only binary_little_endian PLY is supported (got %s)" % fmt)
    return {"count": count, "properties": properties, "offset": offset, "comments": comments}


# How many real points the browser copy of the dense cloud may keep.
#
# This is a *density* setting, not a cosmetic one. The viewer draws each point
# at a fixed size in metres, so the fraction of a surface the cloud covers on
# screen is (points per m^2) x (point size in m)^2 -- a quantity that does not
# change with zoom. Decimating too hard thins the cloud until that product
# drops below 1 and the surface breaks into visible holes as soon as the user
# dollies in far enough for each point to stop being clamped up to a whole
# pixel. 1.2 M was leaving this project's 10.6 M cloud at every 9th point
# (~14 points/m^2, 0.26 m spacing), which is exactly that case.
#
# The budget also sets how sharp the 3D view can be. Measured on this project's
# 10.5 M cloud (127 points/m^2, 8.9 cm spacing): at 3 M the preview kept every
# 4th point -> 17.8 cm spacing -> 0.28 m points, which at a working zoom of
# ~9 cm/pixel draws each point 3.3 px wide over a 2 px gap, so neighbouring
# points overlap by 60% and the real 8.9 cm detail is smeared into blobs. At
# 6 M it keeps every 2nd point -> 12.5 cm spacing -> 0.20 m points, visibly
# sharper for ~79 MB and a one-time build of about two seconds. This costs the
# processing pipeline nothing: the preview is derived from the finished cloud,
# after every stage has already run.
#
# Nothing here is dataset-specific: the stride is derived from whatever the
# source cloud actually contains, and the viewer derives its point size from
# whatever ends up in the preview.
def _dense_preview_budget() -> int:
    """How many real points the 3D viewer is allowed to receive.

    At 6 million this sat just under this project's own 10.7 M dense cloud, so
    the viewer was handed roughly half the points that exist -- which is what
    the cloud looks like when it breaks into gaps on zoom. The budget is now
    set above a normal survey's full output so nothing is thrown away unless
    the cloud is genuinely enormous, and it is read from the environment so it
    can be tuned on a slow machine without touching code.
    """
    raw = os.environ.get("PARALLAX3D_DENSE_PREVIEW_MAX_POINTS", "").strip()
    if raw:
        try:
            value = int(float(raw))
            if value > 0:
                return value
        except ValueError:
            pass
    return 16_000_000


DENSE_PREVIEW_MAX_POINTS = _dense_preview_budget()


def measure_coverage_point_size(xyz, target_fraction: float = 0.95) -> Dict[str, Any]:
    """The on-screen point size that actually closes this cloud's gaps.

    The viewer used to size points as 1.6 x sqrt(area / count), which assumes
    the points are spread evenly. A real dense cloud is clumped, so on this
    project that rule covered only about 72% of the surface and the background
    showed through everywhere -- and because the rule shrinks with point count,
    handing the viewer MORE points made the picture look worse, not better.

    So the gap structure is measured instead of assumed. Points are binned into
    a grid at a ladder of cell sizes; the fraction of the flown area that holds
    at least one point is the coverage that a point of that size would paint.
    The curve rises steeply and then flattens, because some of the area has no
    points at ANY size (water, shadow, dense canopy) -- growing the points past
    that knee only blurs detail without filling anything. The chosen size is
    the smallest one reaching `target_fraction` of the achievable plateau.

    Everything is derived from the cloud itself: no fixed sizes, no assumption
    about the survey's scale, camera or content.
    """
    import numpy as np

    count = int(xyz.shape[0])
    if count < 1000:
        return {}

    x = xyz[:, 0].astype("<f8")
    y = xyz[:, 1].astype("<f8")
    span_x = float(np.ptp(x))
    span_y = float(np.ptp(y))
    if span_x <= 0 or span_y <= 0:
        return {}

    def occupied_fraction(cell: float) -> float:
        nx = int(span_x / cell) + 1
        ny = int(span_y / cell) + 1
        if nx <= 0 or ny <= 0 or nx * ny > 80_000_000:
            return float("nan")
        ix = ((x - x.min()) / cell).astype(np.int64)
        iy = ((y - y.min()) / cell).astype(np.int64)
        # bincount, not unique: counting non-empty bins is a linear pass, while
        # unique() sorts ten million keys for the same answer.
        counts = np.bincount(ix * ny + iy, minlength=nx * ny)
        return float(np.count_nonzero(counts)) / float(nx * ny)

    # A naive spacing over the bounding box, used only to set the scale of the
    # ladder below -- the bounding box is larger than the flown area, so this
    # is an over-estimate and is corrected immediately.
    naive_spacing = (span_x * span_y / count) ** 0.5

    # At a coarse cell every part of the flown area is hit, so this measures
    # what share of the bounding box the survey actually covers.
    footprint_fraction = occupied_fraction(naive_spacing * 16.0)
    if not (0.0 < footprint_fraction <= 1.0):
        return {}
    spacing = (span_x * span_y * footprint_fraction / count) ** 0.5

    ladder = [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 3.0, 3.5, 4.0, 5.0]
    curve = []
    for k in ladder:
        frac = occupied_fraction(spacing * k)
        if frac != frac:  # NaN -- grid too large to bin
            continue
        curve.append((k, min(1.0, frac / footprint_fraction)))
    if not curve:
        return {}

    plateau = max(c for _, c in curve)
    threshold = plateau * target_fraction
    chosen_k, chosen_cov = curve[-1]
    for k, cov in curve:
        if cov >= threshold:
            chosen_k, chosen_cov = k, cov
            break

    return {
        "mean_spacing_m": spacing,
        "footprint_fraction": footprint_fraction,
        "coverage_point_size_m": spacing * chosen_k,
        "coverage_multiple": chosen_k,
        "coverage_fraction": chosen_cov,
        "coverage_plateau": plateau,
        "coverage_curve": [[k, round(c, 4)] for k, c in curve],
    }


def make_dense_preview_ply(
    src_path: str,
    out_path: str,
    max_points: int = DENSE_PREVIEW_MAX_POINTS,
) -> Dict[str, Any]:
    """Write a browser-sized copy of the REAL dense cloud.

    The pipeline's dense output is hundreds of megabytes (this project's is
    ~297 MB / 10.6 M points); handing that to a WebGL viewer over HTTP is what
    makes the 3D screens crawl. This takes every Nth point of the actual file
    -- no resampling, no smoothing, no synthesised points -- and writes a plain
    binary PLY with just position and colour, keeping the original coordinates
    exactly as they are so it stays aligned with the camera poses.

    Returns the real measured facts about what was written, including the
    decimation actually applied, so the UI can state it rather than implying
    the full cloud is on screen.
    """
    import numpy as np

    header = _parse_ply_header(src_path)
    total = int(header["count"])
    if total <= 0:
        raise RuntimeError("Dense cloud has no vertices: %s" % os.path.basename(src_path))

    names = [name for name, _ in header["properties"]]
    dtype = np.dtype([(name, "<" + _PLY_TYPES[ptype]) for name, ptype in header["properties"]])
    for axis in ("x", "y", "z"):
        if axis not in names:
            raise RuntimeError("Dense cloud has no %s coordinate" % axis)

    data = np.memmap(src_path, dtype=dtype, mode="r", offset=int(header["offset"]), shape=(total,))

    # An integer stride can only ever produce total, total/2, total/3 ... so a
    # 10.7 M cloud against a 6 M budget jumped straight to "every 2nd point"
    # and kept 5.37 M -- 11% under a budget it was allowed to fill. Picking
    # evenly spaced indices instead lands on the budget exactly, and when the
    # cloud already fits there is no decimation at all.
    if total <= int(max_points):
        stride = 1
        sample = data
    else:
        indices = np.linspace(0, total - 1, num=int(max_points)).astype(np.int64)
        sample = data[indices]
        stride = total / float(max_points)
    kept = int(sample.shape[0])

    xyz = np.empty((kept, 3), dtype="<f4")
    xyz[:, 0] = sample["x"]
    xyz[:, 1] = sample["y"]
    xyz[:, 2] = sample["z"]

    has_color = all(c in names for c in ("red", "green", "blue"))
    if has_color:
        rgb = np.empty((kept, 3), dtype="u1")
        rgb[:, 0] = sample["red"]
        rgb[:, 1] = sample["green"]
        rgb[:, 2] = sample["blue"]
    else:
        rgb = np.full((kept, 3), 200, dtype="u1")

    finite = np.isfinite(xyz).all(axis=1)
    if not finite.all():
        xyz = xyz[finite]
        rgb = rgb[finite]
        kept = int(xyz.shape[0])
    if kept <= 0:
        raise RuntimeError("Dense cloud had no finite points to preview")

    # Measured before the file is written so the answer can be recorded in the
    # header: a cached preview is served without re-reading its points, and the
    # viewer needs this size every time it loads, not only on a rebuild.
    try:
        coverage = measure_coverage_point_size(xyz)
    except Exception:
        coverage = {}

    out_dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("red", "u1"), ("green", "u1"), ("blue", "u1")])
    packed = np.empty(kept, dtype=out_dtype)
    packed["x"] = xyz[:, 0]
    packed["y"] = xyz[:, 1]
    packed["z"] = xyz[:, 2]
    packed["red"] = rgb[:, 0]
    packed["green"] = rgb[:, 1]
    packed["blue"] = rgb[:, 2]

    sampling_note = (
        "all %d points of %s" % (total, os.path.basename(src_path))
        if stride == 1
        else "%d of %d points of %s, evenly spaced" % (kept, total, os.path.basename(src_path))
    )
    header_text = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        "comment Parallax3D dense preview: %s\n"
        "comment Parallax3D preview budget %d\n"
        "%s"
        "element vertex %d\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "end_header\n"
    ) % (
        sampling_note,
        int(max_points),
        (
            "comment Parallax3D coverage point size %.6f multiple %.4f fraction %.4f\n"
            % (
                coverage["coverage_point_size_m"],
                coverage["coverage_multiple"],
                coverage["coverage_fraction"],
            )
            if coverage.get("coverage_point_size_m")
            else ""
        ),
        kept,
    )

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    tmp_path = out_path + ".tmp"
    with open(tmp_path, "wb") as fh:
        fh.write(header_text.encode("ascii"))
        fh.write(packed.tobytes())
    os.replace(tmp_path, out_path)

    del data

    mins = xyz.min(axis=0)
    maxs = xyz.max(axis=0)
    return {
        "path": out_path,
        **coverage,
        "source": src_path,
        "source_points": total,
        "preview_points": kept,
        "stride": stride,
        "decimated": bool(stride != 1),
        "budget": int(max_points),
        "has_color": bool(has_color),
        "bounds": {
            "min": [float(mins[0]), float(mins[1]), float(mins[2])],
            "max": [float(maxs[0]), float(maxs[1]), float(maxs[2])],
        },
        "file_size_bytes": os.path.getsize(out_path),
    }


def _ordinal_suffix(value: int) -> str:
    if 10 <= value % 100 <= 20:
        return "th"
    return {1: "st", 2: "nd", 3: "rd"}.get(value % 10, "th")


def describe_dense_preview(
    src_path: str,
    out_path: str,
    max_points: Optional[int] = None,
) -> Dict[str, Any]:
    """Facts about an already-written dense preview, without rebuilding it.

    Also reports whether the cached file was written under the point budget
    currently in force. A preview built under an older, smaller budget is still
    newer than the source cloud, so an mtime check alone keeps serving a copy
    that holds fewer real points than the setting asks for.
    """
    info = _parse_ply_header(out_path)
    budget = None
    coverage: Dict[str, Any] = {}
    for comment in info.get("comments", []):
        if comment.startswith("Parallax3D preview budget"):
            try:
                budget = int(comment.split()[-1])
            except (ValueError, IndexError):
                budget = None
        elif comment.startswith("Parallax3D coverage point size"):
            # "... coverage point size <m> multiple <x> fraction <f>"
            parts = comment.split()
            try:
                coverage = {
                    "coverage_point_size_m": float(parts[4]),
                    "coverage_multiple": float(parts[6]),
                    "coverage_fraction": float(parts[8]),
                }
            except (ValueError, IndexError):
                coverage = {}
    return {
        "path": out_path,
        "source": src_path,
        "preview_points": int(info["count"]),
        "budget": budget,
        **coverage,
        "stale_budget": bool(max_points is not None and budget != int(max_points)),
        # A preview written before point-size measurement existed carries no
        # coverage comment. It is the right size and budget, so nothing else
        # marks it as old -- but without the measurement the viewer falls back
        # to the spacing rule that under-sizes points, so it must be rebuilt.
        "stale_measurement": not coverage,
        "cached": True,
        "file_size_bytes": os.path.getsize(out_path),
    }


def compute_dtm_statistics(dtm_path: str, max_size: int = 4096) -> Dict[str, Any]:
    """Real elevation statistics computed directly from the DTM raster's own
    valid pixels -- distinct from make_dsm_preview's percentile-stretched
    min/max (which only feeds a nice-looking color ramp for the preview
    image), and distinct from any contour metadata. Large rasters are
    sampled at up to max_size on the long side for speed (matching
    make_dsm_preview's own approach) -- the sample is still real DTM data,
    just decimated, not fabricated.
    """
    import numpy as np
    from osgeo import gdal

    ds = gdal.Open(dtm_path)
    if ds is None:
        raise RuntimeError("GDAL could not open DTM raster")
    try:
        w = int(ds.RasterXSize)
        h = int(ds.RasterYSize)
        scale = min(1.0, max_size / max(h, w, 1))
        rw = max(1, int(w * scale))
        rh = max(1, int(h * scale))
        band = ds.GetRasterBand(1)
        nodata = band.GetNoDataValue()
        arr = band.ReadAsArray(buf_xsize=rw, buf_ysize=rh).astype("float64")
        valid = np.isfinite(arr)
        if nodata is not None:
            valid &= arr != nodata
        finite = arr[valid]

        gt = ds.GetGeoTransform(can_return_null=True)
        total_area_m2 = None
        if gt and arr.size:
            full_pixel_area = abs(float(gt[1]) * float(gt[5]))
            valid_fraction = float(finite.size) / float(arr.size)
            total_area_m2 = valid_fraction * w * h * full_pixel_area

        if finite.size == 0:
            return {
                "min_elevation": None,
                "max_elevation": None,
                "mean_elevation": None,
                "median_elevation": None,
                "std_elevation": None,
                "total_area_m2": total_area_m2,
            }
        return {
            "min_elevation": float(np.min(finite)),
            "max_elevation": float(np.max(finite)),
            "mean_elevation": float(np.mean(finite)),
            "median_elevation": float(np.median(finite)),
            "std_elevation": float(np.std(finite)),
            "total_area_m2": total_area_m2,
        }
    finally:
        ds = None


_CONTOUR_ELEVATION_KEYS = ("elevation", "elev", "level", "z", "height", "contour", "value")


def read_contours_stats(contours_path: str) -> Dict[str, Any]:
    """Real stats read straight from the actual contours file's own geometry
    and attributes -- total count, elevation range, interval (the real
    spacing between distinct elevation values actually present in the file),
    and total line length. Coordinates that look geographic (lon/lat, small
    magnitude) are left as Unavailable for length rather than reporting a
    meaningless Euclidean "length" in degrees.

    Only GeoJSON is parsed (a DXF contour export returns Unavailable stats
    rather than a misleading placeholder -- no fake numbers).
    """
    result: Dict[str, Any] = {
        "format": (os.path.splitext(contours_path)[1].lstrip(".").upper() or None),
        "total_contours": None,
        "min_elevation": None,
        "max_elevation": None,
        "contour_interval_m": None,
        "total_length_m": None,
    }
    if not contours_path.lower().endswith(".geojson"):
        return result

    with open(contours_path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    features = data.get("features", []) if isinstance(data, dict) else []
    result["total_contours"] = len(features)

    elevations: List[float] = []
    coords_are_metric: Optional[bool] = None
    total_length = 0.0

    def _lines_of(geom: Dict[str, Any]):
        gtype = geom.get("type")
        coords = geom.get("coordinates")
        if gtype == "LineString":
            yield coords
        elif gtype == "MultiLineString":
            for line in coords or []:
                yield line

    for feature in features:
        props = feature.get("properties") or {}
        elev = None
        for key in _CONTOUR_ELEVATION_KEYS:
            for actual_key in props:
                if actual_key.lower() == key:
                    try:
                        elev = float(props[actual_key])
                    except (TypeError, ValueError):
                        elev = None
                    break
            if elev is not None:
                break
        if elev is not None:
            elevations.append(elev)

        geom = feature.get("geometry") or {}
        for line in _lines_of(geom):
            if not line or len(line) < 2:
                continue
            if coords_are_metric is None:
                sample = line[: min(len(line), 20)]
                coords_are_metric = max(abs(c[0]) for c in sample) > 1000
            if coords_are_metric:
                for a, b in zip(line, line[1:]):
                    total_length += math.hypot(b[0] - a[0], b[1] - a[1])

    if elevations:
        result["min_elevation"] = min(elevations)
        result["max_elevation"] = max(elevations)
        uniq = sorted({round(e, 3) for e in elevations})
        diffs = [round(b - a, 3) for a, b in zip(uniq, uniq[1:]) if b - a > 1e-6]
        if diffs:
            result["contour_interval_m"] = min(diffs)
    if coords_are_metric:
        result["total_length_m"] = total_length

    return result


def make_ortho_preview(orthophoto_path: str, out_path: str, max_size: int = 2048) -> Dict[str, Any]:
    """Write an RGBA PNG preview of the orthophoto for the 2D map view."""
    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    # Prefer GDAL on Windows; it is already required by the local engine and
    # preserves GeoTIFF alpha/mask data reliably for orthomosaic previews.
    try:
        import numpy as np
        from osgeo import gdal
        from PIL import Image

        ds = gdal.Open(orthophoto_path)
        if ds is None:
            raise RuntimeError("GDAL could not open orthophoto")
        w = int(ds.RasterXSize)
        h = int(ds.RasterYSize)
        scale = min(1.0, max_size / max(h, w))
        new_w = max(1, int(w * scale))
        new_h = max(1, int(h * scale))

        bands = []
        for idx in range(1, min(3, ds.RasterCount) + 1):
            band = ds.GetRasterBand(idx)
            arr = band.ReadAsArray(buf_xsize=new_w, buf_ysize=new_h)
            if arr.dtype != np.uint8:
                arr64 = arr.astype("float64")
                finite = arr64[np.isfinite(arr64)]
                if finite.size:
                    lo, hi = np.percentile(finite, [2, 98])
                    if hi <= lo:
                        hi = lo + 1
                    arr = np.clip((arr64 - lo) / (hi - lo) * 255, 0, 255).astype("uint8")
                else:
                    arr = np.zeros(arr.shape, dtype="uint8")
            bands.append(arr)
        if not bands:
            bands = [np.zeros((new_h, new_w), dtype="uint8")]
        while len(bands) < 3:
            bands.append(bands[-1])
        rgb = np.dstack(bands[:3])

        if ds.RasterCount >= 4:
            alpha = ds.GetRasterBand(4).ReadAsArray(buf_xsize=new_w, buf_ysize=new_h)
            if alpha.dtype != np.uint8:
                alpha = np.clip(alpha, 0, 255).astype("uint8")
        else:
            alpha = np.full((new_h, new_w), 255, dtype="uint8")
            for idx in range(1, min(3, ds.RasterCount) + 1):
                nodata = ds.GetRasterBand(idx).GetNoDataValue()
                if nodata is not None:
                    src = ds.GetRasterBand(idx).ReadAsArray(buf_xsize=new_w, buf_ysize=new_h)
                    alpha[src == nodata] = 0

        rgba = np.dstack([rgb, alpha])
        Image.fromarray(rgba, mode="RGBA").save(out_path, format="PNG", optimize=True)
        gt = ds.GetGeoTransform(can_return_null=True)
        world_width = abs(float(gt[1]) * w) if gt else float(w)
        world_height = abs(float(gt[5]) * h) if gt else float(h)
        bounds = None
        if gt:
            left = float(gt[0])
            top = float(gt[3])
            right = left + float(gt[1]) * w
            bottom = top + float(gt[5]) * h
            bounds = {
                "left": min(left, right),
                "right": max(left, right),
                "top": max(top, bottom),
                "bottom": min(top, bottom),
            }
        ds = None
        return {
            "path": out_path,
            "width": w,
            "height": h,
            "preview_width": new_w,
            "preview_height": new_h,
            "world_width": world_width,
            "world_height": world_height,
            "bounds": bounds,
            "has_alpha": True,
        }
    except Exception:
        pass

    # Try rasterio first for GeoTIFF
    try:
        import numpy as np
        import rasterio
        from PIL import Image

        with rasterio.open(orthophoto_path) as ds:
            h, w = ds.height, ds.width
            scale = min(1.0, max_size / max(h, w))
            new_w = max(1, int(w * scale))
            new_h = max(1, int(h * scale))

            if ds.count == 1:
                arr = ds.read(1, out_shape=(new_h, new_w))
                finite = arr[np.isfinite(arr)]
                if finite.size:
                    lo, hi = np.percentile(finite, [2, 98])
                    if hi <= lo:
                        hi = lo + 1
                    norm = np.clip((arr - lo) / (hi - lo) * 255, 0, 255).astype("uint8")
                else:
                    norm = np.zeros_like(arr, dtype="uint8")
                rgb = np.dstack([norm, norm, norm])
            else:
                data = ds.read(
                    list(range(1, min(3, ds.count) + 1)),
                    out_shape=(min(3, ds.count), new_h, new_w),
                    resampling=rasterio.enums.Resampling.bilinear,
                )
                bands = []
                for b in range(min(3, data.shape[0])):
                    arr = data[b]
                    if arr.dtype == np.uint8:
                        bands.append(arr)
                    else:
                        arr64 = arr.astype("float64")
                        finite = arr64[np.isfinite(arr64)]
                        if finite.size:
                            lo, hi = np.percentile(finite, [2, 98])
                            if hi <= lo:
                                hi = lo + 1
                            bands.append(np.clip((arr64 - lo) / (hi - lo) * 255, 0, 255).astype("uint8"))
                        else:
                            bands.append(np.zeros(arr64.shape, dtype="uint8"))
                while len(bands) < 3:
                    bands.append(bands[-1])
                rgb = np.dstack(bands)

            if ds.count >= 4:
                alpha = ds.read(4, out_shape=(new_h, new_w), resampling=rasterio.enums.Resampling.bilinear)
                if alpha.dtype != np.uint8:
                    alpha = np.clip(alpha, 0, 255).astype("uint8")
            else:
                alpha = ds.dataset_mask(out_shape=(new_h, new_w), resampling=rasterio.enums.Resampling.nearest)
                if alpha.dtype != np.uint8:
                    alpha = np.clip(alpha, 0, 255).astype("uint8")

            rgba = np.dstack([rgb, alpha])
            img = Image.fromarray(rgba, mode="RGBA")
            img.save(out_path, format="PNG", optimize=True)
            bounds = ds.bounds
            return {
                "path": out_path,
                "width": w,
                "height": h,
                "preview_width": new_w,
                "preview_height": new_h,
                "world_width": float(bounds.right - bounds.left),
                "world_height": float(bounds.top - bounds.bottom),
                "bounds": {
                    "left": float(bounds.left),
                    "right": float(bounds.right),
                    "top": float(bounds.top),
                    "bottom": float(bounds.bottom),
                },
                "has_alpha": True,
            }
    except Exception:
        pass

    # Pillow direct (PNG/JPEG ortho)
    from PIL import Image

    img = Image.open(orthophoto_path)
    img.thumbnail((max_size, max_size))
    if img.mode not in ("RGB", "RGBA"):
        img = img.convert("RGBA")
    elif img.mode == "RGB":
        img = img.convert("RGBA")
    img.save(out_path, format="PNG", optimize=True)
    return {
        "path": out_path,
        "width": img.width,
        "height": img.height,
        "preview_width": img.width,
        "preview_height": img.height,
        "world_width": img.width,
        "world_height": img.height,
        "bounds": None,
        "has_alpha": img.mode == "RGBA",
    }


def _parse_geo_txt_points(geo_txt_path: str) -> List[Tuple[float, float]]:
    """Read (lon, lat) pairs out of an ODM-style geo.txt (EPSG:4326 lon lat [...]).

    The first line is the CRS header (e.g. "EPSG:4326") and is skipped. Any line
    that can't be parsed as "<name> <lon> <lat> ..." is ignored rather than
    failing the whole read, since this is only used for a coarse location
    preview, not for georeferencing.
    """
    points: List[Tuple[float, float]] = []
    try:
        with open(geo_txt_path, "r", encoding="utf-8", errors="ignore") as f:
            lines = f.readlines()
    except OSError:
        return points
    for line in lines[1:]:
        parts = line.split()
        if len(parts) < 3:
            continue
        try:
            lon = float(parts[1])
            lat = float(parts[2])
        except ValueError:
            continue
        if -180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0:
            points.append((lon, lat))
    return points


def _deg2num(lat_deg: float, lon_deg: float, zoom: int) -> Tuple[float, float]:
    """Fractional slippy-map tile coordinates for a lat/lon at a given zoom."""
    lat_rad = math.radians(lat_deg)
    n = 2.0 ** zoom
    xtile = (lon_deg + 180.0) / 360.0 * n
    ytile = (1.0 - math.log(math.tan(lat_rad) + (1.0 / math.cos(lat_rad))) / math.pi) / 2.0 * n
    return xtile, ytile


def make_area_preview(
    geo_txt_path: str,
    out_path: str,
    size: Tuple[int, int] = (480, 300),
) -> Optional[Dict[str, Any]]:
    """Render a plain satellite map crop of the area a project's geotagged
    images cover -- no flight path / trajectory line drawn on it. This gives a
    "where is this data from" location thumbnail for a Recent Projects card
    before (or instead of) a processed orthomosaic exists, using the same
    lon/lat points geotagging already writes to geo.txt.
    """
    points = _parse_geo_txt_points(geo_txt_path)
    if len(points) < 1:
        return None

    lons = [p[0] for p in points]
    lats = [p[1] for p in points]
    lon_min, lon_max = min(lons), max(lons)
    lat_min, lat_max = min(lats), max(lats)

    # Pad the bbox so the covered area doesn't touch the thumbnail edges, with a
    # floor so a single-point/near-point project doesn't zoom in absurdly far.
    lon_span = max(lon_max - lon_min, 0.0025)
    lat_span = max(lat_max - lat_min, 0.0025)
    pad_lon = lon_span * 0.18
    pad_lat = lat_span * 0.18
    lon_min -= pad_lon
    lon_max += pad_lon
    lat_min -= pad_lat
    lat_max += pad_lat

    tile_size = 256
    target_w, target_h = size

    try:
        from api import tiles as tiles_mod
        from PIL import Image
    except Exception:
        return None

    zoom = 19
    for candidate in range(19, 0, -1):
        x1, y1 = _deg2num(lat_max, lon_min, candidate)
        x2, y2 = _deg2num(lat_min, lon_max, candidate)
        px_w = abs(x2 - x1) * tile_size
        px_h = abs(y2 - y1) * tile_size
        if px_w <= target_w * 1.6 and px_h <= target_h * 1.6:
            zoom = candidate
            break
    else:
        zoom = 1

    x1, y1 = _deg2num(lat_max, lon_min, zoom)  # top-left
    x2, y2 = _deg2num(lat_min, lon_max, zoom)  # bottom-right
    x_min_f, x_max_f = min(x1, x2), max(x1, x2)
    y_min_f, y_max_f = min(y1, y2), max(y1, y2)

    tile_x_min = max(0, int(math.floor(x_min_f)))
    tile_x_max = int(math.floor(x_max_f))
    tile_y_min = max(0, int(math.floor(y_min_f)))
    tile_y_max = int(math.floor(y_max_f))
    span = 2 ** zoom
    tile_x_max = min(tile_x_max, span - 1)
    tile_y_max = min(tile_y_max, span - 1)

    cols = tile_x_max - tile_x_min + 1
    rows = tile_y_max - tile_y_min + 1
    if cols <= 0 or rows <= 0 or cols * rows > 64:
        return None

    canvas = Image.new("RGB", (cols * tile_size, rows * tile_size), (30, 34, 44))
    fetched_any = False
    for ty in range(tile_y_min, tile_y_max + 1):
        for tx in range(tile_x_min, tile_x_max + 1):
            try:
                data, _content_type, _cached = tiles_mod.get_tile("satellite", zoom, tx, ty)
            except Exception:
                continue
            try:
                import io as _io

                tile_img = Image.open(_io.BytesIO(data)).convert("RGB")
            except Exception:
                continue
            canvas.paste(tile_img, ((tx - tile_x_min) * tile_size, (ty - tile_y_min) * tile_size))
            fetched_any = True

    if not fetched_any:
        return None

    crop_left = int((x_min_f - tile_x_min) * tile_size)
    crop_top = int((y_min_f - tile_y_min) * tile_size)
    crop_right = int((x_max_f - tile_x_min) * tile_size)
    crop_bottom = int((y_max_f - tile_y_min) * tile_size)
    crop_left = max(0, min(crop_left, canvas.width - 1))
    crop_top = max(0, min(crop_top, canvas.height - 1))
    crop_right = max(crop_left + 1, min(crop_right, canvas.width))
    crop_bottom = max(crop_top + 1, min(crop_bottom, canvas.height))

    cropped = canvas.crop((crop_left, crop_top, crop_right, crop_bottom))
    cropped = cropped.resize(size, Image.LANCZOS)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    cropped.save(out_path, format="PNG", optimize=True)

    return {
        "path": out_path,
        "width": size[0],
        "height": size[1],
        "bounds": {
            "left": lon_min,
            "right": lon_max,
            "top": lat_max,
            "bottom": lat_min,
        },
        "point_count": len(points),
        "zoom": zoom,
    }


def export_sparse_ply(scene: Dict[str, Any], out_path: str) -> Optional[str]:
    """Write a simple ASCII PLY from sparse points + cameras for Three.js."""
    points = scene.get("sparse_points") or []
    cameras = scene.get("cameras") or []
    if not points and not cameras:
        return None
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    verts = []
    for p in points:
        verts.append((p["x"], p["y"], p["z"], p.get("r", 180), p.get("g", 180), p.get("b", 180)))
    for c in cameras:
        verts.append((c["x"], c["y"], c["z"], 0, 113, 227))
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(verts)}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        for x, y, z, r, g, b in verts:
            f.write(f"{x} {y} {z} {int(r)} {int(g)} {int(b)}\n")
    return out_path
