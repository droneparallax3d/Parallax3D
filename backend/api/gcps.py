# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Project GCP inspection and lightweight editing helpers."""

from __future__ import annotations

import json
import math
import os
from opendm import layout_paths as _layout_paths
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from opendm import gcp_orientation
from pipelines.dataset import images_dir


class GcpImportError(Exception):
    """Raised when a selected GCP import file cannot be read or has no usable coordinates."""


@dataclass
class GcpObservation:
    image_name: str
    pixel_x: float
    pixel_y: float


@dataclass
class GcpPoint:
    label: str
    x: float
    y: float
    z: float
    accuracy_horizontal: Optional[float] = None
    accuracy_vertical: Optional[float] = None
    observations: List[GcpObservation] = field(default_factory=list)


def dataset_root(project_path: str, dataset_name: str) -> str:
    return os.path.join(project_path, dataset_name)


def _candidate_gcp_paths(root: str) -> List[str]:
    return [
        os.path.join(root, "gcp_list.txt"),
        os.path.join(root, "geo", "gcp_list.txt"),
        os.path.join(root, "gps", "gcp_list.txt"),
    ]


def _project_gcp_path(project_path: str, dataset_name: str) -> str:
    root = dataset_root(project_path, dataset_name)
    for path in _candidate_gcp_paths(root):
        if os.path.isfile(path):
            return path
    return os.path.join(root, "gcp_list.txt")


def _to_float(value: Any) -> Optional[float]:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _is_float_token(value: str) -> bool:
    return _to_float(value) is not None


def _point_key(x: float, y: float, z: float) -> str:
    return f"{x:.6f}|{y:.6f}|{z:.6f}"


def _split_line(line: str) -> List[str]:
    return line.replace(",", " ").split()


def _mat_from_rodrigues(rotation: List[float]) -> List[List[float]]:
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


def _first_existing(*paths: str) -> Optional[str]:
    for path in paths:
        if path and os.path.isfile(path):
            return path
    return None


def _reconstruction_path(root: str) -> Optional[str]:
    return _first_existing(
        _layout_paths.find(root, "opensfm", "reconstruction.json"),
        _layout_paths.find(root, "opensfm", "undistorted", "reconstruction.json"),
    )


def _coords_path(root: str) -> Optional[str]:
    return _first_existing(_layout_paths.find(root, "odm_georeferencing", "coords.txt"))


def _read_utm_offset(coords_path: str) -> Tuple[str, float, float]:
    with open(coords_path, "r", encoding="utf-8-sig", errors="replace") as handle:
        projection = handle.readline().strip()
        offset_line = handle.readline().strip()
    east, north = [float(value) for value in offset_line.split()[:2]]
    return projection, east, north


def _load_reconstruction(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        data = json.load(handle)
    if isinstance(data, list):
        return data[0] if data else {}
    return data if isinstance(data, dict) else {}


def _source_image_name(shot_id: str, images_path: str) -> str:
    candidates = [shot_id]
    if shot_id.lower().endswith(".tif"):
        candidates.append(shot_id[:-4])
    base = os.path.basename(shot_id)
    candidates.append(base)
    if base.lower().endswith(".tif"):
        candidates.append(base[:-4])
    for candidate in candidates:
        if os.path.isfile(os.path.join(images_path, candidate)):
            return candidate
    return candidates[-1]


def _project_point_to_pixel(
    point: Tuple[float, float, float],
    shot: Dict[str, Any],
    camera: Dict[str, Any],
) -> Optional[Tuple[float, float, float]]:
    rotation = shot.get("rotation") or [0.0, 0.0, 0.0]
    translation = shot.get("translation") or [0.0, 0.0, 0.0]
    if len(rotation) < 3 or len(translation) < 3:
        return None
    width = _to_float(camera.get("width"))
    height = _to_float(camera.get("height"))
    focal_x = _to_float(camera.get("focal_x", camera.get("focal")))
    focal_y = _to_float(camera.get("focal_y", camera.get("focal")))
    c_x = _to_float(camera.get("c_x")) or 0.0
    c_y = _to_float(camera.get("c_y")) or 0.0
    if not width or not height or not focal_x or not focal_y:
        return None

    R = _mat_from_rodrigues([float(rotation[0]), float(rotation[1]), float(rotation[2])])
    tx, ty, tz = float(translation[0]), float(translation[1]), float(translation[2])
    x, y, z = point
    cx = R[0][0] * x + R[0][1] * y + R[0][2] * z + tx
    cy = R[1][0] * x + R[1][1] * y + R[1][2] * z + ty
    cz = R[2][0] * x + R[2][1] * y + R[2][2] * z + tz
    if cz <= 0.1:
        return None

    k1 = _to_float(camera.get("k1")) or 0.0
    k2 = _to_float(camera.get("k2")) or 0.0
    if str(camera.get("projection_type") or "").lower() in ("fisheye_opencv", "fisheye"):
        # OpenCV fisheye lens (k1..k4 on the angle from the optical axis)
        xu, yu = cx / cz, cy / cz
        r = math.sqrt(xu * xu + yu * yu)
        th = math.atan(r); t2 = th * th
        k3 = _to_float(camera.get("k3")) or 0.0
        k4 = _to_float(camera.get("k4")) or 0.0
        s = (th * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)))) / r) if r > 1e-12 else 1.0
        xn = focal_x * xu * s + c_x
        yn = focal_y * yu * s + c_y
        k1 = k2 = 0.0
    else:
        xn = focal_x * (cx / cz) + c_x
        yn = focal_y * (cy / cz) + c_y

    if k1 or k2:
        r2 = xn * xn + yn * yn
        radial = 1.0 + k1 * r2 + k2 * r2 * r2
        xn *= radial
        yn *= radial

    size = max(width, height)
    px = xn * size - 0.5 + width / 2.0
    py = yn * size - 0.5 + height / 2.0
    margin = max(width, height) * 0.02
    if px < margin or py < margin or px > width - margin or py > height - margin:
        return None
    center_error = math.sqrt(((px - width / 2.0) / width) ** 2 + ((py - height / 2.0) / height) ** 2)
    return px, py, center_error


def _photo_frame(images_path: str, image_name: Any) -> Optional[Tuple[int, int, int]]:
    """(raw width, raw height, EXIF orientation) of one photo, or None."""
    import api.image_crop as image_crop_mod

    try:
        return image_crop_mod.exif_frame(os.path.join(images_path, str(image_name or "")))
    except Exception:
        return None


def _turn_marks(gcps: List[Dict[str, Any]], images_path: str, to_raw: bool) -> int:
    """Turn every image mark between the two pixel conventions (see
    opendm/gcp_orientation): the raw pixels gcp_list.txt and OpenSfM hold, and
    the display pixels the editor shows and the user clicks on. Only marks on
    EXIF-rotated photos move; everything else is already the same in both."""
    turn = gcp_orientation.corrected_to_raw if to_raw else gcp_orientation.raw_to_corrected
    turned = 0
    for gcp in gcps or []:
        for obs in gcp.get("observations") or []:
            frame = _photo_frame(images_path, obs.get("image_name"))
            if frame is None or not gcp_orientation.turns(frame[2]):
                continue
            px, py = _to_float(obs.get("pixel_x")), _to_float(obs.get("pixel_y"))
            if px is None or py is None:
                continue
            nx, ny = turn(px, py, float(frame[0]), float(frame[1]), frame[2])
            obs["pixel_x"], obs["pixel_y"] = round(nx, 2), round(ny, 2)
            turned += 1
    return turned


def _migrate_pixel_space(gcp_path: str, images_path: str) -> int:
    """A gcp_list.txt written before the raw-pixel rule holds the editor's
    display pixels. Turn the marks of its rotated photos once, mark the file,
    and from then on every reader -- ours and OpenSfM's -- agrees."""
    with open(gcp_path, "r", encoding="utf-8-sig", errors="replace") as handle:
        lines = handle.read().replace("\ufeff", "").rstrip("\n").split("\n")
    if not lines:
        return 0
    frames: Dict[str, Tuple[float, float, int]] = {}
    for line in lines[1:]:
        parts = line.split()
        if len(parts) < 6 or line.lstrip().startswith("#"):
            continue
        name = parts[5]
        if name in frames:
            continue
        frame = _photo_frame(images_path, name)
        if frame is not None and gcp_orientation.turns(frame[2]):
            frames[name] = (float(frame[0]), float(frame[1]), frame[2])
    body, turned = gcp_orientation.convert_lines(lines[1:], frames, to_raw=True)
    out = [lines[0], gcp_orientation.PIXEL_SPACE_MARKER] + body
    with open(gcp_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("\n".join(out).rstrip() + "\n")
    return turned


def _parse_gcp_file(path: str, images_path: Optional[str] = None) -> Dict[str, Any]:
    if not os.path.isfile(path):
        return {"projection": "", "gcps": [], "source_file": path, "exists": False, "pixels_raw": True}

    with open(path, "r", encoding="utf-8-sig", errors="replace") as handle:
        lines = [line.strip() for line in handle.readlines() if line.strip()]

    if not lines:
        return {"projection": "", "gcps": [], "source_file": path, "exists": True, "pixels_raw": True}

    projection = lines[0]
    pixels_raw = any(line.strip() == gcp_orientation.PIXEL_SPACE_MARKER for line in lines)
    grouped: Dict[str, GcpPoint] = {}
    auto_index = 1

    for line in lines[1:]:
        if line.startswith("#"):
            continue
        parts = _split_line(line)
        if len(parts) < 4:
            continue

        if len(parts) >= 6 and all(_is_float_token(token) for token in parts[:5]):
            x, y, z, px, py = [float(token) for token in parts[:5]]
            image_name = parts[5]
            label = parts[6] if len(parts) >= 7 else f"GCP-{auto_index:02d}"
            key = f"{label}|{_point_key(x, y, z)}"
            if key not in grouped:
                grouped[key] = GcpPoint(label=label, x=x, y=y, z=z)
                auto_index += 1
            grouped[key].observations.append(GcpObservation(image_name=image_name, pixel_x=px, pixel_y=py))
            continue

        if len(parts) >= 4 and not _is_float_token(parts[0]) and all(_is_float_token(token) for token in parts[1:4]):
            label = parts[0]
            x, y, z = [float(token) for token in parts[1:4]]
            h_acc = _to_float(parts[4]) if len(parts) >= 5 else None
            v_acc = _to_float(parts[5]) if len(parts) >= 6 else None
            grouped[f"{label}|{_point_key(x, y, z)}"] = GcpPoint(
                label=label,
                x=x,
                y=y,
                z=z,
                accuracy_horizontal=h_acc,
                accuracy_vertical=v_acc,
            )

    parsed = {
        "projection": projection,
        "gcps": [_gcp_to_dict(gcp) for gcp in grouped.values()],
        "source_file": path,
        "exists": True,
        "pixels_raw": pixels_raw,
    }
    # The file holds raw pixels; the editor works in the photo as displayed.
    if images_path and pixels_raw:
        _turn_marks(parsed["gcps"], images_path, to_raw=False)
    return parsed


def _gcp_to_dict(gcp: GcpPoint) -> Dict[str, Any]:
    return {
        "label": gcp.label,
        "x": gcp.x,
        "y": gcp.y,
        "z": gcp.z,
        "accuracy_horizontal": gcp.accuracy_horizontal,
        "accuracy_vertical": gcp.accuracy_vertical,
        "observations": [
            {"image_name": obs.image_name, "pixel_x": obs.pixel_x, "pixel_y": obs.pixel_y}
            for obs in gcp.observations
        ],
    }


def _mark_status_path(root: str) -> str:
    return _layout_paths.path(root, "parallax3d_preview", "gcp_mark_status.json")


def _newest_app_file(root: str, name: str) -> str:
    """The newest copy of a small app file: a project that changed folder layout can have it in both
    parallax3d_preview/ and stored_data/app_data/preview/."""
    cands = [_layout_paths.path(root, "parallax3d_preview", name),
             os.path.join(root, "parallax3d_preview", name),
             os.path.join(root, "stored_data", "app_data", "preview", name)]
    have = [c for c in cands if os.path.isfile(c)]
    return max(have, key=os.path.getmtime) if have else cands[0]


def _read_mark_status(root: str) -> Dict[str, Dict[str, str]]:
    """How each image mark was made: "detected" (target found in the photo),
    "estimated" (predicted, target not found -- check it), "projected" (raw
    prediction) or "manual" (placed by the user)."""
    path = _newest_app_file(root, "gcp_mark_status.json")
    if not os.path.isfile(path):
        return {}
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _write_mark_status(root: str, status: Dict[str, Dict[str, str]]) -> None:
    path = _mark_status_path(root)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(status, handle, indent=2)


_RECON_CACHE: Dict[str, Any] = {}


def _cached_reconstruction(root: str) -> Optional[Dict[str, Any]]:
    """reconstruction.json + coords offset + sparse points, reloaded only when
    the files change (the GCP list is re-read on every edit)."""
    import numpy as np

    recon_path = _reconstruction_path(root)
    coords_path = _coords_path(root)
    if not recon_path or not coords_path:
        return None
    key = "%s|%s|%s" % (recon_path, os.path.getmtime(recon_path), os.path.getmtime(coords_path))
    cached = _RECON_CACHE.get(root)
    if cached and cached["key"] == key:
        return cached
    recon = _load_reconstruction(recon_path)
    _, offset_e, offset_n = _read_utm_offset(coords_path)
    points = np.array(
        [p.get("coordinates") for p in (recon.get("points") or {}).values() if p.get("coordinates")],
        dtype=np.float64,
    ).reshape(-1, 3)
    cached = {"key": key, "recon": recon, "offset": (offset_e, offset_n), "points": points}
    _RECON_CACHE[root] = cached
    return cached


# A GCP is marked by hand in a photo or two; every other photo that sees it
# gets the same ground point automatically (projected through the solved
# cameras). Statuses kept in parallax3d_preview/gcp_mark_status.json:
#   manual      placed by the user
#   propagated  computed from the user's marks through the solved cameras
#   projected   only a suggestion where to look (not saved, not used to solve)
MAX_MARKS_PER_GCP = 16
MANUAL = "manual"
PROPAGATED = "propagated"
PROJECTED = "projected"


def _shot_lookup(shots: Dict[str, Any], images_path: str) -> Dict[str, Any]:
    by_image: Dict[str, Any] = {}
    for shot_id in shots:
        by_image[str(shot_id)] = shot_id
        by_image[_source_image_name(str(shot_id), images_path)] = shot_id
    return by_image


def _rays_for(observations: List[Dict[str, Any]], ctx: Dict[str, Any], images_path: str) -> List[Any]:
    import api.gcp_detect as gd

    recon = ctx["recon"]
    shots = recon.get("shots") or {}
    cameras = recon.get("cameras") or {}
    by_image = _shot_lookup(shots, images_path)
    rays = []
    for obs in observations:
        shot_id = by_image.get(str(obs.get("image_name") or ""))
        shot = shots.get(shot_id) if shot_id is not None else None
        camera = cameras.get(shot.get("camera")) if shot else None
        u, v = _to_float(obs.get("pixel_x")), _to_float(obs.get("pixel_y"))
        if not isinstance(camera, dict) or u is None or v is None:
            continue
        ray = gd.ray_from_pixel(u, v, shot, camera)
        if ray is not None:
            rays.append(ray)
    return rays


def _ray_to_ground(center: Any, direction: Any, points: Any) -> Optional[Any]:
    """Where one viewing ray meets the reconstructed ground (one mark only)."""
    import numpy as np
    import api.gcp_detect as gd

    if len(points) == 0 or abs(float(direction[2])) < 1e-9:
        return None
    z = float(np.median(points[:, 2]))
    hit = None
    for _ in range(10):
        s = (z - center[2]) / direction[2]
        if s <= 0:
            return None
        hit = center + s * direction
        ground = gd.model_ground_z(points, float(hit[0]), float(hit[1]))
        if ground is None:
            break
        if abs(ground - z) < 0.005:
            z = ground
            break
        z = ground
    s = (z - center[2]) / direction[2]
    return center + s * direction if s > 0 else hit


def _locate_from_marks(observations: List[Dict[str, Any]], ctx: Dict[str, Any], images_path: str):
    """3D point the marks pin down: rays intersected (2+ marks) or the single
    ray carried down to the reconstructed ground (1 mark)."""
    import api.gcp_detect as gd

    rays = _rays_for(observations, ctx, images_path)
    if len(rays) >= 2:
        point = gd.triangulate(rays)
        if point is not None:
            return point, len(rays)
    if rays:
        return _ray_to_ground(rays[0][0], rays[0][1], ctx["points"]), 1
    return None, 0


def _project_into_photos(point: Any, ctx: Dict[str, Any], images_path: str,
                         exclude: Optional[set] = None, limit: int = MAX_MARKS_PER_GCP) -> List[Dict[str, Any]]:
    """The photos that see a 3D point, best-centred first, with its pixel."""
    import numpy as np
    import api.gcp_detect as gd

    if limit <= 0:
        return []
    recon = ctx["recon"]
    shots = recon.get("shots") or {}
    cameras = recon.get("cameras") or {}
    exclude = exclude or set()
    found = []
    for shot_id, shot in shots.items():
        camera = cameras.get(shot.get("camera"))
        if not isinstance(camera, dict):
            continue
        res = gd.project(np.asarray(point, dtype=np.float64), shot, camera)
        if res is None:
            continue
        u, v, _depth = res
        # gd.project returns EXIF-corrected pixels, so the frame to test
        # against is the photo as displayed -- turned, for a rotated photo.
        width, height = gd.image_size(shot, camera)
        if not width or not height:
            continue
        margin = 0.02 * max(width, height)
        if u < margin or v < margin or u > width - margin or v > height - margin:
            continue
        name = _source_image_name(str(shot_id), images_path)
        if name in exclude:
            continue
        centre = math.hypot((u - width / 2.0) / width, (v - height / 2.0) / height)
        found.append((centre, {"image_name": name, "pixel_x": round(u, 2), "pixel_y": round(v, 2)}))
    found.sort(key=lambda item: item[0])
    return [obs for _, obs in found[:limit]]


def _ground_guess(ctx: Dict[str, Any], gcp: Dict[str, Any],
                  shift: Tuple[float, float] = (0.0, 0.0)) -> Optional[List[float]]:
    """Where to start looking for an unmarked GCP: its surveyed X/Y on the
    model's own ground (the survey height and the GPS model's height differ),
    moved by the GPS shift the already-marked GCPs measured."""
    x, y, z = _to_float(gcp.get("x")), _to_float(gcp.get("y")), _to_float(gcp.get("z"))
    if x is None or y is None or z is None:
        return None
    offset_e, offset_n = ctx["offset"]
    lx, ly = x - offset_e + shift[0], y - offset_n + shift[1]
    ground = _model_ground_z(ctx["points"], lx, ly)
    return [lx, ly, ground if ground is not None else z]


def _gcp_positions_without_cameras(root: str, gcps: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    """No camera solution on disk (e.g. a run was interrupted after it cleared
    OpenSfM). If the products on disk were georeferenced WITH these GCPs, the
    surveyed coordinates are where the GCPs sit in them; otherwise there is no
    honest way to place them, so return None."""
    coords_path = _coords_path(root)
    stats_path = _layout_paths.find(root, "odm_report", "stats.json")
    if not coords_path or not os.path.isfile(stats_path):
        return None
    try:
        with open(stats_path, "r", encoding="utf-8") as handle:
            has_gcp = bool(((json.load(handle) or {}).get("reconstruction_statistics") or {}).get("has_gcp"))
    except Exception:
        return None
    if not has_gcp:
        return None
    _, offset_e, offset_n = _read_utm_offset(coords_path)
    out: Dict[str, Any] = {}
    for gcp in gcps:
        x, y, z = _to_float(gcp.get("x")), _to_float(gcp.get("y")), _to_float(gcp.get("z"))
        if x is None or y is None or z is None:
            continue
        local = [round(x - offset_e, 4), round(y - offset_n, 4), round(z, 4)]
        out[str(gcp.get("label") or "")] = {"survey": local, "marked": None, "marks_used": 0}
    return {"frame": "model", "vertical_offset_m": 0.0, "height_shifted": False, "points": out,
            "note": "No camera solution on disk; GCPs placed at their surveyed coordinates (products were georeferenced with them)."}


def _gcp_positions(root: str, images_path: str, gcps: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    """Where each GCP sits in the processed model's own coordinates (the frame
    the 3D viewer draws in):

    * "survey": the coordinate from the survey file, unchanged. Before a GCP
      reprocess the model is placed by drone GPS only, so this point usually
      floats above (or sits below) the model by the GPS height error.
    * "marked": the point the user's image marks pin down through the solved
      cameras -- where the target really is in this model. After a GCP
      reprocess the two coincide.
    """
    import numpy as np

    ctx = _cached_reconstruction(root)
    if not gcps:
        return None
    if not ctx:
        return _gcp_positions_without_cameras(root, gcps)
    offset_e, offset_n = ctx["offset"]

    out: Dict[str, Any] = {}
    drops = []
    for gcp in gcps:
        x, y, z = _to_float(gcp.get("x")), _to_float(gcp.get("y")), _to_float(gcp.get("z"))
        if x is None or y is None or z is None:
            continue
        survey = [x - offset_e, y - offset_n, z]
        marked, used = _locate_from_marks(gcp.get("observations") or [], ctx, images_path)
        entry = {
            "survey": [round(float(c), 4) for c in survey],
            "marked": [round(float(c), 4) for c in marked] if marked is not None else None,
            "marks_used": used,
        }
        if marked is not None:
            entry["marked_to_survey_m"] = round(float(np.hypot(marked[0] - survey[0], marked[1] - survey[1])), 3)
            entry["height_to_survey_m"] = round(float(survey[2] - marked[2]), 3)
            drops.append(survey[2] - marked[2])
        out[str(gcp.get("label") or "")] = entry
    vertical = float(np.median(drops)) if drops else 0.0
    return {"frame": "model", "vertical_offset_m": round(vertical, 3), "height_shifted": False, "points": out}


def _dismissed_path(root: str) -> str:
    return _layout_paths.path(root, "parallax3d_preview", "gcp_dismissed.json")


def _read_dismissed(root: str) -> List[Dict[str, float]]:
    try:
        with open(_newest_app_file(root, "gcp_dismissed.json"), "r", encoding="utf-8") as handle:
            data = json.load(handle) or []
        return [d for d in data if isinstance(d, dict) and "x" in d and "y" in d]
    except Exception:
        return []


def delete_project_gcp(project_path: str, dataset_name: str, label: str) -> Dict[str, Any]:
    """Remove a GCP (all its image marks) from the project."""
    root = dataset_root(project_path, dataset_name)
    label = str(label or "").strip()
    if not label:
        raise ValueError("No GCP label given.")
    current = list_project_gcps(project_path, dataset_name)
    target = next((g for g in current.get("gcps") or [] if str(g.get("label")) == label), None)
    if target is None:
        raise ValueError("GCP %s not found." % label)

    data = _parse_gcp_file(_project_gcp_path(project_path, dataset_name))
    remaining = [g for g in data.get("gcps") or [] if str(g.get("label") or "") != label]
    if len(remaining) != len(data.get("gcps") or []):
        path = data["source_file"]
        projection = data.get("projection") or _resolve_project_projection(project_path, dataset_name)
        lines = [projection] + ([gcp_orientation.PIXEL_SPACE_MARKER] if data.get("pixels_raw") else [])
        for item in remaining:
            observations = item.get("observations") or []
            if observations:
                for obs in observations:
                    lines.append(" ".join([
                        _format_number(item.get("x")), _format_number(item.get("y")), _format_number(item.get("z")),
                        _format_number(obs.get("pixel_x")), _format_number(obs.get("pixel_y")),
                        str(obs.get("image_name") or ""), str(item.get("label") or ""),
                    ]).rstrip())
            else:
                lines.append(" ".join([
                    str(item.get("label") or ""), _format_number(item.get("x")), _format_number(item.get("y")),
                    _format_number(item.get("z")), _format_number(item.get("accuracy_horizontal")),
                    _format_number(item.get("accuracy_vertical")),
                ]).rstrip())
        with open(path, "w", encoding="utf-8", newline="\n") as handle:
            handle.write("\n".join(lines).rstrip() + "\n")

    status = _read_mark_status(root)
    if label in status:
        status.pop(label, None)
        _write_mark_status(root, status)

    return list_project_gcps(project_path, dataset_name)





def list_project_gcps(project_path: str, dataset_name: str, suggest: bool = True) -> Dict[str, Any]:
    from opendm import gcp_accuracy

    root = dataset_root(project_path, dataset_name)
    gcp_path = _project_gcp_path(project_path, dataset_name)
    images_path = images_dir(project_path, dataset_name)
    # A file written before the raw-pixel rule still holds display pixels:
    # turn it once, so this project is right for every later run and reader.
    if os.path.isfile(gcp_path) and not gcp_orientation.file_is_raw(gcp_path):
        try:
            turned = _migrate_pixel_space(gcp_path, images_path)
            if turned:
                print("[gcp] %s: %s mark(s) on EXIF-rotated photos turned into raw image pixels" % (gcp_path, turned))
        except Exception as exc:
            print("[gcp] pixel-space migration skipped: %s" % exc)
    parsed = _parse_gcp_file(gcp_path, images_path)
    status = _read_mark_status(root)
    accuracy = gcp_accuracy.read(root)
    for gcp in parsed.get("gcps") or []:
        saved = accuracy.get(str(gcp.get("label") or "")) or {}
        if gcp.get("accuracy_horizontal") is None and saved.get("h") is not None:
            gcp["accuracy_horizontal"] = saved["h"]
        if gcp.get("accuracy_vertical") is None and saved.get("v") is not None:
            gcp["accuracy_vertical"] = saved["v"]
    parsed.update(
        {
            "ok": True,
            "project_path": project_path,
            "dataset_name": dataset_name,
            "dataset_root": root,
            "images_path": images_path,
            "mark_status": status,
        }
    )
    try:
        parsed["positions"] = _gcp_positions(root, images_path, parsed.get("gcps") or [])
    except Exception:
        parsed["positions"] = None
    # A GCP with coordinates only: show the photos that should see it, with
    # the spot to look at. These are suggestions -- not saved, not used to
    # solve -- until the user places the mark on the target.
    if suggest:
        try:
            ctx = _cached_reconstruction(root)
            if ctx:
                # The drone GPS moves the whole model by about the same amount,
                # so GCPs already marked tell where the others will be found.
                marked = [p for p in ((parsed.get("positions") or {}).get("points") or {}).values()
                          if p.get("marked") and p.get("survey")]
                shift = (0.0, 0.0)
                if marked:
                    dx = sorted(p["marked"][0] - p["survey"][0] for p in marked)
                    dy = sorted(p["marked"][1] - p["survey"][1] for p in marked)
                    shift = (dx[len(dx) // 2], dy[len(dy) // 2])
                for gcp in parsed.get("gcps") or []:
                    if gcp.get("observations"):
                        # marked in too few photos (e.g. marked before the cameras were solved): add the
                        # other photos that see the marked point, as suggestions to confirm
                        have = gcp["observations"]
                        if len(have) < MAX_MARKS_PER_GCP:
                            try:
                                point = _locate_from_marks(have, ctx, images_path)[0]
                            except Exception:
                                point = None
                            if point is not None:
                                more = _project_into_photos(point, ctx, images_path,
                                                            exclude={str(o.get("image_name") or "") for o in have},
                                                            limit=MAX_MARKS_PER_GCP - len(have))
                                if more:
                                    gcp["observations"] = list(have) + list(more)
                                    st = status.setdefault(str(gcp.get("label") or ""), {})
                                    for obs in more:
                                        st.setdefault(obs["image_name"], PROJECTED)
                        continue
                    guess = _ground_guess(ctx, gcp, shift)
                    if guess is None:
                        continue
                    suggested = _project_into_photos(guess, ctx, images_path)
                    if suggested:
                        gcp["observations"] = suggested
                        gcp["suggested"] = True
                        status.setdefault(str(gcp.get("label") or ""), {}).update(
                            {obs["image_name"]: PROJECTED for obs in suggested})
        except Exception:
            pass
    try:
        import api.gcp_residuals as gcp_residuals_mod

        residuals = gcp_residuals_mod.gcp_residuals(root, gcp_path)
    except Exception:
        residuals = None
    parsed["residuals"] = residuals["per_gcp"] if residuals else None
    parsed["residuals_summary"] = residuals["summary"] if residuals else None
    return parsed


def _format_number(value: Any) -> str:
    numeric = _to_float(value)
    if numeric is None:
        return str(value or "")
    return f"{numeric:.6f}".rstrip("0").rstrip(".")


def _write_gcp_list(
    project_path: str,
    dataset_name: str,
    new_gcps: List[Dict[str, Any]],
    projection_override: Optional[str] = None,
) -> Dict[str, Any]:
    """Merge new_gcps (by label, replacing any existing point with the same
    label) into the project's gcp_list.txt and rewrite the whole file.
    Shared by save_project_gcp (one point from the GCP editor) and
    import_gcp_file (many points parsed from a survey CSV/XLSX)."""
    from opendm import gcp_accuracy

    root = dataset_root(project_path, dataset_name)
    images_path = images_dir(project_path, dataset_name)
    data = _parse_gcp_file(_project_gcp_path(project_path, dataset_name), images_path)
    accuracy = gcp_accuracy.read(root)
    for item in new_gcps:
        h, v = _to_float(item.get("accuracy_horizontal")), _to_float(item.get("accuracy_vertical"))
        if h is not None or v is not None:
            accuracy[str(item.get("label") or "")] = {"h": h, "v": v}
    gcp_accuracy.write(root, accuracy)
    by_label: Dict[str, Dict[str, Any]] = {str(item.get("label") or ""): item for item in data["gcps"]}
    for item in new_gcps:
        by_label[str(item.get("label") or "")] = item
    gcps = sorted(by_label.values(), key=lambda item: str(item.get("label") or ""))
    # Everything above is in the editor's pixels (the photo as displayed); the
    # file holds raw image pixels, so that OpenSfM and every other reader of
    # gcp_list.txt gets the marks in the one convention they all work in.
    # Copied first: the caller's own records must not be turned under it.
    gcps = [dict(item, observations=[dict(obs) for obs in (item.get("observations") or [])])
            for item in gcps]
    _turn_marks(gcps, images_path, to_raw=True)

    path = data["source_file"]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    # Only fall back to the override (e.g. a zone derived from an imported
    # file) when this project has no projection of its own yet -- an
    # established gcp_list.txt's projection always wins so existing pixel
    # observations stay in the same coordinate system. With neither, the zone
    # comes from the solved reconstruction or the photos' GPS -- never a fixed
    # default zone.
    projection = data.get("projection") or projection_override or _resolve_project_projection(project_path, dataset_name)
    output = [projection, gcp_orientation.PIXEL_SPACE_MARKER]
    for item in gcps:
        observations = item.get("observations") or []
        if observations:
            for obs in observations:
                output.append(
                    " ".join(
                        [
                            _format_number(item.get("x")),
                            _format_number(item.get("y")),
                            _format_number(item.get("z")),
                            _format_number(obs.get("pixel_x")),
                            _format_number(obs.get("pixel_y")),
                            str(obs.get("image_name") or ""),
                            str(item.get("label") or ""),
                        ]
                    ).rstrip()
                )
        else:
            output.append(
                " ".join(
                    [
                        str(item.get("label") or ""),
                        _format_number(item.get("x")),
                        _format_number(item.get("y")),
                        _format_number(item.get("z")),
                        _format_number(item.get("accuracy_horizontal")),
                        _format_number(item.get("accuracy_vertical")),
                    ]
                ).rstrip()
            )

    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("\n".join(output).rstrip() + "\n")

    return list_project_gcps(project_path, dataset_name)


def save_project_gcp(project_path: str, dataset_name: str, gcp: Dict[str, Any]) -> Dict[str, Any]:
    """Save one GCP. Marks the user placed (or moved) are kept as manual; from
    them the GCP's ground point is computed and projected into every other
    photo that sees it, so the user marks one or two photos and the rest
    follow."""
    root = dataset_root(project_path, dataset_name)
    images_path = images_dir(project_path, dataset_name)
    label = str(gcp.get("label") or "")
    current = list_project_gcps(project_path, dataset_name)
    before = next((g for g in current.get("gcps") or [] if str(g.get("label") or "") == label), None)
    previous = {
        str(obs.get("image_name") or ""): (obs.get("pixel_x"), obs.get("pixel_y"))
        for obs in (before or {}).get("observations") or []
    }
    old_status = (current.get("mark_status") or {}).get(label) or {}

    manual: List[Dict[str, Any]] = []
    earlier: List[Dict[str, Any]] = []
    for obs in gcp.get("observations") or []:
        name = str(obs.get("image_name") or "")
        prev = previous.get(name)
        moved = prev is None or any(
            _to_float(a) is None or _to_float(b) is None or abs(_to_float(a) - _to_float(b)) > 0.05
            for a, b in zip(prev, (obs.get("pixel_x"), obs.get("pixel_y")))
        )
        state = MANUAL if moved else old_status.get(name, "")
        if state == MANUAL:
            manual.append(obs)
        elif state not in (PROJECTED, PROPAGATED, ""):
            earlier.append(obs)  # marks from an earlier version of the editor

    observations: List[Dict[str, Any]] = []
    new_status: Dict[str, str] = {}
    image_matched = 0
    for obs in manual:
        observations.append({k: obs.get(k) for k in ("image_name", "pixel_x", "pixel_y")})
        new_status[str(obs.get("image_name") or "")] = MANUAL
    if manual:
        ctx = _cached_reconstruction(root)
        point = _locate_from_marks(manual, ctx, images_path)[0] if ctx else None
        if point is not None:
            followers = _project_into_photos(point, ctx, images_path,
                                             exclude={str(o.get("image_name") or "") for o in manual},
                                             limit=MAX_MARKS_PER_GCP - len(manual))
            # The projection is only as exact as the camera solution; put each
            # follower on the target itself by matching the user's marked patch.
            try:
                import api.gcp_refine as gcp_refine

                recon = ctx["recon"]
                image_matched = gcp_refine.refine_marks(
                    point, manual, followers, recon.get("shots") or {}, recon.get("cameras") or {},
                    _shot_lookup(recon.get("shots") or {}, images_path),
                    lambda name: os.path.join(images_path, name),
                )
            except Exception as exc:
                print("[gcp] image matching of the followed marks skipped: %s" % exc)
            for obs in followers:
                observations.append({k: obs.get(k) for k in ("image_name", "pixel_x", "pixel_y")})
                new_status[obs["image_name"]] = PROPAGATED
    else:
        for obs in earlier:
            observations.append({k: obs.get(k) for k in ("image_name", "pixel_x", "pixel_y")})
            new_status[str(obs.get("image_name") or "")] = old_status.get(str(obs.get("image_name") or ""), "")

    record = dict(gcp)
    record.pop("suggested", None)
    record.pop("surveyed", None)
    record["observations"] = observations
    _write_gcp_list(project_path, dataset_name, [record])
    status = _read_mark_status(root)
    status[label] = new_status
    _write_mark_status(root, status)
    result = list_project_gcps(project_path, dataset_name)
    result["propagation"] = {"label": label, "manual": len(manual),
                             "propagated": sum(1 for v in new_status.values() if v == PROPAGATED),
                             "image_matched": image_matched}
    return result


def _model_ground_z(points: Any, lx: float, ly: float) -> Optional[float]:
    import api.gcp_detect as gd

    return gd.model_ground_z(points, lx, ly)





# --- GCP file import (ground coordinates from a survey CSV/XLSX, e.g. an ---
# --- RTK receiver RTK export) -------------------------------------------

_LABEL_COLUMNS = ["name", "label", "point", "point id", "point name", "gcp", "gcp name", "id"]
_EASTING_COLUMNS = ["easting", "east", "utm easting", "x"]
_NORTHING_COLUMNS = ["northing", "north", "utm northing", "y"]
_ELEVATION_COLUMNS = ["elevation", "elev", "height", "orthometric height", "z"]
_LON_COLUMNS = ["longitude", "lon", "long", "lng"]
_LAT_COLUMNS = ["latitude", "lat"]
_ELLIPS_HEIGHT_COLUMNS = ["ellipsoidal height", "ellips height", "geodetic height"]
_EASTING_RMS_COLUMNS = ["easting rms", "horizontal rms", "h rms", "hz rms"]
_NORTHING_RMS_COLUMNS = ["northing rms"]
_V_RMS_COLUMNS = ["elevation rms", "vertical rms", "v rms", "z rms"]


def _normalize_header(name: str) -> str:
    return " ".join(str(name or "").strip().lower().replace("_", " ").split())


def _find_column(headers_norm: Dict[str, str], candidates: List[str]) -> Optional[str]:
    for candidate in candidates:
        if candidate in headers_norm:
            return headers_norm[candidate]
    return None


def _zone_from_projection(projection: str) -> Tuple[Optional[int], Optional[str]]:
    """Parse this codebase's 'WGS84 UTM <zone><N|S>' projection header
    (see opendm/location.py's wgs84_utm_zone()). Any other projection form
    (proj4 string, EPSG code) is not handled here -- callers fall back to
    deriving a zone from the imported file's own coordinates instead."""
    match = re.match(r"^\s*WGS84\s+UTM\s+(\d{1,2})\s*([NnSs])\s*$", projection or "")
    if not match:
        return None, None
    return int(match.group(1)), match.group(2).upper()


# --- Vertical datum + UTM zone resolution for GCP imports ------------------
#
# Photo GPS priors in this pipeline are WGS84 *ellipsoidal* heights unless the
# user says otherwise: RTKLIB writes "height=WGS84/ellipsoidal" into the .pos
# trajectory and the geotagger copies that height into EXIF. Survey exports
# (RTK receiver, Trimble, Leica, ...) usually give an orthometric "Elevation"
# (MSL / EGM geoid height) and, beside it, an "Ellipsoidal height". The two
# differ by the geoid undulation N (tens of metres, location-dependent), so a
# GCP written in the other frame drags the whole reconstruction by N in Z.
# GCP heights are therefore written in the SAME vertical frame as the photo
# GPS heights, and the import reports where every height came from -- never a
# silent mix.

IMAGE_HEIGHT_DATUMS = ("ellipsoidal", "orthometric")
_CRS_COLUMNS = [
    "cs name", "crs", "crs name", "coordinate system", "coordinate reference system",
    "projection", "epsg", "srs",
]
_GEOID_VERTICAL_EPSG = {"EGM2008": 3855, "EGM96": 5773}
# GCPs are surveyed in and around the flown area. A GCP centroid further than
# this from the photos' GPS centroid means the coordinates were read in the
# wrong UTM zone / hemisphere / CRS.
_GCP_PHOTO_MAX_DISTANCE_M = 20000.0
# Easting/Northing that disagree with the same row's Latitude/Longitude by more
# than this are not WGS84 UTM in the zone being tested.
_EN_LATLON_TOLERANCE_M = 2.0
# Photos sampled for the photo-GPS zone fallback and sanity check.
_PHOTO_GPS_SAMPLE = 25

_UTM_TRANSFORMERS: Dict[Tuple[int, str, bool], Any] = {}


def _median_value(values: List[float]) -> Optional[float]:
    ordered = sorted(float(v) for v in values if v is not None)
    if not ordered:
        return None
    mid = len(ordered) // 2
    return ordered[mid] if len(ordered) % 2 else 0.5 * (ordered[mid - 1] + ordered[mid])


def _zone_label(zone: Optional[Tuple[int, str]]) -> Optional[str]:
    return "%d%s" % (zone[0], zone[1]) if zone else None


def _projection_header(zone: Tuple[int, str]) -> str:
    """This codebase's gcp_list.txt header form (see _zone_from_projection)."""
    return "WGS84 UTM %d%s" % (zone[0], zone[1])


def _utm_zones_in_text(text: str) -> List[Tuple[int, str]]:
    """UTM zones named in free CRS text, e.g. the receiver's 'CS name' column
    ('WGS 84 / UTM zone 43N + EGM2008 height'), 'UTM 43 North' or 'EPSG:32643'."""
    zones: List[Tuple[int, str]] = []
    for match in re.finditer(r"UTM\s*(?:zone\s*)?(\d{1,2})\s*([NS])(?:orth|outh)?(?![A-Za-z])", text or "", re.IGNORECASE):
        zones.append((int(match.group(1)), match.group(2).upper()))
    for match in re.finditer(r"(?:EPSG\s*:?\s*)?(?<!\d)32([67])(\d{2})(?!\d)", text or "", re.IGNORECASE):
        zones.append((int(match.group(2)), "N" if match.group(1) == "6" else "S"))
    unique: List[Tuple[int, str]] = []
    for zone in zones:
        if 1 <= zone[0] <= 60 and zone not in unique:
            unique.append(zone)
    return unique


def _zone_from_any_projection(projection: str) -> Optional[Tuple[int, str]]:
    """UTM zone of a gcp_list.txt / coords.txt projection header in any of the
    forms ODM accepts ('WGS84 UTM 43N', 'EPSG:32643', a proj4 +proj=utm string).
    None when it is not a WGS84 UTM zone."""
    zone, hemisphere = _zone_from_projection(projection)
    if zone:
        return zone, hemisphere
    text = str(projection or "").strip()
    if not text:
        return None
    zones = _utm_zones_in_text(text)
    if len(zones) == 1:
        return zones[0]
    try:
        from pyproj import CRS

        crs = CRS.from_user_input(text)
        label = crs.utm_zone
        datum = (crs.datum.name if crs.datum else "") or ""
        if label and ("WGS" in datum.upper() or "WORLD GEODETIC SYSTEM 1984" in datum.upper()):
            return int(label[:-1]), label[-1].upper()
    except Exception:
        pass
    return None


def _height_datum_in_text(text: str) -> Optional[str]:
    """'orthometric' / 'ellipsoidal' when the text says which height it is, else None."""
    lowered = (text or "").lower()
    if any(key in lowered for key in ("egm", "geoid", "orthometric", "msl", "mean sea", "sea level")):
        return "orthometric"
    if "ellipsoid" in lowered or re.search(r"epsg\s*:?\s*4979(?!\d)", lowered):
        return "ellipsoidal"
    return None


def _geoid_model_in_text(text: str) -> Optional[str]:
    compact = re.sub(r"[\s_\-]", "", (text or "").lower())
    if "egm2008" in compact or "egm08" in compact:
        return "EGM2008"
    if "egm96" in compact:
        return "EGM96"
    return None


def _utm_transformer(zone: Tuple[int, str], inverse: bool = False) -> Any:
    """WGS84 lon/lat <-> WGS84 UTM zone (pyproj, x = east / lon first)."""
    key = (int(zone[0]), str(zone[1]).upper(), bool(inverse))
    if key not in _UTM_TRANSFORMERS:
        from pyproj import CRS, Transformer

        utm = CRS.from_epsg((32600 if key[1] == "N" else 32700) + key[0])
        wgs84 = CRS.from_epsg(4326)
        _UTM_TRANSFORMERS[key] = (
            Transformer.from_crs(utm, wgs84, always_xy=True) if inverse
            else Transformer.from_crs(wgs84, utm, always_xy=True)
        )
    return _UTM_TRANSFORMERS[key]


def _lonlat_to_utm(lon: float, lat: float, zone: Tuple[int, str]) -> Tuple[float, float]:
    x, y = _utm_transformer(zone).transform(lon, lat)
    return float(x), float(y)


def _utm_to_lonlat(x: float, y: float, zone: Tuple[int, str]) -> Tuple[float, float]:
    lon, lat = _utm_transformer(zone, inverse=True).transform(x, y)
    return float(lon), float(lat)


def _zone_of(lon: float, lat: float) -> Tuple[int, str]:
    # Same zone rule the reconstruction itself uses, so imported GCPs and the
    # solved model always land in one zone.
    from opendm import location as location_mod

    zone, hemisphere = location_mod.get_utm_zone_and_hemisphere_from(lon, lat)
    return int(zone), str(hemisphere).upper()


def _reconstruction_zone(root: str) -> Optional[Tuple[int, str]]:
    """UTM zone of this project's georeferenced reconstruction (coords.txt)."""
    path = _coords_path(root)
    if not path:
        return None
    try:
        with open(path, "r", encoding="utf-8-sig", errors="replace") as handle:
            return _zone_from_any_projection(handle.readline().strip())
    except OSError:
        return None


def _photo_gps_lonlats(project_path: str, dataset_name: str, limit: int = _PHOTO_GPS_SAMPLE) -> List[Tuple[float, float]]:
    """Lon/lat from the EXIF GPS of an even sample of the project's photos."""
    try:
        from geotag.service import list_image_paths, scan_image

        paths = list_image_paths([images_dir(project_path, dataset_name)])
    except Exception:
        return []
    if not paths:
        return []
    step = max(1, len(paths) // max(1, limit))
    out: List[Tuple[float, float]] = []
    for path in paths[::step][:limit]:
        try:
            info = scan_image(path)
        except Exception:
            continue
        lat, lon = getattr(info, "lat", None), getattr(info, "lon", None)
        if lat is None or lon is None or (abs(lat) < 1e-9 and abs(lon) < 1e-9):
            continue
        if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
            out.append((float(lon), float(lat)))
    return out


def _resolve_project_projection(project_path: str, dataset_name: str) -> str:
    """UTM projection header for a project whose gcp_list.txt has none yet: the
    solved reconstruction's zone, else the zone under the photos' GPS. Never a
    fixed default -- a wrong zone/hemisphere moves every GCP by hundreds of km."""
    zone = _reconstruction_zone(dataset_root(project_path, dataset_name))
    if zone is None:
        lonlats = _photo_gps_lonlats(project_path, dataset_name)
        if lonlats:
            zone = _zone_of(_median_value([p[0] for p in lonlats]), _median_value([p[1] for p in lonlats]))
    if zone is None:
        raise GcpImportError(
            "Cannot tell which UTM zone this project's GCP coordinates are in: the project has no "
            "georeferenced reconstruction yet and its photos carry no GPS. Import the GCPs from a file "
            "with Latitude/Longitude columns or a CRS column (for example 'WGS 84 / UTM zone <number><N|S>')."
        )
    return _projection_header(zone)


def _geoid_undulations(lonlats: List[Tuple[float, float]], model: Optional[str]) -> Optional[List[float]]:
    """Geoid undulation N (ellipsoidal minus orthometric height, metres) at each
    lon/lat from PROJ's grid for `model`, fetched from the PROJ CDN when it is not
    installed locally. None -- never a guessed number -- when the grid can't be
    reached: a wrong N is worse than an honest warning."""
    epsg = _GEOID_VERTICAL_EPSG.get(model or "")
    if not epsg or not lonlats:
        return None
    # The geoid grids ship with Parallax3D (backend/data/geoid): offline first.
    try:
        from opendm import photo_heights as photo_heights_mod

        local = photo_heights_mod.undulations(lonlats, model or "")
        if local is not None:
            return local
    except Exception:
        pass
    try:
        import pyproj
        from pyproj import CRS, Transformer
    except Exception:
        return None
    previous = None
    try:
        previous = pyproj.network.is_network_enabled()
        pyproj.network.set_network_enabled(True)
        transformer = Transformer.from_crs(
            CRS.from_user_input("EPSG:4326+%d" % epsg),
            CRS.from_epsg(4979),
            always_xy=True,
            allow_ballpark=False,
        )
        values: List[float] = []
        for lon, lat in lonlats:
            _, _, h = transformer.transform(lon, lat, 0.0, errcheck=True)
            h = float(h)
            # Earth's geoid undulation stays within about -107 .. +86 m.
            if not math.isfinite(h) or abs(h) > 150.0:
                return None
            values.append(h)
        return values
    except Exception:
        return None
    finally:
        if previous is not None:
            try:
                pyproj.network.set_network_enabled(previous)
            except Exception:
                pass


def _write_import_meta(root: str, meta: Dict[str, Any]) -> None:
    """Keep what the last GCP import decided (zone, height datum, warnings) next
    to the project so reports and later runs can show it."""
    try:
        folder = _layout_paths.path(root, "parallax3d_preview")
        os.makedirs(folder, exist_ok=True)
        with open(os.path.join(folder, "gcp_import_meta.json"), "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2, default=str)
    except Exception as exc:
        print("[gcp] could not write gcp_import_meta.json: %s" % exc)


_TEXT_EXTS = (".csv", ".txt", ".dat", ".pts", ".xyz", ".gcp")
# Marker column added by _read_text_points when the first two numbers of a
# header-less geographic file could be either latitude/longitude or
# longitude/latitude; import_gcp_file settles it against the photo GPS.
_AXIS_ORDER_MARK = "__axis_order_unsure__"


def _has_coordinate_columns(headers: List[str]) -> bool:
    norm = {_normalize_header(h): h for h in headers}
    return bool(
        (_find_column(norm, _EASTING_COLUMNS) and _find_column(norm, _NORTHING_COLUMNS))
        or (_find_column(norm, _LON_COLUMNS) and _find_column(norm, _LAT_COLUMNS))
    )


def _split_text_line(line: str, delimiter: Optional[str]) -> List[str]:
    parts = line.split(delimiter) if delimiter else line.split()
    return [p.strip().strip('"').strip("'").strip() for p in parts if p.strip() != "" or delimiter]


def _read_text_points(lines: List[str]) -> Tuple[List[str], List[Dict[str, str]]]:
    """Plain-text GCP lists the column-header reader cannot read:

      * space / comma / semicolon / tab separated, with or without a header row
        ("GCP1 780078.799 3307616.791 208.746", "780078.799,3307616.791,208.746")
      * the ODM gcp_list.txt layout: a projection line ("WGS84 UTM 43N",
        "EPSG:32643", "+proj=utm ...") then "x y z px py image [label]" rows
        (one ground point per label; the photo marks are not imported here)

    Without a header, the label is the first non-numeric field (else GCP-n) and
    the coordinates are the first three numbers. Easting/Northing order is told
    from the UTM ranges; latitude/longitude from the value ranges, or, when
    both orders are possible, by import_gcp_file against the photo GPS."""
    data = [ln.strip() for ln in lines if ln.strip() and not ln.strip().startswith(("#", "//"))]
    if not data:
        return [], []

    projection = ""
    first_tokens = data[0].replace(",", " ").split()
    if first_tokens and not any(_is_float_token(t) for t in first_tokens) and len(data) > 1:
        second = data[1].split()
        if len(second) >= 6 and all(_is_float_token(t) for t in second[:5]):
            projection = data[0]          # ODM gcp_list.txt
            data = data[1:]

    sample = data[1:6] if len(data) > 1 else data
    delimiter: Optional[str] = None
    for cand in ("\t", ";", ","):
        counts = [ln.count(cand) for ln in sample]
        if counts and min(counts) > 0 and len(set(counts)) == 1:
            delimiter = cand
            break

    rows_tokens = [_split_text_line(ln, delimiter) for ln in data]
    head = rows_tokens[0]
    if not any(_is_float_token(t) for t in head) and len(rows_tokens) > 1:
        # a header row in an unusual separator: keep the named columns
        headers = [h or f"col{i + 1}" for i, h in enumerate(head)]
        if _has_coordinate_columns(headers):
            rows = [{h: (r[i] if i < len(r) else "") for i, h in enumerate(headers)} for r in rows_tokens[1:]]
            return headers, rows
        rows_tokens = rows_tokens[1:]      # header we cannot use: read the data positionally

    points: List[Tuple[str, List[float]]] = []
    for toks in rows_tokens:
        nums: List[float] = []
        label = ""
        if projection and len(toks) >= 6 and all(_is_float_token(t) for t in toks[:5]):
            nums = [float(t) for t in toks[:3]]
            label = toks[6] if len(toks) >= 7 else ""
        else:
            for t in toks:
                if _is_float_token(t) and len(nums) < 3:
                    nums.append(float(t))
                elif not label and not _is_float_token(t):
                    label = t
        if len(nums) < 3:
            continue
        points.append((label, nums))
    if not points:
        return [], []
    if projection:                         # one ground point per label / position
        seen: Dict[str, Tuple[str, List[float]]] = {}
        for label, nums in points:
            seen.setdefault(label or _point_key(*nums), (label, nums))
        points = list(seen.values())

    a = [p[1][0] for p in points]
    b = [p[1][1] for p in points]
    geographic = all(abs(x) <= 180 for x in a) and all(abs(y) <= 180 for y in b) and (
        all(abs(x) <= 90 for x in a) or all(abs(y) <= 90 for y in b))
    if projection:
        try:
            from pyproj import CRS

            geographic = CRS.from_user_input(projection).is_geographic
        except Exception:
            geographic = geographic and "utm" not in projection.lower()
    rows: List[Dict[str, str]] = []
    if geographic:
        lat_first = all(abs(x) <= 90 for x in a) and any(abs(y) > 90 for y in b)
        lon_first = all(abs(y) <= 90 for y in b) and any(abs(x) > 90 for x in a)
        if projection:
            lon_first, lat_first = True, False   # ODM / proj files are x = longitude, y = latitude
        headers = ["Name", "Latitude", "Longitude", "Elevation"]
        unsure = not lat_first and not lon_first
        if unsure:
            headers.append(_AXIS_ORDER_MARK)
        for label, (x, y, z) in points:
            lat, lon = (y, x) if lon_first else (x, y)
            row = {"Name": label, "Latitude": repr(lat), "Longitude": repr(lon), "Elevation": repr(z)}
            if unsure:
                row[_AXIS_ORDER_MARK] = "1"
            rows.append(row)
    else:
        in_e = lambda v: 100000.0 <= v <= 900000.0          # UTM easting range
        swap = all(in_e(y) for y in b) and not all(in_e(x) for x in a)
        headers = ["Name", "Easting", "Northing", "Elevation"]
        for label, (x, y, z) in points:
            e, n = (y, x) if swap else (x, y)
            rows.append({"Name": label, "Easting": repr(e), "Northing": repr(n), "Elevation": repr(z)})
    if projection:
        headers.append("CRS")
        for row in rows:
            row["CRS"] = projection
    return headers, rows


def _settle_axis_order(headers: List[str], rows: List[Dict[str, str]], project_path: str, dataset_name: str):
    """Header-less latitude/longitude file where both orders are possible: keep the
    order that puts the points nearest the photos' GPS (latitude first when unknown)."""
    if _AXIS_ORDER_MARK not in headers:
        return headers, rows
    headers = [h for h in headers if h != _AXIS_ORDER_MARK]
    try:
        photos = _photo_gps_lonlats(project_path, dataset_name)
    except Exception:
        photos = []
    pts = [(_to_float(r.get("Latitude")), _to_float(r.get("Longitude"))) for r in rows]
    pts = [p for p in pts if p[0] is not None and p[1] is not None]
    if photos and pts:
        plon = sum(p[0] for p in photos) / len(photos)
        plat = sum(p[1] for p in photos) / len(photos)
        lat = sum(p[0] for p in pts) / len(pts)
        lon = sum(p[1] for p in pts) / len(pts)
        as_is = (lat - plat) ** 2 + (lon - plon) ** 2
        swapped = (lon - plat) ** 2 + (lat - plon) ** 2
        if swapped < as_is:
            for r in rows:
                r["Latitude"], r["Longitude"] = r["Longitude"], r["Latitude"]
    for r in rows:
        r.pop(_AXIS_ORDER_MARK, None)
    return headers, rows


def _read_import_rows(file_path: str) -> Tuple[List[str], List[Dict[str, str]]]:
    """Read a CSV / text or XLSX GCP export into (headers, rows) of string cells."""
    ext = os.path.splitext(file_path)[1].lower()

    if ext in _TEXT_EXTS:
        import csv

        with open(file_path, "r", encoding="utf-8-sig", errors="replace", newline="") as handle:
            sample = handle.read(4096)
            handle.seek(0)
            try:
                dialect = csv.Sniffer().sniff(sample, delimiters=",;\t")
            except csv.Error:
                dialect = csv.excel
            reader = csv.DictReader(handle, dialect=dialect)
            headers = list(reader.fieldnames or [])
            rows = [dict(row) for row in reader]
        if headers and rows and _has_coordinate_columns(headers):
            return headers, rows          # a file with named columns: read exactly as before
        with open(file_path, "r", encoding="utf-8-sig", errors="replace") as handle:
            text_headers, text_rows = _read_text_points(handle.readlines())
        if text_rows:
            return text_headers, text_rows
        return headers, rows

    if ext in (".xlsx", ".xlsm", ".xls"):
        try:
            import openpyxl
        except ImportError as exc:
            raise GcpImportError(
                "Reading .xlsx/.xls needs the 'openpyxl' package, which is not installed in this backend "
                "environment. Export the sheet as .csv and import that instead."
            ) from exc
        workbook = openpyxl.load_workbook(file_path, read_only=True, data_only=True)
        sheet = workbook.active
        rows_iter = sheet.iter_rows(values_only=True)
        try:
            header_row = next(rows_iter)
        except StopIteration:
            return [], []
        headers = [str(cell) if cell is not None else "" for cell in header_row]
        rows: List[Dict[str, str]] = []
        for raw in rows_iter:
            if raw is None or all(cell is None for cell in raw):
                continue
            row = {}
            for index, header in enumerate(headers):
                value = raw[index] if index < len(raw) else None
                row[header] = "" if value is None else str(value)
            rows.append(row)
        return headers, rows

    raise GcpImportError(f"Unsupported GCP file type '{ext or '(none)'}'. Use a text file (.txt / .csv) or .xlsx.")


def import_gcp_file(
    project_path: str,
    dataset_name: str,
    file_path: str,
    image_height_datum: Optional[str] = None,
    geoid_model: Optional[str] = None,
) -> Dict[str, Any]:
    """Import GCP ground coordinates from a survey CSV/XLSX into gcp_list.txt.

    image_height_datum is the height system of the photos' GPS altitudes:
    "ellipsoidal" (WGS84 ellipsoid height h -- what PPK/RTK geotags carry) or
    "orthometric" (mean-sea-level height H on the `geoid_model` geoid, EGM2008
    or EGM96). GCP heights are written in that same system so the GPS and GCP
    constraints agree in Z. Either argument left out falls back to the
    project's saved setting (opendm/height_datum.py), and the system used is
    saved back as the project's setting.

    Horizontal: the UTM zone/hemisphere is never assumed silently. It comes from
    the project (existing gcp_list.txt or the solved reconstruction), else from
    the file's own CRS column or Latitude/Longitude, else from the photos' GPS;
    Easting/Northing are cross-checked against Latitude/Longitude when both are
    present, and the result is checked against the photo GPS."""
    if not file_path or not os.path.isfile(file_path):
        raise GcpImportError(f"GCP file not found: {file_path}")
    from opendm import height_datum as height_datum_mod

    saved_setting = height_datum_mod.read(dataset_root(project_path, dataset_name))
    try:
        target_datum, photo_model = height_datum_mod.normalize(
            image_height_datum or saved_setting["photo_height_datum"],
            geoid_model or saved_setting["geoid_model"],
        )
    except height_datum_mod.HeightDatumError as exc:
        raise GcpImportError(str(exc)) from exc
    photo_system = height_datum_mod.describe(target_datum, photo_model)

    headers, rows = _read_import_rows(file_path)
    headers, rows = _settle_axis_order(headers, rows, project_path, dataset_name)
    base_name = os.path.basename(file_path)
    if not headers or not rows:
        raise GcpImportError(f"No rows found in {base_name}.")

    headers_norm = {_normalize_header(h): h for h in headers}
    label_col = _find_column(headers_norm, _LABEL_COLUMNS)
    east_col = _find_column(headers_norm, _EASTING_COLUMNS)
    north_col = _find_column(headers_norm, _NORTHING_COLUMNS)
    elev_col = _find_column(headers_norm, _ELEVATION_COLUMNS)
    lon_col = _find_column(headers_norm, _LON_COLUMNS)
    lat_col = _find_column(headers_norm, _LAT_COLUMNS)
    ellips_col = _find_column(headers_norm, _ELLIPS_HEIGHT_COLUMNS)
    crs_col = _find_column(headers_norm, _CRS_COLUMNS)
    e_rms_col = _find_column(headers_norm, _EASTING_RMS_COLUMNS)
    n_rms_col = _find_column(headers_norm, _NORTHING_RMS_COLUMNS)
    v_rms_col = _find_column(headers_norm, _V_RMS_COLUMNS)

    has_projected = bool(east_col and north_col)
    has_geographic = bool(lon_col and lat_col)
    if not has_projected and not has_geographic:
        raise GcpImportError(
            f"Could not find coordinate columns in {base_name}. Expected "
            f"Easting/Northing (or X/Y) columns, or Latitude/Longitude columns. "
            f"Found columns: {', '.join(headers)}"
        )

    warnings: List[str] = []

    # --- What the file itself says about its coordinate system --------------
    crs_values: List[str] = []
    if crs_col:
        for row in rows:
            value = str(row.get(crs_col) or "").strip()
            if value and value not in crs_values:
                crs_values.append(value)
    crs_text = " | ".join(crs_values)
    file_zones = _utm_zones_in_text(crs_text)
    if len(file_zones) > 1:
        raise GcpImportError(
            f"{base_name} mixes more than one UTM zone ({', '.join(_zone_label(z) for z in file_zones)}). "
            "Export all points in one coordinate system, or import one file per zone."
        )
    file_zone = file_zones[0] if file_zones else None

    # --- Rows ----------------------------------------------------------------
    parsed: List[Dict[str, Any]] = []
    skipped = 0
    auto_index = 1
    for row in rows:
        label = str(row.get(label_col) or "").strip() if label_col else ""
        if not label:
            label = f"GCP-{auto_index:02d}"
        elif _is_float_token(label):
            # A purely numeric label (the receiver's default point numbering is
            # "1", "2", "3", ...) is ambiguous with this codebase's own
            # gcp_list.txt line-format detection in _parse_gcp_file: a
            # numeric label lines up with the "x y z px py image_name"
            # observation format once accuracy columns are present, and
            # gets silently dropped when they aren't (parts[0] must be
            # non-numeric for the label-only branch to match). Prefixing
            # keeps the point itself unchanged while making it round-trip
            # correctly through the existing parser.
            label = f"GCP-{label}"
        auto_index += 1

        east = _to_float(row.get(east_col)) if has_projected else None
        north = _to_float(row.get(north_col)) if has_projected else None
        lon = _to_float(row.get(lon_col)) if has_geographic else None
        lat = _to_float(row.get(lat_col)) if has_geographic else None
        if lon is not None and lat is not None and not (-180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0):
            lon = lat = None
        if (east is None or north is None) and (lon is None or lat is None):
            skipped += 1
            continue

        # Horizontal accuracy = worse of the Easting/Northing RMS columns when
        # both are present (real survey values, not an average/estimate).
        e_rms = _to_float(row.get(e_rms_col)) if e_rms_col else None
        n_rms = _to_float(row.get(n_rms_col)) if n_rms_col else None
        h_acc = max(v for v in (e_rms, n_rms) if v is not None) if (e_rms is not None or n_rms is not None) else None

        parsed.append(
            {
                "label": label,
                "east": east if north is not None else None,
                "north": north if east is not None else None,
                "lon": lon,
                "lat": lat,
                "elev": _to_float(row.get(elev_col)) if elev_col else None,
                "ellips": _to_float(row.get(ellips_col)) if ellips_col else None,
                "h_acc": h_acc,
                "v_acc": _to_float(row.get(v_rms_col)) if v_rms_col else None,
            }
        )

    if not parsed:
        raise GcpImportError(f"No usable coordinate rows found in {base_name}.")

    # --- Target UTM zone -----------------------------------------------------
    root = dataset_root(project_path, dataset_name)
    existing = list_project_gcps(project_path, dataset_name, suggest=False)
    existing_projection = str(existing.get("projection") or "").strip()
    if existing_projection:
        project_zone = _zone_from_any_projection(existing_projection)
        if project_zone is None:
            raise GcpImportError(
                f"This project's gcp_list.txt uses the projection '{existing_projection}', which is not a "
                "WGS84 UTM zone the importer can convert GCP coordinates into."
            )
        zone_source = "project_gcp_list"
    else:
        project_zone = _reconstruction_zone(root)
        zone_source = "project_reconstruction" if project_zone else ""

    ll_rows = [r for r in parsed if r["lon"] is not None and r["lat"] is not None]
    ll_zone = (
        _zone_of(_median_value([r["lon"] for r in ll_rows]), _median_value([r["lat"] for r in ll_rows]))
        if ll_rows else None
    )
    photo_lonlats = _photo_gps_lonlats(project_path, dataset_name)

    # --- Which zone the file's Easting/Northing are actually in ---------------
    # Tested against the same rows' Latitude/Longitude when the file has both,
    # so a mislabelled or non-WGS84 grid is caught instead of trusted.
    en_rows = [r for r in parsed if r["east"] is not None and r["north"] is not None]
    en_zone: Optional[Tuple[int, str]] = None
    en_check_m: Optional[float] = None
    en_zone_assumed = False
    en_untrusted = False
    both = [r for r in en_rows if r["lon"] is not None and r["lat"] is not None]
    if both:
        candidates: List[Tuple[int, str]] = []
        for zone in (file_zone, ll_zone, project_zone):
            if zone and zone not in candidates:
                candidates.append(zone)
        best: Optional[Tuple[Tuple[int, str], float]] = None
        for zone in candidates:
            gaps = []
            for r in both:
                x, y = _lonlat_to_utm(r["lon"], r["lat"], zone)
                gaps.append(math.hypot(r["east"] - x, r["north"] - y))
            gap = _median_value(gaps)
            if best is None or gap < best[1]:
                best = (zone, gap)
        en_check_m = best[1]
        if best[1] <= _EN_LATLON_TOLERANCE_M:
            en_zone = best[0]
            if file_zone and en_zone != file_zone:
                warnings.append(
                    f"{base_name} labels its coordinates UTM {_zone_label(file_zone)}, but its Easting/Northing "
                    f"match its own Latitude/Longitude only as UTM {_zone_label(en_zone)} -- read them as {_zone_label(en_zone)}."
                )
        else:
            en_untrusted = True
            warnings.append(
                f"Easting/Northing in {base_name} do not match their own Latitude/Longitude as WGS84 UTM "
                f"(median mismatch {best[1]:.2f} m), so they are in some other grid or datum. "
                "The Latitude/Longitude were used instead."
            )
    elif en_rows and file_zone:
        en_zone = file_zone
        if crs_text and "wgs" not in crs_text.lower():
            warnings.append(
                f"{base_name} states its CRS as '{crs_text}', not WGS 84; its Easting/Northing were used as "
                f"WGS84 UTM {_zone_label(file_zone)}. Export WGS84 coordinates if that datum differs."
            )

    # --- Target UTM zone: the project's, else what the file proves ------------
    target_zone = project_zone
    if target_zone is None and en_zone:
        target_zone, zone_source = en_zone, ("file_crs" if en_zone == file_zone else "file_easting_northing")
    if target_zone is None and ll_zone:
        target_zone, zone_source = ll_zone, "file_lat_lon"
    if target_zone is None and photo_lonlats:
        target_zone = _zone_of(
            _median_value([p[0] for p in photo_lonlats]), _median_value([p[1] for p in photo_lonlats])
        )
        zone_source = "photo_gps"
    if target_zone is None:
        raise GcpImportError(
            f"Cannot tell which UTM zone the coordinates in {base_name} are in: the file has no CRS column "
            "and no Latitude/Longitude, and this project has no georeferenced reconstruction or photo GPS yet. "
            "Add Latitude/Longitude columns or a CRS column (for example 'WGS 84 / UTM zone <number><N|S>')."
        )
    if en_rows and en_zone is None and not en_untrusted:
        # Nothing in the file says which zone its Easting/Northing are in.
        en_zone = target_zone
        en_zone_assumed = True

    # --- Horizontal coordinates in the target zone ---------------------------
    reprojected_en = False
    placed: List[Dict[str, Any]] = []
    for r in parsed:
        if r["east"] is not None and r["north"] is not None and not en_untrusted:
            if en_zone == target_zone:
                x, y = r["east"], r["north"]
            else:
                lon, lat = _utm_to_lonlat(r["east"], r["north"], en_zone)
                x, y = _lonlat_to_utm(lon, lat, target_zone)
                reprojected_en = True
        elif r["lon"] is not None and r["lat"] is not None:
            x, y = _lonlat_to_utm(r["lon"], r["lat"], target_zone)
        else:
            skipped += 1  # only untrusted Easting/Northing and no Latitude/Longitude
            continue
        r["x"], r["y"] = float(x), float(y)
        if r["lon"] is None or r["lat"] is None:
            r["lon"], r["lat"] = _utm_to_lonlat(r["x"], r["y"], target_zone)
        placed.append(r)
    if not placed:
        raise GcpImportError(f"No usable coordinate rows found in {base_name}.")
    if reprojected_en:
        warnings.append(
            f"Easting/Northing given in UTM {_zone_label(en_zone)} were re-projected into this project's "
            f"UTM {_zone_label(target_zone)}."
        )

    # --- Do the GCPs land where the photos are? -------------------------------
    photo_distance_m: Optional[float] = None
    if photo_lonlats:
        px, py = _lonlat_to_utm(
            _median_value([p[0] for p in photo_lonlats]), _median_value([p[1] for p in photo_lonlats]), target_zone
        )
        gx = _median_value([r["x"] for r in placed])
        gy = _median_value([r["y"] for r in placed])
        photo_distance_m = math.hypot(gx - px, gy - py)
        if photo_distance_m > _GCP_PHOTO_MAX_DISTANCE_M:
            message = (
                f"The GCPs in {base_name}, read as WGS84 UTM {_zone_label(target_zone)}, land "
                f"{photo_distance_m / 1000.0:.1f} km from this project's photos."
            )
            if en_zone_assumed:
                raise GcpImportError(
                    message + " The file does not state the UTM zone/hemisphere of its Easting/Northing -- "
                    "add Latitude/Longitude columns or a CRS column (for example 'WGS 84 / UTM zone <number><N|S>')."
                )
            warnings.append(message + " Check that this GCP file belongs to this project.")
    if en_zone_assumed:
        checked = (
            f"they sit {photo_distance_m:.0f} m from the photo GPS centre" if photo_distance_m is not None
            else "this could not be checked because the photos carry no GPS"
        )
        warnings.append(
            f"{base_name} does not state the UTM zone of its Easting/Northing; they were read in this project's "
            f"UTM {_zone_label(target_zone)} ({checked})."
        )

    # --- Heights in the photos' vertical frame --------------------------------
    elev_datum: Optional[str] = None
    if elev_col:
        elev_datum = _height_datum_in_text(_normalize_header(elev_col)) or _height_datum_in_text(crs_text)
    file_model = _geoid_model_in_text(crs_text) or (_geoid_model_in_text(elev_col) if elev_col else None)

    # Rows that carry both heights give the local geoid undulation exactly.
    file_n = [r["ellips"] - r["elev"] for r in placed if r["ellips"] is not None and r["elev"] is not None]
    file_undulation = _median_value(file_n)
    if file_undulation is not None:
        spread = max(file_n) - min(file_n)
        if elev_datum is None:
            # Unlabelled Elevation that differs from the ellipsoidal height is
            # not ellipsoidal; equal to it, it is.
            elev_datum = "orthometric" if abs(file_undulation) > 0.5 else "ellipsoidal"
        if spread > 2.0:
            warnings.append(
                f"Ellipsoidal height minus Elevation varies by {spread:.2f} m across {base_name}; a geoid "
                "undulation changes by centimetres over a survey site, so some rows mix height systems."
            )
    # Only an orthometric Elevation makes (ellipsoidal - Elevation) a geoid undulation.
    file_geoid_n = file_undulation if elev_datum == "orthometric" else None

    grids: Dict[str, Optional[List[float]]] = {}

    def _grid_n(model: Optional[str], index: int) -> Optional[float]:
        """N on `model` at row `index` from the PROJ geoid grid (one lookup per model)."""
        if not model:
            return None
        if model not in grids:
            grids[model] = _geoid_undulations([(r["lon"], r["lat"]) for r in placed], model)
        values = grids[model]
        return values[index] if values else None

    def _n_on(model: Optional[str], index: int) -> Tuple[Optional[float], str]:
        """N for `model`: the file's own (ellipsoidal - Elevation) when that is the
        same geoid (or the file doesn't name one), else the PROJ grid."""
        if file_geoid_n is not None and (file_model is None or model is None or model == file_model):
            return file_geoid_n, "file_undulation"
        value = _grid_n(model, index)
        return (value, "geoid_grid") if value is not None else (None, "")

    counts: Dict[str, int] = {}
    used_n: List[float] = []
    imported: List[Dict[str, Any]] = []
    for index, r in enumerate(placed):
        z: Optional[float] = None
        if target_datum == "ellipsoidal":
            if r["ellips"] is not None:
                z, source = r["ellips"], "ellipsoidal_column"
            elif r["elev"] is not None and elev_datum == "ellipsoidal":
                z, source = r["elev"], "elevation_column"
            elif r["elev"] is not None and elev_datum == "orthometric":
                n_value, n_kind = _n_on(file_model, index)
                if n_value is not None:
                    z, source = r["elev"] + n_value, "converted_" + n_kind
                    used_n.append(n_value)
                else:
                    z, source = r["elev"], "unconverted_orthometric"
            elif r["elev"] is not None:
                z, source = r["elev"], "datum_unknown"
            else:
                source = "missing"
        else:  # orthometric photo heights on photo_model
            if r["elev"] is not None and elev_datum == "orthometric":
                if file_model is None or file_model == photo_model:
                    z, source = r["elev"], "elevation_column"
                else:
                    # Same mean-sea-level idea, different geoid model: go through
                    # the ellipsoid, H_photo = h - N_photo.
                    h = r["ellips"]
                    if h is None:
                        n_file, _ = _n_on(file_model, index)
                        h = r["elev"] + n_file if n_file is not None else None
                    n_photo = _grid_n(photo_model, index)
                    if h is not None and n_photo is not None:
                        z, source = h - n_photo, "converted_geoid_model"
                        used_n.append(n_photo)
                    else:
                        z, source = r["elev"], "geoid_model_mismatch_kept"
            elif r["elev"] is not None and elev_datum is None:
                z, source = r["elev"], "datum_unknown"
            else:
                h = r["elev"] if r["elev"] is not None else r["ellips"]
                if h is None:
                    source = "missing"
                else:
                    n_value, n_kind = _n_on(photo_model, index)
                    if n_value is not None:
                        z, source = h - n_value, "converted_" + n_kind
                        used_n.append(n_value)
                    else:
                        z, source = h, "unconverted_ellipsoidal"
        counts[source] = counts.get(source, 0) + 1
        imported.append(
            {
                "label": r["label"],
                "x": r["x"],
                "y": r["y"],
                # Ground elevation is genuinely unknown when the file has no
                # height column -- 0.0 is a documented default, not a
                # measured value.
                "z": z if z is not None else 0.0,
                "accuracy_horizontal": r["h_acc"],
                "accuracy_vertical": r["v_acc"],
                "observations": [],
            }
        )

    frame = photo_system
    if counts.get("unconverted_orthometric"):
        warnings.append(
            f"{counts['unconverted_orthometric']} GCP height(s) in {base_name} are orthometric "
            f"({file_model or 'MSL/geoid'}) but the photos use {frame} heights, and no ellipsoidal height or "
            "geoid grid was available to convert them -- they were kept as given, so expect a vertical offset "
            "equal to the local geoid undulation. Add an 'Ellipsoidal height' column to the file to fix this."
        )
    if counts.get("unconverted_ellipsoidal"):
        warnings.append(
            f"{counts['unconverted_ellipsoidal']} GCP height(s) in {base_name} are ellipsoidal but the photos use "
            f"{frame} heights, and no orthometric height or geoid grid was available to convert them -- they were "
            "kept as given, so expect a vertical offset equal to the local geoid undulation."
        )
    if counts.get("geoid_model_mismatch_kept"):
        warnings.append(
            f"{counts['geoid_model_mismatch_kept']} GCP height(s) in {base_name} are {file_model} orthometric heights "
            f"but the photos use {photo_model}; the geoid grids needed to convert between the two models were not "
            f"available, so they were kept as given (the two models differ by up to a metre or two)."
        )
    if counts.get("datum_unknown"):
        warnings.append(
            f"{base_name} does not say whether its heights are ellipsoidal or orthometric (MSL); they were used as "
            f"{frame} heights to match the photos. If they are not, the model shifts vertically by the local geoid "
            "undulation."
        )

    # Coordinates only. The user marks each GCP in its photos (the editor
    # suggests where to look); nothing is detected automatically.
    projection = existing_projection or _projection_header(target_zone)
    result = _write_gcp_list(project_path, dataset_name, imported, projection_override=projection)

    undulation = _median_value(used_n) if used_n else file_geoid_n
    grid_used = any(k in counts for k in ("converted_geoid_grid", "converted_geoid_model"))
    height_summary = {
        "photo_height_datum": target_datum,
        "photo_geoid_model": photo_model if target_datum == "orthometric" else None,
        "photo_height_system": photo_system,
        "file_elevation_column": elev_col,
        "file_ellipsoidal_column": ellips_col,
        "file_elevation_datum": elev_datum or "unknown",
        "file_geoid_model": file_model,
        "geoid_model": file_model,
        "geoid_undulation_m": round(undulation, 3) if undulation is not None else None,
        "geoid_undulation_source": (
            "geoid_grid" if grid_used else ("file" if file_geoid_n is not None else None)
        ),
        "height_sources": counts,
    }
    crs_summary = {
        "projection": result.get("projection") or projection,
        "utm_zone": _zone_label(target_zone),
        "zone_source": zone_source,
        "file_crs": crs_text or None,
        "easting_northing_zone": _zone_label(en_zone) if en_zone else None,
        "easting_northing_vs_lat_lon_m": round(en_check_m, 3) if en_check_m is not None else None,
        "easting_northing_zone_assumed": en_zone_assumed,
        "lat_lon_used_instead_of_easting_northing": en_untrusted,
        "gcp_to_photo_gps_distance_m": round(photo_distance_m, 1) if photo_distance_m is not None else None,
    }
    _write_import_meta(
        root,
        {
            "source_file": file_path,
            "imported_count": len(imported),
            "skipped_rows": skipped,
            "height": height_summary,
            "crs": crs_summary,
            "warnings": warnings,
        },
    )
    try:
        height_datum_mod.write(root, target_datum, photo_model)
    except Exception as exc:
        print("[gcp] could not save the project's height system: %s" % exc)
    print(
        "[gcp] imported %d point(s) from %s: UTM %s (%s); heights -> %s %s; geoid N=%s; sources=%s"
        % (
            len(imported), base_name, _zone_label(target_zone), zone_source, photo_system,
            "(file: %s)" % (elev_datum or "unknown"), height_summary["geoid_undulation_m"], counts,
        )
    )
    for warning in warnings:
        print("[gcp] WARNING: %s" % warning)

    result["imported_count"] = len(imported)
    result["skipped_rows"] = skipped
    result["imported_source_file"] = file_path
    result["height_datum"] = height_summary
    result["crs"] = crs_summary
    result["warnings"] = warnings
    return result


def locate_point_in_photos(project_path: str, dataset_name: str, point: List[float],
                           limit: int = MAX_MARKS_PER_GCP) -> Dict[str, Any]:
    """The photos that see a point picked in the 3D viewer (the model's own
    coordinates, the frame list_project_gcps returns in "positions"), with the
    pixel of that point in each, best-centred first. Reads only."""
    root = dataset_root(project_path, dataset_name)
    images_path = images_dir(project_path, dataset_name)
    ctx = _cached_reconstruction(root)
    if not ctx:
        raise ValueError("No camera solution on disk for this project yet; process it first.")
    if not isinstance(point, (list, tuple)) or len(point) != 3 or any(_to_float(c) is None for c in point):
        raise ValueError("point must be three numbers [x, y, z].")
    observations = _project_into_photos([float(c) for c in point], ctx, images_path, limit=int(limit))
    return {"ok": True, "point": [float(c) for c in point], "observations": observations}
