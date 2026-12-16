# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Automatic GCP target detection for image marking.

Auto-projection alone puts a GCP where the SOLVED cameras say it is. When the
reconstruction is georeferenced from drone GPS only, that is off by the GPS
bias (metres, i.e. hundreds of pixels) and, if the GCP heights are in another
vertical datum than the model, by far more. This module:

* projects with the full Brown model the reconstruction itself uses;
* finds the actual target near the prediction -- a high-contrast "X" corner
  (saddle point), which is what checkerboard / bow-tie survey targets are --
  and refines it to sub-pixel;
* converts every detection back to a ground offset, so detections of the same
  GCP in different photos can be checked against each other. The GPS bias is
  the same for every photo, so true detections agree on one offset; a roof
  corner picked up by mistake does not.

Nothing here is tied to a dataset, camera or CRS.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

import api.image_crop as image_crop_mod
from opendm import gcp_orientation


# ------------------------------------------------------------------ geometry

def _rotation(shot: Dict[str, Any]) -> np.ndarray:
    R, _ = cv2.Rodrigues(np.asarray(shot.get("rotation") or [0, 0, 0], dtype=np.float64))
    return R


def _intrinsics(camera: Dict[str, Any]) -> Optional[Tuple[np.ndarray, np.ndarray, float, float]]:
    width = float(camera.get("width") or 0)
    height = float(camera.get("height") or 0)
    fx = camera.get("focal_x", camera.get("focal"))
    fy = camera.get("focal_y", camera.get("focal"))
    if not width or not height or not fx or not fy:
        return None
    size = max(width, height)
    K = np.array(
        [
            [float(fx) * size, 0.0, float(camera.get("c_x") or 0.0) * size + width / 2.0 - 0.5],
            [0.0, float(fy) * size, float(camera.get("c_y") or 0.0) * size + height / 2.0 - 0.5],
            [0.0, 0.0, 1.0],
        ]
    )
    if _is_fisheye(camera):     # OpenCV fisheye: k1 k2 k3 k4
        dist = np.array([float(camera.get(k) or 0.0) for k in ("k1", "k2", "k3", "k4")])
        return K, dist, width, height
    dist = np.array(
        [
            float(camera.get("k1") or 0.0),
            float(camera.get("k2") or 0.0),
            float(camera.get("p1") or 0.0),
            float(camera.get("p2") or 0.0),
            float(camera.get("k3") or 0.0),
        ]
    )
    return K, dist, width, height


def _is_fisheye(camera: Dict[str, Any]) -> bool:
    return str(camera.get("projection_type") or "").lower() in ("fisheye_opencv", "fisheye")


def _undistort(uv: np.ndarray, K: np.ndarray, dist: np.ndarray, camera: Dict[str, Any]) -> np.ndarray:
    if _is_fisheye(camera):
        return cv2.fisheye.undistortPoints(uv, K, dist[:4])
    return cv2.undistortPoints(uv, K, dist)


# A photo the EXIF turns has two pixel conventions (see opendm/gcp_orientation
# for the full story): the RAW stored pixels the reconstruction's cameras and
# features work in, and the DISPLAY pixels of the photo turned the right way
# up, which is what the GCP editor shows and what a mark means. The functions
# below take and return DISPLAY pixels, and turn them at the edge, so the rest
# of the GCP code never has to think about it. The shot's own "orientation"
# field in reconstruction.json says which turn each photo needs.
def _shot_orientation(shot: Dict[str, Any]) -> int:
    try:
        o = int(shot.get("orientation") or 1)
    except (TypeError, ValueError):
        o = 1
    return o if 1 <= o <= 8 else 1


def _raw_to_corrected(x: float, y: float, width: float, height: float, orientation: int) -> Tuple[float, float]:
    return gcp_orientation.raw_to_corrected(x, y, width, height, orientation)


def _corrected_to_raw(x: float, y: float, width: float, height: float, orientation: int) -> Tuple[float, float]:
    return gcp_orientation.corrected_to_raw(x, y, width, height, orientation)


def image_size(shot: Dict[str, Any], camera: Dict[str, Any]) -> Tuple[float, float]:
    """The photo's size the way it is displayed and the way marks are stored
    (width and height swapped for a photo the EXIF turns by 90 degrees), which
    is the frame to test a projected pixel against."""
    width = float(camera.get("width") or 0)
    height = float(camera.get("height") or 0)
    if _shot_orientation(shot) in (5, 6, 7, 8):
        return height, width
    return width, height


def project(point: np.ndarray, shot: Dict[str, Any], camera: Dict[str, Any]) -> Optional[Tuple[float, float, float]]:
    """(u, v, depth) of a reconstruction-frame point, in EXIF-corrected pixels
    (the convention GCP marks are stored in), or None if behind the camera."""
    intr = _intrinsics(camera)
    if intr is None:
        return None
    K, dist, width, height = intr
    R = _rotation(shot)
    t = np.asarray(shot.get("translation") or [0, 0, 0], dtype=np.float64)
    pc = R.dot(point) + t
    if pc[2] <= 0.1:
        return None
    if _is_fisheye(camera):
        pts, _ = cv2.fisheye.projectPoints(point.reshape(1, 1, 3).astype(np.float64), cv2.Rodrigues(R)[0], t, K, dist[:4])
    else:
        pts, _ = cv2.projectPoints(point.reshape(1, 1, 3), cv2.Rodrigues(R)[0], t, K, dist)
    u, v = pts.reshape(2)
    u, v = _raw_to_corrected(float(u), float(v), width, height, _shot_orientation(shot))
    return float(u), float(v), float(pc[2])


def pixel_to_ground(u: float, v: float, shot: Dict[str, Any], camera: Dict[str, Any], z: float) -> Optional[np.ndarray]:
    """Where the ray through pixel (u, v) -- EXIF-corrected, as a GCP mark is
    stored -- meets the horizontal plane at height z."""
    intr = _intrinsics(camera)
    if intr is None:
        return None
    K, dist, width, height = intr
    u, v = _corrected_to_raw(u, v, width, height, _shot_orientation(shot))
    R = _rotation(shot)
    t = np.asarray(shot.get("translation") or [0, 0, 0], dtype=np.float64)
    n = _undistort(np.array([[[u, v]]], dtype=np.float64), K, dist, camera).reshape(2)
    ray = R.T.dot(np.array([n[0], n[1], 1.0]))
    center = -R.T.dot(t)
    if abs(ray[2]) < 1e-9:
        return None
    s = (z - center[2]) / ray[2]
    if s <= 0:
        return None
    return center + s * ray


def gsd_at(depth: float, camera: Dict[str, Any]) -> Optional[float]:
    intr = _intrinsics(camera)
    if intr is None or depth <= 0:
        return None
    return depth / intr[0][0, 0]


# ----------------------------------------------------------------- detection

def _saddle_response(gray: np.ndarray, s: int) -> np.ndarray:
    """X-corner strength: two opposite quadrants alike, the other two alike,
    and the two pairs very different. Checked on the axis-aligned quadrants
    and on the 45-degree ones, so a target rotated either way responds."""
    m = cv2.boxFilter(gray, cv2.CV_32F, (s, s), normalize=True, borderType=cv2.BORDER_REFLECT)
    d = (s + 1) // 2
    dd = max(1, int(round(d * 1.4142)))

    def at(dy: int, dx: int) -> np.ndarray:
        return np.roll(np.roll(m, -dy, axis=0), -dx, axis=1)

    A, B, C, D = at(-d, -d), at(-d, d), at(d, -d), at(d, d)
    axis = np.abs((A + D) - (B + C)) - np.abs(A - D) - np.abs(B - C)
    N, S, E, W = at(-dd, 0), at(dd, 0), at(0, dd), at(0, -dd)
    diag = np.abs((N + S) - (E + W)) - np.abs(N - S) - np.abs(E - W)
    resp = np.maximum(axis, diag) * 0.5
    edge = 2 * dd + 1
    resp[:edge, :] = 0
    resp[-edge:, :] = 0
    resp[:, :edge] = 0
    resp[:, -edge:] = 0
    return resp


MIN_RESPONSE = 35.0  # grey levels: a real target is black/white, far above this
MIN_PEAK_RATIO = 1.35


def detect_target(
    image_path: str,
    u: float,
    v: float,
    radius_px: float,
    gsd_m: float,
    image: Any = None,
) -> Optional[Dict[str, float]]:
    """Strongest X-corner within radius_px of (u, v); None if nothing
    target-like stands out from its surroundings."""
    img = image if image is not None else image_crop_mod._full_image(image_path)
    W, H = img.size
    r = int(max(24, radius_px))
    x0, y0 = int(max(0, u - r)), int(max(0, v - r))
    x1, y1 = int(min(W, u + r)), int(min(H, v + r))
    if x1 - x0 < 32 or y1 - y0 < 32:
        return None
    gray = np.asarray(img.crop((x0, y0, x1, y1)).convert("L"), dtype=np.float32)

    # Target squares are somewhere between ~6 cm and ~60 cm on the ground.
    lo = max(2, int(round(0.06 / max(gsd_m, 1e-4))))
    hi = max(lo + 1, int(round(0.6 / max(gsd_m, 1e-4))))
    scales: List[int] = []
    s = lo
    while s <= hi and len(scales) < 8:
        scales.append(s)
        s = max(s + 1, int(round(s * 1.45)))

    best = None
    for s in scales:
        resp = _saddle_response(gray, s)
        yy, xx = np.ogrid[: resp.shape[0], : resp.shape[1]]
        inside = (xx + x0 - u) ** 2 + (yy + y0 - v) ** 2 <= r * r
        resp = np.where(inside, resp, 0)
        iy, ix = np.unravel_index(int(np.argmax(resp)), resp.shape)
        peak = float(resp[iy, ix])
        if best is None or peak > best[0]:
            # Second-best peak away from this one: a lone target stands out,
            # a repetitive texture (solar panels, tiles) does not.
            masked = resp.copy()
            k = 3 * s
            masked[max(0, iy - k): iy + k + 1, max(0, ix - k): ix + k + 1] = 0
            second = float(masked.max())
            best = (peak, second, ix, iy, s)
    if best is None:
        return None
    peak, second, ix, iy, s = best
    ratio = peak / max(second, 1e-3)
    if peak < MIN_RESPONSE or ratio < MIN_PEAK_RATIO:
        return None
    corner = np.array([[[float(ix), float(iy)]]], dtype=np.float32)
    # A small window only: one wide enough to hold a whole target square also
    # "converges" on the square's centre (its edge gradients all point at it).
    win = max(2, min(5, s // 2))
    try:
        cv2.cornerSubPix(
            gray,
            corner,
            (win, win),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01),
        )
    except cv2.error:
        pass
    cx, cy = corner.reshape(2)
    if math.hypot(cx - ix, cy - iy) > max(1.5, s / 2.0):
        cx, cy = float(ix), float(iy)
    return {
        "u": float(cx) + x0,
        "v": float(cy) + y0,
        "response": round(peak, 2),
        "peak_ratio": round(ratio, 3),
        "scale_px": int(s),
    }


def robust_center(offsets: List[np.ndarray], tol: float) -> Tuple[Optional[np.ndarray], List[int]]:
    """Offset agreed on by the most detections (within tol metres), and who agreed."""
    if not offsets:
        return None, []
    best_idx: List[int] = []
    for cand in offsets:
        idx = [i for i, o in enumerate(offsets) if np.linalg.norm(o - cand) <= tol]
        if len(idx) > len(best_idx):
            best_idx = idx
    center = np.median(np.array([offsets[i] for i in best_idx]), axis=0)
    idx = [i for i, o in enumerate(offsets) if np.linalg.norm(o - center) <= tol]
    return center, idx


def ray_from_pixel(u: float, v: float, shot: Dict[str, Any], camera: Dict[str, Any]) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """(camera centre, unit direction) of the viewing ray through pixel (u, v),
    given in EXIF-corrected pixels (the convention marks are stored in)."""
    intr = _intrinsics(camera)
    if intr is None:
        return None
    K, dist, width, height = intr
    u, v = _corrected_to_raw(u, v, width, height, _shot_orientation(shot))
    R = _rotation(shot)
    t = np.asarray(shot.get("translation") or [0, 0, 0], dtype=np.float64)
    n = _undistort(np.array([[[u, v]]], dtype=np.float64), K, dist, camera).reshape(2)
    d = R.T.dot(np.array([n[0], n[1], 1.0]))
    return -R.T.dot(t), d / np.linalg.norm(d)


def triangulate(rays: List[Tuple[np.ndarray, np.ndarray]]) -> Optional[np.ndarray]:
    """Least-squares point closest to all rays (needs two with some angle)."""
    if len(rays) < 2:
        return None
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for center, direction in rays:
        P = np.eye(3) - np.outer(direction, direction)
        A += P
        b += P.dot(center)
    if np.linalg.cond(A) > 1e8:
        return None
    return np.linalg.solve(A, b)


# --------------------------------------------------------- whole-GCP marking

def model_ground_z(points: np.ndarray, lx: float, ly: float) -> Optional[float]:
    """Height of the reconstructed ground around (lx, ly): a low percentile of
    the sparse points nearby, so roofs and trees next to a GCP don't lift it."""
    if points is None or len(points) == 0:
        return None
    dist = np.hypot(points[:, 0] - lx, points[:, 1] - ly)
    for radius in (3.0, 6.0, 12.0, 25.0):
        near = points[dist <= radius, 2]
        if len(near) >= 5:
            return float(np.percentile(near, 25))
    return None


def detect_marks(
    shots: Dict[str, Any],
    cameras: Dict[str, Any],
    points: np.ndarray,
    targets: List[Dict[str, Any]],
    image_file: Any,
    per_image_limit: int = 16,
    search_radius_m: float = 8.0,
    tol: float = 0.35,
) -> Dict[str, Any]:
    """Image marks for every target GCP, in any reconstruction frame.

    targets: [{"label", "lx", "ly", "z", "manual": [observations kept as-is]}]
             with lx/ly/z in the same frame as shots/points.
    image_file: shot_id -> (image name as stored in gcp files, full path or None).

    Each GCP is projected into the solved cameras (onto the model's own
    ground when the survey heights are in another vertical datum), the target
    is searched for around each prediction, and every detection is turned
    back into a ground offset. The GPS bias is shared by all photos, so true
    detections agree on one offset and a wrong one cannot slip through;
    photos where the target is not found get the prediction corrected by that
    agreed offset ("estimated").
    """
    for t in targets:
        t["model_z"] = model_ground_z(points, t["lx"], t["ly"])
    dz = [t["z"] - t["model_z"] for t in targets if t["model_z"] is not None]
    vertical_offset = float(np.median(dz)) if dz else 0.0
    use_model_height = bool(dz) and abs(vertical_offset) > 1.0
    for t in targets:
        if use_model_height and t["model_z"] is not None:
            t["zp"] = t["model_z"]
        else:
            t["zp"] = t["z"] - (vertical_offset if use_model_height else 0.0)

    def predictions(t: Dict[str, Any], shift: Tuple[float, float] = (0.0, 0.0)) -> List[Dict[str, Any]]:
        P = np.array([t["lx"] + shift[0], t["ly"] + shift[1], t["zp"]])
        out = []
        for shot_id, shot in shots.items():
            camera = cameras.get(shot.get("camera"))
            if not isinstance(camera, dict):
                continue
            pr = project(P, shot, camera)
            if not pr:
                continue
            u, v, depth = pr
            w, h = image_size(shot, camera)
            margin = max(w, h) * 0.02
            if not (margin < u < w - margin and margin < v < h - margin):
                continue
            gsd = gsd_at(depth, camera) or 0.02
            name, path = image_file(str(shot_id))
            out.append({
                "shot_id": str(shot_id), "shot": shot, "camera": camera, "u": u, "v": v, "gsd": gsd,
                "name": name, "path": path,
                "center_error": math.hypot((u - w / 2) / w, (v - h / 2) / h),
            })
        out.sort(key=lambda item: item["center_error"])
        return out

    def ground_offset(t, p, det) -> Optional[np.ndarray]:
        ground = pixel_to_ground(det["u"], det["v"], p["shot"], p["camera"], t["zp"])
        if ground is None:
            return None
        return np.array([ground[0] - t["lx"], ground[1] - t["ly"]])

    # Pass 1: wide search around each prediction.
    all_offsets: List[np.ndarray] = []
    for t in targets:
        t["preds"] = predictions(t)[: per_image_limit * 2]
        t["hits"] = []
        for p in t["preds"]:
            if not p["path"]:
                continue
            det = detect_target(p["path"], p["u"], p["v"], min(900.0, search_radius_m / p["gsd"]), p["gsd"])
            if not det:
                continue
            off = ground_offset(t, p, det)
            if off is None:
                continue
            t["hits"].append((p, det, off))
            all_offsets.append(off)

    global_shift, global_idx = robust_center(all_offsets, tol)
    if len(global_idx) < 3:
        global_shift = None

    per_label: Dict[str, Any] = {}
    for t in targets:
        own_shift, own_idx = robust_center([h[2] for h in t["hits"]], tol)
        shift = own_shift if len(own_idx) >= 2 else global_shift
        status: Dict[str, str] = {}
        observations: List[Dict[str, Any]] = []
        for obs in t.get("manual") or []:
            name = str(obs.get("image_name") or "")
            observations.append({"image_name": name, "pixel_x": obs.get("pixel_x"), "pixel_y": obs.get("pixel_y")})
            status[name] = "manual"
        detected = estimated = 0
        if shift is None:
            for p in t["preds"]:
                if len(observations) >= per_image_limit:
                    break
                if p["name"] in status:
                    continue
                observations.append({"image_name": p["name"], "pixel_x": round(p["u"], 2), "pixel_y": round(p["v"], 2)})
                status[p["name"]] = "projected"
        else:
            hits = {h[0]["shot_id"]: h for h in t["hits"] if np.linalg.norm(h[2] - shift) <= tol}
            for p in predictions(t, (float(shift[0]), float(shift[1]))):
                if len(observations) >= per_image_limit:
                    break
                if p["name"] in status:
                    continue
                hit = hits.get(p["shot_id"])
                if hit is None and p["path"]:
                    # Pass 2: the target is now expected within centimetres.
                    det = detect_target(p["path"], p["u"], p["v"], max(12.0, 0.5 / p["gsd"]), p["gsd"])
                    if det:
                        off = ground_offset(t, p, det)
                        if off is not None and np.linalg.norm(off - shift) <= tol:
                            hit = (p, det, off)
                if hit is not None:
                    u, v = hit[1]["u"], hit[1]["v"]
                    status[p["name"]] = "detected"
                    detected += 1
                else:
                    u, v = p["u"], p["v"]
                    status[p["name"]] = "estimated"
                    estimated += 1
                observations.append({"image_name": p["name"], "pixel_x": round(u, 2), "pixel_y": round(v, 2)})
            rank = {"manual": 0, "detected": 1}
            observations.sort(key=lambda obs: rank.get(status.get(obs["image_name"], ""), 2))
        per_label[t["label"]] = {
            "observations": observations,
            "status": status,
            "detected": detected,
            "estimated": estimated,
            "shift": [float(shift[0]), float(shift[1])] if shift is not None else None,
            "model_z": t["model_z"],
        }
    return {
        "per_label": per_label,
        "vertical_offset": vertical_offset,
        "use_model_height": use_model_height,
        "global_shift": [float(global_shift[0]), float(global_shift[1])] if global_shift is not None else None,
    }


# ------------------------------------------------- targets without coordinates

BLIND_MIN_IMAGES = 4
BLIND_CLUSTER_M = 0.5
BLIND_ISOLATION_M = 2.0
BLIND_MAX_REPROJ_PX = 1.5
# A survey target is found in most photos that look at it; a wet patch or a
# shadow that happens to form an X from one angle is not.
BLIND_MIN_FOUND_RATIO = 0.6


def _image_candidates(path: str, camera: Dict[str, Any], gsd_full: float, max_candidates: int = 40) -> List[Tuple[float, float, float]]:
    """Checkerboard-target candidates in one photo: (u, v, response) in full
    resolution pixels. Searched at half resolution (targets are tens of
    pixels wide), kept only where one strong black/white X-corner stands alone
    -- the regular grid of solar panels or tiles fails that test."""
    from PIL import Image, ImageOps

    with Image.open(path) as src:
        full_w, full_h = src.size
        try:
            orientation = int(src.getexif().get(0x0112, 1) or 1)
        except Exception:
            orientation = 1
        src.draft("L", (full_w // 2, full_h // 2))
        img = ImageOps.exif_transpose(src).convert("L")
    if orientation in (5, 6, 7, 8):
        # exif_transpose turned the photo by 90 degrees: so is its full size.
        full_w, full_h = full_h, full_w
    gray = np.asarray(img, dtype=np.float32)
    fx = full_w / float(gray.shape[1])
    fy = full_h / float(gray.shape[0])
    gsd = gsd_full * fx
    lo = max(2, int(round(0.08 / gsd)))
    hi = max(lo + 1, int(round(0.45 / gsd)))
    scales = sorted({lo, int(round((lo + hi) / 2)), hi})
    best = None
    best_scale = None
    for s in scales:
        r = _saddle_response(gray, s)
        if best is None:
            best, best_scale = r, np.full(r.shape, s, np.int16)
        else:
            better = r > best
            best = np.where(better, r, best)
            best_scale = np.where(better, s, best_scale)
    resp = best
    nms = max(3, int(round(0.6 / gsd)))
    dil = cv2.dilate(resp, cv2.getStructuringElement(cv2.MORPH_RECT, (2 * nms + 1, 2 * nms + 1)))
    peaks = np.argwhere((resp >= dil) & (resp >= MIN_RESPONSE))
    if len(peaks) == 0:
        return []
    values = resp[peaks[:, 0], peaks[:, 1]]
    order = np.argsort(-values)
    peaks, values = peaks[order], values[order]
    iso = int(round(BLIND_ISOLATION_M / gsd))
    out: List[Tuple[float, float, float]] = []
    for (y, x), value in zip(peaks, values):
        if len(out) >= max_candidates:
            break
        # Isolation: nothing else comparable within ~2 m.
        near = (np.abs(peaks[:, 0] - y) <= iso) & (np.abs(peaks[:, 1] - x) <= iso)
        if np.count_nonzero(near & (values >= 0.5 * value)) > 1:
            continue
        # A target is bright white against dark: the brighter pair of
        # quadrants has to be genuinely bright.
        s = int(best_scale[y, x])
        d = (s + 1) // 2
        y0, y1, x0, x1 = max(0, y - 2 * d), min(gray.shape[0], y + 2 * d + 1), max(0, x - 2 * d), min(gray.shape[1], x + 2 * d + 1)
        patch = gray[y0:y1, x0:x1]
        if patch.size == 0 or np.percentile(patch, 90) < 150 or np.percentile(patch, 90) - np.percentile(patch, 10) < 70:
            continue
        out.append((float(x) * fx, float(y) * fy, float(value)))
    return out


def find_targets_without_coordinates(
    shots: Dict[str, Any],
    cameras: Dict[str, Any],
    points: np.ndarray,
    image_file: Any,
    max_workers: int = 4,
    per_target_limit: int = 16,
) -> List[Dict[str, Any]]:
    """Survey targets found from the photos alone.

    Candidates from every photo are placed on the ground through the solved
    cameras and grouped; a real target is the same point seen from many
    photos (>= 4), triangulates tightly, and stands alone. Returns targets
    with their position in the reconstruction frame and their image marks.
    """
    from concurrent.futures import ThreadPoolExecutor

    ground_mid = float(np.median(points[:, 2])) if len(points) else 0.0
    jobs = []
    for shot_id, shot in shots.items():
        camera = cameras.get(shot.get("camera"))
        name, path = image_file(str(shot_id))
        if not isinstance(camera, dict) or not path:
            continue
        intr = _intrinsics(camera)
        if intr is None:
            continue
        R = _rotation(shot)
        center = -R.T.dot(np.asarray(shot.get("translation") or [0, 0, 0], dtype=np.float64))
        height = center[2] - ground_mid
        if height <= 1.0:
            continue
        jobs.append((str(shot_id), name, path, shot, camera, height / intr[0][0, 0]))

    def work(job):
        shot_id, name, path, shot, camera, gsd = job
        try:
            return job, _image_candidates(path, camera, gsd)
        except Exception:
            return job, []

    candidates = []  # (xy ground, response, job, u, v)
    with ThreadPoolExecutor(max_workers=max(1, int(max_workers))) as pool:
        for job, found in pool.map(work, jobs):
            shot_id, name, path, shot, camera, gsd = job
            for u, v, value in found:
                ray = ray_from_pixel(u, v, shot, camera)
                if ray is None or ray[1][2] >= -1e-6:
                    continue
                z = ground_mid
                p = None
                for _ in range(3):
                    s = (z - ray[0][2]) / ray[1][2]
                    p = ray[0] + s * ray[1]
                    local = model_ground_z(points, p[0], p[1])
                    if local is None:
                        break
                    z = local
                candidates.append({"xy": p[:2], "value": value, "job": job, "u": u, "v": v, "ray": ray})

    candidates.sort(key=lambda c: -c["value"])
    used = [False] * len(candidates)
    xy = np.array([c["xy"] for c in candidates]) if candidates else np.zeros((0, 2))
    targets = []
    for i, c in enumerate(candidates):
        if used[i]:
            continue
        close = np.where(np.hypot(xy[:, 0] - c["xy"][0], xy[:, 1] - c["xy"][1]) <= BLIND_CLUSTER_M)[0]
        members, images = [], set()
        for j in close:
            if used[j] or candidates[j]["job"][0] in images:
                continue
            members.append(j)
            images.add(candidates[j]["job"][0])
        if len(members) < BLIND_MIN_IMAGES:
            continue
        rays = [candidates[j]["ray"] for j in members]
        P = triangulate(rays)
        if P is None:
            continue
        good = []
        for j in members:
            cand = candidates[j]
            pr = project(P, cand["job"][3], cand["job"][4])
            if pr and math.hypot(pr[0] - cand["u"], pr[1] - cand["v"]) <= BLIND_MAX_REPROJ_PX * 4:
                good.append(j)
        if len(good) < BLIND_MIN_IMAGES:
            continue
        P = triangulate([candidates[j]["ray"] for j in good])
        if P is None:
            continue
        for j in members:
            used[j] = True
        targets.append({"position": P, "members": good, "score": float(sum(candidates[j]["value"] for j in good))})

    # A lone target: no other accepted target within the isolation radius
    # (repeated structures that survive per-photo checks cluster together).
    keep = []
    for t in targets:
        crowd = [o for o in targets if o is not t and np.linalg.norm(o["position"][:2] - t["position"][:2]) < BLIND_ISOLATION_M]
        if not crowd:
            keep.append(t)

    # Refine every kept target in the photos that see it best, one photo at a
    # time (each photo decoded once for all targets it contains).
    per_shot: Dict[str, List[Tuple[int, Tuple[float, float, float], float]]] = {}
    for ti, t in enumerate(keep):
        preds = []
        for shot_id, shot in shots.items():
            camera = cameras.get(shot.get("camera"))
            if not isinstance(camera, dict):
                continue
            pr = project(t["position"], shot, camera)
            if not pr:
                continue
            w, h = image_size(shot, camera)
            if not (0.02 * w < pr[0] < 0.98 * w and 0.02 * h < pr[1] < 0.98 * h):
                continue
            preds.append((math.hypot((pr[0] - w / 2) / w, (pr[1] - h / 2) / h), str(shot_id), pr))
        preds.sort(key=lambda item: item[0])
        tried = preds[: per_target_limit + 4]
        t["tried"] = len(tried)
        for rank, (_, shot_id, pr) in enumerate(tried):
            per_shot.setdefault(shot_id, []).append((ti, pr, rank))

    def refine(item):
        shot_id, wanted = item
        name, path = image_file(shot_id)
        camera = cameras.get(shots[shot_id].get("camera"))
        if not path or not isinstance(camera, dict):
            return []
        from PIL import Image, ImageOps

        with Image.open(path) as src:
            img = ImageOps.exif_transpose(src).convert("RGB")
            img.load()
        out = []
        for ti, pr, rank in wanted:
            gsd = gsd_at(pr[2], camera) or 0.02
            det = detect_target(path, pr[0], pr[1], max(12.0, 0.3 / gsd), gsd, image=img)
            if det:
                out.append((ti, rank, name, det, math.hypot(det["u"] - pr[0], det["v"] - pr[1])))
        return out

    found: Dict[int, List[Tuple[int, str, Dict[str, float], float]]] = {}
    with ThreadPoolExecutor(max_workers=max(1, int(max_workers))) as pool:
        for rows in pool.map(refine, list(per_shot.items())):
            for ti, rank, name, det, off in rows:
                found.setdefault(ti, []).append((rank, name, det, off))

    results = []
    for ti, t in enumerate(keep):
        all_rows = sorted(found.get(ti, []), key=lambda r: r[0])
        found_ratio = len(all_rows) / float(max(1, t.get("tried", 0)))
        rows = all_rows[:per_target_limit]
        if len(rows) < BLIND_MIN_IMAGES or found_ratio < BLIND_MIN_FOUND_RATIO:
            continue
        mean_off = float(np.mean([r[3] for r in rows]))
        # A real target is a sharp corner exactly where the other photos put
        # it; anything that only roughly lines up is texture.
        if mean_off > BLIND_MAX_REPROJ_PX:
            continue
        P = t["position"]
        results.append({
            "position": [float(P[0]), float(P[1]), float(P[2])],
            "observations": [{"image_name": r[1], "pixel_x": round(r[2]["u"], 2), "pixel_y": round(r[2]["v"], 2)} for r in rows],
            "images": len(rows),
            "mean_offset_px": round(mean_off, 2),
            "found_ratio": round(found_ratio, 2),
            "score": round(t["score"], 1),
        })
    results.sort(key=lambda r: (-r["position"][1], r["position"][0]))
    return results
