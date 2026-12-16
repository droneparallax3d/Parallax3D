# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Thumbnails for the Results / Outputs screen.

Each card shows a picture of the product it stands for, rendered from that
product's real data (never from another product):

  dense    the dense point cloud preview (real points, real colours)
  mesh     the 3D mesh geometry, shaded, with its triangle edges
  texture  the textured 3D model: the mesh with its own photo textures
  images   a stack of the project's own photographs
  contours the contour lines, coloured by their elevation

DSM, DTM and the orthomosaic already have real previews of their own
(dsm_preview.png, dtm_preview.png, ortho_preview.png); those are used as they are.

All views use one fixed oblique camera so the cards look alike. Thumbnails are
written next to the other previews (parallax3d_preview/result_<kind>.png) and
are only re-rendered when their source changed. Rendering runs in a background
thread: asking for status never waits for it.
"""
from __future__ import annotations

import glob
import json
import math
import os
import threading
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFilter

KINDS = ("images", "dense", "mesh", "texture", "contours")
OUT_W, OUT_H = 960, 540
SS = 1.5                      # render at 1.5x, then scale down: smooth edges
BG = (243, 246, 251)
AZIMUTH_DEG = 28.0            # looking from the south-south-west...
ELEVATION_DEG = 42.0          # ...down at 42 degrees
MAX_POINTS = 2_500_000

_lock = threading.Lock()
_running: Dict[str, str] = {}      # root -> "running"
_errors: Dict[str, Dict[str, str]] = {}


def _rel(kind: str) -> str:
    return "result_%s.png" % kind


def _preview_dir(root: str) -> str:
    return os.path.join(root, "parallax3d_preview")


# ------------------------------------------------------------------ sources

def _sources(root: str) -> Dict[str, List[str]]:
    """Files each thumbnail is rendered from (any of them changing re-renders)."""
    pv = _preview_dir(root)
    dense = [p for p in (os.path.join(pv, "dense_preview.ply"), os.path.join(pv, "sparse_preview.ply")) if os.path.isfile(p)][:1]
    glb = [os.path.join(pv, "textured_model_preview.glb")] if os.path.isfile(os.path.join(pv, "textured_model_preview.glb")) else []
    mesh_ply = os.path.join(root, "odm_meshing", "odm_mesh.ply")
    mesh = glb or ([mesh_ply] if os.path.isfile(mesh_ply) else [])
    contours = [p for p in glob.glob(os.path.join(root, "odm_contours*.geojson"))][:1]
    imgs = _image_files(root)
    images = [imgs[0], imgs[len(imgs) // 2], imgs[-1]] if len(imgs) >= 3 else imgs
    return {"dense": dense, "mesh": mesh, "texture": glb, "contours": contours, "images": images}


def _image_files(root: str) -> List[str]:
    folder = os.path.join(root, "images")
    if not os.path.isdir(folder):
        return []
    return sorted(
        os.path.join(folder, n) for n in os.listdir(folder)
        if os.path.splitext(n)[1].lower() in (".jpg", ".jpeg", ".png", ".tif", ".tiff")
    )


def _fresh(out: str, sources: List[str]) -> bool:
    if not os.path.isfile(out) or not sources:
        return False
    stamp = os.path.getmtime(out)
    return all(os.path.getmtime(s) <= stamp for s in sources)


def status(root: str, start: bool = True) -> Dict[str, Any]:
    """Which thumbnails are ready; starts rendering the missing ones."""
    pv = _preview_dir(root)
    sources = _sources(root)
    result: Dict[str, Any] = {}
    pending = False
    for kind in KINDS:
        out = os.path.join(pv, _rel(kind))
        has_source = bool(sources[kind])
        ready = has_source and _fresh(out, sources[kind])
        if has_source and not ready:
            pending = True
        result[kind] = {
            "ready": ready,
            "available": has_source,
            "rel": _rel(kind),
            "v": int(os.path.getmtime(out)) if ready else None,
            "error": (_errors.get(root) or {}).get(kind),
        }
    if pending and start:
        _start(root)
    with _lock:
        running = root in _running
    return {"thumbs": result, "pending": pending, "running": running}


def _start(root: str) -> None:
    with _lock:
        if root in _running:
            return
        _running[root] = "running"
    threading.Thread(target=_worker, args=(root,), daemon=True).start()


def _worker(root: str) -> None:
    try:
        render_all(root)
    finally:
        with _lock:
            _running.pop(root, None)


def render_all(root: str) -> None:
    pv = _preview_dir(root)
    os.makedirs(pv, exist_ok=True)
    sources = _sources(root)
    errors: Dict[str, str] = {}
    _errors[root] = errors
    scene_cache: Dict[str, Any] = {}
    order = ("images", "dense", "mesh", "texture", "contours")
    for kind in order:
        src = sources[kind]
        out = os.path.join(pv, _rel(kind))
        if not src or _fresh(out, src):
            continue
        try:
            if kind == "images":
                img = render_images(src)
            elif kind == "dense":
                img = render_dense(src[0])
            elif kind in ("mesh", "texture"):
                if "model" not in scene_cache:
                    scene_cache["model"] = _load_model(src[0])
                img = render_model(scene_cache["model"], textured=(kind == "texture"))
            else:
                img = render_contours(src[0])
            tmp = out + ".tmp.png"
            img.save(tmp, "PNG", optimize=False)
            os.replace(tmp, out)
        except Exception as exc:  # a failed thumbnail must never break the screen
            errors[kind] = "%s: %s" % (type(exc).__name__, exc)


# ------------------------------------------------------------------- camera

def _basis() -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    az, el = math.radians(AZIMUTH_DEG), math.radians(ELEVATION_DEG)
    d = np.array([math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), -math.sin(el)])  # viewing direction
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(d, up)
    right /= np.linalg.norm(right)
    up_s = np.cross(right, d)
    return right, up_s, d


class _View:
    """Orthographic oblique camera fitted to a set of points."""

    def __init__(self, pts: np.ndarray, width: int, height: int, margin: float = 0.04):
        right, up_s, d = _basis()
        self.R = np.stack([right, up_s, d])           # rows: screen x, screen y(up), depth
        centre = np.median(pts, axis=0)
        q = (pts - centre) @ self.R.T
        lo = np.percentile(q[:, :2], 0.3, axis=0)
        hi = np.percentile(q[:, :2], 99.7, axis=0)
        span = np.maximum(hi - lo, 1e-6)
        avail_w, avail_h = width * (1 - 2 * margin), height * (1 - 2 * margin)
        self.scale = min(avail_w / span[0], avail_h / span[1])
        mid = (lo + hi) / 2.0
        self.centre, self.mid = centre, mid
        self.w, self.h = width, height

    def project(self, pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        q = (pts - self.centre) @ self.R.T
        x = (q[:, 0] - self.mid[0]) * self.scale + self.w / 2.0
        y = self.h / 2.0 - (q[:, 1] - self.mid[1]) * self.scale
        return x, y, q[:, 2]


def _canvas(width: int, height: int) -> np.ndarray:
    # soft vertical gradient so the picture does not sit on a flat block
    top, bottom = np.array([249, 251, 254], float), np.array([232, 238, 247], float)
    t = np.linspace(0, 1, height)[:, None, None]
    img = top * (1 - t) + bottom * t
    return np.repeat(img, width, axis=1).astype(np.uint8)


def _finish(canvas: np.ndarray) -> Image.Image:
    img = Image.fromarray(canvas, "RGB").resize((OUT_W, OUT_H), Image.Resampling.LANCZOS)
    return img


def _splat(canvas: np.ndarray, x: np.ndarray, y: np.ndarray, depth: np.ndarray,
           colors: np.ndarray, size: int = 2) -> None:
    """Painter's algorithm: far to near, so the nearest surface wins."""
    h, w = canvas.shape[:2]
    order = np.argsort(-depth, kind="stable")
    xi = np.round(x[order]).astype(np.int64)
    yi = np.round(y[order]).astype(np.int64)
    cols = colors[order]
    for dy in range(size):
        for dx in range(size):
            px, py = xi + dx - size // 2, yi + dy - size // 2
            ok = (px >= 0) & (px < w) & (py >= 0) & (py < h)
            canvas[py[ok], px[ok]] = cols[ok]


# -------------------------------------------------------------- point cloud

def _read_ply_points(path: str) -> Tuple[np.ndarray, np.ndarray]:
    with open(path, "rb") as fh:
        header = b""
        while b"end_header" not in header:
            line = fh.readline()
            if not line:
                raise ValueError("PLY header not found")
            header += line
        offset = fh.tell()
    text = header.decode("ascii", "replace")
    if "binary_little_endian" not in text:
        raise ValueError("only binary little-endian PLY is supported")
    count = 0
    props: List[Tuple[str, str]] = []
    in_vertex = False
    types = {"float": "<f4", "float32": "<f4", "double": "<f8", "uchar": "u1", "uint8": "u1", "char": "i1",
             "int": "<i4", "uint": "<u4", "short": "<i2", "ushort": "<u2"}
    for line in text.splitlines():
        parts = line.split()
        if parts[:2] == ["element", "vertex"]:
            count, in_vertex = int(parts[2]), True
        elif parts[:1] == ["element"]:
            in_vertex = False
        elif in_vertex and parts[:1] == ["property"] and len(parts) == 3:
            props.append((parts[2], types[parts[1]]))
    dtype = np.dtype(props)
    data = np.memmap(path, dtype=dtype, mode="r", offset=offset, shape=(count,))
    if count > MAX_POINTS:
        idx = np.sort(np.random.default_rng(7).choice(count, MAX_POINTS, replace=False))
        data = data[idx]
    pts = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)
    if "red" in data.dtype.names:
        cols = np.stack([data["red"], data["green"], data["blue"]], axis=1).astype(np.uint8)
    else:
        z = pts[:, 2]
        t = (z - z.min()) / max(np.ptp(z), 1e-6)
        cols = (np.stack([t, 0.6 * (1 - t), 1 - t], axis=1) * 255).astype(np.uint8)
    return pts, cols


def _tone(colors: np.ndarray) -> np.ndarray:
    """Display-only tone: stretch the 1st..99th percentile so a dull cloud is
    not shown grey. The files themselves keep their original colours."""
    c = colors.astype(np.float32)
    lo, hi = np.percentile(c, 1), np.percentile(c, 99)
    c = np.clip((c - lo) / max(hi - lo, 1.0), 0, 1) ** 0.9
    return (c * 255).astype(np.uint8)


def render_dense(path: str) -> Image.Image:
    pts, cols = _read_ply_points(path)
    w, h = int(OUT_W * SS), int(OUT_H * SS)
    view = _View(pts, w, h)
    x, y, depth = view.project(pts)
    canvas = _canvas(w, h)
    _splat(canvas, x, y, depth, _tone(cols), size=2)
    return _finish(canvas)


# --------------------------------------------------------------- 3D model

def _load_model(path: str) -> Dict[str, Any]:
    """Faces of the model with their texture colour, as plain arrays."""
    import trimesh

    loaded = trimesh.load(path, force="scene") if path.lower().endswith((".glb", ".gltf")) else trimesh.load(path)
    if isinstance(loaded, trimesh.Scene):
        meshes = [g for g in loaded.dump(concatenate=False) if hasattr(g, "faces") and len(g.faces)]
    else:
        meshes = [loaded]
    centroids, normals, areas, colors, tris = [], [], [], [], []
    for mesh in meshes:
        v, f = np.asarray(mesh.vertices, float), np.asarray(mesh.faces)
        tri = v[f]                                    # (n,3,3)
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        a = np.linalg.norm(n, axis=1)
        n = n / np.maximum(a[:, None], 1e-12)
        col = np.full((len(f), 3), 185, np.uint8)
        visual = getattr(mesh, "visual", None)
        uv = getattr(visual, "uv", None)
        material = getattr(visual, "material", None)
        tex = getattr(material, "baseColorTexture", None) or getattr(material, "image", None)
        if uv is not None and tex is not None:
            img = np.asarray(tex.convert("RGB"))
            uvf = np.asarray(uv)[f].mean(axis=1)
            th, tw = img.shape[:2]
            px = np.clip((uvf[:, 0] % 1.0) * (tw - 1), 0, tw - 1).astype(np.int64)
            py = np.clip((1.0 - (uvf[:, 1] % 1.0)) * (th - 1), 0, th - 1).astype(np.int64)
            col = img[py, px]
        elif visual is not None and getattr(visual, "kind", None) == "vertex":
            vc = np.asarray(visual.vertex_colors)[:, :3]
            col = vc[f].mean(axis=1).astype(np.uint8)
        centroids.append(tri.mean(axis=1))
        normals.append(n)
        areas.append(a / 2.0)
        colors.append(col)
        tris.append(tri)
    if not centroids:
        raise ValueError("model has no faces")
    return {
        "centroids": np.concatenate(centroids), "normals": np.concatenate(normals),
        "areas": np.concatenate(areas), "colors": np.concatenate(colors), "tris": np.concatenate(tris),
    }


def render_model(model: Dict[str, Any], textured: bool) -> Image.Image:
    c, n, colors = model["centroids"], model["normals"], model["colors"]
    w, h = int(OUT_W * SS), int(OUT_H * SS)
    view = _View(c, w, h)
    x, y, depth = view.project(c)
    # Light from the upper left of the camera, so roofs and walls read as shapes.
    light = np.array([-0.45, -0.25, 0.86])
    light /= np.linalg.norm(light)
    n = np.where((n @ view.R[2])[:, None] > 0, -n, n)          # face the camera
    shade = np.clip(n @ (view.R.T @ np.array([-0.4, 0.5, -0.77])), 0, 1)
    canvas = _canvas(w, h)
    if textured:
        col = np.clip(colors.astype(np.float32) * (0.80 + 0.30 * shade[:, None]), 0, 255).astype(np.uint8)
        col = _tone(col)
    else:
        g = (92 + 130 * shade).astype(np.float32)
        col = np.stack([g * 0.97, g, g * 1.04], axis=1).clip(0, 255).astype(np.uint8)
    pixel = max(1, int(round(math.sqrt(max(np.median(model["areas"]), 1e-9)) * view.scale)))
    _splat(canvas, x, y, depth, col, size=max(2, pixel + 1))
    img = Image.fromarray(canvas, "RGB")
    if not textured:
        img = _wireframe(img, model, view, depth)
    return img.resize((OUT_W, OUT_H), Image.Resampling.LANCZOS)


def _wireframe(img: Image.Image, model: Dict[str, Any], view: _View, depth: np.ndarray) -> Image.Image:
    """Triangle edges of a sample of the mesh, so the surface reads as a mesh."""
    tris = model["tris"]
    total = len(tris)
    keep = min(total, 90_000)
    idx = np.sort(np.random.default_rng(3).choice(total, keep, replace=False)) if total > keep else np.arange(total)
    pts = tris[idx].reshape(-1, 3)
    x, y, _ = view.project(pts)
    xy = np.stack([x, y], axis=1).reshape(-1, 3, 2)
    # keep only the near-facing half of the sample (hidden edges would show through)
    centre_depth = depth[idx]
    near = centre_depth <= np.percentile(centre_depth, 62)
    layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    for tri in xy[near]:
        draw.line([tuple(tri[0]), tuple(tri[1]), tuple(tri[2]), tuple(tri[0])], fill=(40, 52, 70, 110), width=1)
    return Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB")


# ------------------------------------------------------------------ images

def render_images(paths: List[str]) -> Image.Image:
    """The project's own photographs, fanned out like a stack of prints."""
    canvas = Image.fromarray(_canvas(OUT_W, OUT_H), "RGB").convert("RGBA")
    angles = [-9, 0, 8] if len(paths) >= 3 else [0]
    offsets = [(-190, 22), (0, -6), (190, 24)] if len(paths) >= 3 else [(0, 0)]
    for path, angle, (ox, oy) in zip(paths, angles, offsets):
        with Image.open(path) as src:
            src.draft("RGB", (900, 700))
            photo = src.convert("RGB")
        photo.thumbnail((520, 390), Image.Resampling.LANCZOS)
        framed = Image.new("RGBA", (photo.width + 16, photo.height + 16), (255, 255, 255, 255))
        framed.paste(photo, (8, 8))
        shadow = Image.new("RGBA", (framed.width + 40, framed.height + 40), (0, 0, 0, 0))
        ImageDraw.Draw(shadow).rectangle((20, 24, framed.width + 20, framed.height + 24), fill=(20, 40, 70, 90))
        shadow = shadow.filter(ImageFilter.GaussianBlur(9))
        shadow.alpha_composite(framed, (20, 14))
        rotated = shadow.rotate(angle, resample=Image.Resampling.BICUBIC, expand=True)
        cx, cy = OUT_W // 2 + ox, OUT_H // 2 + oy
        canvas.alpha_composite(rotated, (cx - rotated.width // 2, cy - rotated.height // 2))
    return canvas.convert("RGB")


# ---------------------------------------------------------------- contours

_ELEV_KEYS = ("elev", "elevation", "height", "z", "level", "value")


def _elevation_colour(t: float) -> Tuple[int, int, int]:
    stops = [(0.0, (49, 54, 149)), (0.25, (69, 117, 180)), (0.5, (254, 224, 144)), (0.75, (244, 109, 67)), (1.0, (165, 0, 38))]
    t = min(1.0, max(0.0, t))
    for (a, ca), (b, cb) in zip(stops[:-1], stops[1:]):
        if a <= t <= b:
            f = (t - a) / (b - a) if b > a else 0.0
            return tuple(int(round(ca[i] + (cb[i] - ca[i]) * f)) for i in range(3))
    return stops[-1][1]


def render_contours(path: str) -> Image.Image:
    with open(path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    lines: List[Tuple[float, np.ndarray]] = []
    for feature in data.get("features", []):
        props = {str(k).lower(): v for k, v in (feature.get("properties") or {}).items()}
        elev = next((float(props[k]) for k in _ELEV_KEYS if k in props and isinstance(props[k], (int, float))), None)
        geom = feature.get("geometry") or {}
        coords = geom.get("coordinates") or []
        parts = [coords] if geom.get("type") == "LineString" else coords if geom.get("type") == "MultiLineString" else []
        for part in parts:
            if len(part) >= 2:
                lines.append((elev if elev is not None else 0.0, np.asarray(part, float)[:, :2]))
    if not lines:
        raise ValueError("no contour lines")
    allxy = np.concatenate([l[1] for l in lines])
    lo, hi = allxy.min(axis=0), allxy.max(axis=0)
    span = np.maximum(hi - lo, 1e-9)
    w, h = int(OUT_W * SS), int(OUT_H * SS)
    margin = 0.05
    scale = min(w * (1 - 2 * margin) / span[0], h * (1 - 2 * margin) / span[1])
    off = np.array([(w - span[0] * scale) / 2.0, (h - span[1] * scale) / 2.0])
    elevs = np.array([e for e, _ in lines])
    e0, e1 = float(elevs.min()), float(elevs.max())
    img = Image.fromarray(_canvas(w, h), "RGB")
    draw = ImageDraw.Draw(img)
    for elev, xy in sorted(lines, key=lambda l: l[0]):
        px = (xy[:, 0] - lo[0]) * scale + off[0]
        py = h - ((xy[:, 1] - lo[1]) * scale + off[1])
        t = (elev - e0) / (e1 - e0) if e1 > e0 else 0.5
        draw.line(list(zip(px.tolist(), py.tolist())), fill=_elevation_colour(t), width=2)
    return img.resize((OUT_W, OUT_H), Image.Resampling.LANCZOS)
