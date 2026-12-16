# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Read-only data for the Process 3D viewer (cameras, tie points, dense cloud, mesh, photos).

Nothing here recomputes or reprocesses: every value is parsed from files a run has already
written into <project>/<dataset>. Heavy derived data (decimated dense buffer, photo
thumbnails, the tie-point track index) is built once on first request and cached on disk
or in memory, keyed by the source files' size and modification time.

Viewer frame (all positions returned):  viewer = map(x, y, z) - [ref_x, ref_y, ground]
  ref, ground   native/frame.json  ("ref" and "ground"; the run's own local origin)

Files read (native engine run, <dataset>/native):
  sfm.json            cameras (K, dist, R world->camera, C map coords, w, h), names,
                      gps_residuals (C minus GPS), gps_inliers, full_size, sfm_size,
                      work_epsg, gcp residuals/observations
  frame.json          ref, ground
  sparse.npz          tie points: xyz (map coords), rgb, obs (track length)
  sfm/sparse/0/images.bin, points3D.bin
                      COLMAP model in its own (not georeferenced) frame: used ONLY for
                      tracks (which photo sees which point, and where in the photo). Its
                      rows are matched to sparse.npz rows through the similarity that maps
                      the model's camera centres onto sfm.json's (checked: residual and
                      point distances must be ~0, track lengths must agree)
  sfm/database.db     keypoints / matches per photo (via api.camera_info)
  dense_cloud.npz     dense points: xyz (float32, relative to "origin"), origin, rgb
  state.json          stages done
  ../parallax3d_preview/textured_model_preview.glb
                      browser copy of the textured mesh, in the OBJ frame
                      (map coords minus odm_texturing/offset.txt)
  ../gcp_list.txt     surveyed GCP positions (projection header converted with pyproj)
"""

from __future__ import annotations

import json
import math
import os
from opendm import layout_paths as _layout_paths
import struct
import threading
import zipfile

from opendm import project_images
from typing import Any, Dict, List, Optional, Tuple

DENSE_BUDGET_DEFAULT = 1_500_000
DENSE_BUDGET_MAX = 6_000_000
TIE_BUDGET_DEFAULT = 200_000
THUMB_WIDTHS = (160, 320, 640)

_LOCK = threading.Lock()
_MEM: Dict[str, Tuple[Any, Any]] = {}


class ViewerError(Exception):
    """Not available (stage not done, unknown photo, ...) -> HTTP 404."""


# ---------------------------------------------------------------- helpers

def _root(project_path: str, dataset_name: str) -> str:
    return os.path.join(project_path.strip(), dataset_name.strip())


def _sig(*paths: str) -> Tuple:
    out = []
    for p in paths:
        try:
            st = os.stat(p)
            out.append((p, st.st_size, int(st.st_mtime)))
        except OSError:
            out.append((p, None, None))
    return tuple(out)


def _memo(key: str, sig: Tuple, build):
    with _LOCK:
        hit = _MEM.get(key)
        if hit and hit[0] == sig:
            return hit[1]
    value = build()
    with _LOCK:
        _MEM[key] = (sig, value)
    return value


def _read_json(path: str) -> Optional[Any]:
    try:
        with open(path, "rb") as fh:
            return json.loads(fh.read())
    except (OSError, ValueError):
        return None


def _sfm(root: str) -> Optional[dict]:
    p = _layout_paths.path(root, "native", "sfm.json")
    return _memo("sfm|" + p, _sig(p), lambda: _read_json(p))


def _offset(root: str) -> Optional[List[float]]:
    fr = _read_json(_layout_paths.path(root, "native", "frame.json"))
    if not isinstance(fr, dict) or not fr.get("ref"):
        return None
    ref = [float(v) for v in fr["ref"][:3]]
    ground = fr.get("ground")
    return [ref[0], ref[1], float(ground) if ground is not None else ref[2]]


def _done(root: str) -> List[str]:
    st = _read_json(_layout_paths.path(root, "native", "state.json"))
    return list((st or {}).get("done") or [])


def _npy_shape(npz_path: str, member: str) -> Optional[Tuple[int, ...]]:
    """Array shape inside an .npz without loading the data."""
    import numpy as np

    try:
        with zipfile.ZipFile(npz_path) as z:
            with z.open(member + ".npy") as f:
                version = np.lib.format.read_magic(f)
                if version == (1, 0):
                    shape, _, _ = np.lib.format.read_array_header_1_0(f)
                else:
                    shape, _, _ = np.lib.format.read_array_header_2_0(f)
                return tuple(shape)
    except (OSError, KeyError, ValueError, zipfile.BadZipFile):
        return None


def _glb_faces(path: str) -> Optional[int]:
    try:
        with open(path, "rb") as f:
            head = f.read(20)
            length = struct.unpack("<I", head[12:16])[0]
            js = json.loads(f.read(length))
        return sum(int(a["count"]) for a in js.get("accessors", []) if a.get("type") == "SCALAR") // 3
    except (OSError, ValueError, KeyError, struct.error):
        return None


def _ply_faces(path: str) -> Optional[int]:
    try:
        with open(path, "rb") as f:
            head = f.read(2048).split(b"end_header")[0].decode("ascii", "replace")
        for line in head.splitlines():
            parts = line.split()
            if len(parts) == 3 and parts[0] == "element" and parts[1] == "face":
                return int(parts[2])
    except OSError:
        pass
    return None


def _crs_name(epsg: Optional[int]) -> Optional[str]:
    if not epsg:
        return None
    try:
        from pyproj import CRS

        return CRS.from_epsg(int(epsg)).name
    except Exception:
        return None


def _mesh_paths(root: str) -> Dict[str, Optional[str]]:
    glb = _layout_paths.path(root, "parallax3d_preview", "textured_model_preview.glb")
    ply = _layout_paths.path(root, "odm_meshing", "odm_mesh.ply")
    off = None
    for p in (_layout_paths.path(root, "odm_texturing", "offset.txt"), _layout_paths.path(root, "odm_georeferencing", "coords.txt")):
        if os.path.isfile(p):
            off = p
            break
    return {"glb": glb if os.path.isfile(glb) else None, "ply": ply if os.path.isfile(ply) else None, "offset": off}


def _mesh_origin(path: Optional[str]) -> Optional[List[float]]:
    """Map-coordinate origin of the OBJ / preview frame (offset.txt: 'x y z'; coords.txt: header + 'x y')."""
    if not path:
        return None
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                parts = line.split()
                nums = []
                for t in parts:
                    try:
                        nums.append(float(t))
                    except ValueError:
                        nums = []
                        break
                if len(nums) >= 2:
                    return [nums[0], nums[1], nums[2] if len(nums) > 2 else 0.0]
    except OSError:
        pass
    return None


# ---------------------------------------------------------------- manifest

def manifest(project_path: str, dataset_name: str) -> Dict[str, Any]:
    import numpy as np

    root = _root(project_path, dataset_name)
    native = _layout_paths.path(root, "native")
    sfm = _sfm(root) or {}
    off = _offset(root)
    done = _done(root)
    cams = sfm.get("cams") or {}
    sparse = os.path.join(native, "sparse.npz")
    dense = os.path.join(native, "dense_cloud.npz")
    mesh = _mesh_paths(root)
    tracks_files = all(os.path.isfile(os.path.join(native, "sfm", "sparse", "0", f)) for f in ("images.bin", "points3D.bin"))
    gcp_res = ((sfm.get("gcp") or {}).get("residuals") or []) if isinstance(sfm.get("gcp"), dict) else []
    names = sfm.get("names") or []

    counts: Dict[str, Any] = {}
    if cams:
        counts["cameras"] = len(cams)
    tie_shape = _npy_shape(sparse, "xyz") if os.path.isfile(sparse) else None
    if tie_shape:
        counts["tie_points"] = int(tie_shape[0])
    dense_ok = os.path.isfile(dense) and "fuse" in done
    if dense_ok:
        sh = _npy_shape(dense, "xyz")
        if sh:
            counts["dense_points"] = int(sh[0])
    mesh_ok = bool(mesh["glb"]) and "mesh" in done
    if mesh_ok:
        tri = _glb_faces(mesh["glb"])
        if tri:
            counts["triangles"] = tri
    if gcp_res:
        counts["gcps"] = len(gcp_res)

    area = None
    surf = os.path.join(native, "surface.npz")
    if os.path.isfile(surf) and "dem" in done:
        try:
            with np.load(surf) as d:
                area = float(d["footprint"].sum()) * float(d["res"]) ** 2 / 1e6
        except Exception:
            area = None

    epsg = sfm.get("work_epsg")
    out = {
        "ok": True,
        "epsg": int(epsg) if epsg else None,
        "crs_name": _crs_name(epsg),
        "ref": off,
        "num_photos": len(names) or None,
        "stages_done": done,
        "stages_available": {
            "cameras": bool(cams) and off is not None,
            "tie_points": bool(tie_shape) and off is not None,
            "tracks": bool(tie_shape) and tracks_files and off is not None,
            "gcps": bool(gcp_res),
            "dense": dense_ok and off is not None,
            "mesh": mesh_ok and off is not None and mesh["offset"] is not None,
            "thumbs": os.path.isdir(os.path.join(native, "sfm", "images")) or bool(project_images.find(root)),
            "point_groups": False,   # no classification output in this engine
            "objects": False,        # no object output in this engine
        },
        "counts": counts,
        "area_km2": area,
        "unsolved": sorted(set(names) - set(cams)) if names and cams else [],
    }
    if mesh_ok and off is not None and mesh["offset"]:
        o = _mesh_origin(mesh["offset"])
        if o:
            out["mesh_shift"] = [o[0] - off[0], o[1] - off[1], o[2] - off[2]]
    return {k: v for k, v in out.items() if v is not None}


# ---------------------------------------------------------------- cameras

def cameras(project_path: str, dataset_name: str) -> Dict[str, Any]:
    root = _root(project_path, dataset_name)
    sfm = _sfm(root)
    off = _offset(root)
    if not sfm or not sfm.get("cams") or off is None:
        raise ViewerError("No camera solution for this project yet.")
    res = sfm.get("gps_residuals") or {}
    inl = set(sfm.get("gps_inliers") or [])
    has_inl = bool(sfm.get("gps_inliers"))
    full = sfm.get("full_size") or {}
    out = []
    for name in sfm.get("names") or sorted(sfm["cams"]):
        c = sfm["cams"].get(name)
        if not c:
            continue
        C = [float(v) for v in c["C"][:3]]
        cam = {
            "name": name,
            "K": c["K"], "R": c["R"],
            "C_local": [C[i] - off[i] for i in range(3)],
            "w": int(c["w"]), "h": int(c["h"]),
        }
        if name in full:
            cam["full_size"] = [int(v) for v in full[name]]
        r = res.get(name)
        if r and len(r) >= 3:
            cam["residual"] = [float(v) for v in r[:3]]
            cam["residual_mag"] = math.sqrt(sum(float(v) ** 2 for v in r[:3]))
            cam["gps_local"] = [C[i] - float(r[i]) - off[i] for i in range(3)]
        if has_inl and "residual" in cam:
            cam["inlier"] = name in inl
        out.append(cam)
    unsolved = sorted(set(sfm.get("names") or []) - set(sfm["cams"]))
    return {"ok": True, "cameras": out, "unsolved": unsolved, "gps_rms_xy": sfm.get("gps_rms_xy")}


# ---------------------------------------------------------------- binary point buffers

def _pack(xyz, rgb, idx=None) -> bytes:
    """[u32 n][u32 flags: 1 = has index][f32 x,y,z * n][u8 r,g,b * n][pad to 4][u32 index * n]"""
    import numpy as np

    n = int(len(xyz))
    parts = [struct.pack("<II", n, 1 if idx is not None else 0),
             np.ascontiguousarray(xyz, dtype="<f4").tobytes(),
             np.ascontiguousarray(rgb, dtype=np.uint8).tobytes()]
    pad = (-(3 * n)) % 4
    parts.append(b"\0" * pad)
    if idx is not None:
        parts.append(np.ascontiguousarray(idx, dtype="<u4").tobytes())
    return b"".join(parts)


def tiepoints(project_path: str, dataset_name: str, budget: Optional[int] = None) -> bytes:
    import numpy as np

    root = _root(project_path, dataset_name)
    p = _layout_paths.path(root, "native", "sparse.npz")
    off = _offset(root)
    if not os.path.isfile(p) or off is None:
        raise ViewerError("No tie points for this project yet.")
    budget = max(1000, int(budget or TIE_BUDGET_DEFAULT))

    def build():
        with np.load(p) as d:
            xyz = d["xyz"].astype(np.float64) - np.array(off)
            rgb = d["rgb"].astype(np.uint8)
        z = xyz[:, 2]
        q1, q99 = np.percentile(z, [1, 99])
        span = max(q99 - q1, 1e-6)
        keep = np.nonzero((z >= q1 - 0.5 * span) & (z <= q99 + 0.5 * span))[0]   # stray points far above / below the scene
        return xyz, rgb, keep

    xyz, rgb, keep = _memo("tie|" + p, _sig(p, _layout_paths.path(root, "native", "frame.json")), build)
    if len(keep) > budget:
        keep = keep[:: int(math.ceil(len(keep) / budget))]
    return _pack(xyz[keep], rgb[keep], keep)


def _cache_dir(root: str) -> str:
    d = _layout_paths.path(root, "parallax3d_preview", "viewer_cache")
    os.makedirs(d, exist_ok=True)
    return d


def dense(project_path: str, dataset_name: str, budget: Optional[int] = None) -> str:
    """Path of the cached decimated dense buffer (built on the first request)."""
    import numpy as np

    root = _root(project_path, dataset_name)
    p = _layout_paths.path(root, "native", "dense_cloud.npz")
    off = _offset(root)
    if not os.path.isfile(p) or "fuse" not in _done(root) or off is None:
        raise ViewerError("No dense point cloud for this project yet.")
    budget = min(DENSE_BUDGET_MAX, max(10_000, int(budget or DENSE_BUDGET_DEFAULT)))
    st = os.stat(p)
    out = os.path.join(_cache_dir(root), "dense_%d_%d_%d.bin" % (budget, st.st_size, int(st.st_mtime)))
    if os.path.isfile(out):
        return out
    with _LOCK:
        if os.path.isfile(out):
            return out
        with np.load(p) as d:
            n = d["xyz"].shape[0]
            step = max(1, int(math.ceil(n / budget)))
            xyz = d["xyz"][::step].astype(np.float64) + (np.asarray(d["origin"], float) - np.array(off))
            rgb = d["rgb"][::step]
        tmp = out + ".tmp"
        with open(tmp, "wb") as fh:
            fh.write(_pack(xyz, rgb))
        os.replace(tmp, out)
        for f in os.listdir(os.path.dirname(out)):          # older builds of this cloud
            if f.startswith("dense_") and f.endswith(".bin") and os.path.join(os.path.dirname(out), f) != out:
                try:
                    os.remove(os.path.join(os.path.dirname(out), f))
                except OSError:
                    pass
    return out


def mesh(project_path: str, dataset_name: str) -> str:
    root = _root(project_path, dataset_name)
    m = _mesh_paths(root)
    if not m["glb"] or "mesh" not in _done(root):
        raise ViewerError("No mesh for this project yet.")
    return m["glb"]


# ---------------------------------------------------------------- photos

def _safe_name(root: str, name: str) -> str:
    sfm = _sfm(root) or {}
    names = set(sfm.get("names") or []) | set((sfm.get("cams") or {}).keys())
    base = os.path.basename(str(name).replace("\\", "/"))
    if base in names:
        return base
    low = {n.lower(): n for n in names}
    if base.lower() in low:
        return low[base.lower()]
    raise ViewerError("Unknown photo '%s'." % name)


def thumb(project_path: str, dataset_name: str, name: str, width: int = 320) -> str:
    """Path of a cached JPEG thumbnail. Read from the run's working copy (or the photo); never writes the photo."""
    import cv2
    import numpy as np

    root = _root(project_path, dataset_name)
    name = _safe_name(root, name)
    width = min(THUMB_WIDTHS, key=lambda w: abs(w - int(width or 320)))
    src = None
    for p in (_layout_paths.path(root, "native", "sfm", "images", name), os.path.join(project_images.images_dir(root), name)):
        if os.path.isfile(p):
            src = p
            break
    if not src:
        raise ViewerError("Photo file not found for '%s'." % name)
    st = os.stat(src)
    d = os.path.join(_cache_dir(root), "thumbs_%d" % width)
    os.makedirs(d, exist_ok=True)
    out = os.path.join(d, "%s_%d_%d.jpg" % (os.path.splitext(name)[0], st.st_size, int(st.st_mtime)))
    if os.path.isfile(out):
        return out
    data = np.fromfile(src, dtype=np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_REDUCED_COLOR_4 if st.st_size > 4_000_000 else cv2.IMREAD_COLOR)
    if img is None:
        raise ViewerError("Could not read the photo '%s'." % name)
    h, w = img.shape[:2]
    if w > width:
        img = cv2.resize(img, (width, max(1, round(h * width / w))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 82])
    if not ok:
        raise ViewerError("Could not make a thumbnail of '%s'." % name)
    tmp = out + ".tmp"
    with open(tmp, "wb") as fh:
        fh.write(buf.tobytes())
    os.replace(tmp, out)
    return out


# ---------------------------------------------------------------- tracks (COLMAP model -> sparse.npz rows)

def _read_images_bin(path: str):
    import numpy as np

    out = {}
    with open(path, "rb") as f:
        n = struct.unpack("<Q", f.read(8))[0]
        for _ in range(n):
            iid, qw, qx, qy, qz, tx, ty, tz, _cid = struct.unpack("<IdddddddI", f.read(64))
            name = bytearray()
            while True:
                c = f.read(1)
                if not c or c == b"\0":
                    break
                name += c
            n2 = struct.unpack("<Q", f.read(8))[0]
            pts = np.frombuffer(f.read(24 * n2), dtype=[("x", "<f8"), ("y", "<f8"), ("pid", "<i8")])
            out[iid] = (name.decode("utf-8", "replace"), (qw, qx, qy, qz), (tx, ty, tz), pts)
    return out


def _read_points3d_bin(path: str):
    import numpy as np

    ids, xyz, tl, tracks = [], [], [], []
    with open(path, "rb") as f:
        n = struct.unpack("<Q", f.read(8))[0]
        for _ in range(n):
            pid, x, y, z, _r, _g, _b, _err, L = struct.unpack("<QdddBBBdQ", f.read(51))
            tracks.append(np.frombuffer(f.read(8 * L), dtype="<i4").reshape(-1, 2))
            ids.append(pid)
            xyz.append((x, y, z))
            tl.append(L)
    return np.array(ids, dtype=np.int64), np.array(xyz, float), np.array(tl, dtype=np.int64), tracks


def _qrot(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def _tracks(root: str) -> Dict[str, Any]:
    """Map COLMAP point ids to sparse.npz rows; built once per run, checked, kept in memory."""
    native = _layout_paths.path(root, "native")
    ib = os.path.join(native, "sfm", "sparse", "0", "images.bin")
    pb = os.path.join(native, "sfm", "sparse", "0", "points3D.bin")
    sp = os.path.join(native, "sparse.npz")
    sj = os.path.join(native, "sfm.json")

    def build():
        import numpy as np

        if not all(os.path.isfile(p) for p in (ib, pb, sp, sj)):
            return {"ok": False, "reason": "COLMAP model or tie points not written for this run."}
        sfm = _sfm(root) or {}
        ims = _read_images_bin(ib)
        pids, P, tl, tr = _read_points3d_bin(pb)
        with np.load(sp) as d:
            X = d["xyz"].astype(np.float64)
            obs = d["obs"] if "obs" in d.files else None
        names = [v[0] for v in ims.values()]
        pairs = [(-(np.array(_qrot(v[1])).T @ np.array(v[2])), sfm["cams"][v[0]]["C"]) for v in ims.values() if v[0] in (sfm.get("cams") or {})]
        if len(pairs) < 3 or len(P) != len(X):
            return {"ok": False, "reason": "The COLMAP model and the tie points do not have the same photos / points."}
        A = np.array([a for a, _ in pairs]); B = np.array([b for _, b in pairs], float)
        Am, Bm = A.mean(0), B.mean(0)
        a, b = A - Am, B - Bm
        U, S, Vt = np.linalg.svd(a.T @ b)
        D = np.diag([1.0, 1.0, float(np.sign(np.linalg.det(U @ Vt)))])
        R = (U @ D @ Vt).T
        s = float((S * np.diag(D)).sum() / (a ** 2).sum())
        cam_res = float(np.linalg.norm(b - s * a @ R.T, axis=1).max())
        size = float(np.linalg.norm(b, axis=1).max()) or 1.0
        if cam_res > 1e-3 * size:
            return {"ok": False, "reason": "Camera solution changed after the COLMAP model was written (residual %.3f m)." % cam_res}
        Q = (P - Am) @ R.T * s + Bm
        from scipy.spatial import cKDTree

        k = min(8, len(X))
        dist, cand = cKDTree(X).query(Q, k=k)
        if k == 1:
            dist, cand = dist[:, None], cand[:, None]
        tol = 1e-4 * size
        row = np.full(len(P), -1, dtype=np.int64)
        used = np.zeros(len(X), bool)
        for i in np.argsort(dist[:, 0]):
            for jj in range(k):
                j = cand[i, jj]
                if dist[i, jj] > tol:
                    break
                if not used[j] and (obs is None or obs[j] == tl[i]):
                    row[i] = j
                    used[j] = True
                    break
        matched = int((row >= 0).sum())
        if matched < 0.999 * len(P):
            return {"ok": False, "reason": "Only %d of %d tie points could be matched to the COLMAP model." % (matched, len(P))}
        pid_to_row = dict(zip(pids.tolist(), row.tolist()))
        row_to_k = np.full(len(X), -1, dtype=np.int64)
        row_to_k[row[row >= 0]] = np.nonzero(row >= 0)[0]
        img_name = {iid: v[0] for iid, v in ims.items()}
        per_image = {}
        for iid, v in ims.items():
            pts = v[3]
            m = pts["pid"] >= 0
            rows = [pid_to_row.get(int(p), -1) for p in pts["pid"][m]]
            per_image[v[0]] = np.array([r for r in rows if r >= 0], dtype=np.int64)
        return {"ok": True, "row_to_k": row_to_k, "tracks": tr, "ims": ims, "img_name": img_name,
                "per_image": per_image, "matched": matched, "total": len(P)}

    return _memo("tracks|" + root, _sig(ib, pb, sp, sj), build)


def rays(project_path: str, dataset_name: str, name: str, limit: int = 20000) -> Dict[str, Any]:
    """Tie points a photo sees (sparse.npz row indexes), from the COLMAP model tracks."""
    root = _root(project_path, dataset_name)
    name = _safe_name(root, name)
    t = _tracks(root)
    if not t.get("ok"):
        raise ViewerError(t.get("reason") or "Tracks are not available.")
    rows = t["per_image"].get(name)
    if rows is None:
        raise ViewerError("Photo '%s' is not in the camera solution." % name)
    total = int(len(rows))
    if total > limit:
        rows = rows[:: int(math.ceil(total / limit))]
    return {"ok": True, "image": name, "count": total, "rows": rows.tolist()}


def point(project_path: str, dataset_name: str, index: int) -> Dict[str, Any]:
    """Photos that see one tie point (sparse.npz row) and its pixel in each (full photo size)."""
    import numpy as np

    root = _root(project_path, dataset_name)
    t = _tracks(root)
    if not t.get("ok"):
        raise ViewerError(t.get("reason") or "Tracks are not available.")
    if index < 0 or index >= len(t["row_to_k"]):
        raise ViewerError("No tie point %d." % index)
    k = int(t["row_to_k"][index])
    if k < 0:
        raise ViewerError("Tie point %d has no track." % index)
    sfm = _sfm(root) or {}
    full = sfm.get("full_size") or {}
    small = sfm.get("sfm_size") or {}
    off = _offset(root)
    with np.load(_layout_paths.path(root, "native", "sparse.npz")) as d:
        xyz = [float(v) for v in d["xyz"][index]]
        rgb = [int(v) for v in d["rgb"][index]]
    views = []
    for iid, p2 in t["tracks"][k].tolist():
        im = t["ims"].get(iid)
        if not im:
            continue
        name = im[0]
        x, y = float(im[3][p2]["x"]), float(im[3][p2]["y"])
        v = {"image": name, "x_sfm": x, "y_sfm": y}
        if name in full and name in small and small[name][0]:
            sx = full[name][0] / small[name][0]
            sy = full[name][1] / small[name][1]
            v["x"] = (x + 0.5) * sx - 0.5
            v["y"] = (y + 0.5) * sy - 0.5
        views.append(v)
    out = {"ok": True, "index": index, "rgb": rgb, "views": views, "position": xyz}
    if off:
        out["position_local"] = [xyz[i] - off[i] for i in range(3)]
    return out


# ---------------------------------------------------------------- camera properties + GCPs

def camera(project_path: str, dataset_name: str, name: str) -> Dict[str, Any]:
    import api.camera_info as camera_info_mod

    root = _root(project_path, dataset_name)
    name = _safe_name(root, name)
    out = camera_info_mod.read(project_path, dataset_name, name)
    off = _offset(root)
    if off:
        if out.get("optimized_position"):
            out["optimized_local"] = [out["optimized_position"][i] - off[i] for i in range(3)]
        if out.get("gps_position"):
            out["gps_local"] = [out["gps_position"][i] - off[i] for i in range(3)]
    t = _tracks(root)
    if t.get("ok") and name in t["per_image"]:
        out["tie_points_seen"] = int(len(t["per_image"][name]))
    return out


def gcps(project_path: str, dataset_name: str) -> Dict[str, Any]:
    """Surveyed GCPs (gcp_list.txt, converted to the run's CRS) with the run's residuals and marks."""
    root = _root(project_path, dataset_name)
    sfm = _sfm(root) or {}
    res = ((sfm.get("gcp") or {}).get("residuals") or []) if isinstance(sfm.get("gcp"), dict) else []
    if not res:
        raise ViewerError("This run used no GCPs.")
    off = _offset(root)
    parsed: Dict[str, Any] = {"gcps": [], "projection": ""}
    gcps_mod = None
    if any(not isinstance(r.get("surveyed"), list) for r in res):   # only then read gcp_list.txt
        import api.gcps as gcps_mod

        path = gcps_mod._project_gcp_path(project_path, dataset_name)
        if os.path.isfile(path):
            parsed = gcps_mod._parse_gcp_file(path)
    epsg = sfm.get("work_epsg")
    tf = None
    if epsg and parsed.get("projection") and gcps_mod is not None:
        try:
            from pyproj import CRS, Transformer

            zone = gcps_mod._zone_from_any_projection(parsed["projection"])
            src = CRS.from_epsg((32600 if zone[1] == "N" else 32700) + zone[0]) if zone else CRS.from_user_input(parsed["projection"])
            dst = CRS.from_epsg(int(epsg))
            if src != dst:
                tf = Transformer.from_crs(src, dst, always_xy=True)
        except Exception:
            tf = None
    world = {}
    for r in res:      # the run's own surveyed position is already in its CRS
        sv = r.get("surveyed")
        if r.get("label") and isinstance(sv, list) and len(sv) >= 3:
            world[r["label"]] = [float(v) for v in sv[:3]]
    for g in parsed.get("gcps") or []:
        if g["label"] in world:
            continue
        x, y, z = g["x"], g["y"], g["z"]
        if tf is not None:
            x, y = tf.transform(x, y)
        world[g["label"]] = [x, y, z]
    out = []
    for r in res:
        item = {k: r.get(k) for k in ("label", "dx", "dy", "dz", "marks", "checkpoint", "surveyed") if r.get(k) is not None}
        item["observations"] = r.get("observations") or []
        w = world.get(r.get("label"))
        if w and off:
            item["position"] = w
            item["position_local"] = [w[i] - off[i] for i in range(3)]
        out.append(item)
    return {"ok": True, "gcps": out}
