# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Camera properties for the Process 3D view: one photo's REAL reconstruction data.

Read only. Nothing is recomputed; every value is read from files the run already wrote:

  <dataset>/native/sfm.json          optimized camera centre (map CRS), GPS residual
                                      (optimized minus GPS, metres), GPS inlier list,
                                      calibration (K, distortion), EXIF, image sizes
  <dataset>/opensfm/reconstruction.json
                                      used only when sfm.json is missing (older runs):
                                      optimized centre and GPS prior in the local frame
  <dataset>/native/sfm/database.db   feature-matcher database: keypoints per photo,
                                      raw / verified matches per photo pair

A value that the run did not write is left out of the answer (never sent as 0).
"""

from __future__ import annotations

import json
import math
import os
from opendm import layout_paths as _layout_paths
import sqlite3
import threading
from typing import Any, Dict, List, Optional, Tuple

_PAIR_MOD = 2147483647
_LOCK = threading.Lock()
_CACHE: Dict[str, Tuple[float, Any]] = {}


class CameraInfoError(Exception):
    """A user-actionable problem (photo not in this run, ...) -> HTTP 404."""


def _cached(path: str, loader):
    try:
        mtime = os.path.getmtime(path)
    except OSError:
        return None
    with _LOCK:
        hit = _CACHE.get(path)
        if hit and hit[0] == mtime:
            return hit[1]
    value = loader(path)
    with _LOCK:
        _CACHE[path] = (mtime, value)
    return value


def _load_json(path: str):
    with open(path, "rb") as fh:
        return json.loads(fh.read())


def _load_db(path: str) -> Optional[Dict[str, Any]]:
    """Per-photo keypoints and match totals from the matcher's database."""
    try:
        con = sqlite3.connect("file:%s?mode=ro" % path.replace("\\", "/"), uri=True, timeout=1.0)
    except sqlite3.Error:
        return None
    try:
        names = dict(con.execute("select image_id, name from images").fetchall())
        kps = {names[i]: int(r) for i, r in con.execute("select image_id, rows from keypoints").fetchall() if i in names}
        raw = dict(con.execute("select pair_id, rows from matches").fetchall())
        ver = con.execute("select pair_id, rows from two_view_geometries").fetchall()
    except sqlite3.Error:
        return None
    finally:
        con.close()
    per: Dict[str, Dict[str, int]] = {}
    for pid, nv in ver:
        i2 = pid % _PAIR_MOD
        i1 = (pid - i2) // _PAIR_MOD
        nv = int(nv or 0)
        nr = int(raw.get(pid) or 0)
        for i in (i1, i2):
            n = names.get(i)
            if n is None:
                continue
            d = per.setdefault(n, {"pairs_checked": 0, "pairs_matched": 0, "raw_matches": 0, "verified_matches": 0})
            d["pairs_checked"] += 1
            d["raw_matches"] += nr
            d["verified_matches"] += nv
            if nv > 0:
                d["pairs_matched"] += 1
    return {"keypoints": kps, "pairs": per}


def _find(keys, image: str) -> Optional[str]:
    if image in keys:
        return image
    want = os.path.basename(image.replace("\\", "/")).lower()
    for k in keys:
        if os.path.basename(k.replace("\\", "/")).lower() == want:
            return k
    return None


def _rodrigues_centre(rot: List[float], t: List[float]) -> List[float]:
    """OpenSfM shot pose -> camera centre C = -R^T t."""
    th = math.sqrt(sum(v * v for v in rot))
    if th < 1e-12:
        R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    else:
        kx, ky, kz = (v / th for v in rot)
        c, s, v = math.cos(th), math.sin(th), 1 - math.cos(th)
        R = [[c + kx * kx * v, kx * ky * v - kz * s, kx * kz * v + ky * s],
             [ky * kx * v + kz * s, c + ky * ky * v, ky * kz * v - kx * s],
             [kz * kx * v - ky * s, kz * ky * v + kx * s, c + kz * kz * v]]
    return [-(R[0][j] * t[0] + R[1][j] * t[1] + R[2][j] * t[2]) for j in range(3)]


def _residual(d: List[float]) -> Dict[str, float]:
    dx, dy, dz = (float(v) for v in d[:3])
    return {"dx": dx, "dy": dy, "dz": dz, "horizontal": math.hypot(dx, dy), "total": math.sqrt(dx * dx + dy * dy + dz * dz)}


def read(project_path: str, dataset_name: str, image: str) -> Dict[str, Any]:
    root = os.path.join(project_path.strip(), dataset_name.strip())
    native = _layout_paths.path(root, "native")
    sfm = _cached(os.path.join(native, "sfm.json"), _load_json)
    recon_path = _layout_paths.path(root, "opensfm", "reconstruction.json")
    out: Dict[str, Any] = {"ok": True, "image": image}
    found = False

    if isinstance(sfm, dict) and isinstance(sfm.get("cams"), dict):
        key = _find(sfm["cams"].keys(), image)
        if key is not None:
            found = True
            out["image"] = key
            cam = sfm["cams"][key]
            frame = {"crs": "EPSG:%s" % sfm["work_epsg"] if sfm.get("work_epsg") else None, "units": "m"}
            out["frame"] = frame
            C = cam.get("C")
            if C and len(C) >= 3:
                out["optimized_position"] = [float(v) for v in C[:3]]
            res = (sfm.get("gps_residuals") or {}).get(key)
            if res and len(res) >= 3:
                out["gps_residual"] = _residual(res)
                if "optimized_position" in out:  # the engine defines residual = optimized - GPS
                    out["gps_position"] = [out["optimized_position"][i] - float(res[i]) for i in range(3)]
            inl = sfm.get("gps_inliers")
            if isinstance(inl, list) and "gps_residual" in out:
                out["gps_inlier"] = key in set(inl)
            K = cam.get("K")
            if K:
                out["focal_px"] = float(K[0][0])
                out["principal_point_px"] = [float(K[0][2]), float(K[1][2])]
            if cam.get("dist") is not None:
                out["distortion"] = [float(v) for v in cam["dist"]]
            if cam.get("w") and cam.get("h"):
                out["calibration_size_px"] = [int(cam["w"]), int(cam["h"])]
            full = (sfm.get("full_size") or {}).get(key)
            if full:
                out["image_size_px"] = [int(full[0]), int(full[1])]
            ex = (sfm.get("exif") or {}).get(key)
            if isinstance(ex, dict):
                out["exif"] = {k: ex[k] for k in ("make", "model", "focal", "f35") if ex.get(k) not in (None, "")}

    if not found and os.path.isfile(recon_path):
        data = _cached(recon_path, _load_json)
        recons = data if isinstance(data, list) else [data] if isinstance(data, dict) else []
        for rec in recons:
            shots = (rec or {}).get("shots") or {}
            key = _find(shots.keys(), image)
            if key is None:
                continue
            found = True
            out["image"] = key
            shot = shots[key]
            out["frame"] = {"crs": "local (reconstruction)", "units": "m"}
            if shot.get("rotation") and shot.get("translation"):
                out["optimized_position"] = _rodrigues_centre(shot["rotation"], shot["translation"])
            gp = shot.get("gps_position")
            if gp and len(gp) >= 3:
                out["gps_position"] = [float(v) for v in gp[:3]]
                if "optimized_position" in out:
                    out["gps_residual"] = _residual([out["optimized_position"][i] - out["gps_position"][i] for i in range(3)])
            cam = (rec.get("cameras") or {}).get(shot.get("camera"))
            if isinstance(cam, dict) and cam.get("focal_x") and cam.get("width"):
                out["focal_px"] = float(cam["focal_x"]) * max(int(cam["width"]), int(cam.get("height") or 0))
                out["image_size_px"] = [int(cam["width"]), int(cam.get("height") or 0)]
            break

    if not found:
        raise CameraInfoError("Photo '%s' is not in this run's reconstruction." % image)

    db = _cached(os.path.join(native, "sfm", "database.db"), _load_db)
    if db:
        name = _find(db["keypoints"].keys(), out["image"])
        if name is not None:
            out["keypoints"] = db["keypoints"][name]
        name = _find(db["pairs"].keys(), out["image"])
        if name is not None:
            out.update(db["pairs"][name])
    return out
