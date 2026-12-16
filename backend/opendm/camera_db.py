# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Camera calibration database (self-learned, like the reference software's camera "user database").

After every good reconstruction the optimized intrinsics of each camera
(focal, principal point, k1 k2 k3 p1 p2) are stored under the camera's id
(make model width height projection focal-prior). The next project shot with the
same camera + lens starts bundle adjustment from those values instead of the
generic EXIF guess (focal from EXIF, zero distortion). Nothing is hardcoded:
every entry comes from this machine's own solved projects.

Safety
  * Only runs with >= 20 solved cameras and >= 90% of the images solved are recorded.
  * A run whose focal differs > 3% from the stored average is not accepted (a bad
    solve cannot drag the database away), unless it is the first record.
  * The stored value is the camera-count-weighted mean of the last 10 accepted runs.
  * A user-supplied --cameras file (camera_models_overrides.json) always wins.
  * The EXIF guesses are kept in opensfm/camera_models.exif.json.

Files / switches
  backend/data/camera_calibration_db.json   (PARALLAX3D_CAMERA_DB_PATH overrides)
  PARALLAX3D_CAMERA_DB=0                     disables reading and writing
"""

import datetime
import json
import os
from typing import Dict, List

from opendm import log

PARAMS = ("focal_x", "focal_y", "c_x", "c_y", "k1", "k2", "k3", "p1", "p2")
MIN_SHOTS = 20
MIN_SOLVED_SHARE = 0.9
MAX_FOCAL_DEVIATION = 0.03
KEEP_RUNS = 10
MARKER = "camera_db_applied.json"


def _enabled() -> bool:
    return os.environ.get("PARALLAX3D_CAMERA_DB", "1").strip().lower() not in ("0", "false", "no", "off")


def _db_path() -> str:
    custom = os.environ.get("PARALLAX3D_CAMERA_DB_PATH", "").strip()
    if custom:
        return custom
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(os.path.dirname(here), "data", "camera_calibration_db.json")


def _key(camera_id: str) -> str:
    camera_id = (camera_id or "").strip().lower()
    return camera_id[3:] if camera_id.startswith("v2 ") else camera_id


def _load() -> Dict[str, dict]:
    try:
        with open(_db_path(), "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _save(db: Dict[str, dict]) -> None:
    path = _db_path()
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(db, f, indent=2)
    os.replace(tmp, path)


def _weighted_mean(runs: List[dict]) -> Dict[str, float]:
    total = float(sum(max(1, r.get("shots", 1)) for r in runs)) or 1.0
    out = {}
    for p in PARAMS:
        vals = [(r["params"].get(p), max(1, r.get("shots", 1))) for r in runs if p in r.get("params", {})]
        if vals:
            out[p] = sum(v * w for v, w in vals) / float(sum(w for _, w in vals))
    out["_weight"] = total
    return out


def apply(opensfm_dir: str, args) -> List[str]:
    """Start each known camera from the database values.

    OpenSfM reads camera_models.json for matching, reconstruction and bundle
    adjustment (overrides are only merged in during metadata extraction), so
    the database values are written into camera_models.json itself. The EXIF
    guesses are kept in camera_models.exif.json and are the base every time this
    runs, so re-running never stacks changes. Returns the camera ids used.
    """
    if not _enabled() or getattr(args, "cameras", None):
        return []
    models_path = os.path.join(opensfm_dir, "camera_models.json")
    base_path = os.path.join(opensfm_dir, "camera_models.exif.json")
    marker_path = os.path.join(opensfm_dir, MARKER)
    overrides_path = os.path.join(opensfm_dir, "camera_models_overrides.json")
    if os.path.isfile(overrides_path):
        log.ODM_INFO("Camera calibration database: user camera overrides present, not used")
        return []
    try:
        src = base_path if os.path.isfile(base_path) and os.path.isfile(marker_path) else models_path
        with open(src, "r", encoding="utf-8") as f:
            base = json.load(f)
    except Exception:
        return []
    db = _load()
    models, used = {}, []
    for cam_id, model in base.items():
        new_model = dict(model)
        entry = db.get(_key(cam_id))
        if (entry and model.get("projection_type") == entry.get("projection_type")
                and int(model.get("width", 0)) == int(entry.get("width", -1))
                and int(model.get("height", 0)) == int(entry.get("height", -1))):
            for p, v in entry.get("params", {}).items():
                if p in PARAMS:
                    new_model[p] = float(v)
            used.append(cam_id)
            log.ODM_INFO(
                "Camera calibration database: %s starts from %d earlier run(s) "
                "(focal %.5f, c %.5f/%.5f, k1 %.5f, k2 %.5f) instead of the EXIF guess (focal %.5f, no distortion)"
                % (cam_id, len(entry.get("runs", [])), new_model.get("focal_x", 0), new_model.get("c_x", 0),
                   new_model.get("c_y", 0), new_model.get("k1", 0), new_model.get("k2", 0),
                   float(model.get("focal_x", 0) or 0))
            )
        models[cam_id] = new_model
    if used:
        if not os.path.isfile(marker_path):
            with open(base_path, "w", encoding="utf-8") as f:
                json.dump(base, f, indent=4)
        with open(models_path, "w", encoding="utf-8") as f:
            json.dump(models, f, indent=4)
        with open(marker_path, "w", encoding="utf-8") as f:
            json.dump({"cameras": used, "db": _db_path()}, f, indent=2)
    elif os.path.isfile(marker_path):
        # values from an earlier run no longer apply: go back to the EXIF guess
        with open(models_path, "w", encoding="utf-8") as f:
            json.dump(base, f, indent=4)
        for p in (marker_path, base_path):
            try:
                os.remove(p)
            except OSError:
                pass
    return used


def record(opensfm_dir: str, project_name: str = "") -> None:
    """Store the optimized cameras of a good reconstruction in the database."""
    if not _enabled():
        return
    try:
        with open(os.path.join(opensfm_dir, "reconstruction.json"), "r", encoding="utf-8") as f:
            recs = json.load(f)
        with open(os.path.join(opensfm_dir, "image_list.txt"), "r", encoding="utf-8") as f:
            n_images = len([l for l in f.read().splitlines() if l.strip()])
    except Exception as e:
        log.ODM_WARNING("Camera calibration database: cannot read the reconstruction (%s)" % e)
        return
    if not recs:
        return
    rec = recs[0]
    shots = rec.get("shots", {})
    if len(shots) < MIN_SHOTS or (n_images and len(shots) < MIN_SOLVED_SHARE * n_images):
        log.ODM_INFO("Camera calibration database: not recorded (%d of %d images solved)" % (len(shots), n_images))
        return
    per_cam = {}
    for s in shots.values():
        per_cam[s.get("camera")] = per_cam.get(s.get("camera"), 0) + 1

    db = _load()
    changed = False
    for cam_id, cam in rec.get("cameras", {}).items():
        n = per_cam.get(cam_id, 0)
        if n < MIN_SHOTS:
            continue
        key = _key(cam_id)
        params = {p: float(cam[p]) for p in PARAMS if p in cam}
        if "focal_x" not in params and "focal" in cam:
            params["focal_x"] = params["focal_y"] = float(cam["focal"])
        entry = db.get(key) or {
            "projection_type": cam.get("projection_type"),
            "width": cam.get("width"),
            "height": cam.get("height"),
            "runs": [],
        }
        mean = entry.get("params", {})
        if mean.get("focal_x") and abs(params.get("focal_x", 0) - mean["focal_x"]) / mean["focal_x"] > MAX_FOCAL_DEVIATION:
            log.ODM_WARNING(
                "Camera calibration database: %s not updated, focal %.5f differs > %d%% from the stored %.5f"
                % (key, params.get("focal_x", 0), int(MAX_FOCAL_DEVIATION * 100), mean["focal_x"])
            )
            continue
        runs = [r for r in entry.get("runs", []) if r.get("project") != project_name or not project_name]
        runs.append({
            "project": project_name,
            "date": datetime.datetime.now().isoformat(timespec="seconds"),
            "shots": n,
            "params": params,
        })
        entry["runs"] = runs[-KEEP_RUNS:]
        averaged = _weighted_mean(entry["runs"])
        averaged.pop("_weight", None)
        entry["params"] = averaged
        db[key] = entry
        changed = True
        log.ODM_INFO("Camera calibration database: %s recorded (%d run(s), focal %.5f)"
                     % (key, len(entry["runs"]), averaged.get("focal_x", 0)))
    if changed:
        try:
            _save(db)
        except Exception as e:
            log.ODM_WARNING("Camera calibration database: cannot save (%s)" % e)
