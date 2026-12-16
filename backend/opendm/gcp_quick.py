# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Quick GCP update: re-solve the cameras with edited GCPs and move the
existing 3D products onto the new solution instead of rebuilding them.

A full rerun after a GCP edit spends ~35 minutes regenerating the dense
cloud, mesh and texture, although adding GCPs mostly changes WHERE the model
sits (shift / rotation / scale), not its shape. This:

1. bundle-adjusts the existing reconstruction with the GCP marks (~1 min);
2. fits the similarity between the old and the new camera positions;
3. applies it to the dense clouds, meshes and textured models in place;
the georeferencing, DEM, orthophoto and report stages then run normally on
the moved products.

What a similarity cannot carry over -- the small non-rigid part of the new
solution -- is measured on the cameras and reported, so the user can see when
a full reprocess is worth it.
"""
from __future__ import annotations

import glob
import json
import math
import os
from opendm import layout_paths as _lp
import shutil
from typing import Dict, List, Optional, Tuple

import numpy as np

from opendm import log
from opendm import system

_PLY_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


# A GCP edit that needs more than this is not "the same model, placed better":
# the GCPs disagree with each other or with the photos, and moving the old
# products onto such a solution would bend them. The update then stops and
# changes nothing.
MAX_ROTATION_DEG = 1.0
MAX_SHAPE_CHANGE_M = 0.10
MAX_GCP_ERROR_M = 0.25


def enabled() -> bool:
    return os.environ.get("PARALLAX3D_GCP_QUICK") == "1"


def _centers(recon_path: str) -> Dict[str, np.ndarray]:
    import cv2

    with open(recon_path, "r", encoding="utf-8") as f:
        rec = json.load(f)[0]
    out = {}
    for shot_id, shot in (rec.get("shots") or {}).items():
        R, _ = cv2.Rodrigues(np.asarray(shot["rotation"], dtype=np.float64))
        out[shot_id] = -R.T.dot(np.asarray(shot["translation"], dtype=np.float64))
    return out


def umeyama(src: np.ndarray, dst: np.ndarray) -> Tuple[float, np.ndarray, np.ndarray]:
    """s, R, t with dst ~= s * R @ src + t (least squares)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T.dot(xs) / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U.dot(S).dot(Vt)
    var_s = (xs ** 2).sum() / len(src)
    s = float(np.trace(np.diag(D).dot(S)) / var_s)
    t = mu_d - s * R.dot(mu_s)
    return s, R, t


def transform_ply(path: str, s: float, R: np.ndarray, t: np.ndarray) -> bool:
    """Apply the similarity to a binary PLY's vertices in place (normals are
    rotated). Other elements (faces) are untouched."""
    with open(path, "rb") as f:
        head = b""
        while not head.endswith(b"end_header\n") and not head.endswith(b"end_header\r\n"):
            line = f.readline()
            if not line:
                return False
            head += line
    lines = head.decode("ascii", errors="replace").splitlines()
    if not any(l.startswith("format binary_little_endian") for l in lines):
        log.ODM_WARNING("Quick GCP update: %s is not a little-endian binary PLY, not moved" % path)
        return False
    count, props, in_vertex, first = 0, [], False, None
    for l in lines:
        p = l.split()
        if not p:
            continue
        if p[0] == "element":
            if first is None:
                first = p[1]
            in_vertex = p[1] == "vertex"
            if in_vertex:
                count = int(p[2])
        elif p[0] == "property" and in_vertex:
            if p[1] == "list":
                return False
            props.append((p[2], "<" + _PLY_TYPES[p[1]]))
    if first != "vertex" or not count:
        return False
    names = [n for n, _ in props]
    if not all(a in names for a in ("x", "y", "z")):
        return False
    data = np.memmap(path, dtype=np.dtype(props), mode="r+", offset=len(head), shape=(count,))
    chunk = 2_000_000
    for i in range(0, count, chunk):
        blk = data[i:i + chunk]
        xyz = np.stack([blk["x"].astype(np.float64), blk["y"].astype(np.float64), blk["z"].astype(np.float64)], 1)
        xyz = s * xyz.dot(R.T) + t
        blk["x"], blk["y"], blk["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        if all(a in names for a in ("nx", "ny", "nz")):
            n = np.stack([blk["nx"].astype(np.float64), blk["ny"].astype(np.float64), blk["nz"].astype(np.float64)], 1).dot(R.T)
            blk["nx"], blk["ny"], blk["nz"] = n[:, 0], n[:, 1], n[:, 2]
    data.flush()
    del data
    # Writes through a memory map do not update the file's modified time on
    # Windows, so the moved cloud/mesh kept the old run's date in the file
    # manager and looked unchanged. Stamp it as written now.
    try:
        os.utime(path, None)
    except OSError:
        pass
    return True


def transform_reconstruction_json(path: str, s: float, R: np.ndarray, t: np.ndarray) -> bool:
    """Apply the similarity to every camera and point of an OpenSfM reconstruction file."""
    try:
        from opensfm import align as osfm_align
        from opensfm import io as osfm_io

        with open(path, "r", encoding="utf-8") as f:
            recs = osfm_io.reconstructions_from_json(json.load(f))
        for rec in recs:
            osfm_align.apply_similarity(rec, s, R, t)
        tmp = path + ".moving"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(osfm_io.reconstructions_to_json(recs), f)
        os.replace(tmp, path)
        return True
    except Exception as e:
        log.ODM_WARNING("Quick GCP update: could not move %s (%s)" % (path, e))
        return False


def transform_obj(path: str, s: float, R: np.ndarray, t: np.ndarray) -> bool:
    tmp = path + ".quickgcp.tmp"
    with open(path, "r", encoding="utf-8", errors="replace") as src, open(tmp, "w", encoding="utf-8", newline="\n") as dst:
        for line in src:
            if line.startswith("v "):
                parts = line.split()
                p = np.array([float(parts[1]), float(parts[2]), float(parts[3])])
                q = s * R.dot(p) + t
                rest = (" " + " ".join(parts[4:])) if len(parts) > 4 else ""
                dst.write("v %.6f %.6f %.6f%s\n" % (q[0], q[1], q[2], rest))
            elif line.startswith("vn "):
                parts = line.split()
                n = R.dot(np.array([float(parts[1]), float(parts[2]), float(parts[3])]))
                dst.write("vn %.6f %.6f %.6f\n" % (n[0], n[1], n[2]))
            else:
                dst.write(line)
    os.replace(tmp, path)
    return True


def _obs_lines(project_gcp: str) -> Tuple[str, List[str]]:
    with open(project_gcp, "r", encoding="utf-8-sig", errors="replace") as f:
        lines = [l.strip() for l in f.read().splitlines() if l.strip() and not l.startswith("#")]
    header, obs = lines[0], []
    for l in lines[1:]:
        p = l.split()
        try:
            if len(p) >= 6:
                [float(v) for v in p[:5]]
                obs.append(l)
        except ValueError:
            continue
    return header, obs


class _UseTransform(Exception):
    """Skip the bundle re-solve and place the old model by a similarity."""


def _robust_similarity(names: List[str], tri: np.ndarray, meas: np.ndarray):
    """Similarity tri -> meas, leaving out one GCP at a time while it is
    clearly inconsistent with the rest (a mark on the wrong target, a wrong
    coordinate). The candidate is the GCP whose removal leaves the most
    self-consistent set, judged against a fit made WITHOUT it, so a bad one
    cannot hide by dragging the fit towards itself. At least three GCPs are
    always kept."""
    keep = list(range(len(names)))
    rejected: List[str] = []
    while len(keep) > 3:
        best = None
        for i in keep:
            others = [j for j in keep if j != i]
            s, R, t = umeyama(tri[others], meas[others])
            own = float(np.linalg.norm(s * R.dot(tri[i]) + t - meas[i]))
            rest = np.linalg.norm(s * tri[others].dot(R.T) + t - meas[others], axis=1)
            rest_rms = float(np.sqrt(np.mean(rest ** 2)))
            # The GCP whose removal leaves the most self-consistent set.
            if best is None or rest_rms < best[0]:
                best = (rest_rms, i, own, rest_rms)
        _, i, own, rest_rms = best
        if own > max(MAX_GCP_ERROR_M, 5.0 * rest_rms):
            rejected.append(names[i])
            keep.remove(i)
            continue
        break
    s, R, t = umeyama(tri[keep], meas[keep])
    all_res = np.linalg.norm(s * tri.dot(R.T) + t - meas, axis=1)
    return s, R, t, keep, rejected, all_res


def _place_by_transform(tree, args, reconstruction, octx, recon: str, topo: str, backup_topo: str, undo) -> Dict:
    """Move the FIRST run's solution onto the GCPs with a single similarity
    (7 parameters: shift, rotation, scale). Nothing inside the model moves
    relative to anything else, so the GPS-only run's relative accuracy is kept
    exactly; the GCPs only decide where the whole block sits."""
    try:
        from opensfm import align, multiview
        from opensfm.dataset import DataSet

        shutil.copyfile(backup_topo, recon)
        data = DataSet(octx.opensfm_project_path)
        recs = data.load_reconstruction()
        rec = recs[0]
        names, tri, meas = [], [], []
        for point in data.load_ground_control_points():
            if not len(point.lla):
                continue
            x = multiview.triangulate_gcp(point, rec.shots)
            if x is None:
                # A mark slightly off the target: accept a looser ray fit.
                x = multiview.triangulate_gcp(point, rec.shots, reproj_threshold=0.1)
            if x is None:
                continue
            names.append(str(point.id))
            tri.append(np.array(x, dtype=float))
            meas.append(np.array(rec.reference.to_topocentric(*point.lla_vec), dtype=float))
        if len(names) < 3:
            raise RuntimeError("only %d GCP(s) could be located in the first run's model" % len(names))
        tri_a, meas_a = np.array(tri), np.array(meas)
        s, R, t, keep, rejected, res = _robust_similarity(names, tri_a, meas_a)
        kept_rms = float(np.sqrt(np.mean(res[keep] ** 2)))
        if kept_rms > MAX_GCP_ERROR_M:
            raise RuntimeError("the GCPs do not fit the model with one transform (RMS %.2f m)" % kept_rms)
        align.apply_similarity(rec, s, R, t)
        data.save_reconstruction(recs)
        if not args.skip_report:
            octx.export_stats(True)
        octx.run('export_geocoords --reconstruction --proj "%s" --offset-x %s --offset-y %s' %
                 (reconstruction.georef.proj4(), reconstruction.georef.utm_east_offset,
                  reconstruction.georef.utm_north_offset))
        shutil.move(recon, topo)
        shutil.move(tree.opensfm_geocoords_reconstruction, recon)
    except Exception as e:
        undo()
        raise system.ExitException("Quick GCP update could not place the model on the GCPs (%s). Nothing was "
                                   "changed; check the GCP marks in Edit GCP or run a full reprocess." % str(e))
    errors = {n: round(float(r), 4) for n, r in zip(names, res)}
    for n in rejected:
        log.ODM_WARNING("Quick GCP update: %s left out of the placement -- %.2f m off the others (wrong mark or "
                        "coordinate?). Check it in Edit GCP." % (n, errors[n]))
    log.ODM_INFO("Quick GCP update (transform only): %d GCP(s) used, RMS %.1f cm; scale %.5f"
                 % (len(keep), kept_rms * 100, s))
    return {"gcps_used": [names[i] for i in keep], "gcps_left_out": rejected,
            "gcp_errors_m": errors, "rms_used_m": round(kept_rms, 4), "scale": round(float(s), 6)}


def update(tree, args, reconstruction, octx) -> Dict:
    recon = octx.path("reconstruction.json")
    topo = tree.opensfm_topocentric_reconstruction
    project_gcp = os.path.join(tree.root_path, "gcp_list.txt")
    for need in (recon, topo, octx.path("tracks.csv"), project_gcp):
        if not os.path.isfile(need):
            raise system.ExitException("Quick GCP update needs %s -- run a full reprocess instead." % need)
    header, obs = _obs_lines(project_gcp)
    # gcp_list.txt holds raw image pixels, which is what OpenSfM reads. Only a
    # file written before that rule needs its rotated photos' marks turned.
    from opendm import gcp_orientation

    if not gcp_orientation.file_is_raw(project_gcp):
        obs, turned = gcp_orientation.convert_lines(
            obs, gcp_orientation.rotated_photo_frames(getattr(reconstruction, "photos", None)))
        if turned:
            log.ODM_INFO("Quick GCP update: %s mark(s) on EXIF-rotated photos turned into raw image pixels" % turned)
    labels = {l.split()[6] if len(l.split()) > 6 else l.split()[0] for l in obs}
    if len(labels) < 3:
        raise system.ExitException("Quick GCP update needs at least 3 GCPs marked in the photos (found %s)." % len(labels))

    log.ODM_INFO("Quick GCP update: re-solving the cameras with %s GCP marks (%s GCPs)" % (len(obs), len(labels)))
    old = _centers(recon)
    backup_recon, backup_topo = recon + ".before_gcp", topo + ".before_gcp"
    shutil.copyfile(recon, backup_recon)
    shutil.copyfile(topo, backup_topo)
    stats_dir = octx.path("stats")
    stats_backup = stats_dir + ".before_gcp"
    if os.path.isdir(stats_dir):
        if os.path.isdir(stats_backup):
            shutil.rmtree(stats_backup, ignore_errors=True)
        shutil.copytree(stats_dir, stats_backup)
    config_backup = octx.get_config_file_path() + ".before_gcp"
    shutil.copyfile(octx.get_config_file_path(), config_backup)

    def undo():
        shutil.copyfile(backup_recon, recon)
        shutil.copyfile(backup_topo, topo)
        shutil.copyfile(config_backup, octx.get_config_file_path())
        if os.path.isdir(stats_backup):
            shutil.rmtree(stats_dir, ignore_errors=True)
            shutil.copytree(stats_backup, stats_dir)
        for stale in (octx.path("gcp_list.txt"), tree.odm_georeferencing_gcp_utm):
            try:
                os.remove(stale)
            except OSError:
                pass

    with open(octx.path("gcp_list.txt"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join([header] + obs) + "\n")
    # Same height frame as a full run: GCP heights into the project's system.
    try:
        from opendm import photo_heights

        photo_heights.apply_to_gcp_file(tree.root_path, octx.path("gcp_list.txt"), log)
    except Exception as e:
        log.ODM_WARNING("GCP heights were not checked against the project's height system: %s" % str(e))
    os.makedirs(os.path.dirname(tree.odm_georeferencing_gcp_utm), exist_ok=True)
    shutil.copyfile(octx.path("gcp_list.txt"), tree.odm_georeferencing_gcp_utm)

    shutil.copyfile(topo, recon)
    from opendm import gcp_accuracy

    accuracy = gcp_accuracy.solve_config(tree.root_path)
    log.ODM_INFO("Quick GCP update: GCP accuracy used in the solve: %.3f m horizontal, %.3f m vertical"
                 % (accuracy["gcp_horizontal_sd"], accuracy["gcp_vertical_sd"]))
    # The camera intrinsics stay as the first run calibrated them. The dense
    # cloud, mesh and texture on disk were built with those intrinsics, and a
    # similarity can only carry a re-placement, not a re-calibration. Letting
    # this bundle re-optimize focal / distortion against a few GCPs clustered
    # in one part of the site bends the whole block (tested: k1 drifted
    # -0.065 -> -0.094, cameras moved 12-15 cm non-rigidly, which also trips the
    # shape guard below); with the intrinsics held, the GCP fit is the same or
    # better and the block keeps its shape (camera fit ~4 cm).
    try:
        import yaml

        with open(octx.get_config_file_path(), "r", encoding="utf-8") as fin:
            optimize_before = (yaml.safe_load(fin) or {}).get("optimize_camera_parameters", True)
    except Exception:
        optimize_before = True
    # Same rule as the full run (opendm/osfm.py): the photo GPS stays in the
    # bundle through GPS-bias compensation, so it keeps the block's shape
    # while the GCPs alone decide where it sits.
    has_gps = any(getattr(p, "latitude", None) is not None for p in (getattr(reconstruction, "photos", None) or []))
    keep_gps = bool(getattr(args, "force_gps", False)) or (
        has_gps and os.environ.get("PARALLAX3D_GCP_GPS", "bias").strip().lower() != "off")
    octx.update_config({
        **accuracy,
        "bundle_use_gcp": True,
        "bundle_use_gps": keep_gps,
        "bundle_compensate_gps_bias": keep_gps,
        "optimize_camera_parameters": False,
    })
    if keep_gps:
        log.ODM_INFO("Quick GCP update: photo GPS kept in the re-solve with GPS-bias compensation")
    log.ODM_INFO("Quick GCP update: camera intrinsics held at the first run's calibration for the GCP re-solve")
    transform_only = os.environ.get("PARALLAX3D_GCP_UPDATE", "").strip().lower() == "transform"
    try:
        from opensfm import align
        from opensfm import reconstruction as orec
        from opensfm.dataset import DataSet

        if transform_only:
            raise _UseTransform("transform-only GCP update requested (PARALLAX3D_GCP_UPDATE=transform)")
        data = DataSet(octx.opensfm_project_path)
        recs = data.load_reconstruction()
        gcp = data.load_ground_control_points()
        tm = data.load_tracks_manager()
        for r in recs:
            r.add_correspondences_from_tracks_manager(tm)
        aligned = align.align_reconstruction(recs[0], gcp, data.config, bias_override=keep_gps)
        if aligned is None and keep_gps:
            # The bias needs the model placed on the GCPs alone first; when
            # that is not possible, solve as before (GCPs only).
            log.ODM_WARNING("Quick GCP update: GPS bias could not be estimated; re-solving with the GCPs only")
            data.config["bundle_use_gps"] = False
            data.config["bundle_compensate_gps_bias"] = False
            aligned = align.align_reconstruction(recs[0], gcp, data.config)
        if aligned is None:
            raise RuntimeError("alignment to the GCPs failed")
        orec.bundle(recs[0], data.load_camera_models(), data.load_rig_cameras(), gcp, data.config)
        data.save_reconstruction(recs)
        # Later runs (a full reprocess) calibrate the intrinsics again.
        octx.update_config({"optimize_camera_parameters": optimize_before})

        if not args.skip_report:
            octx.export_stats(True)
        octx.run('export_geocoords --reconstruction --proj "%s" --offset-x %s --offset-y %s' %
                 (reconstruction.georef.proj4(), reconstruction.georef.utm_east_offset, reconstruction.georef.utm_north_offset))
        shutil.move(recon, topo)
        shutil.move(tree.opensfm_geocoords_reconstruction, recon)
    except _UseTransform as e:
        log.ODM_INFO("Quick GCP update: %s" % str(e))
    except Exception as e:
        undo()
        raise system.ExitException("Quick GCP update could not re-solve with the GCPs (%s). "
                                   "Nothing was changed; run a full reprocess." % str(e))
    transform_report = None
    if transform_only:
        transform_report = _place_by_transform(tree, args, reconstruction, octx, recon, topo, backup_topo, undo)
    # Later runs (a full reprocess) calibrate the intrinsics again, whichever
    # path ran here.
    octx.update_config({"optimize_camera_parameters": optimize_before})
    octx.extract_cameras(tree.path("cameras.json"), True)

    new = _centers(recon)
    common = sorted(set(old) & set(new))
    src = np.array([old[k] for k in common])
    dst = np.array([new[k] for k in common])
    s, R, t = umeyama(src, dst)
    fitted = s * src.dot(R.T) + t
    residual = np.linalg.norm(fitted - dst, axis=1)
    shift = float(np.linalg.norm(dst.mean(0) - src.mean(0)))
    angle = float(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))))
    fit_rms = float(np.sqrt(np.mean(residual ** 2)))

    # How well each GCP fits the new solution (OpenSfM's own statistics).
    gcp_errors = []
    try:
        with open(octx.path("stats", "ground_control_points.json"), "r", encoding="utf-8") as f:
            for item in json.load(f) or []:
                err = item.get("error") or []
                if len(err) >= 3:
                    gcp_errors.append((str(item.get("id")), float(np.linalg.norm(err))))
    except Exception:
        pass
    gcp_errors.sort(key=lambda e: -e[1])
    worst = gcp_errors[0][1] if gcp_errors else 0.0
    problems = []
    if angle > MAX_ROTATION_DEG:
        problems.append("the model would rotate %.1f deg" % angle)
    if fit_rms > MAX_SHAPE_CHANGE_M:
        problems.append("its shape would change by %.0f cm" % (fit_rms * 100))
    if worst > MAX_GCP_ERROR_M:
        problems.append("GCPs disagree by up to %.2f m (%s)" % (
            worst, ", ".join("%s %.2f m" % e for e in gcp_errors[:3])))
    if problems and transform_report is None and os.environ.get("PARALLAX3D_GCP_TRANSFORM_FALLBACK", "1") != "0":
        log.ODM_WARNING(
            "Quick GCP update: the GCP re-solve would bend the model (%s). Placing the first run's model on the "
            "GCPs with ONE shift / rotation / scale instead -- its shape (relative accuracy) is kept exactly."
            % "; ".join(problems))
        shutil.copyfile(backup_topo, topo)
        transform_report = _place_by_transform(tree, args, reconstruction, octx, recon, topo, backup_topo, undo)
        octx.extract_cameras(tree.path("cameras.json"), True)
        new = _centers(recon)
        common = sorted(set(old) & set(new))
        src = np.array([old[k] for k in common])
        dst = np.array([new[k] for k in common])
        s, R, t = umeyama(src, dst)
        fitted = s * src.dot(R.T) + t
        residual = np.linalg.norm(fitted - dst, axis=1)
        shift = float(np.linalg.norm(dst.mean(0) - src.mean(0)))
        angle = float(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))))
        fit_rms = float(np.sqrt(np.mean(residual ** 2)))
        problems = []
    if transform_report is not None:
        gcp_errors = sorted(transform_report["gcp_errors_m"].items(), key=lambda e: -e[1])
        problems = []
    if problems:
        undo()
        raise system.ExitException(
            "Quick GCP update stopped, nothing was changed: %s. This usually means two GCPs are the same "
            "target with different coordinates, a GCP has wrong coordinates, or a mark is on the wrong spot. "
            "Check the GCPs listed above in Edit GCP (delete or fix them) and run again." % "; ".join(problems)
        )

    moved = []
    targets = [tree.filtered_point_cloud]
    targets += glob.glob(os.path.join(tree.opensfm, "undistorted", "openmvs", "*.ply"))
    targets += glob.glob(os.path.join(tree.odm_meshing, "*.ply"))
    for path in targets:
        if os.path.isfile(path) and transform_ply(path, s, R, t):
            moved.append(os.path.relpath(path, tree.root_path))
    for path in glob.glob(os.path.join(tree.root_path, "odm_texturing*", "*.obj")):
        if transform_obj(path, s, R, t):
            moved.append(os.path.relpath(path, tree.root_path))
    # The dense stage builds its OpenMVS scene from the UNDISTORTED
    # reconstruction. Left in the old frame, a later dense re-run (rerun from
    # openmvs) produced a cloud shifted by the whole GCP correction (~3.5 m on
    # Dhyan_ultra) while every other product had been moved.
    und_rec = os.path.join(tree.opensfm, "undistorted", "reconstruction.json")
    if os.path.isfile(und_rec) and transform_reconstruction_json(und_rec, s, R, t):
        moved.append(os.path.relpath(und_rec, tree.root_path))
        # Depth maps were computed for the old camera poses: make the next
        # dense run recompute them instead of reusing them.
        stale_fp = os.path.join(tree.opensfm, "undistorted", "openmvs", "parallax_densify_settings.txt")
        if os.path.isfile(stale_fp):
            try:
                os.remove(stale_fp)
            except OSError:
                pass

    summary = {
        "gcps": len(labels),
        "marks": len(obs),
        "model_shift_m": round(shift, 3),
        "rotation_deg": round(angle, 4),
        "scale": round(s, 6),
        "camera_fit_rms_m": round(fit_rms, 4),
        "gcp_errors_m": {k: round(v, 4) for k, v in gcp_errors},
        "camera_fit_max_m": round(float(residual.max()), 4),
        "moved_products": moved,
        "mode": "transform_only" if transform_report is not None else "bundle",
    }
    if transform_report is not None:
        summary["transform"] = transform_report
    _quick_json = _lp.find(tree.root_path, "parallax3d_preview", "gcp_quick_update.json")
    os.makedirs(os.path.dirname(_quick_json), exist_ok=True)
    with open(_quick_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    log.ODM_INFO(
        "Quick GCP update: model moved %.2f m, rotated %.3f deg, scale %.5f; shape change the move cannot "
        "carry (camera fit) RMS %.1f cm, max %.1f cm. Moved %s product file(s)."
        % (shift, angle, s, summary["camera_fit_rms_m"] * 100, summary["camera_fit_max_m"] * 100, len(moved))
    )
    if summary["camera_fit_rms_m"] > 0.10:
        log.ODM_WARNING("The GCP solution changed the model's shape by more than 10 cm -- a full reprocess "
                        "will be more accurate than this quick update.")
    try:
        from opendm.gcp import GCPFile

        reconstruction.gcp = GCPFile(octx.path("gcp_list.txt"))
    except Exception:
        pass
    return summary
