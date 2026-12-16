# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Processing options screen -> what the native engine and the launcher do.

The screen (frontend/src/screens/process/procOptions.ts) sends

    {"values": {...every option...}, "changed": ["key", ...]}

`changed` lists the options the user moved away from the screen's defaults. Only
those are applied: with nothing changed the engine runs exactly as before (its
own preset values), so the default settings keep today's results and run time.

Options belong to small groups (for example "keypoint image scale" + "custom
scale"). When any option of a group is changed, the whole group is taken from
the screen, so a choice and its sub-values always travel together.

translate() returns
    overrides : engine keys for native_engine (run_native.py --options-file)
    launcher  : threads / RAM cap / CPU-only for the run
    notes     : one line per changed option saying what was done with it
"""
from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional, Tuple

# Option groups as they appear on the screen. A group is applied when any of its
# keys is in `changed`.
GROUPS: Dict[str, Tuple[str, ...]] = {
    "kp_scale": ("kpScale", "kpCustomScale"),
    "report_preview": ("reportOrthoPreview",),
    "pairs": ("pairs", "useCaptureTime", "neighbours", "useTriangulation", "useDistance", "relDistance",
              "useSimilarity", "similarityPairs", "useMtps", "mtpPairs", "timeMultiCam"),
    "geo_verified": ("geoVerified",),
    "kp_count": ("kpTarget", "kpCount"),
    "calibration": ("calMethod",),
    "internals": ("internalOpt",),
    "externals": ("externalOpt",),
    "rematch": ("rematch", "rematchOn"),
    "camera_export": ("exportCameras", "undistorted"),
    "pc_scale": ("pcScale",),
    "multiscale": ("multiscale",),
    "pc_density": ("pcDensity",),
    "min_matches": ("minMatches",),
    "classify": ("classify",),
    "pc_export": ("exLas", "exLaz", "exPly", "exXyz", "xyzDelimiter", "pcMerge"),
    "mesh_settings": ("meshRes", "octree", "textureSize", "decimation", "maxTriangles", "decimStrategy"),
    "color_balance": ("colorBalance",),
    "mesh_export": ("meshPly", "meshFbx", "meshDxf", "meshObj", "meshTiled", "mesh3dPdf"),
    "match_window": ("matchWindow",),
    "bands": ("pcBands", "geoBands", "texBands"),
    "areas": ("useProcArea", "useAnnotations"),
    "depth_limit": ("limitDepth",),
    "density_divider": ("densityDivider",),
    "resolution": ("resMode", "gsdMult", "resCm"),
    "noise": ("noiseFilter",),
    "smoothing": ("surfaceSmooth", "smoothType"),
    "dsm_method": ("dsmMethod",),
    "merge_tiles": ("dsmMerge", "orthoMerge", "dtmMerge", "pcMerge"),
    "ortho_noalpha": ("orthoNoAlpha",),
    "kml_tiles": ("kmlTiles",),
    "grid_dsm": ("gridDsm", "gridXyz", "gridLas", "gridLaz", "gridSpacing"),
    "dtm_res": ("dtmMult",),
    "contour_params": ("cInterval", "cRes", "cMinLine"),
    "contour_formats": ("cShp", "cPdf", "cDxf", "cGeojson"),
    "radiometry": ("correction", "reflectance", "reflectMult", "reflectMerge"),
    "indices": ("indices", "idxTif", "idxGrid", "idxGridSize"),
    "threads": ("threadPct",),
    "ram": ("ramPct",),
    "gpu": ("useGpu",),
    "initial_step": ("stepInitial",),
}

# Options handled elsewhere (the output selection, the screen itself, or the
# app's own notifications) -- never engine settings.
UI_ONLY = {"advanced", "stepDense", "stepDsm", "mesh", "dsmTif", "orthoTif", "dtmTif", "contours",
           "skyMask", "sound", "desktopNote", "email", "emailAddr", "notifyError"}


def _num(v: Any, default: float) -> float:
    try:
        x = float(v)
        return x if math.isfinite(x) else default
    except (TypeError, ValueError):
        return default


def _int(v: Any, default: int) -> int:
    return int(round(_num(v, default)))


def _scale(text: Any) -> Optional[float]:
    """'1/2' -> 0.5, '2' -> 2.0, '0.25' -> 0.25"""
    s = str(text).strip()
    try:
        if "/" in s:
            a, b = s.split("/", 1)
            return float(a) / float(b)
        return float(s)
    except (ValueError, ZeroDivisionError):
        return None


def parse_payload(payload: Optional[dict]) -> Tuple[Dict[str, Any], List[str]]:
    if not isinstance(payload, dict):
        return {}, []
    values = payload.get("values") if isinstance(payload.get("values"), dict) else {}
    changed = [str(k) for k in (payload.get("changed") or []) if isinstance(k, str)]
    return dict(values), changed


def translate(payload: Optional[dict], cpu_threads: Optional[int] = None,
              ram_total_gb: Optional[float] = None) -> Tuple[Dict[str, Any], Dict[str, Any], List[str]]:
    v, changed = parse_payload(payload)
    ch = set(changed)
    ov: Dict[str, Any] = {}
    launch: Dict[str, Any] = {}
    notes: List[str] = []
    if not ch:
        return ov, launch, notes

    def on(group: str) -> bool:
        return any(k in ch for k in GROUPS[group])

    def note(text: str) -> None:
        notes.append(text)

    # ---------------- 1. Initial processing ----------------
    if on("initial_step") and v.get("stepInitial") is False:
        ov["reuse_sfm"] = True
        note("Initial processing switched off: the camera solution of the last run is reused.")

    if on("kp_scale"):
        mode = v.get("kpScale")
        if mode == "rapid":
            ov["sfm_scale"] = 0.25
            note("Keypoints image scale Rapid: keypoints found on quarter-size photos (faster, less accurate).")
        elif mode == "custom":
            s = _scale(v.get("kpCustomScale"))
            if s is None or s <= 0:
                note("Keypoints image scale Custom: unreadable scale, the preset size is kept.")
            elif s >= 1:
                ov["sfm_scale"] = 1.0
                note("Keypoints image scale Custom %s: keypoints found on the original photos%s."
                     % (v.get("kpCustomScale"), "" if s == 1 else " (photos are never enlarged)"))
            else:
                ov["sfm_scale"] = s
                note("Keypoints image scale Custom: keypoints found on photos at %g of their size." % s)
        else:
            note("Keypoints image scale Full: the preset's own working size is kept.")

    if on("kp_count"):
        if v.get("kpTarget") == "custom":
            n = max(1000, min(200000, _int(v.get("kpCount"), 10000)))
            ov["sfm_features"] = n
            note("Targeted number of keypoints: %d per photo." % n)
        else:
            note("Targeted number of keypoints Automatic: the preset's own number is used.")

    if on("pairs"):
        mode = v.get("pairs")
        if mode == "free":
            ov["pair_mode"] = "free"
            note("Matching image pairs: Free flight or terrestrial (more neighbours per photo, wider search).")
        elif mode == "custom":
            ov["pair_mode"] = "custom"
            ov["pair_use_time"] = bool(v.get("useCaptureTime"))
            ov["pair_time_neighbours"] = max(1, min(50, _int(v.get("neighbours"), 1)))
            ov["pair_use_geo"] = bool(v.get("useTriangulation"))
            ov["pair_use_distance"] = bool(v.get("useDistance"))
            ov["pair_rel_distance"] = max(0.0, _num(v.get("relDistance"), 0.0))
            ov["pair_similarity"] = max(1, min(50, _int(v.get("similarityPairs"), 1))) if v.get("useSimilarity") else 0
            ov["pair_multicam_time"] = bool(v.get("timeMultiCam"))
            parts = []
            if ov["pair_use_time"]:
                parts.append("capture time (%d neighbours)" % ov["pair_time_neighbours"])
            if ov["pair_use_geo"]:
                parts.append("triangulation of the photo positions")
            if ov["pair_use_distance"]:
                parts.append("distance (%g x photo spacing)" % ov["pair_rel_distance"])
            if ov["pair_similarity"]:
                parts.append("image similarity (%d per photo)" % ov["pair_similarity"])
            if ov["pair_multicam_time"]:
                parts.append("time between cameras")
            note("Matching image pairs Custom: " + (", ".join(parts) if parts else "nothing ticked, the preset pairs are used") + ".")
            if v.get("useMtps"):
                note("Use MTPs: this project has no manual tie points, so no MTP pairs are added.")
        else:
            note("Matching image pairs Aerial grid or corridor: the preset pairs are used.")

    if on("geo_verified") and not v.get("geoVerified"):
        note("Geometrically verified matching cannot be switched off: every match is checked against the two-photo geometry.")

    if on("calibration"):
        m = v.get("calMethod")
        if m == "alternative":
            ov["mapper_relaxed"] = True
            note("Calibration method Alternative: looser start and registration limits for flat, low-texture aerial photos.")
        elif m == "standard":
            note("Calibration method Standard: same calibration as Accurate (photo GPS is always used to place the model).")

    if on("internals"):
        m = v.get("internalOpt")
        if m == "none":
            ov["refine_focal"] = False
            ov["refine_extra"] = False
            note("Internal parameters None: the lens is kept as the EXIF focal length (no calibration).")
        elif m == "leading":
            ov["refine_focal"] = True
            ov["refine_extra"] = False
            note("Internal parameters Leading: only the focal length is calibrated.")
        elif m == "all_prior":
            note("Internal parameters All prior: same as All (focal length and lens distortion are calibrated).")

    if on("externals") and v.get("externalOpt") != "all":
        note("External parameters %s: not available; camera positions and orientations are always solved."
             % ("None" if v.get("externalOpt") == "none" else "Orientation"))

    if on("rematch"):
        note("Rematch: the native engine builds its photo pairs once from GPS (and the options above); there is no separate rematch pass.")

    if on("camera_export"):
        if v.get("exportCameras"):
            ov["export_cameras"] = True
        if v.get("undistorted"):
            ov["export_undistorted"] = True
        what = [w for w, k in (("camera internals and externals", "exportCameras"), ("undistorted photos", "undistorted")) if v.get(k)]
        note("Export: " + (", ".join(what) if what else "nothing") + ".")

    if on("report_preview") and v.get("reportOrthoPreview") is False:
        ov["report_ortho_preview"] = False
        note("Quality report without the orthomosaic preview.")

    # ---------------- 2. Point cloud and mesh ----------------
    if on("pc_scale"):
        s = _scale(v.get("pcScale"))
        if s:
            ov["dense_scale"] = min(1.0, s)
            note("Point cloud image scale %s." % v.get("pcScale"))

    if on("multiscale"):
        ov["dense_half_fill"] = bool(v.get("multiscale"))
        note("Multiscale %s." % ("on" if v.get("multiscale") else "off"))

    if on("pc_density"):
        d = v.get("pcDensity")
        if d == "high":
            ov["vox_scale"] = 0.5
            note("Point density High: finer merge grid, more points (slower).")
        elif d == "low":
            ov["vox_scale"] = 2.0
            note("Point density Low: coarser merge grid, fewer points (faster).")

    if on("min_matches"):
        m = max(2, min(6, _int(v.get("minMatches"), 3)))
        ov["support"] = m - 1
        note("Minimum number of matches: %d photos per point." % m)

    if on("classify"):
        note("Classify point cloud: the dense cloud keeps measured / filled point classes; ground is separated in the DTM step.")

    if on("pc_export"):
        if v.get("exLas"):
            ov["export_las"] = True
        if v.get("exXyz"):
            ov["export_xyz"] = str(v.get("xyzDelimiter") or "space")
        note("Point cloud export: LAZ and PLY are always written%s." %
             ("".join([", plus LAS" if v.get("exLas") else "", (", plus XYZ (%s)" % (v.get("xyzDelimiter") or "space")) if v.get("exXyz") else ""])))

    if on("mesh_settings"):
        r = v.get("meshRes")
        if r == "high":
            ov["mesh_octree"] = 12
            ov["mesh_face_scale"] = 2.0
            note("3D mesh High resolution: octree depth 12, twice the triangles.")
        elif r == "low":
            ov["mesh_octree"] = 10
            ov["mesh_face_scale"] = 0.5
            note("3D mesh Low resolution: octree depth 10, half the triangles.")
        elif r == "custom":
            ov["mesh_octree"] = max(5, min(20, _int(v.get("octree"), 12)))
            ov["texture_size"] = max(1024, min(16384, _int(v.get("textureSize"), 8192)))
            if v.get("decimation") == "qualitative":
                ov["mesh_face_scale"] = 0.5 if v.get("decimStrategy") == "aggressive" else 1.0
                note("3D mesh Custom: octree depth %d, texture %d px, qualitative decimation (%s)."
                     % (ov["mesh_octree"], ov["texture_size"], v.get("decimStrategy")))
            else:
                ov["mesh_faces"] = max(10000, _int(v.get("maxTriangles"), 1000000))
                note("3D mesh Custom: octree depth %d, texture %d px, at most %d triangles."
                     % (ov["mesh_octree"], ov["texture_size"], ov["mesh_faces"]))

    if on("color_balance") and v.get("colorBalance") is False:
        ov["texture_color_balance"] = False
        note("Texture colour balancing off.")

    if on("mesh_export"):
        if v.get("meshDxf"):
            ov["export_mesh_dxf"] = True
        missing = [n for n, k in (("FBX", "meshFbx"), ("3D PDF", "mesh3dPdf"), ("tiled texture", "meshTiled")) if v.get(k)]
        note("3D mesh export: OBJ (textured) and PLY are always written%s%s." % (
            ", plus DXF" if v.get("meshDxf") else "",
            ("; not available: " + ", ".join(missing)) if missing else ""))

    if on("match_window"):
        w = _int(v.get("matchWindow"), 7)
        if w in (7, 9):
            ov["sgm_block"] = w
            note("Matching window size %d x %d pixels." % (w, w))

    if on("bands"):
        note("Image groups: RGB photos are always used as Red, Green and Blue; other bands need a multispectral camera.")
    if on("areas"):
        note("Processing area / annotations: none are defined in this project, nothing to apply.")

    if on("depth_limit"):
        ov["depth_limit"] = bool(v.get("limitDepth"))
        note("Limit camera depth automatically %s." % ("on" if v.get("limitDepth") else "off"))

    if on("density_divider"):
        d = max(1, min(5, _int(v.get("densityDivider"), 1)))
        if d > 1:
            ov["mesh_density_divider"] = d
        note("Mesh sample density divider %d." % d)

    # ---------------- 3. DSM, orthomosaic and index ----------------
    if on("resolution"):
        if v.get("resMode") == "custom":
            cm = max(0.5, min(500.0, _num(v.get("resCm"), 5.0)))
            ov["ortho_res_abs"] = cm / 100.0
            ov["dsm_res_abs"] = cm / 100.0
            note("Resolution Custom: DSM and orthomosaic at %g cm/px." % cm)
        else:
            mult = max(1.0, min(20.0, _num(v.get("gsdMult"), 1.0)))
            ov["ortho_factor"] = mult
            ov["dsm_gsd_mult"] = mult
            note("Resolution Automatic: DSM and orthomosaic at %g x GSD." % mult)

    if on("noise"):
        ov["dsm_despike"] = bool(v.get("noiseFilter"))
        note("DSM noise filtering %s." % ("on" if v.get("noiseFilter") else "off"))

    if on("smoothing"):
        ov["dsm_smooth"] = str(v.get("smoothType") or "sharp") if v.get("surfaceSmooth") else "none"
        note("DSM surface smoothing: %s." % ov["dsm_smooth"])

    if on("dsm_method") and v.get("dsmMethod") == "triangulation":
        ov["dsm_method"] = "triangulation"
        note("DSM method Triangulation: gaps are filled by linear interpolation across a triangulation.")

    if on("merge_tiles"):
        note("Merge tiles: the DSM, DTM, orthomosaic and point cloud are always written as one file each.")

    if on("ortho_noalpha") and v.get("orthoNoAlpha"):
        ov["export_ortho_noalpha"] = True
        note("Extra orthomosaic GeoTIFF without transparency.")

    if on("kml_tiles") and v.get("kmlTiles"):
        ov["export_tiles"] = True
        note("Google Maps tiles of the orthomosaic (the KMZ / KML is always written).")

    if on("grid_dsm"):
        if v.get("gridDsm"):
            fmts = [f for f, k in (("xyz", "gridXyz"), ("las", "gridLas"), ("laz", "gridLaz")) if v.get(k)]
            sp = max(1.0, _num(v.get("gridSpacing"), 100.0))
            if fmts:
                ov["export_grid_dsm"] = {"formats": fmts, "spacing_m": sp / 100.0}
                note("Grid DSM every %g cm as %s." % (sp, ", ".join(f.upper() for f in fmts)))
            else:
                note("Grid DSM: no format ticked, nothing written.")

    if on("dtm_res"):
        m = max(1.0, min(50.0, _num(v.get("dtmMult"), 5.0)))
        ov["dtm_gsd_mult"] = m
        note("DTM resolution %g x GSD." % m)

    if on("contour_params"):
        ov["contour_interval"] = max(0.01, _num(v.get("cInterval"), 1.0))
        ov["contour_res_m"] = max(0.01, _num(v.get("cRes"), 100.0) / 100.0)
        ov["contour_min_vertices"] = max(2, _int(v.get("cMinLine"), 20))
        note("Contour lines every %g m, from a %g cm grid, lines of at least %d vertices."
             % (ov["contour_interval"], ov["contour_res_m"] * 100, ov["contour_min_vertices"]))

    if on("contour_formats"):
        fmts = [f for f, k in (("shp", "cShp"), ("pdf", "cPdf"), ("dxf", "cDxf")) if v.get(k)]
        if fmts:
            ov["export_contours"] = fmts
        note("Contour export: GeoJSON is always written%s." % ((", plus " + ", ".join(f.upper() for f in fmts)) if fmts else ""))

    if on("radiometry"):
        if v.get("correction") not in (None, "none"):
            note("Radiometric correction needs a multispectral camera with calibration data; not applied to RGB photos.")
        if v.get("reflectance"):
            note("Reflectance map needs a multispectral camera with calibration data; not made for RGB photos.")

    if on("indices"):
        idx = [str(i) for i in (v.get("indices") or []) if str(i) in ("vari", "gli", "tgi")]
        skipped = [str(i).upper() for i in (v.get("indices") or []) if str(i) not in ("vari", "gli", "tgi")]
        if idx and (v.get("idxTif") or v.get("idxGrid")):
            ov["export_indices"] = {"indices": idx, "tif": bool(v.get("idxTif")), "grid": bool(v.get("idxGrid")),
                                    "grid_m": max(0.01, _num(v.get("idxGridSize"), 100.0) / 100.0)}
        note("Index maps: %s%s." % (", ".join(i.upper() for i in idx) if idx else "none",
                                     ("; needs NIR / red edge: " + ", ".join(skipped)) if skipped else ""))

    # ---------------- Resources ----------------
    if on("threads"):
        pct = max(10, min(100, _int(v.get("threadPct"), 80)))
        if cpu_threads:
            launch["max_concurrency"] = max(1, int(round(cpu_threads * pct / 100.0)))
            note("CPU threads: %d of %d (%d%%)." % (launch["max_concurrency"], cpu_threads, pct))
    if on("ram"):
        pct = max(20, min(100, _int(v.get("ramPct"), 85)))
        if ram_total_gb:
            launch["ram_cap_gb"] = round(ram_total_gb * pct / 100.0, 1)
            note("Memory: at most %.1f GB (%d%%)." % (launch["ram_cap_gb"], pct))
    if on("gpu") and v.get("useGpu") is False:
        launch["compute_mode"] = "cpu"
        note("GPU switched off for this run: CPU only.")

    return ov, launch, notes

