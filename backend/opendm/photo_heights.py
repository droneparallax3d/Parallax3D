# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Photo GPS heights: which height system they are in, and bringing them into
the project's height system before the cameras are solved.

h = H + N. A PPK trajectory (RTKLIB, standard GNSS software, Parallax3D's own PPK) gives
WGS84 *ellipsoidal* heights h; survey GCP "Elevation" columns and many drone
EXIF altitudes are *orthometric* heights H above a geoid (EGM2008 / EGM96).
The project's height system (opendm/height_datum.py, the "Photo GPS Heights"
card) says which system the GCPs and all outputs use. When the photos were
recorded in another system the GPS priors sit tens of metres away from the
GCPs vertically -- the bundle adjustment then has to fight a ~50 m conflict and
the GPS-only result is that far off. So, while the photo list (images.json) is
built, every photo altitude is converted into the project's system with the
geoid grid; the photos and their EXIF are never touched.

Files (all under <dataset>/parallax3d_preview/):
  photo_heights.json          what the recorded photo heights are (optional;
                              otherwise detected, see detect_source)
  photo_heights_applied.json  what the last photo-list build did; the launcher
                              compares it with the wanted conversion and
                              rebuilds the photo list when they differ.
  gcp_heights_applied.json    what the last GCP file handed to the solve got;
                              the launcher re-solves with the GCPs when it
                              differs from what the project now needs.

The GCP heights are brought into the same system (gcp_plan / apply_to_gcp_file)
on the copy of the GCP file the solve reads, so photos and GCPs always share
one height frame whatever order they were added in.

Geoid grids: backend/data/geoid/us_nga_egm08_25.tif (EGM2008, 2.5') and
us_nga_egm96_15.tif (EGM96, 15'), the official PROJ-data grids, sampled
bilinearly -- offline, no network. No grid means no conversion and a warning,
never a guessed undulation.
"""

from __future__ import annotations

import json
import math
import os
from opendm import layout_paths as _lp
from datetime import datetime, timezone
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

SOURCE_FILE = os.path.join("parallax3d_preview", "photo_heights.json")
APPLIED_FILE = os.path.join("parallax3d_preview", "photo_heights_applied.json")

_GRID_FILES = {"EGM2008": "us_nga_egm08_25.tif", "EGM96": "us_nga_egm96_15.tif"}
_BACKEND_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Parallax3D writes this into the EXIF ImageDescription of every photo it
# geotags (geotag/service.py write_exif_gps); those altitudes come from a PPK
# trajectory.
_PARALLAX3D_GEOTAG_MARK = "Parallax3D attitude"


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _read_json(path: str) -> Optional[Dict[str, Any]]:
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else None
    except Exception:
        return None


def _write_json(path: str, data: Dict[str, Any]) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)
    os.replace(tmp, path)


# --------------------------------------------------------------------------
# Geoid undulation N from the local PROJ-data grids
# --------------------------------------------------------------------------

def grid_path(model: str) -> Optional[str]:
    name = _GRID_FILES.get(str(model or "").upper())
    if not name:
        return None
    candidates = [os.path.join(_BACKEND_ROOT, "data", "geoid", name)]
    try:
        import pyproj

        candidates.append(os.path.join(pyproj.datadir.get_data_dir(), name))
    except Exception:
        pass
    for path in candidates:
        if os.path.isfile(path):
            return path
    return None


def undulations(lonlats: Sequence[Tuple[float, float]], model: str) -> Optional[List[float]]:
    """N (ellipsoidal minus orthometric height, metres) at each lon/lat on the
    `model` geoid, bilinear on the grid. None when the grid is missing or a
    value is not plausible -- never a guess."""
    path = grid_path(model)
    if not path or not lonlats:
        return None
    try:
        import rasterio
        from rasterio.windows import Window
    except Exception:
        return None
    values: List[float] = []
    try:
        with rasterio.open(path) as ds:
            t = ds.transform
            dx, dy = t.a, t.e
            # Grid values sit at pixel centres.
            x0, y0 = t.c + dx / 2.0, t.f + dy / 2.0
            for lon, lat in lonlats:
                lon = ((float(lon) + 180.0) % 360.0) - 180.0
                fx = (lon - x0) / dx
                fy = (float(lat) - y0) / dy
                c0, r0 = int(math.floor(fx)), int(math.floor(fy))
                c0 = max(0, min(ds.width - 2, c0))
                r0 = max(0, min(ds.height - 2, r0))
                block = ds.read(1, window=Window(c0, r0, 2, 2)).astype(float)
                ax = min(max(fx - c0, 0.0), 1.0)
                ay = min(max(fy - r0, 0.0), 1.0)
                n = (block[0, 0] * (1 - ax) * (1 - ay) + block[0, 1] * ax * (1 - ay)
                     + block[1, 0] * (1 - ax) * ay + block[1, 1] * ax * ay)
                if not math.isfinite(n) or abs(n) > 150.0:
                    return None
                values.append(float(n))
    except Exception:
        return None
    return values


# --------------------------------------------------------------------------
# Which system are the recorded photo heights in?
# --------------------------------------------------------------------------

def _pos_header_system(pos_path: str) -> Optional[Dict[str, Any]]:
    """RTKLIB .pos header: 'lat/lon/height=WGS84/ellipsoidal' or '/geodetic'."""
    try:
        with open(pos_path, "r", encoding="utf-8", errors="replace") as handle:
            for _ in range(80):
                line = handle.readline()
                if not line:
                    break
                low = line.lower()
                if "height=" in low and "wgs84" in low:
                    if "ellipsoidal" in low:
                        return {"system": "ellipsoidal", "geoid_model": None,
                                "source": "PPK %s, WGS84 ellipsoidal" % os.path.basename(pos_path)}
                    if "geodetic" in low:
                        # RTKLIB 'geodetic' heights use its built-in EGM96 geoid.
                        return {"system": "orthometric", "geoid_model": "EGM96",
                                "source": "PPK %s, geodetic (EGM96)" % os.path.basename(pos_path)}
    except OSError:
        return None
    return None


def _image_names_from_geo(root: str, limit: int = 3) -> List[str]:
    names: List[str] = []
    try:
        with open(os.path.join(root, "geo.txt"), "r", encoding="utf-8", errors="replace") as handle:
            handle.readline()
            for line in handle:
                parts = line.split()
                if len(parts) >= 4:
                    names.append(parts[0])
                if len(names) >= limit:
                    break
    except OSError:
        pass
    return names


def _geotagged_by_parallax3d(root: str) -> bool:
    try:
        from PIL import Image
    except Exception:
        return False
    from opendm import project_images

    images = project_images.images_dir(root)
    for name in _image_names_from_geo(root):
        path = os.path.join(images, name)
        if not os.path.isfile(path):
            continue
        try:
            with Image.open(path) as im:
                desc = im.getexif().get(270)
        except Exception:
            continue
        if isinstance(desc, bytes):
            desc = desc.decode("utf-8", errors="ignore")
        if isinstance(desc, str) and desc.startswith(_PARALLAX3D_GEOTAG_MARK):
            return True
    return False


def write_source(root: str, system: str, geoid_model: Optional[str], source: str) -> Dict[str, Any]:
    data = {"system": system, "geoid_model": geoid_model if system == "orthometric" else None,
            "source": source, "updated_at": _now()}
    _write_json(_lp.find(root, SOURCE_FILE), data)
    return data


def detect_source(root: str) -> Dict[str, Any]:
    """The height system of the photos' recorded GPS altitudes.

    1. parallax3d_preview/photo_heights.json (written when it is known);
    2. the PPK trajectory saved with the project (its .pos header);
    3. photos geotagged by Parallax3D from a PPK trajectory -> WGS84 ellipsoidal;
    4. otherwise unknown: nothing is converted (drone EXIF altitudes are not
       reliably documented, so they are used as recorded).
    """
    saved = _read_json(_lp.find(root, SOURCE_FILE))
    if saved and saved.get("system") in ("ellipsoidal", "orthometric"):
        return {"known": True, **saved}
    session = _read_json(_lp.find(root, "parallax3d_preview", "project_session.json")) or {}
    pos = ((session.get("gnss") or {}).get("pos_path") or "").strip()
    if pos and os.path.isfile(pos) and os.path.isfile(os.path.join(root, "geo.txt")) and _geotagged_by_parallax3d(root):
        found = _pos_header_system(pos)
        if found:
            return {"known": True, **found}
    if os.path.isfile(os.path.join(root, "geo.txt")) and _geotagged_by_parallax3d(root):
        return {"known": True, "system": "ellipsoidal", "geoid_model": None,
                "source": "Parallax3D PPK geotags, WGS84 ellipsoidal"}
    return {"known": False, "system": None, "geoid_model": None,
            "source": "not known (photo altitudes used as recorded)"}


def infer_source_from_gcp_run(root: str) -> Optional[Dict[str, Any]]:
    """Photos from any drone or geotagging tool whose height system is not
    documented: when the GCP file stated its own system (the import converted
    or confirmed it) and a GCP-controlled run exists, the GPS residual bias of
    that run tells the photos' system -- ~0: the same as the GCPs, ~ +/-N:
    the other one. Saved to photo_heights.json so later runs do not re-judge
    it on residuals that already include a conversion."""
    meta = _read_json(_lp.find(root, "parallax3d_preview", "gcp_import_meta.json")) or {}
    height = meta.get("height") or {}
    sources = set((height.get("height_sources") or {}).keys())
    if not (sources and sources <= _KNOWN_GCP_SOURCES and height.get("photo_height_datum")):
        return None
    # The GCP heights are brought into the project's height system before the
    # solve (apply_to_gcp_file), so a GCP-controlled model sits in that system.
    gcp_system, gcp_model = _system_of(_setting_label(root))
    gcp_model = gcp_model or "EGM2008"
    applied = read_applied(root)
    if applied and applied.get("converted"):
        return None  # residuals already on converted priors
    summary = _read_json(_lp.find(root, "odm_georeferencing", "gps_residuals_summary.json")) or {}
    bias = (summary.get("gps_bias_m") or {}).get("z")
    if not summary.get("gcp_controlled") or not isinstance(bias, (int, float)):
        return None
    site = _site_lonlat(root)
    n_list = undulations([site], "EGM2008") if site else None
    if not n_list:
        return None
    n = n_list[0]
    # opt - gps with GCPs orthometric and photos ellipsoidal -> -N; reverse -> +N.
    expected_other = -n if gcp_system == "orthometric" else n
    verdict = _classify(float(bias), expected_other)
    if verdict is None:
        return None
    if verdict == "same":
        system, model = gcp_system, (gcp_model if gcp_system == "orthometric" else None)
    elif gcp_system == "orthometric":
        system, model = "ellipsoidal", None
    else:
        # Undocumented orthometric drone altitudes: EGM96 is what most drone
        # firmwares use for "MSL" altitude.
        system, model = "orthometric", "EGM96"
    how = "judged from the last GCP run: GPS bias %.1f m vs geoid undulation %.1f m" % (bias, n)
    saved = write_source(root, system, model, how)
    return {"known": True, **saved}


# --------------------------------------------------------------------------
# Which system are the GCP heights in?
# --------------------------------------------------------------------------

GCP_SYSTEM_FILE = os.path.join("parallax3d_preview", "gcp_height_system.json")
_KNOWN_GCP_SOURCES = {"ellipsoidal_column", "elevation_column", "converted_file_undulation",
                      "converted_geoid_grid", "converted_geoid_model"}


def _gcp_stamp(root: str) -> Optional[str]:
    parts = []
    for rel in ("gcp_list.txt", os.path.join("parallax3d_preview", "gcp_import_meta.json")):
        path = _lp.find(root, rel)
        if os.path.isfile(path):
            st = os.stat(path)
            parts.append("%s:%d" % (rel, int(st.st_mtime)))
    return "|".join(parts) if parts else None


def _has_gcp_marks(root: str) -> bool:
    try:
        with open(os.path.join(root, "gcp_list.txt"), "r", encoding="utf-8", errors="replace") as handle:
            for line in handle:
                parts = line.split()
                if len(parts) >= 6 and not line.lstrip().startswith("#"):
                    try:
                        [float(v) for v in parts[:5]]
                        return True
                    except ValueError:
                        continue
    except OSError:
        pass
    return False


def _site_lonlat(root: str) -> Optional[Tuple[float, float]]:
    lons, lats = [], []
    try:
        with open(os.path.join(root, "geo.txt"), "r", encoding="utf-8", errors="replace") as handle:
            handle.readline()
            for line in handle:
                parts = line.split()
                if len(parts) >= 3:
                    try:
                        lons.append(float(parts[1]))
                        lats.append(float(parts[2]))
                    except ValueError:
                        continue
    except OSError:
        return None
    if not lons:
        return None
    lons.sort()
    lats.sort()
    return lons[len(lons) // 2], lats[len(lats) // 2]


def _classify(observed: float, expected_other: float) -> Optional[str]:
    """'same' when the observed vertical offset is ~0, 'other' when it is ~the
    geoid undulation; None when neither explains it."""
    limit = 0.4 * abs(expected_other)
    if abs(observed) < limit and abs(observed) < abs(observed - expected_other):
        return "same"
    if abs(observed - expected_other) < limit:
        return "other"
    return None


def _system_of(label: str) -> Tuple[Optional[str], Optional[str]]:
    if label.startswith("orthometric"):
        return "orthometric", label.split("/", 1)[1] if "/" in label else "EGM2008"
    if label == "ellipsoidal":
        return "ellipsoidal", None
    return None, None


def _project_orthometric_label(root: str) -> str:
    """'orthometric/<model>' with the project's geoid model (EGM2008 default):
    a GCP file that does not state its height system is read in the project's
    system, so when its heights are orthometric they are on that model."""
    try:
        from opendm import height_datum

        return "orthometric/%s" % (height_datum.read(root).get("geoid_model") or "EGM2008")
    except Exception:
        return "orthometric/EGM2008"


def _median(values: List[float]) -> Optional[float]:
    values = sorted(v for v in values if v is not None and math.isfinite(v))
    if not values:
        return None
    mid = len(values) // 2
    return values[mid] if len(values) % 2 else 0.5 * (values[mid - 1] + values[mid])


def _flying_height_above_ground(root: str) -> Optional[float]:
    """Median camera height above the reconstructed ground (metres), from
    the last OpenSfM solution. Only height DIFFERENCES inside the model are
    used, so it does not matter which frame or height system the model is in."""
    for rel in ("reconstruction.topocentric.json", "reconstruction.json"):
        data = _read_json_any(_lp.find(root, "opensfm", rel))
        if not data:
            continue
        rec = data[0] if isinstance(data, list) and data else data
        if not isinstance(rec, dict):
            continue
        cams: List[float] = []
        for shot in (rec.get("shots") or {}).values():
            try:
                r = [float(v) for v in shot["rotation"]]
                t = [float(v) for v in shot["translation"]]
            except (KeyError, TypeError, ValueError):
                continue
            theta = math.sqrt(sum(v * v for v in r))
            if theta < 1e-12:
                rot = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
            else:
                k = [v / theta for v in r]
                c, s_, v_ = math.cos(theta), math.sin(theta), 1 - math.cos(theta)
                rot = [
                    [c + k[0] * k[0] * v_, k[0] * k[1] * v_ - k[2] * s_, k[0] * k[2] * v_ + k[1] * s_],
                    [k[1] * k[0] * v_ + k[2] * s_, c + k[1] * k[1] * v_, k[1] * k[2] * v_ - k[0] * s_],
                    [k[2] * k[0] * v_ - k[1] * s_, k[2] * k[1] * v_ + k[0] * s_, c + k[2] * k[2] * v_],
                ]
            # camera centre = -R^T t; only its height is needed
            cams.append(-(rot[0][2] * t[0] + rot[1][2] * t[1] + rot[2][2] * t[2]))
        ground = [float(pt["coordinates"][2]) for pt in (rec.get("points") or {}).values()
                  if isinstance(pt, dict) and len(pt.get("coordinates") or []) >= 3]
        cam_z, ground_z = _median(cams), _median(ground)
        if cam_z is not None and ground_z is not None and len(ground) >= 50 and cam_z - ground_z > 5.0:
            return cam_z - ground_z
    return None


def _read_json_any(path: str) -> Any:
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def _photo_altitude_median(root: str) -> Optional[float]:
    alts: List[float] = []
    try:
        with open(os.path.join(root, "geo.txt"), "r", encoding="utf-8", errors="replace") as handle:
            handle.readline()
            for line in handle:
                parts = line.split()
                if len(parts) >= 4:
                    try:
                        alts.append(float(parts[3]))
                    except ValueError:
                        continue
    except OSError:
        return None
    return _median(alts)


def _gcp_survey_height_median(root: str) -> Optional[float]:
    heights: Dict[str, float] = {}
    try:
        with open(os.path.join(root, "gcp_list.txt"), "r", encoding="utf-8", errors="replace") as handle:
            for line in handle:
                parts = line.split()
                if len(parts) < 6 or line.lstrip().startswith("#"):
                    continue
                try:
                    z = float(parts[2])
                    float(parts[0]), float(parts[1])
                except ValueError:
                    continue
                heights[parts[6] if len(parts) > 6 else "%s,%s" % (parts[0], parts[1])] = z
    except OSError:
        return None
    return _median(list(heights.values()))


def _gcp_system_evidence(root: str, photo_label: str) -> Tuple[Optional[str], str]:
    """The GCPs' height system label, judged from what the last runs show:

    * a GCP-controlled run: the cameras sit in the GCPs' system, so the GPS
      residual bias is ~0 when the GPS priors were in the same system and
      ~the geoid undulation when not;
    * a GPS-only run with GCP marks: the marked targets sit in the photos'
      system, so (survey height - marked height) tells the same thing.
    The drone GPS error itself is a few metres, the undulation tens of metres,
    so the two cases are far apart; anything in between stays undecided.
    """
    site = _site_lonlat(root)
    if site is None:
        return None, "no photo positions"
    n_list = undulations([site], "EGM2008")
    if not n_list:
        return None, "geoid grid missing"
    n = n_list[0]
    photo_system, _ = _system_of(photo_label)
    if photo_system is None:
        return None, "photo height system unknown"
    ortho_label = _project_orthometric_label(root)
    other_label = ortho_label if photo_system == "ellipsoidal" else "ellipsoidal"

    # 0. Geometry only, valid after any run: the ground under the photos is
    # at (photo GPS height - flying height above ground); the GCPs lie on
    # that ground. Their difference is ~0 in the same height system and ~N
    # in the other. Flying height comes from height differences inside the
    # model, so a bent or GCP-pulled solution still gives it to a few metres
    # -- far finer than the tens of metres between the two systems.
    agl = _flying_height_above_ground(root)
    photo_alt = _photo_altitude_median(root)
    gcp_z = _gcp_survey_height_median(root)
    if agl is not None and photo_alt is not None and gcp_z is not None and abs(n) >= 5.0:
        diff = gcp_z - (photo_alt - agl)
        # GCP orthometric with ellipsoidal photos: H = h - N -> diff = -N.
        expected_other = -n if photo_system == "ellipsoidal" else n
        # Strict: a wrong base-station height shifts every PPK height by the
        # same amount (25 m measured on one dataset) and lands between the two
        # cases. Decide only when the offset is clearly one of them; otherwise
        # leave it undecided -- the GPS-bias compensation in the bundle absorbs
        # the offset either way, and a wrong guess would add N on top of it.
        tol = max(5.0, 0.2 * abs(n))
        if abs(diff) <= tol:
            verdict = "same"
        elif abs(diff - expected_other) <= tol:
            verdict = "other"
        else:
            verdict = None
        if verdict:
            return (photo_label if verdict == "same" else other_label,
                    "GCP heights %.1f m from the ground under the photos (photo GPS %.1f m - flying height %.1f m)"
                    " vs N %.1f m" % (diff, photo_alt, agl, n))
        return None, ("GCP heights are %.1f m from the ground under the photos -- neither the same height system "
                      "(~0) nor the other one (~%.1f m); the PPK base coordinate is probably off by that much"
                      % (diff, expected_other))

    # 1. GCP-controlled run: residuals on the priors that run used.
    summary = _read_json(_lp.find(root, "odm_georeferencing", "gps_residuals_summary.json")) or {}
    bias = (summary.get("gps_bias_m") or {}).get("z")
    if summary.get("gcp_controlled") and isinstance(bias, (int, float)):
        prior_label = photo_label
        applied = read_applied(root)
        res_path = _lp.find(root, "odm_georeferencing", "gps_residuals_summary.json")
        app_path = _lp.find(root, APPLIED_FILE)
        if applied and applied.get("converted") and os.path.isfile(app_path) \
                and os.path.getmtime(app_path) <= os.path.getmtime(res_path):
            prior_label = applied.get("to") or photo_label
        prior_system, _ = _system_of(prior_label)
        # opt - gps: GCP orthometric + priors ellipsoidal -> -N; the reverse -> +N.
        expected_other = -n if prior_system == "ellipsoidal" else n
        verdict = _classify(float(bias), expected_other)
        if verdict:
            label = prior_label if verdict == "same" else (
                ortho_label if prior_system == "ellipsoidal" else "ellipsoidal")
            return label, "last GCP run GPS bias %.1f m vs N %.1f m" % (bias, n)

    # 2. GPS-only model with marks: survey height minus where the marks put it.
    stats = _read_json(_lp.find(root, "odm_report", "stats.json")) or {}
    gps_only = not ((stats.get("reconstruction_statistics") or {}).get("has_gcp"))
    if gps_only and _has_gcp_marks(root):
        try:
            import api.gcps as gcps_mod

            from opendm import project_images

            images_path = project_images.images_dir(root)
            parsed = gcps_mod._parse_gcp_file(os.path.join(root, "gcp_list.txt"), images_path)
            positions = gcps_mod._gcp_positions(root, images_path, parsed.get("gcps") or []) or {}
            drops = [p.get("height_to_survey_m") for p in (positions.get("points") or {}).values()
                     if isinstance(p.get("height_to_survey_m"), (int, float))]
        except Exception:
            drops = []
        if drops:
            drops.sort()
            drop = drops[len(drops) // 2]
            # survey - marked: GCP orthometric in an ellipsoidal model -> -N.
            expected_other = -n if photo_system == "ellipsoidal" else n
            verdict = _classify(float(drop), expected_other)
            if verdict:
                return (photo_label if verdict == "same" else other_label,
                        "GCP %.1f m from its marked target in the GPS model vs N %.1f m" % (drop, n))
    return None, "no run yet shows which height system the GCP file uses"


def gcp_height_system(root: str, photo_label: str, decide: bool = False) -> Dict[str, Any]:
    """The GCP heights' system: from the GCP import when the file stated it,
    otherwise from the saved decision, otherwise (decide=True) from evidence."""
    if not os.path.isfile(os.path.join(root, "gcp_list.txt")) or not _has_gcp_marks(root):
        return {"label": None, "how": "no marked GCPs"}
    meta = _read_json(_lp.find(root, "parallax3d_preview", "gcp_import_meta.json")) or {}
    height = meta.get("height") or {}
    sources = set((height.get("height_sources") or {}).keys())
    if sources and sources <= _KNOWN_GCP_SOURCES and height.get("photo_height_datum"):
        model = height.get("photo_geoid_model") or "EGM2008"
        return {"label": _label(height["photo_height_datum"], model), "how": "stated by the GCP import"}
    stamp = _gcp_stamp(root)
    saved = _read_json(_lp.find(root, GCP_SYSTEM_FILE))
    if saved and saved.get("stamp") == stamp and saved.get("label"):
        return {"label": saved["label"], "how": saved.get("how") or "decided earlier"}
    if not decide:
        return {"label": None, "how": "not decided"}
    label, how = _gcp_system_evidence(root, photo_label)
    if label:
        _write_json(_lp.find(root, GCP_SYSTEM_FILE),
                    {"label": label, "how": how, "stamp": stamp, "decided_at": _now()})
    return {"label": label, "how": how}


# --------------------------------------------------------------------------
# Conversion plan and application
# --------------------------------------------------------------------------

def _label(system: Optional[str], model: Optional[str]) -> str:
    if system == "orthometric":
        return "orthometric/%s" % (model or "EGM2008")
    return system or "unknown"


def _setting_label(root: str) -> str:
    from opendm import height_datum

    setting = height_datum.read(root)
    return _label(setting["photo_height_datum"],
                  setting["geoid_model"] if setting["photo_height_datum"] == "orthometric" else None)


def plan(root: str, decide: bool = False) -> Dict[str, Any]:
    """Whether (and into what) the photo heights must be converted before solving.

    The project's height system (the setting, orthometric/EGM2008 by default)
    is the one frame every run works in: the photo heights are brought into
    it here, and the GCP heights are brought into it separately (gcp_plan /
    apply_to_gcp_file) when the GCP file is handed to the solve. Neither
    depends on the other, so adding, editing or removing GCPs never changes
    the photo list, and a GPS-only run followed by a GCP run ends in the same
    heights as a GCP run from the start. The GCPs' own system is still worked
    out here, for the report.
    """
    from opendm import height_datum

    setting = height_datum.read(root)
    src = detect_source(root)
    from_label = _label(src.get("system"), src.get("geoid_model"))
    setting_label = _setting_label(root)
    warnings: List[str] = []
    gcp: Dict[str, Any] = {"label": None, "how": "photo height system not known"}
    to_label = setting_label
    convert = False
    if src.get("known"):
        gcp = gcp_height_system(root, from_label, decide=decide)
        convert = from_label != setting_label
    system, model = _system_of(to_label)
    target = {"photo_height_datum": system or setting["photo_height_datum"],
              "geoid_model": model or setting["geoid_model"]}
    return {
        "convert": convert,
        "from": from_label,
        "to": to_label,
        "key": "%s->%s" % (from_label, to_label) if convert else "none",
        "source": src,
        "target": target,
        "setting": setting_label,
        "gcp": gcp,
        "warnings": warnings,
    }


def read_applied(root: str) -> Optional[Dict[str, Any]]:
    return _read_json(_lp.find(root, APPLIED_FILE))


def needs_rebuild(root: str) -> bool:
    """True when the photo list on disk (images.json) was built with another
    height conversion than the one the project now needs."""
    if not os.path.isfile(os.path.join(root, "images.json")):
        return False
    if not detect_source(root).get("known"):
        try:
            infer_source_from_gcp_run(root)
        except Exception:
            pass
    wanted = plan(root, decide=True)
    applied = read_applied(root)
    if applied is None:
        return bool(wanted["convert"])
    return applied.get("key") != wanted["key"]


def _offsets(lonlats: List[Tuple[float, float]], src: Dict[str, Any], target: Dict[str, Any]
             ) -> Tuple[Optional[List[float]], Dict[str, Any]]:
    """Metres to add to each recorded altitude, and what was used."""
    to_system, to_model = target["photo_height_datum"], target["geoid_model"]
    from_system, from_model = src["system"], src.get("geoid_model") or "EGM2008"
    info: Dict[str, Any] = {}
    if from_system == "ellipsoidal" and to_system == "orthometric":
        n = undulations(lonlats, to_model)
        if n is None:
            return None, {"missing_grid": to_model}
        info["undulation_model"] = to_model
        info["undulations"] = n
        return [-v for v in n], info                      # H = h - N
    if from_system == "orthometric" and to_system == "ellipsoidal":
        n = undulations(lonlats, from_model)
        if n is None:
            return None, {"missing_grid": from_model}
        info["undulation_model"] = from_model
        info["undulations"] = n
        return list(n), info                              # h = H + N
    if from_system == "orthometric" and to_system == "orthometric":
        na, nb = undulations(lonlats, from_model), undulations(lonlats, to_model)
        if na is None or nb is None:
            return None, {"missing_grid": from_model if na is None else to_model}
        info["undulation_model"] = "%s - %s" % (from_model, to_model)
        info["undulations"] = [a - b for a, b in zip(na, nb)]
        return [a - b for a, b in zip(na, nb)], info      # H_B = H_A + N_A - N_B
    return [0.0] * len(lonlats), info


def apply_to_photos(root: str, photos: Iterable[Any], log: Any = None) -> Dict[str, Any]:
    """Convert every photo's altitude into the project's height system (in
    memory, before images.json is saved) and record what was done."""
    photos = list(photos)
    wanted = plan(root)
    record: Dict[str, Any] = {
        "key": wanted["key"], "from": wanted["from"], "to": wanted["to"],
        "source": wanted["source"].get("source"), "converted": False, "updated_at": _now(),
        "gcp_height_system": wanted["gcp"].get("label"), "gcp_height_system_how": wanted["gcp"].get("how"),
        "warnings": wanted["warnings"],
    }

    def say(level: str, message: str) -> None:
        if log is not None:
            getattr(log, "ODM_WARNING" if level == "warn" else "ODM_INFO")(message)

    for warning in wanted["warnings"]:
        say("warn", "Photo GPS heights: " + warning)
    if not wanted["convert"]:
        record["reason"] = ("photo heights already in the project's height system"
                            if wanted["source"].get("known") and wanted["from"] == wanted["to"]
                            else "not converted (see warnings)" if wanted["warnings"]
                            else "photo height system not known; used as recorded")
        _write_json(_lp.find(root, APPLIED_FILE), record)
        say("info", "Photo GPS heights: %s (%s); project height system %s -- no conversion."
            % (wanted["from"], wanted["source"].get("source"), wanted["to"]))
        return record

    placed = [p for p in photos
              if getattr(p, "latitude", None) is not None and getattr(p, "longitude", None) is not None
              and getattr(p, "altitude", None) is not None]
    lonlats = [(float(p.longitude), float(p.latitude)) for p in placed]
    offsets, info = _offsets(lonlats, wanted["source"], wanted["target"])
    if offsets is None:
        record["reason"] = "geoid grid %s not found in backend/data/geoid -- NOT converted" % info.get("missing_grid")
        _write_json(_lp.find(root, APPLIED_FILE), record)
        say("warn", "Photo GPS heights are %s but the project uses %s, and the %s geoid grid is missing: the "
                    "heights were NOT converted, so GPS and GCP heights disagree by the geoid undulation."
            % (wanted["from"], wanted["to"], info.get("missing_grid")))
        return record
    for p, d in zip(placed, offsets):
        p.altitude = float(p.altitude) + d
    n = sorted(info.get("undulations") or [0.0])
    record.update({
        "converted": True,
        "images": len(placed),
        "undulation_model": info.get("undulation_model"),
        "undulation_min_m": round(n[0], 3),
        "undulation_median_m": round(n[len(n) // 2], 3),
        "undulation_max_m": round(n[-1], 3),
        "shift_median_m": round(sorted(offsets)[len(offsets) // 2], 3) if offsets else 0.0,
        "grid": os.path.basename(grid_path((info.get("undulation_model") or "").split(" ")[0]) or ""),
    })
    _write_json(_lp.find(root, APPLIED_FILE), record)
    say("info", "Photo GPS heights converted from %s to %s for %d image(s) (%s; geoid undulation N %.2f .. %.2f m, "
                "heights moved by %+.2f m). Photos and their EXIF are unchanged."
        % (wanted["from"], wanted["to"], len(placed), wanted["source"].get("source"),
           record["undulation_min_m"], record["undulation_max_m"], record["shift_median_m"]))
    return record


# --------------------------------------------------------------------------
# GCP heights into the project's height system
# --------------------------------------------------------------------------

GCP_APPLIED_FILE = os.path.join("parallax3d_preview", "gcp_heights_applied.json")


def gcp_plan(root: str, decide: bool = True) -> Dict[str, Any]:
    """Which height system the GCP file's heights are in, and whether they must
    be converted into the project's system before the solve.

    The GCPs' system comes from the GCP import when the file stated it, else
    from the saved decision, else (decide=True) from the data. When none of
    these can tell, the heights are taken to be in the project's system (MSL
    by default) and a warning says so -- never a silent guess.
    """
    setting_label = _setting_label(root)
    src = detect_source(root)
    if src.get("known"):
        gcp = gcp_height_system(root, _label(src.get("system"), src.get("geoid_model")), decide=decide)
    else:
        # The data can only tell the GCPs' system relative to the photos'.
        gcp = gcp_height_system(root, setting_label, decide=False)
        if not gcp.get("label") and gcp.get("how") == "not decided":
            gcp = {"label": None, "how": "photo height system not known"}
    warnings: List[str] = []
    from_label = gcp.get("label")
    how = gcp.get("how") or ""
    if gcp.get("how") == "no marked GCPs":
        from_label = setting_label
    elif not from_label:
        from_label = setting_label
        warnings.append(
            "The GCP file does not say whether its heights are ellipsoidal or orthometric (MSL), and the data "
            "could not tell (%s); they are used as %s heights. If they are ellipsoidal, every output height is "
            "off by the local geoid undulation -- state the height system when importing the GCP file."
            % (how, setting_label))
        how = "assumed: project height system (%s)" % how
    convert = from_label != setting_label
    return {
        "convert": convert,
        "from": from_label,
        "to": setting_label,
        "key": "%s->%s" % (from_label, setting_label) if convert else "none",
        "how": how,
        "warnings": warnings,
    }


def read_gcp_applied(root: str) -> Optional[Dict[str, Any]]:
    return _read_json(_lp.find(root, GCP_APPLIED_FILE))


def gcp_heights_need_update(root: str) -> bool:
    """True when the GCP file last handed to the solve (gcp_list_utm.txt) was
    converted differently from what the project now needs -- e.g. the GCPs'
    height system was decided after that run."""
    if not _has_gcp_marks(root):
        return False
    if not os.path.isfile(_lp.find(root, "odm_georeferencing", "gcp_list_utm.txt")):
        return False
    wanted = gcp_plan(root, decide=True)
    applied = read_gcp_applied(root)
    if applied is None:
        return bool(wanted["convert"])
    return applied.get("key") != wanted["key"]


def apply_to_gcp_file(root: str, gcp_path: str, log: Any = None) -> Dict[str, Any]:
    """Convert the heights of a GCP file that was just written for the solve
    (gcp_list_utm.txt, or OpenSfM's gcp_list.txt in a quick GCP update) into
    the project's height system, in place, and record what was done. The
    user's own gcp_list.txt is never changed."""
    from pyproj import CRS

    from opendm import location
    from opendm.gcp import GCPFile

    def say(level: str, message: str) -> None:
        if log is not None:
            getattr(log, "ODM_WARNING" if level == "warn" else "ODM_INFO")(message)

    wanted = gcp_plan(root, decide=True)
    record: Dict[str, Any] = {
        "key": wanted["key"], "from": wanted["from"], "to": wanted["to"], "how": wanted["how"],
        "converted": False, "warnings": wanted["warnings"], "updated_at": _now(),
    }
    for warning in wanted["warnings"]:
        say("warn", "GCP heights: " + warning)
    if not wanted["convert"]:
        record["reason"] = "GCP heights already in the project's height system"
        _write_json(_lp.find(root, GCP_APPLIED_FILE), record)
        say("info", "GCP heights: %s (%s); project height system %s -- no conversion."
            % (wanted["from"], wanted["how"], wanted["to"]))
        return record

    gcp = GCPFile(gcp_path)
    entries = list(gcp.iter_entries())
    if not entries:
        record["reason"] = "no GCP entries"
        _write_json(_lp.find(root, GCP_APPLIED_FILE), record)
        return record
    longlat = CRS.from_epsg("4326")
    lonlats = [location.transform2(gcp.srs, longlat, e.x, e.y) for e in entries]
    from_system, from_model = _system_of(wanted["from"])
    to_system, to_model = _system_of(wanted["to"])
    offsets, info = _offsets(lonlats, {"system": from_system, "geoid_model": from_model},
                             {"photo_height_datum": to_system, "geoid_model": to_model})
    if offsets is None:
        record["reason"] = "geoid grid %s not found in backend/data/geoid -- NOT converted" % info.get("missing_grid")
        record["key"] = "none"
        _write_json(_lp.find(root, GCP_APPLIED_FILE), record)
        say("warn", "GCP heights are %s but the project uses %s, and the %s geoid grid is missing: the GCP "
                    "heights were NOT converted, so every output height is off by the geoid undulation."
            % (wanted["from"], wanted["to"], info.get("missing_grid")))
        return record
    for e, d in zip(entries, offsets):
        e.z = float(e.z) + d
    with open(gcp_path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("\n".join([gcp.raw_srs] + gcp._pixel_space_lines() + [str(e) for e in entries]) + "\n")
    shifts = sorted(offsets)
    record.update({
        "converted": True,
        "gcp_marks": len(entries),
        "undulation_model": info.get("undulation_model"),
        "shift_min_m": round(shifts[0], 3),
        "shift_median_m": round(shifts[len(shifts) // 2], 3),
        "shift_max_m": round(shifts[-1], 3),
    })
    _write_json(_lp.find(root, GCP_APPLIED_FILE), record)
    say("info", "GCP heights converted from %s to %s (%s): heights moved by %+.3f m (%.3f .. %.3f m over the "
                "GCPs). The GCP file itself is unchanged."
        % (wanted["from"], wanted["to"], wanted["how"], record["shift_median_m"],
           record["shift_min_m"], record["shift_max_m"]))
    return record


def resolve_gcp_system_after_solve(root: str, opensfm_path: str, gcp_files: Sequence[str],
                                   log: Any = None) -> Optional[Dict[str, Any]]:
    """Tell the GCPs' height system from the solve that just ran, and when they
    are in the other system, put the GCPs and the model into the project's.

    Runs right after a GCP-controlled reconstruction whose GCP heights were
    used as given (their system was not known yet). The cameras then sit in
    the GCPs' height frame and the photo GPS priors in the project's, so the
    median vertical offset between them is ~0 when both are the same system
    and ~the geoid undulation when not -- the same measurement reference software makes
    after its GPS-only calibration. The GPS error itself (a few metres for
    PPK, up to tens for some drones) is far smaller than the ~50 m between the
    two systems; anything in between is left undecided and the GCP heights
    stay as given, with the warning gcp_plan() already gave.

    The datum is one constant vertical offset, which the GPS-bias term of the
    bundle has already absorbed, so the model only has to be shifted by the
    conversion (millimetre-level across a site) -- no second solve.
    """
    def say(level: str, message: str) -> None:
        if log is not None:
            getattr(log, "ODM_WARNING" if level == "warn" else "ODM_INFO")(message)

    if not _has_gcp_marks(root):
        return None
    src = detect_source(root)
    if not src.get("known"):
        return None  # the offset could not be read against a known photo system
    photo_label = _label(src.get("system"), src.get("geoid_model"))
    if gcp_height_system(root, photo_label, decide=False).get("label"):
        return None  # stated by the import or decided before
    applied = read_gcp_applied(root)
    if applied and applied.get("converted"):
        return None  # the solve did not use the heights as given

    rec_path = os.path.join(opensfm_path, "reconstruction.json")
    data = _read_json_any(rec_path)
    rec = data[0] if isinstance(data, list) and data else None
    if not isinstance(rec, dict):
        return None
    dz: List[float] = []
    for shot in (rec.get("shots") or {}).values():
        gps = shot.get("gps_position")
        try:
            r = [float(v) for v in shot["rotation"]]
            t = [float(v) for v in shot["translation"]]
            gz = float(gps[2])
        except (KeyError, TypeError, ValueError, IndexError):
            continue
        col = _rotation_z_column(r)
        dz.append(-(col[0] * t[0] + col[1] * t[1] + col[2] * t[2]) - gz)  # camera centre z = -(R^T t)_z
    if len(dz) < 5:
        return None
    offset = _median(dz)
    site = _site_lonlat(root)
    n_list = undulations([site], "EGM2008") if site else None
    if not n_list or abs(n_list[0]) < 5.0:
        return None  # no grid, or the two systems are too close to tell apart here
    n = n_list[0]
    setting_label = _setting_label(root)
    setting_system, _ = _system_of(setting_label)
    other_label = "ellipsoidal" if setting_system == "orthometric" else "orthometric/EGM2008"
    # cameras (GCP frame) - priors (project frame): ellipsoidal GCPs in an
    # orthometric project -> +N; orthometric GCPs in an ellipsoidal one -> -N.
    expected_other = n if setting_system == "orthometric" else -n
    tol = max(5.0, 0.2 * abs(n))
    if abs(offset) <= tol:
        label = setting_label
    elif abs(offset - expected_other) <= tol:
        label = other_label
    else:
        say("warn", "GCP heights: the cameras solved on the GCPs sit %.1f m from the photo GPS -- neither the same "
                    "height system (~0) nor the other one (~%.1f m), so the GCP height system stays undecided and "
                    "the heights are used as given. A base-station or GPS altitude error of that size is likely."
            % (offset, expected_other))
        return {"label": None, "offset_m": round(offset, 3)}
    how = ("in-run check: cameras solved on the GCPs sit %.1f m from the photo GPS (%s) vs N %.1f m"
           % (offset, photo_label, n))
    _write_json(_lp.find(root, GCP_SYSTEM_FILE),
                {"label": label, "how": how, "stamp": _gcp_stamp(root), "decided_at": _now()})
    say("info", "GCP height system: %s (%s)" % (label, how))

    files = [path for path in gcp_files if path and os.path.isfile(path)]
    originals = {}
    for path in files:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            originals[path] = handle.read()
    result: Dict[str, Any] = {"label": label, "offset_m": round(offset, 3), "how": how, "model_shift_m": 0.0}
    try:
        records = [apply_to_gcp_file(root, path, log) for path in files]
        if label == setting_label or not records or not records[0].get("converted"):
            return result
        shift = float(records[0]["shift_median_m"])
        _shift_reconstruction_file(rec_path, shift)
    except Exception:
        # GCPs and model must move together or not at all. Put the GCP files
        # back and mark them unconverted: the launcher then re-solves with
        # the GCPs on the next run (gcp_heights_need_update).
        for path, text in originals.items():
            with open(path, "w", encoding="utf-8", newline="\n") as handle:
                handle.write(text)
        _write_json(_lp.find(root, GCP_APPLIED_FILE),
                    {"key": "none", "converted": False, "reason": "in-run conversion failed and was undone",
                     "updated_at": _now()})
        raise
    result["model_shift_m"] = round(shift, 3)
    say("info", "GCP heights converted from %s to %s in-run; the solved model was moved %+.3f m vertically with "
                "them (the datum offset the GPS-bias term had absorbed), so it sits in %s."
        % (label, setting_label, shift, setting_label))
    return result


def _rotation_z_column(r: Sequence[float]) -> List[float]:
    """Third column of the rotation matrix of an angle-axis vector (Rodrigues)."""
    theta = math.sqrt(sum(float(v) * float(v) for v in r))
    if theta < 1e-12:
        return [0.0, 0.0, 1.0]
    k = [float(v) / theta for v in r]
    c, s_, v_ = math.cos(theta), math.sin(theta), 1 - math.cos(theta)
    return [k[0] * k[2] * v_ + k[1] * s_, k[1] * k[2] * v_ - k[0] * s_, c + k[2] * k[2] * v_]


def _shift_reconstruction_file(path: str, shift: float) -> None:
    """Move every reconstruction in an OpenSfM reconstruction.json up by
    `shift` metres: points, rig instances and shots (camera centre C -> C + b,
    so t = -R C becomes t - R b), and the GPS-bias transforms (which map the
    photo GPS onto the model, so they move with it). Written atomically."""
    with open(path, "r", encoding="utf-8") as handle:
        recs = json.load(handle)

    def move_pose(pose: Dict[str, Any]) -> None:
        col = _rotation_z_column(pose["rotation"])
        pose["translation"] = [float(t) - shift * c for t, c in zip(pose["translation"], col)]

    for rec in recs:
        for point in (rec.get("points") or {}).values():
            point["coordinates"][2] = float(point["coordinates"][2]) + shift
        for instance in (rec.get("rig_instances") or {}).values():
            move_pose(instance)
        for shot in (rec.get("shots") or {}).values():
            move_pose(shot)
        for bias in (rec.get("biases") or {}).values():
            bias["translation"][2] = float(bias["translation"][2]) + shift
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(recs, handle)
    os.replace(tmp, path)
