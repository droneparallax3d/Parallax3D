# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Per-project photo height system (vertical datum) setting.

The photos' GPS altitudes are either WGS84 *ellipsoidal* heights (h) -- what a
GNSS receiver measures, what RTKLIB PPK/RTK trajectories and Parallax3D's
geotagging carry -- or *orthometric* heights (H, above mean sea level) on a
geoid model (EGM2008 or EGM96), which is what many drones (e.g. DJI EXIF) and
survey "Elevation" columns give. h = H + N, where the geoid undulation N is
tens of metres and varies by location, so GCP heights must be in the same
system as the photo heights or the whole model shifts vertically.

The user's choice is stored in <dataset>/parallax3d_preview/height_datum.json.
GCP import converts GCP heights into it (api/gcps.py import_gcp_file) and the
quality report states it (opendm/parallax_report.py). Light module: no
heavy imports, safe to use from the API and from the processing pipeline.
"""

from __future__ import annotations

import json
import os
from opendm import layout_paths as _lp
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

PHOTO_HEIGHT_DATUMS = ("ellipsoidal", "orthometric")
GEOID_MODELS = ("EGM2008", "EGM96")
DEFAULT_PHOTO_HEIGHT_DATUM = "ellipsoidal"
DEFAULT_GEOID_MODEL = "EGM2008"

SETTING_FILE = os.path.join("parallax3d_preview", "height_datum.json")
GCP_IMPORT_META_FILE = os.path.join("parallax3d_preview", "gcp_import_meta.json")


class HeightDatumError(ValueError):
    """Raised for an unknown height system or geoid model."""


def normalize(photo_height_datum: Any = None, geoid_model: Any = None) -> Tuple[str, str]:
    """Validated (datum, geoid model). The geoid model is kept even for the
    ellipsoidal datum (it is simply not used there) so switching back to
    orthometric restores the user's last model."""
    datum = str(photo_height_datum or DEFAULT_PHOTO_HEIGHT_DATUM).strip().lower()
    if datum not in PHOTO_HEIGHT_DATUMS:
        raise HeightDatumError(
            "Unknown photo height system '%s'. Use one of: %s." % (photo_height_datum, ", ".join(PHOTO_HEIGHT_DATUMS))
        )
    compact = str(geoid_model or DEFAULT_GEOID_MODEL).strip().upper().replace(" ", "").replace("-", "")
    model = {"EGM2008": "EGM2008", "EGM08": "EGM2008", "EGM96": "EGM96"}.get(compact)
    if model is None:
        raise HeightDatumError(
            "Unknown geoid model '%s'. Use one of: %s." % (geoid_model, ", ".join(GEOID_MODELS))
        )
    return datum, model


def describe(photo_height_datum: str, geoid_model: Optional[str] = None) -> str:
    """Human-readable name of a height system, for logs, UI and the report."""
    if photo_height_datum == "orthometric":
        return "Orthometric (MSL, %s geoid height H)" % (geoid_model or DEFAULT_GEOID_MODEL)
    return "Ellipsoidal (WGS84 ellipsoid height h)"


def _read_json(path: str) -> Optional[Dict[str, Any]]:
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else None
    except Exception:
        return None


def read(root: str) -> Dict[str, Any]:
    """The project's setting; the default (ellipsoidal) when none was saved."""
    data = _read_json(_lp.find(root, SETTING_FILE)) or {}
    try:
        datum, model = normalize(data.get("photo_height_datum"), data.get("geoid_model"))
        source = "saved" if data else "default"
    except HeightDatumError:
        datum, model = normalize()
        source = "default"
    return {
        "photo_height_datum": datum,
        "geoid_model": model,
        "description": describe(datum, model),
        "updated_at": data.get("updated_at") if source == "saved" else None,
        "source": source,
    }


def write(root: str, photo_height_datum: Any, geoid_model: Any = None) -> Dict[str, Any]:
    datum, model = normalize(photo_height_datum, geoid_model)
    folder = os.path.dirname(_lp.find(root, SETTING_FILE))
    os.makedirs(folder, exist_ok=True)
    payload = {
        "photo_height_datum": datum,
        "geoid_model": model,
        "description": describe(datum, model),
        "updated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    with open(_lp.find(root, SETTING_FILE), "w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2)
    return read(root)


def read_gcp_import_meta(root: str) -> Optional[Dict[str, Any]]:
    return _read_json(_lp.find(root, GCP_IMPORT_META_FILE))


def gcp_consistency_warnings(root: str, setting: Optional[Dict[str, Any]] = None) -> List[str]:
    """Warn when the project's GCPs were imported for a different photo height
    system than the current setting -- their heights are then in the wrong
    system until the GCP file is imported again."""
    setting = setting or read(root)
    meta = read_gcp_import_meta(root)
    if not meta or not os.path.isfile(os.path.join(root, "gcp_list.txt")):
        return []
    height = meta.get("height") or {}
    used = height.get("photo_height_datum")
    if not used:
        return []
    used_model = height.get("photo_geoid_model") or DEFAULT_GEOID_MODEL
    current = setting["photo_height_datum"]
    if used == current and (current != "orthometric" or used_model == setting["geoid_model"]):
        return []
    source = os.path.basename(str(meta.get("source_file") or "the GCP file"))
    return [
        "GCP heights were imported from %s for %s photo heights, but the project is now set to %s. "
        "Import the GCP file again so its heights are converted to the new system."
        % (source, describe(used, used_model), describe(current, setting["geoid_model"]))
    ]
