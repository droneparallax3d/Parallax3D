# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Per-project UI session: what the user set up for a project, kept with it.

Before this, the files picked on the Geotagging screen (drone UBX, base
station, navigation, clicks.csv, the PPK .pos trajectory), the camera offset
and the last processing run's log lived only in the app's memory. Reopening a
project the next day showed an empty Geotagging screen and an empty Processing
Pipeline even though the project had been processed from exactly those
inputs. They are now stored in ``<dataset>/parallax3d_preview/project_session.json``
and loaded again when the project opens.

The file only remembers choices. It never moves, copies or edits the files it
points to; a path that no longer exists is reported, not silently dropped.
"""

from __future__ import annotations

import json
import os
from opendm import layout_paths as _lp
import tempfile
import threading
from datetime import datetime, timezone
from typing import Any, Dict, List

SESSION_FILE = "project_session.json"
SCHEMA = "parallax3d-project-session-v1"

# A full run log can hold tens of thousands of lines. The start of the run
# (stage markers, settings) and its end (where it finished or failed) are what
# the Processing Pipeline screen needs, so a very long log keeps both ends.
RUN_LOG_HEAD_LINES = 600
RUN_LOG_TAIL_LINES = 8000

# Sections the UI may write. Anything else in a request is ignored, so a
# stray field can never grow the file without bound.
SECTIONS = ("gnss", "camera_offset", "kinematic_settings", "last_run")
PATH_KEYS = (
    "ubx_path", "ubx_paths", "rover_obs_path", "rover_obs_paths",
    "base_obs_path", "base_obs_paths", "nav_path", "nav_paths",
    "pos_path", "clicks_csv_paths",
)

_lock = threading.Lock()


def session_path(root: str) -> str:
    return _lp.find(root, "parallax3d_preview", SESSION_FILE)


def _now() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def _load(root: str) -> Dict[str, Any]:
    path = session_path(root)
    if not os.path.isfile(path):
        return {}
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _trim_run_log(lines: Any) -> List[Dict[str, Any]]:
    if not isinstance(lines, list):
        return []
    clean: List[Dict[str, Any]] = []
    for item in lines:
        if isinstance(item, dict) and isinstance(item.get("message"), str):
            clean.append({"level": str(item.get("level") or "INFO"), "message": item["message"]})
        elif isinstance(item, str):
            clean.append({"level": "INFO", "message": item})
    limit = RUN_LOG_HEAD_LINES + RUN_LOG_TAIL_LINES
    if len(clean) <= limit:
        return clean
    dropped = len(clean) - limit
    return (
        clean[:RUN_LOG_HEAD_LINES]
        + [{"level": "INFO", "message": "... %d log line(s) of this run not kept ..." % dropped}]
        + clean[-RUN_LOG_TAIL_LINES:]
    )


def _missing_paths(gnss: Dict[str, Any]) -> List[str]:
    seen: List[str] = []
    for key in PATH_KEYS:
        value = gnss.get(key)
        for path in (value if isinstance(value, list) else [value]):
            if isinstance(path, str) and path.strip() and path not in seen and not os.path.exists(path):
                seen.append(path)
    return seen


def read(root: str) -> Dict[str, Any]:
    """The saved session (empty sections when nothing was saved yet)."""
    with _lock:
        data = _load(root)
    gnss = data.get("gnss") if isinstance(data.get("gnss"), dict) else {}
    result = {key: data.get(key) for key in SECTIONS if key in data}
    result["schema"] = SCHEMA
    result["updated_at"] = data.get("updated_at")
    result["source"] = "saved" if data else "default"
    result["missing_paths"] = _missing_paths(gnss)
    return result


def write(root: str, session: Dict[str, Any]) -> Dict[str, Any]:
    """Merge the given sections into the saved session and store it.

    Only the sections present in ``session`` change; the others keep what was
    saved before (the Geotagging inputs and the last run are saved at
    different moments).
    """
    if not os.path.isdir(root):
        raise FileNotFoundError("Project dataset folder not found: %s" % root)
    if not isinstance(session, dict):
        raise ValueError("session must be an object")
    preview = _lp.find(root, "parallax3d_preview")
    os.makedirs(preview, exist_ok=True)
    with _lock:
        data = _load(root)
        for key in SECTIONS:
            if key not in session:
                continue
            value = session[key]
            if value is None:
                data.pop(key, None)
                continue
            if not isinstance(value, dict):
                continue
            if key == "last_run":
                value = dict(value)
                value["lines"] = _trim_run_log(value.get("lines"))
                value["saved_at"] = _now()
            data[key] = value
        data["schema"] = SCHEMA
        data["updated_at"] = _now()
        fd, tmp = tempfile.mkstemp(prefix=".session_", suffix=".json", dir=preview)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=1, ensure_ascii=False)
            os.replace(tmp, session_path(root))
        except BaseException:
            try:
                os.remove(tmp)
            except OSError:
                pass
            raise
    return read(root)
