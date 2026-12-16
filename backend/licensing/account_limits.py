# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Photos-per-dataset limits taken from the signed-in Parallax3D account.

A signed-in, approved account uses the "images" number set for it on the server.
Without that number the account role decides: 300 Individual, 7,000 Commercial.
"""

from __future__ import annotations

import json
import os
from typing import Optional, Tuple

INDIVIDUAL_IMAGE_LIMIT = 300
COMMERCIAL_IMAGE_LIMIT = 7000


def _account_role() -> Optional[str]:
    """Role of the signed-in, approved account (from its saved answer, no network)."""
    try:
        from auth_gate import cached_role

        return cached_role()
    except Exception:
        return None


def _account_image_limit() -> Optional[int]:
    """The "images" number set for this account (from its saved answer, no network)."""
    try:
        from auth_gate import cached_image_limit

        return cached_image_limit()
    except Exception:
        return None


def get_current_license() -> dict:
    """Effective limits for this installation."""
    role = _account_role()
    account_limit = _account_image_limit()
    if role in ("commercial", "admin"):
        return {"tier": "commercial", "license_id": "account",
                "max_images": account_limit or COMMERCIAL_IMAGE_LIMIT, "max_runs_per_project": None}
    if role == "individual":
        return {"tier": "individual", "license_id": "account",
                "max_images": account_limit or INDIVIDUAL_IMAGE_LIMIT, "max_runs_per_project": None}
    return {"tier": "individual", "license_id": "", "max_images": INDIVIDUAL_IMAGE_LIMIT,
            "max_runs_per_project": None}


def _project_meta_path(project_path: str, dataset_name: str) -> str:
    from opendm import layout_paths as _lp
    return _lp.find(os.path.join(project_path, dataset_name), ".p3d_license_meta.json")


def _load_project_meta(project_path: str, dataset_name: str) -> dict:
    try:
        with open(_project_meta_path(project_path, dataset_name), "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {"runs": 0}


def _save_project_meta(project_path: str, dataset_name: str, meta: dict) -> None:
    try:
        os.makedirs(os.path.dirname(_project_meta_path(project_path, dataset_name)), exist_ok=True)
        with open(_project_meta_path(project_path, dataset_name), "w", encoding="utf-8") as f:
            json.dump(meta, f)
    except OSError:
        pass


def record_process_run(project_path: str, dataset_name: str) -> None:
    """Count one accepted processing run for this dataset."""
    meta = _load_project_meta(project_path, dataset_name)
    meta["runs"] = int(meta.get("runs", 0)) + 1
    _save_project_meta(project_path, dataset_name, meta)


def check_can_process(image_count: int, project_path: str, dataset_name: str) -> Tuple[bool, str]:
    """Return (allowed, reason) before a processing job starts. reason is shown to the user."""
    lic = get_current_license()
    if image_count > lic["max_images"]:
        if lic["tier"] == "individual":
            return False, (
                f"Individual accounts allow up to {lic['max_images']} images per project "
                f"(this dataset has {image_count}). Ask the Parallax3D owner to raise your limit, "
                f"or switch to an Organisation account."
            )
        return False, (
            f"This dataset has {image_count} images, which is above this account's limit of "
            f"{lic['max_images']}. Ask the Parallax3D owner to raise it."
        )
    return True, ""
