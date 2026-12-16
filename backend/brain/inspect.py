# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Collect the facts the cases are judged on. Read-only."""
from typing import Any, Dict


def collect(project_path: str, dataset_name: str) -> Dict[str, Any]:
    facts: Dict[str, Any] = {"project_path": project_path, "dataset": dataset_name}
    return facts
