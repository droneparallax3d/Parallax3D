# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local SuperBuild engine env (Windows PATH / GDAL / PROJ)."""

from pipelines._legacy_launcher import (  # noqa: F401
    BACKEND_ROOT,
    REPO_ROOT,
    apply_win32_engine_env,
    check_engine_ready,
    local_engine_missing_tools,
    local_opensfm_ready,
)
