# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compatibility shim — launcher lives in backend/pipelines/ (+ mapping/algorithm/odm)."""

from pipelines._legacy_launcher import *  # noqa: F401,F403
from pipelines._legacy_launcher import (  # noqa: F401
    BACKEND_ROOT,
    DEFAULT_DOCKER_IMAGE_CPU,
    DEFAULT_DOCKER_IMAGE_GPU,
    REPO_ROOT,
    ProcessOptions,
    ProcessRunner,
    apply_win32_engine_env,
    build_command,
    build_docker_command,
    build_local_command,
    check_engine_ready,
    count_images,
    detect_host_nvidia_gpu,
    docker_allowed,
    docker_available,
    ensure_odm_images_layout,
    force_cpu,
    get_compute_profile,
    images_dir,
    local_engine_missing_tools,
    local_opensfm_ready,
    recommended_max_concurrency,
    validate_dataset,
)
