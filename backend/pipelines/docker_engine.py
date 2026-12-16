# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Optional Docker engine escape hatch."""

from pipelines._legacy_launcher import (  # noqa: F401
    DEFAULT_DOCKER_IMAGE_CPU,
    DEFAULT_DOCKER_IMAGE_GPU,
    build_docker_command,
    docker_allowed,
    docker_available,
    docker_gpu_usable,
)
