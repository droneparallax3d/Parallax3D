# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Host compute profile: NVIDIA CUDA GPU vs CPU fallback."""

from pipelines._legacy_launcher import (  # noqa: F401
    detect_host_nvidia_gpu,
    force_cpu,
    get_compute_profile,
    recommended_max_concurrency,
)
