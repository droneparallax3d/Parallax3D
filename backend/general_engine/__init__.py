# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""General compute engine facade for Parallax3D.

This package detects the best accelerator present on the host and exposes a
stable contract to the API/pipeline layer. NVIDIA CUDA remains supported by the
existing local engine; this module adds vendor-neutral discovery so Intel/AMD
systems can be represented cleanly and later receive OpenCL/oneAPI/Vulkan work.
"""

from .accelerator import (
    AcceleratorDevice,
    AcceleratorPlan,
    detect_accelerators,
    select_accelerator,
)
from .manager import get_engine_state, normalize_engine_mode, resolve_engine_state, set_engine_mode
from .pipeline_hooks import publish_parallax_products, run_pointcloud_preview_hook

__all__ = [
    "AcceleratorDevice",
    "AcceleratorPlan",
    "detect_accelerators",
    "get_engine_state",
    "normalize_engine_mode",
    "publish_parallax_products",
    "resolve_engine_state",
    "run_pointcloud_preview_hook",
    "select_accelerator",
    "set_engine_mode",
]
