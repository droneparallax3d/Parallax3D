# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Detect RAM, free disk, CPU and GPU of the machine that runs the software."""
from __future__ import annotations

import os
import shutil
from typing import Any, Dict, Optional

GB = 1024 ** 3


def _ram() -> Dict[str, float]:
    try:
        import psutil
        vm = psutil.virtual_memory()
        return {"total_gb": vm.total / GB, "available_gb": vm.available / GB}
    except Exception:
        pass
    try:  # Linux fallback
        info = {}
        with open("/proc/meminfo") as f:
            for line in f:
                k, v = line.split(":", 1)
                info[k] = int(v.split()[0]) * 1024
        return {"total_gb": info["MemTotal"] / GB, "available_gb": info.get("MemAvailable", info["MemFree"]) / GB}
    except Exception:
        return {"total_gb": 0.0, "available_gb": 0.0}


def _disk(path: str) -> Dict[str, float]:
    p = os.path.abspath(path or ".")
    while p and not os.path.exists(p):
        parent = os.path.dirname(p)
        if parent == p:
            break
        p = parent
    try:
        du = shutil.disk_usage(p)
        return {"path": p, "free_gb": du.free / GB, "total_gb": du.total / GB}
    except Exception:
        return {"path": p, "free_gb": 0.0, "total_gb": 0.0}


def _gpu() -> Optional[Any]:
    # Read-only use of the existing helper; any failure just means "unknown".
    try:
        from pipelines.compute import get_compute_profile
        return get_compute_profile()
    except Exception:
        return None


def detect(work_path: str = ".", with_gpu: bool = True) -> Dict[str, Any]:
    return {
        "ram": _ram(),
        "disk": _disk(work_path),
        "cpu_threads": os.cpu_count() or 1,
        "gpu": _gpu() if with_gpu else None,
    }
