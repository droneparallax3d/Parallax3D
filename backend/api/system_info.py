# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""System information for the Screen 1 dashboard."""

from __future__ import annotations

import os
import shutil
import subprocess
from datetime import datetime
from functools import lru_cache
from typing import Dict, List, Optional

from pipelines.compute import get_compute_profile
from pipelines.local_engine import check_engine_ready


def _round(value: Optional[float]) -> Optional[float]:
    return round(float(value), 1) if value is not None else None


import threading
import time

_GPU_USAGE_LOCK = threading.Lock()
_GPU_USAGE_CACHE = {"at": 0.0, "value": None, "busy": False}
# GPU usage needs nvidia-smi or (no NVIDIA) a PowerShell + WMI counter query,
# which is heavy. The dashboard polls metrics every 1.5 s, so the value is read
# in the background at most once per this many seconds and kept in memory.
GPU_USAGE_INTERVAL_S = 15.0


def _refresh_gpu_usage() -> None:
    try:
        value = _gpu_usage_now()
    except Exception:
        value = None
    with _GPU_USAGE_LOCK:
        _GPU_USAGE_CACHE.update(at=time.time(), value=value, busy=False)


def _gpu_usage() -> Optional[float]:
    with _GPU_USAGE_LOCK:
        stale = time.time() - _GPU_USAGE_CACHE["at"] >= GPU_USAGE_INTERVAL_S
        if stale and not _GPU_USAGE_CACHE["busy"]:
            _GPU_USAGE_CACHE["busy"] = True
            threading.Thread(target=_refresh_gpu_usage, daemon=True).start()
        return _GPU_USAGE_CACHE["value"]


def _gpu_usage_now() -> Optional[float]:
    smi = shutil.which("nvidia-smi") or shutil.which("nvidia-smi.exe")
    if smi:
        try:
            proc = subprocess.run(
                [smi, "--query-gpu=utilization.gpu", "--format=csv,noheader,nounits"],
                capture_output=True,
                text=True,
                timeout=4,
                check=False,
            )
            if proc.returncode == 0 and proc.stdout.strip():
                return _round(float(proc.stdout.strip().splitlines()[0]))
        except Exception:
            pass
    return _windows_gpu_usage()


@lru_cache(maxsize=1)
def _windows_gpu_name() -> Optional[str]:
    if os.name != "nt":
        return None
    powershell = shutil.which("powershell") or shutil.which("powershell.exe")
    if not powershell:
        return None
    try:
        proc = subprocess.run(
            [
                powershell,
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-Command",
                "(Get-CimInstance Win32_VideoController | Where-Object { $_.Name -notmatch 'Basic Display' } | Select-Object -First 1 -ExpandProperty Name)",
            ],
            capture_output=True,
            text=True,
            timeout=3,
            check=False,
        )
        name = proc.stdout.strip().splitlines()[0] if proc.stdout.strip() else ""
        return name or None
    except Exception:
        return None


def _windows_gpu_usage() -> Optional[float]:
    if os.name != "nt":
        return None
    powershell = shutil.which("powershell") or shutil.which("powershell.exe")
    if not powershell:
        return None
    try:
        proc = subprocess.run(
            [
                powershell,
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-Command",
                "$v=(Get-CimInstance Win32_PerfFormattedData_GPUPerformanceCounters_GPUEngine -ErrorAction SilentlyContinue | Measure-Object -Property UtilizationPercentage -Sum).Sum; if ($null -eq $v) { '' } else { [math]::Round([double]$v,1) }",
            ],
            capture_output=True,
            text=True,
            timeout=3,
            check=False,
        )
        raw = proc.stdout.strip()
        if raw:
            return _round(min(100.0, max(0.0, float(raw.splitlines()[0]))))
    except Exception:
        return None
    return None


def _disk_metrics(psutil_module) -> List[Dict[str, object]]:
    disks: List[Dict[str, object]] = []
    for drive in ("C:\\", "D:\\"):
        if not os.path.exists(drive):
            continue
        try:
            usage = psutil_module.disk_usage(drive)
        except Exception:
            continue
        disks.append(
            {
                "label": drive.rstrip("\\/"),
                "percent": _round(usage.percent),
                "used_gb": _round(usage.used / (1024**3)),
                "total_gb": _round(usage.total / (1024**3)),
            }
        )
    if disks:
        return disks
    fallback = os.path.abspath(os.sep)
    try:
        usage = psutil_module.disk_usage(fallback)
    except Exception:
        return []
    return [
        {
            "label": fallback.rstrip("\\/") or fallback,
            "percent": _round(usage.percent),
            "used_gb": _round(usage.used / (1024**3)),
            "total_gb": _round(usage.total / (1024**3)),
        }
    ]


def system_metrics() -> Dict[str, object]:
    profile = get_compute_profile()
    accelerator = profile.get("processing_accelerator") or {}
    gpu_name = profile.get("gpu_name") or accelerator.get("name") or _windows_gpu_name()
    gpu_available = bool(profile.get("gpu_available") or accelerator.get("name") or gpu_name)
    try:
        import psutil
    except ImportError:
        return {
            "ok": True,
            "engine_ready": check_engine_ready() is None,
            "metrics": {
                "updated_at": datetime.now().isoformat(timespec="seconds"),
                "cpu_percent": None,
                "ram_percent": None,
                "disk_percent": None,
                "disk_label": None,
                "disks": [],
                "gpu_percent": None,
                "gpu_name": gpu_name,
                "gpu_available": gpu_available,
            },
        }

    disks = _disk_metrics(psutil)
    primary_disk = next((disk for disk in disks if disk.get("label") == "D:"), disks[0] if disks else {})
    return {
        "ok": True,
        "engine_ready": check_engine_ready() is None,
        "engine_message": check_engine_ready(),
        "metrics": {
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "cpu_percent": _round(psutil.cpu_percent(interval=0.05)),
            "ram_percent": _round(psutil.virtual_memory().percent),
            "disk_percent": primary_disk.get("percent"),
            "disk_label": primary_disk.get("label"),
            "disks": disks,
            "gpu_percent": _gpu_usage(),
            "gpu_name": gpu_name,
            "gpu_available": gpu_available,
            # machine size for the Processing quality / options screens
            "ram_total_gb": _round(psutil.virtual_memory().total / (1024**3)),
            "cpu_cores": psutil.cpu_count(logical=False),
            "cpu_threads": psutil.cpu_count(logical=True),
        },
    }
