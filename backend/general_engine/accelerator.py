# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Vendor-neutral accelerator detection and selection.

The current photogrammetry pipeline has real GPU acceleration only where the
underlying native tools expose it, mostly NVIDIA CUDA for feature extraction.
This layer is intentionally separate from the ODM launcher so Parallax3D can
grow Intel/AMD/OpenCL/oneAPI/Vulkan stages without changing the UI contract.
"""

from __future__ import annotations

import os
import platform
import shutil
import subprocess
from dataclasses import asdict, dataclass
from typing import List, Optional

from .runtime import list_opencl_devices


@dataclass(frozen=True)
class AcceleratorDevice:
    name: str
    vendor: str
    backend: str
    usable_for_processing: bool
    reason: str

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class AcceleratorPlan:
    mode: str
    selected: Optional[AcceleratorDevice]
    devices: List[AcceleratorDevice]
    cpu_fallback: bool
    detail: str

    def to_dict(self) -> dict:
        return {
            "mode": self.mode,
            "selected": self.selected.to_dict() if self.selected else None,
            "devices": [d.to_dict() for d in self.devices],
            "cpu_fallback": self.cpu_fallback,
            "detail": self.detail,
        }


def _force_cpu() -> bool:
    return bool(os.environ.get("PARALLAX3D_FORCE_CPU") or os.environ.get("ODM_NO_GPU"))


def _detect_nvidia_cuda() -> List[AcceleratorDevice]:
    if _force_cpu():
        return []

    devices: List[AcceleratorDevice] = []
    smi = shutil.which("nvidia-smi") or shutil.which("nvidia-smi.exe")
    if smi:
        try:
            proc = subprocess.run(
                [smi, "--query-gpu=name", "--format=csv,noheader"],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
            if proc.returncode == 0:
                for line in proc.stdout.splitlines():
                    name = line.strip()
                    if name:
                        devices.append(
                            AcceleratorDevice(
                                name=name,
                                vendor="nvidia",
                                backend="cuda",
                                usable_for_processing=True,
                                reason="CUDA device detected; supported by the current native engine",
                            )
                        )
        except Exception:
            pass

    if devices:
        return devices

    if platform.system().lower() == "windows":
        nvcuda = os.path.join(os.environ.get("SYSTEMROOT", r"C:\Windows"), "system32", "nvcuda.dll")
        if os.path.isfile(nvcuda):
            devices.append(
                AcceleratorDevice(
                    name="NVIDIA CUDA driver",
                    vendor="nvidia",
                    backend="cuda",
                    usable_for_processing=True,
                    reason="CUDA driver detected; exact GPU name unavailable",
                )
            )
    return devices


def _windows_video_controllers() -> List[str]:
    if platform.system().lower() != "windows":
        return []
    commands = [
        [
            "powershell",
            "-NoProfile",
            "-Command",
            "Get-CimInstance Win32_VideoController | Select-Object -ExpandProperty Name",
        ],
        ["wmic", "path", "win32_VideoController", "get", "name"],
    ]
    for cmd in commands:
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
            if proc.returncode != 0:
                continue
            names = []
            for line in proc.stdout.splitlines():
                name = line.strip()
                if not name or name.lower() == "name":
                    continue
                names.append(name)
            if names:
                return names
        except Exception:
            continue
    return []


def _detect_display_gpus(existing_names: set[str]) -> List[AcceleratorDevice]:
    devices: List[AcceleratorDevice] = []
    opencl_devices = list_opencl_devices()
    for name in _windows_video_controllers():
        if name in existing_names:
            continue
        low = name.lower()
        if "nvidia" in low:
            vendor = "nvidia"
            backend = "cuda"
            usable = not _force_cpu()
            reason = (
                "NVIDIA adapter detected from Windows video controller"
                if usable
                else "CPU forced by environment"
            )
        elif "intel" in low:
            vendor = "intel"
            backend = "oneapi-opencl"
            usable = any("intel" in d.vendor.lower() and d.type == "gpu" for d in opencl_devices)
            reason = (
                "Intel OpenCL GPU runtime detected; general point-cloud workers can use it"
                if usable
                else "Intel display GPU detected; install Intel oneAPI/OpenCL runtime to enable general workers"
            )
        elif "amd" in low or "radeon" in low:
            vendor = "amd"
            backend = "opencl-vulkan"
            usable = any(("amd" in d.vendor.lower() or "advanced micro" in d.vendor.lower()) and d.type == "gpu" for d in opencl_devices)
            reason = (
                "AMD OpenCL GPU runtime detected; general point-cloud workers can use it"
                if usable
                else "AMD display GPU detected; install AMD OpenCL runtime to enable general workers"
            )
        else:
            vendor = "unknown"
            backend = "unknown"
            usable = False
            reason = "Detected as display adapter; no processing backend is registered"
        devices.append(
            AcceleratorDevice(
                name=name,
                vendor=vendor,
                backend=backend,
                usable_for_processing=usable,
                reason=reason,
            )
        )
    return devices


def _vendor_from_opencl(vendor: str, name: str) -> str:
    text = f"{vendor} {name}".lower()
    if "nvidia" in text:
        return "nvidia"
    if "intel" in text:
        return "intel"
    if "amd" in text or "radeon" in text or "advanced micro" in text:
        return "amd"
    return "unknown"


def _backend_from_opencl_vendor(vendor: str) -> str:
    if vendor == "intel":
        return "oneapi-opencl"
    if vendor == "amd":
        return "opencl-vulkan"
    if vendor == "nvidia":
        return "opencl-cuda"
    return "opencl"


def _detect_opencl_runtime_gpus(existing_names: set[str]) -> List[AcceleratorDevice]:
    devices: List[AcceleratorDevice] = []
    for opencl_device in list_opencl_devices():
        if opencl_device.type != "gpu" or opencl_device.name in existing_names:
            continue
        vendor = _vendor_from_opencl(opencl_device.vendor, opencl_device.name)
        backend = _backend_from_opencl_vendor(vendor)
        usable = not _force_cpu()
        reason = (
            f"OpenCL GPU runtime detected on {opencl_device.platform}; "
            "general point-cloud workers can use it"
            if usable
            else "CPU forced by environment"
        )
        devices.append(
            AcceleratorDevice(
                name=opencl_device.name,
                vendor=vendor,
                backend=backend,
                usable_for_processing=usable,
                reason=reason,
            )
        )
    return devices


import threading as _threading
import time as _time

_DETECT_LOCK = _threading.Lock()
_DETECT_CACHE: dict = {"at": 0.0, "devices": None}
# The graphics hardware does not change while the app is open. Detection runs
# PowerShell + an OpenCL platform scan, so it is done once and reused; a forced
# refresh is honoured at most once per this many seconds.
_DETECT_MIN_REFRESH_S = 60.0


def detect_accelerators(refresh: bool = False) -> List[AcceleratorDevice]:
    """Return all detected accelerator candidates (cached; see above).

    NVIDIA/CUDA devices are marked usable for the native pipeline. OpenCL GPUs
    are marked usable for Parallax3D general-engine workers.
    """
    with _DETECT_LOCK:
        cached = _DETECT_CACHE["devices"]
        age = _time.time() - _DETECT_CACHE["at"]
        if cached is not None and (not refresh or age < _DETECT_MIN_REFRESH_S):
            return list(cached)
        devices = _detect_accelerators_now()
        _DETECT_CACHE.update(at=_time.time(), devices=list(devices))
        return devices


def _detect_accelerators_now() -> List[AcceleratorDevice]:
    devices = _detect_nvidia_cuda()
    names = {d.name for d in devices}
    devices.extend(_detect_opencl_runtime_gpus(names))
    names = {d.name for d in devices}
    devices.extend(_detect_display_gpus(names))
    return devices


def select_accelerator(refresh: bool = False) -> AcceleratorPlan:
    devices = detect_accelerators(refresh=refresh)
    usable = [d for d in devices if d.usable_for_processing]
    if _force_cpu():
        return AcceleratorPlan(
            mode="cpu",
            selected=None,
            devices=devices,
            cpu_fallback=True,
            detail="CPU forced by PARALLAX3D_FORCE_CPU or ODM_NO_GPU",
        )
    if usable:
        selected = usable[0]
        return AcceleratorPlan(
            mode=f"gpu-{selected.backend}",
            selected=selected,
            devices=devices,
            cpu_fallback=False,
            detail=f"Using {selected.backend.upper()} accelerator: {selected.name}",
        )
    if devices:
        return AcceleratorPlan(
            mode="cpu-with-gpu-present",
            selected=None,
            devices=devices,
            cpu_fallback=True,
            detail="GPU detected, but no compatible processing backend is registered yet; using CPU",
        )
    return AcceleratorPlan(
        mode="cpu",
        selected=None,
        devices=[],
        cpu_fallback=True,
        detail="No GPU detected; using CPU",
    )
