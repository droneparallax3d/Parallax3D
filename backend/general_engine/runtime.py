# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Optional GPU runtimes for vendor-neutral workers."""

from __future__ import annotations

import os
from dataclasses import asdict, dataclass
from typing import List, Optional


@dataclass(frozen=True)
class OpenCLDevice:
    platform: str
    name: str
    vendor: str
    type: str

    def to_dict(self) -> dict:
        return asdict(self)


def list_opencl_devices() -> List[OpenCLDevice]:
    """Return OpenCL devices if pyopencl and a platform driver are installed."""
    # Set before importing pyopencl. Some Windows desktop launches cannot use
    # PyOpenCL's default cache location, which otherwise blocks kernel builds.
    os.environ.setdefault("PYOPENCL_NO_CACHE", "1")

    try:
        import pyopencl as cl  # type: ignore
    except Exception:
        return []

    devices: List[OpenCLDevice] = []
    try:
        for platform in cl.get_platforms():
            for device in platform.get_devices():
                dtype = "gpu" if device.type & cl.device_type.GPU else "cpu"
                devices.append(
                    OpenCLDevice(
                        platform=platform.name,
                        name=device.name.strip(),
                        vendor=device.vendor.strip(),
                        type=dtype,
                    )
                )
    except Exception:
        return []
    return devices


def first_gpu_opencl_device() -> Optional[OpenCLDevice]:
    for device in list_opencl_devices():
        if device.type == "gpu":
            return device
    return None
