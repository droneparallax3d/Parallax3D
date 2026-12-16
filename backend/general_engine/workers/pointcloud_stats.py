# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GPU-assisted point-cloud diagnostics: bounding box, centroid, spread.

Used for report/diagnostic generation (e.g. sparse/dense cloud QA) without
altering any reconstruction output. On GPU this uses pyopencl.array's
built-in parallel reductions (sum/min/max), which are the genuinely
CPU-heavy part for large clouds; the CPU path computes the same reductions
with numpy so both backends produce identical numbers.
"""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass
from typing import Optional

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices
from .pointcloud_filter import _read_vertices


@dataclass(frozen=True)
class PointCloudStatsOptions:
    input_path: str
    prefer_gpu: bool = True


@dataclass(frozen=True)
class PointCloudStatsResult:
    ok: bool
    input_path: str
    backend: str
    point_count: int
    min_xyz: tuple
    max_xyz: tuple
    centroid_xyz: tuple
    rms_radius: float
    elapsed_sec: float
    message: str

    def to_dict(self) -> dict:
        d = asdict(self)
        return d


def _general_engine_mode() -> str:
    mode = os.environ.get("PARALLAX3D_GENERAL_ENGINE_MODE", "auto").strip().lower()
    return mode if mode in {"auto", "cpu", "gpu"} else "auto"


def _cpu_fallback_allowed() -> bool:
    value = os.environ.get("PARALLAX3D_GENERAL_ENGINE_CPU_FALLBACK", "1").strip().lower()
    return value not in {"0", "false", "no", "off"}


def _selected_opencl_device():
    requested_name = os.environ.get("PARALLAX3D_GENERAL_ENGINE_DEVICE", "").strip()
    requested_backend = os.environ.get("PARALLAX3D_GENERAL_ENGINE_BACKEND", "").strip().lower()
    gpus = [device for device in list_opencl_devices() if device.type == "gpu"]
    if requested_name:
        for device in gpus:
            if device.name.strip() == requested_name:
                return device
    if requested_backend:
        for device in gpus:
            text = f"{device.vendor} {device.platform} {device.name}".lower()
            if "intel" in requested_backend and "intel" in text:
                return device
            if "amd" in requested_backend and ("amd" in text or "advanced micro" in text):
                return device
            if "nvidia" in requested_backend and "nvidia" in text:
                return device
    return first_gpu_opencl_device()


def _stats_cpu(xyz: np.ndarray):
    mn = xyz.min(axis=0)
    mx = xyz.max(axis=0)
    centroid = xyz.mean(axis=0)
    d2 = np.sum((xyz - centroid) ** 2, axis=1)
    rms = float(np.sqrt(d2.mean()))
    return mn, mx, centroid, rms


def _stats_opencl(xyz: np.ndarray):
    os.environ.setdefault("PYOPENCL_NO_CACHE", "1")
    import pyopencl as cl  # type: ignore
    import pyopencl.array as cl_array  # type: ignore

    device = _selected_opencl_device()
    if device is None:
        raise RuntimeError("No OpenCL GPU device available")

    chosen = None
    for platform_obj in cl.get_platforms():
        for dev in platform_obj.get_devices(device_type=cl.device_type.GPU):
            if dev.name.strip() == device.name:
                chosen = dev
                break
        if chosen is not None:
            break
    if chosen is None:
        raise RuntimeError("OpenCL GPU disappeared during worker start")

    ctx = cl.Context([chosen])
    queue = cl.CommandQueue(ctx)

    x = cl_array.to_device(queue, np.ascontiguousarray(xyz[:, 0].astype(np.float64)))
    y = cl_array.to_device(queue, np.ascontiguousarray(xyz[:, 1].astype(np.float64)))
    z = cl_array.to_device(queue, np.ascontiguousarray(xyz[:, 2].astype(np.float64)))

    n = xyz.shape[0]
    mn = np.array([
        cl_array.min(x).get(),
        cl_array.min(y).get(),
        cl_array.min(z).get(),
    ])
    mx = np.array([
        cl_array.max(x).get(),
        cl_array.max(y).get(),
        cl_array.max(z).get(),
    ])
    centroid = np.array([
        (cl_array.sum(x) / n).get(),
        (cl_array.sum(y) / n).get(),
        (cl_array.sum(z) / n).get(),
    ])

    dx = x - float(centroid[0])
    dy = y - float(centroid[1])
    dz = z - float(centroid[2])
    d2 = dx * dx + dy * dy + dz * dz
    rms = float(np.sqrt((cl_array.sum(d2) / n).get()))

    return mn, mx, centroid, rms


def compute_stats(options: PointCloudStatsOptions) -> PointCloudStatsResult:
    start = time.perf_counter()
    input_path = os.path.abspath(options.input_path)
    if not os.path.isfile(input_path):
        raise FileNotFoundError(input_path)
    if not input_path.lower().endswith(".ply"):
        raise ValueError("PointCloudStats only supports .ply input")

    xyz, _attrs = _read_vertices(input_path)
    xyz64 = xyz.astype(np.float64, copy=False)
    backend = "cpu"
    message = "CPU point-cloud stats"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()

    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            mn, mx, centroid, rms = _stats_opencl(xyz64)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL point-cloud stats on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            mn, mx, centroid, rms = _stats_cpu(xyz64)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL point-cloud stats disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL point-cloud stats failed and CPU fallback is disabled: {exc}") from exc
        mn, mx, centroid, rms = _stats_cpu(xyz64)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    elapsed = time.perf_counter() - start
    return PointCloudStatsResult(
        ok=True,
        input_path=input_path,
        backend=backend,
        point_count=int(xyz.shape[0]),
        min_xyz=tuple(float(v) for v in mn),
        max_xyz=tuple(float(v) for v in mx),
        centroid_xyz=tuple(float(v) for v in centroid),
        rms_radius=rms,
        elapsed_sec=elapsed,
        message=message,
    )
