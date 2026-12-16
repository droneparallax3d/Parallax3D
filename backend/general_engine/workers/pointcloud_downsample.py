# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Voxel-grid PLY point-cloud downsampling worker with optional OpenCL acceleration.

Used by the UI's 3D preview viewer to load large point clouds faster without
touching the actual OpenMVS/ODM dense-cloud or mesh output files. The voxel
index for every point (the per-point transform, which is the dominant cost
for large clouds) is computed on the GPU when available; grouping points by
voxel and averaging is done on CPU with numpy, which stays correct and
identical regardless of backend.
"""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices
from .pointcloud_filter import _read_vertices, _write_binary_ply


@dataclass(frozen=True)
class PointCloudDownsampleOptions:
    input_path: str
    output_path: str
    voxel_size: float = 0.05
    prefer_gpu: bool = True


@dataclass(frozen=True)
class PointCloudDownsampleResult:
    ok: bool
    input_path: str
    output_path: str
    backend: str
    input_points: int
    output_points: int
    elapsed_sec: float
    message: str

    def to_dict(self) -> dict:
        return asdict(self)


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


def _voxel_indices_cpu(xyz: np.ndarray, voxel_size: float) -> np.ndarray:
    return np.floor(xyz / voxel_size).astype(np.int64)


def _voxel_indices_opencl(xyz: np.ndarray, voxel_size: float) -> np.ndarray:
    os.environ.setdefault("PYOPENCL_NO_CACHE", "1")
    import pyopencl as cl  # type: ignore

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
    mf = cl.mem_flags
    n = np.int32(xyz.shape[0])
    inv_voxel = np.float32(1.0 / voxel_size)

    xyz4 = np.zeros((xyz.shape[0], 4), dtype=np.float32)
    xyz4[:, :3] = np.ascontiguousarray(xyz.astype("float32", copy=False))
    idx4 = np.empty((xyz.shape[0], 4), dtype=np.int32)

    src = """
    __kernel void voxel_index(
        __global const float4 *xyz_in,
        __global int4 *idx_out,
        const int n,
        const float inv_voxel)
    {
        int i = get_global_id(0);
        if (i >= n) return;
        float4 p = xyz_in[i];
        idx_out[i] = (int4)(
            (int)floor(p.x * inv_voxel),
            (int)floor(p.y * inv_voxel),
            (int)floor(p.z * inv_voxel),
            0);
    }
    """
    buf_in = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=xyz4)
    buf_out = cl.Buffer(ctx, mf.WRITE_ONLY, idx4.nbytes)
    program = cl.Program(ctx, src).build()
    program.voxel_index(queue, (int(n),), None, buf_in, buf_out, n, inv_voxel)
    cl.enqueue_copy(queue, idx4, buf_out)
    queue.finish()
    return idx4[:, :3].astype(np.int64)


def _group_average(
    xyz: np.ndarray,
    attrs: Dict[str, np.ndarray],
    voxel_idx: np.ndarray,
) -> Tuple[np.ndarray, Dict[str, np.ndarray]]:
    # Combine the 3 integer voxel coordinates into one key for grouping.
    shifted = voxel_idx - voxel_idx.min(axis=0)
    dims = shifted.max(axis=0) + 1
    keys = (shifted[:, 0].astype(np.int64) * dims[1] + shifted[:, 1]) * dims[2] + shifted[:, 2]

    order = np.argsort(keys, kind="stable")
    sorted_keys = keys[order]
    unique_keys, start_idx, counts = np.unique(sorted_keys, return_index=True, return_counts=True)

    sorted_xyz = xyz[order]
    sums_xyz = np.add.reduceat(sorted_xyz, start_idx, axis=0)
    out_xyz = (sums_xyz / counts[:, None]).astype(np.float32)

    out_attrs: Dict[str, np.ndarray] = {}
    for name, values in attrs.items():
        sorted_values = values[order].astype(np.float64, copy=False)
        sums_values = np.add.reduceat(sorted_values, start_idx, axis=0)
        averaged = sums_values / counts
        out_attrs[name] = averaged.astype(values.dtype, copy=False)

    return out_xyz, out_attrs


def downsample_ply(options: PointCloudDownsampleOptions) -> PointCloudDownsampleResult:
    start = time.perf_counter()
    input_path = os.path.abspath(options.input_path)
    output_path = os.path.abspath(options.output_path)
    if not os.path.isfile(input_path):
        raise FileNotFoundError(input_path)
    if not input_path.lower().endswith(".ply") or not output_path.lower().endswith(".ply"):
        raise ValueError("PointCloudDownsample only supports .ply input/output")
    if options.voxel_size <= 0:
        raise ValueError("voxel_size must be > 0")

    xyz, attrs = _read_vertices(input_path)
    backend = "cpu"
    message = "CPU voxel downsample"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()

    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            voxel_idx = _voxel_indices_opencl(xyz, options.voxel_size)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL voxel index on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            voxel_idx = _voxel_indices_cpu(xyz, options.voxel_size)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL voxel index disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL voxel downsample failed and CPU fallback is disabled: {exc}") from exc
        voxel_idx = _voxel_indices_cpu(xyz, options.voxel_size)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    out_xyz, out_attrs = _group_average(xyz, attrs, voxel_idx)
    _write_binary_ply(output_path, out_xyz, out_attrs)
    elapsed = time.perf_counter() - start
    return PointCloudDownsampleResult(
        ok=True,
        input_path=input_path,
        output_path=output_path,
        backend=backend,
        input_points=int(xyz.shape[0]),
        output_points=int(out_xyz.shape[0]),
        elapsed_sec=elapsed,
        message=message,
    )
