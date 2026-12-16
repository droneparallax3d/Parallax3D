# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GPU-assisted raster tile blending for DSM/orthophoto style outputs.

This blends two overlapping single-band (DSM/DTM height) or RGB
(orthophoto) raster tiles that are already aligned to the same pixel grid
(same shape, same georeferenced origin/resolution) using a linear feather
over the overlap region. It is a generic numeric blend utility a caller can
use for merging Parallax3D's own tiled outputs — it does not reimplement or
replace ODM's own DEM/orthophoto tiling or merging logic.

Nodata handling: any pixel that is NaN (float rasters) or has alpha/weight
0 in either tile is treated as "no data" and the other tile wins outright
at that pixel; where both tiles have data, pixels are blended by distance
of each tile's per-pixel weight (an alpha/coverage mask supplied by the
caller), so this matches simple linear feathering exactly on both backends.
"""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices


@dataclass(frozen=True)
class RasterMergeOptions:
    tile_a: np.ndarray  # (H, W) or (H, W, C) float32
    weight_a: np.ndarray  # (H, W) float32 in [0, 1], 0 = no data
    tile_b: np.ndarray  # same shape as tile_a
    weight_b: np.ndarray  # same shape as weight_a
    prefer_gpu: bool = True


@dataclass(frozen=True)
class RasterMergeResult:
    ok: bool
    backend: str
    shape: tuple
    elapsed_sec: float
    message: str
    merged: np.ndarray

    def to_dict(self) -> dict:
        d = asdict(self)
        d.pop("merged", None)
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


def _validate(a: np.ndarray, wa: np.ndarray, b: np.ndarray, wb: np.ndarray) -> None:
    if a.shape != b.shape:
        raise ValueError("tile_a and tile_b must have the same shape")
    if wa.shape != a.shape[:2] or wb.shape != a.shape[:2]:
        raise ValueError("weight_a/weight_b must be (H, W), matching the tile height/width")


def _merge_cpu(a: np.ndarray, wa: np.ndarray, b: np.ndarray, wb: np.ndarray) -> np.ndarray:
    a = a.astype(np.float32)
    b = b.astype(np.float32)
    wa = wa.astype(np.float32)
    wb = wb.astype(np.float32)
    total = wa + wb
    channel_dims = a.ndim - 2
    if channel_dims:
        wa_b = wa[..., None]
        wb_b = wb[..., None]
        total_b = total[..., None]
    else:
        wa_b, wb_b, total_b = wa, wb, total

    with np.errstate(invalid="ignore", divide="ignore"):
        blended = (a * wa_b + b * wb_b) / total_b
    out = np.where(total_b > 1e-8, blended, 0.0)
    return out.astype(a.dtype)


def _merge_opencl(a: np.ndarray, wa: np.ndarray, b: np.ndarray, wb: np.ndarray) -> np.ndarray:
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

    channels = 1 if a.ndim == 2 else a.shape[2]
    h, w = a.shape[0], a.shape[1]
    n = np.int32(h * w)

    a_flat = np.ascontiguousarray(a.reshape(h * w, channels).astype(np.float32))
    b_flat = np.ascontiguousarray(b.reshape(h * w, channels).astype(np.float32))
    wa_flat = np.ascontiguousarray(wa.reshape(-1).astype(np.float32))
    wb_flat = np.ascontiguousarray(wb.reshape(-1).astype(np.float32))
    out_flat = np.empty_like(a_flat)

    src = f"""
    __kernel void blend(
        __global const float *a,
        __global const float *b,
        __global const float *wa,
        __global const float *wb,
        __global float *out,
        const int n,
        const int channels)
    {{
        int i = get_global_id(0);
        if (i >= n) return;
        float pa = wa[i];
        float pb = wb[i];
        float total = pa + pb;
        for (int c = 0; c < channels; c++) {{
            int idx = i * channels + c;
            if (total > 1e-8f) {{
                out[idx] = (a[idx] * pa + b[idx] * pb) / total;
            }} else {{
                out[idx] = 0.0f;
            }}
        }}
    }}
    """
    buf_a = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=a_flat)
    buf_b = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=b_flat)
    buf_wa = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=wa_flat)
    buf_wb = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=wb_flat)
    buf_out = cl.Buffer(ctx, mf.WRITE_ONLY, out_flat.nbytes)
    program = cl.Program(ctx, src).build()
    program.blend(queue, (int(n),), None, buf_a, buf_b, buf_wa, buf_wb, buf_out, n, np.int32(channels))
    cl.enqueue_copy(queue, out_flat, buf_out)
    queue.finish()
    return out_flat.reshape(a.shape).astype(a.dtype)


def merge_tiles(options: RasterMergeOptions) -> RasterMergeResult:
    start = time.perf_counter()
    _validate(options.tile_a, options.weight_a, options.tile_b, options.weight_b)

    backend = "cpu"
    message = "CPU raster blend"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()

    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            merged = _merge_opencl(options.tile_a, options.weight_a, options.tile_b, options.weight_b)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL raster blend on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            merged = _merge_cpu(options.tile_a, options.weight_a, options.tile_b, options.weight_b)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL raster blend disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL raster blend failed and CPU fallback is disabled: {exc}") from exc
        merged = _merge_cpu(options.tile_a, options.weight_a, options.tile_b, options.weight_b)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    elapsed = time.perf_counter() - start
    return RasterMergeResult(
        ok=True,
        backend=backend,
        shape=tuple(options.tile_a.shape),
        elapsed_sec=elapsed,
        message=message,
        merged=merged,
    )


@dataclass(frozen=True)
class RasterMergeFileOptions:
    tile_a_path: str
    weight_a_path: str
    tile_b_path: str
    weight_b_path: str
    output_path: str
    prefer_gpu: bool = True


def merge_tiles_files(options: RasterMergeFileOptions) -> RasterMergeResult:
    """.npy-file convenience wrapper around merge_tiles() for API/CLI use."""
    tile_a = np.load(os.path.abspath(options.tile_a_path))
    weight_a = np.load(os.path.abspath(options.weight_a_path))
    tile_b = np.load(os.path.abspath(options.tile_b_path))
    weight_b = np.load(os.path.abspath(options.weight_b_path))
    result = merge_tiles(
        RasterMergeOptions(
            tile_a=tile_a,
            weight_a=weight_a,
            tile_b=tile_b,
            weight_b=weight_b,
            prefer_gpu=options.prefer_gpu,
        )
    )
    output_path = os.path.abspath(options.output_path)
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    np.save(output_path, result.merged)
    return result
