# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GPU-assisted per-image color/gain correction.

This applies a per-channel gain and offset to an image (the numeric
operation behind exposure/white-balance style color balancing) so images can
be matched toward a shared brightness/color reference before mosaicking.
It does NOT reimplement ODM's own color-balancing/seam-leveling algorithm —
it is a standalone, reusable gain-correction pass a caller can use on
individual images, with an OpenCL elementwise kernel doing the actual
per-pixel multiply-add for large images, and an identical numpy CPU path.
"""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass
from typing import Tuple

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices


@dataclass(frozen=True)
class ColorBalanceOptions:
    input_path: str
    output_path: str
    gain: Tuple[float, float, float] = (1.0, 1.0, 1.0)
    offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    prefer_gpu: bool = True


@dataclass(frozen=True)
class ColorBalanceResult:
    ok: bool
    input_path: str
    output_path: str
    backend: str
    width: int
    height: int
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


def _load_rgb(path: str) -> np.ndarray:
    from PIL import Image  # type: ignore

    with Image.open(path) as img:
        return np.array(img.convert("RGB"))


def _save_rgb(path: str, rgb: np.ndarray) -> None:
    from PIL import Image  # type: ignore

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    Image.fromarray(rgb, mode="RGB").save(path, quality=92)


def _apply_cpu(rgb: np.ndarray, gain, offset) -> np.ndarray:
    out = rgb.astype(np.float32)
    for c in range(3):
        out[:, :, c] = out[:, :, c] * float(gain[c]) + float(offset[c])
    return np.clip(out, 0, 255).astype(np.uint8)


def _apply_opencl(rgb: np.ndarray, gain, offset) -> np.ndarray:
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

    h, w = rgb.shape[0], rgb.shape[1]
    rgba = np.dstack([rgb, np.full((h, w), 255, np.uint8)]).astype(np.float32) / 255.0
    n_pixels = np.int32(h * w)
    gain_v = np.array(list(gain) + [1.0], dtype=np.float32)
    offset_v = np.array([o / 255.0 for o in offset] + [0.0], dtype=np.float32)

    src = """
    __kernel void apply_gain(
        __global float4 *pixels,
        const int n,
        const float4 gain,
        const float4 offset)
    {
        int i = get_global_id(0);
        if (i >= n) return;
        float4 p = pixels[i];
        float4 result = p * gain + offset;
        result = clamp(result, 0.0f, 1.0f);
        pixels[i] = (float4)(result.x, result.y, result.z, p.w);
    }
    """
    flat = rgba.reshape(-1, 4)
    buf = cl.Buffer(ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=flat)
    program = cl.Program(ctx, src).build()
    import pyopencl.cltypes as cltypes  # type: ignore

    program.apply_gain(
        queue,
        (int(n_pixels),),
        None,
        buf,
        n_pixels,
        cltypes.make_float4(*gain_v),
        cltypes.make_float4(*offset_v),
    )
    cl.enqueue_copy(queue, flat, buf)
    queue.finish()
    out = (flat.reshape(h, w, 4)[:, :, :3] * 255.0).clip(0, 255).astype(np.uint8)
    return out


def apply_color_balance(options: ColorBalanceOptions) -> ColorBalanceResult:
    start = time.perf_counter()
    input_path = os.path.abspath(options.input_path)
    output_path = os.path.abspath(options.output_path)
    if not os.path.isfile(input_path):
        raise FileNotFoundError(input_path)

    rgb = _load_rgb(input_path)
    h, w = rgb.shape[0], rgb.shape[1]

    backend = "cpu"
    message = "CPU color balance"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()

    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            out_rgb = _apply_opencl(rgb, options.gain, options.offset)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL color balance on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            out_rgb = _apply_cpu(rgb, options.gain, options.offset)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL color balance disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL color balance failed and CPU fallback is disabled: {exc}") from exc
        out_rgb = _apply_cpu(rgb, options.gain, options.offset)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    _save_rgb(output_path, out_rgb)
    elapsed = time.perf_counter() - start
    return ColorBalanceResult(
        ok=True,
        input_path=input_path,
        output_path=output_path,
        backend=backend,
        width=int(w),
        height=int(h),
        elapsed_sec=elapsed,
        message=message,
    )
