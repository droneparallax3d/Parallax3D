# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GPU-assisted image thumbnail/preview generation.

Used by the UI's image gallery/preview panels to downscale full-resolution
drone photos without touching the images used for feature extraction/SfM at
all (it always reads the original file and writes a separate output file).
On GPU this uses OpenCL's hardware bilinear image sampler; the CPU path uses
the same bilinear formula in numpy so both backends match.
"""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices


@dataclass(frozen=True)
class ImageThumbnailOptions:
    input_path: str
    output_path: str
    max_size: int = 512
    prefer_gpu: bool = True


@dataclass(frozen=True)
class ImageThumbnailResult:
    ok: bool
    input_path: str
    output_path: str
    backend: str
    input_size: tuple
    output_size: tuple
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


def _target_size(width: int, height: int, max_size: int) -> tuple:
    if width <= max_size and height <= max_size:
        return width, height
    scale = max_size / float(max(width, height))
    return max(1, round(width * scale)), max(1, round(height * scale))


def _load_rgba(path: str) -> np.ndarray:
    from PIL import Image  # type: ignore

    with Image.open(path) as img:
        return np.array(img.convert("RGBA"))


def _save_rgb(path: str, rgba: np.ndarray) -> None:
    from PIL import Image  # type: ignore

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    Image.fromarray(rgba[:, :, :3], mode="RGB").save(path, quality=88)


def _resize_cpu(src: np.ndarray, out_w: int, out_h: int) -> np.ndarray:
    in_h, in_w = src.shape[0], src.shape[1]
    xs = (np.arange(out_w) + 0.5) * (in_w / out_w) - 0.5
    ys = (np.arange(out_h) + 0.5) * (in_h / out_h) - 0.5
    xs = np.clip(xs, 0, in_w - 1)
    ys = np.clip(ys, 0, in_h - 1)

    x0 = np.floor(xs).astype(np.int32)
    x1 = np.clip(x0 + 1, 0, in_w - 1)
    y0 = np.floor(ys).astype(np.int32)
    y1 = np.clip(y0 + 1, 0, in_h - 1)
    fx = (xs - x0).reshape(1, -1, 1)
    fy = (ys - y0).reshape(-1, 1, 1)

    src_f = src.astype(np.float32)
    top = src_f[y0][:, x0] * (1 - fx) + src_f[y0][:, x1] * fx
    bot = src_f[y1][:, x0] * (1 - fx) + src_f[y1][:, x1] * fx
    out = top * (1 - fy) + bot * fy
    return np.clip(out, 0, 255).astype(np.uint8)


def _resize_opencl(src: np.ndarray, out_w: int, out_h: int) -> np.ndarray:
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

    in_h, in_w = src.shape[0], src.shape[1]
    src_rgba = np.ascontiguousarray(src[:, :, :4] if src.shape[2] == 4 else np.dstack([src, np.full(src.shape[:2], 255, np.uint8)]))

    fmt = cl.ImageFormat(cl.channel_order.RGBA, cl.channel_type.UNORM_INT8)
    image = cl.Image(ctx, cl.mem_flags.READ_ONLY | cl.mem_flags.COPY_HOST_PTR, fmt, shape=(in_w, in_h), hostbuf=src_rgba)
    sampler = cl.Sampler(ctx, True, cl.addressing_mode.CLAMP_TO_EDGE, cl.filter_mode.LINEAR)

    out_fmt = cl.ImageFormat(cl.channel_order.RGBA, cl.channel_type.UNORM_INT8)
    out_image = cl.Image(ctx, cl.mem_flags.WRITE_ONLY, out_fmt, shape=(out_w, out_h))

    src_code = """
    __kernel void resize_bilinear(
        __read_only image2d_t src,
        __write_only image2d_t dst,
        sampler_t sampler,
        const int out_w,
        const int out_h)
    {
        int gx = get_global_id(0);
        int gy = get_global_id(1);
        if (gx >= out_w || gy >= out_h) return;
        float2 uv = (float2)((gx + 0.5f) / out_w, (gy + 0.5f) / out_h);
        float4 color = read_imagef(src, sampler, uv);
        write_imagef(dst, (int2)(gx, gy), color);
    }
    """
    program = cl.Program(ctx, src_code).build()
    program.resize_bilinear(queue, (out_w, out_h), None, image, out_image, sampler, np.int32(out_w), np.int32(out_h))

    out_host = np.empty((out_h, out_w, 4), dtype=np.uint8)
    cl.enqueue_copy(queue, out_host, out_image, origin=(0, 0), region=(out_w, out_h))
    queue.finish()
    return out_host


def make_thumbnail(options: ImageThumbnailOptions) -> ImageThumbnailResult:
    start = time.perf_counter()
    input_path = os.path.abspath(options.input_path)
    output_path = os.path.abspath(options.output_path)
    if not os.path.isfile(input_path):
        raise FileNotFoundError(input_path)
    if options.max_size <= 0:
        raise ValueError("max_size must be > 0")

    rgba = _load_rgba(input_path)
    in_h, in_w = rgba.shape[0], rgba.shape[1]
    out_w, out_h = _target_size(in_w, in_h, options.max_size)

    backend = "cpu"
    message = "CPU bilinear resize"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()

    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            out_rgba = _resize_opencl(rgba, out_w, out_h)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL bilinear resize on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            out_rgba = _resize_cpu(rgba, out_w, out_h)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL resize disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL thumbnail resize failed and CPU fallback is disabled: {exc}") from exc
        out_rgba = _resize_cpu(rgba, out_w, out_h)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    _save_rgb(output_path, out_rgba)
    elapsed = time.perf_counter() - start
    return ImageThumbnailResult(
        ok=True,
        input_path=input_path,
        output_path=output_path,
        backend=backend,
        input_size=(in_w, in_h),
        output_size=(out_w, out_h),
        elapsed_sec=elapsed,
        message=message,
    )
