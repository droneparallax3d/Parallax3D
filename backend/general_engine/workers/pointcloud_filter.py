# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""PLY point-cloud filtering worker with optional OpenCL acceleration."""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices


@dataclass(frozen=True)
class PointCloudFilterOptions:
    input_path: str
    output_path: str
    z_min: Optional[float] = None
    z_max: Optional[float] = None
    stride: int = 1
    scale: float = 1.0
    prefer_gpu: bool = True


@dataclass(frozen=True)
class PointCloudFilterResult:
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


_PLY_TO_NUMPY = {
    "char": "i1",
    "uchar": "u1",
    "int8": "i1",
    "uint8": "u1",
    "short": "i2",
    "ushort": "u2",
    "int16": "i2",
    "uint16": "u2",
    "int": "i4",
    "uint": "u4",
    "int32": "i4",
    "uint32": "u4",
    "float": "f4",
    "float32": "f4",
    "double": "f8",
    "float64": "f8",
}


def _read_header(path: str) -> Tuple[str, int, List[Tuple[str, str]], int]:
    with open(path, "rb") as f:
        first = f.readline().decode("ascii", "ignore").strip()
        if first != "ply":
            raise ValueError("Input is not a PLY file")
        fmt = ""
        vertex_count = 0
        vertex_props: List[Tuple[str, str]] = []
        in_vertex = False
        while True:
            raw = f.readline()
            if not raw:
                raise ValueError("PLY header ended unexpectedly")
            line = raw.decode("ascii", "ignore").strip()
            if line.startswith("format "):
                fmt = line.split()[1]
            elif line.startswith("element "):
                parts = line.split()
                in_vertex = len(parts) >= 3 and parts[1] == "vertex"
                if in_vertex:
                    vertex_count = int(parts[2])
            elif in_vertex and line.startswith("property "):
                parts = line.split()
                if len(parts) == 3:
                    vertex_props.append((parts[2], parts[1]))
                elif len(parts) > 3 and parts[1] == "list":
                    raise ValueError("List properties are not supported in vertex data")
            elif line == "end_header":
                return fmt, vertex_count, vertex_props, f.tell()


def _dtype_from_props(props: List[Tuple[str, str]]) -> np.dtype:
    fields = []
    for name, ply_type in props:
        np_type = _PLY_TO_NUMPY.get(ply_type)
        if not np_type:
            raise ValueError(f"Unsupported PLY property type: {ply_type}")
        fields.append((name, "<" + np_type))
    return np.dtype(fields)


def _read_vertices(path: str) -> Tuple[np.ndarray, Dict[str, np.ndarray]]:
    fmt, count, props, offset = _read_header(path)
    prop_names = [name for name, _ in props]
    for required in ("x", "y", "z"):
        if required not in prop_names:
            raise ValueError(f"PLY is missing vertex property: {required}")

    if fmt == "binary_little_endian":
        dtype = _dtype_from_props(props)
        with open(path, "rb") as f:
            f.seek(offset)
            raw = np.fromfile(f, dtype=dtype, count=count)
        xyz = np.column_stack(
            [
                raw["x"].astype("float32", copy=False),
                raw["y"].astype("float32", copy=False),
                raw["z"].astype("float32", copy=False),
            ]
        )
        attrs = {name: raw[name] for name in prop_names if name not in {"x", "y", "z"}}
        return xyz, attrs

    if fmt == "ascii":
        rows = []
        with open(path, "r", encoding="ascii", errors="ignore") as f:
            for line in f:
                if line.strip() == "end_header":
                    break
            for _ in range(count):
                line = f.readline()
                if not line:
                    break
                rows.append(line.split())
        arr = np.asarray(rows, dtype="float64")
        index = {name: i for i, name in enumerate(prop_names)}
        xyz = np.column_stack([arr[:, index["x"]], arr[:, index["y"]], arr[:, index["z"]]]).astype("float32")
        attrs: Dict[str, np.ndarray] = {}
        for name, ply_type in props:
            if name in {"x", "y", "z"}:
                continue
            np_type = np.dtype(_PLY_TO_NUMPY[ply_type])
            attrs[name] = arr[:, index[name]].astype(np_type)
        return xyz, attrs

    raise ValueError(f"Unsupported PLY format: {fmt}")


def _write_binary_ply(path: str, xyz: np.ndarray, attrs: Dict[str, np.ndarray]) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    n = int(xyz.shape[0])
    keep_attrs = [name for name in ("red", "green", "blue", "alpha") if name in attrs]
    dtype_fields = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    normalized_attrs: Dict[str, np.ndarray] = {}
    for name in keep_attrs:
        if attrs[name].dtype.kind == "u" and attrs[name].dtype.itemsize == 1:
            normalized_attrs[name] = attrs[name]
            dtype_fields.append((name, "u1"))
        else:
            normalized_attrs[name] = attrs[name].astype("f4", copy=False)
            dtype_fields.append((name, "<f4"))
    out = np.empty(n, dtype=np.dtype(dtype_fields))
    out["x"] = xyz[:, 0].astype("float32", copy=False)
    out["y"] = xyz[:, 1].astype("float32", copy=False)
    out["z"] = xyz[:, 2].astype("float32", copy=False)
    for name in keep_attrs:
        out[name] = normalized_attrs[name]

    with open(path, "wb") as f:
        f.write(b"ply\n")
        f.write(b"format binary_little_endian 1.0\n")
        f.write(f"element vertex {n}\n".encode("ascii"))
        f.write(b"property float x\nproperty float y\nproperty float z\n")
        for name in keep_attrs:
            kind = normalized_attrs[name].dtype.kind
            itemsize = normalized_attrs[name].dtype.itemsize
            ply_type = "uchar" if kind == "u" and itemsize == 1 else "float"
            f.write(f"property {ply_type} {name}\n".encode("ascii"))
        f.write(b"end_header\n")
        out.tofile(f)


def _cpu_filter(
    xyz: np.ndarray,
    attrs: Dict[str, np.ndarray],
    opts: PointCloudFilterOptions,
) -> Tuple[np.ndarray, Dict[str, np.ndarray]]:
    mask = np.ones(xyz.shape[0], dtype=bool)
    if opts.z_min is not None:
        mask &= xyz[:, 2] >= float(opts.z_min)
    if opts.z_max is not None:
        mask &= xyz[:, 2] <= float(opts.z_max)
    if opts.stride > 1:
        stride_mask = np.zeros(xyz.shape[0], dtype=bool)
        stride_mask[:: opts.stride] = True
        mask &= stride_mask
    out_xyz = xyz[mask].copy()
    if opts.scale != 1.0:
        out_xyz *= float(opts.scale)
    out_attrs = {name: values[mask].copy() for name, values in attrs.items()}
    return out_xyz, out_attrs


def _opencl_filter(
    xyz: np.ndarray,
    attrs: Dict[str, np.ndarray],
    opts: PointCloudFilterOptions,
) -> Tuple[np.ndarray, Dict[str, np.ndarray]]:
    # Windows app launches can have restricted cache locations. Disabling the
    # PyOpenCL kernel cache avoids cache-permission failures without changing
    # the compute result.
    os.environ.setdefault("PYOPENCL_NO_CACHE", "1")

    import pyopencl as cl  # type: ignore

    device = _selected_opencl_device()
    if device is None:
        raise RuntimeError("No OpenCL GPU device available")

    platforms = cl.get_platforms()
    chosen = None
    for platform_obj in platforms:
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
    z_min = np.float32(opts.z_min if opts.z_min is not None else -3.402823e38)
    z_max = np.float32(opts.z_max if opts.z_max is not None else 3.402823e38)
    stride = np.int32(max(1, opts.stride))
    scale = np.float32(opts.scale)

    mask = np.empty(xyz.shape[0], dtype=np.uint8)
    buf_mask = cl.Buffer(ctx, mf.WRITE_ONLY, mask.nbytes)

    src = """
    __kernel void filter_xyz(
        __global const float4 *xyz_in,
        __global float4 *xyz_out,
        __global uchar *mask,
        const int n,
        const float z_min,
        const float z_max,
        const int stride,
        const float scale)
    {
        int i = get_global_id(0);
        if (i >= n) return;
        float4 p = xyz_in[i];
        uchar keep = (p.z >= z_min && p.z <= z_max && (i % stride) == 0) ? 1 : 0;
        mask[i] = keep;
        xyz_out[i] = (float4)(p.x * scale, p.y * scale, p.z * scale, 0.0f);
    }
    """
    # Pad to float4 for aligned OpenCL reads.
    xyz4 = np.zeros((xyz.shape[0], 4), dtype=np.float32)
    xyz4[:, :3] = np.ascontiguousarray(xyz.astype("float32", copy=False))
    xyz4_out = np.empty_like(xyz4)
    buf_in = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=xyz4)
    buf_out = cl.Buffer(ctx, mf.WRITE_ONLY, xyz4_out.nbytes)
    program = cl.Program(ctx, src).build()
    program.filter_xyz(queue, (int(n),), None, buf_in, buf_out, buf_mask, n, z_min, z_max, stride, scale)
    cl.enqueue_copy(queue, xyz4_out, buf_out)
    cl.enqueue_copy(queue, mask, buf_mask)
    queue.finish()

    keep = mask.astype(bool)
    out_xyz = xyz4_out[keep, :3].copy()
    out_attrs = {name: values[keep].copy() for name, values in attrs.items()}
    return out_xyz, out_attrs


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


def filter_ply(options: PointCloudFilterOptions) -> PointCloudFilterResult:
    start = time.perf_counter()
    input_path = os.path.abspath(options.input_path)
    output_path = os.path.abspath(options.output_path)
    if not os.path.isfile(input_path):
        raise FileNotFoundError(input_path)
    if not input_path.lower().endswith(".ply") or not output_path.lower().endswith(".ply"):
        raise ValueError("PointCloudFilter only supports .ply input/output")
    if options.stride < 1:
        raise ValueError("stride must be >= 1")
    if options.scale <= 0:
        raise ValueError("scale must be > 0")

    xyz, attrs = _read_vertices(input_path)
    backend = "cpu"
    message = "CPU point-cloud filter"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()
    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            out_xyz, out_attrs = _opencl_filter(xyz, attrs, options)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL point-cloud filter on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            out_xyz, out_attrs = _cpu_filter(xyz, attrs, options)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL point-cloud filter disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL point-cloud filter failed and CPU fallback is disabled: {exc}") from exc
        out_xyz, out_attrs = _cpu_filter(xyz, attrs, options)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    _write_binary_ply(output_path, out_xyz, out_attrs)
    elapsed = time.perf_counter() - start
    return PointCloudFilterResult(
        ok=True,
        input_path=input_path,
        output_path=output_path,
        backend=backend,
        input_points=int(xyz.shape[0]),
        output_points=int(out_xyz.shape[0]),
        elapsed_sec=elapsed,
        message=message,
    )
