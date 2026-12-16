# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""GPU-assisted per-point normal estimation for the 3D preview viewer.

This estimates a surface normal at every point from its local neighborhood
so the preview viewer can shade the point cloud. It is a visualization aid
only — it never touches OpenMVS/ODM's own dense cloud, mesh, or normals.

Neighbor lookup (grid binning, an O(n) CPU step) is done once with numpy.
The expensive per-point work — building the 3x3 covariance matrix over each
point's neighborhood and solving for its smallest eigenvector — is what
actually dominates cost for large clouds and is what the OpenCL kernel does
in parallel, one point per work item, using a closed-form symmetric 3x3
eigensolver (no iterative solver, so it is deterministic and matches the
CPU numpy.linalg.eigh path).
"""

from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass
from typing import Dict, Optional

import numpy as np

from general_engine.runtime import first_gpu_opencl_device, list_opencl_devices
from .pointcloud_filter import _read_vertices, _write_binary_ply

MAX_NEIGHBORS = 32


@dataclass(frozen=True)
class PointCloudNormalsOptions:
    input_path: str
    output_path: str
    radius: float = 0.1
    prefer_gpu: bool = True


@dataclass(frozen=True)
class PointCloudNormalsResult:
    ok: bool
    input_path: str
    output_path: str
    backend: str
    point_count: int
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


def _build_neighbor_table(xyz: np.ndarray, radius: float) -> np.ndarray:
    """Grid-bin points and gather up to MAX_NEIGHBORS from the 3x3x3 block of
    cells around each point. Returns an (n, MAX_NEIGHBORS) int32 array of
    neighbor indices, padded with -1."""
    n = xyz.shape[0]
    cell = radius
    keys = np.floor(xyz / cell).astype(np.int64)
    mins = keys.min(axis=0)
    shifted = keys - mins
    dims = shifted.max(axis=0) + 1

    def flat_key(coords: np.ndarray) -> np.ndarray:
        return (coords[:, 0] * dims[1] + coords[:, 1]) * dims[2] + coords[:, 2]

    flat = flat_key(shifted)
    order = np.argsort(flat, kind="stable")
    sorted_flat = flat[order]
    unique_keys, start_idx = np.unique(sorted_flat, return_index=True)
    end_idx = np.append(start_idx[1:], len(sorted_flat))
    bucket_of_key = {int(k): (int(s), int(e)) for k, s, e in zip(unique_keys, start_idx, end_idx)}

    offsets = np.array([(dx, dy, dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)])

    neighbor_table = np.full((n, MAX_NEIGHBORS), -1, dtype=np.int32)
    for point_idx in range(n):
        base = shifted[point_idx]
        collected = []
        for off in offsets:
            neighbor_cell = base + off
            if np.any(neighbor_cell < 0) or np.any(neighbor_cell >= dims):
                continue
            key = int(flat_key(neighbor_cell.reshape(1, 3))[0])
            bucket = bucket_of_key.get(key)
            if bucket is None:
                continue
            s, e = bucket
            collected.extend(order[s:e].tolist())
            if len(collected) >= MAX_NEIGHBORS:
                break
        collected = collected[:MAX_NEIGHBORS]
        neighbor_table[point_idx, : len(collected)] = collected
    return neighbor_table


def _normals_cpu(xyz: np.ndarray, neighbor_table: np.ndarray) -> np.ndarray:
    n = xyz.shape[0]
    normals = np.zeros((n, 3), dtype=np.float32)
    for i in range(n):
        idxs = neighbor_table[i]
        idxs = idxs[idxs >= 0]
        if idxs.shape[0] < 3:
            normals[i] = (0.0, 0.0, 1.0)
            continue
        pts = xyz[idxs]
        centered = pts - pts.mean(axis=0)
        cov = (centered.T @ centered) / pts.shape[0]
        eigvals, eigvecs = np.linalg.eigh(cov)
        normals[i] = eigvecs[:, 0]
    return normals


def _normals_opencl(xyz: np.ndarray, neighbor_table: np.ndarray) -> np.ndarray:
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

    xyz4 = np.zeros((xyz.shape[0], 4), dtype=np.float32)
    xyz4[:, :3] = np.ascontiguousarray(xyz.astype("float32", copy=False))
    neighbors = np.ascontiguousarray(neighbor_table.astype(np.int32))
    normals_out = np.zeros((xyz.shape[0], 4), dtype=np.float32)

    src = f"""
    __kernel void estimate_normals(
        __global const float4 *xyz_in,
        __global const int *neighbors,
        __global float4 *normals_out,
        const int n)
    {{
        int i = get_global_id(0);
        if (i >= n) return;

        float3 centroid = (float3)(0.0f, 0.0f, 0.0f);
        int count = 0;
        for (int k = 0; k < {MAX_NEIGHBORS}; k++) {{
            int j = neighbors[i * {MAX_NEIGHBORS} + k];
            if (j < 0) continue;
            float4 p = xyz_in[j];
            centroid += (float3)(p.x, p.y, p.z);
            count++;
        }}
        if (count < 3) {{
            normals_out[i] = (float4)(0.0f, 0.0f, 1.0f, 0.0f);
            return;
        }}
        centroid /= (float)count;

        float cxx = 0.0f, cxy = 0.0f, cxz = 0.0f, cyy = 0.0f, cyz = 0.0f, czz = 0.0f;
        for (int k = 0; k < {MAX_NEIGHBORS}; k++) {{
            int j = neighbors[i * {MAX_NEIGHBORS} + k];
            if (j < 0) continue;
            float4 p4 = xyz_in[j];
            float3 d = (float3)(p4.x, p4.y, p4.z) - centroid;
            cxx += d.x * d.x; cxy += d.x * d.y; cxz += d.x * d.z;
            cyy += d.y * d.y; cyz += d.y * d.z; czz += d.z * d.z;
        }}
        cxx /= count; cxy /= count; cxz /= count; cyy /= count; cyz /= count; czz /= count;

        // Closed-form smallest-eigenvector of a symmetric 3x3 matrix
        // (Smith's method), matching numpy.linalg.eigh up to sign.
        float p1 = cxy * cxy + cxz * cxz + cyz * cyz;
        float3 normal;
        if (p1 < 1e-12f) {{
            // Already (near-)diagonal: smallest diagonal entry's axis.
            if (cxx <= cyy && cxx <= czz) normal = (float3)(1.0f, 0.0f, 0.0f);
            else if (cyy <= czz) normal = (float3)(0.0f, 1.0f, 0.0f);
            else normal = (float3)(0.0f, 0.0f, 1.0f);
        }} else {{
            float q = (cxx + cyy + czz) / 3.0f;
            float pxx = cxx - q, pyy = cyy - q, pzz = czz - q;
            float p2 = pxx * pxx + pyy * pyy + pzz * pzz + 2.0f * p1;
            float p = sqrt(p2 / 6.0f);
            float invp = 1.0f / p;
            float bxx = pxx * invp, byy = pyy * invp, bzz = pzz * invp;
            float bxy = cxy * invp, bxz = cxz * invp, byz = cyz * invp;
            float detB = bxx * (byy * bzz - byz * byz)
                       - bxy * (bxy * bzz - byz * bxz)
                       + bxz * (bxy * byz - byy * bxz);
            float r = clamp(detB / 2.0f, -1.0f, 1.0f);
            float phi = acos(r) / 3.0f;
            float eig_small = q + 2.0f * p * cos(phi + (2.0f * 3.14159265f / 3.0f));

            // Eigenvector via cross product of two independent rows of (C - eig*I).
            float3 r0 = (float3)(cxx - eig_small, cxy, cxz);
            float3 r1 = (float3)(cxy, cyy - eig_small, cyz);
            float3 v = cross(r0, r1);
            float vlen = length(v);
            if (vlen < 1e-8f) {{
                float3 r2 = (float3)(cxz, cyz, czz - eig_small);
                v = cross(r0, r2);
                vlen = length(v);
            }}
            normal = (vlen > 1e-8f) ? (v / vlen) : (float3)(0.0f, 0.0f, 1.0f);
        }}
        normals_out[i] = (float4)(normal.x, normal.y, normal.z, 0.0f);
    }}
    """
    buf_xyz = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=xyz4)
    buf_neighbors = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=neighbors)
    buf_out = cl.Buffer(ctx, mf.WRITE_ONLY, normals_out.nbytes)
    program = cl.Program(ctx, src).build()
    program.estimate_normals(queue, (int(n),), None, buf_xyz, buf_neighbors, buf_out, n)
    cl.enqueue_copy(queue, normals_out, buf_out)
    queue.finish()
    return normals_out[:, :3]


def estimate_normals(options: PointCloudNormalsOptions) -> PointCloudNormalsResult:
    start = time.perf_counter()
    input_path = os.path.abspath(options.input_path)
    output_path = os.path.abspath(options.output_path)
    if not os.path.isfile(input_path):
        raise FileNotFoundError(input_path)
    if not input_path.lower().endswith(".ply") or not output_path.lower().endswith(".ply"):
        raise ValueError("PointCloudNormals only supports .ply input/output")
    if options.radius <= 0:
        raise ValueError("radius must be > 0")

    xyz, attrs = _read_vertices(input_path)
    neighbor_table = _build_neighbor_table(xyz.astype(np.float64), options.radius)

    backend = "cpu"
    message = "CPU normal estimation"
    engine_mode = _general_engine_mode()
    prefer_gpu = bool(options.prefer_gpu and engine_mode != "cpu")
    fallback_allowed = _cpu_fallback_allowed()

    try:
        opencl_device = _selected_opencl_device() if prefer_gpu else None
        if prefer_gpu and opencl_device is not None:
            normals = _normals_opencl(xyz, neighbor_table)
            backend = "opencl"
            device = _selected_opencl_device()
            message = f"[GENERAL_ENGINE] OpenCL normal estimation on {device.name if device else 'GPU'}"
        elif prefer_gpu and not fallback_allowed:
            raise RuntimeError("No OpenCL GPU device available")
        else:
            normals = _normals_cpu(xyz, neighbor_table)
            if engine_mode == "cpu":
                message = "[GENERAL_ENGINE] CPU mode selected; OpenCL normal estimation disabled"
    except Exception as exc:
        if not fallback_allowed:
            raise RuntimeError(f"[GENERAL_ENGINE] OpenCL normal estimation failed and CPU fallback is disabled: {exc}") from exc
        normals = _normals_cpu(xyz, neighbor_table)
        message = f"[GENERAL_ENGINE] OpenCL unavailable or failed ({exc}); used CPU fallback"

    out_attrs = dict(attrs)
    out_attrs["nx"] = normals[:, 0].astype(np.float32)
    out_attrs["ny"] = normals[:, 1].astype(np.float32)
    out_attrs["nz"] = normals[:, 2].astype(np.float32)
    _write_ply_with_normals(output_path, xyz, out_attrs)

    elapsed = time.perf_counter() - start
    return PointCloudNormalsResult(
        ok=True,
        input_path=input_path,
        output_path=output_path,
        backend=backend,
        point_count=int(xyz.shape[0]),
        elapsed_sec=elapsed,
        message=message,
    )


def _write_ply_with_normals(path: str, xyz: np.ndarray, attrs: Dict[str, np.ndarray]) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    n = int(xyz.shape[0])
    keep = [name for name in ("nx", "ny", "nz", "red", "green", "blue", "alpha") if name in attrs]
    dtype_fields = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    normalized: Dict[str, np.ndarray] = {}
    for name in keep:
        if attrs[name].dtype.kind == "u" and attrs[name].dtype.itemsize == 1:
            normalized[name] = attrs[name]
            dtype_fields.append((name, "u1"))
        else:
            normalized[name] = attrs[name].astype("f4", copy=False)
            dtype_fields.append((name, "<f4"))
    out = np.empty(n, dtype=np.dtype(dtype_fields))
    out["x"] = xyz[:, 0].astype("float32", copy=False)
    out["y"] = xyz[:, 1].astype("float32", copy=False)
    out["z"] = xyz[:, 2].astype("float32", copy=False)
    for name in keep:
        out[name] = normalized[name]

    with open(path, "wb") as f:
        f.write(b"ply\n")
        f.write(b"format binary_little_endian 1.0\n")
        f.write(f"element vertex {n}\n".encode("ascii"))
        f.write(b"property float x\nproperty float y\nproperty float z\n")
        for name in keep:
            kind = normalized[name].dtype.kind
            itemsize = normalized[name].dtype.itemsize
            ply_type = "uchar" if kind == "u" and itemsize == 1 else "float"
            f.write(f"property {ply_type} {name}\n".encode("ascii"))
        f.write(b"end_header\n")
        out.tofile(f)
