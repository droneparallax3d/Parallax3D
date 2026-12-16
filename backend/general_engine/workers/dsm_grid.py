# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""DSM "max" gridding worker with an OpenCL (Intel/AMD/NVIDIA GPU) path.

What it computes
----------------
For every raster cell, the highest Z of all points whose XY lies within
``radius`` metres of the cell centre. This is the same definition as PDAL's
``writers.gdal`` with ``output_type=max`` + ``radius`` that the DSM stage uses
today. Cells that no point reaches get ``NODATA``.

Why it is safe to try
---------------------
* It is **opt-in**: nothing in the pipeline calls it yet. ``tools/gpu_bench.py``
  runs it on a finished project and compares GPU vs CPU, so nothing has to be
  re-processed to check it.
* The CPU reference and the GPU kernel use the same float32 arithmetic and a
  max-reduction (order independent), so the two backends are expected to give
  *bit-identical* rasters. A mismatch is a bug, not noise.
* The GPU kernel needs only OpenCL 1.1 (32-bit integer atomics), which every
  Intel/AMD/NVIDIA OpenCL runtime has.

The module imports pyopencl lazily, so importing it never fails on a machine
without OpenCL.
"""

from __future__ import annotations

import math
import os
import time
from dataclasses import asdict, dataclass
from typing import Optional, Tuple

import numpy as np

NODATA = -9999.0
_INT_MIN = np.int32(-2147483648)
_MAX_CELLS = 2**31 - 1
_CHUNK_POINTS = 4_000_000

_KERNEL_SRC = r"""
#pragma OPENCL FP_CONTRACT OFF

// float <-> int mapping that keeps ordering, so integer atomic_max == float max
inline int f2i(float f) {
    int i = as_int(f);
    return i ^ ((i >> 31) & 0x7fffffff);
}

__kernel void grid_max(
    __global const float4 *pts,   // x, y, z (local coords), unused
    __global const int2   *cell,  // containing cell: (col, row)
    const int n,
    const int width,
    const int height,
    const float res,
    const float r2,
    const int R,
    __global int *grid)
{
    int gid = get_global_id(0);
    if (gid >= n) return;
    float4 p = pts[gid];
    int2 c0 = cell[gid];
    int zi = f2i(p.z);
    for (int dr = -R; dr <= R; dr++) {
        int r = c0.y + dr;
        if (r < 0 || r >= height) continue;
        float cy = ((float)r + 0.5f) * res;
        float dy = p.y - cy;
        float dy2 = dy * dy;
        for (int dc = -R; dc <= R; dc++) {
            int c = c0.x + dc;
            if (c < 0 || c >= width) continue;
            float cx = ((float)c + 0.5f) * res;
            float dx = p.x - cx;
            float d2 = dx * dx + dy2;
            if (d2 <= r2) {
                atomic_max(&grid[r * width + c], zi);
            }
        }
    }
}
"""


@dataclass(frozen=True)
class DsmGridOptions:
    input_path: str
    output_path: Optional[str] = None  # .npy or .tif (tif needs rasterio); None = don't write
    resolution: float = 0.05
    radius: float = 0.15
    prefer_gpu: bool = True


@dataclass(frozen=True)
class DsmGridResult:
    ok: bool
    backend: str  # "opencl" | "cpu"
    device: str
    points: int
    width: int
    height: int
    valid_cells: int
    valid_percentage: float
    kernel_sec: float
    elapsed_sec: float
    message: str
    x0: float = 0.0  # world X of the raster's left edge (same units as input)
    y1: float = 0.0  # world Y of the raster's top edge

    def to_dict(self) -> dict:
        return asdict(self)


# --------------------------------------------------------------------------
# geometry
# --------------------------------------------------------------------------

def _prepare(xyz: np.ndarray, resolution: float, radius: float):
    if resolution <= 0:
        raise ValueError("resolution must be > 0")
    if radius <= 0:
        raise ValueError("radius must be > 0")
    pts = np.asarray(xyz)
    if pts.ndim != 2 or pts.shape[1] < 3:
        raise ValueError("xyz must be an (N, 3) array")
    pts = pts[:, :3].astype(np.float64, copy=False)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.shape[0] == 0:
        raise ValueError("no finite points to grid")

    x0 = math.floor(float(pts[:, 0].min()) / resolution) * resolution
    y1 = math.ceil(float(pts[:, 1].max()) / resolution) * resolution
    width = int(math.ceil((float(pts[:, 0].max()) - x0) / resolution)) + 1
    height = int(math.ceil((y1 - float(pts[:, 1].min())) / resolution)) + 1
    if width * height > _MAX_CELLS:
        raise ValueError(
            f"raster would be {width}x{height} cells; process it in tiles (limit is {_MAX_CELLS} cells)"
        )

    lx = pts[:, 0] - x0  # >= 0
    ly = y1 - pts[:, 1]  # >= 0, row grows downward
    col = np.floor(lx / resolution).astype(np.int32)
    row = np.floor(ly / resolution).astype(np.int32)
    local = np.empty((pts.shape[0], 4), dtype=np.float32)
    local[:, 0] = lx
    local[:, 1] = ly
    local[:, 2] = pts[:, 2]
    local[:, 3] = 0.0
    cells = np.empty((pts.shape[0], 2), dtype=np.int32)
    cells[:, 0] = col
    cells[:, 1] = row

    res32 = np.float32(resolution)
    r2 = np.float32(radius) * np.float32(radius)
    R = int(math.ceil(radius / resolution))
    return local, cells, width, height, res32, r2, R, x0, y1


def _decode(grid_i32: np.ndarray, width: int, height: int) -> np.ndarray:
    empty = grid_i32 == _INT_MIN
    mapped = grid_i32 ^ ((grid_i32 >> 31) & np.int32(0x7FFFFFFF))
    out = mapped.view(np.float32).copy()
    out[empty] = np.float32(NODATA)
    return out.reshape(height, width)


# --------------------------------------------------------------------------
# CPU reference (numpy, float32 arithmetic identical to the kernel)
# --------------------------------------------------------------------------

def _cpu_grid(local, cells, width, height, res32, r2, R) -> np.ndarray:
    grid = np.full(width * height, -np.inf, dtype=np.float32)
    px = local[:, 0]
    py = local[:, 1]
    pz = local[:, 2]
    c0 = cells[:, 0]
    r0 = cells[:, 1]
    half = np.float32(0.5)
    for dr in range(-R, R + 1):
        r = r0 + dr
        row_ok = (r >= 0) & (r < height)
        cy = (r.astype(np.float32) + half) * res32
        dy = py - cy
        dy2 = dy * dy
        for dc in range(-R, R + 1):
            c = c0 + dc
            cx = (c.astype(np.float32) + half) * res32
            dx = px - cx
            d2 = dx * dx + dy2
            ok = row_ok & (c >= 0) & (c < width) & (d2 <= r2)
            if not ok.any():
                continue
            idx = r[ok].astype(np.int64) * width + c[ok]
            np.maximum.at(grid, idx, pz[ok])
    grid[np.isneginf(grid)] = np.float32(NODATA)
    return grid.reshape(height, width)


# --------------------------------------------------------------------------
# OpenCL path
# --------------------------------------------------------------------------

def pick_opencl_device(allow_cpu_device: bool = False):
    """Return a pyopencl device, honouring the general-engine env variables."""
    os.environ.setdefault("PYOPENCL_NO_CACHE", "1")
    import pyopencl as cl  # type: ignore

    devices = []
    for platform in cl.get_platforms():
        for dev in platform.get_devices():
            devices.append((platform, dev))
    gpus = [d for _, d in devices if d.type & cl.device_type.GPU]

    wanted_name = os.environ.get("PARALLAX3D_GENERAL_ENGINE_DEVICE", "").strip()
    wanted_backend = os.environ.get("PARALLAX3D_GENERAL_ENGINE_BACKEND", "").strip().lower()
    for dev in gpus:
        if wanted_name and dev.name.strip() == wanted_name:
            return dev
    for dev in gpus:
        text = f"{dev.vendor} {dev.name}".lower()
        if wanted_backend and (
            ("intel" in wanted_backend and "intel" in text)
            or ("amd" in wanted_backend and ("amd" in text or "advanced micro" in text))
            or ("nvidia" in wanted_backend and "nvidia" in text)
        ):
            return dev
    if gpus:
        return gpus[0]
    if allow_cpu_device and devices:
        return devices[0][1]
    return None


def _gpu_grid(local, cells, width, height, res32, r2, R, device) -> Tuple[np.ndarray, float]:
    import pyopencl as cl  # type: ignore

    ctx = cl.Context([device])
    queue = cl.CommandQueue(ctx)
    program = cl.Program(ctx, _KERNEL_SRC).build()
    kernel = program.grid_max
    mf = cl.mem_flags

    grid_host = np.full(width * height, _INT_MIN, dtype=np.int32)
    buf_grid = cl.Buffer(ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=grid_host)

    n_total = local.shape[0]
    kernel_sec = 0.0
    for start in range(0, n_total, _CHUNK_POINTS):
        stop = min(start + _CHUNK_POINTS, n_total)
        n = stop - start
        pts = np.ascontiguousarray(local[start:stop])
        cel = np.ascontiguousarray(cells[start:stop])
        buf_pts = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=pts)
        buf_cell = cl.Buffer(ctx, mf.READ_ONLY | mf.COPY_HOST_PTR, hostbuf=cel)
        t0 = time.perf_counter()
        kernel(
            queue,
            (n,),
            None,
            buf_pts,
            buf_cell,
            np.int32(n),
            np.int32(width),
            np.int32(height),
            res32,
            r2,
            np.int32(R),
            buf_grid,
        )
        queue.finish()
        kernel_sec += time.perf_counter() - t0
        buf_pts.release()
        buf_cell.release()

    cl.enqueue_copy(queue, grid_host, buf_grid)
    queue.finish()
    buf_grid.release()
    return _decode(grid_host, width, height), kernel_sec


# --------------------------------------------------------------------------
# public API
# --------------------------------------------------------------------------

def grid_max(
    xyz: np.ndarray,
    resolution: float = 0.05,
    radius: float = 0.15,
    backend: str = "auto",
    allow_cpu_device: bool = False,
):
    """Grid points to a max-Z raster.

    ``backend``: ``"cpu"`` (numpy reference), ``"gpu"`` (OpenCL, raises if no
    device) or ``"auto"`` (GPU if available, else CPU).

    Returns ``(raster, info)`` where raster is float32 ``(height, width)``,
    row 0 = top (max Y), ``NODATA`` where empty, and ``info`` is a dict with
    backend, device, kernel_sec, x0, y1, width, height.
    """
    local, cells, width, height, res32, r2, R, x0, y1 = _prepare(xyz, resolution, radius)
    info = {
        "backend": "cpu",
        "device": "numpy",
        "kernel_sec": 0.0,
        "x0": x0,
        "y1": y1,
        "width": width,
        "height": height,
        "points": int(local.shape[0]),
    }
    device = None
    if backend in ("gpu", "auto"):
        try:
            device = pick_opencl_device(allow_cpu_device=allow_cpu_device)
        except Exception as exc:  # pyopencl missing / no driver
            if backend == "gpu":
                raise RuntimeError(f"OpenCL not usable: {exc}") from exc
            device = None
        if device is None and backend == "gpu":
            raise RuntimeError("No OpenCL GPU device found")

    t0 = time.perf_counter()
    if device is not None:
        raster, kernel_sec = _gpu_grid(local, cells, width, height, res32, r2, R, device)
        info.update(backend="opencl", device=device.name.strip(), kernel_sec=kernel_sec)
    else:
        raster = _cpu_grid(local, cells, width, height, res32, r2, R)
        info["kernel_sec"] = time.perf_counter() - t0
    return raster, info


def _write_raster(path: str, raster: np.ndarray, x0: float, y1: float, resolution: float) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if path.lower().endswith(".npy"):
        np.save(path, raster)
        return
    import rasterio  # type: ignore
    from rasterio.transform import from_origin  # type: ignore

    with rasterio.open(
        path,
        "w",
        driver="GTiff",
        height=raster.shape[0],
        width=raster.shape[1],
        count=1,
        dtype="float32",
        nodata=NODATA,
        transform=from_origin(x0, y1, resolution, resolution),
        compress="deflate",
    ) as dst:
        dst.write(raster, 1)


def grid_ply(options: DsmGridOptions) -> DsmGridResult:
    """Read a PLY point cloud and grid it. CPU fallback only if ``prefer_gpu`` is false."""
    from .pointcloud_filter import _read_vertices  # lazy: keeps this module standalone

    start = time.perf_counter()
    xyz, _ = _read_vertices(options.input_path)
    raster, info = grid_max(
        xyz,
        resolution=options.resolution,
        radius=options.radius,
        backend="auto" if options.prefer_gpu else "cpu",
    )
    if options.output_path:
        _write_raster(options.output_path, raster, info["x0"], info["y1"], options.resolution)
    valid = int(np.count_nonzero(raster != np.float32(NODATA)))
    total = raster.size
    return DsmGridResult(
        ok=True,
        backend=info["backend"],
        device=info["device"],
        points=info["points"],
        width=info["width"],
        height=info["height"],
        valid_cells=valid,
        valid_percentage=round(100.0 * valid / total, 3) if total else 0.0,
        kernel_sec=info["kernel_sec"],
        elapsed_sec=time.perf_counter() - start,
        message=f"[GENERAL_ENGINE] DSM max-grid via {info['backend']} ({info['device']})",
        x0=info["x0"],
        y1=info["y1"],
    )
