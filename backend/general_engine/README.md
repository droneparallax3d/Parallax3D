# Parallax3D General Engine

This package is the vendor-neutral compute layer for Parallax3D.

It does **not** remove the current NVIDIA CUDA path. Instead, it detects every
available accelerator and selects the best processing backend:

- NVIDIA CUDA: usable by the existing native pipeline and general workers.
- Intel GPU: usable through the Parallax3D OpenCL general-engine workers.
- AMD GPU: usable through the Parallax3D OpenCL general-engine workers.
- No compatible GPU: CPU fallback.

The public contract is `select_accelerator()`, which returns:

- `mode`: selected mode, such as `gpu-cuda`, `gpu-oneapi-opencl`, `gpu-opencl-vulkan`, or `cpu`.
- `selected`: the processing accelerator, if one is usable today.
- `devices`: every GPU/display adapter detected.
- `cpu_fallback`: whether processing should fall back to CPU.
- `detail`: user-facing explanation.

More worker modules can be added under this package, for example:

- `oneapi_features.py` for Intel feature extraction.
- `opencl_depth.py` for OpenCL dense/depth stages.
- `vulkan_pointcloud.py` for Vulkan point cloud filters.

## Workers

The first concrete worker is implemented:

- `workers.pointcloud_filter.filter_ply`

It reads an ASCII or binary little-endian `.ply`, filters by Z range, applies an
optional scale, optionally strides/downsamples points, and writes a binary
little-endian `.ply`.

When `pyopencl` and an Intel/AMD/NVIDIA OpenCL GPU runtime are installed, the
numeric XYZ filter/scale stage runs on OpenCL. If OpenCL is unavailable or
fails, the same worker automatically falls back to CPU.

API endpoint:

```text
POST /api/general-engine/pointcloud/filter
```

Example request:

```json
{
  "input_path": "D:\\datasets\\project\\odm_filterpoints\\point_cloud.ply",
  "output_path": "D:\\datasets\\project\\parallax3d_preview\\filtered.ply",
  "z_min": 10.0,
  "z_max": 80.0,
  "stride": 2,
  "scale": 1.0,
  "prefer_gpu": true
}
```

This is not yet full Intel/AMD SfM or dense reconstruction acceleration; it is
the first GPU-compatible processing worker that can be safely plugged into the
app.

## Pipeline hook

After a successful reconstruction, `pipelines._legacy_launcher.ProcessRunner`
calls `run_pointcloud_preview_hook()`. The hook searches for the best generated
PLY and writes:

```text
<dataset>/parallax3d_preview/general_engine_point_cloud.ply
```

Product discovery prefers that file for the 3D viewer when it exists.

By default the hook runs only when an OpenCL GPU runtime is available. Set
`PARALLAX3D_GENERAL_ENGINE_CPU_FALLBACK=1` to allow CPU fallback, and
`PARALLAX3D_GENERAL_ENGINE_STRIDE=<n>` to downsample during preview generation.
