# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Legacy launcher implementation (split façades live in sibling modules).

Prefer importing from `pipelines` or work-named modules:
  pipelines.compute, pipelines.local_engine, pipelines.docker_engine,
  pipelines.process_runner, pipelines.dataset
"""

from __future__ import annotations

import json
import os
from opendm import layout_paths as _lp
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Callable, List, Optional, Tuple

from general_engine import publish_parallax_products, run_pointcloud_preview_hook, select_accelerator

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir))
BACKEND_ROOT = os.path.join(REPO_ROOT, "backend")
ROOT = REPO_ROOT

# ---------------------------------------------------------------------------
# Parallax3D native engine: own SfM / dense matching / DSM-DTM / orthophoto /
# mesh code in backend/native_engine. It replaces the ODM (OpenSfM/OpenMVS)
# processing path. There is deliberately NO fallback to the old engine: if the
# native engine cannot start, the run stops with a clear error.
NATIVE_ENGINE_DIR = os.path.join(BACKEND_ROOT, "native_engine")
# the engine is started through backend/p3d_entry.py (an import), so it also runs when native_engine is compiled (.pyd)
NATIVE_ENGINE_RUN = os.path.join(BACKEND_ROOT, "p3d_entry.py")
NATIVE_QUALITIES = {"low", "medium", "high", "ultra"}


def native_engine_ready() -> Optional[str]:
    if not os.path.isfile(NATIVE_ENGINE_RUN):
        return "Parallax3D native engine is missing: %s" % NATIVE_ENGINE_RUN
    if not (os.path.isfile(os.path.join(NATIVE_ENGINE_DIR, "run_native.py"))
            or any(n.startswith("native_engine.") and n.endswith(".pyd") for n in os.listdir(BACKEND_ROOT))):
        return "Parallax3D native engine is missing in %s" % NATIVE_ENGINE_DIR
    if not os.path.isdir(os.path.join(NATIVE_ENGINE_DIR, "_vendor")):
        return "Parallax3D native engine libraries are missing: %s" % os.path.join(NATIVE_ENGINE_DIR, "_vendor")
    return None


def _native_quality(opts: "ProcessOptions") -> str:
    q = (opts.pc_quality or "medium").strip().lower().replace("_", "-")
    q = {"ultra-high": "ultra", "balanced": "medium", "lowest": "low"}.get(q, q)
    return q if q in NATIVE_QUALITIES else "medium"


def _native_args(opts: "ProcessOptions") -> List[str]:
    args: List[str] = [opts.dataset_name, "--quality", _native_quality(opts)]
    elevation = elevation_products_enabled()
    if opts.dsm and elevation:
        args.append("--dsm")
    if opts.dtm and elevation:
        args.append("--dtm")
    for flag, on in (("--skip-orthophoto", opts.skip_orthophoto), ("--skip-3dmodel", opts.skip_3dmodel),
                     ("--skip-texturing", opts.skip_texturing), ("--skip-dense", opts.skip_dense),
                     ("--skip-contours", opts.skip_contours), ("--skip-report", opts.skip_report)):
        if on:
            args.append(flag)
    extra = list(opts.extra_args or [])
    if not any(a == "--max-concurrency" or a.startswith("--max-concurrency=") for a in extra):
        # Same worker limit as before the native engine: leave 2 cores for
        # Windows and the app, about 1.5 GB of free RAM per worker, at most 16.
        args.extend(["--max-concurrency", str(recommended_max_concurrency())])
    args.extend(extra)
    return args

# Official ODM images — GPU image speeds up SIFT / some dense steps when NVIDIA is available.
DEFAULT_DOCKER_IMAGE_CPU = os.environ.get("PARALLAX3D_DOCKER_IMAGE", "opendronemap/odm:latest")
DEFAULT_DOCKER_IMAGE_GPU = os.environ.get("PARALLAX3D_DOCKER_GPU_IMAGE", "opendronemap/odm:gpu")


@dataclass
class ProcessOptions:
    project_path: str
    dataset_name: str
    dsm: bool = False
    dtm: bool = False
    fast_orthophoto: bool = False
    skip_orthophoto: bool = False
    skip_contours: bool = False
    # Output selection (Processing Pipeline checkboxes). False keeps the
    # product; every default here reproduces the full pipeline.
    skip_dense: bool = False
    skip_3dmodel: bool = False
    skip_texturing: bool = False
    skip_report: bool = False
    orthophoto_resolution: float = 5.0
    pc_quality: str = "medium"
    compute_mode: str = "auto"
    extra_args: List[str] = field(default_factory=list)
    # Filled by _engine_args: products already on disk that this run rebuilds
    # although they were not ticked, because the georeferencing changed.
    refreshed_outputs: List[str] = field(default_factory=list)
    # Set when elevation/orthophoto files on disk are older than the current
    # camera solution: the run restarts at the DEM stage to rebuild them.
    refresh_rerun_from: Optional[str] = None
    # Processing options screen: {"values": {...}, "changed": [...]} (None = defaults).
    processing_options: Optional[dict] = None


_IMAGE_EXTS = {".jpg", ".jpeg", ".tif", ".tiff", ".png"}

# Products the user can pick on the Processing Pipeline screen, and what each
# one is built from. The orthophoto is rendered from the textured 3D model
# (--use-3dmesh) and contours are traced from the DTM.
OUTPUT_KEYS = ("dense", "mesh", "textured", "dsm", "dtm", "ortho", "contours", "report")
OUTPUT_REQUIRES = {
    "dense": (),
    "mesh": ("dense",),
    "textured": ("mesh",),
    "dsm": ("dense",),
    "dtm": ("dense",),
    "ortho": ("textured",),
    "contours": ("dtm",),
    "report": (),
}
OUTPUT_LABELS = {
    "dense": "Dense Point Cloud",
    "mesh": "3D Model / Mesh",
    "textured": "Textured Model",
    "dsm": "DSM",
    "dtm": "DEM / DTM",
    "ortho": "Orthomosaic",
    "contours": "Contours",
    "report": "Quality Report",
}


def normalize_output_selection(selection: Optional[dict]) -> dict:
    """Selected outputs plus everything they are built from."""
    chosen = {key: bool((selection or {}).get(key, False)) for key in OUTPUT_KEYS}
    changed = True
    while changed:
        changed = False
        for key in OUTPUT_KEYS:
            if chosen[key]:
                for need in OUTPUT_REQUIRES[key]:
                    if not chosen[need]:
                        chosen[need] = True
                        changed = True
    return chosen


def apply_output_selection(opts: "ProcessOptions", selection: Optional[dict]) -> dict:
    """Turn the user's output checkboxes into engine options."""
    chosen = normalize_output_selection(selection)
    opts.skip_dense = not chosen["dense"]
    opts.skip_3dmodel = not chosen["mesh"]
    opts.skip_texturing = not chosen["textured"]
    opts.dsm = chosen["dsm"]
    opts.dtm = chosen["dtm"]
    opts.skip_orthophoto = not chosen["ortho"]
    opts.skip_contours = not chosen["contours"]
    opts.skip_report = not chosen["report"]
    return chosen


def _folder_has_images(folder: str) -> bool:
    try:
        for name in os.listdir(folder):
            fp = os.path.join(folder, name)
            if os.path.isfile(fp) and os.path.splitext(name)[1].lower() in _IMAGE_EXTS:
                return True
    except OSError:
        return False
    return False


def _gcp_needs_rerun(project_path: str, dataset_name: str) -> bool:
    """True when this dataset's gcp_list.txt should force ODM to redo
    georeferencing on the next run.

    ODM's own georeference_with_gcp() (opendm/types.py) only regenerates
    odm_georeferencing/gcp_list_utm.txt when that file is missing or an
    explicit rerun is requested -- it does not compare gcp_list.txt content
    or mtime. So if a project was already processed once (with or without a
    GCP file) and the user then adds/edits gcp_list.txt via the GCP editor
    and reprocesses, ODM would silently keep the stale cached georeferencing
    output instead of picking up the new GCPs. This detects that case so the
    launcher can request a rerun from the dataset stage automatically.
    """
    root = os.path.join(project_path, dataset_name)
    gcp_list = os.path.join(root, "gcp_list.txt")
    if not os.path.isfile(gcp_list):
        return False

    gcp_utm = _lp.find(root, "odm_georeferencing", "gcp_list_utm.txt")
    if not os.path.isfile(gcp_utm):
        # No GCP-based georeferencing output cached yet. Only force a rerun
        # if this project was already processed before (img_list.txt is
        # written once photos are loaded in the dataset stage) -- otherwise
        # this is a fresh project and the normal first run already picks up
        # gcp_list.txt on its own.
        already_processed = os.path.isfile(os.path.join(root, "img_list.txt"))
        return already_processed

    try:
        return os.path.getmtime(gcp_list) > os.path.getmtime(gcp_utm)
    except OSError:
        return False


def _gcp_has_marks(project_path: str, dataset_name: str) -> bool:
    """gcp_list.txt holds at least one image mark (the ODM line format
    `geo_x geo_y geo_z im_x im_y image [label]`) -- coordinates alone are
    ignored by the pipeline."""
    path = os.path.join(project_path, dataset_name, "gcp_list.txt")
    try:
        with open(path, "r", encoding="utf-8-sig", errors="replace") as handle:
            lines = handle.read().splitlines()[1:]
    except OSError:
        return False
    for line in lines:
        parts = line.split()
        if len(parts) >= 6:
            try:
                [float(v) for v in parts[:5]]
                return True
            except ValueError:
                continue
    return False


def georef_rerun_plan(project_path: str, dataset_name: str, local: bool = True) -> Optional[str]:
    """What an edit to the georeferencing inputs requires on the next run.

    "dataset": geo.txt changed -- the photo list itself must be rebuilt.
    "gcp":     only the GCPs changed. The photos, their features and their
               matches are exactly the same, so the run restarts at OpenSfM,
               keeps features/matches (PARALLAX3D_GEOREF_RERUN, see
               algo/3d/opensfm.py) and re-solves the cameras with the GCPs;
               everything after that has to follow the new solution.
    None:      nothing to redo.
    """
    if _geo_needs_rerun(project_path, dataset_name):
        return "dataset"
    # The photo heights must be (re)converted into the project's height
    # system: rebuild the photo list, keep features and matches (same photos,
    # same horizontal positions -- only the heights move).
    try:
        from opendm import photo_heights

        root_dir = os.path.join(project_path, dataset_name)
        if photo_heights.needs_rebuild(root_dir):
            # The photo conversion no longer depends on the GCPs, so this only
            # fires when the photos' own height system or the project setting
            # changed. With marked GCPs the GCP heights (converted into the
            # project's system on their way into the solve) fix the output
            # heights, and the photo GPS is only a prior whose constant offset
            # the GPS-bias term of the bundle absorbs -- no reason to rebuild
            # the photo list and restart the whole reconstruction (~40 min).
            # Without GCPs the conversion decides the output heights and the
            # rebuild is needed.
            if not (local and _gcp_has_marks(project_path, dataset_name)):
                return "heights"
    except Exception:
        pass
    root = os.path.join(project_path, dataset_name)
    # A run stopped inside OpenSfM leaves a project with no camera solution
    # but with the previous run's dense cloud / mesh / texture on disk. A
    # plain resume would re-solve the cameras and then reuse those products
    # from the OLD solution. Restart at OpenSfM instead (features and matches
    # are kept) so everything after it is rebuilt on the new solution.
    if (
        local
        and os.path.isfile(_lp.find(root, "opensfm", "tracks.csv"))
        and not os.path.isfile(_lp.find(root, "opensfm", "reconstruction.json"))
        and os.path.isfile(_lp.find(root, "odm_filterpoints", "point_cloud.ply"))
    ):
        return "gcp"
    gcp_utm = _lp.find(root, "odm_georeferencing", "gcp_list_utm.txt")
    # The GCP file handed to the last solve was converted into another height
    # system than the project now needs (e.g. the GCPs' system was decided
    # after that run): re-solve with the GCPs, exactly like a GCP edit.
    gcp_heights_changed = False
    try:
        from opendm import photo_heights

        gcp_heights_changed = photo_heights.gcp_heights_need_update(root)
    except Exception:
        pass
    if not _gcp_needs_rerun(project_path, dataset_name) and not gcp_heights_changed:
        return None
    if not _gcp_has_marks(project_path, dataset_name) and not os.path.isfile(gcp_utm):
        # Coordinates only, and no earlier GCP solution to undo: the pipeline
        # would ignore this file, so there is nothing to recompute.
        return None
    # The Docker path cannot receive the env flags -- keep the full rerun there.
    if not local:
        return "dataset"
    # Everything a quick update moves instead of rebuilding has to exist.
    needed = [
        _lp.find(root, "opensfm", "reconstruction.topocentric.json"),
        _lp.find(root, "opensfm", "tracks.csv"),
        _lp.find(root, "odm_filterpoints", "point_cloud.ply"),
        _lp.find(root, "odm_texturing", "odm_textured_model_geo.obj"),
    ]
    quick_ok = all(os.path.isfile(p) for p in needed) and _gcp_has_marks(project_path, dataset_name)
    if quick_ok and os.environ.get("PARALLAX3D_GCP_UPDATE", "quick").strip().lower() != "full":
        return "gcp_quick"
    return "gcp"


def _geo_needs_rerun(project_path: str, dataset_name: str) -> bool:
    """True when this dataset's geo.txt is newer than the cached photo list,
    so ODM must redo the dataset stage instead of reusing it.

    Same class of bug as _gcp_needs_rerun(), one stage earlier. The dataset
    stage (stages/dataset.py) reads geo.txt ONLY inside the branch guarded by
    `if not io.file_exists(images_database_file) or self.rerun()`. Once
    images.json exists, a later run reuses the cached photo list and never
    looks at geo.txt again.

    That means re-running Geotagging on an already-processed project -- the
    exact thing a user does after finding the geotags were wrong -- silently
    has no effect: the corrected geo.txt sits on disk while the pipeline
    rebuilds from the stale coordinates baked into images.json, and the only
    symptom is a bad result an hour later. Comparing mtimes catches it with
    no guesswork about content.
    """
    root = os.path.join(project_path, dataset_name)
    geo = os.path.join(root, "geo.txt")
    if not os.path.isfile(geo):
        return False

    images_db = os.path.join(root, "images.json")
    if not os.path.isfile(images_db):
        # Never processed -- the first run reads geo.txt on its own.
        return False

    try:
        return os.path.getmtime(geo) > os.path.getmtime(images_db)
    except OSError:
        return False


def images_dir(project_path: str, dataset_name: str) -> str:
    """The project's photo folder (All_Geotagged_Images/, Images/ or old images/,
    see opendm/project_images.py); fall back to a flat dataset folder with images."""
    from opendm import project_images

    found = project_images.find(os.path.join(project_path, dataset_name))
    if found:
        return found
    standard = project_images.images_dir(os.path.join(project_path, dataset_name))
    dataset_path = os.path.join(project_path, dataset_name)
    if os.path.isdir(dataset_path) and _folder_has_images(dataset_path):
        return dataset_path
    return standard


def validate_dataset(project_path: str, dataset_name: str) -> Optional[str]:
    if not project_path or not os.path.isdir(project_path):
        return "Project folder does not exist."
    if not dataset_name or any(c in dataset_name for c in ("/", "\\")):
        return "Enter a valid dataset name (subfolder under the project path)."
    dataset_path = os.path.join(project_path, dataset_name)
    if not os.path.isdir(dataset_path):
        return f"Dataset folder not found: {dataset_path}"
    images = images_dir(project_path, dataset_name)
    if not os.path.isdir(images):
        return f'Missing photo folder (Images / All_Geotagged_Images) at: {images}'
    try:
        has_files = _folder_has_images(images)
    except OSError as exc:
        return f"Cannot read images folder: {exc}"
    if not has_files:
        return f"No image files found in: {images}"
    return None


def count_images(project_path: str, dataset_name: str) -> int:
    images = images_dir(project_path, dataset_name)
    if not os.path.isdir(images):
        return 0
    # Photos that stay in the user's own folder: only the ones the project kept count (Dec 2026).
    from opendm import project_images

    allowed = project_images.allowed_names(os.path.join(project_path, dataset_name))
    return sum(
        1
        for name in os.listdir(images)
        if os.path.isfile(os.path.join(images, name))
        and os.path.splitext(name)[1].lower() in _IMAGE_EXTS
        and (allowed is None or name in allowed)
    )


def _superbuild_bin() -> str:
    return os.path.join(BACKEND_ROOT, "SuperBuild", "install", "bin")


def _tool_exists(name: str) -> bool:
    """True if a SuperBuild tool exists (with or without .exe on Windows)."""
    base = os.path.join(_superbuild_bin(), name)
    if os.path.isfile(base) or os.path.isdir(base):
        return True
    if sys.platform == "win32" and os.path.isfile(base + ".exe"):
        return True
    return False


# Tools required for a usable local Windows engine (see opendm/context.py).
_REQUIRED_LOCAL_TOOLS = (
    "opensfm",
    "odm_orthophoto",
    "DensifyPointCloud",
    "PoissonRecon",
)


def local_engine_missing_tools() -> List[str]:
    """Return names of missing SuperBuild tools (empty if OpenSfM import works)."""
    try:
        import opensfm  # noqa: F401

        return []
    except ImportError:
        pass
    missing = [name for name in _REQUIRED_LOCAL_TOOLS if not _tool_exists(name)]
    return missing


def local_opensfm_ready() -> bool:
    return len(local_engine_missing_tools()) == 0


def docker_allowed() -> bool:
    """Docker is a developer escape hatch only (PARALLAX3D_ALLOW_DOCKER=1)."""
    return os.environ.get("PARALLAX3D_ALLOW_DOCKER", "").strip().lower() in (
        "1",
        "true",
        "yes",
        "on",
    )


def apply_win32_engine_env(env: dict) -> dict:
    """
    Inject SuperBuild PATH / GDAL / PROJ vars (equivalent of win32env.bat)
    so a UI-spawned local process finds native tools.
    """
    if sys.platform != "win32":
        return env
    sbbin = _superbuild_bin()
    osfm_bin = os.path.join(sbbin, "opensfm", "bin")
    gdal_data = os.path.join(sbbin, "data", "gdal")
    proj_lib = os.path.join(sbbin, "data", "proj")
    path_parts = [sbbin, osfm_bin]
    venv_scripts = os.path.join(BACKEND_ROOT, "venv", "Scripts")
    if os.path.isdir(venv_scripts):
        path_parts.insert(0, venv_scripts)
    existing = env.get("PATH", "")
    env["PATH"] = os.pathsep.join(path_parts + ([existing] if existing else []))
    if os.path.isdir(gdal_data):
        env["GDAL_DATA"] = gdal_data
    gdal_plugins = os.path.join(sbbin, "gdalplugins")
    if os.path.isdir(gdal_plugins):
        env["GDAL_DRIVER_PATH"] = gdal_plugins
    if os.path.isdir(proj_lib):
        env["PROJ_LIB"] = proj_lib
        env["PROJ_DATA"] = proj_lib
    env["PDAL_DRIVER_PATH"] = sbbin
    if "PYTHONPYCACHEPREFIX" not in env:
        env["PYTHONPYCACHEPREFIX"] = os.path.join(
            os.environ.get("PROGRAMDATA", os.path.expanduser("~")),
            "Parallax3D",
            "pycache",
        )
    # Prefer SuperBuild OpenSfM on PYTHONPATH
    opensfm_root = os.path.join(sbbin, "opensfm")
    extra_py = [BACKEND_ROOT, opensfm_root]
    for rel in (
        os.path.join("SuperBuild", "install", "lib", "python3.12", "dist-packages"),
        os.path.join("SuperBuild", "install", "lib", "python3", "dist-packages"),
    ):
        p = os.path.join(BACKEND_ROOT, rel)
        if os.path.isdir(p):
            extra_py.append(p)
    existing_py = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = os.pathsep.join(extra_py + ([existing_py] if existing_py else []))
    return env


def docker_available() -> Tuple[bool, str]:
    """Return (ok, detail). ok means docker CLI can talk to a running daemon."""
    docker = shutil.which("docker") or shutil.which("docker.exe")
    if not docker:
        return False, "Docker CLI not found. Install Docker Desktop."
    try:
        proc = subprocess.run(
            [docker, "info"],
            capture_output=True,
            text=True,
            timeout=12,
            check=False,
        )
    except Exception as exc:  # noqa: BLE001
        return False, f"Could not run docker: {exc}"
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or "").strip()
        if "dockerDesktopLinuxEngine" in err or "cannot find the file" in err.lower():
            return (
                False,
                "Docker Desktop is installed but not running. Start Docker Desktop, wait until it is ready, then try again.",
            )
        return False, err or "Docker daemon is not available."
    return True, docker


def force_cpu() -> bool:
    return bool(os.environ.get("PARALLAX3D_FORCE_CPU") or os.environ.get("ODM_NO_GPU"))


def detect_host_nvidia_gpu() -> Tuple[bool, str]:
    """Detect NVIDIA GPU on the host (for Docker GPU passthrough or local CUDA)."""
    if force_cpu():
        return False, "CPU forced (PARALLAX3D_FORCE_CPU / ODM_NO_GPU)"

    # nvidia-smi is the most reliable cross-platform signal
    smi = shutil.which("nvidia-smi") or shutil.which("nvidia-smi.exe")
    if smi:
        try:
            proc = subprocess.run(
                [smi, "--query-gpu=name", "--format=csv,noheader"],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
            if proc.returncode == 0 and proc.stdout.strip():
                name = proc.stdout.strip().splitlines()[0].strip()
                return True, name or "NVIDIA GPU"
        except Exception:
            pass

    if sys.platform == "win32":
        nvcuda = os.path.join(os.environ.get("SYSTEMROOT", r"C:\Windows"), "system32", "nvcuda.dll")
        if os.path.isfile(nvcuda):
            return True, "NVIDIA CUDA driver"

    return False, "No NVIDIA GPU detected"


def docker_gpu_usable(docker_exe: str) -> bool:
    """True if Docker likely supports --gpus all (NVIDIA toolkit / Desktop GPU)."""
    if force_cpu():
        return False
    try:
        info = subprocess.run(
            [docker_exe, "info"],
            capture_output=True,
            text=True,
            timeout=12,
            check=False,
        )
        text = ((info.stdout or "") + (info.stderr or "")).lower()
        if "nvidia" in text or "gpu" in text:
            return True
        # Docker Desktop on Windows often exposes GPUs without printing "nvidia" clearly;
        # if host has NVIDIA drivers, attempt GPU image and let docker fail loudly if not.
        host_gpu, _ = detect_host_nvidia_gpu()
        return host_gpu
    except Exception:
        return False


_compute_cache: Optional[dict] = None


def get_compute_profile(refresh: bool = False) -> dict:
    """
    Decide CPU vs GPU for this session.
    Prefer the bundled local SuperBuild engine; Docker only when explicitly allowed.
    """
    global _compute_cache
    if _compute_cache is not None and not refresh:
        return _compute_cache

    general_plan = select_accelerator()
    selected_accel = general_plan.selected
    host_gpu, gpu_name = detect_host_nvidia_gpu()
    if selected_accel and selected_accel.vendor == "nvidia":
        host_gpu = True
        gpu_name = selected_accel.name
    local_ready = local_opensfm_ready()
    allow_docker = docker_allowed()
    docker_ok, docker_detail = (False, "Docker disabled (set PARALLAX3D_ALLOW_DOCKER=1)")
    use_docker_gpu = False
    if allow_docker:
        docker_ok, docker_detail = docker_available()
        if host_gpu and docker_ok:
            use_docker_gpu = docker_gpu_usable(docker_detail)

    if local_ready:
        mode = "local-gpu" if host_gpu else "local-cpu"
        image = None
        detail = "Local bundled engine"
    elif allow_docker and docker_ok:
        if use_docker_gpu:
            mode = "docker-gpu"
            image = DEFAULT_DOCKER_IMAGE_GPU
        else:
            mode = "docker-cpu"
            image = DEFAULT_DOCKER_IMAGE_CPU
        detail = "Docker escape hatch"
    else:
        mode = "unavailable"
        image = None
        missing = local_engine_missing_tools()
        detail = (
            f"Local engine incomplete (missing: {', '.join(missing)})"
            if missing
            else docker_detail
        )

    _compute_cache = {
        "mode": mode,
        "gpu_available": host_gpu,
        "gpu_name": gpu_name if host_gpu else None,
        "general_engine": general_plan.to_dict(),
        "gpu_devices": [d.to_dict() for d in general_plan.devices],
        "processing_accelerator": selected_accel.to_dict() if selected_accel else None,
        "docker_ok": docker_ok,
        "docker_allowed": allow_docker,
        "docker_gpu": use_docker_gpu,
        "docker_image": image,
        "local_ready": local_ready,
        "detail": detail,
    }
    return _compute_cache


def check_engine_ready() -> Optional[str]:
    """Return a human-readable error if the processing engine cannot start."""
    return native_engine_ready()


def _legacy_check_engine_ready() -> Optional[str]:
    """(old ODM engine check, kept for reference; not used)"""
    if local_opensfm_ready():
        try:
            from osgeo import gdal  # noqa: F401
        except ImportError:
            return (
                "GDAL (osgeo) is missing for the local engine. "
                "Rebuild with: cd backend && python configure.py build "
                "(or pip install gdal-installer && install-gdal for a quick fix)."
            )
        return None

    if docker_allowed():
        ok, detail = docker_available()
        if ok:
            return None
        return (
            "Local SuperBuild engine is not installed, and Docker is not available.\n\n"
            f"Docker status: {detail}\n\n"
            "Build the Windows engine:\n"
            "  cd backend\n"
            "  python configure.py build\n"
            "Or start Docker Desktop (only when PARALLAX3D_ALLOW_DOCKER=1)."
        )

    opensfm_dir = os.path.join(_superbuild_bin(), "opensfm")
    missing = local_engine_missing_tools()
    return (
        "Processing engine is not installed.\n\n"
        "Parallax3D uses a bundled Windows engine (no Docker required).\n"
        "Build it on this machine:\n"
        "  cd backend\n"
        "  python configure.py build\n\n"
        f"Expected OpenSfM at:\n  {opensfm_dir}\n"
        + (f"Missing tools: {', '.join(missing)}\n" if missing else "")
        + "\nDevelopers may set PARALLAX3D_ALLOW_DOCKER=1 to use Docker temporarily."
    )


def ensure_odm_images_layout(project_path: str, dataset_name: str) -> None:
    """
    ODM requires dataset/images/*.jpg.
    If images live flat in the dataset folder, hardlink them into images/ (no extra storage).
    """
    from opendm import project_images

    found = project_images.find(os.path.join(project_path, dataset_name))
    if found and _folder_has_images(found):
        return
    standard = found or project_images.images_dir(os.path.join(project_path, dataset_name))
    dataset_path = os.path.join(project_path, dataset_name)
    if not os.path.isdir(dataset_path) or not _folder_has_images(dataset_path):
        return
    os.makedirs(standard, exist_ok=True)
    for name in os.listdir(dataset_path):
        src = os.path.join(dataset_path, name)
        if not os.path.isfile(src):
            continue
        if os.path.splitext(name)[1].lower() not in _IMAGE_EXTS:
            continue
        dst = os.path.join(standard, name)
        if os.path.exists(dst):
            continue
        try:
            os.link(src, dst)
        except OSError:
            try:
                os.symlink(src, dst)
            except OSError:
                shutil.copy2(src, dst)


def disable_windows_power_throttling(pid: Optional[int] = None) -> None:
    """
    Windows silently drops CPU priority/frequency for a minimized app's whole
    process tree ("Power Throttling" / EcoQoS efficiency mode). For a native
    subprocess doing real CPU work (OpenSfM/OpenMVS), that shows up as
    processing visibly slowing or stalling as soon as the window is
    minimized, even though nothing in this app's own code paused it.

    This opts the given process (default: current process) out of that
    throttling via SetProcessInformation(ProcessPowerThrottling, ...). It is
    best-effort: on non-Windows platforms, older Windows without the API, or
    any failure, it silently does nothing — it never raises and never
    changes processing output/behavior, only OS scheduling priority.
    """
    if sys.platform != "win32":
        return
    try:
        import ctypes
        from ctypes import wintypes

        target_pid = pid if pid is not None else os.getpid()

        PROCESS_SET_INFORMATION = 0x0200
        PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
        ProcessPowerThrottling = 4
        PROCESS_POWER_THROTTLING_CURRENT_VERSION = 1
        PROCESS_POWER_THROTTLING_EXECUTION_SPEED = 0x1

        class PROCESS_POWER_THROTTLING_STATE(ctypes.Structure):
            _fields_ = [
                ("Version", wintypes.ULONG),
                ("ControlMask", wintypes.ULONG),
                ("StateMask", wintypes.ULONG),
            ]

        kernel32 = ctypes.windll.kernel32
        handle = kernel32.OpenProcess(
            PROCESS_SET_INFORMATION | PROCESS_QUERY_LIMITED_INFORMATION,
            False,
            int(target_pid),
        )
        if not handle:
            return
        try:
            state = PROCESS_POWER_THROTTLING_STATE(
                Version=PROCESS_POWER_THROTTLING_CURRENT_VERSION,
                ControlMask=PROCESS_POWER_THROTTLING_EXECUTION_SPEED,
                StateMask=0,  # 0 = do not throttle execution speed
            )
            kernel32.SetProcessInformation(
                handle,
                ProcessPowerThrottling,
                ctypes.byref(state),
                ctypes.sizeof(state),
            )
            # Normal priority (not "above normal"): processing must not take
            # the CPU away from Windows and other apps. Turning off power
            # throttling above already keeps it at full speed when minimized.
            NORMAL_PRIORITY_CLASS = 0x00000020
            kernel32.SetPriorityClass(handle, NORMAL_PRIORITY_CLASS)
        finally:
            kernel32.CloseHandle(handle)
    except Exception:
        pass


def recommended_max_concurrency() -> int:
    """
    Cap OpenSfM workers so Docker Desktop / limited RAM does not OOM.
    Large JPGs at feature_process_size ~3000 can need ~1GB+ per worker plus a read queue.
    Override with PARALLAX3D_MAX_CONCURRENCY.
    """
    raw = os.environ.get("PARALLAX3D_MAX_CONCURRENCY", "").strip()
    if raw:
        try:
            return max(1, int(raw))
        except ValueError:
            pass
    cpus = os.cpu_count() or 4
    mem_gb = 8.0
    try:
        import psutil

        mem_gb = float(psutil.virtual_memory().available) / (1024**3)
    except Exception:
        pass
    # Memory is the real limit for feature extraction -- one decoded image plus
    # its descriptors per worker, on the order of 1.5 GB at a ~3300 px process
    # size. Two cores are left for the OS, and the ceiling stops a very large
    # host from spawning more workers than any stage can usefully keep busy.
    by_mem = max(2, int(mem_gb / 1.5))
    return max(2, min(max(2, cpus - 2), by_mem, 16))


@lru_cache(maxsize=None)
def _has_cuda_runtime() -> bool:
    """True only when an NVIDIA CUDA runtime is actually present.

    Deliberately narrower than _effective_compute_mode(): the general engine
    reports "gpu" for ANY accelerator it finds, including the Intel iGPU it
    reaches over OpenCL. The ODM / OpenSfM / OpenMVS stages have no OpenCL
    path, so on an Intel-only host they still run on the CPU -- decisions that
    depend on OpenMVS having a real GPU must use this, not the engine mode.
    """
    if os.environ.get("ODM_NO_GPU"):
        return False
    if sys.platform == "win32":
        system_root = os.environ.get("SYSTEMROOT") or r"C:\Windows"
        return os.path.isfile(os.path.join(system_root, "system32", "nvcuda.dll"))
    return shutil.which("nvidia-smi") is not None


def _effective_compute_mode(raw_mode: str, general_plan: Optional[dict] = None) -> str:
    mode = (raw_mode or "auto").strip().lower()
    if mode in {"cpu", "gpu"}:
        return mode
    try:
        plan = general_plan or select_accelerator().to_dict()
        selected = (plan.get("selected") or {}) if isinstance(plan, dict) else {}
        if selected.get("name"):
            return "gpu"
    except Exception:
        pass
    return "cpu"


def elevation_products_enabled() -> bool:
    """
    DSM/DTM products are enabled by default. Set
    PARALLAX3D_ELEVATION_PRODUCTS=0 only for a temporary 3D-model-only run.
    Contours can be skipped separately with --skip-contours.
    """
    return os.environ.get("PARALLAX3D_ELEVATION_PRODUCTS", "1").strip().lower() in {"1", "true", "yes", "on"}


_RERUN_FLAGS = ("--rerun", "-r", "--rerun-all", "--rerun-from")


def refresh_stale_georef_outputs(opts: ProcessOptions, local: bool = True) -> List[str]:
    """Rebuild every product already on disk when the georeferencing changed.

    Adding or editing GCPs (or re-geotagging) moves the whole model -- on a
    GPS-only project by tens of metres vertically. A product that is on disk
    from an earlier run but is not ticked for this run used to be left alone:
    the software showed the new result, while the DTM, contours, DSM or
    orthomosaic the user opened from the project folder were still the old,
    misplaced ones. Those products are switched on for this run (opts is
    updated) so every file in the folder follows the new solution. Returns
    the output keys that were added.
    """
    if any(a in _RERUN_FLAGS or a.startswith("--rerun-from=") or a.startswith("--rerun=") for a in opts.extra_args):
        return []
    plan = georef_rerun_plan(opts.project_path, opts.dataset_name, local=local)
    root = os.path.join(opts.project_path, opts.dataset_name)

    def on_disk(*rel: str) -> bool:
        return any(os.path.isfile(_lp.find(root, r)) for r in rel)

    if plan is None:
        return _refresh_outdated_derived_outputs(opts, root)

    added: List[str] = []
    # A quick GCP update moves the dense cloud, mesh and textured model in
    # place; a full re-solve has to rebuild them.
    if plan != "gcp_quick":
        if opts.skip_dense and on_disk(os.path.join("odm_filterpoints", "point_cloud.ply")):
            opts.skip_dense = False
            added.append("dense")
        if opts.skip_3dmodel and on_disk(os.path.join("odm_meshing", "odm_mesh.ply")):
            opts.skip_3dmodel = False
            added.append("mesh")
        if opts.skip_texturing and on_disk(os.path.join("odm_texturing", "odm_textured_model_geo.obj")):
            opts.skip_texturing = False
            added.append("textured")
    if not opts.dsm and on_disk(os.path.join("odm_dem", "dsm.tif")):
        opts.dsm = True
        added.append("dsm")
    contours_on_disk = on_disk("odm_contours.geojson", "odm_contours.gpkg", "odm_contours.dxf", "odm_contours.shp")
    if not opts.dtm and (on_disk(os.path.join("odm_dem", "dtm.tif")) or (opts.skip_contours and contours_on_disk)):
        opts.dtm = True  # contours are traced from the DTM
        added.append("dtm")
    if opts.skip_contours and contours_on_disk:
        opts.skip_contours = False
        added.append("contours")
    if opts.skip_orthophoto and on_disk(os.path.join("odm_orthophoto", "odm_orthophoto.tif")):
        opts.skip_orthophoto = False
        added.append("ortho")
    if opts.skip_report and on_disk(os.path.join("odm_report", "parallax3d_report.pdf"), os.path.join("odm_report", "report.pdf")):
        opts.skip_report = False
        added.append("report")
    opts.refreshed_outputs = sorted(set(opts.refreshed_outputs) | set(added))
    return added


def _refresh_outdated_derived_outputs(opts: ProcessOptions, root: str) -> List[str]:
    """Nothing changed since the last run, but some elevation / orthophoto
    files are older than the camera solution: a run with GCPs that did not
    include them (they were not ticked) moved the model and left them on the
    old position -- e.g. a GPS-only DTM tens of metres below the GCP-based
    DSM. Rebuild those (DSM, DTM, contours, orthophoto only -- they take
    minutes, and a dense cloud / mesh is never rebuilt on a date alone).
    """
    solution = _lp.find(root, "opensfm", "reconstruction.json")
    if not os.path.isfile(solution):
        return []
    solved_at = os.path.getmtime(solution)
    slack = 60.0

    def outdated(*rel: str) -> bool:
        for r in rel:
            path = _lp.find(root, r)
            if os.path.isfile(path):
                return os.path.getmtime(path) < solved_at - slack
        return False

    added: List[str] = []
    if outdated(os.path.join("odm_dem", "dsm.tif")):
        opts.dsm = True
        added.append("dsm")
    contours_old = outdated("odm_contours.geojson", "odm_contours.gpkg")
    if outdated(os.path.join("odm_dem", "dtm.tif")) or contours_old:
        opts.dtm = True
        added.append("dtm")
    if contours_old:
        opts.skip_contours = False
        added.append("contours")
    if outdated(os.path.join("odm_orthophoto", "odm_orthophoto.tif")):
        opts.skip_orthophoto = False
        added.append("ortho")
    if added:
        opts.refresh_rerun_from = "odm_dem"
        opts.refreshed_outputs = sorted(set(opts.refreshed_outputs) | set(added))
    return added


def _engine_args(opts: ProcessOptions, local: bool = True) -> List[str]:
    refresh_stale_georef_outputs(opts, local=local)
    args: List[str] = [opts.dataset_name]
    elevation = elevation_products_enabled()
    if opts.dsm and elevation:
        args.append("--dsm")
    if opts.dtm and elevation:
        args.append("--dtm")
    if opts.fast_orthophoto:
        args.append("--fast-orthophoto")
    if opts.skip_orthophoto:
        args.append("--skip-orthophoto")
    # Orthomosaic generation also writes a Google-Earth-ready KMZ (a
    # self-contained zipped KML + overlay image) alongside the GeoTIFF,
    # so the user always gets a KML/KMZ without an extra toggle.
    # PARALLAX3D_ORTHOPHOTO_KMZ=0 turns this off.
    if (not opts.skip_orthophoto
            and os.environ.get("PARALLAX3D_ORTHOPHOTO_KMZ", "1").strip().lower() in {"1", "true", "yes", "on"}
            and not any(a == "--orthophoto-kmz" for a in opts.extra_args)):
        args.append("--orthophoto-kmz")
    if opts.skip_contours:
        args.append("--skip-contours")
    if opts.skip_report:
        args.append("--skip-report")
    if opts.skip_3dmodel:
        args.append("--skip-3dmodel")
    # Parallax3D-only options: the stock ODM docker image does not know them.
    if local and opts.skip_texturing:
        args.append("--skip-texturing")
    if local and opts.skip_dense:
        args.append("--skip-dense")
    if opts.orthophoto_resolution is not None:
        args.extend(["--orthophoto-resolution", str(opts.orthophoto_resolution)])
    # Orthophoto at 2x the flight's GSD: sharp enough to read small targets
    # (GCPs) at about 1.6x the pixels of the old fixed 5 cm on a ~2 cm GSD
    # flight, instead of the ~6x a full-GSD raster costs.
    # PARALLAX3D_ORTHO_GSD_FACTOR overrides it; 0 goes back to the fixed value.
    if not any(a == "--orthophoto-gsd-factor" or a.startswith("--orthophoto-gsd-factor=") for a in opts.extra_args):
        # Ultra renders the orthophoto at the flight's full GSD (factor 1.0, as
        # reference software does); the other presets keep 2x GSD for speed.
        # PARALLAX3D_ORTHO_GSD_FACTOR still overrides both.
        _q = (opts.pc_quality or "medium").strip().lower().replace("_", "-")
        default_factor = "1.0" if _q in ("high", "ultra", "ultra-high") else "2.0"
        try:
            gsd_factor = float(os.environ.get("PARALLAX3D_ORTHO_GSD_FACTOR", default_factor))
        except ValueError:
            gsd_factor = float(default_factor)
        if gsd_factor > 0:
            args.extend(["--orthophoto-gsd-factor", str(gsd_factor)])
    # DSM/DTM cell size: Ultra 3 cm (Ultra's dense cloud is ~270 pts/m2, about
    # 6 cm spacing, so finer cells would only be interpolated); other presets
    # keep the 5 cm default. PARALLAX3D_DEM_RESOLUTION (cm) overrides both.
    if not any(a == "--dem-resolution" or a.startswith("--dem-resolution=") for a in opts.extra_args):
        _dq = (opts.pc_quality or "medium").strip().lower().replace("_", "-")
        dem_res = os.environ.get("PARALLAX3D_DEM_RESOLUTION", "").strip() or (
            "2.0" if _dq in ("ultra", "ultra-high") else ("3.0" if _dq == "high" else ""))
        try:
            if dem_res and float(dem_res) > 0:
                args.extend(["--dem-resolution", str(float(dem_res))])
        except ValueError:
            pass
    quality = (opts.pc_quality or "medium").strip().lower().replace("_", "-")
    if quality == "ultra-high":
        quality = "ultra"
    if quality not in {"ultra", "high", "medium", "low", "lowest"}:
        quality = "medium"
    if not any(a == "--pc-quality" or a.startswith("--pc-quality=") for a in opts.extra_args):
        args.extend(["--pc-quality", quality])
    # Feature extraction quality (detected/reconstructed feature counts) uses
    # the same low/medium/high/ultra tier as the point cloud preset, so picking
    # a higher preset in the UI scales feature detail together with point
    # cloud density instead of only affecting the dense cloud.
    if not any(a == "--feature-quality" or a.startswith("--feature-quality=") for a in opts.extra_args):
        args.extend(["--feature-quality", quality])
    # High/Ultra survey runs benefit from OpenSfM's hybrid BA schedule: local BA
    # during incremental reconstruction with periodic global adjustment. Keep
    # Low/Medium on the standard local BA path for faster preview/production runs.
    if quality in {"medium", "high", "ultra"} and not any(a == "--use-hybrid-bundle-adjustment" for a in opts.extra_args):
        args.append("--use-hybrid-bundle-adjustment")
    # Use the full 3D mesh (not the 2.5D heightfield) to build the orthophoto —
    # fewer texture/hole gaps over non-planar areas (buildings, trees) at a
    # small extra time cost.
    # Not when the 3D model itself was left out: then no orthophoto is built
    # either (it needs the textured model), and --use-3dmesh would override
    # --skip-3dmodel.
    if not opts.skip_3dmodel and not any(a == "--use-3dmesh" for a in opts.extra_args):
        args.append("--use-3dmesh")
    # Always cap concurrency unless the caller already set it in extra_args.
    if not any(a == "--max-concurrency" or a.startswith("--max-concurrency=") for a in opts.extra_args):
        # --max-concurrency is GLOBAL: OpenSfM's feature extraction and
        # matching, Poisson meshing, mvs_texturing, the DEM and the orthophoto
        # all read it. It used to be pinned to 4 on Windows because dense
        # OpenMVS crashes with many threads -- but that pinned every other
        # stage too, so a 24-core host ran feature extraction and texturing
        # (together over 20 minutes of a medium run) on four threads for the
        # sake of one stage. OpenMVS now limits its own threads where it needs
        # to (see _densify_threads in algo/3d/openmvs.py), so the rest of the
        # pipeline is free to use the machine.
        workers = recommended_max_concurrency()
        args.extend(["--max-concurrency", str(workers)])
    # Local Windows: skip the geometric densify pass, which aborts with an
    # ACCESS_VIOLATION ("exited with code 4294967295") when OpenMVS runs it on
    # the CPU. This used to be gated on _effective_compute_mode() != "gpu", but
    # that returns "gpu" for any accelerator the general engine finds --
    # including the Intel iGPU reached over OpenCL. OpenMVS densification has no
    # OpenCL path, so an Intel-only host had the guard switched off and then ran
    # the crash-prone pass on the CPU anyway. Only a real CUDA runtime, which is
    # what OpenMVS can actually use, keeps the full densification path enabled.
    # PARALLAX3D_DENSIFY_GEOMETRIC=1 opts back in (experimental, CPU): the
    # geometric pass removes floating/noisy dense points, and if OpenMVS still
    # crashes the densify stage's own retry finishes the run without it.
    # Ultra runs it by default (industry-standard cleaner cloud); PARALLAX3D_DENSIFY_GEOMETRIC=0
    # switches it off again, =1 forces it on for every preset.
    _geo_env = os.environ.get("PARALLAX3D_DENSIFY_GEOMETRIC", "").strip().lower()
    _geo_q = (opts.pc_quality or "medium").strip().lower().replace("_", "-")
    geometric_opt_in = _geo_env in {"1", "true", "yes", "on"} or (
        _geo_env not in {"0", "false", "no", "off"} and _geo_q in ("high", "ultra", "ultra-high"))
    if (
        sys.platform == "win32"
        and not _has_cuda_runtime()
        and not geometric_opt_in
        and not any(a in ("--pc-skip-geometric", "--pc-skip-geometric=true") or a.startswith("--pc-skip-geometric=") for a in opts.extra_args)
    ):
        args.append("--pc-skip-geometric")
    # Auto-request a rerun from the dataset stage when the georeferencing
    # inputs changed since the last processed run. ODM's own caching does not
    # notice either edit on its own -- see _gcp_needs_rerun() (gcp_list.txt vs
    # cached gcp_list_utm.txt) and _geo_needs_rerun() (geo.txt vs cached
    # images.json). Without this a corrected geotag or GCP is written to disk,
    # the user reprocesses, and the run silently rebuilds from stale inputs.
    _rerun_flags = ("--rerun", "-r", "--rerun-all", "--rerun-from")
    if not any(a in _rerun_flags or a.startswith("--rerun-from=") or a.startswith("--rerun=") for a in opts.extra_args):
        plan = georef_rerun_plan(opts.project_path, opts.dataset_name, local=local)
        if plan == "dataset":
            args.extend(["--rerun-from", "dataset"])
        elif plan == "gcp":
            args.extend(["--rerun-from", "opensfm"])
        elif plan == "heights":
            args.extend(["--rerun-from", "dataset"])
        elif plan == "gcp_quick":
            # Stages before georeferencing keep their outputs; the OpenSfM
            # stage re-solves with the GCPs and moves them (PARALLAX3D_GCP_QUICK).
            args.extend(["--rerun-from", "odm_georeferencing"])
        elif plan is None and opts.refresh_rerun_from:
            # Elevation / orthophoto files older than the camera solution.
            args.extend(["--rerun-from", opts.refresh_rerun_from])
    args.extend(opts.extra_args)
    return args


def _apply_processing_options(opts: ProcessOptions) -> Tuple[dict, List[str]]:
    """Processing options screen -> engine options file, threads, RAM cap, CPU-only.
    Returns (environment additions, log notes). Nothing changes when the user kept
    every default: no options file, no extra arguments."""
    from pipelines.processing_options import translate

    root = os.path.join(opts.project_path, opts.dataset_name)
    options_file = _lp.find(root, "native", "run_options.json")
    threads = os.cpu_count() or 1
    ram_total = None
    try:
        import psutil

        ram_total = psutil.virtual_memory().total / (1024 ** 3)
    except Exception:  # noqa: BLE001
        pass
    overrides, launch, notes = translate(opts.processing_options, cpu_threads=threads, ram_total_gb=ram_total)
    env: dict = {}
    opts.extra_args = [a for a in (opts.extra_args or []) if not a.startswith("--options-file")]
    if overrides:
        os.makedirs(os.path.dirname(options_file), exist_ok=True)
        with open(options_file, "w", encoding="utf-8") as fh:
            json.dump(overrides, fh, indent=1, sort_keys=True)
        opts.extra_args += ["--options-file", options_file]
    elif os.path.exists(options_file):
        try:
            os.remove(options_file)
        except OSError:
            pass
    if launch.get("max_concurrency") and not any(
            a == "--max-concurrency" or a.startswith("--max-concurrency=") for a in opts.extra_args):
        opts.extra_args += ["--max-concurrency", str(int(launch["max_concurrency"]))]
    if launch.get("ram_cap_gb"):
        env["PARALLAX3D_RAM_CAP_GB"] = str(launch["ram_cap_gb"])
    if launch.get("compute_mode"):
        opts.compute_mode = launch["compute_mode"]
    return env, notes


def build_local_command(opts: ProcessOptions) -> List[str]:
    """Parallax3D native engine command (replaces the ODM run.py command)."""
    venv_py = os.path.join(BACKEND_ROOT, "venv", "Scripts", "python.exe")
    python_exe = venv_py if os.path.isfile(venv_py) else sys.executable
    return [
        python_exe,
        "-X",
        "utf8",
        NATIVE_ENGINE_RUN,
        "native",
        "--project-path",
        opts.project_path,
        *_native_args(opts),
    ]


def _legacy_build_local_command(opts: ProcessOptions) -> List[str]:
    """(old ODM command, kept for reference; not used)"""
    run_py = os.path.join(BACKEND_ROOT, "run.py")
    venv_py = os.path.join(BACKEND_ROOT, "venv", "Scripts", "python.exe")
    python_exe = venv_py if os.path.isfile(venv_py) else sys.executable
    return [python_exe, "-X", "utf8", run_py, "--project-path", opts.project_path, *_engine_args(opts)]


def build_docker_command(opts: ProcessOptions, docker_exe: str, profile: Optional[dict] = None) -> List[str]:
    host_project = os.path.abspath(opts.project_path)
    profile = profile or get_compute_profile()
    use_gpu = profile.get("mode") == "docker-gpu"
    image = profile.get("docker_image") or (
        DEFAULT_DOCKER_IMAGE_GPU if use_gpu else DEFAULT_DOCKER_IMAGE_CPU
    )
    cmd = [docker_exe, "run", "--rm"]
    if use_gpu:
        cmd.extend(["--gpus", "all"])
    # Avoid nested BLAS/OpenMP oversubscription inside each OpenSfM worker.
    cmd.extend(
        [
            "-e",
            "OMP_NUM_THREADS=1",
            "-e",
            "OPENBLAS_NUM_THREADS=1",
            "-e",
            "MKL_NUM_THREADS=1",
            "-e",
            "NUMEXPR_NUM_THREADS=1",
            "--shm-size",
            "1g",
        ]
    )
    cmd.extend(
        [
            "-v",
            f"{host_project}:/datasets",
            image,
            "--project-path",
            "/datasets",
            *_engine_args(opts, local=False),
        ]
    )
    return cmd


def build_command(opts: ProcessOptions) -> Tuple[List[str], str, dict]:
    """Return (command, mode, compute_profile). Always the Parallax3D native engine."""
    err = native_engine_ready()
    if err:
        raise RuntimeError(err + "\nThe legacy ODM engine is not used as a fallback.")
    try:
        profile = get_compute_profile(refresh=True)
    except Exception:  # noqa: BLE001
        profile = {"mode": "local-cpu", "gpu_available": False}
    profile = {**profile, "mode": "native-cpu", "detail": "Parallax3D native engine"}
    return build_local_command(opts), "local", profile


class ProcessRunner:
    def __init__(self):
        self.proc: Optional[subprocess.Popen] = None
        self.mode: str = "local"

    @property
    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(
        self,
        opts: ProcessOptions,
        on_line: Callable[[str], None],
        on_done: Callable[[int], None],
    ) -> None:
        if self.running:
            raise RuntimeError("A process is already running.")

        ensure_odm_images_layout(opts.project_path, opts.dataset_name)
        option_env, option_notes = _apply_processing_options(opts)
        cmd, mode, profile = build_command(opts)
        self.mode = mode

        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        env["ODM_NONINTERACTIVE"] = "1"
        env.pop("PARALLAX3D_GEOREF_RERUN", None)
        env.pop("PARALLAX3D_GCP_QUICK", None)
        env.pop("PARALLAX3D_RAM_CAP_GB", None)
        env.update(option_env)
        share = getattr(opts, "ram_share_gb", None)
        if share:
            # several runs at the same time: each one plans for its share of the RAM only
            try:
                cap = float(env.get("PARALLAX3D_RAM_CAP_GB") or 0)
            except ValueError:
                cap = 0.0
            env["PARALLAX3D_RAM_CAP_GB"] = str(min(cap, float(share)) if cap > 0 else float(share))
        for note in option_notes:
            on_line("Processing options: " + note)
        if opts.refreshed_outputs:
            reason = ("Older than the current camera solution" if opts.refresh_rerun_from
                      else "Georeferencing changed")
            on_line(
                "%s: also rebuilding %s, which are on disk from an earlier run, so no file in the "
                "project folder is left on the old position."
                % (reason, ", ".join(OUTPUT_LABELS.get(key, key) for key in opts.refreshed_outputs))
            )
        if False and mode == "local" and not any(a.startswith("--rerun") for a in opts.extra_args):  # ODM-only
            plan = georef_rerun_plan(opts.project_path, opts.dataset_name)
            if plan == "gcp":
                env["PARALLAX3D_GEOREF_RERUN"] = "1"
                on_line("Re-solving from OpenSfM (GCPs changed or the last run stopped there), reusing the existing features and matches.")
            elif plan == "heights":
                env["PARALLAX3D_GEOREF_RERUN"] = "1"
                on_line("Photo GPS heights are being converted into the project's height system: rebuilding the "
                        "photo list and re-solving the cameras, reusing the existing features and matches.")
            elif plan == "gcp_quick":
                env["PARALLAX3D_GCP_QUICK"] = "1"
                on_line("GCPs changed: quick GCP update -- re-solving the cameras with the GCPs and moving the existing "
                        "3D products, then rebuilding DSM, orthophoto and report.")
        if mode == "local":
            # Native engine: the venv's own GDAL/PROJ data (rasterio / pyproj wheels),
            # never the SuperBuild copies, which belong to another GDAL/PROJ version.
            for key in ("PROJ_LIB", "PROJ_DATA", "GDAL_DATA", "GDAL_DRIVER_PATH"):
                env.pop(key, None)
            existing = env.get("PYTHONPATH", "")
            env["PYTHONPATH"] = os.pathsep.join([os.path.join(NATIVE_ENGINE_DIR, "_vendor"), BACKEND_ROOT] + ([existing] if existing else []))
        else:
            existing = env.get("PYTHONPATH", "")
            env["PYTHONPATH"] = BACKEND_ROOT + (os.pathsep + existing if existing else "")
        general_plan = profile.get("general_engine") or {}
        general_device = (general_plan.get("selected") or {}) if isinstance(general_plan, dict) else {}
        compute_mode = _effective_compute_mode(opts.compute_mode, general_plan)
        # Local engine: allow GPU unless forced off (ODM reads ODM_NO_GPU / --no-gpu)
        if compute_mode == "cpu":
            env["ODM_NO_GPU"] = "1"
            env["PARALLAX3D_FORCE_CPU"] = "1"
            env["PARALLAX3D_GENERAL_ENGINE_MODE"] = "cpu"
        elif compute_mode == "gpu":
            env.pop("ODM_NO_GPU", None)
            env.pop("PARALLAX3D_FORCE_CPU", None)
            env["PARALLAX3D_GENERAL_ENGINE_MODE"] = "gpu"
            env["PARALLAX3D_GENERAL_ENGINE_CPU_FALLBACK"] = "0"
            if general_device.get("backend"):
                env["PARALLAX3D_GENERAL_ENGINE_BACKEND"] = str(general_device.get("backend"))
            if general_device.get("name"):
                env["PARALLAX3D_GENERAL_ENGINE_DEVICE"] = str(general_device.get("name"))
        elif mode == "local" and not profile.get("gpu_available") and not general_device:
            env["ODM_NO_GPU"] = "1"

        creationflags = 0
        if sys.platform == "win32":
            creationflags = subprocess.CREATE_NEW_PROCESS_GROUP  # type: ignore[attr-defined]

        if (opts.dsm or opts.dtm) and not elevation_products_enabled():
            on_line("DSM/DTM and contours are paused (3D model focus); set PARALLAX3D_ELEVATION_PRODUCTS=1 to build them.")
        workers = recommended_max_concurrency()
        if "--max-concurrency" in opts.extra_args:
            try:
                workers = int(opts.extra_args[opts.extra_args.index("--max-concurrency") + 1])
            except (IndexError, ValueError):
                pass
        if mode == "local":
            gpu_label = None
            if profile.get("gpu_available"):
                gpu_label = profile.get("gpu_name")
            elif compute_mode == "gpu" and general_device.get("name"):
                gpu_label = f"{general_device.get('name')} via {general_device.get('backend', 'OpenCL')}"
            on_line("Starting Parallax3D native engine (own SfM, dense matching, DSM/DTM, orthophoto and mesh), "
                    "preset %s, on CPU with up to %d workers..." % (_native_quality(opts), workers))
            if False:
              on_line(
                (
                    "Starting GPU-assisted local Windows engine"
                    if gpu_label
                    else "Starting local Windows engine"
                )
                + (
                    f" with GPU ({gpu_label})"
                    if gpu_label
                    else (
                        " with GPU-selected Intel/AMD OpenCL workers"
                        if compute_mode == "gpu"
                        else " on CPU"
                    )
                )
                + f" — {workers} workers…"
            )
            general_plan = profile.get("general_engine") or {}
            general_device = (general_plan.get("selected") or {}) if isinstance(general_plan, dict) else {}
            if compute_mode == "gpu" and general_device.get("name"):
                on_line(
                    "GPU selected: Parallax3D general-engine workers active on "
                    f"{general_device.get('name')} ({general_device.get('backend', 'OpenCL')})."
                )
        else:
            img = profile.get("docker_image") or DEFAULT_DOCKER_IMAGE_CPU
            if profile.get("mode") == "docker-gpu":
                on_line(
                    f"Starting Docker GPU engine ({img}) — NVIDIA: {profile.get('gpu_name')}, "
                    f"{workers} workers. First run may download the image."
                )
            else:
                reason = (
                    " GPU was detected but Docker GPU passthrough is not available."
                    if profile.get("gpu_available")
                    else " Docker GPU passthrough is unavailable for the selected accelerator."
                )
                on_line(
                    f"Starting Docker CPU engine ({img}) — {workers} workers.{reason} "
                    "First run may download the image."
                )
        on_line(" ".join(cmd))

        self.proc = subprocess.Popen(
            cmd,
            cwd=BACKEND_ROOT if mode == "local" else opts.project_path,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=env,
            creationflags=creationflags,
        )
        # Keep the real photogrammetry work running at full speed even after
        # the app window is minimized (Windows otherwise throttles a
        # minimized app's whole process tree). Best-effort, does not affect
        # processing results.
        disable_windows_power_throttling(self.proc.pid)

        def _reader():
            assert self.proc is not None
            assert self.proc.stdout is not None
            try:
                for line in self.proc.stdout:
                    on_line(line.rstrip("\r\n"))
            finally:
                code = self.proc.wait()
                if code == 0:
                    try:
                        if compute_mode == "cpu":
                            on_line("Parallax3D general engine GPU hook skipped: CPU selected by user.")
                        else:
                            on_line("Running Parallax3D general engine point-cloud hook...")
                            run_pointcloud_preview_hook(opts.project_path, opts.dataset_name, on_line=on_line)
                        publish_parallax_products(opts.project_path, opts.dataset_name, on_line=on_line)
                    except Exception as exc:  # noqa: BLE001
                        on_line(f"General engine hook warning: {exc}")
                on_done(code)

        import threading

        threading.Thread(target=_reader, daemon=True).start()

    def stop(self) -> None:
        if not self.proc or self.proc.poll() is not None:
            return
        try:
            if sys.platform == "win32":
                subprocess.run(
                    ["taskkill", "/PID", str(self.proc.pid), "/T", "/F"],
                    capture_output=True,
                    check=False,
                )
            else:
                self.proc.terminate()
        except OSError:
            pass
