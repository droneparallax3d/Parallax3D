# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local API that bridges the React UI to Parallax3D domains (geotag / mapping / pipelines)."""

from __future__ import annotations

import hashlib
import os
from opendm import layout_paths as _lp
from opendm import layout_paths as _layout_paths
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles

import geotag as geotag_mod
import gnss as gnss_mod
import mapping.products as products_mod
import api.gcps as gcps_mod
import api.timing as timing_mod
import api.deliverables as deliverables_mod
import api.run_summary as run_summary_mod
import api.image_crop as image_crop_mod
from mapping.products import textured_model as textured_model_mod
from api.capabilities import capability_manifest
import api.projects as projects_mod
import api.tiles as tiles_mod
from api.system_info import system_metrics
import api.contours as contours_mod
import api.volume as volume_mod
import api.matching_live as matching_live_mod
import api.camera_info as camera_info_mod
import api.dense_live as dense_live_mod
import api.viewer as viewer_mod
from api.schemas import (
    ContourGenerateRequest,
    AuthOAuthRequest,
    AuthPasswordRequest,
    AuthAdminFreeDeviceRequest,
    AuthAdminSetRequest,
    AuthSignupCodeRequest,
    AuthSignupFinishRequest,
    AuthSignupVerifyRequest,
    AuthPurposeRequest,
    ElevationSampleRequest,
    VolumeMeasureRequest,
    MatchingLiveRequest,
    CameraInfoRequest,
    DenseLiveRequest,
    CreateProjectRequest,
    DatasetRequest,
    EngineModeRequest,
    GeotagApplyRequest,
    GeotagPreviewRequest,
    GcpAutoProjectRequest,
    GcpImportRequest,
    GcpSaveRequest,
    GcpMeterRequest,
    HeightDatumGetRequest,
    HeightDatumSaveRequest,
    ProjectSessionGetRequest,
    ProjectSessionSaveRequest,
    GcpDeleteRequest,
    GnssDiscoverRequest,
    GnssDronePpkRequest,
    GnssObsSpanRequest,
    GnssStaticPrepareRequest,
    GnssStaticProcessRequest,
    GnssStopGoRequest,
    GnssKinematicRequest,
    GnssConvertRequest,
    GnssStaticRequest,
    GnssBaseStationRequest,
    GnssTrajectoryRequest,
    GnssUbxToRinexRequest,
    ImportImagesRequest,
    OpenFolderRequest,
    PointCloudFilterRequest,
    PointCloudDownsampleRequest,
    PointCloudStatsRequest,
    PointCloudNormalsRequest,
    ImageThumbnailRequest,
    ColorBalanceRequest,
    RasterMergeRequest,
    ProjectPreviewRequest,
    RemoveImagesRequest,
    ExcludeImagesRequest,
    RestoreExcludedImagesRequest,
    ScanImagesRequest,
    ImageCoordinatesRequest,
    ProjectCrsSaveRequest,
    StartRequest,
    ValidateRequest,
)
from general_engine import get_engine_state, select_accelerator, set_engine_mode
from general_engine.workers import (
    PointCloudFilterOptions,
    filter_ply,
    PointCloudDownsampleOptions,
    downsample_ply,
    PointCloudStatsOptions,
    compute_stats,
    PointCloudNormalsOptions,
    estimate_normals,
    ImageThumbnailOptions,
    make_thumbnail,
    ColorBalanceOptions,
    apply_color_balance,
    RasterMergeFileOptions,
    merge_tiles_files,
)
from mapping.algorithm.settings import ProcessOptions
from pipelines.compute import get_compute_profile
from pipelines.dataset import count_images, images_dir, validate_dataset
from opendm import project_images as project_images_mod
from pipelines.local_engine import check_engine_ready
from pipelines.process_runner import ProcessRunner
from licensing import (
    check_can_process,
    get_current_license,
    record_process_run,
)
from update_check import force_recheck, get_update_status
import auth_gate
from auth_gate import AuthFlowError

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir))
FRONTEND_DIST = os.path.join(REPO_ROOT, "frontend", "dist")
LOGO_PATH = os.path.join(REPO_ROOT, "logo.png")

app = FastAPI(title="Parallax3D API", version="1.0.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# ---- processing runs: up to MAX_PARALLEL_RUNS at the same time, one per project -------------------
MAX_PARALLEL_RUNS = max(1, int(os.environ.get("PARALLAX3D_MAX_PARALLEL_RUNS", "3") or 3))


class _Job:
    """One processing run: its own engine process, console and status."""

    def __init__(self, project_path: str, dataset_name: str):
        self.project_path = project_path
        self.dataset_name = dataset_name
        self.key = _job_key(project_path, dataset_name)
        self.runner = ProcessRunner()
        self.logs: Deque[str] = deque(maxlen=200000)  # the full run's log, nothing scrolls out of reach
        self.log_seq = 0
        self.status = "running"  # running | finished | failed | stopping
        self.exit_code: Optional[int] = None
        self.started = time.time()
        self.ended: Optional[float] = None
        self.step = "Starting"

    def add(self, line: str) -> None:
        self.logs.append(line)
        self.log_seq += 1
        s = line.strip()
        if "Running " in s and s.endswith(" stage"):
            self.step = s.split("Running ", 1)[1][:-len(" stage")].strip()

    def info(self) -> dict:
        return {"project_path": self.project_path, "dataset_name": self.dataset_name, "status": self.status,
                "running": self.runner.running, "exit_code": self.exit_code, "step": self.step,
                "started": self.started, "ended": self.ended, "log_count": self.log_seq}


def _job_key(project_path: str, dataset_name: str) -> str:
    return os.path.normcase(os.path.abspath(os.path.join(project_path.strip(), dataset_name.strip())))


_lock = threading.Lock()
_jobs: Dict[str, _Job] = {}   # one entry per project: its running run, or its last finished one


def _running_jobs() -> List[_Job]:
    return [j for j in _jobs.values() if j.runner.running]


def _pick_job(project_path: Optional[str], dataset_name: Optional[str]) -> Optional[_Job]:
    """The run of this project; with no project given (older callers) the newest run."""
    if project_path and dataset_name:
        return _jobs.get(_job_key(project_path, dataset_name))
    if not _jobs:
        return None
    live = [j for j in _jobs.values() if j.runner.running]
    return max(live or list(_jobs.values()), key=lambda j: j.started)


# ---- one backend for every app window -------------------------------------------------------------
# A second Parallax3D window uses the backend the first one started. Closing a window must not stop
# that backend (it would stop the other window's runs too): the window only "detaches"; the backend
# then quits by itself once no run is going and no window has asked anything for a minute.
_last_request = time.time()
_detached = False
_watchdog_started = False


@app.middleware("http")
async def _note_request(request, call_next):
    global _last_request
    _last_request = time.time()
    return await call_next(request)


def _idle_watchdog() -> None:
    while True:
        time.sleep(5)
        with _lock:
            busy = bool(_running_jobs())
        if _detached and not busy and time.time() - _last_request > 60:
            print("[desktop] no app window and no run for 60 s: backend stops.", flush=True)
            os._exit(0)


@app.post("/api/desktop/detach")
def desktop_detach():
    """An app window closed. The backend keeps serving other windows and finishes running runs."""
    global _detached, _watchdog_started
    _detached = True
    if not _watchdog_started:
        _watchdog_started = True
        threading.Thread(target=_idle_watchdog, name="p3-idle-watchdog", daemon=True).start()
    with _lock:
        running = len(_running_jobs())
    return {"ok": True, "running": running}


@app.get("/api/health")
def health():
    return {"ok": True, "name": "Parallax3D"}


@app.get("/api/capabilities")
def capabilities():
    return capability_manifest()


@app.get("/api/system/compute")
def system_compute(refresh: bool = False):
    """Report CPU/GPU mode chosen for processing (auto-detected on first call)."""
    profile = get_compute_profile(refresh=refresh)
    engine = check_engine_ready()
    return {"ok": True, "engine_ready": engine is None, "engine_message": engine, **profile}


@app.get("/api/system/accelerators")
def system_accelerators():
    """Return vendor-neutral GPU/CPU accelerator detection."""
    return {"ok": True, **select_accelerator().to_dict()}


@app.get("/api/license/status")
def license_status():
    """Current edition (individual/commercial) and its limits for this install."""
    return {"ok": True, **get_current_license()}


@app.get("/api/auth/status")
def auth_status():
    """Account state for the login screen: signed out / pending / approved / revoked ..."""
    return auth_gate.get_status()


@app.post("/api/auth/refresh")
def auth_refresh():
    """Ask the account server again right now (used by the 'Check again' button)."""
    return auth_gate.get_status(force=True)


@app.post("/api/auth/oauth/start")
def auth_oauth_start(req: AuthOAuthRequest):
    """Open the system browser for GitHub / Google / Microsoft sign-in."""
    try:
        return auth_gate.begin_oauth(req.provider)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/oauth/cancel")
def auth_oauth_cancel():
    auth_gate.cancel_login()
    return auth_gate.get_status()


@app.post("/api/auth/password")
def auth_password(req: AuthPasswordRequest):
    """Email + password sign-in (or create an account)."""
    try:
        return auth_gate.sign_in_password(req.email, req.password, create=req.create, use=req.use, note=req.note, country=req.country)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/accept-terms")
def auth_accept_terms():
    """Accept the current Terms and Conditions and Privacy Policy (after they changed)."""
    try:
        return auth_gate.accept_current_terms()
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/purpose")
def auth_purpose(req: AuthPurposeRequest):
    """Save the user's reason for using Parallax3D (shown to the admin)."""
    try:
        return auth_gate.submit_purpose(req.purpose, use=req.use, country=req.country)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/signup/send-code")
def auth_signup_send_code(req: AuthSignupCodeRequest):
    try:
        return auth_gate.signup_send_code(req.email)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/signup/verify-code")
def auth_signup_verify_code(req: AuthSignupVerifyRequest):
    try:
        return auth_gate.signup_verify_code(req.email, req.code)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/signup/finish")
def auth_signup_finish(req: AuthSignupFinishRequest):
    try:
        return auth_gate.signup_finish(req.password, req.full_name, req.country, req.use,
                                       organization=req.organization, phone=req.phone, note=req.note,
                                       accept_terms=req.accept_terms, terms_version=req.terms_version,
                                       privacy_version=req.privacy_version)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/signout")
def auth_signout():
    return auth_gate.sign_out()


@app.get("/api/auth/admin/users")
def auth_admin_users():
    """Admin tab: all users + the pending count. The database refuses anyone who is not an admin."""
    try:
        return auth_gate.admin_list()
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/admin/set")
def auth_admin_set(req: AuthAdminSetRequest):
    try:
        return auth_gate.admin_set_user(req.user_id, req.status, req.role, req.images)
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.post("/api/auth/admin/free-device")
def auth_admin_free_device(req: AuthAdminFreeDeviceRequest):
    try:
        auth_gate.admin_free_device(req.device_id)
        return {"ok": True}
    except AuthFlowError as exc:
        raise HTTPException(400, exc.message)


@app.get("/api/update/status")
def update_status():
    """Installed version vs latest available, and whether the 7-day
    mandatory update grace period has expired for this machine."""
    return get_update_status()


@app.post("/api/update/recheck")
def update_recheck():
    """Force a fresh check against the update manifest, bypassing the cache."""
    return force_recheck()


@app.get("/api/general-engine/state")
def general_engine_state(refresh: bool = False):
    """Return the persisted global engine mode resolved for this machine."""
    with _lock:
        running = bool(_running_jobs())
    return {"ok": True, **get_engine_state(refresh=refresh), "processing_running": running}


@app.post("/api/general-engine/mode")
def general_engine_mode(req: EngineModeRequest):
    """Persist the global engine preference used by future processing launches."""
    state = set_engine_mode(req.mode, reason="ui_selected")
    with _lock:
        live = _running_jobs()
        running = bool(live)
        for job in live:
            job.add(
                "[GENERAL_ENGINE] Engine mode changed to "
                f"{state['requested_mode']} while processing is running; "
                "current native subprocess keeps its launch engine until the next safe stage/run."
            )
    return {"ok": True, **state, "processing_running": running}


@app.get("/api/system/metrics")
def metrics():
    return system_metrics()


@app.post("/api/system/open-folder")
def system_open_folder(req: OpenFolderRequest):
    try:
        return projects_mod.open_folder(req.path)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/general-engine/pointcloud/filter")
def general_engine_pointcloud_filter(req: PointCloudFilterRequest):
    """Filter/transform a PLY point cloud with OpenCL when available, CPU otherwise."""
    try:
        result = filter_ply(
            PointCloudFilterOptions(
                input_path=req.input_path.strip(),
                output_path=req.output_path.strip(),
                z_min=req.z_min,
                z_max=req.z_max,
                stride=req.stride,
                scale=req.scale,
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.post("/api/general-engine/pointcloud/downsample")
def general_engine_pointcloud_downsample(req: PointCloudDownsampleRequest):
    """Voxel-downsample a PLY point cloud (e.g. for faster 3D preview loading)."""
    try:
        result = downsample_ply(
            PointCloudDownsampleOptions(
                input_path=req.input_path.strip(),
                output_path=req.output_path.strip(),
                voxel_size=req.voxel_size,
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.post("/api/general-engine/pointcloud/stats")
def general_engine_pointcloud_stats(req: PointCloudStatsRequest):
    """Compute bounding box / centroid / RMS spread diagnostics for a PLY point cloud."""
    try:
        result = compute_stats(
            PointCloudStatsOptions(
                input_path=req.input_path.strip(),
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.post("/api/general-engine/pointcloud/normals")
def general_engine_pointcloud_normals(req: PointCloudNormalsRequest):
    """Estimate per-point normals for 3D preview shading (visualization only)."""
    try:
        result = estimate_normals(
            PointCloudNormalsOptions(
                input_path=req.input_path.strip(),
                output_path=req.output_path.strip(),
                radius=req.radius,
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.post("/api/general-engine/image/thumbnail")
def general_engine_image_thumbnail(req: ImageThumbnailRequest):
    """Generate a downscaled preview image (does not touch SfM input images)."""
    try:
        result = make_thumbnail(
            ImageThumbnailOptions(
                input_path=req.input_path.strip(),
                output_path=req.output_path.strip(),
                max_size=req.max_size,
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.post("/api/general-engine/image/color-balance")
def general_engine_image_color_balance(req: ColorBalanceRequest):
    """Apply a per-channel gain/offset color correction to one image."""
    try:
        gain = tuple(req.gain) if len(req.gain) == 3 else (1.0, 1.0, 1.0)
        offset = tuple(req.offset) if len(req.offset) == 3 else (0.0, 0.0, 0.0)
        result = apply_color_balance(
            ColorBalanceOptions(
                input_path=req.input_path.strip(),
                output_path=req.output_path.strip(),
                gain=gain,
                offset=offset,
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.post("/api/general-engine/raster/merge")
def general_engine_raster_merge(req: RasterMergeRequest):
    """Blend two aligned raster tiles (.npy arrays) by per-pixel weight."""
    try:
        result = merge_tiles_files(
            RasterMergeFileOptions(
                tile_a_path=req.tile_a_path.strip(),
                weight_a_path=req.weight_a_path.strip(),
                tile_b_path=req.tile_b_path.strip(),
                weight_b_path=req.weight_b_path.strip(),
                output_path=req.output_path.strip(),
                prefer_gpu=req.prefer_gpu,
            )
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result.to_dict()


@app.get("/api/branding/logo")
def logo():
    if not os.path.isfile(LOGO_PATH):
        raise HTTPException(404, "Logo not found")
    return FileResponse(LOGO_PATH, media_type="image/png")


@app.get("/api/local/ply")
def local_ply(path: str):
    target = os.path.abspath(path)
    if not target.lower().endswith(".ply"):
        raise HTTPException(400, "Only .ply files can be opened here")
    if not os.path.isfile(target):
        raise HTTPException(404, "PLY file not found")
    return FileResponse(target, media_type="application/octet-stream")


@app.post("/api/validate")
def validate(req: ValidateRequest):
    err = validate_dataset(req.project_path.strip(), req.dataset_name.strip())
    if err:
        return {"ok": False, "message": err, "image_count": 0, "images_path": None}
    images = images_dir(req.project_path.strip(), req.dataset_name.strip())
    return {
        "ok": True,
        "message": f"Ready — {count_images(req.project_path.strip(), req.dataset_name.strip())} file(s)",
        "image_count": count_images(req.project_path.strip(), req.dataset_name.strip()),
        "images_path": images,
    }


@app.post("/api/projects/create")
def projects_create(req: CreateProjectRequest):
    try:
        return projects_mod.create_project(req.parent_path, req.project_name)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/preview")
def projects_preview(req: ProjectPreviewRequest):
    try:
        return projects_mod.preview_project(req.parent_path, req.project_name)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/open")
def projects_open(req: DatasetRequest):
    try:
        return projects_mod.open_project(req.project_path.strip(), req.dataset_name.strip())
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/delete")
def projects_delete(req: DatasetRequest):
    try:
        return projects_mod.delete_project(req.project_path.strip(), req.dataset_name.strip())
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/projects/recent")
def projects_recent():
    return projects_mod.recent_projects()


@app.post("/api/projects/import-images")
def projects_import_images(req: ImportImagesRequest):
    try:
        return projects_mod.import_images(
            req.project_path.strip(),
            req.dataset_name.strip(),
            req.source_folder.strip() if req.source_folder else None,
            [p.strip() for p in req.source_files if p and p.strip()],
            scan_id=req.scan_id,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/exclude-images")
def projects_exclude_images(req: ExcludeImagesRequest):
    try:
        return projects_mod.exclude_images(req.project_path.strip(), req.dataset_name.strip(), req.items)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/restore-excluded-images")
def projects_restore_excluded_images(req: RestoreExcludedImagesRequest):
    try:
        return projects_mod.restore_excluded_images(req.project_path.strip(), req.dataset_name.strip(), req.names)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/remove-images")
def projects_remove_images(req: RemoveImagesRequest):
    try:
        return projects_mod.remove_images(
            req.project_path.strip(),
            req.dataset_name.strip(),
            [p.strip() for p in req.paths if p and p.strip()],
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/projects/image-file")
def projects_image_file(project_path: str, dataset_name: str, path: str, thumb: int = 0):
    root_images = os.path.abspath(images_dir(project_path.strip(), dataset_name.strip()))
    # a path from before Images/ was renamed to All_Geotagged_Images/ -> the same photo now
    target = os.path.abspath(project_images_mod.remap(os.path.dirname(root_images), path.strip()))
    try:
        common = os.path.commonpath([root_images, target])
    except ValueError:
        common = ""
    if common != root_images or not os.path.isfile(target):
        raise HTTPException(404, "Image not found")
    if thumb:
        try:
            from PIL import Image, ImageOps

            root = products_mod.dataset_root(project_path.strip(), dataset_name.strip())
            thumb_dir = _layout_paths.path(root, "parallax3d_preview", "image_thumbs")
            os.makedirs(thumb_dir, exist_ok=True)
            stamp = f"{target}|{os.path.getmtime(target)}|{os.path.getsize(target)}".encode("utf-8", errors="ignore")
            thumb_path = os.path.join(thumb_dir, f"{hashlib.sha1(stamp).hexdigest()}.jpg")
            if not os.path.isfile(thumb_path):
                with Image.open(target) as img:
                    img = ImageOps.exif_transpose(img)
                    img.thumbnail((420, 315), Image.Resampling.LANCZOS)
                    if img.mode not in ("RGB", "L"):
                        img = img.convert("RGB")
                    img.save(thumb_path, "JPEG", quality=78, optimize=True)
            return FileResponse(thumb_path, media_type="image/jpeg")
        except Exception:
            pass
    return FileResponse(target)


def _project_image_target(project_path: str, dataset_name: str, path: str) -> str:
    root_images = os.path.abspath(images_dir(project_path.strip(), dataset_name.strip()))
    # a path from before Images/ was renamed to All_Geotagged_Images/ -> the same photo now
    target = os.path.abspath(project_images_mod.remap(os.path.dirname(root_images), path.strip()))
    try:
        common = os.path.commonpath([root_images, target])
    except ValueError:
        common = ""
    if common != root_images or not os.path.isfile(target):
        raise HTTPException(404, "Image not found")
    return target


@app.get("/api/projects/image-info")
def projects_image_info(project_path: str, dataset_name: str, path: str):
    """Real pixel size of a source photo (EXIF orientation applied) -- the
    coordinate system GCP marks are stored in."""
    target = _project_image_target(project_path, dataset_name, path)
    try:
        return image_crop_mod.image_info(target)
    except Exception as exc:
        raise HTTPException(400, f"Cannot read image: {exc}") from exc


@app.get("/api/projects/image-crop")
def projects_image_crop(
    project_path: str,
    dataset_name: str,
    path: str,
    cx: float,
    cy: float,
    window: float = 800.0,
    out: int = 560,
):
    """Zoomed square view of a source photo around (cx, cy) for GCP marking."""
    target = _project_image_target(project_path, dataset_name, path)
    try:
        data = image_crop_mod.crop_jpeg(target, cx, cy, window, out)
    except Exception as exc:
        raise HTTPException(400, f"Cannot crop image: {exc}") from exc
    return Response(content=data, media_type="image/jpeg", headers={"Cache-Control": "private, max-age=300"})


@app.get("/api/tiles/{style}/{z}/{x}/{y}")
def map_tile(style: str, z: int, x: int, y: int):
    """Serves one map tile for the flight-path map (OpenStreetMap street / Esri
    satellite), transparently caching it to disk on first fetch so the same tile
    is served instantly on every later request.
    """
    try:
        data, content_type, _ = tiles_mod.get_tile(style, z, x, y)
    except ValueError as exc:
        raise HTTPException(404, str(exc)) from exc
    except tiles_mod.TileFetchError as exc:
        print(f"[tile] {exc}")
        raise HTTPException(502, str(exc)) from exc
    return Response(content=data, media_type=content_type, headers={"Cache-Control": "public, max-age=2592000"})


@app.post("/api/project/run-summary")
def project_run_summary(req: DatasetRequest):
    """What an already-finished project can report about its own run.

    Processing time, completion date, status, mesh size and the ground /
    non-ground split all live in the project's output files. The Results panel
    used to read them from the live session instead, so reopening a finished
    project showed "Unavailable" for values that were sitting on disk.
    """
    try:
        return run_summary_mod.run_summary(
            req.project_path.strip(), req.dataset_name.strip()
        )
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/project/report-data")
def project_report_data(req: DatasetRequest):
    """Numbers for the in-app Quality report, read from the run's own files."""
    import api.report_data as report_data_mod
    try:
        return report_data_mod.report_data(req.project_path.strip(), req.dataset_name.strip())
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/project/timing")
def project_timing(req: DatasetRequest):
    """Per-stage processing times measured on this machine for this project.

    Used to estimate how long a run will take. Returns runs=0 when nothing has
    been measured yet, so the UI can say so instead of showing a made-up number.
    """
    try:
        return timing_mod.stage_time_history(req.project_path.strip(), req.dataset_name.strip())
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/projects/gcps")
def projects_gcps(req: DatasetRequest):
    try:
        return gcps_mod.list_project_gcps(req.project_path.strip(), req.dataset_name.strip())
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/gcps/save")
def projects_gcps_save(req: GcpSaveRequest):
    try:
        return gcps_mod.save_project_gcp(req.project_path.strip(), req.dataset_name.strip(), req.gcp)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/gcps/meter")
def projects_gcps_meter(req: GcpMeterRequest):
    """Mark-quality meter for one GCP (gcp_meter/meter.py): do the user's
    clicks agree, and how many more photos to click. Reads only."""
    try:
        from gcp_meter import mark_meter

        return mark_meter(req.project_path.strip(), req.dataset_name.strip(), req.label,
                          req.observations, req.target_accuracy_m)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


from api.schemas import GcpLocateRequest  # noqa: E402


@app.post("/api/projects/gcps/locate")
def projects_gcps_locate(req: GcpLocateRequest):
    """Photos (and the pixel in each) that see a point picked in the point cloud.
    Reads only; used to mark a GCP directly in the 3D view."""
    try:
        return gcps_mod.locate_point_in_photos(req.project_path.strip(), req.dataset_name.strip(), req.point, req.limit)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/gcps/delete")
def projects_gcps_delete(req: GcpDeleteRequest):
    try:
        return gcps_mod.delete_project_gcp(req.project_path.strip(), req.dataset_name.strip(), req.label)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/projects/gcps/import")
def projects_gcps_import(req: GcpImportRequest):
    try:
        return gcps_mod.import_gcp_file(
            req.project_path.strip(),
            req.dataset_name.strip(),
            req.file_path.strip(),
            image_height_datum=(req.image_height_datum or "").strip() or None,
            geoid_model=(req.geoid_model or "").strip() or None,
        )
    except gcps_mod.GcpImportError as exc:
        raise HTTPException(400, str(exc)) from exc
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


def _height_datum_response(root: str, setting: Dict[str, Any]) -> Dict[str, Any]:
    from opendm import height_datum as height_datum_mod

    result = dict(setting)
    result["warnings"] = height_datum_mod.gcp_consistency_warnings(root, setting)
    return result


@app.post("/api/projects/height-datum/get")
def projects_height_datum_get(req: HeightDatumGetRequest):
    """The project's photo height system (Ellipsoidal / Orthometric + geoid model)."""
    from opendm import height_datum as height_datum_mod

    root = gcps_mod.dataset_root(req.project_path.strip(), req.dataset_name.strip())
    return _height_datum_response(root, height_datum_mod.read(root))


@app.post("/api/projects/height-datum")
def projects_height_datum_save(req: HeightDatumSaveRequest):
    """Save the project's photo height system. Warns when GCPs already imported
    for another system need to be imported again."""
    from opendm import height_datum as height_datum_mod

    root = gcps_mod.dataset_root(req.project_path.strip(), req.dataset_name.strip())
    if not os.path.isdir(root):
        raise HTTPException(400, "Project dataset folder not found: %s" % root)
    try:
        setting = height_datum_mod.write(root, req.photo_height_datum, req.geoid_model)
    except height_datum_mod.HeightDatumError as exc:
        raise HTTPException(400, str(exc)) from exc
    print("[height-datum] %s -> %s" % (root, setting["description"]))
    return _height_datum_response(root, setting)


@app.post("/api/projects/image-coordinates")
def projects_image_coordinates(req: ImageCoordinatesRequest):
    """WGS 84 position, automatic / chosen UTM zone and altitude evidence of the
    project's photos (Images screen coordinate card)."""
    from geotag import coordinate_info as coord_mod
    from geotag.service import list_image_paths

    pp, dn = req.project_path.strip(), req.dataset_name.strip()
    root = gcps_mod.dataset_root(pp, dn)
    folder = project_images_mod.fresh((req.images_path or "").strip()) or images_dir(pp, dn)
    paths = list_image_paths([folder]) if folder and os.path.isdir(folder) else []
    return coord_mod.image_coordinate_info(root, paths, allow_online_dem=bool(req.allow_online_dem))


@app.post("/api/projects/crs")
def projects_crs_save(req: ProjectCrsSaveRequest):
    """Fix the project's map coordinate system to a WGS 84 / UTM zone (None = automatic,
    the zone of the photos' mean position). The native engine reads it on the next run;
    a project already processed in another zone is then processed again."""
    from geotag import coordinate_info as coord_mod

    pp, dn = req.project_path.strip(), req.dataset_name.strip()
    root = gcps_mod.dataset_root(pp, dn)
    if not os.path.isdir(root):
        raise HTTPException(400, "Project dataset folder not found: %s" % root)
    try:
        selected = coord_mod.write_crs(root, req.epsg)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    print("[project-crs] %s -> %s" % (root, ("EPSG:%s" % selected["epsg"]) if selected else "automatic"))
    return {"ok": True, "selected": selected}


@app.post("/api/projects/session/get")
def projects_session_get(req: ProjectSessionGetRequest):
    """What the user set up for this project (Geotagging inputs, camera
    offset, last processing run), so reopening it shows the same screens."""
    import api.project_session as session_mod

    root = gcps_mod.dataset_root(req.project_path.strip(), req.dataset_name.strip())
    return session_mod.read(root)


@app.post("/api/projects/session")
def projects_session_save(req: ProjectSessionSaveRequest):
    """Merge the given sections into the project's saved session."""
    import api.project_session as session_mod

    root = gcps_mod.dataset_root(req.project_path.strip(), req.dataset_name.strip())
    try:
        return session_mod.write(root, req.session or {})
    except (FileNotFoundError, ValueError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/jobs")
def jobs():
    """Every processing run this app knows: running ones first, then finished ones (newest first)."""
    with _lock:
        items = sorted(_jobs.values(), key=lambda j: (not j.runner.running, -j.started))
        return {"ok": True, "max_parallel": MAX_PARALLEL_RUNS, "running": sum(1 for j in items if j.runner.running),
                "jobs": [j.info() for j in items]}


@app.get("/api/status")
def status(project_path: Optional[str] = None, dataset_name: Optional[str] = None):
    with _lock:
        job = _pick_job(project_path, dataset_name)
        running_count = len(_running_jobs())
        if job is None:
            return {"status": "idle", "running": False, "exit_code": None, "log_count": 0,
                    "running_count": running_count, "max_parallel": MAX_PARALLEL_RUNS}
        return {
            "status": job.status,
            "running": job.runner.running,
            "exit_code": job.exit_code,
            "log_count": job.log_seq,
            "running_count": running_count,
            "max_parallel": MAX_PARALLEL_RUNS,
        }


@app.get("/api/logs")
def logs(since: int = 0, project_path: Optional[str] = None, dataset_name: Optional[str] = None):
    with _lock:
        job = _pick_job(project_path, dataset_name)
        if job is None:
            return {"lines": [], "next": 0, "status": "idle"}
        start = max(0, since)
        total = job.log_seq
        kept = list(job.logs)
        first_abs = total - len(kept)   # absolute number of the first line still kept
        out: List[dict] = []
        for i, line in enumerate(kept):
            abs_i = first_abs + i
            if abs_i >= start:
                out.append({"seq": abs_i, "line": line})
        return {"lines": out, "next": total, "status": job.status}


@app.post("/api/start")
def start(req: StartRequest):
    engine_err = check_engine_ready()
    if engine_err:
        raise HTTPException(400, engine_err)

    err = validate_dataset(req.project_path.strip(), req.dataset_name.strip())
    if err:
        raise HTTPException(400, err)

    # Account gate: signed in + approved + this PC allowed. Asks the server fresh, so a
    # revoke stops NEW runs right away (offline grace still applies if there is no internet).
    _auth_ok, _auth_code, _auth_msg = auth_gate.require_access_for_run()
    if not _auth_ok:
        raise HTTPException(_auth_code, _auth_msg)

    _image_count = count_images(req.project_path.strip(), req.dataset_name.strip())
    _allowed, _license_reason = check_can_process(
        _image_count, req.project_path.strip(), req.dataset_name.strip()
    )
    if not _allowed:
        raise HTTPException(403, _license_reason)

    _update_status = get_update_status()
    if _update_status.get("must_update"):
        raise HTTPException(
            426,
            "A required Parallax3D update is available "
            f"(v{_update_status.get('latest_version')}). "
            "Please update before starting a new run.",
        )

    key = _job_key(req.project_path, req.dataset_name)
    with _lock:
        old = _jobs.get(key)
        if old is not None and old.runner.running:
            raise HTTPException(409, "This project is already processing. Stop it first or wait until it finishes.")
        others = _running_jobs()
        if len(others) >= MAX_PARALLEL_RUNS:
            raise HTTPException(
                409,
                "%d runs are already processing (the most at the same time). Wait until one finishes."
                % len(others),
            )
        job = _Job(req.project_path.strip(), req.dataset_name.strip())
        _jobs[key] = job
        together = len(others) + 1

    opts = ProcessOptions(
        project_path=req.project_path.strip(),
        dataset_name=req.dataset_name.strip(),
        dsm=req.dsm,
        dtm=req.dtm,
        fast_orthophoto=req.fast_orthophoto,
        skip_orthophoto=req.skip_orthophoto,
        skip_contours=req.skip_contours,
        orthophoto_resolution=req.orthophoto_resolution,
        pc_quality=req.pc_quality,
        compute_mode=req.compute_mode,
        processing_options=req.processing_options,
    )
    share_line = None
    if together > 1:
        # Runs at the same time share the PC equally: CPU threads and RAM are divided by the number of
        # runs going when this one starts (a run already going keeps what it started with).
        from pipelines._legacy_launcher import recommended_max_concurrency

        threads = max(2, recommended_max_concurrency() // together)
        opts.extra_args = list(opts.extra_args or []) + ["--max-concurrency", str(threads)]
        ram_note = ""
        try:
            import psutil

            ram_share = round(psutil.virtual_memory().total / (1024 ** 3) * 0.85 / together, 1)
            setattr(opts, "ram_share_gb", ram_share)
            ram_note = " and up to %.1f GB RAM" % ram_share
        except Exception:  # noqa: BLE001
            pass
        share_line = ("Running together with %d other run(s): this run uses %d CPU threads%s."
                      % (together - 1, threads, ram_note))
    selection_line = None
    if req.outputs is not None:
        from pipelines._legacy_launcher import OUTPUT_KEYS, OUTPUT_LABELS, apply_output_selection

        chosen = apply_output_selection(opts, req.outputs)
        picked = [OUTPUT_LABELS[k] for k in OUTPUT_KEYS if chosen[k]]
        added = [OUTPUT_LABELS[k] for k in OUTPUT_KEYS if chosen[k] and not req.outputs.get(k)]
        selection_line = "Outputs selected: " + (", ".join(picked) if picked else "none (sparse reconstruction only)")
        if added:
            selection_line += " (added because other outputs need them: " + ", ".join(added) + ")"

    # 4. Log console/Log.txt: this run's console, written as it runs (opendm/output_layout.py)
    try:
        from opendm import output_layout as _layout_mod

        live_log = _layout_mod.LiveLog(os.path.join(opts.project_path, opts.dataset_name))
    except Exception:  # noqa: BLE001 - logging must never block a run
        live_log = None

    def on_line(line: str):
        with _lock:
            job.add(line)
            if live_log is not None:
                live_log.write(line)

    def on_done(code: int):
        final = "Parallax3D finished successfully." if code == 0 else f"Parallax3D exited with code {code}."
        # Step folders (1. Initial processing / 2. Dense cloud & mesh / 3. DSM & orthomosaic,
        # hard links, opendm/output_layout.py) and the whole console log in 4. Log console.
        extra: List[str] = []
        try:
            from opendm import output_layout

            root = os.path.join(opts.project_path, opts.dataset_name)
            if code == 0:
                output_layout.organize(root, log=extra.append)
            with _lock:
                lines = list(job.logs) + extra + [final]
            saved = output_layout.save_log(root, lines, "finished" if code == 0 else "failed")
            if saved:
                extra.append("Processing log saved: %s" % saved)
        except Exception as exc:  # noqa: BLE001 - never turn a finished run into a failure
            extra.append("Output folders / log not saved: %s" % exc)
        with _lock:
            for line in extra:
                job.add(line)
            job.exit_code = code
            job.status = "finished" if code == 0 else "failed"
            job.ended = time.time()
            job.add(final)
            if live_log is not None:
                for line in extra + [final]:
                    live_log.write(line)
                live_log.close()

    try:
        with _lock:
            for line in ["Starting Parallax3D…"] + [l for l in (selection_line, share_line) if l]:
                job.add(line)
                if live_log is not None:
                    live_log.write(line)
        job.runner.start(opts, on_line=on_line, on_done=on_done)
        record_process_run(req.project_path.strip(), req.dataset_name.strip())
    except Exception as exc:
        with _lock:
            job.status = "failed"
            job.ended = time.time()
            job.add("Could not start: %s" % exc)
            if live_log is not None:
                live_log.write("Could not start: %s" % exc)
                live_log.close()
        raise HTTPException(500, str(exc)) from exc

    return {"ok": True, "status": "running", "running_count": together}


@app.post("/api/stop")
def stop(project_path: Optional[str] = None, dataset_name: Optional[str] = None):
    with _lock:
        job = _pick_job(project_path, dataset_name)
        if job is None or not job.runner.running:
            return {"ok": True, "status": job.status if job else "idle"}
        job.status = "stopping"
        job.add("Stopping…")
    job.runner.stop()
    return {"ok": True, "status": "stopping"}


@app.get("/api/project/scan-progress")
def scan_progress(scan_id: str):
    st = geotag_mod.scan_progress(scan_id)
    if not st:
        return {"ok": True, "known": False}
    return {"ok": True, "known": True, **{k: v for k, v in st.items() if k != "started"}}


@app.post("/api/project/scan-cancel")
def scan_cancel(scan_id: str):
    geotag_mod.cancel_scan(scan_id)
    return {"ok": True}


@app.post("/api/project/scan-images")
def scan_images(req: ScanImagesRequest):
    # paths a screen kept from before Images/ became All_Geotagged_Images/ -> where they are now
    paths = [project_images_mod.fresh(p) for p in (req.paths or [])]
    if req.folder:
        paths.append(project_images_mod.fresh(req.folder.strip()))
    if not paths:
        raise HTTPException(400, "Provide an images folder or file paths")
    try:
        images = geotag_mod.scan_images(paths, include_sharpness=req.include_sharpness, scan_id=req.scan_id)
    except geotag_mod.ScanCancelled:
        raise HTTPException(409, "Reading photos was cancelled")
    folder = project_images_mod.fresh(req.folder.strip()) if req.folder else None
    if not folder and images:
        folder = os.path.dirname(images[0].path)
    if req.project_root:
        images = _project_view_of_scan(req.project_root.strip(), folder, images)
    sidecars = geotag_mod.find_sidecar_files(folder) if folder else {"ubx": None, "clicks_csv": None}
    geotagged = sum(1 for im in images if im.has_gps)
    return {
        "ok": True,
        "images": [
            {
                "path": im.path,
                "name": im.name,
                "has_gps": im.has_gps,
                "datetime": im.datetime_utc.isoformat(sep=" ") if im.datetime_utc else None,
                "lat": im.lat,
                "lon": im.lon,
                "alt": im.alt,
                "error": im.error,
                "file_size": im.file_size,
                "width": im.width,
                "height": im.height,
                "make": im.make,
                "camera": im.camera,
                "focal_length": im.focal_length,
                "sharpness_score": im.sharpness_score,
                "sharpness_status": im.sharpness_status,
            }
            for im in images
        ],
        "count": len(images),
        "geotagged_count": geotagged,
        "all_geotagged": len(images) > 0 and geotagged == len(images),
        "images_folder": folder,
        "sidecars": sidecars,
    }


def _project_view_of_scan(root: str, folder: Optional[str], images: list) -> list:
    """Photos that stay in the user's own folder (geotagging without copying, Dec 2026) keep their
    EXIF untouched: their positions are in the project's geo.txt, and the folder can hold photos the
    project left out. Show the project's photos only, with the geo.txt positions."""
    try:
        src, kept = project_images_mod.source(root)
        if src and folder and kept is not None and \
                os.path.normcase(os.path.abspath(src)) == os.path.normcase(os.path.abspath(folder)):
            images = [im for im in images if im.name in kept]
        geo = {}
        with open(os.path.join(root, "geo.txt"), "r", encoding="utf-8", errors="replace") as fh:
            lines = [ln.split() for ln in fh.read().splitlines() if ln.strip()]
        if lines and lines[0][0].upper() == "EPSG:4326":      # name lon lat [alt ...]
            for parts in lines[1:]:
                try:
                    geo[parts[0]] = (float(parts[2]), float(parts[1]), float(parts[3]) if len(parts) > 3 else None)
                except (IndexError, ValueError):
                    continue
        for im in images:
            hit = geo.get(im.name)
            if hit:
                im.lat, im.lon = hit[0], hit[1]
                if hit[2] is not None:
                    im.alt = hit[2]
                im.has_gps = True
    except OSError:
        pass
    return images


@app.post("/api/project/geotag/preview")
def geotag_preview(req: GeotagPreviewRequest):
    paths = [project_images_mod.fresh(p) for p in (req.image_paths or [])]
    if req.images_folder:
        paths.append(project_images_mod.fresh(req.images_folder.strip()))
    if not paths:
        raise HTTPException(400, "Provide image paths or images_folder")

    clicks_paths = [p.strip() for p in (req.clicks_csv_paths or []) if p and p.strip()]
    if req.clicks_csv_path and req.clicks_csv_path.strip():
        if req.clicks_csv_path.strip() not in clicks_paths:
            clicks_paths.insert(0, req.clicks_csv_path.strip())
    if not clicks_paths:
        raise HTTPException(400, "Provide clicks.csv path(s)")

    ubx_paths = [p.strip() for p in (req.ubx_paths or []) if p and p.strip()]
    if req.ubx_path and req.ubx_path.strip() and req.ubx_path.strip() not in ubx_paths:
        ubx_paths.insert(0, req.ubx_path.strip())

    pos_paths = [p.strip() for p in (req.pos_paths or []) if p and p.strip()]
    if req.pos_path and req.pos_path.strip() and req.pos_path.strip() not in pos_paths:
        pos_paths.insert(0, req.pos_path.strip())

    ppk_info = None
    if req.auto_ppk:
        gps_folder = (req.gps_folder or "").strip()
        if not gps_folder:
            # Infer from first clicks or ubx
            seed = clicks_paths[0] if clicks_paths else (ubx_paths[0] if ubx_paths else "")
            gps_folder = os.path.dirname(seed) if seed else ""
        base_obs = (req.base_obs or "").strip()
        if not gps_folder or not base_obs:
            raise HTTPException(
                400,
                "auto_ppk requires gps_folder (or clicks/ubx) and base_obs — same as multi-log.",
            )
        try:
            ppk_info = gnss_mod.ensure_ppk_for_gps_folder(
                gps_folder,
                base_obs=base_obs,
                base_lat=req.base_lat,
                base_lon=req.base_lon,
                base_alt=req.base_alt,
            )
            for p in ppk_info.get("pos_files") or []:
                if p not in pos_paths:
                    pos_paths.append(p)
            for u in ppk_info.get("ubx_files") or []:
                if u not in ubx_paths:
                    ubx_paths.append(u)
            # Also pick up all clicks under gps folder
            from gnss.discover import find_clicks_csv

            for c in find_clicks_csv(gps_folder):
                if c not in clicks_paths:
                    clicks_paths.append(c)
        except Exception as exc:
            raise HTTPException(400, f"Auto-PPK failed: {exc}") from exc

    for c in clicks_paths:
        if not os.path.isfile(c):
            raise HTTPException(400, f"Clicks CSV not found: {c}")

    try:
        result = geotag_mod.preview_geotag(
            paths,
            ubx_paths[0] if ubx_paths else "",
            clicks_paths[0],
            time_offset_sec=req.time_offset_sec,
            max_delta_sec=req.max_delta_sec,
            pos_path=pos_paths[0] if pos_paths else None,
            clicks_csv_paths=clicks_paths,
            pos_paths=pos_paths,
            ubx_paths=ubx_paths,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    out = {"ok": True, **result}
    if ppk_info:
        out["auto_ppk"] = ppk_info
    return out


def _save_photo_height_source(time_alignment: Optional[Dict[str, Any]], dataset_dir: str, result: Dict[str, Any]) -> None:
    """Record which height system the altitudes just written are in, so the
    pipeline can bring them into the project's height system
    (opendm/photo_heights.py): a PPK .pos states it in its header (RTKLIB:
    WGS84 ellipsoidal, or 'geodetic' = EGM96); a raw u-blox log gives hMSL."""
    if not dataset_dir or not result.get("geo_txt") or not os.path.isdir(dataset_dir):
        return
    try:
        from opendm import photo_heights as photo_heights_mod

        files = [str((f or {}).get("path") or "") for f in ((time_alignment or {}).get("position_files") or [])]
        found = None
        for path in files:
            if path.lower().endswith(".pos") and os.path.isfile(path):
                found = photo_heights_mod._pos_header_system(path)
                if found:
                    break
        if found is None and any(path.lower().endswith(".ubx") for path in files):
            found = {"system": "orthometric", "geoid_model": "EGM96",
                     "source": "u-blox NAV-PVT height above mean sea level"}
        if found is None and any(path.lower().endswith(".pos") for path in files):
            found = {"system": "ellipsoidal", "geoid_model": None, "source": "PPK trajectory, WGS84 ellipsoidal"}
        if found:
            photo_heights_mod.write_source(dataset_dir, found["system"], found.get("geoid_model"), found["source"])
            print("[geotag] photo heights recorded as %s (%s)" % (found["system"], found["source"]))
    except Exception as exc:
        print("[geotag] photo height system not recorded: %s" % exc)


@app.post("/api/project/geotag/apply")
def geotag_apply(req: GeotagApplyRequest):
    if not req.matches:
        raise HTTPException(400, "No matches to apply")
    payload = [m.model_dump() for m in req.matches]
    for item in payload:  # a geotag run after the folder was renamed: same photos, new folder
        if item.get("path"):
            item["path"] = project_images_mod.fresh(item["path"])
    try:
        if req.copy_tagged:
            out = (req.output_dataset_dir or "").strip()
            if not out:
                raise HTTPException(400, "output_dataset_dir is required when copy_tagged=true")
            # Account limit: only the first photos that fit are written into the project.
            _limit, _tier = projects_mod._account_import_limit()
            _cut = 0
            if _limit is not None and len(payload) > _limit:
                _cut = len(payload) - _limit
                payload = payload[:_limit]
            result = geotag_mod.export_tagged_dataset(
                payload,
                output_dataset_dir=out,
                write_geotxt=req.write_geotxt,
                allow_unverified=req.allow_unverified,
            )
            if _cut:
                result["limit"] = {"max": _limit, "tier": _tier, "skipped": _cut,
                                   "message": projects_mod._limit_message(_limit, _tier, _limit, _cut)}
        else:
            result = geotag_mod.apply_geotags(
                payload,
                dataset_dir=req.dataset_dir,
                write_geotxt=req.write_geotxt,
                allow_unverified=req.allow_unverified,
            )
    except HTTPException:
        raise
    except geotag_mod.GeotagVerificationError as exc:
        # A failed pairing check is a problem with the inputs, not a server
        # fault -- report it as such so the message reaches the user instead of
        # surfacing as a crash.
        raise HTTPException(400, str(exc)) from exc
    except ValueError as exc:  # e.g. raw photos outside the project: never changed in place
        raise HTTPException(400, str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc
    if not req.copy_tagged and (req.dataset_dir or "").strip() and result.get("written") and not result.get("errors"):
        # Geotagged in place: the project's photo folder becomes All_Geotagged_Images/ (renamed, no copy).
        ds = (req.dataset_dir or "").strip()
        new_dir, why = project_images_mod.promote_geotagged(ds)
        if new_dir and not why:
            result["paths"] = [project_images_mod.remap(ds, p) for p in (result.get("paths") or [])]
            result["images_dir"] = new_dir
            print("[geotag] photo folder is now %s" % new_dir)
        elif why:
            result["images_folder_note"] = "Photos stay in %s (%s)" % (new_dir, why)
            print("[geotag] photo folder not renamed: %s" % why)
    _save_photo_height_source(
        req.time_alignment,
        (req.output_dataset_dir or "").strip() if req.copy_tagged else (req.dataset_dir or "").strip(),
        result,
    )
    saved = _save_geotag_time_alignment(
        req.time_alignment,
        (req.output_dataset_dir or "").strip() if req.copy_tagged else (req.dataset_dir or "").strip(),
    )
    if saved:
        result["time_alignment_file"] = saved
    return {"ok": True, **result}


def _save_geotag_time_alignment(alignment: Optional[Dict[str, Any]], dataset_dir: str) -> Optional[str]:
    """Keep the geotag preview's clock decisions (time systems, leap seconds,
    measured click-to-event offset) next to the project as
    parallax3d_preview/geotag_time_alignment.json."""
    if not alignment or not dataset_dir or not os.path.isdir(dataset_dir):
        return None
    try:
        import json

        folder = _lp.find(dataset_dir, "parallax3d_preview")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, "geotag_time_alignment.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(alignment, handle, indent=2, default=str)
        return path
    except Exception as exc:  # noqa: BLE001 -- never fail a finished geotag over its log
        print("[geotag] could not save time alignment: %s" % exc)
        return None


@app.get("/api/gnss/status")
def gnss_status():
    try:
        from gnss.rtklib import rtklib_status

        return {"ok": True, **rtklib_status()}
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/gnss/discover")
def gnss_discover(req: GnssDiscoverRequest):
    root = req.root.strip()
    if not root or not os.path.isdir(root):
        raise HTTPException(400, f"Folder not found: {root}")
    try:
        return {"ok": True, **gnss_mod.discover_project_files(root)}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/static/run")
def gnss_static_run(req: GnssStaticRequest):
    try:
        result = gnss_mod.run_static(
            req.rover_base_dir.strip(),
            cors_dir=req.cors_dir.strip() if req.cors_dir else None,
            output_dir=req.output_dir.strip() if req.output_dir else None,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result


@app.post("/api/gnss/drone/ubx-to-rinex")
def gnss_ubx_to_rinex(req: GnssUbxToRinexRequest):
    try:
        result = gnss_mod.ubx_to_rinex(
            req.ubx_path.strip(),
            output_dir=req.output_dir.strip() if req.output_dir else None,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result


@app.post("/api/gnss/drone/ppk")
def gnss_drone_ppk(req: GnssDronePpkRequest):
    try:
        result = gnss_mod.run_drone_ppk(
            req.rover_obs.strip(),
            req.base_obs.strip() if req.base_obs and req.base_obs.strip() else None,
            output_dir=req.output_dir.strip() if req.output_dir and req.output_dir.strip() else None,
            output_name=req.output_name.strip() if req.output_name and req.output_name.strip() else None,
            base_lat=req.base_lat,
            base_lon=req.base_lon,
            base_alt=req.base_alt,
            base_antenna_height=req.base_antenna_height,
            rover_nav=req.rover_nav.strip() if req.rover_nav else None,
            base_nav=req.base_nav.strip() if req.base_nav else None,
            settings=req.settings,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return result


def _blank(value: Optional[str]) -> Optional[str]:
    return value.strip() if value and value.strip() else None


@app.post("/api/gnss/static/process")
def gnss_static_process(req: GnssStaticProcessRequest):
    """Static (standard GNSS software): precise coordinate of a fixed receiver from a CORS."""
    from gnss.static_ppk import run_static_processing

    try:
        return run_static_processing(
            req.base_obs.strip(), req.cors_obs.strip(),
            nav_files=[p.strip() for p in (req.nav_files or []) if p and p.strip()],
            output_dir=_blank(req.output_dir), output_name=_blank(req.output_name),
            cors_lat=req.cors_lat, cors_lon=req.cors_lon, cors_alt=req.cors_alt,
            cors_antenna_height=req.cors_antenna_height, base_antenna_height=req.base_antenna_height,
            solution_type=req.solution_type, datum=req.datum, settings=req.settings,
            lat_lon_format=req.lat_lon_format, debug_trace=req.debug_trace,
            base_antenna_offset=req.base_antenna_offset, cors_antenna_offset=req.cors_antenna_offset,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/static/start")
def gnss_static_start(req: GnssStaticProcessRequest):
    """GPS - PPK Static in the background: returns a job id; poll /api/gnss/static/job/{id}
    for live progress (pass, % done, time left, fix / float / single) and the result."""
    from gnss.static_job import start_static_job

    if not req.base_obs.strip() or not req.cors_obs.strip():
        raise HTTPException(400, "Choose the rover (receiver) and the base files.")
    return start_static_job(
        base_obs=req.base_obs.strip(), cors_obs=req.cors_obs.strip(),
        nav_files=[p.strip() for p in (req.nav_files or []) if p and p.strip()],
        output_dir=_blank(req.output_dir), output_name=_blank(req.output_name),
        cors_lat=req.cors_lat, cors_lon=req.cors_lon, cors_alt=req.cors_alt,
        cors_antenna_height=req.cors_antenna_height, base_antenna_height=req.base_antenna_height,
        solution_type=req.solution_type, datum=req.datum, settings=req.settings,
        lat_lon_format=req.lat_lon_format, debug_trace=req.debug_trace,
        base_antenna_offset=req.base_antenna_offset, cors_antenna_offset=req.cors_antenna_offset,
    )


@app.get("/api/gnss/static/job/{job_id}")
def gnss_static_job(job_id: str):
    from gnss.static_job import static_job_status

    status = static_job_status(job_id)
    if status is None:
        raise HTTPException(404, "Unknown static processing job.")
    return status


@app.post("/api/gnss/static/job/{job_id}/cancel")
def gnss_static_job_cancel(job_id: str):
    from gnss.static_job import cancel_static_job

    return {"ok": cancel_static_job(job_id)}


@app.post("/api/gnss/static/prepare")
def gnss_static_prepare(req: GnssStaticPrepareRequest):
    """GPS - PPK Static: identify the receiver / reference files, convert a raw .ubx to RINEX,
    find the navigation files and check the time overlap -- before Process."""
    from gnss.static_inputs import prepare_static_inputs

    try:
        return prepare_static_inputs(
            _blank(req.receiver), _blank(req.reference),
            nav_files=[p.strip() for p in (req.nav_files or []) if p and p.strip()], convert=req.convert,
            nav_exclude=[p.strip() for p in (req.nav_exclude or []) if p and p.strip()],
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/utilities/sd-cards")
def utilities_sd_cards():
    """Drone data -> Utilities: removable drives (SD cards) plugged in now."""
    import api.utilities as utilities_mod

    return {"cards": utilities_mod.list_sd_cards()}


@app.post("/api/utilities/create-folder")
def utilities_create_folder(req: Dict[str, Any]):
    """Drone data -> Utilities: new flight folder from the template (CORS, GEOTAG, IMAGES, IMU, PPK ...)."""
    import api.utilities as utilities_mod

    try:
        return utilities_mod.create_flight_folder(str(req.get("parent") or ""), str(req.get("name") or ""))
    except (ValueError, FileNotFoundError, FileExistsError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/utilities/configure-sd")
def utilities_configure_sd(req: Dict[str, Any]):
    """Drone data -> Utilities: write the SD card files (backend/templates/sd_card) onto the card."""
    import api.utilities as utilities_mod

    try:
        return utilities_mod.configure_sd_card(str(req.get("path") or ""))
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/q6/scan")
def q6_scan(req: Dict[str, Any]):
    """Drone data -> Ideaforge Q6 V2: what the flight folder holds."""
    import gnss.q6 as q6

    try:
        return q6.scan_flight(str(req.get("folder") or ""))
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


def _q6_number(req: Dict[str, Any], key: str, label: str) -> float:
    try:
        return float(str(req.get(key)).strip())
    except (TypeError, ValueError):
        raise HTTPException(400, "%s is required (a number)." % label)


@app.post("/api/q6/gps/start")
def q6_gps_start(req: Dict[str, Any]):
    """Ideaforge Q6 V2 step 1 in the background: rover .ubx -> RINEX -> PPK. Poll /api/q6/job/{id}."""
    import gnss.q6 as q6

    folder = str(req.get("folder") or "").strip()
    if not folder:
        raise HTTPException(400, "Choose the flight folder.")
    return q6.start_job(
        "gps", folder=folder,
        antenna_height=_q6_number(req, "antenna_height", "Antenna height"),
        antenna_offset=_q6_number(req, "antenna_offset", "Offset"),
        lat=_q6_number(req, "lat", "Latitude"), lon=_q6_number(req, "lon", "Longitude"),
        height=_q6_number(req, "height", "Height"),
        base_mode=str(req.get("base_mode") or "dd"),
        settings=req.get("settings") or None,
    )


@app.post("/api/q6/geotag/estimate")
def q6_geotag_estimate(req: Dict[str, Any]):
    """Ideaforge Q6 V2 step 2: time to geotag, measured on this PC."""
    import gnss.q6 as q6

    try:
        return q6.estimate_geotag(str(req.get("folder") or ""))
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/q6/geotag/start")
def q6_geotag_start(req: Dict[str, Any]):
    """Ideaforge Q6 V2 step 2 in the background: photos -> <flight>_Post/GEOTAG. Poll /api/q6/job/{id}."""
    import gnss.q6 as q6

    folder = str(req.get("folder") or "").strip()
    if not folder:
        raise HTTPException(400, "Choose the flight folder.")
    missed = str(req.get("missed") or "interpolate").strip().lower()
    if missed not in q6.MISSED_OPTIONS:
        raise HTTPException(400, "Missed photos must be 'interpolate' or 'delete'.")
    removed = [str(n) for n in (req.get("removed") or []) if n]
    return q6.start_job("geotag", folder=folder, write_exif=bool(req.get("write_exif", True)), missed=missed,
                        removed=removed)


@app.get("/api/q6/photo")
def q6_photo(path: str, size: str = "view"):
    """A small JPEG of a flight photo for the photo viewer (the photo itself is only read)."""
    from fastapi import Response

    import gnss.q6 as q6

    try:
        data = q6.photo_preview(path, "thumb" if size == "thumb" else "view")
    except (ValueError, OSError) as exc:
        raise HTTPException(404, str(exc)) from exc
    return Response(content=data, media_type="image/jpeg", headers={"Cache-Control": "max-age=3600"})


@app.post("/api/q6/geotag/check")
def q6_geotag_check(req: Dict[str, Any]):
    """Ideaforge Q6 V2 step 2, before geotagging: do photos, clicks and GNSS events match?"""
    import gnss.q6 as q6

    try:
        return q6.check_geotag(str(req.get("folder") or ""))
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/q6/to-project")
def q6_to_project(req: Dict[str, Any]):
    """Ideaforge Q6 V2, after geotagging: the geotagged photos into the open project (or a new
    one) without copying them, for the Images screen."""
    import gnss.q6 as q6

    try:
        return q6.link_to_project(str(req.get("images_dir") or ""),
                                  str(req.get("project_path") or "").strip() or None,
                                  str(req.get("dataset_name") or "").strip() or None,
                                  str(req.get("flight") or "").strip() or None)
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/q6/job/{job_id}")
def q6_job(job_id: str):
    import gnss.q6 as q6

    status = q6.job_status(job_id)
    if status is None:
        raise HTTPException(404, "Unknown Q6 processing job.")
    return status


@app.post("/api/q6/job/{job_id}/cancel")
def q6_job_cancel(job_id: str):
    import gnss.q6 as q6

    return {"ok": q6.cancel_job(job_id)}


@app.post("/api/utilities/reveal")
def utilities_reveal(req: Dict[str, Any]):
    """Drone data -> Utilities: "Show results folder" (file selected, or folder opened)."""
    import api.utilities as utilities_mod

    try:
        return utilities_mod.reveal(str(req.get("path") or ""))
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/kinematic")
def gnss_kinematic(req: GnssKinematicRequest):
    """Kinematic (standard GNSS software): rover + base -> .pos / _events.pos."""
    from gnss.kinematic import run_kinematic

    try:
        return run_kinematic(
            req.rover_obs.strip(), _blank(req.base_obs),
            nav_files=[p.strip() for p in (req.nav_files or []) if p and p.strip()],
            output_dir=_blank(req.output_dir), output_name=_blank(req.output_name),
            base_lat=req.base_lat, base_lon=req.base_lon, base_alt=req.base_alt,
            base_antenna_height=req.base_antenna_height, rover_antenna_height=req.rover_antenna_height,
            settings=req.settings,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/stopgo")
def gnss_stopgo(req: GnssStopGoRequest):
    """Stop & Go: PPK, then average each point over its timestamps."""
    from gnss.stopgo import run_stop_and_go

    try:
        return run_stop_and_go(
            req.rover_obs.strip(), req.base_obs.strip(), req.flow_csv.strip(),
            output_dir=_blank(req.output_dir), output_name=_blank(req.output_name),
            base_lat=req.base_lat, base_lon=req.base_lon, base_alt=req.base_alt,
            base_antenna_height=req.base_antenna_height, rover_antenna_height=req.rover_antenna_height,
            rover_nav=_blank(req.rover_nav), base_nav=_blank(req.base_nav),
            settings=req.settings, utc_offset_hours=req.utc_offset_hours,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/convert")
def gnss_convert(req: GnssConvertRequest):
    """Convert to RINEX (standard GNSS software): UBX / RTCM3 log -> observation + navigation."""
    from gnss.convert import convert_to_rinex

    try:
        return convert_to_rinex(
            req.log_path.strip(), output_dir=_blank(req.output_dir), version=req.version.strip(),
            create_obs=req.create_obs, create_nav=req.create_nav,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/obs-span")
def gnss_obs_span(req: GnssObsSpanRequest):
    """Logs duration for Kinematic Settings: earliest start / latest end (GPST)
    of the rover logs -- RINEX (any version, .gz), UBX, .pos or .LLH."""
    from gnss.obs_span import observation_spans

    paths = [p.strip() for p in (req.paths or []) if p and p.strip()]
    if not paths:
        raise HTTPException(400, "No log file given.")
    result = observation_spans(paths)
    if not result["ok"]:
        detail = "; ".join(e["error"] for e in result["errors"]) or "No observation time found."
        raise HTTPException(400, detail)
    return result


@app.post("/api/gnss/trajectory")
def gnss_trajectory(req: GnssTrajectoryRequest):
    try:
        return gnss_mod.load_trajectory(req.pos_path.strip())
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/gnss/base/station")
def gnss_base_station(req: GnssBaseStationRequest):
    """Base RINEX header position (marker + antenna delta), read-only -- shown
    in the Geotagging Base card the way standard GNSS software's "RINEX Header Position"
    is. The PPK run itself still resolves the base in run_drone_ppk."""
    path = req.obs_path.strip()
    if not path or not os.path.isfile(path):
        raise HTTPException(400, f"Base observation file not found: {path}")
    from gnss.drone_ppk import _ecef_to_llh, read_rinex_station

    station = read_rinex_station(path)
    xyz = station.get("xyz")
    dh, de, dn = station.get("delta_hen") or (0.0, 0.0, 0.0)
    result = {
        "ok": True,
        "obs_path": path,
        "has_position": bool(xyz),
        "x": None, "y": None, "z": None,
        "lat": None, "lon": None, "height": None,
        "antenna_height": dh,
        "delta_east": de,
        "delta_north": dn,
        "receiver": station.get("receiver") or "",
        "antenna": station.get("antenna") or "",
        "marker": station.get("marker") or "",
    }
    if xyz:
        lat, lon, h = _ecef_to_llh(*xyz)
        result.update({"x": xyz[0], "y": xyz[1], "z": xyz[2], "lat": lat, "lon": lon, "height": h})
    return result


@app.post("/api/products/discover")
def products_discover(req: DatasetRequest):
    err = validate_dataset(req.project_path.strip(), req.dataset_name.strip())
    # Allow discover even if validate fails slightly — still try
    products = products_mod.discover_products(req.project_path.strip(), req.dataset_name.strip())
    return {"ok": True, "valid": err is None, "message": err, "products": products}


def _model_georef(root: str):
    """How the 3D viewer's coordinates map to the world, for its cursor
    read-out: the dense cloud / mesh are stored as UTM minus the offset in
    odm_georeferencing/coords.txt, with the height as z. None when unknown."""
    import json as _json
    import re as _re

    path = _layout_paths.path(root, "odm_georeferencing", "coords.txt")
    try:
        with open(path, "r", encoding="utf-8-sig", errors="replace") as handle:
            projection = handle.readline().strip()
            offset_line = handle.readline().strip()
        east, north = [float(value) for value in offset_line.split()[:2]]
    except (OSError, ValueError):
        return None
    zone = None
    hemisphere = "N"
    match = _re.search(r"UTM\s*(\d{1,2})\s*([NS])", projection, _re.IGNORECASE)
    if match:
        zone, hemisphere = int(match.group(1)), match.group(2).upper()
    else:
        match = _re.search(r"EPSG\s*:?\s*(32[67])(\d{2})", projection, _re.IGNORECASE)
        if match:
            zone, hemisphere = int(match.group(2)), ("N" if match.group(1) == "326" else "S")
        else:
            found = gcps_mod._zone_from_any_projection(projection)
            if found:
                zone, hemisphere = int(found[0]), str(found[1]).upper()
    if not zone or not 1 <= zone <= 60:
        return None
    height_label = "as processed"
    try:
        with open(_layout_paths.path(root, "parallax3d_preview", "height_datum.json"), "r", encoding="utf-8") as handle:
            datum = _json.load(handle) or {}
        if str(datum.get("photo_height_datum") or "").lower() == "orthometric":
            geoid = datum.get("geoid_model")
            height_label = f"MSL ({geoid})" if geoid else "MSL"
        elif str(datum.get("photo_height_datum") or "").lower() == "ellipsoidal":
            height_label = "ellipsoidal (WGS 84)"
    except (OSError, ValueError):
        pass
    return {
        "zone": zone,
        "hemisphere": hemisphere,
        "offset_e": east,
        "offset_n": north,
        "height_label": height_label,
    }


@app.post("/api/products/scene")
def products_scene(req: DatasetRequest):
    pp = req.project_path.strip()
    dn = req.dataset_name.strip()
    scene = products_mod.get_scene(pp, dn)
    root = products_mod.dataset_root(pp, dn)
    preview_dir = _layout_paths.path(root, "parallax3d_preview")
    os.makedirs(preview_dir, exist_ok=True)
    ply_path = os.path.join(preview_dir, "sparse_preview.ply")
    products_mod.export_sparse_ply(scene, ply_path)

    from urllib.parse import quote

    q = f"project_path={quote(pp)}&dataset_name={quote(dn)}"
    ortho_preview = None
    ortho = scene.get("products", {}).get("orthophoto")
    ortho_error = None
    ortho_info = None
    if ortho:
        try:
            out = os.path.join(preview_dir, "ortho_preview.png")
            ortho_info = products_mod.make_ortho_preview(ortho, out)
            ortho_preview = f"/api/products/file?{q}&rel=ortho_preview.png"
            # Real file stat off the actual orthophoto output -- not derived
            # or estimated -- for the Orthomosaic screen's info panel.
            try:
                ortho_info["file_size_bytes"] = os.path.getsize(ortho)
                ortho_info["modified_at"] = os.path.getmtime(ortho)
            except OSError:
                pass
        except Exception as exc:
            ortho_error = str(exc)

    dsm_preview = None
    dsm = scene.get("products", {}).get("dsm")
    dsm_error = None
    dsm_info = None
    if dsm:
        try:
            out = os.path.join(preview_dir, "dsm_preview.png")
            dsm_info = products_mod.make_dsm_preview(dsm, out)
            dsm_preview = f"/api/products/file?{q}&rel=dsm_preview.png"
        except Exception as exc:
            dsm_error = str(exc)

    # DSM / DTM screen's "DTM" layer toggle -- a real colorized preview of the
    # actual DTM raster, generated the same way as the DSM preview above (the
    # two rasters commonly differ in both values and resolution).
    dtm_preview = None
    dtm = scene.get("products", {}).get("dtm")
    dtm_preview_error = None
    dtm_info = None
    if dtm:
        try:
            out = os.path.join(preview_dir, "dtm_preview.png")
            dtm_info = products_mod.make_dsm_preview(dtm, out)
            dtm_preview = f"/api/products/file?{q}&rel=dtm_preview.png"
        except Exception as exc:
            dtm_preview_error = str(exc)

    # RayCloud / 3D Model: a browser-sized copy of the REAL dense cloud.
    # The pipeline's own dense output is hundreds of MB, which no WebGL viewer
    # can stream sensibly; this decimates the actual file (every Nth point,
    # original coordinates untouched) so the cloud stays aligned with the
    # camera poses. Rebuilt only when the source cloud is newer than the
    # preview, so repeated scene polls cost nothing.
    dense_source = scene.get("products", {}).get("dense_ply")
    dense_preview = None
    dense_preview_info = None
    dense_preview_error = None
    if dense_source:
        try:
            out = os.path.join(preview_dir, "dense_preview.ply")
            fresh = (
                os.path.isfile(out)
                and os.path.getmtime(out) >= os.path.getmtime(dense_source)
            )
            if fresh:
                dense_preview_info = products_mod.describe_dense_preview(
                    dense_source, out, products_mod.DENSE_PREVIEW_MAX_POINTS
                )
                # An mtime check alone is not enough: a preview written under an
                # older, smaller point budget is still newer than the source
                # cloud, so it kept being served even though it holds fewer real
                # points than the current setting asks for -- which is what made
                # the 3D cloud break into holes on zoom.
                if dense_preview_info.get("stale_budget") or dense_preview_info.get(
                    "stale_measurement"
                ):
                    fresh = False
            if not fresh:
                dense_preview_info = products_mod.make_dense_preview_ply(dense_source, out)
            dense_preview = f"/api/products/file?{q}&rel=dense_preview.ply"
        except Exception as exc:
            dense_preview_error = str(exc)

    # 3D Model screen: a browser-sized copy of the REAL textured model.
    # The pipeline's own textured output is hundreds of megabytes of 8192px
    # textures -- a texturing-quality choice that is left untouched on disk.
    # This resamples the textures (geometry and UVs unchanged) into a glTF
    # binary the viewer can actually load, rebuilt only when the model is
    # newer than the copy.
    textured_source = scene.get("products", {}).get("textured_model")
    textured_model_preview = None
    textured_model_info = None
    textured_model_error = None
    if textured_source:
        try:
            out = os.path.join(preview_dir, "textured_model_preview.glb")
            src_note = out + ".source.txt"
            src_key = "%s|%d" % (os.path.abspath(textured_source), int(os.path.getmtime(textured_source)))
            try:
                with open(src_note, "r", encoding="utf-8") as fh:
                    same_src = fh.read().strip() == src_key
            except OSError:
                same_src = False
            fresh = (
                same_src
                and os.path.isfile(out)
                and os.path.getmtime(out) >= os.path.getmtime(textured_source)
            )
            if fresh:
                textured_model_info = textured_model_mod.describe_textured_model_preview(
                    textured_source, out
                )
            else:
                textured_model_info = textured_model_mod.make_textured_model_preview(
                    textured_source, out
                )
                try:
                    with open(src_note, "w", encoding="utf-8") as fh:
                        fh.write(src_key)
                except OSError:
                    pass
            textured_model_preview = f"/api/products/file?{q}&rel=textured_model_preview.glb"
        except Exception as exc:
            textured_model_error = str(exc)

    # Contours screen base layer: shaded relief computed from the real DEM
    # (DTM preferred -- bare earth is what a topographic map is drawn on --
    # falling back to the DSM when this project has no DTM). Regenerated only
    # when the source raster is newer than the cached PNG, so repeated scene
    # polls don't redo the work or rewrite a file that is being served.
    hillshade_preview = None
    hillshade_info = None
    hillshade_error = None
    hillshade_source = dtm or dsm
    if hillshade_source:
        try:
            out = os.path.join(preview_dir, "hillshade_preview.png")
            fresh = (
                os.path.isfile(out)
                and os.path.getmtime(out) >= os.path.getmtime(hillshade_source)
            )
            if fresh:
                hillshade_info = products_mod.describe_raster_preview(hillshade_source, out)
            else:
                hillshade_info = products_mod.make_hillshade_preview(hillshade_source, out)
            hillshade_info["product"] = "DTM" if hillshade_source == dtm else "DSM"
            hillshade_preview = f"/api/products/file?{q}&rel=hillshade_preview.png"
        except Exception as exc:
            hillshade_error = str(exc)

    # Contours screen: real stats read from the actual contours file, plus
    # real elevation statistics from the DTM raster (distinct from dsm_info's
    # percentile-stretched preview range). No regeneration/params here --
    # this just describes the contours/DTM that already exist on disk.
    contours = scene.get("products", {}).get("contours")
    contours_stats = None
    contours_error = None
    if contours:
        try:
            contours_stats = products_mod.read_contours_stats(contours)
        except Exception as exc:
            contours_error = str(exc)

    # Full generation metadata (source raster, CRS, parameters actually used,
    # index/intermediate split, validation) when the contours on disk were
    # produced by the current generator, which writes the sidecar alongside
    # them. Older contour files simply have no sidecar and this stays None.
    contours_meta = contours_mod.read_metadata_for_root(root)

    dtm_stats = None
    dtm_stats_error = None
    if dtm:
        try:
            dtm_stats = products_mod.compute_dtm_statistics(dtm)
        except Exception as exc:
            dtm_stats_error = str(exc)

    # DSM Information / Statistics panel: true (non-percentile-clipped)
    # elevation stats for the DSM raster itself -- compute_dtm_statistics is
    # a generic single-band raster stat function despite its name (see its
    # docstring), so it's reused here rather than duplicated.
    dsm_stats = None
    dsm_stats_error = None
    if dsm:
        try:
            dsm_stats = products_mod.compute_dtm_statistics(dsm)
        except Exception as exc:
            dsm_stats_error = str(exc)

    # Reports screen: real file size / modified time for every generated
    # product, off the actual output files on disk (same os.path.getsize /
    # getmtime pattern already used for ortho_info above, generalized to all
    # products) -- no estimates, no fabricated numbers.
    product_stats: dict = {}
    for key, path in (scene.get("products", {}) or {}).items():
        if isinstance(path, str) and path:
            try:
                product_stats[key] = {
                    "file_size_bytes": os.path.getsize(path),
                    "modified_at": os.path.getmtime(path),
                }
            except OSError:
                pass

    # DSM/DTM screen's "Image Locations" layer plots the cameras against the
    # raster's own bounds, but reconstruction.json stores them in OpenSfM's
    # local topocentric frame -- different origin entirely, which put every
    # marker off the map. Give each camera its position in the raster CRS as
    # well, using whichever georeferenced product exists.
    try:
        products_mod.attach_camera_map_positions(
            scene.get("cameras", []),
            scene.get("products", {}).get("reconstruction"),
            dsm or dtm or scene.get("products", {}).get("orthophoto"),
        )
    except Exception:
        # Marker positions are a view nicety; never fail a scene load for them.
        pass

    return {
        "ok": True,
        "cameras": scene.get("cameras", []),
        "path": scene.get("path", []),
        "sparse_points": scene.get("sparse_points", []),
        "count_cameras": scene.get("count_cameras", 0),
        "count_points": scene.get("count_points", 0),
        "products": scene.get("products", {}),
        # Calibrated intrinsics per camera model, straight out of the
        # reconstruction -- the RayCloud builds real frustums from these.
        "camera_models": scene.get("camera_models", {}),
        "quality": scene.get("quality"),
        "source": scene.get("source"),
        "sparse_ply_url": f"/api/products/file?{q}&rel=sparse_preview.ply"
        if os.path.isfile(ply_path)
        else None,
        "dense_ply_url": f"/api/products/file?{q}&rel=dense_ply"
        if scene.get("products", {}).get("dense_ply")
        else None,
        "point_cloud_url": f"/api/products/file?{q}&rel=point_cloud"
        if scene.get("products", {}).get("point_cloud")
        else None,
        "mesh_url": f"/api/products/file?{q}&rel=mesh"
        if scene.get("products", {}).get("mesh")
        else None,
        "ortho_preview_url": ortho_preview,
        "ortho_info": ortho_info,
        "ortho_error": ortho_error,
        "dsm_preview_url": dsm_preview,
        "dsm_info": dsm_info,
        "dsm_error": dsm_error,
        "dsm_stats": dsm_stats,
        "dsm_stats_error": dsm_stats_error,
        "dtm_preview_url": dtm_preview,
        "dtm_info": dtm_info,
        "dtm_preview_error": dtm_preview_error,
        "contours_url": f"/api/products/file?{q}&rel=contours" if contours else None,
        "report_url": f"/api/products/file?{q}&rel=report"
        if scene.get("products", {}).get("report")
        else None,
        "contours_stats": contours_stats,
        "contours_error": contours_error,
        "contours_meta": contours_meta,
        "textured_model_url": textured_model_preview,
        "model_georef": _model_georef(root),
        "textured_model_info": textured_model_info,
        "textured_model_error": textured_model_error,
        "dense_preview_url": dense_preview,
        "dense_preview_info": dense_preview_info,
        "dense_preview_error": dense_preview_error,
        "hillshade_preview_url": hillshade_preview,
        "hillshade_info": hillshade_info,
        "hillshade_error": hillshade_error,
        "dtm_stats": dtm_stats,
        "dtm_stats_error": dtm_stats_error,
        "product_stats": product_stats,
        "project_path": pp,
        "dataset_name": dn,
    }


@app.post("/api/contours/sources")
def contours_sources(req: DatasetRequest):
    """Elevation rasters this project actually has, with the real stats the
    Contours screen needs (range, CRS, pixel size) plus any contours already
    generated."""
    try:
        return contours_mod.list_sources(req.project_path, req.dataset_name)
    except contours_mod.ContourRequestError as exc:
        raise HTTPException(400, str(exc))


@app.post("/api/contours/generate")
def contours_generate(req: ContourGenerateRequest):
    """Generate real contours from this project's DSM/DTM.

    Runs synchronously (FastAPI serves sync endpoints on a worker thread, so
    the API stays responsive) and only returns once the outputs have been
    written AND reopened for validation -- so a success response always means
    real files exist on disk. Every user-actionable failure comes back as a
    400 carrying the generator's own explanation.
    """
    try:
        return contours_mod.generate(
            req.project_path,
            req.dataset_name,
            source=req.source,
            interval=req.interval,
            base_elevation=req.base_elevation,
            index_interval=req.index_interval,
            min_length=req.min_length,
            smoothing=req.smoothing,
            units=req.units,
        )
    except contours_mod.ContourRequestError as exc:
        raise HTTPException(400, str(exc))


@app.post("/api/contours/elevation")
def contours_elevation(req: ElevationSampleRequest):
    """Real elevation under one map coordinate, read straight from the DEM
    pixel (not interpolated from the contour lines)."""
    try:
        return contours_mod.sample_point_elevation(
            req.project_path, req.dataset_name, req.x, req.y, source=req.source
        )
    except contours_mod.ContourRequestError as exc:
        raise HTTPException(400, str(exc))


@app.post("/api/volume/measure")
def volume_measure(req: VolumeMeasureRequest):
    """Cut / fill volume inside a drawn polygon, from the real DEM cells."""
    try:
        return volume_mod.measure(
            req.project_path, req.dataset_name, req.polygon,
            source=req.source, base=req.base, base_elevation=req.base_elevation,
        )
    except volume_mod.VolumeRequestError as exc:
        raise HTTPException(400, str(exc))


@app.post("/api/matching/live")
def matching_live(req: MatchingLiveRequest):
    """Pairs the feature matcher has finished so far (read-only look at its database)."""
    return matching_live_mod.read(req.project_path, req.dataset_name, cursor=req.cursor, epoch=req.epoch)


@app.post("/api/dense/live")
def dense_live(req: DenseLiveRequest):
    """Dense points the fusion step has already written (sampled, read only)."""
    return dense_live_mod.read(req.project_path, req.dataset_name, req.seen)


# ---- Process 3D viewer: read-only data from the run's own files (api/viewer.py) ----
def _viewer(call):
    try:
        return call()
    except viewer_mod.ViewerError as exc:
        raise HTTPException(404, str(exc))


@app.get("/api/viewer/manifest")
def viewer_manifest(project_path: str, dataset_name: str):
    return viewer_mod.manifest(project_path, dataset_name)


@app.get("/api/viewer/cameras")
def viewer_cameras(project_path: str, dataset_name: str):
    return _viewer(lambda: viewer_mod.cameras(project_path, dataset_name))


@app.get("/api/viewer/tiepoints")
def viewer_tiepoints(project_path: str, dataset_name: str, budget: Optional[int] = None):
    data = _viewer(lambda: viewer_mod.tiepoints(project_path, dataset_name, budget))
    return Response(content=data, media_type="application/octet-stream")


@app.get("/api/viewer/dense")
def viewer_dense(project_path: str, dataset_name: str, budget: Optional[int] = None):
    path = _viewer(lambda: viewer_mod.dense(project_path, dataset_name, budget))
    return FileResponse(path, media_type="application/octet-stream")


@app.get("/api/viewer/mesh")
def viewer_mesh(project_path: str, dataset_name: str):
    path = _viewer(lambda: viewer_mod.mesh(project_path, dataset_name))
    return FileResponse(path, media_type="model/gltf-binary")


@app.get("/api/viewer/thumb")
def viewer_thumb(project_path: str, dataset_name: str, name: str, w: int = 320):
    path = _viewer(lambda: viewer_mod.thumb(project_path, dataset_name, name, w))
    return FileResponse(path, media_type="image/jpeg", headers={"Cache-Control": "max-age=86400"})


@app.get("/api/viewer/camera")
def viewer_camera(project_path: str, dataset_name: str, name: str):
    try:
        return _viewer(lambda: viewer_mod.camera(project_path, dataset_name, name))
    except camera_info_mod.CameraInfoError as exc:
        raise HTTPException(404, str(exc))


@app.get("/api/viewer/rays")
def viewer_rays(project_path: str, dataset_name: str, name: str):
    return _viewer(lambda: viewer_mod.rays(project_path, dataset_name, name))


@app.get("/api/viewer/point")
def viewer_point(project_path: str, dataset_name: str, index: int):
    return _viewer(lambda: viewer_mod.point(project_path, dataset_name, index))


@app.get("/api/viewer/gcps")
def viewer_gcps(project_path: str, dataset_name: str):
    return _viewer(lambda: viewer_mod.gcps(project_path, dataset_name))


@app.post("/api/project/camera")
def project_camera(req: CameraInfoRequest):
    """One photo's real reconstruction data (read from the run's files, nothing recomputed)."""
    try:
        return camera_info_mod.read(req.project_path, req.dataset_name, req.image)
    except camera_info_mod.CameraInfoError as exc:
        raise HTTPException(404, str(exc))


class ProductActionRequest(DatasetRequest):
    rel: str


@app.post("/api/products/reveal")
def products_reveal(req: ProductActionRequest):
    """Show this product in the OS file manager, with the file selected.

    The Results / Outputs "Open" button means "take me to the actual file",
    which a URL cannot do -- handing the path to the system browser is what
    produced a blank tab.
    """
    path = deliverables_mod.resolve_product(
        req.project_path, req.dataset_name, req.rel
    )
    if not path:
        raise HTTPException(404, "This product has not been produced for this project yet.")
    try:
        return deliverables_mod.reveal_path(path)
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/products/export")
def products_export(req: ProductActionRequest):
    """Package this product (file + sidecars + details.txt) into Downloads."""
    try:
        return deliverables_mod.export_product(
            req.project_path, req.dataset_name, req.rel
        )
    except FileNotFoundError as exc:
        raise HTTPException(404, str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/products/result-thumbs")
def products_result_thumbs(req: DatasetRequest):
    """Per-product preview thumbnails for the Results / Outputs screen.

    Each thumbnail is rendered from that product's own data (dense cloud,
    mesh, textured model, contours, source photos) -- never a stand-in. The
    first call starts a background render and returns ``pending``; the screen
    polls until every thumbnail is ready.
    """
    from urllib.parse import quote

    from mapping.products import result_thumbs as result_thumbs_mod

    pp = req.project_path.strip()
    dn = req.dataset_name.strip()
    root = products_mod.dataset_root(pp, dn)
    state = result_thumbs_mod.status(root)
    q = f"project_path={quote(pp)}&dataset_name={quote(dn)}"
    for info in (state.get("thumbs") or {}).values():
        if info.get("ready") and info.get("rel"):
            info["url"] = (
                f"/api/products/file?{q}&rel={quote(info['rel'])}&v={info.get('v', 0)}"
            )
    return {"ok": True, **state}


@app.get("/api/products/file")
def products_file(project_path: str, dataset_name: str, rel: str):
    """Serve a preview file from dataset/parallax3d_preview or known product paths."""
    root = products_mod.dataset_root(project_path.strip(), dataset_name.strip())
    # Prevent path traversal
    rel = rel.replace("\\", "/").lstrip("/")
    if ".." in rel.split("/"):
        raise HTTPException(400, "Invalid path")
    preview = _layout_paths.path(root, "parallax3d_preview", os.path.basename(rel))
    if os.path.isfile(preview):
        return FileResponse(preview)
    products = products_mod.discover_products(project_path.strip(), dataset_name.strip())
    mapping = {
        "orthophoto": products.get("orthophoto"),
        "point_cloud": products.get("point_cloud"),
        "dense_ply": products.get("dense_ply"),
        "reconstruction": products.get("reconstruction"),
        "dsm": products.get("dsm"),
        "dtm": products.get("dtm"),
        "mesh": products.get("mesh"),
        "textured_model": products.get("textured_model"),
        "contours": products.get("contours"),
        "report": products.get("report"),
    }
    # Contour deliverables that sit beside the GeoJSON rather than being
    # discovered products in their own right (GIS export + metadata sidecar).
    for extra_rel, extra_name in (
        ("contours_gpkg", "odm_contours.gpkg"),
        ("contours_meta", "odm_contours.json"),
    ):
        extra_path = os.path.join(root, extra_name)
        if os.path.isfile(extra_path):
            mapping[extra_rel] = extra_path
    target = mapping.get(rel) or os.path.join(root, rel)
    if not target or not os.path.isfile(target):
        raise HTTPException(404, "File not found")
    return FileResponse(target)


# Serve production UI if built
if os.path.isdir(FRONTEND_DIST):
    assets = os.path.join(FRONTEND_DIST, "assets")
    if os.path.isdir(assets):
        app.mount("/assets", StaticFiles(directory=assets), name="assets")

    @app.get("/{full_path:path}")
    async def spa(full_path: str = ""):
        if full_path.startswith("api/"):
            raise HTTPException(404)
        index = os.path.join(FRONTEND_DIST, "index.html")
        candidate = os.path.join(FRONTEND_DIST, full_path)
        if full_path and os.path.isfile(candidate):
            return FileResponse(candidate)
        return FileResponse(index)


def main():
    import uvicorn

    uvicorn.run(
        "api.server:app",
        host="127.0.0.1",
        port=int(os.environ.get("PARALLAX3D_PORT", "8787")),
        reload=False,
    )


if __name__ == "__main__":
    main()
