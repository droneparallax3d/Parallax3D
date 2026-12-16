# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Pydantic request/response models for the Parallax3D HTTP API."""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from pydantic import BaseModel, Field


class AuthPasswordRequest(BaseModel):
    email: str
    password: str
    create: bool = False
    use: Optional[str] = None      # "individual" or "commercial" (new accounts)
    note: Optional[str] = None     # optional short note for the admin
    country: Optional[str] = None  # country chosen by a new user


class AuthOAuthRequest(BaseModel):
    provider: str


class AuthPurposeRequest(BaseModel):
    purpose: str = ""
    use: Optional[str] = None
    country: Optional[str] = None


class AuthSignupCodeRequest(BaseModel):
    email: str


class AuthSignupVerifyRequest(BaseModel):
    email: str
    code: str


class AuthSignupFinishRequest(BaseModel):
    password: str
    full_name: str
    country: str
    use: Optional[str] = None
    organization: Optional[str] = None
    phone: Optional[str] = None
    note: Optional[str] = None
    accept_terms: bool = False
    terms_version: Optional[str] = None
    privacy_version: Optional[str] = None


class AuthAdminSetRequest(BaseModel):
    user_id: str
    status: Optional[str] = None
    role: Optional[str] = None
    images: Optional[int] = None


class AuthAdminFreeDeviceRequest(BaseModel):
    device_id: int


class ValidateRequest(BaseModel):
    project_path: str
    dataset_name: str


class StartRequest(BaseModel):
    project_path: str
    dataset_name: str
    dsm: bool = True
    dtm: bool = False
    fast_orthophoto: bool = False
    skip_orthophoto: bool = False
    skip_contours: bool = False
    orthophoto_resolution: float = Field(default=5.0, gt=0)
    pc_quality: str = "medium"
    compute_mode: str = "auto"
    # Processing Pipeline output checkboxes: {"dense": true, "mesh": false, ...}.
    # When present it decides what is built; when absent the flags above do.
    outputs: Optional[Dict[str, bool]] = None
    # Processing options screen: {"values": {...every option...}, "changed": [...keys...]}.
    # Only changed options are applied (pipelines/processing_options.py); None = defaults.
    processing_options: Optional[Dict[str, Any]] = None


class EngineModeRequest(BaseModel):
    mode: str = "auto"


class ScanImagesRequest(BaseModel):
    paths: List[str] = Field(default_factory=list)
    folder: Optional[str] = None
    include_sharpness: bool = True
    scan_id: Optional[str] = None
    # the project the folder belongs to: its kept-photo list and geo.txt positions are applied
    project_root: Optional[str] = None


class GeotagPreviewRequest(BaseModel):
    image_paths: List[str] = Field(default_factory=list)
    images_folder: Optional[str] = None
    ubx_path: str = ""
    clicks_csv_path: str = ""
    pos_path: Optional[str] = None
    time_offset_sec: float = 0.0
    max_delta_sec: float = Field(default=2.0, gt=0)
    # multi-log: merge all clicks / pos / ubx under a flight
    clicks_csv_paths: List[str] = Field(default_factory=list)
    pos_paths: List[str] = Field(default_factory=list)
    ubx_paths: List[str] = Field(default_factory=list)
    # If set with base_obs, auto-PPK any UBX missing a .pos before matching
    auto_ppk: bool = False
    base_obs: Optional[str] = None
    base_lat: Optional[float] = None
    base_lon: Optional[float] = None
    base_alt: Optional[float] = None
    gps_folder: Optional[str] = None


class GeotagApplyItem(BaseModel):
    path: str
    lat: float
    lon: float
    alt: Optional[float] = None
    name: Optional[str] = None
    click_index: Optional[int] = None
    click_time: Optional[str] = None
    image_time: Optional[str] = None
    delta_sec: Optional[float] = None
    yaw: Optional[float] = None
    pitch: Optional[float] = None
    roll: Optional[float] = None


class GeotagApplyRequest(BaseModel):
    matches: List[GeotagApplyItem]
    dataset_dir: Optional[str] = None
    write_geotxt: bool = True
    allow_unverified: bool = False
    # When set, copy kept images into a new tagged dataset (never mutate raw).
    copy_tagged: bool = False
    output_dataset_dir: Optional[str] = None
    # Clock decisions from the preview (geotag/time_systems.py), saved beside
    # the project so the geotagging stays traceable.
    time_alignment: Optional[Dict[str, Any]] = None


class DatasetRequest(BaseModel):
    project_path: str
    dataset_name: str


class ContourGenerateRequest(BaseModel):
    """Contours screen -> on-demand contour generation.

    Every optional numeric is None by default, which the generator reads as
    "derive this from the raster's own elevation range" (the screen's
    Automatic mode). interval / index_interval / min_length are expressed in
    `units`.
    """

    project_path: str
    dataset_name: str
    # "auto" uses the DTM when the project has one, otherwise the DSM.
    source: str = "auto"
    interval: Optional[float] = Field(default=None, gt=0)
    base_elevation: float = 0.0
    index_interval: Optional[float] = Field(default=None, gt=0)
    min_length: Optional[float] = Field(default=None, ge=0)
    smoothing: int = Field(default=0, ge=0, le=3)
    units: str = "m"


class MatchingLiveRequest(DatasetRequest):
    """Process screen: pairs the feature matcher has finished so far."""

    cursor: int = 0
    epoch: int = 0


class DenseLiveRequest(DatasetRequest):
    """Process 3D view: per-photo point files of the fusion step already received."""

    seen: List[str] = []


class CameraInfoRequest(DatasetRequest):
    """Process 3D view: properties of one camera (photo name as in the reconstruction)."""

    image: str


class VolumeMeasureRequest(BaseModel):
    """Results -> Volume tool: cut / fill inside a polygon on the DSM or DTM."""

    project_path: str
    dataset_name: str
    # Polygon corners in the raster's map coordinates: [[x, y], ...].
    polygon: List[List[float]]
    source: str = "dsm"
    # triangulated | lowest | average | custom
    base: str = "triangulated"
    base_elevation: Optional[float] = None


class ElevationSampleRequest(BaseModel):
    """Contours map cursor readout -> one real DEM pixel value."""

    project_path: str
    dataset_name: str
    x: float
    y: float
    # Which raster to sample: "auto" (DTM, else DSM), "dtm" or "dsm".
    source: str = "auto"


class PointCloudFilterRequest(BaseModel):
    input_path: str
    output_path: str
    z_min: Optional[float] = None
    z_max: Optional[float] = None
    stride: int = Field(default=1, ge=1)
    scale: float = Field(default=1.0, gt=0)
    prefer_gpu: bool = True


class GnssDiscoverRequest(BaseModel):
    root: str


class GnssStaticRequest(BaseModel):
    rover_base_dir: str
    cors_dir: Optional[str] = None
    output_dir: Optional[str] = None


class GnssUbxToRinexRequest(BaseModel):
    ubx_path: str
    output_dir: Optional[str] = None


class GnssDronePpkRequest(BaseModel):
    rover_obs: str
    # None / empty only with settings.use_base_observations = false (rover-only).
    base_obs: Optional[str] = None
    output_dir: Optional[str] = None
    # Kinematic Settings "File name" (without .pos); None = the rover file's name.
    output_name: Optional[str] = None
    base_lat: Optional[float] = None
    base_lon: Optional[float] = None
    base_alt: Optional[float] = None
    # Base antenna height (tripod + offset), added upwards to the base file's marker position.
    base_antenna_height: Optional[float] = None
    rover_nav: Optional[str] = None
    base_nav: Optional[str] = None
    # Processing settings (filter type, masks, ambiguity resolution, time
    # range); None keeps the automatic PPK profiles.
    settings: Optional[Dict[str, Any]] = None


class GnssStaticProcessRequest(BaseModel):
    """standard Static: fixed receiver (base_obs) solved against a CORS."""
    base_obs: str
    cors_obs: str
    nav_files: Optional[List[str]] = None
    output_dir: Optional[str] = None
    output_name: Optional[str] = None
    # CORS mark coordinate (WGS84 ellipsoidal); None = the CORS RINEX header.
    cors_lat: Optional[float] = None
    cors_lon: Optional[float] = None
    cors_alt: Optional[float] = None
    cors_antenna_height: Optional[float] = None
    base_antenna_height: Optional[float] = None
    solution_type: str = "one_best"
    datum: str = "WGS84"
    settings: Optional[Dict[str, Any]] = None
    lat_lon_format: str = "dd"
    debug_trace: int = 0
    # GPS antenna offset (e.g. phase-centre offset), added to the antenna height.
    base_antenna_offset: Optional[float] = None
    cors_antenna_offset: Optional[float] = None


class GnssStaticPrepareRequest(BaseModel):
    """GPS - PPK Static screen: what the chosen files are, converted / detected before Process."""
    receiver: Optional[str] = None
    reference: Optional[str] = None
    nav_files: Optional[List[str]] = None
    convert: bool = False
    # Navigation files the user removed from the list.
    nav_exclude: Optional[List[str]] = None


class GnssKinematicRequest(BaseModel):
    """standard Kinematic: rover RINEX + base RINEX + navigation."""
    rover_obs: str
    base_obs: Optional[str] = None
    nav_files: Optional[List[str]] = None
    output_dir: Optional[str] = None
    output_name: Optional[str] = None
    # Base mark (WGS84 ellipsoidal) + antenna height; None = base RINEX header.
    base_lat: Optional[float] = None
    base_lon: Optional[float] = None
    base_alt: Optional[float] = None
    base_antenna_height: Optional[float] = None
    rover_antenna_height: Optional[float] = None
    settings: Optional[Dict[str, Any]] = None


class GnssStopGoRequest(BaseModel):
    """standard Stop & Go: rover + base PPK, points averaged by Flow CSV time."""
    rover_obs: str
    base_obs: str
    flow_csv: str
    output_dir: Optional[str] = None
    output_name: Optional[str] = None
    base_lat: Optional[float] = None
    base_lon: Optional[float] = None
    base_alt: Optional[float] = None
    base_antenna_height: Optional[float] = None
    rover_antenna_height: Optional[float] = None
    rover_nav: Optional[str] = None
    base_nav: Optional[str] = None
    settings: Optional[Dict[str, Any]] = None
    utc_offset_hours: float = 0.0


class GnssConvertRequest(BaseModel):
    """standard Convert to RINEX."""
    log_path: str
    output_dir: Optional[str] = None
    version: str = "3.04"
    create_obs: bool = True
    create_nav: bool = True


class GnssObsSpanRequest(BaseModel):
    """First / last observation time (GPST) of one or more GNSS logs."""
    paths: List[str]


class GcpSaveRequest(BaseModel):
    project_path: str
    dataset_name: str
    gcp: Dict[str, Any]


class GcpMeterRequest(BaseModel):
    project_path: str
    dataset_name: str
    label: str
    # The photos the USER clicked for this GCP: [{image_name, pixel_x, pixel_y}]
    observations: List[Dict[str, Any]] = Field(default_factory=list)
    target_accuracy_m: Optional[float] = None


class GcpLocateRequest(BaseModel):
    project_path: str
    dataset_name: str
    # A point picked in the 3D viewer, in the model's own coordinates.
    point: List[float]
    limit: int = 16


class GcpDeleteRequest(BaseModel):
    project_path: str
    dataset_name: str
    label: str


class GcpImportRequest(BaseModel):
    project_path: str
    dataset_name: str
    file_path: str
    # Height system of the photos' GPS altitudes; GCP heights are written in the
    # same system. "ellipsoidal" = WGS84 ellipsoid (PPK/RTK geotags),
    # "orthometric" = MSL on the geoid_model geoid ("EGM2008" / "EGM96").
    # Left out -> the project's saved setting (opendm/height_datum.py).
    image_height_datum: Optional[str] = None
    geoid_model: Optional[str] = None


class HeightDatumGetRequest(BaseModel):
    project_path: str
    dataset_name: str


class ImageCoordinatesRequest(BaseModel):
    project_path: str
    dataset_name: str
    images_path: Optional[str] = None
    # Opt-in: let the height check fetch a public DEM tile (nothing is sent by default).
    allow_online_dem: bool = False


class ProjectCrsSaveRequest(BaseModel):
    project_path: str
    dataset_name: str
    # WGS 84 / UTM EPSG code (32601-32660, 32701-32760); None = automatic zone
    epsg: Optional[int] = None


class HeightDatumSaveRequest(BaseModel):
    project_path: str
    dataset_name: str
    photo_height_datum: str = "ellipsoidal"
    geoid_model: str = "EGM2008"


class ProjectSessionGetRequest(BaseModel):
    project_path: str
    dataset_name: str


class ProjectSessionSaveRequest(BaseModel):
    project_path: str
    dataset_name: str
    session: Dict[str, Any] = {}


class GcpAutoProjectRequest(BaseModel):
    project_path: str
    dataset_name: str
    force: bool = False
    max_observations_per_gcp: int = 16
    labels: Optional[List[str]] = None


class CreateProjectRequest(BaseModel):
    parent_path: str
    project_name: str


class ProjectPreviewRequest(BaseModel):
    parent_path: str
    project_name: str


class ImportImagesRequest(BaseModel):
    project_path: str
    dataset_name: str
    source_folder: Optional[str] = None
    source_files: List[str] = Field(default_factory=list)
    scan_id: Optional[str] = None


class RemoveImagesRequest(BaseModel):
    project_path: str
    dataset_name: str
    paths: List[str] = Field(default_factory=list)


class ExcludeImagesRequest(BaseModel):
    project_path: str
    dataset_name: str
    # [{path, reason, detail}] -- photos in the project's images folder.
    items: List[Dict[str, Any]] = Field(default_factory=list)


class RestoreExcludedImagesRequest(BaseModel):
    project_path: str
    dataset_name: str
    names: Optional[List[str]] = None


class OpenFolderRequest(BaseModel):
    path: str


class PointCloudDownsampleRequest(BaseModel):
    input_path: str
    output_path: str
    voxel_size: float = Field(default=0.05, gt=0)
    prefer_gpu: bool = True


class PointCloudStatsRequest(BaseModel):
    input_path: str
    prefer_gpu: bool = True


class PointCloudNormalsRequest(BaseModel):
    input_path: str
    output_path: str
    radius: float = Field(default=0.1, gt=0)
    prefer_gpu: bool = True


class ImageThumbnailRequest(BaseModel):
    input_path: str
    output_path: str
    max_size: int = Field(default=512, gt=0)
    prefer_gpu: bool = True


class ColorBalanceRequest(BaseModel):
    input_path: str
    output_path: str
    gain: List[float] = Field(default_factory=lambda: [1.0, 1.0, 1.0])
    offset: List[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    prefer_gpu: bool = True


class RasterMergeRequest(BaseModel):
    tile_a_path: str
    weight_a_path: str
    tile_b_path: str
    weight_b_path: str
    output_path: str
    prefer_gpu: bool = True


class GnssTrajectoryRequest(BaseModel):
    pos_path: str


class GnssBaseStationRequest(BaseModel):
    obs_path: str
