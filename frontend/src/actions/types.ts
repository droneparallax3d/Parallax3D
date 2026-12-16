// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type {
  ComputeMode,
  ComputeProfile,
  ContourGeneratePayload,
  ContourGenerateResult,
  ContourSourcesResult,
  ElevationSamplePayload,
  ElevationSampleResult,
  GcpPoint,
  GcpProjectData,
  GeotagPreview,
  ImageScanItem,
  JobStatus,
  ProductScene,
  StartPayload,
} from "../shared/types";

export type ActionId =
  | "create_project"
  | "project_preview"
  | "open_project"
  | "delete_project"
  | "recent_projects"
  | "import_images"
  | "remove_images"
  | "exclude_images"
  | "restore_excluded_images"
  | "open_project_folder"
  | "system_metrics"
  | "dataset_validation"
  | "image_scan"
  | "geotag_preview"
  | "geotag_apply"
  | "gnss_status"
  | "gnss_discovery"
  | "project_timing"
  | "product_reveal"
  | "product_export"
  | "project_run_summary"
  | "ubx_to_rinex"
  | "drone_ppk"
  | "load_trajectory"
  | "static_gnss"
  | "detect_compute"
  | "filter_pointcloud"
  | "run_processing_pipeline"
  | "stop_processing_pipeline"
  | "processing_status"
  | "processing_logs"
  | "processing_jobs"
  | "discover_products"
  | "load_scene"
  | "contour_sources"
  | "generate_contours"
  | "sample_elevation"
  | "measure_volume"
  | "matching_live"
  | "camera_info"
  | "dense_live"
  | "list_gcps"
  | "gcp_meter"
  | "locate_gcp_point"
  | "project_report_data"
  | "save_gcp"
  | "delete_gcp"
  | "import_gcp_file"
  | "get_height_datum"
  | "save_height_datum"
  | "image_coordinate_info"
  | "save_project_crs"
  | "get_project_session"
  | "save_project_session"
  | "open_product"
  | "open_local_ply";

export type CapabilityStatus = "available" | "not_implemented" | "unavailable";

/** Height system of the photos' GPS altitudes (backend opendm/height_datum.py). */
/** GCP mark-quality meter (backend gcp_meter/meter.py). */
export type GcpMeterResult = {
  label: string;
  available: boolean;
  percent: number;
  marks: number;
  agreeing: number;
  more_needed: number;
  tolerance_px: number;
  message?: string;
  per_mark: { image_name: string; error_px: number | null; allowed_px?: number; agrees: boolean | null; note?: string }[];
  uncertainty_m?: { total: number; horizontal: number; vertical: number } | null;
  target_m?: number;
  gsd_m?: number | null;
  click_scatter_px?: number;
  photos_seeing_target?: number;
};

export type PhotoHeightDatum = "ellipsoidal" | "orthometric";
export type GeoidModel = "EGM2008" | "EGM96";
export type HeightDatumSetting = {
  photo_height_datum: PhotoHeightDatum;
  geoid_model: GeoidModel;
  description: string;
  updated_at: string | null;
  source: "saved" | "default";
  /** e.g. GCPs imported for another height system that must be imported again. */
  warnings: string[];
};

/** A WGS 84 / UTM zone (EPSG 326zz north, 327zz south). */
export type UtmZoneChoice = { epsg: number; zone: number; hemisphere: "N" | "S"; updated_at?: string | null };

/** Images screen coordinate card (backend geotag/coordinate_info.py). */
export type ImageCoordinateInfo = {
  ok: boolean;
  image_count: number;
  sampled: number;
  with_gps: number;
  with_altitude: number;
  /** Horizontal datum of the EXIF GPS (WGS 84 unless the photos say otherwise). */
  datum: string;
  map_datum: string | null;
  centre: { lat: number; lon: number } | null;
  altitude: { min: number; median: number; max: number } | null;
  /** UTM zone of the photos' mean position: what processing uses unless one is chosen. */
  auto: UtmZoneChoice | null;
  /** Zone chosen for this project, or null for automatic. */
  selected: UtmZoneChoice | null;
  /** What the photo files say about their altitude. */
  height: { source: "parallax3d" | "dji_rtk" | "dji" | "exif"; suggested: PhotoHeightDatum | null; note: string } | null;
};

/** Geotagging inputs the user picked for a project (paths only). */
export type ProjectSessionGnss = {
  ubx_path?: string;
  ubx_paths?: string[];
  rover_obs_path?: string;
  rover_obs_paths?: string[];
  base_obs_path?: string;
  base_obs_paths?: string[];
  nav_path?: string;
  nav_paths?: string[];
  pos_path?: string;
  clicks_csv_paths?: string[];
  dismissed_paths?: string[];
};

export type ProjectSessionRun = {
  status: "finished" | "failed" | "stopped";
  started_at: number | null;
  completed_at: number | null;
  lines: Array<{ level: string; message: string }>;
  saved_at?: string;
};

/** What the user set up for a project, saved with it so reopening restores the screens. */
export type ProjectSession = {
  gnss?: ProjectSessionGnss;
  camera_offset?: { x: string; y: string; z: string };
  kinematic_settings?: Record<string, unknown>;
  last_run?: ProjectSessionRun;
  updated_at?: string | null;
  source?: "saved" | "default";
  /** Saved input files that no longer exist on disk. */
  missing_paths?: string[];
};

export type CapabilityDefinition = {
  id: ActionId;
  name: string;
  status: CapabilityStatus;
  endpoint: string;
  method: "GET" | "POST";
  backendService: string;
  requiredParams: string[];
  optionalParams: string[];
  expectedResponse: string;
  outputArtifacts: string[];
  progressBehavior: string;
  errorBehavior: string;
  invokesFullPipeline: boolean;
  provides?: string[];
};

export type CapabilityManifest = {
  ok: boolean;
  capabilities: Array<{
    id: ActionId;
    available: boolean;
    endpoint: string;
    method: "GET" | "POST";
    service: string;
    full_pipeline: boolean;
    provides?: string[];
  }>;
};

export type ActionParams = {
  create_project: { parent_path: string; project_name: string };
  project_preview: { parent_path: string; project_name: string };
  open_project: { project_path: string; dataset_name: string };
  delete_project: { project_path: string; dataset_name: string };
  recent_projects: undefined;
  import_images: { project_path: string; dataset_name: string; source_folder?: string | null; source_files?: string[]; scan_id?: string };
  remove_images: { project_path: string; dataset_name: string; paths: string[] };
  exclude_images: {
    project_path: string;
    dataset_name: string;
    items: { path: string; reason: string; detail?: string }[];
  };
  restore_excluded_images: { project_path: string; dataset_name: string; names?: string[] | null };
  open_project_folder: { path: string };
  system_metrics: undefined;
  dataset_validation: { project_path: string; dataset_name: string };
  image_scan: { folder?: string; paths?: string[]; include_sharpness?: boolean; scan_id?: string; project_root?: string };
  geotag_preview: {
    image_paths?: string[];
    images_folder?: string;
    ubx_path?: string;
    clicks_csv_path: string;
    pos_path?: string;
    time_offset_sec?: number;
    max_delta_sec?: number;
    auto_ppk?: boolean;
    base_obs?: string;
    gps_folder?: string;
    base_lat?: number;
    base_lon?: number;
    base_alt?: number;
    clicks_csv_paths?: string[];
    pos_paths?: string[];
    ubx_paths?: string[];
  };
  geotag_apply: {
    matches: {
      path: string;
      lat: number;
      lon: number;
      alt?: number | null;
      name?: string;
      click_index?: number | null;
      click_time?: string | null;
      image_time?: string | null;
      delta_sec?: number | null;
      yaw?: number | null;
      pitch?: number | null;
      roll?: number | null;
    }[];
    dataset_dir?: string;
    write_geotxt?: boolean;
    allow_unverified?: boolean;
    copy_tagged?: boolean;
    output_dataset_dir?: string;
    time_alignment?: Record<string, unknown> | null;
  };
  gnss_status: undefined;
  gnss_discovery: { root: string };
  project_timing: { project_path: string; dataset_name: string };
  product_reveal: { project_path: string; dataset_name: string; rel: string };
  product_export: { project_path: string; dataset_name: string; rel: string };
  project_run_summary: { project_path: string; dataset_name: string };
  ubx_to_rinex: { ubx_path: string; output_dir?: string | null };
  drone_ppk: {
    rover_obs: string;
    base_obs: string | null;
    output_dir?: string | null;
    output_name?: string | null;
    base_lat?: number | null;
    base_lon?: number | null;
    base_alt?: number | null;
    base_antenna_height?: number | null;
    rover_nav?: string | null;
    base_nav?: string | null;
    settings?: Record<string, unknown> | null;
  };
  load_trajectory: { pos_path: string };
  static_gnss: { rover_base_dir: string; cors_dir?: string | null; output_dir?: string | null };
  detect_compute: { refresh?: boolean } | undefined;
  filter_pointcloud: {
    input_path: string;
    output_path: string;
    z_min?: number | null;
    z_max?: number | null;
    stride?: number;
    scale?: number;
    prefer_gpu?: boolean;
  };
  run_processing_pipeline: StartPayload;
  stop_processing_pipeline: { project_path?: string; dataset_name?: string } | undefined;
  processing_status: { project_path?: string; dataset_name?: string } | undefined;
  processing_logs: { since: number; project_path?: string; dataset_name?: string };
  processing_jobs: undefined;
  discover_products: { project_path: string; dataset_name: string };
  load_scene: { project_path: string; dataset_name: string };
  contour_sources: { project_path: string; dataset_name: string };
  generate_contours: ContourGeneratePayload;
  sample_elevation: ElevationSamplePayload;
  measure_volume: VolumeMeasurePayload;
  matching_live: MatchingLivePayload;
  camera_info: CameraInfoPayload;
  dense_live: DenseLivePayload;
  open_product: { project_path: string; dataset_name: string; rel: string };
  open_local_ply: { path: string };
  list_gcps: { project_path: string; dataset_name: string };
  gcp_meter: {
    project_path: string;
    dataset_name: string;
    label: string;
    observations: { image_name: string; pixel_x: number; pixel_y: number }[];
    target_accuracy_m?: number | null;
  };
  locate_gcp_point: { project_path: string; dataset_name: string; point: [number, number, number]; limit?: number };
  project_report_data: { project_path: string; dataset_name: string };
  save_gcp: { project_path: string; dataset_name: string; gcp: GcpPoint };
  delete_gcp: { project_path: string; dataset_name: string; label: string };
  import_gcp_file: {
    project_path: string;
    dataset_name: string;
    file_path: string;
    /** Height system of the photos' GPS altitudes; GCP heights are written in the same system. */
    image_height_datum?: PhotoHeightDatum;
    /** Geoid of orthometric photo heights. */
    geoid_model?: GeoidModel;
  };
  get_height_datum: { project_path: string; dataset_name: string };
  get_project_session: { project_path: string; dataset_name: string };
  save_project_session: {
    project_path: string;
    dataset_name: string;
    session: Partial<Pick<ProjectSession, "gnss" | "camera_offset" | "kinematic_settings" | "last_run">>;
  };
  save_height_datum: {
    project_path: string;
    dataset_name: string;
    photo_height_datum: PhotoHeightDatum;
    geoid_model: GeoidModel;
  };
  image_coordinate_info: { project_path: string; dataset_name: string; images_path?: string | null };
  /** epsg null = automatic zone (photos' mean position). */
  save_project_crs: { project_path: string; dataset_name: string; epsg: number | null };
};

export type ActionResults = {
  create_project: { ok: boolean; project: ProjectInfo };
  project_preview: ProjectPreview;
  open_project: { ok: boolean; project: ProjectInfo };
  delete_project: { ok: boolean; deleted: boolean; project_path: string; dataset_name: string; root: string };
  recent_projects: { ok: boolean; projects: ProjectInfo[] };
  /** `limit` is present when the account's photo limit cut the import short. */
  import_images: { ok: boolean; imported: number; paths: string[]; project: ProjectInfo; limit?: { max: number; tier: string; skipped: number; message: string } };
  remove_images: { ok: boolean; removed: number; paths: string[]; items?: string[]; skipped: string[]; failed?: string[]; project: ProjectInfo };
  exclude_images: {
    ok: boolean;
    excluded: number;
    items: { name: string; stored_as: string; reason: string; detail: string; excluded_at: string }[];
    skipped: string[];
    folder: string;
    project: ProjectInfo;
  };
  restore_excluded_images: { ok: boolean; restored: number; names: string[]; project: ProjectInfo };
  open_project_folder: { ok: boolean; path: string };
  system_metrics: SystemMetricsResult;
  dataset_validation: { ok: boolean; message: string; image_count: number; images_path: string | null };
  image_scan: {
    ok: boolean;
    images: ImageScanItem[];
    count: number;
    geotagged_count: number;
    all_geotagged: boolean;
    images_folder: string | null;
    sidecars: { ubx: string | null; clicks_csv: string | null };
  };
  geotag_preview: GeotagPreview;
  geotag_apply: {
    ok: boolean;
    written: number;
    paths: string[];
    errors: { path: string; error: string }[];
    geo_txt: string | null;
    dataset_dir?: string;
    images_dir?: string;
    project_path?: string;
    dataset_name?: string;
    limit?: { max: number; tier: string; skipped: number; message: string };
  };
  gnss_status: {
    ok: boolean;
    ready: boolean;
    convbin: string | null;
    rnx2rtkp: string | null;
    bin_dir: string;
  };
  product_reveal: {
    ok: boolean;
    path: string;
    folder: string;
    /** False on platforms whose file manager can only open the folder. */
    selected: boolean;
  };
  product_export: {
    ok: boolean;
    zip_path: string;
    folder: string;
    file_name: string;
    size_bytes: number;
    files: string[];
    source_path: string;
  };
  project_run_summary: {
    ok: boolean;
    project_path: string;
    dataset_name: string;
    has_outputs: boolean;
    status: "completed" | "not_processed";
    /** Measured wall clock of the run, or nulls when nothing recorded it. */
    processing_time: { seconds: number | null; human: string | null; source: string | null };
    completed_at: { epoch: number | null; source: string | null };
    mesh: { faces: number | null; source: string | null };
    classification: {
      ground: number | null;
      non_ground: number | null;
      total: number | null;
      classified: boolean;
      source: string | null;
    };
  };
  project_timing: {
    ok: boolean;
    project_path: string;
    dataset_name: string;
    runs: number;
    stages: Record<string, number>;
    total_seconds: number;
    last_run_total_seconds: number | null;
    source: "measured" | "none";
  };
  gnss_discovery: {
    ok: boolean;
    root: string;
    gps_dir: string | null;
    rov_base_dir: string | null;
    cors_dir: string | null;
    ubx_files: string[];
    clicks_csv_files: string[];
    obs_files: string[];
    rover_obs_files?: string[];
    base_obs_files?: string[];
    nav_files: string[];
    rinex_files?: string[];
    pos_files?: string[];
    image_folders: string[];
    image_count_guess: number;
  };
  ubx_to_rinex: {
    ok: boolean;
    cached?: boolean;
    obs_file: string;
    nav_file: string | null;
    output_dir: string;
    obs_files: string[];
    nav_files: string[];
    message?: string;
  };
  drone_ppk: {
    ok: boolean;
    cached?: boolean;
    pos_file: string;
    events_file?: string | null;
    events_count?: number;
    output_dir?: string;
    epoch_count: number;
    fix_percent?: number | null;
    message?: string;
    /** Fix rate of the per-photo camera event positions. */
    events_fix_percent?: number | null;
    ppk_profile?: string | null;
    ppk_profile_label?: string | null;
    ppk_algorithm?: string[];
    ppk_solver?: string | null;
    base_position_source?: string | null;
    base_position_description?: string | null;
    ppk_warnings?: string[];
    ppk_attempts?: number;
  };
  load_trajectory: GnssTrajectory;
  static_gnss: {
    ok: boolean;
    mode: string;
    lat: number;
    lon: number;
    alt: number;
    q?: number | null;
    rover_obs?: string | null;
    base_obs?: string | null;
    pos_file?: string | null;
    message?: string;
  };
  detect_compute: ComputeProfile;
  filter_pointcloud: Record<string, unknown>;
  run_processing_pipeline: { ok: boolean; status: JobStatus };
  stop_processing_pipeline: { ok: boolean; status: JobStatus };
  processing_status: { status: JobStatus; running: boolean; exit_code: number | null; log_count: number };
  processing_logs: { lines: { seq: number; line: string }[]; next: number; status: JobStatus };
  processing_jobs: { ok: boolean; max_parallel: number; running: number; jobs: ProcessingJob[] };
  discover_products: { ok: boolean; valid: boolean; message: string | null; products: ProductScene["products"] };
  load_scene: ProductScene;
  contour_sources: ContourSourcesResult;
  generate_contours: ContourGenerateResult;
  sample_elevation: ElevationSampleResult;
  measure_volume: VolumeMeasureResult;
  matching_live: MatchingLiveResult;
  camera_info: CameraInfoResult;
  dense_live: DenseLiveResult;
  list_gcps: GcpProjectData;
  gcp_meter: GcpMeterResult;
  locate_gcp_point: { ok: boolean; point: number[]; observations: { image_name: string; pixel_x: number; pixel_y: number }[] };
  project_report_data: ReportData;
  save_gcp: GcpProjectData;
  delete_gcp: GcpProjectData;
  import_gcp_file: GcpProjectData & {
    imported_count: number;
    skipped_rows: number;
    height_datum?: {
      photo_height_datum: PhotoHeightDatum;
      photo_geoid_model?: GeoidModel | null;
      photo_height_system?: string;
      file_geoid_model?: string | null;
      file_elevation_column: string | null;
      file_ellipsoidal_column: string | null;
      file_elevation_datum: "ellipsoidal" | "orthometric" | "unknown";
      geoid_model: string | null;
      geoid_undulation_m: number | null;
      geoid_undulation_source: "file" | "geoid_grid" | null;
      height_sources: Record<string, number>;
    };
    crs?: {
      projection: string;
      utm_zone: string;
      zone_source: string;
      file_crs: string | null;
      easting_northing_zone: string | null;
      easting_northing_vs_lat_lon_m: number | null;
      easting_northing_zone_assumed: boolean;
      lat_lon_used_instead_of_easting_northing: boolean;
      gcp_to_photo_gps_distance_m: number | null;
    };
    warnings?: string[];
  };
  get_height_datum: HeightDatumSetting;
  save_height_datum: HeightDatumSetting;
  image_coordinate_info: ImageCoordinateInfo;
  save_project_crs: { ok: boolean; selected: UtmZoneChoice | null };
  get_project_session: ProjectSession;
  save_project_session: ProjectSession;
  open_product: string;
  open_local_ply: string;
};

export type GnssTrajectoryPoint = {
  time: string;
  lat: number;
  lon: number;
  alt: number;
  quality: number | null;
};

export type GnssTrajectory = {
  ok: boolean;
  pos_path: string;
  points: GnssTrajectoryPoint[];
  point_count: number;
  display_point_count: number;
  fix_count: number;
  float_count: number;
  fix_percent: number | null;
  float_percent: number | null;
  distance_km: number | null;
  start_time: string | null;
  end_time: string | null;
  /** Height system of the points' alt ("ellipsoidal" / "orthometric"), from the .pos header; null when not stated. */
  height_ref?: string | null;
  /** Time system of the point times (GPST / UTC). */
  time_system?: string | null;
};

export type ProjectInfo = {
  project_path: string;
  dataset_name: string;
  root: string;
  images_path: string | null;
  image_count: number;
  geotagged_count: number;
  coordinate_system: string | null;
  created: string | null;
  modified: string | null;
  last_opened?: string | null;
  valid: boolean;
  products: ProductScene["products"];
  /** Folders the photos were added from: one per flight, with the project copies still there. */
  source_folders?: { path: string; added?: string | null; count: number; files: string[] }[];
};

export type ProjectPreview = {
  ok: boolean;
  valid: boolean;
  status: string;
  message: string;
  messages: string[];
  parent_path: string;
  project_name: string;
  project_root: string;
  exists: boolean;
  free_space_gb: number | null;
  structure: {
    id: string;
    label: string;
    count: number;
    exists: boolean;
    paths: string[];
  }[];
};

export type SystemMetricsResult = {
  ok: boolean;
  engine_ready: boolean;
  engine_message?: string | null;
  metrics: {
    updated_at?: string | null;
    cpu_percent: number | null;
    ram_percent: number | null;
    disk_percent: number | null;
    disk_label: string | null;
    disks?: {
      label: string;
      percent: number | null;
      used_gb?: number | null;
      total_gb?: number | null;
    }[];
    gpu_percent: number | null;
    gpu_name: string | null;
    gpu_available?: boolean;
  };
};

export type ActionHandler<T extends ActionId> = (
  params: ActionParams[T],
) => Promise<ActionResults[T]>;

export type ActionRegistry = {
  [K in ActionId]: {
    capability: CapabilityDefinition;
    run: ActionHandler<K>;
  };
};

export type { ComputeMode };

type Num = number | null;
type Xyz = { x: Num; y: Num; z: Num };
type ErrStats = { mean?: Xyz; std?: Xyz; error?: Xyz; average_error?: Num; ce90?: Num; le90?: Num } | null;
type CamValues = Record<string, number | string | null>;
/** What odm_report/stats.json + the residual CSVs hold; every block is null/empty when the run did not write it. */
export type ReportData = {
  ok: boolean;
  project_path: string;
  dataset_name: string;
  stats: {
    processing_statistics?: { steps_times?: Record<string, number>; date?: string; start_date?: string; end_date?: string; area?: number } | null;
    odm_processing_statistics?: { total_time?: number; total_time_human?: string; average_gsd?: number | null } | null;
    features_statistics?: { detected_features?: { min: number; max: number; mean: number; median: number }; reconstructed_features?: { min: number; max: number; mean: number; median: number } } | null;
    reconstruction_statistics?: {
      components?: number; has_gps?: boolean; has_gcp?: boolean;
      initial_points_count?: number; initial_shots_count?: number;
      reconstructed_points_count?: number; reconstructed_shots_count?: number;
      observations_count?: number; average_track_length?: number; average_track_length_over_two?: number;
      histogram_track_length?: Record<string, number>;
      reprojection_error_pixels?: number; reprojection_error_normalized?: number;
      reprojection_histogram_pixels?: [number[], number[]];
    } | null;
    camera_errors?: Record<string, { initial_values?: CamValues; optimized_values?: CamValues }> | null;
    gps_errors?: ErrStats;
    gcp_errors?: ErrStats;
    point_cloud_statistics?: { dense?: boolean; stats?: unknown } | null;
  } | null;
  gps: {
    rows: { image_name: string; gps_x: Num; gps_y: Num; gps_z: Num; dx: Num; dy: Num; dz: Num; horizontal_error: Num; total_3d_error: Num; gps_inlier: boolean | null; inlier_confidence: Num }[];
    summary: { total_images?: number; gps_accepted?: number; gps_rejected?: number; gcp_controlled?: boolean; all_images?: { rms?: { x?: number; y?: number; z?: number; horizontal?: number; total_3d?: number } }; accepted_images?: { rms?: { x?: number; y?: number; z?: number; horizontal?: number; total_3d?: number } } } | null;
  };
  gcp: {
    rows: { gcp_id: string; survey_x: Num; survey_y: Num; survey_z: Num; dx: Num; dy: Num; dz: Num; horizontal_error: Num; total_3d_error: Num; observations_count: Num; gcp_inlier: boolean | null }[];
    summary: { total_gcps?: number; gcp_accepted?: number; gcp_rejected?: number; all_gcps?: { rms?: { x?: number; y?: number; z?: number; horizontal?: number; total_3d?: number } } } | null;
  };
};

/** Results -> Volume tool: base surface under the drawn polygon. */
export type VolumeBase = "triangulated" | "lowest" | "average" | "custom";
export type VolumeMeasurePayload = {
  project_path: string;
  dataset_name: string;
  /** Polygon corners in the raster's map coordinates. */
  polygon: number[][];
  source: "dsm" | "dtm";
  base: VolumeBase;
  base_elevation?: number | null;
};
export type VolumeMeasureResult = {
  ok: boolean;
  source: string;
  base: VolumeBase;
  base_elevation: number | null;
  cut_m3: number;
  fill_m3: number;
  net_m3: number;
  area_m2: number;
  covered_area_m2: number;
  coverage_percent: number;
  cell_size_m: number;
  cells: number;
  downsampled: boolean;
  corners_with_height: number;
  corner_count: number;
  min_elevation: number;
  max_elevation: number;
  note: string | null;
};

/** Process screen -> live view of the matching stage: pairs the matcher has finished so far. */
export type MatchingLivePayload = { project_path: string; dataset_name: string; cursor?: number; epoch?: number };
export type MatchingLiveResult = {
  ok: boolean;
  /** false until the matcher's database exists */
  available: boolean;
  busy: boolean;
  /** changes when the database was rebuilt (new run); then pairs start again from 0 */
  epoch: number;
  cursor: number;
  total_pairs: number;
  /** photo names (sorted); sent when the epoch is new to the caller */
  images: string[] | null;
  /** candidate pairs [a, b] as indexes into images; sent with images (empty when there are too many) */
  candidates: number[][] | null;
  /** newly finished pairs: [a, b, verified_matches, raw_matches] */
  pairs: number[][];
  strong: number;
  weak: number;
  failed: number;
};

/** Process 3D view: one camera's real reconstruction data. Fields the run did not write are absent. */
export type CameraInfoPayload = { project_path: string; dataset_name: string; image: string };
export type CameraResidual = { dx: number; dy: number; dz: number; horizontal: number; total: number };
export type CameraInfoResult = {
  ok: boolean;
  image: string;
  /** coordinate frame of the positions, e.g. "EPSG:32643" or "local (reconstruction)" */
  frame?: { crs: string | null; units: string };
  optimized_position?: number[];
  gps_position?: number[];
  /** optimized minus GPS position, metres */
  gps_residual?: CameraResidual;
  gps_inlier?: boolean;
  focal_px?: number;
  principal_point_px?: number[];
  distortion?: number[];
  calibration_size_px?: number[];
  image_size_px?: number[];
  exif?: { make?: string; model?: string; focal?: number; f35?: number };
  keypoints?: number;
  pairs_checked?: number;
  pairs_matched?: number;
  raw_matches?: number;
  verified_matches?: number;
};

/** Process 3D view: real dense points the fusion step has written so far (an even sample of each photo's points). */
export type DenseLivePayload = { project_path: string; dataset_name: string; seen: string[] };
export type DenseLiveResult = {
  ok: boolean;
  available: boolean;
  /** newly finished photos: file name, real kept points, sampled xyz (3D-view frame) and rgb */
  photos: Array<{ file: string; points: number; xyz: number[]; rgb: number[] }>;
  pending: number;
};

/** One processing run (/api/jobs): up to 3 run at the same time, one per project. */
export type ProcessingJob = {
  project_path: string;
  dataset_name: string;
  status: JobStatus;
  running: boolean;
  exit_code: number | null;
  step: string;
  started: number;
  ended: number | null;
  log_count: number;
};
