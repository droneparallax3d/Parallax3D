// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Shared domain types for Parallax3D UI. */

export type JobStatus = "idle" | "running" | "finished" | "failed" | "stopping";
export type ComputeMode = "auto" | "cpu" | "gpu";

export type EngineDevice = {
  name: string;
  vendor: string;
  backend: string;
  usable_for_processing: boolean;
  reason: string;
};

export type GeneralEngineState = {
  ok?: boolean;
  requested_mode: ComputeMode;
  effective_mode: "cpu" | "gpu";
  pipeline_compute_mode: "cpu" | "gpu";
  status: string;
  active_device: EngineDevice | null;
  devices: EngineDevice[];
  accelerator_plan?: unknown;
  fallback_reason?: string | null;
  detail?: string;
  processing_running?: boolean;
};

export type StartPayload = {
  project_path: string;
  dataset_name: string;
  dsm: boolean;
  dtm: boolean;
  fast_orthophoto: boolean;
  skip_orthophoto?: boolean;
  skip_contours?: boolean;
  orthophoto_resolution: number;
  pc_quality: "ultra" | "high" | "medium" | "low" | "lowest";
  compute_mode: ComputeMode;
  /** Processing Pipeline output checkboxes; decides what the backend builds. */
  outputs?: Record<string, boolean>;
  /** Processing options screen: every value and the keys the user changed (null = all defaults). */
  processing_options?: { values: Record<string, unknown>; changed: string[] } | null;
};

export type ImageScanItem = {
  path: string;
  name: string;
  has_gps: boolean;
  datetime: string | null;
  lat: number | null;
  lon: number | null;
  alt: number | null;
  error: string | null;
  file_size?: number | null;
  width?: number | null;
  height?: number | null;
  make?: string | null;
  camera?: string | null;
  focal_length?: number | null;
  sharpness_score?: number | null;
  sharpness_status?: "GOOD" | "BLUR_SUSPECTED" | "VERY_BLURRY" | null;
};

export type GeotagMatch = {
  path: string;
  name: string;
  click_index: number;
  click_time: string;
  image_time: string;
  delta_sec: number;
  lat: number;
  lon: number;
  alt: number;
  yaw?: number | null;
  pitch?: number | null;
  roll?: number | null;
  /** camera_event | trajectory_at_click_time | trajectory */
  position_source?: string;
};

/** What the geotagger decided about clocks (backend geotag/time_systems.py). */
export type GeotagTimeAlignment = {
  reference_time?: string;
  event_track?: boolean;
  event_pairing?: boolean;
  click_shift_applied_sec?: number;
  click_offset?: {
    estimated: boolean;
    offset_sec: number;
    support: number;
    clicks: number;
    events: number;
    residual_spread_sec?: number | null;
    reason?: string;
  };
  click_offset_meaning?: string;
  gps_minus_utc_sec?: number | null;
  click_log_time_system?: string;
  click_log_time_system_source?: string;
  position_files?: {
    path: string;
    time_system: string;
    time_system_source: string;
    converted_to_utc_sec: number;
    epochs?: number;
  }[];
  position_sources?: Record<string, number>;
  clicks_without_event?: number;
  trajectory_fallback?: number;
  warnings?: string[];
  [key: string]: unknown;
};

export type GeotagExclusionItem = {
  path: string;
  name: string;
  reason: "ground" | "duplicate" | "no_position" | string;
  detail?: string;
};

export type GeotagExclusions = {
  items: GeotagExclusionItem[];
  auto_exclude: boolean;
  notes?: string[];
  ground_reference_m?: number | null;
  flight_height_m?: number | null;
};

export type UnmatchedImage = {
  path: string;
  name: string;
  reason: string;
  image_time: string | null;
  nearest_delta_sec?: number | null;
  click_time?: string;
};

export type OrphanClick = {
  click_index: number;
  image_number: number | null;
  click_time: string;
  gps_time_raw: string;
  has_gps: boolean;
  lat: number | null;
  lon: number | null;
  alt: number | null;
  reason: string;
};

export type GeotagPreview = {
  ok: boolean;
  matched: GeotagMatch[];
  unmatched_images: UnmatchedImage[];
  orphan_clicks: OrphanClick[];
  verification?: {
    checked_pairs: number;
    correlation?: number | null;
    drift_sec?: number | null;
    max_interval_error_sec?: number | null;
    ok: boolean;
    reason?: string;
    warning?: string;
    matched_images?: number;
  };
  stats: {
    images: number;
    clicks: number;
    track_points: number;
    matched: number;
    unmatched_images: number;
    orphan_clicks: number;
  };
  clicks_csv_paths?: string[];
  pos_paths?: string[];
  ubx_paths?: string[];
  track_source?: string;
  time_alignment?: GeotagTimeAlignment;
  /** Shots the geotagger recommends setting aside (ground / duplicate / no position). */
  exclusions?: GeotagExclusions;
  auto_ppk?: {
    logs?: { ubx: string; pos?: string; created?: boolean; message?: string }[];
    pos_files?: string[];
  };
};

export type FolderPick = {
  project_path: string;
  dataset_name: string;
  images_path: string | null;
  has_products?: boolean;
  image_files?: string[] | null;
};

/** Shared shape for the DSM and DTM colorized-preview info blocks -- same
 * make_dsm_preview() backend function serves both rasters. */
export type RasterPreviewInfo = {
  width: number;
  height: number;
  preview_width: number;
  preview_height: number;
  /** 2nd/98th-percentile-clipped range used only for the preview color ramp
   * -- not the raster's true min/max (see the matching *_stats field). */
  min_elevation?: number | null;
  max_elevation?: number | null;
  bounds?: {
    left: number;
    right: number;
    top: number;
    bottom: number;
  } | null;
  has_alpha?: boolean;
  /** Real ground sample distance of this raster's own pixels (meters). */
  pixel_size_m?: number | null;
};

/** Shared shape for real, non-percentile-clipped raster elevation
 * statistics -- same compute_dtm_statistics() backend function serves both
 * the DSM and DTM rasters (see dsm_stats / dtm_stats below). */
export type RasterStats = {
  min_elevation?: number | null;
  max_elevation?: number | null;
  mean_elevation?: number | null;
  median_elevation?: number | null;
  std_elevation?: number | null;
  total_area_m2?: number | null;
};

/** CRS as read from the elevation raster itself (never assumed). */
export type ContourCrs = {
  wkt?: string | null;
  epsg?: number | null;
  name?: string | null;
  is_projected?: boolean | null;
  units?: string | null;
  units_to_meter?: number | null;
};

export type ContourExtent = { left: number; right: number; top: number; bottom: number };

/** One elevation raster this project actually produced (odm_dem/dtm.tif or
 * dsm.tif), with the real statistics the Contours screen shows and uses to
 * suggest an interval. `available: false` means the file exists but could not
 * be read — `error` says why. */
export type ElevationSource = {
  key: string;
  label: string;
  path: string;
  available: boolean;
  error?: string | null;
  width?: number;
  height?: number;
  pixel_width?: number;
  pixel_height?: number;
  nodata?: number | null;
  valid_percent?: number | null;
  min_elevation?: number;
  max_elevation?: number;
  mean_elevation?: number;
  std_elevation?: number;
  elevation_range?: number;
  crs?: ContourCrs;
  extent?: ContourExtent;
  extent_wgs84?: ContourExtent | null;
  suggested_interval?: number | null;
  file_size_bytes?: number;
  modified_at?: number;
};

/** The odm_contours.json sidecar written next to the generated contours:
 * which raster they came from, the parameters actually used, what came out,
 * and the validation that was run against the written files. */
export type ContourMetadata = {
  generated_at?: string;
  elapsed_seconds?: number;
  algorithm?: string;
  gdal_version?: string;
  source?: {
    product?: string;
    path?: string;
    name?: string;
    width?: number;
    height?: number;
    pixel_width?: number;
    pixel_height?: number;
    pixel_size_m?: number | null;
    nodata?: number | null;
    valid_percent?: number | null;
    min_elevation?: number;
    max_elevation?: number;
    mean_elevation?: number;
    std_elevation?: number;
    extent?: ContourExtent;
    crs?: ContourCrs;
  };
  parameters?: {
    interval?: number;
    interval_m?: number;
    interval_mode?: string;
    base_elevation?: number;
    base_elevation_m?: number;
    index_interval?: number;
    index_interval_m?: number;
    index_interval_mode?: string;
    min_length?: number;
    min_length_m?: number;
    min_length_mode?: string;
    smoothing?: number;
    units?: string;
  };
  result?: {
    total_contours?: number;
    index_contours?: number;
    intermediate_contours?: number;
    distinct_levels?: number;
    min_elevation?: number;
    max_elevation?: number;
    total_length_m?: number;
    traced_lines?: number;
    dropped_short?: number;
    dropped_degenerate?: number;
    extent?: ContourExtent | null;
  };
  outputs?: { geojson?: string; gpkg?: string; metadata?: string };
  gpkg_error?: string | null;
  validation?: {
    ok?: boolean;
    extent_within_raster?: boolean | null;
    elevations_within_raster_range?: boolean;
    crs_preserved?: boolean;
    geojson?: { readable?: boolean; features?: number; count_matches?: boolean; error?: string };
    gpkg?: {
      readable?: boolean;
      features?: number;
      count_matches?: boolean;
      srs?: string | null;
      srs_epsg?: string | null;
      invalid_geometries?: number;
      error?: string;
    };
  };
};

/** Shaded-relief preview rendered from the project's real DEM, used as the
 * Contours map's terrain base layer. */
export type HillshadeInfo = {
  path?: string;
  source?: string;
  product?: string;
  width?: number;
  height?: number;
  preview_width?: number | null;
  preview_height?: number | null;
  azimuth?: number;
  altitude?: number;
  z_factor?: number;
  bounds?: ContourExtent | null;
  has_alpha?: boolean;
  pixel_size_m?: number | null;
  cached?: boolean;
};

export type ElevationSamplePayload = {
  project_path: string;
  dataset_name: string;
  x: number;
  y: number;
  source?: "auto" | "dtm" | "dsm";
};

export type ElevationSampleResult = {
  ok: boolean;
  /** Null when the point is outside the raster or on NoData. */
  elevation: number | null;
  source: string;
  x: number;
  y: number;
};

/** Measured per-stage runtimes taken from this project's own completed runs.
 * `source` is "none" when the project has no benchmark.txt yet -- there is
 * nothing measured to scale against, and the UI must say the estimate is
 * unavailable rather than invent one. */
export type ProjectTiming = {
  ok: boolean;
  project_path: string;
  dataset_name: string;
  /** Completed runs the averages were built from (0 = no history). */
  runs: number;
  /** Backend stage name -> mean seconds across those runs. */
  stages: Record<string, number>;
  /** Sum of `stages` -- expected wall-clock of one full run. */
  total_seconds: number;
  last_run_total_seconds: number | null;
  source: "measured" | "none";
};

export type ContourSourcesResult = {
  ok: boolean;
  dataset_root: string;
  sources: ElevationSource[];
  existing?: ContourMetadata | null;
  contours_path?: string | null;
};

export type ContourGeneratePayload = {
  project_path: string;
  dataset_name: string;
  /** "auto" prefers the DTM (bare earth) and falls back to the DSM. */
  source?: "auto" | "dtm" | "dsm";
  /** Omitted = Automatic: derived from this raster's own elevation range. */
  interval?: number | null;
  base_elevation?: number;
  index_interval?: number | null;
  min_length?: number | null;
  smoothing?: number;
  units?: "m" | "ft";
};

export type ContourGenerateResult = { ok: boolean; result: ContourMetadata };

/** Calibrated intrinsics per camera model, as solved by the reconstruction. */
export type SceneCameraModel = {
  projection_type?: string | null;
  width?: number | null;
  height?: number | null;
  focal_x?: number | null;
  focal_y?: number | null;
  c_x?: number | null;
  c_y?: number | null;
  aspect?: number | null;
};

/** Facts about the browser-sized copy of the real dense cloud. */
export type DensePreviewInfo = {
  path?: string;
  source?: string;
  source_points?: number;
  preview_points?: number;
  stride?: number;
  has_color?: boolean;
  /** Point size, in metres, MEASURED to close this cloud's own gaps -- the
   * knee of its coverage curve. Absent when the cloud was too small to
   * measure, in which case the viewer falls back to its spacing estimate. */
  coverage_point_size_m?: number;
  coverage_multiple?: number;
  coverage_fraction?: number;
  coverage_plateau?: number;
  mean_spacing_m?: number;
  footprint_fraction?: number;
  cached?: boolean;
  bounds?: { min: [number, number, number]; max: [number, number, number] };
  file_size_bytes?: number;
};

export type ModelGeoref = {
  zone: number;
  hemisphere: "N" | "S";
  offset_e: number;
  offset_n: number;
  /** e.g. "MSL (EGM2008)" or "ellipsoidal (WGS 84)". */
  height_label: string;
};

export type ProductScene = {
  ok: boolean;
  cameras: {
    id: string;
    x: number;
    y: number;
    z: number;
    dir?: number[];
    lon?: number;
    lat?: number;
    alt?: number;
    /** Real absolute path to the source image (only set when the backend
     * verified the file exists) -- used to texture the RayCloud camera
     * glyph with the actual photo thumbnail. */
    image_path?: string;
    /** Real raw EXIF GPS position (the drone's original onboard GPS fix),
     * converted into the same local topocentric frame as x/y/z -- present
     * only when reference_lla.json + this image's EXIF GPS were both
     * resolvable. RayCloud's blue dot; x/y/z (bundle-adjusted) is the green
     * dot -- the line between them is the real GPS correction. */
    gps_x?: number;
    gps_y?: number;
    gps_z?: number;
    gps_lat?: number;
    gps_lon?: number;
    gps_alt?: number;
    /** Camera center in the GEOREFERENCED raster's own CRS (the same space as
     * dsm_info.bounds / ortho_info.bounds), as opposed to x/y/z which are
     * OpenSfM's local topocentric metres. Set by the backend only when
     * reference_lla and a georeferenced product both resolved -- the DSM/DTM
     * map needs these to place the "Image Locations" markers. */
    map_x?: number;
    map_y?: number;
  }[];
  path: number[][];
  sparse_points: {
    x: number;
    y: number;
    z: number;
    r?: number;
    g?: number;
    b?: number;
  }[];
  count_cameras: number;
  count_points: number;
  products: {
    point_cloud?: string | null;
    dense_ply?: string | null;
    orthophoto?: string | null;
    orthophoto_preview?: string | null;
    area_preview?: string | null;
    reconstruction?: string | null;
    geo_txt?: string | null;
    report?: string | null;
    dsm?: string | null;
    dtm?: string | null;
    mesh?: string | null;
    textured_model?: string | null;
    contours?: string | null;
    has_3d?: boolean;
    has_2d?: boolean;
    has_path?: boolean;
    point_count?: number | null;
    dense?: boolean;
  };
  source?: string;
  sparse_ply_url?: string | null;
  dense_ply_url?: string | null;
  point_cloud_url?: string | null;
  mesh_url?: string | null;
  report_url?: string | null;
  ortho_preview_url?: string | null;
  ortho_info?: {
    width: number;
    height: number;
    preview_width: number;
    preview_height: number;
    world_width: number;
    world_height: number;
    bounds?: {
      left: number;
      right: number;
      top: number;
      bottom: number;
    } | null;
    has_alpha?: boolean;
    /** Real orthophoto file stat, in bytes / epoch seconds (os.path.getsize
     * / os.path.getmtime on the actual output file). */
    file_size_bytes?: number | null;
    modified_at?: number | null;
  } | null;
  ortho_error?: string | null;
  dsm_preview_url?: string | null;
  dsm_info?: RasterPreviewInfo | null;
  dsm_error?: string | null;
  /** True (non-percentile-clipped) elevation stats for the DSM raster --
   * distinct from dsm_info's min/max, which is only a 2nd/98th-percentile
   * stretch for the preview color ramp. Same compute_dtm_statistics
   * function as dtm_stats, just run against the DSM path. */
  dsm_stats?: RasterStats | null;
  dsm_stats_error?: string | null;
  /** DSM/DTM screen's "DTM" layer -- a real colorized preview of the actual
   * DTM raster (generated the same way as dsm_preview_url/dsm_info). */
  dtm_preview_url?: string | null;
  dtm_info?: RasterPreviewInfo | null;
  dtm_preview_error?: string | null;
  contours_url?: string | null;
  contours_stats?: {
    format?: string | null;
    total_contours?: number | null;
    min_elevation?: number | null;
    max_elevation?: number | null;
    contour_interval_m?: number | null;
    total_length_m?: number | null;
  } | null;
  contours_error?: string | null;
  /** Generation metadata for the contours currently on disk (source raster,
   * CRS, parameters used, index/intermediate split, validation). Null for
   * contour files produced before this sidecar existed. */
  contours_meta?: ContourMetadata | null;
  /** Terrain (hillshade) base layer for the Contours map, rendered from the
   * real DTM (or DSM when there is no DTM). */
  /** Calibrated intrinsics keyed by camera-model id, for real frustums. */
  camera_models?: Record<string, SceneCameraModel> | null;
  /** Decimated copy of the actual dense cloud, sized for the viewer. */
  /** Browser-sized glTF copy of the real textured model (see
   * mapping/products/textured_model.py). Null when the run produced no
   * textured model, or when the copy could not be built. */
  textured_model_url?: string | null;
  textured_model_info?: {
    faces?: number;
    vertices?: number;
    textures?: number;
    texture_size?: number;
    file_size_bytes?: number;
    cached?: boolean;
  } | null;
  textured_model_error?: string | null;
  dense_preview_url?: string | null;
  dense_preview_info?: DensePreviewInfo | null;
  /** How the 3D model's coordinates map to the world: model x/y plus this
   * offset are UTM easting/northing in the given WGS 84 zone; model z is the
   * height. Null when the project has no georeferencing file. */
  model_georef?: ModelGeoref | null;
  dense_preview_error?: string | null;
  hillshade_preview_url?: string | null;
  hillshade_info?: HillshadeInfo | null;
  hillshade_error?: string | null;
  dtm_stats?: RasterStats | null;
  dtm_stats_error?: string | null;
  /** Real per-product file size (bytes) / modified time (epoch seconds),
   * keyed by the same product keys as `products` -- os.path.getsize /
   * getmtime on the actual output file, generalized from ortho_info's
   * file_size_bytes/modified_at for the Reports screen's deliverables list. */
  product_stats?: Record<string, { file_size_bytes?: number | null; modified_at?: number | null }> | null;
  quality?: {
    reprojection_error_pixels?: number | null;
    reprojection_error_normalized?: number | null;
    has_gcp?: boolean | null;
    reconstructed_points_count?: number | null;
    reconstructed_shots_count?: number | null;
    gcp_count?: number | null;
    gcp_rms_3d_m?: number | null;
    gcp_rms_horizontal_m?: number | null;
    gcp_rms_z_m?: number | null;
  } | null;
};

export type GcpObservation = {
  image_name: string;
  pixel_x: number;
  pixel_y: number;
};

export type GcpPoint = {
  label: string;
  x: number;
  y: number;
  z: number;
  accuracy_horizontal?: number | null;
  accuracy_vertical?: number | null;
  observations: GcpObservation[];
  /** The observations are only suggestions where to look (no mark placed yet). */
  suggested?: boolean;
};

export type GcpProjectData = {
  ok: boolean;
  projection: string;
  gcps: GcpPoint[];
  source_file: string;
  exists: boolean;
  project_path: string;
  dataset_name: string;
  dataset_root: string;
  images_path: string;
  /** How each image mark was made, per GCP label then image name:
   * "manual" (placed by the user) | "propagated" (follows the user's marks)
   * | "projected" (suggestion only). */
  mark_status?: Record<string, Record<string, string>>;
  /** Returned by a save: how many photos followed the user's marks. */
  propagation?: { label: string; manual: number; propagated: number; image_matched?: number };
  /** Accuracy of each GCP in the last processed run (null before any run
   * with GCPs). */
  residuals?: Record<string, GcpResidual> | null;
  /** Where each GCP sits in the model's own coordinates (the 3D viewer's
   * frame): surveyed position, and where its image marks triangulate to. */
  positions?: {
    frame: string;
    vertical_offset_m: number;
    height_shifted: boolean;
    points: Record<string, {
      survey: [number, number, number];
      marked: [number, number, number] | null;
      marks_used: number;
      marked_to_survey_m?: number;
      /** How far the surveyed point floats above the pinned point (m). */
      height_to_survey_m?: number;
    }>;
  } | null;
  residuals_summary?: {
    count: number;
    rms_x_m: number | null;
    rms_y_m: number | null;
    rms_z_m: number | null;
    rms_horizontal_m: number | null;
    rms_3d_m: number | null;
    mean_reprojection_px: number | null;
    /** The GCPs were edited after that run. */
    stale: boolean;
  } | null;
};

export type GcpResidual = {
  dx_m: number;
  dy_m: number;
  dz_m: number;
  horizontal_m: number;
  error_3d_m: number;
  marks_used: number;
  mean_reprojection_px: number | null;
  /** Pixel distance between each mark and the reprojected survey point. */
  images: Record<string, number>;
};

export type ComputeProfile = {
  ok: boolean;
  mode: string;
  gpu_available: boolean;
  gpu_name: string | null;
  gpu_devices?: {
    name: string;
    vendor: string;
    backend: string;
    usable_for_processing: boolean;
    reason: string;
  }[];
  processing_accelerator?: {
    name: string;
    vendor: string;
    backend: string;
    usable_for_processing: boolean;
    reason: string;
  } | null;
  general_engine?: {
    mode: string;
    selected: {
      name: string;
      vendor: string;
      backend: string;
      usable_for_processing: boolean;
      reason: string;
    } | null;
    devices: {
      name: string;
      vendor: string;
      backend: string;
      usable_for_processing: boolean;
      reason: string;
    }[];
    cpu_fallback: boolean;
    detail: string;
  };
  docker_ok: boolean;
  docker_allowed?: boolean;
  docker_gpu: boolean;
  docker_image: string | null;
  local_ready?: boolean;
  engine_ready: boolean;
  engine_message: string | null;
  detail?: string;
};

export type UpdateStatus = {
  ok: boolean;
  current_version: string;
  latest_version: string | null;
  update_available: boolean;
  days_remaining: number | null;
  must_update: boolean;
  download_url: string | null;
  release_notes: string | null;
};

export type AuthState =
  | "signed_out"
  | "needs_purpose"
  | "setup"
  | "pending"
  | "approved"
  | "revoked"
  | "device_limit"
  | "offline_expired"
  | "update_required"
  | "terms_required"
  | "error";

export type AuthStatus = {
  ok: boolean;
  signed_in: boolean;
  state: AuthState;
  allowed: boolean;
  message: string;
  email: string | null;
  role: string | null;
  purpose: string | null;
  country: string | null;
  device_count: number | null;
  max_devices: number | null;
  /** Photos per dataset this account may use (the admin can change it). */
  image_limit: number | null;
  requested_use: "individual" | "commercial" | null;
  offline: boolean;
  grace_days_left: number | null;
  checked_at: string | null;
  machine_id: string;
  device_name: string;
  providers: string[];
  email_login: boolean;
  login: { in_progress: boolean; provider: string | null; error: string | null };
};
