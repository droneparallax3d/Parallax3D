// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** GNSS domain API — Static + Drone PPK. */

import { readError } from "../shared/api/client";

export { browseDirectoryNative, browseFolderNative, browseObsFileNative, browseObsFilesNative } from "../shared/api/client";

export async function gnssStatus() {
  const res = await fetch("/api/gnss/status");
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    ready: boolean;
    convbin: string | null;
    rnx2rtkp: string | null;
    bin_dir: string;
  }>;
}

export async function gnssDiscover(root: string) {
  const res = await fetch("/api/gnss/discover", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ root }),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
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
  }>;
}

export async function gnssStaticRun(payload: {
  rover_base_dir: string;
  cors_dir?: string | null;
  output_dir?: string | null;
}) {
  const res = await fetch("/api/gnss/static/run", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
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
  }>;
}

export async function gnssUbxToRinex(payload: { ubx_path: string; output_dir?: string | null }) {
  const res = await fetch("/api/gnss/drone/ubx-to-rinex", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    cached?: boolean;
    obs_file: string;
    nav_file: string | null;
    output_dir: string;
    obs_files: string[];
    nav_files: string[];
    message?: string;
  }>;
}

export async function gnssDronePpk(payload: {
  rover_obs: string;
  /** null only with settings.use_base_observations = false (rover-only). */
  base_obs: string | null;
  output_dir?: string | null;
  output_name?: string | null;
  base_lat?: number | null;
  base_lon?: number | null;
  base_alt?: number | null;
  rover_nav?: string | null;
  base_nav?: string | null;
  settings?: Record<string, unknown> | null;
}) {
  const res = await fetch("/api/gnss/drone/ppk", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    cached?: boolean;
    pos_file: string;
    epoch_count: number;
    message?: string;
  }>;
}

export async function gnssTrajectory(payload: { pos_path: string }) {
  const res = await fetch("/api/gnss/trajectory", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    pos_path: string;
    points: Array<{ time: string; lat: number; lon: number; alt: number; quality: number | null }>;
    point_count: number;
    display_point_count: number;
    fix_count: number;
    float_count: number;
    fix_percent: number | null;
    float_percent: number | null;
    distance_km: number | null;
    start_time: string | null;
    end_time: string | null;
  }>;
}

/** Base RINEX header position (read-only) for the standard Base card. */
export type GnssBaseStation = {
  ok: boolean;
  obs_path: string;
  has_position: boolean;
  x: number | null;
  y: number | null;
  z: number | null;
  lat: number | null;
  lon: number | null;
  height: number | null;
  antenna_height: number;
  delta_east: number;
  delta_north: number;
  receiver: string;
  antenna: string;
  marker: string;
};

/** First / last observation (GPST) of rover logs -- RINEX, UBX, .pos, .LLH. */
export type GnssObsSpan = {
  ok: boolean;
  time_system: string;
  start: { text: string | null; date: string | null; time: string | null };
  end: { text: string | null; date: string | null; time: string | null };
  duration_sec: number | null;
  files: Array<{ path: string; format: string; source: string; file_time_system: string; start: string | null; end: string | null }>;
  errors: Array<{ path: string; error: string }>;
};

export async function gnssObsSpan(payload: { paths: string[] }) {
  const res = await fetch("/api/gnss/obs-span", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<GnssObsSpan>;
}

export async function gnssBaseStation(payload: { obs_path: string }) {
  const res = await fetch("/api/gnss/base/station", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<GnssBaseStation>;
}

async function postGnss<T>(url: string, payload: unknown): Promise<T> {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<T>;
}

/** Base / CORS mark coordinate (WGS84 ellipsoidal); null = the RINEX header. */
type MarkCoordinate = { lat?: number | null; lon?: number | null; alt?: number | null };

export type GnssKinematicResult = {
  ok: boolean;
  cached?: boolean;
  pos_file: string;
  events_file: string | null;
  events_count?: number | null;
  epoch_count: number;
  fix_percent?: number | null;
  events_fix_percent?: number | null;
  output_dir: string;
  rover_antenna_height?: number;
  ppk_warnings?: string[];
  message?: string;
};

/** Kinematic (standard GNSS software): rover + base RINEX -> .pos / _events.pos. */
export function gnssKinematic(payload: {
  rover_obs: string;
  base_obs: string | null;
  nav_files?: string[];
  output_dir?: string | null;
  output_name?: string | null;
  base_lat?: number | null;
  base_lon?: number | null;
  base_alt?: number | null;
  base_antenna_height?: number | null;
  rover_antenna_height?: number | null;
  settings?: Record<string, unknown> | null;
}) {
  return postGnss<GnssKinematicResult>("/api/gnss/kinematic", payload);
}

export type GnssStaticResult = {
  ok: boolean;
  pos_file: string;
  log_file: string;
  output_dir: string;
  lat: number;
  lon: number;
  alt: number;
  mark_alt: number;
  antenna_height: number;
  q: number;
  ns: number;
  ratio: number;
  sd: number[];
  epochs: number;
  fix_percent: number;
  baseline_m: number;
  cors: { source: string; lat: number; lon: number; height: number; description: string };
  solution_type: string;
  datum: string;
  warnings: string[];
  trace_file?: string | null;
  converted_from?: string | null;
  obs_file?: string;
  nav_files?: string[];
  spread_cm?: number | null;
  timeline?: number[];
  filter_type?: string;
  events_file?: string | null;
  events_count?: number;
  antenna_offset?: number;
  fix_count?: number;
  float_count?: number;
  single_count?: number;
  track?: Array<{ lat: number; lon: number; h: number; q: number }>;
  solve_sec?: number;
  report?: string;
  antennas?: { antex: string | null; rover: GnssAntennaCalibration; base: GnssAntennaCalibration };
};

export type GnssNavFile = { path: string; name: string; system: string; match: string };
/** How an antenna's phase centre is handled (IGS ANTEX calibration). */
export type GnssAntennaCalibration = {
  type: string;
  calibrated: boolean;
  antex_type: string | null;
  l1_up_mm: number | null;
  l2_up_mm: number | null;
  note: string;
};

export type GnssStationInfo = {
  calibration?: GnssAntennaCalibration | null;
  has_position: boolean;
  receiver: string;
  antenna: string;
  marker: string;
  antenna_height: number;
  lat?: number;
  lon?: number;
  height?: number;
};
export type GnssFileSpan = { start: string | null; end: string | null; duration_sec: number | null };
type GnssInputInfo = {
  path: string;
  name: string;
  kind: "ubx" | "rinex";
  size_mb: number;
  span: GnssFileSpan | null;
  station: GnssStationInfo | null;
  navigation: GnssNavFile[];
};

/** GPS - PPK Static: what the chosen files are, before Process. */
export type GnssStaticPrepare = {
  ok: boolean;
  receiver: (GnssInputInfo & { obs_file: string | null; converted: boolean; converted_dir?: string; convert_cached?: boolean }) | null;
  reference: GnssInputInfo | null;
  navigation: GnssNavFile[];
  systems: string[];
  overlap: { start: string; end: string; seconds: number } | null;
  baseline_m: number | null;
  warnings: string[];
  ready: boolean;
  /** Where results go by default, and their default name (Para-PPK_...). */
  output_dir?: string | null;
  output_name?: string | null;
};

export function gnssStaticPrepare(payload: {
  receiver?: string | null;
  reference?: string | null;
  nav_files?: string[];
  convert?: boolean;
  nav_exclude?: string[];
}) {
  return postGnss<GnssStaticPrepare>("/api/gnss/static/prepare", payload);
}

/** Static (standard GNSS software): fixed receiver solved against a CORS station. */
export function gnssStaticProcess(payload: {
  base_obs: string;
  cors_obs: string;
  nav_files?: string[];
  output_dir?: string | null;
  output_name?: string | null;
  cors_lat?: number | null;
  cors_lon?: number | null;
  cors_alt?: number | null;
  cors_antenna_height?: number | null;
  base_antenna_height?: number | null;
  solution_type?: "one_best" | "all_epochs";
  datum?: string;
  settings?: Record<string, unknown> | null;
  lat_lon_format?: "dd" | "dms";
  debug_trace?: number;
  base_antenna_offset?: number | null;
  cors_antenna_offset?: number | null;
}) {
  return postGnss<GnssStaticResult>("/api/gnss/static/process", payload);
}

export type GnssStaticRequest = Parameters<typeof gnssStaticProcess>[0];

/** Live state of a background Static run. */
export type GnssStaticProgress = {
  phase: "starting" | "converting" | "reading" | "forward" | "backward" | "writing" | string;
  fraction?: number;
  eta_sec?: number | null;
  pass?: number;
  passes?: number;
  epoch_time?: string | null;
  q?: number | null;
  counts?: { fix: number; float: number; single: number; other: number };
  timeline?: number[];
  read_fraction?: number | null;
};

export type GnssStaticJob = {
  job_id: string;
  state: "running" | "done" | "error" | "cancelled";
  elapsed_sec: number;
  progress: GnssStaticProgress;
  result: GnssStaticResult | null;
  error: string | null;
};

export function gnssStaticStart(payload: GnssStaticRequest) {
  return postGnss<{ job_id: string }>("/api/gnss/static/start", payload);
}

export async function gnssStaticJob(jobId: string): Promise<GnssStaticJob> {
  const res = await fetch(`/api/gnss/static/job/${encodeURIComponent(jobId)}`);
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<GnssStaticJob>;
}

export function gnssStaticCancel(jobId: string) {
  return postGnss<{ ok: boolean }>(`/api/gnss/static/job/${encodeURIComponent(jobId)}/cancel`, {});
}

export type GnssStopGoPoint = {
  name: string;
  status: "FIX" | "FLOAT" | "NO DATA" | "NO TIME";
  samples: number;
  fix_percent?: number;
  lat?: number;
  lon?: number;
  h?: number;
  antenna?: number;
  sigma_h?: number;
  sigma_v?: number;
  reason?: string;
};

export type GnssStopGoResult = {
  ok: boolean;
  corrected_csv: string;
  pos_file: string;
  output_dir: string;
  points: GnssStopGoPoint[];
  point_count: number;
  fixed_count: number;
  float_count: number;
  unmatched_count: number;
  ppk_fix_percent: number | null;
  warnings: string[];
};

/** Stop & Go: PPK + each point averaged over its timestamps. */
export function gnssStopGo(payload: {
  rover_obs: string;
  base_obs: string;
  flow_csv: string;
  output_dir?: string | null;
  output_name?: string | null;
  base_lat?: number | null;
  base_lon?: number | null;
  base_alt?: number | null;
  base_antenna_height?: number | null;
  rover_antenna_height?: number | null;
  rover_nav?: string | null;
  base_nav?: string | null;
  settings?: Record<string, unknown> | null;
  utc_offset_hours?: number;
}) {
  return postGnss<GnssStopGoResult>("/api/gnss/stopgo", payload);
}

export type GnssConvertResult = {
  ok: boolean;
  log_path: string;
  output_dir: string;
  version: string;
  obs_file: string | null;
  nav_file: string | null;
  nav_files: string[];
};

/** Convert to RINEX (standard GNSS software): UBX / RTCM3 -> observation + navigation. */
export function gnssConvert(payload: {
  log_path: string;
  output_dir?: string | null;
  version?: string;
  create_obs?: boolean;
  create_nav?: boolean;
}) {
  return postGnss<GnssConvertResult>("/api/gnss/convert", payload);
}

export type { MarkCoordinate };
