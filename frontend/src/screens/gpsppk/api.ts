// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** GPS-PPK -> Drone data: Ideaforge Q6 V2 window, Utilities and the photo viewer (backend gnss/q6.py, api/utilities.py). */

import { readError } from "../../shared/api/client";
import type { ProjectInfo } from "../../actions/types";

async function post<T>(url: string, payload: unknown): Promise<T> {
  const res = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload) });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<T>;
}

export type TrackPoint = { lat: number; lon: number; q: number | null; alt?: number };

export type Q6Item = { key: string; label: string; ok: boolean; required: boolean; files: string[]; detail: string | null };
export type Q6BaseHeader = { lat: number; lon: number; height: number; antenna_height: number; receiver: string; antenna: string; marker: string; file: string };

export type Q6GpsResult = {
  folder: string;
  output_dir: string;
  flight: string;
  pos_file: string;
  events_file: string | null;
  epochs: number;
  fix_percent: number;
  float_percent: number;
  single_percent: number;
  events: number;
  events_fix_percent: number | null;
  events_float_percent: number | null;
  events_single_percent: number | null;
  start_gpst: string;
  end_gpst: string;
  duration_sec: number;
  seconds?: number;
  points: TrackPoint[];
  flights?: { pos_file: string; events_file: string | null; fix_percent: number; events: number }[];
};

export type Q6Scan = {
  folder: string;
  flight: string;
  output_dir: string;
  items: Q6Item[];
  missing: string[];
  ready: boolean;
  warnings: string[];
  base_header: Q6BaseHeader | null;
  base_coordinates: { lat?: number; lon?: number; height?: number; antenna_height?: number; antenna_offset?: number };
  previous_gps: Q6GpsResult | null;
  image_count: number;
  image_bytes: number;
  images_dir: string;
  click_count: number;
};

export type Q6Photo = {
  name: string;
  path: string;
  size: number;
  camera_time: string | null;
  click: number | null;
  click_time: string | null;
  event: string | null;
  estimated: boolean;
  method?: string;
  status: "fix" | "float" | "ground" | "missed";
  reason: string | null;
  lat?: number;
  lon?: number;
  alt?: number;
  q?: number;
  yaw?: number;
  pitch?: number;
  roll?: number;
  hacc?: number;
  vacc?: number;
};

export type Q6Check = {
  photos: number;
  clicks: number;
  events: number;
  ground: number;
  matched: number;
  missed: number;
  extra_events: number;
  clicks_without_photo: number;
  photo_list: Q6Photo[];
};

export type Q6GeotagResult = {
  output_dir: string;
  images_dir: string;
  photos: number;
  tagged: number;
  fix_percent: number | null;
  skipped: { ground: number; [k: string]: number };
  events: number;
  estimated: number;
  deleted: number;
  removed_by_user: number;
  missed: number;
  extra_events: number;
  exif: boolean;
  exif_errors?: number;
  seconds: number;
  points: TrackPoint[];
};

export type Q6Progress = { phase?: string; fraction?: number; text?: string };
export type Q6Job<T> = {
  job_id: string;
  kind: string;
  state: "running" | "done" | "error" | "cancelled";
  elapsed_sec: number;
  progress: Q6Progress;
  result: T | null;
  error: string | null;
};

export const q6Scan = (folder: string) => post<Q6Scan>("/api/q6/scan", { folder });
export const q6GpsStart = (p: { folder: string; antenna_height: number; antenna_offset: number; lat: number; lon: number; height: number; base_mode?: string; settings?: Record<string, unknown> | null }) =>
  post<{ job_id: string }>("/api/q6/gps/start", { base_mode: "dd", ...p });
export const q6GeotagCheck = (folder: string) => post<Q6Check>("/api/q6/geotag/check", { folder });
export const q6GeotagEstimate = (folder: string) => post<{ photos: number; bytes: number; seconds: number }>("/api/q6/geotag/estimate", { folder });
export const q6GeotagStart = (p: { folder: string; missed: "none" | "interpolate" | "delete"; removed: string[]; write_exif?: boolean }) =>
  post<{ job_id: string }>("/api/q6/geotag/start", { write_exif: true, ...p });
export const q6ToProject = (p: { images_dir: string; project_path?: string | null; dataset_name?: string | null; flight?: string | null }) =>
  post<{ ok: boolean; project: ProjectInfo; created_project: boolean; added: number }>("/api/q6/to-project", p);
export async function q6Job<T>(jobId: string): Promise<Q6Job<T>> {
  const res = await fetch(`/api/q6/job/${encodeURIComponent(jobId)}`);
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<Q6Job<T>>;
}
export const q6Cancel = (jobId: string) => post<{ ok: boolean }>(`/api/q6/job/${encodeURIComponent(jobId)}/cancel`, {});
export const photoUrl = (path: string, size: "thumb" | "view" = "view") => `/api/q6/photo?path=${encodeURIComponent(path)}&size=${size}`;

export type SdCard = { path: string; label: string; filesystem: string; total_gb: number | null; free_gb: number | null };
export async function listSdCards(): Promise<SdCard[]> {
  const res = await fetch("/api/utilities/sd-cards");
  if (!res.ok) throw new Error(await readError(res));
  return ((await res.json()) as { cards: SdCard[] }).cards;
}
export const configureSd = (path: string) =>
  post<{ ok: boolean; configured: boolean; path: string; created: string[]; replaced: string[]; reveal: string; message?: string }>("/api/utilities/configure-sd", { path });
export const createFlightFolder = (parent: string, name: string) =>
  post<{ ok: boolean; path: string; created: string[] }>("/api/utilities/create-folder", { parent, name });
export const reveal = (path: string) => post<{ ok: boolean }>("/api/utilities/reveal", { path });

/** Poll a background job every 700 ms until it ends. */
export async function waitJob<T>(jobId: string, onTick: (job: Q6Job<T>) => void, alive: () => boolean): Promise<Q6Job<T>> {
  for (;;) {
    const job = await q6Job<T>(jobId);
    if (!alive()) return job;
    onTick(job);
    if (job.state !== "running") return job;
    await new Promise((r) => window.setTimeout(r, 700));
  }
}

export const fileName = (p: string | null | undefined) => (p ? p.split(/[\\/]/).pop() || p : "");
export const parentDir = (p: string) => p.replace(/[\\/][^\\/]+[\\/]?$/, "");
export function fmtBytes(bytes: number) {
  if (bytes >= 1e9) return `${(bytes / 1e9).toFixed(1)} GB`;
  if (bytes >= 1e6) return `${Math.round(bytes / 1e6)} MB`;
  return `${Math.max(1, Math.round(bytes / 1e3))} KB`;
}
export function fmtDur(sec: number | null | undefined) {
  if (sec == null || !isFinite(sec)) return "—";
  const s = Math.round(sec);
  if (s < 60) return `${s} s`;
  const m = Math.floor(s / 60);
  if (m < 60) return `${m}m ${String(s % 60).padStart(2, "0")}s`;
  return `${Math.floor(m / 60)}h ${String(m % 60).padStart(2, "0")}m`;
}
export const pct = (v: number | null | undefined, d = 1) => (v == null ? "—" : `${v.toFixed(d)}%`);
