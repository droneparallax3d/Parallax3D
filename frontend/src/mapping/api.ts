// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Mapping domain API — jobs, products, scene. */
import type { ProcessingJob } from "../actions/types";

import { browseFolderNative, browsePlyNative, readError } from "../shared/api/client";
import type {
  ContourGeneratePayload,
  ContourGenerateResult,
  ContourSourcesResult,
  ElevationSamplePayload,
  ElevationSampleResult,
  JobStatus,
  ProductScene,
  ProjectTiming,
  StartPayload,
} from "../shared/types";

export type {
  ComputeMode,
  ContourGeneratePayload,
  ContourGenerateResult,
  ContourMetadata,
  ContourSourcesResult,
  ElevationSamplePayload,
  ElevationSampleResult,
  ElevationSource,
  HillshadeInfo,
  JobStatus,
  ProductScene,
  ProjectTiming,
  StartPayload,
} from "../shared/types";
export { browseFolderNative, browsePlyNative };

export async function validateDataset(project_path: string, dataset_name: string) {
  const res = await fetch("/api/validate", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ project_path, dataset_name }),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    message: string;
    image_count: number;
    images_path: string | null;
  }>;
}

/** ?project_path=..&dataset_name=.. for the run of one project (several can run at the same time). */
function runQuery(p?: { project_path?: string; dataset_name?: string }, first = "?") {
  if (!p?.project_path || !p?.dataset_name) return "";
  return `${first}project_path=${encodeURIComponent(p.project_path)}&dataset_name=${encodeURIComponent(p.dataset_name)}`;
}

export async function getStatus(p?: { project_path?: string; dataset_name?: string }) {
  const res = await fetch(`/api/status${runQuery(p)}`);
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    status: JobStatus;
    running: boolean;
    exit_code: number | null;
    log_count: number;
  }>;
}

export async function getLogs(since: number, p?: { project_path?: string; dataset_name?: string }) {
  const res = await fetch(`/api/logs?since=${since}${runQuery(p, "&")}`);
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    lines: { seq: number; line: string }[];
    next: number;
    status: JobStatus;
  }>;
}

export async function startJob(payload: StartPayload) {
  const res = await fetch("/api/start", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json();
}

export async function stopJob(p?: { project_path?: string; dataset_name?: string }) {
  const res = await fetch(`/api/stop${runQuery(p)}`, { method: "POST" });
  if (!res.ok) throw new Error(await readError(res));
  return res.json();
}

export async function getJobs() {
  const res = await fetch("/api/jobs");
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{ ok: boolean; max_parallel: number; running: number; jobs: ProcessingJob[] }>;
}

export async function fetchProductScene(project_path: string, dataset_name: string) {
  const res = await fetch("/api/products/scene", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ project_path, dataset_name }),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<ProductScene>;
}

/** Elevation rasters this project actually produced (DTM/DSM), with the real
 * stats the Contours screen needs — nothing is assumed to exist. */
export async function fetchContourSources(project_path: string, dataset_name: string) {
  const res = await fetch("/api/contours/sources", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ project_path, dataset_name }),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<ContourSourcesResult>;
}

/** Generate real contours from the project's DSM/DTM. Resolves only after the
 * backend has written AND re-read its outputs, so a resolved promise means the
 * files exist; a rejection carries the backend's own explanation. */
export async function generateContours(payload: ContourGeneratePayload) {
  const res = await fetch("/api/contours/generate", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<ContourGenerateResult>;
}

/** Real elevation under a map point, read from the DEM pixel by the backend. */
export async function sampleElevation(payload: ElevationSamplePayload) {
  const res = await fetch("/api/contours/elevation", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<ElevationSampleResult>;
}

export async function fetchProjectTiming(payload: { project_path: string; dataset_name: string }) {
  const res = await fetch("/api/project/timing", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<ProjectTiming>;
}
