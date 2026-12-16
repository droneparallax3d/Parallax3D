// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Shared fetch / native browse helpers. */

import type { FolderPick } from "../types";

export async function readError(res: Response): Promise<string> {
  try {
    const data = await res.json();
    if (typeof data?.detail === "string") return data.detail;
    if (Array.isArray(data?.detail)) {
      return data.detail
        .map((d: { msg?: string }) => d.msg ?? "")
        .filter(Boolean)
        .join(", ");
    }
    return JSON.stringify(data);
  } catch {
    return res.statusText || "Request failed";
  }
}

export async function browseFolderNative(title?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_folder) return null;
  return api.browse_folder(title) as Promise<FolderPick | null>;
}

/** Raw folder path — for GNSS base/CORS (does not remapping to dataset layout). */
export async function browseDirectoryNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (api?.browse_directory) {
    return api.browse_directory(title, directory) as Promise<{ path: string } | null>;
  }
  // Fallback: reconstruct from dataset browse if older desktop shell
  const fallback = await browseFolderNative(title);
  if (!fallback) return null;
  const path =
    fallback.images_path ||
    (fallback.dataset_name
      ? `${fallback.project_path}\\${fallback.dataset_name}`
      : fallback.project_path);
  return path ? { path } : null;
}

/** Pick a RINEX observation file (.obs / .26O) — shows files, unlike folder dialog. */
export async function browseObsFileNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_obs_file) return null;
  return api.browse_obs_file(title, directory) as Promise<{ path: string } | null>;
}

export async function browseObsFilesNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_obs_files) return null;
  return api.browse_obs_files(title, directory) as Promise<{ paths: string[] } | null>;
}

export async function browseImagesFolderNative(title?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_images_folder) return null;
  return api.browse_images_folder(title);
}

export async function browseImageFilesNative(title?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_image_files) return null;
  return api.browse_image_files(title);
}

export async function browseUbxNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_ubx_file) return null;
  return api.browse_ubx_file(title, directory);
}

export async function browseUbxFilesNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_ubx_files) return null;
  return api.browse_ubx_files(title, directory);
}

export async function browseClicksCsvNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_clicks_csv) return null;
  return api.browse_clicks_csv(title, directory);
}

/** One input file for the Kinematic / Static / Stop & Go / Convert modes.
 * kind: obs (RINEX observation), nav (RINEX navigation), csv, log (UBX / RTCM3). */
export async function browseGnssFileNative(title: string, kind: "obs" | "nav" | "csv" | "log" | "raw", directory?: string) {
  const api = window.pywebview?.api;
  if (!api) return null;
  if (api.browse_gnss_file) return api.browse_gnss_file(title, kind, directory);
  // Older desktop shell: the closest picker it has.
  if (kind === "csv") return api.browse_clicks_csv(title, directory);
  if (kind === "log" || kind === "raw") {
    const picked = await api.browse_ubx_file(title, directory);
    return picked ? { path: picked.path } : null;
  }
  return api.browse_obs_file(title, directory);
}

/** Pick a GCP ground-coordinate points file (.csv / .xlsx / .xls). */
export async function browseGcpFileNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_gcp_file) return null;
  return api.browse_gcp_file(title, directory) as Promise<{ path: string } | null>;
}

export function fetchFailedMessage(err: unknown): string {
  const message = err instanceof Error ? err.message : String(err || "");
  if (message.toLowerCase().includes("failed to fetch")) {
    return "Backend is not running. Restart Parallax3D, then try again.";
  }
  return message || "Request failed";
}

export async function browsePlyNative(title?: string, directory?: string) {
  const api = window.pywebview?.api;
  if (!api?.browse_ply_file) return null;
  return api.browse_ply_file(title, directory);
}

export async function minimizeWindowNative() {
  const api = window.pywebview?.api;
  if (!api?.window_minimize) return null;
  return api.window_minimize();
}

export async function toggleMaximizeWindowNative() {
  const api = window.pywebview?.api;
  if (!api?.window_toggle_maximize) return null;
  return api.window_toggle_maximize();
}

export async function closeWindowNative() {
  const api = window.pywebview?.api;
  if (!api?.window_close) return null;
  return api.window_close();
}

/** Several GNSS files at once (e.g. all navigation files of a base station). */
export async function browseGnssFilesNative(title: string, kind: "obs" | "nav", directory?: string): Promise<string[]> {
  const api = window.pywebview?.api;
  if (!api) return [];
  if (api.browse_gnss_files) {
    const picked = await api.browse_gnss_files(title, kind, directory);
    return picked?.paths || [];
  }
  // Older desktop shell: the multi-file observation picker shows every file type too.
  if (api.browse_obs_files) {
    const picked = await api.browse_obs_files(title, directory);
    return picked?.paths || [];
  }
  const one = await browseGnssFileNative(title, kind, directory);
  return one?.path ? [one.path] : [];
}
