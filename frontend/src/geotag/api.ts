// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Geotag domain API — scan / preview / apply GPS tags. */

import { browseClicksCsvNative, browseImageFilesNative, browseImagesFolderNative, browseUbxFilesNative, browseUbxNative, readError } from "../shared/api/client";
import type { GeotagPreview, ImageScanItem } from "../shared/types";

export type { GeotagMatch, GeotagPreview, ImageScanItem, OrphanClick, UnmatchedImage } from "../shared/types";
export {
  browseClicksCsvNative,
  browseImageFilesNative,
  browseImagesFolderNative,
  browseUbxFilesNative,
  browseUbxNative,
};

export async function scanImages(payload: { folder?: string; paths?: string[]; include_sharpness?: boolean; scan_id?: string; project_root?: string }) {
  const res = await fetch("/api/project/scan-images", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    images: ImageScanItem[];
    count: number;
    geotagged_count: number;
    all_geotagged: boolean;
    images_folder: string | null;
    sidecars: { ubx: string | null; clicks_csv: string | null };
  }>;
}

export async function geotagPreview(payload: {
  image_paths?: string[];
  images_folder?: string;
  ubx_path?: string;
  clicks_csv_path: string;
  pos_path?: string;
  time_offset_sec?: number;
  max_delta_sec?: number;
  /** multi-log: merge all clicks / PPK under the gps folder */
  auto_ppk?: boolean;
  base_obs?: string;
  gps_folder?: string;
  base_lat?: number;
  base_lon?: number;
  base_alt?: number;
  clicks_csv_paths?: string[];
  pos_paths?: string[];
  ubx_paths?: string[];
}) {
  const res = await fetch("/api/project/geotag/preview", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<GeotagPreview>;
}

export async function geotagApply(payload: {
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
}) {
  const res = await fetch("/api/project/geotag/apply", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<{
    ok: boolean;
    written: number;
    paths: string[];
    errors: { path: string; error: string }[];
    geo_txt: string | null;
    dataset_dir?: string;
    images_dir?: string;
    project_path?: string;
    dataset_name?: string;
    /** Present when the account's photo limit cut the list short. */
    limit?: { max: number; tier: string; skipped: number; message: string };
  }>;
}
