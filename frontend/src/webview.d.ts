// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
declare global {
  interface Window {
    pywebview?: {
      api?: {
        browse_folder: (title?: string) => Promise<{
          project_path: string;
          dataset_name: string;
          images_path: string | null;
        } | null>;
        browse_directory: (
          title?: string,
          directory?: string,
        ) => Promise<{ path: string } | null>;
        browse_obs_file: (
          title?: string,
          directory?: string,
        ) => Promise<{ path: string } | null>;
        browse_obs_files: (
          title?: string,
          directory?: string,
        ) => Promise<{ paths: string[] } | null>;
        browse_project_parent: () => Promise<{
          project_path: string;
          dataset_name: string;
          images_path: string | null;
        } | null>;
        browse_images_folder: (title?: string) => Promise<{
          project_path: string;
          dataset_name: string;
          images_path: string | null;
          image_files?: string[] | null;
        } | null>;
        browse_image_files: (title?: string) => Promise<{
          project_path: string;
          dataset_name: string;
          images_path: string | null;
          image_files?: string[] | null;
        } | null>;
        browse_ubx_file: (
          title?: string,
          directory?: string,
        ) => Promise<{ path: string; clicks_csv?: string; pos?: string } | null>;
        browse_ubx_files: (
          title?: string,
          directory?: string,
        ) => Promise<{ paths: string[]; clicks_csv?: string[]; pos?: string[]; folder?: string; error?: string } | null>;
        browse_clicks_csv: (
          title?: string,
          directory?: string,
        ) => Promise<{ path: string } | null>;
        browse_gnss_file?: (
          title?: string,
          kind?: string,
          directory?: string,
        ) => Promise<{ path: string } | null>;
        browse_gnss_files?: (
          title?: string,
          kind?: string,
          directory?: string,
        ) => Promise<{ paths: string[] } | null>;
        browse_gcp_file: (
          title?: string,
          directory?: string,
        ) => Promise<{ path: string } | null>;
        browse_ply_file: (
          title?: string,
          directory?: string,
        ) => Promise<{ path: string; name?: string; error?: string } | null>;
        window_minimize?: () => Promise<{ ok: boolean }>;
        window_toggle_maximize?: () => Promise<{ ok: boolean }>;
        window_close?: () => Promise<{ ok: boolean }>;
      };
    };
  }
}

export {};
