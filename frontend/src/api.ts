// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Compatibility shim — prefer domain modules under geotag/, mapping/, pipelines/, shared/. */

export * from "./shared/types";
export {
  browseClicksCsvNative,
  browseFolderNative,
  browseImageFilesNative,
  browseImagesFolderNative,
  browseUbxNative,
  readError,
} from "./shared/api/client";
export {
  geotagApply,
  geotagPreview,
  scanImages,
} from "./geotag/api";
export {
  fetchProductScene,
  getLogs,
  getStatus,
  startJob,
  stopJob,
  validateDataset,
} from "./mapping/api";
export { getComputeProfile, getGeneralEngineState, setGeneralEngineMode } from "./pipelines/api";
