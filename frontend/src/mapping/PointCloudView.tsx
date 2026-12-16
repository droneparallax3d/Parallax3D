// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { ViewerShell } from "./MapView";
import type { ProductScene } from "../shared/types";

type Props = {
  scene: ProductScene | null;
  sceneBusy: boolean;
  sceneError: string | null;
  hasProject: boolean;
  running: boolean;
  progressHeadline: string;
  progressDone: boolean;
  progressFailed: boolean;
  projectPath: string;
  datasetName: string;
  onRefresh: () => void;
};

export default function PointCloudView(props: Props) {
  return <ViewerShell mode="3d" {...props} />;
}
