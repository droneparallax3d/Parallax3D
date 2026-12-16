// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useState } from "react";
import SceneViewer from "./SceneViewer";
import type { ProductScene } from "../shared/types";
import arrowLeftIcon from "../../images/arrow-big-left-dash.png";
import arrowRightIcon from "../../images/arrow-big-right-dash.png";
import boxIcon from "../../images/box.png";
import cloudIcon from "../../images/cloud.png";
import layersDownIcon from "../../images/layers-arrow-down.png";
import layersUpIcon from "../../images/layers-arrow-up.png";
import orbitIcon from "../../images/orbit.png";
import rotateIcon from "../../images/rotate-ccw.png";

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
  directCloudUrl?: string | null;
  directCloudName?: string | null;
  pointSize?: number;
  showPoints?: boolean;
  showDenseCloud?: boolean;
  showFlightPath?: boolean;
  showCameras?: boolean;
  finalResultView?: boolean;
};

export default function MapView(props: Props) {
  return <ViewerShell mode="map" {...props} />;
}

export function ViewerShell({
  mode,
  scene,
  sceneBusy,
  sceneError,
  hasProject,
  running,
  progressHeadline,
  progressDone,
  progressFailed,
  onRefresh,
  directCloudUrl = null,
  directCloudName = null,
  pointSize: controlledPointSize,
  showPoints = true,
  showDenseCloud = true,
  showFlightPath: controlledShowFlightPath,
  showCameras: controlledShowCameras,
  finalResultView = false,
}: Props & { mode: "map" | "3d" }) {
  const [localShowFlightPath, setLocalShowFlightPath] = useState(false);
  const [localShowCameras, setLocalShowCameras] = useState(false);
  const [localPointSize, setLocalPointSize] = useState(1);
  const showFlightPath = controlledShowFlightPath ?? localShowFlightPath;
  const showCameras = controlledShowCameras ?? localShowCameras;
  const pointSize = controlledPointSize ?? localPointSize;
  const denseCloudUrl = directCloudUrl || scene?.dense_ply_url || null;
  const hasViewerContent = hasProject || Boolean(directCloudUrl);
  const viewTools = [
    { label: "Top", icon: boxIcon },
    { label: "Bottom", icon: boxIcon },
    { label: "Front", icon: arrowLeftIcon },
    { label: "Back", icon: arrowRightIcon },
    { label: "Left", icon: arrowLeftIcon },
    { label: "Right", icon: arrowRightIcon },
    { label: "Isometric", icon: boxIcon },
    { label: "Orbit", icon: orbitIcon },
    { label: "Focus", icon: cloudIcon },
    { label: "Reset", icon: rotateIcon },
  ];
  const layerTools = [
    { label: "Point Cloud", icon: cloudIcon },
    { label: "Dense Cloud", icon: cloudIcon },
    { label: "Mesh", icon: boxIcon },
    { label: "Textures", icon: layersUpIcon },
    { label: "Camera Path", icon: orbitIcon },
    { label: "Clip Box", icon: boxIcon },
    { label: "Measurement", icon: arrowRightIcon },
    { label: "Classification", icon: layersDownIcon },
    { label: "Profile", icon: orbitIcon },
    { label: "Fullscreen", icon: boxIcon },
  ];

  return (
    <section className={`viewer-panel ${running ? "building" : ""} ${finalResultView && mode === "3d" ? "final-result" : ""}`}>
      {!running ? (
        <div className="hero">
          <div>
            <h2>{mode === "map" ? "Map View" : "Point cloud"}</h2>
            <p>
              {mode === "map"
                ? "Drag to pan, scroll to zoom. Orthophoto appears when ready."
                : "Drag to orbit, right-drag to pan, scroll to zoom."}
            </p>
          </div>
          <button type="button" className="btn btn-secondary" disabled={sceneBusy || !hasProject} onClick={onRefresh}>
            Refresh
          </button>
        </div>
      ) : null}

      {sceneError && !running ? <p className="validate bad">{sceneError}</p> : null}

      {!running && scene ? (
        <div className="viewer-meta">
          <span>{scene.count_cameras} cameras</span>
          <span>
            {scene.products.point_count
              ? `${scene.products.point_count.toLocaleString()} points on disk`
              : `${scene.count_points.toLocaleString()} preview points`}
          </span>
          {scene.products.dense === false ? (
            <span>Sparse only (Fast orthophoto) — re-run with it OFF for dense cloud</span>
          ) : scene.products.point_cloud ? (
            <span>Dense cloud on disk</span>
          ) : null}
          {scene.products.orthophoto ? <span>Orthophoto ready</span> : <span>No orthophoto yet</span>}
        </div>
      ) : null}

      {hasViewerContent && !finalResultView ? (
        <div className="viewer-controls">
          <label>
            <input
              type="checkbox"
              checked={showFlightPath}
              onChange={(e) => setLocalShowFlightPath(e.target.checked)}
            />
            Flight path
          </label>
          <label>
            <input
              type="checkbox"
              checked={showCameras}
              onChange={(e) => setLocalShowCameras(e.target.checked)}
            />
            Cameras
          </label>
          {mode === "3d" ? (
            <label className="viewer-slider">
              Point size
              <input
                type="range"
                min="0.5"
                max="3"
                step="0.1"
                value={pointSize}
                onChange={(e) => setLocalPointSize(Number(e.target.value))}
              />
            </label>
          ) : null}
          <button type="button" onClick={onRefresh} disabled={sceneBusy}>
            Refresh
          </button>
          {directCloudName ? <span className="viewer-file">{directCloudName}</span> : null}
        </div>
      ) : null}

      <div className={finalResultView && mode === "3d" ? "final-viewer-frame" : undefined}>
        {finalResultView && mode === "3d" ? (
          <div className="result-view-rail">
            {viewTools.map((tool) => (
              <button type="button" key={tool.label} disabled={tool.label !== "Reset"} onClick={tool.label === "Reset" ? onRefresh : undefined}>
                <span className="rail-icon"><img src={tool.icon} alt="" /></span>
                {tool.label}
              </button>
            ))}
          </div>
        ) : null}
      <SceneViewer
        mode={mode}
        cameras={scene?.cameras ?? []}
        path={scene?.path ?? []}
        points={mode === "map" ? [] : scene?.sparse_points ?? []}
        cloudUrl={mode === "3d" && showDenseCloud ? denseCloudUrl : null}
        pointSize={pointSize}
        showPoints={showPoints}
        showFlightPath={running || showFlightPath}
        showCameras={running || showCameras}
        orthoUrl={mode === "map" ? scene?.ortho_preview_url : null}
        orthoInfo={mode === "map" ? scene?.ortho_info : null}
        live={running}
        statusLabel={
          directCloudUrl
            ? "Point cloud loaded"
            : running
            ? progressHeadline
            : progressFailed
              ? "Processing failed — open Progress for details"
              : progressDone
                ? "Processing complete"
                : null
        }
        emptyMessage={
          running
            ? "Laying out flight path from GPS… points appear as matching finishes."
            : directCloudUrl
              ? "Drop another .ply file here or use Open PLY."
              : mode === "map" && !scene?.ortho_preview_url
              ? "No orthomosaic file was found in this project. Run orthomosaic processing or open a project that contains one."
              : hasProject
              ? "No reconstruction yet. Start processing to watch the map build live."
              : "Create or open a project, then process to see 2D/3D results."
        }
      />
        {finalResultView && mode === "3d" ? (
          <div className="result-layer-rail">
            {layerTools.map((tool) => (
              <button type="button" key={tool.label} aria-disabled="true">
                <span className="rail-icon"><img src={tool.icon} alt="" /></span>
                {tool.label}
              </button>
            ))}
          </div>
        ) : null}
      </div>
    </section>
  );
}
