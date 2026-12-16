// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { RefObject } from "react";
import type { StageInfo } from "./progress";

type Props = {
  running: boolean;
  progressHeadline: string;
  progressDone: boolean;
  progressFailed: boolean;
  stages: StageInfo[];
  showRawLogs: boolean;
  logs: string;
  logRef: RefObject<HTMLPreElement | null>;
  onToggleRawLogs: () => void;
  onClearLogs: () => void;
};

export default function ProgressPanel({
  running,
  progressHeadline,
  progressDone,
  progressFailed,
  stages,
  showRawLogs,
  logs,
  logRef,
  onToggleRawLogs,
  onClearLogs,
}: Props) {
  return (
    <section className="progress-panel">
      <div className="hero">
        <div>
          <h2>Progress</h2>
          <p>
            {running
              ? progressHeadline
              : progressDone
                ? "Processing complete — open Map View or Point cloud."
                : progressFailed
                  ? "Processing stopped with an error."
                  : "Live status while the engine builds your map and point cloud."}
          </p>
        </div>
        <div className="center-actions">
          <button type="button" className="btn btn-secondary compact" onClick={onToggleRawLogs}>
            {showRawLogs ? "Hide details" : "Show details"}
          </button>
        </div>
      </div>

      <div className={`progress-banner ${progressFailed ? "bad" : progressDone ? "ok" : running ? "live" : ""}`}>
        <div className="progress-spinner" aria-hidden />
        <div>
          <strong>
            {progressFailed ? "Failed" : progressDone ? "Done" : running ? progressHeadline : "Idle"}
          </strong>
          <div className="progress-sub">
            {running
              ? "Point cloud and 2D map update as each stage finishes."
              : progressDone
                ? "Products are ready in your project folder."
                : progressFailed
                  ? "Open Show details below for the engine error, then start again."
                  : "Start processing from the Processing panel."}
          </div>
        </div>
      </div>

      <ul className="stage-list">
        {stages.map((s) => (
          <li key={s.id} className={`stage-item ${s.state}`}>
            <span className="stage-dot" />
            <div className="stage-text">
              <strong>{s.label}</strong>
              <span>{s.detail}</span>
            </div>
          </li>
        ))}
      </ul>

      {showRawLogs ? (
        <section className="card log-card">
          <div className="log-head">
            <h3>Engine details</h3>
            <button type="button" className="btn btn-ghost compact" onClick={onClearLogs} disabled={running}>
              Clear
            </button>
          </div>
          <pre className="log-view" ref={logRef}>
            {logs}
          </pre>
        </section>
      ) : null}
    </section>
  );
}
