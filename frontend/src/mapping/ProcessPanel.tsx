// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { FormEvent } from "react";

export type PcQuality = "ultra" | "high" | "medium" | "low" | "lowest";

type Props = {
  compact?: boolean;
  projectPath: string;
  datasetName: string;
  dsm: boolean;
  dtm: boolean;
  fastOrtho: boolean;
  pcQuality: PcQuality;
  orthoRes: string;
  validateMsg: string;
  validateOk: boolean | null;
  error: string | null;
  running: boolean;
  busy: boolean;
  onProjectPath: (v: string) => void;
  onDatasetName: (v: string) => void;
  onDsm: (v: boolean) => void;
  onDtm: (v: boolean) => void;
  onFastOrtho: (v: boolean) => void;
  onPcQuality: (v: PcQuality) => void;
  onOrthoRes: (v: string) => void;
  onBrowseProject: () => void;
  onBrowseDataset: () => void;
  onSubmit: (e: FormEvent) => void;
  onStop: () => void;
  reportUrl?: string | null;
  reportPath?: string | null;
};

export default function ProcessPanel({
  compact = false,
  projectPath,
  datasetName,
  dsm,
  dtm,
  fastOrtho,
  pcQuality,
  orthoRes,
  validateMsg,
  validateOk,
  error,
  running,
  busy,
  onProjectPath,
  onDatasetName,
  onDsm,
  onDtm,
  onFastOrtho,
  onPcQuality,
  onOrthoRes,
  onBrowseProject,
  onBrowseDataset,
  onSubmit,
  onStop,
  reportUrl,
  reportPath,
}: Props) {
  return (
    <form id="process-form" className={`card process-form ${compact ? "compact" : ""}`} onSubmit={onSubmit}>
      {reportUrl ? (
        <section className="report-preview-card">
          <div className="report-preview-head">
            <div>
              <h3>Processing Report</h3>
              <p className="sub">Parallax3D quality report is ready.</p>
            </div>
            <a className="btn btn-secondary compact" href={reportUrl} target="_blank" rel="noreferrer">
              Open Report
            </a>
          </div>
          <iframe className="report-preview-frame" title="Parallax3D processing report" src={reportUrl} />
          {reportPath ? <p className="report-preview-path">{reportPath}</p> : null}
        </section>
      ) : null}

      <h3>Project data</h3>
      <p className="sub">Set paths and products, then start local processing.</p>

      <div className="fields">
        <div className="field">
          <label htmlFor="project">Project folder</label>
          <div className="input-row">
            <input
              id="project"
              type="text"
              placeholder="C:\\Users\\you\\datasets"
              value={projectPath}
              onChange={(e) => onProjectPath(e.target.value)}
              disabled={running}
            />
            <button type="button" className="btn btn-secondary compact" onClick={onBrowseProject} disabled={running}>
              Browse
            </button>
          </div>
        </div>
        <div className="field">
          <label htmlFor="dataset">Dataset name</label>
          <div className="input-row">
            <input
              id="dataset"
              type="text"
              value={datasetName}
              onChange={(e) => onDatasetName(e.target.value)}
              disabled={running}
            />
            <button type="button" className="btn btn-secondary compact" onClick={onBrowseDataset} disabled={running}>
              Browse
            </button>
          </div>
        </div>
      </div>

      <p className={`validate ${validateOk === true ? "ok" : validateOk === false ? "bad" : ""}`}>{validateMsg}</p>

      <h3 style={{ marginTop: 24 }}>Outputs</h3>
      <p className="sub">
        Select products to generate. Leave Fast orthophoto off for a full dense point cloud.
      </p>
      <div className="options">
        <label className="check">
          <input type="checkbox" checked={dsm} onChange={(e) => onDsm(e.target.checked)} disabled={running} />
          Digital Surface Model (DSM)
        </label>
        <label className="check">
          <input type="checkbox" checked={dtm} onChange={(e) => onDtm(e.target.checked)} disabled={running} />
          Digital Terrain Model (DTM)
        </label>
        <label className="check">
          <input type="checkbox" checked={fastOrtho} onChange={(e) => onFastOrtho(e.target.checked)} disabled={running} />
          Fast orthophoto (skips dense cloud; sparse preview only)
        </label>
        <label className="res-field">
          Point cloud quality
          <select
            value={pcQuality}
            onChange={(e) => onPcQuality(e.target.value as PcQuality)}
            disabled={running || fastOrtho}
          >
            <option value="ultra">Ultra (slow — may crash on 32GB CPU)</option>
            <option value="high">High</option>
            <option value="medium">Medium (recommended on CPU)</option>
            <option value="low">Low</option>
            <option value="lowest">Lowest</option>
          </select>
        </label>
        <label className="res-field">
          Ortho resolution (cm/px)
          <input
            type="number"
            min={0.1}
            step={0.1}
            value={orthoRes}
            onChange={(e) => onOrthoRes(e.target.value)}
            disabled={running}
          />
        </label>
      </div>

      {error ? <p className="validate bad">{error}</p> : null}

      <div className="actions">
        <button type="submit" className="btn btn-primary" disabled={running || busy || validateOk === false}>
          Start processing
        </button>
        <button type="button" className="btn btn-stop" onClick={onStop} disabled={!running || busy}>
          Stop
        </button>
      </div>
    </form>
  );
}
