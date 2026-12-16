// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";

export type ScanProgress = {
  total: number;
  done: number;
  with_gps: number;
  no_gps: number;
  unreadable: number;
  current: string;
  finished: boolean;
  phase?: "prepare" | "copy" | "exif";
};

export function newScanId(): string {
  return `scan-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 8)}`;
}

/** Polls the backend's real EXIF-read counters while `scanId` is active. */
export function useScanProgress(scanId: string | null): { progress: ScanProgress | null; perSec: number } {
  const [progress, setProgress] = useState<ScanProgress | null>(null);
  const [perSec, setPerSec] = useState(0);

  useEffect(() => {
    setProgress(null);
    setPerSec(0);
    if (!scanId) return;
    let alive = true;
    const t0 = performance.now();
    const tick = async () => {
      try {
        const res = await fetch(`/api/project/scan-progress?scan_id=${encodeURIComponent(scanId)}`);
        if (!res.ok || !alive) return;
        const j = await res.json();
        if (!alive || !j.known) return;
        setProgress(j as ScanProgress);
        const sec = (performance.now() - t0) / 1000;
        if (sec > 0.3) setPerSec(j.done / sec);
      } catch {
        /* keep last value */
      }
    };
    void tick();
    const id = window.setInterval(tick, 250);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, [scanId]);

  return { progress, perSec };
}

export default function ScanLoader({ progress, perSec, onCancel }: { progress: ScanProgress | null; perSec: number; onCancel?: () => void }) {
  const [show, setShow] = useState(false);
  // Don't flash the dialog for tiny sets that finish instantly.
  useEffect(() => {
    const id = window.setTimeout(() => setShow(true), 400);
    return () => window.clearTimeout(id);
  }, []);
  if (!show) return null;

  const total = progress?.total ?? 0;
  const done = progress?.done ?? 0;
  const pct = total ? Math.min(100, Math.round((done / total) * 100)) : 0;
  const left = perSec > 0 && total > done ? Math.ceil((total - done) / perSec) : null;
  const n = (v: number) => v.toLocaleString();
  const phase = progress?.phase ?? "exif";
  const title = phase === "prepare" ? "Preparing photos…" : phase === "copy" ? "Copying photos into project" : "Reading image metadata (EXIF)";
  const sub = phase === "prepare" ? "Listing the selected photos" : phase === "copy" ? "Step 1 of 2 — photos are being added to this project" : "Step 2 of 2 — GPS, camera and time are being read";
  const verb = phase === "copy" ? "copied" : "read";

  return (
    <div className="p3-sl-scrim" role="dialog" aria-label="Reading photo metadata">
      <div className="p3-sl-card">
        <div className="p3-sl-head">
          <div>
            <h3><span className="p3-sl-dot" />{title}</h3>
            <p>{sub}</p>
          </div>
          <div className="p3-sl-pct">{pct}%</div>
        </div>
        <div className="p3-sl-bar"><i style={{ width: `${pct}%` }} /></div>
        <div className="p3-sl-row">
          <span><b>{n(done)}</b> / {n(total)} images {verb}</span>
          <span className="p3-sl-mute">{left != null ? (left >= 60 ? `~ ${Math.ceil(left / 60)} min left` : `~ ${left} s left`) : "Starting…"}</span>
        </div>
        {phase === "exif" ? (
          <div className="p3-sl-grid">
            <div><b>{n(progress?.with_gps ?? 0)}</b><span>With GPS</span></div>
            <div><b>{n(progress?.no_gps ?? 0)}</b><span>No GPS</span></div>
            <div><b>{n(progress?.unreadable ?? 0)}</b><span>Unreadable</span></div>
            <div><b>{perSec ? `${Math.round(perSec)} /s` : "—"}</b><span>Speed</span></div>
          </div>
        ) : (
          <div className="p3-sl-grid p3-sl-grid2">
            <div><b>{n(done)}</b><span>Done</span></div>
            <div><b>{perSec ? `${Math.round(perSec)} /s` : "—"}</b><span>Speed</span></div>
          </div>
        )}
        <div className="p3-sl-file">{progress?.current || " "}</div>
        {onCancel ? <button type="button" className="p3-sl-cancel" onClick={onCancel}>Cancel</button> : null}
      </div>
    </div>
  );
}
