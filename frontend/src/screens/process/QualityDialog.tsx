// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useState } from "react";
import { createPortal } from "react-dom";
import { Box, CircleAlert, Clock, Cloud, Cpu, HardDrive, Info, Layers, Link2, ListChecks, MemoryStick, Monitor, Play, Star, Target, TriangleAlert, X } from "lucide-react";
import { runAction } from "../../actions/registry";
import type { ProjectInfo } from "../../actions/types";
import { getGeneralEngineState } from "../../api";
import type { ComputeMode, StartPayload } from "../../shared/types";
import { OUTPUT_PICS } from "./outputs";
import { writeClock, writeLastStart } from "./runClock";
import ProcessingOptions from "./ProcessingOptions";
import { orthoResolution, outputsFrom, processingPayload, withOutputs, type ProcOptions } from "./procOptions";
import "./process.css";

type PresetId = "low" | "balanced" | "high" | "ultra";
type Preset = { id: PresetId; pc: StartPayload["pc_quality"]; name: string; level: number; blurb: string; minPer156: number; points: string; mesh: string; ram: number; best: string };

// Time and size figures are guides from earlier test runs on a 156-photo, 24 MP survey.
const PRESETS: Preset[] = [
  { id: "low", pc: "low", name: "Low", level: 1, blurb: "Quick preview", minPer156: 25, points: "2.7 M", mesh: "Basic", ram: 8, best: "Check" },
  { id: "balanced", pc: "medium", name: "Balanced", level: 2, blurb: "Best for most surveys", minPer156: 45, points: "7.9 M", mesh: "Medium", ram: 16, best: "Everyday" },
  { id: "high", pc: "high", name: "High", level: 3, blurb: "Sharp final maps", minPer156: 70, points: "15.8 M", mesh: "High", ram: 24, best: "Final maps" },
  { id: "ultra", pc: "ultra", name: "Ultra High", level: 4, blurb: "Maximum detail", minPer156: 150, points: "32 M", mesh: "Max", ram: 48, best: "Measuring" },
];

/** What the user can tick. "textured" and "report" are not shown: the report is always made, the
 * textured model follows the orthomosaic / mesh (the backend builds the orthomosaic from it). */
type OutKey = "dense" | "mesh" | "ortho" | "dsm" | "dtm" | "contours";
const OUTPUTS: { key: OutKey; label: string; pic: string; needs?: OutKey; note?: string }[] = [
  { key: "dense", label: "Point cloud", pic: OUTPUT_PICS.pointcloud },
  { key: "mesh", label: "3D mesh", pic: OUTPUT_PICS.mesh, needs: "dense" },
  { key: "ortho", label: "Orthomosaic", pic: OUTPUT_PICS.ortho, needs: "mesh", note: "needs 3D mesh" },
  { key: "dsm", label: "DSM", pic: OUTPUT_PICS.dsm, needs: "dense" },
  { key: "dtm", label: "DTM", pic: OUTPUT_PICS.dtm, needs: "dense" },
  { key: "contours", label: "Contours", pic: OUTPUT_PICS.contours, needs: "dtm", note: "needs DTM" },
];
const ALL_ON: Record<OutKey, boolean> = { dense: true, mesh: true, ortho: true, dsm: true, dtm: true, contours: true };

/** Ticking an output also ticks what it is built from; unticking one also unticks what is built from it. */
export function toggleOutput(sel: Record<OutKey, boolean>, key: OutKey): Record<OutKey, boolean> {
  const next = { ...sel, [key]: !sel[key] };
  if (next[key]) {
    let k: OutKey | undefined = key;
    while (k) {
      next[k] = true;
      k = OUTPUTS.find((o) => o.key === k)?.needs;
    }
  } else {
    let changed = true;
    while (changed) {
      changed = false;
      for (const o of OUTPUTS) if (next[o.key] && o.needs && !next[o.needs]) { next[o.key] = false; changed = true; }
    }
  }
  return next;
}

function duration(minutes: number) {
  const m = Math.max(5, Math.round(minutes / 5) * 5);
  if (m < 60) return `${m} min`;
  const h = Math.floor(m / 60);
  const r = m % 60;
  return r ? `${h} h ${r}` : `${h} h`;
}

type Specs = { threads: number | null; cores: number | null; ramTotal: number | null; gpu: string | null; diskFree: number | null };
type Props = { project: ProjectInfo; photoCount: number; onClose: () => void; onStarted: () => void };

export default function QualityDialog({ project, photoCount, onClose, onStarted }: Props) {
  const [specs, setSpecs] = useState<Specs>({ threads: navigator.hardwareConcurrency || null, cores: null, ramTotal: null, gpu: null, diskFree: null });
  const [choice, setChoice] = useState<PresetId | null>(null);
  const [outs, setOuts] = useState<Record<OutKey, boolean>>(ALL_ON);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [optsOpen, setOptsOpen] = useState(false);

  useEffect(() => {
    let alive = true;
    runAction("system_metrics", undefined)
      .then((res) => {
        if (!alive) return;
        const m = res.metrics as typeof res.metrics & { ram_total_gb?: number | null; cpu_threads?: number | null; cpu_cores?: number | null };
        const drive = (project.root || "").slice(0, 2).toUpperCase();
        const disk = (m.disks ?? []).find((d) => d.label.toUpperCase() === drive) ?? (m.disks ?? [])[0];
        const free = disk && disk.total_gb != null && disk.used_gb != null ? Math.round(disk.total_gb - disk.used_gb) : null;
        setSpecs((s) => ({ threads: m.cpu_threads ?? s.threads, cores: m.cpu_cores ?? null, ramTotal: m.ram_total_gb ?? null, gpu: m.gpu_available ? m.gpu_name : null, diskFree: free }));
      })
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [project.root]);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape" && !busy && !optsOpen) onClose();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [busy, onClose, optsOpen]);

  const recommended: PresetId = specs.ramTotal != null && specs.ramTotal < 16 ? "low" : "balanced";
  const picked = choice ?? recommended;
  const preset = PRESETS.find((p) => p.id === picked) ?? PRESETS[1];
  const cards = useMemo(
    () => PRESETS.map((p) => ({ p, time: duration((p.minPer156 * Math.max(photoCount, 1)) / 156), tooBig: specs.ramTotal != null && p.ram > specs.ramTotal })),
    [photoCount, specs.ramTotal],
  );
  const anyOut = Object.values(outs).some(Boolean);
  const gpuShort = specs.gpu ? specs.gpu.replace(/\(R\)|\(TM\)|Graphics|Intel|NVIDIA|GeForce|AMD|Radeon/gi, "").replace(/\s+/g, " ").trim() || specs.gpu : null;

  async function start(o: ProcOptions) {
    const sel = outputsFrom(o);
    setBusy(true);
    setError(null);
    try {
      let mode: ComputeMode = "auto";
      try {
        mode = (await getGeneralEngineState()).requested_mode ?? "auto";
      } catch {
        /* keep auto */
      }
      // Processing options > Resources: "Use GPU where supported" off runs this job on the CPU only.
      if (!o.useGpu) mode = "cpu";
      const params = {
        project_path: project.project_path,
        dataset_name: project.dataset_name,
        dsm: sel.dsm,
        dtm: sel.dtm,
        fast_orthophoto: false,
        skip_orthophoto: !sel.ortho,
        skip_contours: !sel.contours,
        orthophoto_resolution: orthoResolution(o),
        pc_quality: preset.pc,
        compute_mode: mode,
        outputs: { ...sel, textured: sel.ortho || sel.mesh, report: true },
        processing_options: processingPayload(o),
      };
      await runAction("run_processing_pipeline", params);
      writeLastStart(project, params);
      writeClock(project, { start: Date.now() });
      onStarted();
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not start processing");
      setBusy(false);
    }
  }

  const host = document.querySelector(".p3-app") ?? document.body;
  return createPortal(
    <div className="p3-q-scrim" role="dialog" aria-modal="true" onMouseDown={() => !busy && onClose()}>
      <div className="p3-q-dlg" onMouseDown={(e) => e.stopPropagation()}>
        <div className="p3-q-hd">
          <div><h2>Processing quality</h2><div className="sb">Higher quality = more detail, more time.</div></div>
          <div className="p3-q-chips">
            <span className="chip"><Cpu size={14} />CPU <b>{specs.cores ? `${specs.cores} cores` : specs.threads ? `${specs.threads} threads` : "—"}</b></span>
            {specs.ramTotal != null ? <span className="chip"><MemoryStick size={14} />RAM <b>{Math.round(specs.ramTotal)} GB</b></span> : null}
            <span className="chip"><Monitor size={14} />GPU <b title={specs.gpu ?? undefined}>{gpuShort ?? "None"}</b></span>
            {specs.diskFree != null ? <span className="chip"><HardDrive size={14} />Free <b>{specs.diskFree} GB</b></span> : null}
          </div>
          <button type="button" className="p3-q-x" aria-label="Close" onClick={onClose} disabled={busy}><X size={18} /></button>
        </div>

        <div className="p3-q-cards">
          {cards.map(({ p, time, tooBig }) => (
            <button key={p.id} type="button" className={`p3-q-c${p.id === picked ? " sel" : ""}`} onClick={() => setChoice(p.id)} aria-pressed={p.id === picked}>
              {p.id === recommended ? <span className="tag"><Star size={11} fill="currentColor" />Recommended</span> : null}
              {tooBig ? <span className="wn"><TriangleAlert size={12} />Needs more RAM</span> : null}
              <div className="nm">{p.name}<span className="lv">{[1, 2, 3, 4].map((k) => <i key={k} className={k <= p.level ? "f" : ""} />)}</span><i className="rd" /></div>
              <div className="bl">{p.blurb}</div>
              <div className="tm"><Clock size={19} />{time}</div>
              <div className="st">
                <span title="Dense points"><Cloud size={15} />{p.points}<small>points</small></span>
                <span title="Mesh detail"><Box size={15} />{p.mesh}<small>mesh</small></span>
                <span title="Memory needed"><MemoryStick size={15} />{p.ram} GB<small>RAM</small></span>
                <span title="Best for"><Target size={15} />{p.best}</span>
              </div>
            </button>
          ))}
        </div>

        <div className="p3-q-sec">
          <Layers size={15} />Outputs<span className="hint">Tick what you need</span>
          <button type="button" className="sall" onClick={() => setOuts(ALL_ON)}><ListChecks size={14} />All</button>
        </div>
        <div className="p3-q-og">
          {OUTPUTS.map((o) => (
            <button key={o.key} type="button" className={`p3-q-o${outs[o.key] ? " on" : ""}`} aria-pressed={outs[o.key]} onClick={() => setOuts((s) => toggleOutput(s, o.key))}>
              <span className="cb">{outs[o.key] ? "✓" : ""}</span>
              <span className="pic" style={{ backgroundImage: `url(${o.pic})` }} />
              {o.label}
              {o.note ? <small><Link2 size={10} />{o.note}</small> : null}
            </button>
          ))}
        </div>

        {error ? <div className="p3-q-err"><CircleAlert size={15} />{error}</div> : null}
        {!anyOut ? <div className="p3-q-err soft"><Info size={15} />Nothing ticked: only the camera positions and quality report will be made.</div> : null}
        <div className="p3-q-ft">
          <span className="nt"><Info size={14} />You can run again later with other settings.</span>
          <button type="button" className="ca" onClick={onClose} disabled={busy}>Cancel</button>
          <button type="button" className="go" onClick={() => { setError(null); setOptsOpen(true); }} disabled={busy}><Play size={16} fill="currentColor" />{busy ? "Starting…" : "Next"}</button>
        </div>
      </div>
      {optsOpen ? (
        <ProcessingOptions project={project} onClose={() => !busy && setOptsOpen(false)}
          startMode={{ seed: (o) => withOutputs(o, outs), onStart: (o) => void start(o), busy, error }} />
      ) : null}
    </div>,
    host,
  );
}
