// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { createPortal } from "react-dom";
import { Box, Check, Layers, ChevronDown, ChevronRight, SlidersHorizontal, CircleAlert, Map as MapIcon, Play, Share2, Square, TriangleAlert, Terminal } from "lucide-react";
import { runAction } from "../../actions/registry";
import type { CameraInfoResult, ProcessingJob, ProjectInfo } from "../../actions/types";
import RunTabs from "./RunTabs";

import type { ImageScanItem, JobStatus, ProductScene } from "../../shared/types";
import PhotoMap, { type MapPhoto, type MapStyle } from "../trajectory/PhotoMap";
import { inFlightOrder, surveyStats } from "../trajectory/TrajectoryScreen";
import RayCloudView from "./RayCloudView";
import ViewerScene from "./ViewerScene";
import { useViewerData } from "./viewerData";
import MatchLiveView, { type MatchStats } from "./MatchLiveView";
import ProcessingOptions from "./ProcessingOptions";
import { readOptions, summary as optSummary } from "./procOptions";
import { readClock, writeClock, readStepTimes, writeStepTimes } from "./runClock";
import {
  DEFAULT_STAGE_WEIGHTS,
  GROUPS,
  STEP_ORDER,
  activeLabel,
  computeSteps,
  createState,
  currentGroup,
  feed,
  overallProgress,
  stepProgress,
  type ProgressCtx,
  type ProcState,
  type StepState,
} from "./steps";
import "../trajectory/trajectory.css";
import "./process.css";

type Props = {
  project: ProjectInfo | null;
  onNotice: (text: string, bad?: boolean) => void;
  onGoTrajectory: () => void;
  onOpenResults: () => void;
  /** open another project's run (several runs can go at the same time) */
  onSwitchRun?: (job: ProcessingJob) => void;
};

const GREEN = "#22c55e";
const RED = "#e5484d";
const LAYER_W_KEY = "p3.process.layersW";
const MIN_W = 210;
const MAX_W = 460;

const clock2 = (sec: number) => {
  const s = Math.max(0, Math.floor(sec));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const r = s % 60;
  const mm = String(m).padStart(2, "0");
  const ss = String(r).padStart(2, "0");
  return h ? `${h}:${mm}:${ss}` : `${mm}:${ss}`;
};
const mins = (sec: number) => {
  const m = Math.max(1, Math.round(sec / 60));
  return m < 60 ? `${m} min` : `${Math.floor(m / 60)} h ${m % 60} min`;
};
const GROUP_STAGES: Record<number, string[]> = { 2: ["openmvs", "odm_filterpoints", "odm_dem", "odm_orthophoto"], 3: ["odm_georeferencing", "odm_meshing", "mvs_texturing", "odm_report", "odm_postprocess"] };
const EMPTY_PTS: Array<{ x: number; y: number; z: number }> = [];
const base = (p: string) => p.split(/[\\/]/).pop() ?? p;

function readWidth() {
  try {
    const v = Number(localStorage.getItem(LAYER_W_KEY));
    return v >= MIN_W && v <= MAX_W ? v : 280;
  } catch {
    return 280;
  }
}

type Row = { key?: LayerKey; label: string; on?: boolean; kids?: Row[]; live?: boolean; dot?: string; hint?: string; busy?: boolean; count?: string };

// Layers panel <-> 3D view. Kept per project for this browser session.
type LayerKey = "cams" | "rays" | "tie" | "auto" | "gcps" | "cloud" | "mesh";
type LayerState = { on: Record<LayerKey, boolean>; touched: LayerKey[]; auto: LayerKey[] };
const LAYER_DEFAULT: Record<LayerKey, boolean> = { cams: true, rays: false, tie: true, auto: true, gcps: false, cloud: false, mesh: false };
// switched on automatically the first time their data exists (unless the user already switched them)
const LAYER_AUTO_ON: LayerKey[] = ["cams", "tie", "auto", "gcps", "cloud", "mesh"];
function readLayers(key: string): LayerState {
  try {
    const v = key ? JSON.parse(sessionStorage.getItem(key) || "null") : null;
    if (v && v.on) return { on: { ...LAYER_DEFAULT, ...v.on }, touched: v.touched ?? [], auto: v.auto ?? [] };
  } catch {
    /* optional */
  }
  return { on: { ...LAYER_DEFAULT }, touched: [], auto: [] };
}
function writeLayers(key: string, v: LayerState) {
  try {
    if (key) sessionStorage.setItem(key, JSON.stringify(v));
  } catch {
    /* optional */
  }
}
const fmtCount = (n?: number | null) => (n == null ? undefined : n >= 1e6 ? `${(n / 1e6).toFixed(1)}M` : n.toLocaleString());


// Log console history: survives new runs, screen changes and reloads (per project). Never cleared automatically.
const LOG_CAP = 5000;
const logMem = new Map<string, string[]>();
const logKey = (k: string) => `p3.proclog.${k}`;
function loadLog(k: string): string[] {
  if (!k) return [];
  const hit = logMem.get(k);
  if (hit) return hit;
  let out: string[] = [];
  try { const raw = window.localStorage.getItem(logKey(k)); if (raw) out = JSON.parse(raw) as string[]; } catch { /* ignore */ }
  logMem.set(k, out);
  return out;
}
function saveLog(k: string, v: string[]) {
  if (!k) return;
  logMem.set(k, v);
  try { window.localStorage.setItem(logKey(k), JSON.stringify(v.slice(-2000))); } catch { /* ignore */ }
}

export default function ProcessScreen({ project, onNotice, onGoTrajectory, onOpenResults, onSwitchRun }: Props) {
  const procRef = useRef<ProcState>(createState());
  const sinceRef = useRef(0);
  const [version, setVersion] = useState(0);
  const [optsOpen, setOptsOpen] = useState(false);
  const [optsTick, setOptsTick] = useState(0);
  const [status, setStatus] = useState<JobStatus>("idle");
  const [lines, setLines] = useState<string[]>([]);
  const [now, setNow] = useState(() => Date.now());
  const [images, setImages] = useState<ImageScanItem[]>([]);
  const [scene, setScene] = useState<ProductScene | null>(null);
  const [view, setView] = useState<"map" | "match" | "3d">("map");
  const [matchStats, setMatchStats] = useState<MatchStats | null>(null);
  // Camera clicked in the 3D view and its real reconstruction data.
  const [camSel, setCamSel] = useState<{ name: string; data: CameraInfoResult | null; error: string | null } | null>(null);
  const camReq = useRef(0);
  // Point Cloud step: real dense points the engine's filtering has written so far (sampled), see api/dense_live.py.
  const liveSeen = useRef<string[]>([]);
  const liveBuf = useRef<{ xyz: Float32Array[]; rgb: Uint8Array[]; photos: number; points: number }>({ xyz: [], rgb: [], photos: 0, points: 0 });
  const [liveDense, setLiveDense] = useState<{ xyz: Float32Array; rgb: Uint8Array; photos: number; points: number } | null>(null);
  const userPickedView = useRef(false);
  const [mapStyle] = useState<MapStyle>("satellite");
  const layKey = project ? `p3.process.layers|${project.project_path}|${project.dataset_name}` : "";
  const [lay, setLayRaw] = useState<LayerState>(() => readLayers(layKey));
  useEffect(() => setLayRaw(readLayers(layKey)), [layKey]);
  const setLay = useCallback(
    (fn: (p: LayerState) => LayerState) =>
      setLayRaw((p) => {
        const n = fn(p);
        if (n !== p) writeLayers(layKey, n);
        return n;
      }),
    [layKey],
  );
  const showCams = lay.on.cams;
  const showTie = lay.on.tie && lay.on.auto;
  const showRays = lay.on.rays;
  const showCloud = lay.on.cloud;
  const showMesh = lay.on.mesh;
  const [meshBusy, setMeshBusy] = useState(false);
  const [rayRows, setRayRows] = useState<number[] | null>(null);
  const [tieOpen, setTieOpen] = useState(true);
  const [layersW, setLayersW] = useState(readWidth);
  const [confirmStop, setConfirmStop] = useState(false);
  const [stopping, setStopping] = useState(false);
  const [history, setHistory] = useState<Record<string, number> | null>(null);
  const [startedAt, setStartedAt] = useState<number | null>(null);
  const [endedAt, setEndedAt] = useState<number | null>(null);
  const stepTimes = useRef<Record<string, { start?: number; end?: number }>>({});
  const prevSteps = useRef<Record<string, StepState>>({});
  const stageClock = useRef<{ name: string | null; start: number }>({ name: null, start: Date.now() });
  const maxFrac = useRef(0);
  const etaRef = useRef<{ eta: number; t: number } | null>(null);
  const consoleRef = useRef<HTMLDivElement | null>(null);
  const stick = useRef(true);
  const sceneTried = useRef(false);
  const noticeRef = useRef(onNotice);
  noticeRef.current = onNotice;

  const key = project ? `${project.project_path}|${project.dataset_name}` : "";

  const resetRun = useCallback(() => {
    const spaced = procRef.current.spaced;
    procRef.current = createState();
    procRef.current.spaced = spaced;
    sceneTried.current = false;
    userPickedView.current = false;
    stepTimes.current = {};
    prevSteps.current = {};
    maxFrac.current = 0;
    etaRef.current = null;
    setScene(null);
    setView("map");
    liveSeen.current = [];
    liveBuf.current = { xyz: [], rgb: [], photos: 0, points: 0 };
    setLiveDense(null);
    setVersion((v) => v + 1);
  }, []);

  // Fresh state whenever the project changes.
  useEffect(() => {
    resetRun();
    setLines(loadLog(key));
    sinceRef.current = 0;
    setStatus("idle");
    const c = project ? readClock(project) : null;
    setStartedAt(c?.start ?? null);
    setEndedAt(c?.end ?? null);
    stepTimes.current = project && c ? readStepTimes(project) : {};
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [key]);

  // Photos with GPS for the map and the area figure.
  // The list is cleared only when another project opens. While a run is going the project info is
  // refreshed again and again; a moment with no folder or count must not wipe the photo positions
  // (that made the flight path disappear from the Map and Matches views until the screen was reopened).
  const imagesFor = useRef("");
  useEffect(() => {
    if (imagesFor.current !== key) {
      imagesFor.current = key;
      setImages([]);
    }
    const folder = project?.images_path;
    if (!folder || !project?.image_count) return;
    let alive = true;
    runAction("image_scan", { folder, include_sharpness: false, project_root: project?.root })
      .then((res) => {
        if (!alive) return;
        procRef.current.spaced = res.images.map((im) => im.name.toLowerCase()).filter((n) => /\s/.test(n));
        setImages(inFlightOrder(res.images));
      })
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [project?.images_path, project?.image_count]);

  // Measured stage times from earlier runs of this project (for the time-left estimate).
  useEffect(() => {
    if (!project) return;
    let alive = true;
    runAction("project_timing", { project_path: project.project_path, dataset_name: project.dataset_name })
      .then((res) => alive && setHistory(res.source === "measured" && res.total_seconds > 0 ? res.stages : null))
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [key, project]);

  // Poll the real log. Attaches to a run already in progress, and replays a finished one.
  const poll = useCallback(async () => {
    try {
      if (!project) return null;
      const res = await runAction("processing_logs", { since: sinceRef.current, project_path: project.project_path, dataset_name: project.dataset_name });
      // The backend restarts its numbering for every run: a smaller number means a new run began.
      if (res.next < sinceRef.current) {
        resetRun();
        setLines((prev) => { const n = [...prev, "──────── New run started ────────"].slice(-LOG_CAP); saveLog(key, n); return n; });
        sinceRef.current = 0;
        return "restart";
      }
      // The backend keeps one run in memory and does not say which project it belongs to. A finished or
      // failed run is only shown for a project this app started it for; a running one is always shown.
      const live = res.status === "running" || res.status === "stopping";
      const mine = live || (project ? readClock(project) !== null : false);
      if (!mine) {
        sinceRef.current = res.next;
        setStatus("idle");
        return "idle";
      }
      if (res.lines.length) {
        const fresh = res.lines.map((l) => l.line);
        for (const l of fresh) feed(procRef.current, l);
        const replay = sinceRef.current === 0;
        setLines((prev) => {
          // A run already saved in this console is replayed from line 0 by the backend: do not add it twice.
          if (replay && prev.length) {
            const at = prev.indexOf(fresh[0]);
            if (at >= 0 && fresh.every((l, j) => prev[at + j] === l || at + j >= prev.length)) {
              const n = [...prev.slice(0, at), ...fresh].slice(-LOG_CAP);
              saveLog(key, n);
              return n;
            }
            const n = [...prev, "──────── New run started ────────", ...fresh].slice(-LOG_CAP);
            saveLog(key, n);
            return n;
          }
          const n = [...prev, ...fresh].slice(-LOG_CAP);
          saveLog(key, n);
          return n;
        });
        setVersion((v) => v + 1);
      }
      sinceRef.current = res.next;
      setStatus((old) => (old === res.status ? old : res.status));
      return res.status;
    } catch {
      return null;
    }
  }, [project, resetRun, key]);

  useEffect(() => {
    if (!project) return;
    let alive = true;
    let timer: number | null = null;
    const tick = async () => {
      const st = await poll();
      if (!alive) return;
      const done = st === "finished" || st === "failed" || st === "idle";
      if (st === "restart") {
        timer = window.setTimeout(tick, 100);
        return;
      }
      timer = window.setTimeout(tick, done ? 4000 : 1200);
    };
    tick();
    return () => {
      alive = false;
      if (timer) window.clearTimeout(timer);
    };
  }, [key, project, poll]);

  // Clock: 1 s tick while running.
  const running = status === "running" || status === "stopping";
  useEffect(() => {
    if (!running) return;
    const id = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(id);
  }, [running]);

  useEffect(() => {
    if (!project) return;
    if (running) {
      setStartedAt((s) => {
        if (s) return s;
        const t = Date.now();
        writeClock(project, { start: t });
        return t;
      });
      setEndedAt(null);
    } else if (status === "finished" || status === "failed") {
      setStartedAt((s) => {
        const start = s ?? Date.now();
        const c = readClock(project);
        const end = c?.end ?? Date.now();
        if (!c?.end) writeClock(project, { start, end });
        setEndedAt(end);
        return start;
      });
    }
  }, [status, running, project]);

  // When a run we were watching finishes, go straight to Results (a run that had already finished before this screen opened does not jump).
  const sawRunning = useRef(false);
  const openResultsRef = useRef(onOpenResults);
  openResultsRef.current = onOpenResults;
  useEffect(() => {
    if (status === "running") sawRunning.current = true;
    else if (status === "finished" && sawRunning.current && !procRef.current.failed) {
      sawRunning.current = false;
      const t = window.setTimeout(() => openResultsRef.current(), 1500);
      return () => window.clearTimeout(t);
    }
    return undefined;
  }, [status]);

  // Processing options > Notifications: a sound and / or a desktop notification when a run we watched ends.
  const notifyArmed = useRef(false);
  useEffect(() => {
    if (status === "running") {
      notifyArmed.current = true;
      return;
    }
    if ((status !== "finished" && status !== "failed") || !notifyArmed.current || !project) return;
    notifyArmed.current = false;
    const o = readOptions(project).opts;
    const ok = status === "finished" && !procRef.current.failed;
    if (!ok && !o.notifyError) return;
    if (o.sound) playChime(ok);
    if (o.desktopNote) desktopNotice(ok ? "Processing complete" : "Processing stopped", `${project.dataset_name}: ${ok ? "your maps and models are ready." : "see the log for the reason."}`);
  }, [status, project]);

  const proc = procRef.current;
  const steps = useMemo(() => computeSteps(proc, status), [proc, version, status]); // eslint-disable-line react-hooks/exhaustive-deps

  // Remember how long each step took (kept across screens and reloads).
  useEffect(() => {
    const t = Date.now();
    let changed = false;
    for (const id of STEP_ORDER) {
      const was = prevSteps.current[id];
      const st = steps[id];
      const rec = (stepTimes.current[id] ??= {});
      if (st === "active" && was !== "active" && rec.start === undefined) { rec.start = t; changed = true; }
      if ((st === "done" || st === "failed") && was === "active" && rec.end === undefined) { rec.end = t; changed = true; }
    }
    prevSteps.current = { ...steps };
    if (changed && project) writeStepTimes(project, stepTimes.current);
  }, [steps]); // eslint-disable-line react-hooks/exhaustive-deps

  const onCameraClick = useCallback(
    (picked: string | null) => {
      if (!picked || !project) {
        setCamSel(null);
        return;
      }
      const name = base(picked);
      const req = ++camReq.current;
      setCamSel({ name, data: null, error: null });
      runAction("camera_info", { project_path: project.project_path, dataset_name: project.dataset_name, image: name })
        .then((data) => {
          if (camReq.current === req) setCamSel({ name, data, error: null });
        })
        .catch((e) => {
          if (camReq.current === req) setCamSel({ name, data: null, error: e instanceof Error ? e.message : "Could not read this camera" });
        });
    },
    [project],
  );

  // 3D view data, read from the run's files; re-read when a stage finishes.
  const vTrigger = `${scene ? 1 : 0}|${steps.refine}|${steps.cloud}|${steps.mesh}|${steps.texture}|${status}|${proc.denseFinal}`;
  const vd = useViewerData(project, vTrigger, lay.on.cloud);
  // Rays: the tie points the selected camera sees (from the run's tracks)
  useEffect(() => {
    setRayRows(null);
    if (!lay.on.rays || !camSel?.name || !vd.query) return;
    let alive = true;
    fetch(`/api/viewer/rays?${vd.query}&name=${encodeURIComponent(camSel.name)}`)
      .then((r) => (r.ok ? r.json() : null))
      .then((j) => alive && setRayRows(j?.rows ?? null))
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [lay.on.rays, camSel?.name, vd.query]);

  // While photos are being matched, show the live match graph (unless the user chose a view); the 3D view takes over when matching is done.
  const matchingActive = steps.matching === "active";
  useEffect(() => {
    if (matchingActive && !userPickedView.current) setView("match");
  }, [matchingActive]);

  // After matching finishes, fetch the real solved cameras + tie points and show the 3D view.
  const matchedDone = proc.finished.has("opensfm");
  useEffect(() => {
    if (!project || !matchedDone || sceneTried.current) return;
    sceneTried.current = true;
    runAction("load_scene", { project_path: project.project_path, dataset_name: project.dataset_name })
      .then((s) => {
        setScene(s);
        if (!userPickedView.current && s.sparse_points?.length) setView("3d");
      })
      .catch(() => {
        sceneTried.current = false;
        window.setTimeout(() => setVersion((v) => v + 1), 5000);
      });
  }, [matchedDone, project, version]);

  // When the run ends, read the scene again so the dense cloud / mesh layers can find their files.
  const finalScene = useRef(false);
  useEffect(() => {
    if (!project || status !== "finished" || !scene || finalScene.current) return;
    finalScene.current = true;
    runAction("load_scene", { project_path: project.project_path, dataset_name: project.dataset_name }).then(setScene).catch(() => undefined);
  }, [status, scene, project]);


  // Keep the console pinned to the newest line unless the user scrolls up.
  // Footer "Log" button: bring the log console into view (works on first open and when already on this screen).
  useEffect(() => {
    const w = window as unknown as { __p3OpenLog?: boolean };
    const show = () => {
      w.__p3OpenLog = false;
      const el = consoleRef.current?.closest(".p3-pr-cons") as HTMLElement | null;
      if (!el) return;
      el.scrollIntoView({ behavior: "smooth", block: "center" });
      el.style.transition = "box-shadow .3s";
      el.style.boxShadow = "0 0 0 3px #3b82f6";
      window.setTimeout(() => { el.style.boxShadow = ""; }, 1400);
      const body = consoleRef.current;
      if (body) { stick.current = true; body.scrollTop = body.scrollHeight; }
    };
    if (w.__p3OpenLog) window.setTimeout(show, 150);
    window.addEventListener("p3-open-log", show);
    return () => window.removeEventListener("p3-open-log", show);
  }, []);

  useEffect(() => {
    const go = () => { const el = consoleRef.current; if (el && stick.current) el.scrollTop = el.scrollHeight; };
    go();
    const id = window.requestAnimationFrame(go);
    return () => window.cancelAnimationFrame(id);
  }, [lines]);

  const mapPhotos: MapPhoto[] = useMemo(
    () => images.filter((im) => im.has_gps && im.lat != null && im.lon != null).map((im) => ({ path: im.path, name: im.name, lat: im.lat as number, lon: im.lon as number })),
    [images],
  );

  // Initial Processing: cameras the engine has added so far ("Camera added" log lines), placed at their
  // photo GPS position until the solved cameras arrive with the scene. Pending cameras are not drawn.
  const gpsLocal = useMemo(() => {
    const gp = images.filter((im) => im.has_gps && im.lat != null && im.lon != null);
    if (!gp.length) return null;
    const lat0 = gp.reduce((a, im) => a + (im.lat as number), 0) / gp.length;
    const lon0 = gp.reduce((a, im) => a + (im.lon as number), 0) / gp.length;
    const k = Math.cos((lat0 * Math.PI) / 180);
    const byName = new Map<string, { x: number; y: number; z: number }>();
    for (const im of gp) byName.set(im.name.toLowerCase(), { x: ((im.lon as number) - lon0) * 111320 * k, y: ((im.lat as number) - lat0) * 110574, z: im.alt ?? 0 });
    return { byName, all: [...byName.values()] };
  }, [images]);
  const addedCount = proc.added.length;
  const liveCams = useMemo(() => {
    if (scene || !gpsLocal || !addedCount) return null;
    const out: Array<{ x: number; y: number; z: number }> = [];
    for (const n of proc.added) {
      const p = gpsLocal.byName.get(base(n).toLowerCase());
      if (p) out.push(p);
    }
    return out;
  }, [scene, gpsLocal, addedCount]); // eslint-disable-line react-hooks/exhaustive-deps
  const refineActive = steps.refine === "active";
  // Poll only while the engine's filtering step is writing its per-photo point files.
  const fusing = running && proc.running === "odm_filterpoints";
  useEffect(() => {
    if (!project || !fusing) return;
    let alive = true;
    let busy = false;
    const pull = async () => {
      if (busy) return;
      busy = true;
      try {
        const r = await runAction("dense_live", { project_path: project.project_path, dataset_name: project.dataset_name, seen: liveSeen.current });
        if (!alive || !r.photos.length) return;
        const b = liveBuf.current;
        for (const ph of r.photos) {
          liveSeen.current.push(ph.file);
          b.xyz.push(Float32Array.from(ph.xyz));
          b.rgb.push(Uint8Array.from(ph.rgb));
          b.photos += 1;
          b.points += ph.points;
        }
        const n = b.xyz.reduce((a, x) => a + x.length, 0);
        const xyz = new Float32Array(n);
        const rgb = new Uint8Array(n);
        let o = 0;
        b.xyz.forEach((x, i) => {
          xyz.set(x, o);
          rgb.set(b.rgb[i], o);
          o += x.length;
        });
        setLiveDense({ xyz, rgb, photos: b.photos, points: b.points });
      } catch {
        /* next poll tries again */
      } finally {
        busy = false;
      }
    };
    pull();
    const id = window.setInterval(pull, 1500);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, [project, fusing]);
  // Once real dense points arrive they stay until the run ends (cleared only when a new run starts);
  // the final cloud (Point clouds layer) replaces them when it is switched on.
  const showLive = !!liveDense && showCloud && !vd.dense;
  const sa = vd.manifest?.stages_available;
  const avail: Record<LayerKey, boolean> = {
    // from the manifest (what the run has written), so the first look at a project knows it all at once
    cams: !!sa?.cameras || !!liveCams?.length,
    rays: !!sa?.tracks && !!sa?.cameras,
    tie: !!sa?.tie_points,
    auto: !!sa?.tie_points,
    gcps: !!sa?.gcps,
    cloud: !!sa?.dense || !!liveDense,
    mesh: !!sa?.mesh,
  };
  const availSig = (Object.keys(avail) as LayerKey[]).filter((k) => avail[k]).join(",");
  const manifestLoaded = !!vd.manifest;
  useEffect(() => {
    if (!manifestLoaded) return;
    setLay((p) => {
      let changed = false;
      const on = { ...p.on };
      const auto = [...p.auto];
      // first look at this project in this session: data already there keeps the default layers;
      // data that appears later (a stage finishes, live points) switches its layer on once
      const seeding = p.auto.length === 0;
      for (const k of availSig.split(",").filter(Boolean) as LayerKey[]) {
        if (p.auto.includes(k)) continue;
        auto.push(k);
        changed = true;
        if (!seeding && LAYER_AUTO_ON.includes(k) && !p.touched.includes(k)) on[k] = true;
      }
      if (seeding && !auto.length) auto.push("rays" as LayerKey); // remember the look even with no data yet
      return changed || seeding ? { ...p, on, auto } : p;
    });
  }, [availSig, manifestLoaded, setLay]);
  const toggleLayer = (k: LayerKey) =>
    setLay((p) => {
      const on = { ...p.on };
      const v = !on[k];
      on[k] = v;
      const touched = new Set(p.touched);
      touched.add(k);
      if (k === "tie") {
        // the parent switches its children
        on.auto = v && avail.auto;
        on.gcps = v && avail.gcps;
        touched.add("auto");
        touched.add("gcps");
      } else if (k === "auto" || k === "gcps") {
        if (v) on.tie = true;
        else if (!on.auto && !on.gcps) on.tie = false;
      }
      return { ...p, on, touched: [...touched] };
    });
  const outliers = vd.cams.filter((c) => c.inlier === false).length;
  useEffect(() => {
    if (refineActive && liveCams?.length && !userPickedView.current) setView("3d");
  }, [refineActive, liveCams]);

  const solvedNames = useMemo(() => {
    if (!scene) return null;
    return new Set(scene.cameras.map((c) => base(c.id).toLowerCase()));
  }, [scene]);

  const colors = useMemo(() => {
    const out: Record<string, string> = {};
    for (const p of mapPhotos) {
      const n = p.name.toLowerCase();
      if (solvedNames) out[p.path] = solvedNames.has(n) ? GREEN : RED;
      else if (status === "finished") out[p.path] = GREEN;
      else out[p.path] = proc.photos.has(n) ? GREEN : RED;
    }
    return out;
  }, [mapPhotos, solvedNames, proc, version, status]); // eslint-disable-line react-hooks/exhaustive-deps

  const greenCount = useMemo(() => Object.values(colors).filter((c) => c === GREEN).length, [colors]);
  const failedCams = solvedNames ? mapPhotos.length - greenCount : 0;

  const weights = history ?? DEFAULT_STAGE_WEIGHTS;
  if (proc.running !== stageClock.current.name) stageClock.current = { name: proc.running, start: Date.now() };
  const pctx: ProgressCtx = {
    matchDone: matchStats?.done ?? 0,
    matchTotal: matchStats?.total ?? 0,
    imageCount: project?.image_count ?? 0,
    stageElapsed: (now - stageClock.current.start) / 1000,
    measured: history != null,
  };
  const skippedStages = new Set<string>();
  if (steps.cloud === "skipped") { skippedStages.add("openmvs"); skippedStages.add("odm_filterpoints"); }
  if (steps.mesh === "skipped") skippedStages.add("odm_meshing");
  if (steps.texture === "skipped") skippedStages.add("mvs_texturing");
  const isDone = status === "finished" || proc.success;
  const prog = overallProgress(proc, weights, isDone, pctx, skippedStages);
  if (isDone) maxFrac.current = 1;
  else maxFrac.current = Math.max(maxFrac.current, prog.frac);
  const frac = maxFrac.current;
  const pct = isDone ? 100 : Math.min(99, Math.floor(frac * 100));
  const started = startedAt;
  const elapsed = started ? ((endedAt ?? now) - started) / 1000 : 0;
  let eta: number | null = null;
  if (running) {
    const pace = frac >= 0.03 && elapsed > 15 ? Math.max(0, elapsed / frac - elapsed) : null;
    const hist = history != null ? prog.remaining * Math.max(0.5, Math.min(2, pace != null && prog.total > 0 && frac > 0.1 ? (elapsed / (prog.total * frac)) : 1)) : null;
    const raw = hist != null ? (pace != null ? 0.5 * hist + 0.5 * pace : hist) : pace;
    if (raw != null) {
      const prev = etaRef.current;
      const nowS = now / 1000;
      const smooth = prev ? 0.85 * Math.max(0, prev.eta - (nowS - prev.t)) + 0.15 * raw : raw;
      etaRef.current = { eta: smooth, t: nowS };
      eta = smooth;
    }
  }
  const stepClockText = (id: string, st: StepState): string => {
    const t = stepTimes.current[id];
    if (st === "skipped") return "skipped";
    if (!t?.start) return "";
    if (st === "active") return clock2((now - t.start) / 1000);
    if ((st === "done" || st === "failed") && t.end) { const d = (t.end - t.start) / 1000; return d >= 1 ? clock2(d) : ""; }
    return "";
  };

  const group = currentGroup(steps);
  const label = activeLabel(steps);
  const failed = status === "failed" || proc.failed;
  const finished = status === "finished" && !failed;
  const idle = status === "idle" && proc.lineCount === 0;
  const area = useMemo(() => surveyStats(images)?.area ?? "—", [images]);

  async function stop() {
    setStopping(true);
    try {
      await runAction("stop_processing_pipeline", project ? { project_path: project.project_path, dataset_name: project.dataset_name } : undefined);
      setConfirmStop(false);
      noticeRef.current("Stopping — this takes a few seconds.");
      setStatus("stopping");
    } catch (e) {
      noticeRef.current(e instanceof Error ? e.message : "Could not stop", true);
    } finally {
      setStopping(false);
    }
  }

  // Layers panel resize (the app is drawn with CSS zoom, so pixel deltas are divided by it).
  const dragRef = useRef<{ x: number; w: number; z: number } | null>(null);
  function onDown(e: React.PointerEvent<HTMLDivElement>) {
    const app = document.querySelector(".p3-app");
    const z = app ? parseFloat(getComputedStyle(app).getPropertyValue("--p3-zoom")) || 1 : 1;
    dragRef.current = { x: e.clientX, w: layersW, z };
    e.currentTarget.setPointerCapture(e.pointerId);
  }
  function onMove(e: React.PointerEvent<HTMLDivElement>) {
    const d = dragRef.current;
    if (!d) return;
    setLayersW(Math.min(MAX_W, Math.max(MIN_W, Math.round(d.w + (e.clientX - d.x) / d.z))));
  }
  function onUp() {
    if (!dragRef.current) return;
    dragRef.current = null;
    try {
      localStorage.setItem(LAYER_W_KEY, String(layersW));
    } catch {
      /* optional */
    }
  }
  function onKeyResize(e: React.KeyboardEvent<HTMLDivElement>) {
    if (e.key !== "ArrowLeft" && e.key !== "ArrowRight") return;
    e.preventDefault();
    const next = Math.min(MAX_W, Math.max(MIN_W, layersW + (e.key === "ArrowRight" ? 16 : -16)));
    setLayersW(next);
    try {
      localStorage.setItem(LAYER_W_KEY, String(next));
    } catch {
      /* optional */
    }
  }

  if (!project) {
    return (
      <div className="p3-glass p3-pr-empty">
        <h2>No project open</h2>
        <p>Open a project from the Dashboard, then choose Start mapping.</p>
      </div>
    );
  }

  const clockText = new Date(now).toLocaleTimeString([], { hour: "numeric", minute: "2-digit" });
  const vc = vd.manifest?.counts;
  const tieRows: Row[] = [
    { key: "gcps", label: "GCPs / MTPs", on: lay.on.tie && lay.on.gcps, live: avail.gcps, dot: "#ff9f1c", count: fmtCount(vc?.gcps), hint: avail.gcps ? undefined : "This run used no GCPs" },
    { key: "auto", label: "Automatic", on: lay.on.tie && lay.on.auto, live: avail.auto, count: fmtCount(vc?.tie_points) },
  ];
  const layerRows: Row[] = [
    { key: "cams", label: "Cameras", on: showCams, live: avail.cams, dot: "#2f7cf6", count: fmtCount(vd.cams.length || liveCams?.length || null) },
    { key: "rays", label: "Rays", on: showRays, live: avail.rays, dot: "#3ddc84", hint: avail.rays ? "Select a camera to see the tie points it sees" : "Camera tracks · after step 1" },
    { key: "tie", label: "Tie points", on: lay.on.tie, live: avail.tie || avail.gcps, dot: GREEN, kids: tieRows, count: fmtCount(vc?.tie_points) },
    { key: "cloud", label: "Point clouds", on: showCloud, live: avail.cloud, busy: vd.denseBusy, hint: avail.cloud ? undefined : "Dense point cloud · step 2", count: fmtCount(vc?.dense_points ?? (liveDense ? liveDense.points : null)) },
    { label: "Point groups", hint: "Needs point classification (ground, buildings …) · not in the engine" },
    { key: "mesh", label: "Triangle meshes", on: showMesh, live: avail.mesh, busy: meshBusy, hint: avail.mesh ? undefined : "Textured mesh · step 2", count: fmtCount(vc?.triangles) },
    { label: "Objects", hint: "No objects in this run" },
  ];


  const renderRow = (r: Row, depth: number, i: number) => {
    const toggle = () => {
      if (!r.live || !r.key) return;
      toggleLayer(r.key);
      if (view !== "3d" && (vd.cams.length || liveCams?.length)) {
        userPickedView.current = true;
        setView("3d");
      }
    };
    return (
      <div key={`${depth}-${r.label}`} className={`p3-pr-ly${r.live ? "" : " dis"}${i % 2 ? " alt" : ""}`} style={{ paddingLeft: 8 + depth * 20 }} title={r.hint ?? (r.live ? undefined : "Available in Results")}>
        {r.kids ? (
          <button type="button" className="chev" aria-label="Expand" onClick={() => setTieOpen((v) => !v)}>{tieOpen ? <ChevronDown size={14} /> : <ChevronRight size={14} />}</button>
        ) : <span className="chev" />}
        <button type="button" className={`cb${r.on ? " on" : ""}`} disabled={!r.live} aria-pressed={!!r.on} aria-label={r.label} onClick={toggle}>
          {r.on ? <Check size={12} strokeWidth={3.6} /> : null}
        </button>
        {r.dot ? <i className="sw" style={{ background: r.dot }} /> : null}
        <span>{r.label}{r.busy ? " · loading…" : ""}</span>{r.count && r.live ? <small className="ct">{r.count}</small> : null}
      </div>
    );
  };

  return (
    <div className="p3-pr">
      <header className="p3-glass p3-tj-head">
        <div className="p3-tj-ttl">
          <h1>Process</h1>
          <span className="p3-tj-chip">{project.dataset_name}</span>
          <span className="p3-tj-stat"><b>{project.image_count.toLocaleString()}</b> photos</span>
        </div>
        {onSwitchRun ? <RunTabs current={project} onSwitch={onSwitchRun} /> : null}
        <div className="p3-pr-clk">
          <span>Current time<b>{clockText}</b></span>
          <i />
          <span className={failed ? "bad" : finished ? "ok" : running ? "run" : ""}>{failed ? "Stopped after" : finished ? "Took" : running ? "Running" : "Not started"}<b>{started || running ? clock2(elapsed) : "--:--"}</b></span>
        </div>
      </header>

      <div className="p3-pr-body" style={{ ["--lw" as string]: `${layersW}px` }}>
        <section className="p3-glass p3-pr-lay">
          <h2>Layers<small>show / hide in view</small></h2>
          <div className="rows">
            {layerRows.map((r, i) => (
              <div key={r.label}>
                {renderRow(r, 0, i)}
                {r.kids && tieOpen ? r.kids.map((k, j) => renderRow(k, 1, j)) : null}
              </div>
            ))}
          </div>
          <button type="button" className="p3-po-btn" data-v={optsTick} onClick={() => setOptsOpen(true)}>
            <span className="ic"><SlidersHorizontal size={19} /></span>
            <span className="tx"><b>Processing options</b><small>{optSummary(readOptions(project).opts)}</small></span>
            <ChevronRight size={18} />
          </button>
        </section>

        <div className="p3-pr-rsz" role="separator" aria-orientation="vertical" aria-label="Resize layers panel" tabIndex={0} title="Drag to resize · double-click to reset"
          onPointerDown={onDown} onPointerMove={onMove} onPointerUp={onUp} onPointerCancel={onUp}
          onDoubleClick={() => { setLayersW(280); try { localStorage.removeItem(LAYER_W_KEY); } catch { /* optional */ } }}
          onKeyDown={onKeyResize}><i /></div>

        <div className="p3-pr-mid">
          <div className="p3-pr-vw">
            {/* Built fresh each time the Map tab is opened, so the flight path is always drawn
                (a map kept hidden behind the Matches view could come back blank). */}
            {view === "map" ? (
              <div className="p3-pr-layer">
                {mapPhotos.length ? <PhotoMap photos={mapPhotos} selectedPath={null} pickedPaths={EMPTY} style={mapStyle} onSelect={noop} colors={colors} />
                  : <div className="p3-pr-nomap">No photo positions to show on the map.</div>}
              </div>
            ) : null}
            {view === "match" && project ? (
              <MatchLiveView projectPath={project.project_path} datasetName={project.dataset_name} active={matchingActive} onStats={setMatchStats}
                photos={mapPhotos.map((m) => ({ name: m.name, lat: m.lat, lon: m.lon }))} />
            ) : null}
            {view === "3d" ? (
              vd.cams.length ? (
                <ViewerScene cams={vd.cams} tie={vd.tie} gcps={vd.gcps} dense={vd.dense} live={liveDense} meshUrl={showMesh ? vd.meshUrl : null} meshShift={vd.manifest?.mesh_shift ?? null}
                  show={{ cameras: showCams, photos: true, tie: showTie, gcps: lay.on.tie && lay.on.gcps, rays: showRays, cloud: showCloud && !!vd.dense, mesh: showMesh, live: showLive }}
                  thumbUrl={vd.thumbUrl} selected={camSel?.name ?? null} rayRows={showRays ? rayRows : null} onCameraClick={onCameraClick} lift={finished ? 150 : 0}
                  onMeshState={(st, detail) => {
                    setMeshBusy(st === "loading");
                    if (st === "error") onNotice(`Mesh could not be shown: ${detail ?? "load failed"}`, true);
                  }} />
              )
                : liveCams?.length ? (
                  <RayCloudView cameras={liveCams} points={EMPTY_PTS} showCameras={showCams} showPoints={false} fitTo={gpsLocal?.all ?? null} />
                )
                : <div className="p3-pr-nomap">Loading the 3D view…</div>
            ) : null}

            {view === "3d" && camSel ? <CameraPanel sel={camSel} onClose={() => setCamSel(null)} /> : null}
            {view === "3d" && showRays && vd.cams.length && !camSel ? <div className="p3-vs-hint">Select a camera to see its rays</div> : null}
            <div className="p3-pr-fl tl"><span className={`dotp${running ? "" : " off"}`} />{failed ? "Stopped" : finished ? "Processing complete" : idle ? "Nothing running" : label ?? "Starting…"}</div>
            <div className="p3-pr-fl tr sgm">
              <button type="button" className={view === "map" ? "on" : ""} onClick={() => { userPickedView.current = true; setView("map"); }}><MapIcon size={15} />Map</button>
              <button type="button" className={view === "match" ? "on" : ""} disabled={idle} title={idle ? "Available once processing starts" : undefined} onClick={() => { userPickedView.current = true; setView("match"); }}><Share2 size={15} />Matches</button>
              <button type="button" className={view === "3d" ? "on" : ""} disabled={!scene && !liveCams?.length && !vd.cams.length} title={scene || liveCams?.length || vd.cams.length ? undefined : "Available after matching finishes"} onClick={() => { userPickedView.current = true; setView("3d"); }}><Box size={15} />3D</button>
            </div>
            <div className="p3-pr-fl cnt">
              {view === "match" ? <>Pairs checked<b>{matchStats ? `${matchStats.done.toLocaleString()} of ${matchStats.total.toLocaleString()}` : "—"}</b></> : view === "3d" && scene && steps.cloud === "active" && proc.running === "openmvs" && proc.denseTotal ? <>Dense matching<b>{proc.denseDone} of {proc.denseTotal} photos</b><span className="nt">Points appear once filtering starts</span></>
                : view === "3d" && scene && steps.cloud === "active" && (proc.fuseTotal || liveDense) ? <>Points kept so far<b>{proc.fusePoints ? `${(proc.fusePoints / 1e6).toFixed(1)}M` : liveDense ? liveDense.points.toLocaleString() : "—"}</b><span className="nt">{proc.fuseTotal ? `${proc.fuseDone} of ${proc.fuseTotal} photos filtered` : ""}{liveDense ? `${proc.fuseTotal ? " · " : ""}drawn: ${(liveDense.xyz.length / 3).toLocaleString()}-point sample of ${liveDense.photos} photos` : ""}</span></>
                : view === "3d" && scene && proc.denseFinal ? <>Dense point cloud<b>{proc.denseFinal.toLocaleString()} points</b></>
                : view === "3d" && (vc?.tie_points || scene) ? <>Tie points<b>{(vc?.tie_points ?? scene?.count_points ?? 0).toLocaleString()}</b></> : view === "3d" && (addedCount || proc.addedUnnamed) ? <>Cameras added<b>{(addedCount + proc.addedUnnamed).toLocaleString()} of {(proc.addedTotal || images.length).toLocaleString()}</b>{proc.addedUnnamed ? <>{proc.addedUnnamed} without a name (not drawn)</> : null}</> : <>Photos {solvedNames ? "matched" : "processed"}<b>{greenCount} of {mapPhotos.length}</b></>}
            </div>
            <div className="p3-pr-fl lg">
              {view === "match" ? (
                <><span><i style={{ background: "#5DCAA5" }} />Strong{matchStats ? ` ${matchStats.strong}` : ""}</span><span><i style={{ background: "#EF9F27" }} />Weak{matchStats ? ` ${matchStats.weak}` : ""}</span><span><i style={{ background: "#F09595" }} />No match{matchStats ? ` ${matchStats.failed}` : ""}</span></>
              ) : view === "3d" && !vd.cams.length ? (
                <span><i style={{ background: "#0a64e8" }} />Camera added (at its GPS position)</span>
              ) : view === "3d" ? (
                <><span><i style={{ background: "#2f7cf6" }} />Solved camera</span>{outliers > 0 && showCams ? <span><i style={{ background: RED }} />GPS outlier ({outliers})</span> : null}{showTie && vd.tie ? <span><i style={{ background: "linear-gradient(135deg,#8a9a5b,#a67c52)" }} />Tie points (real colours)</span> : null}{lay.on.tie && lay.on.gcps && avail.gcps ? <span><i style={{ background: "#ff9f1c", borderRadius: 2, transform: "rotate(45deg)" }} />GCP</span> : null}{showLive ? <span><i style={{ background: "linear-gradient(135deg,#8a9a5b,#a67c52)" }} />Dense points so far (sample, real colours)</span> : null}{showCloud && vd.dense ? <span><i style={{ background: "linear-gradient(135deg,#8a9a5b,#a67c52)" }} />Dense cloud (sample of {fmtCount(vc?.dense_points)})</span> : null}{failedCams > 0 ? <span><i style={{ background: RED }} />{failedCams} not solved (see Map)</span> : null}</>
              ) : (
                <><span><i style={{ background: GREEN }} />{solvedNames ? "Matched" : "Processed"}</span><span><i style={{ background: RED }} />{solvedNames ? "Not matched" : "Waiting"}</span></>
              )}
            </div>

            {idle && !(view === "3d" && vd.cams.length) ? (
              <div className="p3-pr-card">
                <h3>Ready when you are</h3>
                <p>Choose Start mapping on the Trajectory screen to begin. Progress will show here.</p>
                <button type="button" className="p3-btn go" onClick={onGoTrajectory}><Play size={16} />Go to Trajectory</button>
              </div>
            ) : null}
            {failed ? (
              <div className="p3-pr-card bad">
                <h3><CircleAlert size={20} />Processing stopped</h3>
                <p>{proc.failMsg ?? proc.lastError ?? "Something went wrong during processing. The log below has the details."}</p>
                <button type="button" className="p3-btn go" onClick={onGoTrajectory}><Play size={16} />Try again</button>
              </div>
            ) : null}
            {finished ? (
              <div className="p3-pr-card ok">
                <h3><Check size={20} />Processing complete</h3>
                <p>Took {clock2(elapsed)}. Your maps and models are ready.</p>
                <button type="button" className="p3-btn go" onClick={onOpenResults}><Layers size={17} />Open results</button>
              </div>
            ) : null}
          </div>

          <section className="p3-glass p3-pr-cons">
            <h3><span><Terminal size={16} />Log console</span><small>Auto-scroll · All levels</small></h3>
            <div className="cb" ref={consoleRef} onScroll={(e) => { const el = e.currentTarget; stick.current = el.scrollHeight - el.scrollTop - el.clientHeight < 24; }}>
              {lines.length ? lines.map((l, i) => <div key={i} className={`ln${i === lines.length - 1 ? " hl" : ""}`}>{l.replace(/\u001b\[[0-9;]*m/g, "")}</div>) : <div className="ln">Waiting for processing to start…</div>}
            </div>
          </section>
        </div>

        <section className="p3-glass p3-pr-one">
          <div className="p3-pr-steps">
            <h2>Steps<small>Step {group} of 3</small></h2>
            {GROUPS.map((g) => {
              const gs = g.steps.map((s) => steps[s.id]);
              const gState = gs.every((s) => s === "done" || s === "skipped") ? "done" : gs.some((s) => s === "failed") ? "failed" : gs.some((s) => s === "active" || s === "done") ? "act" : "";
              return (
                <div className="grp" key={g.n}>
                  <div className="gh"><span className={`gn ${gState}`}>{gState === "done" ? <Check size={13} strokeWidth={3.4} /> : g.n}</span>{g.title}<small>{(() => { const ts = g.steps.map((x) => stepTimes.current[x.id]).filter((x) => x?.start); if (gState === "act" && ts.length) return `${clock2((now - Math.min(...ts.map((x) => x!.start!))) / 1000)} so far`; if (gState === "done" && ts.length && ts.every((x) => x!.end)) return `took ${clock2((Math.max(...ts.map((x) => x!.end!)) - Math.min(...ts.map((x) => x!.start!))) / 1000)}`; if (gState === "done") return "done"; if (g.hint) return g.hint; const exp = (GROUP_STAGES[g.n] ?? []).reduce((a, k) => a + (weights[k] ?? 0), 0) * (history != null ? 1 : 60); return exp > 0 ? `about ${mins(exp)}` : ""; })()}</small></div>
                  {g.steps.map((s) => {
                    const st = steps[s.id];
                    const sp = st === "active" ? stepProgress(s.id, proc, pctx) : null;
                    return (
                      <div key={s.id} className={`st ${st}`}>
                        <u>{st === "done" || st === "skipped" ? <Check size={12} strokeWidth={3.4} /> : st === "failed" ? <TriangleAlert size={12} /> : null}</u>
                        <div><b>{s.label}</b>{st === "active" ? (sp ? <><div className="pb det"><i style={{ width: `${Math.round(sp.frac * 100)}%` }} /></div><small className="pd">{sp.text} · {Math.round(sp.frac * 100)}%</small></> : <div className="pb"><i /></div>) : null}</div>
                        <em>{stepClockText(s.id, st)}</em>
                      </div>
                    );
                  })}
                </div>
              );
            })}
            {running ? (
              <button type="button" className="p3-pr-stop" onClick={() => setConfirmStop(true)} disabled={stopping || status === "stopping"}><Square size={15} fill="currentColor" />{status === "stopping" ? "Stopping…" : "Stop processing"}</button>
            ) : null}
          </div>

          <hr className="dv" />
          <div className="p3-pr-info">
            <div className="bar2"><i style={{ width: `${pct}%` }} /></div>
            <div className="pl"><span><b>{pct} %</b> overall</span><span>{finished ? "Done" : failed ? "Stopped" : eta != null ? `About ${mins(eta)} left` : running ? "Estimating time left…" : "—"}</span></div>
            <div className="pt"><span>{finished ? "Total time" : failed ? "Ran for" : "Elapsed"}<b>{started ? clock2(elapsed) : "--:--"}</b></span>{running && eta != null ? <span>Total about<b>{mins(elapsed + eta)}</b></span> : null}</div>
            <div className="facts">
              <div><span>Photos</span><b>{project.image_count.toLocaleString()}</b></div>
              <div><span>Area</span><b>{area}</b></div>
              <div><span>Started</span><b>{started ? new Date(started).toLocaleTimeString([], { hour: "numeric", minute: "2-digit" }) : "—"}</b></div>
              <div><span>Date</span><b>{started ? new Date(started).toLocaleDateString(undefined, { day: "numeric", month: "short", year: "numeric" }) : "—"}</b></div>
            </div>
          </div>
        </section>
      </div>

      {confirmStop ? createPortal(
        <div className="p3-tj-scrim" role="dialog" aria-modal="true" onMouseDown={() => !stopping && setConfirmStop(false)}>
          <div className="p3-tj-dlg" onMouseDown={(e) => e.stopPropagation()}>
            <div className="ib"><Square size={24} /></div>
            <h3>Stop processing?</h3>
            <p>This ends the current run. You can start again from the Trajectory screen.</p>
            <div className="row">
              <button type="button" className="p3-tj-ghost" onClick={() => setConfirmStop(false)} disabled={stopping}>Keep running</button>
              <button type="button" className="p3-tj-danger" onClick={stop} disabled={stopping}>{stopping ? "Stopping…" : "Stop"}</button>
            </div>
          </div>
        </div>,
        document.querySelector(".p3-app") ?? document.body,
      ) : null}
      {optsOpen ? <ProcessingOptions project={project} onClose={() => setOptsOpen(false)} onSaved={() => setOptsTick((v) => v + 1)} /> : null}
    </div>
  );
}

const EMPTY: Set<string> = new Set();
const noop = () => undefined;

/** Short chime: rising for a finished run, falling for a stopped one. */
function playChime(ok: boolean) {
  try {
    const Ctx = window.AudioContext ?? (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!Ctx) return;
    const ctx = new Ctx();
    const notes = ok ? [660, 880] : [520, 390];
    notes.forEach((f, i) => {
      const osc = ctx.createOscillator();
      const g = ctx.createGain();
      osc.frequency.value = f;
      osc.type = "sine";
      const t0 = ctx.currentTime + i * 0.22;
      g.gain.setValueAtTime(0.0001, t0);
      g.gain.exponentialRampToValueAtTime(0.25, t0 + 0.02);
      g.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.2);
      osc.connect(g).connect(ctx.destination);
      osc.start(t0);
      osc.stop(t0 + 0.21);
    });
    window.setTimeout(() => void ctx.close().catch(() => undefined), 800);
  } catch {
    /* no audio device */
  }
}

/** Desktop notification when the system allows it (asks once; silently skipped otherwise). */
function desktopNotice(title: string, body: string) {
  try {
    if (!("Notification" in window)) return;
    const show = () => new Notification(title, { body });
    if (Notification.permission === "granted") show();
    else if (Notification.permission !== "denied") void Notification.requestPermission().then((p) => { if (p === "granted") show(); });
  } catch {
    /* notifications not supported in this window */
  }
}

const fmtN = (v: number, d: number) => v.toLocaleString(undefined, { minimumFractionDigits: d, maximumFractionDigits: d });
const fmtXYZ = (p: number[]) => p.map((v) => fmtN(v, 3)).join(", ");

/** Real reconstruction data of the clicked camera; rows the run did not write are left out. */
function CameraPanel({ sel, onClose }: { sel: { name: string; data: CameraInfoResult | null; error: string | null }; onClose: () => void }) {
  const d = sel.data;
  const local = !!d?.frame?.crs && d.frame.crs.startsWith("local");
  const rows: Array<[string, string]> = [];
  if (d) {
    if (d.gps_position) rows.push(["GPS position", fmtXYZ(d.gps_position)]);
    if (d.optimized_position) rows.push(["Optimized position", fmtXYZ(d.optimized_position)]);
    if (d.gps_residual) {
      const r = d.gps_residual;
      rows.push(["GPS residual (dx, dy, dz)", `${fmtN(r.dx, 3)}, ${fmtN(r.dy, 3)}, ${fmtN(r.dz, 3)} m`]);
      rows.push(["Residual horizontal / 3D", `${fmtN(r.horizontal, 3)} / ${fmtN(r.total, 3)} m`]);
    }
    if (d.gps_inlier !== undefined) rows.push(["GPS in adjustment", d.gps_inlier ? "Inlier" : "Outlier"]);
    if (d.keypoints !== undefined) rows.push(["Keypoints", d.keypoints.toLocaleString()]);
    if (d.verified_matches !== undefined) rows.push(["Verified matches", d.verified_matches.toLocaleString()]);
    if (d.raw_matches !== undefined) rows.push(["Raw matches", d.raw_matches.toLocaleString()]);
    if (d.pairs_checked !== undefined) rows.push(["Matched photo pairs", `${d.pairs_matched ?? 0} of ${d.pairs_checked}`]);
    if (d.focal_px !== undefined) rows.push(["Focal length", `${fmtN(d.focal_px, 1)} px${d.calibration_size_px ? ` (at ${d.calibration_size_px[0]}×${d.calibration_size_px[1]})` : ""}`]);
    if (d.image_size_px) rows.push(["Image size", `${d.image_size_px[0]} × ${d.image_size_px[1]} px`]);
    if (d.exif && (d.exif.make || d.exif.model)) rows.push(["Camera", [d.exif.make, d.exif.model].filter(Boolean).join(" ")]);
  }
  return (
    <div className="p3-pr-fl campanel">
      <div className="hd">
        <b title={sel.name}>{d?.image ?? sel.name}</b>
        <button type="button" onClick={onClose} aria-label="Close">×</button>
      </div>
      {d?.frame?.crs ? <div className="fr">Positions in {d.frame.crs}{local ? "" : " (E, N, height)"}</div> : null}
      {sel.error ? <div className="msg bad">{sel.error}</div> : !d ? <div className="msg">Reading camera data…</div> : rows.length ? (
        <dl>{rows.map(([k, v]) => <div key={k}><dt>{k}</dt><dd>{v}</dd></div>)}</dl>
      ) : <div className="msg">This run wrote no data for this camera.</div>}
    </div>
  );
}
