// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { stageKey } from "../../mapping/progress";
/**
 * Turns the backend's real log lines into the Process screen's steps.
 *
 * Stage boundaries are exact: ODM_Stage.run() prints "Running <name> stage" and
 * "Finished <name> stage". A few steps live INSIDE one backend stage (keypoints /
 * matching / refining inside opensfm, colour balancing / orthomosaic inside
 * odm_orthophoto); those are told apart by the stage's own log words and only
 * ever move forward. Nothing here is timer-driven.
 */

export type StepState = "pending" | "active" | "done" | "skipped" | "failed";

export type StepId =
  | "photos" | "keypoints" | "matching" | "refine"
  | "cloud" | "dem" | "colour" | "ortho"
  | "georef" | "mesh" | "texture" | "contours" | "report";

export type StepDef = { id: StepId; label: string };
export type GroupDef = { n: 1 | 2 | 3; title: string; hint: string; steps: StepDef[] };

export const GROUPS: GroupDef[] = [
  {
    n: 1, title: "Initial processing", hint: "about 8 to 12 min",
    steps: [
      { id: "photos", label: "Reading photos & GPS" },
      { id: "keypoints", label: "Finding keypoints" },
      { id: "matching", label: "Matching photos & camera path" },
      { id: "refine", label: "Refining camera positions" },
    ],
  },
  {
    // Same order the engine really runs them: dense cloud, then DSM/DTM, then the 2D map.
    n: 2, title: "Dense cloud & maps", hint: "",
    steps: [
      { id: "cloud", label: "Generating point cloud" },
      { id: "dem", label: "Elevation models (DSM & DTM)" },
      { id: "colour", label: "Colour balancing" },
      { id: "ortho", label: "Orthomosaic" },
    ],
  },
  {
    n: 3, title: "3D model & report", hint: "",
    steps: [
      { id: "georef", label: "Georeferencing point cloud" },
      { id: "mesh", label: "Building surface (mesh)" },
      { id: "texture", label: "Texturing" },
      { id: "contours", label: "Contour lines" },
      { id: "report", label: "Map tiles, KML & report" },
    ],
  },
];

export const STEP_ORDER: StepId[] = GROUPS.flatMap((g) => g.steps.map((s) => s.id));

/** Relative weight of each backend stage, used only for the overall % and time left
 * when this project has no measured history. Measured history replaces these. */
export const DEFAULT_STAGE_WEIGHTS: Record<string, number> = {
  dataset: 0.6, split: 0.4, opensfm: 10,
  openmvs: 8, odm_filterpoints: 1, odm_meshing: 4, mvs_texturing: 7,
  odm_georeferencing: 1, odm_dem: 3, odm_orthophoto: 8, odm_report: 0.5, odm_postprocess: 0.5,
};

export type ProcState = {
  finished: Set<string>;
  running: string | null;
  sub: number; // highest opensfm sub-step seen: 1 keypoints, 2 matching, 3 refine
  contour: boolean;
  orthoGen: boolean;
  success: boolean;
  failed: boolean;
  failMsg: string | null;
  lastError: string | null;
  photos: Set<string>; // lower-case photo names seen while OpenSfM was working
  lineCount: number;
  /** Photo names that contain spaces (lower case); the token pattern above cannot see those. */
  spaced: string[];
  /** Cameras the SfM step has added so far, in the order the engine reported them ("Camera added: NAME (k of N photos)"). */
  added: string[];
  /** Added cameras whose name the engine could not report. */
  addedUnnamed: number;
  /** Photo count the engine gave with those lines. */
  addedTotal: number;
  /** Point Cloud step, from the engine's own lines: dense matching "densify point cloud: d/N photos". */
  denseDone: number;
  denseTotal: number;
  /** filtering "filterpoints: k/N photos, X.XM points kept so far" and the final "Dense point cloud: N points". */
  fuseDone: number;
  fuseTotal: number;
  fusePoints: number;
  denseFinal: number;
  /** Mesh stage: the engine has moved on from the Poisson surface to texturing the photos onto it. */
  texSeen: boolean;
  /** Orthophoto: photo view selection and tile counts. */
  viewDone: number;
  viewTotal: number;
  tileDone: number;
  tileTotal: number;
};

export function createState(): ProcState {
  return {
    finished: new Set(), running: null, sub: 0, contour: false, orthoGen: false,
    success: false, failed: false, failMsg: null, lastError: null, photos: new Set(), lineCount: 0, spaced: [], added: [], addedUnnamed: 0, addedTotal: 0,
    denseDone: 0, denseTotal: 0, fuseDone: 0, fuseTotal: 0, fusePoints: 0, denseFinal: 0,
    texSeen: false, viewDone: 0, viewTotal: 0, tileDone: 0, tileTotal: 0,
  };
}

const ANSI = /\u001b\[[0-9;]*m/g;
const PHOTO = /([^\s"'<>|:*?\\/,;=]+\.(?:jpe?g|tiff?|png))/gi;

export function feed(s: ProcState, raw: string): void {
  const line = raw.replace(ANSI, "").trim();
  s.lineCount += 1;
  if (!line) return;

  const started = /running ([a-z0-9_]+) stage/i.exec(line);
  if (started) {
    const nm = stageKey(started[1].toLowerCase());
    // The engine prints "Running mvs_texturing stage" inside the mesh stage and never a matching "Finished":
    // it is a part of the mesh stage, not a stage of its own.
    if (nm === "mvs_texturing" && s.running === "odm_meshing") return;
    s.running = nm;
    return;
  }
  const ended = /finished ([a-z0-9_]+) stage/i.exec(line);
  if (ended) {
    const name = stageKey(ended[1].toLowerCase());
    s.finished.add(name);
    if (s.running === name) s.running = null;
    return;
  }

  // Markers the engine prints from inside its stages
  if (/^Texturing model:/i.test(line)) s.texSeen = true;
  if (/^Contours: \d+ lines|^Contours not selected/i.test(line)) s.contour = true;
  const vw = /orthophoto: view selection (\d+)\/(\d+) photos/.exec(line);
  if (vw) { s.viewDone = Number(vw[1]); s.viewTotal = Number(vw[2]); }
  const tl = /orthophoto: (\d+)\/(\d+) tiles/.exec(line);
  if (tl) { s.tileDone = Number(tl[1]); s.tileTotal = Number(tl[2]); }

  if (s.running === "opensfm") {
    const cam = /Camera added: (.+?) \((\d+) of (\d+) photos\)/.exec(line);
    if (cam) {
      if (cam[1].startsWith("(")) s.addedUnnamed += 1;
      else s.added.push(cam[1].trim());
      s.addedTotal = Number(cam[3]);
    }
    if (/detect_features|extracting .*features/i.test(line)) s.sub = Math.max(s.sub, 1);
    if (/match_features|create_tracks/i.test(line)) s.sub = Math.max(s.sub, 2);
    if (/\breconstruct\b|bundle adjust|undistort|export_visualsfm/i.test(line)) s.sub = Math.max(s.sub, 3);
    PHOTO.lastIndex = 0;
    let m: RegExpExecArray | null;
    while ((m = PHOTO.exec(line))) s.photos.add(m[1].trim().toLowerCase());
    if (s.spaced.length) {
      const low = line.toLowerCase();
      for (const n of s.spaced) if (low.includes(n)) s.photos.add(n);
    }
  } else if (s.running === "openmvs") {
    const d = /densify point cloud: (\d+)\/(\d+) photos/.exec(line);
    if (d) {
      s.denseDone = Number(d[1]);
      s.denseTotal = Number(d[2]);
    }
  } else if (s.running === "odm_filterpoints") {
    const f = /filterpoints: (\d+)\/(\d+) photos, ([\d.]+)M points kept so far/.exec(line);
    if (f) {
      s.fuseDone = Number(f[1]);
      s.fuseTotal = Number(f[2]);
      s.fusePoints = Math.round(Number(f[3]) * 1e6);
    }
    const t = /Dense point cloud: (\d+) points/.exec(line);
    if (t) s.denseFinal = Number(t[1]);
  } else if (s.running === "odm_orthophoto") {
    // colour balancing is over once the engine says so (or has started writing tiles)
    if (/seams and colour balance ready|Building 2D map: \d+ tiles|generat\w* orthomosaic|merg\w* orthomosaic/i.test(line)) s.orthoGen = true;
  }

  if (/finished successfully/i.test(line)) s.success = true;
  if (/cannot allocate memory|errno 12/i.test(line)) {
    s.failed = true;
    s.failMsg = "The computer ran out of memory. Try a lower quality, then run again.";
  } else if (/traceback \(most recent call last\)|parallax3d exited with code [1-9]|exited with code [1-9]/i.test(line)) {
    s.failed = true;
    s.failMsg = s.lastError ?? line.slice(0, 200);
  }
  if (/\[error\]/i.test(line)) s.lastError = line.replace(/^\[error\]\s*/i, "").slice(0, 200);
}

type Names = string[];
function span(s: ProcState, names: Names): StepState {
  const last = names[names.length - 1];
  if (s.finished.has(last)) return "done";
  if (s.running && names.includes(s.running)) return "active";
  // an earlier stage of this step finished and the next one has not announced itself yet
  if (names.some((n) => s.finished.has(n))) return "active";
  return "pending";
}

export function computeSteps(s: ProcState, jobStatus: string): Record<StepId, StepState> {
  const r = s.running;
  const out = {} as Record<StepId, StepState>;

  // Group 1
  const osfm = s.finished.has("opensfm") ? "done" : r === "opensfm" ? "active" : "pending";
  out.photos = s.finished.has("split") || osfm !== "pending" ? "done" : r === "dataset" || r === "split" || s.finished.has("dataset") ? "active" : "pending";
  const p = osfm === "active" ? Math.max(1, s.sub) : 0;
  out.keypoints = osfm === "done" || p >= 2 ? "done" : p === 1 ? "active" : "pending";
  out.matching = osfm === "done" || p >= 3 ? "done" : p === 2 ? "active" : "pending";
  out.refine = osfm === "done" ? "done" : p === 3 ? "active" : "pending";

  // Group 2 (engine order: dense cloud -> DSM/DTM -> 2D map)
  out.cloud = span(s, ["openmvs", "odm_filterpoints"]);
  out.dem = span(s, ["odm_dem"]);
  const orth = span(s, ["odm_orthophoto"]);
  out.colour = orth === "done" || (orth === "active" && s.orthoGen) ? "done" : orth;
  out.ortho = orth === "done" ? "done" : orth === "active" && s.orthoGen ? "active" : "pending";

  // Group 3 (georeferencing -> mesh + texturing -> contours -> report)
  out.georef = span(s, ["odm_georeferencing"]);
  const mesh = span(s, ["odm_meshing"]);
  out.mesh = mesh === "active" && s.texSeen ? "done" : mesh;
  out.texture = mesh === "done" ? "done" : mesh === "active" && s.texSeen ? "active" : "pending";
  const reportStarted = s.finished.has("odm_report") || s.running === "odm_report" || s.running === "odm_postprocess" || s.finished.has("odm_postprocess");
  out.contours = s.contour ? "done" : mesh === "done" && !reportStarted && s.running === null ? "active" : "pending";
  out.report = span(s, ["odm_report", "odm_postprocess"]);

  if (s.success || jobStatus === "finished") {
    for (const id of STEP_ORDER) if (out[id] !== "done") out[id] = out[id] === "pending" || out[id] === "active" ? (out[id] === "active" ? "done" : "skipped") : out[id];
  } else {
    // A step that never ran while a later one has (e.g. fast orthophoto skips the mesh) is skipped, not left pending.
    let seenLater = false;
    for (let i = STEP_ORDER.length - 1; i >= 0; i--) {
      const id = STEP_ORDER[i];
      if (out[id] === "done" || out[id] === "active") seenLater = true;
      else if (out[id] === "pending" && seenLater && (id === "mesh" || id === "texture" || id === "cloud" || id === "contours")) out[id] = "skipped";
    }
  }
  if (s.failed || jobStatus === "failed") {
    for (const id of STEP_ORDER) if (out[id] === "active") out[id] = "failed";
  }
  return out;
}

/** What the overall bar should show: weight of finished stages (+ half of the running one) over the total. */
export function overallFraction(s: ProcState, weights: Record<string, number>, success: boolean): number {
  if (success) return 1;
  const keys = Object.keys(weights);
  const total = keys.reduce((a, k) => a + (weights[k] > 0 ? weights[k] : 0), 0);
  if (total <= 0) return 0;
  let done = 0;
  for (const k of keys) if (s.finished.has(k)) done += weights[k];
  if (s.running && weights[s.running] && !s.finished.has(s.running)) done += weights[s.running] * 0.5;
  return Math.min(1, done / total);
}

/** Which of the three groups is in progress (1-based), for "Step 2 of 3". */
export function currentGroup(steps: Record<StepId, StepState>): 1 | 2 | 3 {
  for (const g of GROUPS) {
    if (g.steps.some((st) => steps[st.id] === "active" || steps[st.id] === "failed")) return g.n;
  }
  for (const g of [...GROUPS].reverse()) {
    if (g.steps.some((st) => steps[st.id] === "done")) return g.n;
  }
  return 1;
}

export function activeLabel(steps: Record<StepId, StepState>): string | null {
  for (const g of GROUPS) for (const st of g.steps) if (steps[st.id] === "active" || steps[st.id] === "failed") return st.label;
  return null;
}


/** Real counts the engine / matcher already report, used to show real progress instead of a looping bar. */
export type ProgressCtx = { matchDone: number; matchTotal: number; imageCount: number; stageElapsed: number; measured: boolean };

/** Per-step progress with a real count, or null when the engine gives no count for that step. */
export function stepProgress(id: StepId, s: ProcState, c: ProgressCtx): { frac: number; text: string } | null {
  const cl = (v: number) => Math.max(0, Math.min(1, v));
  if (id === "keypoints" && s.running === "opensfm" && c.imageCount > 0 && s.photos.size > 0) {
    const n = Math.min(s.photos.size, c.imageCount);
    return { frac: cl(n / c.imageCount * 0.98), text: `${n} of ${c.imageCount} photos` };
  }
  if (id === "matching" && c.matchTotal > 0) return { frac: cl(c.matchDone / c.matchTotal), text: `${c.matchDone.toLocaleString()} of ${c.matchTotal.toLocaleString()} pairs` };
  if (id === "refine" && s.addedTotal > 0) {
    const k = Math.min(s.added.length + s.addedUnnamed, s.addedTotal);
    return { frac: cl(k / s.addedTotal), text: `${k} of ${s.addedTotal} cameras` };
  }
  if (id === "colour" && s.viewTotal > 0) return { frac: cl(s.viewDone / s.viewTotal * 0.85), text: `${s.viewDone} of ${s.viewTotal} photos` };
  if (id === "ortho" && s.tileTotal > 0) return { frac: cl(s.tileDone / s.tileTotal), text: `${s.tileDone} of ${s.tileTotal} tiles` };
  if (id === "cloud") {
    if (s.running === "openmvs" && s.denseTotal > 0) return { frac: cl(s.denseDone / s.denseTotal * 0.8), text: `${s.denseDone} of ${s.denseTotal} photos` };
    if (s.running === "odm_filterpoints" && s.fuseTotal > 0) return { frac: cl(0.8 + 0.2 * s.fuseDone / s.fuseTotal), text: `filtering ${s.fuseDone} of ${s.fuseTotal} photos` };
  }
  return null;
}

/** How far the stage that is running now has got (0..1), from real counts where there are any, else from time against the expected length. */
export function runningStageFraction(s: ProcState, w: Record<string, number>, c: ProgressCtx): number {
  const r = s.running;
  if (!r) return 0;
  const cl = (v: number) => Math.max(0, Math.min(1, v));
  const byTime = () => {
    const exp = c.measured ? w[r] : (w[r] ?? 0) * 60;
    return exp > 0 ? Math.min(0.95, c.stageElapsed / exp) : 0.3;
  };
  if (r === "opensfm") {
    const kp = s.sub >= 2 ? 1 : c.imageCount > 0 ? Math.min(0.98, s.photos.size / c.imageCount) : 0;
    const mt = s.sub >= 3 ? 1 : s.sub === 2 && c.matchTotal > 0 ? cl(c.matchDone / c.matchTotal) : 0;
    const rf = s.sub >= 3 && s.addedTotal > 0 ? cl((s.added.length + s.addedUnnamed) / s.addedTotal) : 0;
    return 0.25 * kp + 0.45 * mt + 0.3 * rf;
  }
  if (r === "openmvs") return s.denseTotal > 0 ? cl(s.denseDone / s.denseTotal) : byTime();
  if (r === "odm_orthophoto") return s.tileTotal > 0 ? 0.4 + 0.6 * cl(s.tileDone / s.tileTotal) : s.viewTotal > 0 ? 0.4 * cl(s.viewDone / s.viewTotal) : byTime();
  if (r === "odm_filterpoints") return s.fuseTotal > 0 ? cl(s.fuseDone / s.fuseTotal) : byTime();
  return byTime();
}

/** Overall progress: finished stages + the real fraction of the running one. Stages that will never run (skipped steps) are left out. */
export function overallProgress(s: ProcState, w: Record<string, number>, success: boolean, c: ProgressCtx, skipped: Set<string>): { frac: number; remaining: number; total: number } {
  const keys = Object.keys(w).filter((k) => !skipped.has(k));
  const total = keys.reduce((a, k) => a + (w[k] > 0 ? w[k] : 0), 0);
  if (success) return { frac: 1, remaining: 0, total };
  if (total <= 0) return { frac: 0, remaining: 0, total: 0 };
  let done = 0;
  // contours have no stage markers of their own: they count as finished when the engine reports them
  for (const k of keys) if (s.finished.has(k) || (k === "odm_contours" && s.contour)) done += w[k];
  if (s.running && w[s.running] && !s.finished.has(s.running) && !skipped.has(s.running)) done += w[s.running] * runningStageFraction(s, w, c);
  done = Math.min(total, done);
  return { frac: done / total, remaining: total - done, total };
}
