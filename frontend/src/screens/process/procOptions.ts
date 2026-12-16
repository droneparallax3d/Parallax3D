// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { ProjectInfo } from "../../actions/types";

/** Every setting in the Processing options dialog. Saved per project in this browser.
 * At Start, the options the user changed from these defaults are sent with the run
 * (processingPayload); the backend applies only those, so the defaults keep today's processing. */
export const DEFAULT_OPTIONS = {
  // steps that run when Start is pressed
  stepInitial: true,
  stepDense: true,
  stepDsm: true,
  advanced: true,

  // 1. Initial processing · General
  kpScale: "full" as "full" | "rapid" | "custom",
  kpCustomScale: "1",
  reportOrthoPreview: true,
  // · Matching
  pairs: "aerial" as "aerial" | "free" | "custom",
  useCaptureTime: true,
  neighbours: 1,
  useTriangulation: true,
  useDistance: false,
  relDistance: 0,
  useSimilarity: true,
  similarityPairs: 1,
  useMtps: true,
  mtpPairs: 5,
  timeMultiCam: false,
  geoVerified: true,
  // · Calibration
  kpTarget: "custom" as "auto" | "custom",
  kpCount: 10000,
  calMethod: "accurate",
  internalOpt: "all",
  externalOpt: "all",
  rematch: "custom" as "auto" | "custom",
  rematchOn: true,
  skyMask: true,
  exportCameras: true,
  undistorted: false,

  // 2. Point cloud and mesh · Point cloud
  pcScale: "1/2",
  multiscale: true,
  pcDensity: "optimal",
  minMatches: "3",
  classify: true,
  exLas: true,
  exLaz: false,
  exPly: false,
  exXyz: false,
  xyzDelimiter: "space",
  pcMerge: false,
  // · 3D textured mesh
  mesh: false,
  meshRes: "medium" as "high" | "medium" | "low" | "custom",
  octree: 12,
  textureSize: "8192",
  decimation: "quantitative" as "quantitative" | "qualitative",
  maxTriangles: 1000000,
  decimStrategy: "sensitive",
  colorBalance: true,
  meshPly: false,
  meshFbx: false,
  meshDxf: false,
  meshObj: false,
  meshTiled: false,
  mesh3dPdf: false,
  // · Advanced
  matchWindow: "7",
  pcBands: ["green"] as string[],
  geoBands: ["green"] as string[],
  texBands: ["blue", "green", "red", "nir"] as string[],
  useProcArea: true,
  useAnnotations: true,
  limitDepth: false,
  densityDivider: 1,

  // 3. DSM, orthomosaic and index · DSM and orthomosaic
  resMode: "auto" as "auto" | "custom",
  gsdMult: 1,
  resCm: 5,
  noiseFilter: true,
  surfaceSmooth: true,
  smoothType: "sharp",
  dsmTif: true,
  dsmMethod: "idw",
  dsmMerge: false,
  orthoTif: true,
  orthoMerge: false,
  orthoNoAlpha: false,
  kmlTiles: false,
  // · Additional outputs
  gridDsm: false,
  gridXyz: false,
  gridLas: false,
  gridLaz: false,
  gridSpacing: 100,
  dtmTif: true,
  dtmMerge: false,
  dtmMult: 5,
  contours: true,
  cShp: true,
  cPdf: false,
  cDxf: true,
  cGeojson: false,
  cInterval: 1,
  cRes: 100,
  cMinLine: 20,
  // · Index calculator
  correction: "none",
  reflectance: false,
  reflectMult: 1,
  reflectMerge: false,
  indices: ["vari"] as string[],
  idxTif: true,
  idxGrid: false,
  idxGridSize: 100,

  // Resources and notifications
  ramPct: 85,
  threadPct: 80,
  useGpu: true,
  sound: true,
  desktopNote: true,
  email: false,
  emailAddr: "",
  notifyError: true,
};
export type ProcOptions = typeof DEFAULT_OPTIONS;
export type OutSel = { dense: boolean; mesh: boolean; ortho: boolean; dsm: boolean; dtm: boolean; contours: boolean };

const key = (p: ProjectInfo) => `p3.procOptions.${p.project_path}|${p.dataset_name}`;
const TPL_KEY = "p3.procTemplates";

export function readOptions(p: ProjectInfo): { opts: ProcOptions; template: string } {
  try {
    const raw = localStorage.getItem(key(p));
    if (raw) {
      const v = JSON.parse(raw) as { opts?: Partial<ProcOptions>; template?: string };
      return { opts: { ...DEFAULT_OPTIONS, ...(v.opts ?? {}) }, template: v.template ?? "Default" };
    }
  } catch {
    /* storage unavailable */
  }
  return { opts: { ...DEFAULT_OPTIONS }, template: "Default" };
}
export function writeOptions(p: ProjectInfo, opts: ProcOptions, template: string) {
  try {
    localStorage.setItem(key(p), JSON.stringify({ opts, template }));
  } catch {
    /* optional */
  }
}
export function readTemplates(): Record<string, ProcOptions> {
  try {
    const raw = localStorage.getItem(TPL_KEY);
    const v = raw ? (JSON.parse(raw) as Record<string, Partial<ProcOptions>>) : {};
    return Object.fromEntries(Object.entries(v).map(([k, o]) => [k, { ...DEFAULT_OPTIONS, ...o }]));
  } catch {
    return {};
  }
}
export function writeTemplates(t: Record<string, ProcOptions>) {
  try {
    localStorage.setItem(TPL_KEY, JSON.stringify(t));
  } catch {
    /* optional */
  }
}

/** Options -> the outputs the run builds (the part the backend already understands). */
export function outputsFrom(o: ProcOptions): OutSel {
  const dense = o.stepDense;
  const dsmStep = dense && o.stepDsm;
  const dtm = dsmStep && o.dtmTif;
  const ortho = dsmStep && o.orthoTif;
  return {
    dense,
    mesh: dense && (o.mesh || ortho),
    ortho,
    dsm: dsmStep && o.dsmTif,
    dtm,
    contours: dtm && o.contours,
  };
}
/** The outputs picked in the Quality popup -> the matching options. */
export function withOutputs(o: ProcOptions, s: OutSel): ProcOptions {
  return { ...o, stepDense: s.dense, stepDsm: s.dsm || s.dtm || s.ortho || s.contours, dsmTif: s.dsm, dtmTif: s.dtm, orthoTif: s.ortho, contours: s.contours, mesh: s.mesh };
}
/** Options the screen does not send: the outputs travel as the run's output selection, the rest is screen-only. */
const NOT_SENT = new Set<keyof ProcOptions>(["advanced", "stepDense", "stepDsm", "mesh", "dsmTif", "orthoTif", "dtmTif", "contours", "sound", "desktopNote", "email", "emailAddr", "notifyError"]);

function same(a: unknown, b: unknown): boolean {
  if (Array.isArray(a) && Array.isArray(b)) return a.length === b.length && [...a].sort().join("\u0001") === [...b].sort().join("\u0001");
  return a === b;
}

/** Options the user moved away from the defaults (only these change the processing). */
export function changedKeys(o: ProcOptions): (keyof ProcOptions)[] {
  return (Object.keys(DEFAULT_OPTIONS) as (keyof ProcOptions)[]).filter((k) => !NOT_SENT.has(k) && !same(o[k], DEFAULT_OPTIONS[k]));
}

/** What the run receives: every value plus which ones were changed; null when nothing was. */
export function processingPayload(o: ProcOptions): { values: ProcOptions; changed: string[] } | null {
  const changed = changedKeys(o);
  return changed.length ? { values: o, changed: changed as string[] } : null;
}

/** Ortho / DSM size sent to the run (cm per pixel). Automatic keeps the run's usual 5 cm. */
export function orthoResolution(o: ProcOptions): number {
  return o.resMode === "custom" && o.resCm > 0 ? o.resCm : 5.0;
}
export function summary(o: ProcOptions): string {
  const s = outputsFrom(o);
  const parts = [s.dsm ? "DSM" : null, s.ortho ? "Ortho" : null, s.dtm ? "DTM" : null, s.contours ? "Contours" : null].filter(Boolean);
  const steps = [o.stepInitial, o.stepDense, o.stepDsm].map((v, i) => (v ? String(i + 1) : null)).filter(Boolean).join("·");
  return [`Steps ${steps || "none"}`, ...parts].join(" · ");
}
