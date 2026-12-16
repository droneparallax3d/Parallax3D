// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Parse ODM/Parallax3D log lines into user-facing stage progress. */

export type StageId =
  | "booting"
  | "dataset"
  | "split"
  | "opensfm"
  | "openmvs"
  | "filterpoints"
  | "meshing"
  | "texturing"
  | "georeferencing"
  | "dem"
  | "orthophoto"
  | "report"
  | "postprocess"
  | "done"
  | "failed";

export type StageState = "pending" | "active" | "done" | "failed" | "skipped";

export type StageInfo = {
  id: string;
  label: string;
  detail: string;
  state: StageState;
};

// `match` marks a step ACTIVE (its backend stage started); `doneMatch` is the
// only thing that turns it green. The backend logs both per stage -- see
// ODM_Stage.run() in backend/opendm/types.py ("Running <name> stage" /
// "Finished <name> stage") -- so every step's real end is observable and no
// step has to be guessed from a later step's start.
const STAGE_ORDER: { id: string; label: string; match: RegExp; doneMatch: RegExp }[] = [
  // "Starting engine" has no stage of its own; it's finished once the first
  // real stage begins.
  { id: "booting", label: "Starting engine", match: /starting (docker|local)|pulling from|unable to find image/i, doneMatch: /running dataset stage/i },
  { id: "dataset", label: "Loading images", match: /running dataset stage/i, doneMatch: /finished dataset stage/i },
  { id: "split", label: "Preparing dataset", match: /running split stage/i, doneMatch: /finished split stage/i },
  { id: "opensfm", label: "Matching photos & camera path", match: /running opensfm stage/i, doneMatch: /finished opensfm stage/i },
  { id: "openmvs", label: "Generating point cloud", match: /running openmvs stage/i, doneMatch: /finished openmvs stage/i },
  { id: "filterpoints", label: "Filtering point cloud", match: /running (?:odm_)?filterpoints stage/i, doneMatch: /finished (?:odm_)?filterpoints stage/i },
  { id: "meshing", label: "Building 3D mesh", match: /running (?:odm_)?meshing stage/i, doneMatch: /finished (?:odm_)?meshing stage/i },
  { id: "texturing", label: "Texturing model", match: /running mvs_texturing/i, doneMatch: /finished mvs_texturing/i },
  { id: "georeferencing", label: "Georeferencing", match: /running (?:odm_)?georeferencing stage/i, doneMatch: /finished (?:odm_)?georeferencing stage/i },
  { id: "dem", label: "Building elevation model", match: /running (?:odm_)?dem stage/i, doneMatch: /finished (?:odm_)?dem stage/i },
  { id: "orthophoto", label: "Building 2D map (orthophoto)", match: /running (?:odm_)?orthophoto stage/i, doneMatch: /finished (?:odm_)?orthophoto stage/i },
  { id: "report", label: "Quality report", match: /running (?:odm_)?report stage/i, doneMatch: /finished (?:odm_)?report stage/i },
  { id: "postprocess", label: "Finishing outputs", match: /running (?:odm_)?postprocess stage/i, doneMatch: /finished (?:odm_)?postprocess stage/i },
];

export function initialStages(fastOrtho: boolean): StageInfo[] {
  return STAGE_ORDER.filter((s) => {
    if (fastOrtho && (s.id === "meshing" || s.id === "texturing")) return false;
    return true;
  }).map((s) => ({
    id: s.id,
    label: s.label,
    detail: "Waiting…",
    state: "pending" as StageState,
  }));
}

export function applyLogLine(
  stages: StageInfo[],
  line: string,
): { stages: StageInfo[]; headline: string | null; failed: boolean; done: boolean } {
  const cleaned = line.replace(/\u001b\[[0-9;]*m/g, "").trim();
  let headline: string | null = null;
  let failed = false;
  let done = false;
  let next = stages.map((s) => ({ ...s }));

  const activeIdx = next.findIndex((s) => s.state === "active");
  const furthestDone = next.reduce((max, s, i) => (s.state === "done" || s.state === "failed" ? Math.max(max, i) : max), -1);

  if (/cannot allocate memory|errno 12/i.test(cleaned)) {
    failed = true;
    next = next.map((s) =>
      s.state === "active"
        ? { ...s, state: "failed", detail: "Out of memory — retrying with fewer workers next run" }
        : s,
    );
    headline = "Ran out of memory — restart processing (workers are now capped)";
  } else if (/traceback \(most recent call last\)|exited with code [1-9]|parallax3d exited with code [1-9]/i.test(cleaned)) {
    failed = true;
    const failIdx = activeIdx >= 0 ? activeIdx : Math.max(furthestDone, 0);
    next = next.map((s, i) =>
      i === failIdx && s.state !== "done"
        ? { ...s, state: "failed", detail: cleaned.slice(0, 160) }
        : s.state === "active"
          ? { ...s, state: "failed", detail: cleaned.slice(0, 160) }
          : s,
    );
    headline = "Something went wrong during processing";
  }

  if (/finished successfully|parallax3d finished successfully/i.test(cleaned)) {
    done = true;
    next = next.map((s) =>
      s.state === "pending" || s.state === "active"
        ? { ...s, state: "done", detail: s.state === "active" ? "Complete" : s.detail }
        : s,
    );
    headline = "Processing complete";
  }

  // A step turns green ONLY on its own completion marker. Marking everything
  // behind the newest marker as done (the previous behaviour) is what made
  // point cloud / mesh / texturing show complete minutes before they had run.
  for (const def of STAGE_ORDER) {
    if (!def.doneMatch.test(cleaned)) continue;
    const idx = next.findIndex((s) => s.id === def.id);
    if (idx < 0) continue;
    next = next.map((s, i) =>
      i === idx && s.state !== "failed"
        ? { ...s, state: "done" as StageState, detail: "Complete" }
        : s,
    );
    headline = def.label;
    break;
  }

  // Recompute after the completion pass above may have changed states.
  const activeIdx2 = next.findIndex((s) => s.state === "active");
  const furthestDone2 = next.reduce(
    (max, s, i) => (s.state === "done" || s.state === "failed" ? Math.max(max, i) : max),
    -1,
  );

  for (const def of STAGE_ORDER) {
    if (!def.match.test(cleaned)) continue;
    const idx = next.findIndex((s) => s.id === def.id);
    if (idx < 0) continue;
    // Never jump backwards (duplicate log polls can re-hit "Starting local…").
    if (activeIdx2 > idx || furthestDone2 > idx) break;
    next = next.map((s, i) => {
      // Stages run strictly in order, so an earlier step still showing active
      // when a later one starts is closed out -- but earlier PENDING steps are
      // left alone rather than being turned green on this step's behalf.
      if (i < idx && s.state === "active") {
        return { ...s, state: "done" as StageState, detail: s.detail === "Waiting…" ? "Complete" : s.detail };
      }
      if (i === idx && s.state !== "failed" && s.state !== "done") {
        return { ...s, state: "active" as StageState, detail: cleaned.slice(0, 140) };
      }
      return s;
    });
    headline = def.label;
    break;
  }

  if (/loading \d+ images/i.test(cleaned)) {
    next = patchActive(next, cleaned.replace(/^\[.*?\]\s*/i, ""));
    headline = headline || "Loading images";
  } else if (/extracting .* features|detect_features|found \d+ points/i.test(cleaned)) {
    next = patchActive(next, "Extracting features from photos…");
    headline = headline || "Matching photos & camera path";
  } else if (/estimating depth|estimated depth-maps|dense reconstruction|DensifyPointCloud/i.test(cleaned)) {
    next = patchActive(next, cleaned.replace(/^\[.*?\]\s*/i, "").slice(0, 140));
    headline = headline || "Generating point cloud";
  } else if (/match_features|matching \d+ image pairs/i.test(cleaned) && /opensfm|INFO:/i.test(cleaned)) {
    next = patchActive(next, "Matching photos…");
  } else if (/reconstruct|bundle/i.test(cleaned) && /INFO:/i.test(cleaned)) {
    next = patchActive(next, "Building camera path…");
  }

  return { stages: next, headline, failed, done };
}

function patchActive(stages: StageInfo[], detail: string): StageInfo[] {
  return stages.map((s) => (s.state === "active" ? { ...s, detail } : s));
}

/** Which backend stages this run has finished, and which one is in flight.
 *
 * The names are the backend's own stage names ("dataset", "opensfm", ...) --
 * the same strings benchmark.txt records and the same ones ODM_Stage.run()
 * prints. Keeping one vocabulary is what lets measured history be matched to
 * live progress without a translation table that could drift. */
/** Stage names in the log ("Running dem stage") -> the screen's stage keys; old logs still say "odm_dem". */
const STAGE_KEY: Record<string, string> = {
  filterpoints: "odm_filterpoints", dem: "odm_dem", orthophoto: "odm_orthophoto", georeferencing: "odm_georeferencing",
  meshing: "odm_meshing", report: "odm_report", postprocess: "odm_postprocess", contours: "odm_contours",
};
export const stageKey = (n: string): string => STAGE_KEY[n] ?? n;

export type BackendStageProgress = { finished: string[]; running: string | null };

export function backendStageProgress(lines: string[]): BackendStageProgress {
  const finished: string[] = [];
  let running: string | null = null;
  for (const raw of lines) {
    const cleaned = raw.replace(/\u001b\[[0-9;]*m/g, "");
    const started = /running ([a-z0-9_]+) stage/i.exec(cleaned);
    if (started) {
      running = stageKey(started[1].toLowerCase());
      continue;
    }
    const ended = /finished ([a-z0-9_]+) stage/i.exec(cleaned);
    if (ended) {
      const name = stageKey(ended[1].toLowerCase());
      if (!finished.includes(name)) finished.push(name);
      if (running === name) running = null;
    }
  }
  return { finished, running };
}

/** Estimated total seconds for the run in progress, or null when unknowable.
 *
 * Elapsed time is scaled by how much of the MEASURED work is already behind
 * us, not by how many steps are ticked off: a stage that historically takes
 * ten minutes counts ten times one that takes a minute, so finishing a cheap
 * stage no longer makes the estimate collapse. A running stage counts half --
 * we know it started, not how far into it we are.
 *
 * Returns null when there is no measured history, so the caller shows
 * "Unavailable" instead of a number nothing supports. */
export function estimateTotalSeconds(
  history: Record<string, number>,
  progress: BackendStageProgress,
  elapsedSeconds: number,
): number | null {
  const total = Object.keys(history).reduce(
    (sum, key) => sum + (history[key] > 0 ? history[key] : 0),
    0,
  );
  if (total <= 0) return null;
  if (elapsedSeconds <= 0) return total;

  let done = 0;
  progress.finished.forEach((name) => {
    done += history[name] || 0;
  });
  if (progress.running) done += (history[progress.running] || 0) * 0.5;

  const fraction = done / total;
  // Under ~5% the ratio is dominated by start-up noise and would project
  // absurd totals; the measured average is the better answer until then.
  if (fraction < 0.05) return total;
  return Math.max(elapsedSeconds, elapsedSeconds / Math.min(1, fraction));
}
