// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { ProjectInfo } from "../../actions/types";

/** Start / end time of the run for a project, kept in this browser so the Process screen can show how long it has been running. */
type Clock = { start: number; end?: number };
const key = (p: ProjectInfo) => `p3.run.${p.project_path}|${p.dataset_name}`;

export function readClock(p: ProjectInfo): Clock | null {
  try {
    const raw = localStorage.getItem(key(p));
    if (!raw) return null;
    const v = JSON.parse(raw) as Clock;
    return typeof v.start === "number" ? v : null;
  } catch {
    return null;
  }
}

export function writeClock(p: ProjectInfo, c: Clock | null) {
  try {
    if (c) localStorage.setItem(key(p), JSON.stringify(c));
    else localStorage.removeItem(key(p));
  } catch {
    /* storage can be unavailable; the screen still works, it just restarts its clock */
  }
}

/** The settings of the last run this app started, so a GCP reprocess can repeat them. */
const startKey = (p: ProjectInfo) => `p3.lastStart.${p.project_path}|${p.dataset_name}`;
export function readLastStart(p: ProjectInfo): Record<string, unknown> | null {
  try {
    const raw = localStorage.getItem(startKey(p));
    return raw ? (JSON.parse(raw) as Record<string, unknown>) : null;
  } catch {
    return null;
  }
}
export function writeLastStart(p: ProjectInfo, params: Record<string, unknown>) {
  try {
    localStorage.setItem(startKey(p), JSON.stringify(params));
  } catch {
    /* optional */
  }
}

/** When each step started / ended, kept so the times survive leaving and re-opening the Process screen. */
export type StepClock = Record<string, { start?: number; end?: number }>;
const stepKey = (p: ProjectInfo) => `p3.steptimes.${p.project_path}|${p.dataset_name}`;
export function readStepTimes(p: ProjectInfo): StepClock {
  try {
    const raw = localStorage.getItem(stepKey(p));
    return raw ? (JSON.parse(raw) as StepClock) : {};
  } catch {
    return {};
  }
}
export function writeStepTimes(p: ProjectInfo, t: StepClock | null) {
  try {
    if (t) localStorage.setItem(stepKey(p), JSON.stringify(t));
    else localStorage.removeItem(stepKey(p));
  } catch {
    /* optional */
  }
}
