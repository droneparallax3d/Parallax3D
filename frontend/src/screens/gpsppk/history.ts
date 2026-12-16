// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** GPS-PPK runs done in this app window, newest first (kept in this browser only). */

export type PkRun = { id: string; mode: string; file: string; dir: string; summary: string; at: number };

const KEY = "p3.gpsppk.history";
const MAX = 40;

export function readHistory(): PkRun[] {
  try {
    const raw = localStorage.getItem(KEY);
    const v = raw ? (JSON.parse(raw) as PkRun[]) : [];
    return Array.isArray(v) ? v : [];
  } catch {
    return [];
  }
}

export function addHistory(run: Omit<PkRun, "id" | "at">) {
  if (!run.dir && !run.file) return;
  try {
    const list = readHistory().filter((r) => !(r.mode === run.mode && r.file === run.file && r.dir === run.dir));
    list.unshift({ ...run, id: `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`, at: Date.now() });
    localStorage.setItem(KEY, JSON.stringify(list.slice(0, MAX)));
    window.dispatchEvent(new Event("p3-gpsppk-history"));
  } catch {
    /* optional */
  }
}

export function clearHistory() {
  try {
    localStorage.removeItem(KEY);
    window.dispatchEvent(new Event("p3-gpsppk-history"));
  } catch {
    /* optional */
  }
}
