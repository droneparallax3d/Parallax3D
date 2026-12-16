// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Hover tooltip text for a recorded trajectory / camera position, shared by the
 * GPS - PPK map and the Processing Pipeline map. Only real values are shown:
 * a missing height, time or name is left out, never filled in. */

export type CoordTip = {
  lat: number;
  lon: number;
  alt?: number | null;
  /** "ellipsoidal" | "orthometric" (as the .pos header says), else unknown. */
  heightRef?: string | null;
  time?: string | null;
  timeSystem?: string | null;
  name?: string | null;
  /** Solution quality label, already formatted (FIX / FLOAT / ...). */
  quality?: string | null;
  qualityClass?: string | null;
};

export function escapeHtml(text: string) {
  return text.replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c] as string);
}

export function heightRefLabel(ref?: string | null) {
  if (ref === "ellipsoidal") return "ellipsoidal (WGS 84)";
  if (ref === "orthometric") return "MSL (geoid)";
  return "reference not stated";
}

const LAT_LON_DECIMALS = 8;

export function coordTooltipHtml(t: CoordTip) {
  if (!Number.isFinite(t.lat) || !Number.isFinite(t.lon)) return "Position unavailable";
  const rows: string[] = [];
  const head: string[] = [];
  if (t.quality) head.push(`<b class="gpm-q ${escapeHtml(t.qualityClass || "")}">${escapeHtml(t.quality)}</b>`);
  if (t.name) head.push(`<b>${escapeHtml(t.name)}</b>`);
  if (head.length) rows.push(head.join(" "));
  rows.push(`<span class="ctip-k">Lat</span> ${t.lat.toFixed(LAT_LON_DECIMALS)}°`);
  rows.push(`<span class="ctip-k">Long</span> ${t.lon.toFixed(LAT_LON_DECIMALS)}°`);
  if (typeof t.alt === "number" && Number.isFinite(t.alt)) {
    rows.push(`<span class="ctip-k">Height</span> ${t.alt.toFixed(3)} m <small>${escapeHtml(heightRefLabel(t.heightRef))}</small>`);
  } else {
    rows.push(`<span class="ctip-k">Height</span> <small>not recorded</small>`);
  }
  if (t.time) rows.push(`<span class="ctip-k">Time</span> ${escapeHtml(t.time)}${t.timeSystem ? ` ${escapeHtml(t.timeSystem)}` : ""}`);
  return rows.join("<br/>");
}
