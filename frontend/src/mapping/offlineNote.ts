// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import * as L from "leaflet";

/**
 * Small "For map, connect to internet" note shown on the right side of a map when
 * the background tiles could not be loaded (no internet and the area was never
 * cached). The map itself keeps working: the path and dots are drawn on a plain
 * grey background. The note disappears again as soon as every tile of the current
 * view loads.
 */
const NOTE_TEXT = "For map, connect to internet";
const notes = new WeakMap<L.Map, HTMLElement>();

function noteFor(map: L.Map): HTMLElement {
  const existing = notes.get(map);
  if (existing) return existing;
  const control = new L.Control({ position: "topright" });
  control.onAdd = () => {
    const div = L.DomUtil.create("div", "p3-map-offline-note");
    div.textContent = NOTE_TEXT;
    div.setAttribute("role", "status");
    div.style.cssText =
      "display:none;pointer-events:none;background:rgba(255,255,255,0.94);color:#3d3d3d;" +
      "font:500 12px/1 Roboto,'Segoe UI',system-ui,sans-serif;padding:7px 12px;border-radius:999px;" +
      "box-shadow:0 1px 4px rgba(0,0,0,0.25);white-space:nowrap;";
    return div;
  };
  control.addTo(map);
  const el = control.getContainer() as HTMLElement;
  notes.set(map, el);
  return el;
}

/** Show the note while tiles of this layer fail to load; hide it when they all load. */
export function watchTilesOffline(map: L.Map, layer: L.TileLayer): void {
  const el = noteFor(map);
  let errors = 0;
  layer.on("loading", () => {
    errors = 0;
  });
  layer.on("tileerror", () => {
    errors += 1;
  });
  layer.on("load", () => {
    el.style.display = errors > 0 ? "block" : "none";
  });
}
