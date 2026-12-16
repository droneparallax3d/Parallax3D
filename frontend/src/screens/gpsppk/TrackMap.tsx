// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef } from "react";
import * as L from "leaflet";
import "leaflet/dist/leaflet.css";
import type { TrackPoint } from "./api";
import { watchTilesOffline } from "../../mapping/offlineNote";

export type MapDot = { key: string; lat: number; lon: number; color: string; label: string };
export type MapStyle = "streets" | "satellite";

type Props = {
  track: TrackPoint[];
  dots: MapDot[];
  base: { lat: number; lon: number; label: string } | null;
  selectedKey: string | null;
  style: MapStyle;
  onSelect?: (key: string) => void;
  /** Bumped to zoom back to everything. */
  fitToken?: number;
};

export const Q_COLOR = (q: number | null | undefined) => (q === 1 ? "#22c55e" : q === 2 ? "#f59e0b" : "#ef4444");

/** Leaflet map of a PPK track (coloured by solution), photo events and the base. */
export default function TrackMap({ track, dots, base, selectedKey, style, onSelect, fitToken }: Props) {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const mapRef = useRef<L.Map | null>(null);
  const tileRef = useRef<L.TileLayer | null>(null);
  const trackLayer = useRef<L.LayerGroup | null>(null);
  const dotLayer = useRef<L.LayerGroup | null>(null);
  const markers = useRef<Map<string, L.CircleMarker>>(new Map());
  const fitted = useRef("");
  const onSelectRef = useRef(onSelect);
  onSelectRef.current = onSelect;

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    const map = L.map(host, { zoomControl: false, attributionControl: false, preferCanvas: true, maxZoom: 21 });
    map.setView([22, 79], 5);
    trackLayer.current = L.layerGroup().addTo(map);
    dotLayer.current = L.layerGroup().addTo(map);
    mapRef.current = map;
    const resize = new ResizeObserver(() => map.invalidateSize());
    resize.observe(host);
    return () => {
      resize.disconnect();
      map.remove();
      mapRef.current = null;
      tileRef.current = null;
      markers.current.clear();
    };
  }, []);

  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    tileRef.current?.remove();
    tileRef.current = L.tileLayer(`/api/tiles/${style}/{z}/{x}/{y}`, { maxZoom: 21, maxNativeZoom: 19 }).addTo(map);
    tileRef.current.bringToBack();
    watchTilesOffline(map, tileRef.current);
  }, [style]);

  // Track, coloured by solution quality, plus the base.
  useEffect(() => {
    const map = mapRef.current;
    const layer = trackLayer.current;
    if (!map || !layer) return;
    layer.clearLayers();
    const step = Math.max(1, Math.ceil(track.length / 6000));
    const pts = track.filter((_, i) => i % step === 0);
    let seg: L.LatLngExpression[] = [];
    let q: number | null | undefined = pts[0]?.q;
    const flush = () => {
      if (seg.length > 1) L.polyline(seg, { color: Q_COLOR(q), weight: 2.4, opacity: 0.95 }).addTo(layer);
    };
    for (const p of pts) {
      if (p.q !== q) {
        seg.push([p.lat, p.lon]);
        flush();
        seg = [[p.lat, p.lon]];
        q = p.q;
      } else seg.push([p.lat, p.lon]);
    }
    flush();
    if (base) {
      const icon = L.divIcon({ className: "p3-pk-basepin", html: `<b>B</b><span>${base.label.replace(/</g, "&lt;")}</span>`, iconSize: [0, 0] });
      L.marker([base.lat, base.lon], { icon, interactive: false }).addTo(layer);
    }
  }, [track, base]);

  // Photo events.
  useEffect(() => {
    const layer = dotLayer.current;
    if (!layer) return;
    layer.clearLayers();
    markers.current.clear();
    for (const d of dots) {
      const m = L.circleMarker([d.lat, d.lon], { radius: 4.5, color: "#fff", weight: 1.4, fillColor: d.color, fillOpacity: 1 });
      m.bindTooltip(d.label, { direction: "top", offset: [0, -4] });
      m.on("click", () => onSelectRef.current?.(d.key));
      m.addTo(layer);
      markers.current.set(d.key, m);
    }
  }, [dots]);

  useEffect(() => {
    markers.current.forEach((m, key) => {
      const on = key === selectedKey;
      m.setStyle({ radius: on ? 9 : 4.5, weight: on ? 3 : 1.4, color: on ? "#0a64e8" : "#fff" });
      if (on) m.bringToFront();
    });
  }, [selectedKey, dots]);

  // Fit once per new data set (or on request).
  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    const all: L.LatLngExpression[] = [
      ...track.filter((_, i) => i % Math.max(1, Math.ceil(track.length / 500)) === 0).map((p) => [p.lat, p.lon] as [number, number]),
      ...dots.map((d) => [d.lat, d.lon] as [number, number]),
    ];
    if (base) all.push([base.lat, base.lon]);
    if (!all.length) return;
    const key = `${track.length}:${dots.length}:${base ? 1 : 0}:${fitToken ?? 0}`;
    if (fitted.current === key) return;
    fitted.current = key;
    if (all.length === 1) map.setView(all[0], 17);
    else map.fitBounds(L.latLngBounds(all), { padding: [60, 60], maxZoom: 19 });
  }, [track, dots, base, fitToken]);

  useEffect(() => {
    if (!selectedKey) return;
    const m = markers.current.get(selectedKey);
    const map = mapRef.current;
    if (m && map && !map.getBounds().contains(m.getLatLng())) map.panTo(m.getLatLng());
  }, [selectedKey]);

  return (
    <>
      <div ref={hostRef} className="p3-pk-leaflet" />
      <div className="p3-pk-zoom">
        <button type="button" aria-label="Zoom in" onClick={() => mapRef.current?.zoomIn()}>+</button>
        <button type="button" aria-label="Zoom out" onClick={() => mapRef.current?.zoomOut()}>−</button>
      </div>
    </>
  );
}
