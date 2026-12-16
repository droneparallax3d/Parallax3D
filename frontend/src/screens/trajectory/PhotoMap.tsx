// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef } from "react";
import * as L from "leaflet";
import "leaflet/dist/leaflet.css";
import { watchTilesOffline } from "../../mapping/offlineNote";

export type MapPhoto = { path: string; name: string; lat: number; lon: number };
export type MapStyle = "satellite" | "streets";

type Props = {
  photos: MapPhoto[];
  selectedPath: string | null;
  pickedPaths: Set<string>;
  style: MapStyle;
  onSelect: (path: string) => void;
  /** Optional per-photo fill colour (e.g. green = processed, red = waiting). */
  colors?: Record<string, string>;
};

// Leaflet's canvas renderer can run one queued redraw after its map was removed (leaving a screen),
// which throws on the missing 2D context. Skip that redraw instead of letting it throw.
type CanvasProto = { _redraw: (this: { _ctx?: unknown; _redrawRequest?: unknown }) => void; __p3Safe?: boolean };
const canvasProto = L.Canvas.prototype as unknown as CanvasProto;
if (!canvasProto.__p3Safe) {
  const original = canvasProto._redraw;
  canvasProto._redraw = function (this: { _ctx?: unknown; _redrawRequest?: unknown }) {
    if (!this._ctx) {
      this._redrawRequest = null;
      return;
    }
    original.call(this);
  };
  canvasProto.__p3Safe = true;
}

const BLUE = "#0a64e8";
const RED = "#e5484d";

/** Flight-path map: one dot per geotagged photo, the chosen photo ringed. Plain Leaflet, driven imperatively. */
export default function PhotoMap({ photos, selectedPath, pickedPaths, style, onSelect, colors }: Props) {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const mapRef = useRef<L.Map | null>(null);
  const tileRef = useRef<L.TileLayer | null>(null);
  const layerRef = useRef<L.LayerGroup | null>(null);
  const markersRef = useRef<Map<string, L.CircleMarker>>(new Map());
  const fittedRef = useRef<string>("");
  const onSelectRef = useRef(onSelect);
  onSelectRef.current = onSelect;

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    const map = L.map(host, { zoomControl: false, attributionControl: false, preferCanvas: true, maxZoom: 20 });
    map.setView([20, 78], 4);
    layerRef.current = L.layerGroup().addTo(map);
    mapRef.current = map;
    const resize = new ResizeObserver(() => map.invalidateSize());
    resize.observe(host);
    return () => {
      resize.disconnect();
      map.remove();
      mapRef.current = null;
      tileRef.current = null;
      layerRef.current = null;
      markersRef.current.clear();
    };
  }, []);

  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    tileRef.current?.remove();
    tileRef.current = L.tileLayer(`/api/tiles/${style}/{z}/{x}/{y}`, { maxZoom: 20, maxNativeZoom: 19 }).addTo(map);
    tileRef.current.bringToBack();
    watchTilesOffline(map, tileRef.current);
  }, [style]);

  useEffect(() => {
    const map = mapRef.current;
    const layer = layerRef.current;
    if (!map || !layer) return;
    layer.clearLayers();
    markersRef.current.clear();
    if (!photos.length) return;
    const latlngs = photos.map((p) => L.latLng(p.lat, p.lon));
    L.polyline(latlngs, { color: BLUE, weight: 2, opacity: 0.45 }).addTo(layer);
    for (const p of photos) {
      const marker = L.circleMarker([p.lat, p.lon], { radius: 4.5, color: "#fff", weight: 1.6, fillColor: BLUE, fillOpacity: 1 });
      marker.bindTooltip(p.name, { direction: "top", offset: [0, -4] });
      marker.on("click", () => onSelectRef.current(p.path));
      marker.addTo(layer);
      markersRef.current.set(p.path, marker);
    }
    const key = `${photos.length}:${photos[0].path}`;
    if (fittedRef.current !== key) {
      fittedRef.current = key;
      map.fitBounds(L.latLngBounds(latlngs), { padding: [70, 70], maxZoom: 19 });
    }
  }, [photos]);

  useEffect(() => {
    markersRef.current.forEach((marker, path) => {
      const picked = pickedPaths.has(path);
      const selected = path === selectedPath;
      marker.setStyle({
        radius: selected ? 9 : picked ? 7 : 4.5,
        fillColor: picked ? RED : colors?.[path] ?? BLUE,
        weight: selected ? 3 : 1.6,
      });
      if (selected) marker.bringToFront();
    });
  }, [selectedPath, pickedPaths, photos, colors]);

  return <div ref={hostRef} className="p3-tj-leaflet" />;
}
