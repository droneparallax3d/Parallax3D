// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef } from "react";
import * as L from "leaflet";
import "leaflet/dist/leaflet.css";
import { coordTooltipHtml } from "./coordTooltip";

export type FlightMapPoint = {
  id: string;
  label: string;
  lat: number;
  lon: number;
  /** Recorded height of this epoch (m), when the trajectory has one. */
  alt?: number | null;
  /** Recorded epoch time, as written in the .pos file. */
  time?: string | null;
  /** Solution quality label (FIX / FLOAT / ...). */
  quality?: string | null;
};

const MAX_TILE_ZOOM = 19;
const MAX_INITIAL_FIT_ZOOM = 18;
const SINGLE_POINT_ZOOM = 17;
const FIT_PADDING_RATIO = 0.14;
const SATELLITE_TILE_URL = "/api/tiles/satellite/{z}/{x}/{y}";
const SATELLITE_ATTRIBUTION = "Tiles &copy; Esri &mdash; Source: Esri, Maxar, Earthstar Geographics";

const RED = "#e6231e";
const GREEN = "#18b957";

/**
 * Real geographic satellite map, served through the local backend tile cache, showing:
 *  - a GREEN polyline + dots for the portion of the trajectory the real backend has
 *    already reconstructed (greenCount, driven by real "reconstruction diagnostics"
 *    log counts -- never a timer or invented percentage), and a RED polyline + dots
 *    for the remaining, not-yet-processed portion.
 *
 * Built with plain Leaflet (not react-leaflet) so map state (pan/zoom, layers) is
 * managed imperatively and isn't fought by React's render cycle.
 */
export default function FlightPathMap({
  trajectoryPoints,
  activeCount,
  greenCount,
  processingStarted,
  heightRef = null,
  timeSystem = null,
}: {
  trajectoryPoints: FlightMapPoint[];
  activeCount: number;
  greenCount: number;
  processingStarted: boolean;
  /** Height system of the points' alt values ("ellipsoidal" / "orthometric"). */
  heightRef?: string | null;
  timeSystem?: string | null;
}) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const mapRef = useRef<L.Map | null>(null);
  const greenLineRef = useRef<L.Polyline | null>(null);
  const redLineRef = useRef<L.Polyline | null>(null);
  const dotsLayerRef = useRef<L.LayerGroup | null>(null);
  const currentMarkerRef = useRef<L.CircleMarker | null>(null);
  const tileLayerRef = useRef<L.TileLayer | null>(null);
  const hasFitRef = useRef(false);

  useEffect(() => {
    if (!containerRef.current || mapRef.current) return;
    const container = containerRef.current;
    const map = L.map(container, {
      preferCanvas: true,
      zoomControl: false,
      attributionControl: true,
      fadeAnimation: false,
      markerZoomAnimation: false,
    });
    // Native zoom buttons default to "topleft", the exact corner used by our
    // legend/footer overlays -- move them to bottom-left so they don't collide.
    L.control.zoom({ position: "bottomleft" }).addTo(map);
    mapRef.current = map;
    redLineRef.current = L.polyline([], { color: RED, weight: 4, opacity: 0.95, lineJoin: "round", dashArray: "2 8" }).addTo(map);
    greenLineRef.current = L.polyline([], { color: GREEN, weight: 4, opacity: 0.95, lineJoin: "round" }).addTo(map);
    dotsLayerRef.current = L.layerGroup().addTo(map);
    console.debug("[TRAJECTORY DEBUG] trajectory layer created", {
      processingStarted,
      trajectoryPoints: trajectoryPoints.length,
      mapReady: true,
      trajectoryLayerExists: true,
      renderedTrajectoryPoints: 0,
    });

    if (trajectoryPoints.length) {
      fitBoundsToData(map);
      hasFitRef.current = true;
    } else {
      map.setView([20, 0], 2);
    }

    // The container's cached pixel size can still be off on the very first frame if
    // the surrounding layout hasn't fully settled yet (e.g. right after a screen
    // switch). Re-measure once on the next frame -- re-applying the same fit is a
    // no-op visually when the size was already correct, and keep watching for later
    // resizes (sidebar toggles, window resize) via ResizeObserver.
    requestAnimationFrame(() => {
      map.invalidateSize();
      if (hasFitRef.current) fitBoundsToData(map);
    });

    const resizeObserver = new ResizeObserver(() => map.invalidateSize());
    resizeObserver.observe(container);

    return () => {
      resizeObserver.disconnect();
      map.remove();
      console.debug("[TRAJECTORY DEBUG] trajectory layer removed", {
        processingStarted,
        trajectoryPoints: trajectoryPoints.length,
        mapReady: false,
        trajectoryLayerExists: false,
        renderedTrajectoryPoints: 0,
      });
      mapRef.current = null;
      greenLineRef.current = null;
      redLineRef.current = null;
      dotsLayerRef.current = null;
      currentMarkerRef.current = null;
      tileLayerRef.current = null;
    };
  }, []);

  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    if (tileLayerRef.current) map.removeLayer(tileLayerRef.current);
    const layer = L.tileLayer(SATELLITE_TILE_URL, {
      maxZoom: MAX_TILE_ZOOM,
      updateWhenZooming: true,
      updateInterval: 100,
      keepBuffer: 4,
      detectRetina: false,
      attribution: SATELLITE_ATTRIBUTION,
    });
    layer.on("tileerror", (event) => {
      const tile = event.tile as HTMLImageElement | undefined;
      const src = tile?.currentSrc || tile?.src || SATELLITE_TILE_URL;
      console.error(`Satellite map tile failed to load: ${src}`, event.error || event);
    });
    layer.addTo(map);
    tileLayerRef.current = layer;
    redLineRef.current?.bringToFront();
    greenLineRef.current?.bringToFront();
    // LayerGroup has no bringToFront of its own (only individual Path layers do) --
    // Leaflet already renders tile layers in a separate, lower pane than vector
    // overlays, so the dots are never actually hidden behind the tiles anyway.
    currentMarkerRef.current?.bringToFront();
  }, []);

  useEffect(() => {
    const map = mapRef.current;
    const greenLine = greenLineRef.current;
    const redLine = redLineRef.current;
    const dots = dotsLayerRef.current;
    if (!map || !greenLine || !redLine || !dots) return;

    const visible = trajectoryPoints.slice(0, activeCount);
    const done = Math.max(0, Math.min(greenCount, visible.length));

    // Overlap the two segments by one point so the red and green lines join
    // without a visible gap at the boundary.
    const greenLatLngs = visible.slice(0, done).map((point): [number, number] => [point.lat, point.lon]);
    const redLatLngs = visible.slice(Math.max(0, done - 1)).map((point): [number, number] => [point.lat, point.lon]);
    greenLine.setLatLngs(greenLatLngs);
    redLine.setLatLngs(redLatLngs);

    dots.clearLayers();
    visible.forEach((point, index) => {
      L.circleMarker([point.lat, point.lon], {
        radius: 4,
        color: "#ffffff",
        weight: 1.5,
        fillColor: index < done ? GREEN : RED,
        fillOpacity: 1,
      })
        // Hover: this recorded trajectory epoch's own coordinates (never interpolated).
        .bindTooltip(
          () => coordTooltipHtml({
            lat: point.lat,
            lon: point.lon,
            alt: point.alt ?? null,
            heightRef,
            time: point.time || null,
            timeSystem: point.time ? timeSystem || "GPST" : null,
            quality: point.quality || null,
            qualityClass: point.quality ? point.quality.toLowerCase() : null,
          }),
          { direction: "top", offset: [0, -4], className: "p3d-ctip" },
        )
        .addTo(dots);
    });

    if (!visible.length) {
      if (currentMarkerRef.current) {
        map.removeLayer(currentMarkerRef.current);
        currentMarkerRef.current = null;
      }
      console.debug("[TRAJECTORY DEBUG] trajectory layer cleared", {
        processingStarted,
        trajectoryPoints: trajectoryPoints.length,
        mapReady: true,
        trajectoryLayerExists: true,
        renderedTrajectoryPoints: 0,
      });
      return;
    }
    // Highlight the current processing position: the leading edge of the
    // green (completed) segment while running, otherwise the very last point.
    const markerAt = done > 0 ? visible[done - 1] : visible[0];
    const markerColor = done > 0 ? GREEN : RED;
    if (!currentMarkerRef.current) {
      currentMarkerRef.current = L.circleMarker([markerAt.lat, markerAt.lon], {
        radius: 6,
        color: "#ffffff",
        weight: 2,
        fillColor: markerColor,
        fillOpacity: 1,
      }).addTo(map);
    } else {
      currentMarkerRef.current.setLatLng([markerAt.lat, markerAt.lon]);
      currentMarkerRef.current.setStyle({ fillColor: markerColor });
    }
    console.debug("[TRAJECTORY DEBUG] trajectory layer updated", {
      processingStarted,
      trajectoryPoints: trajectoryPoints.length,
      mapReady: true,
      trajectoryLayerExists: Boolean(greenLineRef.current),
      renderedTrajectoryPoints: visible.length,
      greenCount: done,
    });
  }, [trajectoryPoints, activeCount, greenCount, processingStarted, heightRef, timeSystem]);

  useEffect(() => {
    if (!trajectoryPoints.length) return;
    const latitudes = trajectoryPoints.map((point) => point.lat);
    const longitudes = trajectoryPoints.map((point) => point.lon);
    console.debug("[FlightPathMap] rendering trajectory", {
      processingStarted,
      rawPointCount: trajectoryPoints.length,
      renderedPointCount: Math.min(trajectoryPoints.length, activeCount),
      first: trajectoryPoints[0],
      last: trajectoryPoints[trajectoryPoints.length - 1],
      latRange: [Math.min(...latitudes), Math.max(...latitudes)],
      lonRange: [Math.min(...longitudes), Math.max(...longitudes)],
    });
  }, [trajectoryPoints, activeCount, processingStarted]);

  function fitBoundsToData(map: L.Map) {
    const all = trajectoryPoints;
    if (!all.length) return;
    map.invalidateSize();
    const bounds = L.latLngBounds(all.map((point): [number, number] => [point.lat, point.lon]));
    const size = map.getSize();
    const padding = L.point(
      Math.max(32, Math.round(size.x * FIT_PADDING_RATIO)),
      Math.max(32, Math.round(size.y * FIT_PADDING_RATIO)),
    );

    if (bounds.getNorthEast().equals(bounds.getSouthWest())) {
      map.setView(bounds.getCenter(), SINGLE_POINT_ZOOM);
      return;
    }

    map.fitBounds(bounds, {
      paddingTopLeft: padding,
      paddingBottomRight: padding,
      maxZoom: MAX_INITIAL_FIT_ZOOM,
    });
  }

  useEffect(() => {
    const map = mapRef.current;
    if (!map || hasFitRef.current) return;
    if (!trajectoryPoints.length) return;
    // Wait a tick so the invalidateSize() calls above have had a chance to run and the
    // container has its real, final size before we compute the fit.
    const id = window.setTimeout(() => {
      fitBoundsToData(map);
      hasFitRef.current = true;
    }, 60);
    return () => window.clearTimeout(id);
  }, [trajectoryPoints]);

  function fitToData() {
    const map = mapRef.current;
    if (!map) return;
    fitBoundsToData(map);
  }

  return (
    <div className="dash-flightmap">
      <div ref={containerRef} className="dash-flightmap-canvas" />
      <div className="dash-flightmap-controls">
        <button type="button" className="dash-flightmap-fit" onClick={fitToData} aria-label="Fit map to trajectory">
          Fit
        </button>
      </div>
      <div className="dash-flightmap-legend">
        <span className="green"><i /> {greenCount >= activeCount ? "Live trajectory" : "Processed"}</span>
        {greenCount < activeCount ? <span className="red"><i /> Pending</span> : null}
      </div>
    </div>
  );
}
