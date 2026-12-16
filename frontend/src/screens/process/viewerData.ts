// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useRef, useState } from "react";
import type { VCam, VGcp, VPoints } from "./ViewerScene";

/** GET /api/viewer/manifest: what the run has written (see backend/api/viewer.py). */
export type ViewerManifest = {
  ok: boolean;
  epsg?: number;
  crs_name?: string;
  ref?: number[];
  num_photos?: number;
  stages_done?: string[];
  stages_available: { cameras: boolean; tie_points: boolean; tracks: boolean; gcps: boolean; dense: boolean; mesh: boolean; thumbs: boolean; point_groups: boolean; objects: boolean };
  counts: { cameras?: number; tie_points?: number; dense_points?: number; triangles?: number; gcps?: number };
  area_km2?: number;
  unsolved?: string[];
  mesh_shift?: number[];
};

export type ViewerData = {
  manifest: ViewerManifest | null;
  cams: VCam[];
  tie: VPoints | null;
  gcps: VGcp[] | null;
  dense: VPoints | null;
  denseBusy: boolean;
  meshUrl: string | null;
  thumbUrl: (name: string) => string;
  query: string;
};

/** [u32 n][u32 flags][f32 xyz*n][u8 rgb*n][pad 4][u32 index*n] */
export function parsePoints(buf: ArrayBuffer): VPoints {
  const dv = new DataView(buf);
  const n = dv.getUint32(0, true);
  const flags = dv.getUint32(4, true);
  const xyz = new Float32Array(buf, 8, n * 3);
  const rgbOff = 8 + n * 12;
  const rgb = new Uint8Array(buf, rgbOff, n * 3);
  const idxOff = rgbOff + n * 3 + ((4 - ((n * 3) % 4)) % 4);
  const idx = flags & 1 ? new Uint32Array(buf, idxOff, n) : null;
  return { xyz, rgb, idx };
}

async function getJson<T>(url: string): Promise<T | null> {
  const r = await fetch(url);
  if (!r.ok) return null;
  return (await r.json()) as T;
}

/** Everything the 3D view draws, read from the run's own files; re-read when `trigger` changes (a stage finished). */
export function useViewerData(project: { project_path: string; dataset_name: string } | null, trigger: string, wantDense: boolean): ViewerData {
  const query = useMemo(
    () => (project ? new URLSearchParams({ project_path: project.project_path, dataset_name: project.dataset_name }).toString() : ""),
    [project],
  );
  const [manifest, setManifest] = useState<ViewerManifest | null>(null);
  const [cams, setCams] = useState<VCam[]>([]);
  const [tie, setTie] = useState<VPoints | null>(null);
  const [gcps, setGcps] = useState<VGcp[] | null>(null);
  const [dense, setDense] = useState<VPoints | null>(null);
  const [denseBusy, setDenseBusy] = useState(false);

  useEffect(() => {
    setManifest(null);
    setCams([]);
    setTie(null);
    setGcps(null);
    setDense(null);
  }, [query]);

  useEffect(() => {
    if (!query) return;
    let alive = true;
    getJson<ViewerManifest>(`/api/viewer/manifest?${query}`)
      .then((m) => {
        if (alive && m) setManifest((old) => (JSON.stringify(old) === JSON.stringify(m) ? old : m));
      })
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [query, trigger]);

  const sa = manifest?.stages_available;
  const camSig = sa?.cameras ? `${manifest?.counts.cameras}|${manifest?.ref?.join(",")}|${(manifest?.stages_done ?? []).join(",")}` : "";
  useEffect(() => {
    if (!query) return;
    if (!camSig) {
      setCams([]);
      return;
    }
    let alive = true;
    getJson<{ cameras: VCam[] }>(`/api/viewer/cameras?${query}`).then((r) => alive && r && setCams(r.cameras)).catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [query, camSig]);

  const tieSig = sa?.tie_points ? `${manifest?.counts.tie_points}|${manifest?.ref?.join(",")}` : "";
  useEffect(() => {
    if (!query) return;
    if (!tieSig) {
      setTie(null);
      return;
    }
    let alive = true;
    fetch(`/api/viewer/tiepoints?${query}`)
      .then((r) => (r.ok ? r.arrayBuffer() : null))
      .then((b) => alive && b && setTie(parsePoints(b)))
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [query, tieSig]);

  const gcpSig = sa?.gcps ? `${manifest?.counts.gcps}|${manifest?.ref?.join(",")}` : "";
  useEffect(() => {
    if (!query) return;
    if (!gcpSig) {
      setGcps(null);
      return;
    }
    let alive = true;
    getJson<{ gcps: VGcp[] }>(`/api/viewer/gcps?${query}`).then((r) => alive && setGcps(r ? r.gcps : null)).catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [query, gcpSig]);

  // dense: only when the layer is on (a ~20 MB download), once per cloud
  const denseSig = sa?.dense ? `${manifest?.counts.dense_points}|${manifest?.ref?.join(",")}` : "";
  const denseLoaded = useRef("");
  useEffect(() => {
    if (!query || !denseSig) {
      setDense(null);
      denseLoaded.current = "";
      return;
    }
    if (!wantDense || denseLoaded.current === query + denseSig) return;
    denseLoaded.current = query + denseSig;
    let alive = true;
    setDenseBusy(true);
    fetch(`/api/viewer/dense?${query}`)
      .then((r) => (r.ok ? r.arrayBuffer() : null))
      .then((b) => alive && b && setDense(parsePoints(b)))
      .catch(() => {
        denseLoaded.current = "";
      })
      .finally(() => alive && setDenseBusy(false));
    return () => {
      alive = false;
    };
  }, [query, denseSig, wantDense]);

  const meshUrl = sa?.mesh ? `/api/viewer/mesh?${query}&v=${manifest?.counts.triangles ?? 0}` : null;
  const thumbUrl = useMemo(() => (name: string) => `/api/viewer/thumb?${query}&name=${encodeURIComponent(name)}&w=320`, [query]);
  return { manifest, cams, tie, gcps, dense, denseBusy, meshUrl, thumbUrl, query };
}
