// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import type { ReportData } from "../../actions/types";
import type { ImageScanItem } from "../../shared/types";

/** A flight = photos taken without a long break. Found from the photo capture times only. */
export type Flight = {
  n: number;
  color: string;
  photos: ImageScanItem[];
  start: Date | null;
  end: Date | null;
  solved: number | null;
  gpsRms: number | null;
  outliers: number | null;
  altitude: number | null;
  areaM2: number | null;
  camera: string | null;
};

export const FLIGHT_COLORS = ["#0a64e8", "#22c55e", "#f59e0b", "#ef4444", "#8b5cf6", "#06b6d4", "#ec4899", "#84cc16", "#f97316", "#14b8a6", "#6366f1", "#eab308", "#d946ef", "#64748b"];
/** A pause longer than this between two photos starts a new flight (battery swap, landing). */
const FLIGHT_GAP_MS = 8 * 60 * 1000;

export function parseExifTime(s: string | null | undefined): Date | null {
  if (!s) return null;
  const m = /^(\d{4})[:-](\d{2})[:-](\d{2})[ T](\d{2}):(\d{2}):(\d{2})/.exec(s.trim());
  if (!m) return null;
  const d = new Date(+m[1], +m[2] - 1, +m[3], +m[4], +m[5], +m[6]);
  return Number.isNaN(d.getTime()) ? null : d;
}

const R = 6378137;
/** Area of the lat/lon bounding box in m² (rough, for "how much ground" only). */
export function bboxArea(pts: { lat: number; lon: number }[]): number | null {
  if (pts.length < 3) return null;
  let a = Infinity, b = -Infinity, c = Infinity, d = -Infinity;
  for (const p of pts) { a = Math.min(a, p.lat); b = Math.max(b, p.lat); c = Math.min(c, p.lon); d = Math.max(d, p.lon); }
  const h = ((b - a) * Math.PI / 180) * R;
  const w = ((d - c) * Math.PI / 180) * R * Math.cos(((a + b) / 2) * Math.PI / 180);
  return h * w > 0 ? h * w : null;
}

const rms = (v: number[]) => (v.length ? Math.sqrt(v.reduce((s, x) => s + x * x, 0) / v.length) : null);

export function splitFlights(images: ImageScanItem[], data: ReportData | null): Flight[] {
  const valid = images.filter((i) => !i.error);
  if (!valid.length) return [];
  const timed = valid.map((im) => ({ im, t: parseExifTime(im.datetime) }));
  const anyTime = timed.some((x) => x.t);
  const groups: { im: ImageScanItem; t: Date | null }[][] = [];
  if (!anyTime) groups.push(timed);
  else {
    const sorted = [...timed].sort((x, y) => (x.t?.getTime() ?? 0) - (y.t?.getTime() ?? 0) || x.im.name.localeCompare(y.im.name));
    let cur: typeof sorted = [];
    for (const x of sorted) {
      const last = cur[cur.length - 1];
      if (last && x.t && last.t && x.t.getTime() - last.t.getTime() > FLIGHT_GAP_MS) { groups.push(cur); cur = []; }
      cur.push(x);
    }
    if (cur.length) groups.push(cur);
  }
  const gps = new Map((data?.gps.rows ?? []).map((r) => [r.image_name, r]));
  const hasGps = gps.size > 0;
  return groups.map((g, i) => {
    const photos = g.map((x) => x.im);
    const times = g.map((x) => x.t).filter((t): t is Date => !!t);
    const rows = photos.map((p) => gps.get(p.name)).filter((r): r is NonNullable<typeof r> => !!r);
    const hz = rows.map((r) => r.horizontal_error).filter((v): v is number => v != null);
    const alts = photos.map((p) => p.alt).filter((v): v is number => v != null);
    const ll = photos.filter((p) => p.lat != null && p.lon != null).map((p) => ({ lat: p.lat as number, lon: p.lon as number }));
    const cams = new Map<string, number>();
    photos.forEach((p) => { const c = [p.make, p.camera].filter(Boolean).join(" "); if (c) cams.set(c, (cams.get(c) ?? 0) + 1); });
    return {
      n: i + 1,
      color: FLIGHT_COLORS[i % FLIGHT_COLORS.length],
      photos,
      start: times[0] ?? null,
      end: times[times.length - 1] ?? null,
      solved: hasGps ? rows.length : null,
      gpsRms: rms(hz),
      outliers: hasGps ? rows.filter((r) => r.gps_inlier === false).length : null,
      altitude: alts.length ? alts.reduce((s, v) => s + v, 0) / alts.length : null,
      areaM2: bboxArea(ll),
      camera: [...cams.entries()].sort((a, b) => b[1] - a[1])[0]?.[0] ?? null,
    };
  });
}

/** Nice bin width so that `bins` bars cover 0..max. */
export function niceStep(max: number, bins: number): number {
  const raw = max / bins;
  if (!(raw > 0)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const f = raw / p;
  return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 2.5 ? 2.5 : f <= 5 ? 5 : 10) * p;
}

export function histogram(values: number[], bins = 6): { from: number; to: number; n: number }[] {
  if (!values.length) return [];
  const step = niceStep(Math.max(...values), bins);
  const out = Array.from({ length: bins }, (_, i) => ({ from: i * step, to: (i + 1) * step, n: 0 }));
  for (const v of values) out[Math.min(bins - 1, Math.floor(v / step))].n++;
  return out;
}
