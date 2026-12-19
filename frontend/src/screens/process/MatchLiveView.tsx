// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef, useState } from "react";
import { runAction } from "../../actions/registry";

export type MatchStats = { done: number; total: number; touched: number; images: number; strong: number; weak: number; failed: number };
type Photo = { name: string; lat: number; lon: number };
type Props = {
  projectPath: string;
  datasetName: string;
  photos: Photo[];
  /** true while the matching step runs: the view asks the backend about once a second */
  active: boolean;
  onStats?: (s: MatchStats) => void;
};

const BG = "#0b0f14";
const GREEN = "#5DCAA5";
const AMBER = "#EF9F27";
const RED = "#F09595";
const BLUE = "#378ADD";
const DIM = "#222b36";
const DIM2 = "#1a2230";

const baseName = (n: string) => n.replace(/^.*[\\/]/, "").toLowerCase();

/** Live match graph: every photo is a dot at its flight position, every finished pair a line
 * (green strong, amber weak, red dashed failed), as the matcher reports them. */
export default function MatchLiveView({ projectPath, datasetName, photos, active, onStats }: Props) {
  const host = useRef<HTMLDivElement | null>(null);
  const cv = useRef<HTMLCanvasElement | null>(null);
  const data = useRef({ epoch: 0, cursor: 0, names: [] as string[], cand: [] as number[][], pairs: [] as number[][], total: 0, strong: 0, weak: 0, failed: 0 });
  const unit = useRef<Array<[number, number]>>([]);
  const photosRef = useRef(photos);
  photosRef.current = photos;
  const statsCb = useRef(onStats);
  statsCb.current = onStats;
  const [msg, setMsg] = useState<string | null>("Waiting for matching to start…");
  const [hud, setHud] = useState({ done: 0, total: 0, touched: 0, images: 0 });

  /** photo positions in a 0..1 box, from the photos' GPS (a circle when most have none) */
  const layout = () => {
    const names = data.current.names;
    const gps = new Map<string, Photo>();
    for (const p of photosRef.current) gps.set(baseName(p.name), p);
    const have = names.filter((n) => gps.has(baseName(n))).length;
    const out: Array<[number, number]> = [];
    if (names.length && have >= names.length * 0.7) {
      const lat0 = photosRef.current.reduce((a, p) => a + p.lat, 0) / Math.max(1, photosRef.current.length);
      const k = Math.cos((lat0 * Math.PI) / 180);
      const raw = names.map((n) => {
        const p = gps.get(baseName(n));
        return p ? ([p.lon * k, -p.lat] as [number, number]) : null;
      });
      const ok = raw.filter((r): r is [number, number] => !!r);
      const x0 = Math.min(...ok.map((r) => r[0])), x1 = Math.max(...ok.map((r) => r[0]));
      const y0 = Math.min(...ok.map((r) => r[1])), y1 = Math.max(...ok.map((r) => r[1]));
      const span = Math.max(x1 - x0, y1 - y0, 1e-9);
      const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
      names.forEach((_, i) => {
        const r = raw[i];
        out.push(r ? [0.5 + (r[0] - cx) / span, 0.5 + (r[1] - cy) / span] : [0.5, 0.5]);
      });
    } else {
      names.forEach((_, i) => {
        const a = (i / Math.max(1, names.length)) * Math.PI * 2;
        out.push([0.5 + 0.5 * Math.cos(a), 0.5 + 0.5 * Math.sin(a)]);
      });
    }
    unit.current = out;
  };

  const paint = () => {
    const c = cv.current, h = host.current;
    if (!c || !h) return;
    const w = Math.max(1, h.clientWidth), ht = Math.max(1, h.clientHeight);
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(ht * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(ht * dpr);
    }
    const g = c.getContext("2d");
    if (!g) return;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.fillStyle = BG;
    g.fillRect(0, 0, w, ht);
    const d = data.current, u = unit.current;
    if (!d.names.length || u.length !== d.names.length) return;
    const padX = 70, padT = 90, padB = 80;
    const side = Math.max(60, Math.min(w - padX * 2, ht - padT - padB));
    const ox = (w - side) / 2, oy = padT + (ht - padT - padB - side) / 2;
    const P = (i: number): [number, number] => [ox + u[i][0] * side, oy + u[i][1] * side];

    const segs = (list: number[][], pick?: (p: number[]) => boolean) => {
      g.beginPath();
      for (const p of list) {
        if (pick && !pick(p)) continue;
        const a = P(p[0]), b = P(p[1]);
        g.moveTo(a[0], a[1]);
        g.lineTo(b[0], b[1]);
      }
    };
    if (d.cand.length) {                       // pairs still to be matched
      g.setLineDash([2, 4]); g.strokeStyle = DIM; g.lineWidth = 0.6;
      segs(d.cand); g.stroke();
    }
    const stroke = (color: string, width: number, alpha: number, dash: number[], pick: (p: number[]) => boolean) => {
      g.setLineDash(dash); g.strokeStyle = color; g.lineWidth = width; g.globalAlpha = alpha;
      segs(d.pairs, pick); g.stroke(); g.globalAlpha = 1;
    };
    const kind = (p: number[]) => (p[2] === 0 ? "failed" : p[3] > 0 && p[2] / p[3] >= 0.9 ? "strong" : "weak");
    stroke(GREEN, 0.8, 0.7, [], (p) => kind(p) === "strong");
    stroke(AMBER, 1.1, 0.95, [], (p) => kind(p) === "weak");
    stroke(RED, 1.1, 0.95, [4, 4], (p) => kind(p) === "failed");
    g.setLineDash([]);

    const touched = new Set<number>();
    for (const p of d.pairs) { touched.add(p[0]); touched.add(p[1]); }
    for (let i = 0; i < d.names.length; i++) {
      const [x, y] = P(i);
      g.beginPath();
      g.arc(x, y, touched.has(i) ? 4.5 : 3, 0, Math.PI * 2);
      g.fillStyle = touched.has(i) ? BLUE : DIM2;
      g.fill();
    }
    const last = d.pairs[d.pairs.length - 1];
    if (last) {
      for (const i of [last[0], last[1]]) {
        const [x, y] = P(i);
        g.beginPath(); g.arc(x, y, 11, 0, Math.PI * 2); g.fillStyle = "rgba(255,255,255,0.18)"; g.fill();
        g.beginPath(); g.arc(x, y, 5.5, 0, Math.PI * 2); g.fillStyle = "#fff"; g.fill();
        g.lineWidth = 1.5; g.strokeStyle = BLUE; g.stroke();
      }
    }
  };

  const publish = () => {
    const d = data.current;
    const touched = new Set<number>();
    for (const p of d.pairs) { touched.add(p[0]); touched.add(p[1]); }
    const s: MatchStats = { done: d.pairs.length, total: d.total, touched: touched.size, images: d.names.length, strong: d.strong, weak: d.weak, failed: d.failed };
    setHud({ done: s.done, total: s.total, touched: s.touched, images: s.images });
    statsCb.current?.(s);
  };

  // Ask the backend: once now, then every second while matching is active.
  useEffect(() => {
    if (!projectPath || !datasetName) return;
    let alive = true;
    let busy = false;
    const pull = async () => {
      if (busy) return;
      busy = true;
      try {
        const r = await runAction("matching_live", { project_path: projectPath, dataset_name: datasetName, cursor: data.current.cursor, epoch: data.current.epoch });
        if (!alive) return;
        if (!r.available) {
          setMsg(r.busy ? "Reading matching progress…" : "Waiting for matching to start…");
          return;
        }
        const d = data.current;
        if (r.images) {                                   // new epoch: start over
          d.epoch = r.epoch; d.names = r.images; d.cand = r.candidates ?? []; d.pairs = [];
          layout();
        }
        if (r.pairs.length) d.pairs = d.pairs.concat(r.pairs);
        d.cursor = r.cursor; d.total = r.total_pairs; d.strong = r.strong; d.weak = r.weak; d.failed = r.failed;
        setMsg(d.names.length ? null : "Waiting for matching to start…");
        publish();
        paint();
      } catch {
        /* keep the last picture; the next poll tries again */
      } finally {
        busy = false;
      }
    };
    pull();
    const id = active ? window.setInterval(pull, 1000) : 0;
    return () => {
      alive = false;
      if (id) window.clearInterval(id);
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [projectPath, datasetName, active]);

  // GPS positions can arrive after the first poll.
  useEffect(() => {
    if (data.current.names.length) { layout(); paint(); }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [photos]);

  useEffect(() => {
    const h = host.current;
    if (!h) return;
    const ro = new ResizeObserver(() => paint());
    ro.observe(h);
    paint();
    return () => ro.disconnect();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  const frac = hud.total > 0 ? Math.min(1, hud.done / hud.total) : 0;
  return (
    <div ref={host} className="p3-pr-match">
      <canvas ref={cv} />
      {msg ? <div className="wait">{msg}</div> : (
        <div className="hud">
          <div><b>{hud.done.toLocaleString()}</b> / {hud.total.toLocaleString()} pairs checked<span>{hud.touched.toLocaleString()} / {hud.images.toLocaleString()} photos touched</span></div>
          <i><u style={{ width: `${(frac * 100).toFixed(1)}%` }} /></i>
        </div>
      )}
    </div>
  );
}
