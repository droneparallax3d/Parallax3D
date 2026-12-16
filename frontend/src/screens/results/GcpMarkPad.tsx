// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef, useState } from "react";
import { Contrast, Expand, Minus, Plus, RotateCcw } from "lucide-react";

const WIN = 1600; // source pixels covered by the downloaded crop (wide, so you can see where you are)
const OUT = 1600;
const Z0 = 5; // starts about 320 source pixels wide
const ZMIN = 0.6;
const ZMAX = 40;
// Zoomed in, a fresh crop of just the area on screen is fetched from the full photo (the wide view above is
// scaled down to fit the download), so every real pixel shows sharp instead of a blurred stretch.
const DETAIL_FROM = 1.4; // zoom at which the sharp crop starts
const DETAIL_OUT = 1200; // the backend's largest crop
// Image looks: plain, then stronger contrast for washed-out / bright targets, then darker for white boards.
const LOOKS = ["none", "contrast(1.7) saturate(1.2)", "brightness(0.7) contrast(2.2)"] as const;
const LOOK_NAMES = ["Normal", "More contrast", "Darker"];

type Props = {
  src: (cx: number, cy: number, win: number, out: number) => string;
  /** where the photo was first shown: the crop is centred here and stays put while you mark */
  cx: number;
  cy: number;
  mark: { x: number; y: number } | null;
  name: string;
  hint: string;
  ok: boolean;
  onMark: (x: number, y: number) => void;
  /** small panel view only: opens the big marking window */
  onExpand?: () => void;
};

/** One photo around the target. Scroll or +/- to zoom, drag to move, click to place the mark. */
export default function GcpMarkPad({ src, cx, cy, mark, name, hint, ok, onMark, onExpand }: Props) {
  const pad = useRef<HTMLDivElement>(null);
  const [z, setZ] = useState(Z0);
  const [pan, setPan] = useState({ x: 0, y: 0 });
  const [padW, setPadW] = useState(0);
  const [look, setLook] = useState(0);
  // sharp crop of the visible area: source window (centre + width) and whether it has loaded
  const [detail, setDetail] = useState<{ x: number; y: number; w: number; ready: boolean } | null>(null);
  const drag = useRef<{ sx: number; sy: number; px: number; py: number; moved: boolean } | null>(null);
  const st = useRef({ z, pan });
  st.current = { z, pan };

  // A new photo starts zoomed on the suggested spot.
  useEffect(() => { setZ(Z0); setPan({ x: 0, y: 0 }); setDetail(null); }, [name]);

  useEffect(() => {
    const el = pad.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setPadW(el.getBoundingClientRect().width));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  // After zoom / pan settles, fetch the visible area at full detail.
  useEffect(() => {
    if (z < DETAIL_FROM || !padW) return;
    const t = window.setTimeout(() => {
      const S = padW * z; // on-screen width of the whole WIN window
      const sx = cx - WIN / 2 + (0.5 - pan.x / S) * WIN; // source point at the pad centre
      const sy = cy - WIN / 2 + (0.5 - pan.y / S) * WIN;
      const vis = WIN / z; // source pixels across the pad
      // a little wider than the view, in steps so small pans reuse the same crop
      const w = Math.max(8, Math.min(WIN, Math.pow(2, Math.ceil(Math.log2(vis * 1.5)))));
      const q = w / 8;
      const x = Math.round(sx / q) * q;
      const y = Math.round(sy / q) * q;
      setDetail((d) => (d && d.x === x && d.y === y && d.w === w ? d : { x, y, w, ready: false }));
    }, 160);
    return () => window.clearTimeout(t);
  }, [z, pan, padW, cx, cy]);

  function zoomTo(nz: number, ax?: number, ay?: number) {
    const el = pad.current;
    if (!el) return;
    const r = el.getBoundingClientRect();
    const { z: z0, pan: p0 } = st.current;
    const k = Math.min(ZMAX, Math.max(ZMIN, nz));
    // keep the point under the cursor (or the centre) where it is
    const ox = (ax ?? r.width / 2) - r.width / 2;
    const oy = (ay ?? r.height / 2) - r.height / 2;
    const f = k / z0;
    setZ(k);
    setPan({ x: ox - (ox - p0.x) * f, y: oy - (oy - p0.y) * f });
  }

  useEffect(() => {
    const el = pad.current;
    if (!el) return;
    const w = (e: WheelEvent) => {
      e.preventDefault();
      const r = el.getBoundingClientRect();
      zoomTo(st.current.z * (e.deltaY < 0 ? 1.3 : 1 / 1.3), e.clientX - r.left, e.clientY - r.top);
    };
    el.addEventListener("wheel", w, { passive: false });
    return () => el.removeEventListener("wheel", w);
  });

  function down(e: React.PointerEvent) {
    (e.currentTarget as HTMLElement).setPointerCapture(e.pointerId);
    drag.current = { sx: e.clientX, sy: e.clientY, px: pan.x, py: pan.y, moved: false };
  }
  function move(e: React.PointerEvent) {
    const d = drag.current;
    if (!d) return;
    const dx = e.clientX - d.sx, dy = e.clientY - d.sy;
    if (!d.moved && Math.hypot(dx, dy) < 5) return;
    d.moved = true;
    setPan({ x: d.px + dx, y: d.py + dy });
  }
  function up(e: React.PointerEvent) {
    const d = drag.current;
    drag.current = null;
    const el = pad.current;
    if (!d || d.moved || !el) return;
    const r = el.getBoundingClientRect();
    const S = r.width * z;
    const fx = (e.clientX - r.left - (r.width / 2 + pan.x - S / 2)) / S;
    const fy = (e.clientY - r.top - (r.height / 2 + pan.y - S / 2)) / S;
    if (fx < 0 || fx > 1 || fy < 0 || fy > 1) return;
    onMark(Math.round((cx - WIN / 2 + fx * WIN) * 100) / 100, Math.round((cy - WIN / 2 + fy * WIN) * 100) / 100);
  }

  // where things sit on screen: offset from the pad centre, in pad-widths (cqw) and px
  const at = (fx: number, fy: number) => ({
    left: `calc(50% + ${pan.x}px + ${(fx - 0.5) * z * 100}cqw)`,
    top: `calc(50% + ${pan.y}px + ${(fy - 0.5) * z * 100}cqw)`,
  });
  const mk = mark ? at((mark.x - (cx - WIN / 2)) / WIN, (mark.y - (cy - WIN / 2)) / WIN) : null;
  const showDetail = detail && z >= DETAIL_FROM;
  const dPos = detail ? at((detail.x - (cx - WIN / 2)) / WIN, (detail.y - (cy - WIN / 2)) / WIN) : null;
  const filter = LOOKS[look];

  return (
    <div className="big">
      <div className="pad" ref={pad} onPointerDown={down} onPointerMove={move} onPointerUp={up} role="img" aria-label={`Photo ${name}. Click the target centre to place the mark. Drag to move, scroll to zoom.`}>
        <img src={src(cx, cy, WIN, OUT)} alt="" draggable={false} style={{ width: `${z * 100}cqw`, left: `calc(50% + ${pan.x}px)`, top: `calc(50% + ${pan.y}px)`, filter }} />
        {showDetail && dPos ? (
          <img
            key={`${detail.x}|${detail.y}|${detail.w}`}
            className={`dt${detail.ready ? " on" : ""}${DETAIL_OUT / detail.w >= 10 ? " px" : ""}`}
            src={src(detail.x, detail.y, detail.w, DETAIL_OUT)}
            alt=""
            draggable={false}
            onLoad={() => setDetail((d) => (d ? { ...d, ready: true } : d))}
            style={{ ...dPos, width: `${z * 100 * (detail.w / WIN)}cqw`, filter }}
          />
        ) : null}
        {!mark ? <i className="rg" style={at(0.5, 0.5)} /> : null}
        {mk ? <i className="cr" style={mk} /> : null}
      </div>
      <em className="nm">{name}</em>
      <span className={`hn${ok ? " ok" : ""}`}>{hint}</span>
      <span className="zm">
        <button type="button" aria-label="Zoom out" disabled={z <= ZMIN} onClick={() => zoomTo(z / 1.6)}><Minus size={14} /></button>
        <button type="button" aria-label="Zoom in" disabled={z >= ZMAX} onClick={() => zoomTo(z * 1.6)}><Plus size={14} /></button>
        <button type="button" className={look ? "on" : ""} aria-label={`Image look: ${LOOK_NAMES[look]}`} title={`Image look: ${LOOK_NAMES[look]} (click to change)`} onClick={() => setLook((v) => (v + 1) % LOOKS.length)}><Contrast size={13} /></button>
        <button type="button" aria-label="Reset view" title="Reset view" onClick={() => { setZ(Z0); setPan({ x: 0, y: 0 }); }}><RotateCcw size={13} /></button>
        {onExpand ? <button type="button" aria-label="Enlarge" title="Enlarge to mark" onClick={onExpand}><Expand size={13} /></button> : null}
      </span>
    </div>
  );
}
