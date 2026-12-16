// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useRef, useState } from "react";
import type { VolumeBase, VolumeMeasureResult } from "../../actions/types";
import "./volume.css";
import { Crosshair, Hand, Maximize, Minus, Mountain, Pentagon, Plus, Ruler, X } from "lucide-react";

export type Bounds = { left: number; right: number; top: number; bottom: number };
export type Tool = "pan" | "distance" | "area" | "pick" | "volume";
type Pt = { x: number; y: number }; // image (preview) pixels

type Props = {
  url: string;
  bounds: Bounds | null;
  /** Lines to draw over the image, in the same map coordinates as `bounds`. */
  lines?: number[][][] | null;
  /** Elevation at a map point (DSM/DTM). Return null when there is no value there. */
  sampleZ?: ((x: number, y: number) => Promise<number | null>) | null;
  legend?: { title: string; min: number; max: number } | null;
  /** Cut / fill inside a polygon (map coordinates) on this view's elevation raster. */
  measureVolume?: ((polygon: number[][], base: VolumeBase, baseZ: number | null) => Promise<VolumeMeasureResult>) | null;
};

const fmtM = (m: number) => (m >= 1000 ? `${(m / 1000).toFixed(2)} km` : `${m.toFixed(m < 10 ? 2 : 1)} m`);
const fmtA = (a: number) => (a >= 1e5 ? `${(a / 1e6).toFixed(3)} km²` : `${a.toFixed(a < 100 ? 1 : 0)} m²`);
const fmtV = (v: number) => `${Math.abs(v) >= 1e5 ? v.toLocaleString(undefined, { maximumFractionDigits: 0 }) : v.toLocaleString(undefined, { maximumFractionDigits: v < 100 && v > -100 ? 2 : 1 })} m³`;
const BASES: [VolumeBase, string][] = [["triangulated", "Triangulated"], ["lowest", "Lowest point"], ["average", "Average height"], ["custom", "Custom height"]];
const fmtXY = (v: number) => v.toLocaleString(undefined, { minimumFractionDigits: 2, maximumFractionDigits: 2 });

/** Pan / zoom viewer for a georeferenced preview image, with distance, area and point-pick tools. */
export default function RasterViewer({ url, bounds, lines, sampleZ, legend, measureVolume }: Props) {
  const hostRef = useRef<HTMLDivElement | null>(null);
  // `u` is the image address this size belongs to: a size from the previous image must never be used to fit the new one.
  const [nat, setNat] = useState<{ w: number; h: number; u: string } | null>(null);
  const touched = useRef(false);
  const [view, setView] = useState({ s: 1, tx: 0, ty: 0 });
  const [tool, setTool] = useState<Tool>("pan");
  const [pts, setPts] = useState<Pt[]>([]);
  const [closed, setClosed] = useState(false);
  const [hover, setHover] = useState<{ x: number; y: number } | null>(null);
  const [pick, setPick] = useState<{ p: Pt; x: number; y: number; z: number | null | undefined } | null>(null);
  const drag = useRef<{ x: number; y: number; tx: number; ty: number; moved: boolean } | null>(null);
  const [hostSize, setHostSize] = useState({ w: 1, h: 1 });
  const [vBase, setVBase] = useState<VolumeBase>("triangulated");
  const [vZ, setVZ] = useState("");
  const [vol, setVol] = useState<{ busy: boolean; res: VolumeMeasureResult | null; err: string | null }>({ busy: false, res: null, err: null });

  const imgRef = useRef<HTMLImageElement | null>(null);
  useEffect(() => {
    // An image already in the browser cache can finish loading before this runs: keep its size then.
    const im = imgRef.current;
    touched.current = false;
    setNat(im && im.complete && im.naturalWidth && im.currentSrc.endsWith(url) ? { w: im.naturalWidth, h: im.naturalHeight, u: url } : null);
    setPts([]);
    setPick(null);
    setClosed(false);
    setVol({ busy: false, res: null, err: null });
  }, [url]);

  useEffect(() => {
    const el = hostRef.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setHostSize({ w: el.offsetWidth, h: el.offsetHeight }));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const fit = useCallback(() => {
    if (!nat) return;
    const s = Math.min(hostSize.w / nat.w, hostSize.h / nat.h) * 0.94;
    setView({ s, tx: (hostSize.w - nat.w * s) / 2, ty: (hostSize.h - nat.h * s) / 2 });
  }, [nat, hostSize]);

  // Fit when the image (and only that image's size) and the panel size are known. Keep refitting while the panel
  // settles or is resized, until the user pans or zooms by hand.
  useEffect(() => {
    if (!nat || nat.u !== url || hostSize.w <= 10 || hostSize.h <= 10) return;
    if (!touched.current) fit();
  }, [nat, url, hostSize, fit]);

  // screen -> host CSS pixels (the app is drawn with CSS zoom, so scale by the measured ratio)
  const local = (e: { clientX: number; clientY: number }) => {
    const el = hostRef.current;
    if (!el) return { x: 0, y: 0 };
    const r = el.getBoundingClientRect();
    const k = r.width / (el.offsetWidth || 1) || 1;
    return { x: (e.clientX - r.left) / k, y: (e.clientY - r.top) / k };
  };
  const toImg = (l: Pt): Pt => ({ x: (l.x - view.tx) / view.s, y: (l.y - view.ty) / view.s });
  const toWorld = (p: Pt) => {
    if (!bounds || !nat) return null;
    return { x: bounds.left + (p.x / nat.w) * (bounds.right - bounds.left), y: bounds.top - (p.y / nat.h) * (bounds.top - bounds.bottom) };
  };
  const toImgFromWorld = (x: number, y: number): Pt | null => {
    if (!bounds || !nat) return null;
    return { x: ((x - bounds.left) / (bounds.right - bounds.left)) * nat.w, y: ((bounds.top - y) / (bounds.top - bounds.bottom)) * nat.h };
  };

  function zoomAt(l: Pt, factor: number) {
    touched.current = true;
    setView((v) => {
      const s = Math.min(40, Math.max(0.05, v.s * factor));
      const f = s / v.s;
      return { s, tx: l.x - (l.x - v.tx) * f, ty: l.y - (l.y - v.ty) * f };
    });
  }

  function onWheel(e: React.WheelEvent) {
    zoomAt(local(e), e.deltaY < 0 ? 1.18 : 1 / 1.18);
  }
  function onDown(e: React.PointerEvent) {
    const l = local(e);
    drag.current = { x: l.x, y: l.y, tx: view.tx, ty: view.ty, moved: false };
    (e.currentTarget as HTMLElement).setPointerCapture(e.pointerId);
  }
  function onMove(e: React.PointerEvent) {
    const l = local(e);
    const w = toWorld(toImg(l));
    setHover(w);
    const d = drag.current;
    if (!d) return;
    if (Math.hypot(l.x - d.x, l.y - d.y) > 4) d.moved = true;
    if (d.moved && (tool === "pan" || e.buttons === 4 || e.shiftKey)) { touched.current = true; } if (d.moved && (tool === "pan" || e.buttons === 4 || e.shiftKey)) setView((v) => ({ ...v, tx: d.tx + (l.x - d.x), ty: d.ty + (l.y - d.y) }));
  }
  async function onUp(e: React.PointerEvent) {
    const d = drag.current;
    drag.current = null;
    if (!d || d.moved || tool === "pan") return;
    const p = toImg(local(e));
    if (tool === "distance" || tool === "area" || tool === "volume") {
      if (closed) {
        setPts([p]);
        setClosed(false);
      } else setPts((a) => [...a, p]);
      if (tool === "volume") setVol({ busy: false, res: null, err: null });
    } else if (tool === "pick") {
      const w = toWorld(p);
      if (!w) return;
      setPick({ p, x: w.x, y: w.y, z: sampleZ ? undefined : null });
      if (sampleZ) {
        const z = await sampleZ(w.x, w.y).catch(() => null);
        setPick((cur) => (cur && cur.x === w.x && cur.y === w.y ? { ...cur, z } : cur));
      }
    }
  }

  useEffect(() => {
    const k = (e: KeyboardEvent) => {
      if (e.key === "Escape") {
        setPts([]);
        setPick(null);
        setClosed(false);
        setVol({ busy: false, res: null, err: null });
      } else if (e.key === "Enter") setClosed(true);
    };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  }, []);

  const worldPts = pts.map(toWorld).filter((v): v is { x: number; y: number } => !!v);
  let length = 0;
  for (let i = 1; i < worldPts.length; i++) length += Math.hypot(worldPts[i].x - worldPts[i - 1].x, worldPts[i].y - worldPts[i - 1].y);
  let area = 0;
  if (worldPts.length >= 3) {
    for (let i = 0; i < worldPts.length; i++) {
      const a = worldPts[i];
      const b = worldPts[(i + 1) % worldPts.length];
      area += a.x * b.y - b.x * a.y;
    }
    area = Math.abs(area) / 2;
  }

  // scale bar
  const mPerPx = bounds && nat ? (bounds.right - bounds.left) / nat.w / view.s : null;
  let bar: { px: number; label: string } | null = null;
  if (mPerPx && mPerPx > 0) {
    const target = mPerPx * 100;
    const pow = Math.pow(10, Math.floor(Math.log10(target)));
    const nice = [1, 2, 5, 10].map((k) => k * pow).find((v) => v >= target * 0.6) ?? pow;
    bar = { px: nice / mPerPx, label: fmtM(nice) };
  }

  const lineSw = 2 / view.s;
  const canVolume = !!measureVolume && !!bounds;
  async function computeVolume() {
    if (!measureVolume || worldPts.length < 3) return;
    const z = vBase === "custom" ? Number(vZ.trim().replace(",", ".")) : null;
    if (vBase === "custom" && (vZ.trim() === "" || !Number.isFinite(z))) {
      setVol({ busy: false, res: null, err: "Enter the base height in metres." });
      return;
    }
    setClosed(true);
    setVol({ busy: true, res: null, err: null });
    try {
      const res = await measureVolume(worldPts.map((w) => [w.x, w.y]), vBase, z);
      setVol({ busy: false, res, err: null });
    } catch (e) {
      setVol({ busy: false, res: null, err: e instanceof Error ? e.message : "Volume could not be measured" });
    }
  }
  const tools: { id: Tool; icon: typeof Hand; label: string }[] = [
    { id: "pan", icon: Hand, label: "Move" },
    { id: "distance", icon: Ruler, label: "Measure distance" },
    { id: "area", icon: Pentagon, label: "Measure area" },
    { id: "pick", icon: Crosshair, label: sampleZ ? "Pick a point (shows height)" : "Pick a point" },
  ];

  return (
    <div className={`p3-rv tool-${tool}`} ref={hostRef} onWheel={onWheel} onPointerDown={onDown} onPointerMove={onMove} onPointerUp={onUp} onPointerLeave={() => setHover(null)} onDoubleClick={() => (tool === "distance" || tool === "area" || tool === "volume") && setClosed(true)}>
      <div className="p3-rv-img" style={{ width: nat?.w ?? 0, height: nat?.h ?? 0, transform: `translate(${view.tx}px, ${view.ty}px) scale(${view.s})` }}>
        <img ref={imgRef} src={url} alt="" draggable={false} onLoad={(e) => setNat({ w: e.currentTarget.naturalWidth, h: e.currentTarget.naturalHeight, u: url })} />
        {nat ? (
          <svg viewBox={`0 0 ${nat.w} ${nat.h}`} width={nat.w} height={nat.h}>
            {lines?.map((ln, i) => {
              const d = ln.map((c, j) => {
                const p = toImgFromWorld(c[0], c[1]);
                return p ? `${j ? "L" : "M"}${p.x.toFixed(1)},${p.y.toFixed(1)}` : "";
              }).join("");
              return <path key={i} d={d} fill="none" stroke="#7a4a12" strokeOpacity={0.85} strokeWidth={1.2 / view.s} />;
            })}
            {pts.length ? (
              tool === "area" || tool === "volume" || (closed && pts.length >= 3 && tool !== "distance") ? (
                <polygon points={pts.map((p) => `${p.x},${p.y}`).join(" ")} fill="rgba(10,100,232,.18)" stroke="#0a64e8" strokeWidth={lineSw} />
              ) : (
                <polyline points={pts.map((p) => `${p.x},${p.y}`).join(" ")} fill="none" stroke="#0a64e8" strokeWidth={lineSw} />
              )
            ) : null}
            {pts.map((p, i) => <circle key={i} cx={p.x} cy={p.y} r={4 / view.s} fill="#fff" stroke="#0a64e8" strokeWidth={lineSw} />)}
            {pick ? <circle cx={pick.p.x} cy={pick.p.y} r={6 / view.s} fill="#e5484d" stroke="#fff" strokeWidth={lineSw} /> : null}
          </svg>
        ) : null}
      </div>

      <div className="p3-rv-tools" onPointerDown={(e) => e.stopPropagation()} onPointerUp={(e) => e.stopPropagation()} onDoubleClick={(e) => e.stopPropagation()}>
        {tools.map((t) => (
          <button key={t.id} type="button" className={tool === t.id ? "on" : ""} title={t.label} aria-label={t.label} aria-pressed={tool === t.id} disabled={t.id !== "pan" && !bounds}
            onClick={() => { setTool(t.id); setPts([]); setClosed(false); if (t.id !== "pick") setPick(null); }}>
            <t.icon size={18} />
          </button>
        ))}
        <button type="button" className={tool === "volume" ? "on" : ""} disabled={!canVolume} aria-pressed={tool === "volume"}
          title={canVolume ? "Measure volume (cut / fill)" : "Volume needs the DSM or DTM"} aria-label="Measure volume"
          onClick={() => { setTool("volume"); setPts([]); setClosed(false); setPick(null); setVol({ busy: false, res: null, err: null }); }}>
          <Mountain size={18} />
        </button>
        <hr />
        <button type="button" title="Fit to view" aria-label="Fit to view" onClick={() => { touched.current = false; fit(); }}><Maximize size={18} /></button>
      </div>

      <div className="p3-rv-zoom" onPointerDown={(e) => e.stopPropagation()} onPointerUp={(e) => e.stopPropagation()}>
        <button type="button" aria-label="Zoom in" onClick={() => zoomAt({ x: hostSize.w / 2, y: hostSize.h / 2 }, 1.4)}><Plus size={17} /></button>
        <button type="button" aria-label="Zoom out" onClick={() => zoomAt({ x: hostSize.w / 2, y: hostSize.h / 2 }, 1 / 1.4)}><Minus size={17} /></button>
      </div>

      {bar ? <div className="p3-rv-bar"><i style={{ width: bar.px }} />{bar.label}</div> : null}
      {hover ? <div className="p3-rv-cur">E {fmtXY(hover.x)} · N {fmtXY(hover.y)}</div> : null}
      {legend ? (
        <div className="p3-rv-leg"><span>{legend.title}</span><div className="ramp" /><div className="rr"><span>{legend.min.toFixed(1)}</span><span>{((legend.min + legend.max) / 2).toFixed(1)}</span><span>{legend.max.toFixed(1)}</span></div></div>
      ) : null}

      {tool === "volume" ? (
        <div className="p3-rv-vol" onPointerDown={(e) => e.stopPropagation()} onPointerUp={(e) => e.stopPropagation()} onDoubleClick={(e) => e.stopPropagation()} onWheel={(e) => e.stopPropagation()}>
          <div className="vh"><Mountain size={15} /><b>Volume</b>
            {pts.length ? <button type="button" className="x" aria-label="Clear" onClick={() => { setPts([]); setClosed(false); setVol({ busy: false, res: null, err: null }); }}><X size={14} /></button> : null}
          </div>
          {pts.length < 3 ? <p className="vt">Click around the stockpile or pit · at least 3 points · Esc clears</p> : <p className="vt">{pts.length} points · area {fmtA(area)}</p>}
          <label className="vr"><span>Base</span>
            <select value={vBase} onChange={(e) => { setVBase(e.target.value as VolumeBase); setVol({ busy: false, res: null, err: null }); }}>
              {BASES.map(([v, l]) => <option key={v} value={v}>{l}</option>)}
            </select>
          </label>
          {vBase === "custom" ? (
            <label className="vr"><span>Height</span><span className="vin"><input value={vZ} onChange={(e) => setVZ(e.target.value)} inputMode="decimal" placeholder="e.g. 245.30" spellCheck={false} /><em>m</em></span></label>
          ) : null}
          <button type="button" className="go" disabled={worldPts.length < 3 || vol.busy} onClick={() => void computeVolume()}>{vol.busy ? "Measuring…" : vol.res ? "Measure again" : "Compute volume"}</button>
          {vol.err ? <p className="ve">{vol.err}</p> : null}
          {vol.res ? (
            <div className="vres">
              <div><span>Cut</span><b className="cut">{fmtV(vol.res.cut_m3)}</b></div>
              <div><span>Fill</span><b className="fill">{fmtV(vol.res.fill_m3)}</b></div>
              <div><span>Net (cut − fill)</span><b>{fmtV(vol.res.net_m3)}</b></div>
              <div><span>Area</span><b>{fmtA(vol.res.area_m2)}</b></div>
              {vol.res.base_elevation != null ? <div><span>Base height</span><b>{vol.res.base_elevation.toFixed(2)} m</b></div> : null}
              <div><span>Data coverage</span><b className={vol.res.coverage_percent < 95 ? "warn" : ""}>{vol.res.coverage_percent.toFixed(1)}%</b></div>
              <div><span>Grid</span><b>{(vol.res.cell_size_m * 100).toFixed(1)} cm · {vol.res.source}</b></div>
              {vol.res.note ? <p className="vt">{vol.res.note}</p> : null}
              {vol.res.coverage_percent < 95 ? <p className="vt">Some cells inside have no elevation; they are left out.</p> : null}
            </div>
          ) : null}
        </div>
      ) : null}

      {(tool === "distance" && pts.length >= 2) || (tool === "area" && pts.length >= 3) || (tool === "pick" && pick) ? (
        <div className="p3-rv-meas" onPointerDown={(e) => e.stopPropagation()} onPointerUp={(e) => e.stopPropagation()}>
          {tool === "distance" ? <><Ruler size={15} />Distance <b>{fmtM(length)}</b></> : null}
          {tool === "area" ? <><Pentagon size={15} />Area <b>{fmtA(area)}</b><span>· perimeter {fmtM(length + (worldPts.length >= 3 ? Math.hypot(worldPts[0].x - worldPts[worldPts.length - 1].x, worldPts[0].y - worldPts[worldPts.length - 1].y) : 0))}</span></> : null}
          {tool === "pick" && pick ? <><Crosshair size={15} />E <b>{fmtXY(pick.x)}</b> N <b>{fmtXY(pick.y)}</b>{sampleZ ? <> Z <b>{pick.z === undefined ? "…" : pick.z === null ? "no data" : `${pick.z.toFixed(2)} m`}</b></> : null}</> : null}
          <button type="button" aria-label="Clear" onClick={() => { setPts([]); setPick(null); setClosed(false); }}><X size={14} /></button>
        </div>
      ) : tool === "distance" || tool === "area" ? (
        <div className="p3-rv-meas hint">Click to add points{tool === "area" ? " · at least 3" : ""} · Esc clears</div>
      ) : null}
    </div>
  );
}
