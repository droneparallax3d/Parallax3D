// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** GPS-PPK -> Kinematic, Static, Stop & Go and Convert to RINEX, in the new page design.
 *
 *   Kinematic         rover + base (+ navigation)         -> .pos / _events.pos      (/api/gnss/kinematic)
 *   Static            point to solve + CORS (+ navigation) -> best coordinate + report (/api/gnss/static/start, job)
 *   Stop & Go         rover + base + survey-point CSV      -> <name>_corrected.csv    (/api/gnss/stopgo)
 *   Convert to RINEX  UBX / RTCM3 log                      -> observation + navigation (/api/gnss/convert)
 *
 * The files are read first with /api/gnss/static/prepare (what they are, the navigation files
 * found beside them, a UBX rover converted, the base header position). Each mode remembers its
 * own files in this browser. */

import { useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import { AlertTriangle, Check, FileText, Folder, MapPin, Mountain, Plus, Radio, Route, Spline, X } from "lucide-react";
import { RinexIco } from "../../shared/icons";
import { browseGnssFileNative, browseGnssFilesNative } from "../../shared/api/client";
import {
  gnssConvert,
  gnssKinematic,
  gnssStaticCancel,
  gnssStaticJob,
  gnssStaticPrepare,
  gnssStaticStart,
  gnssStopGo,
  gnssTrajectory,
  type GnssConvertResult,
  type GnssKinematicResult,
  type GnssStaticJob,
  type GnssStaticPrepare,
  type GnssStaticResult,
  type GnssStopGoResult,
} from "../../gnss/api";
import { fileName, fmtDur, parentDir, pct, reveal, type TrackPoint } from "./api";
import TrackMap, { type MapDot, type MapStyle } from "./TrackMap";
import { addHistory } from "./history";
import "./modes.css";

export type GnssMode = "kinematic" | "static" | "stopgo" | "convert";

type Props = {
  mode: GnssMode;
  mapStyle: MapStyle;
  mapTools: ReactNode;
  onNotice: (text: string, bad?: boolean) => void;
  onOutputDir: (dir: string | null) => void;
};

export default function ModePanel(props: Props) {
  if (props.mode === "kinematic") return <KinematicPanel key="k" {...props} />;
  if (props.mode === "static") return <StaticPanel key="s" {...props} />;
  if (props.mode === "stopgo") return <StopGoPanel key="g" {...props} />;
  return <ConvertPanel key="c" {...props} />;
}

// ------------------------------------------------------------------ helpers

const num = (v: string) => (v.trim() === "" ? NaN : Number(v.trim().replace(",", ".")));
const f = (v: number | null | undefined, d: number) => (v == null || !isFinite(v) ? "" : v.toFixed(d));
const errText = (e: unknown, fallback: string) => {
  const m = e instanceof Error ? e.message : String(e || "");
  if (m.toLowerCase().includes("failed to fetch")) return "Backend is not running. Restart Parallax3D, then try again.";
  return m || fallback;
};
const noPicker = () => !window.pywebview?.api;

/** useState remembered in this browser (files and inputs of a mode). */
function useStored<T extends object>(key: string, initial: T): [T, (fn: (s: T) => T) => void] {
  const [value, setValue] = useState<T>(() => {
    try {
      const raw = localStorage.getItem(key);
      return raw ? { ...initial, ...(JSON.parse(raw) as Partial<T>) } : initial;
    } catch {
      return initial;
    }
  });
  useEffect(() => {
    try {
      localStorage.setItem(key, JSON.stringify(value));
    } catch {
      /* optional */
    }
  }, [key, value]);
  return [value, (fn) => setValue((s) => fn(s))];
}

function useAlive() {
  const alive = useRef(true);
  useEffect(() => {
    alive.current = true;
    return () => {
      alive.current = false;
    };
  }, []);
  return alive;
}

/** Seconds since `on` became true. */
function useClock(on: boolean) {
  const [sec, setSec] = useState(0);
  useEffect(() => {
    if (!on) return;
    const t0 = Date.now();
    setSec(0);
    const id = window.setInterval(() => setSec((Date.now() - t0) / 1000), 500);
    return () => window.clearInterval(id);
  }, [on]);
  return sec;
}

/** What the chosen files are: navigation found beside them, a UBX receiver converted, the reference header. */
function usePrepare(receiver: string, reference: string, onError: (m: string | null) => void) {
  const [prep, setPrep] = useState<GnssStaticPrepare | null>(null);
  const [preparing, setPreparing] = useState(false);
  useEffect(() => {
    if (!receiver && !reference) {
      setPrep(null);
      return;
    }
    let live = true;
    setPreparing(true);
    onError(null);
    gnssStaticPrepare({ receiver: receiver || null, reference: reference || null, convert: true })
      .then((p) => live && setPrep(p))
      .catch((e) => live && onError(errText(e, "Could not read the files")))
      .finally(() => live && setPreparing(false));
    return () => {
      live = false;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [receiver, reference]);
  return { prep, preparing };
}

async function pickOne(title: string, kind: "obs" | "nav" | "csv" | "log" | "raw", near: string, onNotice: Props["onNotice"]) {
  const r = await browseGnssFileNative(title, kind, near ? parentDir(near) : undefined);
  if (!r?.path && noPicker()) onNotice("The file picker needs the desktop app window.", true);
  return r?.path || "";
}

function Header({ icon, title, sub }: { icon: ReactNode; title: string; sub: string }) {
  return (
    <>
      <h2 className="ttl"><span className="ic">{icon}</span>{title}</h2>
      <p className="p3-pk-msub">{sub}</p>
    </>
  );
}

function AddBox({ title, sub, onClick, folder }: { title: string; sub: string; onClick: () => void; folder?: boolean }) {
  return (
    <div className="adz">
      <span className="pls">{folder ? <Folder size={16} /> : <Plus size={17} />}</span>
      <div><b>{title}</b><i>{sub}</i></div>
      <button type="button" className="bb2" onClick={onClick}>Browse</button>
    </div>
  );
}

function FileRow({ name, sub, onChange, onClear }: { name: string; sub?: string; onChange: () => void; onClear: () => void }) {
  return (
    <div className="frow">
      <FileText size={15} />
      <div><b title={name}>{fileName(name)}</b>{sub ? <i>{sub}</i> : null}</div>
      <button type="button" className="lnk" onClick={onChange}>Change</button>
      <button type="button" className="clr" aria-label="Remove" onClick={onClear}><X size={14} /></button>
    </div>
  );
}

function In({ label, unit, value, set, off, ro, ph }: { label: string; unit: string; value: string; set?: (v: string) => void; off?: boolean; ro?: boolean; ph?: string }) {
  return (
    <label className={`fi2 ${off ? "off" : ""}`}>
      <b>{label}</b>
      <input value={value} onChange={(e) => set?.(e.target.value)} disabled={off || ro} placeholder={ph ?? "—"} inputMode="decimal" spellCheck={false} />
      <em>{unit}</em>
    </label>
  );
}

function FileCard({ title, required, sub, path, fileSub, onPick, onClear, children }: {
  title: string; required?: boolean; sub: string; path: string; fileSub?: string; onPick: () => void; onClear: () => void; children?: ReactNode;
}) {
  return (
    <div className="card">
      <div className="ct"><b>{title}</b><span className={required ? "req" : "opt"}>{required ? "Required" : "Optional"}</span></div>
      {path ? <FileRow name={path} sub={fileSub} onChange={onPick} onClear={onClear} /> : <AddBox title={`Add ${title.toLowerCase()} file`} sub={sub} onClick={onPick} />}
      {children}
    </div>
  );
}

type PosMode = "rinex" | "manual";
type Mark = { posMode: PosMode; lat: string; lon: string; hgt: string; ant: string };
const NO_MARK: Mark = { posMode: "rinex", lat: "", lon: "", hgt: "", ant: "" };

/** Antenna height, header / known position and coordinate of a base or CORS. */
function MarkFields({ label, has, mark, set, prep }: { label: string; has: boolean; mark: Mark; set: (m: Mark) => void; prep: GnssStaticPrepare | null }) {
  const st = prep?.reference?.station ?? null;
  // Header position read: fill it in while the header is the chosen source.
  useEffect(() => {
    if (!st) return;
    const next = { ...mark };
    if (mark.ant === "") next.ant = f(st.antenna_height, 3) || "0";
    if (mark.posMode === "rinex" && st.has_position) {
      next.lat = f(st.lat, 9);
      next.lon = f(st.lon, 9);
      next.hgt = f(st.height, 4);
    }
    if (next.ant !== mark.ant || next.lat !== mark.lat || next.lon !== mark.lon || next.hgt !== mark.hgt) set(next);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [st]);
  const manual = mark.posMode === "manual";
  return (
    <>
      <div className="r3"><In label="Antenna" unit="m" value={mark.ant} set={(v) => set({ ...mark, ant: v })} off={!has} /></div>
      <select className="sel" value={mark.posMode} disabled={!has} onChange={(e) => {
        const m = e.target.value as PosMode;
        if (m === "rinex" && st?.has_position) set({ ...mark, posMode: m, lat: f(st.lat, 9), lon: f(st.lon, 9), hgt: f(st.height, 4) });
        else set({ ...mark, posMode: m });
      }}>
        <option value="rinex">{has ? `${label} position · RINEX header` : `${label} position · after adding the file`}</option>
        <option value="manual">{label} position · known point</option>
      </select>
      <div className="r3">
        <In label="Lat" unit="°" value={mark.lat} set={(v) => set({ ...mark, lat: v })} off={!has || !manual} />
        <In label="Lon" unit="°" value={mark.lon} set={(v) => set({ ...mark, lon: v })} off={!has || !manual} />
        <In label="Height" unit="m" value={mark.hgt} set={(v) => set({ ...mark, hgt: v })} off={!has || !manual} />
      </div>
      {has && !manual && st && !st.has_position ? <div className="warn"><AlertTriangle size={13} />No position in this RINEX header · choose known point and enter it</div> : null}
      {has && !manual && st?.has_position ? <div className="warn"><AlertTriangle size={13} />Approximate header position · set a known point if you have one</div> : null}
    </>
  );
}
const markOk = (m: Mark) => [m.lat, m.lon, m.hgt, m.ant].every((v) => isFinite(num(v))) && Math.abs(num(m.lat)) <= 90 && Math.abs(num(m.lon)) <= 180;

/** Navigation found automatically, plus any the user adds. */
function NavCard({ prep, preparing, extra, setExtra, onNotice }: { prep: GnssStaticPrepare | null; preparing: boolean; extra: string[]; setExtra: (v: string[]) => void; onNotice: Props["onNotice"] }) {
  const auto = prep?.navigation ?? [];
  const names = [...auto.map((n) => n.name), ...extra.map((p) => fileName(p))];
  async function add() {
    const paths = await browseGnssFilesNative("Select navigation files", "nav", extra.length ? parentDir(extra[extra.length - 1]) : undefined);
    if (paths.length) setExtra(Array.from(new Set([...extra, ...paths])));
    else if (noPicker()) onNotice("The file picker needs the desktop app window.", true);
  }
  return (
    <div className="card">
      <div className="nv">
        <span className="sat"><Radio size={17} /></span>
        <div>
          <b>{names.length ? names.slice(0, 2).join(", ") + (names.length > 2 ? ` +${names.length - 2}` : "") : "Navigation"}</b>
          <i>{auto.length ? "Found automatically" : preparing ? "Looking…" : "Detected from your files · or add them"}</i>
        </div>
        <span className={`achip ${auto.length ? "" : "w"}`}>{auto.length ? <>Auto-detected <Check size={12} /></> : "Auto"}</span>
      </div>
      <div className="p3-pk-navrow">
        <button type="button" className="lnk" onClick={() => void add()}>Add navigation files</button>
        {extra.length ? <button type="button" className="lnk" onClick={() => setExtra([])}>Clear added ({extra.length})</button> : null}
      </div>
    </div>
  );
}
const navPaths = (prep: GnssStaticPrepare | null, extra: string[]) => Array.from(new Set([...(prep?.navigation ?? []).map((n) => n.path), ...extra]));

function Err({ error, clear }: { error: string | null; clear: () => void }) {
  return error ? <div className="err"><AlertTriangle size={14} /><span>{error}</span><button type="button" onClick={clear}><X size={13} /></button></div> : null;
}

function OutFiles({ files, dir, onNotice }: { files: Array<{ path: string | null | undefined; note?: string }>; dir: string | null | undefined; onNotice: Props["onNotice"] }) {
  const open = (p?: string | null) => p && void reveal(p).catch((e) => onNotice(errText(e, "Could not open"), true));
  return (
    <>
      {files.filter((x) => x.path).map((x) => (
        <button key={x.path as string} type="button" className="ofile" onClick={() => open(x.path)} title={x.path as string}>
          <FileText size={15} />{fileName(x.path)}{x.note ? <span className="p3-pk-note">{x.note}</span> : null}
        </button>
      ))}
      {dir ? <button type="button" className="ofo" onClick={() => open(dir)}><Folder size={14} />Open output folder</button> : null}
    </>
  );
}

function FixCard({ fix, float, lines }: { fix: number | null | undefined; float: number | null | undefined; lines: ReactNode }) {
  const fx = fix ?? 0;
  const fl = float ?? 0;
  return (
    <div className="res">
      <div className="top">
        <div><div className="big">{fx.toFixed(1)}<small>%</small></div><div className="lbl">Fix solution</div></div>
        <div className="meta">{lines}</div>
      </div>
      <div className="bar"><i style={{ width: `${fx}%`, background: "#22c55e" }} /><i style={{ width: `${fl}%`, background: "#f59e0b" }} /><i style={{ width: `${Math.max(0, 100 - fx - fl)}%`, background: "#ef4444" }} /></div>
    </div>
  );
}

type Track = { points: TrackPoint[]; fix: number | null; float: number | null; start: string | null; end: string | null };
async function readTrack(pos: string): Promise<Track | null> {
  const tr = await gnssTrajectory({ pos_path: pos }).catch(() => null);
  if (!tr) return null;
  return { points: tr.points.map((p) => ({ lat: p.lat, lon: p.lon, q: p.quality, alt: p.alt })), fix: tr.fix_percent, float: tr.float_percent, start: tr.start_time, end: tr.end_time };
}

function MapSide({ track, dots, base, mapStyle, mapTools, chip, empty, extra }: {
  track: Track | null; dots?: MapDot[]; base: { lat: number; lon: number; label: string } | null; mapStyle: MapStyle; mapTools: ReactNode; chip?: string | null; empty: string; extra?: ReactNode;
}) {
  const [sel, setSel] = useState<string | null>(null);
  const has = !!track?.points.length || !!dots?.length;
  return (
    <div className="p3-pk-map">
      <TrackMap track={track?.points ?? []} dots={dots ?? []} base={base} selectedKey={sel} style={mapStyle} onSelect={setSel} />
      {mapTools}
      {has ? (
        <>
          {chip ? <div className="chip file"><FileText size={15} />{chip}</div> : null}
          {track ? (
            <>
              <div className="legend"><span><i style={{ background: "#22c55e" }} />Fix {pct(track.fix)}</span><span><i style={{ background: "#f59e0b" }} />Float {pct(track.float)}</span></div>
              <div className="stat">
                <span>{track.start && track.end ? `${track.start} – ${track.end} (GPST)` : ""}</span>
                <span className="c g">FIX {pct(track.fix)}</span><span className="c a">FLOAT {pct(track.float)}</span>
                <span className="c r">SINGLE {pct(Math.max(0, 100 - (track.fix ?? 0) - (track.float ?? 0)))}</span>
              </div>
            </>
          ) : null}
        </>
      ) : (
        <div className="empty"><span><MapPin size={22} /></span><b>No track yet</b><i>{empty}</i></div>
      )}
      {extra}
    </div>
  );
}

const markBase = (m: Mark, label: string) => (isFinite(num(m.lat)) && isFinite(num(m.lon)) && m.lat && m.lon ? { lat: num(m.lat), lon: num(m.lon), label } : null);

// ------------------------------------------------------------------ Kinematic

function KinematicPanel({ mapStyle, mapTools, onNotice, onOutputDir }: Props) {
  const alive = useAlive();
  const [s, set] = useStored("p3.gpsppk.kinematic", { rover: "", base: "", roverAnt: "0", mark: NO_MARK, extraNav: [] as string[] });
  const [error, setError] = useState<string | null>(null);
  const { prep, preparing } = usePrepare(s.rover, s.base, setError);
  const [busy, setBusy] = useState(false);
  const [res, setRes] = useState<(GnssKinematicResult & { seconds: number }) | null>(null);
  const [track, setTrack] = useState<Track | null>(null);
  const clock = useClock(busy);
  const roverObs = prep?.receiver?.obs_file ?? null;
  const ready = !!roverObs && !!s.base && markOk(s.mark) && isFinite(num(s.roverAnt)) && !preparing;

  async function run() {
    if (!ready || !roverObs) return;
    setBusy(true);
    setError(null);
    setRes(null);
    setTrack(null);
    const t0 = Date.now();
    try {
      const r = await gnssKinematic({
        rover_obs: roverObs, base_obs: s.base, nav_files: navPaths(prep, s.extraNav),
        output_dir: prep?.output_dir ?? null, output_name: prep?.output_name ?? null,
        base_lat: num(s.mark.lat), base_lon: num(s.mark.lon), base_alt: num(s.mark.hgt), base_antenna_height: num(s.mark.ant),
        rover_antenna_height: num(s.roverAnt),
      });
      const tr = await readTrack(r.pos_file);
      if (!alive.current) return;
      setRes({ ...r, seconds: (Date.now() - t0) / 1000 });
      setTrack(tr);
      onOutputDir(r.output_dir);
      addHistory({ mode: "Kinematic", file: r.pos_file, dir: r.output_dir, summary: `Fix ${pct(r.fix_percent ?? tr?.fix)} · ${r.epoch_count.toLocaleString()} epochs` });
      onNotice(`Kinematic done · fix ${pct(r.fix_percent ?? tr?.fix)}`);
      r.ppk_warnings?.forEach((w) => onNotice(w, true));
    } catch (e) {
      if (alive.current) setError(errText(e, "Kinematic processing failed"));
    } finally {
      if (alive.current) setBusy(false);
    }
  }

  return (
    <div className="p3-pk-body">
      <aside className="p3-pk-left">
        <Header icon={<Spline size={17} />} title="Kinematic" sub="Moving rover against a base station · gives a .pos track and photo events" />
        <div className="scr">
          {res ? (
            <>
              <div className="sh"><i className="dn"><Check size={13} /></i>Result<span className="chipd">Done · {fmtDur(res.seconds)}</span><button type="button" className="lnk" onClick={() => setRes(null)}>New run</button></div>
              <FixCard fix={res.fix_percent ?? track?.fix} float={track?.float} lines={<>{res.epoch_count.toLocaleString()} epochs<br />{res.events_count != null ? `${res.events_count} photo events` : "No photo events"}<br />{res.events_fix_percent != null ? `Event fix ${pct(res.events_fix_percent)}` : ""}</>} />
              <OutFiles files={[{ path: res.pos_file, note: "track" }, { path: res.events_file, note: "events" }]} dir={res.output_dir} onNotice={onNotice} />
              {res.ppk_warnings?.map((w) => <div key={w} className="warn"><AlertTriangle size={13} />{w}</div>)}
            </>
          ) : (
            <>
              <FileCard title="Rover" required sub=".ubx · .obs / .26o · RINEX" path={s.rover}
                fileSub={prep?.receiver?.converted ? `RINEX ready: ${fileName(prep.receiver.obs_file)}` : undefined}
                onPick={async () => { const p = await pickOne("Rover GNSS log", "raw", s.rover, onNotice); if (p) set((x) => ({ ...x, rover: p })); }}
                onClear={() => set((x) => ({ ...x, rover: "" }))}>
                <div className="r3"><In label="Antenna" unit="m" value={s.roverAnt} set={(v) => set((x) => ({ ...x, roverAnt: v }))} off={!s.rover} /></div>
              </FileCard>
              <FileCard title="Base" required sub=".obs / .26o · RINEX · CORS" path={s.base}
                onPick={async () => { const p = await pickOne("Base RINEX observation", "obs", s.base, onNotice); if (p) set((x) => ({ ...x, base: p, mark: { ...x.mark, ant: "" } })); }}
                onClear={() => set((x) => ({ ...x, base: "", mark: NO_MARK }))}>
                <MarkFields label="Base" has={!!s.base} mark={s.mark} set={(m) => set((x) => ({ ...x, mark: m }))} prep={prep} />
              </FileCard>
              <NavCard prep={prep} preparing={preparing} extra={s.extraNav} setExtra={(v) => set((x) => ({ ...x, extraNav: v }))} onNotice={onNotice} />
              {prep?.warnings.map((w) => <div key={w} className="warn"><AlertTriangle size={13} />{w}</div>)}
            </>
          )}
          <Err error={error} clear={() => setError(null)} />
          <div style={{ height: 72 }} />
        </div>
        <div className="stk">
          {busy ? (
            <div className="run"><span className="spin" /><b>Processing GPS</b><span>{fmtDur(clock)}</span></div>
          ) : !res ? (
            <button type="button" className="bt p" onClick={() => void run()} disabled={!ready}>{preparing ? "Reading files…" : "Start processing"}</button>
          ) : null}
        </div>
      </aside>
      <MapSide track={track} base={markBase(s.mark, `Base · ${fileName(s.base)}`)} mapStyle={mapStyle} mapTools={mapTools} chip={res ? fileName(res.pos_file) : null} empty="Add the rover and base files to begin" />
    </div>
  );
}

// ------------------------------------------------------------------ Static

function StaticPanel({ mapStyle, mapTools, onNotice, onOutputDir }: Props) {
  const alive = useAlive();
  const [s, set] = useStored("p3.gpsppk.static", {
    point: "", cors: "", pointAnt: "", mark: NO_MARK, extraNav: [] as string[], solution: "one_best" as "one_best" | "all_epochs",
  });
  const [error, setError] = useState<string | null>(null);
  const { prep, preparing } = usePrepare(s.point, s.cors, setError);
  const [job, setJob] = useState<GnssStaticJob | null>(null);
  const [res, setRes] = useState<GnssStaticResult | null>(null);
  const busy = job?.state === "running";
  const clock = useClock(!!busy);
  const pointObs = prep?.receiver?.obs_file ?? null;
  const ready = !!pointObs && !!s.cors && markOk(s.mark) && (s.pointAnt.trim() === "" || isFinite(num(s.pointAnt))) && !preparing;

  // Header antenna of the point to solve, as a hint.
  const pointHdrAnt = prep?.receiver?.station?.antenna_height;

  async function run() {
    if (!ready || !pointObs) return;
    setError(null);
    setRes(null);
    try {
      const { job_id } = await gnssStaticStart({
        base_obs: pointObs, cors_obs: s.cors, nav_files: navPaths(prep, s.extraNav),
        output_dir: prep?.output_dir ?? null, output_name: prep?.output_name ?? null,
        cors_lat: num(s.mark.lat), cors_lon: num(s.mark.lon), cors_alt: num(s.mark.hgt), cors_antenna_height: num(s.mark.ant),
        base_antenna_height: s.pointAnt.trim() === "" ? null : num(s.pointAnt),
        solution_type: s.solution, datum: "WGS84",
      });
      setJob({ job_id, state: "running", elapsed_sec: 0, progress: { phase: "starting" }, result: null, error: null });
      for (;;) {
        await new Promise((r) => window.setTimeout(r, 1000));
        if (!alive.current) return;
        const j = await gnssStaticJob(job_id);
        if (!alive.current) return;
        setJob(j);
        if (j.state === "running") continue;
        if (j.state === "done" && j.result) {
          const r = j.result;
          setRes(r);
          onOutputDir(r.output_dir);
          addHistory({ mode: "Static", file: r.pos_file, dir: r.output_dir, summary: `${r.q === 1 ? "FIX" : "FLOAT"} · ${r.fix_percent}% fixed · baseline ${(r.baseline_m / 1000).toFixed(3)} km` });
          onNotice(`Static done · ${r.q === 1 ? "FIX" : "FLOAT"} · ${r.fix_percent}% fixed`, r.q !== 1);
          r.warnings.forEach((w) => onNotice(w, true));
        } else if (j.state === "error") setError(j.error || "Static processing failed");
        else if (j.state === "cancelled") onNotice("Static processing stopped.");
        break;
      }
    } catch (e) {
      if (alive.current) {
        setError(errText(e, "Static processing failed"));
        setJob(null);
      }
    }
  }
  async function cancel() {
    if (job?.job_id) await gnssStaticCancel(job.job_id).catch(() => null);
  }

  const p = job?.progress;
  const phase = p?.phase ? p.phase.charAt(0).toUpperCase() + p.phase.slice(1) : "Starting";
  const frac = p?.fraction != null ? ` · ${Math.round(p.fraction * 100)}%` : "";
  const track: Track | null = res?.track?.length
    ? { points: res.track.map((t) => ({ lat: t.lat, lon: t.lon, q: t.q, alt: t.h })), fix: res.fix_percent, float: res.epochs ? ((res.float_count ?? 0) / res.epochs) * 100 : null, start: null, end: null }
    : null;
  const dots: MapDot[] = res ? [{ key: "solved", lat: res.lat, lon: res.lon, color: res.q === 1 ? "#22c55e" : "#f59e0b", label: `Solved point · ${res.q === 1 ? "FIX" : "FLOAT"}` }] : [];

  return (
    <div className="p3-pk-body">
      <aside className="p3-pk-left">
        <Header icon={<Mountain size={17} />} title="Static" sub="Solve a fixed receiver (your base) against a CORS station" />
        <div className="scr">
          {res ? (
            <>
              <div className="sh"><i className="dn"><Check size={13} /></i>Result<span className="chipd">{res.q === 1 ? "FIX" : "FLOAT"}{res.solve_sec != null ? ` · ${fmtDur(res.solve_sec)}` : ""}</span><button type="button" className="lnk" onClick={() => { setRes(null); setJob(null); }}>New run</button></div>
              <FixCard fix={res.fix_percent} float={track?.float} lines={<>{res.epochs.toLocaleString()} epochs<br />Baseline {(res.baseline_m / 1000).toFixed(3)} km<br />Ratio {res.ratio?.toFixed?.(1) ?? "—"}</>} />
              <div className="card kvl">
                <div><span>Latitude</span><b>{res.lat.toFixed(9)}°</b></div>
                <div><span>Longitude</span><b>{res.lon.toFixed(9)}°</b></div>
                <div><span>Antenna height (ellip.)</span><b>{res.alt.toFixed(4)} m</b></div>
                <div><span>Mark height (ellip.)</span><b>{res.mark_alt.toFixed(4)} m</b></div>
                <div><span>Antenna height used</span><b>{res.antenna_height.toFixed(3)} m</b></div>
                {res.sd && res.sd.length >= 3 ? <div><span>σ N / E / U</span><b>{res.sd.slice(0, 3).map((v) => (v * 100).toFixed(1)).join(" / ")} cm</b></div> : null}
                <div><span>Datum</span><b>{res.datum}</b></div>
              </div>
              <OutFiles files={[{ path: res.pos_file, note: "coordinate" }, { path: res.log_file, note: "report" }, { path: res.report, note: "report" }]} dir={res.output_dir} onNotice={onNotice} />
              {res.warnings.map((w) => <div key={w} className="warn"><AlertTriangle size={13} />{w}</div>)}
            </>
          ) : (
            <>
              <FileCard title="Point to solve" required sub="Your base · .ubx · .obs / .26o · RINEX" path={s.point}
                fileSub={prep?.receiver?.converted ? `RINEX ready: ${fileName(prep.receiver.obs_file)}` : undefined}
                onPick={async () => { const p2 = await pickOne("Receiver to solve (base log)", "raw", s.point, onNotice); if (p2) set((x) => ({ ...x, point: p2 })); }}
                onClear={() => set((x) => ({ ...x, point: "" }))}>
                <div className="r3"><In label="Antenna" unit="m" value={s.pointAnt} set={(v) => set((x) => ({ ...x, pointAnt: v }))} off={!s.point} ph={pointHdrAnt != null ? `${f(pointHdrAnt, 3)} hdr` : "header"} /></div>
              </FileCard>
              <FileCard title="CORS" required sub="Reference station · .obs / .26o · RINEX" path={s.cors}
                onPick={async () => { const p2 = await pickOne("CORS RINEX observation", "obs", s.cors, onNotice); if (p2) set((x) => ({ ...x, cors: p2, mark: { ...x.mark, ant: "" } })); }}
                onClear={() => set((x) => ({ ...x, cors: "", mark: NO_MARK }))}>
                <MarkFields label="CORS" has={!!s.cors} mark={s.mark} set={(m) => set((x) => ({ ...x, mark: m }))} prep={prep} />
              </FileCard>
              <NavCard prep={prep} preparing={preparing} extra={s.extraNav} setExtra={(v) => set((x) => ({ ...x, extraNav: v }))} onNotice={onNotice} />
              <div className="card">
                <div className="ct"><b>Solution</b></div>
                <select className="sel" value={s.solution} onChange={(e) => set((x) => ({ ...x, solution: e.target.value as "one_best" | "all_epochs" }))}>
                  <option value="one_best">One best coordinate</option>
                  <option value="all_epochs">All epochs</option>
                </select>
                <select className="sel" value="WGS84" disabled><option value="WGS84">Datum · WGS84</option></select>
              </div>
              {prep?.overlap ? <div className="p3-pk-msub">Common time · {fmtDur(prep.overlap.seconds)}{prep.baseline_m != null ? ` · baseline ${(prep.baseline_m / 1000).toFixed(2)} km` : ""}</div> : null}
              {prep?.warnings.map((w) => <div key={w} className="warn"><AlertTriangle size={13} />{w}</div>)}
            </>
          )}
          <Err error={error} clear={() => setError(null)} />
          <div style={{ height: 72 }} />
        </div>
        <div className="stk">
          {busy ? (
            <div className="run"><span className="spin" /><b>{phase}{frac}</b><span>{fmtDur(clock)}</span><button type="button" className="lnk" onClick={() => void cancel()}>Stop</button></div>
          ) : !res ? (
            <button type="button" className="bt p" onClick={() => void run()} disabled={!ready}>{preparing ? "Reading files…" : "Start processing"}</button>
          ) : null}
        </div>
      </aside>
      <MapSide track={track} dots={dots} base={markBase(s.mark, `CORS · ${fileName(s.cors)}`)} mapStyle={mapStyle} mapTools={mapTools} chip={res ? fileName(res.pos_file) : null} empty="Add the receiver and CORS files to begin" />
    </div>
  );
}

// ------------------------------------------------------------------ Stop & Go

const PT_COLOR: Record<string, string> = { FIX: "#22c55e", FLOAT: "#f59e0b" };

function StopGoPanel({ mapStyle, mapTools, onNotice, onOutputDir }: Props) {
  const alive = useAlive();
  const [s, set] = useStored("p3.gpsppk.stopgo", { rover: "", base: "", flow: "", roverAnt: "0", mark: NO_MARK, extraNav: [] as string[] });
  const [error, setError] = useState<string | null>(null);
  const { prep, preparing } = usePrepare(s.rover, s.base, setError);
  const [busy, setBusy] = useState(false);
  const [res, setRes] = useState<(GnssStopGoResult & { seconds: number }) | null>(null);
  const [track, setTrack] = useState<Track | null>(null);
  const clock = useClock(busy);
  const roverObs = prep?.receiver?.obs_file ?? null;
  const ready = !!roverObs && !!s.base && !!s.flow && markOk(s.mark) && isFinite(num(s.roverAnt)) && !preparing;

  async function run() {
    if (!ready || !roverObs) return;
    setBusy(true);
    setError(null);
    setRes(null);
    setTrack(null);
    const t0 = Date.now();
    const navs = navPaths(prep, s.extraNav);
    try {
      const r = await gnssStopGo({
        rover_obs: roverObs, base_obs: s.base, flow_csv: s.flow,
        rover_nav: navs[0] ?? null, base_nav: navs[1] ?? null,
        base_lat: num(s.mark.lat), base_lon: num(s.mark.lon), base_alt: num(s.mark.hgt), base_antenna_height: num(s.mark.ant),
        rover_antenna_height: num(s.roverAnt),
      });
      const tr = r.pos_file ? await readTrack(r.pos_file) : null;
      if (!alive.current) return;
      setRes({ ...r, seconds: (Date.now() - t0) / 1000 });
      setTrack(tr);
      onOutputDir(r.output_dir);
      addHistory({ mode: "Stop & Go", file: r.corrected_csv, dir: r.output_dir, summary: `${r.fixed_count}/${r.point_count} points fixed` });
      onNotice(`Stop & Go done · ${r.fixed_count}/${r.point_count} points fixed`, r.fixed_count !== r.point_count);
      r.warnings.forEach((w) => onNotice(w, true));
    } catch (e) {
      if (alive.current) setError(errText(e, "Stop & Go failed"));
    } finally {
      if (alive.current) setBusy(false);
    }
  }

  const dots: MapDot[] = useMemo(
    () => (res?.points ?? []).filter((p) => p.lat != null && p.lon != null).map((p) => ({ key: p.name, lat: p.lat as number, lon: p.lon as number, color: PT_COLOR[p.status] ?? "#ef4444", label: `${p.name} · ${p.status}` })),
    [res],
  );

  return (
    <div className="p3-pk-body">
      <aside className="p3-pk-left">
        <Header icon={<Route size={17} />} title="Stop & Go" sub="Survey points averaged over their stop times · gives a corrected CSV" />
        <div className="scr">
          {res ? (
            <>
              <div className="sh"><i className="dn"><Check size={13} /></i>Result<span className="chipd">Done · {fmtDur(res.seconds)}</span><button type="button" className="lnk" onClick={() => setRes(null)}>New run</button></div>
              <FixCard fix={res.point_count ? (res.fixed_count / res.point_count) * 100 : 0} float={res.point_count ? (res.float_count / res.point_count) * 100 : 0}
                lines={<>{res.fixed_count}/{res.point_count} points fixed<br />{res.float_count ? `${res.float_count} float` : "No float"}{res.unmatched_count ? ` · ${res.unmatched_count} not matched` : ""}<br />{res.ppk_fix_percent != null ? `PPK fix ${pct(res.ppk_fix_percent)}` : ""}</>} />
              <div className="card kvl p3-pk-pts">
                {res.points.map((p) => (
                  <div key={p.name} title={p.reason || ""}>
                    <span><i className="p3-pk-dot" style={{ background: PT_COLOR[p.status] ?? "#ef4444" }} />{p.name}</span>
                    <b>{p.status}{p.samples ? ` · ${p.samples}` : ""}{p.sigma_h != null ? ` · ±${(p.sigma_h * 100).toFixed(1)} cm` : ""}</b>
                  </div>
                ))}
              </div>
              <OutFiles files={[{ path: res.corrected_csv, note: "corrected" }, { path: res.pos_file, note: "PPK" }]} dir={res.output_dir} onNotice={onNotice} />
              {res.warnings.map((w) => <div key={w} className="warn"><AlertTriangle size={13} />{w}</div>)}
            </>
          ) : (
            <>
              <FileCard title="Rover" required sub=".ubx · .obs / .26o · RINEX" path={s.rover}
                fileSub={prep?.receiver?.converted ? `RINEX ready: ${fileName(prep.receiver.obs_file)}` : undefined}
                onPick={async () => { const p = await pickOne("Rover GNSS log", "raw", s.rover, onNotice); if (p) set((x) => ({ ...x, rover: p })); }}
                onClear={() => set((x) => ({ ...x, rover: "" }))}>
                <div className="r3"><In label="Antenna" unit="m" value={s.roverAnt} set={(v) => set((x) => ({ ...x, roverAnt: v }))} off={!s.rover} /></div>
                <div className="p3-pk-msub">Used when the points CSV has no antenna height column.</div>
              </FileCard>
              <FileCard title="Base" required sub=".obs / .26o · RINEX · CORS" path={s.base}
                onPick={async () => { const p = await pickOne("Base RINEX observation", "obs", s.base, onNotice); if (p) set((x) => ({ ...x, base: p, mark: { ...x.mark, ant: "" } })); }}
                onClear={() => set((x) => ({ ...x, base: "", mark: NO_MARK }))}>
                <MarkFields label="Base" has={!!s.base} mark={s.mark} set={(m) => set((x) => ({ ...x, mark: m }))} prep={prep} />
              </FileCard>
              <NavCard prep={prep} preparing={preparing} extra={s.extraNav} setExtra={(v) => set((x) => ({ ...x, extraNav: v }))} onNotice={onNotice} />
              <FileCard title="Survey points" required sub="CSV from the field app · points with timestamps" path={s.flow}
                onPick={async () => { const p = await pickOne("Survey-point CSV", "csv", s.flow || s.rover, onNotice); if (p) set((x) => ({ ...x, flow: p })); }}
                onClear={() => set((x) => ({ ...x, flow: "" }))} />
              {prep?.warnings.map((w) => <div key={w} className="warn"><AlertTriangle size={13} />{w}</div>)}
            </>
          )}
          <Err error={error} clear={() => setError(null)} />
          <div style={{ height: 72 }} />
        </div>
        <div className="stk">
          {busy ? (
            <div className="run"><span className="spin" /><b>Processing points</b><span>{fmtDur(clock)}</span></div>
          ) : !res ? (
            <button type="button" className="bt p" onClick={() => void run()} disabled={!ready}>{preparing ? "Reading files…" : "Start processing"}</button>
          ) : null}
        </div>
      </aside>
      <MapSide track={track} dots={dots} base={markBase(s.mark, `Base · ${fileName(s.base)}`)} mapStyle={mapStyle} mapTools={mapTools} chip={res ? fileName(res.corrected_csv) : null} empty="Add the rover, base and survey-point files to begin" />
    </div>
  );
}

// ------------------------------------------------------------------ Convert to RINEX

function ConvertPanel({ mapStyle, mapTools, onNotice, onOutputDir }: Props) {
  const alive = useAlive();
  const [s, set] = useStored("p3.gpsppk.convert", { log: "", version: "3.04", obs: true, nav: true });
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [res, setRes] = useState<(GnssConvertResult & { seconds: number }) | null>(null);
  const clock = useClock(busy);
  const ready = !!s.log && (s.obs || s.nav);

  async function run() {
    if (!ready) return;
    setBusy(true);
    setError(null);
    setRes(null);
    const t0 = Date.now();
    try {
      const r = await gnssConvert({ log_path: s.log, version: s.version, create_obs: s.obs, create_nav: s.nav });
      if (!alive.current) return;
      setRes({ ...r, seconds: (Date.now() - t0) / 1000 });
      onOutputDir(r.output_dir);
      const made = [r.obs_file, ...r.nav_files].filter(Boolean).map((p) => fileName(p as string));
      addHistory({ mode: "Convert to RINEX", file: r.obs_file || r.nav_files[0] || s.log, dir: r.output_dir, summary: `RINEX ${r.version} · ${made.length} file${made.length === 1 ? "" : "s"}` });
      onNotice(`Converted to RINEX ${r.version} · ${made.join(", ")}`);
    } catch (e) {
      if (alive.current) setError(errText(e, "Convert to RINEX failed"));
    } finally {
      if (alive.current) setBusy(false);
    }
  }

  return (
    <div className="p3-pk-body">
      <aside className="p3-pk-left">
        <Header icon={<RinexIco size={17} />} title="Convert to RINEX" sub="Receiver log (U-blox UBX · RTCM3) to RINEX observation and navigation files" />
        <div className="scr">
          {res ? (
            <>
              <div className="sh"><i className="dn"><Check size={13} /></i>Converted<span className="chipd">RINEX {res.version} · {fmtDur(res.seconds)}</span><button type="button" className="lnk" onClick={() => setRes(null)}>New file</button></div>
              <OutFiles files={[{ path: res.obs_file, note: "observation" }, ...res.nav_files.map((p) => ({ path: p, note: "navigation" }))]} dir={res.output_dir} onNotice={onNotice} />
            </>
          ) : (
            <>
              <FileCard title="Input" required sub="U-blox .ubx · RTCM3 log" path={s.log}
                onPick={async () => { const p = await pickOne("UBX / RTCM3 log", "log", s.log, onNotice); if (p) set((x) => ({ ...x, log: p })); }}
                onClear={() => set((x) => ({ ...x, log: "" }))} />
              <div className="card">
                <div className="ct"><b>Output</b></div>
                <select className="sel" value={s.version} onChange={(e) => set((x) => ({ ...x, version: e.target.value }))}>
                  {["3.04", "3.03", "3.02", "2.11"].map((v) => <option key={v} value={v}>RINEX {v}</option>)}
                </select>
                <label className="p3-pk-check"><input type="checkbox" checked={s.obs} onChange={(e) => set((x) => ({ ...x, obs: e.target.checked }))} />Observation file</label>
                <label className="p3-pk-check"><input type="checkbox" checked={s.nav} onChange={(e) => set((x) => ({ ...x, nav: e.target.checked }))} />Navigation files</label>
                {!s.obs && !s.nav ? <div className="warn"><AlertTriangle size={13} />Tick at least one output</div> : null}
              </div>
            </>
          )}
          <Err error={error} clear={() => setError(null)} />
          <div style={{ height: 72 }} />
        </div>
        <div className="stk">
          {busy ? (
            <div className="run"><span className="spin" /><b>Converting</b><span>{fmtDur(clock)}</span></div>
          ) : !res ? (
            <button type="button" className="bt p" onClick={() => void run()} disabled={!ready}>Convert</button>
          ) : null}
        </div>
      </aside>
      <MapSide track={null} base={null} mapStyle={mapStyle} mapTools={mapTools} empty="Conversion makes RINEX files · use them in Kinematic, Static or Stop & Go" />
    </div>
  );
}
