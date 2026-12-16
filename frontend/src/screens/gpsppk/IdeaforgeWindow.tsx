// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useRef, useState } from "react";
import { createPortal } from "react-dom";
import { AlertTriangle, ArrowLeft, ArrowRight, Camera, Check, CheckCircle2, Circle, FileText, Folder, Info, MapPin, Settings2, X } from "lucide-react";
import PpkSettingsDialog, { readPpk, toBackend } from "./PpkSettings";
import { browseDirectoryNative } from "../../shared/api/client";
import type { ProjectInfo } from "../../actions/types";
import {
  fileName, fmtBytes, fmtDur, pct, q6Cancel, q6GeotagCheck, q6GeotagEstimate, q6GeotagStart, q6GpsStart, q6Scan, q6ToProject, reveal, waitJob,
  type Q6Check, type Q6GeotagResult, type Q6GpsResult, type Q6Photo, type Q6Progress, type Q6Scan,
} from "./api";
import TrackMap, { type MapDot, type MapStyle } from "./TrackMap";
import { PhotoDetail, PhotoTree, type TreeGroup, type TreePhoto } from "./PhotoTree";

type Props = {
  project: ProjectInfo | null;
  onClose: () => void;
  onNotice: (text: string, bad?: boolean) => void;
  onGps: (gps: Q6GpsResult | null) => void;
  onProject: (project: ProjectInfo) => void;
};

type PosMode = "rinex" | "file" | "manual";
type Missed = "none" | "interpolate" | "delete";

const STATUS: Record<Q6Photo["status"], { label: string; color: string }> = {
  fix: { label: "Matched · FIX", color: "#16803c" },
  float: { label: "Matched · FLOAT", color: "#b45309" },
  ground: { label: "Ground test shot · not tagged", color: "#6b7383" },
  missed: { label: "Missed · no event", color: "#b42318" },
};
const DOT: Record<Q6Photo["status"], string> = { fix: "#22c55e", float: "#f59e0b", ground: "#9aa3b2", missed: "#ef4444" };
const TAGGED = "#2563eb";
const num = (v: string) => (v.trim() === "" ? NaN : Number(v));
const fix = (v: number | undefined | null, d: number) => (v == null || !isFinite(v) ? "" : v.toFixed(d));

/** Ideaforge Q6 V2: a window of its own -- flight folder -> GPS (PPK) -> geotag. */
export default function IdeaforgeWindow({ project, onClose, onNotice, onGps, onProject }: Props) {
  const alive = useRef(true);
  useEffect(() => {
    alive.current = true;
    return () => {
      alive.current = false;
    };
  }, []);

  const [step, setStep] = useState<"gps" | "geotag">("gps");
  const [scan, setScan] = useState<Q6Scan | null>(null);
  const [scanning, setScanning] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [mapStyle, setMapStyle] = useState<MapStyle>("streets");

  // Base station
  const [antenna, setAntenna] = useState("");
  const [offset, setOffset] = useState("0");
  const [posMode, setPosMode] = useState<PosMode>("rinex");
  const [lat, setLat] = useState("");
  const [lon, setLon] = useState("");
  const [hgt, setHgt] = useState("");

  // GPS step
  const [gps, setGps] = useState<Q6GpsResult | null>(null);
  const [setOpen, setSetOpen] = useState(false);
  const [ppk, setPpk] = useState(() => readPpk("ideaforge"));
  const [job, setJob] = useState<{ id: string; kind: "gps" | "geotag"; progress: Q6Progress; elapsed: number } | null>(null);

  // Geotag step
  const [check, setCheck] = useState<Q6Check | null>(null);
  const [checking, setChecking] = useState(false);
  const [estimate, setEstimate] = useState<number | null>(null);
  const [missed, setMissed] = useState<Missed>("interpolate");
  const [removed, setRemoved] = useState<Set<string>>(new Set());
  const [selected, setSelected] = useState<string | null>(null);
  const [geo, setGeo] = useState<Q6GeotagResult | null>(null);
  const [linking, setLinking] = useState(false);

  const busy = !!job || scanning;

  function fillBase(s: Q6Scan, mode: PosMode) {
    const src = mode === "file" ? s.base_coordinates : mode === "rinex" ? s.base_header : null;
    if (src) {
      setLat(fix(src.lat, 9));
      setLon(fix(src.lon, 9));
      setHgt(fix(src.height, 4));
    }
  }

  async function pickFolder() {
    const r = await browseDirectoryNative("Choose the flight folder", scan?.folder);
    if (!r?.path) {
      if (!window.pywebview?.api) onNotice("The folder picker needs the desktop app window.", true);
      return;
    }
    await loadFolder(r.path);
  }

  async function loadFolder(folder: string) {
    setScanning(true);
    setError(null);
    try {
      const s = await q6Scan(folder);
      if (!alive.current) return;
      setScan(s);
      const bc = s.base_coordinates || {};
      setAntenna(fix(bc.antenna_height ?? s.base_header?.antenna_height ?? 0, 3));
      setOffset(fix(bc.antenna_offset ?? 0, 3));
      const mode: PosMode = bc.lat != null && bc.lon != null ? "file" : s.base_header ? "rinex" : "manual";
      setPosMode(mode);
      fillBase(s, mode);
      setGps(s.previous_gps);
      onGps(s.previous_gps);
      setStep("gps");
      setCheck(null);
      setGeo(null);
      setRemoved(new Set());
      setSelected(null);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not read the folder");
    } finally {
      if (alive.current) setScanning(false);
    }
  }

  const total = (num(antenna) || 0) + (num(offset) || 0);
  const baseOk = [antenna, offset, lat, lon, hgt].every((v) => isFinite(num(v)));
  const canGps = !!scan?.ready && baseOk && !busy;

  async function runGps() {
    if (!scan || !canGps) return;
    setError(null);
    try {
      const { job_id } = await q6GpsStart({
        folder: scan.folder, antenna_height: num(antenna), antenna_offset: num(offset), lat: num(lat), lon: num(lon), height: num(hgt),
        settings: toBackend(ppk.s, ppk.saved),
      });
      setJob({ id: job_id, kind: "gps", progress: { text: "Starting…", fraction: 0 }, elapsed: 0 });
      const end = await waitJob<Q6GpsResult>(job_id, (j) => setJob({ id: job_id, kind: "gps", progress: j.progress, elapsed: j.elapsed_sec }), () => alive.current);
      if (!alive.current) return;
      setJob(null);
      if (end.state === "done" && end.result) {
        setGps(end.result);
        onGps(end.result);
        onNotice(`GPS done · event fix ${pct(end.result.events_fix_percent)}`);
      } else if (end.state === "cancelled") onNotice("GPS processing stopped.");
      else setError(end.error || "GPS processing failed");
    } catch (e) {
      setJob(null);
      setError(e instanceof Error ? e.message : "GPS processing failed");
    }
  }

  async function stopJob() {
    if (job) await q6Cancel(job.id).catch(() => undefined);
  }

  async function goGeotag() {
    if (!scan) return;
    setStep("geotag");
    if (check) return;
    setChecking(true);
    setError(null);
    try {
      const [c, est] = await Promise.all([q6GeotagCheck(scan.folder), q6GeotagEstimate(scan.folder).catch(() => null)]);
      if (!alive.current) return;
      setCheck(c);
      setEstimate(est?.seconds ?? null);
      if (c.missed === 0) setMissed("none");
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not check the photos");
    } finally {
      if (alive.current) setChecking(false);
    }
  }

  async function runGeotag() {
    if (!scan || !check || busy) return;
    setError(null);
    setSelected(null);
    try {
      const { job_id } = await q6GeotagStart({ folder: scan.folder, missed, removed: [...removed] });
      setJob({ id: job_id, kind: "geotag", progress: { text: "Starting…", fraction: 0 }, elapsed: 0 });
      const end = await waitJob<Q6GeotagResult>(job_id, (j) => setJob({ id: job_id, kind: "geotag", progress: j.progress, elapsed: j.elapsed_sec }), () => alive.current);
      if (!alive.current) return;
      setJob(null);
      if (end.state === "done" && end.result) {
        setGeo(end.result);
        onNotice(`Geotagging done · ${end.result.tagged} photos tagged`);
      } else if (end.state === "cancelled") onNotice("Geotagging stopped.");
      else setError(end.error || "Geotagging failed");
    } catch (e) {
      setJob(null);
      setError(e instanceof Error ? e.message : "Geotagging failed");
    }
  }

  async function useInProject() {
    if (!geo || !scan) return;
    setLinking(true);
    try {
      const r = await q6ToProject({ images_dir: geo.images_dir, project_path: project?.project_path ?? null, dataset_name: project?.dataset_name ?? null, flight: scan.flight });
      onNotice(`${r.added} photo(s) added to ${r.project.dataset_name}`);
      onProject(r.project);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not add the photos to the project", true);
    } finally {
      if (alive.current) setLinking(false);
    }
  }

  const open = (path?: string | null) => path && void reveal(path).catch((e) => onNotice(e instanceof Error ? e.message : "Could not open", true));

  // ---- photos ----
  const photos = check?.photo_list ?? [];
  const photoByName = useMemo(() => new Map(photos.map((p) => [p.name, p])), [photos]);
  const toTree = (p: Q6Photo): TreePhoto => {
    const st = removed.has(p.name) ? { label: "Removed by you", color: "#6b7383" } : STATUS[p.status];
    const done = geo && p.status !== "ground" && !removed.has(p.name);
    return {
      key: p.name, name: p.name, path: p.path, group: p.status,
      status: done ? `Tagged · ${p.status === "fix" ? "FIX" : p.status === "float" ? "FLOAT" : "estimated"}` : st.label,
      statusColor: done ? TAGGED : st.color,
      rows: [
        ["Camera time", p.camera_time ?? "—"],
        ["Click", p.click != null ? `#${p.click}${p.click_time ? ` · ${p.click_time} UTC` : ""}` : "—"],
        ["Event (GPST)", p.event ? `${p.event}${p.estimated ? " (est.)" : ""}` : "—"],
        ["Latitude", p.lat != null ? p.lat.toFixed(9) : "—"],
        ["Longitude", p.lon != null ? p.lon.toFixed(9) : "—"],
        ["Height", p.alt != null ? `${p.alt.toFixed(4)} m` : "—"],
        ["Yaw / Pitch / Roll", p.yaw != null ? `${p.yaw.toFixed(1)}° / ${p.pitch?.toFixed(1)}° / ${p.roll?.toFixed(1)}°` : "—"],
        ["Accuracy H / V", p.hacc != null ? `${p.hacc.toFixed(3)} / ${p.vacc?.toFixed(3)} m` : "—"],
        ["File", fmtBytes(p.size)],
      ],
    };
  };
  const groups: TreeGroup[] = useMemo(() => {
    const live = photos.filter((p) => !removed.has(p.name));
    const by = (s: Q6Photo["status"]) => live.filter((p) => p.status === s).map(toTree);
    const tagged = !!geo;
    const g: TreeGroup[] = [
      { id: "fix", label: tagged ? "Geotagged (FIX)" : "Matched (FIX)", color: tagged ? TAGGED : DOT.fix, items: by("fix") },
      { id: "float", label: tagged ? "Geotagged (FLOAT)" : "Matched (FLOAT)", color: tagged ? TAGGED : DOT.float, items: by("float") },
      { id: "missed", label: tagged ? (missed === "interpolate" ? "Interpolated" : missed === "delete" ? "Missed · deleted" : "Missed · not tagged") : "Missed", color: tagged && missed === "interpolate" ? "#8b5cf6" : DOT.missed, items: by("missed") },
      { id: "ground", label: tagged ? "Ground test shots · skipped" : "Ground test shots", color: DOT.ground, items: by("ground") },
      { id: "removed", label: "Removed by you", icon: "removed", items: photos.filter((p) => removed.has(p.name)).map(toTree) },
      { id: "extra", label: "Extra events (no photo)", icon: "extra", items: [], count: check?.extra_events ?? 0 },
    ];
    return g;
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [photos, removed, geo, missed, check]);
  const flat = groups.flatMap((g) => g.items);
  const sel = selected ? flat.find((p) => p.key === selected) ?? null : null;
  const selGroup = sel ? groups.find((g) => g.items.some((p) => p.key === sel.key)) : null;
  const selIdx = sel && selGroup ? selGroup.items.findIndex((p) => p.key === sel.key) : -1;
  const moveSel = (d: number) => {
    if (!selGroup || selIdx < 0) return;
    const n = selGroup.items.length;
    setSelected(selGroup.items[(selIdx + d + n) % n].key);
  };
  const toggleRemove = (name: string) =>
    setRemoved((prev) => {
      const next = new Set(prev);
      if (next.has(name)) next.delete(name);
      else next.add(name);
      return next;
    });

  // ---- map ----
  const track = gps?.points ?? [];
  const base = isFinite(num(lat)) && isFinite(num(lon)) && lat && lon ? { lat: num(lat), lon: num(lon), label: `Base · ${total.toFixed(3)} m` } : null;
  const dots: MapDot[] = useMemo(() => {
    if (step !== "geotag") return [];
    const geoFrac = job?.kind === "geotag" ? job.progress.fraction ?? 0 : geo ? 1 : 0;
    const withPos = photos.filter((p) => p.lat != null && p.lon != null && !removed.has(p.name));
    const cut = Math.round(withPos.length * geoFrac);
    return withPos.map((p, i) => ({
      key: p.name, lat: p.lat as number, lon: p.lon as number, label: p.name,
      color: i < cut && p.status !== "ground" ? TAGGED : DOT[p.status],
    }));
  }, [photos, removed, step, job, geo]);

  const usedPhotos = photos.filter((p) => !removed.has(p.name));
  const tagTarget = usedPhotos.filter((p) => p.status === "fix" || p.status === "float" || (p.status === "missed" && missed === "interpolate")).length;
  const photoBytes = scan?.image_bytes ?? 0;
  const running = job?.kind;
  const frac = Math.max(0, Math.min(1, job?.progress.fraction ?? 0));

  const host = document.querySelector(".p3-app") ?? document.body;
  return createPortal(
    <div className="p3-pk-mbg win">
      <div className="p3-pk-win" role="dialog" aria-label="Ideaforge Q6 V2">
        <div className="wt">
          <span className="wl"><Camera size={20} /></span>
          <b>Ideaforge Q6 V2</b>
          <div className="stp">
            <button type="button" className={step === "gps" ? (gps ? "on dn" : "on") : gps ? "dn" : ""} onClick={() => !busy && setStep("gps")}>
              <i>{gps ? <Check size={13} /> : 1}</i>GPS
            </button>
            <button type="button" className={step === "geotag" ? (geo ? "on dn" : "on") : geo ? "dn" : ""} onClick={() => gps && !busy && void goGeotag()} disabled={!gps}>
              <i>{geo ? <Check size={13} /> : 2}</i>Geotag
            </button>
          </div>
          <button type="button" className="x" aria-label="Close" onClick={onClose} disabled={!!job}><X size={15} /></button>
        </div>

        {step === "gps" ? (
          <div className="lp">
            <section className="cd">
              <h4>Flight folder</h4>
              {!scan ? <p className="s">Pick the folder made with Utilities → Create folder. Files inside are found by themselves.</p> : null}
              <div className={`drop ${scan ? "set" : ""}`}>
                <span className="dic"><Folder size={19} /></span>
                <div>
                  <b className={scan ? "mono" : ""}>{scanning ? "Reading the folder…" : scan ? scan.folder : "No folder yet"}</b>
                  <i>{scan ? (scan.ready ? `All ${scan.items.filter((x) => x.ok).length} files found` : `Missing: ${scan.missing.join(", ")}`) : "Drop it here or browse"}</i>
                </div>
                {scan ? <button type="button" className="lnk" onClick={() => void pickFolder()} disabled={busy}>Change</button> : <button type="button" className="bp" onClick={() => void pickFolder()} disabled={busy}>Choose folder</button>}
              </div>
              <div className="items">
                {(scan?.items ?? PLACEHOLDER_ITEMS).map((it) => (
                  <div key={it.key} className={`ok ${scan ? (it.ok ? "y" : it.required ? "n" : "o") : ""}`}>
                    {scan && it.ok ? <CheckCircle2 size={17} /> : scan && it.required ? <AlertTriangle size={17} /> : <Circle size={17} strokeDasharray="3 3" />}
                    <span>{it.label}</span>
                    <em>{scan ? it.detail || (it.files[0] ? fileName(it.files[0]) : it.required ? "Not found" : "Optional") : it.detail}</em>
                  </div>
                ))}
              </div>
              {scan?.warnings.length ? <div className="warn"><AlertTriangle size={14} />{scan.warnings[0]}</div> : null}
            </section>
            <section className={`cd ${scan ? "" : "dis"}`}>
              <h4>Base station</h4>
              {!scan ? <p className="s">Fills in after the base file is found</p> : null}
              <div className="g2">
                <Field label="Antenna" unit="m" value={antenna} onChange={setAntenna} disabled={!scan || busy} />
                <Field label="Offset" unit="m" value={offset} onChange={setOffset} disabled={!scan || busy} />
              </div>
              <div className="tot">Total height <b>{scan ? `${total.toFixed(3)} m` : "—"}</b></div>
              <label className="fl">Base position</label>
              <select className="sel" value={posMode} disabled={!scan || busy} onChange={(e) => { const m = e.target.value as PosMode; setPosMode(m); if (scan) fillBase(scan, m); }}>
                <option value="rinex" disabled={!scan?.base_header}>RINEX header</option>
                <option value="file" disabled={scan?.base_coordinates?.lat == null}>BaseCoordinates.txt</option>
                <option value="manual">Known point (type it)</option>
              </select>
              <div className="g3">
                <Field label="Latitude" unit="°" value={lat} onChange={setLat} disabled={!scan || busy || posMode !== "manual"} />
                <Field label="Longitude" unit="°" value={lon} onChange={setLon} disabled={!scan || busy || posMode !== "manual"} />
                <Field label="Height" unit="m" value={hgt} onChange={setHgt} disabled={!scan || busy || posMode !== "manual"} />
              </div>
              {scan && posMode === "rinex" ? <div className="warn"><AlertTriangle size={14} />Approximate position · set a known point if you have one</div> : null}
            </section>
          </div>
        ) : (
          <div className="lp">
            <section className="cd kv">
              <div className="h"><h4>Geotagging</h4>{geo ? <span className="chip g">Done</span> : null}</div>
              {geo ? (
                <>
                  <div><span>Photos tagged</span><b className="blue">{geo.tagged.toLocaleString()} · {fmtBytes(photoBytes * (geo.tagged / Math.max(1, geo.photos)))}</b></div>
                  <div><span>Camera events</span><b>{geo.events.toLocaleString()}</b></div>
                  <div><span>EXIF details</span><b>{geo.exif ? "Written to photo copies" : "Not written"}</b></div>
                  <div><span>Saved in</span><b className="path" title={geo.images_dir}>{geo.images_dir}</b></div>
                </>
              ) : (
                <>
                  <div><span>Photos</span><b>{(check?.photos ?? scan?.image_count ?? 0).toLocaleString()} · {fmtBytes(photoBytes)}</b></div>
                  <div><span>Camera events</span><b>{check ? check.events.toLocaleString() : "—"}</b></div>
                  <div><span>EXIF details</span><b>Written to photo copies</b></div>
                </>
              )}
            </section>
            <section className="cd tcard">
              <h4>Photos and events</h4>
              <div className="ms">
                <span>Missed photos</span>
                <select className="sel sm" value={missed} onChange={(e) => setMissed(e.target.value as Missed)} disabled={!!geo || busy}>
                  <option value="none">None (not tagged)</option>
                  <option value="interpolate">Interpolate</option>
                  <option value="delete">Delete from results</option>
                </select>
              </div>
              {checking ? <p className="s">Checking photos, clicks and events…</p> : check ? (
                <PhotoTree groups={groups} total={check.photos} selectedKey={selected} onSelect={setSelected} initialOpen={[]} />
              ) : null}
            </section>
          </div>
        )}

        <div className="mp">
          <TrackMap track={track} dots={dots} base={base} selectedKey={selected} style={mapStyle} onSelect={(k) => photoByName.has(k) && setSelected(k)} />
          <div className="mstyle">
            <button type="button" className={mapStyle === "streets" ? "on" : ""} onClick={() => setMapStyle("streets")}>Map</button>
            <button type="button" className={mapStyle === "satellite" ? "on" : ""} onClick={() => setMapStyle("satellite")}>Satellite</button>
          </div>
          {track.length ? (
            <div className="legend">
              <span><i style={{ background: "#22c55e" }} />Fix</span><span><i style={{ background: "#f59e0b" }} />Float</span><span><i style={{ background: "#ef4444" }} />Single</span>
              {step === "geotag" ? <span><i style={{ background: TAGGED }} />Geotagged</span> : null}
            </div>
          ) : (
            <div className="empty"><span><MapPin size={22} /></span><b>{scan ? "Ready to process" : "Flight track shows here"}</b><i>{scan ? "The flight track shows here after Process GPS" : "After the GPS step is done"}</i></div>
          )}
          {step === "gps" && gps && !running ? (
            <div className="rcard">
              <div className="rl">Event fix</div>
              <div className="rv">{pct(gps.events_fix_percent)}</div>
              <div className="rb"><i style={{ width: `${gps.events_fix_percent ?? 0}%` }} /></div>
              <div className="rr"><span>Float</span><b>{pct(gps.events_float_percent)}</b></div>
              <div className="rr"><span>Single</span><b>{pct(gps.events_single_percent)}</b></div>
              <div className="rr"><span>Events</span><b>{gps.events.toLocaleString()}</b></div>
              <div className="rr"><span>Flight</span><b>{fmtDur(gps.duration_sec)}</b></div>
              {gps.seconds != null ? <div className="rr"><span>Took</span><b>{fmtDur(gps.seconds)}</b></div> : null}
              <div className="files">
                <button type="button" onClick={() => open(gps.pos_file)}><FileText size={14} />{fileName(gps.pos_file)}</button>
                {gps.events_file ? <button type="button" onClick={() => open(gps.events_file)}><FileText size={14} />{fileName(gps.events_file)}</button> : null}
                <button type="button" className="of" onClick={() => open(gps.output_dir)}><Folder size={14} />Open output folder</button>
              </div>
            </div>
          ) : null}
          {step === "geotag" && geo ? (
            <div className="rcard gd">
              <div className="h"><span><Check size={14} /></span><b>Geotagging done</b></div>
              <div className="g">
                <div><b className="blue">{geo.tagged}</b><span>Tagged</span></div>
                <div><b className="vio">{geo.estimated}</b><span>Interpolated</span></div>
                <div><b className="red">{geo.exif_errors ?? 0}</b><span>Failed</span></div>
              </div>
              <div className="rr"><span>Skipped (ground)</span><b>{geo.skipped.ground}</b></div>
              <div className="rr"><span>Took</span><b>{fmtDur(geo.seconds)}</b></div>
            </div>
          ) : null}
          {sel && step === "geotag" ? (
            <PhotoDetail
              photo={sel}
              position={`${selIdx + 1} of ${selGroup?.items.length ?? 0} ${(selGroup?.label ?? "").toLowerCase()}`}
              onPrev={() => moveSel(-1)}
              onNext={() => moveSel(1)}
              onClose={() => setSelected(null)}
              onShowInFolder={() => open(sel.path)}
              removed={removed.has(sel.key)}
              onToggleRemove={geo ? undefined : () => toggleRemove(sel.key)}
              locked={busy}
            />
          ) : null}
        </div>

        <div className="bb">
          {error ? (
            <span className="err"><AlertTriangle size={16} />{error}</span>
          ) : running ? (
            <>
              <span className="spin" />
              <b>{running === "gps" ? "Processing GPS" : "Geotagging"}</b>
              <span className="mu ell">{job?.progress.text ?? ""}</span>
              <div className="pg"><i style={{ width: `${frac * 100}%` }} /></div>
              <b className="blue">{Math.round(frac * 100)}%</b>
              <span className="mu">{fmtDur(job?.elapsed)}</span>
            </>
          ) : step === "gps" ? (
            gps ? (
              <span className="okline"><CheckCircle2 size={16} /><b>GPS done</b><span>· {gps.events.toLocaleString()} photo events · .pos and .event_pos saved</span></span>
            ) : scan ? (
              <span className={scan.ready ? "okline" : "mu"}>{scan.ready ? <><CheckCircle2 size={16} /><b>All files found</b><span>· base {total.toFixed(3)} m · {scan.image_count} photos</span></> : <><Info size={16} />Some files are missing in this folder</>}</span>
            ) : (
              <span className="mu"><Info size={16} />Choose the flight folder to start</span>
            )
          ) : geo ? (
            <span className="okline"><CheckCircle2 size={16} /><b>Geotagging done</b><span>· {geo.tagged} photos tagged</span></span>
          ) : (
            <>
              <button type="button" className="bd ghost" onClick={() => setStep("gps")}><ArrowLeft size={15} />Back</button>
              <span className="mu">{estimate != null ? `Estimated time about ${fmtDur(estimate)}` : ""}{check ? ` · ${tagTarget} photos will be geotagged` : ""}</span>
            </>
          )}
          <span className="sp" />
          {running ? (
            <button type="button" className="bd stop" onClick={() => void stopJob()}>Stop</button>
          ) : step === "gps" ? (
            <>
              <button type="button" className={`bd ghost gear ${ppk.saved ? "set" : ""}`} aria-label="Processing settings" title={ppk.saved ? "Processing settings (changed)" : "Processing settings"} onClick={() => setSetOpen(true)} disabled={busy}><Settings2 size={17} />Settings</button>
              {gps ? <button type="button" className="bd ghost" onClick={() => void runGps()} disabled={!canGps}>Run again</button> : null}
              {gps ? (
                <button type="button" className="bd p" onClick={() => void goGeotag()}>Next · Geotag<ArrowRight size={15} /></button>
              ) : (
                <button type="button" className="bd p" onClick={() => void runGps()} disabled={!canGps}>Process GPS</button>
              )}
            </>
          ) : geo ? (
            <>
              <button type="button" className="bd ghost" onClick={() => open(geo.images_dir)}>Open folder</button>
              <button type="button" className="bd ghost" onClick={() => open(geo.output_dir)}>CSV files</button>
              <button type="button" className="bd p" onClick={() => void useInProject()} disabled={linking}>{linking ? "Adding…" : "Use photos in project"}<ArrowRight size={15} /></button>
            </>
          ) : (
            <button type="button" className="bd p" onClick={() => void runGeotag()} disabled={!check || busy || !tagTarget}>Start geotagging</button>
          )}
        </div>
      {setOpen ? <PpkSettingsDialog scope="ideaforge" fixedOutput onClose={() => setSetOpen(false)} onSaved={(v, saved) => setPpk({ s: v, saved })} /> : null}
      </div>
    </div>,
    host,
  );
}

const PLACEHOLDER_ITEMS = [
  { key: "rover", label: "Drone log", detail: ".ubx" },
  { key: "clicks", label: "Clicks", detail: ".clicks.csv" },
  { key: "images", label: "Photos", detail: ".JPG" },
  { key: "base_obs", label: "Base RINEX", detail: ".obs / .26o" },
  { key: "base_nav", label: "Navigation", detail: ".nav / .26P" },
].map((x) => ({ ...x, ok: false, required: false, files: [] as string[] }));

function Field({ label, unit, value, onChange, disabled }: { label: string; unit: string; value: string; onChange: (v: string) => void; disabled?: boolean }) {
  return (
    <label className="fld">
      <span className="fl">{label}</span>
      <span className={`in ${disabled ? "off" : ""}`}>
        <input value={value} onChange={(e) => onChange(e.target.value)} disabled={disabled} inputMode="decimal" placeholder="—" />
        <em>{unit}</em>
      </span>
    </label>
  );
}
