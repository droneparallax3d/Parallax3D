// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import { AlertTriangle, ArrowRight, Check, FileText, Folder, MapPin, Plus, Radio, Settings2, X } from "lucide-react";
import PpkSettingsDialog, { readPpk, toBackend } from "./PpkSettings";
import { browseClicksCsvNative, browseGnssFileNative, browseImagesFolderNative } from "../../shared/api/client";
import { runAction } from "../../actions/registry";
import type { ProjectInfo } from "../../actions/types";
import type { GeotagMatch, GeotagPreview, ImageScanItem } from "../../shared/types";
import { gnssKinematic, gnssStaticPrepare, gnssTrajectory, type GnssKinematicResult, type GnssStaticPrepare } from "../../gnss/api";
import { geotagApply, geotagPreview, scanImages } from "../../geotag/api";
import { fileName, fmtBytes, fmtDur, parentDir, pct, reveal, type TrackPoint } from "./api";
import TrackMap, { type MapDot, type MapStyle } from "./TrackMap";
import { PhotoDetail, PhotoTree, type TreeGroup, type TreePhoto } from "./PhotoTree";

type Props = {
  top: ReactNode;
  mapStyle: MapStyle;
  mapTools: ReactNode;
  onNotice: (text: string, bad?: boolean) => void;
  onProject: (project: ProjectInfo) => void;
  /** The project that is open: geotagged photos are written straight into it. */
  project?: ProjectInfo | null;
  onOutputDir: (dir: string | null) => void;
};

type PosMode = "rinex" | "manual";
type Gps = GnssKinematicResult & { points: TrackPoint[]; seconds: number; start: string | null; end: string | null; fix: number | null; float: number | null };
type Applied = { written: number; errors: number; images_dir: string | null; geo_txt: string | null; project_path?: string; dataset_name?: string; seconds: number };

const TAGGED = "#2563eb";
const num = (v: string) => (v.trim() === "" ? NaN : Number(v));
const f = (v: number | null | undefined, d: number) => (v == null || !isFinite(v) ? "" : v.toFixed(d));

/** Drone data -> Custom: the user's own rover / base files, then clicks + photos, in the page. */
export default function CustomFlow({ top, mapStyle, mapTools, onNotice, onProject, project, onOutputDir }: Props) {
  const alive = useRef(true);
  useEffect(() => {
    alive.current = true;
    return () => {
      alive.current = false;
    };
  }, []);
  const [error, setError] = useState<string | null>(null);

  // ---- step 1 ----
  const [rover, setRover] = useState("");
  const [base, setBase] = useState("");
  const [prep, setPrep] = useState<GnssStaticPrepare | null>(null);
  const [preparing, setPreparing] = useState(false);
  const [rAnt, setRAnt] = useState("0");
  const [rOff, setROff] = useState("0");
  const [bAnt, setBAnt] = useState("");
  const [bOff, setBOff] = useState("0");
  const [posMode, setPosMode] = useState<PosMode>("rinex");
  const [lat, setLat] = useState("");
  const [lon, setLon] = useState("");
  const [hgt, setHgt] = useState("");
  const [gps, setGps] = useState<Gps | null>(null);
  const [gpsBusy, setGpsBusy] = useState(false);
  const [setOpen, setSetOpen] = useState(false);
  const [ppk, setPpk] = useState(() => readPpk("custom"));
  const [step1Open, setStep1Open] = useState(true);

  // ---- step 2 ----
  const [clicks, setClicks] = useState("");
  const [photosDir, setPhotosDir] = useState("");
  const [scan, setScan] = useState<ImageScanItem[] | null>(null);
  const [preview, setPreview] = useState<GeotagPreview | null>(null);
  const [loading, setLoading] = useState(false);
  const [removed, setRemoved] = useState<Set<string>>(new Set());
  const [selected, setSelected] = useState<string | null>(null);
  const [tagBusy, setTagBusy] = useState(false);
  const [applied, setApplied] = useState<Applied | null>(null);
  const [opening, setOpening] = useState(false);
  const [clock, setClock] = useState(0);

  useEffect(() => {
    if (!gpsBusy && !tagBusy && !loading) return;
    const t0 = Date.now();
    setClock(0);
    const id = window.setInterval(() => setClock((Date.now() - t0) / 1000), 500);
    return () => window.clearInterval(id);
  }, [gpsBusy, tagBusy, loading]);

  // Rover / base chosen: what they are, navigation found by itself, base header position.
  useEffect(() => {
    if (!rover && !base) {
      setPrep(null);
      return;
    }
    let live = true;
    setPreparing(true);
    setError(null);
    gnssStaticPrepare({ receiver: rover || null, reference: base || null, convert: true })
      .then((p) => {
        if (!live) return;
        setPrep(p);
        const st = p.reference?.station;
        if (st) {
          setBAnt(f(st.antenna_height, 3));
          if (posMode === "rinex" && st.has_position) {
            setLat(f(st.lat, 9));
            setLon(f(st.lon, 9));
            setHgt(f(st.height, 4));
          }
        }
        const rs = p.receiver?.station;
        if (rs && rs.antenna_height) setRAnt(f(rs.antenna_height, 3));
      })
      .catch((e) => live && setError(e instanceof Error ? e.message : "Could not read the files"))
      .finally(() => live && setPreparing(false));
    return () => {
      live = false;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [rover, base]);

  async function pickRover() {
    const r = await browseGnssFileNative("Rover (drone) GNSS log", "raw");
    if (r?.path) { setRover(r.path); setGps(null); }
    else if (!window.pywebview?.api) onNotice("The file picker needs the desktop app window.", true);
  }
  async function pickBase() {
    const r = await browseGnssFileNative("Base RINEX observation", "obs");
    if (r?.path) { setBase(r.path); setGps(null); }
    else if (!window.pywebview?.api) onNotice("The file picker needs the desktop app window.", true);
  }

  const navs = prep?.navigation ?? [];
  const roverObs = prep?.receiver?.obs_file ?? null;
  const rTotal = (num(rAnt) || 0) + (num(rOff) || 0);
  const bTotal = (num(bAnt) || 0) + (num(bOff) || 0);
  const baseOk = [lat, lon, hgt, bAnt, bOff, rAnt, rOff].every((v) => isFinite(num(v)));
  const canGps = !!roverObs && !!base && baseOk && !gpsBusy && !preparing;

  async function runGps() {
    if (!canGps || !roverObs) return;
    setGpsBusy(true);
    setError(null);
    const t0 = Date.now();
    try {
      const res = await gnssKinematic({
        rover_obs: roverObs, base_obs: base, nav_files: navs.map((n) => n.path),
        output_dir: ppk.saved ? (ppk.s.folderMode === "selected" && ppk.s.folder ? ppk.s.folder : parentDir(rover)) : prep?.output_dir ?? null,
        output_name: (ppk.saved && ppk.s.fileName.trim().replace(/\.pos$/i, "")) || (prep?.output_name ?? null),
        settings: toBackend(ppk.s, ppk.saved),
        base_lat: num(lat), base_lon: num(lon), base_alt: num(hgt), base_antenna_height: bTotal, rover_antenna_height: rTotal,
      });
      const tr = await gnssTrajectory({ pos_path: res.pos_file }).catch(() => null);
      if (!alive.current) return;
      setGps({
        ...res,
        points: (tr?.points ?? []).map((p) => ({ lat: p.lat, lon: p.lon, q: p.quality, alt: p.alt })),
        seconds: (Date.now() - t0) / 1000, start: tr?.start_time ?? null, end: tr?.end_time ?? null,
        fix: tr?.fix_percent ?? res.fix_percent ?? null, float: tr?.float_percent ?? null,
      });
      onOutputDir(res.output_dir);
      setStep1Open(true);
      onNotice(`GPS done · fix ${pct(res.fix_percent ?? tr?.fix_percent)}`);
      res.ppk_warnings?.forEach((w) => onNotice(w, true));
    } catch (e) {
      setError(e instanceof Error ? e.message : "Processing failed");
    } finally {
      if (alive.current) setGpsBusy(false);
    }
  }

  // ---- step 2 ----
  async function pickClicks() {
    const r = await browseClicksCsvNative("Camera clicks file (clicks.csv)", photosDir || undefined);
    if (r?.path) { setClicks(r.path); setPreview(null); setApplied(null); }
  }
  async function pickPhotos() {
    const r = await browseImagesFolderNative("Photos folder");
    const folder = r ? r.images_path || `${r.project_path}\\${r.dataset_name}` : "";
    if (folder) { setPhotosDir(folder); setScan(null); setPreview(null); setApplied(null); setRemoved(new Set()); }
    else if (!window.pywebview?.api) onNotice("The folder picker needs the desktop app window.", true);
  }

  async function loadPhotos() {
    if (!photosDir || !gps) return;
    setLoading(true);
    setError(null);
    try {
      const s = await scanImages({ folder: photosDir });
      if (!s.count) throw new Error("No photos in this folder.");
      const clk = clicks || s.sidecars.clicks_csv || "";
      if (!clicks && s.sidecars.clicks_csv) setClicks(s.sidecars.clicks_csv);
      const p = await geotagPreview({ images_folder: photosDir, image_paths: s.images.map((i) => i.path), clicks_csv_path: clk, pos_path: gps.pos_file, max_delta_sec: 5 });
      if (!alive.current) return;
      setScan(s.images);
      setPreview(p);
      setStep1Open(false);
      onNotice(`${p.stats.matched} of ${p.stats.images} photos matched`);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not match the photos");
    } finally {
      if (alive.current) setLoading(false);
    }
  }

  const sizeOf = useMemo(() => new Map((scan ?? []).map((i) => [i.path, i.file_size ?? 0])), [scan]);
  const totalBytes = useMemo(() => (scan ?? []).reduce((a, i) => a + (i.file_size ?? 0), 0), [scan]);
  const ex = preview?.exclusions;
  const setAside = useMemo(() => new Map((ex?.items ?? []).map((i) => [i.path, i.reason])), [ex]);
  const matches = preview?.matched ?? [];
  const active = matches.filter((m) => !removed.has(m.path) && !setAside.has(m.path));

  const matchRow = (m: GeotagMatch): [string, string][] => [
    ["Camera time", m.image_time || "—"],
    ["Click", `#${m.click_index}${m.click_time ? ` · ${m.click_time}` : ""}`],
    ["Latitude", m.lat.toFixed(9)],
    ["Longitude", m.lon.toFixed(9)],
    ["Height", `${m.alt.toFixed(4)} m`],
    ["Yaw / Pitch / Roll", m.yaw != null ? `${m.yaw.toFixed(1)}° / ${m.pitch?.toFixed(1)}° / ${m.roll?.toFixed(1)}°` : "—"],
    ["File", fmtBytes(sizeOf.get(m.path) ?? 0)],
  ];
  const groups: TreeGroup[] = useMemo(() => {
    if (!preview) return [];
    const tagged = !!applied;
    const mk = (m: GeotagMatch, status: string, color: string): TreePhoto => ({ key: m.path, name: m.name, path: m.path, group: "", status, statusColor: color, rows: matchRow(m) });
    const live = matches.filter((m) => !removed.has(m.path));
    const ground = live.filter((m) => setAside.get(m.path) === "ground");
    const other = live.filter((m) => setAside.has(m.path) && setAside.get(m.path) !== "ground");
    const ok = live.filter((m) => !setAside.has(m.path));
    const unmatchedLive = preview.unmatched_images.filter((u) => !removed.has(u.path));
    const groundUn = unmatchedLive.filter((u) => setAside.get(u.path) === "ground").map((u): TreePhoto => ({
      key: u.path, name: u.name, path: u.path, group: "", status: "Ground test shot · not tagged", statusColor: "#6b7383",
      rows: [["Camera time", u.image_time ?? "—"], ["File", fmtBytes(sizeOf.get(u.path) ?? 0)]],
    }));
    const missed = unmatchedLive.filter((u) => setAside.get(u.path) !== "ground").map((u): TreePhoto => ({
      key: u.path, name: u.name, path: u.path, group: "", status: `Missed · ${u.reason.replace(/_/g, " ")}`, statusColor: "#b42318",
      rows: [["Camera time", u.image_time ?? "—"], ["Nearest click", u.nearest_delta_sec != null ? `${u.nearest_delta_sec.toFixed(1)} s away` : "—"], ["File", fmtBytes(sizeOf.get(u.path) ?? 0)]],
    }));
    const removedItems = [...matches.filter((m) => removed.has(m.path)).map((m) => mk(m, "Removed by you", "#6b7383")),
      ...preview.unmatched_images.filter((u) => removed.has(u.path)).map((u): TreePhoto => ({ key: u.path, name: u.name, path: u.path, group: "", status: "Removed by you", statusColor: "#6b7383", rows: [["File", fmtBytes(sizeOf.get(u.path) ?? 0)]] }))];
    const g: TreeGroup[] = [
      { id: "ok", label: tagged ? "Geotagged" : "Matched", color: tagged ? TAGGED : "#22c55e", items: ok.map((m) => mk(m, tagged ? "Tagged" : "Matched", tagged ? TAGGED : "#16803c")) },
      { id: "missed", label: "Missed", color: "#ef4444", items: missed },
      { id: "ground", label: tagged ? "Ground test shots · skipped" : "Ground test shots", color: "#9aa3b2", items: [...ground.map((m) => mk(m, "Ground test shot · not tagged", "#6b7383")), ...groundUn] },
    ];
    if (other.length) g.push({ id: "aside", label: "Duplicate / no position", color: "#9aa3b2", items: other.map((m) => mk(m, `Set aside · ${(setAside.get(m.path) || "").replace(/_/g, " ")}`, "#6b7383")) });
    g.push({ id: "removed", label: "Removed by you", icon: "removed", items: removedItems });
    g.push({ id: "extra", label: "Extra events (no photo)", icon: "extra", items: [], count: preview.orphan_clicks.length });
    return g;
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [preview, removed, applied, setAside, sizeOf]);

  const flat = groups.flatMap((g) => g.items);
  const sel = selected ? flat.find((p) => p.key === selected) ?? null : null;
  const selGroup = sel ? groups.find((g) => g.items.some((p) => p.key === sel.key)) : null;
  const selIdx = sel && selGroup ? selGroup.items.findIndex((p) => p.key === sel.key) : -1;
  const moveSel = (d: number) => {
    if (!selGroup || selIdx < 0) return;
    const n = selGroup.items.length;
    setSelected(selGroup.items[(selIdx + d + n) % n].key);
  };
  const toggleRemove = (key: string) =>
    setRemoved((prev) => {
      const next = new Set(prev);
      if (next.has(key)) next.delete(key);
      else next.add(key);
      return next;
    });

  async function runGeotag() {
    if (!active.length || !photosDir) return;
    setTagBusy(true);
    setError(null);
    setSelected(null);
    const t0 = Date.now();
    try {
      const folderName = fileName(photosDir) || "photos";
      // An open project: the tagged photos go into its own images folder. Otherwise beside the photos folder.
      const out = project?.root ? project.root : `${parentDir(photosDir)}\\${folderName}_Geotagged`;
      const r = await geotagApply({
        matches: active.map((m) => ({ path: m.path, lat: m.lat, lon: m.lon, alt: m.alt, name: m.name, click_index: m.click_index, click_time: m.click_time, image_time: m.image_time, delta_sec: m.delta_sec, yaw: m.yaw, pitch: m.pitch, roll: m.roll })),
        copy_tagged: true, output_dataset_dir: out, write_geotxt: true, time_alignment: preview?.time_alignment ?? null,
      });
      if (!alive.current) return;
      setApplied({ written: r.written, errors: r.errors.length, images_dir: r.images_dir ?? out, geo_txt: r.geo_txt, project_path: r.project_path, dataset_name: r.dataset_name, seconds: (Date.now() - t0) / 1000 });
      onOutputDir(r.images_dir ?? out);
      if (r.limit) onNotice(`${r.limit.message}`, true);
      else onNotice(`Geotagging done · ${r.written} photos tagged`);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Geotagging failed");
    } finally {
      if (alive.current) setTagBusy(false);
    }
  }

  async function useInProject() {
    if (!applied?.project_path || !applied.dataset_name) {
      onNotice("The tagged photos are saved; open them from Dashboard → Open project.", true);
      return;
    }
    setOpening(true);
    try {
      const r = await runAction("open_project", { project_path: applied.project_path, dataset_name: applied.dataset_name });
      onProject(r.project);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not open the project", true);
    } finally {
      if (alive.current) setOpening(false);
    }
  }

  const open = (p?: string | null) => p && void reveal(p).catch((e) => onNotice(e instanceof Error ? e.message : "Could not open", true));

  // ---- map ----
  const baseMark = isFinite(num(lat)) && isFinite(num(lon)) && lat && lon ? { lat: num(lat), lon: num(lon), label: `Base${prep?.reference ? ` · ${prep.reference.name}` : ""}` } : null;
  const dots: MapDot[] = useMemo(
    () =>
      (preview?.matched ?? [])
        .filter((m) => !removed.has(m.path))
        .map((m) => ({ key: m.path, lat: m.lat, lon: m.lon, label: m.name, color: setAside.has(m.path) ? "#9aa3b2" : applied ? TAGGED : "#16a34a" })),
    [preview, removed, setAside, applied],
  );

  const busy = gpsBusy || tagBusy || loading || preparing;
  const step2 = !!gps;

  return (
    <div className="p3-pk-body">
      <aside className="p3-pk-left">
        {top}
        <div className="scr">
          {/* ---------- step 1 ---------- */}
          <div className="sh">
            <i className={gps ? "dn" : ""}>{gps ? <Check size={13} /> : 1}</i>Processing
            {gps ? <span className="chipd">{step1Open ? `Done · ${fmtDur(gps.seconds)}` : `Fix ${pct(gps.fix)}`}</span> : !rover || !base ? <span className="hint">Add your files</span> : null}
            {gps ? <button type="button" className="lnk" onClick={() => setStep1Open((v) => !v)}>{step1Open ? "Hide" : "Show"}</button> : null}
          </div>
          {gps && step1Open ? (
            <>
              <div className="res">
                <div className="top">
                  <div><div className="big">{(gps.fix ?? 0).toFixed(1)}<small>%</small></div><div className="lbl">Fix solution</div></div>
                  <div className="meta">{gps.epoch_count.toLocaleString()} epochs<br />{gps.events_count != null ? `${gps.events_count} photo events` : "No photo events"}<br />{gps.events_fix_percent != null ? `Event fix ${pct(gps.events_fix_percent)}` : ""}</div>
                </div>
                <div className="bar"><i style={{ width: `${gps.fix ?? 0}%`, background: "#22c55e" }} /><i style={{ width: `${gps.float ?? 0}%`, background: "#f59e0b" }} /><i style={{ width: `${Math.max(0, 100 - (gps.fix ?? 0) - (gps.float ?? 0))}%`, background: "#ef4444" }} /></div>
              </div>
              <button type="button" className="ofile" onClick={() => open(gps.pos_file)}><FileText size={15} />{fileName(gps.pos_file)}</button>
              {gps.events_file ? <button type="button" className="ofile" onClick={() => open(gps.events_file)}><FileText size={15} />{fileName(gps.events_file)}</button> : null}
              <button type="button" className="ofo" onClick={() => open(gps.output_dir)}><Folder size={14} />Open output folder</button>
            </>
          ) : !gps ? (
            <>
              <div className="card">
                {rover ? <FileRow name={fileName(rover)} sub={prep?.receiver?.converted ? `RINEX ready: ${fileName(prep.receiver.obs_file)}` : undefined} onChange={() => void pickRover()} onClear={() => { setRover(""); }} /> : <AddBox title="Add rover file" sub="Drone · .ubx · .obs / .26o · RINEX" onClick={() => void pickRover()} />}
                <div className="r3"><In label="Antenna" unit="m" value={rAnt} set={setRAnt} off={!rover} /><In label="Offset" unit="m" value={rOff} set={setROff} off={!rover} /><In label="Total" unit="m" value={rover ? rTotal.toFixed(3) : ""} off ro /></div>
              </div>
              <div className="card">
                {base ? <FileRow name={fileName(base)} onChange={() => void pickBase()} onClear={() => { setBase(""); }} /> : <AddBox title="Add base file" sub="Base · .obs / .26o · RINEX · CORS" onClick={() => void pickBase()} />}
                <div className="r3"><In label="Antenna" unit="m" value={bAnt} set={setBAnt} off={!base} /><In label="Offset" unit="m" value={bOff} set={setBOff} off={!base} /><In label="Total" unit="m" value={base ? bTotal.toFixed(3) : ""} off ro /></div>
                <select className="sel" value={posMode} disabled={!base} onChange={(e) => {
                  const m = e.target.value as PosMode;
                  setPosMode(m);
                  const st = prep?.reference?.station;
                  if (m === "rinex" && st?.has_position) { setLat(f(st.lat, 9)); setLon(f(st.lon, 9)); setHgt(f(st.height, 4)); }
                }}>
                  <option value="rinex">{base ? "Base position · RINEX header" : "Base position · after adding base file"}</option>
                  <option value="manual">Base position · known point</option>
                </select>
                <div className="r3"><In label="Lat" unit="°" value={lat} set={setLat} off={!base || posMode !== "manual"} /><In label="Lon" unit="°" value={lon} set={setLon} off={!base || posMode !== "manual"} /><In label="Height" unit="m" value={hgt} set={setHgt} off={!base || posMode !== "manual"} /></div>
                {base && posMode === "rinex" ? <div className="warn"><AlertTriangle size={13} />Approximate position · set a known point if you have one</div> : null}
              </div>
              <div className="card">
                <div className="nv">
                  <span className="sat"><Radio size={17} /></span>
                  <div><b>{navs.length ? navs.map((n) => n.name).slice(0, 2).join(", ") + (navs.length > 2 ? ` +${navs.length - 2}` : "") : "Navigation"}</b><i>{navs.length ? "Found automatically" : preparing ? "Looking…" : "Detected automatically from your files"}</i></div>
                  <span className={`achip ${navs.length ? "" : "w"}`}>{navs.length ? <>Auto-detected <Check size={12} /></> : "Auto"}</span>
                </div>
              </div>
              {prep?.warnings.length ? <div className="warn"><AlertTriangle size={13} />{prep.warnings[0]}</div> : null}
            </>
          ) : null}

          {/* ---------- step 2 ---------- */}
          {step2 ? (
            <>
              <div className="sh s2">
                <i className={applied ? "dn" : ""}>{applied ? <Check size={13} /> : 2}</i>Geotagging
                {applied ? <span className="chipd">Done · {fmtDur(applied.seconds)}</span> : preview ? <span className="chipd">Photos ready</span> : <span className="hint">Add your photos</span>}
              </div>
              {!preview ? (
                <>
                  <div className="card">
                    <div className="ct"><b>Clicks file</b><span className="opt">Optional</span></div>
                    {clicks ? <FileRow name={fileName(clicks)} onChange={() => void pickClicks()} onClear={() => setClicks("")} /> : <AddBox title="Add clicks.csv" sub=".csv · .clicks" onClick={() => void pickClicks()} />}
                  </div>
                  <div className="card">
                    <div className="ct"><b>Photos folder</b><span className="req">Required</span></div>
                    {photosDir ? <FileRow name={photosDir} folder onChange={() => void pickPhotos()} onClear={() => setPhotosDir("")} /> : <AddBox title="Choose photos folder" sub=".JPG · .JPEG" folder onClick={() => void pickPhotos()} />}
                  </div>
                </>
              ) : (
                <>
                  <div className="card kvl">
                    {applied ? (
                      <>
                        <div><span>Photos tagged</span><b className="blue">{applied.written} · {fmtBytes(active.reduce((a, m) => a + (sizeOf.get(m.path) ?? 0), 0))}</b></div>
                        <div><span>Camera events</span><b>{preview.stats.clicks.toLocaleString()}</b></div>
                        <div><span>EXIF details</span><b>Written to photo copies</b></div>
                        <div><span>Saved in</span><b className="path" title={applied.images_dir ?? ""}>{applied.images_dir}</b></div>
                      </>
                    ) : (
                      <>
                        <div><span>Photos</span><b>{preview.stats.images.toLocaleString()} · {fmtBytes(totalBytes)}</b></div>
                        <div><span>Camera events</span><b>{preview.stats.clicks.toLocaleString()}</b></div>
                        <div><span>Clicks file</span><b className={clicks ? "green" : ""}>{clicks ? <>{fileName(clicks)} <Check size={12} /></> : "None · photo time used"}</b></div>
                        <div><span>EXIF details</span><b>Written to photo copies</b></div>
                      </>
                    )}
                  </div>
                  <div className="card tcard">
                    <div className="ct"><b>Photos and events</b></div>
                    <PhotoTree groups={groups} total={preview.stats.images} selectedKey={selected} onSelect={setSelected} />
                  </div>
                  {applied ? (
                    <div className="two">
                      <button type="button" className="bt" onClick={() => open(applied.images_dir)}>Open folder</button>
                      <button type="button" className="bt" onClick={() => open(applied.geo_txt || applied.images_dir)}>Export CSV</button>
                    </div>
                  ) : null}
                </>
              )}
            </>
          ) : null}
          {error ? <div className="err"><AlertTriangle size={14} /><span>{error}</span><button type="button" onClick={() => setError(null)}><X size={13} /></button></div> : null}
          <div style={{ height: 72 }} />
        </div>
        <div className="stk">
          {busy && !preparing ? (
            <div className="run"><span className="spin" /><b>{gpsBusy ? "Processing GPS" : loading ? "Loading photos" : "Geotagging"}</b><span>{fmtDur(clock)}</span></div>
          ) : !gps ? (
            <div className="sbar">
              <button type="button" className="bt p" onClick={() => void runGps()} disabled={!canGps}>Start processing</button>
              <button type="button" className={`bt gear ${ppk.saved ? "set" : ""}`} aria-label="Processing settings" title={ppk.saved ? "Processing settings (changed)" : "Processing settings"} onClick={() => setSetOpen(true)}><Settings2 size={18} /></button>
            </div>
          ) : !preview ? (
            <button type="button" className="bt p" onClick={() => void loadPhotos()} disabled={!photosDir}>Upload photos</button>
          ) : !applied ? (
            <button type="button" className="bt p" onClick={() => void runGeotag()} disabled={!active.length}>Start geotagging · {active.length} photos</button>
          ) : (
            <button type="button" className="bt p" onClick={() => void useInProject()} disabled={opening}>{opening ? "Opening…" : "Use photos in project"}<ArrowRight size={15} /></button>
          )}
        </div>
      </aside>

      <div className="p3-pk-map">
        <TrackMap track={gps?.points ?? []} dots={dots} base={baseMark} selectedKey={selected} style={mapStyle} onSelect={(k) => flat.some((p) => p.key === k) && setSelected(k)} />
        {mapTools}
        {gps ? (
          <>
            <div className="chip file"><FileText size={15} />{fileName(gps.pos_file)}</div>
            <div className="legend"><span><i style={{ background: "#22c55e" }} />Fix {pct(gps.fix)}</span><span><i style={{ background: "#f59e0b" }} />Float {pct(gps.float)}</span>{preview ? <span><i style={{ background: applied ? TAGGED : "#16a34a" }} />{applied ? "Geotagged" : "Photo event"}</span> : null}</div>
            <div className="stat">
              <span>{gps.start && gps.end ? `${gps.start} – ${gps.end} (GPST)` : ""}</span>
              <span className="c g">FIX {pct(gps.fix)}</span><span className="c a">FLOAT {pct(gps.float)}</span>
              <span className="c r">SINGLE {pct(Math.max(0, 100 - (gps.fix ?? 0) - (gps.float ?? 0)))}</span>
            </div>
          </>
        ) : (
          <div className="empty"><span><MapPin size={22} /></span><b>No track yet</b><i>Add the rover and base files to begin</i></div>
        )}
        {applied ? (
          <div className="rcard gd">
            <div className="h"><span><Check size={14} /></span><b>Geotagging done</b></div>
            <div className="g"><div><b className="blue">{applied.written}</b><span>Tagged</span></div><div><b className="red">{applied.errors}</b><span>Failed</span></div><div><b>{groups.find((g) => g.id === "ground")?.items.length ?? 0}</b><span>Ground</span></div></div>
            <div className="rr"><span>Took</span><b>{fmtDur(applied.seconds)}</b></div>
          </div>
        ) : null}
        {sel ? (
          <PhotoDetail
            photo={sel}
            position={`${selIdx + 1} of ${selGroup?.items.length ?? 0} · ${(selGroup?.label ?? "").toLowerCase()}`}
            onPrev={() => moveSel(-1)}
            onNext={() => moveSel(1)}
            onClose={() => setSelected(null)}
            onShowInFolder={() => open(sel.path)}
            removed={removed.has(sel.key)}
            onToggleRemove={applied ? undefined : () => toggleRemove(sel.key)}
            locked={busy}
          />
        ) : null}
      </div>
      {setOpen ? (
        <PpkSettingsDialog scope="custom" defaultName={prep?.output_name ?? undefined} inputFolder={rover ? parentDir(rover) : undefined} onClose={() => setSetOpen(false)} onSaved={(v, saved) => setPpk({ s: v, saved })} />
      ) : null}
    </div>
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

function FileRow({ name, sub, onChange, onClear, folder }: { name: string; sub?: string; onChange: () => void; onClear: () => void; folder?: boolean }) {
  return (
    <div className="frow">
      {folder ? <Folder size={15} /> : <FileText size={15} />}
      <div><b title={name}>{name}</b>{sub ? <i>{sub}</i> : null}</div>
      <button type="button" className="lnk" onClick={onChange}>Change</button>
      <button type="button" className="clr" aria-label="Remove" onClick={onClear}><X size={14} /></button>
    </div>
  );
}

function In({ label, unit, value, set, off, ro }: { label: string; unit: string; value: string; set?: (v: string) => void; off?: boolean; ro?: boolean }) {
  return (
    <label className={`fi2 ${off ? "off" : ""}`}>
      <b>{label}</b>
      <input value={value} onChange={(e) => set?.(e.target.value)} disabled={off || ro} placeholder="—" inputMode="decimal" />
      <em>{unit}</em>
    </label>
  );
}


