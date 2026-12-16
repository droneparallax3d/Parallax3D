// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useState } from "react";
import { runAction } from "../../actions/registry";
import type { ActionResults, HeightDatumSetting, ProjectInfo, ReportData } from "../../actions/types";
import type { ImageScanItem, ProductScene } from "../../shared/types";
import { readLastStart, readStepTimes } from "../process/runClock";
import { histogram, splitFlights, type Flight } from "./reportData";
import "./report.css";

export type ReportOutput = { id: string; name: string; rel: string; ready: boolean; sub: string };

type Props = {
  project: ProjectInfo;
  scene: ProductScene | null;
  summary: ActionResults["project_run_summary"] | null;
  timing: ActionResults["project_timing"] | null;
  images: ImageScanItem[];
  outputs: ReportOutput[];
  busyRel: string | null;
  onShow: (id: string) => void;
  onReveal: (rel: string) => void;
  onExport: (rel: string) => void;
  onEditGcps: () => void;
  onNotice: (text: string, bad?: boolean) => void;
};

type Tab = "flights" | "cameras" | "gcps" | "accuracy" | "processing" | "outputs";
const TABS: { id: Tab; label: string }[] = [
  { id: "flights", label: "Flights" },
  { id: "cameras", label: "Cameras" },
  { id: "gcps", label: "GCPs" },
  { id: "accuracy", label: "Accuracy" },
  { id: "processing", label: "Processing" },
  { id: "outputs", label: "Outputs" },
];
type Issue = { warn: boolean; title: string; sub: string };

const STAGES: { key: string; label: string; color: string }[] = [
  { key: "dataset", label: "Load photos", color: "#94a3b8" },
  { key: "split", label: "Split", color: "#a5b4c8" },
  { key: "merge", label: "Merge", color: "#b8c2d2" },
  { key: "opensfm", label: "Match & camera solve", color: "#0a64e8" },
  { key: "openmvs", label: "Dense cloud", color: "#8b5cf6" },
  { key: "odm_filterpoints", label: "Clean point cloud", color: "#a78bfa" },
  { key: "odm_dem", label: "DSM / DTM", color: "#f59e0b" },
  { key: "odm_orthophoto", label: "Orthomosaic", color: "#22c55e" },
  { key: "odm_georeferencing", label: "Georeference", color: "#06b6d4" },
  { key: "odm_meshing", label: "Mesh", color: "#d946ef" },
  { key: "mvs_texturing", label: "Texture", color: "#ec4899" },
  { key: "odm_contours", label: "Contours", color: "#14b8a6" },
  { key: "odm_report", label: "Report", color: "#64748b" },
  { key: "odm_postprocess", label: "Finish", color: "#cbd5e1" },
];
// same three groups as the Process screen
const GROUPS = [
  { label: "Initial processing", short: "Initial", keys: ["dataset", "split", "merge", "opensfm"], color: "#0a64e8" },
  { label: "Dense cloud & maps", short: "Dense & maps", keys: ["openmvs", "odm_filterpoints", "odm_dem", "odm_orthophoto"], color: "#8b5cf6" },
  { label: "3D model & report", short: "3D model & report", keys: ["odm_georeferencing", "odm_meshing", "mvs_texturing", "odm_contours", "odm_report", "odm_postprocess"], color: "#22c55e" },
];

// ---------- formatting ----------
const f = (v: number | null | undefined, d = 1) => (v == null || !Number.isFinite(v) ? "—" : v.toFixed(d));
const cnt = (n?: number | null) => (n == null ? "—" : n >= 1e6 ? `${(n / 1e6).toFixed(n >= 1e7 ? 0 : 1)} M` : n >= 1e4 ? `${(n / 1e3).toFixed(0)} k` : n.toLocaleString());
/** metres -> "2.4 cm" / "1.8 m" */
const len = (m?: number | null) => (m == null || !Number.isFinite(m) ? "—" : Math.abs(m) < 1 ? `${(m * 100).toFixed(1)} cm` : `${m.toFixed(2)} m`);
const sgn = (m?: number | null) => (m == null ? "—" : `${m >= 0 ? "+" : "−"}${Math.abs(m) < 1 ? (Math.abs(m) * 100).toFixed(1) : Math.abs(m).toFixed(2)}`);
const dur = (s?: number | null) => {
  if (s == null || !(s > 0)) return "—";
  const h = Math.floor(s / 3600), m = Math.round((s % 3600) / 60);
  return h ? `${h} h ${String(m).padStart(2, "0")} min` : m ? `${m} min` : `${Math.round(s)} s`;
};
const size = (b?: number | null) => (b == null ? "—" : b >= 1073741824 ? `${(b / 1073741824).toFixed(1)} GB` : b >= 1048576 ? `${Math.round(b / 1048576)} MB` : `${Math.max(1, Math.round(b / 1024))} KB`);
const area = (m2?: number | null) => (m2 == null || !(m2 > 0) ? "—" : m2 >= 1e5 ? `${(m2 / 1e6).toFixed(2)} km²` : m2 >= 1e4 ? `${(m2 / 1e4).toFixed(1)} ha` : `${Math.round(m2).toLocaleString()} m²`);
const day = (d: Date | null) => (d ? d.toLocaleDateString(undefined, { day: "numeric", month: "short" }) : "—");
const hm = (d: Date | null) => (d ? d.toLocaleTimeString(undefined, { hour: "2-digit", minute: "2-digit", hour12: false }) : "");
const pct = (a: number, b: number) => (b ? `${((a / b) * 100).toFixed(1)}%` : "—");

function Kpi({ label, value, sub }: { label: string; value: string; sub?: string }) {
  return <div className="st"><span>{label}</span><b>{value}</b><small>{sub ?? " "}</small></div>;
}
function Bars({ rows, unit }: { rows: { label: string; v: number | null; color?: string; text?: string }[]; unit?: string }) {
  const max = Math.max(1e-9, ...rows.map((r) => r.v ?? 0));
  return (
    <>
      {rows.map((r) => (
        <div className="bar2" key={r.label}>
          <span>{r.label}</span>
          <div className="b"><i style={{ width: `${r.v ? Math.max(3, (r.v / max) * 100) : 0}%`, background: r.color }} /></div>
          <em>{r.text ?? (r.v == null ? "—" : `${f(r.v, 1)}${unit ?? ""}`)}</em>
        </div>
      ))}
    </>
  );
}
function Columns({ bars, labels, warnFrom }: { bars: number[]; labels: string[]; warnFrom?: number }) {
  const max = Math.max(1, ...bars);
  return (
    <>
      <div className="cols">{bars.map((v, i) => <div key={i} className={warnFrom != null && i >= warnFrom ? "w" : ""} style={{ height: `${v ? Math.max(3, (v / max) * 100) : 0}%` }} title={String(v)} />)}</div>
      <div className="cl">{labels.map((l, i) => <span key={i}>{l}</span>)}</div>
    </>
  );
}
const Empty = ({ text }: { text: string }) => <div className="emp">{text}</div>;

export default function ReportView(p: Props) {
  const { project, scene, summary, timing, images } = p;
  const [tab, setTab] = useState<Tab>("flights");
  const [compare, setCompare] = useState(false);
  const [data, setData] = useState<ReportData | null>(null);
  const [loading, setLoading] = useState(true);
  const [heights, setHeights] = useState<HeightDatumSetting | null>(null);
  const [cam, setCam] = useState(0);

  useEffect(() => {
    let alive = true;
    const prm = { project_path: project.project_path, dataset_name: project.dataset_name };
    setLoading(true);
    runAction("project_report_data", prm).then((d) => alive && setData(d)).catch(() => alive && setData(null)).finally(() => alive && setLoading(false));
    runAction("get_height_datum", prm).then((h) => alive && setHeights(h)).catch(() => undefined);
    return () => { alive = false; };
  }, [project.project_path, project.dataset_name]);

  const st = data?.stats ?? null;
  const rec = st?.reconstruction_statistics ?? null;
  const q = scene?.quality ?? null;
  const flights = useMemo(() => splitFlights(images, data), [images, data]);
  const total = project.image_count || images.length;
  const solved = rec?.reconstructed_shots_count ?? q?.reconstructed_shots_count ?? null;
  const reproj = rec?.reprojection_error_pixels ?? q?.reprojection_error_pixels ?? null;
  const gsdCm = st?.odm_processing_statistics?.average_gsd ?? (scene?.ortho_info?.width ? (scene.ortho_info.world_width / scene.ortho_info.width) * 100 : null);
  const areaM2 = scene?.dsm_stats?.total_area_m2 ?? (st?.processing_statistics?.area && st.processing_statistics.area > 0 ? st.processing_statistics.area : null);
  const gcpRows = data?.gcp.rows ?? [];
  const gpsRows = data?.gps.rows ?? [];
  const gcpRms = data?.gcp.summary?.all_gcps?.rms ?? null;
  const gcp3d = gcpRms?.total_3d ?? q?.gcp_rms_3d_m ?? null;
  const gpsRms = data?.gps.summary?.accepted_images?.rms ?? data?.gps.summary?.all_images?.rms ?? null;   // GPS outliers left out, like the PDF report
  const gpsBad = gpsRows.filter((r) => r.gps_inlier === false);
  const took = summary?.processing_time.seconds ?? st?.odm_processing_statistics?.total_time ?? null;
  const doneAt = summary?.completed_at.epoch ? new Date(summary.completed_at.epoch * 1000) : null;
  const days = new Set(flights.map((x) => x.start?.toDateString()).filter(Boolean)).size;
  const last = readLastStart(project);
  const sep = project.root.includes("\\") ? "\\" : "/";
  const openSub = (sub: string) => runAction("open_project_folder", { path: `${project.root}${sep}${sub}` }).catch((e) => p.onNotice(e instanceof Error ? e.message : "Could not open the folder", true));

  // ---------- issues (all tabs) ----------
  const issues: Record<Tab, Issue[]> = { flights: [], cameras: [], gcps: [], accuracy: [], processing: [], outputs: [] };
  if (solved != null && total && solved / total < 0.95) issues.flights.push({ warn: true, title: `${total - solved} photos not calibrated`, sub: `${solved} of ${total} photos were placed` });
  flights.forEach((fl) => {
    if (fl.solved != null && fl.photos.length && fl.solved / fl.photos.length < 0.9) issues.flights.push({ warn: true, title: `Flight ${fl.n}: ${fl.photos.length - fl.solved} photos not placed`, sub: `${pct(fl.solved, fl.photos.length)} calibrated` });
  });
  if (rec?.components && rec.components > 1) issues.flights.push({ warn: true, title: `Split into ${rec.components} parts`, sub: "Some photos do not connect to the rest" });
  if (flights.length > 1) issues.flights.push({ warn: false, title: `${flights.length} flights over the same site`, sub: "Found from breaks in photo capture time" });

  const camEntries = Object.entries(st?.camera_errors ?? {});
  const drift = (k: string, a: Record<string, unknown> | undefined, b: Record<string, unknown> | undefined) => {
    const x = Number(a?.[k]), y = Number(b?.[k]);
    return Number.isFinite(x) && Number.isFinite(y) && x !== 0 ? ((y - x) / Math.abs(x)) * 100 : null;
  };
  camEntries.forEach(([name, v]) => {
    const d = drift("focal", v.initial_values ?? undefined, v.optimized_values ?? undefined);
    if (d != null && Math.abs(d) > 5) issues.cameras.push({ warn: true, title: `Focal length changed ${f(Math.abs(d), 1)}%`, sub: `${short(name)} · check the camera settings` });
    else if (d != null) issues.cameras.push({ warn: false, title: `Focal length stable (${f(d, 2)}%)`, sub: short(name) });
  });
  if (reproj != null && reproj > 1) issues.cameras.push({ warn: true, title: `Photo fit ${f(reproj, 2)} px`, sub: "Above 1 px · lens model may be off" });

  gcpRows.filter((r) => r.gcp_inlier === false).forEach((r) => issues.gcps.push({ warn: true, title: `${r.gcp_id}: ${len(r.total_3d_error)} error`, sub: `Rejected · seen in ${r.observations_count ?? 0} photos` }));
  gcpRows.filter((r) => r.gcp_inlier !== false && (r.observations_count ?? 0) < 3).forEach((r) => issues.gcps.push({ warn: true, title: `${r.gcp_id}: only ${r.observations_count ?? 0} photos`, sub: "Mark it in more photos" }));
  if (heights) issues.gcps.push({ warn: false, title: `Heights are ${heights.photo_height_datum === "ellipsoidal" ? "ellipsoidal" : `geoid (${heights.geoid_model})`}`, sub: "Same system for photos and GCPs" });
  heights?.warnings.forEach((w) => issues.gcps.push({ warn: true, title: "Height system", sub: w }));

  if (reproj != null) issues.accuracy.push(reproj > 1 ? { warn: true, title: `Photo fit ${f(reproj, 2)} px`, sub: "Above 1 px" } : { warn: false, title: `Photo fit ${f(reproj, 2)} px`, sub: "Under 1 px · good" });
  if (gpsBad.length) issues.accuracy.push({ warn: true, title: `${gpsBad.length} photos with GPS far off`, sub: gpsBad.slice(0, 3).map((r) => r.image_name).join(", ") + (gpsBad.length > 3 ? " …" : "") });
  if (gpsRms?.horizontal != null) issues.accuracy.push({ warn: false, title: `GPS offset ${len(gpsRms.horizontal)}`, sub: data?.gps.summary?.gcp_controlled ? "Photo GPS is rough, GCPs fix it" : "Map position comes from photo GPS" });
  if (!gcpRows.length && !q?.has_gcp) issues.accuracy.push({ warn: false, title: "No GCPs in this run", sub: "Position accuracy = photo GPS" });

  const stageRows = STAGES.map((s) => ({ ...s, sec: timing?.stages?.[s.key] ?? 0 })).filter((s) => s.sec > 0);
  const stageTotal = stageRows.reduce((a, s) => a + s.sec, 0);
  const slow = [...stageRows].sort((a, b) => b.sec - a.sec)[0];
  if (slow && stageTotal) issues.processing.push({ warn: slow.sec / stageTotal > 0.45, title: `${slow.label} took ${dur(slow.sec)}`, sub: `${Math.round((slow.sec / stageTotal) * 100)}% of the run` });
  if (timing && timing.runs > 1) issues.processing.push({ warn: false, title: `Average of ${timing.runs} runs`, sub: "Times are measured on this computer" });
  if (!timing || timing.source !== "measured") issues.processing.push({ warn: false, title: "No stage times saved", sub: "This run did not record them" });

  const outs = p.outputs.map((o) => ({ ...o, bytes: scene?.product_stats?.[o.rel]?.file_size_bytes ?? null }));
  const readyOuts = outs.filter((o) => o.ready);
  outs.filter((o) => !o.ready).forEach((o) => issues.outputs.push({ warn: o.id === "report", title: `${o.name} not made`, sub: o.id === "report" ? "Turn on Report in the next run" : "Turned off in this run" }));
  readyOuts.filter((o) => (o.bytes ?? 0) > 2 * 1073741824).forEach((o) => issues.outputs.push({ warn: false, title: `${o.name} is ${size(o.bytes)}`, sub: "Large file · copy takes time" }));

  const warnCount = (Object.values(issues) as Issue[][]).reduce((a, l) => a + l.filter((i) => i.warn).length, 0);

  // ---------- tabs ----------
  let kpis: React.ReactNode = null;
  let body: React.ReactNode = null;
  let side2: React.ReactNode = null;
  let buttons: React.ReactNode = null;

  if (compare) {
    kpis = flightKpis();
    body = (
      <div className="pn tb" style={{ gridColumn: "1 / -1" }}>
        <h3>Compare flights <em>same site, flight by flight</em></h3>
        <div className="th cmp"><span /><span>Flight</span><span>Taken</span><span className="r">Photos</span><span className="r">Calibrated</span><span className="r">GPS offset</span><span className="r">GPS far off</span><span className="r">Altitude</span><span className="r">Ground</span><span>Camera</span></div>
        <div className="sc">
          {flights.map((fl) => (
            <div className="tr cmp" key={fl.n}>
              <span className="dot" style={{ background: fl.color }} /><b>Flight {fl.n}</b><span>{day(fl.start)} · {hm(fl.start)}</span><span className="r">{fl.photos.length}</span>
              <span className="r">{fl.solved != null ? pct(fl.solved, fl.photos.length) : "—"}</span><span className="r">{len(fl.gpsRms)}</span><span className="r">{fl.outliers ?? "—"}</span>
              <span className="r">{fl.altitude != null ? `${Math.round(fl.altitude)} m` : "—"}</span><span className="r">{area(fl.areaM2)}</span><span className="mu">{fl.camera ?? "—"}</span>
            </div>
          ))}
          {!flights.length ? <Empty text="Photo details are not loaded yet." /> : null}
        </div>
        <div className="ft2"><span>{flights.length} flights · {total.toLocaleString()} photos</span><span>Altitude from photo GPS</span></div>
      </div>
    );
    side2 = sideAccuracy();
    buttons = <button type="button" className="btn p" onClick={() => setCompare(false)}>Back to summary</button>;
  } else if (tab === "flights") {
    kpis = flightKpis();
    body = (
      <>
        <div className="pn tb">
          <h3>Flights <em>{flights.length > 1 ? `same area, flown ${flights.length} times` : "one flight"}</em></h3>
          <div className="th fl"><span /><span>Flight</span><span>Taken</span><span className="r">Photos</span><span className="r">Calib.</span><span className="r">Time</span><span className="r">Altitude</span><span /></div>
          <div className="sc">
            {flights.map((fl) => {
              const ok = fl.solved == null || fl.solved / fl.photos.length >= 0.9;
              return (
                <div className="tr fl" key={fl.n}>
                  <span className="dot" style={{ background: fl.color }} /><b>Flight {fl.n}</b><span>{day(fl.start)} · {hm(fl.start)}</span><span className="r">{fl.photos.length.toLocaleString()}</span>
                  <span className="r">{fl.solved != null ? pct(fl.solved, fl.photos.length) : "—"}</span>
                  <span className="r">{fl.start && fl.end ? dur((fl.end.getTime() - fl.start.getTime()) / 1000) : "—"}</span>
                  <span className="r">{fl.altitude != null ? `${Math.round(fl.altitude)} m` : "—"}</span>
                  <span className={`pl ${ok ? "ok" : "wn"}`}>{ok ? "Good" : "Check"}</span>
                </div>
              );
            })}
            {!flights.length ? <Empty text={images.length ? "No photo details found." : "Loading photo details…"} /> : null}
          </div>
          <div className="ft2"><span>{flights.length} flight{flights.length === 1 ? "" : "s"} · {total.toLocaleString()} photos</span><span>{flights.filter((x) => x.solved != null && x.solved / x.photos.length < 0.9).length || "No"} flights need a look</span></div>
        </div>
        <div className="col">
          <div className="pn ch" style={{ flex: 1.5 }}><h3>Flight paths <em>{area(areaM2 ?? bboxAll(flights))} covered</em></h3><FlightMap flights={flights} /></div>
          <div className="pn ch" style={{ flex: 1 }}><h3>Photos per flight</h3>
            <Columns bars={flights.map((x) => x.photos.length)} labels={flights.map((x) => String(x.n))} />
          </div>
        </div>
      </>
    );
    side2 = sideAccuracy();
    buttons = <>{flights.length > 1 ? <button type="button" className="btn p" onClick={() => setCompare(true)}>Compare flights</button> : null}<button type="button" className="btn" onClick={() => openSub("images")}>Photos folder</button></>;
  } else if (tab === "cameras") {
    const entry = camEntries[Math.min(cam, Math.max(0, camEntries.length - 1))];
    const iv = entry?.[1].initial_values ?? {};
    const ov = entry?.[1].optimized_values ?? {};
    const params: [string, string][] = [["focal", "Focal length"], ["cx", "Centre X"], ["cy", "Centre Y"], ["k1", "Radial k1"], ["k2", "Radial k2"], ["k3", "Radial k3"], ["p1", "Tangential p1"], ["p2", "Tangential p2"]];
    const shown = params.filter(([k]) => iv[k] != null || ov[k] != null);
    const camMap = new Map<string, { n: number; focal: number | null; w: number | null; h: number | null }>();
    images.forEach((im) => {
      const k = [im.make, im.camera].filter(Boolean).join(" ") || "Unknown camera";
      const c = camMap.get(k) ?? { n: 0, focal: im.focal_length ?? null, w: im.width ?? null, h: im.height ?? null };
      c.n++;
      camMap.set(k, c);
    });
    const camList = [...camMap.entries()].sort((a, b) => b[1].n - a[1].n);
    const fd = drift("focal", iv, ov);
    const fe = st?.features_statistics;
    const worst = [...gpsRows].sort((a, b) => (b.total_3d_error ?? 0) - (a.total_3d_error ?? 0)).slice(0, 5);
    kpis = (
      <>
        <Kpi label="Cameras" value={String(camEntries.length || camList.length || "—")} sub={camList[0]?.[0] ?? "from photos"} />
        <Kpi label="Photos" value={total.toLocaleString()} sub={solved != null ? `${solved.toLocaleString()} calibrated` : undefined} />
        <Kpi label="Focal length" value={camList[0]?.[1].focal ? `${f(camList[0][1].focal, 1)} mm` : "—"} sub="from photo EXIF" />
        <Kpi label="Focal change" value={fd != null ? `${f(fd, 2)}%` : "—"} sub="start → fitted" />
        <Kpi label="Photo fit" value={reproj != null ? `${f(reproj, 2)} px` : "—"} sub="average reprojection" />
        <Kpi label="Features" value={cnt(fe?.detected_features?.median)} sub="per photo, median" />
      </>
    );
    body = (
      <>
        <div className="pn tb">
          <h3>Camera model <em>{entry ? short(entry[0]) : "not in this run"}</em></h3>
          {camEntries.length > 1 ? <div className="chips">{camEntries.map(([n], i) => <button type="button" key={n} className={i === cam ? "on" : ""} onClick={() => setCam(i)}>{short(n)}</button>)}</div> : null}
          <div className="th pm"><span>Parameter</span><span className="r">Start</span><span className="r">Fitted</span><span className="r">Change</span></div>
          <div className="sc">
            {shown.map(([k, l]) => {
              const d = drift(k, iv, ov);
              return <div className="tr pm" key={k}><b>{l}</b><span className="r">{num(iv[k])}</span><span className="r">{num(ov[k])}</span><span className={`r ${d != null && Math.abs(d) > 5 && k === "focal" ? "wt" : ""}`}>{d != null ? `${d >= 0 ? "+" : ""}${f(d, 2)}%` : delta(iv[k], ov[k])}</span></div>;
            })}
            {!shown.length ? <Empty text={loading ? "Loading…" : "The run did not save camera parameters (report/stats.json)."} /> : null}
          </div>
          <div className="ft2"><span>Values are relative to photo width</span><span>From the camera solve</span></div>
        </div>
        <div className="col">
          <div className="pn ch" style={{ flex: 1.3 }}><h3>Lens distortion <em>px at each distance from centre</em></h3><DistortionChart start={iv} fitted={ov} width={camList[0]?.[1].w ?? null} height={camList[0]?.[1].h ?? null} /></div>
          <div className="pn ch" style={{ flex: 1 }}><h3>Photos per camera</h3>
            <div className="lst">{camList.slice(0, 5).map(([n, c]) => <div key={n}><b>{n}</b><span>{c.w && c.h ? `${c.w}×${c.h}` : ""}{c.focal ? ` · ${f(c.focal, 1)} mm` : ""}</span><em>{c.n.toLocaleString()}</em></div>)}
              {!camList.length ? <Empty text="Loading photo details…" /> : null}</div>
          </div>
        </div>
      </>
    );
    side2 = (
      <div className="pn"><h3>Largest GPS offset</h3>
        <div className="lst sm">{worst.map((r) => <div key={r.image_name}><b>{r.image_name}</b><em className={r.gps_inlier === false ? "wt" : ""}>{len(r.total_3d_error)}</em></div>)}
          {!worst.length ? <Empty text="No GPS residuals in this run." /> : null}</div>
      </div>
    );
    buttons = <button type="button" className="btn" onClick={() => openSub("odm_report")}>Open report files</button>;
  } else if (tab === "gcps") {
    const errs = gcpRows.map((r) => (r.total_3d_error ?? 0) * 100);
    const hist = histogram(errs, 6);
    const marks = gcpRows.reduce((a, r) => a + (r.observations_count ?? 0), 0);
    const worst = [...gcpRows].sort((a, b) => (b.total_3d_error ?? 0) - (a.total_3d_error ?? 0))[0];
    const rejected = gcpRows.filter((r) => r.gcp_inlier === false).length;
    kpis = (
      <>
        <Kpi label="Points" value={String(gcpRows.length || q?.gcp_count || 0)} sub={gcpRows.length ? `${gcpRows.length - rejected} used · ${rejected} rejected` : "in this run"} />
        <Kpi label="Total error" value={len(gcp3d)} sub="RMS, 3D" />
        <Kpi label="Sideways" value={len(gcpRms?.horizontal ?? q?.gcp_rms_horizontal_m)} sub="RMS, flat" />
        <Kpi label="Height" value={len(gcpRms?.z ?? q?.gcp_rms_z_m)} sub="RMS, up/down" />
        <Kpi label="Worst point" value={len(worst?.total_3d_error)} sub={worst?.gcp_id ?? " "} />
        <Kpi label="Marks" value={marks ? marks.toLocaleString() : "—"} sub={gcpRows.length ? `photos, avg ${Math.round(marks / gcpRows.length)} per point` : undefined} />
      </>
    );
    body = gcpRows.length ? (
      <>
        <div className="pn tb">
          <h3>Ground control points <em>error after processing</em></h3>
          <div className="th gc"><span>Point</span><span>Status</span><span className="r">X cm</span><span className="r">Y cm</span><span className="r">Z cm</span><span className="r">Total</span><span className="r">Photos</span></div>
          <div className="sc">
            {gcpRows.map((r) => {
              const bad = r.gcp_inlier === false || (r.observations_count ?? 0) < 3;
              return (
                <div className="tr gc" key={r.gcp_id}>
                  <b><i style={{ background: bad ? "#f59e0b" : "#22c55e" }} />{r.gcp_id}</b>
                  <span className={`ty${r.gcp_inlier === false ? " c" : ""}`}>{r.gcp_inlier === false ? "Rejected" : "Used"}</span>
                  <span className="r">{sgn(r.dx)}</span><span className="r">{sgn(r.dy)}</span><span className="r">{sgn(r.dz)}</span>
                  <span className={`r er ${bad ? "a" : "g"}`}>{len(r.total_3d_error)}</span><span className="r">{r.observations_count ?? "—"}</span>
                </div>
              );
            })}
          </div>
          <div className="ft2"><span>Shown: all {gcpRows.length}</span><span>Heights: {heights ? (heights.photo_height_datum === "ellipsoidal" ? "Ellipsoidal" : `Geoid ${heights.geoid_model}`) : "—"}</span></div>
        </div>
        <div className="col">
          <div className="pn ch" style={{ flex: 1.45 }}><h3>Where the error points <em>arrows enlarged</em></h3><GcpMap rows={gcpRows} /></div>
          <div className="pn ch" style={{ flex: 0.8 }}><h3>Spread of errors <em>cm</em></h3>
            <Columns bars={hist.map((h) => h.n)} labels={hist.map((h, i) => (i === hist.length - 1 ? `${trim(h.from)}+` : `${trim(h.from)}–${trim(h.to)}`))} warnFrom={hist.findIndex((h) => h.from >= 5) >= 0 ? hist.findIndex((h) => h.from >= 5) : undefined} />
          </div>
        </div>
      </>
    ) : (
      <div className="pn cen" style={{ gridColumn: "1 / -1" }}>
        <h4>{loading ? "Loading GCP results…" : q?.has_gcp ? "This run used GCPs but did not save per-point errors" : "No GCPs in this run"}</h4>
        <p>{q?.has_gcp ? `RMS 3D ${len(gcp3d)} over ${q.gcp_count ?? "?"} GCPs.` : "Add GCPs in the point cloud and process again to see how close the map is to the ground."}</p>
        <button type="button" className="btn p" onClick={p.onEditGcps}>Add GCPs</button>
      </div>
    );
    side2 = (
      <div className="pn"><h3>Accuracy</h3>
        <Bars unit=" cm" rows={[
          { label: "X (east)", v: gcpRms?.x != null ? gcpRms.x * 100 : null },
          { label: "Y (north)", v: gcpRms?.y != null ? gcpRms.y * 100 : null },
          { label: "Z (height)", v: gcpRms?.z != null ? gcpRms.z * 100 : null, color: "#7c3aed" },
          { label: "Pixel size", v: gsdCm ?? null, color: "#cfd6e2" },
        ]} />
      </div>
    );
    buttons = <><button type="button" className="btn p" onClick={p.onEditGcps}>Edit GCP marks</button>{gcpRows.length ? <button type="button" className="btn" onClick={() => openSub("odm_georeferencing")}>Open GCP CSV</button> : null}</>;
  } else if (tab === "accuracy") {
    const hp = rec?.reprojection_histogram_pixels;
    const tl = rec?.histogram_track_length ? Object.entries(rec.histogram_track_length).map(([k, v]) => [Number(k), v] as [number, number]).filter(([k]) => Number.isFinite(k)).sort((a, b) => a[0] - b[0]) : [];
    const tlShown = tl.slice(0, 9);
    const tlMore = tl.slice(9).reduce((a, [, v]) => a + v, 0);
    kpis = (
      <>
        <Kpi label="Photo fit" value={reproj != null ? `${f(reproj, 2)} px` : "—"} sub="average reprojection" />
        <Kpi label="Real ground" value={len(gcp3d)} sub={gcpRows.length || q?.has_gcp ? "GCPs, 3D RMS" : "no GCPs"} />
        <Kpi label="GPS offset" value={len(gpsRms?.horizontal)} sub="photo GPS vs result" />
        <Kpi label="GPS far off" value={gpsRows.length ? String(gpsBad.length) : "—"} sub={gpsRows.length ? `of ${gpsRows.length.toLocaleString()} photos` : undefined} />
        <Kpi label="Pixel size" value={gsdCm ? `${f(gsdCm, 2)} cm` : "—"} sub="ground per pixel" />
        <Kpi label="Tie points" value={cnt(rec?.reconstructed_points_count ?? q?.reconstructed_points_count)} sub={rec?.average_track_length ? `avg ${f(rec.average_track_length, 1)} photos each` : undefined} />
      </>
    );
    body = (
      <>
        <div className="pn tb">
          <h3>Accuracy by flight <em>GPS offset after solving</em></h3>
          <div className="th ac"><span>Flight</span><span className="r">Photos</span><span className="r">Placed</span><span className="r">GPS offset</span><span className="r">Far off</span><span /></div>
          <div className="sc">
            {flights.map((fl) => {
              const maxR = Math.max(1e-9, ...flights.map((x) => x.gpsRms ?? 0));
              const warn = (fl.outliers ?? 0) > 0 && fl.outliers! / fl.photos.length > 0.05;
              return (
                <div className="tr ac" key={fl.n}>
                  <b><i style={{ background: warn ? "#f59e0b" : fl.color }} />Flight {fl.n}</b><span className="r">{fl.photos.length.toLocaleString()}</span>
                  <span className="r">{fl.solved != null ? pct(fl.solved, fl.photos.length) : "—"}</span><span className="r">{len(fl.gpsRms)}</span><span className="r">{fl.outliers ?? "—"}</span>
                  <div className="mb"><i style={{ width: `${fl.gpsRms ? (fl.gpsRms / maxR) * 100 : 0}%`, background: warn ? "#f59e0b" : "#22c55e" }} /></div>
                </div>
              );
            })}
            {!flights.length ? <Empty text="Loading photo details…" /> : null}
          </div>
          <div className="ft2"><span>Far off = photo GPS rejected by the solve</span><span>{gpsRows.length ? `${gpsRows.length.toLocaleString()} photos checked` : "No GPS residuals saved"}</span></div>
        </div>
        <div className="col">
          <div className="pn ch" style={{ flex: 1 }}><h3>Photo fit spread <em>px error per tie point</em></h3>
            {hp && hp[0]?.length ? <Columns bars={hp[0]} labels={hp[0].map((_, i) => trim(hp[1][i] ?? 0))} warnFrom={hp[1].findIndex((b) => b >= 1)} /> : <Empty text="Not saved in this run." />}
          </div>
          <div className="pn ch" style={{ flex: 1 }}><h3>Tie point strength <em>photos that see each point</em></h3>
            {tlShown.length ? <Columns bars={[...tlShown.map(([, v]) => v), ...(tlMore ? [tlMore] : [])]} labels={[...tlShown.map(([k]) => String(k)), ...(tlMore ? [`${tlShown[tlShown.length - 1][0] + 1}+`] : [])]} warnFrom={undefined} /> : <Empty text="Not saved in this run." />}
          </div>
        </div>
      </>
    );
    side2 = sideAccuracy();
    buttons = <>{flights.length > 1 ? <button type="button" className="btn p" onClick={() => setCompare(true)}>Compare flights</button> : null}{gpsRows.length ? <button type="button" className="btn" onClick={() => openSub("odm_georeferencing")}>Open GPS CSV</button> : null}</>;
  } else if (tab === "processing") {
    let steps = Object.entries(st?.processing_statistics?.steps_times ?? {}).filter(([k, v]) => k !== "Total Time" && v > 0) as [string, number][];
    if (!steps.length) {
      const seen = readStepTimes(project);
      const names: [string, string][] = [["photos", "Reading photos & GPS"], ["keypoints", "Finding keypoints"], ["matching", "Matching photos"], ["refine", "Refining cameras"]];
      steps = names.flatMap(([id, label]) => {
        const t = seen[id];
        return t?.start && t?.end && t.end - t.start >= 1000 ? [[label, (t.end - t.start) / 1000] as [string, number]] : [];
      });
    }
    kpis = (
      <>
        <Kpi label="Total time" value={dur(took ?? stageTotal)} sub="start to finish" />
        <Kpi label="Slowest" value={slow ? dur(slow.sec) : "—"} sub={slow?.label} />
        <Kpi label="Quality" value={cap(String(last?.pc_quality ?? "—"))} sub="point cloud preset" />
        <Kpi label="Computer" value={cap(String(last?.compute_mode ?? "—"))} sub="compute mode" />
        <Kpi label="Photos" value={total.toLocaleString()} sub={took && total ? `${f(took / total, 1)} s per photo` : undefined} />
        <Kpi label="Finished" value={doneAt ? day(doneAt) : "—"} sub={doneAt ? hm(doneAt) : undefined} />
      </>
    );
    body = (
      <>
        <div className="pn tb">
          <h3>Time per stage <em>{timing && timing.runs > 1 ? `average of ${timing.runs} runs` : "this run"}</em></h3>
          {stageRows.length ? (
            <>
              <div className="tline">{stageRows.map((s) => <div key={s.key} title={`${s.label} · ${dur(s.sec)}`} style={{ flex: s.sec, background: s.color }} />)}</div>
              <div className="th pr"><span>Stage</span><span className="r">Time</span><span className="r">Share</span><span /></div>
              <div className="sc">
                {stageRows.map((s) => (
                  <div className="tr pr" key={s.key}><b><i style={{ background: s.color, borderRadius: 3 }} />{s.label}</b><span className="r">{dur(s.sec)}</span><span className="r">{Math.round((s.sec / stageTotal) * 100)}%</span>
                    <div className="mb"><i style={{ width: `${(s.sec / slow.sec) * 100}%`, background: s.color }} /></div></div>
                ))}
              </div>
              <div className="ft2"><span>Total {dur(stageTotal)}</span><span>Stages run one after another</span></div>
            </>
          ) : <Empty text="This run did not save stage times." />}
        </div>
        <div className="col">
          <div className="pn ch" style={{ flex: 1 }}><h3>Inside camera solve</h3>
            {steps.length ? <Bars rows={steps.map(([k, v]) => ({ label: k.replace("Features ", "").replace("Feature ", ""), v: v, text: dur(v) }))} /> : <Empty text="Not saved in this run." />}
          </div>
          <div className="pn ch" style={{ flex: 1 }}><h3>Settings used</h3>
            {last ? (
              <div className="kv">
                <span>Point cloud quality</span><b>{cap(String(last.pc_quality ?? "—"))}</b>
                <span>Ortho / DSM size</span><b>{last.orthophoto_resolution != null ? `${last.orthophoto_resolution} cm/px` : "—"}</b>
                <span>DSM · DTM</span><b>{last.dsm ? "On" : "Off"} · {last.dtm ? "On" : "Off"}</b>
                <span>Orthomosaic</span><b>{last.skip_orthophoto ? "Off" : "On"}</b>
                <span>Contours</span><b>{last.skip_contours ? "Off" : "On"}</b>
                <span>Compute</span><b>{cap(String(last.compute_mode ?? "auto"))}</b>
              </div>
            ) : <Empty text="Settings were chosen in another session." />}
          </div>
        </div>
      </>
    );
    side2 = (
      <div className="pn"><h3>Three steps</h3>
        <Bars rows={GROUPS.map((g) => ({ label: g.short, v: g.keys.reduce((a, k) => a + (timing?.stages?.[k] ?? 0), 0) || null, color: g.color, text: dur(g.keys.reduce((a, k) => a + (timing?.stages?.[k] ?? 0), 0)) }))} />
      </div>
    );
    buttons = <button type="button" className="btn" onClick={() => runAction("open_project_folder", { path: project.root }).catch(() => undefined)}>Open project folder</button>;
  } else {
    const totalBytes = readyOuts.reduce((a, o) => a + (o.bytes ?? 0), 0);
    const pts = scene?.products?.point_count;
    kpis = (
      <>
        <Kpi label="Outputs" value={`${readyOuts.length} of ${outs.length}`} sub="ready to use" />
        <Kpi label="Total size" value={totalBytes ? size(totalBytes) : "—"} sub="on disk" />
        <Kpi label="Pixel size" value={gsdCm ? `${f(gsdCm, 2)} cm` : "—"} sub="orthomosaic" />
        <Kpi label="Map system" value={project.coordinate_system ?? "—"} sub="coordinates" />
        <Kpi label="Heights" value={heights ? (heights.photo_height_datum === "ellipsoidal" ? "Ellipsoidal" : "Geoid") : "—"} sub={heights?.photo_height_datum === "orthometric" ? heights.geoid_model : "same as photos"} />
        <Kpi label="Dense points" value={cnt(pts)} sub="point cloud" />
      </>
    );
    body = (
      <>
        <div className="pn tb">
          <h3>All outputs <em>one result for the whole site</em></h3>
          <div className="th ou"><span>Output</span><span>Details</span><span className="r">Size</span><span>Status</span><span /></div>
          <div className="sc">
            {outs.map((o) => (
              <div className="tr ou" key={o.id}>
                <b>{o.name}</b><span className="mu">{o.sub.replace(/\s·\s[\d.]+\s(MB|GB|KB)$/, "") || "—"}</span><span className="r">{o.ready ? size(o.bytes) : "—"}</span>
                <span className={`tg${o.ready ? "" : " s"}`}>{o.ready ? "Ready" : "Not made"}</span>
                <div className="ob">
                  {o.ready ? (
                    <>
                      <button type="button" onClick={() => p.onShow(o.id)}>Open</button>
                      <button type="button" onClick={() => p.onReveal(o.rel)} disabled={p.busyRel === o.rel}>Folder</button>
                      <button type="button" className="p" onClick={() => p.onExport(o.rel)} disabled={p.busyRel === "export"}>Export</button>
                    </>
                  ) : null}
                </div>
              </div>
            ))}
          </div>
          <div className="ft2"><span>Saved in the project folder</span><span>Export saves a zip with its side files</span></div>
        </div>
        <div className="col">
          <div className="pn ch" style={{ flex: 1.1 }}><h3>Space used</h3>
            {readyOuts.some((o) => o.bytes) ? <Bars rows={readyOuts.filter((o) => o.bytes).sort((a, b) => (b.bytes ?? 0) - (a.bytes ?? 0)).map((o) => ({ label: o.name, v: o.bytes, text: size(o.bytes) }))} /> : <Empty text="File sizes are not known." />}
          </div>
          <div className="pn ch" style={{ flex: 0.9 }}><h3>Details</h3>
            <div className="kv">
              <span>Map system</span><b>{project.coordinate_system ?? "—"}</b>
              <span>Heights</span><b>{heights ? (heights.photo_height_datum === "ellipsoidal" ? "Ellipsoidal" : `Geoid · ${heights.geoid_model}`) : "—"}</b>
              <span>Area</span><b>{area(areaM2)}</b>
              <span>Elevation</span><b>{scene?.dsm_stats?.min_elevation != null && scene?.dsm_stats?.max_elevation != null ? `${Math.round(scene.dsm_stats.min_elevation)} – ${Math.round(scene.dsm_stats.max_elevation)} m` : "—"}</b>
            </div>
          </div>
        </div>
      </>
    );
    side2 = (
      <div className="pn"><h3>Ready</h3>
        <div className="lst sm">{outs.map((o) => <div key={o.id}><b>{o.name}</b><em className={o.ready ? "ok" : "mu"}>{o.ready ? "✓" : "—"}</em></div>)}</div>
      </div>
    );
    buttons = <button type="button" className="btn p" onClick={() => runAction("open_project_folder", { path: project.root }).catch(() => undefined)}>Open project folder</button>;
  }

  const list = compare ? issues.flights : issues[tab];

  return (
    <>
      <section className="p3-glass p3-rp">
        <div className="hd">
          <div>
            <h1>Quality report <span className={warnCount ? "wq" : "ok"}>● {loading ? "Loading…" : warnCount ? `${warnCount} thing${warnCount === 1 ? "" : "s"} to check` : "Good quality"}</span></h1>
            <div className="sub">
              {[flights.length > 1 ? `One site · ${flights.length} flights${days > 1 ? ` over ${days} days` : ""}` : "One flight", doneAt ? `processed ${doneAt.toLocaleDateString(undefined, { day: "numeric", month: "short", year: "numeric" })}` : null, took ? `took ${dur(took)}` : null].filter(Boolean).join(" · ")}
            </div>
          </div>
          {flights.length > 1 ? (
            <div className="seg"><button type="button" className={compare ? "" : "on"} onClick={() => setCompare(false)}>Summary</button><button type="button" className={compare ? "on" : ""} onClick={() => setCompare(true)}>Compare flights</button></div>
          ) : null}
        </div>
        <div className="tabs">{TABS.map((t) => <button type="button" key={t.id} className={!compare && tab === t.id ? "on" : ""} onClick={() => { setTab(t.id); setCompare(false); }}>{t.label}</button>)}</div>
        <div className="stats">{kpis}</div>
        <div className="lay">{body}</div>
      </section>
      <aside className="p3-glass p3-rp-side">
        <h4>Needs a look</h4>
        <div className="pn">
          {list.length ? list.slice(0, 5).map((i, k) => <div className="issue" key={k}><u className={i.warn ? "" : "i"}>{i.warn ? "!" : "i"}</u><span>{i.title}<small>{i.sub}</small></span></div>) : <div className="issue"><u className="g">✓</u><span>Nothing to check here<small>{loading ? "Loading…" : "All numbers look normal"}</small></span></div>}
        </div>
        {side2}
        <div className="btns">{buttons}</div>
      </aside>
    </>
  );

  function flightKpis() {
    const camN = new Set(images.map((i) => [i.make, i.camera].filter(Boolean).join(" ")).filter(Boolean)).size;
    return (
      <>
        <Kpi label="Photos" value={total.toLocaleString()} sub={`${flights.length || 1} flight${flights.length > 1 ? "s" : ""}${camN > 1 ? ` · ${camN} cameras` : ""}`} />
        <Kpi label="Calibrated" value={solved != null && total ? pct(solved, total) : "—"} sub={solved != null ? `${solved.toLocaleString()} of ${total.toLocaleString()}` : undefined} />
        <Kpi label="Survey area" value={area(areaM2 ?? bboxAll(flights))} sub={flights.length > 1 ? `one site · ${flights.length} flights` : "one site"} />
        <Kpi label="Avg GSD" value={gsdCm ? `${f(gsdCm, 2)} cm` : "—"} sub="per pixel" />
        <Kpi label="Dense points" value={cnt(scene?.products?.point_count)} sub="point cloud" />
        <Kpi label="GCP error" value={len(gcp3d)} sub={gcpRows.length || q?.gcp_count ? `RMS · ${gcpRows.length || q?.gcp_count} GCPs` : "no GCPs"} />
      </>
    );
  }
  function sideAccuracy() {
    return (
      <div className="pn"><h3>Accuracy</h3>
        <div className="lst sm">
          <div><b>GCPs, 3D RMS</b><em>{len(gcp3d)}</em></div>
          <div><b>Photo GPS offset</b><em>{len(gpsRms?.horizontal)}</em></div>
          <div><b>Photo fit</b><em>{reproj != null ? `${f(reproj, 2)} px` : "—"}</em></div>
          <div><b>Pixel size</b><em>{gsdCm ? `${f(gsdCm, 2)} cm` : "—"}</em></div>
        </div>
      </div>
    );
  }
}

// ---------- helpers ----------
function short(name: string) {
  // OpenSfM camera ids look like "v2 sony ilce-6000 6000 4000 brown 0.6667" -> "sony ilce-6000"
  const s = name.replace(/^v\d+\s+/, "").split(/\s+/);
  const stop = s.findIndex((w) => /^\d+$/.test(w));
  return (stop > 0 ? s.slice(0, stop) : s.slice(0, 3)).join(" ").toUpperCase();
}
function num(v: unknown) {
  const n = Number(v);
  if (v == null || !Number.isFinite(n)) return "—";
  return Math.abs(n) >= 0.01 || n === 0 ? n.toFixed(4) : n.toExponential(2);
}
function delta(a: unknown, b: unknown) {
  const x = Number(a), y = Number(b);
  if (a == null || b == null || !Number.isFinite(x) || !Number.isFinite(y)) return "—";
  const d = y - x;
  return d === 0 ? "0" : `${d > 0 ? "+" : "−"}${num(Math.abs(d))}`;
}
const trim = (v: number) => (Number.isInteger(v) ? String(v) : v.toFixed(v < 1 ? 2 : 1));
const cap = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
function bboxAll(fl: Flight[]) {
  const pts = fl.flatMap((x) => x.photos).filter((p) => p.lat != null && p.lon != null).map((p) => ({ lat: p.lat as number, lon: p.lon as number }));
  if (pts.length < 3) return null;
  let a = Infinity, b = -Infinity, c = Infinity, d = -Infinity;
  for (const q of pts) { a = Math.min(a, q.lat); b = Math.max(b, q.lat); c = Math.min(c, q.lon); d = Math.max(d, q.lon); }
  const R = 6378137;
  return ((b - a) * Math.PI / 180) * R * ((d - c) * Math.PI / 180) * R * Math.cos(((a + b) / 2) * Math.PI / 180);
}

function fit(xs: number[], ys: number[], W: number, H: number, pad: number) {
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const s = Math.min((W - 2 * pad) / Math.max(1e-9, x1 - x0), (H - 2 * pad) / Math.max(1e-9, y1 - y0));
  const ox = (W - (x1 - x0) * s) / 2, oy = (H - (y1 - y0) * s) / 2;
  return { X: (x: number) => ox + (x - x0) * s, Y: (y: number) => H - (oy + (y - y0) * s), s };
}

function FlightMap({ flights }: { flights: Flight[] }) {
  const pts = flights.flatMap((fl) => fl.photos.filter((p) => p.lat != null && p.lon != null).map((p) => ({ fl, x: (p.lon as number) * Math.cos(((p.lat as number) * Math.PI) / 180), y: p.lat as number })));
  if (pts.length < 2) return <div className="map"><Empty text="Photos have no GPS positions." /></div>;
  const W = 500, H = 300;
  const t = fit(pts.map((p) => p.x), pts.map((p) => p.y), W, H, 24);
  const xs = pts.map((p) => t.X(p.x)), ys = pts.map((p) => t.Y(p.y));
  const step = Math.max(1, Math.ceil(pts.length / 4000));
  return (
    <div className="map">
      <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="xMidYMid meet">
        <rect x={Math.min(...xs) - 8} y={Math.min(...ys) - 8} width={Math.max(...xs) - Math.min(...xs) + 16} height={Math.max(...ys) - Math.min(...ys) + 16} rx="8" fill="rgba(10,100,232,.06)" stroke="#0a64e8" strokeWidth="1.6" strokeDasharray="6 5" />
        {flights.map((fl) => {
          const own = pts.map((p, i) => ({ p, i })).filter(({ p }) => p.fl === fl);
          const d = own.filter((_, k) => k % step === 0).map(({ i }, k) => `${k ? "L" : "M"}${xs[i].toFixed(1)},${ys[i].toFixed(1)}`).join(" ");
          return <path key={fl.n} d={d} fill="none" stroke={fl.color} strokeWidth="1.6" strokeLinejoin="round" opacity=".85" />;
        })}
        {pts.filter((_, i) => i % step === 0).map((p, k) => { const i = k * step; return <circle key={i} cx={xs[i]} cy={ys[i]} r="1.9" fill={p.fl.color} />; })}
      </svg>
      {flights.length > 1 ? <div className="lg">{flights.slice(0, 14).map((fl) => <span key={fl.n}><i style={{ background: fl.color }} />{fl.n}</span>)}</div> : null}
    </div>
  );
}

function GcpMap({ rows }: { rows: ReportData["gcp"]["rows"] }) {
  const ok = rows.filter((r) => r.survey_x != null && r.survey_y != null);
  if (ok.length < 1) return <div className="map"><Empty text="No GCP positions." /></div>;
  const W = 500, H = 280;
  const t = fit(ok.map((r) => r.survey_x as number), ok.map((r) => r.survey_y as number), W, H, 34);
  const maxE = Math.max(1e-9, ...ok.map((r) => Math.hypot(r.dx ?? 0, r.dy ?? 0)));
  const k = 34 / maxE; // longest arrow = 34 px
  return (
    <div className="map">
      <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="xMidYMid meet">
        <defs><marker id="p3ah" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#111" opacity=".65" /></marker></defs>
        {ok.map((r) => {
          const x = t.X(r.survey_x as number), y = t.Y(r.survey_y as number);
          const bad = r.gcp_inlier === false || (r.observations_count ?? 0) < 3;
          return (
            <g key={r.gcp_id}>
              <line x1={x} y1={y} x2={x + (r.dx ?? 0) * k} y2={y - (r.dy ?? 0) * k} stroke="#111" strokeWidth="2" opacity=".6" markerEnd="url(#p3ah)" />
              <circle cx={x} cy={y} r="9" fill={bad ? "#f59e0b" : "#22c55e"} stroke="#fff" strokeWidth="2.5" />
              <text x={x} y={y - 13} fontSize="10" fontWeight="800" textAnchor="middle" fill="#334155">{r.gcp_id}</text>
            </g>
          );
        })}
      </svg>
    </div>
  );
}

function DistortionChart({ start, fitted, width, height }: { start: Record<string, unknown>; fitted: Record<string, unknown>; width: number | null; height: number | null }) {
  const has = (v: Record<string, unknown>) => ["k1", "k2", "k3"].some((k) => Number.isFinite(Number(v[k])));
  if (!has(start) && !has(fitted)) return <div className="map"><Empty text="No lens values in this run." /></div>;
  const w = width ?? 6000, h = height ?? w * 0.6667;
  const rMax = Math.hypot(0.5, (0.5 * h) / w); // corner, in units of photo width
  const curve = (v: Record<string, unknown>) => {
    const k1 = Number(v.k1) || 0, k2 = Number(v.k2) || 0, k3 = Number(v.k3) || 0;
    return Array.from({ length: 41 }, (_, i) => { const r = (rMax * i) / 40; const r2 = r * r; return [r, r * (k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2) * w] as [number, number]; });
  };
  const a = curve(start), b = curve(fitted);
  const all = [...a, ...b].map(([, d]) => d);
  const lo = Math.min(0, ...all), hi = Math.max(0, ...all), span = Math.max(1e-6, hi - lo);
  const W = 500, H = 220, L = 46, B = 26;
  const X = (r: number) => L + (r / rMax) * (W - L - 10), Y = (d: number) => 10 + (1 - (d - lo) / span) * (H - B - 10);
  const path = (c: [number, number][]) => c.map(([r, d], i) => `${i ? "L" : "M"}${X(r).toFixed(1)},${Y(d).toFixed(1)}`).join(" ");
  return (
    <div className="map plain">
      <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="none">
        <line x1={L} x2={W - 10} y1={Y(0)} y2={Y(0)} stroke="#cfd6e2" />
        <text x={L - 6} y={Y(hi) + 4} fontSize="10" textAnchor="end" fill="#8a93a3">{Math.round(hi)}</text>
        <text x={L - 6} y={Y(lo) + 4} fontSize="10" textAnchor="end" fill="#8a93a3">{Math.round(lo)}</text>
        <text x={L} y={H - 8} fontSize="10" fill="#8a93a3">centre</text>
        <text x={W - 10} y={H - 8} fontSize="10" textAnchor="end" fill="#8a93a3">corner</text>
        <path d={path(a)} fill="none" stroke="#94a3b8" strokeWidth="2" strokeDasharray="5 4" />
        <path d={path(b)} fill="none" stroke="#0a64e8" strokeWidth="2.6" />
      </svg>
      <div className="lg tr"><span><i style={{ background: "#94a3b8" }} />Start</span><span><i style={{ background: "#0a64e8" }} />Fitted</span></div>
    </div>
  );
}
