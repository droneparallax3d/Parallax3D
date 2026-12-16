// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useRef, useState } from "react";
import GcpManager from "./GcpManager";
import GcpList from "./GcpList";
import GcpPanel from "./GcpPanel";
import { useGcps } from "./useGcps";
import { Box, CircleCheck, Info, Map as MapIcon, PanelLeftClose, PanelLeftOpen, Plus, TriangleAlert, Workflow } from "lucide-react";
import { DownloadIco, FolderIco, ReportIco } from "../../shared/icons";
import { runAction } from "../../actions/registry";
import { getGeneralEngineState } from "../../api";
import type { VolumeBase, ActionResults, ProjectInfo } from "../../actions/types";
import SceneViewer from "../../mapping/SceneViewer";
import type { ImageScanItem, ProductScene } from "../../shared/types";
import { OUTPUT_PICS } from "../process/outputs";
import { readClock, readLastStart, writeClock, writeLastStart } from "../process/runClock";
import { processingPayload, readOptions } from "../process/procOptions";
import { surveyStats } from "../trajectory/TrajectoryScreen";
import RasterViewer, { type Bounds } from "./RasterViewer";
import ReportView from "./ReportView";
import "../trajectory/trajectory.css";
import "./results.css";
import "./gcp-mark.css";
import "../../mapping/scene.css";

type Props = {
  project: ProjectInfo | null;
  onNotice: (text: string, bad?: boolean) => void;
  onGoProcess: () => void;
  startOnCloud?: boolean;
};

type ItemId = "ortho" | "dsm" | "dtm" | "contours" | "cloud" | "mesh" | "report";
type Item = { id: ItemId; name: string; rel: string; pic: string | null; ready: boolean; sub: string; kind: "2d" | "3d" | "doc" };

const STAGE_GROUPS: { n: number; label: string; stages: string[] }[] = [
  { n: 1, label: "Initial processing", stages: ["dataset", "split", "merge", "opensfm"] },
  { n: 2, label: "Dense cloud & maps", stages: ["openmvs", "odm_filterpoints", "odm_dem", "odm_orthophoto"] },
  { n: 3, label: "3D model & report", stages: ["odm_georeferencing", "odm_meshing", "mvs_texturing", "odm_contours", "odm_report", "odm_postprocess"] },
];

const clock2 = (sec: number) => {
  const s = Math.max(0, Math.round(sec));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const r = s % 60;
  return h ? `${h}:${String(m).padStart(2, "0")}:${String(r).padStart(2, "0")}` : `${m}:${String(r).padStart(2, "0")}`;
};
const mb = (b?: number | null) => (b ? (b >= 1073741824 ? `${(b / 1073741824).toFixed(2)} GB` : `${Math.max(1, Math.round(b / 1048576))} MB`) : null);
const count = (n?: number | null) => (n == null ? null : n >= 1e6 ? `${(n / 1e6).toFixed(n >= 1e7 ? 1 : 2)} M` : n >= 1e3 ? `${(n / 1e3).toFixed(1)} k` : String(n));
const join = (...a: (string | null | undefined | false)[]) => a.filter(Boolean).join(" · ");

/** GeoJSON (Multi)LineStrings -> plain coordinate lists. Anything else is ignored. */
function geoLines(gj: unknown): number[][][] {
  const out: number[][][] = [];
  const walk = (g: { type?: string; coordinates?: unknown; geometries?: unknown[] } | null | undefined) => {
    if (!g) return;
    if (g.type === "LineString") out.push(g.coordinates as number[][]);
    else if (g.type === "MultiLineString") out.push(...(g.coordinates as number[][][]));
    else if (g.type === "GeometryCollection") (g.geometries as never[]).forEach(walk);
  };
  const root = gj as { type?: string; features?: { geometry?: never }[] };
  if (root?.type === "FeatureCollection") root.features?.forEach((f) => walk(f.geometry));
  else walk(root as never);
  return out;
}

export default function ResultsScreen({ project, onNotice, onGoProcess, startOnCloud }: Props) {
  const [scene, setScene] = useState<ProductScene | null>(null);
  const [loading, setLoading] = useState(false);
  const [failed, setFailed] = useState<string | null>(null);
  const [summary, setSummary] = useState<ActionResults["project_run_summary"] | null>(null);
  const [timing, setTiming] = useState<ActionResults["project_timing"] | null>(null);
  const [images, setImages] = useState<ImageScanItem[]>([]);
  const [sel, setSel] = useState<ItemId | null>(null);
  const [rail, setRail] = useState(false);
  const [gcpOpen, setGcpOpen] = useState(false);
  const [marking, setMarking] = useState(false);
  const [reproc, setReproc] = useState(false);
  const [pickMode, setPickMode] = useState(false);
  const [report, setReport] = useState(false);
  const hover = useRef<[number, number, number] | null>(null);
  const down = useRef<{ x: number; y: number } | null>(null);
  const g = useGcps(project, marking);
  const [contourLines, setContourLines] = useState<number[][][] | null>(null);
  const [busyRel, setBusyRel] = useState<string | null>(null);

  const key = project ? `${project.project_path}|${project.dataset_name}` : "";
  const ds = project ? { project_path: project.project_path, dataset_name: project.dataset_name } : null;

  useEffect(() => {
    if (!project) return;
    let alive = true;
    setLoading(true);
    setFailed(null);
    setScene(null);
    setSel(null);
    setMarking(false);
    setPickMode(false);
    setReport(false);
    setContourLines(null);
    const p = { project_path: project.project_path, dataset_name: project.dataset_name };
    runAction("load_scene", p)
      .then((s) => alive && setScene(s))
      .catch((e) => alive && setFailed(e instanceof Error ? e.message : "Could not load the results"))
      .finally(() => alive && setLoading(false));
    runAction("project_run_summary", p).then((s) => alive && setSummary(s)).catch(() => undefined);
    runAction("project_timing", p).then((t) => alive && setTiming(t)).catch(() => undefined);
    if (project.images_path && project.image_count) {
      runAction("image_scan", { folder: project.images_path, include_sharpness: false, project_root: project.root }).then((r) => alive && setImages(r.images)).catch(() => undefined);
    }
    return () => {
      alive = false;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [key]);

  const items: Item[] = useMemo(() => {
    const s = scene;
    const pr = s?.products ?? {};
    const st = s?.product_stats ?? {};
    const gsd = s?.ortho_info && s.ortho_info.width ? (s.ortho_info.world_width / s.ortho_info.width) * 100 : null;
    const px = (m?: number | null) => (m ? `${(m * 100).toFixed(2)} cm/px` : null);
    return [
      { id: "ortho", name: "Orthomosaic", rel: "orthophoto", pic: OUTPUT_PICS.ortho, ready: !!s?.ortho_preview_url, sub: join(gsd ? `${gsd.toFixed(2)} cm/px` : null, "GeoTIFF", mb(st.orthophoto?.file_size_bytes ?? s?.ortho_info?.file_size_bytes)), kind: "2d" },
      { id: "dsm", name: "DSM", rel: "dsm", pic: OUTPUT_PICS.dsm, ready: !!s?.dsm_preview_url, sub: join(px(s?.dsm_info?.pixel_size_m), "GeoTIFF", mb(st.dsm?.file_size_bytes)), kind: "2d" },
      { id: "dtm", name: "DTM", rel: "dtm", pic: OUTPUT_PICS.dtm, ready: !!s?.dtm_preview_url, sub: join(px(s?.dtm_info?.pixel_size_m), "GeoTIFF", mb(st.dtm?.file_size_bytes)), kind: "2d" },
      { id: "contours", name: "Contour lines", rel: "contours", pic: OUTPUT_PICS.contours, ready: !!(s?.contours_url || pr.contours), sub: join(s?.contours_stats?.contour_interval_m ? `${s.contours_stats.contour_interval_m} m interval` : null, s?.contours_stats?.format?.toUpperCase()), kind: "2d" },
      { id: "cloud", name: "Dense point cloud", rel: pr.point_cloud ? "point_cloud" : "dense_ply", pic: OUTPUT_PICS.pointcloud, ready: !!(s?.dense_preview_url || pr.point_cloud || pr.dense_ply), sub: join(pr.point_count ? `${count(pr.point_count)} points` : null, pr.point_cloud ? (/\.laz$/i.test(pr.point_cloud) ? "LAZ" : /\.las$/i.test(pr.point_cloud) ? "LAS" : "PLY") : pr.dense_ply ? "PLY" : null), kind: "3d" },
      { id: "mesh", name: "3D textured mesh", rel: pr.textured_model ? "textured_model" : "mesh", pic: OUTPUT_PICS.mesh, ready: !!(s?.textured_model_url || pr.textured_model || pr.mesh), sub: join(summary?.mesh.faces ? `${count(summary.mesh.faces)} faces` : s?.textured_model_info?.faces ? `${count(s.textured_model_info.faces)} faces` : null, pr.textured_model ? "OBJ" : pr.mesh ? "PLY" : null), kind: "3d" },
      { id: "report", name: "Quality report", rel: "report", pic: null, ready: !!(s?.report_url || pr.report), sub: pr.report && /\.pdf$/i.test(pr.report) ? "PDF" : "Report", kind: "doc" },
    ];
  }, [scene, summary]);

  const readyCount = items.filter((i) => i.ready).length;
  const current = items.find((i) => i.id === sel && i.ready) ?? (startOnCloud ? items.find((i) => i.id === "cloud" && i.ready) : undefined) ?? items.find((i) => i.ready) ?? null;

  // Contour lines: drawn only when the file is GeoJSON (the browser can read it); other formats open from the folder.
  useEffect(() => {
    if (current?.id !== "contours" || !scene?.contours_url || contourLines) return;
    const fmt = (scene.contours_stats?.format ?? "").toLowerCase();
    if (fmt && !fmt.includes("json")) return;
    let alive = true;
    fetch(scene.contours_url)
      .then((r) => (r.ok ? r.json() : null))
      .then((j) => alive && j && setContourLines(geoLines(j)))
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, [current?.id, scene, contourLines]);

  const sampleZ = (source: "dsm" | "dtm") => async (x: number, y: number) => {
    if (!ds) return null;
    const r = await runAction("sample_elevation", { ...ds, x, y, source });
    return r.elevation;
  };

  const measureVolume = (source: "dsm" | "dtm") => (polygon: number[][], base: VolumeBase, baseZ: number | null) => {
    if (!ds) return Promise.reject(new Error("No project open"));
    return runAction("measure_volume", { ...ds, polygon, source, base, base_elevation: baseZ });
  };

  async function reveal(rel: string) {
    if (!ds) return;
    setBusyRel(rel);
    try {
      await runAction("product_reveal", { ...ds, rel });
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not open the folder", true);
    } finally {
      setBusyRel(null);
    }
  }
  async function exportItem(it: { rel: string; name: string } | null = current) {
    if (!ds || !it) return;
    setBusyRel("export");
    try {
      const r = await runAction("product_export", { ...ds, rel: it.rel });
      onNotice(`${it.name} saved to ${r.folder}`);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not export", true);
    } finally {
      setBusyRel(null);
    }
  }

  async function pickInCloud(e: React.MouseEvent) {
    if (!pickMode || (e.target as HTMLElement).tagName !== "CANVAS") return;
    const d = down.current;
    if (d && Math.hypot(e.clientX - d.x, e.clientY - d.y) > 5) return; // that was an orbit/pan drag
    const gcp = g.data?.gcps.find((x) => x.label === g.sel);
    if (!gcp) return;
    const p = hover.current;
    if (!p) { onNotice("Point at the cloud where the target is, then click", true); return; }
    try {
      const n = await g.markFromCloud(gcp, p);
      setPickMode(false);
      onNotice(`GCP ${gcp.label} marked in the point cloud · ${n} photo${n === 1 ? "" : "s"}`);
    } catch (err) {
      onNotice(err instanceof Error ? err.message : "Could not mark the point cloud", true);
    }
  }
  async function closeManager() {
    setGcpOpen(false);
    if (!project) return;
    try {
      const r = await runAction("list_gcps", { project_path: project.project_path, dataset_name: project.dataset_name });
      if (r.gcps.length) setMarking(true);
      else setMarking(false);
      if (r.gcps.length) void g.reload();
    } catch {
      /* the manager already showed any error */
    }
  }
  async function reprocess() {
    if (!project) return;
    setReproc(true);
    try {
      const last = readLastStart(project) ?? {
        project_path: project.project_path, dataset_name: project.dataset_name,
        dsm: true, dtm: true, fast_orthophoto: false, skip_orthophoto: false, skip_contours: false,
        orthophoto_resolution: 5.0, pc_quality: "medium", compute_mode: "auto",
        outputs: { textured: true, report: true },
      };
      // the project's current Processing options (they may have been changed since the last run)
      const o = readOptions(project).opts;
      let mode = (last as { compute_mode?: string }).compute_mode ?? "auto";
      try {
        mode = (await getGeneralEngineState()).requested_mode ?? mode;
      } catch {
        /* keep the last run's mode */
      }
      const params = { ...last, processing_options: processingPayload(o), compute_mode: o.useGpu ? mode : "cpu" };
      await runAction("run_processing_pipeline", params as never);
      writeLastStart(project, params);
      writeClock(project, { start: Date.now() });
      onGoProcess();
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not start processing", true);
    } finally {
      setReproc(false);
    }
  }

  if (!project) {
    return <div className="p3-glass p3-pr-empty"><h2>No project open</h2><p>Open a project from the Dashboard first.</p></div>;
  }

  // ---- summary numbers (only what the outputs actually report) ----
  const q = scene?.quality ?? null;
  const solved = q?.reconstructed_shots_count ?? (scene ? scene.count_cameras : null);
  const total = project.image_count;
  const gsd = scene?.ortho_info && scene.ortho_info.width ? (scene.ortho_info.world_width / scene.ortho_info.width) * 100 : scene?.dsm_info?.pixel_size_m ? scene.dsm_info.pixel_size_m * 100 : null;
  const area = scene?.dsm_stats?.total_area_m2 ?? scene?.dtm_stats?.total_area_m2 ?? null;
  const areaText = area != null ? (area >= 1e5 ? `${(area / 1e6).toFixed(2)} km²` : `${Math.round(area).toLocaleString()} m²`) : surveyStats(images)?.area ?? "—";
  const elev = scene?.dsm_stats?.min_elevation != null && scene?.dsm_stats?.max_elevation != null ? `${Math.round(scene.dsm_stats.min_elevation)} – ${Math.round(scene.dsm_stats.max_elevation)} m` : "—";
  const faces = summary?.mesh.faces ?? scene?.textured_model_info?.faces ?? null;
  const clock = readClock(project);
  const took = summary?.processing_time.seconds ?? (clock?.end ? (clock.end - clock.start) / 1000 : null);
  const groupTimes = timing && timing.source === "measured"
    ? STAGE_GROUPS.map((g) => ({ ...g, sec: g.stages.reduce((a, k) => a + (timing.stages[k] ?? 0), 0) }))
    : null;

  const checks: { ok: boolean | null; label: string; value: string }[] = [];
  if (solved != null && total) checks.push({ ok: solved / total >= 0.95, label: "Cameras", value: `${solved} of ${total} calibrated` });
  if (q?.reprojection_error_pixels != null) checks.push({ ok: q.reprojection_error_pixels <= 1, label: "Reprojection error", value: `${q.reprojection_error_pixels.toFixed(2)} px` });
  if (q?.reconstructed_points_count != null) checks.push({ ok: null, label: "Tie points", value: count(q.reconstructed_points_count) ?? "—" });
  if (q) checks.push(q.has_gcp && q.gcp_count
    ? { ok: q.gcp_rms_3d_m != null ? q.gcp_rms_3d_m <= 0.05 : null, label: "Georeferencing", value: join(`${q.gcp_count} GCPs`, q.gcp_rms_3d_m != null ? `RMS ${(q.gcp_rms_3d_m * 100).toFixed(1)} cm` : null) }
    : { ok: null, label: "Georeferencing", value: "GPS only (no GCPs)" });

  const empty = !loading && (failed || readyCount === 0);

  const markers = marking
    ? (g.data?.gcps ?? []).flatMap((x) => {
        const pt = g.data?.positions?.points?.[x.label];
        const pos = pt?.marked ?? pt?.survey;
        return pos ? [{ id: x.label, label: x.label, position: pos as [number, number, number], active: g.sel === x.label, kind: (pt?.marked ? "pin" : "survey") as "pin" | "survey", title: `GCP ${x.label}` }] : [];
      })
    : [];

  let viewer: React.ReactNode = null;
  if (current && scene) {
    if (current.id === "ortho") viewer = <RasterViewer key={scene.ortho_preview_url!} url={scene.ortho_preview_url!} bounds={(scene.ortho_info?.bounds as Bounds) ?? null} measureVolume={scene.dsm_preview_url ? measureVolume("dsm") : null} />;
    else if (current.id === "dsm") viewer = <RasterViewer key={scene.dsm_preview_url!} url={scene.dsm_preview_url!} bounds={(scene.dsm_info?.bounds as Bounds) ?? null} sampleZ={sampleZ("dsm")} measureVolume={measureVolume("dsm")} legend={scene.dsm_info?.min_elevation != null && scene.dsm_info?.max_elevation != null ? { title: "Elevation (m)", min: scene.dsm_info.min_elevation, max: scene.dsm_info.max_elevation } : null} />;
    else if (current.id === "dtm") viewer = <RasterViewer key={scene.dtm_preview_url!} url={scene.dtm_preview_url!} bounds={(scene.dtm_info?.bounds as Bounds) ?? null} sampleZ={sampleZ("dtm")} measureVolume={measureVolume("dtm")} legend={scene.dtm_info?.min_elevation != null && scene.dtm_info?.max_elevation != null ? { title: "Elevation (m)", min: scene.dtm_info.min_elevation, max: scene.dtm_info.max_elevation } : null} />;
    else if (current.id === "contours") {
      const base = scene.hillshade_preview_url && scene.hillshade_info?.bounds ? { url: scene.hillshade_preview_url, b: scene.hillshade_info.bounds as Bounds } : scene.dtm_preview_url ? { url: scene.dtm_preview_url, b: (scene.dtm_info?.bounds as Bounds) ?? null } : scene.ortho_preview_url ? { url: scene.ortho_preview_url, b: (scene.ortho_info?.bounds as Bounds) ?? null } : null;
      viewer = base ? <RasterViewer key={base.url} url={base.url} bounds={base.b} lines={contourLines} sampleZ={scene.dtm_preview_url ? sampleZ("dtm") : null} /> : <div className="p3-rs-msg">The contour file is ready. Open its folder to view it.</div>;
    } else if (current.id === "cloud") {
      viewer = scene.dense_preview_url
        ? <SceneViewer cameras={[]} path={[]} points={[]} mode="3d" cloudUrl={scene.dense_preview_url} cloudRenderMode="points" cloudPointSizeMeters={scene.dense_preview_info?.coverage_point_size_m ?? null} showCameras={false} showFlightPath={false} markers={markers} onMarkerClick={(id) => g.setSel(id)} onHoverPoint={pickMode ? (p) => { hover.current = p; } : undefined} />
        : <div className="p3-rs-msg">{scene.dense_preview_error ?? "A preview of the point cloud is not available. Open its folder to view the full file."}</div>;
    } else if (current.id === "mesh") {
      viewer = scene.textured_model_url
        ? <SceneViewer cameras={[]} path={[]} points={[]} mode="3d" modelUrl={scene.textured_model_url} showCameras={false} showFlightPath={false} />
        : <div className="p3-rs-msg">{scene.textured_model_error ?? "A preview of the 3D model is not available. Open its folder to view the full file."}</div>;
    } else if (current.id === "report") {
      viewer = scene.report_url ? <iframe className="p3-rs-doc" title="Quality report" src={scene.report_url} /> : <div className="p3-rs-msg">Open the report from its folder.</div>;
    }
  }
  const is3d = current?.kind === "3d";
  const first2d = items.find((i) => i.kind === "2d" && i.ready);
  const first3d = items.find((i) => i.kind === "3d" && i.ready);

  return (
    <div className="p3-rs">
      <header className="p3-glass p3-tj-head">
        <div className="p3-tj-ttl">
          <h1>Results</h1>
          <span className="p3-tj-chip"><FolderIco size={15} />{project.dataset_name}</span>
          <span className="p3-tj-stat"><b>{project.image_count.toLocaleString()}</b> photos</span>
          {readyCount ? <span className="p3-rs-done"><CircleCheck size={15} />Completed{took ? ` · took ${clock2(took)}` : ""}</span> : null}
        </div>
        <div className="p3-rs-hb">
          <button type="button" onClick={() => runAction("open_project_folder", { path: project.root }).catch((e) => onNotice(e instanceof Error ? e.message : "Could not open the folder", true))}><FolderIco size={16} />Open folder</button>
          <button type="button" className={report ? "on" : ""} disabled={!readyCount} onClick={() => { setReport((v) => !v); setMarking(false); setPickMode(false); }}><ReportIco size={16} />{report ? "Back to viewer" : "Quality report"}</button>
          <button type="button" className="pri" disabled={!current || busyRel === "export"} onClick={() => exportItem()} title={current ? `Save ${current.name} with its side files as a zip` : undefined}><DownloadIco size={16} />{busyRel === "export" ? "Exporting…" : "Export"}</button>
        </div>
      </header>

      <div className={`p3-rs-body${pickMode ? " pickon" : ""}${rail || report ? " rail" : ""}${report ? " rep" : ""}${marking && current?.id === "cloud" ? " mark" : ""}`}>
        <section className={`p3-glass p3-rs-list${rail || report ? " rail" : ""}`}>
          <h2>
            {rail || report ? null : <span>Outputs<small>{loading ? "Loading…" : `${readyCount} ready`}</small></span>}
            <button type="button" className="rt" title={rail || report ? "Show the full list" : "Minimise the list"} aria-label={rail || report ? "Expand outputs" : "Minimise outputs"} onClick={() => { if (report) { setReport(false); setRail(false); } else setRail((v) => !v); }}>{rail || report ? <PanelLeftOpen size={17} /> : <PanelLeftClose size={17} />}</button>
          </h2>
          <div className="rows">
            {items.map((it) => (
              <div key={it.id} className={`p3-rs-it${current?.id === it.id && !report ? " sel" : ""}${it.ready ? "" : " off"}`}>
                <button type="button" className="main" disabled={!it.ready} onClick={() => { setSel(it.id); setRail(true); setReport(false); }} title={it.ready ? (rail || report ? it.name : undefined) : "Not made in this run"}>
                  {it.pic ? <span className="th" style={{ backgroundImage: `url(${it.pic})` }} /> : <span className="th ic"><ReportIco size={20} /></span>}
                  <span className="tx"><b>{it.name}</b><small>{it.ready ? it.sub || "Ready" : "Not made"}</small></span>
                </button>
                <button type="button" className="fo" disabled={!it.ready || busyRel === it.rel} title="Show in folder" aria-label={`Show ${it.name} in folder`} onClick={() => reveal(it.rel)}><FolderIco size={15} /></button>
              </div>
            ))}
          </div>
        </section>

        {report ? (
          <ReportView
            project={project}
            scene={scene}
            summary={summary}
            timing={timing}
            images={images}
            outputs={items.map((it) => ({ id: it.id, name: it.name, rel: it.rel, ready: it.ready, sub: it.sub }))}
            busyRel={busyRel}
            onShow={(id) => { setReport(false); setSel(id as ItemId); setRail(true); }}
            onReveal={reveal}
            onExport={(rel) => exportItem(items.find((x) => x.rel === rel) ?? null)}
            onEditGcps={() => { setReport(false); setSel("cloud"); setRail(true); setGcpOpen(true); }}
            onNotice={onNotice}
          />
        ) : (
        <>
        <div className="p3-rs-vw" onPointerDownCapture={(e) => { down.current = { x: e.clientX, y: e.clientY }; }} onClick={pickInCloud}>
          {viewer}
          {pickMode && marking && current?.id === "cloud" ? (
            <div className="p3-rs-fl pickbn" role="status">
              <span>{g.saving ? "Marking…" : <>Click the centre of the target for <b>GCP {g.sel}</b> in the point cloud</>}</span>
              <button type="button" onClick={() => setPickMode(false)}>Cancel</button>
            </div>
          ) : null}
          {current ? <div className="p3-rs-fl tl">{current.name}{current.sub ? <small>{current.sub}</small> : null}</div> : null}
          {current && current.kind !== "doc" ? (
            <div className="p3-rs-fl tr">
              <button type="button" className={!is3d ? "on" : ""} disabled={!first2d} onClick={() => first2d && setSel(first2d.id)}><MapIcon size={15} />2D</button>
              <button type="button" className={is3d ? "on" : ""} disabled={!first3d} onClick={() => first3d && setSel(first3d.id)}><Box size={15} />3D</button>
            </div>
          ) : null}
          {current?.id === "cloud" && !marking ? (
            <button type="button" className="p3-rs-fl addg" onClick={() => setGcpOpen(true)}><Plus size={16} />Add GCP</button>
          ) : null}
          {marking && current?.id === "cloud" ? <GcpList g={g} onAdd={() => setGcpOpen(true)} /> : null}
          {loading ? <div className="p3-rs-msg">Loading results…</div> : null}
          {empty ? (
            <div className="p3-pr-card">
              <h3>No results yet</h3>
              <p>{failed ?? "Process this project first. Maps and models will show here when processing is done."}</p>
              <button type="button" className="p3-btn go" onClick={onGoProcess}><Workflow size={16} />Go to Process</button>
            </div>
          ) : null}
        </div>

        {marking && current?.id === "cloud" ? (
          <GcpPanel project={project} g={g} onManage={() => setGcpOpen(true)} onClose={() => setMarking(false)} onReprocess={reprocess} reprocessing={reproc} pickMode={pickMode} onPick={() => setPickMode((v) => !v)} />
        ) : (
        <section className="p3-glass p3-rs-sum">
          <h2>Summary</h2>
          <div className="kp">
            <div><span>Cameras calibrated</span><b>{solved != null ? `${solved} / ${total}` : "—"}</b></div>
            <div><span>Average GSD</span><b>{gsd ? `${gsd.toFixed(2)} cm` : "—"}</b></div>
            <div><span>Area covered</span><b>{areaText}</b></div>
            <div><span>Dense points</span><b>{count(scene?.products?.point_count) ?? "—"}</b></div>
            <div><span>Mesh faces</span><b>{count(faces) ?? "—"}</b></div>
            <div><span>Elevation range</span><b>{elev}</b></div>
          </div>
          {checks.length ? (
            <>
              <div className="sub">Quality check</div>
              <div className="qc">
                {checks.map((c) => (
                  <div className="r" key={c.label}>
                    <span className={c.ok === true ? "ok" : c.ok === false ? "wn" : "nt"}>{c.ok === false ? <TriangleAlert size={17} /> : c.ok === true ? <CircleCheck size={17} /> : <Info size={17} />}</span>
                    {c.label}<em>{c.value}</em>
                  </div>
                ))}
              </div>
            </>
          ) : null}
          {groupTimes ? (
            <>
              <div className="sub">Processing time{timing && timing.runs > 1 ? <small> · average of {timing.runs} runs</small> : null}</div>
              <div className="tm">
                {groupTimes.map((g) => <div className="r" key={g.n}><i>{g.n}</i>{g.label}<b>{g.sec > 0 ? clock2(g.sec) : "—"}</b></div>)}
              </div>
            </>
          ) : null}
        </section>
        )}
        </>
        )}
      </div>
      {gcpOpen && project ? <GcpManager project={project} onClose={closeManager} onNotice={onNotice} /> : null}
    </div>
  );
}
