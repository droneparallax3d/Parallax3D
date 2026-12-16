// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  ChevronLeft,
  ChevronRight,
  FolderInput,
  ImageUp,
  Maximize,
  MapPinCheck,
  MapPinned,
  Play,
  Plus,
  SatelliteDish,
  SquareCheck,
  TriangleAlert,
  Trash,
  X,
} from "lucide-react";
import { runAction } from "../../actions/registry";
import type { ProjectInfo } from "../../actions/types";
import { browseImageFilesNative, browseImagesFolderNative } from "../../shared/api/client";
import type { ImageScanItem } from "../../shared/types";
import CoordinatesCard from "./CoordinatesCard";
import ScanLoader, { newScanId, useScanProgress } from "./ScanLoader";
import QualityDialog from "../process/QualityDialog";
import PhotoMap, { type MapStyle } from "./PhotoMap";
import "./trajectory.css";
import { AddPhotosIco, CameraIco, FolderIco, PositionIco, SharpnessIco } from "../../shared/icons";

type Props = {
  project: ProjectInfo | null;
  onProject: (project: ProjectInfo) => void;
  onGoDashboard: () => void;
  onStartMapping: () => void;
  /** Open GPS-PPK (geotag photos from the drone's GNSS log). */
  onGpsPpk?: () => void;
  onNotice: (text: string, bad?: boolean) => void;
};

type Picked = { images_path: string | null; image_files?: string[] | null } | null;
type Filter = "all" | "gps" | "issues";

const isBlurry = (im: ImageScanItem) => im.sharpness_status === "VERY_BLURRY" || im.sharpness_status === "BLUR_SUSPECTED";
const isIssue = (im: ImageScanItem) => !im.has_gps || isBlurry(im);
/** Flight order: capture time first (the order the drone flew), file name as the tie-break / fallback. */
export function inFlightOrder(list: ImageScanItem[]) {
  return [...list].sort((a, b) => {
    if (a.datetime && b.datetime && a.datetime !== b.datetime) return a.datetime < b.datetime ? -1 : 1;
    if (a.datetime && !b.datetime) return -1;
    if (!a.datetime && b.datetime) return 1;
    return a.name.localeCompare(b.name, undefined, { numeric: true });
  });
}
type Stats = { area: string; altitude: string; spacing: string };

/** Survey numbers worked out from the photos' own GPS: hull area, mean altitude, typical gap between shots. */
export function surveyStats(list: ImageScanItem[]): Stats | null {
  const g = list.filter((im) => im.has_gps && im.lat != null && im.lon != null);
  if (g.length < 2) return null;
  const lat0 = g.reduce((a, im) => a + (im.lat as number), 0) / g.length;
  const lon0 = g.reduce((a, im) => a + (im.lon as number), 0) / g.length;
  const kx = 111320 * Math.cos((lat0 * Math.PI) / 180);
  const ky = 110540;
  const pts = g.map((im) => ({ x: ((im.lon as number) - lon0) * kx, y: ((im.lat as number) - lat0) * ky }));
  const sorted = [...pts].sort((a, b) => a.x - b.x || a.y - b.y);
  const cross = (o: { x: number; y: number }, a: { x: number; y: number }, b: { x: number; y: number }) =>
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const half = (arr: typeof sorted) => {
    const h: typeof sorted = [];
    for (const p of arr) {
      while (h.length >= 2 && cross(h[h.length - 2], h[h.length - 1], p) <= 0) h.pop();
      h.push(p);
    }
    h.pop();
    return h;
  };
  const hull = [...half(sorted), ...half([...sorted].reverse())];
  let area = 0;
  for (let i = 0; i < hull.length; i++) {
    const a = hull[i];
    const b = hull[(i + 1) % hull.length];
    area += a.x * b.y - b.x * a.y;
  }
  area = Math.abs(area) / 2;
  const gaps: number[] = [];
  for (let i = 1; i < pts.length; i++) gaps.push(Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y));
  gaps.sort((a, b) => a - b);
  const alts = g.map((im) => im.alt).filter((v): v is number => v != null);
  return {
    area: area >= 10000 ? `${(area / 1e6).toFixed(2)} km²` : `${Math.round(area).toLocaleString()} m²`,
    altitude: alts.length ? `${Math.round(alts.reduce((a, v) => a + v, 0) / alts.length)} m` : "—",
    spacing: gaps.length ? `${gaps[Math.floor(gaps.length / 2)].toFixed(1)} m` : "—",
  };
}
const sep = (p: string) => (p.includes("\\") ? "\\" : "/");

function imageUrl(project: ProjectInfo, path: string, thumb: boolean) {
  return `/api/projects/image-file?${new URLSearchParams({
    project_path: project.project_path,
    dataset_name: project.dataset_name,
    path,
    thumb: thumb ? "1" : "0",
  }).toString()}`;
}

function bytes(n?: number | null) {
  if (!n) return "—";
  return n >= 1048576 ? `${(n / 1048576).toFixed(1)} MB` : `${Math.round(n / 1024)} KB`;
}

function sharpLabel(im: ImageScanItem) {
  if (im.sharpness_status === "GOOD") return { text: "Sharp", cls: "ok" };
  if (im.sharpness_status === "BLUR_SUSPECTED") return { text: "Possibly blurry", cls: "warn" };
  if (im.sharpness_status === "VERY_BLURRY") return { text: "Blurry", cls: "bad" };
  return null;
}

export default function TrajectoryScreen({ project, onProject, onGoDashboard, onStartMapping, onGpsPpk, onNotice }: Props) {
  const [busy, setBusy] = useState(false);
  /** Shown when the account's photo limit cut an import short (stays until closed). */
  const [limitWarn, setLimitWarn] = useState<string | null>(null);
  const [images, setImages] = useState<ImageScanItem[]>([]);
  const [loading, setLoading] = useState(false);
  const [scanId, setScanId] = useState<string | null>(null);
  const [importId, setImportId] = useState<string | null>(null);
  const activeId = importId ?? scanId;
  const { progress: scanProg, perSec: scanSpeed } = useScanProgress(activeId);
  const [selected, setSelected] = useState<string | null>(null);
  const [filter, setFilter] = useState<Filter>("all");
  const [selectMode, setSelectMode] = useState(false);
  const [picked, setPicked] = useState<Set<string>>(new Set());
  const [confirmDelete, setConfirmDelete] = useState<string[] | null>(null);
  const [mapStyle, setMapStyle] = useState<MapStyle>("satellite");
  const [full, setFull] = useState(false);
  const [quality, setQuality] = useState(false);

  const noticeRef = useRef(onNotice);
  noticeRef.current = onNotice;
  const imagesPath = project?.images_path ?? null;
  const photoCount = project?.image_count ?? 0;

  // Fast list first, then fill in sharpness scores in the background.
  useEffect(() => {
    if (!imagesPath || photoCount === 0) {
      setImages([]);
      return;
    }
    let alive = true;
    setLoading(true);
    const sid = newScanId();
    setScanId(sid);
    runAction("image_scan", { folder: imagesPath, include_sharpness: false, scan_id: sid, project_root: project?.root })
      .then((res) => {
        if (!alive) return;
        setImages(inFlightOrder(res.images));
        setLoading(false);
        setScanId(null);
        return runAction("image_scan", { folder: imagesPath, include_sharpness: true, project_root: project?.root });
      })
      .then((res) => {
        if (alive && res) setImages(inFlightOrder(res.images));
      })
      .catch((error) => {
        if (!alive) return;
        setLoading(false);
        setScanId(null);
        noticeRef.current(error instanceof Error ? error.message : "Could not read the photos", true);
      });
    return () => {
      alive = false;
    };
  }, [imagesPath, photoCount]);

  useEffect(() => {
    if (!images.length) {
      setSelected(null);
    } else if (!selected || !images.some((im) => im.path === selected)) {
      setSelected(images[0].path);
    }
  }, [images, selected]);

  const visible = useMemo(
    () => images.filter((im) => (filter === "gps" ? im.has_gps : filter === "issues" ? isIssue(im) : true)),
    [images, filter],
  );
  const mapPhotos = useMemo(
    () =>
      images
        .filter((im) => im.has_gps && im.lat != null && im.lon != null)
        .map((im) => ({ path: im.path, name: im.name, lat: im.lat as number, lon: im.lon as number })),
    [images],
  );
  const stats = useMemo(() => surveyStats(images), [images]);
  const noGps = images.filter((im) => !im.has_gps).length;
  const blurry = images.filter(isBlurry).length;
  const issues = images.filter(isIssue).length;
  const current = images.find((im) => im.path === selected) ?? null;
  const currentIndex = current ? images.indexOf(current) : -1;

  const move = useCallback(
    (delta: number) => {
      if (!images.length) return;
      const list = visible.length ? visible : images;
      const at = list.findIndex((im) => im.path === selected);
      const next = list[(Math.max(at, 0) + delta + list.length) % list.length];
      setSelected(next.path);
    },
    [images, visible, selected],
  );

  useEffect(() => {
    function onKey(event: KeyboardEvent) {
      const tag = (event.target as HTMLElement | null)?.tagName;
      if (tag === "INPUT" || tag === "TEXTAREA" || confirmDelete) return;
      if (event.key === "ArrowLeft") move(-1);
      else if (event.key === "ArrowRight") move(1);
      else if (event.key === "Escape") setFull(false);
    }
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [move, confirmDelete]);

  async function importPicked(result: Picked) {
    if (!project || !result) return;
    const files = result.image_files?.length ? result.image_files : null;
    if (!files && !result.images_path) {
      onNotice("No photos were selected.", true);
      return;
    }
    setBusy(true);
    const iid = newScanId();
    setImportId(iid);
    try {
      const res = await runAction("import_images", {
        project_path: project.project_path,
        dataset_name: project.dataset_name,
        ...(files ? { source_files: files } : { source_folder: result.images_path }),
        scan_id: iid,
      });
      onProject(res.project);
      onNotice(`Added ${res.imported.toLocaleString()} photo${res.imported === 1 ? "" : "s"}.`);
      if (res.limit) setLimitWarn(res.limit.message);
    } catch (error) {
      const text = error instanceof Error ? error.message : "Could not add photos";
      if (/photos per dataset/i.test(text)) setLimitWarn(text);
      onNotice(text, true);
    } finally {
      setImportId(null);
      setBusy(false);
    }
  }

  const addPhotos = async () => importPicked(await browseImageFilesNative("Select drone photos"));
  const addFolder = async () => importPicked(await browseImagesFolderNative("Select folder with drone photos"));

  async function deletePhotos(paths: string[]) {
    if (!project || !paths.length) return;
    setBusy(true);
    try {
      const res = await runAction("remove_images", {
        project_path: project.project_path,
        dataset_name: project.dataset_name,
        paths,
      });
      // Compare paths the way Windows does (slashes and case), so a deleted photo always leaves the list.
      const norm = (v: string) => v.replace(/\\/g, "/").toLowerCase();
      const gone = new Set([...res.paths, ...(res.items ?? [])].map(norm));
      setImages((list) => list.filter((im) => !gone.has(norm(im.path))));
      const left = [...(res.failed ?? []), ...(res.skipped ?? [])];
      setConfirmDelete(null);
      onProject(res.project);
      if (left.length) {
        // keep the photos that could not be deleted selected so they can be tried again
        setPicked(new Set(left));
        onNotice(`Deleted ${res.removed.toLocaleString()} of ${paths.length.toLocaleString()} photos. ${left.length.toLocaleString()} could not be deleted (in use by another program) - they stay selected, try Delete again.`, true);
      } else {
        setPicked(new Set());
        setSelectMode(false);
        onNotice(`Deleted ${res.removed.toLocaleString()} photo${res.removed === 1 ? "" : "s"}.`);
      }
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Could not delete the photos", true);
    } finally {
      setBusy(false);
    }
  }

  function clickThumb(im: ImageScanItem) {
    setSelected(im.path);
    if (selectMode) {
      setPicked((set) => {
        const next = new Set(set);
        if (next.has(im.path)) next.delete(im.path);
        else next.add(im.path);
        return next;
      });
    }
  }

  async function openFolder(path: string | null) {
    if (!path) return;
    try {
      await runAction("open_project_folder", { path });
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Could not open the folder", true);
    }
  }

  if (!project) {
    return (
      <div className="p3-glass p3-tj-body" style={{ flex: 1 }}>
        <div className="p3-tj-note">
          No project is open.<br />
          <button type="button" className="p3-btn primary" style={{ marginTop: 14 }} onClick={onGoDashboard}>Go to Dashboard</button>
        </div>
      </div>
    );
  }

  const photos = project.image_count;
  const geotagged = project.geotagged_count;
  const loaderEl = (
    importId || (loading && scanId) ? <ScanLoader
          progress={scanProg}
          perSec={scanSpeed}
          onCancel={importId ? undefined : () => {
            if (scanId) void fetch(`/api/project/scan-cancel?scan_id=${encodeURIComponent(scanId)}`, { method: "POST" }).catch(() => undefined);
          }}
        /> : null
  );
  const header = (
    <>
    {loaderEl}
    {limitWarn ? (
      <div className="p3-limit-warn" role="alert">
        <span>{limitWarn}</span>
        <button type="button" onClick={() => setLimitWarn(null)}>OK</button>
      </div>
    ) : null}
    <header className="p3-glass p3-tj-head">
      <div className="p3-tj-ttl">
        <h1>Trajectory</h1>
        <span className="p3-tj-chip" title={project.root}><FolderIco size={15} />{project.dataset_name}</span>
        <span className="p3-tj-stat"><b>{photos.toLocaleString()}</b> photos</span>
        <span className="p3-tj-stat"><b>{geotagged.toLocaleString()}</b> geotagged</span>
      </div>
      <div className="p3-tj-tools">
        <button type="button" className="p3-btn primary" onClick={addPhotos} disabled={busy}><AddPhotosIco size={18} />Add photos</button>
        <button type="button" className="p3-btn light" onClick={addFolder} disabled={busy}><FolderIco size={18} />Add folder</button>
        <button type="button" className="p3-btn light" onClick={() => (onGpsPpk ? onGpsPpk() : onNotice("GPS-PPK tools are being rebuilt."))}><SatelliteDish size={18} />Geotag with GPS-PPK</button>
      </div>
    </header>
    </>
  );

  if (photos === 0) {
    return (
      <div className={`p3-tj${limitWarn ? " warn" : ""}`}>
        {header}
        <section className="p3-glass p3-tj-body">
          <div className="p3-tj-drop">
            <div className="p3-tj-ring"><ImageUp size={44} /></div>
            <h2>Add your drone photos</h2>
            <p>Add photos or a whole folder to begin.<br />JPG / JPEG · up to thousands of photos</p>
            <div className="row">
              <button type="button" className="p3-btn primary" onClick={addPhotos} disabled={busy}><AddPhotosIco size={18} />Add photos</button>
              <button type="button" className="p3-btn light" onClick={addFolder} disabled={busy}><FolderIco size={18} />Add folder</button>
            </div>
          </div>
          <div className="p3-tj-steps">
            <div className="p3-tj-step"><u><AddPhotosIco size={22} /></u><b>Add photos</b><span>Import the drone images of this survey.</span></div>
            <div className="p3-tj-step"><u><MapPinned size={22} /></u><b>Check positions</b><span>Photos with GPS appear on the map. Missing GPS? Geotag them with PPK.</span></div>
            <div className="p3-tj-step"><u><Play size={22} /></u><b>Start mapping</b><span>Continue to Process once photos are placed.</span></div>
          </div>
        </section>
      </div>
    );
  }

  const label = current ? sharpLabel(current) : null;
  const score = current?.sharpness_score ?? null;
  // One photo folder per project: photos are copied straight into it and geotagged there.
  const geoDir = imagesPath ?? `${project.root}${sep(project.root)}All_Geotagged_Images`;
  const flights = project.source_folders ?? [];
  const dash = "—";

  return (
    <div className={`p3-tj2${limitWarn ? " warn" : ""}`}>
      {header}
      <div className="p3-tj-b4">
        <section className="p3-glass p3-tj-pnl">
          <h2>
            Photos
            <span className="p3-tj-hd">
              <small>{images.length.toLocaleString()}</small>
              <button
                type="button"
                className="p3-tj-ghost"
                onClick={() => {
                  setSelectMode((on) => !on);
                  setPicked(new Set());
                }}
              >
                {selectMode ? <X size={14} /> : <SquareCheck size={14} />}{selectMode ? "Cancel" : "Select"}
              </button>
            </span>
          </h2>
          <div className="p3-tj-tabs">
            <button type="button" className={filter === "all" ? "on" : ""} onClick={() => setFilter("all")}>All</button>
            <button type="button" className={filter === "gps" ? "on" : ""} onClick={() => setFilter("gps")}>With GPS</button>
            <button type="button" className={filter === "issues" ? "on" : ""} onClick={() => setFilter("issues")}>Issues {issues}</button>
          </div>
          <div className="p3-tj-grid">
            {loading && !images.length ? <div className="p3-tj-empty">Reading photos…</div> : null}
            {visible.map((im) => (
              <button
                type="button"
                key={im.path}
                className={`p3-tj-th ${im.path === selected ? "on" : ""} ${picked.has(im.path) ? "pk" : ""}`}
                onClick={() => clickThumb(im)}
              >
                <img src={imageUrl(project, im.path, true)} alt="" loading="lazy" decoding="async" />
                {!im.has_gps ? <em className="nb">No GPS</em> : isBlurry(im) ? <em className="nb bl">Blurry</em> : null}
                {selectMode ? <u className={`ck ${picked.has(im.path) ? "on" : ""}`}>{picked.has(im.path) ? "✓" : ""}</u> : null}
                <span>{im.name}</span>
              </button>
            ))}
            {!loading && !visible.length ? <div className="p3-tj-empty">No photos in this view.</div> : null}
          </div>
          {selectMode ? (
            <div className="p3-tj-bulk">
              <button type="button" className="p3-tj-ghost" onClick={() => setPicked(new Set(visible.map((im) => im.path)))}>Select all</button>
              <button type="button" className="p3-tj-ghost" onClick={() => setPicked(new Set())}>Clear</button>
              <span className="sp" />
              <button type="button" className="p3-tj-danger" disabled={!picked.size || busy} onClick={() => setConfirmDelete([...picked])}>
                <Trash size={15} />Delete {picked.size || ""}
              </button>
            </div>
          ) : null}
        </section>

        <div className="p3-tj-mapc">
          <PhotoMap photos={mapPhotos} selectedPath={selected} pickedPaths={picked} style={mapStyle} onSelect={setSelected} />
          <div className="p3-tj-fl p3-tj-seg">
            <button type="button" className={mapStyle === "satellite" ? "on" : ""} onClick={() => setMapStyle("satellite")}>Satellite</button>
            <button type="button" className={mapStyle === "streets" ? "on" : ""} onClick={() => setMapStyle("streets")}>Street</button>
          </div>
          <div className="p3-tj-fl p3-tj-leg">
            <span><i style={{ background: "#0a64e8" }} />Geotagged {mapPhotos.length.toLocaleString()}</span>
            <span><i style={{ background: "#f59e0b" }} />No GPS {noGps.toLocaleString()}</span>
          </div>
          {stats ? (
            <div className="p3-tj-fl p3-tj-info">
              <div>Flight area<b>{stats.area}</b></div>
              <div>Mean altitude<b>{stats.altitude}</b></div>
              <div>Photo spacing<b>{stats.spacing}</b></div>
            </div>
          ) : null}
          {!mapPhotos.length && !loading ? <div className="p3-tj-fl p3-tj-nomap">No photo has GPS yet. Geotag them with GPS-PPK to see the flight path.</div> : null}
        </div>

        <section className="p3-glass p3-tj-pnl p3-tj-right">
          {current ? (
            <>
              <div className="p3-tj-view">
                <img src={imageUrl(project, current.path, true)} alt={current.name} />
                <div className="p3-tj-fl p3-tj-vt">{current.name}<small>{currentIndex + 1} of {images.length}</small></div>
                <div className="p3-tj-fl p3-tj-tools2">
                  <button type="button" title="Full size" onClick={() => setFull(true)}><Maximize size={17} /></button>
                  <button type="button" title="Delete this photo" className="del" onClick={() => setConfirmDelete([current.path])}><Trash size={17} /></button>
                </div>
                <button type="button" className="p3-tj-fl p3-tj-arrow l" onClick={() => move(-1)} aria-label="Previous photo"><ChevronLeft size={20} /></button>
                <button type="button" className="p3-tj-fl p3-tj-arrow r" onClick={() => move(1)} aria-label="Next photo"><ChevronRight size={20} /></button>
              </div>

              <section className="p3-tj-ic">
                <h3><u><PositionIco size={16} /></u>Position</h3>
                <div className="k2">
                  <div><span>Latitude</span><b>{current.lat != null ? `${current.lat.toFixed(6)}°` : dash}</b></div>
                  <div><span>Longitude</span><b>{current.lon != null ? `${current.lon.toFixed(6)}°` : dash}</b></div>
                  <div><span>Altitude</span><b>{current.alt != null ? `${current.alt.toFixed(1)} m` : dash}</b></div>
                  <div><span>Taken</span><b>{current.datetime ?? dash}</b></div>
                </div>
              </section>

              <section className="p3-tj-ic">
                <h3><u><SharpnessIco size={16} /></u>Sharpness</h3>
                {score != null && label ? (
                  <div className="sh">
                    <b>{Math.round(score)}</b>
                    <div className={`bar ${label.cls}`}><i style={{ width: `${Math.max(4, Math.min(100, (score / 300) * 100))}%` }} /></div>
                    <i className={`tag ${label.cls}`}>{label.text}</i>
                  </div>
                ) : (
                  <div className="p3-tj-muted">{loading || photoCount > 0 ? "Measuring…" : dash}</div>
                )}
              </section>

              <section className="p3-tj-ic">
                <h3><u><CameraIco size={16} /></u>Camera</h3>
                <div className="k2">
                  <div><span>Model</span><b>{current.camera || current.make || dash}</b></div>
                  <div><span>Focal length</span><b>{current.focal_length ? `${current.focal_length} mm` : dash}</b></div>
                  <div><span>Resolution</span><b>{current.width && current.height ? `${current.width} × ${current.height}` : dash}</b></div>
                  <div><span>Size</span><b>{bytes(current.file_size)}</b></div>
                </div>
              </section>

              <CoordinatesCard project={project} onNotice={onNotice} />
            </>
          ) : (
            <div className="p3-tj-empty">Reading photos…</div>
          )}
        </section>
      </div>

      <section className="p3-glass p3-tj-bot">
        <div className="pr fl">
          <u><FolderInput size={16} /></u>
          <div>
            <small>Photos added from · {flights.length} flight{flights.length === 1 ? "" : "s"}</small>
            {flights.length ? (
              <ul className="p3-tj-flights">
                {flights.map((f, i) => (
                  <li key={f.path}>
                    <span className="n">Flight {i + 1}</span>
                    <b title={f.path}>{f.path}</b>
                    <span className="c">{f.count.toLocaleString()} photos</span>
                    <button type="button" className="x" title="Remove this folder's photos from the project" disabled={busy || !f.count} onClick={() => setConfirmDelete(f.files)}><X size={13} /></button>
                  </li>
                ))}
              </ul>
            ) : (
              <b>{photoCount ? "Added before folders were tracked" : dash}</b>
            )}
          </div>
          <button type="button" className="p3-tj-ghost" title="Add another folder (flight)" onClick={addFolder} disabled={busy}><Plus size={14} /></button>
        </div>
        <div className="pr">
          <u className="g"><MapPinCheck size={16} /></u>
          <div><small>Geotagged photos will be saved to</small><b title={geoDir}>{geoDir}</b></div>
          <button type="button" className="p3-tj-ghost" title="Open folder" onClick={() => openFolder(imagesPath ?? project.root)}><FolderIco size={14} /></button>
        </div>
        <div className="go-wrap">
          <div className="sm">
            <b>{geotagged.toLocaleString()}</b> of {photos.toLocaleString()} placed<br />
            {noGps} without GPS · {blurry} blurry
          </div>
          <button type="button" className="p3-btn go" onClick={() => setQuality(true)}>
            <Play size={18} />Start mapping
          </button>
        </div>
        {noGps > 0 ? (
          <div className="p3-tj-warn"><TriangleAlert size={15} />{noGps} photo{noGps === 1 ? "" : "s"} have no GPS. They will still be used, but geotag them for best results.</div>
        ) : null}
      </section>

      {quality && project ? <QualityDialog project={project} photoCount={photos} onClose={() => setQuality(false)} onStarted={() => { setQuality(false); onStartMapping(); }} /> : null}

      {confirmDelete ? (
        <div className="p3-tj-scrim" role="dialog" aria-modal="true" onMouseDown={() => !busy && setConfirmDelete(null)}>
          <div className="p3-tj-dlg" onMouseDown={(e) => e.stopPropagation()}>
            <div className="ib"><Trash size={26} /></div>
            <h3>Delete {confirmDelete.length} photo{confirmDelete.length === 1 ? "" : "s"}?</h3>
            <p>These photos will be removed from this project and will not be used for mapping.</p>
            <div className="note">Your original files outside the project are not touched.</div>
            <div className="row">
              <button type="button" className="p3-tj-ghost" disabled={busy} onClick={() => setConfirmDelete(null)}>Cancel</button>
              <button type="button" className="p3-tj-danger" disabled={busy} onClick={() => deletePhotos(confirmDelete)}>
                <Trash size={15} />{busy ? "Deleting…" : `Delete ${confirmDelete.length} photo${confirmDelete.length === 1 ? "" : "s"}`}
              </button>
            </div>
          </div>
        </div>
      ) : null}

      {full && current ? (
        <div className="p3-tj-scrim dark" onMouseDown={() => setFull(false)}>
          <img className="p3-tj-fullimg" src={imageUrl(project, current.path, false)} alt={current.name} />
          <button type="button" className="p3-tj-fl p3-tj-x" onClick={() => setFull(false)} aria-label="Close"><X size={20} /></button>
        </div>
      ) : null}
    </div>
  );
}
