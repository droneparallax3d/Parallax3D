// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useRef, useState } from "react";
import { createPortal } from "react-dom";
import { ArrowRight, CircleCheck, Crosshair, List, RefreshCw, X } from "lucide-react";
import { runAction } from "../../actions/registry";
import type { ProjectInfo } from "../../actions/types";
import type { GcpPoint } from "../../shared/types";
import type { Gcps } from "./useGcps";
import type { GeoidModel, HeightDatumSetting, PhotoHeightDatum } from "../../actions/types";
import GcpMarkPad from "./GcpMarkPad";

const sepOf = (p: string) => (p.includes("\\") ? "\\" : "/");
const f3 = (n: number) => n.toLocaleString("en-US", { minimumFractionDigits: 3, maximumFractionDigits: 3 });

type Tab = "best" | "marked" | "all";

function cropUrl(project: ProjectInfo, imagesPath: string, name: string, cx: number, cy: number, win: number, out: number) {
  const path = `${imagesPath}${sepOf(imagesPath)}${name}`;
  return `/api/projects/image-crop?${new URLSearchParams({
    project_path: project.project_path, dataset_name: project.dataset_name, path,
    cx: String(cx), cy: String(cy), window: String(win), out: String(out),
  }).toString()}`;
}

type Props = {
  project: ProjectInfo;
  g: Gcps;
  onManage: () => void;
  onClose: () => void;
  onReprocess: () => void;
  reprocessing: boolean;
  pickMode: boolean;
  onPick: () => void;
};

/** Right-hand marking panel: the chosen GCP, how well it is marked, the photo to click on, and Reprocess. */
export default function GcpPanel({ project, g, onManage, onClose, onReprocess, reprocessing, pickMode, onPick }: Props) {
  const gcps = g.data?.gcps ?? [];
  const gcp: GcpPoint | undefined = gcps.find((x) => x.label === g.sel);
  const status = (g.data?.mark_status ?? {})[gcp?.label ?? ""] ?? {};
  const imagesPath = g.data?.images_path ?? "";
  const [tab, setTab] = useState<Tab>("best");
  const [big, setBig] = useState(false);
  const [hd, setHd] = useState<HeightDatumSetting | null>(null);
  const [hdBusy, setHdBusy] = useState(false);
  const [hdErr, setHdErr] = useState<string | null>(null);
  const [img, setImg] = useState<string | null>(null);
  // the spot each photo was first shown at; the zoomed view stays centred here while you mark
  const base = useRef<Record<string, { cx: number; cy: number }>>({});

  const obs = gcp?.observations ?? [];
  const isManual = (n: string) => status[n] === "manual";
  const lists = useMemo(() => ({
    best: obs.filter((o) => !isManual(o.image_name)),
    marked: obs.filter((o) => isManual(o.image_name)),
    all: obs,
  // eslint-disable-next-line react-hooks/exhaustive-deps
  }), [obs, status]);
  const shown = lists[tab];

  // A new GCP: start on its first photo without a mark of your own.
  useEffect(() => {
    setTab("best");
    const first = obs.find((o) => !isManual(o.image_name)) ?? obs[0];
    setImg(first?.image_name ?? null);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [gcp?.label]);

  const cur = obs.find((o) => o.image_name === img) ?? null;
  const m = gcp ? g.meters[gcp.label] : undefined;
  const nManual = lists.marked.length;
  const pct = m?.available ? Math.round(m.percent) : nManual ? null : 0;
  const ok = pct != null && pct >= 100;
  const need = m?.available ? Math.max(0, m.more_needed) : Math.max(0, 3 - nManual);
  const markedCount = gcps.filter((x) => g.manualOf(x).length > 0).length;
  const weak = gcps.filter((x) => g.manualOf(x).length > 0 && g.stateOf(x) !== "done").length;
  const allDone = gcps.length > 0 && markedCount === gcps.length;

  function place(x: number, y: number) {
    if (!gcp || !cur || g.saving) return;
    const done = cur.image_name;
    const next = obs.find((o) => o.image_name !== done && !isManual(o.image_name));
    void g.mark(gcp, done, x, y).then(() => {
      if (next && tab === "best") setImg(next.image_name);
    });
  }
  const gi = gcps.findIndex((x) => x.label === g.sel);
  const nextGcp = gcps.length > 1 ? gcps[(gi + 1) % gcps.length] : null;

  useEffect(() => {
    if (!big) return;
    const k = (e: KeyboardEvent) => { if (e.key === "Escape") setBig(false); };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  }, [big]);

  const dsKey = `${project.project_path}|${project.dataset_name}`;
  useEffect(() => {
    let alive = true;
    runAction("get_height_datum", { project_path: project.project_path, dataset_name: project.dataset_name })
      .then((r) => alive && setHd(r)).catch(() => undefined);
    return () => { alive = false; };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dsKey]);
  async function setHeights(datum: PhotoHeightDatum, geoid: GeoidModel) {
    if (hdBusy) return;
    setHdBusy(true); setHdErr(null);
    try {
      setHd(await runAction("save_height_datum", { project_path: project.project_path, dataset_name: project.dataset_name, photo_height_datum: datum, geoid_model: geoid }));
    } catch (e) {
      setHdErr(e instanceof Error ? e.message : "Could not save the height system");
    } finally {
      setHdBusy(false);
    }
  }

  const curState = cur ? status[cur.image_name] ?? "" : "";
  const hint = !cur ? "" : g.saving ? "Saving…" : curState === "manual" ? "Marked ✓ · click to move" : "Click the target centre";

  function padOf(large: boolean) {
    if (!gcp || !cur) return null;
    const k = `${gcp.label}|${cur.image_name}`;
    const bs = (base.current[k] ??= { cx: cur.pixel_x, cy: cur.pixel_y });
    return (
      <GcpMarkPad
        key={`${k}|${large}`}
        src={(cx, cy, w, o) => cropUrl(project, imagesPath, cur.image_name, cx, cy, w, o)}
        cx={bs.cx} cy={bs.cy}
        mark={curState === "manual" ? { x: cur.pixel_x, y: cur.pixel_y } : null}
        name={cur.image_name} hint={hint} ok={curState === "manual"} onMark={place}
        onExpand={large ? undefined : () => setBig(true)}
      />
    );
  }
  const segs = (
    <div className="seg">
      <button type="button" className={tab === "best" ? "on" : ""} onClick={() => setTab("best")}>To mark {lists.best.length}</button>
      <button type="button" className={tab === "marked" ? "on" : ""} onClick={() => setTab("marked")}>Marked {lists.marked.length}</button>
      <button type="button" className={tab === "all" ? "on" : ""} onClick={() => setTab("all")}>All {obs.length}</button>
    </div>
  );
  const thumbs = (
    <>
      {shown.map((o) => {
        const s = status[o.image_name] ?? "";
        return (
          <button type="button" key={o.image_name} className={`${s}${img === o.image_name ? " a" : ""}`} onClick={() => setImg(o.image_name)} title={o.image_name}>
            <img loading="lazy" src={cropUrl(project, imagesPath, o.image_name, o.pixel_x, o.pixel_y, 700, 200)} alt="" />
            <em>{o.image_name.replace(/\.[^.]+$/, "")}</em>
          </button>
        );
      })}
      {!shown.length ? <div className="p3-gp-empty sm">{tab === "marked" ? "No marks of yours yet." : "Nothing here."}</div> : null}
    </>
  );
  const host = document.querySelector(".p3-app") ?? document.body;

  return (
    <section className="p3-glass p3-gp">
      <h2>
        <span>GCP marking</span>
        <span className="hb">
          <button type="button" className="mg" onClick={onManage}><List size={14} />Manage GCPs</button>
          <button type="button" className="cl" onClick={onClose} aria-label="Close GCP marking" title="Back to summary"><X size={16} /></button>
        </span>
      </h2>

      {!gcp ? (
        <div className="p3-gp-empty">{g.loading ? "Loading GCPs…" : "No GCPs yet. Use Manage GCPs to add them."}</div>
      ) : (
        <>
          <div className="p3-gp-prog"><span>GCPs marked <b>{markedCount} of {gcps.length}</b></span><span className="bar"><i style={{ width: `${gcps.length ? (markedCount / gcps.length) * 100 : 0}%` }} /></span></div>
          <button type="button" className={`p3-gp-pick${pickMode ? " on" : ""}`} onClick={onPick} disabled={g.saving}>
            <Crosshair size={16} />{pickMode ? "Click the target in the point cloud…" : "Mark in point cloud"}
          </button>
          <div className="kv">
            <div><span>X [m]</span><b>{f3(gcp.x)}</b></div>
            <div><span>Y [m]</span><b>{f3(gcp.y)}</b></div>
            <div><span>Z [m]</span><b>{f3(gcp.z)}</b></div>
          </div>
          <div className={`mt${ok ? " ok" : ""}`} role="status">
            <b>{pct == null ? "…" : `${pct} %`}</b>
            <span className="bar"><i style={{ width: `${pct ?? 0}%` }} /></span>
            <span className="tx">{ok ? (m?.uncertainty_m ? `Enough · placed to ${(m.uncertainty_m.total * 100).toFixed(1)} cm` : "Enough") : `${nManual} of ${nManual + need} photos marked · ${need} more needed`}</span>
          </div>
          {m?.message && !ok && nManual ? <div className="p3-gp-note">{m.message}</div> : null}

          {cur ? padOf(false) : <div className="p3-gp-empty">No photo sees this GCP yet.</div>}

          <div className="sub"><span>Photos that see this point</span></div>
          {segs}
          <div className="th">{thumbs}</div>
        </>
      )}

      {gcp && nextGcp ? (
        <button type="button" className={`p3-gp-next${g.stateOf(gcp) === "done" ? " pri" : ""}`} onClick={() => g.setSel(nextGcp.label)}>
          <span>GCP {gi + 1} of {gcps.length}</span><b>Next GCP {nextGcp.label}<ArrowRight size={15} /></b>
        </button>
      ) : null}

      {allDone ? (
        <div className="p3-gp-bot">
          <div className="p3-gp-ht" role="group" aria-label="Height system">
            <span className="lb">Heights are<small>Same system as your photos and GCP file</small></span>
            <span className="sg">
              <button type="button" className={hd?.photo_height_datum !== "orthometric" ? "on" : ""} disabled={!hd || hdBusy} onClick={() => hd && setHeights("ellipsoidal", hd.geoid_model)}>Ellipsoidal</button>
              <button type="button" className={hd?.photo_height_datum === "orthometric" ? "on" : ""} disabled={!hd || hdBusy} onClick={() => hd && setHeights("orthometric", hd.geoid_model)}>Geoid</button>
            </span>
            {hd?.photo_height_datum === "orthometric" ? (
              <span className="sg sm">
                {(["EGM2008", "EGM96"] as GeoidModel[]).map((mo) => (
                  <button type="button" key={mo} className={hd.geoid_model === mo ? "on" : ""} disabled={hdBusy} onClick={() => setHeights("orthometric", mo)}>{mo}</button>
                ))}
              </span>
            ) : null}
            {hdErr ? <em className="er">{hdErr}</em> : hd?.warnings?.length ? <em className="wn">{hd.warnings[0]}</em> : null}
          </div>
          <div className="rp">
            <span className="ic"><CircleCheck size={22} /></span>
            <span className="tx"><b>All {gcps.length} GCPs are marked</b><small>{gcps.length < 3 ? "At least 3 GCPs are needed to georeference" : weak ? `Reprocess to use them · ${weak} could use more marks` : "Reprocess to use them for accuracy"}</small></span>
            <button type="button" disabled={reprocessing || gcps.length < 3} onClick={onReprocess}><RefreshCw size={16} />{reprocessing ? "Starting…" : "Reprocess"}</button>
          </div>
        </div>
      ) : null}
      {big && gcp && cur ? createPortal(
        <div className="p3-q-scrim p3-gx-scrim" role="dialog" aria-modal="true" aria-label="Mark GCP" onMouseDown={() => setBig(false)}>
          <div className="p3-gx" onMouseDown={(e) => e.stopPropagation()}>
            <div className="hd">
              <b>GCP {gcp.label}</b>
              <span className={`pc${ok ? " ok" : ""}`}>{pct == null ? "…" : `${pct} %`} {ok ? "· Enough" : nManual ? `· ${m && m.more_needed > 0 ? `${m.more_needed} more` : "checking"}` : "· Click the target"}</span>
              <span className="sp" />
              {nextGcp ? <button type="button" className="nx" onClick={() => g.setSel(nextGcp.label)}>Next GCP {nextGcp.label}<ArrowRight size={14} /></button> : null}
              <button type="button" className="x" onClick={() => setBig(false)} aria-label="Close"><X size={18} /></button>
            </div>
            <div className="bd">{padOf(true)}</div>
            <div className="ft">{segs}<div className="th row">{thumbs}</div></div>
          </div>
        </div>,
        host,
      ) : null}
    </section>
  );
}
