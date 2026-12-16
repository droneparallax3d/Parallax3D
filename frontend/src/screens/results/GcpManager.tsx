// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useState } from "react";
import { createPortal } from "react-dom";
import { Globe, MapPin, Plus, Trash2, Upload, X } from "lucide-react";
import { runAction } from "../../actions/registry";
import type { ProjectInfo } from "../../actions/types";
import { browseGcpFileNative } from "../../shared/api/client";
import type { GcpPoint } from "../../shared/types";
import "./gcp.css";

type Props = { project: ProjectInfo; onClose: () => void; onNotice: (text: string, bad?: boolean) => void };

/** One editable row. Text fields so half-typed numbers stay as typed. */
type Row = { key: string; label: string; x: string; y: string; z: string; ah: string; av: string; isNew: boolean; marks: number; orig?: string };

const NEED_FOR_GEOREF = 3;
const MIN_MARKS = 2;

function toRow(g: GcpPoint): Row {
  const marks = g.suggested ? 0 : g.observations.length;
  const f = (v: number) => String(v);
  const row = { key: g.label, label: g.label, x: f(g.x), y: f(g.y), z: f(g.z), ah: g.accuracy_horizontal != null ? f(g.accuracy_horizontal) : "", av: g.accuracy_vertical != null ? f(g.accuracy_vertical) : "", isNew: false, marks };
  return { ...row, orig: JSON.stringify([row.x, row.y, row.z, row.ah, row.av]) };
}
const sig = (r: Row) => JSON.stringify([r.x, r.y, r.z, r.ah, r.av]);
const num = (s: string) => (s.trim() === "" ? NaN : Number(s));
const valid = (r: Row) => r.label.trim() !== "" && Number.isFinite(num(r.x)) && Number.isFinite(num(r.y)) && Number.isFinite(num(r.z));
const dirty = (r: Row) => r.isNew || r.orig !== sig(r);

export default function GcpManager({ project, onClose, onNotice }: Props) {
  const [rows, setRows] = useState<Row[]>([]);
  const [crs, setCrs] = useState("");
  const [loading, setLoading] = useState(true);
  const [busy, setBusy] = useState(false);
  const [picked, setPicked] = useState<Set<string>>(new Set());
  const [err, setErr] = useState<string | null>(null);
  const ds = { project_path: project.project_path, dataset_name: project.dataset_name };

  function load(list: { gcps: GcpPoint[]; projection: string }) {
    setRows(list.gcps.map(toRow));
    setCrs(list.projection || "");
  }
  useEffect(() => {
    let alive = true;
    runAction("list_gcps", ds).then((r) => { if (alive) { load(r); setLoading(false); } })
      .catch((e) => { if (alive) { setErr(e instanceof Error ? e.message : "Could not read the GCP list"); setLoading(false); } });
    return () => { alive = false; };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [project.project_path, project.dataset_name]);
  useEffect(() => {
    const k = (e: KeyboardEvent) => { if (e.key === "Escape" && !busy) onClose(); };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  }, [busy, onClose]);

  const set = (key: string, patch: Partial<Row>) => setRows((rs) => rs.map((r) => (r.key === key ? { ...r, ...patch } : r)));
  function addPoint() {
    const used = new Set(rows.map((r) => r.label));
    let n = rows.length + 1;
    while (used.has(String(n))) n += 1;
    setRows((rs) => [...rs, { key: `new-${n}`, label: String(n), x: "", y: "", z: "", ah: "0.02", av: "0.02", isNew: true, marks: 0 }]);
  }
  const pending = rows.filter(dirty);
  const bad = pending.filter((r) => !valid(r));
  const dupes = new Set(rows.map((r) => r.label.trim()).filter((l, i, a) => a.indexOf(l) !== i));

  async function save() {
    if (bad.length || dupes.size) return;
    setBusy(true); setErr(null);
    try {
      let last = null;
      for (const r of pending) {
        const old = rows.find((o) => o.key === r.key);
        const gcp: GcpPoint = {
          label: r.label.trim(), x: num(r.x), y: num(r.y), z: num(r.z),
          accuracy_horizontal: Number.isFinite(num(r.ah)) ? num(r.ah) : null,
          accuracy_vertical: Number.isFinite(num(r.av)) ? num(r.av) : null,
          observations: [],
        };
        // Keep the marks already placed on photos: ask the backend for the saved ones first.
        if (!r.isNew && old) {
          const cur = (await runAction("list_gcps", ds)).gcps.find((g) => g.label === r.label);
          if (cur) gcp.observations = cur.observations;
        }
        last = await runAction("save_gcp", { ...ds, gcp });
      }
      if (last) load(last);
      onNotice(`${pending.length} GCP${pending.length === 1 ? "" : "s"} saved`);
      setBusy(false);
      onClose();
    } catch (e) {
      setErr(e instanceof Error ? e.message : "Could not save the GCPs");
    } finally { setBusy(false); }
  }
  async function remove() {
    const labels = [...picked];
    if (!labels.length) return;
    setBusy(true); setErr(null);
    try {
      let last = null;
      for (const l of labels) {
        const r = rows.find((x) => x.key === l);
        if (r?.isNew) { setRows((rs) => rs.filter((x) => x.key !== l)); continue; }
        last = await runAction("delete_gcp", { ...ds, label: l });
      }
      if (last) load(last);
      setPicked(new Set());
    } catch (e) {
      setErr(e instanceof Error ? e.message : "Could not remove");
    } finally { setBusy(false); }
  }
  async function importFile() {
    setErr(null);
    try {
      const f = await browseGcpFileNative("Choose a GCP file");
      if (!f?.path) return;
      setBusy(true);
      const r = await runAction("import_gcp_file", { ...ds, file_path: f.path });
      load(r);
      onNotice(`Imported ${r.imported_count} GCP${r.imported_count === 1 ? "" : "s"}${r.skipped_rows ? ` · ${r.skipped_rows} row(s) skipped` : ""}`);
    } catch (e) {
      setErr(e instanceof Error ? e.message : "Could not import the file");
    } finally { setBusy(false); }
  }

  const ready = useMemo(() => rows.filter((r) => !r.isNew && r.marks >= MIN_MARKS).length, [rows]);
  const saved = rows.filter((r) => !r.isNew).length;
  const host = document.querySelector(".p3-app") ?? document.body;

  return createPortal(
    <div className="p3-q-scrim" role="dialog" aria-modal="true" aria-label="GCP manager" onMouseDown={() => !busy && onClose()}>
      <div className="p3-gm" onMouseDown={(e) => e.stopPropagation()}>
        <div className="p3-gm-hd">
          <h2>GCP manager</h2>
          {crs ? <span className="cs" title={crs}><Globe size={14} />{crs}</span> : null}
          <button type="button" className="x" onClick={onClose} disabled={busy} aria-label="Close"><X size={18} /></button>
        </div>
        <div className="p3-gm-tb">
          <button type="button" className="pri" onClick={addPoint} disabled={busy || loading}><Plus size={16} />Add point</button>
          <button type="button" onClick={importFile} disabled={busy || loading}><Upload size={16} />Import GCPs</button>
          <button type="button" className="rm" onClick={remove} disabled={busy || !picked.size}><Trash2 size={16} />Remove{picked.size ? ` ${picked.size}` : ""}</button>
        </div>
        <div className="p3-gm-tbl">
          <table>
            <thead><tr><th className="sel" /><th>Label</th><th>Type</th><th>X [m]</th><th>Y [m]</th><th>Z [m]</th><th>Acc. H [m]</th><th>Acc. V [m]</th><th>Image marks</th></tr></thead>
            <tbody>
              {rows.map((r) => {
                const d = dirty(r); const badRow = d && !valid(r);
                const st = r.isNew ? ["n", "New"] : r.marks >= MIN_MARKS + 1 ? ["g", `${r.marks} photos`] : r.marks >= 1 ? ["w", `${r.marks} photo${r.marks === 1 ? "" : "s"} · mark more`] : ["n", "Not marked"];
                return (
                  <tr key={r.key} className={`${picked.has(r.key) ? "on" : ""}${badRow ? " bad" : ""}`}>
                    <td className="sel"><input type="checkbox" aria-label={`Select GCP ${r.label}`} checked={picked.has(r.key)} onChange={(e) => setPicked((p) => { const n = new Set(p); if (e.target.checked) n.add(r.key); else n.delete(r.key); return n; })} /></td>
                    <td>{r.isNew ? <input className="in lb" aria-label="Label" value={r.label} onChange={(e) => set(r.key, { label: e.target.value })} /> : <b>{r.label}</b>}</td>
                    <td>3D GCP</td>
                    {(["x", "y", "z", "ah", "av"] as const).map((k) => (
                      <td key={k}><input className="in" inputMode="decimal" aria-label={`${k.toUpperCase()} of GCP ${r.label}`} value={r[k]} placeholder={k === "ah" || k === "av" ? "—" : ""} onChange={(e) => set(r.key, { [k]: e.target.value })} /></td>
                    ))}
                    <td><span className={`st ${st[0]}`}>{st[1]}</span></td>
                  </tr>
                );
              })}
              {!rows.length ? (
                <tr><td colSpan={9} className="emp">
                  {loading ? "Loading…" : (
                    <div className="box">
                      <span className="ico"><MapPin size={30} /></span>
                      <b>No GCPs yet</b>
                      <span className="tx">Import a file with your surveyed points, or add them one by one.</span>
                      <span className="fmt"><i>.csv</i><i>.txt</i><i>X, Y, Z</i></span>
                      <span className="acts">
                        <button type="button" className="pri" onClick={importFile} disabled={busy}><Upload size={16} />Import GCP file…</button>
                        <button type="button" onClick={addPoint} disabled={busy}><Plus size={16} />Add point</button>
                      </span>
                    </div>
                  )}
                </td></tr>
              ) : null}
            </tbody>
          </table>
        </div>
        {err ? <div className="p3-gm-err" role="alert">{err}</div> : null}
        {dupes.size ? <div className="p3-gm-err" role="alert">Each label must be different.</div> : null}
        <div className="p3-gm-sm">
          <span>{ready} of {saved} GCPs have enough marks · at least {NEED_FOR_GEOREF} are needed to georeference</span>
          <span className="hn">Mark each GCP on photos in the live view.</span>
        </div>
        <div className="p3-gm-ft">
          {pending.length ? <span className="nt">{pending.length} change{pending.length === 1 ? "" : "s"} not saved</span> : null}
          <button type="button" className="ca" onClick={onClose} disabled={busy}>Close</button>
          <button type="button" className="go" onClick={pending.length ? save : onClose} disabled={busy || (!pending.length && !rows.length) || bad.length > 0 || dupes.size > 0}>{busy ? "Working…" : pending.length ? "Save & continue" : "Start marking"}</button>
        </div>
      </div>
    </div>,
    host,
  );
}
