// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useMemo, useState } from "react";
import { ChevronsLeft, ChevronsRight, MapPin, Plus, Search } from "lucide-react";
import type { GcpPoint } from "../../shared/types";
import type { Gcps, GcpState } from "./useGcps";

const CHIP: Record<GcpState, string> = { new: "New", partial: "Marked", done: "Done" };

/** Floating list of the project's GCPs over the 3D view. It folds into one small pill. */
export default function GcpList({ g, onAdd }: { g: Gcps; onAdd: () => void }) {
  const [open, setOpen] = useState(true);
  const [q, setQ] = useState("");
  const gcps: GcpPoint[] = g.data?.gcps ?? [];
  const shown = useMemo(() => gcps.filter((x) => `gcp ${x.label}`.includes(q.trim().toLowerCase())), [gcps, q]);
  const done = gcps.filter((x) => g.manualOf(x).length > 0).length;

  if (!open) {
    return (
      <button type="button" className="p3-rs-fl p3-gl-pill" onClick={() => setOpen(true)} aria-label="Show the GCP list">
        <MapPin size={15} />GCPs<b>{gcps.length}</b><ChevronsRight size={16} />
      </button>
    );
  }
  return (
    <div className="p3-rs-fl p3-gl">
      <h4>
        <span>GCPs<small>{done} of {gcps.length} marked</small></span>
        <button type="button" className="mn" title="Minimise" aria-label="Minimise the GCP list" onClick={() => setOpen(false)}><ChevronsLeft size={16} /></button>
      </h4>
      {gcps.length > 6 ? (
        <label className="srch"><Search size={14} /><input value={q} onChange={(e) => setQ(e.target.value)} placeholder="Search GCP…" aria-label="Search GCP" /></label>
      ) : null}
      <div className="rows">
        {shown.map((x) => {
          const st = g.stateOf(x);
          const n = g.manualOf(x).length;
          return (
            <button key={x.label} type="button" className={`gi${g.sel === x.label ? " sel" : ""}`} onClick={() => g.setSel(x.label)}>
              <i className={st}>{x.label.length > 3 ? x.label.slice(0, 3) : x.label}</i>
              <span className="tx">GCP {x.label}<small>{st === "done" ? `${n} marked` : n ? `${n} marked · ${Math.max(0, g.meters[x.label]?.available ? g.meters[x.label]!.more_needed : 3 - n)} more` : "not marked"}</small></span>
              <em className={st}>{CHIP[st]}</em>
            </button>
          );
        })}
        {!shown.length ? <div className="none">{gcps.length ? "No match" : "No GCPs yet"}</div> : null}
      </div>
      <div className="ft">
        <span>{gcps.length && done === gcps.length ? `All ${done} marked` : `${done} marked · ${gcps.length - done} to mark`}</span>
        <button type="button" className="ad" onClick={onAdd}><Plus size={13} />Add</button>
      </div>
    </div>
  );
}
