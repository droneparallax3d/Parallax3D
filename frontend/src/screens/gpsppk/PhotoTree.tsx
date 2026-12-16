// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useState, type ReactNode } from "react";
import { Ban, ChevronDown, ChevronRight, Flag, Image as ImageIcon, X } from "lucide-react";
import { photoUrl } from "./api";

export type TreePhoto = {
  key: string;
  name: string;
  path: string;
  group: string;
  rows: [string, string][];
  status: string;
  statusColor: string;
};
export type TreeGroup = { id: string; label: string; color?: string; icon?: "removed" | "extra"; items: TreePhoto[]; count?: number };

type TreeProps = {
  groups: TreeGroup[];
  total: number;
  selectedKey: string | null;
  onSelect: (key: string) => void;
  /** Group ids open at start. */
  initialOpen?: string[];
};

/** "All photos" tree: groups open and close, a photo opens the photo panel. */
export function PhotoTree({ groups, total, selectedKey, onSelect, initialOpen }: TreeProps) {
  const [open, setOpen] = useState<Set<string>>(() => new Set(initialOpen ?? []));
  const [allOpen, setAllOpen] = useState(true);
  const toggle = (id: string) =>
    setOpen((prev) => {
      const next = new Set(prev);
      if (next.has(id)) next.delete(id);
      else next.add(id);
      return next;
    });
  return (
    <div className="p3-pk-tree">
      <button type="button" className="row l0" onClick={() => setAllOpen((v) => !v)}>
        {allOpen ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
        <ImageIcon size={14} />
        <b>All photos</b>
        <em>{total.toLocaleString()}</em>
      </button>
      {allOpen
        ? groups.map((g) => {
            const isOpen = open.has(g.id);
            const count = g.count ?? g.items.length;
            return (
              <div key={g.id}>
                <button type="button" className="row l1" onClick={() => g.items.length && toggle(g.id)} disabled={!g.items.length}>
                  {isOpen && g.items.length ? <ChevronDown size={13} /> : <ChevronRight size={13} />}
                  {g.icon === "removed" ? <Ban size={13} /> : g.icon === "extra" ? <Flag size={13} /> : <i className="dot" style={{ background: g.color }} />}
                  <span>{g.label}</span>
                  <em>{count.toLocaleString()}</em>
                </button>
                {isOpen
                  ? g.items.map((p) => (
                      <button key={p.key} type="button" className={`leaf ${p.key === selectedKey ? "on" : ""}`} onClick={() => onSelect(p.key)}>
                        <i className="dot" style={{ background: g.color ?? "#9aa3b2" }} />
                        {p.name}
                      </button>
                    ))
                  : null}
              </div>
            );
          })
        : null}
    </div>
  );
}

type DetailProps = {
  photo: TreePhoto;
  position: string;
  onPrev: () => void;
  onNext: () => void;
  onClose: () => void;
  onShowInFolder: () => void;
  /** Delete from results, or restore when it already is. */
  removed: boolean;
  onToggleRemove?: () => void;
  locked?: boolean;
  extra?: ReactNode;
};

/** Floating panel for one photo: preview, times, position and the result actions. */
export function PhotoDetail({ photo, position, onPrev, onNext, onClose, onShowInFolder, removed, onToggleRemove, locked, extra }: DetailProps) {
  return (
    <aside className="p3-pk-detail" aria-label={photo.name}>
      <div className="hd">
        <b>{photo.name}</b>
        <button type="button" className="x" aria-label="Close" onClick={onClose}><X size={14} /></button>
      </div>
      <div className="nv">
        <button type="button" onClick={onPrev}>‹ Previous</button>
        <span>{position}</span>
        <button type="button" onClick={onNext}>Next ›</button>
      </div>
      <div className="img">
        <img src={photoUrl(photo.path)} alt="" loading="lazy" />
      </div>
      <div className="rows">
        <div><span>Status</span><b style={{ color: photo.statusColor }}>{photo.status}</b></div>
        {photo.rows.map(([k, v]) => (
          <div key={k}><span>{k}</span><b>{v}</b></div>
        ))}
        {extra}
      </div>
      <div className="act">
        <button type="button" className="sf" onClick={onShowInFolder}>Show in folder</button>
        {onToggleRemove ? (
          <button type="button" className={removed ? "rs" : "dl"} onClick={onToggleRemove} disabled={locked}>
            {removed ? "Put back in results" : "Delete from results"}
          </button>
        ) : null}
      </div>
    </aside>
  );
}
