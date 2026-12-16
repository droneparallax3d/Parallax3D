// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import { createPortal } from "react-dom";
import { CheckCircle2, FolderPlus, HardDrive, RefreshCw, X } from "lucide-react";
import { browseDirectoryNative } from "../../shared/api/client";
import { configureSd, createFlightFolder, listSdCards, reveal, type SdCard } from "./api";

type Props = { onClose: () => void; onNotice: (text: string, bad?: boolean) => void; onUseFolder?: (path: string) => void };

const today = () => {
  const d = new Date();
  return `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, "0")}-${String(d.getDate()).padStart(2, "0")}`;
};

/** Drone data -> Utilities: SD card set-up and a new flight folder from the template. */
export default function UtilitiesDialog({ onClose, onNotice, onUseFolder }: Props) {
  const [cards, setCards] = useState<SdCard[] | null>(null);
  const [card, setCard] = useState("");
  const [sdBusy, setSdBusy] = useState(false);
  const [sdDone, setSdDone] = useState<{ path: string; reveal: string; message: string; configured: boolean } | null>(null);
  const [parent, setParent] = useState("");
  const [name, setName] = useState(`Flight_${today()}`);
  const [mkBusy, setMkBusy] = useState(false);
  const [made, setMade] = useState<string | null>(null);

  async function loadCards() {
    setCards(null);
    try {
      const list = await listSdCards();
      setCards(list);
      setCard((prev) => (list.some((c) => c.path === prev) ? prev : list[0]?.path ?? ""));
    } catch (e) {
      setCards([]);
      onNotice(e instanceof Error ? e.message : "Could not list SD cards", true);
    }
  }
  useEffect(() => {
    void loadCards();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => e.key === "Escape" && onClose();
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);

  async function configure() {
    if (!card) return;
    setSdBusy(true);
    try {
      const r = await configureSd(card);
      setSdDone({ path: r.path, reveal: r.reveal, configured: r.configured, message: r.message || "SD card ready" });
      onNotice(r.configured ? `SD card ready: ${r.created.length + r.replaced.length} file(s) written` : r.message || "No SD card files are set yet", !r.configured);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "SD card set-up failed", true);
    } finally {
      setSdBusy(false);
    }
  }

  async function pickParent() {
    const r = await browseDirectoryNative("Save the flight folder in", parent || undefined);
    if (r?.path) setParent(r.path);
    else if (!window.pywebview?.api) onNotice("The folder picker needs the desktop app window.", true);
  }

  async function create() {
    if (!parent || !name.trim()) return;
    setMkBusy(true);
    try {
      const r = await createFlightFolder(parent, name.trim());
      setMade(r.path);
      onNotice(`Flight folder created: ${r.path}`);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not create the folder", true);
    } finally {
      setMkBusy(false);
    }
  }

  const host = document.querySelector(".p3-app") ?? document.body;
  const sel = cards?.find((c) => c.path === card);
  return createPortal(
    <div className="p3-pk-mbg" onMouseDown={(e) => e.target === e.currentTarget && onClose()}>
      <div className="p3-pk-util" role="dialog" aria-label="Utilities">
        <div className="mh">
          <div><b>Utilities</b><i>Drone set-up before the flight</i></div>
          <button type="button" className="x" aria-label="Close" onClick={onClose}><X size={15} /></button>
        </div>
        <div className="mg">
          <section className="uc">
            <div className="uh"><span className="uic"><HardDrive size={19} /></span><div><b>SD card configuration</b><i>Write the PPK logging setup to the drone's SD card before the flight.</i></div></div>
            <div className="urow">
              {sdDone?.configured && sdDone.path === card ? <span className="ch g">Configured</span> : <span className="ch a">Not configured</span>}
              <span className="mu">{sdDone?.path === card ? sdDone.message : "Card not written yet"}</span>
            </div>
            <label className="lb">SD card</label>
            <div className="selrow">
              <select value={card} onChange={(e) => setCard(e.target.value)} disabled={!cards?.length}>
                {cards === null ? <option>Looking for SD cards…</option> : cards.length ? cards.map((c) => (
                  <option key={c.path} value={c.path}>{`${c.label} (${c.path.replace(/\\$/, "")})${c.total_gb ? ` · ${c.total_gb} GB` : ""}`}</option>
                )) : <option value="">No SD card found</option>}
              </select>
              <button type="button" className="ic" aria-label="Refresh" onClick={() => void loadCards()}><RefreshCw size={15} /></button>
            </div>
            {sel?.free_gb != null ? <p className="mu sm">{sel.free_gb} GB free</p> : null}
            <div className="ub">
              {sdDone?.path === card && sdDone.configured ? (
                <button type="button" className="bt" onClick={() => void reveal(sdDone.reveal).catch(() => undefined)}>Show files</button>
              ) : null}
              <button type="button" className="bt p" onClick={() => void configure()} disabled={!card || sdBusy}>
                {sdBusy ? "Writing…" : "Configure SD card"}
              </button>
            </div>
          </section>
          <section className="uc">
            <div className="uh"><span className="uic"><FolderPlus size={19} /></span><div><b>Create folder</b><i>Make the standard folder set for this flight.</i></div></div>
            <label className="lb">Save in</label>
            <div className="in2"><span className={parent ? "" : "ph"}>{parent || "Choose a location"}</span><button type="button" onClick={() => void pickParent()}>Browse</button></div>
            <label className="lb">Folder name</label>
            <input className="in2 tx" value={name} onChange={(e) => { setName(e.target.value); setMade(null); }} />
            <div className="tr">Makes: <span>CORS</span><span>IMAGES</span><span>IMU</span><span>PPK</span></div>
            {made ? <p className="ok"><CheckCircle2 size={14} />{made}</p> : null}
            <div className="ub">
              {made ? (
                <>
                  <button type="button" className="bt" onClick={() => void reveal(made).catch(() => undefined)}>Show folder</button>
                  {onUseFolder ? <button type="button" className="bt p" onClick={() => onUseFolder(made)}>Use this folder</button> : null}
                </>
              ) : (
                <button type="button" className="bt" onClick={() => void create()} disabled={!parent || !name.trim() || mkBusy}>{mkBusy ? "Creating…" : "Create folder"}</button>
              )}
            </div>
          </section>
        </div>
        <div className="mf"><button type="button" className="bt2" onClick={onClose}>Close</button></div>
      </div>
    </div>,
    host,
  );
}
