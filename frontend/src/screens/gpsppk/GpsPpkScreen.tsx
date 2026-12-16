// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef, useState } from "react";
import { createPortal } from "react-dom";
import {
  ChevronDown, Drone, FolderOpen, History, MapPin, Mountain, PlaneTakeoff, Route, Settings2, Spline, Wrench,
} from "lucide-react";
import { DroneDataIco, IdeaforgeIco, RinexIco, type Ico } from "../../shared/icons";
import type { ProjectInfo } from "../../actions/types";
import { fileName, pct, reveal, type Q6GpsResult } from "./api";
import TrackMap, { type MapStyle } from "./TrackMap";
import IdeaforgeWindow from "./IdeaforgeWindow";
import CustomFlow from "./CustomFlow";
import UtilitiesDialog from "./UtilitiesDialog";
import ModePanel from "./ModePanels";
import { addHistory, clearHistory, readHistory, type PkRun } from "./history";
import "./gpsppk.css";

type Mode = "drone" | "kinematic" | "static" | "stopgo" | "convert";
type Model = "" | "ideaforge" | "custom";

const MODES: { id: Mode; label: string; icon: Ico | typeof Route }[] = [
  { id: "drone", label: "Drone data", icon: DroneDataIco },
  { id: "kinematic", label: "Kinematic", icon: Spline },
  { id: "static", label: "Static", icon: Mountain },
  { id: "stopgo", label: "Stop & Go", icon: Route },
  { id: "convert", label: "Convert to RINEX", icon: RinexIco },
];

type Props = {
  project: ProjectInfo | null;
  onNotice: (text: string, bad?: boolean) => void;
  /** Geotagged photos are now in this project: open it. */
  onProject: (project: ProjectInfo) => void;
};

const MODEL_KEY = "p3.gpsppk.model";

/** GPS-PPK: Drone data (Ideaforge Q6 V2 window / Custom), with the other GNSS modes beside it. */
export default function GpsPpkScreen({ project, onNotice, onProject }: Props) {
  const [mode, setMode] = useState<Mode>("drone");
  const [model, setModel] = useState<Model>(() => {
    try {
      const v = localStorage.getItem(MODEL_KEY);
      return v === "ideaforge" || v === "custom" ? v : "";
    } catch {
      return "";
    }
  });
  const [menu, setMenu] = useState(false);
  const [utilities, setUtilities] = useState(false);
  const [ifWin, setIfWin] = useState(false);
  const [ifGps, setIfGps] = useState<Q6GpsResult | null>(null);
  const [mapStyle, setMapStyle] = useState<MapStyle>("streets");
  const [outputDir, setOutputDir] = useState<string | null>(null);
  const menuRef = useRef<HTMLDivElement | null>(null);
  const [hist, setHist] = useState<{ top: number; right: number } | null>(null);
  const [runs, setRuns] = useState<PkRun[]>(() => readHistory());
  const histRef = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    const load = () => setRuns(readHistory());
    window.addEventListener("p3-gpsppk-history", load);
    return () => window.removeEventListener("p3-gpsppk-history", load);
  }, []);
  useEffect(() => {
    if (!hist) return;
    const close = (e: MouseEvent) => {
      const t = e.target as Node;
      if (!histRef.current?.contains(t) && !(t instanceof Element && t.closest(".p3-pk-hist"))) setHist(null);
    };
    window.addEventListener("mousedown", close);
    return () => window.removeEventListener("mousedown", close);
  }, [hist]);

  const customOut = (dir: string | null) => {
    setOutputDir(dir);
    if (dir) addHistory({ mode: "Drone data · Custom", file: "", dir, summary: "GPS / geotagging output" });
  };
  const onIfGps = (g: Q6GpsResult | null) => {
    setIfGps(g);
    if (g) addHistory({ mode: "Drone data · Ideaforge Q6 V2", file: g.pos_file, dir: g.output_dir, summary: `${fileName(g.folder)} · event fix ${pct(g.events_fix_percent)}` });
  };

  useEffect(() => {
    if (!menu) return;
    const close = (e: MouseEvent) => !menuRef.current?.contains(e.target as Node) && setMenu(false);
    window.addEventListener("mousedown", close);
    return () => window.removeEventListener("mousedown", close);
  }, [menu]);

  function choose(next: Model) {
    setModel(next);
    setMenu(false);
    try {
      localStorage.setItem(MODEL_KEY, next);
    } catch {
      /* optional */
    }
    if (next === "ideaforge") setIfWin(true);
  }

  const openOut = () => {
    const dir = outputDir ?? ifGps?.output_dir ?? null;
    if (!dir) return onNotice("No results yet. Process some data first.");
    void reveal(dir).catch((e) => onNotice(e instanceof Error ? e.message : "Could not open the folder", true));
  };

  const top = (
    <>
      <h2 className="ttl"><span className="ic"><IdeaforgeIco size={17} /></span>Drone data processing</h2>
      <div className="seg">
        <button type="button" className="on"><Drone size={15} />Drone Model</button>
        <button type="button" onClick={() => setUtilities(true)}><Wrench size={15} />Utilities</button>
      </div>
      <label className="lbl">Drone model</label>
      <div className="msel" ref={menuRef}>
        <button type="button" className={`sel ${menu ? "open" : ""} ${model ? "" : "ph"}`} onClick={() => setMenu((v) => !v)}>
          {model === "ideaforge" ? "Ideaforge Q6 V2" : model === "custom" ? "Custom" : "Select drone model"}
          <ChevronDown size={16} />
        </button>
        {menu ? (
          <div className="dd" role="listbox">
            <button type="button" className={model === "ideaforge" ? "on" : ""} onClick={() => choose("ideaforge")}>
              <span className="oi"><PlaneTakeoff size={15} /></span>
              <div><b>Ideaforge Q6 V2</b><i>Uses the drone's own UBX log and camera event marks</i></div>
            </button>
            <button type="button" className={model === "custom" ? "on" : ""} onClick={() => choose("custom")}>
              <span className="oi"><Settings2 size={15} /></span>
              <div><b>Custom</b><i>Pick rover, base and event files yourself</i></div>
            </button>
          </div>
        ) : null}
      </div>
    </>
  );

  const mapTools = (
    <div className="mstyle">
      <button type="button" className={mapStyle === "streets" ? "on" : ""} onClick={() => setMapStyle("streets")}>Map</button>
      <button type="button" className={mapStyle === "satellite" ? "on" : ""} onClick={() => setMapStyle("satellite")}>Satellite</button>
    </div>
  );

  return (
    <div className="p3-pk">
      <header className="p3-pk-head p3-glass">
        <h1>GPS-PPK</h1>
        <nav className="modes">
          {MODES.map(({ id, label, icon: Icon }) => (
            <button key={id} type="button" className={mode === id ? "on" : ""} onClick={() => setMode(id)}>
              <Icon size={16} />{label}
            </button>
          ))}
        </nav>
        <div className="rt">
          <div className="p3-pk-hwrap" ref={histRef}>
            <button type="button" className={hist ? "on" : ""} onClick={(e) => {
              setRuns(readHistory());
              const r = e.currentTarget.getBoundingClientRect();
              setHist((v) => (v ? null : { top: r.bottom + 8, right: Math.max(8, window.innerWidth - r.right) }));
            }}><History size={15} />History</button>
            {hist ? createPortal(
              <div className="p3-pk-hist" role="dialog" aria-label="GPS-PPK history" style={{ top: hist.top, right: hist.right }}>
                <div className="hh"><span>Earlier GPS-PPK runs</span>{runs.length ? <button type="button" onClick={() => clearHistory()}>Clear</button> : null}</div>
                {runs.length ? runs.map((r) => (
                  <button key={r.id} type="button" className="hr" title={r.file || r.dir} onClick={() => {
                    setHist(null);
                    void reveal(r.file || r.dir).catch(() => reveal(r.dir)).catch((e) => onNotice(e instanceof Error ? e.message : "Could not open the folder", true));
                  }}>
                    <span className="m">{r.mode}</span>
                    <b>{r.file ? fileName(r.file) : r.dir}</b>
                    <i>{r.summary} · {new Date(r.at).toLocaleString()}</i>
                  </button>
                )) : <div className="he">No runs yet. Finished runs show here; click one to open its file.</div>}
              </div>,
              document.body,
            ) : null}
          </div>
          <button type="button" onClick={openOut}><FolderOpen size={15} />Open folder</button>
        </div>
      </header>

      {mode !== "drone" ? (
        <ModePanel mode={mode} mapStyle={mapStyle} mapTools={mapTools} onNotice={onNotice} onOutputDir={setOutputDir} />
      ) : model === "custom" ? (
        <CustomFlow top={top} mapStyle={mapStyle} mapTools={mapTools} onNotice={onNotice} onProject={onProject} project={project} onOutputDir={customOut} />
      ) : (
        <div className="p3-pk-body">
          <aside className="p3-pk-left">
            {top}
            {model === "ideaforge" ? (
              <div className="scr">
                <div className="ifcard">
                  <span className="oi"><PlaneTakeoff size={18} /></span>
                  <div>
                    <b>Ideaforge Q6 V2</b>
                    <i>{ifGps ? `${fileName(ifGps.folder)} · event fix ${pct(ifGps.events_fix_percent)}` : "Flight folder → GPS → Geotag, in its own window"}</i>
                  </div>
                </div>
                <button type="button" className="bt p wide" onClick={() => setIfWin(true)}>Open Ideaforge window</button>
              </div>
            ) : null}
          </aside>
          <div className="p3-pk-map">
            <TrackMap track={model === "ideaforge" ? ifGps?.points ?? [] : []} dots={[]} base={null} selectedKey={null} style={mapStyle} />
            {mapTools}
            {model === "ideaforge" && ifGps?.points.length ? null : (
              <div className="empty"><span><MapPin size={22} /></span><b>No track yet</b><i>{model ? "Open the Ideaforge window to process a flight" : "Pick a drone model to start"}</i></div>
            )}
          </div>
        </div>
      )}

      {utilities ? <UtilitiesDialog onClose={() => setUtilities(false)} onNotice={onNotice} /> : null}
      {ifWin ? (
        <IdeaforgeWindow
          project={project}
          onClose={() => setIfWin(false)}
          onNotice={onNotice}
          onGps={onIfGps}
          onProject={(p) => { setIfWin(false); onProject(p); }}
        />
      ) : null}
    </div>
  );
}
