// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { createContext, useContext, useEffect, useRef, useState } from "react";
import { createPortal } from "react-dom";
import { ChevronDown, Gauge, Map as MapIcon, Play, Route, Sparkles, Trash2, X } from "lucide-react";
import { runAction } from "../../actions/registry";
import type { ProjectInfo } from "../../actions/types";
import { getGeneralEngineState } from "../../api";
import { DEFAULT_OPTIONS, readOptions, readTemplates, writeOptions, writeTemplates, type ProcOptions } from "./procOptions";
import "./proc-options.css";

type Section = "initial" | "dense" | "dsm" | "res";
const TABS: Record<Section, string[]> = {
  initial: ["General", "Matching", "Calibration"],
  dense: ["Point cloud", "3D textured mesh", "Advanced"],
  dsm: ["DSM and orthomosaic", "Additional outputs", "Index calculator"],
  res: ["Resources and notifications"],
};

type Props = {
  project: ProjectInfo;
  onClose: () => void;
  /** Opened just before a run: OK becomes "Start processing" and hands the options back. */
  startMode?: { seed: (o: ProcOptions) => ProcOptions; onStart: (o: ProcOptions) => void; busy: boolean; error?: string | null };
  onSaved?: (o: ProcOptions) => void;
};

type Ctl = { o: ProcOptions; up: <K extends keyof ProcOptions>(k: K, v: ProcOptions[K]) => void; flip: (k: keyof ProcOptions) => void };
const Ctx = createContext<Ctl>({ o: DEFAULT_OPTIONS, up: () => undefined, flip: () => undefined });

const Rd = ({ on, label, onPick, sub, dis }: { on: boolean; label: React.ReactNode; onPick: () => void; sub?: string; dis?: boolean }) => (
    <label className={`r${dis ? " off" : ""}`}><input type="radio" checked={on} disabled={dis} onChange={onPick} /><span className="rd" />{label}{sub ? <span className="unit">· {sub}</span> : null}</label>
);
function Cb({ k, label, dis, cls }: { k: keyof ProcOptions; label: React.ReactNode; dis?: boolean; cls?: string }) {
  const { o, flip } = useContext(Ctx);
  return (
    <label className={`r${cls ? ` ${cls}` : ""}${dis ? " off" : ""}`}><input type="checkbox" checked={!!o[k]} disabled={dis} onChange={() => flip(k)} /><span className="cb" />{label}</label>
  );
}
function Sel({ k, opts, dis, wide }: { k: keyof ProcOptions; opts: [string, string][]; dis?: boolean; wide?: number }) {
  const { o, up } = useContext(Ctx);
  return (
    <span className={`sel${dis ? " off" : ""}`} style={wide ? { minWidth: wide } : undefined}>
      <select value={String(o[k])} disabled={dis} onChange={(e) => up(k, e.target.value as never)}>{opts.map(([v, l]) => <option key={v} value={v}>{l}</option>)}</select>
      <ChevronDown size={14} />
    </span>
  );
}
function Num({ k, min = 0, max, step = 1, dis, w = 70 }: { k: keyof ProcOptions; min?: number; max?: number; step?: number; dis?: boolean; w?: number }) {
  const { o, up } = useContext(Ctx);
  const val = Number(o[k]);
  const [txt, setTxt] = useState(String(val));
  const [focus, setFocus] = useState(false);
  useEffect(() => { if (!focus) setTxt(String(val)); }, [val, focus]);
  const clamp = (v: number) => Math.max(min, max != null ? Math.min(max, v) : v);
  const commit = () => {
    const v = Number(txt);
    const c = txt.trim() !== "" && Number.isFinite(v) ? clamp(v) : val;
    up(k, c as never);
    setTxt(String(c));
  };
  return (
    <input className={`num${dis ? " off" : ""}`} style={{ width: w }} type="number" min={min} max={max} step={step} disabled={dis} value={focus ? txt : String(val)}
      onFocus={() => { setFocus(true); setTxt(String(val)); }}
      onBlur={() => { commit(); setFocus(false); }}
      onKeyDown={(e) => { if (e.key === "Enter") (e.target as HTMLInputElement).blur(); }}
      onChange={(e) => { setTxt(e.target.value); const v = Number(e.target.value); if (e.target.value.trim() !== "" && Number.isFinite(v) && v >= min && (max == null || v <= max)) up(k, v as never); }} />
  );
}
const Row = ({ label, children, cls, dis }: { label: React.ReactNode; children: React.ReactNode; cls?: string; dis?: boolean }) => (
    <div className={`r${cls ? ` ${cls}` : ""}${dis ? " off" : ""}`}><span className="lab">{label}</span><span className="grow" />{children}</div>
);
const Chip = ({ on, label, onClick, dis }: { on: boolean; label: string; onClick: () => void; dis?: boolean }) => (
    <button type="button" className={`chp${on ? " on" : ""}`} disabled={dis} onClick={onClick}><span className="cb" />{label}</button>
);
const Fs = ({ title, note, children, wide, dis }: { title: string; note?: string; children: React.ReactNode; wide?: boolean; dis?: boolean }) => (
    <div className={`fs${wide ? " w" : ""}${dis ? " dim" : ""}`}><h3>{title}{note ? <em>{note}</em> : null}</h3>{children}</div>
);


export default function ProcessingOptions({ project, onClose, startMode, onSaved }: Props) {
  const first = useRef(readOptions(project));
  const [o, setO] = useState<ProcOptions>(() => (startMode ? startMode.seed(first.current.opts) : first.current.opts));
  const [template, setTemplate] = useState(first.current.template);
  const [sec, setSec] = useState<Section>("initial");
  const [tab, setTab] = useState(0);
  const [menu, setMenu] = useState<"load" | "save" | null>(null);
  const [manage, setManage] = useState(false);
  const [newName, setNewName] = useState("");
  const [templates, setTemplates] = useState(readTemplates);
  const [hw, setHw] = useState<{ ram: number | null; threads: number | null; gpu: string | null; cuda: boolean }>({ ram: null, threads: navigator.hardwareConcurrency || null, gpu: null, cuda: false });
  const busy = !!startMode?.busy;

  useEffect(() => {
    let alive = true;
    runAction("system_metrics", undefined)
      .then((r) => {
        const m = r.metrics as typeof r.metrics & { ram_total_gb?: number | null; cpu_threads?: number | null };
        if (alive) setHw((h) => ({ ...h, ram: m.ram_total_gb ?? null, threads: m.cpu_threads ?? h.threads, gpu: m.gpu_available ? m.gpu_name : h.gpu }));
      })
      .catch(() => undefined);
    getGeneralEngineState()
      .then((s) => {
        if (!alive) return;
        const devs = s.devices ?? [];
        const d = s.active_device ?? devs[0] ?? null;
        const name = d ? String((d as { name?: string }).name ?? "") : "";
        const cuda = devs.some((x) => /cuda|nvidia/i.test(JSON.stringify(x)));
        setHw((h) => ({ ...h, gpu: name || h.gpu, cuda }));
      })
      .catch(() => undefined);
    return () => { alive = false; };
  }, []);

  useEffect(() => {
    const k = (e: KeyboardEvent) => { if (e.key === "Escape" && !busy) { if (menu) setMenu(null); else onClose(); } };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  }, [busy, menu, onClose]);

  const up = <K extends keyof ProcOptions>(k: K, v: ProcOptions[K]) => setO((s) => ({ ...s, [k]: v }));
  const flip = (k: keyof ProcOptions) => setO((s) => ({ ...s, [k]: !s[k] }));
  const toggleIn = (k: "pcBands" | "geoBands" | "texBands" | "indices", v: string) => setO((s) => ({ ...s, [k]: s[k].includes(v) ? s[k].filter((x) => x !== v) : [...s[k], v] }));

  const tabs = o.advanced ? TABS[sec] : TABS[sec].slice(0, 1);
  const t = Math.min(tab, tabs.length - 1);
  const pick = (s: Section) => { setSec(s); setTab(0); };

  function save() {
    writeOptions(project, o, template);
    onSaved?.(o);
    if (startMode) startMode.onStart(o);
    else onClose();
  }
  function saveAs() {
    const n = newName.trim();
    if (!n || n.toLowerCase() === "default") return;
    const next = { ...templates, [n]: o };
    setTemplates(next);
    writeTemplates(next);
    setTemplate(n);
    setNewName("");
    setMenu(null);
  }
  function load(name: string) {
    setO(name === "Default" ? { ...DEFAULT_OPTIONS } : { ...DEFAULT_OPTIONS, ...templates[name] });
    setTemplate(name);
    setMenu(null);
  }
  function remove(name: string) {
    const next = { ...templates };
    delete next[name];
    setTemplates(next);
    writeTemplates(next);
    if (template === name) setTemplate("Default");
  }

  // ---------- panes ----------
  let pane: React.ReactNode = null;
  const custPairs = o.pairs === "custom";
  const custMesh = o.meshRes === "custom";
  const name = TABS[sec][t];
  if (sec === "initial" && name === "General") {
    pane = (
      <>
        <Fs title="Keypoints image scale" note="size of photos used to find keypoints" wide>
          <Rd on={o.kpScale === "full"} label="Full" sub="best accuracy, slower" onPick={() => up("kpScale", "full")} />
          <Rd on={o.kpScale === "rapid"} label="Rapid" sub="fast check, lower accuracy" onPick={() => up("kpScale", "rapid")} />
          <Rd on={o.kpScale === "custom"} label="Custom" onPick={() => up("kpScale", "custom")} />
          <Row label="Image scale" cls="in" dis={o.kpScale !== "custom"}><Sel k="kpCustomScale" dis={o.kpScale !== "custom"} wide={210} opts={[["2", "2 (Double image size)"], ["1", "1 (Original image size)"], ["0.5", "1/2 (Half image size)"], ["0.25", "1/4 (Quarter image size)"], ["0.125", "1/8 (Eighth image size)"]]} /></Row>
        </Fs>
        <Fs title="Quality report" wide><Cb k="reportOrthoPreview" label="Generate orthomosaic preview in quality report" /></Fs>
      </>
    );
  } else if (sec === "initial" && name === "Matching") {
    pane = (
      <>
        <Fs title="Matching image pairs">
          <Rd on={o.pairs === "aerial"} label="Aerial grid or corridor" onPick={() => up("pairs", "aerial")} />
          <Rd on={o.pairs === "free"} label="Free flight or terrestrial" onPick={() => up("pairs", "free")} />
          <Rd on={custPairs} label="Custom" onPick={() => up("pairs", "custom")} />
          <Cb k="useCaptureTime" label="Use capture time" cls="in" dis={!custPairs} />
          <Row label="Neighbouring images" cls="in2" dis={!custPairs || !o.useCaptureTime}><Num k="neighbours" min={1} max={50} dis={!custPairs || !o.useCaptureTime} /></Row>
          <Cb k="useTriangulation" label="Use triangulation of image geolocation" cls="in" dis={!custPairs} />
          <Cb k="useDistance" label="Use distance" cls="in" dis={!custPairs} />
          <Row label="Relative distance between images" cls="in2" dis={!custPairs || !o.useDistance}><Num k="relDistance" step={0.1} dis={!custPairs || !o.useDistance} /></Row>
        </Fs>
        <div className="col">
          <Fs title="Custom pairs" note="only with Custom" dis={!custPairs}>
            <Cb k="useSimilarity" label="Use image similarity" dis={!custPairs} />
            <Row label="Max pairs per image" cls="in" dis={!custPairs || !o.useSimilarity}><Num k="similarityPairs" min={1} max={50} dis={!custPairs || !o.useSimilarity} /></Row>
            <Cb k="useMtps" label="Use MTPs" dis={!custPairs} />
            <Row label="Max image pairs per MTP" cls="in" dis={!custPairs || !o.useMtps}><Num k="mtpPairs" min={1} max={50} dis={!custPairs || !o.useMtps} /></Row>
            <Cb k="timeMultiCam" label="Use time for multiple cameras" dis={!custPairs} />
          </Fs>
          <Fs title="Matching strategy">
            {o.calMethod === "alternative" ? <div className="hint">Always on with the Alternative calibration method.</div> : null}
            <Cb k="geoVerified" label="Use geometrically verified matching" dis={o.calMethod === "alternative"} />
          </Fs>
        </div>
      </>
    );
  } else if (sec === "initial") {
    pane = (
      <>
        <div className="col">
          <Fs title="Targeted number of keypoints">
            <Rd on={o.kpTarget === "auto"} label="Automatic" onPick={() => up("kpTarget", "auto")} />
            <div className="r"><label className="r"><input type="radio" checked={o.kpTarget === "custom"} onChange={() => up("kpTarget", "custom")} /><span className="rd" />Custom</label><span className="grow" /><span className={`lab${o.kpTarget !== "custom" ? " off" : ""}`}>Keypoints</span><Num k="kpCount" min={1000} max={200000} step={1000} w={96} dis={o.kpTarget !== "custom"} /></div>
          </Fs>
          <Fs title="Calibration">
            <Row label="Method"><Sel k="calMethod" wide={260} opts={[["standard", "Standard"], ["alternative", "Alternative"], ["accurate", "Accurate geolocation and orientation"]]} /></Row>
            <Row label="Internal parameters"><Sel k="internalOpt" opts={[["all", "All"], ["none", "None"], ["leading", "Leading"], ["all_prior", "All prior"]]} /></Row>
            <Row label="External parameters"><Sel k="externalOpt" opts={[["all", "All"], ["none", "None"], ["orientation", "Orientation"]]} /></Row>
          </Fs>
        </div>
        <div className="col">
          <Fs title="Rematch">
            <Rd on={o.rematch === "auto"} label="Automatic" onPick={() => up("rematch", "auto")} />
            <Rd on={o.rematch === "custom"} label="Custom" onPick={() => up("rematch", "custom")} />
            <Cb k="rematchOn" label="Rematch" cls="in" dis={o.rematch !== "custom"} />
          </Fs>
          <Fs title="Pre-processing">
            <div className="hint">Only for cameras that support it.</div>
            <Cb k="skyMask" label="Automatic sky masking" dis />
          </Fs>
          <Fs title="Export">
            <Cb k="exportCameras" label="Camera internals and externals, AAT, BBA" />
            <Cb k="undistorted" label="Undistorted images" />
          </Fs>
        </div>
      </>
    );
  } else if (sec === "dense" && name === "Point cloud") {
    pane = (
      <>
        <Fs title="Point cloud densification">
          <Row label="Image scale"><Sel k="pcScale" wide={220} opts={[["1", "1 (Original image size)"], ["1/2", "1/2 (Half image size, default)"], ["1/4", "1/4 (Quarter image size)"], ["1/8", "1/8 (Eighth image size)"]]} /></Row>
          <Cb k="multiscale" label="Multiscale" cls="in" />
          <Row label="Point density"><Sel k="pcDensity" opts={[["high", "High (slow)"], ["optimal", "Optimal"], ["low", "Low (fast)"]]} /></Row>
          <Row label="Minimum number of matches"><Sel k="minMatches" wide={80} opts={[["2", "2"], ["3", "3"], ["4", "4"], ["5", "5"], ["6", "6"]]} /></Row>
        </Fs>
        <div className="col">
          <Fs title="Point cloud classification">
            <div className="hint">Improves the DTM.</div>
            <Cb k="classify" label="Classify point cloud" />
          </Fs>
          <Fs title="Export">
            <div className="chipz">
              {(["exLas", "exLaz", "exPly", "exXyz"] as const).map((k) => <Chip key={k} on={o[k]} label={k.slice(2).toUpperCase()} onClick={() => flip(k)} />)}
            </div>
            <Row label="Delimiter" dis={!o.exXyz}><Sel k="xyzDelimiter" dis={!o.exXyz} wide={110} opts={[["space", "Space"], ["tab", "Tab"], ["comma", "Comma"], ["semicolon", "Semicolon"]]} /></Row>
            <Cb k="pcMerge" label="Merge tiles into one file" />
          </Fs>
        </div>
      </>
    );
  } else if (sec === "dense" && name === "3D textured mesh") {
    const exp = !o.mesh;
    pane = (
      <>
        <Fs title="Generation">
          <Cb k="mesh" label="Generate 3D textured mesh" />
          <h3 className="h2">Settings</h3>
          <Rd on={o.meshRes === "high"} label="High resolution" onPick={() => up("meshRes", "high")} dis={exp} />
          <Rd on={o.meshRes === "medium"} label={<>Medium resolution <span className="tag g">default</span></>} onPick={() => up("meshRes", "medium")} dis={exp} />
          <Rd on={o.meshRes === "low"} label="Low resolution" onPick={() => up("meshRes", "low")} dis={exp} />
          <Rd on={custMesh} label="Custom" onPick={() => up("meshRes", "custom")} dis={exp} />
          <Row label="Maximum octree depth" cls="in" dis={exp || !custMesh}><Num k="octree" min={5} max={20} dis={exp || !custMesh} /></Row>
          <Row label="Texture size" cls="in" dis={exp || !custMesh}><Sel k="textureSize" dis={exp || !custMesh} opts={[["1024", "1024 × 1024"], ["2048", "2048 × 2048"], ["4096", "4096 × 4096"], ["8192", "8192 × 8192"], ["16384", "16384 × 16384"]]} /></Row>
        </Fs>
        <div className="col">
          <Fs title="Decimation criteria" note="only with Custom" dis={exp || !custMesh}>
            <Rd on={o.decimation === "quantitative"} label="Quantitative" onPick={() => up("decimation", "quantitative")} dis={exp || !custMesh} />
            <Row label="Maximum triangles" cls="in" dis={exp || !custMesh || o.decimation !== "quantitative"}><Num k="maxTriangles" min={10000} step={10000} w={110} dis={exp || !custMesh || o.decimation !== "quantitative"} /></Row>
            <Rd on={o.decimation === "qualitative"} label="Qualitative" onPick={() => up("decimation", "qualitative")} dis={exp || !custMesh} />
            <Row label="Strategy" cls="in" dis={exp || !custMesh || o.decimation !== "qualitative"}><Sel k="decimStrategy" dis={exp || !custMesh || o.decimation !== "qualitative"} opts={[["sensitive", "Sensitive"], ["aggressive", "Aggressive"]]} /></Row>
          </Fs>
          <Fs title="Texture"><Cb k="colorBalance" label="Use colour balancing for texture" dis={exp} /></Fs>
          <Fs title="Export" note={exp ? "turn on the mesh first" : undefined} dis={exp}>
            <div className="chipz">
              {([["meshPly", "PLY"], ["meshFbx", "FBX"], ["meshDxf", "DXF"], ["meshObj", "OBJ"], ["meshTiled", "Tiled texture"], ["mesh3dPdf", "3D PDF"]] as const).map(([k, l]) => <Chip key={k} on={o[k]} label={l} dis={exp || (k === "meshTiled" && !o.meshObj)} onClick={() => flip(k)} />)}
            </div>
          </Fs>
        </div>
      </>
    );
  } else if (sec === "dense") {
    const bands = ["blue", "green", "red", "nir", "rededge"];
    const lab = (b: string) => (b === "nir" ? "NIR" : b === "rededge" ? "Red edge" : b[0].toUpperCase() + b.slice(1));
    pane = (
      <>
        <div className="col">
          <Fs title="Point cloud densification">
            <Row label="Matching window size"><Sel k="matchWindow" opts={[["7", "7 × 7 pixels"], ["9", "9 × 9 pixels"]]} /></Row>
          </Fs>
          <Fs title="Point cloud filters">
            <Cb k="useProcArea" label="Use processing area" />
            <Cb k="useAnnotations" label="Use annotations" />
            <Cb k="limitDepth" label="Limit camera depth automatically" />
          </Fs>
          <Fs title="3D textured mesh settings">
            <Row label="Sample density divider"><Num k="densityDivider" min={1} max={5} /></Row>
          </Fs>
        </div>
        <Fs title="Image groups" note="bands used for each output">
          <div className="hint">RGB photos only have Blue, Green and Red.</div>
          <div className="sl">Point cloud</div>
          <div className="chipz">{bands.map((b) => <Chip key={b} on={o.pcBands.includes(b)} label={lab(b)} onClick={() => toggleIn("pcBands", b)} />)}</div>
          <div className="sl">Mesh geometry</div>
          <div className="chipz">{bands.slice(0, 4).map((b) => <Chip key={b} on={o.geoBands.includes(b)} label={lab(b)} onClick={() => toggleIn("geoBands", b)} />)}</div>
          <div className="sl">Mesh texture</div>
          <div className="chipz">{bands.slice(0, 4).map((b) => <Chip key={b} on={o.texBands.includes(b)} label={lab(b)} onClick={() => toggleIn("texBands", b)} />)}</div>
        </Fs>
      </>
    );
  } else if (sec === "dsm" && name === "DSM and orthomosaic") {
    pane = (
      <>
        <div className="col">
          <Fs title="Resolution">
            <div className="r"><label className="r"><input type="radio" checked={o.resMode === "auto"} onChange={() => up("resMode", "auto")} /><span className="rd" />Automatic</label><span className="grow" /><Num k="gsdMult" min={1} max={20} w={64} dis={o.resMode !== "auto"} /><span className="unit">× GSD</span></div>
            <div className="r"><label className="r"><input type="radio" checked={o.resMode === "custom"} onChange={() => up("resMode", "custom")} /><span className="rd" />Custom</label><span className="grow" /><Num k="resCm" min={0.5} max={500} step={0.1} w={80} dis={o.resMode !== "custom"} /><span className="unit">cm/px</span></div>
          </Fs>
          <Fs title="DSM filters">
            <Cb k="noiseFilter" label="Use noise filtering" />
            <Cb k="surfaceSmooth" label="Use surface smoothing" />
            <Row label="Type" cls="in" dis={!o.surfaceSmooth}><Sel k="smoothType" dis={!o.surfaceSmooth} opts={[["sharp", "Sharp"], ["smooth", "Smooth"], ["medium", "Medium"]]} /></Row>
          </Fs>
        </div>
        <div className="col">
          <Fs title="Raster DSM">
            <Cb k="dsmTif" label="GeoTIFF" />
            <Row label="Method" cls="in" dis={!o.dsmTif}><Sel k="dsmMethod" dis={!o.dsmTif} wide={210} opts={[["idw", "Inverse distance weighting"], ["triangulation", "Triangulation"]]} /></Row>
            <Cb k="dsmMerge" label="Merge tiles" cls="in" dis={!o.dsmTif} />
          </Fs>
          <Fs title="Orthomosaic">
            <Cb k="orthoTif" label="GeoTIFF" />
            <Cb k="orthoMerge" label="Merge tiles" cls="in" dis={!o.orthoTif} />
            <Cb k="orthoNoAlpha" label="GeoTIFF without transparency" cls="in" dis={!o.orthoTif} />
            <Cb k="kmlTiles" label="Google Maps tiles and KML" />
          </Fs>
        </div>
      </>
    );
  } else if (sec === "dsm" && name === "Additional outputs") {
    pane = (
      <>
        <div className="col">
          <Fs title="Grid DSM">
            <Cb k="gridDsm" label="Generate grid DSM" />
            <div className="r in"><div className="chipz">{([["gridXyz", "XYZ"], ["gridLas", "LAS"], ["gridLaz", "LAZ"]] as const).map(([k, l]) => <Chip key={k} on={o[k]} label={l} dis={!o.gridDsm} onClick={() => flip(k)} />)}</div></div>
            <Row label="Grid spacing" cls="in" dis={!o.gridDsm}><Num k="gridSpacing" min={1} dis={!o.gridDsm} /><span className="unit">cm</span></Row>
          </Fs>
          <Fs title="Raster DTM">
            <Cb k="dtmTif" label="GeoTIFF" />
            <Cb k="dtmMerge" label="Merge tiles" cls="in" dis={!o.dtmTif} />
            <Row label="DTM resolution" dis={!o.dtmTif}><Num k="dtmMult" min={1} max={50} w={64} dis={!o.dtmTif} /><span className="unit">× GSD</span></Row>
          </Fs>
        </div>
        <Fs title="Contour lines" note={!o.dtmTif ? "needs the DTM" : undefined}>
          <Cb k="contours" label="Generate contour lines" dis={!o.dtmTif} />
          <div className="r in"><div className="chipz">{([["cShp", "SHP"], ["cPdf", "PDF"], ["cDxf", "DXF"], ["cGeojson", "GeoJSON"]] as const).map(([k, l]) => <Chip key={k} on={o[k]} label={l} dis={!o.contours || !o.dtmTif} onClick={() => flip(k)} />)}</div></div>
          <Row label="Elevation interval" cls="in" dis={!o.contours || !o.dtmTif}><Num k="cInterval" min={0.1} step={0.1} dis={!o.contours || !o.dtmTif} /><span className="unit">m</span></Row>
          <Row label="Resolution" cls="in" dis={!o.contours || !o.dtmTif}><Num k="cRes" min={1} dis={!o.contours || !o.dtmTif} /><span className="unit">cm</span></Row>
          <Row label="Minimum line size" cls="in" dis={!o.contours || !o.dtmTif}><Num k="cMinLine" min={2} dis={!o.contours || !o.dtmTif} /><span className="unit">vertices</span></Row>
        </Fs>
      </>
    );
  } else if (sec === "dsm") {
    const idx: [string, string, boolean][] = [["vari", "VARI", true], ["gli", "GLI", true], ["tgi", "TGI", true], ["ndvi", "NDVI · needs NIR", false], ["ndre", "NDRE · needs red edge", false]];
    pane = (
      <>
        <div className="col">
          <Fs title="Radiometric processing">
            <Row label="Correction type"><Sel k="correction" wide={200} opts={[["none", "No correction"], ["camera", "Camera only"], ["camera_sun", "Camera and sun irradiance"]]} /></Row>
            <div className="hint">Light-sensor and target corrections need a multispectral camera.</div>
          </Fs>
          <Fs title="Reflectance map">
            <Cb k="reflectance" label="Generate reflectance map" />
            <Row label="Resolution" cls="in" dis={!o.reflectance}><Num k="reflectMult" min={1} max={20} w={64} dis={!o.reflectance} /><span className="unit">× GSD</span></Row>
            <Cb k="reflectMerge" label="Merge tiles" cls="in" dis={!o.reflectance} />
          </Fs>
        </div>
        <Fs title="Indices" note="for RGB photos">
          <div className="chipz">{idx.map(([v, l, ok]) => <Chip key={v} on={o.indices.includes(v)} label={l} dis={!ok} onClick={() => toggleIn("indices", v)} />)}</div>
          <h3 className="h2">Export</h3>
          <Cb k="idxTif" label="Index values as GeoTIFF" />
          <Cb k="idxGrid" label="Index values and rates as grid (SHP)" />
          <Row label="Grid size" cls="in" dis={!o.idxGrid}><Num k="idxGridSize" min={1} dis={!o.idxGrid} /><span className="unit">cm</span></Row>
        </Fs>
      </>
    );
  } else {
    const ramGb = hw.ram ? Math.round((hw.ram * o.ramPct) / 100) : null;
    const thr = hw.threads ? Math.max(1, Math.round((hw.threads * o.threadPct) / 100)) : null;
    pane = (
      <>
        <Fs title="Maximum resources" note="this computer">
          <div className="r"><span className="lab w80">Memory</span><input className="sld" type="range" min={20} max={100} value={o.ramPct} onChange={(e) => up("ramPct", Number(e.target.value))} /><span className="unit w96">{ramGb != null ? `${ramGb} of ${Math.round(hw.ram!)} GB` : `${o.ramPct}%`}</span></div>
          <div className="r"><span className="lab w80">CPU threads</span><input className="sld" type="range" min={10} max={100} value={o.threadPct} onChange={(e) => up("threadPct", Number(e.target.value))} /><span className="unit w96">{thr != null ? `${thr} of ${hw.threads}` : `${o.threadPct}%`}</span></div>
          <h3 className="h2">Graphics card</h3>
          <div className="r"><label className="r"><input type="checkbox" checked={o.useGpu} onChange={() => flip("useGpu")} /><span className="cb" />Use GPU where supported</label><span className="grow" /><span className={`tag${hw.gpu ? "" : " g"}`}>{hw.gpu ? `${hw.gpu.replace(/\(R\)|\(TM\)/g, "").trim()} · OpenCL` : "no GPU found"}</span></div>
          <div className="r off"><span className="cb" />NVIDIA CUDA<span className="grow" /><span className="tag g">{hw.cuda ? "found" : "not found"}</span></div>
        </Fs>
        <Fs title="Notifications">
          <Cb k="sound" label="Play a sound when processing finishes" />
          <Cb k="desktopNote" label="Show a desktop notification" />
          <Cb k="email" label="Send an email when processing finishes" />
          <div className={`r in${o.email ? "" : " off"}`}><input className="txt" type="email" placeholder="name@example.com" disabled={!o.email} value={o.emailAddr} onChange={(e) => up("emailAddr", e.target.value)} /></div>
          <Cb k="notifyError" label="Also notify if processing stops with an error" />
        </Fs>
      </>
    );
  }

  const steps: { s: Section; key?: "stepInitial" | "stepDense" | "stepDsm"; title: string; sub: string; icon: React.ReactNode }[] = [
    { s: "initial", key: "stepInitial", title: "1. Initial processing", sub: "Keypoints · matching · calibration", icon: <Route size={22} color="#0a64e8" /> },
    { s: "dense", key: "stepDense", title: "2. Point cloud and mesh", sub: "Densify · classify · 3D mesh", icon: <Sparkles size={22} color="#8b5cf6" /> },
    { s: "dsm", key: "stepDsm", title: "3. DSM, orthomosaic and index", sub: "Elevation · ortho · contours", icon: <MapIcon size={22} color="#16a34a" /> },
    { s: "res", title: "Resources and notifications", sub: "CPU · GPU · memory · alerts", icon: <Gauge size={22} color="#f59e0b" /> },
  ];
  const tplNames = ["Default", ...Object.keys(templates).sort()];
  const host = document.querySelector(".p3-app") ?? document.body;

  return createPortal(
    <Ctx.Provider value={{ o, up, flip }}>
    <div className="p3-po-scrim" role="dialog" aria-modal="true" aria-label="Processing options" onMouseDown={(e) => { e.stopPropagation(); if (!busy) onClose(); }}>
      <div className="p3-po" onMouseDown={(e) => { e.stopPropagation(); if (menu && !(e.target as HTMLElement).closest(".mn, .mnb")) setMenu(null); }}>
        <div className="hd">
          <h2>Processing options</h2><span className="tpl">Template: {template}</span>
          {startMode ? <span className="tpl blue">Check before the run starts</span> : null}
          <button type="button" className="x" aria-label="Close" disabled={busy} onClick={onClose}><X size={18} /></button>
        </div>
        <div className="bd">
          <div className="nav">
            {steps.map((st) => (
              <div key={st.s} className={`st${sec === st.s ? " on" : ""}`} onClick={() => pick(st.s)} role="button" tabIndex={0} onKeyDown={(e) => { if (e.key === "Enter") pick(st.s); }}>
                {st.key ? <input type="checkbox" aria-label={`Run ${st.title}`} checked={o[st.key]} onClick={(e) => e.stopPropagation()} onChange={() => flip(st.key!)} /> : <span />}
                <span className="ico">{st.icon}</span>
                <span>{st.title}<small>{st.sub}</small></span>
              </div>
            ))}
            <div className="sp" />
            <div className="note">Ticked steps run when you press Start. These options also open before every new processing run.</div>
          </div>
          <div className="main">
            <div className="tabs">{tabs.map((x, i) => <button type="button" key={x} className={i === t ? "on" : ""} onClick={() => setTab(i)}>{x}</button>)}</div>
            <div className="pane">{pane}</div>
          </div>
        </div>
        {startMode?.error ? <div className="err">{startMode.error}</div> : null}
        <div className="ft">
          <div className="mw">
            <button type="button" className="b mnb" onClick={() => setMenu(menu === "load" ? null : "load")}>Load template<ChevronDown size={14} /></button>
            {menu === "load" ? <div className="mn">{tplNames.map((n) => <button type="button" key={n} className={n === template ? "on" : ""} onClick={() => load(n)}>{n}</button>)}</div> : null}
          </div>
          <div className="mw">
            <button type="button" className="b mnb" onClick={() => setMenu(menu === "save" ? null : "save")}>Save template<ChevronDown size={14} /></button>
            {menu === "save" ? (
              <div className="mn sv">
                {template !== "Default" ? <button type="button" onClick={() => { const next = { ...templates, [template]: o }; setTemplates(next); writeTemplates(next); setMenu(null); }}>Update “{template}”</button> : null}
                <div className="nw"><input placeholder="New template name" value={newName} onChange={(e) => setNewName(e.target.value)} onKeyDown={(e) => { if (e.key === "Enter") saveAs(); }} autoFocus /><button type="button" className="p" disabled={!newName.trim() || newName.trim().toLowerCase() === "default"} onClick={saveAs}>Save</button></div>
              </div>
            ) : null}
          </div>
          <button type="button" className="b" onClick={() => setManage(true)}>Manage templates…</button>
          <label className="adv"><input type="checkbox" checked={o.advanced} onChange={() => { flip("advanced"); setTab(0); }} /><span className="tg" />Advanced</label>
          <span className="gap" />
          <button type="button" className="b" onClick={() => setO({ ...DEFAULT_OPTIONS })} disabled={busy}>Reset</button>
          <button type="button" className="b" onClick={onClose} disabled={busy}>{startMode ? "Back" : "Close"}</button>
          <button type="button" className="b p" onClick={save} disabled={busy}>{startMode ? <><Play size={15} fill="currentColor" />{busy ? "Starting…" : "Start processing"}</> : "OK"}</button>
        </div>
        {manage ? (
          <div className="mg" onMouseDown={(e) => { e.stopPropagation(); if (e.target === e.currentTarget) setManage(false); }}>
            <div className="mgc">
              <h3>Templates<button type="button" className="x" aria-label="Close" onClick={() => setManage(false)}><X size={16} /></button></h3>
              <div className="ml">
                <div><b>Default</b><span>built in</span></div>
                {Object.keys(templates).sort().map((n) => <div key={n}><b>{n}</b><button type="button" onClick={() => load(n)}>Load</button><button type="button" className="del" aria-label={`Delete ${n}`} onClick={() => remove(n)}><Trash2 size={14} /></button></div>)}
                {!Object.keys(templates).length ? <p>No saved templates yet. Use Save template to keep these options.</p> : null}
              </div>
            </div>
          </div>
        ) : null}
      </div>
    </div>
    </Ctx.Provider>,
    host,
  );
}
