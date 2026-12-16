// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState, type ReactNode } from "react";
import { createPortal } from "react-dom";
import { X } from "lucide-react";
import { browseDirectoryNative } from "../../shared/api/client";

/** "Kinematic processing settings" for Drone data (Custom and Ideaforge). Saved per mode in this browser. */
export type PpkSettings = {
  fileName: string;
  folderMode: "input" | "selected";
  folder: string;
  useFrom: boolean;
  fromDate: string;
  fromTime: string;
  useTo: boolean;
  toDate: string;
  toTime: string;
  useInterval: boolean;
  interval: string;
  useBase: "on" | "off";
  filter: "combined" | "forward" | "backward";
  elevation: string;
  snrL1: string;
  snrL2: string;
  snrL5: string;
  sats: { G: boolean; S: boolean; R: boolean; E: boolean; J: boolean; C: boolean; I: boolean };
  arGps: "fix and hold" | "continuous" | "instantaneous" | "off";
  arGlo: "fix and hold" | "on" | "autocal" | "off";
  arBds: "on" | "off";
  solution: "llh" | "xyz" | "enu";
  timeFmt: "gpst_hms" | "utc_hms" | "gpst_tow";
  latlonFmt: "deg" | "dms";
  debug: "off" | "level1" | "level2" | "level3";
};

export const DEFAULT_PPK: PpkSettings = {
  fileName: "",
  folderMode: "input",
  folder: "",
  useFrom: false,
  fromDate: "",
  fromTime: "",
  useTo: false,
  toDate: "",
  toTime: "",
  useInterval: false,
  interval: "1",
  useBase: "on",
  filter: "combined",
  elevation: "15",
  snrL1: "35",
  snrL2: "35",
  snrL5: "35",
  sats: { G: true, S: true, R: false, E: true, J: true, C: true, I: false },
  arGps: "fix and hold",
  arGlo: "fix and hold",
  arBds: "on",
  solution: "llh",
  timeFmt: "gpst_hms",
  latlonFmt: "deg",
  debug: "off",
};

const KEY = (scope: string) => `p3.gpsppk.settings.${scope}`;
export function readPpk(scope: string): { s: PpkSettings; saved: boolean } {
  try {
    const raw = localStorage.getItem(KEY(scope));
    if (raw) {
      const v = JSON.parse(raw) as Partial<PpkSettings>;
      return { s: { ...DEFAULT_PPK, ...v, sats: { ...DEFAULT_PPK.sats, ...(v.sats ?? {}) } }, saved: true };
    }
  } catch {
    /* storage unavailable */
  }
  return { s: { ...DEFAULT_PPK, sats: { ...DEFAULT_PPK.sats } }, saved: false };
}
function writePpk(scope: string, s: PpkSettings | null) {
  try {
    if (s) localStorage.setItem(KEY(scope), JSON.stringify(s));
    else localStorage.removeItem(KEY(scope));
  } catch {
    /* optional */
  }
}

const gpst = (d: string, t: string) => (d && t ? `${d.replace(/[.-]/g, "/")} ${t}` : null);

/** The settings the backend understands (gnss/drone_ppk.normalize_ppk_settings). Null when nothing was saved,
 * so the run keeps its built-in automatic profiles. */
export function toBackend(s: PpkSettings, saved: boolean): Record<string, unknown> | null {
  if (!saved) return null;
  const navsys = (Object.keys(s.sats) as (keyof PpkSettings["sats"])[]).filter((k) => s.sats[k]).join("");
  return {
    filter_type: s.filter,
    elevation_mask: Number(s.elevation) || 0,
    snr_mask_l1: Number(s.snrL1) || 0,
    snr_mask_l2: Number(s.snrL2) || 0,
    navsys,
    ar_mode: s.arGps,
    glonass_ar: s.arGlo,
    bds_ar: s.arBds,
    time_start: s.useFrom ? gpst(s.fromDate, s.fromTime) : null,
    time_end: s.useTo ? gpst(s.toDate, s.toTime) : null,
    interval: s.useInterval ? Number(s.interval) || null : null,
    solution_format: s.solution,
    time_format: s.timeFmt,
    use_base_observations: s.useBase === "on",
  };
}

type Props = {
  scope: string;
  /** Ideaforge: the flight folder decides the file names and folder, the drone needs its base. */
  fixedOutput?: boolean;
  defaultName?: string;
  inputFolder?: string;
  onClose: () => void;
  onSaved: (s: PpkSettings, saved: boolean) => void;
};

export default function PpkSettingsDialog({ scope, fixedOutput, defaultName, inputFolder, onClose, onSaved }: Props) {
  const [s, setS] = useState<PpkSettings>(() => readPpk(scope).s);
  const [err, setErr] = useState<string | null>(null);
  const set = <K extends keyof PpkSettings>(k: K, v: PpkSettings[K]) => setS((p) => ({ ...p, [k]: v }));
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => e.key === "Escape" && onClose();
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);

  function save() {
    const anySat = s.sats.G || s.sats.R || s.sats.E || s.sats.C;
    const el = Number(s.elevation);
    if (!anySat) return setErr("Select at least one of GPS, GLONASS, Galileo or BeiDou.");
    if (!(el >= 0 && el <= 90)) return setErr("Elevation mask must be between 0 and 90 degrees.");
    if (s.useInterval && !(Number(s.interval) > 0)) return setErr("Interval must be greater than zero.");
    if ((s.useFrom && !(s.fromDate && s.fromTime)) || (s.useTo && !(s.toDate && s.toTime))) return setErr("Fill the date and time of the logs duration.");
    if (s.solution === "enu" && s.useBase === "off") return setErr("E/N/U output needs base observations: turn Use base observations On.");
    if (!fixedOutput && s.folderMode === "selected" && !s.folder) return setErr("Choose the results folder.");
    writePpk(scope, s);
    onSaved(s, true);
    onClose();
  }
  function reset() {
    writePpk(scope, null);
    setS({ ...DEFAULT_PPK, sats: { ...DEFAULT_PPK.sats } });
    setErr(null);
    onSaved({ ...DEFAULT_PPK, sats: { ...DEFAULT_PPK.sats } }, false);
  }
  async function browse() {
    const r = await browseDirectoryNative("Results folder", s.folder || inputFolder);
    if (r?.path) {
      set("folder", r.path);
      set("folderMode", "selected");
    }
  }

  const host = document.querySelector(".p3-app") ?? document.body;
  const sat = (k: keyof PpkSettings["sats"], label: string) => (
    <label className="pk-chk"><input type="checkbox" checked={s.sats[k]} onChange={(e) => set("sats", { ...s.sats, [k]: e.target.checked })} />{label}</label>
  );
  return createPortal(
    <div className="p3-pk-mbg" onMouseDown={(e) => e.target === e.currentTarget && onClose()}>
      <div className="p3-pk-set" role="dialog" aria-label="Kinematic processing settings">
        <div className="hd">
          <b>Kinematic processing settings</b>
          <button type="button" className="x" aria-label="Close" onClick={onClose}><X size={15} /></button>
        </div>
        <div className="bd">
          {fixedOutput ? null : (
            <>
              <Row label="File name">
                <div className="in wide"><input value={s.fileName} placeholder={defaultName || "Same as the rover file"} onChange={(e) => set("fileName", e.target.value)} /><em>.pos</em></div>
              </Row>
              <Row label="Results folder">
                <div className="radios">
                  <label className="rd"><input type="radio" checked={s.folderMode === "input"} onChange={() => set("folderMode", "input")} />Input file folder</label>
                  <label className="rd"><input type="radio" checked={s.folderMode === "selected"} onChange={() => set("folderMode", "selected")} />Selected folder</label>
                </div>
                <div className="frow">
                  <div className={`in wide ${s.folderMode === "selected" ? "" : "off"}`}><input value={s.folderMode === "selected" ? s.folder : inputFolder ?? ""} readOnly placeholder="Choose a folder" /></div>
                  <button type="button" className="lk" onClick={() => void browse()}>Browse</button>
                </div>
              </Row>
            </>
          )}
          <Row label="Logs duration">
            <div className="g3">
              <div>
                <label className="pk-chk"><input type="checkbox" checked={s.useFrom} onChange={(e) => set("useFrom", e.target.checked)} />From</label>
                <div className="pair"><input className="in sm" disabled={!s.useFrom} placeholder="2026.05.25" value={s.fromDate} onChange={(e) => set("fromDate", e.target.value)} /><input className="in sm" disabled={!s.useFrom} placeholder="10:23:35" value={s.fromTime} onChange={(e) => set("fromTime", e.target.value)} /></div>
              </div>
              <div>
                <label className="pk-chk"><input type="checkbox" checked={s.useTo} onChange={(e) => set("useTo", e.target.checked)} />To</label>
                <div className="pair"><input className="in sm" disabled={!s.useTo} placeholder="2026.05.25" value={s.toDate} onChange={(e) => set("toDate", e.target.value)} /><input className="in sm" disabled={!s.useTo} placeholder="10:41:56" value={s.toTime} onChange={(e) => set("toTime", e.target.value)} /></div>
              </div>
              <div>
                <label className="pk-chk"><input type="checkbox" checked={s.useInterval} onChange={(e) => set("useInterval", e.target.checked)} />Interval</label>
                <div className="in num"><input disabled={!s.useInterval} value={s.interval} onChange={(e) => set("interval", e.target.value)} /><em>s</em></div>
              </div>
            </div>
          </Row>
          {fixedOutput ? null : (
            <Row label="Use base observations">
              <Sel value={s.useBase} onChange={(v) => set("useBase", v as PpkSettings["useBase"])} opts={[["on", "On"], ["off", "Off"]]} />
            </Row>
          )}
          <Row label="Filter type">
            <Sel value={s.filter} onChange={(v) => set("filter", v as PpkSettings["filter"])} opts={[["combined", "Combined"], ["forward", "Forward"], ["backward", "Backward"]]} />
          </Row>
          <Row label="Elevation mask">
            <div className="in num"><input value={s.elevation} onChange={(e) => set("elevation", e.target.value)} /><em>deg</em></div>
          </Row>
          <Row label="SNR mask">
            <div className="g3 snr">
              {(["snrL1", "snrL2", "snrL5"] as const).map((k, i) => (
                <div key={k}><span className="sub">{["L1", "L2", "L5"][i]}</span><div className="in num"><input value={s[k]} onChange={(e) => set(k, e.target.value)} /><em>dBHz</em></div></div>
              ))}
            </div>
          </Row>
          <Row label="Satellites">
            <div className="sats">{sat("G", "GPS")}{sat("S", "SBAS")}{sat("R", "GLONASS")}{sat("E", "Galileo")}{sat("J", "QZSS")}{sat("C", "BeiDou")}{sat("I", "IRNSS")}</div>
          </Row>
          <Row label="Integer ambiguity resolution">
            <div className="g3">
              <div><span className="sub">GPS</span><Sel value={s.arGps} onChange={(v) => set("arGps", v as PpkSettings["arGps"])} opts={[["fix and hold", "Fix and Hold"], ["continuous", "Continuous"], ["instantaneous", "Instantaneous"], ["off", "Off"]]} /></div>
              <div><span className="sub">GLONASS</span><Sel value={s.arGlo} onChange={(v) => set("arGlo", v as PpkSettings["arGlo"])} opts={[["fix and hold", "Fix and Hold"], ["on", "On"], ["autocal", "Autocal"], ["off", "Off"]]} /></div>
              <div><span className="sub">BDS</span><Sel value={s.arBds} onChange={(v) => set("arBds", v as PpkSettings["arBds"])} opts={[["on", "On"], ["off", "Off"]]} /></div>
            </div>
          </Row>
          {fixedOutput ? null : (
            <>
              <Row label="Solution format">
                <Sel value={s.solution} onChange={(v) => set("solution", v as PpkSettings["solution"])} opts={[["llh", "Lat/Lon/Height"], ["xyz", "X/Y/Z-ECEF"], ["enu", "E/N/U-Baseline"]]} />
              </Row>
              <Row label="Time format">
                <Sel value={s.timeFmt} onChange={(v) => set("timeFmt", v as PpkSettings["timeFmt"])} opts={[["gpst_hms", "hh:mm:ss GPST"], ["utc_hms", "hh:mm:ss UTC"], ["gpst_tow", "GPS week seconds"]]} />
              </Row>
            </>
          )}
          <Row label="Latitude / Longitude format">
            <Sel value={s.latlonFmt} onChange={(v) => set("latlonFmt", v as PpkSettings["latlonFmt"])} opts={[["deg", "ddd.ddddddd"], ["dms", "ddd mm ss.ss"]]} />
          </Row>
          <Row label="Debug trace">
            <Sel value={s.debug} onChange={(v) => set("debug", v as PpkSettings["debug"])} opts={[["off", "Off"], ["level1", "Level 1"], ["level2", "Level 2"], ["level3", "Level 3"]]} />
          </Row>
        </div>
        <div className="ft">
          {err ? <span className="er">{err}</span> : null}
          <button type="button" className="sv" onClick={save}>Save</button>
          <button type="button" className="cn" onClick={onClose}>Cancel</button>
          <span className="sp" />
          <button type="button" className="rs" onClick={reset}>Reset to default</button>
        </div>
      </div>
    </div>,
    host,
  );
}

function Row({ label, children }: { label: string; children: ReactNode }) {
  return (
    <div className="row">
      <span className="lb">{label}</span>
      <div className="ct">{children}</div>
    </div>
  );
}

function Sel({ value, onChange, opts }: { value: string; onChange: (v: string) => void; opts: [string, string][] }) {
  return (
    <select className="sel" value={value} onChange={(e) => onChange(e.target.value)}>
      {opts.map(([v, l]) => (
        <option key={v} value={v}>{l}</option>
      ))}
    </select>
  );
}
