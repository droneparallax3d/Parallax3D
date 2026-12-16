// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState, type ReactNode } from "react";
import { Cpu, ShieldCheck } from "lucide-react";
import { getGeneralEngineState, setGeneralEngineMode } from "../api";
import type { ComputeMode, GeneralEngineState, JobStatus } from "../api";
import { runAction } from "../actions/registry";
import type { ProjectInfo } from "../actions/types";
import SystemPanel from "./SystemPanel";
import ThemeToggle, { type Theme } from "./ThemeToggle";
import "./shell.css";
import UpdateGate from "../update/UpdateGate";
import AuthGate from "../auth/AuthGate";
import AccountChip from "../auth/AccountChip";
import HelpDialog from "./HelpDialog";
import { useAuthStatus } from "../auth/useAuthStatus";
import { DashboardIco, FolderIco, GpsPpkIco, HelpIco, PhotoIco, ProcessIco, ResultsIco, TrajectoryIco, type Ico } from "../shared/icons";

export type Screen = "dashboard" | "trajectory" | "process" | "results" | "gpsppk" | "admin";

const TABS: { id: Screen; label: string; icon: Ico }[] = [
  { id: "dashboard", label: "Dashboard", icon: DashboardIco },
  { id: "trajectory", label: "Trajectory", icon: TrajectoryIco },
  { id: "process", label: "Process", icon: ProcessIco },
  { id: "results", label: "Results", icon: ResultsIco },
];

const NEXT_MODE: Record<ComputeMode, ComputeMode> = { auto: "gpu", gpu: "cpu", cpu: "auto" };

type Props = {
  screen: Screen;
  onScreen: (screen: Screen) => void;
  project: ProjectInfo | null;
  toast: { text: string; bad?: boolean } | null;
  onNotice: (text: string, bad?: boolean) => void;
  children: ReactNode;
};

export default function AppShell({ screen, onScreen, project, toast, onNotice, children }: Props) {
  const [helpOpen, setHelpOpen] = useState(false);
  const [engine, setEngine] = useState<GeneralEngineState | null>(null);
  // The Admin tab exists only for an approved admin account (the database checks it again on every call).
  const { status: authStatus } = useAuthStatus();
  const isAdmin = authStatus?.state === "approved" && authStatus.role === "admin";
  // Tell the user when the admin changed their photo limit (checked every few minutes, no sign-out needed).
  const imageLimit = authStatus?.state === "approved" ? authStatus.image_limit : null;
  const limitEmail = authStatus?.email ?? "";
  useEffect(() => {
    if (!imageLimit || !limitEmail) return;
    const key = `p3.imageLimit.${limitEmail.toLowerCase()}`;
    try {
      const before = Number(window.localStorage.getItem(key));
      if (Number.isFinite(before) && before > 0 && before !== imageLimit) {
        onNotice(`Your photo limit is now ${imageLimit.toLocaleString()} photos per dataset.`);
      }
      window.localStorage.setItem(key, String(imageLimit));
    } catch {
      /* storage not available: no notice */
    }
  }, [imageLimit, limitEmail, onNotice]);
  useEffect(() => {
    if (!isAdmin && screen === "admin") onScreen("dashboard");
  }, [isAdmin, screen, onScreen]);

  useEffect(() => {
    let alive = true;
    getGeneralEngineState()
      .then((state) => alive && setEngine(state))
      .catch(() => undefined);
    return () => {
      alive = false;
    };
  }, []);

  // Footer status: what the processing backend is doing right now.
  const [job, setJob] = useState<JobStatus | null>(null);
  useEffect(() => {
    let alive = true;
    const tick = async () => {
      try {
        const st = await runAction("processing_status", undefined);
        if (alive) setJob(st.status);
      } catch {
        if (alive) setJob(null);
      }
    };
    void tick();
    const id = window.setInterval(tick, 3000);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, []);
  const [theme, setTheme] = useState<Theme>(() => {
    try { return window.localStorage.getItem("p3.theme") === "dark" ? "dark" : "light"; } catch { return "light"; }
  });
  useEffect(() => {
    try { window.localStorage.setItem("p3.theme", theme); } catch { /* ignore */ }
    document.documentElement.dataset.p3theme = theme;
  }, [theme]);
  const jobText = job === null ? "Backend offline" : job === "running" ? "Processing…" : job === "stopping" ? "Stopping…" : job === "failed" ? "Last run stopped" : "Ready";

  const requested: ComputeMode = engine?.requested_mode ?? "auto";
  const effective = engine ? engine.effective_mode.toUpperCase() : "-";

  async function cycleCompute() {
    try {
      await setGeneralEngineMode(NEXT_MODE[requested]);
      setEngine(await getGeneralEngineState());
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Could not change compute mode", true);
    }
  }

  return (
    <div className={`p3-app${theme === "dark" ? " dark" : ""}`}>
      <UpdateGate />
      <AuthGate />
      <div className="p3-bg" aria-hidden><i /><i /><i /><i /></div>

      <header className="p3-top p3-glass">
        <div className="p3-logo"><img src="/logo.png" alt="" draggable={false} />Parallax3D</div>
        <nav className="p3-nav" aria-label="Workflow">
          {TABS.map(({ id, label, icon: Icon }) => (
            <button key={id} type="button" className={screen === id ? "on" : ""} onClick={() => onScreen(id)}>
              <Icon size={18} />{label}
            </button>
          ))}
        </nav>
        <div className="p3-pills">
          {isAdmin ? (
            <button type="button" className={`p3-adminbtn${screen === "admin" ? " on" : ""}`} onClick={() => onScreen("admin")} title="Approve users, change roles, free PC slots">
              <ShieldCheck size={16} />Admin
            </button>
          ) : null}
          <button type="button" className={`p3-hasbeta${screen === "gpsppk" ? " on" : ""}`} onClick={() => onScreen("gpsppk")}>
            <span className="p3-beta">BETA</span>
            <GpsPpkIco size={16} />GPS-PPK
          </button>
          <button type="button" onClick={cycleCompute} title="Click to switch Auto / GPU / CPU">
            <Cpu size={16} />{requested === "auto" ? "Auto" : requested.toUpperCase()}
          </button>
          <SystemPanel computeLabel={engine ? `${requested === "auto" ? "Auto" : requested.toUpperCase()} → ${effective}` : "-"} />
          <ThemeToggle theme={theme} onChange={setTheme} />
        </div>
      </header>

      <main className="p3-main">{children}</main>

      <footer className="p3-foot p3-glass">
        <span className="it" title={job === null ? "The processing backend did not answer" : undefined}><span className="dot" style={job === null || job === "failed" ? { background: "#e5484d" } : job === "running" || job === "stopping" ? { background: "#0a66e8" } : undefined} />{jobText}</span>
        <span className="it"><FolderIco size={16} />{project ? project.dataset_name : "No project"}</span>
        <span className="it"><PhotoIco size={16} />{project ? `${project.image_count.toLocaleString()} photos` : "0 photos"}</span>
        <span className="sp" />
        <AccountChip />
        <button type="button" className="log" title="Help and contact" onClick={() => setHelpOpen(true)}>
          <HelpIco size={16} />Help
        </button>
        <span className="ver">v1.0.0</span>
      </footer>

      {helpOpen ? <HelpDialog onClose={() => setHelpOpen(false)} /> : null}

      {toast ? <div className={`p3-toast ${toast.bad ? "bad" : ""}`} role="status">{toast.text}</div> : null}
    </div>
  );
}
