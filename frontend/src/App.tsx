// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useRef, useState } from "react";
import AppShell, { type Screen } from "./shell/AppShell";
import Dashboard from "./screens/Dashboard";
import TrajectoryScreen from "./screens/trajectory/TrajectoryScreen";
import ProcessScreen from "./screens/process/ProcessScreen";
import ResultsScreen from "./screens/results/ResultsScreen";
import GpsPpkScreen from "./screens/gpsppk/GpsPpkScreen";
import AdminScreen from "./screens/admin/AdminScreen";
import type { ProcessingJob, ProjectInfo } from "./actions/types";
import { runAction } from "./actions/registry";

export default function App() {
  const [screen, setScreen] = useState<Screen>("dashboard");
  const [project, setProject] = useState<ProjectInfo | null>(null);
  const [toast, setToast] = useState<{ text: string; bad?: boolean } | null>(null);
  const timer = useRef<number | null>(null);

  const notice = useCallback((text: string, bad?: boolean) => {
    setToast({ text, bad });
    if (timer.current) window.clearTimeout(timer.current);
    timer.current = window.setTimeout(() => setToast(null), 3200);
  }, []);

  useEffect(() => () => { if (timer.current) window.clearTimeout(timer.current); }, []);

  // Opening a saved project that already has a point cloud lands straight on it in Results.
  const [landCloud, setLandCloud] = useState(false);
  function openProject(next: ProjectInfo, existing?: boolean) {
    setProject(next);
    const p = next.products;
    const done = !!existing && !!(p?.point_cloud || p?.dense_ply);
    setLandCloud(done);
    setScreen(done ? "results" : "trajectory");
  }

  // Process screen run tabs: open the project of another run that is going at the same time
  async function switchRun(job: ProcessingJob) {
    try {
      const opened = await runAction("open_project", { project_path: job.project_path, dataset_name: job.dataset_name });
      setProject(opened.project);
      setLandCloud(false);
      setScreen("process");
    } catch (e) {
      notice(e instanceof Error ? e.message : "Could not open that project", true);
    }
  }

  return (
    <AppShell screen={screen} onScreen={setScreen} project={project} toast={toast} onNotice={notice}>
      {screen === "dashboard" ? (
        <Dashboard onOpenProject={openProject} onNotice={notice} />
      ) : screen === "trajectory" ? (
        <TrajectoryScreen project={project} onProject={setProject} onGoDashboard={() => setScreen("dashboard")} onStartMapping={() => setScreen("process")} onGpsPpk={() => setScreen("gpsppk")} onNotice={notice} />
      ) : screen === "process" ? (
        <ProcessScreen project={project} onNotice={notice} onGoTrajectory={() => setScreen("trajectory")} onOpenResults={() => { setLandCloud(false); setScreen("results"); }} onSwitchRun={(j) => void switchRun(j)} />
      ) : screen === "admin" ? (
        <AdminScreen onNotice={notice} />
      ) : screen === "gpsppk" ? (
        <GpsPpkScreen project={project} onNotice={notice} onProject={(p) => { setProject(p); setLandCloud(false); setScreen("trajectory"); }} />
      ) : (
        <ResultsScreen project={project} startOnCloud={landCloud} onNotice={notice} onGoProcess={() => setScreen("process")} />
      )}
    </AppShell>
  );
}
