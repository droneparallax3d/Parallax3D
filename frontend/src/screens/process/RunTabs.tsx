// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import { runAction } from "../../actions/registry";
import type { ProcessingJob, ProjectInfo } from "../../actions/types";

/** Tabs for the processing runs going at the same time (up to 3, one per project).
 * Shown when more than one run exists or a run of another project is going. Click a tab to open that
 * project's run (map, steps and log); the runs keep going in the background either way. */
export default function RunTabs({ current, onSwitch }: { current: ProjectInfo; onSwitch: (job: ProcessingJob) => void }) {
  const [jobs, setJobs] = useState<ProcessingJob[]>([]);
  const [max, setMax] = useState(3);
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    let alive = true;
    const tick = async () => {
      try {
        const r = await runAction("processing_jobs", undefined);
        if (!alive) return;
        setJobs(r.jobs);
        setMax(r.max_parallel);
        setNow(Date.now());
      } catch {
        /* backend busy: keep the last list */
      }
    };
    void tick();
    const id = window.setInterval(tick, 3000);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, []);

  const same = (j: ProcessingJob) => j.project_path === current.project_path && j.dataset_name === current.dataset_name;
  // a finished run of another project is not a tab (its results are on the Results screen)
  const shown = jobs.filter((j) => j.running || same(j));
  const running = jobs.filter((j) => j.running).length;
  if (!shown.some((j) => !same(j))) return null;

  const elapsed = (j: ProcessingJob) => {
    const s = Math.max(0, Math.round(((j.ended ? j.ended * 1000 : now) - j.started * 1000) / 1000));
    const m = Math.floor(s / 60);
    return m >= 60 ? `${Math.floor(m / 60)}:${String(m % 60).padStart(2, "0")} h` : `${m}:${String(s % 60).padStart(2, "0")}`;
  };
  return (
    <div className="p3-pr-runs" role="tablist" aria-label="Processing runs">
      <span className="lbl">Runs <b>{running} of {max}</b></span>
      {shown.map((j) => {
        const on = same(j);
        const st = j.status === "stopping" ? "Stopping" : j.running ? j.step || "Running" : j.status === "finished" ? "Finished" : j.status === "failed" ? "Failed" : j.status;
        return (
          <button key={`${j.project_path}|${j.dataset_name}`} type="button" role="tab" aria-selected={on}
            className={`run${on ? " on" : ""} ${j.running ? "live" : j.status}`} onClick={() => !on && onSwitch(j)}
            title={`${j.project_path}\\${j.dataset_name}`}>
            <i className="dot" />
            <span className="nm">{j.dataset_name}</span>
            <small>{st} · {elapsed(j)}</small>
          </button>
        );
      })}
    </div>
  );
}
