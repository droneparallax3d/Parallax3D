// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef, useState } from "react";
import { Activity } from "lucide-react";
import { runAction } from "../actions/registry";
import type { SystemMetricsResult } from "../actions/types";

type Props = { computeLabel: string };

const HISTORY = 30;

function pct(value: number | null | undefined) {
  return typeof value === "number" && Number.isFinite(value) ? Math.max(0, Math.min(100, value)) : null;
}

function Meter({ label, value, text }: { label: string; value: number | null; text: string }) {
  return (
    <div className="p3-metric">
      <div><span>{label}</span><span>{text}</span></div>
      <div className="p3-bar"><i style={{ width: `${value ?? 0}%` }} /></div>
    </div>
  );
}

export default function SystemPanel({ computeLabel }: Props) {
  const [open, setOpen] = useState(false);
  const [data, setData] = useState<SystemMetricsResult["metrics"] | null>(null);
  const [error, setError] = useState(false);
  const [history, setHistory] = useState<number[]>([]);
  const wrap = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    if (!open) return;
    let stop = false;
    const tick = async () => {
      try {
        const res = await runAction("system_metrics", undefined);
        if (stop) return;
        setData(res.metrics);
        setError(false);
        const cpu = pct(res.metrics.cpu_percent);
        if (cpu !== null) setHistory((h) => [...h.slice(-(HISTORY - 1)), cpu]);
      } catch {
        if (!stop) setError(true);
      }
    };
    void tick();
    const id = window.setInterval(tick, 2000);
    return () => {
      stop = true;
      window.clearInterval(id);
    };
  }, [open]);

  useEffect(() => {
    if (!open) return;
    const onDown = (event: MouseEvent) => {
      if (wrap.current && !wrap.current.contains(event.target as Node)) setOpen(false);
    };
    document.addEventListener("mousedown", onDown);
    return () => document.removeEventListener("mousedown", onDown);
  }, [open]);

  const cpu = pct(data?.cpu_percent);
  const ram = pct(data?.ram_percent);
  const gpu = pct(data?.gpu_percent);
  const disk = pct(data?.disk_percent);
  const points = history.map((v, i) => `${(i / Math.max(1, HISTORY - 1)) * 300},${34 - (v / 100) * 30}`).join(" ");

  return (
    <div className="p3-sys-wrap" ref={wrap}>
      <button type="button" className="p3-sysbtn" onClick={() => setOpen((v) => !v)} aria-expanded={open}>
        <Activity size={16} />System
      </button>
      {open ? (
        <div className="p3-syspop" role="dialog" aria-label="System status">
          <h4>System status <small>{error ? "Offline" : "● Live"}</small></h4>
          <div>
            <Meter label="CPU" value={cpu} text={cpu === null ? "-" : `${Math.round(cpu)}%`} />
            <svg className="p3-spark" viewBox="0 0 300 34" preserveAspectRatio="none" aria-hidden>
              {points ? <polyline fill="none" stroke="#0a64e8" strokeWidth="2" points={points} /> : null}
            </svg>
          </div>
          <Meter label="Memory" value={ram} text={ram === null ? "-" : `${Math.round(ram)}%`} />
          <Meter label="GPU" value={gpu} text={gpu === null ? "n/a" : `${Math.round(gpu)}%`} />
          <Meter label="Disk" value={disk} text={disk === null ? "-" : `${Math.round(disk)}% used${data?.disk_label ? ` · ${data.disk_label}` : ""}`} />
          <div className="p3-sysdev">
            {data?.gpu_name || "No GPU detected"}<br />
            Compute mode: {computeLabel}
          </div>
        </div>
      ) : null}
    </div>
  );
}
