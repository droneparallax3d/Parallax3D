// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import { getGeneralEngineState, setGeneralEngineMode } from "./api";
import type { ComputeMode, GeneralEngineState } from "../shared/types";

type Props = {
  value: ComputeMode;
  disabled?: boolean;
  onChange: (value: ComputeMode) => void;
};

export default function ComputePill({ value, disabled, onChange }: Props) {
  const [label, setLabel] = useState("Detecting...");
  const [title, setTitle] = useState("Auto-selected for processing");
  const [saving, setSaving] = useState(false);

  function applyState(state: GeneralEngineState) {
    const selected = state.active_device;
    const firstDevice = state.devices?.[0];
    if (state.requested_mode && state.requested_mode !== value) {
      onChange(state.requested_mode);
    }

    if (state.requested_mode === "cpu") {
      setLabel(firstDevice ? `CPU - ${firstDevice.vendor.toUpperCase()} GPU available` : "CPU selected");
    } else if (selected) {
      const prefix = state.requested_mode === "gpu" ? "GPU selected" : "Auto GPU";
      setLabel(`${prefix} - ${selected.vendor.toUpperCase()} - ${selected.name}`);
    } else if (state.requested_mode === "gpu") {
      setLabel(firstDevice ? `GPU unavailable - ${firstDevice.vendor.toUpperCase()}` : "GPU unavailable");
    } else {
      setLabel(firstDevice ? `Auto CPU - ${firstDevice.vendor.toUpperCase()} GPU detected` : "Auto CPU");
    }

    const runningNote = state.processing_running
      ? " Processing is already running, so the current native subprocess keeps its launch engine until the next safe stage/run."
      : "";
    setTitle(`${state.detail || state.fallback_reason || "Processing engine preference"}${runningNote}`);
  }

  useEffect(() => {
    let cancelled = false;
    const refresh = () => getGeneralEngineState(true).then((state) => {
      if (!cancelled) applyState(state);
    });
    refresh()
      .catch(() => {
        if (!cancelled) setLabel("Engine unknown");
      });
    const id = window.setInterval(() => {
      getGeneralEngineState(false)
        .then((state) => {
          if (!cancelled) applyState(state);
        })
        .catch(() => undefined);
    }, 5000);
    return () => {
      cancelled = true;
      window.clearInterval(id);
    };
  }, [value, onChange]);

  async function handleChange(next: ComputeMode) {
    onChange(next);
    setSaving(true);
    try {
      applyState(await setGeneralEngineMode(next));
    } catch {
      setLabel("Engine save failed");
    } finally {
      setSaving(false);
    }
  }

  return (
    <label className="compute-select" title={title}>
      <span>{saving ? "Saving engine..." : label}</span>
      <select
        value={value}
        disabled={disabled && saving}
        onChange={(event) => handleChange(event.target.value as ComputeMode)}
        aria-label="Processing engine"
      >
        <option value="auto">Auto</option>
        <option value="gpu">GPU</option>
        <option value="cpu">CPU</option>
      </select>
    </label>
  );
}
