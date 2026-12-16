// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Pipelines domain — compute / engine status. */

import { readError } from "../shared/api/client";
import type { ComputeMode, ComputeProfile, GeneralEngineState } from "../shared/types";

export type { ComputeProfile, GeneralEngineState } from "../shared/types";

export async function getComputeProfile(refresh = false) {
  const res = await fetch(`/api/system/compute?refresh=${refresh ? "1" : "0"}`);
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<ComputeProfile>;
}

export async function getGeneralEngineState(refresh = false) {
  const res = await fetch(`/api/general-engine/state?refresh=${refresh ? "1" : "0"}`);
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<GeneralEngineState>;
}

export async function setGeneralEngineMode(mode: ComputeMode) {
  const res = await fetch("/api/general-engine/mode", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ mode }),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<GeneralEngineState>;
}
