// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Update domain — mandatory 7-day update check. */

import { readError } from "../shared/api/client";
import type { UpdateStatus } from "../shared/types";

export type { UpdateStatus } from "../shared/types";

export async function getUpdateStatus() {
  const res = await fetch("/api/update/status");
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<UpdateStatus>;
}

export async function recheckUpdate() {
  const res = await fetch("/api/update/recheck", { method: "POST" });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<UpdateStatus>;
}
