// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useState } from "react";
import { AUTH_CHANGED_EVENT, getAuthStatus, refreshAuth } from "./api";
import type { AuthStatus } from "./api";

/**
 * Keeps the account status fresh.
 *  - starting up: every 2 s until the backend answers
 *  - browser sign-in running: every 1.5 s
 *  - waiting for approval / offline / run limit reached: asks the server every 30 s
 *  - approved: re-reads every 10 s (cheap: the backend only asks the server again every 10 min,
 *    or right away when a run starts), so the run counter and a run-limit lock show up quickly
 */
export function useAuthStatus() {
  const [status, setStatus] = useState<AuthStatus | null>(null);

  const reload = useCallback(async (force = false) => {
    try {
      const next = force ? await refreshAuth() : await getAuthStatus();
      setStatus(next);
      return next;
    } catch {
      return null;
    }
  }, []);

  useEffect(() => {
    void reload();
    const onChanged = () => void reload();
    window.addEventListener(AUTH_CHANGED_EVENT, onChanged);
    return () => window.removeEventListener(AUTH_CHANGED_EVENT, onChanged);
  }, [reload]);

  const state = status?.state;
  const inProgress = status?.login.in_progress ?? false;

  useEffect(() => {
    let ms = 0;
    let force = false;
    if (!state) ms = 2000;
    else if (inProgress) ms = 1500;
    else if (state === "pending" || state === "offline_expired") {
      ms = 30000;
      force = true;
    } else if (state === "approved") ms = 10000;
    if (!ms) return;
    const id = window.setInterval(() => void reload(force), ms);
    return () => window.clearInterval(id);
  }, [state, inProgress, reload]);

  return { status, setStatus, reload };
}
