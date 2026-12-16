// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import { getUpdateStatus } from "./api";
import type { UpdateStatus } from "../shared/types";

// Backend itself caches the real network check for 15 minutes, so polling
// more often than that just re-reads the cache - no extra GitHub traffic.
const POLL_MS = 30 * 60 * 1000;

export default function UpdateGate() {
  const [status, setStatus] = useState<UpdateStatus | null>(null);
  const [dismissed, setDismissed] = useState(false);

  useEffect(() => {
    let cancelled = false;
    const check = () =>
      getUpdateStatus()
        .then((s) => {
          if (!cancelled) setStatus(s);
        })
        .catch(() => undefined);
    check();
    const id = window.setInterval(check, POLL_MS);
    return () => {
      cancelled = true;
      window.clearInterval(id);
    };
  }, []);

  if (!status || !status.update_available) return null;

  if (status.must_update) {
    return (
      <div className="p3-update-block" role="alertdialog" aria-modal="true">
        <div className="p3-update-card p3-glass">
          <h2>Update required</h2>
          <p>
            Parallax3D v{status.latest_version} is available. This update is
            required, so please install it to keep using the app.
          </p>
          {status.release_notes ? <p className="p3-update-notes">{status.release_notes}</p> : null}
          {status.download_url ? (
            <a className="p3-update-btn" href={status.download_url} target="_blank" rel="noreferrer">
              Download v{status.latest_version}
            </a>
          ) : null}
        </div>
      </div>
    );
  }

  if (dismissed) return null;

  return (
    <div className="p3-update-banner" role="status">
      <span>
        Update available: v{status.latest_version}
        {typeof status.days_remaining === "number"
          ? ` — please update within ${status.days_remaining} day${status.days_remaining === 1 ? "" : "s"}`
          : ""}
      </span>
      {status.download_url ? (
        <a href={status.download_url} target="_blank" rel="noreferrer">
          Download
        </a>
      ) : null}
      <button type="button" onClick={() => setDismissed(true)} aria-label="Dismiss">
        ×
      </button>
    </div>
  );
}
