// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useState } from "react";
import { LogOut } from "lucide-react";
import { AccountIco } from "../shared/icons";
import { notifyAuthChanged, signOut } from "./api";
import { useAuthStatus } from "./useAuthStatus";

const ROLE_LABEL: Record<string, string> = { individual: "Individual", commercial: "Organisation", admin: "Admin" };

/** Small account label for the footer: who is signed in, and a Sign out button. */
export default function AccountChip() {
  const { status } = useAuthStatus();
  const [confirm, setConfirm] = useState(false);
  if (!status || status.state !== "approved") return null;

  const role = ROLE_LABEL[status.role ?? ""] ?? status.role ?? "";
  const offline = status.offline
    ? ` · Offline${typeof status.grace_days_left === "number" ? ` (${status.grace_days_left} day${status.grace_days_left === 1 ? "" : "s"} left)` : ""}`
    : "";

  return (
    <span className="it p3-acct" title={`${status.email ?? ""} — ${role} edition${status.image_limit ? ` — up to ${status.image_limit.toLocaleString()} photos per dataset` : ""}`}>
      <AccountIco size={16} />
      <span className="p3-acct-txt">{status.email}{role ? ` · ${role}` : ""}{offline}</span>
      <button
        type="button"
        className="p3-acct-out"
        onClick={() => {
          if (!confirm) {
            setConfirm(true);
            window.setTimeout(() => setConfirm(false), 4000);
            return;
          }
          void signOut().then(() => notifyAuthChanged()).catch(() => undefined);
        }}
      >
        <LogOut size={14} />
        {confirm ? "Confirm sign out" : "Sign out"}
      </button>
    </span>
  );
}
