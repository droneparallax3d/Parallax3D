// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useMemo, useState } from "react";
import { Check, RefreshCw, Search, ShieldCheck, Trash2, X } from "lucide-react";
import { adminFreeDevice, adminSetUser, getAdminUsers } from "../../auth/api";
import type { AdminUser } from "../../auth/api";
import { useAuthStatus } from "../../auth/useAuthStatus";
import "./admin.css";

type Filter = "pending" | "all" | "approved" | "revoked";
const FILTERS: { id: Filter; label: string }[] = [
  { id: "pending", label: "Pending" },
  { id: "all", label: "All" },
  { id: "approved", label: "Approved" },
  { id: "revoked", label: "Revoked" },
];
const MAX_PCS = 2;

/** Editable photo limit of one user. Saves on Enter or when the box loses focus. */
function ImagesCell({ value, disabled, onSave }: { value: number; disabled: boolean; onSave: (n: number) => void }) {
  const [text, setText] = useState(String(value));
  useEffect(() => setText(String(value)), [value]);
  const commit = () => {
    const n = Number(text);
    if (!Number.isInteger(n) || n < 1 || n > 100000) {
      setText(String(value));
      return;
    }
    if (n !== value) onSave(n);
  };
  return (
    <input
      className="p3-admin-img"
      type="number"
      min={1}
      max={100000}
      value={text}
      disabled={disabled}
      title="Photos this user may use per dataset (1 to 100000). Press Enter to save."
      onChange={(e) => setText(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => { if (e.key === "Enter") (e.target as HTMLInputElement).blur(); }}
    />
  );
}

type Props = { onNotice: (text: string, bad?: boolean) => void };

/** Admin tab: approve / revoke users, change role, free a PC slot. The database refuses anyone who is not an admin. */
export default function AdminScreen({ onNotice }: Props) {
  const { status } = useAuthStatus();
  const [users, setUsers] = useState<AdminUser[]>([]);
  const [loading, setLoading] = useState(true);
  const [error, setError] = useState<string | null>(null);
  const [filter, setFilter] = useState<Filter>("pending");
  const [query, setQuery] = useState("");
  const [busy, setBusy] = useState<string | null>(null);

  const load = useCallback(async () => {
    setLoading(true);
    try {
      const list = await getAdminUsers();
      setUsers(list.users);
      setError(null);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not load the users.");
    } finally {
      setLoading(false);
    }
  }, []);

  useEffect(() => { void load(); }, [load]);

  const pendingCount = users.filter((u) => u.status === "pending").length;
  const shown = useMemo(() => {
    const q = query.trim().toLowerCase();
    return users.filter((u) =>
      (filter === "all" || u.status === filter) &&
      (!q || u.email.toLowerCase().includes(q) || (u.country ?? "").toLowerCase().includes(q)));
  }, [users, filter, query]);

  async function change(u: AdminUser, patch: { status?: string; role?: string; images?: number }, done: string) {
    setBusy(u.id);
    try {
      const r = await adminSetUser(u.id, patch);
      setUsers((all) => all.map((x) => (x.id === u.id ? { ...x, status: r.status as AdminUser["status"], role: r.role as AdminUser["role"], images: r.images } : x)));
      onNotice(`${u.email}: ${done}`);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not save.", true);
    } finally {
      setBusy(null);
    }
  }

  async function free(u: AdminUser, deviceId: number, name: string) {
    if (!window.confirm(`Free this PC slot for ${u.email}?\n\n${name}\n\nThe user can then log in on another PC.`)) return;
    setBusy(u.id);
    try {
      await adminFreeDevice(deviceId);
      setUsers((all) => all.map((x) => (x.id === u.id ? { ...x, devices: x.devices.filter((d) => d.id !== deviceId) } : x)));
      onNotice(`${u.email}: PC slot freed`);
    } catch (e) {
      onNotice(e instanceof Error ? e.message : "Could not free the slot.", true);
    } finally {
      setBusy(null);
    }
  }

  const when = (iso: string) => {
    const d = new Date(iso);
    return Number.isNaN(d.getTime()) ? "" : d.toLocaleDateString(undefined, { day: "2-digit", month: "short", year: "numeric" });
  };

  return (
    <section className="p3-admin p3-glass">
      <header className="p3-admin-head">
        <h2><ShieldCheck size={22} />Admin: users</h2>
        <div className="p3-admin-tools">
          <label className="p3-admin-search">
            <Search size={16} />
            <input value={query} onChange={(e) => setQuery(e.target.value)} placeholder="Search email or country" />
          </label>
          <button type="button" className="p3-admin-refresh" onClick={() => void load()} disabled={loading} title="Reload from the server">
            <RefreshCw size={16} className={loading ? "spin" : ""} />Refresh
          </button>
        </div>
      </header>

      <div className="p3-admin-filters" role="tablist">
        {FILTERS.map((f) => (
          <button key={f.id} type="button" className={filter === f.id ? "on" : ""} onClick={() => setFilter(f.id)}>
            {f.label}
            {f.id === "pending" && pendingCount > 0 ? <b className="p3-admin-dot">{pendingCount}</b> : null}
          </button>
        ))}
      </div>

      {error ? <div className="p3-admin-err">{error}</div> : null}

      <div className="p3-admin-table">
        <div className="p3-admin-row hd">
          <span>Email</span><span>Country</span><span>Request</span><span>Role</span><span>Images</span><span>Status</span><span>PCs</span><span>Joined</span><span />
        </div>
        {shown.map((u) => {
          const me = u.email === status?.email;
          const off = busy === u.id || me;
          return (
            <div key={u.id} className={`p3-admin-row ${u.status}`}>
              <span className="em" title={u.email}>{u.email}{me ? <i> (you)</i> : null}</span>
              <span>{u.country || "-"}</span>
              <span className="rq" title={u.purpose ?? ""}>{u.purpose || "-"}</span>
              <span>
                <select value={u.role} disabled={off} onChange={(e) => void change(u, { role: e.target.value }, `role set to ${e.target.value}`)}>
                  <option value="individual">individual</option>
                  <option value="commercial">organisation</option>
                  <option value="admin">admin</option>
                </select>
              </span>
              <span>
                <ImagesCell value={u.images} disabled={off} onSave={(n) => void change(u, { images: n }, `photo limit set to ${n.toLocaleString()}`)} />
              </span>
              <span>
                <select className={`st ${u.status}`} value={u.status} disabled={off} onChange={(e) => void change(u, { status: e.target.value }, `status set to ${e.target.value}`)}>
                  <option value="pending">pending</option>
                  <option value="approved">approved</option>
                  <option value="revoked">revoked</option>
                </select>
              </span>
              <span className="pcs">
                {u.devices.length}/{MAX_PCS}
                {u.devices.map((d) => (
                  <button key={d.id} type="button" className="p3-admin-pc" disabled={busy === u.id}
                    title={`${d.device_name || "PC"} (last seen ${when(d.last_seen)}). Click to free this slot.`}
                    onClick={() => void free(u, d.id, d.device_name || "PC")}>
                    <Trash2 size={13} />{(d.device_name || "PC").slice(0, 14)}
                  </button>
                ))}
              </span>
              <span>{when(u.created_at)}</span>
              <span className="act">
                {u.status === "pending" && !me ? (
                  <>
                    <button type="button" className="ok" disabled={off} onClick={() => void change(u, { status: "approved" }, "approved")}><Check size={15} />Approve</button>
                    <button type="button" className="no" disabled={off} onClick={() => void change(u, { status: "revoked" }, "revoked")}><X size={15} />Revoke</button>
                  </>
                ) : null}
              </span>
            </div>
          );
        })}
        {!loading && !shown.length && !error ? (
          <div className="p3-admin-empty">{filter === "pending" ? "No users are waiting for approval." : "No users match."}</div>
        ) : null}
      </div>
      <p className="p3-admin-note">
        A user who asks for Organisation use already has the organisation role while pending: check it, then press Approve.
        Images = photos per dataset (default 300 Individual, 7,000 Organisation): type a number and press Enter to change it for one user. Each account may use {MAX_PCS} PCs; free a slot with the trash button.
      </p>
    </section>
  );
}
