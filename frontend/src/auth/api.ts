// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
/** Auth domain — sign-in, account approval status. */

import { readError } from "../shared/api/client";
import type { AuthStatus } from "../shared/types";

export type { AuthStatus, AuthState } from "../shared/types";

/** What a new user asks for when creating an account. The admin makes the final choice. */
export type UseType = "individual" | "commercial";

async function call<T>(path: string, method: "GET" | "POST", body?: unknown): Promise<T> {
  const res = await fetch(path, {
    method,
    headers: body === undefined ? undefined : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  if (!res.ok) throw new Error(await readError(res));
  return res.json() as Promise<T>;
}

export const getAuthStatus = () => call<AuthStatus>("/api/auth/status", "GET");
export const refreshAuth = () => call<AuthStatus>("/api/auth/refresh", "POST");
export const startOAuth = (provider: string) =>
  call<{ ok: boolean; url: string; opened: boolean }>("/api/auth/oauth/start", "POST", { provider });
export const cancelOAuth = () => call<AuthStatus>("/api/auth/oauth/cancel", "POST");
export const passwordAuth = (email: string, password: string, create: boolean, use?: UseType | null, note?: string, country?: string) =>
  call<AuthStatus>("/api/auth/password", "POST", { email, password, create, use: use ?? null, note: note ?? null, country: country ?? null });
export const submitPurpose = (note: string, use?: UseType | null, country?: string) =>
  call<AuthStatus>("/api/auth/purpose", "POST", { purpose: note, use: use ?? null, country: country ?? null });
/** New account: 1) email gets a code, 2) the code proves the email, 3) password + details. */
export const signupSendCode = (email: string) =>
  call<{ ok: boolean; email: string; resend_after: number }>("/api/auth/signup/send-code", "POST", { email });
export const signupVerifyCode = (email: string, code: string) =>
  call<AuthStatus>("/api/auth/signup/verify-code", "POST", { email, code });
export const signupFinish = (d: {
  password: string; full_name: string; country: string; use: UseType; organization?: string; phone?: string; note?: string;
  accept_terms: boolean; terms_version: string; privacy_version: string;
}) => call<AuthStatus>("/api/auth/signup/finish", "POST", d);
export const signOut = () => call<AuthStatus>("/api/auth/signout", "POST");
/** Accept the Terms and Privacy Policy shipped with this app (after they changed). */
export const acceptTerms = () => call<AuthStatus>("/api/auth/accept-terms", "POST");

/** One user as the Admin tab sees them. */
export type AdminDevice = { id: number; device_name: string | null; last_seen: string };
export type AdminUser = {
  id: string;
  email: string;
  purpose: string | null;
  country: string | null;
  role: "individual" | "commercial" | "admin";
  status: "pending" | "approved" | "revoked";
  images: number;
  created_at: string;
  devices: AdminDevice[];
};
export type AdminList = { pending: number; users: AdminUser[] };

export const getAdminUsers = () => call<AdminList>("/api/auth/admin/users", "GET");
export const adminSetUser = (userId: string, patch: { status?: string; role?: string; images?: number }) =>
  call<{ id: string; email: string; status: string; role: string; images: number }>("/api/auth/admin/set", "POST", {
    user_id: userId, status: patch.status ?? null, role: patch.role ?? null, images: patch.images ?? null,
  });
export const adminFreeDevice = (deviceId: number) =>
  call<{ ok: boolean }>("/api/auth/admin/free-device", "POST", { device_id: deviceId });

/** Tell every auth component to re-read the status right now. */
export const AUTH_CHANGED_EVENT = "p3-auth-changed";
export function notifyAuthChanged() {
  window.dispatchEvent(new CustomEvent(AUTH_CHANGED_EVENT));
}
