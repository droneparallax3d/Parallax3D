// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import type { ReactNode } from "react";
import { Clock, Download, ShieldAlert, WifiOff } from "lucide-react";
import { COUNTRIES } from "./countries";
import { acceptTerms, cancelOAuth, notifyAuthChanged, passwordAuth, signOut, signupFinish, signupSendCode, signupVerifyCode, startOAuth, submitPurpose } from "./api";
import type { AuthStatus, UseType } from "./api";
import { useAuthStatus } from "./useAuthStatus";
import LegalViewer from "./legal/LegalViewer";
import type { LegalTab } from "./legal/LegalViewer";
import { TERMS_VERSION } from "./legal/terms";
import { PRIVACY_VERSION } from "./legal/privacy";

const PROVIDER_LABEL: Record<string, string> = { github: "GitHub", google: "Google", azure: "Microsoft" };

// The photo numbers match INDIVIDUAL_IMAGE_LIMIT / COMMERCIAL_IMAGE_LIMIT in backend/licensing/account_limits.py.
// If those limits change, change the text here too.
const USE_OPTIONS: { key: UseType; title: string; hint: string; perks: string[] }[] = [
  {
    key: "individual",
    title: "Individual use",
    hint: "Personal, learning or small projects",
    perks: ["Up to 300 photos per project", "Free to use"],
  },
  {
    key: "commercial",
    title: "Organisation use",
    hint: "Company, institute or client work",
    perks: ["Up to 7,000 photos per project", "For organisations and client work"],
  },
];
const USE_LABEL: Record<UseType, string> = { individual: "Individual use", commercial: "Organisation use" };
const RELEASES_URL = "https://github.com/droneparallax3d/Parallax3D/releases/latest";

const TITLES: Record<string, string> = {
  pending: "Waiting for approval",
  revoked: "Access removed",
  device_limit: "PC limit reached",
  offline_expired: "Internet needed",
  update_required: "Update needed",
  error: "Account check failed",
};

/** Full-screen sign-in / approval screen. Shows nothing once the account is approved. */
export default function AuthGate() {
  const { status, setStatus, reload } = useAuthStatus();
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [email, setEmail] = useState("");
  const [password, setPassword] = useState("");
  const [mode, setMode] = useState<"signin" | "create">("signin");
  const [use, setUse] = useState<UseType | null>(null);
  const [note, setNote] = useState("");
  const [country, setCountry] = useState("");
  // new account by email code: "email" -> "code"; afterwards the backend state becomes "setup"
  const [step, setStep] = useState<"email" | "code">("email");
  const [code, setCode] = useState("");
  const [wait, setWait] = useState(0);
  const [password2, setPassword2] = useState("");
  const [fullName, setFullName] = useState("");
  const [organization, setOrganization] = useState("");
  const [phone, setPhone] = useState("");
  const [agree, setAgree] = useState(false);
  const [legalTab, setLegalTab] = useState<LegalTab | null>(null);
  const [signInUrl, setSignInUrl] = useState<string | null>(null);
  const [copied, setCopied] = useState(false);

  // Once the account is past sign-up (setup finished, pending, approved ...), forget the sign-up steps,
  // so a later sign-out shows the normal Sign in screen and not the old "enter code" step.
  const gateState = status?.state;
  useEffect(() => {
    if (gateState && gateState !== "signed_out" && gateState !== "setup") {
      setMode("signin");
      setStep("email");
      setCode("");
      setPassword("");
      setPassword2("");
      setAgree(false);
      setWait(0);
    }
  }, [gateState]);

  // "send a new code" countdown
  useEffect(() => {
    if (wait <= 0) return;
    const id = window.setTimeout(() => setWait((n) => n - 1), 1000);
    return () => window.clearTimeout(id);
  }, [wait]);

  async function sendCode() {
    setBusy(true);
    setError(null);
    try {
      const r = await signupSendCode(email);
      setStep("code");
      setCode("");
      setWait(r.resend_after);
    } catch (err) {
      setError(err instanceof Error ? err.message : "Something went wrong. Please try again.");
    } finally {
      setBusy(false);
    }
  }

  async function run(task: () => Promise<AuthStatus | null | void>) {
    setBusy(true);
    setError(null);
    try {
      const next = await task();
      if (next) setStatus(next);
      notifyAuthChanged();
    } catch (err) {
      setError(err instanceof Error ? err.message : "Something went wrong. Please try again.");
    } finally {
      setBusy(false);
    }
  }

  if (!status) {
    return (
      <div className="p3-auth" role="status">
        <div className="p3-auth-card p3-glass">
          <Brand />
          <div className="p3-auth-wait"><span className="p3-auth-spin" /><span>Starting Parallax3D…</span></div>
        </div>
      </div>
    );
  }
  if (status.state === "approved") return null;

  const shownError = error || (status.state === "signed_out" ? status.login.error : null);
  let body: ReactNode;

  if (status.state === "signed_out") {
    const hasMethod = status.providers.length > 0 || status.email_login;
    const creating = mode === "create" && status.email_login;
    body = (
      <>
        <h2>{creating ? "Create account" : "Sign in"}</h2>
        <p className="p3-auth-sub">
          {creating
            ? step === "email"
              ? "Type your email. We send a 6-digit code to it, to make sure the address is yours. The Parallax3D team approves every new account before its first use, usually within 24 hours."
              : `We sent a code to ${email.trim().toLowerCase()}. Type it below. Check your spam folder if it does not arrive.`
            : "Use your account to open Parallax3D. A new account is approved by the Parallax3D team before its first use, usually within 24 hours."}
        </p>
        {status.login.in_progress ? (
          <>
            <div className="p3-auth-wait">
              <span className="p3-auth-spin" />
              <span>
                <b>Waiting for your browser…</b>
                <br />
                Finish signing in there, then come back to this window.
              </span>
            </div>
            <div className="p3-auth-links">
              {signInUrl ? (
                <button
                  type="button"
                  className="p3-auth-link"
                  onClick={() => {
                    void navigator.clipboard?.writeText(signInUrl).then(() => setCopied(true)).catch(() => undefined);
                  }}
                >
                  {copied ? "Link copied" : "Copy sign-in link"}
                </button>
              ) : <span />}
              <button type="button" className="p3-auth-link" onClick={() => void run(() => cancelOAuth())}>Cancel</button>
            </div>
          </>
        ) : (
          <>
            {status.providers.length > 0 ? (
              <div className="p3-auth-stack">
                {status.providers.map((provider) => (
                  <button
                    key={provider}
                    type="button"
                    className="p3-auth-btn alt"
                    disabled={busy}
                    onClick={() =>
                      void run(async () => {
                        setCopied(false);
                        const started = await startOAuth(provider);
                        setSignInUrl(started.url);
                        return reload();
                      })
                    }
                  >
                    Continue with {PROVIDER_LABEL[provider] ?? provider}
                  </button>
                ))}
              </div>
            ) : null}
            {status.providers.length > 0 && status.email_login ? <div className="p3-auth-or">or use email</div> : null}
            {status.email_login && creating && step === "email" ? (
              <form
                className="p3-auth-stack"
                onSubmit={(event) => {
                  event.preventDefault();
                  void sendCode();
                }}
              >
                <input className="p3-auth-field" type="email" placeholder="Email" autoComplete="username" value={email} onChange={(e) => setEmail(e.target.value)} />
                <button type="submit" className="p3-auth-btn" disabled={busy || !email.includes("@")}>Send code</button>
                <div className="p3-auth-links">
                  <span>Already have an account?</span>
                  <button type="button" className="p3-auth-link" disabled={busy} onClick={() => { setMode("signin"); setError(null); }}>
                    Sign in
                  </button>
                </div>
              </form>
            ) : null}
            {status.email_login && creating && step === "code" ? (
              <form
                className="p3-auth-stack"
                onSubmit={(event) => {
                  event.preventDefault();
                  void run(() => signupVerifyCode(email, code));
                }}
              >
                <input
                  className="p3-auth-field p3-auth-code"
                  inputMode="numeric"
                  autoComplete="one-time-code"
                  maxLength={10}
                  placeholder="6-digit code"
                  value={code}
                  onChange={(e) => setCode(e.target.value.replace(/[^0-9 ]/g, ""))}
                  autoFocus
                />
                <button type="submit" className="p3-auth-btn" disabled={busy || code.replace(/\s/g, "").length < 6}>Check code</button>
                <div className="p3-auth-links">
                  <button type="button" className="p3-auth-link" disabled={busy || wait > 0} onClick={() => void sendCode()}>
                    {wait > 0 ? `Send a new code in ${wait}s` : "Send a new code"}
                  </button>
                  <button type="button" className="p3-auth-link" disabled={busy} onClick={() => { setStep("email"); setCode(""); setError(null); }}>
                    Use a different email
                  </button>
                </div>
              </form>
            ) : null}
            {status.email_login && !creating ? (
              <form
                className="p3-auth-stack"
                onSubmit={(event) => {
                  event.preventDefault();
                  void run(() => passwordAuth(email, password, false));
                }}
              >
                <input className="p3-auth-field" type="email" placeholder="Email" autoComplete="username" value={email} onChange={(e) => setEmail(e.target.value)} />
                <input className="p3-auth-field" type="password" placeholder="Password (at least 6 characters)" autoComplete="current-password" value={password} onChange={(e) => setPassword(e.target.value)} />
                <button type="submit" className="p3-auth-btn" disabled={busy || !email || !password}>Sign in</button>
                <div className="p3-auth-links">
                  <span>New here?</span>
                  <button type="button" className="p3-auth-link" disabled={busy} onClick={() => { setMode("create"); setStep("email"); setError(null); }}>
                    Create account
                  </button>
                </div>
              </form>
            ) : null}
            {!hasMethod ? <p className="p3-auth-err">No sign-in method is switched on yet. Please contact support.</p> : null}
          </>
        )}
      </>
    );
  } else if (status.state === "setup") {
    const commercial = use === "commercial";
    const mismatch = password2.length > 0 && password !== password2;
    const ready = !!use && !!country && fullName.trim().length >= 2 && password.length >= 6 && password === password2 && agree && (!commercial || organization.trim().length >= 2);
    body = (
      <>
        <h2>Almost done</h2>
        <p className="p3-auth-sub">Your email is confirmed. Create a password and tell us about yourself. The Parallax3D team approves every new account before its first use, usually within 24 hours.</p>
        <form
          className="p3-auth-stack"
          onSubmit={(event) => {
            event.preventDefault();
            if (!ready || !use) return;
            void run(() => signupFinish({ password, full_name: fullName, country, use, organization, phone, note, accept_terms: agree, terms_version: TERMS_VERSION, privacy_version: PRIVACY_VERSION }));
          }}
        >
          <input className="p3-auth-field" type="password" placeholder="Create a password (at least 6 characters)" autoComplete="new-password" value={password} onChange={(e) => setPassword(e.target.value)} />
          <input className="p3-auth-field" type="password" placeholder="Type the password again" autoComplete="new-password" value={password2} onChange={(e) => setPassword2(e.target.value)} />
          {mismatch ? <p className="p3-auth-err">The two passwords are not the same.</p> : null}
          <input className="p3-auth-field" type="text" placeholder="Full name" autoComplete="name" maxLength={120} value={fullName} onChange={(e) => setFullName(e.target.value)} />
          <CountrySelect value={country} onChange={setCountry} />
          <input className="p3-auth-field" type="tel" placeholder="Phone number (optional)" autoComplete="tel" maxLength={40} value={phone} onChange={(e) => setPhone(e.target.value)} />
          <UseChoice value={use} onChange={setUse} />
          {commercial ? (
            <input className="p3-auth-field" type="text" placeholder="Organisation or company name" autoComplete="organization" maxLength={160} value={organization} onChange={(e) => setOrganization(e.target.value)} />
          ) : null}
          <textarea className="p3-auth-field p3-auth-note" maxLength={400} placeholder="Tell us a little about your work (optional)" value={note} onChange={(e) => setNote(e.target.value)} />
          <label className="p3-auth-agree">
            <input type="checkbox" checked={agree} onChange={(e) => setAgree(e.target.checked)} />
            <span>
              I have read and agree to the Parallax3D{" "}
              <button type="button" className="p3-auth-link" onClick={() => setLegalTab("terms")}>Terms and Conditions</button>{" "}
              and{" "}
              <button type="button" className="p3-auth-link" onClick={() => setLegalTab("privacy")}>Privacy Policy</button>.
            </span>
          </label>
          <button type="submit" className="p3-auth-btn" disabled={busy || !ready}>Finish</button>
        </form>
        <AccountInfo status={status} onSignOut={() => { setStep("email"); setCode(""); void run(() => signOut()); }} />
      </>
    );
  } else if (status.state === "terms_required") {
    body = (
      <>
        <h2>Updated Terms</h2>
        <p className="p3-auth-sub">{status.message} Version {TERMS_VERSION} of the Terms and Conditions explains the open-source licence of Parallax3D and the Organisation use type.</p>
        <div className="p3-auth-stack">
          <label className="p3-auth-agree">
            <input type="checkbox" checked={agree} onChange={(e) => setAgree(e.target.checked)} />
            <span>
              I have read and agree to the Parallax3D{" "}
              <button type="button" className="p3-auth-link" onClick={() => setLegalTab("terms")}>Terms and Conditions</button>{" "}
              and{" "}
              <button type="button" className="p3-auth-link" onClick={() => setLegalTab("privacy")}>Privacy Policy</button>.
            </span>
          </label>
          <button type="button" className="p3-auth-btn" disabled={busy || !agree} onClick={() => void run(() => acceptTerms())}>
            Accept and continue
          </button>
        </div>
        <AccountInfo status={status} onSignOut={() => void run(() => signOut())} />
      </>
    );
  } else if (status.state === "update_required") {
    body = (
      <>
        <div className="p3-auth-icon"><Download size={22} /></div>
        <h2>{TITLES.update_required}</h2>
        <p className="p3-auth-sub">{status.message}</p>
        <div className="p3-auth-stack">
          <a className="p3-auth-btn" href={RELEASES_URL} target="_blank" rel="noreferrer">Download the latest version</a>
          <button type="button" className="p3-auth-btn alt" disabled={busy} onClick={() => void run(() => reload(true))}>Check again</button>
        </div>
        <AccountInfo status={status} onSignOut={() => void run(() => signOut())} />
      </>
    );
  } else if (status.state === "needs_purpose") {
    body = (
      <>
        <h2>One last step</h2>
        <p className="p3-auth-sub">Choose how you will use Parallax3D. This helps us approve your account. Approval usually takes up to 24 hours.</p>
        <div className="p3-auth-stack">
          <UseChoice value={use} onChange={setUse} />
          <CountrySelect value={country} onChange={setCountry} />
          <textarea
            className="p3-auth-field p3-auth-note"
            maxLength={400}
            placeholder="Tell us a little about your work (optional)"
            value={note}
            onChange={(e) => setNote(e.target.value)}
          />
          <button type="button" className="p3-auth-btn" disabled={busy || !use || !country} onClick={() => void run(() => submitPurpose(note, use, country))}>
            Continue
          </button>
        </div>
        <AccountInfo status={status} onSignOut={() => void run(() => signOut())} />
      </>
    );
  } else {
    const Icon = status.state === "pending" ? Clock : status.state === "offline_expired" ? WifiOff : ShieldAlert;
    const bad = status.state !== "pending" && status.state !== "offline_expired";
    body = (
      <>
        <div className={`p3-auth-icon${bad ? " bad" : ""}`}><Icon size={22} /></div>
        <h2>{TITLES[status.state] ?? "Account"}</h2>
        <p className="p3-auth-sub">{status.message}</p>
        <div className="p3-auth-stack">
          <button type="button" className="p3-auth-btn" disabled={busy} onClick={() => void run(() => reload(true))}>
            {status.state === "offline_expired" ? "Try again" : "Check again"}
          </button>
        </div>
        <AccountInfo status={status} onSignOut={() => void run(() => signOut())} showPc />
      </>
    );
  }

  return (
    <div className="p3-auth" role="dialog" aria-modal="true">
      <div className="p3-auth-card p3-glass">
        <Brand />
        {body}
        {shownError ? <p className="p3-auth-err">{shownError}</p> : null}
      </div>
      {legalTab ? <LegalViewer tab={legalTab} onClose={() => setLegalTab(null)} /> : null}
    </div>
  );
}

function Brand() {
  return (
    <div className="p3-auth-brand"><img src="/logo.png" alt="" draggable={false} />Parallax3D</div>
  );
}

function CountrySelect({ value, onChange }: { value: string; onChange: (next: string) => void }) {
  return (
    <select className="p3-auth-field" aria-label="Country" value={value} onChange={(e) => onChange(e.target.value)}>
      <option value="" disabled>Choose your country</option>
      {COUNTRIES.map((name) => (
        <option key={name} value={name}>{name}</option>
      ))}
    </select>
  );
}

function UseChoice({ value, onChange }: { value: UseType | null; onChange: (next: UseType) => void }) {
  return (
    <div className="p3-auth-choice" role="radiogroup" aria-label="How will you use Parallax3D?">
      {USE_OPTIONS.map((option) => (
        <button
          key={option.key}
          type="button"
          role="radio"
          aria-checked={value === option.key}
          className={`p3-auth-choice-btn${value === option.key ? " on" : ""}`}
          onClick={() => onChange(option.key)}
        >
          <b>{option.title}</b>
          <span>{option.hint}</span>
          {option.perks.map((perk) => (
            <span key={perk} className="p3-auth-perk">{perk}</span>
          ))}
        </button>
      ))}
    </div>
  );
}

function AccountInfo({ status, onSignOut, showPc }: { status: AuthStatus; onSignOut: () => void; showPc?: boolean }) {
  return (
    <>
      <div className="p3-auth-info">
        Signed in as <b>{status.email ?? "unknown"}</b>
        {status.requested_use ? (
          <>
            <br />
            You asked for: <b>{USE_LABEL[status.requested_use]}</b>
          </>
        ) : null}
        {showPc ? (
          <>
            <br />
            PC ID: <b>{status.machine_id}</b> · {status.device_name}
            <br />
            If support asks, share this PC ID with them.
          </>
        ) : null}
      </div>
      <div className="p3-auth-links">
        <span />
        <button type="button" className="p3-auth-link" onClick={onSignOut}>Sign out</button>
      </div>
    </>
  );
}
