// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import { X } from "lucide-react";
import { TERMS } from "./terms";
import { PRIVACY } from "./privacy";
import type { LegalDoc } from "./types";

export type LegalTab = "terms" | "privacy";

/** Pop-up that shows the Terms and Conditions or the Privacy Policy inside the app. */
export default function LegalViewer({ tab, onClose }: { tab: LegalTab; onClose: () => void }) {
  const [current, setCurrent] = useState<LegalTab>(tab);
  useEffect(() => setCurrent(tab), [tab]);
  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.key === "Escape") onClose();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);

  const doc: LegalDoc = current === "terms" ? TERMS : PRIVACY;
  return (
    <div className="p3-legal-back" role="dialog" aria-modal="true" aria-label={doc.title} onClick={onClose}>
      <div className="p3-legal p3-glass" onClick={(event) => event.stopPropagation()}>
        <div className="p3-legal-head">
          <div className="p3-legal-tabs" role="tablist">
            <button type="button" role="tab" aria-selected={current === "terms"} className={current === "terms" ? "on" : ""} onClick={() => setCurrent("terms")}>
              Terms and Conditions
            </button>
            <button type="button" role="tab" aria-selected={current === "privacy"} className={current === "privacy" ? "on" : ""} onClick={() => setCurrent("privacy")}>
              Privacy Policy
            </button>
          </div>
          <button type="button" className="p3-legal-x" aria-label="Close" onClick={onClose}><X size={18} /></button>
        </div>
        <div className="p3-legal-body">
          <h2>Parallax3D {doc.title}</h2>
          <div className="p3-legal-meta">Version {doc.version} · {doc.updated} · {doc.contact}</div>
          {doc.intro?.map((text) => <p key={text}>{text}</p>)}
          {doc.sections.map((section) => (
            <section key={section.heading}>
              <h3>{section.heading}</h3>
              {section.paragraphs?.map((text) => <p key={text}>{text}</p>)}
              {section.bullets ? <ul>{section.bullets.map((text) => <li key={text}>{text}</li>)}</ul> : null}
            </section>
          ))}
        </div>
      </div>
    </div>
  );
}
