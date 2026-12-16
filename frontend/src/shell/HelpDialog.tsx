// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useState } from "react";
import { Copy, Check, X } from "lucide-react";
import { HelpIco } from "../shared/icons";
import helpGif from "../../images/Help.gif";

export const SUPPORT_EMAIL = "droneparallax3d@gmail.com";

/** Footer "Help" pop-up: tells the user where to write and when to expect a reply. */
export default function HelpDialog({ onClose }: { onClose: () => void }) {
  const [copied, setCopied] = useState(false);
  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.key === "Escape") onClose();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);

  async function copyEmail() {
    try {
      await navigator.clipboard.writeText(SUPPORT_EMAIL);
      setCopied(true);
      window.setTimeout(() => setCopied(false), 1800);
    } catch {
      setCopied(false);
    }
  }

  return (
    <div className="p3-legal-back" role="dialog" aria-modal="true" aria-label="Help" onClick={onClose}>
      <div className="p3-legal p3-help p3-glass" onClick={(event) => event.stopPropagation()}>
        <div className="p3-legal-head">
          <div className="p3-help-title"><HelpIco size={18} />Help</div>
          <button type="button" className="p3-legal-x" aria-label="Close" onClick={onClose}><X size={18} /></button>
        </div>
        <div className="p3-legal-body">
          <p>Have a problem or a question? Please send us an email and describe what went wrong. We will look at your problem and reply within 24 hours.</p>
          <div className="p3-help-mail">
            <img src={helpGif} width={30} height={30} alt="" draggable={false} style={{ flex: "none" }} />
            <span>Contact:</span>
            <strong>{SUPPORT_EMAIL}</strong>
            <button type="button" onClick={copyEmail} title="Copy the email address">
              {copied ? <Check size={15} /> : <Copy size={15} />}{copied ? "Copied" : "Copy"}
            </button>
          </div>
          <p className="p3-legal-meta">Tip: write your account email, the app version and what you were doing, and attach a screenshot if you can.</p>
        </div>
      </div>
    </div>
  );
}
