// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { Moon, Sun } from "lucide-react";

export type Theme = "light" | "dark";

/** Sun / moon switch for the whole app. The app itself applies the theme (see AppShell). */
export default function ThemeToggle({ theme, onChange }: { theme: Theme; onChange: (t: Theme) => void }) {
  return (
    <div className={`p3-theme ${theme}`} role="group" aria-label="Colour theme">
      <i className="knob" aria-hidden />
      <button type="button" className={theme === "light" ? "on" : ""} aria-pressed={theme === "light"} title="Light mode" aria-label="Light mode" onClick={() => onChange("light")}>
        <Sun size={18} />
      </button>
      <button type="button" className={theme === "dark" ? "on" : ""} aria-pressed={theme === "dark"} title="Night mode" aria-label="Night mode" onClick={() => onChange("dark")}>
        <Moon size={18} />
      </button>
    </div>
  );
}
