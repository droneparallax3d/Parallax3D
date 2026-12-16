// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import App from "./App";
import "./fonts.css";

/**
 * Block the WebView's own page zoom.
 *
 * Parallax3D is a fixed desktop shell (sidebar + content + right panel sized to
 * the window), so browser page zoom has nothing useful to do here -- it just
 * scales the whole layout past the window edges, which looks like the app got
 * "cut off": the sidebar and header slide out of view and the content can no
 * longer be reached.
 *
 * It fires by accident constantly, because Ctrl+wheel and a trackpad pinch are
 * exactly the gestures people use to zoom a 3D scene. The 3D viewers handle a
 * PLAIN wheel themselves, so only the zoom-modifier versions are swallowed
 * here; Ctrl+0 is deliberately left alone so anyone already zoomed can reset.
 */
function blockPageZoom() {
  window.addEventListener(
    "wheel",
    (event) => {
      if (event.ctrlKey || event.metaKey) event.preventDefault();
    },
    { passive: false },
  );

  window.addEventListener("keydown", (event) => {
    if (!event.ctrlKey && !event.metaKey) return;
    // Ctrl/Cmd + "+" / "-" (including the numpad and the unshifted "=" / "_").
    if (["+", "-", "=", "_", "Add", "Subtract"].includes(event.key)) {
      event.preventDefault();
    }
  });

  // Trackpad pinch on WebKit-family engines arrives as gesture events rather
  // than ctrl+wheel.
  (["gesturestart", "gesturechange", "gestureend"] as const).forEach((type) => {
    document.addEventListener(type, (event) => event.preventDefault(), { passive: false });
  });
}

blockPageZoom();

createRoot(document.getElementById("root")!).render(
  <StrictMode>
    <App />
  </StrictMode>,
);
