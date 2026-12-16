# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Tiny web server on 127.0.0.1 that catches the browser's return after sign-in."""

from __future__ import annotations

import html
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Dict, Optional
from urllib.parse import parse_qs, urlparse

from auth_gate import config

_PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Parallax3D</title>
<style>body{{font-family:Segoe UI,Arial,sans-serif;background:#f5f7fb;color:#1d1d1f;display:flex;
align-items:center;justify-content:center;height:100vh;margin:0}}
.c{{background:#fff;border:1px solid #e6e9ef;border-radius:14px;padding:32px 40px;max-width:420px;
text-align:center}}h1{{font-size:20px;margin:0 0 8px}}p{{color:#5b6675;margin:0;line-height:1.5}}</style>
</head><body><div class="c"><h1>{title}</h1><p>{text}</p></div></body></html>"""


class CallbackServer:
    def __init__(self) -> None:
        self._event = threading.Event()
        self._result: Dict[str, str] = {}
        self.cancelled = False
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):  # noqa: N802
                parsed = urlparse(self.path)
                if parsed.path != "/callback":
                    self.send_response(404)
                    self.end_headers()
                    return
                q = {k: v[0] for k, v in parse_qs(parsed.query).items()}
                if "code" in q or "error" in q or "error_description" in q:
                    outer._result = q
                    ok = "code" in q and "error" not in q
                    title = "You are signed in" if ok else "Sign-in did not finish"
                    text = ("You can close this tab and go back to Parallax3D." if ok
                            else html.escape(q.get("error_description") or q.get("error") or "Please try again."))
                    body = _PAGE.format(title=title, text=text).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    outer._event.set()
                else:
                    self.send_response(400)
                    self.end_headers()

            def log_message(self, *args):  # keep the console quiet
                return

        self._httpd: Optional[ThreadingHTTPServer] = None
        self.port = 0
        last_error: Optional[OSError] = None
        for port in config.LOOPBACK_PORTS:
            try:
                self._httpd = ThreadingHTTPServer((config.LOOPBACK_HOST, port), Handler)
                self.port = port
                break
            except OSError as exc:
                last_error = exc
        if self._httpd is None:
            raise OSError("No free sign-in port (tried %s): %s" % (list(config.LOOPBACK_PORTS), last_error))
        self.redirect_uri = "http://%s:%d/callback" % (config.LOOPBACK_HOST, self.port)
        self._thread = threading.Thread(target=lambda: self._httpd.serve_forever(poll_interval=0.05), daemon=True)
        self._thread.start()

    def wait(self, timeout: float) -> Optional[Dict[str, str]]:
        if self._event.wait(timeout) and not self.cancelled:
            return dict(self._result)
        return None

    def cancel(self) -> None:
        self.cancelled = True
        self._event.set()

    def close(self) -> None:
        if self._httpd is not None:
            try:
                self._httpd.shutdown()
                self._httpd.server_close()
            except Exception:
                pass
            self._httpd = None
