# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""UBX → RINEX via RTKLIB convbin."""

from __future__ import annotations

import os
import subprocess
from typing import Dict, List, Optional

from gnss.discover import _is_nav, _is_obs
from gnss.rtklib import ensure_rtklib


def ubx_to_rinex(
    ubx_path: str,
    output_dir: Optional[str] = None,
    timeout_sec: int = 600,
) -> Dict:
    """
    Convert a u-blox UBX log to RINEX observation (.O) and navigation (.P/.N).
    Returns paths of produced files.
    """
    ubx_path = os.path.abspath(ubx_path)
    if not os.path.isfile(ubx_path):
        raise FileNotFoundError(f"UBX not found: {ubx_path}")

    stem = os.path.splitext(os.path.basename(ubx_path))[0]
    if output_dir is None:
        # standard: <ubx folder>/trajectory/rinex_<stem>/
        output_dir = os.path.join(os.path.dirname(ubx_path), "trajectory", f"rinex_{stem}")
    output_dir = os.path.abspath(output_dir)
    os.makedirs(output_dir, exist_ok=True)

    convbin, _ = ensure_rtklib(download=True)
    # Explicit outputs so we can find them reliably
    obs_out = os.path.join(output_dir, f"{stem}.obs")
    nav_out = os.path.join(output_dir, f"{stem}.nav")

    if os.path.isfile(obs_out) and os.path.getsize(obs_out) > 64:
        produced_nav = [nav_out] if os.path.isfile(nav_out) else []
        return {
            "ok": True,
            "cached": True,
            "ubx_path": ubx_path,
            "output_dir": output_dir,
            "obs_file": obs_out,
            "nav_file": nav_out if os.path.isfile(nav_out) else None,
            "obs_files": [obs_out],
            "nav_files": produced_nav,
            "log": f"Reused existing RINEX: {obs_out}",
            "exit_code": 0,
        }

    cmd = [
        convbin,
        "-r",
        "ubx",
        "-o",
        obs_out,
        "-n",
        nav_out,
        "-os",
        "-od",
        "-oi",
        ubx_path,
    ]
    proc = subprocess.run(
        cmd,
        cwd=output_dir,
        capture_output=True,
        text=True,
        timeout=timeout_sec,
        errors="replace",
    )
    log = (proc.stdout or "") + "\n" + (proc.stderr or "")

    # convbin may also emit YY-coded names depending on version — collect all OBS/NAV in dir
    produced_obs: List[str] = []
    produced_nav: List[str] = []
    for name in os.listdir(output_dir):
        fp = os.path.join(output_dir, name)
        if not os.path.isfile(fp):
            continue
        if _is_obs(name):
            produced_obs.append(fp)
        elif _is_nav(name):
            produced_nav.append(fp)

    if not produced_obs and not os.path.isfile(obs_out):
        raise RuntimeError(
            f"convbin did not produce an observation file.\n"
            f"Command: {' '.join(cmd)}\nExit {proc.returncode}\n{log[-2000:]}"
        )

    # Prefer this UBX's stem — never return another log's .obs from the same rinex/ folder
    if os.path.isfile(obs_out):
        obs_file = obs_out
    else:
        stem_obs = [p for p in produced_obs if stem.lower() in os.path.basename(p).lower()]
        obs_file = stem_obs[0] if stem_obs else produced_obs[0]

    if os.path.isfile(nav_out):
        nav_file = nav_out
    else:
        stem_nav = [p for p in produced_nav if stem.lower() in os.path.basename(p).lower()]
        nav_file = stem_nav[0] if stem_nav else (produced_nav[0] if produced_nav else None)

    return {
        "ok": True,
        "ubx_path": ubx_path,
        "output_dir": output_dir,
        "obs_file": obs_file,
        "nav_file": nav_file,
        "obs_files": produced_obs,
        "nav_files": produced_nav,
        "log": log[-4000:],
        "exit_code": proc.returncode,
    }
