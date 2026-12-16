# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Convert to RINEX, the way standard GNSS software's "Convert to RINEX" mode does it.

A raw GNSS log (u-blox UBX, RTCM3 stream) becomes a RINEX observation file and
a RINEX navigation file, in the RINEX version chosen. Separate from
``ubx_to_rinex`` (used by drone processing), which is left as it is.
"""

from __future__ import annotations

import os
import subprocess
from typing import Dict, List, Optional

from gnss.rtklib import ensure_rtklib

RINEX_VERSIONS = ("2.11", "3.02", "3.03", "3.04")
_FORMATS = {".ubx": "ubx", ".rtcm3": "rtcm3", ".rtcm": "rtcm3", ".rtc": "rtcm3"}


def convert_to_rinex(
    log_path: str,
    output_dir: Optional[str] = None,
    version: str = "3.04",
    create_obs: bool = True,
    create_nav: bool = True,
    output_name: Optional[str] = None,
    timeout_sec: int = 900,
) -> Dict:
    log_path = os.path.abspath(log_path or "")
    if not os.path.isfile(log_path):
        raise FileNotFoundError(f"Log file not found: {log_path}")
    if version not in RINEX_VERSIONS:
        raise ValueError("RINEX version must be one of: " + ", ".join(RINEX_VERSIONS))
    if not (create_obs or create_nav):
        raise ValueError("Tick Create observation file and/or Create navigation file.")
    fmt = _FORMATS.get(os.path.splitext(log_path)[1].lower())
    if fmt is None:
        raise ValueError("Unsupported log type. Use a u-blox .ubx log or an RTCM3 stream (.rtcm3).")

    stem = (output_name or "").strip() or os.path.splitext(os.path.basename(log_path))[0]
    stem = "".join("_" if ch in '<>:"/\\|?*' else ch for ch in stem).strip(" .") or "rinex"
    output_dir = os.path.abspath(output_dir) if output_dir else os.path.join(os.path.dirname(log_path), f"rinex_{stem}")
    os.makedirs(output_dir, exist_ok=True)

    obs_out = os.path.join(output_dir, f"{stem}.obs")
    nav_out = os.path.join(output_dir, f"{stem}.nav")
    old_nav = [nav_out] + [os.path.join(output_dir, f"{stem}.{x}nav") for x in ("g", "l", "h", "q", "c", "i")]  # g = GLONASS (RINEX 2)
    for path in [obs_out] + old_nav:
        if os.path.isfile(path):
            os.remove(path)  # never leave a previous version's file standing in for this one

    convbin, solver = ensure_rtklib(download=True)
    cmd = [convbin, "-r", fmt, "-v", version, "-o", obs_out, "-n", nav_out, "-os", "-od", "-oi"]
    if version.startswith("2"):
        # RINEX 2 keeps GLONASS ephemerides in a file of their own (.gnav).
        cmd += ["-g", os.path.join(output_dir, f"{stem}.gnav")]
    cmd.append(log_path)
    proc = subprocess.run(cmd, cwd=output_dir, capture_output=True, text=True, timeout=timeout_sec, errors="replace")
    log = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()

    if not (os.path.isfile(obs_out) and os.path.getsize(obs_out) > 64):
        raise RuntimeError("Conversion produced no observation file.\n" + log[-1500:])

    nav_files: List[str] = [p for p in old_nav if os.path.isfile(p) and os.path.getsize(p) > 0]
    if not create_obs:
        os.remove(obs_out)
    if not create_nav:
        for path in nav_files:
            os.remove(path)
        nav_files = []
    elif not nav_files:
        raise RuntimeError("Conversion produced no navigation data. The log has no ephemeris.\n" + log[-800:])

    return {
        "ok": True,
        "log_path": log_path,
        "output_dir": output_dir,
        "version": version,
        "obs_file": obs_out if create_obs else None,
        "nav_files": nav_files,
        "nav_file": nav_files[0] if nav_files else None,
        "solver": solver,
        "log": log[-2000:],
        "exit_code": proc.returncode,
    }
