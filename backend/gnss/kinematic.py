# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Kinematic processing (moving rover + base), the way standard GNSS software's
"Kinematic" mode does it: rover RINEX + base RINEX + navigation -> ``.pos``
(full trajectory) and ``_events.pos`` (when the log has event marks).

The solve itself is the same PPK engine drone processing uses
(``gnss.drone_ppk.run_drone_ppk``, called, never changed). This module only
adds what the Kinematic panel asks for on top: the base mark + measured
antenna height, and the rover antenna height (the output is then the point
under the rover antenna instead of the antenna itself).
"""

from __future__ import annotations

import math
import os
import shutil
from typing import Dict, List, Optional

from gnss.drone_ppk import run_drone_ppk
from gnss.pos_format import read_layout, to_llh


def _shift_line(line: str, layout: Dict, rover_ant: float) -> str:
    """One .pos data row with the coordinates moved ``rover_ant`` metres down
    the local vertical (the column widths are kept)."""
    parts = line.split()
    if len(parts) < 5:
        return line
    try:
        v = [float(parts[2]), float(parts[3]), float(parts[4])]
    except ValueError:
        return line
    coords = layout["coords"]
    if coords == "llh":
        new = [v[0], v[1], v[2] - rover_ant]
    elif coords == "enu":
        new = [v[0], v[1], v[2] - rover_ant]
    else:  # xyz
        llh = to_llh(v[0], v[1], v[2], layout)
        if not llh:
            return line
        lat, lon = math.radians(llh[0]), math.radians(llh[1])
        up = (math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat))
        new = [v[i] - rover_ant * up[i] for i in range(3)]
    out = line
    pos = 0
    for i, token in enumerate(parts):
        start = out.index(token, pos)
        end = start + len(token)
        if 2 <= i <= 4:
            decimals = len(token.split(".")[1]) if "." in token else 0
            text = ("%.*f" % (decimals, new[i - 2]))
            width = len(token)
            # keep the column aligned: borrow leading spaces when the number grows
            lead = start
            while len(text) > width and lead > 0 and out[lead - 1] == " ":
                lead -= 1
                width += 1
            text = text.rjust(width)
            out = out[:lead] + text + out[end:]
            end = lead + len(text)
        pos = end
    return out


def _write_shifted(src: str, dst: str, rover_ant: float) -> None:
    layout = read_layout(src)
    with open(src, "r", encoding="utf-8", errors="ignore") as handle:
        lines = handle.read().splitlines()
    out: List[str] = []
    noted = False
    for line in lines:
        if line.startswith("%"):
            if not noted and line.lstrip("% ").lower().startswith(("gpst", "utc", "jst")):
                out.append("%% parallax3d: rover antenna height %.3f m removed -- positions are the point under the "
                           "rover antenna" % rover_ant)
                noted = True
            out.append(line)
        elif line.strip():
            out.append(_shift_line(line, layout, rover_ant))
    with open(dst, "w", encoding="utf-8") as handle:
        handle.write("\n".join(out) + "\n")


def run_kinematic(
    rover_obs: str,
    base_obs: Optional[str],
    nav_files: Optional[List[str]] = None,
    output_dir: Optional[str] = None,
    output_name: Optional[str] = None,
    base_lat: Optional[float] = None,
    base_lon: Optional[float] = None,
    base_alt: Optional[float] = None,
    base_antenna_height: Optional[float] = None,
    rover_antenna_height: Optional[float] = None,
    settings: Optional[Dict] = None,
) -> Dict:
    """``base_lat/lon/alt``: base mark (WGS84 ellipsoidal) + ``base_antenna_height``
    (blank coordinate = the base RINEX header position + its antenna height)."""
    navs = [p for p in (nav_files or []) if p and os.path.isfile(p)]
    rover_nav = navs[0] if navs else None
    base_nav = navs[1] if len(navs) > 1 else None
    antenna_alt = None
    if base_alt is not None:
        antenna_alt = float(base_alt) + float(base_antenna_height or 0.0)
    rover_ant = float(rover_antenna_height or 0.0)

    if output_dir:
        output_dir = os.path.abspath(output_dir)
    if rover_ant == 0.0:
        result = run_drone_ppk(rover_obs, base_obs, output_dir=output_dir, base_lat=base_lat, base_lon=base_lon,
                               base_alt=antenna_alt, rover_nav=rover_nav, base_nav=base_nav, settings=settings,
                               output_name=output_name)
        result["rover_antenna_height"] = 0.0
        return result

    # The solver's own files (and its cache) stay in a sub-folder; the files
    # handed over have the antenna height taken off, so re-running never
    # removes it twice.
    final_dir = output_dir or os.path.join(os.path.dirname(os.path.abspath(rover_obs)), "kinematic")
    os.makedirs(final_dir, exist_ok=True)
    raw_dir = os.path.join(final_dir, "_antenna_position")
    result = run_drone_ppk(rover_obs, base_obs, output_dir=raw_dir, base_lat=base_lat, base_lon=base_lon,
                           base_alt=antenna_alt, rover_nav=rover_nav, base_nav=base_nav, settings=settings,
                           output_name=output_name)
    for key in ("pos_file", "events_file"):
        src = result.get(key)
        if src and os.path.isfile(src):
            dst = os.path.join(final_dir, os.path.basename(src))
            _write_shifted(src, dst, rover_ant)
            result[key] = dst
    sidecar = os.path.splitext(result["pos_file"])[0]
    raw_sidecar = os.path.join(raw_dir, os.path.basename(sidecar) + ".ppk.json")
    if os.path.isfile(raw_sidecar):
        shutil.copyfile(raw_sidecar, sidecar + ".ppk.json")
    result["output_dir"] = final_dir
    result["rover_antenna_height"] = rover_ant
    return result
