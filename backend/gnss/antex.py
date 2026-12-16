# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Receiver antenna calibrations (IGS ANTEX) for PPK / static processing.

A GNSS solution is the position of the antenna's electrical phase centre, which
sits a few centimetres above its reference point (ARP) and differs per antenna
model and per frequency (e.g. Reach RS3 about 135 mm, Trimble Zephyr 3 about
112-124 mm). The IGS ANTEX file lists those offsets (PCO) and their elevation
dependence (PCV) for every calibrated antenna model. RTKLIB applies them when
it is given the file and each receiver's antenna type -- the type written in the
RINEX header ("ANT # / TYPE"). Without that, heights are biased by the
difference between the two antennas' phase centres (mm to cm).

This module only finds the newest ANTEX file shipped with Parallax3D and
answers "is this antenna model calibrated in it?" (matching like RTKLIB:
model + radome first, then the model alone). Drop a newer official IGS file
(igs20_WWWW.atx from https://files.igs.org/pub/station/general/) into
backend/gnss/antex/ to update it.
"""

from __future__ import annotations

import glob
import os
import re
import threading
from typing import Dict, List, Optional, Tuple

_HERE = os.path.dirname(os.path.abspath(__file__))
ANTEX_DIRS = [os.path.join(_HERE, "antex"), os.path.join(_HERE, "bin")]

_CACHE: Dict[Tuple[str, float], Dict[str, Dict]] = {}
_LOCK = threading.Lock()


def _week(path: str) -> int:
    m = re.search(r"_(\d{4})\.atx$", os.path.basename(path), flags=re.IGNORECASE)
    return int(m.group(1)) if m else -1


def find_antex() -> Optional[str]:
    """Newest ANTEX file: the highest GPS week in its name (igs20_2425.atx),
    then the newest file; IGS20 files before older frames."""
    found: List[str] = []
    for folder in ANTEX_DIRS:
        if os.path.isdir(folder):
            found += glob.glob(os.path.join(folder, "**", "*.atx"), recursive=True)
            found += glob.glob(os.path.join(folder, "**", "*.ATX"), recursive=True)
    found = sorted(set(p for p in found if os.path.isfile(p) and os.path.getsize(p) > 1000))
    if not found:
        return None

    def rank(path: str):
        name = os.path.basename(path).lower()
        frame = 2 if name.startswith("igs20") else 1 if name.startswith("igs14") else 0
        return (frame, _week(path), os.path.getmtime(path))

    return max(found, key=rank)


def _index(path: str) -> Dict[str, Dict]:
    """type (20 chars as in the file) -> {"pco_up_mm": {"G01": .., "G02": ..}}, receiver antennas only."""
    key = (path, os.path.getmtime(path))
    with _LOCK:
        if key in _CACHE:
            return _CACHE[key]
    entries: Dict[str, Dict] = {}
    current: Optional[str] = None
    freq: Optional[str] = None
    with open(path, "r", encoding="latin-1", errors="ignore") as handle:
        for line in handle:
            label = line[60:].strip()
            if label == "TYPE / SERIAL NO":
                serial = line[20:40].strip()
                # Satellite antennas carry a PRN ("G01") as serial; receiver antennas have none.
                current = None if re.match(r"^[GRECJIS]\d{2}$", serial) else line[:20].rstrip()
                if current is not None:
                    entries.setdefault(current, {"pco_up_mm": {}})
            elif current is None:
                continue
            elif label == "START OF FREQUENCY":
                freq = line[3:6].strip()
            elif label == "NORTH / EAST / UP" and freq:
                try:
                    entries[current]["pco_up_mm"][freq] = float(line[20:30])
                except ValueError:
                    pass
            elif label == "END OF ANTENNA":
                current, freq = None, None
    with _LOCK:
        _CACHE[key] = entries
    return entries


def lookup(antenna_type: str, atx_path: Optional[str] = None) -> Optional[Dict]:
    """Calibration entry for an antenna type from a RINEX header, or None.
    Same order as RTKLIB: model with radome, then the model alone."""
    text = " ".join((antenna_type or "").split())
    if not text:
        return None
    atx_path = atx_path or find_antex()
    if not atx_path:
        return None
    entries = _index(atx_path)
    tokens = text.split(" ")
    model = tokens[0]
    radome = tokens[1] if len(tokens) > 1 else "NONE"
    by_name = {" ".join(k.split()): k for k in entries}
    for wanted, note in (("%s %s" % (model, radome), ""), ("%s NONE" % model, "radome %s not calibrated, NONE used" % radome)):
        key = by_name.get(wanted)
        if key:
            pco = entries[key]["pco_up_mm"]
            return {"type": key, "requested": text, "note": note if wanted != "%s %s" % (model, radome) else "",
                    "l1_up_mm": pco.get("G01"), "l2_up_mm": pco.get("G02")}
    for name, key in by_name.items():
        if name.split(" ")[0] == model:
            pco = entries[key]["pco_up_mm"]
            return {"type": key, "requested": text, "note": "used %s" % key,
                    "l1_up_mm": pco.get("G01"), "l2_up_mm": pco.get("G02")}
    return None


def describe(antenna_type: str, atx_path: Optional[str] = None) -> Dict:
    """What the processing will do with this antenna, for the screen and the report."""
    text = " ".join((antenna_type or "").split())
    entry = lookup(text, atx_path) if text else None
    return {
        "type": text,
        "calibrated": bool(entry),
        "antex_type": entry["type"] if entry else None,
        "l1_up_mm": entry["l1_up_mm"] if entry else None,
        "l2_up_mm": entry["l2_up_mm"] if entry else None,
        "note": (entry or {}).get("note") or ("" if entry else ("no antenna type in the file" if not text else "not in the antenna calibration file")),
    }
