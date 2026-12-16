# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Drone data -> Utilities: SD card detection and the flight folder template.

* ``list_sd_cards()``: removable drives (SD cards / card readers) currently
  plugged in, found automatically.
* ``create_flight_folder(parent, name)``: a new flight folder laid out like the
  template in ``backend/templates/flight_folder`` (copied from the user's
  Drone_GPS_Processing\\Flight1):

      <name>/CORS
      <name>/GEOTAG/IMAGES
      <name>/IMAGES
      <name>/IMU
      <name>/PPK/BASE/BaseCoordinates.txt
      <name>/PPK/ROVER

  Edit that template folder to change what every new flight folder contains.
  An existing, non-empty folder is never touched.
* ``configure_sd_card(path)``: writes the drone's SD card files -- everything in
  ``backend/templates/sd_card`` -- onto the card, keeping sub-folders. Files of
  the same name on the card are replaced (that is what "configure" means).
* ``reveal(path)``: shows a result in the file manager (a file is selected,
  a folder is opened).
"""

from __future__ import annotations

import os
import shutil
import string
import sys
from pathlib import Path
from typing import Dict, List

TEMPLATE_DIR = Path(__file__).resolve().parent.parent / "templates" / "flight_folder"
SD_TEMPLATE_DIR = Path(__file__).resolve().parent.parent / "templates" / "sd_card"
_SKIP_FILES = ("thumbs.db", "desktop.ini")

# Used only if the template folder is missing from an installation.
_FALLBACK_DIRS = ["CORS", "GEOTAG/IMAGES", "IMAGES", "IMU", "PPK/BASE", "PPK/ROVER"]
_FALLBACK_FILES = {
    "PPK/BASE/BaseCoordinates.txt": (
        "[Antenna Height]\r\nTripod=0\r\nBase (For Non-if base station)=0\r\n"
        "[Degree Decimal]\r\nLatitude=0\r\nLongitude=0\r\nAltitude=0\r\n"
        "[Degrees Minutes Seconds]\r\nLatitude_Degrees=0\r\nLatitude_Minutes=0\r\nLatitude_Seconds=0.000\r\n"
        "Longitude_Degrees=0\r\nLongitude_Minutes=0\r\nLongitude_Seconds=0.000\r\nAltitude=0.000\r\n"
        "[UTM]\r\nEasting=0.000\r\nNorthing=0.000\r\nZone=0\r\nHemisphere=S\r\nAltitude=0.000\r\n"
        "[Project]\r\nProjectID=0"
    ),
}

_BAD_NAME_CHARS = set('<>:"/\\|?*')


def _size(path: str) -> Dict:
    try:
        usage = shutil.disk_usage(path)
        return {"total_gb": round(usage.total / 1e9, 1), "free_gb": round(usage.free / 1e9, 1)}
    except OSError:
        return {"total_gb": None, "free_gb": None}


def list_sd_cards() -> List[Dict]:
    """Removable drives that are plugged in and readable."""
    cards: List[Dict] = []
    if sys.platform.startswith("win"):
        import ctypes

        kernel32 = ctypes.windll.kernel32
        mask = kernel32.GetLogicalDrives()
        for i, letter in enumerate(string.ascii_uppercase):
            if not mask & (1 << i):
                continue
            root = "%s:\\" % letter
            if kernel32.GetDriveTypeW(ctypes.c_wchar_p(root)) != 2:  # DRIVE_REMOVABLE
                continue
            label = ctypes.create_unicode_buffer(261)
            fs = ctypes.create_unicode_buffer(261)
            ok = kernel32.GetVolumeInformationW(ctypes.c_wchar_p(root), label, 261, None, None, None, fs, 261)
            if not ok:
                continue  # empty card reader slot
            cards.append({"path": root, "label": label.value or "SD card", "filesystem": fs.value, **_size(root)})
    else:
        for base in ("/media", "/run/media", "/Volumes"):
            if not os.path.isdir(base):
                continue
            for entry in sorted(os.listdir(base)):
                path = os.path.join(base, entry)
                children = [os.path.join(path, c) for c in os.listdir(path)] if base != "/Volumes" and os.path.isdir(path) else [path]
                for mount in children:
                    if os.path.ismount(mount) and mount != "/":
                        cards.append({"path": mount, "label": os.path.basename(mount), "filesystem": "", **_size(mount)})
    return cards


def _check_name(name: str) -> str:
    name = (name or "").strip()
    if not name or name in (".", "..") or any(ch in _BAD_NAME_CHARS for ch in name) or name.endswith("."):
        raise ValueError('Folder name cannot be empty or contain \\ / : * ? " < > |')
    return name


def create_flight_folder(parent: str, name: str) -> Dict:
    """Create ``parent/name`` with the flight folder template. Returns what was made."""
    parent = os.path.abspath(os.path.expanduser((parent or "").strip().strip('"')))
    name = _check_name(name)
    if not os.path.isdir(parent):
        raise FileNotFoundError("Location not found: %s" % parent)
    target = os.path.join(parent, name)
    if os.path.exists(target) and (not os.path.isdir(target) or os.listdir(target)):
        raise FileExistsError("%s already exists. Choose another name." % target)

    created: List[str] = []
    os.makedirs(target, exist_ok=True)
    if TEMPLATE_DIR.is_dir():
        for root, dirs, files in os.walk(TEMPLATE_DIR):
            rel = os.path.relpath(root, TEMPLATE_DIR)
            dest_root = target if rel == "." else os.path.join(target, rel)
            for d in sorted(dirs):
                os.makedirs(os.path.join(dest_root, d), exist_ok=True)
                created.append(os.path.relpath(os.path.join(dest_root, d), target) + os.sep)
            for f in sorted(files):
                if f.startswith(".") or f.lower() in _SKIP_FILES:
                    continue
                shutil.copyfile(os.path.join(root, f), os.path.join(dest_root, f))
                created.append(os.path.relpath(os.path.join(dest_root, f), target))
    else:
        for d in _FALLBACK_DIRS:
            os.makedirs(os.path.join(target, *d.split("/")), exist_ok=True)
            created.append(d.replace("/", os.sep) + os.sep)
        for rel, text in _FALLBACK_FILES.items():
            with open(os.path.join(target, *rel.split("/")), "w", encoding="utf-8", newline="") as handle:
                handle.write(text)
            created.append(rel.replace("/", os.sep))
    return {"ok": True, "path": target, "created": sorted(set(created)), "template": str(TEMPLATE_DIR)}


def _template_files(root: Path) -> List[str]:
    """Relative paths of the files in a template folder (hidden / system files skipped)."""
    files: List[str] = []
    if not root.is_dir():
        return files
    for here, dirs, names in os.walk(root):
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        for f in sorted(names):
            if f.startswith(".") or f.lower() in _SKIP_FILES:
                continue
            files.append(os.path.relpath(os.path.join(here, f), root))
    return files


def configure_sd_card(path: str) -> Dict:
    """Copy the SD card template files onto the card at ``path``."""
    target = os.path.abspath(os.path.expanduser((path or "").strip().strip('"')))
    if not (path or "").strip():
        raise ValueError("Choose the SD card first.")
    if not os.path.isdir(target):
        raise FileNotFoundError("SD card not found: %s" % target)
    files = _template_files(SD_TEMPLATE_DIR)
    if not files:
        return {
            "ok": True, "configured": False, "path": target, "created": [], "replaced": [], "reveal": target,
            "template": str(SD_TEMPLATE_DIR),
            "message": "No SD card files are set yet. Put them in %s." % SD_TEMPLATE_DIR,
        }
    created: List[str] = []
    replaced: List[str] = []
    for rel in files:
        dest = os.path.join(target, rel)
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        existed = os.path.exists(dest)
        partial = dest + ".p3d-tmp"
        # Copy next to the final name first so a pulled card never keeps half a file.
        shutil.copyfile(os.path.join(str(SD_TEMPLATE_DIR), rel), partial)
        os.replace(partial, dest)
        (replaced if existed else created).append(rel)
    first = os.path.join(target, files[0])
    return {
        "ok": True, "configured": True, "path": target, "created": created, "replaced": replaced,
        "reveal": first, "template": str(SD_TEMPLATE_DIR),
        "message": "%d file(s) written to %s" % (len(files), target),
    }


def reveal(path: str) -> Dict:
    """Show ``path`` in the file manager: a file is selected, a folder is opened."""
    target = os.path.abspath(os.path.expanduser((path or "").strip().strip('"')))
    if os.path.isfile(target):
        import api.deliverables as deliverables_mod

        return deliverables_mod.reveal_path(target)
    if os.path.isdir(target):
        import api.projects as projects_mod

        return projects_mod.open_folder(target)
    raise FileNotFoundError("Not found: %s" % target)
