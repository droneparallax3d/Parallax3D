# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Locate / download RTKLIB demo5 Windows binaries (convbin, rnx2rtkp)."""

from __future__ import annotations

import os
import shutil
import urllib.request
import zipfile
from typing import Optional, Tuple

GNSS_ROOT = os.path.abspath(os.path.dirname(__file__))
BIN_DIR = os.path.join(GNSS_ROOT, "bin")
# RTKLIB explorer demo5 release (includes consapp tools)
RTKLIB_ZIP_URL = "https://github.com/rtklibexplorer/RTKLIB/releases/download/b34k/demo5_b34k.zip"
RTKLIB_ZIP_NAME = "demo5_b34k.zip"


def _find_exe(name: str) -> Optional[str]:
    """Search bin/, PATH, and common extract layouts for an executable."""
    candidates = [
        os.path.join(BIN_DIR, f"{name}.exe"),
        os.path.join(BIN_DIR, name),
        os.path.join(BIN_DIR, "bin", f"{name}.exe"),
        os.path.join(BIN_DIR, "RTKLIB", "bin", f"{name}.exe"),
    ]
    for c in candidates:
        if os.path.isfile(c):
            return c
    # Recursive under bin/
    if os.path.isdir(BIN_DIR):
        for root, _dirs, files in os.walk(BIN_DIR):
            for f in files:
                if f.lower() == f"{name}.exe" or f.lower() == name.lower():
                    return os.path.join(root, f)
    which = shutil.which(name) or shutil.which(f"{name}.exe")
    return which


def ensure_rtklib(download: bool = True) -> Tuple[str, str]:
    """
    Return (convbin_path, rnx2rtkp_path).
    Downloads demo5 zip into gnss/bin on first use when download=True.
    """
    convbin = _find_exe("convbin")
    rnx2rtkp = _find_exe("rnx2rtkp")
    if convbin and rnx2rtkp:
        return convbin, rnx2rtkp

    if not download:
        raise RuntimeError(
            "RTKLIB tools not found. Place convbin.exe and rnx2rtkp.exe under "
            f"{BIN_DIR} or install RTKLIB demo5 and ensure they are on PATH."
        )

    os.makedirs(BIN_DIR, exist_ok=True)
    zip_path = os.path.join(BIN_DIR, RTKLIB_ZIP_NAME)
    if not os.path.isfile(zip_path):
        print(f"[gnss] Downloading RTKLIB demo5 (~32 MB)…", flush=True)
        try:
            urllib.request.urlretrieve(RTKLIB_ZIP_URL, zip_path)
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                f"Could not download RTKLIB from {RTKLIB_ZIP_URL}: {exc}\n"
                f"Manually download the zip and extract convbin.exe / rnx2rtkp.exe into:\n  {BIN_DIR}"
            ) from exc

    print(f"[gnss] Extracting RTKLIB…", flush=True)
    with zipfile.ZipFile(zip_path, "r") as zf:
        zf.extractall(BIN_DIR)

    convbin = _find_exe("convbin")
    rnx2rtkp = _find_exe("rnx2rtkp")
    if not convbin or not rnx2rtkp:
        raise RuntimeError(
            f"RTKLIB zip extracted but convbin/rnx2rtkp not found under {BIN_DIR}. "
            "Check the zip contents or place the .exe files manually."
        )
    return convbin, rnx2rtkp


# PPK solver. demo5 b34L fixes ambiguities far better than b34k in the
# backward pass (measured on real flights: Dhyan backward 7% -> 50% fixed,
# PG_RAM camera events 90% -> 98% fixed), so drone PPK uses it when it can be
# fetched, and falls back to the base install above otherwise. It lives in its
# own folder so convbin and the rest of the toolchain stay unchanged.
PPK_SOLVER_TAG = "b34L"
PPK_SOLVER_ZIP_URL = "https://github.com/rtklibexplorer/RTKLIB/releases/download/b34L/demo5L.zip"
PPK_SOLVER_DIR = os.path.join(BIN_DIR, "rnx2rtkp_b34L")


def _find_in(folder: str, name: str) -> Optional[str]:
    if not os.path.isdir(folder):
        return None
    for root, _dirs, files in os.walk(folder):
        for f in files:
            if f.lower() in (f"{name}.exe", name.lower()):
                return os.path.join(root, f)
    return None


def ensure_rnx2rtkp(download: bool = True) -> Tuple[str, str]:
    """(rnx2rtkp path, version label) for drone PPK -- demo5 b34L when
    available, else the base RTKLIB install."""
    exe = _find_in(PPK_SOLVER_DIR, "rnx2rtkp")
    if not exe and download:
        try:
            os.makedirs(PPK_SOLVER_DIR, exist_ok=True)
            zip_path = os.path.join(PPK_SOLVER_DIR, "demo5L.zip")
            if not os.path.isfile(zip_path):
                print(f"[gnss] Downloading RTKLIB demo5 {PPK_SOLVER_TAG} PPK solver…", flush=True)
                urllib.request.urlretrieve(PPK_SOLVER_ZIP_URL, zip_path + ".part")
                os.replace(zip_path + ".part", zip_path)
            with zipfile.ZipFile(zip_path, "r") as zf:
                zf.extractall(PPK_SOLVER_DIR)
            exe = _find_in(PPK_SOLVER_DIR, "rnx2rtkp")
        except Exception as exc:  # noqa: BLE001 -- the base install still works
            print(f"[gnss] RTKLIB {PPK_SOLVER_TAG} not available ({exc}); using the installed rnx2rtkp.", flush=True)
            exe = None
    if exe:
        return exe, f"demo5 {PPK_SOLVER_TAG}"
    _, fallback = ensure_rtklib(download=download)
    return fallback, "installed rnx2rtkp"


def rtklib_status() -> dict:
    convbin = _find_exe("convbin")
    rnx2rtkp = _find_exe("rnx2rtkp")
    return {
        "ready": bool(convbin and rnx2rtkp),
        "convbin": convbin,
        "rnx2rtkp": rnx2rtkp,
        "bin_dir": BIN_DIR,
    }
