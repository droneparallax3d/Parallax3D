# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Windows native DLL bootstrap for SuperBuild extensions (PDAL, GDAL, …)."""

from __future__ import annotations

import os
import sys

_DONE = False


def ensure_windows_native_dlls() -> None:
    """Idempotent: add SuperBuild bin to DLL search path and preload pdalcpp."""
    global _DONE
    if _DONE or sys.platform != "win32":
        return
    _DONE = True

    here = os.path.dirname(os.path.abspath(__file__))
    backend = os.path.dirname(here)
    sbbin = os.path.join(backend, "SuperBuild", "install", "bin")
    if not os.path.isdir(sbbin):
        return

    try:
        os.add_dll_directory(sbbin)
    except (OSError, AttributeError):
        pass

    # Absolute preload avoids picking up a different pdalcpp.dll from PATH.
    try:
        import ctypes

        pdalcpp = os.path.join(sbbin, "pdalcpp.dll")
        if os.path.isfile(pdalcpp):
            ctypes.WinDLL(pdalcpp)
    except OSError:
        pass

    os.environ["PATH"] = sbbin + os.pathsep + os.environ.get("PATH", "")
    proj = os.path.join(sbbin, "data", "proj")
    if os.path.isdir(proj):
        os.environ.setdefault("PROJ_LIB", proj)
        os.environ.setdefault("PROJ_DATA", proj)
    gdal = os.path.join(sbbin, "data", "gdal")
    if os.path.isdir(gdal):
        os.environ.setdefault("GDAL_DATA", gdal)
    os.environ.setdefault("PDAL_DRIVER_PATH", sbbin)

    for rel in (
        os.path.join("SuperBuild", "install", "lib", "python3.12", "dist-packages"),
        os.path.join("SuperBuild", "install", "lib", "python3", "dist-packages"),
        os.path.join("SuperBuild", "install", "bin", "opensfm"),
    ):
        p = os.path.join(backend, rel)
        if os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)


def import_pdal():
    """Import the PDAL Python bindings after ensuring native DLLs are loaded."""
    ensure_windows_native_dlls()
    import pdal  # noqa: WPS433

    return pdal
