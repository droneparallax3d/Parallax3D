# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Root CLI shim — delegates to backend/run.py."""

from __future__ import annotations

import os
import runpy
import sys

REPO_ROOT = os.path.dirname(os.path.abspath(__file__))
BACKEND_ROOT = os.path.join(REPO_ROOT, "backend")

if BACKEND_ROOT not in sys.path:
    sys.path.insert(0, BACKEND_ROOT)

os.chdir(BACKEND_ROOT)
sys.argv[0] = os.path.join(BACKEND_ROOT, "run.py")
runpy.run_path(os.path.join(BACKEND_ROOT, "run.py"), run_name="__main__")
