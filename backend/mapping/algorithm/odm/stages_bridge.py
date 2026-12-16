# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Bridge to reconstruction stages.

Implementations live under ``backend/algo/3d`` and ``backend/algo/2d``.
Pipeline wiring: ``backend/stages/odm_app.py``.
"""

ODM_APP = "stages.odm_app.ODMApp"
ENGINE_ENTRY = "run.py"
ALGO_3D = "algo.3d"
ALGO_2D = "algo.2d"
