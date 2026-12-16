# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
"""Shim — implementation lives in ``backend/algo/3d/meshing.py``."""
import importlib

_m = importlib.import_module("algo.3d.meshing")
ODMeshingStage = _m.ODMeshingStage
__all__ = ["ODMeshingStage"]
