# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
"""Shim — implementation lives in ``backend/algo/2d/dem.py``."""
import importlib

_m = importlib.import_module("algo.2d.dem")
ODMDEMStage = _m.ODMDEMStage
__all__ = ["ODMDEMStage"]
