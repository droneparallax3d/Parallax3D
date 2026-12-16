# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
"""Shim — implementation lives in ``backend/algo/3d/texturing.py``."""
import importlib

_m = importlib.import_module("algo.3d.texturing")
ODMMvsTexStage = _m.ODMMvsTexStage
__all__ = ["ODMMvsTexStage"]
