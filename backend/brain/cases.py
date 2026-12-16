# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Case library, ordered from best to worst.

Each case:
    id        short stable name
    level     1 (best) ... 5 (worst)
    stage     where it is detected: input | gnss | geotag | gcp | sfm | dense | mesh | outputs
    detect    function(facts) -> (bool, reason text)
    actions   what the backend should do (setting changes / fixes), in order
    expected  what error / quality to expect after the actions

Cases are added here; decide.py needs no change for a new case.
"""
from typing import Any, Callable, Dict, List, Tuple

Facts = Dict[str, Any]
CASES: List[Dict[str, Any]] = []


def case(id: str, level: int, stage: str, actions: List[str], expected: str):
    def wrap(fn: Callable[[Facts], Tuple[bool, str]]):
        CASES.append({"id": id, "level": level, "stage": stage, "detect": fn,
                      "actions": actions, "expected": expected})
        return fn
    return wrap
