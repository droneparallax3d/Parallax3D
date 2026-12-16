# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Match facts against the case library and record the decision."""
import json
import os
from typing import Any, Dict

from brain import cases as case_lib
from brain import inspect


def run(project_path: str, dataset_name: str) -> Dict[str, Any]:
    facts = inspect.collect(project_path, dataset_name)
    found = []
    for c in sorted(case_lib.CASES, key=lambda c: (c["level"], c["id"])):
        try:
            hit, reason = c["detect"](facts)
        except Exception as exc:  # a broken rule must never stop processing
            hit, reason = False, "rule error: %s" % exc
        if hit:
            found.append({k: c[k] for k in ("id", "level", "stage", "actions", "expected")} | {"reason": reason})
    decision = {"cases": found, "worst_level": max((f["level"] for f in found), default=1)}
    out = os.path.join(project_path, dataset_name, "parallax3d_preview", "brain_decision.json")
    try:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w", encoding="utf-8") as handle:
            json.dump(decision, handle, indent=2, default=str)
    except OSError:
        pass
    return decision
