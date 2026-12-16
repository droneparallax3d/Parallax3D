# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""JSON serialization helpers for ODM/Parallax3D exports."""

from __future__ import annotations

import datetime
from dataclasses import asdict, is_dataclass
from typing import Any

import numpy as np


def make_json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (str, int, float, bool)):
        return value

    if isinstance(value, (datetime.datetime, datetime.date, datetime.time)):
        return value.isoformat()

    if isinstance(value, np.ndarray):
        return make_json_safe(value.tolist())

    if isinstance(value, np.generic):
        return make_json_safe(value.item())

    if hasattr(value, "to_json") and callable(value.to_json):
        return make_json_safe(value.to_json())

    if is_dataclass(value):
        return make_json_safe(asdict(value))

    if isinstance(value, dict):
        return {str(k): make_json_safe(v) for k, v in value.items()}

    if isinstance(value, (list, tuple, set)):
        return [make_json_safe(v) for v in value]

    return str(value)


def json_default(obj: Any) -> Any:
    if isinstance(obj, (datetime.datetime, datetime.date, datetime.time)):
        return obj.isoformat()

    if isinstance(obj, np.ndarray):
        return obj.tolist()

    if isinstance(obj, np.generic):
        return obj.item()

    if hasattr(obj, "to_json") and callable(obj.to_json):
        return obj.to_json()

    if is_dataclass(obj):
        return asdict(obj)

    return str(obj)
