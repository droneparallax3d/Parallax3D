# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Persistent processing-engine selection for Parallax3D.

The UI exposes Auto/CPU/GPU globally.  This module is the single source of
truth for that preference and resolves it against the accelerators detected on
the current machine before a processing run starts.
"""

from __future__ import annotations

import json
import os
import threading
from datetime import datetime, timezone
from typing import Any, Dict, Optional

from .accelerator import select_accelerator

_LOCK = threading.RLock()
_VALID_MODES = {"auto", "cpu", "gpu"}
_STATE_PATH = os.environ.get(
    "PARALLAX3D_ENGINE_STATE_PATH",
    os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir, ".parallax3d_engine_state.json")),
)


def normalize_engine_mode(mode: Optional[str]) -> str:
    value = (mode or "auto").strip().lower()
    return value if value in _VALID_MODES else "auto"


def _read_requested_mode() -> str:
    try:
        with open(_STATE_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        return normalize_engine_mode(data.get("requested_mode"))
    except Exception:
        return "auto"


def _write_requested_mode(mode: str, reason: Optional[str] = None) -> None:
    os.makedirs(os.path.dirname(_STATE_PATH), exist_ok=True)
    payload = {
        "requested_mode": normalize_engine_mode(mode),
        "updated_at": datetime.now(timezone.utc).isoformat(),
        "reason": reason or "user_selected",
    }
    with open(_STATE_PATH, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)


def _device_to_dict(device: Any) -> Optional[Dict[str, Any]]:
    return device.to_dict() if device is not None and hasattr(device, "to_dict") else None


def resolve_engine_state(requested_mode: Optional[str] = None, refresh: bool = False) -> Dict[str, Any]:
    with _LOCK:
        requested = normalize_engine_mode(requested_mode or _read_requested_mode())
        # Hardware detection is cached (general_engine.accelerator); the UI polls
        # this every few seconds, so re-detecting each time kept the CPU busy.
        plan = select_accelerator(refresh=refresh)
        selected = plan.selected if plan.selected and plan.selected.usable_for_processing else None

        fallback_reason = None
        if requested == "cpu":
            effective = "cpu"
            active = None
            status = "cpu_selected"
            detail = "CPU selected by user; GPU hooks are disabled for this launch."
        elif requested == "gpu":
            if selected:
                effective = "gpu"
                active = selected
                status = "gpu_selected"
                detail = selected.reason
            else:
                effective = "cpu"
                active = None
                status = "gpu_unavailable"
                fallback_reason = plan.detail
                detail = "GPU was selected, but no compatible processing accelerator is available; using CPU."
        elif selected:
            effective = "gpu"
            active = selected
            status = "auto_gpu"
            detail = selected.reason
        else:
            effective = "cpu"
            active = None
            status = "auto_cpu"
            fallback_reason = plan.detail if plan.cpu_fallback else None
            detail = plan.detail

        return {
            "requested_mode": requested,
            "effective_mode": effective,
            "pipeline_compute_mode": effective,
            "status": status,
            "active_device": _device_to_dict(active),
            "devices": [device.to_dict() for device in plan.devices],
            "accelerator_plan": plan.to_dict(),
            "fallback_reason": fallback_reason,
            "detail": detail,
        }


def get_engine_state(refresh: bool = False) -> Dict[str, Any]:
    return resolve_engine_state(refresh=refresh)


def set_engine_mode(mode: str, reason: Optional[str] = None) -> Dict[str, Any]:
    with _LOCK:
        requested = normalize_engine_mode(mode)
        _write_requested_mode(requested, reason=reason)
        return resolve_engine_state(requested_mode=requested, refresh=True)
