# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Mapping job façade used by the HTTP API."""

from __future__ import annotations

from typing import Callable, Optional

from mapping.algorithm.odm.runner import ProcessOptions, build_command
from mapping.products import (
    dataset_root,
    discover_products,
    export_sparse_ply,
    get_scene,
    make_ortho_preview,
)
from pipelines.compute import get_compute_profile
from pipelines.dataset import count_images, images_dir, validate_dataset
from pipelines.local_engine import check_engine_ready
from pipelines.process_runner import ProcessRunner

__all__ = [
    "ProcessOptions",
    "ProcessRunner",
    "build_command",
    "check_engine_ready",
    "count_images",
    "dataset_root",
    "discover_products",
    "export_sparse_ply",
    "get_compute_profile",
    "get_scene",
    "images_dir",
    "make_ortho_preview",
    "validate_dataset",
]


def start_job(
    runner: ProcessRunner,
    opts: ProcessOptions,
    on_line: Callable[[str], None],
    on_done: Callable[[int], None],
) -> None:
    """Start a mapping process via the active algorithm runner."""
    runner.start(opts, on_line, on_done)


def stop_job(runner: ProcessRunner) -> None:
    runner.stop()
