# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Mapping algorithm settings (quality, outputs)."""

from pipelines._legacy_launcher import ProcessOptions  # noqa: F401

QUALITY_CHOICES = ("ultra", "high", "medium", "low", "lowest")

__all__ = ["ProcessOptions", "QUALITY_CHOICES"]
