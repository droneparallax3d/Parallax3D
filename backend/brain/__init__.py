# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D brain: looks at a project's data before and after processing,
recognises which situation it is in (from the best case to the worst), and
chooses the settings / fixes that give the smallest error for that case.

It does not do photogrammetry itself. It decides; the backend executes.

    inspect.py  -- reads the project (photos, GPS/PPK, base, GCPs, logs, reports)
                   into one plain "facts" dictionary.
    cases.py    -- the case library: every known situation, best to worst, with
                   how to recognise it and what to do about it.
    decide.py   -- matches the facts against the cases and writes
                   brain_decision.json (cases found, actions, reasons).

Nothing here may name a dataset, camera, image count or CRS.
"""
