# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D account limits: photos per dataset for Individual and Commercial accounts.

The limits come from the signed-in Parallax3D account (see ``auth_gate``). There are no
license keys and no offline key check in the open-source code.
"""

from licensing.account_limits import (
    COMMERCIAL_IMAGE_LIMIT,
    INDIVIDUAL_IMAGE_LIMIT,
    check_can_process,
    get_current_license,
    record_process_run,
)

__all__ = [
    "COMMERCIAL_IMAGE_LIMIT",
    "INDIVIDUAL_IMAGE_LIMIT",
    "check_can_process",
    "get_current_license",
    "record_process_run",
]
