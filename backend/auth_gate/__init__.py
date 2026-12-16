# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D login system: sign-in, user status, PC limits, offline grace."""

from auth_gate.service import (
    AuthFlowError,
    accept_current_terms,
    admin_free_device,
    admin_list,
    admin_set_user,
    begin_oauth,
    cached_image_limit,
    cached_role,
    cancel_login,
    get_status,
    require_access_for_run,
    sign_in_password,
    sign_out,
    signup_finish,
    signup_send_code,
    signup_verify_code,
    submit_purpose,
)

__all__ = [
    "AuthFlowError",
    "accept_current_terms",
    "admin_free_device",
    "admin_list",
    "admin_set_user",
    "begin_oauth",
    "cached_image_limit",
    "cached_role",
    "cancel_login",
    "get_status",
    "require_access_for_run",
    "sign_in_password",
    "sign_out",
    "signup_finish",
    "signup_send_code",
    "signup_verify_code",
    "submit_purpose",
]
