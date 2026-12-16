# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Settings for the Parallax3D login system.

Only PUBLIC values live here. The publishable key is made to be shipped inside
apps; it can do nothing that the database rules (RLS) do not allow.
NEVER put the Supabase secret / service_role key or the database password here.

These are plain constants on purpose (no environment-variable overrides), so a
user cannot point the app at a fake server just by setting a variable.
"""

SUPABASE_URL = "https://niuywbinrlhqvepimaim.supabase.co"
SUPABASE_PUBLISHABLE_KEY = "sb_publishable_pNL0DYoZ0hK1mlYKBtXu8w_LnlnI7fL"

# Browser sign-in comes back to one of these addresses on the user's own PC.
# Each must also be listed in Supabase -> Authentication -> URL Configuration.
LOOPBACK_HOST = "127.0.0.1"
LOOPBACK_PORTS = (53682, 53683, 53684)

# If the internet is down, the last "approved" answer keeps working this long.
OFFLINE_GRACE_DAYS = 7
# While online, the app re-asks the server at most this often (seconds).
STATUS_REFRESH_SECONDS = 600
# After a failed online check, wait this long before trying again (seconds).
OFFLINE_RETRY_SECONDS = 60

HTTP_TIMEOUT = 10
SETTINGS_TIMEOUT = 4
OAUTH_WAIT_SECONDS = 300

# Provider names as Supabase calls them. "azure" is Microsoft.
KNOWN_PROVIDERS = ("github", "google", "azure")
# Which of those provider buttons the app shows. Empty = email + password only.
# To turn GitHub back on later: ENABLED_PROVIDERS = ("github",)  (and enable it in Supabase).
ENABLED_PROVIDERS = ()
# Used only if the server's settings cannot be read (offline). Must be inside ENABLED_PROVIDERS.
FALLBACK_PROVIDERS = ("github", "google")

# What a new user can ask for when creating an account. This is only a request:
# the admin makes the final choice by setting the role in the profiles table.
USE_LABELS = {"individual": "Individual use", "commercial": "Organisation use"}
# Older apps saved "Commercial use"; still read it back as the same choice.
OLD_USE_LABELS = {"commercial": "Commercial use"}

# Versions of the legal texts in this app. Keep them equal to TERMS_VERSION in
# frontend/src/auth/legal/terms.ts and PRIVACY_VERSION in frontend/src/auth/legal/privacy.ts.
# When the server asks for newer Terms (state "terms_required"), the user accepts these.
TERMS_VERSION = "1.1"
PRIVACY_VERSION = "1.0"

# New account: the user gets a code by email. Supabase allows one new code per user about every 60 s.
OTP_RESEND_SECONDS = 60
MIN_PASSWORD_LENGTH = 6

MIN_PURPOSE_LENGTH = 3
MAX_PURPOSE_LENGTH = 500
