# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Start Parallax3D from an IMPORT instead of a file path.

Why: in the protected (Nuitka) build the app's own packages (api, native_engine, ...) are
compiled .pyd modules, so files like backend\api\desktop_app.py or
backend\native_engine\run_native.py do not exist there. This small file is the only plain
Python that ships; it holds no program logic.

    python backend\p3d_entry.py desktop  [args]     the desktop app (Parallax3D.bat)
    python backend\p3d_entry.py native   [args]     the processing engine (one run)

It works the same for the source tree (development) and for the protected build.
"""

from __future__ import annotations

import os
import sys
import traceback

BACKEND_ROOT = os.path.dirname(os.path.abspath(__file__))
if BACKEND_ROOT not in sys.path:
    sys.path.insert(0, BACKEND_ROOT)


def _desktop() -> int:
    from api.desktop_app import main
    return int(main() or 0)


def _native() -> int:
    from native_engine.run_native import main
    try:
        return int(main() or 0)
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001
        sys.stdout.write('[ERROR]    Native engine failed: %s\n' % exc)
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        return 1


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "desktop"
    sys.argv = [os.path.join(BACKEND_ROOT, "p3d_entry.py")] + sys.argv[2:]   # the target's own argument parsing sees only its arguments
    if mode == "native":
        raise SystemExit(_native())
    raise SystemExit(_desktop())
