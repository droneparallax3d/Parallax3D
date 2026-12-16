# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Set the version in VERSION and version.json together.

    python tools/bump_version.py 1.2.0 ["release notes"]
"""
from __future__ import annotations

import datetime
import json
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))


def main() -> int:
    if len(sys.argv) < 2 or not re.fullmatch(r"\d+\.\d+\.\d+", sys.argv[1]):
        print("usage: python tools/bump_version.py MAJOR.MINOR.PATCH [release notes]")
        return 2
    version = sys.argv[1]
    notes = sys.argv[2] if len(sys.argv) > 2 else None

    with open(os.path.join(ROOT, "VERSION"), "w", encoding="utf-8", newline="") as f:
        f.write(version)

    path = os.path.join(ROOT, "version.json")
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    data["version"] = version
    data["release_date"] = datetime.date.today().isoformat()
    if notes is not None:
        data["release_notes"] = notes
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
        f.write("\n")

    print(f"Version set to {version}. Now update CHANGELOG.md, commit, then tag v{version}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
