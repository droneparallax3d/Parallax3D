# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Usage (from backend folder):  python -m planner "D:\\path\\to\\images" ["D:\\work\\folder"]"""
import json
import sys

from planner.estimate import make_plan, scan_images
from planner.resources import detect


def main(argv):
    if not argv:
        print(__doc__)
        return 1
    import os
    if not os.path.isdir(argv[0]):
        print("Folder not found: %s\nGive the exact image folder path inside ONE pair of quotes." % argv[0])
        return 2
    images = scan_images(argv[0])
    res = detect(argv[1] if len(argv) > 1 else argv[0])
    plan = make_plan(images, res)
    print(json.dumps({"machine": res, "images": images, "plan": plan}, indent=2, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
