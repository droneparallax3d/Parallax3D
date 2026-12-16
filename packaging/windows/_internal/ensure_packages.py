# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Make sure the build PC's backend venv has the Python packages every user needs
(the full installer copies this venv as it is; the update exe ships the ones that changed).

  python ensure_packages.py <repo_root>

Each package below is installed with the exact line from backend/requirements.txt when it
cannot be imported. Exit code 1 if it still cannot be imported afterwards.
"""
import importlib
import os
import re
import subprocess
import sys

# import name -> requirement name in requirements.txt
REQUIRED = [
    ("numba", "numba"),                 # GPU matching (native_engine/gpu_match.py)
    ("numba.cuda", "numba-cuda"),       # NVIDIA CUDA for it, with its own CUDA libraries ([cu12])
    ("pyopencl", "pyopencl"),           # Intel / AMD / any GPU: OpenCL matching (native_engine/gpu_match_cl.py)
]


def spec_from_requirements(root, name):
    path = os.path.join(root, "backend", "requirements.txt")
    try:
        lines = open(path, encoding="utf-8").read().splitlines()
    except OSError:
        return name
    for line in lines:
        line = line.split("#", 1)[0].strip()
        m = re.match(r"([A-Za-z0-9_.\-]+)", line)
        if m and m.group(1).lower().replace("_", "-") == name.lower():
            return line
    return name


def importable(mod):
    code = "import %s" % mod
    return subprocess.call([sys.executable, "-c", code], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0


def main(root):
    missing = [(mod, req) for mod, req in REQUIRED if not importable(mod)]
    if not missing:
        print("Python packages: all present (%s)" % ", ".join(r for _, r in REQUIRED))
        return 0
    specs = []
    for _, req in missing:
        s = spec_from_requirements(root, req)
        if s not in specs:
            specs.append(s)
    print("Python packages missing, installing into the build venv: %s" % " ".join(specs))
    rc = subprocess.call([sys.executable, "-m", "pip", "install"] + specs)
    still = [mod for mod, _ in missing if not importable(mod)]
    if rc != 0 or still:
        print("ERROR: could not install %s (internet needed once on the build PC)." % ", ".join(still or specs))
        return 1
    print("Python packages installed: %s" % " ".join(specs))
    return 0


if __name__ == "__main__":
    sys.exit(main(os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else ".")))
