# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Download the third-party files that are not kept in the source repository.

    backend\\venv\\Scripts\\python.exe tools\\fetch_third_party.py [--only rtklib,antex,geoid,native]

rtklib  RTKLIB demo5 b34k Windows tools (BSD-2-Clause, rtklibexplorer)  -> backend/gnss/bin/
antex   IGS20 antenna calibrations igs20_2425.atx (IGS)                 -> backend/gnss/antex/
geoid   EGM2008 2.5' geoid grid us_nga_egm08_25.tif (NGA, via PROJ CDN)  -> backend/data/geoid/
native  pycolmap, laspy, lazrs, fast-simplification wheels               -> backend/native_engine/_vendor/
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import urllib.request
import zipfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
BACKEND = os.path.join(ROOT, "backend")

FILES = {
    "rtklib": ("https://github.com/rtklibexplorer/RTKLIB/releases/download/b34k/demo5_b34k.zip",
               os.path.join(BACKEND, "gnss", "bin", "demo5_b34k.zip")),
    "antex": ("https://files.igs.org/pub/station/general/igs20_2425.atx",
              os.path.join(BACKEND, "gnss", "antex", "igs20_2425.atx")),
    "geoid": ("https://cdn.proj.org/us_nga_egm08_25.tif",
              os.path.join(BACKEND, "data", "geoid", "us_nga_egm08_25.tif")),
}


def download(url: str, dest: str) -> None:
    if os.path.isfile(dest):
        print("already there:", dest)
        return
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    print("downloading", url)
    tmp = dest + ".part"
    urllib.request.urlretrieve(url, tmp)
    os.replace(tmp, dest)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="rtklib,antex,geoid,native")
    want = set(ap.parse_args().only.split(","))
    for name in ("rtklib", "antex", "geoid"):
        if name in want:
            url, dest = FILES[name]
            download(url, dest)
            if name == "rtklib":
                with zipfile.ZipFile(dest) as z:
                    z.extractall(os.path.dirname(dest))
    if "native" in want:
        req = os.path.join(BACKEND, "native_engine", "requirements.txt")
        target = os.path.join(BACKEND, "native_engine", "_vendor")
        subprocess.check_call([sys.executable, "-m", "pip", "install", "--target", target, "-r", req])
    print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
