# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Rule-based planner. Numbers are ESTIMATES (starting rules) and are meant to be
calibrated against real run logs. Nothing here touches the engine."""
from __future__ import annotations

import math
import os
from typing import Any, Dict, List

IMG_EXT = {".jpg", ".jpeg", ".tif", ".tiff", ".png", ".dng"}
GB = 1024 ** 3

# output size as a multiple of the input image size (rough, to calibrate)
DISK_FACTOR = {"low": 0.8, "medium": 1.5, "high": 2.5, "ultra": 4.0}
ORDER = ["low", "medium", "high", "ultra"]


def scan_images(folder: str) -> Dict[str, Any]:
    n, total, sample = 0, 0, []
    for root, _d, files in os.walk(folder):
        for f in files:
            if os.path.splitext(f)[1].lower() in IMG_EXT:
                p = os.path.join(root, f)
                n += 1
                try:
                    total += os.path.getsize(p)
                except OSError:
                    pass
                if len(sample) < 5 and n % 7 == 1:
                    sample.append(p)
    mp = None
    try:
        from PIL import Image
        Image.MAX_IMAGE_PIXELS = None
        vals = []
        for p in sample or []:
            with Image.open(p) as im:
                vals.append(im.size[0] * im.size[1] / 1e6)
        mp = sum(vals) / len(vals) if vals else None
    except Exception:
        pass
    return {"count": n, "total_gb": total / GB, "avg_mb": (total / n / 1024 ** 2) if n else 0.0, "avg_megapixels": mp}


def make_plan(images: Dict[str, Any], res: Dict[str, Any]) -> Dict[str, Any]:
    n = images["count"]
    ram_av = res["ram"]["available_gb"]
    ram_tot = res["ram"]["total_gb"]
    free = res["disk"]["free_gb"]
    budget = ram_av * 0.7
    warnings: List[str] = []
    if n == 0:
        warnings.append("No images found in the given folder. Check the path (use one pair of quotes only).")

    disk_need = {k: images["total_gb"] * v + 2.0 for k, v in DISK_FACTOR.items()}
    fits = [k for k in ORDER if disk_need[k] <= free * 0.8]

    # RAM rule of thumb for how high a preset a machine can carry
    if ram_tot and ram_tot < 6:
        ram_cap = "low"
    elif ram_tot and ram_tot < 12:
        ram_cap = "medium"
    elif ram_tot and ram_tot < 24:
        ram_cap = "high"
    else:
        ram_cap = "ultra"
    allowed = [k for k in fits if ORDER.index(k) <= ORDER.index(ram_cap)]
    rec = allowed[-1] if allowed else "low"
    if not allowed:
        warnings.append("Free disk is smaller than even the Low preset needs: free space or choose another drive.")

    # pair-distance matrix grows with N^2 (8 bytes each, a few copies alive)
    pair_gb = n * n * 8 * 3 / GB
    if pair_gb > budget * 0.25:
        warnings.append("Photo-pair matrix needs ~%.1f GB RAM at %d photos; this is large for this machine." % (pair_gb, n))

    # photos one camera-solving run can carry comfortably (starting rule, to calibrate)
    safe_images = int(max(150, min(3000, budget * 45)))
    chunks = max(1, math.ceil(n / safe_images)) if n else 0
    if chunks > 1:
        warnings.append("%d photos is above the safe ~%d for this machine in one run. Plan A only warns; splitting into areas is Plan B." % (n, safe_images))

    return {
        "photos": n,
        "recommended_preset": rec,
        "ram_cap_preset": ram_cap,
        "disk_needed_gb": {k: round(v, 1) for k, v in disk_need.items()},
        "disk_free_gb": round(free, 1),
        "safe_photos_per_run": safe_images,
        "runs_needed_if_split": chunks,
        "pair_matrix_gb": round(pair_gb, 2),
        "warnings": warnings,
        "note": "Estimates from starting rules, not measured. Calibrate with real run logs.",
    }
