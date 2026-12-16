# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Find out why OpenSfM pair matching is slow on this machine.

Runs OpenSfM's REAL matching code (matching.match_images_with_pairs) on a sample of
the pairs a finished project already matched, in several ways, and reports
seconds/pair for each. Nothing is written to the project (results are discarded).

  backend\\venv\\Scripts\\python.exe tools\\match_profile.py ^
      --project <projects folder>\\<dataset>

Takes about 5-10 minutes on a 50k-feature project. Close other heavy programs first.

What it measures
  A  raw cv2 FLANN, 1 thread         : the pure descriptor-search cost of one pair
  B  raw cv2 FLANN, N threads        : does plain FLANN scale with threads here?
  C  OpenSfM matching, 1 worker      : real code, no parallelism
  D  OpenSfM matching, N threads     : what the pipeline does today (joblib threading)
  E  OpenSfM matching, N processes   : same code, separate processes (joblib loky)
  F  OpenSfM matching, N/2 threads   : fewer threads (less memory/cache contention)
"""
import argparse
import csv
import functools
import json
import logging
import os
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OPENSFM_ROOT = REPO / "backend" / "SuperBuild" / "install" / "bin" / "opensfm"
sys.path.insert(0, str(OPENSFM_ROOT))


def _pairs_from_project(osfm: Path, n: int):
    path = osfm / "stats" / "image_pair_matches.csv"
    if not path.is_file():
        raise SystemExit(f"{path} not found - run on a project that finished matching")
    with open(path, encoding="utf-8", errors="replace") as fh:
        rows = list(csv.DictReader(fh))
    step = max(1, len(rows) // n)
    picked = rows[::step][:n]
    return [(r["image_a"], r["image_b"]) for r in picked]


def _raw_flann(osfm: Path, pairs, threads: int, config) -> float:
    import cv2
    import numpy as np
    from opensfm import features as ft

    needed = sorted({im for p in pairs for im in p})
    desc = {}
    for im in needed:
        z = np.load(osfm / "features" / f"{im}.features.npz")
        desc[im] = np.ascontiguousarray(z["descriptors"].astype(np.float32))
    indexes = {im: ft.build_flann_index(desc[im], config) for im in needed}
    params = dict(checks=config["flann_checks"])

    def one(pair):
        a, b = pair
        indexes[a].knnSearch(desc[b], 2, params=params)
        indexes[b].knnSearch(desc[a], 2, params=params)

    cv2.setNumThreads(0)
    t0 = time.perf_counter()
    if threads <= 1:
        for p in pairs:
            one(p)
    else:
        work = list(pairs)
        lock = threading.Lock()

        def worker():
            while True:
                with lock:
                    if not work:
                        return
                    p = work.pop()
                one(p)

        ts = [threading.Thread(target=worker) for _ in range(threads)]
        for t in ts:
            t.start()
        for t in ts:
            t.join()
    return (time.perf_counter() - t0) / len(pairs)


def _opensfm_matching(data, exifs, pairs, workers: int, backend: str) -> float:
    from opensfm import context, matching
    from opensfm import feature_loader

    feature_loader.instance.clear_cache()
    # matching.py picks the backend from this variable (Parallax3D patch).
    previous = os.environ.get("PARALLAX3D_MATCH_BACKEND")
    os.environ["PARALLAX3D_MATCH_BACKEND"] = backend
    try:
        t0 = time.perf_counter()
        matching.match_images_with_pairs(data, {"processes": workers}, exifs, pairs)
        return (time.perf_counter() - t0) / len(pairs)
    finally:
        if previous is None:
            os.environ.pop("PARALLAX3D_MATCH_BACKEND", None)
        else:
            os.environ["PARALLAX3D_MATCH_BACKEND"] = previous


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--project", required=True)
    ap.add_argument("--pairs", type=int, default=60, help="pairs per parallel test (default 60)")
    ap.add_argument("--threads", type=int, default=0, help="N (default: processes from config.yaml)")
    a = ap.parse_args()

    osfm = Path(a.project) / "opensfm"
    from opensfm.dataset import DataSet

    data = DataSet(str(osfm))
    n_workers = a.threads or int(data.config.get("processes", 8))
    pairs = _pairs_from_project(osfm, a.pairs)
    seq_pairs = pairs[: max(6, a.pairs // 4)]
    exifs = {im: data.load_exif(im) for im in {i for p in pairs for i in p}}

    logging.getLogger().setLevel(logging.WARNING)
    print(f"Project: {osfm}")
    print(f"cpus={os.cpu_count()}  N={n_workers}  pairs={len(pairs)} (sequential tests use {len(seq_pairs)})")
    print(f"flann_algorithm={data.config['flann_algorithm']} flann_checks={data.config['flann_checks']}")
    results = {}

    def report(key, label, value):
        results[key] = round(value, 3)
        print(f"  {key}  {label:38s} {value:7.3f} s/pair", flush=True)

    print("\nRunning ... (OpenSfM may print its own log lines; the summary is at the end)\n", flush=True)
    report("A", "raw cv2 FLANN, 1 thread", _raw_flann(osfm, seq_pairs, 1, data.config))
    report("B", f"raw cv2 FLANN, {n_workers} threads", _raw_flann(osfm, pairs, n_workers, data.config))
    report("C", "OpenSfM matching, 1 worker", _opensfm_matching(data, exifs, seq_pairs, 1, "threading"))
    report("D", f"OpenSfM matching, {n_workers} threads (today)", _opensfm_matching(data, exifs, pairs, n_workers, "threading"))
    report("E", f"OpenSfM matching, {n_workers} processes", _opensfm_matching(data, exifs, pairs, n_workers, "loky"))
    half = max(2, n_workers // 2)
    report("F", f"OpenSfM matching, {half} threads", _opensfm_matching(data, exifs, pairs, half, "threading"))

    print("\n=== SUMMARY (seconds per pair, lower is better) ===")
    labels = {
        "A": "raw FLANN 1 thread", "B": f"raw FLANN {n_workers} threads",
        "C": "OpenSfM 1 worker", "D": f"OpenSfM {n_workers} threads (today)",
        "E": f"OpenSfM {n_workers} processes", "F": f"OpenSfM {half} threads",
    }
    for k, v in results.items():
        print(f"  {k}  {labels[k]:32s} {v:7.3f}")
    out = REPO / "tools" / "_gpu_bench_out" / f"match_profile_{Path(a.project).name}_{time.strftime('%Y%m%d_%H%M%S')}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"cpus": os.cpu_count(), "N": n_workers, "results": results}, indent=2))
    print(f"\nSaved: {out}")


if __name__ == "__main__":
    main()
