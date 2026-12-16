# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""CPU matching in worker processes (for PCs without a usable GPU).

One FLANN matcher per worker process instead of one multi-threaded call: the same idea as the OpenSfM
matching workers (measured about 10x on a 24-thread PC, threads alone gave no speed-up). Rules are
COLMAP's: ratio test, angular distance limit, cross check; geometric verification is done afterwards
by the caller (pycolmap.verify_matches), exactly as in the GPU path. Any failure -> caller matches with
pycolmap as before. Off with PARALLAX3D_CPU_MATCH=0."""
import os
import sqlite3
import time
from collections import OrderedDict

import numpy as np

KINV = 1.0 / (512.0 * 512.0)
_CACHE = {}


def _desc(con, ids, name, cache, limit):
    if name in cache:
        cache.move_to_end(name)
        return cache[name]
    r, c, d = con.execute('select rows, cols, data from descriptors where image_id=?', (ids[name],)).fetchone()
    a = np.frombuffer(d, np.uint8).reshape(r, c).astype(np.float32) * (1.0 / 512.0) if r else np.zeros((0, 128), np.float32)
    cache[name] = a
    while len(cache) > limit:
        cache.popitem(last=False)
    return a


def _one_way(a, b, ratio, max_dist, flann_cv):
    """index in b of every row of a that passes COLMAP's tests (-1 otherwise)"""
    out = np.full(len(a), -1, np.int64)
    if len(a) == 0 or len(b) < 2:
        return out
    fm = flann_cv.FlannBasedMatcher(dict(algorithm=1, trees=4), dict(checks=int(os.environ.get("PARALLAX3D_MATCH_CHECKS", "128"))))
    knn = fm.knnMatch(a, b, k=2)
    d = np.array([[m[0].distance, m[1].distance] for m in knn if len(m) == 2], np.float32)
    idx = np.array([m[0].trainIdx for m in knn if len(m) == 2], np.int64)
    rows = np.array([i for i, m in enumerate(knn) if len(m) == 2], np.int64)
    # unit vectors: dot = 1 - d^2 / 2, COLMAP compares the angles
    ang = np.arccos(np.clip(1.0 - d.astype(np.float64) ** 2 / 2.0, -1.0, 1.0))
    ok = (ang[:, 0] <= max_dist) & (ang[:, 0] < ratio * ang[:, 1])
    out[rows[ok]] = idx[ok]
    return out


def match_pair(a, b, ratio=0.8, max_dist=0.7, cross=True):
    import cv2
    m12 = _one_way(a, b, ratio, max_dist, cv2)
    k = np.nonzero(m12 >= 0)[0]
    if cross and len(k):
        m21 = _one_way(b, a, ratio, max_dist, cv2)
        k = k[m21[m12[k]] == k]
    return np.stack([k, m12[k]], 1).astype(np.uint32)


def _worker(args):
    db, chunk, ratio, max_dist, cross, cache_n, cv_threads = args
    import cv2
    try:
        cv2.setNumThreads(int(cv_threads))
    except Exception:  # noqa: BLE001
        pass
    con = sqlite3.connect('file:%s?mode=ro' % db.replace('\\', '/'), uri=True, timeout=60)
    try:
        ids = dict(con.execute('select name, image_id from images').fetchall())
        cache = OrderedDict()
        res = []
        for a, b in chunk:
            m = match_pair(_desc(con, ids, a, cache, cache_n), _desc(con, ids, b, cache, cache_n), ratio, max_dist, cross)
            i1, i2 = ids[a], ids[b]
            if i1 > i2:
                i1, i2 = i2, i1
                m = m[:, ::-1]
            res.append((i1 * 2147483647 + i2, np.ascontiguousarray(m, np.uint32).tobytes(), int(len(m))))
        return res
    finally:
        con.close()


def match_pairs(db, pairs, ratio, max_dist, cross, workers, ram_gb, log):
    """Match all pairs in worker processes and write them to the `matches` table of db.
    Returns the number of raw matches. Raises on any problem (caller falls back)."""
    from concurrent.futures import ProcessPoolExecutor
    con = sqlite3.connect(db)
    nmax = int(con.execute('select max(rows) from keypoints').fetchone()[0] or 0)
    con.close()
    cache_n = int(os.environ.get('PARALLAX3D_MATCH_CACHE_IMAGES', '8'))
    per_worker = 0.4 + (nmax * 128 * 4 / 1e9) * (cache_n + 3)        # GB: descriptors (float) + FLANN index
    nw = int(max(1, min(workers, ram_gb // max(per_worker, 0.1), len(pairs))))
    # neighbouring pairs go to the same worker (they share photos -> the cache works)
    order = list(pairs)                 # walking order from S: the live view fills line by line
    size = max(1, -(-len(order) // (nw * 8)))
    chunks = [order[i:i + size] for i in range(0, len(order), size)]
    log('CPU matching in %d worker processes (%d pairs, up to %d keypoints per photo, ~%.1f GB per worker)'
        % (nw, len(pairs), nmax, per_worker))
    t0 = time.time()
    con = sqlite3.connect(db)
    con.execute('delete from matches')
    con.execute('delete from two_view_geometries')
    con.commit()
    done = nm = 0
    step = max(1, len(pairs) // 10)
    nextlog = step
    try:
        import multiprocessing as mp
        with ProcessPoolExecutor(nw, mp_context=mp.get_context('spawn')) as ex:
            futs = [ex.submit(_worker, (db, c, ratio, max_dist, cross, cache_n, 1)) for c in chunks]
            for f in futs:
                for pid, data, n in f.result():
                    con.execute('insert or replace into matches (pair_id, rows, cols, data) values (?, ?, ?, ?)', (pid, n, 2, data))
                    nm += n
                    done += 1
                con.commit()
                if done >= nextlog and done < len(pairs):
                    el = time.time() - t0
                    log('CPU matching: %d/%d pairs, %.0f s (about %.0f s left)' % (done, len(pairs), el, el / done * (len(pairs) - done)))
                    nextlog += step
    except BaseException:
        try:
            con.rollback(); con.execute('delete from matches'); con.execute('delete from two_view_geometries'); con.commit()
        except Exception:  # noqa: BLE001
            pass
        raise
    finally:
        con.close()
    log('CPU matching: %d pairs in %.0f s (%d worker processes, %d raw matches)' % (len(pairs), time.time() - t0, nw, nm))
    return nm
