# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Structure from Motion with COLMAP (pycolmap) + my own georeferencing.
Output: cameras (K, lens, pose) in the map CRS, sparse tie points, OpenSfM-style
reconstruction.json for the Parallax3D viewers."""
import os
from opendm import layout_paths as _lp
import shutil
import sqlite3
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import cv2

from .common import free_ram_gb, log, warn, Stage, write_json, imread_raw, imwrite, cpu_count, list_images, cuda_colmap
from .camera import make_cam, scaled, angle_axis
from . import geo


class _CpuRestart(Exception):
    """CUDA keypoints failed part-way: start the keypoint step again on the CPU"""


def _gpu_exact_matching(pycolmap, db, pairs, pair_file, mo):
    """T12.19: match every pair on the NVIDIA GPU with exact nearest neighbours and COLMAP's rules
    (ratio test, distance, cross check), then COLMAP's geometric verification. Every keypoint is
    kept and GPU memory stays small (tiles). Off in compute mode CPU or with PARALLAX3D_GPU_MATCH=0.
    The GPU first has to give exactly the CPU reference numbers on test pairs and on a crop of the
    first real pair. Returns (done, reason when not done)."""
    from collections import OrderedDict
    mode = (os.environ.get('PARALLAX3D_GENERAL_ENGINE_MODE') or 'auto').strip().lower()
    if mode == 'cpu' or os.environ.get('PARALLAX3D_GPU_MATCH', '1').strip().lower() in ('0', 'off', 'false', 'no'):
        return False, ''
    # NVIDIA: Numba CUDA (gpu_match). Any other GPU (Intel, AMD), or NVIDIA without Numba: OpenCL
    # (gpu_match_cl). Both give exactly the CPU reference numbers or are not used.
    if not pairs:
        return False, ''
    reasons = []
    backends = []
    try:
        from . import gpu_match as _cuda_be
        if _cuda_be._HAVE_NUMBA and _cuda_be.available():
            backends.append(('CUDA', _cuda_be))
        elif _nvidia_present():
            reasons.append('CUDA: ' + ('Numba CUDA is not installed' if not _cuda_be._HAVE_NUMBA else 'not usable from Python'))
    except Exception as exc:  # noqa: BLE001
        reasons.append('CUDA matcher not loaded: %s' % exc)
    try:
        from . import gpu_match_cl as _cl_be
        if _cl_be.available():
            backends.append(('OpenCL ' + _cl_be.device_name(), _cl_be))
        else:
            reasons.append('OpenCL: no OpenCL GPU found' if _cl_be._HAVE_CL else 'OpenCL: pyopencl is not installed')
    except Exception as exc:  # noqa: BLE001
        reasons.append('OpenCL matcher not loaded: %s' % exc)
    if not backends:
        return False, '; '.join(reasons)
    t0 = time.time()
    con = sqlite3.connect(db)
    try:
        ids = dict(con.execute('select name, image_id from images').fetchall())

        def desc(name):
            r, c, d = con.execute('select rows, cols, data from descriptors where image_id=?', (ids[name],)).fetchone()
            return np.frombuffer(d, np.uint8).reshape(r, c) if r else np.zeros((0, 128), np.uint8)
        gpu_match = None
        why = ''
        for be_name, be in backends:
            ok, w = be.self_check(desc(pairs[0][0]), desc(pairs[0][1]))
            if ok:
                gpu_match = be
                break
            why = (why + '; ' if why else '') + '%s: %s' % (be_name, w)
        if gpu_match is None:
            return False, why
        log('GPU matching on %s' % be_name)
        cache = OrderedDict()

        def dev(name):
            if name in cache:
                cache.move_to_end(name)
                return cache[name]
            d = desc(name)
            cache[name] = (gpu_match.to_device(d) if len(d) else None, len(d))
            while len(cache) > 48:
                cache.popitem(last=False)
            return cache[name]
        con.execute('delete from matches')
        con.execute('delete from two_view_geometries')
        sift = mo.sift
        nm = 0
        step = max(50, len(pairs) // 10)
        t_commit = time.time()          # save finished pairs about once a second, so the live view sees them one by one
        for k, (a, b) in enumerate(pairs):
            (ga, na), (gb, nb) = dev(a), dev(b)
            if na and nb:
                m = gpu_match.match(ga, gb, na, nb, float(sift.max_ratio), float(sift.max_distance), bool(sift.cross_check))
            else:
                m = np.zeros((0, 2), np.uint32)
            i1, i2 = ids[a], ids[b]
            if i1 > i2:
                i1, i2 = i2, i1
                m = m[:, ::-1]
            m = np.ascontiguousarray(m, np.uint32)
            con.execute('insert or replace into matches (pair_id, rows, cols, data) values (?, ?, ?, ?)',
                        (i1 * 2147483647 + i2, int(len(m)), 2, m.tobytes()))
            nm += len(m)
            if time.time() - t_commit >= 1.0:
                con.commit()
                t_commit = time.time()
            if (k + 1) % step == 0 and k + 1 < len(pairs):
                con.commit()
                el = time.time() - t0
                log('GPU matching: %d/%d pairs, %.0f s (about %.0f s left)' % (k + 1, len(pairs), el, el / (k + 1) * (len(pairs) - k - 1)))
        con.commit()
    except Exception as exc:  # noqa: BLE001
        try:
            con.rollback()
            con.execute('delete from matches')
            con.execute('delete from two_view_geometries')
            con.commit()
        except Exception:  # noqa: BLE001
            pass
        return False, 'GPU error: %s: %s' % (type(exc).__name__, str(exc)[:200])
    finally:
        con.close()
    t1 = time.time()
    pycolmap.verify_matches(db, pair_file, pycolmap.TwoViewGeometryOptions())
    log('GPU matching: %d pairs in %.0f s (exact nearest neighbours, every keypoint kept, %d raw matches, %s kernels), '
        'geometric verification %.0f s' % (len(pairs), t1 - t0, nm, gpu_match._MODE.get('mode'), time.time() - t1))
    return True, ''


def _nvidia_present():
    try:
        from .gpu_sgm import nvidia_gpu
        return nvidia_gpu() is not None
    except Exception:  # noqa: BLE001
        return False


def _colmap_cuda_run(cu, args, label, timeout=None):
    """run one CUDA COLMAP command; True when it finished cleanly (C2)"""
    import subprocess
    from .common import cuda_env
    t = time.time()
    try:
        r = subprocess.run([cu['exe']] + [str(a) for a in args], capture_output=True, text=True,
                           env=cuda_env(cu['exe']), timeout=timeout)
    except Exception as exc:  # noqa: BLE001
        warn('CUDA %s failed to start (%s)' % (label, exc))
        return False
    if r.returncode != 0:
        tail = ' | '.join((r.stderr or r.stdout or '').strip().splitlines()[-3:])
        warn('CUDA %s failed (code %s): %s' % (label, r.returncode, tail[:400]))
        return False
    log('CUDA %s: %.0f s on %s' % (label, time.time() - t, cu['gpu']))
    return True


def _keypoint_count(db, names):
    con = sqlite3.connect(db)
    try:
        rows = dict(con.execute('select images.name, keypoints.rows from images join keypoints '
                                'on images.image_id = keypoints.image_id').fetchall())
    finally:
        con.close()
    return sum(1 for n in names if (rows.get(n) or 0) > 0)


class _KeypointFeed:
    """Live 'Found N points ... (photo)' log lines while the keypoints are being found.

    COLMAP saves each photo's keypoints into its database as soon as that photo is done, but
    the engine used to print the per-photo lines only after the whole extraction finished, so
    the screen could not show progress. This watcher reads (never writes) the database about
    once a second and logs one line for each photo that has just been saved. Nothing about the
    extraction changes. The lines after the extraction skip the photos already logged here.
    """

    def __init__(self, db):
        self.db = db
        self.logged = set()
        self._stop = False
        self._t0 = time.time()
        self.thread = None

    def start(self):
        import threading
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        return self

    def stop(self):
        self._stop = True
        if self.thread is not None:
            self.thread.join(timeout=3)

    def _poll(self):
        if not os.path.exists(self.db):
            return
        con = sqlite3.connect(self.db, timeout=0.5)
        try:
            rows = con.execute('select images.name, keypoints.rows from images join keypoints '
                               'on images.image_id = keypoints.image_id').fetchall()
        finally:
            con.close()
        for name, nk in rows:
            if name in self.logged or not nk:
                continue
            self.logged.add(name)
            log('Found %d points in %.2fs (%s)' % (nk, (time.time() - self._t0) / max(1, len(self.logged)), name))

    def _run(self):
        while not self._stop:
            try:
                self._poll()
            except Exception:
                pass
            time.sleep(1.0)


class _CameraFeed:
    """Live 'Camera added' log lines while COLMAP's incremental mapper runs.

    pycolmap.incremental_mapping gives no camera name to its callbacks, but COLMAP's own
    INFO log says which image it registers ("Registering image #ID", "=> Image sees X / Y
    points", or "=> Could not register"). For the duration of the mapping call only, INFO
    logging is switched on and the process stderr (fd 2) is read through a pipe: those lines
    are turned into one named log line per camera, at the moment COLMAP confirms the camera
    (its own callback), and dropped otherwise (they were hidden before: minloglevel 2).
    Warnings / errors and any other stderr text are passed through unchanged. Nothing about
    the mapping itself changes. If the redirect cannot be set up, the callbacks still log
    each added camera, without a name.
    """
    _MARK = b'\x1fP3CAM '

    def __init__(self, db, total):
        import re
        self.total = total
        self.added = 0
        self.ids = {}
        try:
            con = sqlite3.connect(db)
            try:
                self.ids = {int(i): n for i, n in con.execute('select image_id, name from images')}
            finally:
                con.close()
        except Exception:
            self.ids = {}
        self.re_init = re.compile(rb'Registering initial image pair #(\d+) and #(\d+)')
        self.re_img = re.compile(rb'Registering image #(\d+)')
        self.re_sees = re.compile(rb'Image sees (\d+) / (\d+) points')
        self.pending = None      # (image id, sees, of)
        self.pending_init = None  # (id a, id b)
        self.saved = None
        self.thread = None
        self.old = None

    def __enter__(self):
        import threading
        try:
            import pycolmap
            L = pycolmap.logging
            self.old = (L.minloglevel, L.alsologtostderr, L.logtostderr)
            import sys
            sys.stderr.flush()
            r, w = os.pipe()
            self.saved = os.dup(2)
            os.dup2(w, 2)
            os.close(w)
            self.rfd = r
            L.minloglevel = 0
            L.alsologtostderr = True
            self.thread = threading.Thread(target=self._read, daemon=True)
            self.thread.start()
        except Exception:
            self._restore()
        return self

    def __exit__(self, *exc):
        self._restore()
        return False

    def _restore(self):
        try:
            if self.old is not None:
                import pycolmap
                L = pycolmap.logging
                L.minloglevel, L.alsologtostderr, L.logtostderr = self.old
                self.old = None
        except Exception:
            pass
        if self.saved is not None:
            try:
                import sys
                sys.stderr.flush()
            except Exception:
                pass
            os.dup2(self.saved, 2)      # the pipe's last writer is gone -> reader sees EOF
            os.close(self.saved)
            self.saved = None
            if self.thread is not None:
                self.thread.join(5.0)
                self.thread = None
            try:
                os.close(self.rfd)
            except OSError:
                pass

    def mark(self, kind):
        """Called from COLMAP's own callback, i.e. when it has confirmed the registration."""
        if self.saved is not None:
            try:
                os.write(2, self._MARK + kind.encode('ascii') + b'\n')   # ordered after COLMAP's lines
                return
            except OSError:
                pass
        self._emit(kind, None, None)

    def _name(self, i):
        return self.ids.get(int(i)) if i is not None else None

    def _emit(self, kind, ids, sees):
        if kind == 'init':
            for i in (ids or (None, None)):
                self.added += 1
                log('Camera added: %s (%d of %d photos), initial pair'
                    % (self._name(i) or '(name not reported)', self.added, self.total))
        else:
            self.added += 1
            extra = ', sees %d / %d tie points' % sees if sees else ''
            log('Camera added: %s (%d of %d photos)%s'
                % (self._name(ids[0]) if ids else '(name not reported)', self.added, self.total, extra))

    def _line(self, line):
        if line.startswith(self._MARK):
            kind = line[len(self._MARK):].strip().decode('ascii', 'replace')
            if kind == 'init':
                self._emit('init', self.pending_init, None)
                self.pending_init = None
            else:
                p = self.pending
                self._emit('next', (p[0],) if p else None, (p[1], p[2]) if p and p[1] is not None else None)
                self.pending = None
            return
        m = self.re_init.search(line)
        if m:
            self.pending_init = (int(m.group(1)), int(m.group(2)))
        m = self.re_img.search(line)
        if m:
            self.pending = (int(m.group(1)), None, None)
        m = self.re_sees.search(line)
        if m and self.pending:
            self.pending = (self.pending[0], int(m.group(1)), int(m.group(2)))
        if b'Could not register' in line:
            self.pending = None
        # glog INFO lines ("I20261118 ...") were hidden before; everything else goes through as it was
        if not (len(line) > 1 and line[:1] == b'I' and line[1:2].isdigit()):
            try:
                os.write(self.saved, line)
            except Exception:
                pass

    def _read(self):
        buf = b''
        while True:
            try:
                chunk = os.read(self.rfd, 65536)
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                try:
                    self._line(line + b'\n')
                except Exception:
                    pass
        if buf:
            try:
                self._line(buf)
            except Exception:
                pass


def _prepare_image(args):
    src, dst, size = args[:3]
    img = imread_raw(src)
    h, w = img.shape[:2]
    if len(args) > 3 and args[3]:
        # Processing options: keypoint image scale relative to the photo (1 = original size)
        size = None if float(args[3]) >= 1 else max(64, int(round(max(w, h) * float(args[3]))))
    if size and max(w, h) > size:
        s = size / float(max(w, h))
        img = cv2.resize(img, (int(round(w * s)), int(round(h * s))), interpolation=cv2.INTER_AREA)
    imwrite(dst, img, 95)
    return (w, h), img.shape[1::-1]


def _spatial_pairs(names, pos, k=15, seq=2, radius_factor=6.0):
    P = np.array([pos[n][:2] for n in names])
    D = np.linalg.norm(P[:, None] - P[None], axis=2)
    nn = np.sort(D, 1)[:, 1]
    radius = max(radius_factor * float(np.median(nn)), 1.0)
    pairs = set()
    for i in range(len(names)):
        for j in np.argsort(D[i])[1:k + 1]:
            if D[i, j] <= radius:
                pairs.add(tuple(sorted((names[i], names[j]))))
        for j in range(i + 1, min(len(names), i + seq + 1)):
            pairs.add(tuple(sorted((names[i], names[j]))))
    return sorted(pairs)


def _find_lanes(names, pos, turn_deg=40.0, jump=3.0, min_len=3):
    """names in capture order -> list of lanes (lists of names) and the photos left over (short pieces)"""
    P = np.array([pos[n][:2] for n in names], float)
    if len(P) < 4:
        return [], list(names)
    step = np.linalg.norm(np.diff(P, axis=0), axis=1)
    med = float(np.median(step[step > 0])) if np.any(step > 0) else 1.0
    lanes, cur = [], [0]
    for i in range(1, len(P)):
        new = step[i - 1] > jump * med
        if not new and len(cur) >= 2:
            a = P[cur[-1]] - P[cur[-2]]
            b = P[i] - P[cur[-1]]
            na, nb = np.linalg.norm(a), np.linalg.norm(b)
            if na > 0 and nb > 0:
                ang = np.degrees(np.arccos(np.clip(np.dot(a, b) / (na * nb), -1, 1)))
                new = ang > turn_deg
        if new:
            lanes.append(cur)
            cur = [i]
        else:
            cur.append(i)
    lanes.append(cur)
    keep = [l for l in lanes if len(l) >= min_len]
    rest = [names[i] for l in lanes if len(l) < min_len for i in l]
    return [[names[i] for i in l] for l in keep], rest


def _lane_pairs(names, pos, forward=2, nearest=2, ahead=1, info=None):
    """Photo pairs in flight order, starting at the first photo (S) and ending at the last (E).
    names: capture order. Returns the pairs in the order they are matched, or None when no lines are found.

    * along a line: each photo with the next `forward` photos;
    * turns (short pieces between two lines): end of the line before <-> the turn photos <-> start of the next line;
    * next line (side by side): every photo with the photo straight across and the one AHEAD in that line's own
      flight direction (one diagonal only), only where the two lines overlap (no pair beyond 1.5x the line gap);
    * bridge between blocks: line ends that face each other (not consecutive in flight order) get one link each,
      no long diagonals;
    * a photo that is still alone gets its 3 nearest photos."""
    pieces = _find_lanes(names, pos, min_len=1)[0]
    lens = [len(q) for q in pieces if len(q) >= 3]
    if len(lens) < 2:
        return None
    thr = max(3.0, 0.5 * float(np.median(lens)) + 0.01)
    full = [k for k, q in enumerate(pieces) if len(q) >= thr]
    if len(full) < 2:
        return None
    P = {n: np.array(pos[n][:2], float) for n in names}
    dist = lambda a, b: float(np.linalg.norm(P[a] - P[b]))
    # usual distance between neighbouring lines (25th percentile of each pair: photos past the end do not count)
    per = []
    for k1, k2 in zip(full, full[1:]):
        d = [min(dist(n, m) for m in pieces[k2]) for n in pieces[k1]]
        per.append(float(np.percentile(d, 25)))
    gap = float(np.median(per))
    reach = 1.5 * gap
    pairs, seen = [], set()
    deg = {n: 0 for n in names}

    def add(a, b):
        if a != b:
            key = tuple(sorted((a, b)))
            if key not in seen:
                seen.add(key)
                pairs.append(key)
                deg[a] += 1
                deg[b] += 1
    taken = {}
    for k, q in enumerate(pieces):
        for i, n in enumerate(q):                                   # along the line / along the turn
            for j in range(i + 1, min(len(q), i + 1 + forward)):
                add(n, q[j])
        if k + 1 < len(pieces):
            r = pieces[k + 1]
            if k not in full or k + 1 not in full:                  # turn: end of one piece <-> start of the next
                for a in q[-3:]:
                    for b in r[:3]:
                        if dist(a, b) <= 2.0 * reach:               # not across the whole field
                            add(a, b)
            elif dist(q[-1], r[0]) <= 2.0 * reach:                  # direct transfer between two lines
                add(q[-1], r[0])
        if k in full:                                               # lines side by side (next in flight order or not)
            for k2 in full:
                if k2 <= k:
                    continue
                r = pieces[k2]
                for n in q:
                    d = [dist(n, m) for m in r]
                    j = int(np.argmin(d))
                    if d[j] <= reach and taken.get(r[j], 0) < 6:     # a crossing line must not fan out from one photo
                        taken[r[j]] = taken.get(r[j], 0) + 1
                        add(n, r[j])
                        if j + 1 < len(r):
                            add(n, r[j + 1])
    # bridge: facing ends of lines that are not consecutive in flight order (other block)
    ends = [(q[0], pos_k) for pos_k, k in enumerate(full) for q in [pieces[k]]] + \
           [(pieces[k][-1], pos_k) for pos_k, k in enumerate(full)]
    cand = sorted((dist(a, b), a, b, ia, ib) for a, ia in ends for b, ib in ends if a < b and abs(ia - ib) >= 2)
    used = set()
    for d, a, b, ia, ib in cand:
        if d > 1.2 * gap or a in used or b in used:
            continue
        used |= {a, b}
        qa, qb = pieces[full[ia]], pieces[full[ib]]
        add(a, b)
        add(qa[qa.index(a) - 1] if qa.index(a) > 0 else qa[1], b)
        add(a, qb[qb.index(b) - 1] if qb.index(b) > 0 else qb[1])
    # photos still (almost) alone: their 3 nearest photos
    alone = 0
    for n in names:
        if deg[n] < 2:
            alone += 1
            d = sorted((dist(n, m), m) for m in names if m != n)
            for _, m in d[:3]:
                add(n, m)
    if info is not None:
        info.update(lanes=len(full), lane_sizes=[len(pieces[k]) for k in full],
                    extra=sum(len(q) for k, q in enumerate(pieces) if k not in full) + alone)
    return pairs


def _all_pairs(names, seq=None):
    if seq is None or len(names) <= 200:
        return [(names[i], names[j]) for i in range(len(names)) for j in range(i + 1, len(names))]
    return [(names[i], names[j]) for i in range(len(names)) for j in range(i + 1, min(len(names), i + seq + 1))]


# ---------------------------------------------------------------------------
# photo pairs chosen on the Processing options screen (Matching tab)
# ---------------------------------------------------------------------------
def _capture_times(folder, names):
    """EXIF capture time (seconds, comparable within the project) of each photo; None when missing."""
    from PIL import Image
    from datetime import datetime
    out = {}
    for n in names:
        t = None
        try:
            with Image.open(os.path.join(folder, n)) as im:
                sub = im.getexif().get_ifd(0x8769)
                raw = sub.get(36867) or sub.get(36868)
                if raw:
                    t = datetime.strptime(str(raw).strip()[:19], '%Y:%m:%d %H:%M:%S').timestamp()
                    ss = str(sub.get(37521) or '').strip()
                    if ss.isdigit():
                        t += float('0.' + ss)
        except Exception:  # noqa: BLE001
            t = None
        out[n] = t
    return out


def _time_order(names, times):
    """photos in capture order (file name where the time is missing or equal)"""
    return sorted(names, key=lambda n: (times.get(n) is None, times.get(n) or 0.0, n))


def _similarity_pairs(db, names, per_image):
    """Image similarity from the SIFT features already in the database: a small visual
    vocabulary (k-means of a descriptor sample), tf-idf word histograms per photo, and
    for each photo the per_image most similar other photos."""
    con = sqlite3.connect(db)
    idn = dict(con.execute('select image_id, name from images').fetchall())
    rows = con.execute('select image_id, rows, cols, data from descriptors').fetchall()
    con.close()
    rng = np.random.default_rng(0)
    desc = {}
    for iid, nr, nc, blob in rows:
        name = idn.get(iid)
        if name not in names or not nr or blob is None:
            continue
        d = np.frombuffer(blob, np.uint8).reshape(nr, nc)
        if len(d) > 800:
            d = d[rng.choice(len(d), 800, replace=False)]
        desc[name] = d.astype(np.float32)
    usable = [n for n in names if n in desc]
    if len(usable) < 3:
        return []
    sample = np.concatenate([desc[n][:max(1, 40000 // len(usable))] for n in usable])
    k = int(min(256, max(16, len(sample) // 40)))
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.5)
    _, _, centers = cv2.kmeans(sample, k, None, crit, 1, cv2.KMEANS_PP_CENTERS)
    c2 = (centers ** 2).sum(1)
    H = np.zeros((len(usable), k), np.float32)
    for i, n in enumerate(usable):
        d = desc[n]
        dist = c2[None, :] - 2.0 * d @ centers.T
        H[i] = np.bincount(np.argmin(dist, 1), minlength=k)
    df = (H > 0).sum(0)
    H *= np.log(len(usable) / np.maximum(df, 1))[None, :]
    H /= np.maximum(np.linalg.norm(H, axis=1, keepdims=True), 1e-9)
    pairs = set()
    for s0 in range(0, len(usable), 1000):
        S = H[s0:s0 + 1000] @ H.T
        for r in range(S.shape[0]):
            i = s0 + r
            S[r, i] = -1.0
            for j in np.argsort(-S[r])[:per_image]:
                pairs.add(tuple(sorted((usable[i], usable[int(j)]))))
    return sorted(pairs)


def _option_pairs(P, names, pos, exif, folder, db, camera_of):
    """Photo pairs for the Matching options (None = the default GPS pairs)."""
    mode = P.get('pair_mode')
    pnames = [n for n in names if n in pos]
    have_gps = len(pnames) == len(names)
    if mode == 'free':
        if have_gps:
            return _spatial_pairs(pnames, pos, k=30, seq=4, radius_factor=12.0)
        return _all_pairs(names, seq=40)
    if mode != 'custom':
        return None
    pairs = set()
    times = None
    if P.get('pair_use_time') or P.get('pair_multicam_time') or P.get('pair_use_distance'):
        times = _capture_times(folder, names)
    order = _time_order(names, times or {})
    if P.get('pair_use_time'):
        nb = int(P.get('pair_time_neighbours') or 1)
        # within one camera the next photos in time; with several cameras each camera keeps its own sequence
        by_cam = {}
        for n in order:
            by_cam.setdefault(camera_of[n], []).append(n)
        for seq in by_cam.values():
            for i in range(len(seq)):
                for j in range(i + 1, min(len(seq), i + nb + 1)):
                    pairs.add(tuple(sorted((seq[i], seq[j]))))
    if P.get('pair_use_geo') and len(pnames) >= 3:
        from scipy.spatial import Delaunay
        XY = np.array([pos[n][:2] for n in pnames], float)
        try:
            tri = Delaunay(XY)
            for s in tri.simplices:
                for a, b in ((0, 1), (1, 2), (0, 2)):
                    pairs.add(tuple(sorted((pnames[s[a]], pnames[s[b]]))))
        except Exception as exc:  # noqa: BLE001  (all photos on one line: no triangulation)
            warn('triangulation of the photo positions failed (%s); nearest positions used instead' % exc)
            for p in _spatial_pairs(pnames, pos, k=4, seq=0):
                pairs.add(p)
    if int(P.get('pair_gps_k') or 0) > 0 and len(pnames) >= 2:
        # the k nearest photo positions (within the usual distance limit), no sequence pairs here
        for p in _spatial_pairs(pnames, pos, k=int(P['pair_gps_k']), seq=0):
            pairs.add(p)
    if P.get('pair_use_distance') and float(P.get('pair_rel_distance') or 0) > 0 and len(pnames) >= 2:
        po = [n for n in order if n in pos]
        steps = [np.linalg.norm(np.subtract(pos[a][:2], pos[b][:2])) for a, b in zip(po, po[1:])]
        step = float(np.median(steps)) if steps else 0.0
        lim = float(P['pair_rel_distance']) * step
        if lim > 0:
            from scipy.spatial import cKDTree
            XY = np.array([pos[n][:2] for n in pnames], float)
            for i, j in cKDTree(XY).query_pairs(lim):
                pairs.add(tuple(sorted((pnames[i], pnames[j]))))
    if int(P.get('pair_similarity') or 0) > 0:
        for p in _similarity_pairs(db, set(names), int(P['pair_similarity'])):
            pairs.add(p)
    if P.get('pair_multicam_time') and times and len(set(camera_of.values())) > 1:
        by_cam = {}
        for n in names:
            if times.get(n) is not None:
                by_cam.setdefault(camera_of[n], []).append(n)
        cams = list(by_cam)
        for ci, a_cam in enumerate(cams):
            for b_cam in cams[ci + 1:]:
                tb = np.array([times[m] for m in by_cam[b_cam]])
                for n in by_cam[a_cam]:
                    j = int(np.argmin(np.abs(tb - times[n])))
                    if abs(tb[j] - times[n]) <= 2.0:
                        pairs.add(tuple(sorted((n, by_cam[b_cam][j]))))
    pairs = {p for p in pairs if p[0] != p[1]}
    if not pairs:
        warn('the custom matching options gave no photo pairs; the default GPS pairs are used')
        return None
    return sorted(pairs)


def _add_two_view_points(pycolmap, rec, db, img_dir, sfm_dir, threads):
    """Second triangulation pass on the solved cameras (COLMAP point_triangulator).

    Cameras and lens values stay exactly as solved (refine_intrinsics=False, poses fixed);
    the verified matches that the incremental solve left unused are triangulated, including
    tracks seen in only two photos, which the incremental solve ignores. The usual checks still
    apply to every new point: triangulation angle >= 1.5 deg, reprojection error <= 4 px,
    and the point bundle adjustment / filtering of COLMAP.
    Measured on 8 overlapping Village photos (1500 px): tie points 7,594 -> 17,249, cameras
    unchanged (0 change), 0.4 s. Any failure keeps the first solution."""
    try:
        def _counts(r):
            tl = np.array([p.track.length() for p in r.points3D.values()]) if r.num_points3D() else np.zeros(0, int)
            return len(tl), int((tl == 2).sum()), int(tl.sum())
        n0, two0, obs0 = _counts(rec)
        t = time.time()
        keep_dir = os.path.join(sfm_dir, 'model_first_pass')
        out_dir = os.path.join(sfm_dir, 'retriangulated')
        for d in (keep_dir, out_dir):
            if os.path.isdir(d):
                shutil.rmtree(d)
            os.makedirs(d)
        rec.write(keep_dir)                       # the first solution, kept for comparison / fallback
        work = pycolmap.Reconstruction(keep_dir)
        o = pycolmap.IncrementalPipelineOptions()
        o.num_threads = threads
        try:
            o.ba_refine_principal_point = False
        except Exception:
            pass
        o.triangulation.ignore_two_view_tracks = False
        new = pycolmap.triangulate_points(work, db, img_dir, out_dir, clear_points=False,
                                          options=o, refine_intrinsics=False)
        if new is None or new.num_reg_images() != rec.num_reg_images() or new.num_points3D() < n0:
            warn('two-photo tie points: second triangulation gave an unexpected result; first solution kept')
            return rec
        try:
            new.extract_colors_for_all_images(img_dir)
        except Exception:
            pass
        n1, two1, obs1 = _counts(new)
        log('Two-photo tie points: %d -> %d tie points (%d seen in only two photos), observations %d -> %d, '
            'reprojection %.3f -> %.3f px, cameras unchanged, %.1f s'
            % (n0, n1, two1, obs0, obs1, rec.compute_mean_reprojection_error(),
               new.compute_mean_reprojection_error(), time.time() - t))
        return new
    except Exception as exc:  # noqa: BLE001
        warn('two-photo tie points not added (%s); first solution kept' % exc)
        return rec


BROWN_FIXED_IDX = [2, 3, 9, 10, 11]   # FULL_OPENCV params held: cx, cy, k4, k5, k6 -> Brown k1 k2 k3 p1 p2
# T12.8 (cloud, 26 Nov 2026): Ceres stops when one iteration lowers the cost by less than 1e-6 (relative)
# instead of running on to the gradient limit. SODA 30 photos (RTK), the four passes after the camera
# solve (lens, keypoint refinement, GPS): 476 -> 230 s, reprojection 0.1261 px both, GPS fit
# 1.41 / 0.89 cm both, cameras 0.08 mm and 0.0001 deg from the old result, lens equal to 5 decimals.
REFINE_FUNCTION_TOLERANCE = 1e-6


def _lens_ba(pycolmap, rec, threads, pyceres=None):
    o = pycolmap.BundleAdjustmentOptions()
    o.refine_focal_length = True
    o.refine_principal_point = False
    o.refine_extra_params = True
    o.ceres.solver_options.max_num_iterations = 100
    o.ceres.solver_options.num_threads = threads
    o.ceres.solver_options.function_tolerance = REFINE_FUNCTION_TOLERANCE
    if pyceres is None:
        pycolmap.bundle_adjustment(rec, o)
        return
    cfg = pycolmap.BundleAdjustmentConfig()
    for fid in rec.reg_frame_ids():
        cfg.add_image(fid)
    ba = pycolmap.create_default_ceres_bundle_adjuster(o, cfg, rec)
    prob = ba.problem
    for cid in rec.cameras:
        blk = rec.cameras[cid].params
        if prob.has_parameter_block(blk):
            prob.set_manifold(blk, pyceres.SubsetManifold(12, BROWN_FIXED_IDX))
    ba.solve()


def _brown_refine(pycolmap, rec, sfm_dir, threads):
    """Final lens / outlier refinement of the solved model (Stage 3, test V8b).

    The OPENCV lens (k1 k2 p1 p2) left a residual pattern that follows the radius on Village
    (+0.36 px centre, -0.13 mid, -0.38 edge). The camera becomes FULL_OPENCV with k4 k5 k6 and the
    principal point held fixed = the Brown model reference software uses (k1 k2 k3 p1 p2); then bundle adjustment,
    remove observations above 2 px, adjust, remove above 1 px, adjust.
    Village (cloud and the user's PC): 3+ point error 0.836 -> 0.578 px full-res, GPS RMS
    0.130 / 0.032 -> 0.079 / 0.027 m, 761k -> 748k tie points, about 4 min.
    Without pyceres (needed to hold k4-k6) only one more global adjustment with the OPENCV lens runs.
    Any failure or an implausible result keeps the previous solution."""
    info = dict(applied=False)
    t = time.time()
    try:
        models = {str(c.model_name).upper() for c in rec.cameras.values()}
        if models != {'OPENCV'}:
            info['reason'] = 'camera model %s (only the normal OPENCV lens is refined)' % ','.join(sorted(models))
            log('Lens refinement skipped: %s' % info['reason'])
            return rec, info
        keep_dir = os.path.join(sfm_dir, 'model_before_lens')
        if os.path.isdir(keep_dir):
            shutil.rmtree(keep_dir)
        os.makedirs(keep_dir)
        rec.write(keep_dir)
        n0, pts0 = rec.num_reg_images(), rec.num_points3D()
        e0 = float(rec.compute_mean_reprojection_error())
        f0 = {cid: float(c.params[0]) for cid, c in rec.cameras.items()}
        try:
            import pyceres
        except Exception as exc:  # noqa: BLE001
            warn('Brown lens refinement needs pyceres (%s); one more global adjustment with the current lens instead' % exc)
            _lens_ba(pycolmap, rec, threads)
            info.update(applied=True, model='OPENCV', note='pyceres missing', seconds=round(time.time() - t, 1),
                        reprojection_px=(e0, float(rec.compute_mean_reprojection_error())))
            log('Final global adjustment: reprojection %.3f -> %.3f px, %.0f s' % (e0, info['reprojection_px'][1], time.time() - t))
            return rec, info
        for cid in list(rec.cameras):
            c = rec.cameras[cid]
            p = [float(v) for v in c.params]
            nc = pycolmap.Camera.create_from_model_name(c.camera_id, 'FULL_OPENCV', p[0], c.width, c.height)
            nc.params = p[:8] + [0.0, 0.0, 0.0, 0.0]
            rec.cameras[cid] = nc
        _lens_ba(pycolmap, rec, threads, pyceres)
        om = pycolmap.ObservationManager(rec)
        removed = om.filter_all_points3D(2.0, 1.5)
        _lens_ba(pycolmap, rec, threads, pyceres)
        removed += pycolmap.ObservationManager(rec).filter_all_points3D(1.0, 1.5)
        _lens_ba(pycolmap, rec, threads, pyceres)
        e1 = float(rec.compute_mean_reprojection_error())
        bad = []
        if rec.num_reg_images() != n0:
            bad.append('photos %d -> %d' % (n0, rec.num_reg_images()))
        if rec.num_points3D() < 0.8 * pts0:
            bad.append('tie points %d -> %d' % (pts0, rec.num_points3D()))
        for cid, c in rec.cameras.items():
            q = [float(v) for v in c.params]
            if abs(q[0] / f0[cid] - 1) > 0.05 or max(abs(v) for v in q[4:9]) > 2.0 or any(abs(v) > 1e-9 for v in q[9:12]):
                bad.append('implausible lens %s' % [round(v, 5) for v in q])
        if not (e1 < e0) or bad:
            warn('Brown lens refinement not kept (%s); previous solution kept' % ('; '.join(bad) or 'error did not drop'))
            info['reason'] = '; '.join(bad) or 'error did not drop'
            return pycolmap.Reconstruction(keep_dir), info
        c = rec.cameras[next(iter(rec.cameras))]
        info.update(applied=True, model='BROWN (k1 k2 k3 p1 p2)', observations_removed=int(removed),
                    tie_points=(pts0, rec.num_points3D()), reprojection_px=(e0, e1),
                    k3=float(c.params[8]), seconds=round(time.time() - t, 1))
        log('Brown lens refinement: reprojection %.3f -> %.3f px (working size), k3 %.4f, %d observations above '
            '2 px / 1 px removed, tie points %d -> %d, %.0f s'
            % (e0, e1, float(c.params[8]), removed, pts0, rec.num_points3D(), time.time() - t))
        return rec, info
    except Exception as exc:  # noqa: BLE001
        warn('Brown lens refinement failed (%s); previous solution kept' % exc)
        info['reason'] = str(exc)
        try:
            return pycolmap.Reconstruction(os.path.join(sfm_dir, 'model_before_lens')), info
        except Exception:  # noqa: BLE001
            return rec, info


def _keypoint_refine(pycolmap, rec, db, img_dir, sfm_dir, threads, min_ncc=0.7, half=5, max_shift=2.5):
    """Sub-pixel keypoint refinement of the solved model (Stage 3, test T3.4).

    SIFT finds the same ground point at slightly different spots in each photo, so the error grows
    with the number of photos a point is seen in (Cadastre: 2 photos 0.28 px, 6+ photos 0.52 px).
    For every tie point the observation with the smallest keypoint (the sharpest) is the reference.
    An 11 x 11 patch around it is mapped into each other photo of the point through the local plane
    of the point (facing the reference camera; solved poses and lens) and aligned there to sub-pixel
    (Lucas-Kanade on normalised intensities, translation only). Kept when it converges within 2.5 px
    with a match score (NCC) of at least 0.7; otherwise the keypoint stays. Then bundle adjustment,
    remove > 1 px, adjust (same as the end of the lens refinement).
    Measured with fresh errors on the same cameras (cloud, 25 Nov 2026), 3+ photo points, full-res:
    Cadastre 0.475 -> 0.396 px, Village 0.573 -> 0.484 px (all points 0.435 -> 0.359), tie points
    -0.2 %, Village PPK GPS fit unchanged (0.0797 / 0.0287 -> 0.0796 / 0.0289 m), a few minutes.
    Any failure or a worse result keeps the previous solution."""
    info = dict(applied=False)
    t0 = time.time()
    keep_dir = os.path.join(sfm_dir, 'model_before_keypoints')
    try:
        from collections import OrderedDict
        if os.path.isdir(keep_dir):
            shutil.rmtree(keep_dir)
        os.makedirs(keep_dir)
        rec.write(keep_dir)
        rec.update_point_3d_errors()
        n0, pts0, e0 = rec.num_reg_images(), rec.num_points3D(), float(rec.compute_mean_reprojection_error())
        f0 = {cid: float(c.params[0]) for cid, c in rec.cameras.items()}
        SC = {}
        con = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
        try:
            for i, r_, c_, d in con.execute('select image_id, rows, cols, data from keypoints'):
                a = np.frombuffer(d, np.float32).reshape(r_, c_)
                SC[i] = np.sqrt(np.abs(a[:, 2] * a[:, 5] - a[:, 3] * a[:, 4])) if c_ >= 6 else (a[:, 2] if c_ >= 3 else np.zeros(r_))
        finally:
            con.close()
        ids = [i for i in rec.reg_image_ids()]
        RAW = {}
        for i in ids:
            g = cv2.imread(os.path.join(img_dir, rec.images[i].name), cv2.IMREAD_GRAYSCALE)
            if g is None:
                raise RuntimeError('working photo missing: %s' % rec.images[i].name)
            RAW[i] = g
        cache = OrderedDict()

        def fimg(i):
            if i not in cache:
                g = RAW[i].astype(np.float32)
                cache[i] = (g, cv2.Scharr(g, cv2.CV_32F, 1, 0) / 32.0, cv2.Scharr(g, cv2.CV_32F, 0, 1) / 32.0)
                while len(cache) > 6:
                    cache.popitem(last=False)
            cache.move_to_end(i)
            return cache[i]

        def rmp(img, x, y):
            x = np.asarray(x, np.float32).ravel(); y = np.asarray(y, np.float32).ravel(); n = len(x)
            W = 128; rows = (n + W - 1) // W; pad = rows * W - n
            xx = np.r_[x, np.zeros(pad, np.float32)].reshape(rows, W); yy = np.r_[y, np.zeros(pad, np.float32)].reshape(rows, W)
            out = np.empty((rows, W), np.float32)
            for r0 in range(0, rows, 30000):
                out[r0:r0 + 30000] = cv2.remap(img, xx[r0:r0 + 30000], yy[r0:r0 + 30000], cv2.INTER_LINEAR,
                                               borderMode=cv2.BORDER_REPLICATE)
            return out.ravel()[:n]

        CAM = {i: rec.cameras[rec.images[i].camera_id] for i in ids}
        RW = {i: rec.images[i].cam_from_world().rotation.matrix() for i in ids}
        TW = {i: np.asarray(rec.images[i].cam_from_world().translation) for i in ids}
        CEN = {i: np.asarray(rec.images[i].projection_center()) for i in ids}
        # T3.7 (cloud, 27 Nov 2026): when the cameras look down (their viewing directions agree), each patch is
        # warped through the ground plane (normal = the cameras' average 'up') instead of a plane facing the
        # reference photo, which is tilted up to ~50 deg from the ground for points seen from another strip.
        # SODA 30 photos: full-size error 0.275 -> 0.235 px (8-photo points 0.49 -> 0.36 px), 4 % more
        # observations aligned, same GPS fit (0.7 / 0.6 / 0.9 cm), cameras and time. Oblique / round flights:
        # cameras do not agree on 'down', so the old plane is kept.
        vdir = np.array([RW[i][2] for i in ids]); mdir = vdir.mean(0)
        UP = -mdir / np.linalg.norm(mdir) if np.linalg.norm(mdir) > 0.8 else None
        jobs = []
        for pid, p in rec.points3D.items():
            els = [(e.image_id, e.point2D_idx) for e in p.track.elements]
            ref = min(els, key=lambda e: SC[e[0]][e[1]] if e[0] in SC and e[1] < len(SC[e[0]]) else 1e9)
            for e in els:
                if e != ref:
                    jobs.append((pid, ref[0], ref[1], e[0], e[1]))
        jobs = np.array(jobs, np.int64).reshape(-1, 5)
        gy_, gx_ = np.mgrid[-half:half + 1, -half:half + 1]
        G = np.c_[gx_.ravel(), gy_.ravel()].astype(np.float64); K = len(G)
        newxy = np.full((len(jobs), 2), np.nan)
        # T12.10 (26 Nov 2026): groups sorted by target photo, then reference photo; each CPU thread takes one
        # target photo (its image + gradients made once) and aligns every reference patch into it. The maths
        # per group is unchanged - SODA 30 photos gave the same 560,668 aligned observations, 0.1261 px and
        # the same cameras (0.0 mm) - only the work is spread over the threads.
        order = np.lexsort((jobs[:, 1], jobs[:, 3])); js = jobs[order]
        keys = js[:, 3] * 1000000 + js[:, 1]
        starts = np.r_[0, np.where(np.diff(keys))[0] + 1, len(js)]
        by_target = {}
        for a0, b0 in zip(starts[:-1], starts[1:]):
            by_target.setdefault(int(js[a0, 3]), []).append((int(a0), int(b0)))

        def _target(ti):
            It = RAW[ti].astype(np.float32)
            Gx = cv2.Scharr(It, cv2.CV_32F, 1, 0) / 32.0
            Gy = cv2.Scharr(It, cv2.CV_32F, 0, 1) / 32.0
            for a0, b0 in by_target[ti]:
                _group(a0, b0, It, Gx, Gy)

        def _group(a0, b0, It, Gx, Gy):
            J = js[a0:b0]; ri, ti = int(J[0, 1]), int(J[0, 3]); n = len(J)
            refxy = np.array([rec.images[ri].points2D[int(k)].xy for k in J[:, 2]])
            X = np.array([rec.points3D[int(k)].xyz for k in J[:, 0]])
            if UP is not None:
                nrm = np.repeat(UP[None], n, 0)
            else:
                nrm = CEN[ri] - X; nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
            Pp = (refxy[:, None, :] + G[None]).reshape(-1, 2)
            rays = np.c_[CAM[ri].cam_from_img(Pp), np.ones(len(Pp))] @ RW[ri]
            nr = np.repeat(nrm, K, 0); Xr = np.repeat(X, K, 0)
            tt = np.einsum('ij,ij->i', nr, Xr - CEN[ri]) / np.einsum('ij,ij->i', nr, rays)
            Xc = (CEN[ri] + rays * tt[:, None]) @ RW[ti].T + TW[ti]
            front = Xc[:, 2] > 0
            Q = np.full((len(Xc), 2), np.nan)
            if front.any():
                Q[front] = CAM[ti].img_from_cam(Xc[front])
            Q = Q.reshape(n, K, 2)
            Ir = RAW[ri].astype(np.float32)
            T = rmp(Ir, Pp[:, 0] - 0.5, Pp[:, 1] - 0.5).reshape(n, K)
            T = T - T.mean(1, keepdims=True); Tn = T / (np.linalg.norm(T, axis=1, keepdims=True) + 1e-6)
            Hh, Ww = It.shape
            fin = np.isfinite(Q).all((1, 2))
            Qs = np.where(fin[:, None, None], Q, 0.0)
            inside = fin & front.reshape(n, K).all(1) & (Qs[..., 0].min(1) > 3) & (Qs[..., 1].min(1) > 3) \
                & (Qs[..., 0].max(1) < Ww - 4) & (Qs[..., 1].max(1) < Hh - 4)
            s = np.zeros((n, 2))
            for _ in range(8):
                QQ = (Qs + s[:, None, :]).reshape(-1, 2)
                mx, my = QQ[:, 0] - 0.5, QQ[:, 1] - 0.5
                I = rmp(It, mx, my).reshape(n, K); Ix = rmp(Gx, mx, my).reshape(n, K); Iy = rmp(Gy, mx, my).reshape(n, K)
                Im = I - I.mean(1, keepdims=True); isd = np.linalg.norm(Im, axis=1, keepdims=True) + 1e-6
                res = Im / isd - Tn
                Jx = (Ix - Ix.mean(1, keepdims=True)) / isd; Jy = (Iy - Iy.mean(1, keepdims=True)) / isd
                a11 = (Jx * Jx).sum(1); a12 = (Jx * Jy).sum(1); a22 = (Jy * Jy).sum(1)
                b1 = -(Jx * res).sum(1); b2 = -(Jy * res).sum(1)
                det = a11 * a22 - a12 * a12; det = np.where(np.abs(det) < 1e-12, np.inf, det)
                ds = np.clip(np.c_[(a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det], -1, 1)
                s += ds
                if np.abs(ds).max() < 0.01:
                    break
            QQ = (Qs + s[:, None, :]).reshape(-1, 2)
            I = rmp(It, QQ[:, 0] - 0.5, QQ[:, 1] - 0.5).reshape(n, K)
            Im = I - I.mean(1, keepdims=True)
            ncc = (Im / (np.linalg.norm(Im, axis=1, keepdims=True) + 1e-6) * Tn).sum(1)
            centre = Qs[:, K // 2, :] + s
            tgt = np.array([rec.images[ti].points2D[int(k)].xy for k in J[:, 4]])
            moved = np.linalg.norm(centre - tgt, axis=1)
            acc = inside & (np.linalg.norm(s, axis=1) < max_shift) & (ncc >= min_ncc) & (moved < max_shift + 1.0)
            newxy[order[a0:b0][acc]] = centre[acc]
        with ThreadPoolExecutor(max(1, int(threads))) as _ex:
            list(_ex.map(_target, sorted(by_target)))
        cache.clear(); RAW.clear()
        accm = np.isfinite(newxy).all(1)
        for k in np.where(accm)[0]:
            rec.images[int(jobs[k, 3])].points2D[int(jobs[k, 4])].xy = newxy[k]
        full_opencv = all(str(c.model_name).upper() == 'FULL_OPENCV' for c in rec.cameras.values())
        try:
            import pyceres
        except Exception:  # noqa: BLE001
            pyceres = None
        pc = pyceres if full_opencv else None
        if full_opencv and pc is None:
            raise RuntimeError('pyceres missing (needed to keep the Brown lens fixed parameters)')
        _lens_ba(pycolmap, rec, threads, pc)
        removed = pycolmap.ObservationManager(rec).filter_all_points3D(1.0, 1.5)
        _lens_ba(pycolmap, rec, threads, pc)
        rec.update_point_3d_errors()
        e1 = float(rec.compute_mean_reprojection_error())
        bad = []
        if rec.num_reg_images() != n0:
            bad.append('photos %d -> %d' % (n0, rec.num_reg_images()))
        if rec.num_points3D() < 0.95 * pts0:
            bad.append('tie points %d -> %d' % (pts0, rec.num_points3D()))
        for cid, c in rec.cameras.items():
            if abs(float(c.params[0]) / f0[cid] - 1) > 0.02:
                bad.append('focal changed %.4f -> %.4f' % (f0[cid], float(c.params[0])))
        if not (e1 < e0) or bad:
            warn('Keypoint refinement not kept (%s); previous solution kept' % ('; '.join(bad) or 'error did not drop'))
            info['reason'] = '; '.join(bad) or 'error did not drop'
            return pycolmap.Reconstruction(keep_dir), info
        info.update(applied=True, observations_moved=int(accm.sum()), observations_tried=int(len(jobs)),
                    observations_removed=int(removed), tie_points=(pts0, rec.num_points3D()),
                    reprojection_px=(e0, e1), min_ncc=min_ncc, patch=2 * half + 1, seconds=round(time.time() - t0, 1),
                    ground_plane=UP is not None)
        log('Keypoint refinement: %d of %d observations aligned to sub-pixel, reprojection %.3f -> %.3f px '
            '(working size), tie points %d -> %d, %.0f s%s'
            % (accm.sum(), len(jobs), e0, e1, pts0, rec.num_points3D(), time.time() - t0,
               ', patches follow the ground' if UP is not None else ''))
        return rec, info
    except Exception as exc:  # noqa: BLE001
        warn('Keypoint refinement failed (%s); previous solution kept' % exc)
        info['reason'] = str(exc)
        try:
            return pycolmap.Reconstruction(keep_dir), info
        except Exception:  # noqa: BLE001
            return rec, info


def _gps_fit(rec, pos):
    """RMS (xy, z) of the photo GPS after the best similarity fit of the camera centres (inliers only)."""
    names = [im.name for im in rec.images.values() if im.has_pose and im.name in pos and np.all(np.isfinite(pos[im.name]))]
    if len(names) < 5:
        return None
    by = {im.name: im for im in rec.images.values()}
    A = np.array([by[n].projection_center() for n in names]); B = np.array([pos[n] for n in names], float)
    _s, _R, _t, inl, res = geo.robust_similarity(A, B)
    return float(np.sqrt((res[inl, :2] ** 2).sum(1).mean())), float(np.sqrt((res[inl, 2] ** 2).mean()))


def _gps_report(names, res, inl, out_dir, gps_xyz=None):
    """Per-photo GPS residuals after georeferencing (Stage 5, 5d): gps_residuals.csv + gps_summary.json.

    res = solved camera centre (map) - photo GPS, per photo, metres. Also splits the horizontal
    residual into along / across the flight direction (photo order); a mean along-track offset is
    the GPS - shutter time delay (Village: +3.5 cm in every flight direction)."""
    try:
        names = list(names); res = np.asarray(res, float); inl = np.asarray(inl, bool)
        if len(names) < 3:
            return None
        order = sorted(range(len(names)), key=lambda i: names[i])
        r = res[order]; ok = inl[order]; nm = [names[i] for i in order]
        along = across = None
        if gps_xyz is not None and len(nm) >= 5:      # flight direction from the GPS track (photos in name order)
            G = np.asarray(gps_xyz, float)[order]
            v = np.gradient(G[:, :2], axis=0); sp = np.linalg.norm(v, axis=1); u = v / np.maximum(sp[:, None], 1e-9)
            along = (r[:, :2] * u).sum(1); across = r[:, 0] * (-u[:, 1]) + r[:, 1] * u[:, 0]
            straight = ok & (sp < 2.0 * np.median(sp)) & (sp > 0)
        d3 = np.linalg.norm(r, axis=1)
        thr = float(max(1.0, 3.0 * 1.4826 * np.median(d3[ok]))) if ok.any() else None
        with open(os.path.join(out_dir, 'gps_residuals.csv'), 'w') as f:
            f.write('image,dx_m,dy_m,dz_m,horizontal_m,d3_m,used,reason\n')
            for i, n in enumerate(nm):
                reason = '' if ok[i] else ('GPS_OUTLIER: %.2f m from the solved camera (limit %.2f m)' % (d3[i], thr or 0))
                f.write('%s,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%s\n' % (n, r[i, 0], r[i, 1], r[i, 2], float(np.hypot(r[i, 0], r[i, 1])),
                                                              d3[i], int(ok[i]), reason))
        ri = r[ok] if ok.any() else r
        summ = dict(photos=len(nm), used=int(ok.sum()), outliers=[n for n, k in zip(nm, ok) if not k],
                    outlier_limit_m=thr,
                    mean_m=[float(v) for v in ri.mean(0)],
                    rms_x_m=float(np.sqrt((ri[:, 0] ** 2).mean())), rms_y_m=float(np.sqrt((ri[:, 1] ** 2).mean())),
                    rms_z_m=float(np.sqrt((ri[:, 2] ** 2).mean())),
                    rms_horizontal_m=float(np.sqrt((ri[:, :2] ** 2).sum(1).mean())),
                    rms_3d_m=float(np.sqrt((ri ** 2).sum(1).mean())))
        if along is not None and straight.sum() >= 5:
            summ.update(along_track_mean_m=float(along[straight].mean()), across_track_mean_m=float(across[straight].mean()),
                        along_track_rms_m=float(np.sqrt((along[straight] ** 2).mean())),
                        across_track_rms_m=float(np.sqrt((across[straight] ** 2).mean())))
        write_json(os.path.join(out_dir, 'gps_summary.json'), summ)
        log('GPS report: %d photos, %d used, RMS x %.3f y %.3f z %.3f m%s'
            % (summ['photos'], summ['used'], summ['rms_x_m'], summ['rms_y_m'], summ['rms_z_m'],
               ('; outliers: ' + ', '.join(summ['outliers'])) if summ['outliers'] else ''))
        return summ
    except Exception as exc:  # noqa: BLE001
        warn('GPS report not written (%s)' % exc)
        return None


def _gps_time_offset(rec, pos, folder):
    """GPS - shutter time delay (Stage 5, test 5g): one delay per project, estimated from the solved cameras.

    The photo GPS is the drone position a moment before/after the shutter, so the solved cameras sit
    ahead of (or behind) the GPS along the flight. Delay = least squares of the along-track residual
    against the flight speed (EXIF capture times); without times, one constant along-track distance.
    Measured (cloud, 25 Nov 2026): Village 3.3 ms -> GPS fit xy 7.9 -> 7.1 cm; Cadastre 0.16 s ->
    1.75 -> 1.13 m; Building (slow flight) no gain -> not applied. Applied only if the horizontal
    GPS fit improves by at least 5 %. Returns (corrected pos, info)."""
    info = dict(applied=False)
    try:
        names = sorted(im.name for im in rec.images.values() if im.has_pose and im.name in pos and np.all(np.isfinite(pos[im.name])))
        if len(names) < 8:
            info['reason'] = 'fewer than 8 photos with GPS'
            return pos, info
        by = {im.name: im for im in rec.images.values()}
        times = _capture_times(folder, names)
        t = np.array([times[n] if times.get(n) is not None else np.nan for n in names])
        use_time = bool(np.isfinite(t).all() and len(set(np.round(t, 3))) == len(t))
        order = np.argsort(t) if use_time else np.arange(len(names))
        names = [names[i] for i in order]
        tt = t[order]
        C = np.array([by[n].projection_center() for n in names]); B = np.array([pos[n] for n in names], float)
        vel = np.gradient(B[:, :2], axis=0)
        if use_time:
            vel = vel / np.maximum(np.gradient(tt)[:, None], 1e-3)
        sp = np.linalg.norm(vel, axis=1); u = vel / np.maximum(sp[:, None], 1e-9)
        straight = (sp > 0) & (sp < 2 * np.median(sp))
        step = vel if use_time else u

        def fit(Bc):
            _s, _R, _tr, inl, res = geo.robust_similarity(C, Bc)
            return inl, res
        inl, res = fit(B)
        xy0 = float(np.sqrt((res[inl, :2] ** 2).sum(1).mean()))
        k = 0.0
        Bc = B
        for _ in range(6):
            inl, res = fit(Bc)
            m = inl & straight
            if m.sum() < 5:
                break
            al = (res[:, :2] * u).sum(1)
            k += float(np.sum(al[m] * sp[m]) / np.sum(sp[m] ** 2)) if use_time else float(np.mean(al[m]))
            Bc = B + k * np.c_[step, np.zeros(len(step))]
        inl, res = fit(Bc)
        xy1 = float(np.sqrt((res[inl, :2] ** 2).sum(1).mean()))
        info.update(model='time delay (s)' if use_time else 'along-track distance (m)', value=k, gps_fit_xy_m=(xy0, xy1))
        if not xy1 <= 0.95 * xy0:
            info['reason'] = 'GPS fit xy %.3f -> %.3f m (less than 5 %% better)' % (xy0, xy1)
            log('GPS time delay not applied (%s)' % info['reason'])
            return pos, info
        new = dict(pos)
        for n, b in zip(names, Bc):
            new[n] = (float(b[0]), float(b[1]), float(b[2]))
        info['applied'] = True
        log('GPS time delay: %s %.4f, GPS fit xy %.3f -> %.3f m (%d photos)' % (info['model'], k, xy0, xy1, len(names)))
        return new, info
    except Exception as exc:  # noqa: BLE001
        warn('GPS time delay not estimated (%s)' % exc)
        info['reason'] = str(exc)
        return pos, info


def _gps_accuracy(folder, names):
    """Per-photo GPS accuracy (m) written by the drone in XMP (e.g. GPSXYAccuracy / GPSZAccuracy, RtkStdLon /
    RtkStdLat / RtkStdHgt). Returns {name: (xy, z)} for photos that have it."""
    import re
    out = {}
    pats = [(r'GPSXYAccuracy="([0-9.eE+-]+)"', r'GPSZAccuracy="([0-9.eE+-]+)"'),
            (r'RtkStdLon="([0-9.eE+-]+)"', r'RtkStdHgt="([0-9.eE+-]+)"')]
    for n in names:
        try:
            with open(os.path.join(folder, n), 'rb') as f:
                d = f.read(262144)
            i = d.find(b'<x:xmpmeta')
            if i < 0:
                continue
            x = d[i:d.find(b'</x:xmpmeta>', i) + 12].decode('utf8', 'ignore')
            for pxy, pz in pats:
                mxy, mz = re.search(pxy, x), re.search(pz, x)
                if mxy and mz:
                    xy = float(mxy.group(1))
                    if 'RtkStdLon' in pxy:
                        mlat = re.search(r'RtkStdLat="([0-9.eE+-]+)"', x)
                        if mlat:
                            xy = float(np.hypot(xy, float(mlat.group(1)))) / np.sqrt(2)
                    out[n] = (xy, float(mz.group(1)))
                    break
        except Exception:  # noqa: BLE001
            continue
    return out


def _gps_prior_adjust(pycolmap, rec, pos, sfm_dir, threads, accuracy=None):
    """Bundle adjustment with the photo GPS inside it as a weak, robust prior (Stage 5, tests 5a/5b).

    Before, GPS was only used afterwards (similarity fit), so on a flat straight-down flight the
    solver stopped in a flat valley. Each photo's GPS position is now a prior with sigma = how far
    the photo GPS scatters around the solved cameras (robust similarity fit RMS, xy and z separately,
    at least 1 cm), Cauchy loss so a badly wrong GPS (Cadastre IMG_0441, 60 m) cannot pull the model.
    Sigma per photo = the drone's own GPS accuracy from XMP when written (5h), else the scatter.
    Measured on the saved models (cloud, 25 Nov 2026), lens held, after the time-delay fix: Village
    (PPK, XMP 3.3 / 3.1 cm) GPS fit 7.2 / 2.9 -> 6.5 / 2.5 cm, error unchanged. Cadastre and Building
    (phone GPS): no change. Kept only if photos / tie points stay, the error does not rise
    and the 3D GPS fit does not get worse. The model comes out in metres around the GPS mean (the
    georeferencing step after it fits the remaining shift as before)."""
    info = dict(applied=False)
    t0 = time.time()
    keep_dir = os.path.join(sfm_dir, 'model_before_gps')
    try:
        g0 = _gps_fit(rec, pos)
        if g0 is None:
            info['reason'] = 'fewer than 5 photo GPS positions'
            log('GPS in the adjustment skipped: %s' % info['reason'])
            return rec, info
        if os.path.isdir(keep_dir):
            shutil.rmtree(keep_dir)
        os.makedirs(keep_dir)
        rec.write(keep_dir)
        rec.update_point_3d_errors()
        n0, pts0, e0 = rec.num_reg_images(), rec.num_points3D(), float(rec.compute_mean_reprojection_error())
        f0 = {cid: float(c.params[0]) for cid, c in rec.cameras.items()}
        sxy, sz = max(g0[0], 0.01), max(g0[1], 0.01)
        acc = {n: a for n, a in (accuracy or {}).items() if a and a[0] and a[1] and a[0] > 0 and a[1] > 0}
        P = {im.name: np.asarray(pos[im.name], float) for im in rec.images.values()
             if im.name in pos and np.all(np.isfinite(pos[im.name]))}
        # 5n: photos whose GPS is an outlier against the solved cameras get no GPS prior at all
        _nm = [n for n in P if n in {im.name for im in rec.images.values() if im.has_pose}]
        _by = {im.name: im for im in rec.images.values()}
        _s, _R, _t, _inl, _res = geo.robust_similarity(np.array([_by[n].projection_center() for n in _nm]),
                                                       np.array([P[n] for n in _nm]))
        dropped = [n for n, k in zip(_nm, _inl) if not k]
        for n in dropped:
            P.pop(n, None)
        origin = np.mean(np.array(list(P.values())), 0)
        # T3.5 (cloud, 25 Nov 2026): when the photos carry their own RTK/PPK accuracy, the GPS is
        # weighted 3x tighter (sigma = accuracy / 3) and the lens centre is solved here too. Village:
        # lens landed on the reference software values by itself (focal 2438 vs 2437.5 px, centre y -4.8 vs -4.4),
        # GPS fit 7.2 / 2.9 -> 3.7 / 2.1 cm, error 0.180 -> 0.176 px. Freed alone the centre drifted
        # (height 2.9 -> 11.7 cm), so it is only freed with this GPS. Phone GPS: unchanged.
        rtk = len(acc) >= 0.8 * len(P) and len(acc) >= 5
        priors = []
        for im in rec.images.values():
            if im.name not in P:
                continue
            pp = pycolmap.PosePrior()
            pp.corr_data_id = im.data_id
            pp.position = P[im.name] - origin
            ax, az = acc.get(im.name, (sxy, sz))      # the photo's own GPS accuracy (XMP) when it has one
            ax, az = max(float(ax), 0.01), max(float(az), 0.01)
            if rtk and im.name in acc:
                # T5.6 (cloud, 27 Nov 2026): RTK/PPK GPS weighted 5x its stated accuracy (was 3x) with a plain
                # (not robust) loss - GPS outliers are already left out above. Cameras vs the reference software's: Village (PPK)
                # 2.1 / 2.4 / 1.7 -> 0.8 / 0.8 / 0.4 cm, SODA 30 photos (RTK) 1.1 / 0.9 / 0.6 -> 0.7 / 0.8 / 0.6 cm;
                # GPS fit Village 3.0 / 4.0 / 2.5 -> 1.5 / 2.2 / 1.1 cm, SODA 1.2 / 0.8 / 0.9 -> 0.7 / 0.6 / 0.9 cm;
                # error 0.1855 -> 0.1867 / 0.1270 -> 0.1271 px; Village focal 2438.6 -> 2437.4 px (reference software 2437.5).
                ax, az = ax / 5.0, az / 5.0
            pp.position_covariance = np.diag([ax ** 2, ax ** 2, az ** 2])
            pp.coordinate_system = pycolmap.PosePriorCoordinateSystem.CARTESIAN
            priors.append(pp)
        o = pycolmap.BundleAdjustmentOptions()
        o.refine_focal_length = True
        o.refine_principal_point = False
        o.refine_extra_params = True
        o.ceres.solver_options.max_num_iterations = 100
        o.ceres.solver_options.num_threads = threads
        o.ceres.solver_options.function_tolerance = REFINE_FUNCTION_TOLERANCE
        po = pycolmap.PosePriorBundleAdjustmentOptions()
        po.alignment_ransac.max_error = max(3 * sxy, 0.5)
        po.ceres.prior_position_loss_function_type = (pycolmap.LossFunctionType.TRIVIAL if rtk
                                                      else pycolmap.LossFunctionType.CAUCHY)
        po.ceres.prior_position_loss_scale = 10.0    # 5h: the default (2.8) almost ignored good GPS 2 sigma off; 10 still stops 60 m outliers
        cfg = pycolmap.BundleAdjustmentConfig()
        for fid in rec.reg_frame_ids():
            cfg.add_image(fid)
        ba = pycolmap.create_pose_prior_ceres_bundle_adjuster(o, po, cfg, priors, rec)
        manifolds = []
        if all(str(c.model_name).upper() == 'FULL_OPENCV' for c in rec.cameras.values()):
            import pyceres
            prob = ba.problem
            for cid in rec.cameras:
                blk = rec.cameras[cid].params
                if prob.has_parameter_block(blk):
                    manifolds.append(pyceres.SubsetManifold(12, [9, 10, 11] if rtk else BROWN_FIXED_IDX))
                    prob.set_manifold(blk, manifolds[-1])
        ba.solve()
        rec.update_point_3d_errors()
        e1 = float(rec.compute_mean_reprojection_error())
        g1 = _gps_fit(rec, pos)
        bad = []
        if rec.num_reg_images() != n0:
            bad.append('photos %d -> %d' % (n0, rec.num_reg_images()))
        if rec.num_points3D() < 0.95 * pts0:
            bad.append('tie points %d -> %d' % (pts0, rec.num_points3D()))
        if e1 > 1.02 * e0:
            bad.append('error %.3f -> %.3f px' % (e0, e1))
        for cid, c in rec.cameras.items():
            if abs(float(c.params[0]) / f0[cid] - 1) > 0.02:
                bad.append('focal changed %.4f -> %.4f' % (f0[cid], float(c.params[0])))
        if g1 is None:
            bad.append('GPS fit not available')
        else:
            d0, d1 = float(np.hypot(*g0)), float(np.hypot(*g1))
            if d1 > max(1.10 * d0, d0 + 0.01):
                bad.append('GPS fit 3D %.3f -> %.3f m' % (d0, d1))
        if bad:
            log('GPS in the adjustment not kept (%s); previous solution kept' % '; '.join(bad))
            info['reason'] = '; '.join(bad)
            return pycolmap.Reconstruction(keep_dir), info
        info.update(applied=True, rtk_mode=bool(rtk), lens_centre_solved=bool(rtk and manifolds),
                    lens_centre_px=[[float(c.params[2] - c.width / 2.0), float(c.params[3] - c.height / 2.0)] for c in rec.cameras.values()] if rtk else None,
                    sigma_m=(sxy, sz), photos_with_own_accuracy=len(acc), photos_with_gps=len(priors), gps_outliers_left_out=dropped, reprojection_px=(e0, e1),
                    gps_fit_m=(g0, g1), seconds=round(time.time() - t0, 1))
        log('GPS in the adjustment: %d photos, sigma xy %.3f m / z %.3f m, reprojection %.3f -> %.3f px, '
            'GPS fit xy %.3f -> %.3f m, z %.3f -> %.3f m, %.0f s'
            % (len(priors), sxy, sz, e0, e1, g0[0], g1[0], g0[1], g1[1], time.time() - t0))
        return rec, info
    except Exception as exc:  # noqa: BLE001
        warn('GPS in the adjustment failed (%s); previous solution kept' % exc)
        info['reason'] = str(exc)
        try:
            return pycolmap.Reconstruction(keep_dir), info
        except Exception:  # noqa: BLE001
            return rec, info


def _lens_centre_refine(pycolmap, rec, pos, sfm_dir, threads):
    """Free the lens centre (principal point) once the lens is stable (Stage 4, test T4.2).

    The Brown step holds the principal point at the photo centre. the reference software's calibrated centre is
    30-45 px off the photo centre on Building (NEX-5) and Cadastre (IXUS 120); freeing it there gave
    3+ photo error 0.445 -> 0.375 px (Building) and 0.393 -> 0.355 px (Cadastre) and moved the focal
    to within 0.1 / 0.4 % of reference software. On a flat straight-down flight (Village) the centre cannot be told
    apart from the camera positions: error -3 % but the PPK GPS height fit went 2.9 -> 11.9 cm.
    So it is kept only when the error drops at least 5 % AND the 3D photo-GPS fit does not get worse by
    more than 10 % / 1 cm (Village 0.085 -> 0.153 m: not kept; Cadastre 2.16 -> 2.12 m and Building
    0.98 -> 0.98 m: kept). Without enough GPS positions it is not tried."""
    info = dict(applied=False)
    t0 = time.time()
    keep_dir = os.path.join(sfm_dir, 'model_before_lens_centre')
    try:
        if not all(str(c.model_name).upper() == 'FULL_OPENCV' for c in rec.cameras.values()):
            info['reason'] = 'needs the Brown lens (FULL_OPENCV)'
            return rec, info
        import pyceres
        g0 = _gps_fit(rec, pos)
        if g0 is None:
            info['reason'] = 'fewer than 5 photo GPS positions (cannot check the result)'
            log('Lens centre refinement skipped: %s' % info['reason'])
            return rec, info
        if os.path.isdir(keep_dir):
            shutil.rmtree(keep_dir)
        os.makedirs(keep_dir)
        rec.write(keep_dir)
        rec.update_point_3d_errors()
        n0, pts0, e0 = rec.num_reg_images(), rec.num_points3D(), float(rec.compute_mean_reprojection_error())
        cams0 = {cid: [float(v) for v in c.params] for cid, c in rec.cameras.items()}

        def ba():
            o = pycolmap.BundleAdjustmentOptions()
            o.refine_focal_length = True
            o.refine_principal_point = True
            o.refine_extra_params = True
            o.ceres.solver_options.max_num_iterations = 100
            o.ceres.solver_options.num_threads = threads
            o.ceres.solver_options.function_tolerance = REFINE_FUNCTION_TOLERANCE
            cfg = pycolmap.BundleAdjustmentConfig()
            for fid in rec.reg_frame_ids():
                cfg.add_image(fid)
            b = pycolmap.create_default_ceres_bundle_adjuster(o, cfg, rec)
            prob = b.problem
            manifolds = []
            for cid in rec.cameras:
                blk = rec.cameras[cid].params
                if prob.has_parameter_block(blk):
                    manifolds.append(pyceres.SubsetManifold(12, [9, 10, 11]))
                    prob.set_manifold(blk, manifolds[-1])
            b.solve()
        ba()
        pycolmap.ObservationManager(rec).filter_all_points3D(1.0, 1.5)
        ba()
        rec.update_point_3d_errors()
        e1 = float(rec.compute_mean_reprojection_error())
        g1 = _gps_fit(rec, pos)
        bad = []
        if rec.num_reg_images() != n0:
            bad.append('photos %d -> %d' % (n0, rec.num_reg_images()))
        if rec.num_points3D() < 0.95 * pts0:
            bad.append('tie points %d -> %d' % (pts0, rec.num_points3D()))
        if not e1 <= 0.95 * e0:
            bad.append('error %.3f -> %.3f px (less than 5 %% lower)' % (e0, e1))
        for cid, c in rec.cameras.items():
            q, p0 = [float(v) for v in c.params], cams0[cid]
            if abs(q[0] / p0[0] - 1) > 0.03 or abs(q[2] - p0[2]) > 0.05 * c.width or abs(q[3] - p0[3]) > 0.05 * c.height:
                bad.append('implausible lens change %s' % [round(v, 2) for v in q[:4]])
        if g1 is None:
            bad.append('GPS fit not available')
        else:     # 3D fit: phone-grade GPS (metres) moves between xy and z, so one axis alone is not a fair test
            d0, d1 = float(np.hypot(*g0)), float(np.hypot(*g1))
            if d1 > max(1.10 * d0, d0 + 0.01):
                bad.append('GPS fit 3D %.3f -> %.3f m' % (d0, d1))
        if bad:
            log('Lens centre refinement not kept (%s); previous solution kept' % '; '.join(bad))
            info['reason'] = '; '.join(bad)
            info.update(tested_error_px=(e0, e1), tested_gps_fit_m=(g0, g1))
            return pycolmap.Reconstruction(keep_dir), info
        c = rec.cameras[next(iter(rec.cameras))]
        info.update(applied=True, reprojection_px=(e0, e1), gps_fit_m=(g0, g1),
                    centre_offset_px=(float(c.params[2] - c.width / 2), float(c.params[3] - c.height / 2)),
                    focal_px=(cams0[next(iter(rec.cameras))][0], float(c.params[0])), seconds=round(time.time() - t0, 1))
        log('Lens centre refinement: centre moved %.1f, %.1f px (working size), reprojection %.3f -> %.3f px, '
            'GPS fit xy %.3f -> %.3f m, z %.3f -> %.3f m, %.0f s'
            % (info['centre_offset_px'][0], info['centre_offset_px'][1], e0, e1, g0[0], g1[0], g0[1], g1[1], time.time() - t0))
        return rec, info
    except Exception as exc:  # noqa: BLE001
        warn('Lens centre refinement failed (%s); previous solution kept' % exc)
        info['reason'] = str(exc)
        try:
            return pycolmap.Reconstruction(keep_dir), info
        except Exception:  # noqa: BLE001
            return rec, info


def _gsd_from_model(rec, cams, full_size, out_dir=None):
    """Ground sample distance of every photo from the solved model (Stage 4, test T4.3).

    GSD of a photo = mean distance (along its viewing axis) to the tie points it sees x map scale /
    focal in full-size pixels. Unlike camera height above the median ground, this stays right for
    oblique photos and hilly ground. Measured (cloud, 25 Nov 2026) against the reference software reports:
    Building (oblique) 1.20 -> 1.67 cm (reference software 1.85), Village 2.32 -> 2.34 (2.40), Cadastre 4.92 -> 4.97 (5.10).
    Returns dict(average_m, median_m, per_image, scale) or None; writes gsd_summary.json and
    gsd_per_image.csv when out_dir is given."""
    by = {im.name: im for im in rec.images.values() if im.has_pose}
    names = [n for n in cams if n in by]
    if len(names) < 2:
        return None
    A = np.array([by[n].projection_center() for n in names]); B = np.array([np.asarray(cams[n]['C'], float) for n in names])
    dA = np.linalg.norm(A[1:] - A[0], axis=1); dB = np.linalg.norm(B[1:] - B[0], axis=1)
    ok = dA > 1e-9
    if not ok.any():
        return None
    scale = float(np.median(dB[ok] / dA[ok]))
    per = {}
    for n in names:
        im = by[n]; T = im.cam_from_world()
        ids = [p.point3D_id for p in im.points2D if p.has_point3D()]
        if len(ids) < 20:
            continue
        X = np.array([rec.points3D[i].xyz for i in ids])
        z = X @ T.rotation.matrix().T + np.asarray(T.translation)
        z = z[:, 2][z[:, 2] > 0]
        c = cams[n]
        f_full = float(np.asarray(c['K'], float)[0, 0]) * float(full_size[n][0]) / float(c['w'])
        if len(z) and f_full > 0:
            per[n] = float(z.mean() * scale / f_full)
    if not per:
        return None
    v = np.array(list(per.values()))
    res = dict(average_m=float(v.mean()), median_m=float(np.median(v)), min_m=float(v.min()), max_m=float(v.max()),
               photos=len(per), scale=scale, method='mean depth of the tie points seen in each photo / focal (full size)')
    # Area covered (T4.4): ground cells of 100 x GSD that hold a tie point, holes filled. Matches the
    # reference software report within 1 % (cloud, 25 Nov 2026): Village 12.29 ha (reference software 12.33), Cadastre 21.01 (21.16).
    try:
        from scipy import ndimage
        sc, R, t, _inl, _r = geo.robust_similarity(A, B)
        P = np.array([p.xyz for p in rec.points3D.values() if p.track.length() >= 2])
        if len(P) > 100:
            xy = ((sc * (R @ P.T)).T + t)[:, :2]
            cell = 100.0 * res['average_m']
            ij = np.floor((xy - xy.min(0)) / cell).astype(int)
            G = np.zeros(ij.max(0) + 1, bool); G[ij[:, 0], ij[:, 1]] = True
            res['area_covered_m2'] = float(ndimage.binary_fill_holes(G).sum() * cell * cell)
            res['area_method'] = 'tie-point cells of 100 x GSD, holes filled'
    except Exception as exc:  # noqa: BLE001
        warn('area covered not computed (%s)' % exc)
    if out_dir:
        try:
            write_json(os.path.join(out_dir, 'gsd_summary.json'), res)
            with open(os.path.join(out_dir, 'gsd_per_image.csv'), 'w') as f:
                f.write('image,gsd_cm\n')
                for n in sorted(per):
                    f.write('%s,%.4f\n' % (n, per[n] * 100))
        except Exception as exc:  # noqa: BLE001
            warn('GSD files not written (%s)' % exc)
    res['per_image'] = per
    log('GSD from the tie points: average %.2f cm (photos %.2f - %.2f cm, %d photos)'
        % (res['average_m'] * 100, res['min_m'] * 100, res['max_m'] * 100, len(per)))
    return res


def sfm_params(P):
    """The preset values that decide the camera solution (kept in sfm.json, so a run made
    with other values is solved again instead of reused)."""
    d = dict(size=P.get('sfm_size'), features=int(P.get('sfm_features') or 0),
             scale=P.get('sfm_scale'), camera_db_prior=bool(P.get('camera_db_prior')))
    if P.get('sfm_two_view_points'):     # only when on, so solutions made before this option keep matching
        d['two_view_points'] = True
    if P.get('sfm_brown_refine'):
        d['brown_refine'] = True
    if P.get('sfm_keypoint_refine'):
        d['keypoint_refine'] = True
    if P.get('sfm_gps_delay'):
        d['gps_delay'] = True
    if P.get('sfm_gps_prior'):
        d['gps_prior'] = True
    if P.get('sfm_lens_centre'):
        d['lens_centre'] = True
    return d


def sfm_params_changed(old_sfm, P):
    """True when the saved camera solution was made with other keypoint settings than P."""
    if not isinstance(old_sfm, dict):
        return False
    # a fisheye camera (35 mm focal below the fisheye limit) solved before the fisheye model existed
    try:
        from . import camera_prior
        if str(P.get('lens_model') or '').lower() != 'normal' and not any(
                str((c or {}).get('model') or '') == 'fisheye' for c in (old_sfm.get('cams') or {}).values()):
            for e in (old_sfm.get('exif') or {}).values():
                if 0 < float((e or {}).get('f35') or 0) < camera_prior.FISHEYE_F35_MM:
                    return True
    except Exception:  # noqa: BLE001
        pass
    if isinstance(old_sfm.get('sfm_params'), dict):
        return old_sfm['sfm_params'] != sfm_params(P)
    # solution from before 23 Nov 2026 (no sfm_params saved). Every preset then used at most
    # 16,000 keypoints and no camera database start, so a preset above that is new settings.
    if int(P.get('sfm_features') or 0) > 16000 or P.get('camera_db_prior'):
        return True
    if P.get('sfm_scale') or not P.get('sfm_size'):
        return False
    full, small = old_sfm.get('full_size') or {}, old_sfm.get('sfm_size') or {}
    names = [n for n in small if n in full]
    if not names:
        return False
    want = max(min(int(P['sfm_size']), max(full[n])) for n in names)
    have = max(max(small[n]) for n in names)
    return abs(want - have) > 2


def project_crs_epsg(paths):
    """WGS 84 / UTM zone the user fixed for this project (parallax3d_preview/project_crs.json,
    written by the Images screen), or None for the automatic zone of the photos."""
    import json
    try:
        with open(_lp.find(paths.root, 'parallax3d_preview', 'project_crs.json'), 'r', encoding='utf-8') as fh:
            epsg = int((json.load(fh) or {}).get('epsg'))
    except (OSError, ValueError, TypeError):
        return None
    return epsg if (32601 <= epsg <= 32660 or 32701 <= epsg <= 32760) else None


def run(paths, P, quality_name):
    import pycolmap
    try:
        pycolmap.logging.minloglevel = 2
    except Exception:
        pass
    threads = cpu_count()
    t0 = time.time()
    names = paths.photo_names()
    if len(names) < 3:
        raise RuntimeError('Native engine: at least 3 photos are needed, found %d in %s' % (len(names), paths.images))
    log('Loading images: %d photos in %s' % (len(names), paths.images))

    with ThreadPoolExecutor(threads) as ex:
        exif = dict(zip(names, ex.map(lambda n: geo.exif_info(os.path.join(paths.images, n)), names)))

    # ---- photo positions -------------------------------------------------
    geo_crs_txt, geo_pos = geo.read_geo_txt(os.path.join(paths.root, 'geo.txt'))
    pos_src, src_crs = {}, None
    if geo_pos and len([n for n in names if n in geo_pos]) >= 3:
        src_crs = geo.parse_crs(geo_crs_txt) or geo.CRS.from_epsg(4326)
        pos_src = {n: geo_pos[n] for n in names if n in geo_pos}
        log('Photo positions: geo.txt (%d photos, %s)' % (len(pos_src), src_crs.to_string()))
    else:
        for n in names:
            e = exif[n]
            if e['lat'] is not None:
                pos_src[n] = (e['lon'], e['lat'], e['alt'] if e['alt'] is not None else 0.0)
        src_crs = geo.CRS.from_epsg(4326)
        log('Photo positions: EXIF GPS (%d of %d photos)' % (len(pos_src), len(names)))
    if len(pos_src) < 3:
        raise RuntimeError('Native engine: fewer than 3 photos have GPS positions (geo.txt or EXIF). '
                           'Geotag the photos first.')

    # Coordinate engine: photo heights into the project's height system (geoid grid, in memory;
    # photos/EXIF untouched). Any failure leaves the heights as recorded.
    from . import height_frame
    pos_src = height_frame.apply(paths.root, paths.images, names, pos_src, src_crs,
                                 {n for n in pos_src if n not in (geo_pos or {}) and exif[n]['alt'] is None},
                                 log, warn)

    gcp_crs, gcp_obs = geo.read_gcp_file(os.path.join(paths.root, 'gcp_list.txt'))
    lon0, lat0 = geo.to_crs(src_crs, 4326).transform(*np.mean([v[:2] for v in pos_src.values()], 0))
    user_epsg = project_crs_epsg(paths)
    if user_epsg:
        work_crs = geo.CRS.from_epsg(user_epsg)
        log('Map coordinate system chosen on the Images screen: EPSG:%d' % user_epsg)
    elif gcp_crs is not None and gcp_crs.is_projected:
        work_crs = gcp_crs
    else:
        work_crs = geo.CRS.from_epsg(geo.utm_epsg(lon0, lat0))
    tr = geo.to_crs(src_crs, work_crs)
    pos = {}
    for n, (x, y, z) in pos_src.items():
        X, Y = tr.transform(x, y)
        pos[n] = (X, Y, z)
    log('Map coordinate system: %s' % work_crs.to_string())

    # ---- working images ------------------------------------------------------
    sfm_dir = paths.w('sfm', 'x'); sfm_dir = os.path.dirname(sfm_dir)
    img_dir = os.path.join(sfm_dir, 'images')
    if os.path.isdir(img_dir):
        shutil.rmtree(img_dir)
    os.makedirs(img_dir)
    jobs = [(os.path.join(paths.images, n), os.path.join(img_dir, n), P['sfm_size']) + ((P['sfm_scale'],) if P.get('sfm_scale') else ())
            for n in names]
    if P.get('sfm_scale'):
        log('Processing options: keypoints on photos at %g of their size' % min(1.0, float(P['sfm_scale'])))
    with ThreadPoolExecutor(threads) as ex:
        sizes = dict(zip(names, ex.map(_prepare_image, jobs)))
    full_size = {n: s[0] for n, s in sizes.items()}
    sfm_size = {n: s[1] for n, s in sizes.items()}

    with Stage('opensfm', 'Preparing dataset', 'detect_features: detecting and matching features'):
        db = os.path.join(sfm_dir, 'database.db')
        for f in (db, db + '-shm', db + '-wal'):
            if os.path.exists(f):
                os.remove(f)
        # one camera per (make, model, size): same body + lens shares intrinsics
        groups = {}
        for n in names:
            e = exif[n]
            groups.setdefault((e['make'], e['model'], sfm_size[n]), []).append(n)
        eo = pycolmap.FeatureExtractionOptions()
        eo.sift.max_num_features = int(P['sfm_features'])
        # COLMAP shrinks photos above 3200 px by itself; keep the size the preset / options asked for
        # (no preset goes above 3200 px today, so this only matters for larger working sizes)
        long_side = max(max(v) for v in sfm_size.values())
        if long_side > 3200:
            eo.max_image_size = int(long_side)
        eo.num_threads = threads
        cu = cuda_colmap()                      # C1: NVIDIA GPU + CUDA COLMAP, or None (CPU)
        kp_feed = _KeypointFeed(db).start()
        while True:
            try:
                camera_start = {}     # start values per camera, so the report measures change from the real start
                for (make, model, (w, h)), group in groups.items():
                    f = geo.focal_prior_px(exif[group[0]], w, h)
                    fw0, fh0 = full_size[group[0]]
                    from . import camera_prior
                    lens = camera_prior.lens_model(exif[group[0]], make, model, fw0, fh0, P.get('lens_model'))
                    ro = pycolmap.ImageReaderOptions()
                    ro.camera_model = 'OPENCV_FISHEYE' if lens == 'fisheye' else 'OPENCV'
                    ro.camera_params = '%.3f,%.3f,%.3f,%.3f,0,0,0,0' % (f, f, w / 2.0, h / 2.0)
                    prior_src = 'EXIF'
                    if lens == 'fisheye':
                        log('Camera %s %s: fisheye lens (35 mm focal %s mm), fisheye camera model'
                            % (make, model, exif[group[0]].get('f35') or '?'))
                    if P.get('camera_db_prior'):
                        # start values from Parallax3D's own camera database (only the start changes)
                        try:
                            from . import camera_prior
                            fw, fh_ = full_size[group[0]]
                            entry = camera_prior.lookup(make, model, fw, fh_, fisheye=(lens == 'fisheye'))
                            if entry is not None:
                                f_db, params = camera_prior.start_params(entry, w, h)
                                log('Camera %s %s: database start focal %.1f px (EXIF %.1f px), distortion k1 %.4f k2 %.4f, '
                                    'confidence %s' % (make, model, f_db, f, float(entry.get('k1') or 0),
                                                       float(entry.get('k2') or 0), entry.get('confidence', '?')))
                                f, prior_src = f_db, 'camera database'
                                ro.camera_params = params
                        except Exception as exc:  # noqa: BLE001
                            warn('camera database not used (%s); EXIF start values kept' % exc)
                    log('Camera %s %s %dx%d: focal prior %.1f px (%s), %d photos' % (make, model, w, h, f, prior_src, len(group)))
                    kd = [float(v) for v in ro.camera_params.split(',')[4:8]]
                    camera_start['%s|%s|%dx%d' % (make, model, fw0, fh0)] = (
                        dict(focal=f / float(max(w, h)), k1=kd[0], k2=kd[1], k3=kd[2], k4=kd[3], source=prior_src, model='fisheye')
                        if lens == 'fisheye' else
                        dict(focal=f / float(max(w, h)), k1=kd[0], k2=kd[1], p1=kd[2], p2=kd[3], source=prior_src))
                    done_gpu = False
                    if cu is not None:
                        # C2: keypoints on the NVIDIA GPU (same SIFT settings, same camera start values)
                        lst = os.path.join(sfm_dir, 'cuda_group_%d.txt' % len(camera_start))
                        with open(lst, 'w', encoding='utf-8') as fh:
                            fh.write('\n'.join(group))
                        args = ['feature_extractor', '--database_path', db, '--image_path', img_dir, '--image_list_path', lst,
                                '--ImageReader.single_camera', '1', '--ImageReader.camera_model', ro.camera_model,
                                '--ImageReader.camera_params', ro.camera_params, '--FeatureExtraction.use_gpu', '1',
                                '--SiftExtraction.max_num_features', int(eo.sift.max_num_features)]
                        if eo.max_image_size and eo.max_image_size > 0:
                            args += ['--FeatureExtraction.max_image_size', int(eo.max_image_size)]
                        done_gpu = (_colmap_cuda_run(cu, args, 'keypoints (%d photos)' % len(group))
                                    and _keypoint_count(db, group) == len(group))
                        if not done_gpu:
                            warn('CUDA keypoints incomplete for %s %s - this run continues fully on the CPU' % (make, model))
                            cu = None
                            for f in (db, db + '-shm', db + '-wal'):
                                if os.path.exists(f):
                                    os.remove(f)
                            raise _CpuRestart()
                    if not done_gpu:
                        pycolmap.extract_features(db, img_dir, image_names=group, camera_mode=pycolmap.CameraMode.SINGLE,
                                                  reader_options=ro, extraction_options=eo)
                break
            except _CpuRestart:
                continue
        kp_feed.stop()
        con = sqlite3.connect(db)
        rows = con.execute('select images.name, keypoints.rows from images join keypoints on images.image_id = keypoints.image_id').fetchall()
        con.close()
        dt = (time.time() - t0) / max(1, len(rows))
        for name, nk in rows:
            if name in kp_feed.logged:
                continue
            log('Found %d points in %.2fs (%s)' % (nk, dt, name))

        # ---- pairs + matching ----
        pnames = [n for n in names if n in pos]
        camera_of = {n: key for key, group in groups.items() for n in group}
        pairs = _option_pairs(P, names, pos, exif, paths.images, db, camera_of) if P.get('pair_mode') else None
        if pairs is not None:
            log('Processing options: %s photo pairs (%s)' % (len(pairs), P['pair_mode']))
        else:
            pairs = None
            if len(pnames) == len(names) and P.get('lane_pairs', True):
                # T2.8 lane pairing: next 2 photos on the same flight line + 2 nearest and 1 ahead on the
                # next line; nothing matched twice. Falls back to spatial pairs when no lanes are found.
                linfo = {}
                order = _time_order(pnames, _capture_times(paths.images, pnames))
                pairs = _lane_pairs(order, pos, info=linfo)
                if pairs:
                    log('Photo pairs by flight lines: %d lines, %d pairs (from the first photo: next 2 on the line, turns, '
                        'straight across + 1 ahead on the next line, block bridges)%s' % (linfo['lanes'], len(pairs),
                                                ', %d turn/off-line photos' % linfo['extra'] if linfo['extra'] else ''))
            if not pairs:
                pairs = _spatial_pairs(pnames, pos) if len(pnames) == len(names) else _all_pairs(names, seq=20)
        pair_file = os.path.join(sfm_dir, 'pairs.txt')
        with open(pair_file, 'w', encoding='utf-8') as fh:
            fh.write('\n'.join('%s %s' % p for p in pairs))
        log('match_features: Matching %d image pairs' % len(pairs))
        mo = pycolmap.FeatureMatchingOptions(); mo.num_threads = threads
        po = pycolmap.ImportedPairingOptions(); po.match_list_path = pair_file
        matched_gpu = False
        if cu is not None:
            # C2: matching on the GPU only when it can hold every keypoint of a photo, so no keypoints
            # are dropped (the GPU matcher keeps at most max_num_matches per photo). Distance table
            # ~ 4 bytes x n x n; use at most half the free GPU memory. Else the CPU matches as before.
            con = sqlite3.connect(db)
            nmax = int(con.execute('select max(rows) from keypoints').fetchone()[0] or 0)
            con.close()
            need_mb = 4.0 * nmax * nmax / 1e6
            if need_mb <= 0.5 * cu['mem_free_mb']:
                args = ['matches_importer', '--database_path', db, '--match_list_path', pair_file,
                        '--match_type', 'pairs', '--FeatureMatching.use_gpu', '1',
                        '--FeatureMatching.max_num_matches', max(nmax, int(mo.max_num_matches))]
                matched_gpu = _colmap_cuda_run(cu, args, 'matching (%d pairs)' % len(pairs))
                if matched_gpu:
                    con = sqlite3.connect(db)
                    nt = con.execute('select count(*) from two_view_geometries').fetchone()[0]
                    con.close()
                    if nt < 0.5 * len(pairs):
                        warn('CUDA matching wrote only %d of %d pairs - matching again on the CPU' % (nt, len(pairs)))
                        con = sqlite3.connect(db)
                        con.execute('delete from matches'); con.execute('delete from two_view_geometries')
                        con.commit(); con.close()
                        matched_gpu = False
            else:
                log('CUDA matching (COLMAP) not used: up to %d keypoints per photo need ~%.0f MB, GPU has %.0f MB free'
                    % (nmax, need_mb, cu['mem_free_mb']))
        matched_exact = False
        if not matched_gpu:
            # T12.19: exact matching on the GPU tile by tile (~1.3 GB for any keypoint count)
            matched_exact, why = _gpu_exact_matching(pycolmap, db, pairs, pair_file, mo)
            if not matched_exact and why:
                log('GPU matching not used (%s) - matching on the CPU (keeps every keypoint)' % why)
        matched_cpu_workers = False
        if not matched_gpu and not matched_exact and len(pairs) >= 4 and threads >= 2 \
                and os.environ.get('PARALLAX3D_CPU_MATCH', '1').strip().lower() not in ('0', 'off', 'false', 'no'):
            # no usable GPU: the pairs are matched in worker processes (one FLANN matcher each), then COLMAP's
            # geometric verification - same idea as the OpenSfM matching workers (about 10x on many cores)
            try:
                from . import cpu_match
                tm = time.time()
                cpu_match.match_pairs(db, pairs, float(mo.sift.max_ratio), float(mo.sift.max_distance),
                                      bool(mo.sift.cross_check), threads, free_ram_gb(), log)
                pycolmap.verify_matches(db, pair_file, pycolmap.TwoViewGeometryOptions())
                log('Matching: %d pairs in %.0f s on the CPU (worker processes + geometric verification)' % (len(pairs), time.time() - tm))
                matched_cpu_workers = True
            except Exception as exc:  # noqa: BLE001
                warn('CPU matching workers failed (%s: %s) - matching with COLMAP instead' % (type(exc).__name__, str(exc)[:200]))
        if not matched_gpu and not matched_exact and not matched_cpu_workers:
            tm = time.time()
            pycolmap.match_image_pairs(db, matching_options=mo, pairing_options=po)
            log('Matching: %d pairs in %.0f s on the CPU (%d threads)' % (len(pairs), time.time() - tm, threads))
        cuda_info = None if cu is None else dict(gpu=cu['gpu'], version=cu['version'], keypoints='gpu',
                                                  matching='gpu' if matched_gpu else ('gpu-exact' if matched_exact else ('cpu-workers' if matched_cpu_workers else 'cpu')))
        con = sqlite3.connect(db)
        idn = dict(con.execute('select image_id, name from images').fetchall())
        tvg = con.execute('select pair_id, rows from two_view_geometries').fetchall()
        con.close()
        # report pairs in the order they were planned (lane by lane), not database order
        ids = {n: i for i, n in idn.items()}
        rank = {}
        for k, (a, b) in enumerate(pairs):
            i1, i2 = sorted((ids.get(a, -1), ids.get(b, -1)))
            rank[i1 * 2147483647 + i2] = k
        tvg.sort(key=lambda r: rank.get(r[0], len(rank)))
        good = 0
        for pid, nr in tvg:
            i2 = pid % 2147483647; i1 = (pid - i2) // 2147483647
            ok = nr is not None and nr >= 15
            good += ok
            log('Matching %s and %s: %d matches, Success: %s' % (idn.get(i1, i1), idn.get(i2, i2), nr or 0, ok))
        log('Matched %d of %d pairs' % (good, len(pairs)))

        # ---- incremental reconstruction ----
        log('create_tracks / reconstruct: aerial triangulation and bundle adjustment')
        mp = pycolmap.IncrementalPipelineOptions()
        mp.num_threads = threads
        try:
            mp.ba_refine_principal_point = False
        except Exception:
            pass
        if P.get('sfm_fast_mapper'):
            # T12.8 (cloud, 26 Nov 2026): global adjustments while photos are added run less often (every
            # 30 % growth, not 10 %), stop at a 1e-6 cost change, and skip 3D points that add no new coverage.
            # The lens / keypoint / GPS passes after it refine everything again. SODA 30 photos (RTK):
            # camera solve 286 -> 124 s; final result after those passes: reprojection 0.1261 -> 0.1269 px,
            # GPS fit 1.41 / 0.89 -> 1.43 / 0.89 cm, cameras 1.0 mm / 0.002 deg from before.
            try:
                mp.mapper.ba_global_ignore_redundant_points3D = True
                mp.ba_global_frames_ratio = 1.3
                mp.ba_global_points_ratio = 1.3
                mp.ba_global_max_refinements = 2
                mp.ba_local_max_refinements = 1
                mp.ba_global_function_tolerance = 1e-6
                mp.ba_local_function_tolerance = 1e-6
            except Exception as exc:  # noqa: BLE001
                warn('faster camera solve settings not available (%s); standard settings used' % exc)
        # Processing options > Calibration
        if P.get('refine_focal') is not None:
            mp.ba_refine_focal_length = bool(P['refine_focal'])
        if P.get('refine_extra') is not None:
            mp.ba_refine_extra_params = bool(P['refine_extra'])
        if P.get('mapper_relaxed'):
            # Alternative method: flat, low-texture aerial blocks start and grow with looser limits
            mp.min_num_matches = 10
            mp.mapper.init_min_num_inliers = 50
            mp.mapper.init_min_tri_angle = 8.0
            mp.mapper.abs_pose_min_num_inliers = 15
            mp.mapper.abs_pose_min_inlier_ratio = 0.2
        if P.get('refine_focal') is not None or P.get('refine_extra') is not None or P.get('mapper_relaxed'):
            log('Processing options: calibration refines focal %s, distortion %s%s'
                % ('yes' if mp.ba_refine_focal_length else 'no', 'yes' if mp.ba_refine_extra_params else 'no',
                   ', alternative start / registration limits' if P.get('mapper_relaxed') else ''))
        out_dir = os.path.join(sfm_dir, 'sparse')
        if os.path.isdir(out_dir):
            shutil.rmtree(out_dir)
        os.makedirs(out_dir)
        count = [0]

        feed = _CameraFeed(db, len(names))

        def _init():
            feed.mark('init')

        def _next():
            count[0] += 1
            feed.mark('next')
            if count[0] % 5 == 0:
                log('Bundle adjustment: %d photos registered' % count[0])
        with feed:
            try:
                recs = pycolmap.incremental_mapping(db, img_dir, out_dir, options=mp,
                                                    initial_image_pair_callback=_init, next_image_callback=_next)
            except TypeError:
                try:
                    recs = pycolmap.incremental_mapping(db, img_dir, out_dir, options=mp, next_image_callback=_next)
                except TypeError:
                    recs = pycolmap.incremental_mapping(db, img_dir, out_dir, options=mp)
        if not recs:
            raise RuntimeError('Native engine: the photos could not be aligned (no reconstruction).')
        rec = max(recs.values(), key=lambda r: r.num_reg_images())
        if len(recs) > 1:
            warn('%d separate camera blocks; using the largest (%d photos)' % (len(recs), rec.num_reg_images()))
        if (rec.num_reg_images() < 0.9 * len(names) and not P.get('mapper_relaxed')
                and P.get('auto_retry') is not False):
            # fewer than 90 % of the photos joined: one more try with looser registration limits
            # (measured on public datasets: forest 82 -> 96 %, rotated-photo set 59 -> 100 %, 248-photo block
            # 81 -> 98 %). The new solution is kept only if more photos join and the reprojection stays sane.
            n0, e0 = rec.num_reg_images(), float(rec.compute_mean_reprojection_error())
            log('Only %d of %d photos joined; trying again with relaxed registration limits' % (n0, len(names)))
            m2 = pycolmap.IncrementalPipelineOptions()
            m2.num_threads = threads
            try:
                m2.ba_refine_principal_point = False
            except Exception:
                pass
            if P.get('refine_focal') is not None:
                m2.ba_refine_focal_length = bool(P['refine_focal'])
            if P.get('refine_extra') is not None:
                m2.ba_refine_extra_params = bool(P['refine_extra'])
            m2.min_num_matches = 10
            m2.mapper.abs_pose_min_num_inliers = 15
            m2.mapper.abs_pose_min_inlier_ratio = 0.15
            m2.mapper.max_reg_trials = 6
            try:
                m2.structure_less_registration_fallback = True
            except Exception:
                pass
            out2 = os.path.join(sfm_dir, 'sparse_retry')
            if os.path.isdir(out2):
                shutil.rmtree(out2)
            os.makedirs(out2)
            try:
                recs2 = pycolmap.incremental_mapping(db, img_dir, out2, options=m2)
                rec2 = max(recs2.values(), key=lambda r: r.num_reg_images()) if recs2 else None
            except Exception as exc:  # noqa: BLE001
                warn('relaxed retry failed (%s)' % exc)
                rec2 = None
            if rec2 is not None:
                n1, e1 = rec2.num_reg_images(), float(rec2.compute_mean_reprojection_error())
                if n1 > n0 and e1 <= max(1.5 * e0, e0 + 0.3):
                    rec = rec2
                    log('Relaxed retry: %d -> %d photos joined, reprojection %.3f -> %.3f px (kept)' % (n0, n1, e0, e1))
                else:
                    log('Relaxed retry: %d photos joined, reprojection %.3f px (first solution kept)' % (n1, e1))
        hc_info = None
        try:        # drone take-off height vs model height (flat straight-down flights; focal drift)
            from . import height_check
            rec, hc_info = height_check.check_and_fix(pycolmap, rec, paths.images, pos, bool(gcp_obs), P)
        except Exception as exc:  # noqa: BLE001
            warn('drone height check not run (%s)' % exc)
        if P.get('sfm_two_view_points'):
            rec = _add_two_view_points(pycolmap, rec, db, img_dir, sfm_dir, threads)
        lens_refine = None
        if P.get('sfm_brown_refine'):
            rec, lens_refine = _brown_refine(pycolmap, rec, sfm_dir, threads)
        keypoint_refine = None
        if P.get('sfm_keypoint_refine'):
            rec, keypoint_refine = _keypoint_refine(pycolmap, rec, db, img_dir, sfm_dir, threads)
        gps_delay = None
        if P.get('sfm_gps_delay'):
            pos, gps_delay = _gps_time_offset(rec, pos, paths.images)
        gps_prior = None
        if P.get('sfm_gps_prior'):
            rec, gps_prior = _gps_prior_adjust(pycolmap, rec, pos, sfm_dir, threads,
                                               _gps_accuracy(paths.images, [im.name for im in rec.images.values()]))
        lens_centre = None
        if P.get('sfm_lens_centre') and (gps_prior or {}).get('lens_centre_solved'):
            lens_centre = dict(applied=False, reason='lens centre already solved with the RTK/PPK GPS (T3.5)')
            log('Lens centre: already solved with the RTK/PPK GPS, separate test skipped')
        elif P.get('sfm_lens_centre'):
            rec, lens_centre = _lens_centre_refine(pycolmap, rec, pos, sfm_dir, threads)

        cams_m, names_reg = {}, []
        for iid, im in rec.images.items():
            cam = rec.cameras[im.camera_id]
            mname = str(cam.model_name).upper()
            k3 = 0.0
            if mname == 'RADIAL_FISHEYE':          # f cx cy k1 k2  -> fisheye k1 k2 0 0
                fx, cx, cy, k1, k2 = [float(v) for v in cam.params]; fy, p1, p2 = fx, 0.0, 0.0
            elif mname == 'FULL_OPENCV':           # Brown lens refinement: k4 k5 k6 held at 0 -> dist k1 k2 p1 p2 k3
                fx, fy, cx, cy, k1, k2, p1, p2, k3 = [float(v) for v in list(cam.params)[:9]]
            else:
                fx, fy, cx, cy, k1, k2, p1, p2 = [float(v) for v in cam.params]   # OPENCV_FISHEYE: k1 k2 k3 k4
            Rm = im.cam_from_world().rotation.matrix()
            cams_m[im.name] = make_cam([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], [k1, k2, p1, p2, k3], Rm,
                                       im.projection_center(), cam.width, cam.height,
                                       'fisheye' if 'FISHEYE' in mname else None)
            names_reg.append(im.name)
            log('Adding %s to the reconstruction' % im.name)
        pts = np.array([p.xyz for p in rec.points3D.values()]) if rec.num_points3D() else np.zeros((0, 3))
        cols = np.array([p.color for p in rec.points3D.values()]) if rec.num_points3D() else np.zeros((0, 3))
        obs = np.array([p.track.length() for p in rec.points3D.values()]) if rec.num_points3D() else np.zeros(0)
        try:
            reproj = float(rec.compute_mean_reprojection_error())
        except Exception:
            reproj = float('nan')
        missing = sorted(set(names) - set(names_reg))
        for n in missing:
            warn('Photo not aligned: %s' % n)

        # ---- georeference: model -> map CRS ----
        common_names = [n for n in names_reg if n in pos and np.isfinite(pos[n][2])]
        A = np.array([cams_m[n]['C'] for n in common_names]); B = np.array([pos[n] for n in common_names])
        s, R, t, inl, res = geo.robust_similarity(A, B)
        log('Georeferencing from %d photo positions (%d used): scale %.4f, residual RMS xy %.3f m, z %.3f m'
            % (len(A), inl.sum(), s, float(np.sqrt((res[inl, :2] ** 2).sum(1).mean())),
               float(np.sqrt((res[inl, 2] ** 2).mean()))))
        for n, ok_, r in zip(common_names, inl, res):
            if not ok_:
                warn('GPS outlier %s (off by %.1f m)' % (n, float(np.linalg.norm(r))))
        gps_report = _gps_report(common_names, res, inl, sfm_dir, B)
        cams = {}
        for n, c in cams_m.items():
            cams[n] = make_cam(c['K'], c['dist'], c['R'] @ R.T, s * (R @ c['C']) + t, c['w'], c['h'], c.get('model'))
        pts_w = (s * (R @ pts.T)).T + t if len(pts) else pts

        gps_rms_xy = float(np.sqrt((res[inl, :2] ** 2).sum(1).mean())) if inl.any() else None
        try:        # the solved model, for the GCP bundle adjustment of later GCP updates
            model_dir = os.path.join(sfm_dir, 'model')
            if os.path.isdir(model_dir):
                shutil.rmtree(model_dir)
            os.makedirs(model_dir)
            rec.write(model_dir)
        except Exception as exc:  # noqa: BLE001
            warn('camera model not saved for later GCP updates (%s)' % exc)
        cams_gps = cams
        gps_in = {n: np.asarray(pos[n], float) for n, ok_ in zip(common_names, inl) if ok_}
        cams, pts_w, gcp_info, gcp_T = apply_gcps(paths, cams, pts_w, exif, full_size, gcp_crs, gcp_obs, work_crs,
                                                  gps_rms_xy, gps_pos=gps_in, fresh=True)

        cam_res = {n: (cams[n]['C'] - np.array(pos[n])).tolist() for n in cams if n in pos}
        try:
            gsd_info = _gsd_from_model(rec, cams, full_size, sfm_dir)
        except Exception as exc:  # noqa: BLE001
            warn('GSD from the tie points not computed (%s)' % exc)
            gsd_info = None
        try:        # Stage 4 diagnostics: the lens at every step (full-size pixels)
            cal = dict(camera_start=camera_start, lens_refine=lens_refine, keypoint_refine=keypoint_refine, gps_delay=gps_delay, gps_prior=gps_prior,
                       lens_centre=lens_centre, height_check=hc_info, cameras={})
            for cid, cam in rec.cameras.items():
                nm = next((im.name for im in rec.images.values() if im.camera_id == cid), None)
                k = float(full_size[nm][0]) / float(cam.width) if nm in full_size else 1.0
                q = [float(v) for v in cam.params]
                fw, fh = (full_size[nm] if nm in full_size else (cam.width * k, cam.height * k))
                cal['cameras'][str(cid)] = dict(model=str(cam.model_name), width=int(fw), height=int(fh), fx=q[0] * k, fy=q[1] * k if len(q) > 1 else q[0] * k,
                                                centre_offset_px=((q[2] - cam.width / 2) * k, (q[3] - cam.height / 2) * k) if len(q) > 3 else None,
                                                params_working=q)
            write_json(os.path.join(sfm_dir, 'camera_calibration_summary.json'), cal)
        except Exception as exc:  # noqa: BLE001
            warn('camera calibration summary not written (%s)' % exc)
        result = dict(work_crs=work_crs.to_wkt(), work_epsg=work_crs.to_epsg(), names=names_reg, cuda=cuda_info,
                      missing=missing, full_size=full_size, sfm_size=sfm_size,
                      cams={n: {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in c.items()} for n, c in cams.items()},
                      gps_residuals=cam_res, reprojection_px=reproj, gcp=(None if not gcp_info else
                      dict(residuals=gcp_info['residuals'], s=gcp_info['s'], summary=gcp_info['summary'])),
                      gcp_transform=_T_json(gcp_T), gps_rms_xy=gps_rms_xy,
                      cams_gps={n: {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in c.items()}
                                for n, c in cams_gps.items()},
                      gps_inliers=sorted(gps_in),
                      gps_report=gps_report,
                      sfm_params=sfm_params(P),
                      camera_start=camera_start,
                      lens_refine=lens_refine, keypoint_refine=keypoint_refine, gps_delay=gps_delay, gps_prior=gps_prior, lens_centre=lens_centre,
                      height_check=hc_info,
                      gsd=(None if not gsd_info else {k: v for k, v in gsd_info.items() if k != 'per_image'}),
                      gsd_per_image=(None if not gsd_info else gsd_info['per_image']),
                      exif={n: {k: exif[n][k] for k in ('orientation', 'make', 'model', 'focal', 'f35')} for n in names})
        write_json(paths.w('sfm.json'), result)
        try:        # Level 1 camera learning: keep this lens calibration on THIS PC for the next run (nothing is sent anywhere)
            from . import camera_prior
            camera_prior.learn(result, os.path.basename(os.path.normpath(paths.root)), log)
        except Exception as exc:  # noqa: BLE001
            warn('camera calibration not saved to this PC (%s)' % exc)
        np.savez(paths.w('sparse.npz'), xyz=pts_w, rgb=cols.astype(np.uint8), obs=obs)

        write_frame_files(paths, result, pts_w, cols)
        try:        # Stage 2 diagnostics: read-only, never stops a run
            from . import match_diag
            ms = match_diag.export(db, names, pairs, sfm_dir, model_dir=os.path.join(sfm_dir, 'model'),
                                   full_size=full_size, sfm_size=sfm_size, reprojection_px=reproj,
                                   seconds=time.time() - t0)
            log('Stage 2 diagnostics: keypoints/photo median %s, matched keypoints/photo median %s, '
                '%d of %d pairs verified, %d tie points, %d observations, reprojection %s px full-res '
                '(stage2_matching_summary.json)'
                % (ms['keypoints_per_image']['median'], ms['matched_keypoints_per_image']['median'],
                   ms['verified_pairs'], ms['candidate_pairs'], ms['tie_points'], ms['observations'],
                   ms['reprojection_px_full_res_equivalent']))
        except Exception as exc:  # noqa: BLE001
            warn('Stage 2 diagnostics not written (%s)' % exc)
        log('Reconstruction summary: %d cameras of %d photos, %d tie points, reprojection error %.2f px'
            % (len(cams), len(names), len(pts_w), reproj))
        log('Reconstruction diagnostics: %d / %d cameras' % (len(cams), len(names)))
        log('Matching photos & camera path: done')
    return result


# ---------------------------------------------------------------------------
# GCP correction (shared by a full run and the fast GCP update)
# ---------------------------------------------------------------------------
def _T_json(T):
    s, R, t = T
    return dict(s=float(s), R=np.asarray(R, float).tolist(), t=np.asarray(t, float).tolist())


def _T_from_json(d):
    return float(d['s']), np.asarray(d['R'], float), np.asarray(d['t'], float)


IDENTITY = (1.0, np.eye(3), np.zeros(3))


def _move_cams(cams, T):
    """X' = s R X + t applied to the cameras (rotation follows the world)."""
    s, R, t = T
    return {n: make_cam(c['K'], c['dist'], c['R'] @ R.T, s * (R @ c['C']) + t, c['w'], c['h'], c.get('model')) for n, c in cams.items()}


def _move_pts(P, T):
    s, R, t = T
    return (s * (R @ np.asarray(P, float).T)).T + t if len(P) else P


def _invert(T):
    s, R, t = T
    return 1.0 / s, R.T, -(R.T @ t) / s


def _compose(A, B):
    """A after B"""
    sa, Ra, ta = A
    sb, Rb, tb = B
    return sa * sb, Ra @ Rb, sa * (Ra @ tb) + ta


def apply_gcps(paths, cams, pts_w, exif, full_size, gcp_crs, gcp_obs, work_crs, gps_rms_xy, gps_pos=None, fresh=False):
    """GPS-georeferenced cameras -> GCP-corrected cameras; writes (or clears) the GCP
    accuracy files. Returns (cams, points, gcp_info or None, transform).
    The correction is the one whose check points (each GCP left out) come out best:
    a shift, a 7-parameter similarity, or a bundle adjustment with the GCPs inside
    (photo GPS keeps the block's shape, its constant offset estimated as a bias).
    For the bundle, `transform` is the similarity that best moves the old cameras
    onto the adjusted ones (used to move products that already exist).
    fresh=True: a full run, no depth maps / cloud / mesh exist yet, so the bundle may reshape
    the camera block more (see _try_bundle). The fast GCP update keeps fresh=False."""
    gcp_info = None
    T = IDENTITY
    if gcp_obs:
        cams_full = {n: scaled(c, *full_size[n]) for n, c in cams.items()}
        gcp_info = geo.gcp_correction(cams_full, exif, gcp_crs, gcp_obs, work_crs, gps_rms_xy=gps_rms_xy)
        if gcp_info:
            T = (float(gcp_info['s']), np.asarray(gcp_info['R'], float), np.asarray(gcp_info['t'], float))
            moved = _move_cams(cams, T)
            if gps_pos and os.environ.get('PARALLAX3D_GCP_BUNDLE', '1').strip().lower() not in ('0', 'off', 'no'):
                moved, T = _try_bundle(paths, cams, moved, T, gps_pos, gcp_info, full_size, fresh=fresh)
            cams = moved
            pts_w = _move_pts(pts_w, T)
            _write_gcp_reports(paths, gcp_info, {n: scaled(c, *full_size[n]) for n, c in cams.items()}, full_size)
    if not gcp_info:
        _clear_gcp_reports(paths)
    return cams, pts_w, gcp_info, T


def _try_bundle(paths, cams_gps, moved, T, gps_pos, gcp_info, full_size, fresh=False):
    """Run the GCP bundle adjustment from the corrected cameras; keep it only when its
    check points beat the simple correction. Updates gcp_info in place when used."""
    from . import gcp_bundle
    res = gcp_info['residuals']
    cur = np.array([[r['checkpoint'][k] for k in ('dx', 'dy', 'dz')] for r in res if 'checkpoint' in r])
    if len(res) < 3 or len(cur) < len(res):
        return moved, T
    cur_rms = float(np.sqrt((cur ** 2).sum(1).mean()))
    model = gcp_info['summary'].get('model', 'shift')
    # GPS positions in the corrected frame: the bundle estimates the remaining bias
    gps = {n: np.asarray(p, float) for n, p in gps_pos.items() if n in moved}
    log('GCP bundle adjustment: GCPs inside the camera solution (%d GCPs, photo GPS with bias)' % len(res))
    try:
        cand = gcp_bundle.candidate(os.path.join(paths.work, 'sfm'), moved, gps, res, full_size)
    except Exception as exc:  # noqa: BLE001
        warn('GCP bundle adjustment failed (%s); the %s correction is kept' % (exc, model))
        return moved, T
    if cand is None:
        log('GCP bundle adjustment: not possible for this project (camera model or GCP marks missing); '
            'the %s correction is kept' % model)
        return moved, T
    log('GCP bundle adjustment: check points %.3f m (bundle) vs %.3f m (%s), %.0f s'
        % (cand['loo_rms3'], cur_rms, model, cand['info']['seconds_total']))
    if not cand['loo_rms3'] < cur_rms:
        log('GCP bundle adjustment: no better than the %s correction; that one is kept' % model)
        return moved, T
    new = cand['cams']
    names = sorted(new)
    A = np.array([cams_gps[n]['C'] for n in names]); B = np.array([new[n]['C'] for n in names])
    s, R, t = geo.umeyama(A, B)
    T_b = (float(s), R, t)
    shape = np.linalg.norm(B - ((s * (R @ A.T)).T + t), axis=1)
    # same guard as the old quick GCP update: the GCPs may place the block, not bend it --
    # the depth maps, cloud and mesh on disk were made with the block's shape as it is
    limit = float(os.environ.get('PARALLAX3D_GCP_BUNDLE_MAX_SHAPE', '0.10'))
    if fresh and cand['loo_rms3'] < 0.9 * cur_rms:
        # Full run: nothing was built from the old camera shape yet, so the GCPs may bend the block
        # when they clearly help (check points at least 10% better), up to a larger limit.
        fresh_limit = float(os.environ.get('PARALLAX3D_GCP_BUNDLE_MAX_SHAPE_FRESH', '0.50'))
        if fresh_limit > limit:
            log('GCP bundle adjustment: full run, nothing built from the old camera shape yet; '
                'check points %.0f%% better, bend limit %.2f m' % (100.0 * (1.0 - cand['loo_rms3'] / cur_rms), fresh_limit))
            limit = fresh_limit
    if shape.max() > limit or geo._rot_deg(R) > 1.0:
        log('GCP bundle adjustment: it would bend the camera block by up to %.3f m (limit %.2f m); '
            'the %s correction is kept' % (float(shape.max()), limit, model))
        return moved, T
    sm = gcp_info['summary']
    for r in res:
        f, c = cand['fit'][r['label']], cand['loo'][r['label']]
        r.update(dx=float(f[0]), dy=float(f[1]), dz=float(f[2]),
                 checkpoint=dict(dx=float(c[0]), dy=float(c[1]), dz=float(c[2])))
    F = np.array([cand['fit'][r['label']] for r in res]); L = np.array([cand['loo'][r['label']] for r in res])
    rxy = lambda e: float(np.sqrt((e[:, :2] ** 2).sum(1).mean()))  # noqa: E731
    rz = lambda e: float(np.sqrt((e[:, 2] ** 2).mean()))  # noqa: E731
    sm.update(model='bundle', reason='bundle adjustment with the GCPs (check points %.3f m vs %s %.3f m)'
              % (cand['loo_rms3'], model, cur_rms),
              scale=float(s), rotation_deg=geo._rot_deg(R), shift=[float(v) for v in np.mean(B - A, 0)],
              residual_rms_xy=rxy(F), residual_rms_z=rz(F), checkpoint_rms_xy=rxy(L), checkpoint_rms_z=rz(L),
              checkpoint_rms_3d_bundle=cand['loo_rms3'],
              bundle=dict(gps_bias=cand['info']['gps_bias'], gps_sigma=cand['info']['gps_sigma'],
                          tie_rms_px=cand['info']['tie_rms_px'], tie_points=cand['info']['tie_points'],
                          camera_shape_change_max_m=float(shape.max()), seconds=cand['info']['seconds_total']))
    gcp_info['s'], gcp_info['R'], gcp_info['t'] = T_b
    log('GCP bundle adjustment used: residual RMS xy %.3f m, z %.3f m; check points xy %.3f m, z %.3f m; '
        'cameras reshaped by up to %.3f m' % (rxy(F), rz(F), rxy(L), rz(L), float(shape.max())))
    return new, T_b


def _old_gcp_transform(result):
    """The GCP correction an earlier run applied, or None when it cannot be known."""
    if result.get('gcp_transform'):
        return _T_from_json(result['gcp_transform'])
    g = result.get('gcp')
    if not g:
        return IDENTITY
    sm = g.get('summary') or {}
    if sm.get('model') in ('shift', 'shift_z') and sm.get('shift') is not None:
        return 1.0, np.eye(3), np.asarray(sm['shift'], float)
    return None


def reapply_gcps(paths):
    """Fast GCP update: keep the camera solution of the last run, take its GCP
    correction off, fit the correction for the current gcp_list.txt and write the
    camera files again. No feature matching or bundle adjustment.
    Returns dict(delta=(s, R, t) moving the old map coordinates to the new ones,
    ref_old, ref_new) or a string saying why a full run is needed."""
    from .common import read_json
    result = read_json(paths.w('sfm.json'))
    if not result or not result.get('cams'):
        return 'no camera solution from the last run'
    T_old = _old_gcp_transform(result)
    if T_old is None:
        return 'the last run used a GCP correction this update cannot undo'
    gcp_crs, gcp_obs = geo.read_gcp_file(os.path.join(paths.root, 'gcp_list.txt'))
    work_crs = geo.CRS.from_user_input(result['work_crs'])
    exif = result['exif']
    full_size = {n: tuple(v) for n, v in result['full_size'].items()}
    cams_f = {n: {k: (np.asarray(v, float) if k in ('K', 'R', 'C', 'dist') else v) for k, v in c.items()}
              for n, c in result['cams'].items()}
    inv = _invert(T_old)
    if result.get('cams_gps'):
        # exact GPS-only cameras (a bundle-adjusted GCP solution is not a pure similarity)
        cams0 = {n: {k: (np.asarray(v, float) if k in ('K', 'R', 'C', 'dist') else v) for k, v in c.items()}
                 for n, c in result['cams_gps'].items()}
    else:
        cams0 = _move_cams(cams_f, inv)
    sp = np.load(paths.w('sparse.npz'))
    xyz, rgb, obs = sp['xyz'], sp['rgb'], sp['obs']
    pts0 = _move_pts(xyz, inv)
    pos = {n: cams_f[n]['C'] - np.asarray(r, float) for n, r in (result.get('gps_residuals') or {}).items() if n in cams_f}
    gps_rms_xy = result.get('gps_rms_xy')
    if gps_rms_xy is None and pos:
        r = np.array([cams0[n]['C'] - pos[n] for n in pos])
        h = np.hypot(r[:, 0], r[:, 1])
        keep = h <= 3 * max(float(np.median(h)), 1e-6)
        gps_rms_xy = float(np.sqrt((h[keep] ** 2).mean())) if keep.any() else None
    inl = set(result.get('gps_inliers') or pos)
    cams, pts_w, gcp_info, T_new = apply_gcps(paths, cams0, pts0, exif, full_size, gcp_crs, gcp_obs, work_crs,
                                              gps_rms_xy, gps_pos={n: p for n, p in pos.items() if n in inl})
    fr_old = read_json(paths.w('frame.json'), {}) or {}
    ref_old = np.asarray(fr_old.get('ref') or [0, 0, 0], float)
    result['cams'] = {n: {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in c.items()} for n, c in cams.items()}
    result['gps_residuals'] = {n: (cams[n]['C'] - pos[n]).tolist() for n in cams if n in pos}
    result['gcp'] = None if not gcp_info else dict(residuals=gcp_info['residuals'], s=gcp_info['s'],
                                                   summary=gcp_info['summary'])
    result['gcp_transform'] = _T_json(T_new)
    result['cams_gps'] = {n: {k: (v.tolist() if hasattr(v, 'tolist') else v) for k, v in c.items()}
                          for n, c in cams0.items()}
    result['gps_rms_xy'] = gps_rms_xy
    write_json(paths.w('sfm.json'), result)
    np.savez(paths.w('sparse.npz'), xyz=pts_w, rgb=rgb, obs=obs)
    frame = write_frame_files(paths, result, pts_w, rgb)
    delta = _compose(T_new, inv)
    log('GCP update: camera solution of the last run kept; correction %s'
        % ('removed (no usable GCP marks)' if not gcp_info else gcp_info['summary'].get('reason', '')))
    return dict(delta=delta, ref_old=ref_old if fr_old.get('kind') == 'utm_offset' else None,
                ref_new=np.asarray(frame.ref, float))


# ---------------------------------------------------------------------------
# GCP accuracy files read by the Parallax3D app
# ---------------------------------------------------------------------------
GCP_STATS = ('opensfm', 'stats', 'ground_control_points.json')


FRAME_VERSION = 3   # 2: ODM frame (map coordinates minus a whole-metre offset, coords.txt written here)
                    # 3: shots carry the photo's EXIF orientation (GCP editor shows turned photos)


def write_frame_files(paths, result=None, pts_w=None, cols=None):
    """reference_lla.json, work/frame.json, odm_georeferencing/coords.txt and
    opensfm/reconstruction.json from the solved cameras. Uses only sfm.json +
    sparse.npz, so it can be redone without running SfM again."""
    from .common import read_json
    if result is None:
        result = read_json(paths.w('sfm.json'))
    if pts_w is None or cols is None:
        sp = np.load(paths.w('sparse.npz'))
        pts_w, cols = sp['xyz'], sp['rgb']
    work_crs = result['work_crs']
    cams = {n: {k: (np.asarray(v, float) if k in ('K', 'R', 'C', 'dist') else v) for k, v in c.items()}
            for n, c in result['cams'].items()}
    full_size = result['full_size']
    exif = result['exif']
    pos = {n: cams[n]['C'] - np.asarray(r, float) for n, r in (result.get('gps_residuals') or {}).items() if n in cams}
    ground = float(np.median(pts_w[:, 2])) if len(pts_w) else float(np.mean([c['C'][2] for c in cams.values()]))
    ref = geo.offset_ref([c['C'] for c in cams.values()])
    frame = geo.OffsetFrame(work_crs, ref)
    write_json(os.path.join(paths.opensfm, 'reference_lla.json'), frame.reference_lla())
    write_json(paths.w('frame.json'), dict(kind=frame.kind, version=FRAME_VERSION, ref=frame.ref.tolist(), ground=ground))
    geo.write_coords_txt(os.path.dirname(paths.pw('odm_georeferencing', 'coords.txt')), work_crs, frame.ref)
    rcams, shots = {}, {}
    for n, c in cams.items():
        fish = str(c.get('model') or '') == 'fisheye'
        ptype = 'fisheye_opencv' if fish else 'brown'
        key = 'v2 %s %s %d %d %s %.4f' % (exif[n]['make'] or 'unknown', exif[n]['model'] or 'unknown',
                                          c['w'], c['h'], ptype, c['K'][0, 0] / max(c['w'], c['h']))
        m = float(max(c['w'], c['h']))
        rcams[key] = dict(projection_type=ptype, width=int(full_size[n][0]), height=int(full_size[n][1]),
                          focal_x=c['K'][0, 0] / m, focal_y=c['K'][1, 1] / m,
                          c_x=(c['K'][0, 2] - (c['w'] - 1) / 2.0) / m, c_y=(c['K'][1, 2] - (c['h'] - 1) / 2.0) / m,
                          k1=float(c['dist'][0]), k2=float(c['dist'][1]))
        if fish:    # OpenCV fisheye: k1 k2 k3 k4
            rcams[key].update(k3=float(c['dist'][2]), k4=float(c['dist'][3]))
        else:
            rcams[key].update(p1=float(c['dist'][2]), p2=float(c['dist'][3]),
                              k3=float(c['dist'][4]) if len(c['dist']) > 4 else 0.0)
        Rl = frame.rot_to_local(c['R'])
        Cl = frame.to_local(c['C'][None])[0]
        try:
            orient = int((exif.get(n) or {}).get('orientation') or 1)
        except (TypeError, ValueError):
            orient = 1
        # cameras work in the raw stored pixels; 'orientation' tells the GCP tools how the
        # photo is turned for display (OpenSfM shot field), so marks map to the right pixels
        shots[n] = dict(rotation=angle_axis(Rl).tolist(), translation=(-Rl @ Cl).tolist(), camera=key,
                        orientation=orient if 1 <= orient <= 8 else 1,
                        gps_position=(frame.to_local(np.asarray(pos[n])[None])[0].tolist() if n in pos else None))
    step = max(1, len(pts_w) // 200000)
    pl = frame.to_local(pts_w[::step]) if len(pts_w) else np.zeros((0, 3))
    points = {str(i): dict(coordinates=p.tolist(), color=[int(v) for v in col])
              for i, (p, col) in enumerate(zip(pl, cols[::step]))}
    write_json(os.path.join(paths.opensfm, 'reconstruction.json'), [dict(cameras=rcams, shots=shots, points=points)])
    return frame


def _clear_gcp_reports(paths):
    """a run without GCPs must not leave the accuracy of an earlier GCP run behind"""
    for p in (paths.p(*GCP_STATS), paths.p('odm_georeferencing', 'gcp_residuals_summary.json'),
              paths.p('odm_georeferencing', 'gcp_residuals.csv')):
        try:
            if os.path.isfile(p):
                os.remove(p)
        except OSError:
            pass


def _write_gcp_reports(paths, info, cams_full, full_size):
    """opensfm/stats/ground_control_points.json (per-GCP error + every mark's reprojection,
    the format the app's GCP accuracy panel reads) and odm_georeferencing/gcp_residuals_*"""
    from .camera import project
    entries = []
    for r in info['residuals']:
        X = np.array(r['surveyed'], float)
        obs = []
        for o in r['observations']:
            c = cams_full.get(o['image'])
            if c is None:
                continue
            u, v, z = project(c, X[None])
            W, H = full_size[o['image']]
            if not (np.isfinite(u[0]) and np.isfinite(v[0]) and z[0] > 0):
                continue
            obs.append(dict(shot_id=o['image'], annotated=[o['x'] / W, o['y'] / H],
                            reprojected=[float(u[0]) / W, float(v[0]) / H],
                            reprojection_px=float(np.hypot(u[0] - o['x'], v[0] - o['y']))))
        entries.append(dict(id=r['label'], coordinates=r['surveyed'], error=[r['dx'], r['dy'], r['dz']],
                            checkpoint_error=([r['checkpoint'][k] for k in ('dx', 'dy', 'dz')] if 'checkpoint' in r else None),
                            gps_only_error=[r['gps_only'][k] for k in ('dx', 'dy', 'dz')], observations=obs))
    write_json(paths.pw(*GCP_STATS), entries)
    sm = info['summary']
    err = np.array([e['error'] for e in entries]) if entries else np.zeros((0, 3))

    def stats(e):
        if not len(e):
            return None
        h = np.hypot(e[:, 0], e[:, 1])
        return dict(count=len(e), mean=dict(zip('xyz', e.mean(0).tolist())), sigma=dict(zip('xyz', e.std(0).tolist())),
                    rms=dict(x=float(np.sqrt((e[:, 0] ** 2).mean())), y=float(np.sqrt((e[:, 1] ** 2).mean())),
                             z=float(np.sqrt((e[:, 2] ** 2).mean())), horizontal=float(np.sqrt((h ** 2).mean())),
                             total_3d=float(np.sqrt((e ** 2).sum(1).mean()))))
    chk = np.array([e['checkpoint_error'] for e in entries if e['checkpoint_error'] is not None])
    gps = np.array([e['gps_only_error'] for e in entries])
    write_json(paths.pw('odm_georeferencing', 'gcp_residuals_summary.json'), dict(
        engine='parallax3d-native', total_gcps=len(entries), gcp_accepted=len(entries), gcp_rejected=0,
        correction=sm, all_gcps=stats(err), checkpoints_leave_one_out=stats(chk) if len(chk) else None,
        gps_only=stats(gps), csv=paths.p('odm_georeferencing', 'gcp_residuals.csv')))
    with open(paths.pw('odm_georeferencing', 'gcp_residuals.csv'), 'w', encoding='utf-8') as f:
        f.write('gcp,marks,dx_m,dy_m,dz_m,checkpoint_dx_m,checkpoint_dy_m,checkpoint_dz_m,gps_only_dx_m,gps_only_dy_m,gps_only_dz_m,mean_reprojection_px\n')
        for e in entries:
            c = e['checkpoint_error'] or ['', '', '']
            px = [o['reprojection_px'] for o in e['observations']]
            f.write('%s,%d,%.4f,%.4f,%.4f,%s,%s,%s,%.4f,%.4f,%.4f,%s\n' % (
                e['id'], len(e['observations']), *e['error'], *[('%.4f' % v) if v != '' else '' for v in c],
                *e['gps_only_error'], ('%.2f' % (sum(px) / len(px))) if px else ''))
    if len(entries):
        log('GCP accuracy written: %s (mean mark reprojection %.1f px)' % (
            paths.p(*GCP_STATS),
            float(np.mean([o['reprojection_px'] for e in entries for o in e['observations']] or [0]))))
