# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D T12.19: exact SIFT matching on an NVIDIA GPU (Numba CUDA), every keypoint kept.

COLMAP's GPU matcher needs a full n1 x n2 distance table (4 bytes each: ~60 GB for 122k keypoints), so
Parallax3D used the CPU matcher, which finds nearest neighbours with an approximate index. This module
computes the exact nearest neighbours tile by tile (a few hundred MB of GPU memory for any keypoint
count) and applies COLMAP's brute-force rules: ratio test 0.8, distance 0.7, cross check.

Dot products of the uint8 SIFT descriptors are integers below 2^24, so float32 sums are exact: the
per-row / per-column best, its index (first index on ties) and the second best are exactly what an
integer brute-force matcher gives. The final decisions are taken on the CPU with numpy (decide()).
"""
import math
import os

import numpy as np


def _load_system_cuda_driver():
    """Windows: load the NVIDIA driver (System32\\nvcuda.dll) before Numba does. The app puts
    SuperBuild\\install\\bin on PATH, which holds a small stand-in nvcuda.dll without the CUDA 12
    entry points; loading by name would pick that one ("Failed to get cuGetProcAddress_v2")."""
    if os.name != 'nt':
        return
    import ctypes
    sysdir = os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), 'System32')
    p = os.path.join(sysdir, 'nvcuda.dll')
    if not os.path.exists(p):
        return
    try:
        ctypes.WinDLL(p)
    except OSError:
        return
    # libraries that search PATH themselves: System32 just before any folder with another nvcuda.dll
    parts = os.environ.get('PATH', '').split(os.pathsep)
    norm = os.path.normcase(os.path.normpath(sysdir))
    for i, d in enumerate(parts):
        if d and os.path.normcase(os.path.normpath(d)) != norm and os.path.exists(os.path.join(d, 'nvcuda.dll')):
            parts = [x for x in parts if os.path.normcase(os.path.normpath(x or '.')) != norm]
            parts.insert(i, sysdir)
            os.environ['PATH'] = os.pathsep.join(parts)
            break


_load_system_cuda_driver()
os.environ.setdefault('NUMBA_CUDA_LOW_OCCUPANCY_WARNINGS', '0')

try:
    from numba import cuda, float32, int32, uint32
    _HAVE_NUMBA = True
except Exception:  # noqa: BLE001
    cuda = None
    _HAVE_NUMBA = False

KINV = np.float32(1.0 / (512 * 512))
DIM = 128
_K = {}


def available():
    if not _HAVE_NUMBA:
        return False
    try:
        return bool(cuda.is_available())
    except Exception:  # noqa: BLE001
        return False


_DP4A_SRC = r'''
extern "C" __device__ int p3d_dp4a(unsigned int* ret, unsigned int a, unsigned int b, unsigned int c)
{
    *ret = __dp4a(a, b, c);
    return 0;
}
'''
_DP4A = {}


def _dp4a_fn(mode):
    """dp4a(a, b, c) = c + sum of the 4 byte products of a and b (unsigned). 'dp4a': the GPU's own
    instruction (CUDA C, linked with NVRTC); 'dp4a_sw': the same sum in plain code (also runs in
    Numba's simulator)."""
    if mode in _DP4A:
        return _DP4A[mode]
    if mode == 'dp4a':
        import tempfile
        d = os.path.join(tempfile.gettempdir(), 'parallax3d_cuda')
        os.makedirs(d, exist_ok=True)
        src = os.path.join(d, 'p3d_dp4a.cu')
        if not os.path.exists(src) or open(src).read() != _DP4A_SRC:
            with open(src, 'w') as fh:
                fh.write(_DP4A_SRC)
        fn = cuda.declare_device('p3d_dp4a', 'uint32(uint32, uint32, uint32)')
        _DP4A[mode] = (fn, [src])
    else:
        @cuda.jit(device=True, inline=True)
        def fn(a, b, c):
            return (c + (a & 255) * (b & 255) + ((a >> 8) & 255) * ((b >> 8) & 255)
                    + ((a >> 16) & 255) * ((b >> 16) & 255) + ((a >> 24) & 255) * ((b >> 24) & 255))
        _DP4A[mode] = (fn, [])
    return _DP4A[mode]


def _kernels(TM=128, TN=128, TK=8, RM=8, RN=8, mode='fp32'):
    """tile kernels: a block takes TM rows of A and runs over all of B in TN-column tiles; each thread
    keeps RM x RN dot products in registers (rows ty + TY*i, columns tx + TX*j: no shared-memory bank
    conflicts). Descriptors are read as uint32 words (4 dimensions each)."""
    key = (TM, TN, TK, RM, RN, mode)
    if key in _K:
        return _K[key]
    if mode != 'fp32':
        return _kernels_dp(TM, TN, TK, RM, RN, mode)
    TY = TM // RM
    TX = TN // RN
    NT = TY * TX
    KW = TK // 4                       # uint32 words per tile row
    SA = TM * TK
    SB = TN * TK
    RMN = RM * RN
    PR = max(TM * TX, TY * TN)

    @cuda.jit(device=True, inline=True)
    def better(nb, ni, b, bi):
        # (nb, ni) beats (b, bi): larger dot, or the same dot at a lower index (COLMAP keeps the first)
        return nb > b or (nb == b and ni >= 0 and (bi < 0 or ni < bi))

    @cuda.jit
    def k_match(A, B, n1, n2, rb, ri, rs, cpb, cpi, cps):
        sA = cuda.shared.array(SA, float32)
        sB = cuda.shared.array(SB, float32)
        pb = cuda.shared.array(PR, float32)
        pi = cuda.shared.array(PR, int32)
        ps = cuda.shared.array(PR, float32)
        acc = cuda.local.array(RMN, float32)
        av = cuda.local.array(RM, float32)
        bv = cuda.local.array(RN, float32)
        best = cuda.local.array(RM, float32)
        bidx = cuda.local.array(RM, int32)
        sec = cuda.local.array(RM, float32)
        tx = cuda.threadIdx.x
        ty = cuda.threadIdx.y
        t = ty * TX + tx
        slab = cuda.blockIdx.x
        r0 = slab * TM
        for i in range(RM):
            best[i] = 0.0
            bidx[i] = -1
            sec[i] = 0.0
        ntile = (n2 + TN - 1) // TN
        for ct in range(ntile):
            c0 = ct * TN
            for q in range(RM * RN):
                acc[q] = 0.0
            for k0 in range(0, DIM // 4, KW):
                for e in range(t, TM * KW, NT):
                    r = e // KW
                    w = e % KW
                    word = 0
                    if r0 + r < n1:
                        word = A[r0 + r, k0 + w]
                    for bb in range(4):
                        sA[(w * 4 + bb) * TM + r] = float32((word >> (8 * bb)) & 255)
                for e in range(t, TN * KW, NT):
                    c = e // KW
                    w = e % KW
                    word = 0
                    if c0 + c < n2:
                        word = B[c0 + c, k0 + w]
                    for bb in range(4):
                        sB[(w * 4 + bb) * TN + c] = float32((word >> (8 * bb)) & 255)
                cuda.syncthreads()
                for kk in range(TK):
                    for i in range(RM):
                        av[i] = sA[kk * TM + ty + TY * i]
                    for j in range(RN):
                        bv[j] = sB[kk * TN + tx + TX * j]
                    for i in range(RM):
                        for j in range(RN):
                            acc[i * RN + j] += av[i] * bv[j]
                cuda.syncthreads()
            # rows: running best / index / second over this thread's columns (increasing order)
            for i in range(RM):
                if r0 + ty + TY * i < n1:
                    for j in range(RN):
                        c = c0 + tx + TX * j
                        if c < n2:
                            v = acc[i * RN + j]
                            if v > best[i]:
                                sec[i] = best[i]
                                best[i] = v
                                bidx[i] = c
                            elif v > sec[i]:
                                sec[i] = v
            # columns: best / index / second over this thread's rows of the block (increasing order)
            for j in range(RN):
                b = float32(0.0)
                bi = int32(-1)
                s = float32(0.0)
                c = c0 + tx + TX * j
                if c < n2:
                    for i in range(RM):
                        r = r0 + ty + TY * i
                        if r < n1:
                            v = acc[i * RN + j]
                            if v > b:
                                s = b
                                b = v
                                bi = r
                            elif v > s:
                                s = v
                q = ty * TN + tx + TX * j
                pb[q] = b
                pi[q] = bi
                ps[q] = s
            cuda.syncthreads()
            if t < TN:
                b = pb[t]
                bi = pi[t]
                s = ps[t]
                for yy in range(1, TY):
                    nb = pb[yy * TN + t]
                    ni = pi[yy * TN + t]
                    ns = ps[yy * TN + t]
                    if better(nb, ni, b, bi):
                        s = max(ns, b)
                        b = nb
                        bi = ni
                    else:
                        s = max(s, nb)
                if c0 + t < n2:
                    cpb[slab, c0 + t] = b
                    cpi[slab, c0 + t] = bi
                    cps[slab, c0 + t] = s
            cuda.syncthreads()
        # rows: merge the TX threads that share each row (disjoint column sets)
        for i in range(RM):
            q = (ty + TY * i) * TX + tx
            pb[q] = best[i]
            pi[q] = bidx[i]
            ps[q] = sec[i]
        cuda.syncthreads()
        if t < TM and r0 + t < n1:
            b = pb[t * TX]
            bi = pi[t * TX]
            s = ps[t * TX]
            for xx in range(1, TX):
                nb = pb[t * TX + xx]
                ni = pi[t * TX + xx]
                ns = ps[t * TX + xx]
                if better(nb, ni, b, bi):
                    s = max(ns, b)
                    b = nb
                    bi = ni
                else:
                    s = max(s, nb)
            rb[r0 + t] = b
            ri[r0 + t] = bi
            rs[r0 + t] = s

    @cuda.jit
    def k_colmerge(cpb, cpi, cps, nslab, n2, cb, ci, cs):
        c = cuda.grid(1)
        if c >= n2:
            return
        b = cpb[0, c]
        bi = cpi[0, c]
        s = cps[0, c]
        for sl in range(1, nslab):
            nb = cpb[sl, c]
            ni = cpi[sl, c]
            ns = cps[sl, c]
            if better(nb, ni, b, bi):
                s = max(ns, b)
                b = nb
                bi = ni
            else:
                s = max(s, nb)
        cb[c] = b
        ci[c] = bi
        cs[c] = s

    _K[key] = (k_match, k_colmerge, (TX, TY), TM)
    return _K[key]


def _kernels_dp(TM, TN, TK, RM, RN, mode):
    """the same tiles with integer dot products, 4 descriptor bytes per dp4a step (exact, uint32)"""
    key = (TM, TN, TK, RM, RN, mode)
    dp4a, links = _dp4a_fn(mode)
    TY = TM // RM
    TX = TN // RN
    NT = TY * TX
    KW = TK // 4
    PR = max(TM * TX, TY * TN)
    RMN = RM * RN
    SAW = TM * KW
    SBW = TN * KW
    jit = cuda.jit(link=links) if links else cuda.jit

    @cuda.jit(device=True, inline=True)
    def better(nb, ni, b, bi):
        return nb > b or (nb == b and ni >= 0 and (bi < 0 or ni < bi))

    @jit
    def k_match(A, B, n1, n2, rb, ri, rs, cpb, cpi, cps):
        sA = cuda.shared.array(SAW, uint32)
        sB = cuda.shared.array(SBW, uint32)
        pb = cuda.shared.array(PR, float32)
        pi = cuda.shared.array(PR, int32)
        ps = cuda.shared.array(PR, float32)
        acc = cuda.local.array(RMN, uint32)
        av = cuda.local.array(RM, uint32)
        bv = cuda.local.array(RN, uint32)
        best = cuda.local.array(RM, float32)
        bidx = cuda.local.array(RM, int32)
        sec = cuda.local.array(RM, float32)
        tx = cuda.threadIdx.x
        ty = cuda.threadIdx.y
        t = ty * TX + tx
        slab = cuda.blockIdx.x
        r0 = slab * TM
        for i in range(RM):
            best[i] = 0.0
            bidx[i] = -1
            sec[i] = 0.0
        ntile = (n2 + TN - 1) // TN
        for ct in range(ntile):
            c0 = ct * TN
            for q in range(RM * RN):
                acc[q] = 0
            for k0 in range(0, DIM // 4, KW):
                for e in range(t, TM * KW, NT):
                    r = e // KW
                    w = e % KW
                    word = uint32(0)
                    if r0 + r < n1:
                        word = A[r0 + r, k0 + w]
                    sA[w * TM + r] = word
                for e in range(t, TN * KW, NT):
                    c = e // KW
                    w = e % KW
                    word = uint32(0)
                    if c0 + c < n2:
                        word = B[c0 + c, k0 + w]
                    sB[w * TN + c] = word
                cuda.syncthreads()
                for w in range(KW):
                    for i in range(RM):
                        av[i] = sA[w * TM + ty + TY * i]
                    for j in range(RN):
                        bv[j] = sB[w * TN + tx + TX * j]
                    for i in range(RM):
                        for j in range(RN):
                            acc[i * RN + j] = dp4a(av[i], bv[j], acc[i * RN + j])
                cuda.syncthreads()
            for i in range(RM):
                if r0 + ty + TY * i < n1:
                    for j in range(RN):
                        c = c0 + tx + TX * j
                        if c < n2:
                            v = float32(acc[i * RN + j])
                            if v > best[i]:
                                sec[i] = best[i]
                                best[i] = v
                                bidx[i] = c
                            elif v > sec[i]:
                                sec[i] = v
            for j in range(RN):
                b = float32(0.0)
                bi = int32(-1)
                s = float32(0.0)
                c = c0 + tx + TX * j
                if c < n2:
                    for i in range(RM):
                        r = r0 + ty + TY * i
                        if r < n1:
                            v = float32(acc[i * RN + j])
                            if v > b:
                                s = b
                                b = v
                                bi = r
                            elif v > s:
                                s = v
                q = ty * TN + tx + TX * j
                pb[q] = b
                pi[q] = bi
                ps[q] = s
            cuda.syncthreads()
            if t < TN:
                b = pb[t]
                bi = pi[t]
                s = ps[t]
                for yy in range(1, TY):
                    nb = pb[yy * TN + t]
                    ni = pi[yy * TN + t]
                    ns = ps[yy * TN + t]
                    if better(nb, ni, b, bi):
                        s = max(ns, b)
                        b = nb
                        bi = ni
                    else:
                        s = max(s, nb)
                if c0 + t < n2:
                    cpb[slab, c0 + t] = b
                    cpi[slab, c0 + t] = bi
                    cps[slab, c0 + t] = s
            cuda.syncthreads()
        for i in range(RM):
            q = (ty + TY * i) * TX + tx
            pb[q] = best[i]
            pi[q] = bidx[i]
            ps[q] = sec[i]
        cuda.syncthreads()
        if t < TM and r0 + t < n1:
            b = pb[t * TX]
            bi = pi[t * TX]
            s = ps[t * TX]
            for xx in range(1, TX):
                nb = pb[t * TX + xx]
                ni = pi[t * TX + xx]
                ns = ps[t * TX + xx]
                if better(nb, ni, b, bi):
                    s = max(ns, b)
                    b = nb
                    bi = ni
                else:
                    s = max(s, nb)
            rb[r0 + t] = b
            ri[r0 + t] = bi
            rs[r0 + t] = s

    k_colmerge = _kernels(TM, TN, 8, RM, RN, 'fp32')[1]
    _K[key] = (k_match, k_colmerge, (TX, TY), TM)
    return _K[key]


def to_device(desc):
    """descriptors (n, 128) uint8 -> GPU array of (n, 32) uint32 words (kept for all pairs of a photo)"""
    return cuda.to_device(np.ascontiguousarray(desc, dtype=np.uint8).view(np.uint32))


_MODE = {}


def stats(dA, dB, n1, n2, tiles=None, mode=None):
    """GPU: per row of A and per column (row of B): best dot, its index, second best (float32, exact)"""
    mode = mode or _MODE.get('mode') or 'fp32'
    if tiles is None:
        tiles = (128, 128, 16 if mode != 'fp32' else 8, 8, 8)
    k_match, k_colmerge, (TX, TY), TM = _kernels(*tiles, mode=mode)
    nslab = (n1 + TM - 1) // TM
    rb = cuda.device_array(n1, np.float32)
    ri = cuda.device_array(n1, np.int32)
    rs = cuda.device_array(n1, np.float32)
    cpb = cuda.device_array((nslab, n2), np.float32)
    cpi = cuda.device_array((nslab, n2), np.int32)
    cps = cuda.device_array((nslab, n2), np.float32)
    k_match[nslab, (TX, TY)](dA, dB, n1, n2, rb, ri, rs, cpb, cpi, cps)
    cb = cuda.device_array(n2, np.float32)
    ci = cuda.device_array(n2, np.int32)
    cs = cuda.device_array(n2, np.float32)
    k_colmerge[(n2 + 255) // 256, 256](cpb, cpi, cps, nslab, n2, cb, ci, cs)
    out = [x.copy_to_host() for x in (rb, ri, rs, cb, ci, cs)]
    del cpb, cpi, cps, rb, ri, rs, cb, ci, cs
    try:
        cuda.current_context().deallocations.clear()     # free at once (Numba frees lazily)
    except Exception:  # noqa: BLE001
        pass
    return out


def mem_needed(n1, n2, TM=128):
    return (n1 + n2) * DIM + ((n1 + TM - 1) // TM) * n2 * 12 + (n1 + n2) * 24


def _one_way(best, idx, sec, max_ratio, max_distance):
    """COLMAP FindBestMatchesOneWayBruteForce from the integer dot products"""
    best = np.asarray(best, np.float32)
    sec = np.asarray(sec, np.float32)
    bd = np.arccos(np.minimum(KINV * best, np.float32(1.0))).astype(np.float32)
    sd = np.arccos(np.minimum(KINV * sec, np.float32(1.0))).astype(np.float32)
    ok = (best > 0) & (idx >= 0) & ~(bd > np.float32(max_distance)) & ~(bd >= np.float32(max_ratio) * sd)
    return np.where(ok, idx, -1)


def decide(st, max_ratio=0.8, max_distance=0.7, cross_check=True):
    """matches (k, 2) uint32 from stats(): ratio test, distance test, cross check"""
    rb, ri, rs, cb, ci, cs = st
    m12 = _one_way(rb, ri, rs, max_ratio, max_distance)
    k = np.nonzero(m12 >= 0)[0]
    if cross_check:
        m21 = _one_way(cb, ci, cs, max_ratio, max_distance)
        k = k[m21[m12[k]] == k]
    return np.stack([k, m12[k]], 1).astype(np.uint32)


def match(dA, dB, n1, n2, max_ratio=0.8, max_distance=0.7, cross_check=True, tiles=None, mode=None):
    return decide(stats(dA, dB, n1, n2, tiles, mode), max_ratio, max_distance, cross_check)


# ---------------------------------------------------------------- CPU reference (same numbers)
def stats_cpu(d1, d2, chunk=1024):
    A = np.ascontiguousarray(d1, np.float32)
    BT = np.ascontiguousarray(np.asarray(d2, np.float32).T)
    n1, n2 = len(A), BT.shape[1]
    rb = np.zeros(n1, np.float32); ri = np.full(n1, -1, np.int64); rs = np.zeros(n1, np.float32)
    cb = np.zeros(n2, np.float32); ci = np.full(n2, -1, np.int64); cs = np.zeros(n2, np.float32)
    for s0 in range(0, n1, chunk):
        M = A[s0:s0 + chunk] @ BT
        for axis in (1, 0):
            X = M if axis == 1 else M.T
            idx = X.argmax(1)
            r = np.arange(len(X))
            b = X[r, idx].copy()
            X[r, idx] = -1
            sc = np.maximum(X.max(1), 0) if X.shape[1] > 1 else np.zeros(len(X), np.float32)
            X[r, idx] = b
            if axis == 1:
                rb[s0:s0 + chunk], ri[s0:s0 + chunk], rs[s0:s0 + chunk] = b, idx, sc
            else:
                new = b > cb
                cs = np.where(new, np.maximum(cb, sc), np.maximum(cs, b))
                ci = np.where(new, idx + s0, ci)
                cb = np.where(new, b, cb)
    ri = np.where(rb > 0, ri, -1)
    ci = np.where(cb > 0, ci, -1)
    return [rb, ri, rs, cb, ci, cs]


def synthetic(n1, n2, seed):
    """SIFT-like test descriptors with true pairs, duplicate rows and duplicate columns (exact ties)"""
    rng = np.random.default_rng(seed)

    def norm(x):
        x = np.maximum(x, 0)
        x = x / np.maximum(np.linalg.norm(x, axis=1, keepdims=True), 1e-9) * 512
        return np.minimum(np.round(x), 255).astype(np.uint8)
    A = norm(rng.gamma(0.6, 1.0, (n1, DIM)))
    B = norm(rng.gamma(0.6, 1.0, (n2, DIM)))
    k = min(n1, n2) * 2 // 3
    if k:
        src = rng.choice(n1, k, replace=False)
        dst = rng.choice(n2, k, replace=False)
        B[dst] = norm(A[src].astype(float) + rng.normal(0, 6, (k, DIM)))
        if k >= 4:
            B[dst[0]] = B[dst[1]]
            A[src[2]] = A[src[3]]
    elif n1 and n2:
        B[0] = A[0]
    return A, B


def self_check(d1=None, d2=None, n=1500, modes=('dp4a', 'fp32')):
    """GPU statistics must equal the numpy reference exactly: synthetic pairs with ties (several tile
    edge cases) and, if given, a crop of a real pair. Tries the integer dp4a kernels first, then the
    float32 ones; the first mode that passes is used from then on. Returns (True, '') or (False, why)."""
    tests = [synthetic(300, 410, 1), synthetic(129, 257, 2), synthetic(1, 5, 3)]
    if d1 is not None and d2 is not None and len(d1) and len(d2):
        rng = np.random.default_rng(4)
        a = d1[rng.choice(len(d1), min(n, len(d1)), replace=False)]
        b = d2[rng.choice(len(d2), min(n, len(d2)), replace=False)].copy()
        b[:min(len(a), len(b)) // 4] = a[:min(len(a), len(b)) // 4]
        tests.append((a, b))
    why = ''
    for mode in modes:
        try:
            ok = True
            for k, (a, b) in enumerate(tests):
                g = stats(to_device(a), to_device(b), len(a), len(b), mode=mode)
                c = stats_cpu(a, b)
                if not all(np.array_equal(np.asarray(x, np.float64), np.asarray(y, np.float64)) for x, y in zip(g, c)):
                    ok = False
                    why = '%s kernels differ from the CPU reference (test %d)' % (mode, k)
                    break
            if ok:
                _MODE['mode'] = mode
                return True, ''
        except Exception as e:  # noqa: BLE001
            why = '%s kernels: %s: %s' % (mode, type(e).__name__, str(e)[:200])
    return False, why
