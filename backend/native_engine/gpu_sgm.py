# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""T12.17: OpenCV StereoSGBM MODE_SGBM_3WAY on an NVIDIA GPU (Numba CUDA), same integer maths, same result.

The CPU code in OpenCV (modules/calib3d/src/stereosgbm.cpp, SGBM3WayMainLoop) works in 4 fixed horizontal
stripes; per stripe: Birchfield-Tomasi pixel cost on an x-Sobel image (clipped at 15) plus the raw image
(>> 2), a box sum (blockSize x blockSize, edges repeated, rows repeated at the stripe start), three SGM
paths (left->right, top->bottom, right->left), winner-take-all with OpenCV's SIMD tie rule, parabola
sub-pixel, a pseudo left-right check (disp12MaxDiff <= 0 is used as 1) and finally a 3x3 median.
This module does exactly that with one warp per image row / column for the paths. compute() returns the
same CV_16S disparity as cv2.StereoSGBM_create(..., mode=STEREO_SGBM_MODE_SGBM_3WAY).compute().
"""
import math
import os
import numpy as np
import cv2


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
    from numba import cuda, int32
    _HAVE_NUMBA = True
except Exception:            # numba / CUDA not installed: callers fall back to OpenCV on the CPU
    cuda = None
    _HAVE_NUMBA = False

SMAX = 32767
SMIN = -32768
NSTRIPES = 4
_KERNELS = {}


def _free_now():
    """give freed GPU memory back at once (Numba frees lazily); other workers' matchings need it"""
    try:
        cuda.current_context().deallocations.clear()
    except Exception:
        pass


def free_mb():
    """free GPU memory of this process's device in MB (None if unknown)"""
    try:
        return cuda.current_context().get_memory_info()[0] / 2.0 ** 20
    except Exception:
        return None


def release():
    """free this process's CUDA context (the main process only tests the GPU, the workers use it)"""
    if _HAVE_NUMBA:
        try:
            cuda.close()
        except Exception:
            pass


def available():
    """True when a CUDA GPU can run these kernels"""
    if not _HAVE_NUMBA:
        return False
    try:
        return bool(cuda.is_available())
    except Exception:
        return False


# ---------------------------------------------------------------- CPU part (cheap, exact)
def _prefilter(img):
    r = img.astype(np.int32)
    n = np.vstack([r[:1], r[:-1]]); s = np.vstack([r[1:], r[-1:]])
    sob = np.zeros_like(r)
    sob[:, 1:-1] = (r[:, 2:] - r[:, :-2]) * 2 + (n[:, 2:] - n[:, :-2]) + (s[:, 2:] - s[:, :-2])
    ch0 = np.clip(sob, -15, 15) + 15
    ch1 = r.copy()
    for ch in (ch0, ch1):
        ch[:, 0] = 15; ch[:, -1] = 15
    out = np.empty((2, 3) + img.shape, np.uint8)
    for c, v in enumerate((ch0, ch1)):
        vl = v.copy(); vl[:, :-1] = (v[:, :-1] + v[:, 1:]) // 2
        vr = v.copy(); vr[:, 1:] = (v[:, 1:] + v[:, :-1]) // 2
        out[c, 0] = v
        out[c, 1] = np.minimum(np.minimum(vl, vr), v)
        out[c, 2] = np.maximum(np.maximum(vl, vr), v)
    return out


# ---------------------------------------------------------------- GPU kernels
_PRE = {}


def _pre_kernel():
    """_prefilter on the GPU: img (H, W) uint8 -> out (2, 3, H, W) uint8, same numbers"""
    if 'k' in _PRE:
        return _PRE['k']

    @cuda.jit(device=True, inline=True)
    def val(img, c, y, x, H, W):
        # channel value at (y, x): c 0 = x-Sobel clipped to [-15, 15] + 15, c 1 = the image; ends 15
        if x == 0 or x == W - 1:
            return int32(15)
        if c == 1:
            return int32(img[y, x])
        yn = max(y - 1, 0)
        ys = min(y + 1, H - 1)
        sob = (int32(img[y, x + 1]) - int32(img[y, x - 1])) * 2 + (int32(img[yn, x + 1]) - int32(img[yn, x - 1])) \
            + (int32(img[ys, x + 1]) - int32(img[ys, x - 1]))
        return min(max(sob, -15), 15) + 15

    @cuda.jit
    def k_pre(img, out, H, W):
        i = cuda.grid(1)
        if i >= 2 * H * W:
            return
        c = i // (H * W)
        t = i % (H * W)
        y = t // W
        x = t % W
        v = val(img, c, y, x, H, W)
        vl = v
        if x < W - 1:
            vl = (v + val(img, c, y, x + 1, H, W)) // 2
        vr = v
        if x > 0:
            vr = (v + val(img, c, y, x - 1, H, W)) // 2
        out[c, 0, y, x] = v
        out[c, 1, y, x] = min(min(vl, vr), v)
        out[c, 2, y, x] = max(max(vl, vr), v)

    _PRE['k'] = k_pre
    return k_pre


def prefilter_gpu(img):
    """device array (2, 3, H, W) uint8 = _prefilter(img), computed on the GPU"""
    H, W = img.shape
    d_img = cuda.to_device(np.ascontiguousarray(img, dtype=np.uint8))
    out = cuda.device_array((2, 3, H, W), np.uint8)
    n = 2 * H * W
    _pre_kernel()[(n + 255) // 256, 256](d_img, out, H, W)
    return out


def _kernels(K, fast=False):
    """kernels for up to 32*K disparities (K values per warp lane, kept in registers).
    fast: warp shuffles for the block minimum / sum (real GPUs); else shared memory (also runs in
    Numba's CUDA simulator). Both give the same numbers; select_variant() checks them against OpenCV."""
    key = (K, bool(fast))
    if key in _KERNELS:
        return _KERNELS[key]

    @cuda.jit(device=True, inline=True)
    def sat(v):
        return min(max(v, -32768), 32767)

    @cuda.jit
    def k_pix(A1, A2, pix, s0, minX1, minD, D, W1, Rh):
        i = cuda.grid(1)
        n = Rh * W1 * D
        if i >= n:
            return
        d = i % D
        t = i // D
        xp = t % W1
        yl = t // W1
        y = s0 + yl
        x = xp + minX1
        x2 = x - (minD + d)
        cost = int32(0)
        for c in range(2):
            u = int32(A1[c, 0, y, x]); u0 = int32(A1[c, 1, y, x]); u1 = int32(A1[c, 2, y, x])
            v = int32(A2[c, 0, y, x2]); v0 = int32(A2[c, 1, y, x2]); v1 = int32(A2[c, 2, y, x2])
            c0 = max(max(int32(0), u - v1), v0 - u)
            c1 = max(max(int32(0), v - u1), u0 - v)
            m = min(c0, c1)
            if c == 1:
                m = m >> 2
            cost += m
        pix[yl, xp, d] = cost

    @cuda.jit
    def k_hbox(pix, hs, SW2, D, W1, Rh):
        i = cuda.grid(1)
        if i >= Rh * W1 * D:
            return
        d = i % D
        t = i // D
        xp = t % W1
        yl = t // W1
        acc = int32(0)
        for k in range(-SW2, SW2 + 1):
            xx = min(max(xp + k, 0), W1 - 1)
            acc += int32(pix[yl, xx, d])
        hs[yl, xp, d] = acc

    @cuda.jit
    def k_vbox(hs, C, SH2, D, W1, R, Rh, P2):
        # hs rows start at the stripe start s0; window rows are clamped to [s0, H-1] = [0, Rh-1]
        i = cuda.grid(1)
        if i >= R * W1 * D:
            return
        d = i % D
        t = i // D
        xp = t % W1
        r = t // W1
        acc = int32(P2)
        for k in range(-SH2, SH2 + 1):
            rr = min(max(r + k, 0), Rh - 1)
            acc += int32(hs[rr, xp, d])
        C[r, xp, d] = acc

    NS = 32 * K + 2          # shared row of the path values: index d + 1, sentinels (32767) around them

    if fast:
        @cuda.jit(device=True, inline=True)
        def bmin(red, v, lane):
            # the barrier also orders the shared-memory writes before it (as in the shared variant)
            cuda.syncthreads()
            m = v
            for o in (16, 8, 4, 2, 1):
                m = min(m, cuda.shfl_xor_sync(0xffffffff, m, o))
            return m

        @cuda.jit(device=True, inline=True)
        def bsum(red, v, lane):
            cuda.syncthreads()
            m = v
            for o in (16, 8, 4, 2, 1):
                m += cuda.shfl_xor_sync(0xffffffff, m, o)
            return m
    else:
        @cuda.jit(device=True, inline=True)
        def bmin(red, v, lane):
            # minimum over the 32 threads of the block (one warp per block)
            red[lane] = v
            cuda.syncthreads()
            m = red[0]
            for k in range(1, 32):
                m = min(m, red[k])
            cuda.syncthreads()
            return m

        @cuda.jit(device=True, inline=True)
        def bsum(red, v, lane):
            red[lane] = v
            cuda.syncthreads()
            m = int32(0)
            for k in range(32):
                m += red[k]
            cuda.syncthreads()
            return m

    @cuda.jit
    def k_top(C, T, D, W1, R, P1, P2):
        # one block (= one warp) per column x'; thread lane holds d = lane + 32 j
        w = cuda.blockIdx.x
        lane = cuda.threadIdx.x
        prv = cuda.shared.array(NS, int32)
        red = cuda.shared.array(32, int32)
        res = cuda.local.array(K, int32)
        for j in range(K):
            d = lane + 32 * j
            prv[d + 1] = 0 if d < D else 32767
        if lane == 0:
            prv[0] = 32767
            prv[NS - 1] = 32767
        cuda.syncthreads()
        pm = int32(0)
        for r in range(R):
            mp2 = sat(pm + P2)
            lm = int32(32767)
            for j in range(K):
                d = lane + 32 * j
                if d < D:
                    t = min(sat(min(prv[d], prv[d + 2]) + P1), min(prv[d + 1], mp2))
                    res[j] = sat(int32(C[r, w, d]) + sat(t - mp2))
                    lm = min(lm, res[j])
            cuda.syncthreads()
            for j in range(K):
                d = lane + 32 * j
                if d < D:
                    prv[d + 1] = res[j]
                    T[r, w, d] = res[j]
            pm = bmin(red, lm, lane)

    @cuda.jit
    def k_row(C, T, L, best, mins, dsub, D, W1, P1, P2):
        # one block (= one warp) per row: left path, then right path + sum + winner + sub-pixel
        r = cuda.blockIdx.x
        lane = cuda.threadIdx.x
        prv = cuda.shared.array(NS, int32)
        Ssh = cuda.shared.array(NS, int32)
        red = cuda.shared.array(32, int32)
        cls = cuda.shared.array(8, int32)
        res = cuda.local.array(K, int32)
        for j in range(K):
            d = lane + 32 * j
            prv[d + 1] = 0 if d < D else 32767
        if lane == 0:
            prv[0] = 32767
            prv[NS - 1] = 32767
        cuda.syncthreads()
        pm = int32(0)
        for xp in range(W1):
            mp2 = sat(pm + P2)
            lm = int32(32767)
            for j in range(K):
                d = lane + 32 * j
                if d < D:
                    t = min(sat(min(prv[d], prv[d + 2]) + P1), min(prv[d + 1], mp2))
                    res[j] = sat(int32(C[r, xp, d]) + sat(t - mp2))
                    lm = min(lm, res[j])
            cuda.syncthreads()
            for j in range(K):
                d = lane + 32 * j
                if d < D:
                    prv[d + 1] = res[j]
                    L[r, xp, d] = res[j]
            pm = bmin(red, lm, lane)
        for j in range(K):
            d = lane + 32 * j
            prv[d + 1] = 0 if d < D else 32767
        cuda.syncthreads()
        pm = int32(0)
        for q in range(W1):
            xp = W1 - 1 - q
            mp2 = sat(pm + P2)
            lm = int32(32767)
            sm = int32(32767)
            for j in range(K):
                d = lane + 32 * j
                if d < D:
                    t = min(sat(min(prv[d], prv[d + 2]) + P1), min(prv[d + 1], mp2))
                    res[j] = sat(int32(C[r, xp, d]) + sat(t - mp2))
                    lm = min(lm, res[j])
            cuda.syncthreads()
            for j in range(K):
                d = lane + 32 * j
                if d < D:
                    prv[d + 1] = res[j]
                    sv = sat(sat(res[j] + int32(L[r, xp, d])) + int32(T[r, xp, d]))
                    Ssh[d + 1] = sv
                    sm = min(sm, sv)
            pm = bmin(red, lm, lane)
            g = bmin(red, sm, lane)
            # winner: OpenCV's 8-lane SIMD rule (per lane the last block at the minimum, then the
            # smallest of those); with one minimum that is simply its position
            cnt = int32(0)
            first = int32(1 << 20)
            for j in range(K):
                d = lane + 32 * j
                if d < D and Ssh[d + 1] == g:
                    cnt += 1
                    first = min(first, d)
            cnt = bsum(red, cnt, lane)
            if cnt == 1:
                b = bmin(red, first, lane)
            else:
                if lane < 8:
                    mx = int32(-1)
                    d = lane
                    while d < D:
                        if Ssh[d + 1] == g:
                            mx = d
                        d += 8
                    cls[lane] = mx
                cuda.syncthreads()
                b = int32(1 << 20)
                for k in range(8):
                    if cls[k] >= 0:
                        b = min(b, cls[k])
                cuda.syncthreads()
            if lane == 0:
                best[r, xp] = b
                mins[r, xp] = g
                if 0 < b and b < D - 1:
                    s_m = Ssh[b]; s_0 = Ssh[b + 1]; s_p = Ssh[b + 2]
                    den = max(s_m + s_p - 2 * s_0, 1)
                    num = (s_m - s_p) * 16 + den
                    if num >= 0:
                        qv = num // (den * 2)
                    else:
                        qv = -((-num) // (den * 2))
                    dsub[r, xp] = b * 16 + qv
                else:
                    dsub[r, xp] = b * 16
            cuda.syncthreads()

    @cuda.jit
    def k_lrc(best, mins, dsub, disp2, cost2, out, W, W1, minX1, minD, disp12):
        # one thread per row: OpenCV's pseudo left-right check, x descending, strict improvement
        r = cuda.grid(1)
        if r >= best.shape[0]:
            return
        INV = (minD - 1) * 16
        for x in range(W):
            disp2[r, x] = INV
            cost2[r, x] = 32767
            out[r, x] = INV
        for q in range(W1):
            xp = W1 - 1 - q
            b = best[r, xp]
            x2 = xp + minX1 - (b + minD)
            if x2 >= 0 and x2 < W:
                if cost2[r, x2] > mins[r, xp]:
                    cost2[r, x2] = mins[r, xp]
                    disp2[r, x2] = b + minD
        for xp in range(W1):
            out[r, xp + minX1] = dsub[r, xp] + minD * 16
        for xp in range(W1):
            x = xp + minX1
            d1 = int32(out[r, x])
            if d1 == INV:
                continue
            _d = d1 >> 4
            d_ = (d1 + 15) >> 4
            _x = x - _d
            x_ = x - d_
            if 0 <= _x and _x < W and 0 <= x_ and x_ < W:
                a = disp2[r, _x]
                c = disp2[r, x_]
                if a >= minD and abs(a - _d) > disp12 and c >= minD and abs(c - d_) > disp12:
                    out[r, x] = INV

    _KERNELS[key] = (k_pix, k_hbox, k_vbox, k_top, k_row, k_lrc)
    return _KERNELS[key]


def mem_needed(H, W, numDisparities, blockSize=7):
    """bytes on the GPU for one compute() call (3 cost volumes of the largest stripe + small buffers)"""
    sz = int(math.ceil(H / float(NSTRIPES)))
    ov = (blockSize // 2 + 1) + int(math.ceil(0.1 * sz))
    rows = sz + ov + blockSize // 2 + 1
    return 3 * rows * W * int(numDisparities) * 2 + rows * W * 26 + 2 * 6 * H * W


def nvidia_gpu():
    """(name, free MB) of the first NVIDIA GPU from nvidia-smi, or None (no driver / no GPU)"""
    import os
    import shutil
    import subprocess
    smi = shutil.which('nvidia-smi') or os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), 'System32', 'nvidia-smi.exe')
    if not os.path.exists(smi):
        return None
    try:
        out = subprocess.run([smi, '--query-gpu=name,memory.free', '--format=csv,noheader,nounits'],
                             capture_output=True, text=True, timeout=20).stdout.strip().splitlines()
        name, free = [v.strip() for v in out[0].split(',')[:2]]
        return name, float(free)
    except Exception:
        return None


_VARIANT = {}
# (H, W, smallest, largest disparity), minDisparity, numDisparities, block (, True = reverse pair)
_TESTS = [((24, 200, 5, 90), 0, 112, 7), ((24, 200, 5, 90), -111, 112, 7, True),
          ((20, 120, 3, 40), 2, 48, 5), ((16, 80, 2, 12), 0, 16, 7)]


def _synthetic(H, W, dmin, dmax, seed):
    rng = np.random.default_rng(seed)
    base = cv2.GaussianBlur(rng.integers(0, 255, (H, W + dmax + 4)).astype(np.uint8), (3, 3), 0)
    img2 = base[:, :W].copy()
    img1 = np.zeros((H, W), np.uint8)
    xs = np.arange(W)
    for y in range(H):
        dd = dmin + (y * 3) % (dmax - dmin + 1)
        img1[y] = base[y, np.maximum(0, xs - dd)]
    img1 = np.clip(img1.astype(int) + rng.integers(-3, 4, img1.shape), 0, 255).astype(np.uint8)
    return img1, img2


def select_variant():
    """Run once per process: compare the GPU kernels with OpenCV on synthetic pairs (forward and reverse
    ranges, 1-4 disparity blocks, windows 5 and 7). Returns 'fast' or 'shared' (the first variant that
    gives OpenCV's numbers exactly), or None (GPU not usable: callers use OpenCV)."""
    if 'v' in _VARIANT:
        return _VARIANT['v']
    res, why = None, ''
    if available():
        tests = _TESTS
        for fast in (True, False):
            try:
                ok = True
                for k, t in enumerate(tests):
                    (H, W, a, b), mind, num, bs = t[0], t[1], t[2], t[3]
                    i1, i2 = _synthetic(H, W, a, b, 11 + k)
                    if len(t) > 4:
                        i1, i2 = i2, i1
                    ref = cv2.StereoSGBM_create(minDisparity=mind, numDisparities=num, blockSize=bs, P1=8 * bs * bs,
                                                P2=64 * bs * bs, disp12MaxDiff=-1, uniquenessRatio=0, speckleWindowSize=0,
                                                speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY).compute(i1, i2)
                    got = compute(i1, i2, mind, num, bs, 8 * bs * bs, 64 * bs * bs, variant='fast' if fast else 'shared')
                    if not np.array_equal(ref, got):
                        ok = False
                        why = '%s variant differs from OpenCV (test %d: %.3f %% of pixels)' % (
                            'fast' if fast else 'shared', k, 100.0 * float((ref != got).mean()))
                        break
                if ok:
                    res = 'fast' if fast else 'shared'
                    break
            except Exception as e:
                why = '%s: %s' % (type(e).__name__, str(e)[:200])
    _VARIANT['v'] = res
    _VARIANT['why'] = why
    return res


def compute(img1, img2, minDisparity, numDisparities, blockSize, P1, P2, disp12MaxDiff=-1,
            uniquenessRatio=0, median=True, variant=None):
    """same as cv2.StereoSGBM_create(minDisparity, numDisparities, blockSize, P1, P2, disp12MaxDiff,
    uniquenessRatio=0, speckleWindowSize=0, mode=SGBM_3WAY).compute(img1, img2)"""
    assert uniquenessRatio == 0, 'GPU SGBM: only uniquenessRatio = 0'
    H, W = img1.shape
    D = int(numDisparities); minD = int(minDisparity); maxD = minD + D
    SW2 = SH2 = blockSize // 2 if blockSize > 0 else 1
    P1 = P1 if P1 > 0 else 2
    P2 = max(P2 if P2 > 0 else 5, P1 + 1)
    disp12 = disp12MaxDiff if disp12MaxDiff > 0 else 1
    minX1 = max(maxD, 0); maxX1 = W + min(minD, 0); W1 = maxX1 - minX1
    INV = (minD - 1) * 16
    out = np.full((H, W), INV, np.int16)
    if W1 <= 0:
        return cv2.medianBlur(out, 3) if median else out
    K = max(1, (D + 31) // 32)
    if variant is None:
        variant = _VARIANT.get('v') or 'shared'
    k_pix, k_hbox, k_vbox, k_top, k_row, k_lrc = _kernels(K, variant == 'fast')
    A1 = prefilter_gpu(img1); A2 = prefilter_gpu(img2)
    sz = int(math.ceil(H / float(NSTRIPES)))
    ov = (blockSize // 2 + 1) + int(math.ceil(0.1 * sz))
    TPB = 256
    stripes = []
    for i in range(NSTRIPES):
        s0 = max(min(i * sz - ov, H), 0); s1 = min((i + 1) * sz, H)
        if s0 < s1:
            stripes.append((i, s0, s1, s1 - s0, min(s1 - 1 + SH2, H - 1) - s0 + 1))
    # one set of buffers for all 4 stripes (the largest stripe), views for the smaller ones
    RhM = max(st[4] for st in stripes); RM = max(st[3] for st in stripes)
    gA = cuda.device_array((RhM, W1, D), np.int16)
    gB = cuda.device_array((RhM, W1, D), np.int16)
    gL = cuda.device_array((RM, W1, D), np.int16)
    gbest = cuda.device_array((RM, W1), np.int32)
    gmins = cuda.device_array((RM, W1), np.int32)
    gdsub = cuda.device_array((RM, W1), np.int32)
    gdisp2 = cuda.device_array((RM, W), np.int32)
    gcost2 = cuda.device_array((RM, W), np.int32)
    gorow = cuda.device_array((RM, W), np.int16)
    for i, s0, s1, R, Rh in stripes:
        bufA = gA[:Rh]; bufB = gB[:Rh]
        n = Rh * W1 * D
        k_pix[(n + TPB - 1) // TPB, TPB](A1, A2, bufA, s0, minX1, minD, D, W1, Rh)
        k_hbox[(n + TPB - 1) // TPB, TPB](bufA, bufB, SW2, D, W1, Rh)
        C = gA[:R]
        n = R * W1 * D
        k_vbox[(n + TPB - 1) // TPB, TPB](bufB, C, SH2, D, W1, R, Rh, P2)
        T = gB[:R]
        k_top[W1, 32](C, T, D, W1, R, P1, P2)
        best = gbest[:R]; mins = gmins[:R]; dsub = gdsub[:R]
        k_row[R, 32](C, T, gL[:R], best, mins, dsub, D, W1, P1, P2)
        orow = gorow[:R]
        k_lrc[(R + 127) // 128, 128](best, mins, dsub, gdisp2[:R], gcost2[:R], orow, W, W1, minX1, minD, disp12)
        o = orow.copy_to_host()
        # assemble as OpenCV does (see sgm_ref): buffer row (dst_offset + yy - s0) read at (overlap + y - i*sz)
        dst_off = ov if i == 0 else 0
        for y in range(i * sz, s1):
            yy = ov + y - i * sz + s0 - dst_off
            out[y] = o[yy - s0] if s0 <= yy < s1 else INV
    bufA = bufB = C = T = best = mins = dsub = orow = None      # the views keep their buffers alive
    del gA, gB, gL, gbest, gmins, gdsub, gdisp2, gcost2, gorow, A1, A2, bufA, bufB, C, T, best, mins, dsub, orow
    _free_now()
    return cv2.medianBlur(out, 3) if median else out
