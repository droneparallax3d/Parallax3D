# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D: exact SIFT matching on ANY GPU through OpenCL (Intel, AMD, NVIDIA), every keypoint kept.

The same job as gpu_match.py (Numba CUDA, NVIDIA only): per row of A and per column (row of B) the best
dot product, its index (first index on ties) and the second best, computed tile by tile so GPU memory
stays small for any keypoint count. The CPU decides the matches with gpu_match.decide() (COLMAP's
ratio test 0.8, distance 0.7, cross check). Integer dot products of uint8 descriptors: exact.

pyopencl ships in the venv; the OpenCL runtime comes with the normal Intel / AMD / NVIDIA display driver.
Device: PARALLAX3D_GENERAL_ENGINE_DEVICE (name, set by general_engine) if it is an OpenCL GPU, else the
first OpenCL GPU. A CPU OpenCL device is used only with PARALLAX3D_CL_ALLOW_CPU=1 (tests).
"""
import os

import numpy as np

from .gpu_match import decide, stats_cpu, synthetic, DIM

try:
    import pyopencl as cl
    _HAVE_CL = True
except Exception:  # noqa: BLE001
    cl = None
    _HAVE_CL = False

TM, TN, TK, RM, RN = 64, 64, 16, 4, 4
TY, TX = TM // RM, TN // RN          # 16 x 16 work items
ROW_CHUNK = 16384                    # rows of A per launch: column partials stay ~ (ROW_CHUNK/TM) * n2 * 12 bytes

_SRC = r'''
#define TM %(TM)d
#define TN %(TN)d
#define TK %(TK)d
#define RM %(RM)d
#define RN %(RN)d
#define TY %(TY)d
#define TX %(TX)d
#define NT (TX*TY)
#define DIM 128

inline int better(uint nb, int ni, uint b, int bi) {
    return nb > b || (nb == b && ni >= 0 && (bi < 0 || ni < bi));
}

__kernel __attribute__((reqd_work_group_size(TX, TY, 1)))
void k_match(__global const uchar* A, __global const uchar* B, const int n1, const int n2, const int row0,
             __global uint* rb, __global int* ri, __global uint* rs,
             __global uint* cpb, __global int* cpi, __global uint* cps)
{
    __local uint sA[TK * TM];
    __local uint sB[TK * TN];
    __local uint pb[TY * TN > TM * TX ? TY * TN : TM * TX];
    __local int  pi[TY * TN > TM * TX ? TY * TN : TM * TX];
    __local uint ps[TY * TN > TM * TX ? TY * TN : TM * TX];
    uint acc[RM * RN];
    uint best[RM]; int bidx[RM]; uint sec[RM];
    const int tx = get_local_id(0), ty = get_local_id(1);
    const int t = ty * TX + tx;
    const int slab = get_group_id(0);
    const int r0 = slab * TM;                 /* local row in this chunk */
    for (int i = 0; i < RM; i++) { best[i] = 0; bidx[i] = -1; sec[i] = 0; }
    const int ntile = (n2 + TN - 1) / TN;
    for (int ct = 0; ct < ntile; ct++) {
        const int c0 = ct * TN;
        for (int q = 0; q < RM * RN; q++) acc[q] = 0;
        for (int k0 = 0; k0 < DIM; k0 += TK) {
            for (int e = t; e < TM * TK; e += NT) {
                int r = e / TK, k = e %% TK;
                sA[k * TM + r] = (r0 + r < n1) ? (uint)A[(size_t)(r0 + r) * DIM + k0 + k] : 0u;
            }
            for (int e = t; e < TN * TK; e += NT) {
                int c = e / TK, k = e %% TK;
                sB[k * TN + c] = (c0 + c < n2) ? (uint)B[(size_t)(c0 + c) * DIM + k0 + k] : 0u;
            }
            barrier(CLK_LOCAL_MEM_FENCE);
            for (int k = 0; k < TK; k++) {
                uint av[RM], bv[RN];
                for (int i = 0; i < RM; i++) av[i] = sA[k * TM + ty + TY * i];
                for (int j = 0; j < RN; j++) bv[j] = sB[k * TN + tx + TX * j];
                for (int i = 0; i < RM; i++)
                    for (int j = 0; j < RN; j++) acc[i * RN + j] += av[i] * bv[j];
            }
            barrier(CLK_LOCAL_MEM_FENCE);
        }
        /* rows: running best / index / second over this thread's columns (increasing order) */
        for (int i = 0; i < RM; i++) {
            if (r0 + ty + TY * i < n1) {
                for (int j = 0; j < RN; j++) {
                    int c = c0 + tx + TX * j;
                    if (c < n2) {
                        uint v = acc[i * RN + j];
                        if (v > best[i]) { sec[i] = best[i]; best[i] = v; bidx[i] = c; }
                        else if (v > sec[i]) sec[i] = v;
                    }
                }
            }
        }
        /* columns: best / index / second over this thread's rows (increasing order) */
        for (int j = 0; j < RN; j++) {
            uint b = 0, s = 0; int bi = -1;
            int c = c0 + tx + TX * j;
            if (c < n2) {
                for (int i = 0; i < RM; i++) {
                    int r = r0 + ty + TY * i;
                    if (r < n1) {
                        uint v = acc[i * RN + j];
                        if (v > b) { s = b; b = v; bi = row0 + r; }
                        else if (v > s) s = v;
                    }
                }
            }
            int q = ty * TN + tx + TX * j;
            pb[q] = b; pi[q] = bi; ps[q] = s;
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        if (t < TN) {
            uint b = pb[t], s = ps[t]; int bi = pi[t];
            for (int yy = 1; yy < TY; yy++) {
                uint nb = pb[yy * TN + t], ns = ps[yy * TN + t]; int ni = pi[yy * TN + t];
                if (better(nb, ni, b, bi)) { s = max(ns, b); b = nb; bi = ni; }
                else s = max(s, nb);
            }
            if (c0 + t < n2) {
                size_t o = (size_t)slab * n2 + c0 + t;
                cpb[o] = b; cpi[o] = bi; cps[o] = s;
            }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    /* rows: merge the TX threads that share each row (disjoint column sets) */
    for (int i = 0; i < RM; i++) {
        int q = (ty + TY * i) * TX + tx;
        pb[q] = best[i]; pi[q] = bidx[i]; ps[q] = sec[i];
    }
    barrier(CLK_LOCAL_MEM_FENCE);
    if (t < TM && r0 + t < n1) {
        uint b = pb[t * TX], s = ps[t * TX]; int bi = pi[t * TX];
        for (int xx = 1; xx < TX; xx++) {
            uint nb = pb[t * TX + xx], ns = ps[t * TX + xx]; int ni = pi[t * TX + xx];
            if (better(nb, ni, b, bi)) { s = max(ns, b); b = nb; bi = ni; }
            else s = max(s, nb);
        }
        rb[row0 + r0 + t] = b; ri[row0 + r0 + t] = bi; rs[row0 + r0 + t] = s;
    }
}

/* merge this chunk's slabs into the running column statistics (earlier rows = lower indices) */
__kernel void k_colmerge(__global const uint* cpb, __global const int* cpi, __global const uint* cps,
                         const int nslab, const int n2,
                         __global uint* cb, __global int* ci, __global uint* cs)
{
    int c = get_global_id(0);
    if (c >= n2) return;
    uint b = cb[c], s = cs[c]; int bi = ci[c];
    for (int sl = 0; sl < nslab; sl++) {
        size_t o = (size_t)sl * n2 + c;
        uint nb = cpb[o], ns = cps[o]; int ni = cpi[o];
        if (better(nb, ni, b, bi)) { s = max(ns, b); b = nb; bi = ni; }
        else s = max(s, nb);
    }
    cb[c] = b; ci[c] = bi; cs[c] = s;
}
''' % dict(TM=TM, TN=TN, TK=TK, RM=RM, RN=RN, TY=TY, TX=TX)

_STATE = {}
_MODE = {}


def _pick_device():
    want = (os.environ.get('PARALLAX3D_GENERAL_ENGINE_DEVICE') or '').strip().lower()
    allow_cpu = os.environ.get('PARALLAX3D_CL_ALLOW_CPU', '').strip() in ('1', 'true', 'yes')
    gpus, cpus = [], []
    for p in cl.get_platforms():
        try:
            devs = p.get_devices()
        except Exception:  # noqa: BLE001
            continue
        for d in devs:
            (gpus if d.type & cl.device_type.GPU else cpus).append(d)
    # Integrated graphics (Intel UHD / Iris, shared memory) match slower than the CPU worker processes
    # (native_engine/cpu_match.py): left to the CPU workers unless PARALLAX3D_CL_INTEGRATED=1.
    if os.environ.get('PARALLAX3D_CL_INTEGRATED', '').strip() not in ('1', 'true', 'yes'):
        def _integrated(d):
            try:
                return bool(d.host_unified_memory)
            except Exception:  # noqa: BLE001
                return any(k in d.name.lower() for k in ('uhd', 'iris', 'hd graphics'))
        gpus = [d for d in gpus if not _integrated(d)]
    pool = gpus + (cpus if allow_cpu else [])
    if not pool:
        return None
    if want:
        for d in pool:
            if want in d.name.lower() or d.name.lower() in want:
                return d
    return pool[0]


def _ctx():
    if 'ctx' in _STATE:
        return _STATE['ctx']
    dev = _pick_device()
    if dev is None:
        _STATE['ctx'] = None
        return None
    ctx = cl.Context([dev])
    q = cl.CommandQueue(ctx)
    prg = cl.Program(ctx, _SRC).build()
    _STATE['kernels'] = (cl.Kernel(prg, 'k_match'), cl.Kernel(prg, 'k_colmerge'))
    _STATE['ctx'] = (ctx, q, prg, dev)
    return _STATE['ctx']


def available():
    if not _HAVE_CL:
        return False
    try:
        return _ctx() is not None
    except Exception:  # noqa: BLE001
        return False


def device_name():
    c = _STATE.get('ctx')
    return c[3].name.strip() if c else ''


def to_device(desc):
    """descriptors (n, 128) uint8 -> OpenCL buffer (kept for all pairs of a photo)"""
    ctx, q, prg, dev = _ctx()
    a = np.ascontiguousarray(desc, dtype=np.uint8)
    if not len(a):
        return None
    return cl.Buffer(ctx, cl.mem_flags.READ_ONLY | cl.mem_flags.COPY_HOST_PTR, hostbuf=a)


def stats(dA, dB, n1, n2, mode=None):
    """per row of A and per column: best dot, its index, second best (float32, exact)"""
    ctx, q, prg, dev = _ctx()
    mf = cl.mem_flags
    rb = cl.Buffer(ctx, mf.WRITE_ONLY, max(4, 4 * n1))
    ri = cl.Buffer(ctx, mf.WRITE_ONLY, max(4, 4 * n1))
    rs = cl.Buffer(ctx, mf.WRITE_ONLY, max(4, 4 * n1))
    zero = np.zeros(n2, np.uint32)
    cb = cl.Buffer(ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=zero)
    cs = cl.Buffer(ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=zero)
    ci = cl.Buffer(ctx, mf.READ_WRITE | mf.COPY_HOST_PTR, hostbuf=np.full(n2, -1, np.int32))
    chunk = max(TM, (ROW_CHUNK // TM) * TM)
    nslab_max = (min(chunk, n1) + TM - 1) // TM
    psz = max(4, nslab_max * n2 * 4)
    cpb = cl.Buffer(ctx, mf.READ_WRITE, psz)
    cpi = cl.Buffer(ctx, mf.READ_WRITE, psz)
    cps = cl.Buffer(ctx, mf.READ_WRITE, psz)
    k_match, k_col = _STATE['kernels']
    subs = []
    for row0 in range(0, n1, chunk):
        rows = min(chunk, n1 - row0)
        nslab = (rows + TM - 1) // TM
        a_rows = _sub(dA, row0, rows)
        if a_rows is not dA:
            subs.append(a_rows)
        k_match(q, (nslab * TX, TY), (TX, TY), a_rows, dB, np.int32(rows), np.int32(n2), np.int32(row0),
                rb, ri, rs, cpb, cpi, cps)
        gsz = ((n2 + 255) // 256) * 256
        k_col(q, (gsz,), (256,), cpb, cpi, cps, np.int32(nslab), np.int32(n2), cb, ci, cs)
    out = []
    for buf, n, dt in ((rb, n1, np.uint32), (ri, n1, np.int32), (rs, n1, np.uint32), (cb, n2, np.uint32), (ci, n2, np.int32), (cs, n2, np.uint32)):
        h = np.empty(n, dt)
        cl.enqueue_copy(q, h, buf)
        out.append(h)
    q.finish()
    for b in [rb, ri, rs, cb, ci, cs, cpb, cpi, cps] + subs:
        b.release()
    rbh, rih, rsh, cbh, cih, csh = out
    return [rbh.astype(np.float32), rih, rsh.astype(np.float32), cbh.astype(np.float32), cih, csh.astype(np.float32)]


def _sub(buf, row0, rows):
    """rows [row0, row0+rows) of a descriptor buffer (copy on the device when row0 > 0)"""
    if row0 == 0:
        return buf
    ctx, q, prg, dev = _ctx()
    sub = cl.Buffer(ctx, cl.mem_flags.READ_ONLY, rows * DIM)
    cl.enqueue_copy(q, sub, buf, byte_count=rows * DIM, src_offset=row0 * DIM)
    return sub


def match(dA, dB, n1, n2, max_ratio=0.8, max_distance=0.7, cross_check=True):
    return decide(stats(dA, dB, n1, n2), max_ratio, max_distance, cross_check)


def self_check(d1=None, d2=None, n=1500):
    """OpenCL statistics must equal the numpy reference exactly (synthetic pairs with ties, tile edges,
    more rows than one chunk, and a crop of a real pair). Returns (True, '') or (False, why)."""
    tests = [synthetic(300, 410, 1), synthetic(129, 257, 2), synthetic(1, 5, 3), synthetic(65, 63, 5)]
    if d1 is not None and d2 is not None and len(d1) and len(d2):
        rng = np.random.default_rng(4)
        a = d1[rng.choice(len(d1), min(n, len(d1)), replace=False)]
        b = d2[rng.choice(len(d2), min(n, len(d2)), replace=False)].copy()
        b[:min(len(a), len(b)) // 4] = a[:min(len(a), len(b)) // 4]
        tests.append((a, b))
    try:
        for k, (a, b) in enumerate(tests):
            g = stats(to_device(a), to_device(b), len(a), len(b))
            c = stats_cpu(a, b)
            if not all(np.array_equal(np.asarray(x, np.float64), np.asarray(y, np.float64)) for x, y in zip(g, c)):
                return False, 'OpenCL kernels differ from the CPU reference (test %d)' % k
    except Exception as e:  # noqa: BLE001
        return False, 'OpenCL kernels: %s: %s' % (type(e).__name__, str(e)[:200])
    _MODE['mode'] = 'opencl'
    return True, ''
