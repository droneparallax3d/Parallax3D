# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Pair photos, click-log rows and camera events by the *spacing* between shots.

Why this exists
---------------
Pairing "k-th photo with k-th click" breaks the moment the two lists are not
the same length: shots fired on the ground to set the rover, photos deleted
from the middle of a flight, a camera event the receiver missed. Everything
after the first mismatch is then shifted by one or more positions.

What the three sources always share is the *time pattern* of the shutter:

    photo EXIF time     whole seconds, camera clock (often wrong, but ticking)
    click-log GPSTime   whole seconds, GPS clock
    camera event        milliseconds, GPS clock, ~0.5 s after the click

Each pair differs by one constant offset (plus a little rounding), so the
sequence of gaps -- 5 s, 5 s, 664 s, 6 s, 3 s ... -- is the same in all three.
`align` finds the offset from the data and pairs the two lists with a
monotone longest-chain match, so a photo with no click (or a click with no
photo) is simply left unpaired instead of shifting its neighbours.

Nothing here is tuned to one dataset: the offset, the tolerance bands and the
ambiguity test are all derived from the lists passed in.
"""

from __future__ import annotations

import bisect
from typing import Dict, List, Optional, Sequence, Tuple

# Both lists are rounded to whole seconds in the worst case (+-0.5 s each) and
# the shutter delay of an event adds some jitter on top.
DEFAULT_TOL_SEC = 1.5
DIAGONAL_BONUS = 0.3
# When both lists carry shot counters (camera file number, click ImageNumber),
# a pair whose counter step from the previous pair matches on both sides earns
# this. Below 0.5 so two such links never outweigh one more pair.
COUNTER_STEP_BONUS = 0.45
# Fine offset search: tolerance = half the residual band + this margin, not below the minimum.
TIGHT_TOL_MIN_SEC = 0.7
TIGHT_TOL_MARGIN_SEC = 0.3
# Counters decide only when this share of the pairs keeps one counter offset.
COUNTER_TRUST_FRACTION = 0.9
# The best offset must beat every genuinely different offset by at least this
# much (score points ~ photos), or the pairing is reported as ambiguous.
AMBIGUITY_MIN_MARGIN = 2.0
AMBIGUITY_REL_MARGIN = 0.03


def _nearest_residual(b: Sequence[float], target: float) -> Optional[float]:
    k = bisect.bisect_left(b, target)
    best = None
    for q in (k - 1, k):
        if 0 <= q < len(b):
            r = b[q] - target
            if best is None or abs(r) < abs(best):
                best = r
    return best


def _kernel_score(a: Sequence[float], b: Sequence[float], off: float, tol: float) -> float:
    """Sum over `a` of how close its nearest `b` is (1 = exact, 0 = tol away).

    A plain "within tol" count is flat for sequences of 1-2 s gaps -- many wrong
    offsets match something -- while this peaks sharply at the true offset.
    """
    total = 0.0
    for x in a:
        r = _nearest_residual(b, x + off)
        if r is not None and abs(r) < tol:
            total += 1.0 - abs(r) / tol
    return total


def _candidate_offsets(a: Sequence[float], b: Sequence[float], tol: float, top: int = 40) -> List[float]:
    """Most-voted offsets from a spread of anchors in `a` against every `b`."""
    step = max(1, len(a) // 60)
    anchors = list(a[::step]) + list(a[-3:])
    votes: Dict[float, int] = {}
    for x in anchors:
        for y in b:
            d = round((y - x) * 2) / 2.0
            votes[d] = votes.get(d, 0) + 1
    ranked = sorted(votes.items(), key=lambda kv: -kv[1])[:top]
    return [d for d, _ in ranked]


def estimate_offset(a: Sequence[float], b: Sequence[float], tol: float = DEFAULT_TOL_SEC) -> Dict:
    """Offset `o` such that a[i] + o ~ b[j]; also says how sure it is."""
    if not a or not b:
        return {"offset": None, "hits": 0, "runner_up_hits": 0, "ambiguous": True, "candidates": []}
    scored = sorted(((_kernel_score(a, b, o, tol), o) for o in _candidate_offsets(a, b, tol)), reverse=True)
    best_score, best = scored[0]
    runner = 0.0
    distinct = [(best_score, best)]
    for sc, o in scored[1:]:
        if all(abs(o - d) > 2 * tol for _s, d in distinct):  # a genuinely different alignment
            if len(distinct) == 1:
                runner = sc
            distinct.append((sc, o))
        if len(distinct) >= 6:
            break
    return {
        "offset": _centre(a, b, best, tol),
        "hits": round(best_score, 1),
        "runner_up_hits": round(runner, 1),
        # a regular, featureless trigger interval fits many shifts equally well
        "ambiguous": best_score <= 0
        or runner >= best_score - max(AMBIGUITY_MIN_MARGIN, AMBIGUITY_REL_MARGIN * best_score),
        "candidates": [(round(sc, 1), _centre(a, b, o, tol)) for sc, o in distinct],
    }


def _centre(a: Sequence[float], b: Sequence[float], off: float, tol: float) -> float:
    """Move `off` to the middle of the residual band of the pairs near it.

    Whole-second stamps put the true residuals anywhere in a 1 s band; centring
    on the band (not on one edge of it) keeps the true pairs well inside the
    tolerance on both sides.
    """
    res = []
    for x in a:
        r = _nearest_residual(b, x + off)
        if r is not None and abs(r) < tol:
            res.append(r)
    if not res:
        return off
    res.sort()
    lo = res[int(0.1 * (len(res) - 1))]
    hi = res[int(round(0.9 * (len(res) - 1)))]
    return off + (lo + hi) / 2.0


class _Fenwick:
    """Prefix maximum over j with the (value, edge) that produced it."""

    def __init__(self, n: int):
        self.n = n
        self.t: List[Tuple[float, int]] = [(0.0, -1)] * (n + 2)

    def update(self, j: int, val: Tuple[float, int]) -> None:
        j += 1
        while j <= self.n + 1:
            if val > self.t[j]:
                self.t[j] = val
            j += j & -j

    def query(self, j: int) -> Tuple[float, int]:
        """best over indices < j"""
        best: Tuple[float, int] = (0.0, -1)
        while j > 0:
            if self.t[j] > best:
                best = self.t[j]
            j -= j & -j
        return best


def align(
    a: Sequence[float],
    b: Sequence[float],
    tol: float = DEFAULT_TOL_SEC,
    offset: Optional[float] = None,
    a_counter: Optional[Sequence[Optional[int]]] = None,
    b_counter: Optional[Sequence[Optional[int]]] = None,
) -> Dict:
    """Monotone one-to-one pairing of two sorted time lists (seconds).

    `a_counter` / `b_counter` (optional) are shot counters that advance with
    every shot on each side -- the camera's file number, the click log's
    ImageNumber. Whole-second times cannot tell two shots 1 s apart; the
    counters can: between two consecutive photos the file number and the
    ImageNumber must advance by the same amount, deleted photos included.

    Returns pairs [(i, j, residual_sec)], the unpaired indices of both lists
    and the offset/ambiguity information.
    """
    info = estimate_offset(a, b, tol) if offset is None else {"offset": offset, "ambiguous": False}
    off = info["offset"]
    if off is None:
        return {"pairs": [], "unmatched_a": list(range(len(a))), "unmatched_b": list(range(len(b))), **info}
    use_counters = (
        a_counter is not None and b_counter is not None and len(a_counter) == len(a) and len(b_counter) == len(b)
    )
    where: Dict[int, List[int]] = {}
    if use_counters:
        for j, c in enumerate(b_counter):  # type: ignore[arg-type]
            if c is not None:
                where.setdefault(int(c), []).append(j)

    # candidate edges: every (i, j) within tolerance
    edges: List[Tuple[int, int, float]] = []
    for i, x in enumerate(a):
        k = bisect.bisect_left(b, x + off - tol)
        while k < len(b) and b[k] <= x + off + tol:
            edges.append((i, k, b[k] - x - off))
            k += 1
    # Longest chain with strictly increasing i and j. Ties (whole-second rounding
    # makes +-1 s residuals common) go to the chain that keeps neighbours
    # together: a pair that continues the previous photo's pair -- by the shot
    # counters when there are any, else simply (i-1, j-1) -- earns a bonus, so
    # an off-by-one inside a run of correct pairs is never chosen.
    fw = _Fenwick(len(b))
    best_at: List[Tuple[float, int]] = [(0.0, -1)] * len(edges)
    edge_of = {(ed[0], ed[1]): n for n, ed in enumerate(edges)}
    idx = 0
    while idx < len(edges):
        end = idx
        while end < len(edges) and edges[end][0] == edges[idx][0]:
            end += 1
        staged = []
        for e in range(idx, end):
            i, j, r = edges[e]
            prev_val, prev_edge = fw.query(j)
            if use_counters:
                d = None
                ca, cb = a_counter[i], b_counter[j]  # type: ignore[index]
                cp = a_counter[i - 1] if i > 0 else None  # type: ignore[index]
                if ca is not None and cb is not None and cp is not None:
                    for jp in where.get(int(cb) - (int(ca) - int(cp)), []):
                        if jp < j and (i - 1, jp) in edge_of:
                            d = edge_of[(i - 1, jp)]
                if d is not None and best_at[d][0] + COUNTER_STEP_BONUS > prev_val:
                    prev_val, prev_edge = best_at[d][0] + COUNTER_STEP_BONUS, d
            else:
                d = edge_of.get((i - 1, j - 1))
                if d is not None and best_at[d][0] + DIAGONAL_BONUS > prev_val:
                    prev_val, prev_edge = best_at[d][0] + DIAGONAL_BONUS, d
            val = prev_val + 1.0 + 0.001 * (1.0 - min(abs(r), tol) / tol)
            best_at[e] = (val, prev_edge)
            staged.append((j, (val, e)))
        for j, v in staged:  # same photo must not chain to itself
            fw.update(j, v)
        idx = end
    top_val, top_edge = fw.query(len(b) + 1)
    chain: List[int] = []
    e = top_edge
    while e != -1:
        chain.append(e)
        e = best_at[e][1]
    chain.reverse()
    pairs = [(edges[e][0], edges[e][1], round(edges[e][2], 3)) for e in chain]
    paired_a = {p[0] for p in pairs}
    paired_b = {p[1] for p in pairs}
    return {
        "pairs": pairs,
        "unmatched_a": [i for i in range(len(a)) if i not in paired_a],
        "unmatched_b": [j for j in range(len(b)) if j not in paired_b],
        **info,
    }


def _band(a: Sequence[float], b: Sequence[float], off: float, tol: float) -> Tuple[float, float]:
    """(centre, half width) of the residual band of the pairs near `off`."""
    res = []
    for x in a:
        r = _nearest_residual(b, x + off)
        if r is not None and abs(r) < tol:
            res.append(r)
    if not res:
        return off, tol
    res.sort()
    lo = res[int(0.05 * (len(res) - 1))]
    hi = res[int(round(0.95 * (len(res) - 1)))]
    return off + (lo + hi) / 2.0, (hi - lo) / 2.0


def _mode_diff(pairs, a_counter, b_counter) -> Tuple[Optional[int], int]:
    diffs: Dict[int, int] = {}
    for i, j, _r in pairs:
        if a_counter[i] is not None and b_counter[j] is not None:
            d = int(a_counter[i]) - int(b_counter[j])
            diffs[d] = diffs.get(d, 0) + 1
    if not diffs:
        return None, 0
    k, n = max(diffs.items(), key=lambda kv: kv[1])
    return k, n


def _rescue(a, b, tol, off, al) -> Dict:
    """Pair photos the tight pass left out with a free click between their
    paired neighbours' clicks (never crossing an existing pair)."""
    pairs = sorted(al["pairs"])
    taken = {j for _i, j, _r in pairs}
    by_i = {i: j for i, j, _r in pairs}
    out = list(pairs)
    for i in al["unmatched_a"]:
        lo = max((by_i[p] for p in by_i if p < i), default=-1)
        hi = min((by_i[p] for p in by_i if p > i), default=len(b))
        best = None
        for j in range(lo + 1, hi):
            if j in taken:
                continue
            r = b[j] - a[i] - off
            if abs(r) <= tol and (best is None or abs(r) < abs(best[1])):
                best = (j, r)
        if best is not None:
            out.append((i, best[0], round(best[1], 3)))
            taken.add(best[0])
            by_i[i] = best[0]
    out.sort()
    # keep it monotone: drop any rescued pair that would cross another
    clean = []
    for p in out:
        if clean and p[1] <= clean[-1][1]:
            continue
        clean.append(p)
    al = dict(al)
    al["pairs"] = clean
    pa = {p[0] for p in clean}
    pb = {p[1] for p in clean}
    al["unmatched_a"] = [i for i in range(len(a)) if i not in pa]
    al["unmatched_b"] = [j for j in range(len(b)) if j not in pb]
    return al


def align_best(
    a: Sequence[float],
    b: Sequence[float],
    tol: float = DEFAULT_TOL_SEC,
    a_counter: Optional[Sequence[Optional[int]]] = None,
    b_counter: Optional[Sequence[Optional[int]]] = None,
) -> Dict:
    """`align`, with the clock offset chosen carefully -- whole-second stamps
    and shots 1-2 s apart make an offset one shot off look almost as good.

    1. Coarse offsets from the gap pattern (`estimate_offset`).
    2. Around each, offsets 0.25 s apart are tried with a TIGHT tolerance
       (half the measured residual band + a margin): only the true offset
       keeps every shot paired across irregular gaps; one shot off loses
       pairs wherever the gaps change.
    3. Among offsets that pair equally well, the shot counters (camera file
       number vs click ImageNumber), when they are consistent, pick the one
       that keeps one counter offset for the whole flight.
    4. Shots the tight pass left out are re-paired between their neighbours.
    The result says ``ambiguous`` when a different shot pairing explains the
    data as well -- then nothing should be trusted without another check.
    """
    est = estimate_offset(a, b, tol)
    if est.get("offset") is None:
        return align(a, b, tol)
    usable = bool(a_counter) and bool(b_counter) and sum(1 for c in a_counter if c is not None) >= 3 \
        and sum(1 for c in b_counter if c is not None) >= 3
    _c, half = _band(a, b, est["offset"], tol)
    tight = min(tol, max(TIGHT_TOL_MIN_SEC, half + TIGHT_TOL_MARGIN_SEC))

    trials = []
    seen = set()
    for _score, centre in est["candidates"]:
        for step in range(-8, 9):
            off = centre + 0.25 * step
            key = int(round(off * 4))
            if key in seen:
                continue
            seen.add(key)
            al = align(a, b, tight, offset=off,
                       a_counter=a_counter if usable else None, b_counter=b_counter if usable else None)
            k_off, n_k = _mode_diff(al["pairs"], a_counter, b_counter) if usable else (None, 0)
            res = sum(abs(r) for _i, _j, r in al["pairs"])
            trials.append({"off": off, "n": len(al["pairs"]), "res": res, "k": k_off, "nk": n_k, "al": al})
    best_n = max(t["n"] for t in trials)
    margin = max(AMBIGUITY_MIN_MARGIN, AMBIGUITY_REL_MARGIN * best_n)
    near = [t for t in trials if t["n"] >= best_n - margin]
    counters_agree = False
    if usable:
        top = max(near, key=lambda t: (t["nk"], t["n"], -t["res"]))
        counters_agree = top["n"] > 0 and top["nk"] >= COUNTER_TRUST_FRACTION * top["n"]
    # A rival is a DIFFERENT shot pairing that places at least as many photos
    # and fits (nearly) as well. One that places fewer photos has to assume
    # extra missing shots to be true, so it does not make the result ambiguous.
    best = top if counters_agree else max(trials, key=lambda t: (t["n"], -t["res"]))
    bi = {i: j for i, j, _r in best["al"]["pairs"]}

    def differs(t) -> bool:
        return any(i in bi and bi[i] != j for i, j, _r in t["al"]["pairs"])

    if counters_agree:
        rivals = [t for t in near if t["n"] >= best["n"] and t["nk"] >= best["nk"] - margin and differs(t)]
    else:
        rivals = [t for t in near if t["n"] >= best["n"] and differs(t)]
    runner = max((t["nk"] if counters_agree else t["n"]) for t in rivals) if rivals else 0
    al = _rescue(a, b, tol, best["off"], best["al"])
    al.update(
        {
            "offset": best["off"],
            "hits": best["nk"] if counters_agree else best["n"],
            "runner_up_hits": runner,
            "ambiguous": bool(rivals),
            "candidates": est["candidates"],
            "tight_tol_sec": round(tight, 2),
            "used_counters": counters_agree,
            "counter_offset": best["k"] if counters_agree else None,
            "counter_agreement": round(best["nk"] / best["n"], 3) if (usable and best["n"]) else None,
        }
    )
    if counters_agree:
        alternatives: Dict[int, Dict] = {}
        for t in sorted(trials, key=lambda t: (t["nk"], t["n"]), reverse=True):
            if t["k"] is not None and t["k"] not in alternatives:
                alternatives[t["k"]] = {"pairs": t["nk"], "offset": t["off"]}
        # counter offset -> (consistent pairs, clock offset) for every pairing tried
        al["alternatives"] = alternatives
    return al


def match_photos_clicks_events(
    photo_times: Sequence[float],
    click_times: Sequence[float],
    event_times: Sequence[float],
    tol: float = DEFAULT_TOL_SEC,
) -> Dict:
    """photo -> click -> event, each link found independently.

    All three lists must be sorted ascending, in seconds on any common scale
    *within a list* (the photo clock may be on a different scale than the
    other two; click and event times must both be UTC).
    """
    pc = align(photo_times, click_times, tol)
    ce = align(click_times, event_times, tol)
    click_to_event = {i: j for i, j, _ in ce["pairs"]}
    rows = []
    for i, j, r in pc["pairs"]:
        rows.append(
            {
                "photo": i,
                "click": j,
                "event": click_to_event.get(j),
                "photo_click_residual": r,
                "via": "click",
            }
        )
    # A photo whose click row is missing can still be paired with its camera
    # event directly: photo -> event = (photo -> click) + (click -> event).
    direct = 0
    leftover_photos = pc["unmatched_a"]
    if leftover_photos and pc.get("offset") is not None and ce.get("offset") is not None:
        taken = {row["event"] for row in rows if row["event"] is not None}
        free_events = [k for k in range(len(event_times)) if k not in taken]
        if free_events:
            sub = align(
                [photo_times[i] for i in leftover_photos],
                [event_times[k] for k in free_events],
                tol,
                offset=pc["offset"] + ce["offset"],
            )
            for a_i, b_j, r in sub["pairs"]:
                rows.append(
                    {
                        "photo": leftover_photos[a_i],
                        "click": None,
                        "event": free_events[b_j],
                        "photo_click_residual": None,
                        "via": "event_only",
                    }
                )
                direct += 1
            rows.sort(key=lambda row: row["photo"])
    placed = {row["photo"] for row in rows}
    return {
        "rows": rows,
        "photos_without_click": [i for i in range(len(photo_times)) if i not in placed],
        "clicks_without_photo": pc["unmatched_b"],
        "clicks_without_event": [j for j in range(len(click_times)) if j not in click_to_event],
        "events_without_click": ce["unmatched_b"],
        "paired_event_only": direct,
        "photo_click": {k: pc[k] for k in ("offset", "hits", "runner_up_hits", "ambiguous")},
        "click_event": {k: ce[k] for k in ("offset", "hits", "runner_up_hits", "ambiguous")},
    }
