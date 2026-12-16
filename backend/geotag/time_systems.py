# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Time systems for geotagging: detect, convert to UTC, cross-check.

A drone flight mixes clocks that do NOT agree:

* RTKLIB / standard GNSS software .pos and _events.pos files are written in GPS time
  (GPST) unless their header says otherwise ("UTC", "JST").
* Flight-controller click logs (Euclid BFLog .clicks.csv "GPSTime") and u-blox
  NAV-PVT records carry UTC.
* GPST runs ahead of UTC by the accumulated leap seconds (18 s since
  2017-01-01). At survey speed that is 100-150 m along the flight line, so
  pairing a UTC click with a GPST position without converting puts every photo
  in the wrong place.

Everything in the geotagger is therefore kept in ONE reference: UTC.
Positions are converted from their file's own time system when they are read
(parse_pos_file), and when per-shutter camera events are available the click
log's clock is cross-checked against them (estimate_click_offset): the
residual left after conversion must be the camera's shutter delay (well under
a second). Anything larger -- a log written in GPST, local time, a wrong
leap-second count -- is measured from the data, corrected, and reported.
"""

from __future__ import annotations

import bisect
import math
import os
from datetime import datetime, timedelta
from typing import Dict, List, Optional, Sequence, Tuple

# UTC dates on which GPST - UTC increased by one second (IERS leap seconds),
# with the offset in force from that date. GPST started equal to UTC on
# 1980-01-06. No leap second has been inserted since 2017-01-01; the event
# cross-check below would expose (and correct) any future one.
_LEAP_STEPS: Tuple[Tuple[datetime, int], ...] = (
    (datetime(1981, 7, 1), 1),
    (datetime(1982, 7, 1), 2),
    (datetime(1983, 7, 1), 3),
    (datetime(1985, 7, 1), 4),
    (datetime(1988, 1, 1), 5),
    (datetime(1990, 1, 1), 6),
    (datetime(1991, 1, 1), 7),
    (datetime(1992, 7, 1), 8),
    (datetime(1993, 7, 1), 9),
    (datetime(1994, 7, 1), 10),
    (datetime(1996, 1, 1), 11),
    (datetime(1997, 7, 1), 12),
    (datetime(1999, 1, 1), 13),
    (datetime(2006, 1, 1), 14),
    (datetime(2009, 1, 1), 15),
    (datetime(2012, 7, 1), 16),
    (datetime(2015, 7, 1), 17),
    (datetime(2017, 1, 1), 18),
)

# Hours each named time system runs ahead of UTC, apart from leap seconds.
_FIXED_ZONE_HOURS = {"UTC": 0.0, "JST": 9.0}

# A shutter-to-log delay longer than this is not a delay: it is a clock that
# disagrees with GNSS time, and it is reported as such.
SHUTTER_DELAY_MAX_SEC = 2.0
# Widest clock disagreement searched for (covers local-time logs).
OFFSET_SEARCH_WINDOW_SEC = 15 * 3600.0
# A click and a camera event closer than this are treated as the same shot
# (click logs keep whole seconds; the shutter delay adds well under a second).
EVENT_MATCH_TOLERANCE_SEC = 1.0
# Expected event-minus-click time once the clocks agree: the shutter delay plus
# half a second on average from click logs that keep whole seconds.
TYPICAL_CLICK_TO_EVENT_SEC = 0.5


def gps_minus_utc_seconds(when: datetime) -> int:
    """Leap seconds GPST is ahead of UTC at `when` (either time scale: the
    18 s difference never changes the answer except within 18 s of a step)."""
    offset = 0
    for step_date, value in _LEAP_STEPS:
        if when >= step_date:
            offset = value
        else:
            break
    return offset


def detect_pos_time_system(path: str) -> Dict[str, str]:
    """Time system of an RTKLIB-style .pos file, read from its column header
    ("%  GPST  latitude(deg) ..."). RTKLIB's default -- GPST -- when the header
    does not say."""
    try:
        with open(path, "r", encoding="utf-8-sig", errors="ignore") as handle:
            for raw in handle:
                line = raw.strip()
                if not line:
                    continue
                if not line.startswith("%"):
                    break
                tokens = line.lstrip("%").split()
                if len(tokens) < 2:
                    continue
                low = line.lower()
                if "latitude" in low or "x-ecef" in low or "e-baseline" in low:
                    first = tokens[0].upper()
                    if first in ("GPST", "UTC", "JST"):
                        return {"system": first, "source": "file header"}
    except OSError:
        pass
    return {"system": "GPST", "source": "RTKLIB default (header does not name it)"}


def to_utc(t: datetime, system: str) -> datetime:
    """Convert a naive time in `system` (GPST / UTC / JST) to naive UTC."""
    system = (system or "GPST").upper()
    if system == "GPST":
        return t - timedelta(seconds=gps_minus_utc_seconds(t))
    hours = _FIXED_ZONE_HOURS.get(system, 0.0)
    return t - timedelta(hours=hours)


def _seconds(times: Sequence[datetime], epoch: datetime) -> List[float]:
    return [(t - epoch).total_seconds() for t in times]


def _support(clicks: Sequence[float], events: Sequence[float], offset: float, tol: float) -> Tuple[int, List[float]]:
    """How many clicks, shifted by `offset`, land within `tol` of an event,
    and their residuals (event - shifted click)."""
    count = 0
    residuals: List[float] = []
    for c in clicks:
        t = c + offset
        i = bisect.bisect_left(events, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(events):
                d = events[j] - t
                if best is None or abs(d) < abs(best):
                    best = d
        if best is not None and abs(best) <= tol:
            count += 1
            residuals.append(best)
    return count, residuals


def _pair_count(clicks: Sequence[float], events: Sequence[float], offset: float) -> int:
    epoch = datetime(2000, 1, 1)
    shifted = [epoch + timedelta(seconds=c + offset) for c in clicks]
    evs = [epoch + timedelta(seconds=e) for e in events]
    return sum(1 for j in assign_clicks_to_events(shifted, evs, EVENT_MATCH_TOLERANCE_SEC * 0.75) if j is not None)


def estimate_click_offset(click_times: Sequence[datetime], event_times: Sequence[datetime]) -> Dict:
    """Measure how far the click log's clock is from the camera events' clock.

    Both inputs are already in UTC. Every click/event difference within the
    search window is histogrammed; the strongest offsets are scored by how many
    clicks they place on an event. Regular trigger intervals make offsets one
    interval apart score alike, so among near-equal candidates the one closest
    to zero -- what correctly converted clocks give -- wins.
    """
    result: Dict = {
        "estimated": False,
        "offset_sec": 0.0,
        "support": 0,
        "clicks": len(click_times),
        "events": len(event_times),
    }
    if len(click_times) < 3 or len(event_times) < 3:
        result["reason"] = "too few clicks or camera events to measure the clock offset"
        return result

    epoch = min(min(click_times), min(event_times))
    clicks = sorted(_seconds(click_times, epoch))
    events = sorted(_seconds(event_times, epoch))

    counts: Dict[int, int] = {}
    try:
        import numpy as np

        ev = np.asarray(events)
        for start in range(0, len(clicks), 256):
            block = np.asarray(clicks[start : start + 256])
            diffs = (ev[None, :] - block[:, None]).ravel()
            diffs = diffs[np.abs(diffs) <= OFFSET_SEARCH_WINDOW_SEC]
            if diffs.size:
                keys, n = np.unique(np.floor(diffs).astype(np.int64), return_counts=True)
                for k, v in zip(keys.tolist(), n.tolist()):
                    counts[k] = counts.get(k, 0) + v
    except Exception:
        for c in clicks:
            lo = bisect.bisect_left(events, c - OFFSET_SEARCH_WINDOW_SEC)
            hi = bisect.bisect_right(events, c + OFFSET_SEARCH_WINDOW_SEC)
            for e in events[lo:hi]:
                k = int(math.floor(e - c))
                counts[k] = counts.get(k, 0) + 1
    if not counts:
        result["reason"] = "no camera event lies within %.0f h of any click" % (OFFSET_SEARCH_WINDOW_SEC / 3600)
        return result

    # Whole-second click stamps spread one true offset over two adjacent bins.
    paired = {k: counts.get(k, 0) + counts.get(k + 1, 0) for k in counts}
    candidates = sorted(paired, key=lambda k: paired[k], reverse=True)[:25]

    # Each candidate is centred on its own residuals, then scored by how many
    # clicks it pairs ONE-TO-ONE with an event. With a perfectly regular
    # trigger an offset one shot away still pairs all but the end shots, so
    # the count -- not just "is some event nearby" -- has to decide. Equal
    # counts go to the offset nearest a normal shutter delay.
    scored: List[Tuple[int, float, float, List[float]]] = []
    for k in candidates:
        best = None
        for step in range(0, 31):
            off = k - 0.5 + step * 0.1
            n, res = _support(clicks, events, off, EVENT_MATCH_TOLERANCE_SEC / 2.0)
            if best is None or n > best[0]:
                best = (n, off, res)
        n, off, res = best
        if res:
            res_sorted = sorted(res)
            off += res_sorted[len(res_sorted) // 2]
        pairs = _pair_count(clicks, events, off)
        n, res = _support(clicks, events, off, EVENT_MATCH_TOLERANCE_SEC)
        scored.append((pairs, off, n, res))

    top = max(s[0] for s in scored)
    pairs, off, n, res = min(
        (s for s in scored if s[0] == top), key=lambda s: abs(s[1] - TYPICAL_CLICK_TO_EVENT_SEC)
    )
    needed = max(3, int(math.ceil(0.5 * min(len(clicks), len(events)))))
    result.update(
        {
            "support": pairs,
            "offset_sec": round(off, 3),
            "residual_spread_sec": round(max(res) - min(res), 3) if res else None,
        }
    )
    if pairs < needed:
        result["reason"] = (
            "only %d of %d clicks line up with a camera event at any clock offset -- "
            "the click log and the event file may not be from the same flight" % (pairs, len(clicks))
        )
        return result
    result["estimated"] = True
    return result


def describe_offset(offset_sec: float, flight_time: Optional[datetime]) -> str:
    """Plain-language reading of a measured click-to-event clock offset."""
    leap = gps_minus_utc_seconds(flight_time) if flight_time else 18
    a = abs(offset_sec)
    if a <= SHUTTER_DELAY_MAX_SEC:
        return (
            "click log and GNSS agree after conversion; the %.2f s left is shutter delay plus "
            "the click log's whole-second time stamps" % offset_sec
        )
    if abs(a - leap) <= SHUTTER_DELAY_MAX_SEC:
        return (
            "click log is %.1f s off -- the %d s GPST/UTC leap-second difference "
            "(the log is in the other time scale); corrected" % (offset_sec, leap)
        )
    if a >= 1800:
        return "click log clock is %.2f h off GNSS time (looks like a local time zone); corrected" % (offset_sec / 3600.0)
    return "click log clock is %.1f s off GNSS time; corrected from the camera events" % offset_sec


def assign_clicks_to_events(
    click_times: Sequence[datetime],
    event_times: Sequence[datetime],
    tolerance_sec: float = EVENT_MATCH_TOLERANCE_SEC,
) -> List[Optional[int]]:
    """One-to-one, order-preserving pairing of clicks with camera events.

    `click_times` must already be clock-corrected. Each click gets the index of
    its camera event, or None when no event lies within `tolerance_sec` (a shot
    the receiver did not record). Pairs are chosen together, not greedily:
    the pairing that matches the most clicks with the smallest time residuals
    wins, and two clicks can never share an event or cross over in time --
    which matters when shots are a second apart and the log keeps whole seconds.
    """
    n = len(click_times)
    if not n or not event_times:
        return [None] * n
    epoch = min(min(click_times), min(event_times))
    clicks = _seconds(click_times, epoch)
    order_c = sorted(range(n), key=lambda i: clicks[i])
    ev_sorted = sorted(range(len(event_times)), key=lambda j: event_times[j])
    events = [(event_times[j] - epoch).total_seconds() for j in ev_sorted]

    gap_value = tolerance_sec + 0.01
    keys: List[int] = []  # last event position used, increasing
    gains: List[float] = []  # best total gain for that state, increasing
    nodes: List[object] = []
    for ci in order_c:
        t = clicks[ci]
        lo = bisect.bisect_left(events, t - tolerance_sec)
        hi = bisect.bisect_right(events, t + tolerance_sec)
        new_states = []
        for pos in range(lo, hi):
            gain = gap_value - abs(events[pos] - t)
            k = bisect.bisect_left(keys, pos) - 1
            base = gains[k] if k >= 0 else 0.0
            parent = nodes[k] if k >= 0 else None
            new_states.append((pos, base + gain, (ci, pos, parent)))
        for pos, gain, node in new_states:
            k = bisect.bisect_right(keys, pos) - 1
            if k >= 0 and gains[k] >= gain:
                continue
            idx = bisect.bisect_left(keys, pos)
            end = idx
            while end < len(keys) and gains[end] <= gain:
                end += 1
            keys[idx:end] = [pos]
            gains[idx:end] = [gain]
            nodes[idx:end] = [node]

    out: List[Optional[int]] = [None] * n
    node = nodes[-1] if nodes else None
    while node is not None:
        ci, pos, parent = node
        out[ci] = ev_sorted[pos]
        node = parent
    return out
