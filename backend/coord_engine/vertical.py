# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Vertical side: are the photo altitudes ellipsoidal (h) or orthometric (H, MSL)?

h = H + N (N = geoid undulation, tens of metres, from the shipped geoid grid).
The EXIF does not say which one it holds, so this is judged from evidence and
always returned with a confidence and the reasons -- never silently applied.

Checks, strongest first:
  record    the project already knows (PPK trajectory header, Parallax3D geotag,
            an earlier GCP run): opendm.photo_heights.detect_source
  takeoff   photos that carry a height above take-off (DJI XMP RelativeAltitude):
            AbsoluteAltitude - RelativeAltitude is the take-off altitude, which
            must equal the ground height there (orthometric) or ground + N
            (ellipsoidal). Needs a reference DEM.
  agl       any photos + a reference DEM: a hypothesis that puts many photos
            below the ground is wrong.
  hint      camera/vendor metadata (DJI RTK flag etc.): weak, never above 'low'.
A check that cannot separate the two answers says so ('inconclusive').
"""

from __future__ import annotations

import statistics
from typing import Any, Dict, List, Optional, Sequence


def _pct(values: Sequence[float], q: float) -> float:
    s = sorted(values)
    k = (len(s) - 1) * q
    lo = int(k)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def takeoff_check(samples: List[Dict[str, Any]], ground: List[Optional[float]], n: float) -> Optional[Dict[str, Any]]:
    """samples: per photo {'alt','rel'}; ground: reference height per photo (orthometric)."""
    d = [(s["alt"] - s["rel"]) - g for s, g in zip(samples, ground)
         if g is not None and s.get("alt") is not None and s.get("rel") is not None]
    if len(d) < 3:
        return None
    relief_g = [g for g in ground if g is not None]
    relief = _pct(relief_g, 0.9) - _pct(relief_g, 0.1)
    tol = 10.0 + relief
    dm = statistics.median(d)
    score_o, score_e = abs(dm), abs(dm - n)
    res: Dict[str, Any] = {"check": "takeoff", "take_off_minus_ground_m": round(dm, 1),
                           "tolerance_m": round(tol, 1), "undulation_m": round(n, 1)}
    if abs(n) < 2.0 * tol:
        res.update(verdict=None, detail="Geoid undulation here (%.1f m) is too small against terrain relief / "
                                        "DEM error (+/-%.0f m) to tell the two systems apart." % (n, tol))
        return res
    margin = abs(score_o - score_e)
    best = "orthometric" if score_o < score_e else "ellipsoidal"
    best_score = min(score_o, score_e)
    if best_score <= tol and margin >= 0.5 * abs(n):
        conf = "high"
    elif best_score <= 1.5 * tol and margin >= 0.3 * abs(n):
        conf = "medium"
    else:
        res.update(verdict=None, detail="Take-off altitude minus ground is %.1f m: matches neither 0 nor the "
                                        "undulation (%.1f m)." % (dm, n))
        return res
    res.update(verdict=best, confidence=conf,
               detail="Take-off altitude is %.1f m from the DEM ground; %s heights would give %.1f m, %s %.1f m."
                      % (dm, "orthometric", score_o, "ellipsoidal", score_e))
    return res


def agl_check(samples: List[Dict[str, Any]], ground: List[Optional[float]], n: float) -> Optional[Dict[str, Any]]:
    h = [s["alt"] - g for s, g in zip(samples, ground) if g is not None and s.get("alt") is not None]
    if len(h) < 3:
        return None
    agl = {"orthometric": h, "ellipsoidal": [v - n for v in h]}
    p10 = {k: _pct(v, 0.1) for k, v in agl.items()}
    med = {k: statistics.median(v) for k, v in agl.items()}
    below = [k for k, v in p10.items() if v < -5.0]
    res: Dict[str, Any] = {"check": "agl", "median_height_above_ground_m": {k: round(v, 1) for k, v in med.items()}}
    if len(below) == 1:
        keep = "ellipsoidal" if below[0] == "orthometric" else "orthometric"
        res.update(verdict=keep, confidence="medium",
                   detail="Read as %s the photos would sit up to %.0f m below the ground; as %s they fly %.0f m above it."
                          % (below[0], -p10[below[0]], keep, med[keep]))
    else:
        res.update(verdict=None, detail="Both readings put the photos above the ground (%.0f m or %.0f m), so the "
                                        "ground check cannot decide." % (med["orthometric"], med["ellipsoidal"]))
    return res
