# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Ideaforge (BFLog) geotagging algorithm for the Custom drone flow.

Custom flights used a generic matcher (click order / time offset); the Ideaforge
Q6 window pairs photos, click-log rows and GNSS camera events much more exactly.
This module gives Custom the same algorithm, so both flows tag the same way:

    photo  <-> click   in order when counts and rhythm agree; otherwise offset
                       search + monotone alignment (gnss.q6._pair_images_clicks)
    click  <-> event   logged UTC second, then the flight controller's SysTick
                       (millisecond) re-pairing (gnss.q6._pair_clicks_events)
    missing event      time predicted from the SysTick / camera clock, position
                       taken from the continuous PPK trajectory
    ground test shots  leading clicks logged with ClickRate 0: not tagged

It only *pairs* and returns the same result dict the generic matcher returns, so
everything after it (verification, exclusions, apply, the UI) is unchanged.
Nothing is hard-coded to a dataset. If the inputs are not usable (no BFLog click
columns, no camera events) it raises ValueError and the caller keeps using the
generic matcher.
"""

from __future__ import annotations

import os
from datetime import datetime, timedelta
from typing import Dict, List, Optional, Sequence

GPS_EPOCH = datetime(1980, 1, 6)


def match_geotags_ideaforge(images: Sequence, clicks_csv: str, event_track: Sequence,
                            trajectory_files: Sequence[str] = ()) -> Dict:
    from geotag.time_systems import gps_minus_utc_seconds
    from gnss import q6

    if not event_track:
        raise ValueError("no camera events")
    meta, clicks = q6.parse_clicks(clicks_csv)  # ValueError when it is not a BFLog click file
    if not clicks:
        raise ValueError("no click rows")

    events = sorted(event_track, key=lambda p: p.time_utc)
    try:
        day = datetime.strptime(meta.get("GPSDate", ""), "%d%m%y")
    except ValueError:
        day = events[0].time_utc.replace(hour=0, minute=0, second=0, microsecond=0)
    leap = gps_minus_utc_seconds(day)
    day_gpst = q6._gpst_from_datetime(day)
    for c in clicks:
        c["utc_full"] = day_gpst + c["utc_sod"]
    marks_utc = [q6._gpst_from_datetime(p.time_utc) for p in events]  # the track's times are UTC
    marks = [t + leap for t in marks_utc]                              # GPST, as gnss.q6 keeps them

    imgs = [{"path": im.path, "camera_time": q6._camera_time(im.path), "size": im.file_size or 0} for im in images]
    img_click, how = q6._pair_images_clicks(imgs, clicks)
    click_event = q6._pair_clicks_events(clicks, marks_utc)

    ground = set()
    for k, c in enumerate(clicks):
        if c["clickrate"] != 0:
            break
        ground.add(k)

    keys: List[float] = []
    rows: List[Dict] = []
    for path in trajectory_files:
        try:
            _, k2, r2 = q6._read_pos(path)
        except Exception:  # noqa: BLE001 -- a bad trajectory only removes the interpolation fallback
            continue
        if k2:
            keys, rows = k2, r2
            break

    plan: List[Dict] = []
    for i in range(len(imgs)):
        ci = img_click[i]
        p = {"i": i, "click": ci, "event": None, "reason": None}
        if ci is None:
            p["reason"] = "no_click"
        elif ci in ground:
            p["reason"] = "ground"
        elif click_event[ci] is None:
            p["reason"] = "no_event"
        else:
            p["event"] = marks[click_event[ci]]
        plan.append(p)

    ctx = {"clicks": clicks, "marks": marks, "plan": plan, "click_event": click_event, "leap": leap, "images": imgs}
    when = lambda t_gps: (GPS_EPOCH + timedelta(seconds=t_gps - leap)).isoformat(sep=" ")  # noqa: E731

    matched: List[Dict] = []
    unmatched: List[Dict] = []
    sources: Dict[str, int] = {}
    for p in plan:
        im = images[p["i"]]
        ci = p["click"]
        base = {"path": im.path, "name": im.name,
                "image_time": im.datetime_utc.isoformat(sep=" ") if im.datetime_utc else ""}
        lat = lon = alt = None
        source = "camera_event"
        t_gps = p["event"]
        if p["reason"] is None:
            ev = events[click_event[ci]]
            lat, lon, alt = ev.lat, ev.lon, ev.alt
        elif p["reason"] in ("no_event", "no_click") and keys:
            est = q6._estimate_event(ctx, p)
            if est:
                t_gps = est[0]
                pos = q6._interpolate(keys, rows, t_gps)
                if pos:
                    lat, lon, alt = pos["lat"], pos["lon"], pos["h"]
                    source = "estimated (%s)" % est[2]
        if lat is None:
            reason = {"ground": "ground_test_shot"}.get(p["reason"], p["reason"] or "no_position")
            unmatched.append({**base, "reason": reason, "image_time": base["image_time"] or None, "nearest_delta_sec": None})
            continue
        yaw, pitch, roll = q6._attitude(ctx, p)
        matched.append({
            **base,
            "click_index": ci if ci is not None else -1,
            "click_time": when(t_gps),
            "delta_sec": round(abs(t_gps - leap - clicks[ci]["utc_full"] - 0.5), 3) if ci is not None else 0.0,
            "lat": lat, "lon": lon, "alt": alt,
            "yaw": round(yaw, 3), "pitch": round(pitch, 3), "roll": round(roll, 3),
            "position_source": source,
        })
        sources[source] = sources.get(source, 0) + 1

    used_clicks = {p["click"] for p in plan if p["click"] is not None}
    used_events = {e for e in click_event if e is not None}
    orphans: List[Dict] = []
    for k, c in enumerate(clicks):
        if k in used_clicks or k in ground:
            continue
        e = click_event[k]
        ev = events[e] if e is not None else None
        orphans.append({
            "click_index": k, "image_number": c["number"], "click_time": when(c["utc_full"] + leap),
            "gps_time_raw": c["gpstime"], "has_gps": ev is not None,
            "lat": ev.lat if ev else None, "lon": ev.lon if ev else None, "alt": ev.alt if ev else None,
            "reason": "gps_without_image" if ev else "no_camera_event_for_click",
        })

    n_ground = sum(1 for p in plan if p["reason"] == "ground")
    counts = {r: sum(1 for p in plan if p["reason"] == r) for r in ("no_click", "no_event", "ground")}
    extra_events = len(events) - len(used_events)
    warnings: List[str] = []
    if counts["no_event"] or counts["no_click"] or extra_events or orphans:
        warnings.append(
            "Photos, clicks and camera events do not all match: %d photo(s) without a click, %d without a camera "
            "event, %d camera event(s) without a click, %d click(s) without a photo. Missing positions were "
            "estimated from the flight-controller clock / camera clock and the PPK trajectory where possible."
            % (counts["no_click"], counts["no_event"], extra_events, len(orphans))
        )
    alignment = {
        "algorithm": "ideaforge", "event_track": True, "event_pairing": True, "photo_click_pairing": how,
        "click_shift_applied_sec": 0.0, "gps_minus_utc_sec": leap,
        "position_sources": sources, "ground_test_shots": n_ground,
        "photos_without_click": counts["no_click"], "photos_without_event": counts["no_event"],
        "extra_events": extra_events, "clicks_without_photo": len(orphans),
        "clicks_without_event": sum(1 for o in orphans if not o["has_gps"]), "warnings": warnings,
    }
    return {
        "matched": matched,
        "unmatched_images": unmatched,
        "orphan_clicks": orphans,
        "stats": {
            "images": len(images), "clicks": len(clicks), "track_points": len(events), "matched": len(matched),
            "unmatched_images": len(unmatched), "orphan_clicks": len(orphans),
        },
        "match_mode": "ideaforge",
        "time_alignment": alignment,
    }
