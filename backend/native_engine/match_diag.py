# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Stage 2 (features and matching) diagnostics for the native engine.

Read-only. It reads COLMAP's database.db (keypoints and verified two-view geometries)
and the solved sparse model, and writes per-photo and summary numbers so one run can be
compared with another run, or with a reference report kept outside the software.
It never changes the reconstruction. Callers wrap it in try/except so a diagnostics
problem can never stop processing.

Files written to the folder given as out_dir:
  stage2_matching_summary.json   totals and per-photo distributions
  stage2_matching_images.csv     one row per photo
"""
import csv
import os
import sqlite3
from collections import Counter, defaultdict

import numpy as np

from .common import write_json

# the rule sfm.run already uses to call a matched pair "Success"
MIN_VERIFIED = 15
_PAIR_SHIFT = 2147483647

IMAGE_COLUMNS = [
    'image', 'keypoints', 'candidate_pairs', 'verified_pairs', 'matched_keypoints',
    'matched_keypoint_ratio', 'inlier_matches_total', 'registered', 'tie_point_observations',
]


def _pair_ids(pid):
    i2 = pid % _PAIR_SHIFT
    return (pid - i2) // _PAIR_SHIFT, i2


def _stats(values):
    v = [float(x) for x in values if x is not None]
    if not v:
        return dict(min=None, median=None, mean=None, max=None)
    a = np.asarray(v, float)
    return dict(min=float(a.min()), median=float(np.median(a)), mean=round(float(a.mean()), 3),
                max=float(a.max()))


def _components(nodes, edges):
    """Sizes of the connected groups of photos (largest first)."""
    parent = {n: n for n in nodes}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b in edges:
        if a in parent and b in parent:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb
    return sorted(Counter(find(n) for n in nodes).values(), reverse=True)


def _order_gaps(pairs, order):
    """How far apart the two photos of each pair are in file-name order
    (1 = neighbours on the same flight line; large gaps = other strips or loops)."""
    pos = {n: i for i, n in enumerate(order)}
    gaps = Counter()
    for a, b in pairs:
        if a in pos and b in pos:
            g = abs(pos[a] - pos[b])
            gaps[str(g) if g <= 10 else '>10'] += 1
    keys = [str(i) for i in range(1, 11)] + ['>10']
    return {k: gaps[k] for k in keys if gaps.get(k)}


def _model_numbers(model_dir):
    """tie points, observations, track lengths and observations per photo of the solved model."""
    out = dict(registered=set(), obs=Counter(), tracks=[], errors=[], error=None)
    if not model_dir or not os.path.isdir(model_dir):
        out['error'] = 'no solved model folder'
        return out
    try:
        import pycolmap
        rec = pycolmap.Reconstruction(model_dir)
        id2name = {iid: im.name for iid, im in rec.images.items()}
        out['registered'] = set(id2name.values())
        for p in rec.points3D.values():
            out['tracks'].append(int(p.track.length()))
            out['errors'].append(float(p.error))
            for el in p.track.elements:
                out['obs'][id2name.get(el.image_id)] += 1
    except Exception as exc:  # noqa: BLE001
        out['error'] = str(exc)
    return out


def export(db_path, names, pairs, out_dir, model_dir=None, full_size=None, sfm_size=None,
           reprojection_px=None, seconds=None):
    names = list(names)
    pairs = [tuple(p) for p in pairs]

    # ---- keypoints + verified pairs from COLMAP's database ----
    con = sqlite3.connect(db_path)
    try:
        idn = dict(con.execute('select image_id, name from images').fetchall())
        kp = {idn.get(i, i): int(r or 0) for i, r in con.execute('select image_id, rows from keypoints')}
        verified, ver, inl = [], Counter(), Counter()
        matched = defaultdict(set)
        for pid, nr, blob in con.execute('select pair_id, rows, data from two_view_geometries'):
            i1, i2 = _pair_ids(int(pid))
            a, b = idn.get(i1), idn.get(i2)
            nr = int(nr or 0)
            if a is None or b is None or nr < MIN_VERIFIED:
                continue
            verified.append((a, b))
            ver[a] += 1
            ver[b] += 1
            inl[a] += nr
            inl[b] += nr
            if blob:
                m = np.frombuffer(blob, np.uint32).reshape(-1, 2)
                matched[a].update(m[:, 0].tolist())
                matched[b].update(m[:, 1].tolist())
    finally:
        con.close()

    cand = Counter()
    for a, b in pairs:
        cand[a] += 1
        cand[b] += 1

    model = _model_numbers(model_dir)
    tracks = np.asarray(model['tracks'], int)
    errs = np.asarray(model['errors'], float)
    reproj3 = None
    if len(errs) == len(tracks) and (tracks >= 3).any():
        # observation-weighted, like COLMAP's own mean reprojection error, over 3+ photo points only
        m = tracks >= 3
        reproj3 = float((errs[m] * tracks[m]).sum() / tracks[m].sum())

    rows = []
    for n in names:
        k = kp.get(n, 0)
        mk = len(matched.get(n, ()))
        rows.append(dict(image=n, keypoints=k, candidate_pairs=cand.get(n, 0), verified_pairs=ver.get(n, 0),
                         matched_keypoints=mk, matched_keypoint_ratio=round(mk / k, 4) if k else 0.0,
                         inlier_matches_total=inl.get(n, 0), registered=n in model['registered'],
                         tie_point_observations=model['obs'].get(n, 0)))

    # working-size -> full-resolution factor, so pixel errors compare with full-resolution reports
    factor = None
    if full_size and sfm_size:
        r = [max(full_size[n]) / float(max(sfm_size[n])) for n in names
             if n in full_size and n in sfm_size and max(sfm_size[n])]
        factor = float(np.median(r)) if r else None
    reproj = float(reprojection_px) if reprojection_px is not None and np.isfinite(reprojection_px) else None

    sizes = _components(names, verified)
    summary = dict(
        images=len(names),
        working_long_side_px=_stats([max(sfm_size[n]) for n in names if sfm_size and n in sfm_size]),
        keypoints_per_image=_stats([r['keypoints'] for r in rows]),
        matched_keypoints_per_image=_stats([r['matched_keypoints'] for r in rows]),
        matched_keypoint_ratio=_stats([r['matched_keypoint_ratio'] for r in rows]),
        candidate_pairs=len(pairs),
        verified_pairs=len(verified),
        verified_pair_rate_percent=round(100.0 * len(verified) / len(pairs), 2) if pairs else None,
        candidate_pairs_per_image=_stats([r['candidate_pairs'] for r in rows]),
        verified_pairs_per_image=_stats([r['verified_pairs'] for r in rows]),
        candidate_pair_filename_gap=_order_gaps(pairs, names),
        verified_pair_filename_gap=_order_gaps(verified, names),
        verified_graph_components=sizes,
        photos_without_verified_pair=[r['image'] for r in rows if r['verified_pairs'] == 0],
        registered_images=len(model['registered']),
        unregistered_images=sorted(set(names) - model['registered']) if model['registered'] else [],
        tie_points=int(len(tracks)),
        observations=int(tracks.sum()) if len(tracks) else 0,
        track_length=_stats(tracks.tolist()) if len(tracks) else _stats([]),
        two_view_track_share=round(float((tracks == 2).mean()), 4) if len(tracks) else None,
        observations_per_image=_stats([r['tie_point_observations'] for r in rows if r['registered']]),
        reprojection_px_working=reproj,
        working_to_full_factor=factor,
        reprojection_px_full_res_equivalent=(round(reproj * factor, 4) if reproj is not None and factor else None),
        tie_points_3plus=int((tracks >= 3).sum()) if len(tracks) else 0,
        tie_points_two_view=int((tracks == 2).sum()) if len(tracks) else 0,
        reprojection_px_3plus_working=(round(reproj3, 4) if reproj3 is not None else None),
        reprojection_px_3plus_full_res_equivalent=(round(reproj3 * factor, 4) if reproj3 is not None and factor else None),
        sfm_seconds=round(float(seconds), 1) if seconds is not None else None,
        model_read_error=model['error'],
        notes=[
            'A pair counts as verified when COLMAP geometric verification kept >= %d inlier matches '
            '(the same rule as the "Success" log lines).' % MIN_VERIFIED,
            'matched_keypoints = distinct keypoints of a photo that are inliers in at least one verified pair.',
            'filename gap = distance of the two photos in file-name order (1 = next photo).',
            'reprojection_px_full_res_equivalent = working-size error x (photo long side / working long side).',
            'Two-photo tie points fit their two rays easily, so they pull the all-points mean error down; '
            'reprojection_px_3plus_* compares like with like across runs.',
        ],
    )

    os.makedirs(out_dir, exist_ok=True)
    write_json(os.path.join(out_dir, 'stage2_matching_summary.json'), summary)
    with open(os.path.join(out_dir, 'stage2_matching_images.csv'), 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=IMAGE_COLUMNS)
        w.writeheader()
        w.writerows(rows)
    return summary
