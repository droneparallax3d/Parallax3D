# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Camera start values from Parallax3D's own camera database (native_engine/camera_db.json).

The database holds lens calibrations solved by this engine on earlier projects / public
datasets (built in Demo_3D/camera_db). Keys are "make|model|WIDTHxHEIGHT" of the original
photo; focal is normalised by the long side, k1 k2 p1 p2 are OPENCV distortion values
(normalised image coordinates, so they do not depend on the working image size).

Only the START values of bundle adjustment change. Demo_3D measured on Village (100 photos):
EXIF 35 mm start -> report camera change 4.14 %, database start -> 0.05-0.37 %, with an
identical final solution (same tie points, focal and reprojection error).
Entries marked NOT USABLE are ignored; an unknown camera keeps the EXIF start value.

23 Nov 2026: database v2 (Demo_3D/camera_db/camera_db_v2.json, 31 datasets, 22 normal-lens cameras).
Used by every preset now. sfm.json keeps the start values actually used ('camera_start'), and the report
measures camera change from them. Fisheye entries ('|fisheye' keys) are used for cameras solved with the fisheye model (OPENCV_FISHEYE).
Leave-one-out proof (start from OTHER datasets of the same camera): Aukerman 38.3 % -> 0.45 %,
Sand Key 5.7 -> 1.1 %, Sheffield Cross 6.9 -> 1.1 %, Zoo 39.7 -> 3.1 %; same final solution.
"""
import json
import os
import statistics
import tempfile
import time

_DB = None
_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'camera_db.json')


def local_path():
    """The camera database of THIS PC (Level 1 learning): lens calibrations solved by this user's own runs.
    Nothing in it is ever sent anywhere. PARALLAX3D_LOCAL_CAMERA_DB overrides the place (tests)."""
    p = os.environ.get('PARALLAX3D_LOCAL_CAMERA_DB')
    if p:
        return p
    if os.name == 'nt':
        return os.path.join(os.environ.get('PROGRAMDATA', r'C:\ProgramData'), 'Parallax3D', 'camera_db_local.json')
    return os.path.join(os.path.expanduser('~'), '.parallax3d', 'camera_db_local.json')


def _read_local():
    try:
        with open(local_path(), 'r', encoding='utf-8') as fh:
            d = json.load(fh)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def _norm(s):
    return ' '.join(str(s or '').replace('\x00', '').split()).lower()


def _load():
    global _DB
    if _DB is None:
        _DB = {}
        try:
            with open(_PATH, 'r', encoding='utf-8') as fh:
                raw = json.load(fh) or {}
        except (OSError, ValueError):
            raw = {}
        local = _read_local()
        for key, e in local.items():
            # this PC's own calibration replaces a bundled one when there is none, when the bundled one is only
            # a single-dataset (LOW) value, or when this PC solved the camera on 2 or more datasets
            b = raw.get(key)
            if not isinstance(e, dict) or e.get('focal') is None:
                continue
            if b is None or str(b.get('confidence', '')).upper().startswith(('LOW', 'NOT')) or len(e.get('usable') or []) >= 2:
                raw[key] = e
        for key, e in raw.items():
            if not isinstance(e, dict) or e.get('focal') is None:
                continue
            if str(e.get('confidence', '')).upper().startswith('NOT'):
                continue
            parts = key.split('|')
            fish = len(parts) == 4 and parts[3].lower() == 'fisheye'
            if len(parts) not in (3, 4) or (len(parts) == 4 and not fish) or 'x' not in parts[2]:
                continue
            try:
                w, h = [int(v) for v in parts[2].lower().split('x')]
            except ValueError:
                continue
            _DB[(_norm(parts[0]), _norm(parts[1]), max(w, h), min(w, h), fish)] = e
    return _DB


# A lens whose 35 mm equivalent focal is below this is solved with the fisheye model (GoPro-class
# action cameras, f35 about 15 mm). Ordinary wide drone lenses (DJI Phantom f35 20 mm) stay normal.
FISHEYE_F35_MM = 18.0


def lookup(make, model, width, height, fisheye=False):
    """Database entry for this camera body + photo size (+ lens model), or None."""
    if not width or not height:
        return None
    return _load().get((_norm(make), _norm(model), max(int(width), int(height)), min(int(width), int(height)),
                        bool(fisheye)))


def lens_model(exif_info, make, model, width, height, option=None):
    """'fisheye' or 'normal' for one camera. Processing option 'lens_model' ('fisheye' / 'normal') wins;
    otherwise the database (a fisheye calibration of this camera), otherwise the EXIF 35 mm focal."""
    opt = str(option or '').lower()
    if opt in ('fisheye', 'normal'):
        return opt
    if lookup(make, model, width, height, fisheye=True) is not None and lookup(make, model, width, height) is None:
        return 'fisheye'
    try:
        f35 = float((exif_info or {}).get('f35') or 0)
    except (TypeError, ValueError):
        f35 = 0.0
    return 'fisheye' if 0 < f35 < FISHEYE_F35_MM else 'normal'


def start_params(entry, w, h):
    """camera_params string (fx, fy, cx, cy, then the 4 lens values) for a working image w x h.
    OPENCV: k1 k2 p1 p2. Fisheye entries keep their k1 k2 k3 k4 in the k1 k2 p1 p2 fields."""
    f = float(entry['focal']) * max(w, h)
    k = [float(entry.get(n) or 0.0) for n in ('k1', 'k2', 'p1', 'p2')]
    return f, '%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f' % (f, f, w / 2.0, h / 2.0, k[0], k[1], k[2], k[3])


# ---------------------------------------------------------------------------
# Level 1 learning: keep this run's lens calibration on this PC for the next run
# ---------------------------------------------------------------------------
MIN_REGISTERED_PCT = 95.0     # photos calibrated
MAX_REPROJECTION_PX = 1.0     # reprojection error (full-resolution equivalent)
MIN_CAMERA_PHOTOS = 20        # photos of this camera in the run
KEEP_DATASETS = 10            # newest datasets kept per camera


def _write_local(db):
    p = local_path()
    os.makedirs(os.path.dirname(p), exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix='camdb_', suffix='.tmp', dir=os.path.dirname(p))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as fh:
            json.dump(db, fh, indent=1, ensure_ascii=False)
        os.replace(tmp, p)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


def learn(result, dataset, log=None):
    """Save the lens calibration of every camera of a finished SfM run to this PC's local database,
    but only when the run was good (>= 95 % of the photos calibrated, small reprojection error) and
    the camera is known (make + model). The next run of the same camera starts from it.
    Never raises into the run. Returns the list of keys saved. PARALLAX3D_LEARN_CAMERA=0 turns it off."""
    out = []
    if str(os.environ.get('PARALLAX3D_LEARN_CAMERA', '1')).strip() == '0':
        return out
    names = result.get('names') or []
    cams = result.get('cams') or {}
    miss = result.get('missing') or []
    total = len(cams) + len(miss)
    if not cams or not total:
        return out
    pct = len(cams) / float(total) * 100.0
    reproj = result.get('reprojection_px')
    if pct < MIN_REGISTERED_PCT or reproj is None or not (0 < float(reproj) <= MAX_REPROJECTION_PX):
        if log:
            log('Camera database (this PC): run not saved (calibrated %.0f %%, reprojection %s px)' % (pct, reproj))
        return out
    exif = result.get('exif') or {}
    full = result.get('full_size') or {}
    groups = {}
    for n, c in cams.items():
        ex = exif.get(n) or {}
        make, model = str(ex.get('make') or '').strip(), str(ex.get('model') or '').strip()
        if not make or not model or n not in full:
            continue
        fish = str(c.get('model') or '') == 'fisheye'
        key = '%s|%s|%dx%d' % (make, model, full[n][0], full[n][1]) + ('|fisheye' if fish else '')
        groups.setdefault(key, []).append((n, c, fish))
    if not groups:
        return out
    db = _read_local()
    for key, items in groups.items():
        if len(items) < MIN_CAMERA_PHOTOS:
            continue
        n, c, fish = items[0]
        import numpy as np
        w, h = int(c['w']), int(c['h'])
        m = float(max(w, h))
        K = np.asarray(c['K'], float)
        d = [float(v) for v in np.asarray(c['dist'], float).ravel()] + [0.0] * 5
        focal = 0.5 * (K[0, 0] + K[1, 1]) / m
        k1, k2 = d[0], d[1]
        p1, p2 = (d[2], d[3])        # fisheye: k3 k4 sit in the p1 p2 fields, like the bundled entries
        if not (0.3 < focal < 3.0) or abs(k1) > 1.0 or abs(k2) > 1.5:
            continue
        rec = dict(dataset=str(dataset), round='local run', how='%d photos' % len(items), focal=round(focal, 5),
                   k1=round(k1, 5), k2=round(k2, 5), p1=round(p1, 6), p2=round(p2, 6),
                   reproj=round(float(reproj), 4), registered_pct=round(pct, 1), usable=True,
                   saved=time.strftime('%Y-%m-%d'))
        e = db.get(key) or {}
        per = [r for r in (e.get('per_dataset') or []) if r.get('dataset') != rec['dataset']] + [rec]
        per = per[-KEEP_DATASETS:]
        med = lambda name: statistics.median(r[name] for r in per)       # noqa: E731
        foc = med('focal')
        spread = (max(r['focal'] for r in per) - min(r['focal'] for r in per)) / foc * 100.0 if len(per) > 1 else 0.0
        db[key] = dict(camera=key, datasets=[r['dataset'] for r in per], usable=[r['dataset'] for r in per],
                       spec_focal=None, per_dataset=per, focal=round(foc, 5), k1=round(med('k1'), 5),
                       k2=round(med('k2'), 5), p1=round(med('p1'), 6), p2=round(med('p2'), 6),
                       focal_spread_pct=round(spread, 2),
                       confidence='LOCAL (%s)' % ('single dataset' if len(per) == 1 else '%d datasets' % len(per)),
                       source='local')
        out.append(key)
    if out:
        _write_local(db)
        global _DB
        _DB = None
        if log:
            log('Camera database (this PC): saved the lens calibration of %s for the next run (%s)'
                % (', '.join(out), local_path()))
    return out
