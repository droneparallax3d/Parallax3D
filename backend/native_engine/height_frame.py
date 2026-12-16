# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Coordinate engine inside the native run: photo heights into the project's height system.

Called by sfm.run right after the photo positions are known and before they are
projected / solved. Same contract as the ODM-style path (stages/dataset.py ->
opendm/photo_heights.apply_to_photos): the photo altitudes are brought into the
project's height system ("Photo GPS Heights" card, default ellipsoidal) with the
geoid grid, *in memory*; photos and EXIF are never touched.

What is new is only how the photos' own system is found. It was known only for
Parallax3D PPK geotags or an explicit record; now coord_engine looks at the
photos and, when it is sure (high confidence), records it
(parallax3d_preview/photo_heights.json). Anything less sure is logged and the
altitudes stay as recorded -- never a guess. An existing record or PPK header
always wins.

Any failure here logs a warning and leaves the positions as they were.
"""

from __future__ import annotations

import json
import os
from opendm import layout_paths as _lp
from types import SimpleNamespace

from . import geo

CRS_NAMES = {}


def _adapter(log, warn):
    return SimpleNamespace(ODM_INFO=log, ODM_WARNING=warn)


def _save(root, data):
    d = _lp.find(root, 'parallax3d_preview')
    os.makedirs(d, exist_ok=True)
    tmp = os.path.join(d, 'coord_engine.json.tmp')
    with open(tmp, 'w', encoding='utf-8') as fh:
        json.dump(data, fh, indent=1)
    os.replace(tmp, os.path.join(d, 'coord_engine.json'))


def apply(root, images_dir, names, pos_src, src_crs, no_alt, log, warn):
    """pos_src {name: (x, y, z)} in src_crs -> same dict with z in the project's
    height system. `no_alt` = names whose z is only a placeholder (no altitude)."""
    try:
        return _apply(root, images_dir, names, pos_src, src_crs, no_alt, log, warn)
    except Exception as exc:  # noqa: BLE001 - never stop a run for this
        warn('Coordinate engine skipped (%s); photo heights used as recorded' % exc)
        return pos_src


def _apply(root, images_dir, names, pos_src, src_crs, no_alt, log, warn):
    from coord_engine import analyse
    from geotag.coordinate_info import _evidence
    from opendm import photo_heights

    to_ll = geo.to_crs(src_crs, 4326)
    infos, objs = [], {}
    for n in names:
        if n not in pos_src:
            continue
        x, y, z = pos_src[n]
        lon, lat = to_ll.transform(x, y)[:2]
        has_alt = n not in no_alt
        path = os.path.join(images_dir, n)
        if has_alt:
            infos.append(SimpleNamespace(path=path, lon=float(lon), lat=float(lat), alt=float(z)))
        objs[n] = SimpleNamespace(filename=n, latitude=float(lat), longitude=float(lon),
                                  altitude=float(z) if has_alt else None)
    if not infos:
        return pos_src

    try:
        ev = _evidence([i.path for i in infos[:5]])
    except Exception:  # noqa: BLE001
        ev = {}
    res = analyse(root, infos, ev, allow_online_dem=False)
    if res.get('ok'):
        h, v = res['horizontal'], res['vertical']
        a = h['auto_utm']
        log('Coordinate engine: automatic map zone WGS 84 / UTM %d%s (EPSG:%d)' % (a['zone'], a['hemisphere'], a['epsg']))
        if h.get('zone_split'):
            log('Coordinate engine: ' + h['zone_split']['note'])
        loc = [c for c in h.get('local_candidates', [])[:2]]
        if loc:
            log('Coordinate engine: local grids for this area (not used by the processing): %s'
                % ', '.join('%s (EPSG:%d)' % (c['name'], c['epsg']) for c in loc))
        known = photo_heights.detect_source(root)
        if known.get('known'):
            log('Coordinate engine: photo height system %s (%s)' % (known['system'], known.get('source')))
        elif v.get('verdict') and v.get('confidence') == 'high':
            model = v.get('geoid_model')
            photo_heights.write_source(root, v['verdict'], model,
                                       'coordinate engine: ' + (v['reasons'][0] if v.get('reasons') else 'high confidence'))
            log('Coordinate engine: photo heights are %s%s (high confidence) -- recorded'
                % (v['verdict'], (' (%s)' % model) if model else ''))
        elif v.get('verdict'):
            warn('Coordinate engine: photo heights look %s (%s confidence) but this is not certain, so they are used as '
                 'recorded. Set the system on the Images screen (Photo GPS Heights) to convert them. %s'
                 % (v['verdict'], v.get('confidence'), v['reasons'][0] if v.get('reasons') else ''))
        else:
            log('Coordinate engine: photo height system could not be decided; heights used as recorded. '
                + ' '.join(v.get('reasons') or []))
        try:
            _save(root, {'horizontal': {k: h.get(k) for k in ('auto_utm', 'zone_split', 'local_candidates')},
                         'vertical': {k: v.get(k) for k in ('verdict', 'confidence', 'geoid_model', 'undulation_m',
                                                           'checks', 'reasons', 'dem')}})
        except (OSError, KeyError, TypeError, ValueError):
            pass

    # Same conversion the ODM-style path makes (reads the record just written).
    photo_heights.apply_to_photos(root, list(objs.values()), _adapter(log, warn))
    out = dict(pos_src)
    for n, p in objs.items():
        if p.altitude is not None:
            x, y, _ = pos_src[n]
            out[n] = (x, y, p.altitude)
    return out
