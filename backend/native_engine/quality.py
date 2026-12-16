# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Self quality check of a finished run (no outside software needed).

Every check gets PASS / WARN / FAIL. Limits come from the project itself (its own GSD and the GPS
accuracy the photos report), not from fixed numbers of one dataset. Writes quality_check.json in
the report folder and logs one line per check."""
import os

import numpy as np

from .common import log, warn, write_json

ORDER = {'PASS': 0, 'WARN': 1, 'FAIL': 2}


def _grade(v, ok, bad):
    """PASS when v <= ok, WARN when v <= bad, else FAIL (smaller is better)."""
    if v is None:
        return None
    return 'PASS' if v <= ok else ('WARN' if v <= bad else 'FAIL')


def _holes(tif):
    """Share of empty pixels inside the mapped area of a raster (holes, not the outside border)."""
    try:
        import rasterio
        from rasterio.enums import Resampling
        from scipy import ndimage
        with rasterio.open(tif) as src:
            f = max(1, int(max(src.width, src.height) / 3000))      # a light read is enough for a share
            m = src.read_masks(1, out_shape=(max(1, src.height // f), max(1, src.width // f)),
                               resampling=Resampling.nearest) > 0
        if not m.any():
            return 1.0
        inside = ndimage.binary_fill_holes(m)
        return float((inside & ~m).sum()) / float(inside.sum())
    except Exception as exc:  # noqa: BLE001
        warn('quality check: %s not read (%s)' % (os.path.basename(tif), exc))
        return None


def run(paths, sfm, gsd_cm=None, dsm_tif=None, ortho_tif=None):
    gsd = (gsd_cm or 0) / 100.0 or None
    items = []

    def add(name, value, unit, grade, limit, note=''):
        if grade is None:
            return
        items.append(dict(check=name, value=None if value is None else round(float(value), 4), unit=unit,
                          result=grade, limit=limit, note=note))

    # 1. photos calibrated
    n_ok = len(sfm.get('cams') or {}); n_all = n_ok + len(sfm.get('missing') or [])
    if n_all:
        share = 100.0 * n_ok / n_all
        add('Photos calibrated', share, '%', 'PASS' if share >= 95 else ('WARN' if share >= 80 else 'FAIL'),
            'PASS >= 95 %, WARN >= 80 %', '%d of %d photos' % (n_ok, n_all))

    # 2. reprojection error
    rp = sfm.get('reprojection_px')
    add('Reprojection error', rp, 'px', _grade(rp, 0.5, 1.0), 'PASS <= 0.5 px, WARN <= 1.0 px')

    # 3. GPS fit: against the accuracy the photos claim when known, else normal drone GPS limits
    gr = sfm.get('gps_report') or {}
    h = gr.get('rms_horizontal_m')
    if h is not None:
        gp = sfm.get('gps_prior') or {}
        sig = gp.get('sigma_m')
        own = gp.get('photos_with_own_accuracy') or 0
        if sig and own:
            sxy = float(sig[0])
            add('GPS fit (horizontal RMS)', h, 'm', _grade(h, 3 * sxy, 10 * sxy),
                'PASS <= 3 x stated accuracy (%.3f m)' % sxy, 'accuracy read from the photos')
        else:
            add('GPS fit (horizontal RMS)', h, 'm', _grade(h, 5.0, 10.0), 'PASS <= 5 m, WARN <= 10 m',
                'no accuracy in the photos: normal drone GPS limits')
        if gr.get('photos'):
            out = 100.0 * len(gr.get('outliers') or []) / gr['photos']
            add('GPS outlier photos', out, '%', _grade(out, 5, 15), 'PASS <= 5 %, WARN <= 15 %')

    # 4. ground control: left-out check point error vs this project's GSD
    gs = ((sfm.get('gcp') or {}).get('summary') or {})
    if gsd:
        cxy, cz = gs.get('checkpoint_rms_xy'), gs.get('checkpoint_rms_z')
        if cxy is not None:
            add('Check points horizontal RMS', cxy, 'm', _grade(cxy, 2 * gsd, 4 * gsd),
                'PASS <= 2 x GSD (%.3f m), WARN <= 4 x GSD' % (2 * gsd), 'each GCP left out of the fit in turn')
        if cz is not None:
            add('Check points height RMS', abs(cz), 'm', _grade(abs(cz), 3 * gsd, 6 * gsd),
                'PASS <= 3 x GSD (%.3f m), WARN <= 6 x GSD' % (3 * gsd))
    if not gs:
        items.append(dict(check='Ground control', value=None, unit='', result='WARN', limit='',
                          note='no GCPs: absolute accuracy cannot be proven, only the GPS fit'))

    # 5. GSD spread across photos (very uneven = mixed heights or bad scale)
    g = sfm.get('gsd') or {}
    if g.get('min_m') and g.get('max_m') and g.get('average_m'):
        spread = 100.0 * (g['max_m'] - g['min_m']) / g['average_m']
        add('GSD spread across photos', spread, '%', _grade(spread, 40, 100), 'PASS <= 40 %, WARN <= 100 %',
            'GSD %.2f cm (%.2f - %.2f)' % (g['average_m'] * 100, g['min_m'] * 100, g['max_m'] * 100))

    # 6. holes in the DSM and orthophoto
    for name, tif in (('DSM holes', dsm_tif), ('Orthophoto holes', ortho_tif)):
        if tif and os.path.exists(tif):
            v = _holes(tif)
            add(name, None if v is None else 100 * v, '%', _grade(None if v is None else 100 * v, 2, 10),
                'PASS <= 2 %, WARN <= 10 %')

    overall = max((it['result'] for it in items), key=lambda r: ORDER[r], default='WARN')
    res = dict(overall=overall, checks=items, gsd_cm=gsd_cm,
               note='Limits follow this project (its GSD and the GPS accuracy of its photos).')
    try:
        write_json(paths.pw('odm_report', 'quality_check.json'), res)
    except Exception as exc:  # noqa: BLE001
        warn('quality_check.json not written (%s)' % exc)
    log('Quality check: %s' % overall)
    for it in items:
        v = '' if it['value'] is None else ' %.3g %s' % (it['value'], it['unit'])
        log('  [%s] %s:%s %s' % (it['result'], it['check'], v, ('(' + it['note'] + ')') if it['note'] else ''))
    return res
