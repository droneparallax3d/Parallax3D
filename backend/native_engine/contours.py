# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Contour lines from my DTM (GeoJSON in the map CRS)."""
import json
import os

import numpy as np
import cv2

from .common import log, write_json, safe_replace


def nice_interval(zrange, max_levels=40):
    for iv in (0.1, 0.2, 0.25, 0.5, 1.0, 2.0, 2.5, 5.0, 10.0, 20.0, 25.0, 50.0):
        if zrange / iv <= max_levels:
            return iv
    return 100.0


def run(paths, sfm, interval=None, res_m=None, min_vertices=None):
    """interval (m), res_m (grid the lines are traced on, m) and min_vertices (shortest
    line kept) come from the Processing options; None = automatic as before."""
    from skimage import measure
    s = np.load(os.path.join(paths.work, 'surface.npz'))
    D = np.load(os.path.join(paths.work, 'dtm_surface.npy'))
    FP, x0, y1, R = s['footprint'], float(s['x0']), float(s['y1']), float(s['res'])
    f = max(1, int(round((res_m or 0.5) / R)))
    Dc = cv2.resize(D, (D.shape[1] // f, D.shape[0] // f), interpolation=cv2.INTER_AREA)
    Fc = cv2.resize(FP.astype(np.uint8), (Dc.shape[1], Dc.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
    Dc = cv2.GaussianBlur(Dc, (0, 0), 1.5)
    g = R * D.shape[1] / Dc.shape[1]
    zs = Dc[Fc]
    if zs.size == 0:
        return None
    lo, hi = np.percentile(zs, 0.5), np.percentile(zs, 99.5)
    iv = interval or nice_interval(hi - lo)
    if interval or res_m or min_vertices:
        log('Processing options: contour lines every %g m on a %.0f cm grid, at least %d vertices'
            % (iv, R * f * 100, int(min_vertices) if min_vertices else 4))
        if (hi - lo) / iv > 2000:
            raise RuntimeError('contour interval %g m gives over 2000 levels over %.1f m of height; choose a larger interval'
                               % (iv, hi - lo))
    levels = np.arange(np.ceil(lo / iv) * iv, hi, iv)
    feats = []
    for lev in levels:
        for line in measure.find_contours(Dc, lev, mask=Fc):
            if len(line) < (int(min_vertices) if min_vertices else 4):
                continue
            xs = x0 + (line[:, 1] + 0.5) * g
            ys = y1 - (line[:, 0] + 0.5) * g
            coords = np.column_stack([xs, ys])[::2] if len(line) > 50 else np.column_stack([xs, ys])
            feats.append(dict(type='Feature', properties=dict(elevation=round(float(lev), 3)),
                              geometry=dict(type='LineString', coordinates=np.round(coords, 3).tolist())))
    epsg = sfm.get('work_epsg')
    gj = dict(type='FeatureCollection', features=feats)
    if epsg:
        gj['crs'] = dict(type='name', properties=dict(name='urn:ogc:def:crs:EPSG::%d' % epsg))
    out = paths.pw('odm_contours.geojson')
    with open(out + '.tmp', 'w', encoding='utf-8') as fh:
        json.dump(gj, fh)
    safe_replace(out + '.tmp', out)
    write_json(paths.pw('odm_contours.json'),
               dict(engine='parallax3d-native', source='dtm', interval_m=iv, levels=len(levels), lines=len(feats), epsg=epsg))
    log('Contours: %d lines every %.2f m -> %s' % (len(feats), iv, out))
    return out
