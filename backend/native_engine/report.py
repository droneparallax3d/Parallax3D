# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Quality report: odm_report/stats.json (read by the Parallax3D UI) + a short PDF."""
import os
import time

import numpy as np
import cv2

from .common import log, warn, write_json, read_json


def _thumb(tif, out_png, hillshade=False, max_px=1400):
    import rasterio
    from rasterio.enums import Resampling
    with rasterio.open(tif) as src:
        s = min(1.0, max_px / float(max(src.width, src.height)))
        h, w = max(1, int(src.height * s)), max(1, int(src.width * s))
        if hillshade:
            a = src.read(1, out_shape=(h, w), resampling=Resampling.average).astype(np.float32)
            nod = src.nodata
            valid = a != nod if nod is not None else np.isfinite(a)
            px = abs(src.transform.a) / s
            gy, gx = np.gradient(np.where(valid, a, np.nanmedian(a[valid]) if valid.any() else 0), px)
            hs = np.clip(0.55 + 0.45 * (-gx * 0.7 - gy * 0.7) / np.sqrt(1 + gx ** 2 + gy ** 2), 0, 1)
            lo, hi = np.percentile(a[valid], [2, 98]) if valid.any() else (0, 1)
            col = cv2.applyColorMap(((a - lo) / max(hi - lo, 1e-3) * 255).clip(0, 255).astype(np.uint8), cv2.COLORMAP_JET)
            img = (col * hs[..., None]).astype(np.uint8); img[~valid] = 255
        else:
            a = src.read(out_shape=(src.count, h, w), resampling=Resampling.average)
            img = np.ascontiguousarray(a[:3].transpose(1, 2, 0)[..., ::-1])
            if src.count > 3:
                img[a[3] < 128] = 255
    ok, buf = cv2.imencode('.png', img); buf.tofile(out_png)
    return w, h


def run(paths, P, sfm, timings, products):
    res = np.array(list(sfm.get('gps_residuals', {}).values()) or [[0, 0, 0]], float)
    rms = np.sqrt((res ** 2).mean(0))
    stats = dict(
        engine='parallax3d-native', preset=P['name'],
        reconstruction_statistics=dict(
            reconstructed_shots_count=len(sfm['cams']), initial_shots_count=len(sfm['cams']) + len(sfm.get('missing', [])),
            reconstructed_points_count=int(products.get('sparse_points', 0)),
            reprojection_error_pixels=sfm.get('reprojection_px'), reprojection_error_normalized=None,
            has_gcp=bool(sfm.get('gcp'))),
        gps_errors=dict(rms_x=float(rms[0]), rms_y=float(rms[1]), rms_z=float(rms[2]),
                        rms_horizontal=float(np.hypot(rms[0], rms[1]))),
        gcp=sfm.get('gcp'),
        point_cloud=dict(measured=products.get('measured'), filled=products.get('filled')),
        processing_time_s=timings,
        not_aligned=sfm.get('missing', []),
    )
    write_json(paths.pw('odm_report', 'stats.json'), stats)
    try:
        from fpdf import FPDF
    except Exception:
        warn('fpdf not available: PDF report skipped')
        return stats
    pdf = FPDF(unit='mm', format='A4')
    pdf.set_auto_page_break(True, 12)
    pdf.add_page()
    pdf.set_font('Helvetica', 'B', 18)
    pdf.cell(0, 12, 'Parallax3D processing report', ln=1)
    pdf.set_font('Helvetica', '', 10)
    pdf.cell(0, 6, 'Native engine, preset %s - %s' % (P['label'], time.strftime('%Y-%m-%d %H:%M')), ln=1)
    pdf.ln(3)
    rows = [
        ('Photos aligned', '%d of %d' % (len(sfm['cams']), len(sfm['cams']) + len(sfm.get('missing', [])))),
        ('Tie points', '%d' % products.get('sparse_points', 0)),
        ('Reprojection error', '%.2f px' % (sfm.get('reprojection_px') or float('nan'))),
        ('GPS residual RMS (x, y, z)', '%.2f, %.2f, %.2f m' % tuple(rms)),
        ('GCPs', _gcp_line(sfm)),
        ('GCP check points (left out of fit)', _gcp_check_line(sfm)),
        ('GPS-only offset at the GCPs', _gcp_gps_line(sfm)),
        ('Dense points (measured + filled)', '%s + %s' % (products.get('measured'), products.get('filled'))),
        ('Orthophoto GSD', '%.1f cm' % (products.get('ortho_gsd', 0) * 100) if products.get('ortho_gsd') else '-'),
        ('Map CRS', 'EPSG:%s' % sfm.get('work_epsg')),
        ('Total processing time', '%.1f min' % (sum(timings.values()) / 60)),
    ]
    for k, v in rows:
        pdf.set_font('Helvetica', 'B', 10); pdf.cell(70, 7, k)
        pdf.set_font('Helvetica', '', 10); pdf.cell(0, 7, str(v), ln=1)
    pdf.ln(2)
    pdf.set_font('Helvetica', 'B', 10); pdf.cell(0, 7, 'Time per step', ln=1)
    pdf.set_font('Helvetica', '', 9)
    for k, v in timings.items():
        pdf.cell(70, 5, k); pdf.cell(0, 5, '%.1f min' % (v / 60), ln=1)
    for title, tif, hs in (('Orthophoto', products.get('ortho'), False), ('DSM', products.get('dsm'), True),
                           ('DTM', products.get('dtm'), True)):
        if title == 'Orthophoto' and P.get('report_ortho_preview') is False:
            continue        # Processing options: report without the orthomosaic preview
        if tif and os.path.exists(tif):
            png = paths.pw('odm_report', 'thumb_%s.png' % title.lower())
            try:
                w, h = _thumb(tif, png, hillshade=hs)
                pdf.add_page()
                pdf.set_font('Helvetica', 'B', 14); pdf.cell(0, 10, title, ln=1)
                ww = 190; hh = ww * h / w
                if hh > 250:
                    hh = 250; ww = hh * w / h
                pdf.image(png, x=10, y=25, w=ww, h=hh)
            except Exception as exc:
                warn('report image %s: %s' % (title, exc))
    out = paths.pw('odm_report', 'parallax3d_report.pdf')
    pdf.output(out)
    log('Generating quality report: %s' % out)
    return stats


def _gcp_line(sfm):
    g = sfm.get('gcp') or {}
    sm = g.get('summary')
    if not g:
        return 'none'
    if not sm:
        return '%d used' % len(g.get('residuals', []))
    return '%d used, %s correction, residual RMS xy %.3f / z %.3f m' % (
        sm['count'], sm['model'], sm['residual_rms_xy'], sm['residual_rms_z'])


def _gcp_check_line(sfm):
    sm = (sfm.get('gcp') or {}).get('summary') or {}
    if 'checkpoint_rms_xy' not in sm:
        return '-'
    return 'RMS xy %.3f / z %.3f m' % (sm['checkpoint_rms_xy'], sm['checkpoint_rms_z'])


def _gcp_gps_line(sfm):
    sm = (sfm.get('gcp') or {}).get('summary') or {}
    if 'gps_only_mean' not in sm:
        return '-'
    return 'E %+.2f  N %+.2f  Up %+.2f m (removed by the GCPs)' % tuple(sm['gps_only_mean'])
