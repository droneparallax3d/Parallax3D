# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Automatic GCP marks (Stage 5, 5o-b, 25 Nov 2026).

When only GCP coordinates are known (no clicks in the photos), each GCP is projected into the photos
with the solved cameras, a checkerboard target (X-corner) is looked for around that spot and refined
to sub-pixel, and the marks that agree in 3D are kept. Output: an ODM-style gcp_list.txt
(header CRS, then "x y z px py image label") that the normal GCP step reads, plus a report.

A GCP is skipped when fewer than 3 photos give a consistent corner (e.g. a manhole cover instead of
a target). Village test: cp19 17 photos, cpe003 11 photos found; cp12 (not a target) skipped.

Usage: python -m native_engine.gcp_auto <project folder> <coordinates file> [out gcp_list.txt]
coordinates file: either a CRS line then "label x y z" lines, or "label,lat,lon,h" lines (WGS84).
"""
import json
import os
import sys

import cv2
import numpy as np

from . import geo
from .camera import make_cam, project, scaled, undistort_px

SEARCH_PX = 40          # search radius around the projected GCP (full-size pixels)
MIN_STRENGTH = 20.0     # X-corner response vs the patch median
MAX_RAY_PX = 3.0        # a mark must reproject within this of the triangulated point
MIN_PHOTOS = 3


def read_coordinates(path):
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        lines = [l.strip() for l in f if l.strip() and not l.startswith('#')]
    pts = []
    crs = None
    try:
        crs = geo.parse_crs(lines[0]) if lines and ',' not in lines[0] else None
    except Exception:  # noqa: BLE001
        crs = None
    body = lines[1:] if crs is not None else lines
    if crs is None:
        crs = geo.CRS.from_epsg(4326)
        for l in body:
            p = [v.strip() for v in l.replace(';', ',').split(',')]
            if len(p) >= 4:
                try:
                    pts.append((p[0], float(p[2]), float(p[1]), float(p[3])))    # label, lon(x), lat(y), h
                except ValueError:
                    pass
    else:
        for l in body:
            p = l.replace(',', ' ').split()
            if len(p) >= 4:
                try:
                    pts.append((p[0], float(p[1]), float(p[2]), float(p[3])))
                except ValueError:
                    pass
    return crs, pts


def _x_corner(gray, u, v, R=SEARCH_PX):
    x0, y0 = int(u) - R, int(v) - R
    P = gray[y0:y0 + 2 * R, x0:x0 + 2 * R].astype(np.float32)
    if P.shape != (2 * R, 2 * R):
        return None
    B = cv2.GaussianBlur(P, (0, 0), 2.0)
    Ixx = cv2.Sobel(B, cv2.CV_32F, 2, 0, ksize=5)
    Iyy = cv2.Sobel(B, cv2.CV_32F, 0, 2, ksize=5)
    Ixy = cv2.Sobel(B, cv2.CV_32F, 1, 1, ksize=5)
    resp = -(Ixx * Iyy - Ixy ** 2)
    resp[:6, :] = 0; resp[-6:, :] = 0; resp[:, :6] = 0; resp[:, -6:] = 0
    yy, xx = np.unravel_index(np.argmax(resp), resp.shape)
    strength = float(resp[yy, xx] / (np.median(np.abs(resp)) + 1e-6))
    pt = np.array([[[x0 + xx, y0 + yy]]], np.float32)
    cv2.cornerSubPix(gray, pt, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01))
    return pt[0, 0].astype(float), strength


def auto_marks(sfm, images_dir, crs, pts):
    work = geo.CRS.from_user_input(sfm['work_crs'])
    tr = geo.to_crs(crs, work)
    cams = {}
    for n, c in sfm['cams'].items():
        cam = make_cam(c['K'], c['dist'], c['R'], c['C'], c['w'], c['h'], c.get('model'))
        fw, fh = sfm['full_size'][n]
        cams[n] = scaled(cam, fw, fh)
    orient = {n: (e or {}).get('orientation', 1) for n, e in (sfm.get('exif') or {}).items()}
    gray_cache = {}
    marks, report = [], {}
    for label, x, y, z in pts:
        X, Y = tr.transform(x, y)
        P = np.array([X, Y, z], float)
        found = []
        for n, cam in cams.items():
            if orient.get(n, 1) not in (0, 1, None):
                continue      # rotated photos: marks are written in raw pixels, skip to stay safe
            fw, fh = sfm['full_size'][n]
            uv = np.asarray(project(cam, P[None])).reshape(-1)[:2]
            if not (SEARCH_PX + 10 < uv[0] < fw - SEARCH_PX - 10 and SEARCH_PX + 10 < uv[1] < fh - SEARCH_PX - 10):
                continue
            if n not in gray_cache:
                if len(gray_cache) > 8:
                    gray_cache.clear()
                gray_cache[n] = cv2.imread(os.path.join(images_dir, n), cv2.IMREAD_GRAYSCALE)
            g = gray_cache[n]
            if g is None:
                continue
            r = _x_corner(g, uv[0], uv[1])
            if r and r[1] >= MIN_STRENGTH:
                found.append((n, r[0], r[1]))
        keep = list(found)
        Xh = None
        for _ in range(4):           # triangulate, drop marks that do not agree, repeat
            if len(keep) < MIN_PHOTOS:
                break
            o, d = [], []
            for n, pt, _st in keep:
                c = cams[n]
                xn = undistort_px(c, np.array([pt], float))[0]
                o.append(np.asarray(c['C'], float)); d.append(np.asarray(c['R']).T @ np.array([xn[0], xn[1], 1.0]))
            Xh = geo.triangulate(np.array(o), np.array(d))[0]
            err = [float(np.linalg.norm(np.asarray(project(cams[n], Xh[None])).reshape(-1)[:2] - pt)) for n, pt, _ in keep]
            new = [k for k, e in zip(keep, err) if e <= MAX_RAY_PX]
            if len(new) == len(keep):
                break
            keep = new
        ok = len(keep) >= MIN_PHOTOS and Xh is not None
        report[label] = dict(candidates=len(found), kept=len(keep) if ok else 0,
                             used=bool(ok))
        if ok:
            report[label].update(check_dE_m=float(Xh[0] - X), check_dN_m=float(Xh[1] - Y), check_dZ_m=float(Xh[2] - z))
            for n, pt, _st in keep:
                marks.append((x, y, z, float(pt[0]), float(pt[1]), n, label))
    return marks, report


def write_gcp_list(path, crs, marks):
    with open(path, 'w', encoding='utf-8') as f:
        epsg = crs.to_epsg() if hasattr(crs, 'to_epsg') else None
        f.write('EPSG:%d' % epsg if epsg else crs.to_wkt())
        f.write('\n')
        for x, y, z, px, py, n, label in marks:
            f.write('%.10f %.10f %.4f %.2f %.2f %s %s\n' % (x, y, z, px, py, n, label))


def main(argv):
    proj, coords = argv[0], argv[1]
    out = argv[2] if len(argv) > 2 else os.path.join(proj, 'gcp_list_auto.txt')
    sfm = json.load(open(os.path.join(proj, 'native', 'sfm.json')))
    try:
        from opendm import project_images
        images = project_images.images_dir(proj)
    except ImportError:
        images = os.path.join(proj, 'images')
    crs, pts = read_coordinates(coords)
    marks, report = auto_marks(sfm, images, crs, pts)
    write_gcp_list(out, crs, marks)
    with open(os.path.splitext(out)[0] + '_report.json', 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report, indent=1))
    print('wrote %s (%d marks)' % (out, len(marks)))


if __name__ == '__main__':
    main(sys.argv[1:])
