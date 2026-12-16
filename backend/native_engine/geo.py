# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Georeferencing: photo positions (geo.txt / EXIF GPS), map CRS, similarity fit,
GCP correction and the local ENU frame the Parallax3D viewers use."""
import math
import os

import numpy as np
from pyproj import CRS, Transformer, Geod

from .common import log, warn
from .camera import rays_world, scaled


# ---------------------------------------------------------------------------
# photo positions
# ---------------------------------------------------------------------------
def read_geo_txt(path):
    """ODM-style geo.txt: first line CRS, then 'name x y [z] [yaw pitch roll ...]'."""
    out = {}
    if not os.path.isfile(path):
        return None, out
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        lines = [l.strip() for l in f if l.strip() and not l.startswith('#')]
    if not lines:
        return None, out
    crs = lines[0]
    for l in lines[1:]:
        p = l.split()
        if len(p) < 3:
            continue
        try:
            x, y = float(p[1]), float(p[2])
            z = float(p[3]) if len(p) > 3 else float('nan')
        except ValueError:
            continue
        out[p[0]] = (x, y, z)
    return crs, out


def _rat(v):
    try:
        return float(v[0]) / float(v[1]) if isinstance(v, tuple) else float(v)
    except Exception:
        return float('nan')


def exif_info(path):
    """GPS (lat, lon, alt), focal (mm), 35mm-equivalent focal, sensor size of one photo."""
    from PIL import Image
    info = dict(lat=None, lon=None, alt=None, focal=None, f35=None, make='', model='', w=None, h=None,
                fpxres=None, fpunit=None, orientation=1)
    try:
        with Image.open(path) as im:
            info['w'], info['h'] = im.size
            ex = im.getexif()
            info['make'] = str(ex.get(271, '') or '').strip()
            info['model'] = str(ex.get(272, '') or '').strip()
            info['orientation'] = int(ex.get(274, 1) or 1)
            sub = ex.get_ifd(0x8769)
            f = sub.get(37386)
            info['focal'] = _rat(f) if f is not None else None
            info['f35'] = float(sub.get(41989)) if sub.get(41989) else None
            if sub.get(41486):
                info['fpxres'] = _rat(sub.get(41486)); info['fpunit'] = int(sub.get(41488, 2) or 2)
            g = ex.get_ifd(0x8825)
            if g and 2 in g and 4 in g:
                def dms(v):
                    return _rat(v[0]) + _rat(v[1]) / 60.0 + _rat(v[2]) / 3600.0
                lat = dms(g[2]); lon = dms(g[4])
                if str(g.get(1, 'N')).upper().startswith('S'):
                    lat = -lat
                if str(g.get(3, 'E')).upper().startswith('W'):
                    lon = -lon
                alt = _rat(g[6]) if 6 in g else 0.0
                if g.get(5) in (1, b'\x01'):
                    alt = -alt
                if math.isfinite(lat) and math.isfinite(lon) and (abs(lat) > 1e-6 or abs(lon) > 1e-6):
                    info['lat'], info['lon'], info['alt'] = lat, lon, alt
    except Exception:
        pass
    return info


def focal_prior_px(info, w, h):
    """Focal length in pixels for an image of size w x h (long side used)."""
    long_side = max(w, h)
    if info.get('f35'):
        return info['f35'] / 36.0 * long_side
    if info.get('focal') and info.get('fpxres') and info.get('w'):
        unit_mm = {2: 25.4, 3: 10.0, 4: 1.0, 5: 0.001}.get(info.get('fpunit'), 25.4)
        sensor_w_mm = max(info['w'], info['h']) / info['fpxres'] * unit_mm
        if sensor_w_mm > 1:
            return info['focal'] / sensor_w_mm * long_side
    return 1.2 * long_side


# ---------------------------------------------------------------------------
# CRS
# ---------------------------------------------------------------------------
def utm_epsg(lon, lat):
    zone = int((lon + 180) // 6) + 1
    return (32600 if lat >= 0 else 32700) + zone


def to_crs(src, dst):
    return Transformer.from_crs(CRS.from_user_input(src), CRS.from_user_input(dst), always_xy=True)


def parse_crs(text):
    t = (text or '').strip()
    if not t:
        return None
    if t.upper().startswith('WGS84 UTM'):
        # 'WGS84 UTM 43N'
        z = t.split()[-1]
        zone, hemi = int(z[:-1]), z[-1].upper()
        return CRS.from_epsg((32600 if hemi == 'N' else 32700) + zone)
    try:
        return CRS.from_user_input(t)
    except Exception:
        return None


# ---------------------------------------------------------------------------
# similarity fit (model -> map), robust
# ---------------------------------------------------------------------------
def umeyama(a, b, with_scale=True):
    ma, mb = a.mean(0), b.mean(0)
    da, db = a - ma, b - mb
    U, S, Vt = np.linalg.svd(db.T @ da / len(a))
    D = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    s = (np.trace(np.diag(S) @ D) / (da ** 2).sum(1).mean()) if with_scale else 1.0
    return s, R, mb - s * R @ ma


def robust_similarity(A, B, thresh=None, iters=3000, seed=0):
    n = len(A)
    if n < 3:
        raise ValueError('need at least 3 positions')
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        try:
            s, R, t = umeyama(A[idx], B[idx])
        except np.linalg.LinAlgError:
            continue
        if not np.isfinite(s) or s <= 0:
            continue
        r = np.linalg.norm((s * (R @ A.T)).T + t - B, axis=1)
        th = thresh if thresh else max(2.0, 3.0 * np.median(r))
        inl = r < th
        score = inl.sum() - 1e-6 * np.median(r)
        if best is None or score > best[0]:
            best = (score, inl)
    inl = best[1]
    s, R, t = umeyama(A[inl], B[inl])
    for _ in range(3):   # refine with a residual-based threshold
        r = np.linalg.norm((s * (R @ A.T)).T + t - B, axis=1)
        th = max(1.0, 3.0 * 1.4826 * np.median(r[inl]))
        inl = r < th
        s, R, t = umeyama(A[inl], B[inl])
    r = (s * (R @ A.T)).T + t - B
    return s, R, t, inl, r


# ---------------------------------------------------------------------------
# GCPs (ODM gcp_list.txt): first line CRS, then 'x y z px py image [label]'
# ---------------------------------------------------------------------------
def read_gcp_file(path):
    if not os.path.isfile(path):
        return None, []
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        lines = [l.strip() for l in f if l.strip() and not l.startswith('#')]
    if len(lines) < 2:
        return None, []
    crs = parse_crs(lines[0])
    obs = []
    for l in lines[1:]:
        p = l.split()
        if len(p) < 6:
            continue
        try:
            x, y, z, px, py = map(float, p[:5])
        except ValueError:
            continue
        label = p[6] if len(p) > 6 else '%.3f_%.3f' % (x, y)
        obs.append(dict(x=x, y=y, z=z, px=px, py=py, image=p[5], label=label))
    return crs, obs


def oriented_to_raw(px, py, w, h, orientation):
    """pixel picked on the EXIF-rotated (displayed) photo -> raw sensor pixel."""
    if orientation == 6:      # displayed = raw rotated 90 cw ; displayed size h x w
        return py, h - 1 - px
    if orientation == 8:      # rotated 90 ccw
        return w - 1 - py, px
    if orientation == 3:
        return w - 1 - px, h - 1 - py
    return px, py


def triangulate(rays_o, rays_d):
    """least-squares intersection of rays (origin o, direction d)."""
    A = np.zeros((3, 3)); b = np.zeros(3)
    for o, d in zip(rays_o, rays_d):
        d = d / np.linalg.norm(d)
        P = np.eye(3) - np.outer(d, d)
        A += P; b += P @ o
    X = np.linalg.solve(A, b)
    res = [np.linalg.norm((np.eye(3) - np.outer(d / np.linalg.norm(d), d / np.linalg.norm(d))) @ (X - o))
           for o, d in zip(rays_o, rays_d)]
    return X, float(np.sqrt(np.mean(np.square(res))))


def _rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def _fit(model, A, B):
    if model == 'shift':
        return 1.0, np.eye(3), (B - A).mean(0)
    if model == 'shift_z':
        return 1.0, np.eye(3), np.array([0.0, 0.0, float((B - A)[:, 2].mean())])
    return umeyama(A, B)


def _apply(fit, A):
    s, R, t = fit
    return (s * (R @ A.T)).T + t


def _leave_one_out(model, A, B):
    """checkpoint errors: each GCP predicted by a fit made without it"""
    n = len(A)
    if n < 2 or (model == 'similarity' and n < 4):
        return None
    out = []
    for i in range(n):
        k = np.arange(n) != i
        out.append(_apply(_fit(model, A[k], B[k]), A[i:i + 1])[0] - B[i])
    return np.array(out)


def _rms3(e):
    return float(np.sqrt((e ** 2).sum(1).mean()))


def choose_gcp_model(A, B, gps_rms_xy=None):
    """The photo GPS already fixes rotation and scale of the model; GCPs mainly
    remove its shift (base-station / datum offset). A 7-parameter similarity is
    only used when it is shown to predict left-out GCPs clearly better (>= 4 GCPs),
    or, with exactly 3 GCPs, when the photo GPS is too weak to hold rotation/scale."""
    n = len(A)
    loo_shift = _leave_one_out('shift', A, B)
    loo_sim = _leave_one_out('similarity', A, B)
    why = 'shift (default: the photo GPS fixes rotation and scale)'
    model = 'shift'
    if n >= 3:
        s, R, t = umeyama(A, B)
        sane = abs(s - 1) <= 0.05 and _rot_deg(R) <= 5
        if n >= 4 and loo_sim is not None and sane and _rms3(loo_sim) < 0.8 * _rms3(loo_shift):
            model, why = 'similarity', 'similarity (predicts left-out GCPs %.3f m vs shift %.3f m)' % (
                _rms3(loo_sim), _rms3(loo_shift))
        elif n == 3 and gps_rms_xy is not None and gps_rms_xy > 1.0 and sane:
            model, why = 'similarity', 'similarity (3 GCPs, photo GPS weak: %.2f m)' % gps_rms_xy
        elif n >= 4 and loo_sim is not None:
            why = 'shift (similarity predicts left-out GCPs %.3f m vs shift %.3f m)' % (_rms3(loo_sim), _rms3(loo_shift))
    if model == 'shift' and loo_shift is not None and n >= 2:
        # 5q (25 Nov 2026): a full shift moves xy too. With few GCPs the xy part can make the model worse
        # (Village, 2 auto-marked GCPs: check points xy 7.4 -> 10.7 cm). Shift only the height when the
        # left-out GCPs say the xy part does not help; keep xy from the photo GPS.
        gps_xy = float(np.sqrt(((A - B)[:, :2] ** 2).sum(1).mean()))
        loo_xy = float(np.sqrt((loo_shift[:, :2] ** 2).sum(1).mean()))
        if loo_xy > gps_xy:
            loo_z = loo_shift.copy()
            loo_z[:, :2] = (A - B)[:, :2]
            model, why = 'shift_z', 'height shift only (left-out GCPs xy %.3f m with a full shift vs %.3f m from the photo GPS)' % (loo_xy, gps_xy)
            return model, why, loo_z, loo_shift, loo_sim
    return model, why, (loo_sim if model == 'similarity' else loo_shift), loo_shift, loo_sim


def gcp_correction(cams_full, exif, gcp_crs, gcp_obs, work_crs, gps_rms_xy=None):
    """Triangulate every GCP from its image marks and fit the correction chosen by
    choose_gcp_model (shift by default). Pixel marks may come from the raw or the
    rotated photo; whichever reading triangulates tighter is used."""
    if not gcp_obs:
        return None
    tr = to_crs(gcp_crs, work_crs) if gcp_crs is not None else None
    groups = {}
    for o in gcp_obs:
        if o['image'] in cams_full:
            groups.setdefault(o['label'], []).append(o)
    pts_model, pts_true, labels, tri_err = [], [], [], []
    for label, obs in groups.items():
        if len(obs) < 2:
            continue
        best = None
        for mode in ('raw', 'oriented'):
            O, Dd, UV = [], [], []
            for o in obs:
                c = cams_full[o['image']]
                px, py = o['px'], o['py']
                if mode == 'oriented':
                    e = exif.get(o['image'], {})
                    px, py = oriented_to_raw(px, py, c['w'], c['h'], int(e.get('orientation', 1) or 1))
                O.append(c['C']); Dd.append(rays_world(c, [[px, py]])[0]); UV.append((o['image'], float(px), float(py)))
            try:
                X, err = triangulate(O, Dd)
            except np.linalg.LinAlgError:
                continue
            if best is None or err < best[1]:
                best = (X, err, mode, UV)
        if best is None:
            continue
        o0 = obs[0]
        tx, ty = (tr.transform(o0['x'], o0['y']) if tr else (o0['x'], o0['y']))
        pts_model.append(best[0]); pts_true.append([tx, ty, o0['z']]); labels.append(label)
        tri_err.append((best[1], best[2], len(obs), best[3]))
    if not pts_model:
        return None
    A = np.array(pts_model); B = np.array(pts_true)
    gps_only = A - B                                   # how far the GPS-only model is from each GCP
    model, why, loo, loo_shift, loo_sim = choose_gcp_model(A, B, gps_rms_xy)
    s, R, t = _fit(model, A, B)
    res = _apply((s, R, t), A) - B
    rep = []
    for i, (l, r, e) in enumerate(zip(labels, res, tri_err)):
        d = dict(label=l, dx=float(r[0]), dy=float(r[1]), dz=float(r[2]), ray_rms=float(e[0]), pixels=e[1], marks=e[2],
                 observations=[dict(image=im, x=px, y=py) for im, px, py in e[3]],
                 gps_only=dict(dx=float(gps_only[i, 0]), dy=float(gps_only[i, 1]), dz=float(gps_only[i, 2])),
                 surveyed=[float(v) for v in B[i]])
        if loo is not None:
            d['checkpoint'] = dict(dx=float(loo[i, 0]), dy=float(loo[i, 1]), dz=float(loo[i, 2]))
        rep.append(d)

    def rms_xy_z(e):
        return float(np.sqrt((e[:, :2] ** 2).sum(1).mean())), float(np.sqrt((e[:, 2] ** 2).mean()))
    shift = t + (s * (R @ A.mean(0)) - A.mean(0))
    log('GCPs: %d used; the GPS-only model was off by %.3f %.3f %.3f m (mean, E N Up)' % (len(A), *gps_only.mean(0)))
    log('GCP correction: %s; shift %.3f %.3f %.3f m, scale %.5f; residual RMS xy %.3f m, z %.3f m'
        % (why, *(-gps_only.mean(0) if model == 'shift' else shift), s, *rms_xy_z(res)))
    if loo is not None:
        log('GCP check points (each GCP left out of the fit): RMS xy %.3f m, z %.3f m' % rms_xy_z(loo))
    summary = dict(model=model, reason=why, count=len(A), scale=float(s), rotation_deg=_rot_deg(R),
                   shift=[float(v) for v in (-gps_only.mean(0) if model == 'shift' else shift)],
                   residual_rms_xy=rms_xy_z(res)[0], residual_rms_z=rms_xy_z(res)[1],
                   gps_only_mean=[float(v) for v in gps_only.mean(0)], gps_only_rms_xy=rms_xy_z(gps_only)[0],
                   gps_only_rms_z=rms_xy_z(gps_only)[1])
    if loo is not None:
        summary.update(checkpoint_rms_xy=rms_xy_z(loo)[0], checkpoint_rms_z=rms_xy_z(loo)[1])
    if loo_shift is not None and loo_sim is not None:
        summary.update(checkpoint_rms_3d_shift=_rms3(loo_shift), checkpoint_rms_3d_similarity=_rms3(loo_sim))
    return dict(s=float(s), R=R, t=t, residuals=rep, summary=summary)


# ---------------------------------------------------------------------------
# local ENU frame (OpenSfM-style reference_lla + topocentric metres)
# ---------------------------------------------------------------------------
class LocalFrame:
    def __init__(self, work_crs, ref_xyz):
        self.work_crs = CRS.from_user_input(work_crs)
        self.ref = np.asarray(ref_xyz, float)
        to_ll = to_crs(self.work_crs, 4326)
        lon, lat = to_ll.transform(self.ref[0], self.ref[1])
        self.lat, self.lon, self.alt = float(lat), float(lon), float(self.ref[2])
        to_w = to_crs(4326, self.work_crs)
        dlat = 100.0 / 111320.0
        nx, ny = to_w.transform(lon, lat + dlat)
        v = np.array([nx - self.ref[0], ny - self.ref[1]])
        _, _, dist = Geod(ellps='WGS84').inv(lon, lat, lon, lat + dlat)
        self.k = float(np.linalg.norm(v) / dist) if dist > 0 else 1.0
        n = v / np.linalg.norm(v)
        e = np.array([n[1], -n[0]])
        self.M = np.array([[e[0], e[1], 0.0], [n[0], n[1], 0.0], [0.0, 0.0, 1.0]])

    def to_local(self, P):
        P = np.asarray(P, float)
        d = P - self.ref
        out = d @ self.M.T
        out[..., :2] /= self.k
        return out

    def rot_to_local(self, R_world_to_cam):
        # x_cam = R (X - C) and X - C = M^T (L - Lc) (ignoring the tiny scale) -> R_local = R M^T
        return R_world_to_cam @ self.M.T

    def reference_lla(self):
        return {'latitude': self.lat, 'longitude': self.lon, 'altitude': self.alt}


class OffsetFrame:
    """ODM's frame for reconstruction.json, the dense cloud PLY and the mesh:
    map coordinates minus a whole-metre offset (local = E - offE, N - offN, Z).
    The same offset goes to odm_georeferencing/coords.txt, and reference_lla.json
    is the lat/lon of that offset point at altitude 0 (ODM write_reference_lla).
    The app's GCP tool and map viewer read the files exactly this way."""
    kind = 'utm_offset'

    def __init__(self, work_crs, ref_xyz):
        self.work_crs = CRS.from_user_input(work_crs)
        r = np.asarray(ref_xyz, float)
        self.ref = np.array([float(r[0]), float(r[1]), 0.0])
        lon, lat = to_crs(self.work_crs, 4326).transform(self.ref[0], self.ref[1])
        self.lat, self.lon, self.alt = float(lat), float(lon), 0.0

    def to_local(self, P):
        return np.asarray(P, float) - self.ref

    def rot_to_local(self, R_world_to_cam):
        return np.asarray(R_world_to_cam, float)

    def reference_lla(self):
        return {'latitude': self.lat, 'longitude': self.lon, 'altitude': self.alt}


def offset_ref(xy):
    """Whole-metre offset point (mean of the given map XY), as ODM does."""
    m = np.mean(np.asarray(xy, float)[:, :2], 0)
    return np.array([float(np.round(m[0])), float(np.round(m[1])), 0.0])


def export_frame(work_crs, fr):
    """Frame stored in work/frame.json -> frame object (old projects: ENU)."""
    if (fr or {}).get('kind') == OffsetFrame.kind:
        return OffsetFrame(work_crs, fr['ref'])
    return LocalFrame(work_crs, fr['ref'])


def coords_header(crs):
    crs = CRS.from_user_input(crs)
    try:
        z = crs.utm_zone
        return 'WGS84 UTM %s' % z if z else crs.to_string()
    except Exception:
        return crs.to_string()


def write_coords_txt(georef_dir, crs, ref):
    os.makedirs(georef_dir, exist_ok=True)
    tmp = os.path.join(georef_dir, 'coords.txt.tmp')
    with open(tmp, 'w') as fh:
        fh.write('%s\n%d %d\n' % (coords_header(crs), int(round(ref[0])), int(round(ref[1]))))
    os.replace(tmp, os.path.join(georef_dir, 'coords.txt'))
