# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Camera: pinhole + Brown / OpenCV lens (k1 k2 p1 p2 k3; k3 is 0 unless the Brown lens refinement solved it), or fisheye (OpenCV fisheye / equidistant, k1 k2 k3 k4).
Poses world->camera: x_cam = R (X - C).
A fisheye camera carries model='fisheye' and dist=[k1, k2, k3, k4, 0]; a camera without 'model'
is the normal OPENCV lens, so older sfm.json files read exactly as before."""
import numpy as np
import cv2


def make_cam(K, dist, R, C, w, h, model=None):
    cam = dict(K=np.asarray(K, float), dist=np.asarray(dist, float).ravel()[:5] if len(np.ravel(dist)) >= 5
               else np.r_[np.asarray(dist, float).ravel(), np.zeros(5 - len(np.ravel(dist)))],
               R=np.asarray(R, float), C=np.asarray(C, float), w=int(w), h=int(h))
    if is_fisheye_model(model):
        cam['model'] = 'fisheye'
    return cam


def is_fisheye_model(model):
    return str(model or '').lower() == 'fisheye'


def is_fisheye(c):
    return is_fisheye_model(c.get('model'))


def scaled(cam, w2, h2):
    """Same camera for the same photo stored at another resolution."""
    sx, sy = w2 / cam['w'], h2 / cam['h']
    K = cam['K'].copy()
    K[0, 0] *= sx; K[1, 1] *= sy
    K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    c = dict(cam); c['K'] = K; c['w'] = int(w2); c['h'] = int(h2)
    return c


def shifted(cam, origin):
    c = dict(cam); c['C'] = cam['C'] - origin
    return c


def distort_norm(c, x, y):
    if is_fisheye(c):
        k1, k2, k3, k4 = c['dist'][:4]
        r = np.sqrt(x * x + y * y)
        th = np.arctan(r)
        t2 = th * th
        thd = th * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))))
        s = np.where(r > 1e-12, thd / np.where(r > 1e-12, r, 1.0), 1.0)
        return x * s, y * s
    k1, k2, p1, p2 = c['dist'][:4]
    k3 = c['dist'][4] if len(c['dist']) > 4 else 0.0
    r2 = x * x + y * y
    rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return xd, yd


def project(c, X):
    """world points (..., 3) -> pixel u, v and depth z (camera z)."""
    Xc = (np.asarray(X, float) - c['C']) @ c['R'].T
    z = Xc[..., 2]
    zs = np.where(np.abs(z) < 1e-9, 1e-9, z)
    xd, yd = distort_norm(c, Xc[..., 0] / zs, Xc[..., 1] / zs)
    K = c['K']
    return K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2], z


def project_cam_coords(c, Xc):
    """camera-frame points -> pixel (float32 maps)."""
    z = Xc[..., 2]
    zs = np.where(np.abs(z) < 1e-9, 1e-9, z)
    xd, yd = distort_norm(c, Xc[..., 0] / zs, Xc[..., 1] / zs)
    K = c['K']
    return (K[0, 0] * xd + K[0, 2]).astype(np.float32), (K[1, 1] * yd + K[1, 2]).astype(np.float32)


def undistort_px(c, uv):
    """pixels (N,2) -> normalised undistorted image coordinates (N,2)."""
    uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
    if is_fisheye(c):
        return cv2.fisheye.undistortPoints(uv, np.asarray(c['K'], float),
                                           np.asarray(c['dist'], float).ravel()[:4]).reshape(-1, 2)
    return cv2.undistortPoints(uv, c['K'], c['dist']).reshape(-1, 2)


def undistort_maps(c, Kn, size):
    """remap tables (float32) that turn a photo of this camera into a distortion-free pinhole photo with matrix Kn."""
    K = np.asarray(c['K'], float)
    if is_fisheye(c):
        return cv2.fisheye.initUndistortRectifyMap(K, np.asarray(c['dist'], float).ravel()[:4], np.eye(3),
                                                   np.asarray(Kn, float), tuple(size), cv2.CV_32FC1)
    return cv2.initUndistortRectifyMap(K, np.asarray(c['dist'], float), None, np.asarray(Kn, float), tuple(size),
                                       cv2.CV_32FC1)


def rays_world(c, uv):
    """world-frame ray directions (camera z = 1) for pixels (N,2)."""
    n = undistort_px(c, uv)
    return np.column_stack([n, np.ones(len(n))]) @ c['R']


def angle_axis(R):
    v, _ = cv2.Rodrigues(np.asarray(R, float))
    return v.ravel()
