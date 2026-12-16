# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""One photo's dense cloud: turns that photo's saved depth map into a PLY (open in CloudCompare / MeshLab).

Standalone. It does not touch the engine, the project or any photo; it only reads
  <work>/sfm.json, <work>/dense_cfg.json, <work>/depth/<PHOTO>.npy
and writes one .ply file.

Usage:
  python depth_to_ply.py <work_folder> <PHOTO_NAME> [--out file.ply] [--stride N] [--absolute]

  <work_folder>  the project's  <dataset>/native  folder (the one that has sfm.json and depth/)
  <PHOTO_NAME>   e.g. DSC00605.JPG   (as in sfm.json)
  --stride N     keep every Nth pixel in x and y (default 1 = every valid pixel)
  --absolute     add the project origin back (map coordinates, saved as float64 ASCII-free binary).
                 Default is the engine's local frame, same as dense_cloud.npz.

A depth map exists only for photos the dense stage already processed. The depth of one
photo comes from its stereo partners, so this is that photo's view of the scene, not a
cloud made from a single picture.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np


def _read(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("work")
    ap.add_argument("photo")
    ap.add_argument("--out", default=None)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--absolute", action="store_true")
    a = ap.parse_args()

    work = a.work
    sfm = _read(os.path.join(work, "sfm.json"))
    cfg = _read(os.path.join(work, "dense_cfg.json"))
    name = a.photo
    if name not in sfm["cams"]:
        low = {k.lower(): k for k in sfm["cams"]}
        name = low.get(name.lower())
        if name is None:
            sys.exit("Photo '%s' is not in sfm.json (not reconstructed). Example names: %s" % (a.photo, ", ".join(sorted(sfm["cams"])[:5])))
    dp = os.path.join(work, "depth", name + ".npy")
    if not os.path.isfile(dp):
        sys.exit("No depth map for %s (%s). Run the dense stage first." % (name, dp))
    D = np.load(dp)
    if D.ndim != 2:
        sys.exit("The depth map of %s is empty: the dense stage found too few overlapping partners for this photo." % name)

    c = sfm["cams"][name]
    origin = np.array(cfg["origin"], float)
    w2, h2 = cfg["size"][name]
    K = np.array(c["K"], float).copy()
    sx, sy = w2 / c["w"], h2 / c["h"]
    K[0, 0] *= sx; K[1, 1] *= sy
    K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
    dist = np.ravel(np.array(c["dist"], float))
    dist = np.r_[dist, np.zeros(max(0, 5 - len(dist)))][:5]
    R = np.array(c["R"], float)
    C = np.array(c["C"], float) - origin
    if D.shape != (h2, w2):
        sys.exit("Depth map is %dx%d but the working size is %dx%d; the depth maps are from another run." % (D.shape[1], D.shape[0], w2, h2))

    s = max(1, a.stride)
    v, u = np.nonzero(np.isfinite(D))
    if s > 1:
        k = (u % s == 0) & (v % s == 0)
        u, v = u[k], v[k]
    z = D[v, u].astype(np.float64)
    ok = z > 0
    u, v, z = u[ok], v[ok], z[ok]
    if len(z) == 0:
        sys.exit("No valid depth pixels for %s." % name)
    und = cv2.undistortPoints(np.stack([u, v], -1).astype(np.float64).reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    X = (np.column_stack([und * z[:, None], z]) @ R) + C   # engine: x_cam = R (X - C)

    ip = cfg["image_path"][name]
    data = np.fromfile(ip, dtype=np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if img is None:
        col = np.full((len(z), 3), 160, np.uint8)
    else:
        if img.shape[:2] != (h2, w2):
            img = cv2.resize(img, (w2, h2), interpolation=cv2.INTER_AREA)
        col = img[v, u][:, ::-1]      # BGR -> RGB

    if a.absolute:
        X = X + origin
        xt = "double"
        pos = X.astype("<f8")
    else:
        xt = "float"
        pos = X.astype("<f4")
    rec_dtype = np.dtype([("p", pos.dtype, 3), ("c", "u1", 3)])
    rec = np.empty(len(z), rec_dtype)
    rec["p"] = pos
    rec["c"] = col

    out = a.out or os.path.join(os.getcwd(), os.path.splitext(name)[0] + "_depth.ply")
    with open(out, "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\nelement vertex %d\n"
                 "property %s x\nproperty %s y\nproperty %s z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" % (len(z), xt, xt, xt)).encode("ascii"))
        rec.tofile(f)
    print("%s: %d points -> %s" % (name, len(z), out))
    print("frame: %s | project origin (x, y, z): %.3f %.3f %.3f" % ("map coordinates" if a.absolute else "local (origin subtracted)", *origin))
    print("depth range: %.2f to %.2f m | valid pixels: %.1f%%" % (z.min(), z.max(), 100.0 * np.isfinite(D).mean()))


if __name__ == "__main__":
    main()
