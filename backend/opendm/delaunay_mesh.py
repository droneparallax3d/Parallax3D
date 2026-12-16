# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Full 3D mesh from the dense reconstruction, with camera visibility.

The old full 3D model was a screened-Poisson surface fitted to the filtered
point cloud and then decimated to ~400k faces for the whole site. Poisson only
sees points and normals, so it rounds off building edges, melts walls into the
ground, turns trees into blobs and grows a "skirt" past the edges of the data.

This builds the mesh the way the dense step itself sees the scene: OpenMVS
ReconstructMesh tetrahedralises the dense points (Delaunay) and, for every
point, uses the cameras that saw it to carve away the empty space between the
camera and the point (graph-cut on the visibility rays). What is left is the
surface the photos actually support: sharp roof edges, vertical walls, tree
crowns on their trunks, and no invented surface where nothing was seen.

    dense scene (.mvs, points + which images saw them)
      -> Delaunay tetrahedralisation + visibility graph-cut   (surface)
      -> remove spurious faces / spikes, close small holes, light smoothing
      -> decimate to a face budget for the quality preset     (simplify)
      -> crop to the area the filtered point cloud covers     (clean edges)
      -> odm_mesh.ply, textured by the next stage as before   (texture)

Anything missing (no dense scene with visibility, a multi-part dense scene,
images not reachable, the tool failing) returns None, and the caller falls back
to the previous Poisson mesh -- a run never ends without a 3D model because of
this step.
"""
from __future__ import annotations

import glob
import json
import math
import os
import time
from typing import Dict, Optional, Tuple

import numpy as np

from opendm import context, io, log, system

# Face budget per quality preset (whole site), as a share of the dense points.
#
# A flat face count was why the 3D model looked melted: the same 800k faces had
# to cover a one-hectare site and a forty-hectare one, so on a large survey the
# quadric decimation collapsed whole roofs and tree crowns into a few huge
# triangles. Measured on a 120 x 100 m piece of a real site (1.24M dense points,
# identical ReconstructMesh settings, only the face target changed):
#
#   target faces   median triangle edge   surface in triangles longer than 1 m
#   106k (old)           0.73 m                      46.5 percent
#   213k                 0.51 m                      30.4 percent
#   427k                 0.34 m                      20.5 percent
#   856k                 0.22 m                      19.8 percent  (stops helping)
#
# Those long triangles are the stretched surfaces that hang between a roof and
# the ground: no camera sees them, so the texturing step drops them and the
# model is see-through there. About one face per three dense points is where the
# gain flattens out, so the budget follows the data -- the surface is sampled at
# the dense point spacing, and N points can carry roughly N/x faces. Meshing
# itself does not get slower (less decimation work offsets the larger output);
# texturing does. The limits keep a tiny survey from being meshed to nothing and
# a huge one from producing a model no viewer can open.
POINTS_PER_FACE = {
    "ultra": 3.0,   # kept = old ultra (our orthophoto is rendered from this mesh)
    "high": 3.0,    # old ultra
    "medium": 2.0,  # old high
    "low": 4.5,     # old medium
    "lowest": 12.0,
}
FACE_LIMITS = {
    "ultra": (3_000_000, 6_000_000),   # kept = old ultra
    "high": (3_000_000, 6_000_000),    # old ultra
    "medium": (1_500_000, 7_000_000),  # old high
    "low": (600_000, 3_000_000),       # old medium
    "lowest": (250_000, 1_000_000),
}
# Memory model of ReconstructMesh, measured on a 7.8M-point dense scene:
# loading the scene costs ~120 bytes per dense point, and the tetrahedralisation
# plus visibility graph-cut peak at ~1.9 kB per inserted vertex. The default
# 2.5 px insert distance keeps ~93% of an OpenMVS dense cloud.
BYTES_PER_SCENE_POINT = 120
BYTES_PER_VERTEX = 1900
KEPT_FRACTION = 0.93
MEMORY_SHARE = 0.7            # of the memory available when the stage starts
TILE_MARGIN_M = 6.0           # overlap so tiles are reconstructed with context
MAX_TILES = 64
FOOTPRINT_CELL_M = 1.0
FOOTPRINT_MIN_DENSITY = 0.2       # of the typical points per cell
FOOTPRINT_CLOSE_CELLS = 2
FOOTPRINT_BORDER_TRIM_CELLS = 4
FLOOR_TOLERANCE_M = 1.0
MIN_FOOTPRINT_COVERAGE = 0.6      # below this the Delaunay mesh is not trusted
TILE_SEAM_OVERLAP_M = 0.0
SEAM_WELD_M = 0.4               # tile borders closer than this are joined


# ------------------------------------------------------------------ PLY I/O

_PLY_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


def _ply_header(path: str) -> Tuple[Dict[str, int], list, int, str]:
    """Element counts, element/property layout, data offset, format."""
    counts: Dict[str, int] = {}
    layout = []
    fmt = ""
    with open(path, "rb") as f:
        if f.readline().strip() != b"ply":
            raise ValueError("not a PLY file: %s" % path)
        while True:
            line = f.readline()
            if not line:
                raise ValueError("truncated PLY header: %s" % path)
            parts = line.decode("ascii", "replace").split()
            if not parts:
                continue
            if parts[0] == "format":
                fmt = parts[1]
            elif parts[0] == "element":
                counts[parts[1]] = int(parts[2])
                layout.append((parts[1], []))
            elif parts[0] == "property":
                layout[-1][1].append(parts[1:])
            elif parts[0] == "end_header":
                return counts, layout, f.tell(), fmt


def ply_vertex_count(path: str) -> int:
    counts, _, _, _ = _ply_header(path)
    return int(counts.get("vertex", 0))


def _read_vertices_xyz(path: str) -> np.ndarray:
    counts, layout, offset, fmt = _ply_header(path)
    if fmt != "binary_little_endian":
        raise ValueError("unsupported PLY format %s" % fmt)
    name, props = layout[0]
    if name != "vertex" or any(p[0] == "list" for p in props):
        raise ValueError("unexpected PLY vertex layout")
    dtype = np.dtype([(p[1], "<" + _PLY_TYPES[p[0]]) for p in props])
    data = np.fromfile(path, dtype=dtype, count=counts["vertex"], offset=offset)
    return np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)


def _read_mesh(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Vertices (N,3 float32) and triangles (M,3 uint32) of an OpenMVS PLY."""
    counts, layout, offset, fmt = _ply_header(path)
    if fmt != "binary_little_endian":
        raise ValueError("unsupported PLY format %s" % fmt)
    (vname, vprops), (fname, fprops) = layout[0], layout[1]
    if vname != "vertex" or fname != "face" or any(p[0] == "list" for p in vprops):
        raise ValueError("unexpected mesh PLY layout")
    vdtype = np.dtype([(p[1], "<" + _PLY_TYPES[p[0]]) for p in vprops])
    nv, nf = counts["vertex"], counts["face"]
    verts = np.fromfile(path, dtype=vdtype, count=nv, offset=offset)
    face_offset = offset + nv * vdtype.itemsize
    if len(fprops) != 1 or fprops[0][0] != "list":
        raise ValueError("unexpected face layout")
    count_t, index_t = _PLY_TYPES[fprops[0][1]], _PLY_TYPES[fprops[0][2]]
    fdtype = np.dtype([("n", "<" + count_t), ("i", "<" + index_t, (3,))])
    faces = np.fromfile(path, dtype=fdtype, count=nf, offset=face_offset)
    if nf and not np.all(faces["n"] == 3):
        raise ValueError("mesh is not all triangles")
    xyz = np.stack([verts["x"], verts["y"], verts["z"]], axis=1).astype(np.float32)
    return xyz, faces["i"].astype(np.uint32)


def _write_mesh(path: str, xyz: np.ndarray, tris: np.ndarray) -> None:
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        "element vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
        "element face %d\nproperty list uchar uint vertex_indices\nend_header\n"
        % (len(xyz), len(tris))
    )
    fdtype = np.dtype([("n", "u1"), ("i", "<u4", (3,))])
    faces = np.empty(len(tris), dtype=fdtype)
    faces["n"] = 3
    faces["i"] = tris
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(np.ascontiguousarray(xyz, dtype="<f4").tobytes())
        f.write(faces.tobytes())
    os.replace(tmp, path)


# ------------------------------------------------------------------ helpers

def find_dense_scene(tree) -> Tuple[Optional[str], str]:
    """The dense OpenMVS scene that still carries point visibility."""
    singles = sorted(glob.glob(os.path.join(tree.openmvs, "scene_[0-9][0-9][0-9][0-9]_dense_dense_filtered.mvs")))
    if len(singles) == 1:
        return singles[0], "single dense sub-scene"
    if len(singles) > 1:
        return None, "dense cloud was built in %d sub-scenes" % len(singles)
    whole = os.path.join(tree.openmvs, "scene_dense_dense_filtered.mvs")
    if os.path.isfile(whole):
        return whole, "single dense scene"
    return None, "no dense scene with point visibility was kept"


def _available_memory_bytes() -> Optional[int]:
    try:
        import psutil

        return int(psutil.virtual_memory().available)
    except Exception:
        return None


def kept_fraction(min_dist: float = 2.5) -> float:
    """Share of the dense points ReconstructMesh inserts at this pixel spacing.

    Measured 0.93 at 2.5 px. The number of points that survive a minimum
    spacing falls with the square of the spacing, so 3.5 px keeps about half.
    """
    return KEPT_FRACTION * min(1.0, (2.5 / max(0.5, float(min_dist))) ** 2)


def tile_count(points: int, available: Optional[int], min_dist: float = 2.5) -> Tuple[int, int]:
    """How many pieces the site must be meshed in to fit in memory."""
    memory = (available or 16 * 1024 ** 3) * MEMORY_SHARE
    budget = (memory - BYTES_PER_SCENE_POINT * points) / BYTES_PER_VERTEX
    budget = int(max(1_000_000, budget))
    # Tile count stays on the measured 2.5 px fraction even at larger spacing:
    # on Dhyan_ultra2 2 big tiles (1135 s) were slower than 6 small ones (924 s),
    # because Delaunay + graph-cut grow faster than linearly with tile size.
    expected = KEPT_FRACTION * points
    count = int(min(MAX_TILES, max(1, math.ceil(expected / budget))))
    forced = os.environ.get("PARALLAX3D_MESH_TILES", "").strip()
    if forced.isdigit() and int(forced) > 0:
        count = min(MAX_TILES, int(forced))
    return count, budget


def face_target(args, points: int = 0) -> int:
    """How many faces the finished mesh should have for this dense cloud."""
    if getattr(args, "mesh_size_is_set", False):
        return max(10_000, int(args.mesh_size) * 2)
    quality = str(getattr(args, "pc_quality", "medium") or "medium").lower()
    if quality not in POINTS_PER_FACE:
        quality = "medium"
    low, high = FACE_LIMITS[quality]
    if points <= 0:
        return low
    return int(min(high, max(low, points / POINTS_PER_FACE[quality])))


class _Footprint:
    """Where the filtered cloud is dense enough to carry a surface (1 m grid).

    A cell counts when it holds at least a fifth of the typical number of
    points per cell. Small gaps are closed, holes enclosed by good cells (under
    trees, dark roofs) are kept so the mesh can bridge them, stray islands are
    dropped, and the outer border is pulled in a few metres: the edge of the
    flight is seen only obliquely and from one side, and Delaunay surfaces
    there hang down as curtains. Faces more than a metre below the lowest
    observed point around them (surfaces closing downward, where nothing was
    seen) are removed as well.
    """

    def __init__(self, pts: np.ndarray):
        cell = FOOTPRINT_CELL_M
        self.cell = cell
        self.x0 = pts[:, 0].min() - 4 * cell
        self.y0 = pts[:, 1].min() - 4 * cell
        self.nx = int(math.ceil((pts[:, 0].max() - self.x0) / cell)) + 8
        self.ny = int(math.ceil((pts[:, 1].max() - self.y0) / cell)) + 8
        ix = ((pts[:, 0] - self.x0) / cell).astype(np.int64)
        iy = ((pts[:, 1] - self.y0) / cell).astype(np.int64)
        counts = np.zeros((self.ny, self.nx), dtype=np.int32)
        np.add.at(counts, (iy, ix), 1)
        typical = float(np.median(counts[counts > 0])) if np.any(counts > 0) else 1.0
        good = counts >= max(1.0, FOOTPRINT_MIN_DENSITY * typical)
        for _ in range(FOOTPRINT_CLOSE_CELLS):
            good = _dilate(good)
        for _ in range(FOOTPRINT_CLOSE_CELLS):
            good = ~_dilate(~good)
        try:
            from scipy import ndimage

            labels, _n = ndimage.label(~good)
            edge = np.unique(np.concatenate([labels[0, :], labels[-1, :], labels[:, 0], labels[:, -1]]))
            good |= (~good) & ~np.isin(labels, edge[edge > 0])
            labels, n = ndimage.label(good)
            if n > 1:
                sizes = ndimage.sum(good, labels, range(1, n + 1))
                good = labels == (1 + int(np.argmax(sizes)))
        except Exception as e:  # scipy missing: keep the closed mask as it is
            log.ODM_WARNING("Mesh footprint hole filling skipped: %s" % str(e))
        for _ in range(FOOTPRINT_BORDER_TRIM_CELLS):
            good = ~_dilate(~good)
        self.good = good
        floor = np.full((self.ny, self.nx), np.inf)
        sel = good[iy, ix]
        np.minimum.at(floor, (iy[sel], ix[sel]), pts[sel, 2])
        for _ in range(3):
            g = floor.copy()
            g[1:, :] = np.minimum(g[1:, :], floor[:-1, :])
            g[:-1, :] = np.minimum(g[:-1, :], floor[1:, :])
            g[:, 1:] = np.minimum(g[:, 1:], floor[:, :-1])
            g[:, :-1] = np.minimum(g[:, :-1], floor[:, 1:])
            floor = g
        self.floor = floor

    def coverage(self, xyz: np.ndarray, tris: np.ndarray) -> float:
        """Share of the footprint cells the mesh surface actually reaches."""
        if not self.good.any() or len(tris) == 0:
            return 0.0
        a, b, c = xyz[tris[:, 0]], xyz[tris[:, 1]], xyz[tris[:, 2]]
        hit = np.zeros_like(self.good)
        # vertices, centroid and edge midpoints: enough for faces up to ~2 cells
        for p in (a, b, c, (a + b + c) / 3, (a + b) / 2, (b + c) / 2, (c + a) / 2):
            cx = np.floor((p[:, 0] - self.x0) / self.cell).astype(np.int64)
            cy = np.floor((p[:, 1] - self.y0) / self.cell).astype(np.int64)
            ok = (cx >= 0) & (cx < self.nx) & (cy >= 0) & (cy < self.ny)
            hit[cy[ok], cx[ok]] = True
        hit = _dilate(hit)
        return float((hit & self.good).sum()) / float(self.good.sum())

    def keep(self, centroid: np.ndarray) -> np.ndarray:
        cx = np.floor((centroid[:, 0] - self.x0) / self.cell).astype(np.int64)
        cy = np.floor((centroid[:, 1] - self.y0) / self.cell).astype(np.int64)
        inside = (cx >= 0) & (cx < self.nx) & (cy >= 0) & (cy < self.ny)
        out = np.zeros(len(centroid), dtype=bool)
        out[inside] = self.good[cy[inside], cx[inside]]
        floor = np.full(len(centroid), -np.inf)
        floor[inside] = self.floor[cy[inside], cx[inside]]
        out &= ~(centroid[:, 2] < floor - FLOOR_TOLERANCE_M)
        return out


def _dilate(m: np.ndarray) -> np.ndarray:
    g = m.copy()
    g[1:, :] |= m[:-1, :]
    g[:-1, :] |= m[1:, :]
    g[:, 1:] |= m[:, :-1]
    g[:, :-1] |= m[:, 1:]
    return g


def _tiles(pts: np.ndarray, count: int):
    """Split the site into `count` rectangles holding similar numbers of points.

    Returns (x0, x1, y0, y1) core rectangles; outer edges are left open so
    nothing at the border of the site is lost.
    """
    if count <= 1:
        return [(-np.inf, np.inf, -np.inf, np.inf)]
    width = np.ptp(pts[:, 0]) or 1.0
    height = np.ptp(pts[:, 1]) or 1.0
    cols = max(1, int(round(math.sqrt(count * width / height))))
    cols = min(cols, count)
    rows = int(math.ceil(count / cols))
    xs = np.quantile(pts[:, 0], np.linspace(0, 1, cols + 1))
    xs[0], xs[-1] = -np.inf, np.inf
    rects = []
    for c in range(cols):
        col = pts[(pts[:, 0] >= xs[c]) & (pts[:, 0] < xs[c + 1]), 1]
        if len(col) == 0:
            continue
        ys = np.quantile(col, np.linspace(0, 1, rows + 1))
        ys[0], ys[-1] = -np.inf, np.inf
        for r in range(rows):
            rects.append((xs[c], xs[c + 1], ys[r], ys[r + 1]))
    return rects


def _roi_file(path: str, rect, pts: np.ndarray) -> None:
    """OpenMVS oriented box (axis aligned) around a tile plus its margin."""
    lo_x = max(rect[0], pts[:, 0].min() - TILE_MARGIN_M) - TILE_MARGIN_M
    hi_x = min(rect[1], pts[:, 0].max() + TILE_MARGIN_M) + TILE_MARGIN_M
    lo_y = max(rect[2], pts[:, 1].min() - TILE_MARGIN_M) - TILE_MARGIN_M
    hi_y = min(rect[3], pts[:, 1].max() + TILE_MARGIN_M) + TILE_MARGIN_M
    lo_z, hi_z = pts[:, 2].min() - 100.0, pts[:, 2].max() + 100.0
    with open(path, "w") as f:
        f.write("1 0 0\n0 1 0\n0 0 1\n")
        f.write("%.4f %.4f %.4f\n" % ((lo_x + hi_x) / 2, (lo_y + hi_y) / 2, (lo_z + hi_z) / 2))
        f.write("%.4f %.4f %.4f\n" % ((hi_x - lo_x) / 2, (hi_y - lo_y) / 2, (hi_z - lo_z) / 2))


def _keep(xyz: np.ndarray, tris: np.ndarray, footprint: _Footprint, rect) -> np.ndarray:
    centroid = xyz[tris].mean(axis=1)
    keep = footprint.keep(centroid)
    # Tiles are cut exactly at their shared edges (overlapping copies of the
    # same surface would hide each other from the texturing step and leave
    # holes); the cracks this leaves are welded shut after the merge.
    o = TILE_SEAM_OVERLAP_M
    keep &= (centroid[:, 0] >= rect[0] - o) & (centroid[:, 0] < rect[1] + o)
    keep &= (centroid[:, 1] >= rect[2] - o) & (centroid[:, 1] < rect[3] + o)
    return keep


def _compact(xyz: np.ndarray, tris: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    used = np.unique(tris)
    remap = np.zeros(len(xyz), dtype=np.uint32)
    remap[used] = np.arange(len(used), dtype=np.uint32)
    return xyz[used], remap[tris]


def min_point_distance(args) -> float:
    """Pixel spacing of the dense points ReconstructMesh inserts.

    2.5 px inserts ~93% of the dense cloud. On Ultra that is ~23M vertices for
    a mesh that ends at ~3M vertices, so most of the Delaunay / graph-cut work
    is thrown away by the decimation; 3.5 px still inserts several times the
    final vertex count. PARALLAX3D_MESH_MIN_POINT_DISTANCE overrides it.
    """
    raw = os.environ.get("PARALLAX3D_MESH_MIN_POINT_DISTANCE", "").strip()
    if raw:
        try:
            return max(1.0, float(raw))
        except ValueError:
            pass
    quality = str(getattr(args, "pc_quality", "medium") or "medium").lower()
    return 3.5 if quality in ("high", "ultra") else 2.5


def _run_reconstruct(scene: str, out_base: str, work: str, faces: int, threads: int,
                     roi: Optional[str] = None, min_dist: float = 2.5) -> str:
    for stale in (out_base + ".ply", out_base + ".mvs"):
        if os.path.isfile(stale):
            os.remove(stale)
    # Without our own tile box, never crop to a box stored in the dense scene:
    # OpenMVS estimates one automatically and on flat aerial sites it can slice
    # through the ground (roads vanish, half the site cut off).
    roi_args = ('--import-roi-file "%s" --integrate-only-roi 1 ' % roi) if roi else "--crop-to-roi 0 "
    system.run(
        '"{bin}" -i "{scene}" -o "{out}" -w "{work}" {roi}'
        "--archive-type 3 --export-type ply "
        "--min-point-distance {min_dist} "
        "--remove-spurious 20 --remove-spikes 1 --close-holes 100 --smooth 2 "
        "--target-face-num {faces} "
        "--max-threads {threads} -v 1".format(
            bin=context.omvs_reconstructmesh_path,
            scene=scene,
            out=out_base + ".mvs",
            work=work,
            roi=roi_args,
            faces=max(10_000, int(faces)),
            min_dist=("%g" % float(min_dist)),
            threads=max(1, int(threads)),
        )
    )
    ply = out_base + ".ply"
    if not os.path.isfile(ply):
        raise RuntimeError("ReconstructMesh wrote no mesh")
    return ply


def _cleanup(*paths: str) -> None:
    for p in paths:
        if p and os.path.isfile(p):
            try:
                os.remove(p)
            except OSError:
                pass


def _weld_seams(xyz: np.ndarray, tris: np.ndarray, tile_of_vertex: np.ndarray) -> Tuple[np.ndarray, np.ndarray, int]:
    """Join the open borders of neighbouring tiles.

    Each tile is a separate surface, so along a tile edge the two borders
    nearly touch but share no vertices. Border vertices of different tiles
    closer than SEAM_WELD_M are merged into one, closing the crack.
    """
    from scipy.spatial import cKDTree

    edges = np.sort(np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    key = edges[:, 0].astype(np.int64) * (len(xyz) + 1) + edges[:, 1]
    uniq, counts = np.unique(key, return_counts=True)
    border_keys = uniq[counts == 1]
    border = np.unique(np.concatenate([border_keys // (len(xyz) + 1), border_keys % (len(xyz) + 1)])).astype(np.int64)
    if len(border) == 0:
        return xyz, tris, 0
    tree = cKDTree(xyz[border])
    pairs = tree.query_pairs(SEAM_WELD_M, output_type="ndarray")
    if len(pairs) == 0:
        return xyz, tris, 0
    a, b = border[pairs[:, 0]], border[pairs[:, 1]]
    cross = tile_of_vertex[a] != tile_of_vertex[b]
    a, b = a[cross], b[cross]
    target = np.arange(len(xyz))
    # Union by smallest index, applied until stable (chains are short).
    lo, hi = np.minimum(a, b), np.maximum(a, b)
    for _ in range(4):
        np.minimum.at(target, hi, target[lo])
        target = target[target]
    merged = int((target != np.arange(len(xyz))).sum())
    tris = target[tris].astype(np.uint32)
    ok = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
    xyz, tris = _compact(xyz, tris[ok])
    return xyz, tris, merged


# ------------------------------------------------------------------ main entry

def build(args, tree, threads: int) -> Optional[Dict[str, object]]:
    """Write tree.odm_mesh from the dense scene; None when it cannot."""
    summary: Dict[str, object] = {"method": "openmvs_delaunay_visibility"}
    started = time.time()
    scene, why = find_dense_scene(tree)
    summary["scene_note"] = why
    if not scene:
        log.ODM_WARNING("Delaunay mesh unavailable (%s); using Poisson mesh." % why)
        return None
    depthmaps = os.path.join(tree.openmvs, "depthmaps")
    if not os.path.isdir(depthmaps):
        # The scene stores its image paths relative to the folder the dense
        # step ran in; without it ReconstructMesh cannot open the images.
        log.ODM_WARNING("Delaunay mesh unavailable (dense working folder was removed); using Poisson mesh.")
        return None
    if not io.file_exists(tree.filtered_point_cloud):
        log.ODM_WARNING("Delaunay mesh unavailable (no filtered point cloud); using Poisson mesh.")
        return None

    points = ply_vertex_count(tree.openmvs_model) if io.file_exists(tree.openmvs_model) else 0
    if points <= 0:
        points = ply_vertex_count(tree.filtered_point_cloud)
    available = _available_memory_bytes()
    target = face_target(args, points)
    min_dist = min_point_distance(args)
    summary["min_point_distance_px"] = min_dist
    tiles_needed, vertex_budget = tile_count(points, available, min_dist)

    cloud = _read_vertices_xyz(tree.filtered_point_cloud)
    footprint = _Footprint(cloud)
    rects = _tiles(cloud, tiles_needed)
    summary.update({
        "dense_scene": scene,
        "dense_points": points,
        "available_memory_gb": round(available / 1024 ** 3, 1) if available else None,
        "vertex_budget_per_tile": vertex_budget,
        "tiles": len(rects),
        "target_faces": target,
    })
    log.ODM_INFO(
        "Building 3D mesh (Delaunay + camera visibility): %s dense points, %d tile(s), target %s faces"
        % ("{:,}".format(points), len(rects), "{:,}".format(target))
    )

    attempt_rects = rects
    for attempt in (1, 2):
        result = _mesh_tiles(scene, depthmaps, attempt_rects, cloud, footprint, target, threads, min_dist, tree)
        if result is not None or attempt == 2 or len(attempt_rects) >= MAX_TILES:
            break
        # A tile that ran out of memory: the point-spacing estimate was too
        # optimistic for this site. Mesh it again in twice as many pieces
        # before falling back to the (much worse) Poisson mesh.
        more = min(MAX_TILES, max(2, len(attempt_rects) * 2))
        log.ODM_WARNING("Delaunay mesh failed with %d tile(s); retrying with %d" % (len(attempt_rects), more))
        attempt_rects = _tiles(cloud, more)
    if result is None:
        log.ODM_WARNING("Delaunay mesh failed; using Poisson mesh.")
        return None
    rects = attempt_rects
    summary["tiles"] = len(rects)
    all_xyz, all_tris, all_tile, faces_before = result
    return _finish_mesh(args, tree, summary, started, rects, footprint, all_xyz, all_tris, all_tile, faces_before)


def _mesh_tiles(scene, depthmaps, rects, cloud, footprint, target, threads, min_dist, tree):
    """Run ReconstructMesh per tile; None when any tile fails."""
    all_xyz, all_tris, all_tile, offset = [], [], [], 0
    faces_before = 0
    try:
        for index, rect in enumerate(rects):
            base = os.path.join(tree.odm_meshing, "odm_mesh_delaunay_%02d" % index)
            if len(rects) == 1:
                ply = _run_reconstruct(scene, base, depthmaps, target, threads, min_dist=min_dist)
            else:
                inside = (cloud[:, 0] >= rect[0]) & (cloud[:, 0] < rect[1]) & (cloud[:, 1] >= rect[2]) & (cloud[:, 1] < rect[3])
                share = float(inside.sum()) / max(1, len(cloud))
                roi = base + "_roi.txt"
                _roi_file(roi, rect, cloud[inside] if inside.any() else cloud)
                log.ODM_INFO("3D mesh tile %d/%d (%.0f%% of the points)" % (index + 1, len(rects), share * 100))
                ply = _run_reconstruct(scene, base, depthmaps, target * share * 1.15, threads, roi, min_dist=min_dist)
                _cleanup(roi)
            xyz, tris = _read_mesh(ply)
            _cleanup(ply, base + ".mvs")
            faces_before += len(tris)
            keep = _keep(xyz, tris, footprint, rect)
            if len(rects) == 1 and len(tris) and keep.sum() < 0.5 * len(tris):
                # Losing half the mesh means the footprint is not what we think
                # it is; keep the mesh whole rather than cut it wrongly.
                log.ODM_WARNING("Footprint crop would remove most of the mesh; keeping it whole.")
                keep[:] = True
            xyz, tris = _compact(xyz, tris[keep])
            all_xyz.append(xyz)
            all_tris.append(tris + offset)
            all_tile.append(np.full(len(xyz), index, dtype=np.int32))
            offset += len(xyz)
    except Exception as e:
        log.ODM_WARNING("Delaunay mesh tile run failed (%s)" % str(e))
        return None
    return all_xyz, all_tris, all_tile, faces_before


def _finish_mesh(args, tree, summary, started, rects, footprint, all_xyz, all_tris, all_tile, faces_before):
    xyz = np.concatenate(all_xyz) if all_xyz else np.zeros((0, 3), np.float32)
    tris = np.concatenate(all_tris) if all_tris else np.zeros((0, 3), np.uint32)
    if len(tris) < 1000:
        log.ODM_WARNING("Delaunay mesh has only %s faces; using Poisson mesh." % len(tris))
        return None
    coverage = footprint.coverage(xyz, tris)
    summary["footprint_coverage"] = round(coverage, 3)
    if coverage < MIN_FOOTPRINT_COVERAGE:
        log.ODM_WARNING(
            "Delaunay mesh covers only %.0f%% of the area the dense cloud covers; using Poisson mesh."
            % (coverage * 100))
        return None
    if len(rects) > 1:
        try:
            xyz, tris, welded = _weld_seams(xyz, tris, np.concatenate(all_tile))
            summary["seam_vertices_welded"] = welded
        except Exception as e:
            log.ODM_WARNING("Could not weld the mesh tiles together: %s" % str(e))
    _write_mesh(tree.odm_mesh, xyz, tris)
    summary.update({
        "faces_before_crop": int(faces_before),
        "faces": int(len(tris)),
        "vertices": int(len(xyz)),
        "seconds": round(time.time() - started, 1),
    })
    log.ODM_INFO("3D mesh: %s faces, %s vertices (%.0fs)" % (
        "{:,}".format(len(tris)), "{:,}".format(len(xyz)), summary["seconds"]))
    return summary


def ply_face_count(path: str) -> int:
    counts, _, _, _ = _ply_header(path)
    return int(counts.get("face", 0))


def write_summary(tree, summary: Dict[str, object]) -> None:
    try:
        with open(os.path.join(tree.odm_meshing, "mesh_summary.json"), "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2, default=str)
    except Exception as e:
        log.ODM_WARNING("Cannot write mesh summary: %s" % str(e))
