# Parallax3D — Reconstruction algorithms (`backend/algo`)

**This is the place to improve 2D / 3D mapping quality.**

Do **not** start in `backend/mapping/algorithm` (that folder is only a thin adapter).  
Do **not** start in `frontend/` for reconstruction math.

Full path:

```
backend\algo
```

---

## What runs when you click Process?

```
Images (+ geo.txt)
        │
        ▼
   ┌──────── algo/3d ────────┐
   │ 1. opensfm      sparse  │
   │ 2. openmvs      dense   │  (skipped if Fast orthophoto)
   │ 3. filterpoints         │
   │ 4. meshing              │
   │ 5. texturing            │
   │ 6. georeferencing       │
   └────────────┬────────────┘
                │
   ┌──────── algo/2d ────────┐
   │ 7. dem          DSM/DTM │
   │ 8. orthophoto   map     │
   └─────────────────────────┘
```

Pipeline order is wired in `backend/stages/odm_app.py`.  
The **logic** for each step lives here under `algo/`.

---

## Folder map

### `algo/3d/` — 3D reconstruction

| File | What it creates | When to edit |
|------|-----------------|--------------|
| `opensfm.py` | Cameras, sparse points, matches | Poor camera alignment, missing images in model, weak sparse cloud |
| `openmvs.py` | Dense point cloud | Thin / noisy dense cloud (with Fast orthophoto **OFF**) |
| `filterpoints.py` | Cleaned point cloud | Too many outliers or over-filtered points |
| `meshing.py` | 3D / 2.5D mesh | Holes, spikes, wrong mesh density |
| `texturing.py` | Textured model | Blurry / stretched textures |
| `georeferencing.py` | Georeferenced `.laz`, bounds | Wrong real-world placement of the cloud |

### `algo/2d/` — 2D map products

| File | What it creates | When to edit |
|------|-----------------|--------------|
| `dem.py` | DSM / DTM (height maps) | DEM crashes, holes, wrong resolution |
| `orthophoto.py` | Orthophoto (top-down map) | Blurry ortho, seams, missing coverage |

---

## Quick “I want better X → edit Y”

| I want better… | Edit this file |
|----------------|----------------|
| Sparse 3D / cameras | `3d/opensfm.py` |
| Dense point cloud | `3d/openmvs.py` |
| Mesh | `3d/meshing.py` |
| Texture | `3d/texturing.py` |
| Georeferenced LAZ | `3d/georeferencing.py` |
| DEM (DSM/DTM) | `2d/dem.py` |
| Orthophoto | `2d/orthophoto.py` |

Related **settings** (quality knobs from the UI / CLI) live in `backend/opendm/config.py` and OpenSfM config building in `backend/opendm/osfm.py`. Change those when you only need parameter defaults — change `algo/` when you change **stage behavior**.

---

## What you should NOT edit for algo work

| Path | Role |
|------|------|
| `backend/mapping/algorithm/` | App adapter only (runner / bridge) — **not** the reconstruction code |
| `frontend/` | UI |
| `backend/api/` | HTTP / desktop API |
| `backend/geotag/`, `backend/gnss/` | GPS tagging **before** mapping |
| `backend/stages/*.py` (for these steps) | Thin **shims** that re-export from `algo/` — keep them; put real changes in `algo/` |
| `backend/SuperBuild/` | C++ binaries (OpenSfM / OpenMVS engines) |

Shared Python helpers used by stages still live under `backend/opendm/` (e.g. DEM helpers). Prefer changing `algo/2d/dem.py` first; go into `opendm/dem/` only if you need shared library behavior.

---

## Rules for contributors

1. Put reconstruction changes in **`algo/3d`** or **`algo/2d`** only.  
2. Do not copy logic back into `stages/` — those files must stay one-line shims.  
3. After changes, restart the desktop app (`Parallax3D.bat`) so Python reloads modules.  
4. Test on a small tagged dataset (`…_tagged` with `geo.txt`) before a full flight.

---

## Example

- Orthophoto looks bad → open `algo/2d/orthophoto.py`  
- Dense cloud too sparse → open `algo/3d/openmvs.py` (and ensure Fast orthophoto is OFF)  
- Only 30/50 cameras reconstruct → open `algo/3d/opensfm.py`
