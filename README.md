<p align="center"><img src="logo.png" width="96" alt="Parallax3D logo"></p>

<h1 align="center">Parallax3D</h1>

<p align="center">Drone photogrammetry for Windows: from overlapping photos to survey-ready maps and 3D models, on your own PC.</p>

<p align="center">
Developed by the Parallax3D Team, IIT Roorkee.
</p>

---

## What it does

Parallax3D turns overlapping drone or camera photos into:

| Product | Format |
| --- | --- |
| Dense point cloud | LAZ, PLY |
| 3D mesh and textured model | PLY, OBJ |
| DSM and DTM | GeoTIFF |
| Orthomosaic | GeoTIFF, KMZ |
| Contours | GeoJSON |
| Quality report | PDF |

Every step runs on the user's computer. Photos are never uploaded.

## Download and install

Most users do not need the source code. Download the installer from the [latest release](https://github.com/droneparallax3d/Parallax3D/releases/latest) and follow the [user guide](docs/USER_GUIDE.md): download, install, create an account, process your first dataset.

## What Parallax3D adds

Parallax3D started from [OpenDroneMap](https://github.com/OpenDroneMap/ODM) and builds a complete desktop product on top of it. The main parts written by the Parallax3D team:

- **Native processing engine** (`backend/native_engine`): structure from motion on COLMAP (pycolmap) with camera-calibration priors learned from earlier projects, our own rectification and semi-global matching for dense depth, multi-view depth fusion, DSM/DTM, a true orthophoto with seam optimisation and exposure balancing, and a textured 2.5D mesh.
- **GNSS PPK geotagging** (`backend/gnss`, `backend/geotag`): RINEX and UBX conversion, base-station handling, kinematic PPK with RTKLIB, camera event logs (clicks.csv) and trajectory matching, so each photo gets an accurate position.
- **Coordinate and height systems** (`backend/coord_engine`, `opendm/height_datum.py`): detects ellipsoidal or geoid heights and converts with EGM96 / EGM2008 grids.
- **Ground control points** (`backend/api/gcps.py`, `backend/gcp_meter`, `native_engine/gcp_*`): import, marking on raw photos, a mark-quality meter, and fast reprocessing with GPS as a weak prior and GCPs as strong constraints.
- **Quality report and diagnostics** (`opendm/parallax_report.py`, `*_diagnostics.py`, `opendm/gps_residuals.py`): calibration, reprojection error, GCP and GPS residuals, GSD, and reasons for any photo that could not be placed.
- **Hardware-aware processing** (`backend/general_engine`, `backend/planner`): detects NVIDIA CUDA and Intel/AMD OpenCL GPUs, runs GPU workers where they help, and recommends safe settings for the PC's memory and cores.
- **Accounts** (`backend/auth_gate`, `backend/update_check`): Individual and Organisation accounts, approval, and a rule that approved users first update to the latest version and accept the current Terms.
- **Desktop app** (`frontend`, `backend/api`): React interface with a live, step-by-step processing view, 2D/3D viewers, quality presets (Low, Balanced, High, Ultra High) and project sessions, served by a FastAPI backend in a WebView2 window.

The [architecture guide](docs/ARCHITECTURE.md) shows how these parts fit together.

## Built on

Parallax3D would not exist without these open-source projects. Thank you to their authors.

- [OpenDroneMap](https://github.com/OpenDroneMap/ODM) (AGPL-3.0): processing pipeline in `backend/opendm`, `backend/stages`, `backend/run.py`. Files taken from ODM say so in their header; changed files are marked.
- [OpenSfM, ODM fork](https://github.com/OpenDroneMap/OpenSfM) (AGPL-3.0, original BSD-2) and [OpenMVS](https://github.com/cdcseacave/openMVS) (AGPL-3.0)
- [COLMAP / pycolmap](https://github.com/colmap/colmap) (BSD-3-Clause)
- [RTKLIB demo5](https://github.com/rtklibexplorer/RTKLIB) (BSD-2-Clause)
- GDAL, PDAL, PROJ, OpenCV, Ceres Solver, Eigen and many more

The full list, with licenses, is in [licenses/THIRD_PARTY_NOTICES.txt](licenses/THIRD_PARTY_NOTICES.txt). License texts are in `licenses/third_party/`.

## Repository layout

| Folder | Contents |
| --- | --- |
| `backend/` | Python backend: API, processing engines, geotagging, GCPs, accounts |
| `backend/SuperBuild/` | Build recipes for the native tools (OpenSfM, OpenMVS, PDAL, GDAL, ...) |
| `frontend/` | React + TypeScript user interface (Vite) |
| `packaging/windows/` | Inno Setup installer scripts |
| `tools/` | Developer utilities, including `fetch_third_party.py` |
| `licenses/` | Third-party notices and license texts |

## Building from source (Windows)

1. Install Python 3.12, Node.js 20+ and Visual Studio 2022 Build Tools.
2. Build the native tools: `cd backend`, then `python configure.py build` (builds `SuperBuild`; takes a few hours).
3. Create the backend virtual environment and install `backend/requirements.txt`.
4. Download the third-party files not stored here: `backend\venv\Scripts\python.exe tools\fetch_third_party.py` (RTKLIB, IGS antenna file, EGM2008 geoid, native-engine libraries).
5. Build the interface: `cd frontend`, `npm ci`, `npm run build`.
6. Start the app: `Parallax3D.bat`.

Ready-made installers are on the [Releases](https://github.com/droneparallax3d/Parallax3D/releases) page.

## Accounts

The official build signs users in with a Parallax3D account (`backend/auth_gate`) and checks for updates (`backend/update_check`). The account service and its server are run by the Parallax3D team and are not part of this repository.

## License

Parallax3D is free software: you can redistribute it and/or modify it under the terms of the **GNU Affero General Public License, version 3 or later**, as published by the Free Software Foundation. See [LICENSE](LICENSE).

Parallax3D is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.

Third-party components keep their own licenses (see `licenses/`).

The Parallax3D name and logo are not licensed under the AGPL. Parallax3D is not an official product of OpenDroneMap. Product names such as DJI, Sony, Apple and Ideaforge are trademarks of their owners and are used only to describe compatibility.

## Contact

droneparallax3d@gmail.com
