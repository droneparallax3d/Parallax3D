<p align="center"><img src="logo.png" width="96" alt="Parallax3D logo"></p>

<h1 align="center">Parallax3D</h1>

<p align="center"><b>Drone photogrammetry for Windows.</b><br>
Overlapping photos in; point cloud, 3D model, DSM / DTM, orthomosaic, contours and a quality report out. Everything runs on your own PC.</p>

<p align="center">
  <a href="LICENSE"><img alt="License: AGPL-3.0-or-later" src="https://img.shields.io/badge/license-AGPL--3.0--or--later-blue"></a>
  <img alt="Platform: Windows 10/11 64-bit" src="https://img.shields.io/badge/platform-Windows%2010%20%7C%2011-lightgrey">
  <img alt="Version 1.1.0" src="https://img.shields.io/badge/version-1.1.0-green">
</p>

<p align="center">Developed by the Parallax3D Team, IIT Roorkee.</p>

---

## Contents

- [What it does](#what-it-does)
- [Highlights](#highlights)
- [Download and install](#download-and-install)
- [System requirements](#system-requirements)
- [Quality presets](#quality-presets)
- [Documentation](#documentation)
- [What Parallax3D adds](#what-parallax3d-adds)
- [Built on open-source software](#built-on-open-source-software)
- [Repository layout](#repository-layout)
- [Building from source](#building-from-source-windows)
- [Accounts](#accounts)
- [Contributing](#contributing)
- [License](#license)
- [Important notes](#important-notes)
- [Contact](#contact)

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

Every step runs on the user's computer. Photos are never uploaded, copied or changed (image files and their EXIF stay untouched).

## Highlights

- **Survey positioning.** GPS from photo EXIF, GNSS PPK (base + rover logs, optional `clicks.csv` camera event log) and ground control points (GCPs).
- **GPS as a weak prior, GCPs as strong constraints** in the adjustment, with GPS and GCP residuals reported separately.
- **Quality report.** Calibration, reprojection error, GSD, GCP and GPS residuals, and the reason for any photo that could not be placed.
- **Four quality presets** from a quick field check to maximum detail.
- **Hardware-aware.** Detects NVIDIA CUDA and Intel / AMD OpenCL GPUs, uses GPU workers where they help, and falls back to the CPU.
- **Live processing view** step by step, 2D and 3D viewers, and project sessions you can reopen.

## Download and install

Most users do not need the source code.

1. Download the installer from the [latest release](https://github.com/droneparallax3d/Parallax3D/releases/latest).
2. Run it and follow the steps.
3. Start Parallax3D, create an account and wait for approval.
4. Keep the app updated. New versions and updated Terms are shown when you open it.

The [user guide](docs/USER_GUIDE.md) walks through download, install, account and your first dataset.

## System requirements

- Windows 10 or 11, 64-bit.
- More CPU cores and RAM make every step faster. Higher presets need much more RAM and time.
- An NVIDIA GPU (CUDA) speeds up keypoints and matching. Intel and AMD graphics are used only by some Parallax3D workers; on those PCs matching runs in parallel CPU processes.
- Photos (JPG / TIFF) with about 75 % forward and 60 % side overlap give the best results.
- At least 3 GCPs are needed to georeference with ground control; 4 or more is better.

## Quality presets

| Preset | Keypoints per photo (max) | Mesh faces | Use it for |
| --- | --- | --- | --- |
| **Low** | 20,000 | 1 M | Quick check in the field |
| **Balanced** | 30,000 | 2 M | Everyday maps, fast turnaround |
| **High** | 65,000 | 3 M | Survey deliverables, GCP projects |
| **Ultra High** | 80,000 | 6 M | Maximum detail when time does not matter |

Each step up costs a lot more time. See the [user guide](docs/USER_GUIDE.md#choosing-a-quality-preset) for all values and a measured example.

## Documentation

| Document | What it covers |
| --- | --- |
| [User guide](docs/USER_GUIDE.md) | Install, first project, presets, GPU / CPU, output folders, GCPs, troubleshooting |
| [Architecture](docs/ARCHITECTURE.md) | How the interface, backend and processing engines fit together |
| [Contributing](CONTRIBUTING.md) | Reporting problems and sending changes |
| [Changelog](CHANGELOG.md) | What changed in each version |
| [Versioning and releases](docs/VERSIONING.md) | Version numbers, branches, tags and the release steps |
| [Third-party notices](licenses/THIRD_PARTY_NOTICES.txt) | Every open-source component, its license and its authors |

## What Parallax3D adds

Parallax3D started from [OpenDroneMap](https://github.com/OpenDroneMap/ODM) and builds a complete desktop product on top of it. The main parts written by the Parallax3D team:

- **Native processing engine** (`backend/native_engine`): structure from motion on COLMAP (pycolmap) with camera-calibration priors learned from earlier projects, our own rectification and semi-global matching for dense depth, multi-view depth fusion, DSM / DTM, a true orthophoto with seam optimisation and exposure balancing, and a textured 2.5D mesh.
- **GNSS PPK geotagging** (`backend/gnss`, `backend/geotag`): RINEX and UBX conversion, base-station handling, kinematic PPK with RTKLIB, camera event logs (`clicks.csv`) and trajectory matching, so each photo gets an accurate position.
- **Coordinate and height systems** (`backend/coord_engine`, `opendm/height_datum.py`): detects ellipsoidal or geoid heights and converts with EGM96 / EGM2008 grids.
- **Ground control points** (`backend/api/gcps.py`, `backend/gcp_meter`, `native_engine/gcp_*`): import, marking on raw photos, a mark-quality meter, and fast reprocessing.
- **Quality report and diagnostics** (`opendm/parallax_report.py`, `*_diagnostics.py`, `opendm/gps_residuals.py`): calibration, reprojection error, GCP and GPS residuals, GSD, and reasons for any photo that could not be placed.
- **Hardware-aware processing** (`backend/general_engine`, `backend/planner`): GPU detection, GPU workers where they help, and safe settings for the PC's memory and cores.
- **Accounts and updates** (`backend/auth_gate`, `backend/update_check`): Individual and Organisation accounts, approval, and a rule that approved users first update to the latest version and accept the current Terms.
- **Desktop app** (`frontend`, `backend/api`): React interface with a live processing view, 2D / 3D viewers, quality presets and project sessions, served by a FastAPI backend in a WebView2 window.

## Built on open-source software

Parallax3D would not exist without these projects. Thank you to their authors and communities.

| Project | License | Used for |
| --- | --- | --- |
| [OpenDroneMap (ODM)](https://github.com/OpenDroneMap/ODM) | AGPL-3.0 | Processing pipeline: `backend/opendm`, `backend/stages`, `backend/run.py` |
| [OpenSfM (ODM fork)](https://github.com/OpenDroneMap/OpenSfM) | AGPL-3.0 (original BSD-2-Clause) | Structure from motion |
| [OpenMVS](https://github.com/cdcseacave/openMVS) | AGPL-3.0 | Dense reconstruction, mesh and texture |
| [COLMAP / pycolmap](https://github.com/colmap/colmap) | BSD-3-Clause | Native engine, structure from motion |
| [RTKLIB demo5](https://github.com/rtklibexplorer/RTKLIB) | BSD-2-Clause | GNSS PPK |
| GDAL, PDAL, PROJ, OpenCV, Ceres Solver, Eigen and others | Various | See the full list |

Files taken from ODM carry their original header, and files we changed are marked as changed. The complete list with license texts is in [licenses/THIRD_PARTY_NOTICES.txt](licenses/THIRD_PARTY_NOTICES.txt) and `licenses/third_party/`.

Parallax3D is not an official product of OpenDroneMap.

## Repository layout

| Folder | Contents |
| --- | --- |
| `backend/` | Python backend: API, processing engines, geotagging, GCPs, accounts |
| `backend/SuperBuild/` | Build recipes for the native tools (OpenSfM, OpenMVS, PDAL, GDAL, ...) |
| `frontend/` | React + TypeScript user interface (Vite) |
| `packaging/windows/` | Inno Setup installer scripts |
| `docs/` | User guide and architecture |
| `tools/` | Developer utilities, including `fetch_third_party.py` |
| `licenses/` | Third-party notices and license texts |

## Building from source (Windows)

1. Install Python 3.12, Node.js 20+ and Visual Studio 2022 Build Tools.
2. Build the native tools: `cd backend`, then `python configure.py build` (builds `SuperBuild`; takes a few hours).
3. Create the backend virtual environment and install `backend/requirements.txt`.
4. Download the third-party files that are not stored here: `backend\venv\Scripts\python.exe tools\fetch_third_party.py` (RTKLIB, IGS antenna file, EGM2008 geoid, native-engine libraries).
5. Build the interface: `cd frontend`, `npm ci`, `npm run build`.
6. Start the app: `Parallax3D.bat`.

Installers are published on the [Releases](https://github.com/droneparallax3d/Parallax3D/releases) page. Each installer is built from the matching tagged source in this repository.

## Accounts

The official build signs users in with a Parallax3D account (`backend/auth_gate`) and checks for updates (`backend/update_check`). The account service and its server are run by the Parallax3D team and are not part of this repository.

## Contributing

Bug reports, fixes and improvements are welcome. Please read [CONTRIBUTING.md](CONTRIBUTING.md) first. By sending a pull request you agree that your contribution is licensed under the AGPL-3.0-or-later.

## License

Parallax3D is free software: you can redistribute it and/or modify it under the terms of the **GNU Affero General Public License, version 3 or later**, as published by the Free Software Foundation. See [LICENSE](LICENSE).

Parallax3D is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.

Third-party components keep their own licenses (see [licenses/](licenses/)).

The Parallax3D name and logo are not licensed under the AGPL. Product names such as DJI, Sony, Apple and Ideaforge are trademarks of their owners and are used only to describe compatibility.

## Important notes

- **Check your results.** Outputs are not certified survey results. Verify them, for example with check points, before you rely on them.
- **Processing takes time.** Big projects can take many hours, depending on your PC, the number of photos and the preset.
- **Fly legally.** Follow the drone and aviation rules where you fly.

## Contact

droneparallax3d@gmail.com
