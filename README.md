<p align="center"><img src="logo.png" width="96" alt="Parallax3D logo"></p>

<h1 align="center">Parallax3D</h1>

<p align="center"><b>Drone photogrammetry for Windows.</b><br>
Turn overlapping drone photos into point clouds, 3D models, DSM / DTM, orthomosaics, contours and a quality report, on your own PC.</p>

<p align="center">
  <a href="https://github.com/droneparallax3d/Parallax3D/releases/latest"><img alt="Latest release" src="https://img.shields.io/github/v/release/droneparallax3d/Parallax3D"></a>
  <a href="https://droneparallax3d.github.io/Parallax3D/"><img alt="Website" src="https://img.shields.io/badge/website-droneparallax3d.github.io%2FParallax3D-0a47e6"></a>
  <a href="LICENSE"><img alt="License: AGPL-3.0-or-later" src="https://img.shields.io/badge/license-AGPL--3.0--or--later-blue"></a>
  <img alt="Platform: Windows 10/11 64-bit" src="https://img.shields.io/badge/platform-Windows%2010%20%7C%2011%20(64--bit)-lightgrey">
</p>

<br>

<p align="center">
  <a href="https://github.com/droneparallax3d/Parallax3D/releases/latest/download/Parallax3D_v1.1.0.exe">
    <img src="https://img.shields.io/badge/%E2%AC%87%20Download%20for%20Windows-Parallax3D%20v1.1.0-0a47e6?style=for-the-badge&logo=windows&logoColor=white" height="64" alt="Download Parallax3D for Windows">
  </a>
</p>

<p align="center">
  <b><a href="https://github.com/droneparallax3d/Parallax3D/releases/latest/download/Parallax3D_v1.1.0.exe">Parallax3D_v1.1.0.exe</a></b> · Windows 10 / 11 (64-bit) · about 860 MB<br>
  <a href="https://github.com/droneparallax3d/Parallax3D/releases/latest/download/Parallax3D_User_Manual_v1.1.0.pdf">User manual (PDF)</a> · <a href="https://github.com/droneparallax3d/Parallax3D/releases/latest">All downloads</a> · <a href="https://droneparallax3d.github.io/Parallax3D/">Website</a>
</p>

<p align="center"><sub>Download, run the installer, open Parallax3D and create your account. You do not need the source code below to use the app.</sub></p>

<br>

<p align="center">Developed by the <b>Parallax3D Team, IIT Roorkee</b>.</p>

---

## Contents

- [Download](#download)
- [What Parallax3D does](#what-parallax3d-does)
- [Key features](#key-features)
- [System requirements](#system-requirements)
- [Quick start](#quick-start)
- [Quality presets](#quality-presets)
- [Documentation](#documentation)
- [What the Parallax3D Team built](#what-the-parallax3d-team-built)
- [Built on open-source software](#built-on-open-source-software)
- [Building from source](#building-from-source)
- [Repository layout](#repository-layout)
- [Accounts and privacy](#accounts-and-privacy)
- [Contributing](#contributing)
- [Something missing?](#something-missing)
- [License](#license)
- [Disclaimer](#disclaimer)
- [Contact](#contact)

## Download

Get the latest version from the **[Releases page](https://github.com/droneparallax3d/Parallax3D/releases/latest)**. Each release has two files under **Assets**:

| File | What it is |
| --- | --- |
| `Parallax3D_vX.Y.Z.exe` | Windows installer |
| User manual (PDF) | Step-by-step guide: install, account, first project, results |

Every installer is built from the source code tagged with the same version in this repository.

## What Parallax3D does

| Output | Format |
| --- | --- |
| Dense point cloud | LAZ, PLY |
| 3D mesh and textured model | PLY, OBJ |
| Digital surface and terrain models (DSM, DTM) | GeoTIFF |
| Orthomosaic | GeoTIFF, KMZ |
| Contours | GeoJSON |
| Quality report | PDF |

All processing runs on your computer. Photos are not uploaded, and the original image files and their EXIF data are never changed.

## Key features

- **Positioning for survey work:** photo GPS from EXIF, GNSS PPK (base and rover logs, with optional `clicks.csv` camera event logs) and ground control points (GCPs).
- **GCP workflow:** import GCPs, mark them on the raw photos with a mark-quality meter, and reprocess quickly. GPS is used as a weak prior and GCPs as strong constraints.
- **Height and coordinate systems:** detects ellipsoidal or geoid heights and converts with EGM96 / EGM2008.
- **Quality report:** camera calibration, reprojection error, GSD, GCP and GPS residuals, and the reason for any photo that could not be placed.
- **Four quality presets**, from a quick field check to maximum detail.
- **Hardware-aware:** detects NVIDIA (CUDA) and Intel / AMD (OpenCL) GPUs, uses them where supported, and falls back to the CPU.
- **Desktop interface:** live step-by-step processing view, 2D and 3D viewers, and projects you can reopen.

## System requirements

| | Minimum / recommended |
| --- | --- |
| Operating system | Windows 10 or 11, 64-bit |
| CPU and memory | More cores and RAM make every step faster; higher presets need much more RAM and time |
| Graphics | Optional. An NVIDIA GPU speeds up keypoints and matching. Intel / AMD graphics are used by some Parallax3D workers only |
| Photos | JPG or TIFF, about 75 % forward and 60 % side overlap |
| Ground control | At least 3 GCPs to georeference with ground control; 4 or more is better |

## Quick start

1. Download and run the installer from the [Releases page](https://github.com/droneparallax3d/Parallax3D/releases/latest).
2. Open Parallax3D, create an account and wait for approval.
3. Create a project and add your photos.
4. Optional: geotag with GNSS PPK, and import or mark GCPs.
5. Choose a quality preset and start processing.
6. Open the results in the 2D / 3D viewers or in the project's output folder.

The user manual (PDF, on the Releases page) and the [user guide](docs/USER_GUIDE.md) explain each step.

## Quality presets

| Preset | Keypoints per photo (max) | Mesh faces | Use it for |
| --- | --- | --- | --- |
| **Low** | 20,000 | 1 M | Quick check in the field |
| **Balanced** | 30,000 | 2 M | Everyday maps, fast turnaround |
| **High** | 65,000 | 3 M | Survey deliverables, GCP projects |
| **Ultra High** | 80,000 | 6 M | Maximum detail when time does not matter |

Each step up takes considerably more time. All values and a measured example are in the [user guide](docs/USER_GUIDE.md#choosing-a-quality-preset).

## Documentation

| Document | Contents |
| --- | --- |
| [User guide](docs/USER_GUIDE.md) | Install, first project, presets, GPU / CPU, output folders, GCPs, troubleshooting |
| [Architecture](docs/ARCHITECTURE.md) | How the interface, backend and processing engines fit together |
| [Versioning and releases](docs/VERSIONING.md) | Version numbers, branches, tags and release steps |
| [Changelog](CHANGELOG.md) | What changed in each version |
| [Contributing](CONTRIBUTING.md) | Reporting problems and sending changes |
| [Third-party notices](licenses/THIRD_PARTY_NOTICES.txt) | Every open-source component, its authors and its license |

## What the Parallax3D Team built

Parallax3D started from [OpenDroneMap](https://github.com/OpenDroneMap/ODM) and builds a complete desktop application on top of it. The main parts written by the Parallax3D Team:

| Area | Folders |
| --- | --- |
| Desktop app: React interface, FastAPI backend, viewers, projects | `frontend/`, `backend/api/` |
| Native processing engine on COLMAP: dense matching, depth fusion, DSM / DTM, orthophoto, textured mesh | `backend/native_engine/` |
| GNSS PPK geotagging with RTKLIB, camera event logs and trajectory matching | `backend/gnss/`, `backend/geotag/` |
| Coordinate and height systems | `backend/coord_engine/`, `backend/opendm/height_datum.py` |
| GCP import, marking and mark-quality meter | `backend/api/gcps.py`, `backend/gcp_meter/` |
| Quality report and diagnostics | `backend/opendm/parallax_report.py`, `backend/opendm/*_diagnostics.py` |
| Hardware detection and GPU workers | `backend/general_engine/`, `backend/planner/` |
| Accounts, approval and updates | `backend/auth_gate/`, `backend/update_check/` |

## Built on open-source software

Parallax3D would not exist without these projects. We thank their authors and communities.

| Project | License | Used for |
| --- | --- | --- |
| [OpenDroneMap (ODM)](https://github.com/OpenDroneMap/ODM) | AGPL-3.0 | Processing pipeline (`backend/opendm`, `backend/stages`, `backend/algo`, `backend/SuperBuild`) |
| [OpenSfM (ODM fork)](https://github.com/OpenDroneMap/OpenSfM) | AGPL-3.0 (original BSD-2-Clause) | Structure from motion |
| [OpenMVS](https://github.com/cdcseacave/openMVS) | AGPL-3.0 | Dense reconstruction, mesh and texture |
| [COLMAP / pycolmap](https://github.com/colmap/colmap) | BSD-3-Clause | Native engine structure from motion |
| [RTKLIB demo5](https://github.com/rtklibexplorer/RTKLIB) | BSD-2-Clause | GNSS PPK processing |
| GDAL, PDAL, PROJ, OpenCV, Ceres Solver, Eigen, React, three.js and others | Various | See the full list |

Files that come from OpenDroneMap keep a header that says so, and files we changed are marked as changed. The complete list of components, authors and licenses is in [licenses/THIRD_PARTY_NOTICES.txt](licenses/THIRD_PARTY_NOTICES.txt), with license texts in [licenses/third_party/](licenses/third_party/). See also [NOTICE](NOTICE).

Parallax3D is not an official product of OpenDroneMap.

## Building from source

Requirements: Windows 10 / 11, Python 3.12, Node.js 20 or newer, Visual Studio 2022 Build Tools.

1. Build the native tools: `cd backend` then `python configure.py build` (builds `SuperBuild`; this takes several hours).
2. Create the backend virtual environment and install `backend/requirements.txt`.
3. Download the third-party files that are not stored in this repository:
   `backend\venv\Scripts\python.exe tools\fetch_third_party.py`
   (RTKLIB, IGS antenna file, EGM2008 geoid grid, native-engine libraries).
4. Build the interface: `cd frontend`, `npm ci`, `npm run build`.
5. Start the app: `Parallax3D.bat`.
6. Optional, to build the installer: `packaging\windows\2----build_updated_installer.bat`.

## Repository layout

| Folder | Contents |
| --- | --- |
| `backend/` | Python backend: API, processing engines, geotagging, GCPs, accounts |
| `backend/SuperBuild/` | Build recipes for the native tools (OpenSfM, OpenMVS, PDAL, GDAL, ...) |
| `frontend/` | React + TypeScript interface (Vite) |
| `packaging/windows/` | Inno Setup installer scripts |
| `docs/` | User guide, architecture, versioning |
| `tools/` | Developer utilities |
| `licenses/` | Third-party notices and license texts |

## Accounts and privacy

The official build signs users in with a Parallax3D account (Individual or Organisation) and checks for updates. Approved users first update to the latest version and accept the current Terms. The account service is run by the Parallax3D Team and is not part of this repository. Your photos and results stay on your PC.

## Contributing

Bug reports, fixes and improvements are welcome. Please read [CONTRIBUTING.md](CONTRIBUTING.md). By sending a pull request you agree that your contribution is licensed under the AGPL-3.0-or-later.

## Something missing?

We have tried to make this release complete and to credit every project correctly. If you feel something is missing or wrong (a credit, a license, a source file, a step in the documentation), please feel free to bring it to our notice: open an [issue](https://github.com/droneparallax3d/Parallax3D/issues) or write to droneparallax3d@gmail.com. We will look into it and fix it.

## License

Copyright (C) 2026 Parallax3D Team, IIT Roorkee.

Parallax3D is free software: you can redistribute it and/or modify it under the terms of the **GNU Affero General Public License, version 3 or (at your option) any later version**, as published by the Free Software Foundation. See [LICENSE](LICENSE).

Parallax3D is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public License for details.

Third-party components keep their own copyright and licenses (see [licenses/](licenses/)). The Parallax3D name and logo are not licensed under the AGPL. Product names such as DJI, Sony and Apple are trademarks of their owners and are used only to describe compatibility.

## Disclaimer

- Outputs are not certified survey results. Verify them, for example with check points, before you rely on them.
- Large projects can take many hours, depending on the PC, the number of photos and the preset.
- Follow the drone and aviation rules where you fly.

## Contact

**Parallax3D Team, IIT Roorkee** · droneparallax3d@gmail.com
