# Parallax3D architecture

Parallax3D is a Windows desktop app made of three layers: a React interface, a FastAPI backend, and the processing engines that do the photogrammetry. Everything runs on the user's PC.

```mermaid
flowchart TB
    subgraph UI["Desktop window (WebView2)"]
        FE["frontend/ - React + TypeScript<br/>projects, photos, geotagging, GCPs,<br/>live processing view, 2D/3D viewers, results"]
    end

    subgraph API["backend/api - FastAPI server"]
        SRV["server.py<br/>projects, images, processing, products, viewer tiles"]
        AUTH["auth_gate + update_check<br/>sign-in, approval, mandatory update rule"]
    end

    subgraph PREP["Before processing"]
        GEO["geotag + gnss<br/>PPK with RTKLIB, clicks.csv, trajectory matching"]
        COORD["coord_engine<br/>CRS and height system, geoid grids"]
        GCP["GCP import, marking,<br/>gcp_meter quality"]
        PLAN["planner + brain<br/>safe settings for this PC and dataset"]
    end

    subgraph RUN["pipelines - launcher and process runner"]
        LAUNCH["_legacy_launcher.py<br/>builds the run command, quality presets"]
        GE["general_engine<br/>CPU / CUDA / OpenCL selection and GPU workers"]
    end

    subgraph ENG["Processing engines"]
        NAT["native_engine (Parallax3D)<br/>SfM on pycolmap, own dense matching,<br/>fusion, DSM/DTM, orthophoto, mesh, report"]
        ODM["opendm + stages (from OpenDroneMap)<br/>OpenSfM, OpenMVS, mvs-texturing,<br/>PoissonRecon, odm_orthophoto"]
    end

    OUT["Project folder<br/>point cloud, mesh, DSM/DTM, orthomosaic,<br/>contours, quality report"]

    FE <--> SRV
    SRV --> AUTH
    SRV --> GEO & COORD & GCP & PLAN
    SRV --> LAUNCH
    LAUNCH --> GE
    LAUNCH --> NAT
    NAT -. "mesh texturing, shared helpers" .-> ODM
    NAT --> OUT
    ODM --> OUT
    OUT --> SRV
```

## Layers

| Layer | Folder | Role |
| --- | --- | --- |
| Interface | `frontend/src` | Screens for projects, photos, geotagging, GCPs, processing and results. Talks to the backend over HTTP on localhost. |
| Desktop shell | `backend/api/desktop_app.py`, `Parallax3D.bat` | Starts the backend and opens the interface in a WebView2 window. |
| API | `backend/api` | FastAPI endpoints: projects, images, processing control, live progress, products, map tiles, 3D viewer data, GCPs. |
| Accounts and updates | `backend/auth_gate`, `backend/update_check`, `backend/licensing` | Sign-in and approval through the Parallax3D account service, photo limits per account, and the update check. |
| Geotagging | `backend/geotag`, `backend/gnss` | Matches photos to GNSS events and trajectories; runs PPK with RTKLIB. |
| Coordinates | `backend/coord_engine`, `backend/data/geoid` | Detects the coordinate and height system; converts heights with EGM96 / EGM2008. |
| Ground control | `backend/api/gcps.py`, `backend/gcp_meter`, `backend/georef_check` | GCP import, marking, quality meter, and georeferencing checks. |
| Planning | `backend/planner`, `backend/brain` | Reads the PC's resources and the dataset, and chooses safe settings. |
| Launch | `backend/pipelines` | Builds the processing command for the chosen quality preset and runs it as a separate process. |
| Compute | `backend/general_engine` | Detects CPU, NVIDIA CUDA and Intel/AMD OpenCL devices and runs GPU workers where they help. |
| Native engine | `backend/native_engine` | Parallax3D's own processing path (see below). |
| ODM engine | `backend/opendm`, `backend/stages`, `backend/algo`, `backend/SuperBuild` | The OpenDroneMap pipeline and native tools. Parts of it are still used by the native engine, for example mesh texturing. |
| Packaging | `packaging/windows` | Inno Setup scripts for the Windows installer. |

## Native engine steps

| Step | File | What it does |
| --- | --- | --- |
| Structure from motion | `sfm.py`, `camera_prior.py`, `camera_db.json` | Features, matching and bundle adjustment with pycolmap; camera calibration starts from values learned on earlier projects; GPS as a weak prior, GCPs as strong constraints. |
| Dense matching | `dense.py`, `gpu_sgm.py` | Rectifies photo pairs and runs semi-global matching; chooses stereo partners to cover each photo. |
| Fusion | `fuse.py` | Merges depth maps into one point cloud with a cross-view check. |
| Elevation | `dem.py` | DSM (top surface) and DTM (ground filter). |
| Orthophoto | `ortho.py` | True orthophoto: visibility check, most-vertical view, seam optimisation, exposure balancing, multiband blending. |
| Point cloud export | `cloud.py` | LAZ in the map CRS and PLY for the viewer. |
| Mesh | `mesh.py`, `mesh_odm.py` | Textured 2.5D mesh, or Poisson + mvs-texturing. |
| Contours and report | `contours.py`, `report.py`, `quality.py` | Contour lines and the PDF quality report. |

## Processing flow

1. The user creates a project and adds photos. `coord_engine` reads their coordinate and height system.
2. Optional: geotagging with PPK (`gnss`, `geotag`) and GCP import and marking.
3. The user picks a quality preset. `planner` checks the PC's memory and cores.
4. `pipelines` starts the native engine as a separate process. Progress lines go to the log, and the interface turns each step green only when the engine reports it finished.
5. Results land in the project folder; the API serves them to the 2D and 3D viewers and the Results screen.
