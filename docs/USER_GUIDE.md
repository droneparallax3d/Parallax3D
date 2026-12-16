<div align="center">

# Parallax3D

**Drone photogrammetry for Windows**

Point clouds · 3D meshes · DSM / DTM · Orthomosaics · Contours · Reports

[**⬇ Download the latest version**](https://github.com/droneparallax3d/Parallax3D/releases/latest)

</div>

---

Parallax3D turns your drone or camera photos (with GPS, PPK or GCP data if you have it) into survey outputs. All processing runs on your own PC. Your photos are never uploaded.

**You need:** Windows 10 or 11 (64-bit) · internet for sign-in and updates · free disk space for your projects. A faster CPU, more RAM, an SSD and a graphics card (Intel, AMD or NVIDIA) make processing faster.

---

## Step 1 · Download

Open the [latest release](https://github.com/droneparallax3d/Parallax3D/releases/latest) and look under **Assets**:

| File | Use it when |
|---|---|
| `Parallax3D_v<version>.exe` | You install Parallax3D on this PC for the first time |
| `Parallax3D_Update_v<version>.exe` | Parallax3D is already installed (the app gives you this link itself) |

## Step 2 · Install

1. Run `Parallax3D_v<version>.exe` (about 1 GB).
2. If Windows shows **"Windows protected your PC"**, click **More info → Run anyway**. Do this only for a file from this page.
3. Keep the folder `C:\Parallax3D`, tick **Create a desktop icon** if you like, and finish.
4. Open **Parallax3D** from the Start menu or the desktop.

> 💡 Save your projects in their own folder, not inside `C:\Parallax3D`. Uninstalling removes the app folder.

## Step 3 · Create your account

1. Click **Create account** and type your email.
2. Type the **6-digit code** we send you. Not there? Check **Spam / Promotions**, or press **Send a new code**.
3. Create a password (at least 6 characters) and add your full name and country. Phone is optional.
4. Choose your use type:
   - **Individual use** — personal, learning, study, hobby and small non-commercial projects (no client work).
   - **Organisation use** — companies, institutes and client work (survey, mapping). Organisation name needed.
5. Accept the **Terms and Conditions** and **Privacy Policy**, then press **Finish**.

## Step 4 · Wait for approval

Every new account is checked by the Parallax3D team, **usually within 24 hours**. You can close the app meanwhile. Open it again later and press **Check again**.

**Your account at a glance**

| | |
|---|---|
| PCs per account | 2 (changing PC? write to us) |
| Photos per dataset | Individual: 300 · Organisation: 7,000 (can change) |
| Offline use | Up to 7 days after the last online check |
| Forgot password | Write to us |

## Step 5 · Keep it updated

- When a new version is out, the app shows **"Update required"** and asks you to install it.
- Close Parallax3D, click **Download**, run the update file and open the app again. Your account and projects stay as they are.
- ⚠ **Install every update when it is announced.** Until you do, Parallax3D will not start new processing jobs, even offline.

---

## Help

Press **Help** in the app (bottom right), or email **droneparallax3d@gmail.com**. We reply within 24 hours.
Please add your account email, the app version (for example `v1.0.0`), what happened, and a screenshot.

| You see | What to do |
|---|---|
| Waiting for approval | Usually up to 24 hours. Press **Check again** later. |
| PC limit reached | Your account is on 2 PCs already. Write to us to free one. |
| Internet needed | Connect to the internet and press **Try again**. |
| Update required | Install the latest update (Step 5). |
| Access removed | Write to us. |

## Good to know

- **Check your results.** They are not certified survey results; verify them (for example with check points) before you rely on them.
- **Processing takes time.** Big projects can take many hours, depending on your PC, the number of photos and the quality you choose.
- **Fly legally.** Follow the drone and aviation rules where you fly.
- **Uninstall:** Settings → Apps → Installed apps → Parallax3D → Uninstall.



<h1 align="center">Parallax3D</h1>

<p align="center">Desktop photogrammetry for drone surveys: photos in, point cloud, 3D model, DSM / DTM, orthomosaic, contours and a quality report out.</p>

---

## Contents

- [What you get](#what-you-get)
- [Before you start](#before-you-start)
- [Start the app](#start-the-app)
- [The workflow in 4 screens](#the-workflow-in-4-screens)
- [Choosing a quality preset](#choosing-a-quality-preset)
- [Minimum processing (fastest usable result)](#minimum-processing-fastest-usable-result)
- [Maximum processing (best quality)](#maximum-processing-best-quality)
- [GPU, CPU and Auto](#gpu-cpu-and-auto)
- [Output folders](#output-folders)
- [GCPs: mark and reprocess](#gcps-mark-and-reprocess)
- [Troubleshooting](#troubleshooting)

---

## What you get

| Product | Format | Where |
|---|---|---|
| Dense point cloud | LAZ / PLY | `2. Dense cloud & mesh/point_cloud/` |
| 3D mesh and textured model | PLY / OBJ (+ MTL, textures) | `2. Dense cloud & mesh/mesh/`, `textured_model/` |
| DSM and DTM | GeoTIFF | `3. DSM & orthomosaic/dsm_dtm/` |
| Orthomosaic | GeoTIFF, KMZ | `3. DSM & orthomosaic/orthomosaic/` |
| Contours | GeoJSON | `3. DSM & orthomosaic/contours/` |
| Quality report | PDF | `3. DSM & orthomosaic/report/` |
| Processing log | TXT | `4. Log console/` |

---

## Before you start

**Photos**

- One folder of drone photos (JPG / TIFF). Photos stay where they are: Parallax3D does not copy them and never changes the image files or their EXIF.
- Overlap of about 75 % forward and 60 % side gives the best results. Less overlap means fewer matched photos and holes in the model.
- Avoid blurred photos and photos of the sky or the take-off ground.

**Positions (optional, but recommended)**

- Photo GPS from EXIF works out of the box.
- For survey accuracy use **GPS-PPK**: base + rover logs (and optionally `clicks.csv`, the camera event log, so each photo is matched to the right trajectory point).
- **GCPs** (ground control points) give the best absolute accuracy. At least **3 GCPs** are needed to georeference; 4 or more is better.

**Computer**

- Windows 10 / 11, 64-bit.
- More CPU cores and RAM make every step faster. Higher presets need much more RAM and time than lower ones (see the table below).
- An NVIDIA GPU (CUDA) speeds up keypoints and matching. Integrated graphics (Intel UHD / Iris) are not used for matching: on those PCs matching runs in parallel CPU worker processes.

---

## Start the app

Double-click **`Parallax3D.bat`**.

On the first run it installs what it needs, builds the interface and opens the Parallax3D window. Close the window to stop the app.

```bat
Parallax3D.bat --rebuild      :: force a rebuild of the interface
```

---

## The workflow in 4 screens

1. **Dashboard** - create or open a project and add the photo folder.
2. **Trajectory** - geotag the photos (EXIF GPS, or GPS-PPK with base / rover logs and `clicks.csv`), import GCPs if you have them.
3. **Process** - pick a preset and outputs in **Processing options**, then **Start**. The screen shows each step live: keypoints, matching (S = first photo to E = last photo, line by line), point cloud, DSM, orthomosaic, mesh, report.
4. **Results** - view the orthomosaic, DSM / DTM, point cloud and 3D model, mark GCPs, open the quality report and export.

---

## Choosing a quality preset

Pick the preset in **Process > Processing options**. Every value below comes from the engine's preset table.

| Preset | Working photo size (camera solve) | Keypoints per photo (max) | Dense photo size | Mesh faces | Extra camera refinements | Use it for |
|---|---|---|---|---|---|---|
| **Low** | 1,600 px | 20,000 | 1,500 px | 1 M | - | Quick check in the field, does the flight work? |
| **Balanced** | 2,000 px | 30,000 | 2,000 px | 2 M | - | Everyday maps, fast turnaround |
| **High** | 3,000 px | 65,000 | 3,000 px | 3 M | Brown lens model, sub-pixel keypoints, GPS in the adjustment, lens centre | Survey deliverables, GCP projects |
| **Ultra High** | 3,500 px | 80,000 | Full resolution | 6 M | Same as High | Maximum detail when time does not matter |

Each step up costs a lot more time. Example (measured): 94 photos, 24 MP, **High**, 24-thread CPU, 32 GB RAM, no NVIDIA GPU: **about 46 minutes** in total (initial processing 12 min, dense cloud and maps 19 min, 3D model and report 15 min).

---

## Minimum processing (fastest usable result)

Use this to check a flight quickly or when the PC is slow.

1. **Trajectory** - EXIF GPS is enough. Skip PPK and GCPs for a first look.
2. **Process > Processing options**
   - Preset: **Low** (or **Balanced** if the map must be usable).
   - **Steps**: keep *1. Initial processing* and *2. Dense cloud*. Keep *3. DSM & orthomosaic* only if you need the map.
   - **Outputs**: switch off what you do not need: *3D mesh / textured model* and *contours* take the most extra time.
   - Keypoint scale: **Rapid** (smaller photos for the camera solve).
3. **Start**. Watch the Process screen: if most photos are matched (green) and the camera path is complete, the flight is good.
4. Later you can run again with a higher preset. A new preset processes the project again from the start.

**Expect:** a usable orthomosaic and DSM for viewing, lower detail, no survey-grade accuracy without PPK / GCPs.

## Maximum processing (best quality)

Use this for final survey deliverables.

> **Note: GPS-PPK is in beta.**
> The GPS-PPK screen is still being tested and may change. For now, process with the photos' own GPS (EXIF) and GCPs. Full GPS-PPK support will come in a later release.
---

1. **Trajectory**
   - Geotag with **GPS-PPK** (base + rover logs). Add `clicks.csv` when the camera logs events.
   - Import the **GCP file** and check the coordinate system and height system (ellipsoidal or geoid) match your survey.
2. **Process > Processing options**
   - Preset: **High** (recommended) or **Ultra High** (more detail, much longer).
   - **Steps**: all three ticked.
   - **Outputs**: point cloud, mesh, textured model, DSM, DTM, orthomosaic, contours, report.
   - Keypoint scale: **Full**.
   - Leave the matching settings on **Aerial** (flight-line pairs from the first to the last photo).
3. **Start** and let it finish.
4. **Results > GCP marking** - mark every GCP in at least 3 photos (the panel lists all photos that see the point and asks for more marks when needed), then **Reprocess**. Only the GCP correction is applied: the camera solve and depth maps are kept, so this is much faster than the first run.
5. Open the **Quality report** and check: cameras calibrated (all photos), reprojection error, GCP RMS, and the GSD.

**Expect:** the most detailed point cloud, mesh and orthomosaic, with GCP-level accuracy.

---

## GPU, CPU and Auto

The **Auto / GPU / CPU** switch is at the top right.

| Hardware | Keypoints | Matching | Other steps |
|---|---|---|---|
| NVIDIA GPU (CUDA) | GPU | GPU | CPU, plus GPU helpers where available |
| AMD / discrete OpenCL GPU | CPU | GPU (OpenCL) | CPU |
| Intel integrated graphics or no GPU | CPU | CPU worker processes | CPU |

**Processing options > Resources** sets how much RAM and how many CPU threads a run may use.

---

## Output folders

```
<project>/
├── 1. Initial processing/      camera solve, matching, accuracy (GPS / GCP residuals)
├── 2. Dense cloud & mesh/      point_cloud/, mesh/, textured_model/
├── 3. DSM & orthomosaic/       dsm_dtm/, orthomosaic/, contours/, report/
├── 4. Log console/             Log.txt (live) and one log per run
└── stored_data/                engine data used to reprocess quickly (do not edit)
```

Use **Open folder** on the Results screen to jump there, or **Export** to save selected products elsewhere.

---

## GCPs: mark and reprocess

1. Import the GCP file on the **Trajectory** screen (or later with **Manage GCPs**).
2. After the first run, open **Results > GCP marking**.
3. For each GCP, click the target in the photo. After the first mark Parallax3D shows the other photos that see the same point; confirm or move the mark in at least 3 photos.
4. Click **Reprocess**. The run keeps the preset and options of the last run and applies only the GCP correction.

Tips: at least 3 GCPs, spread over the whole area (corners and centre), never all in a line.

---

## Troubleshooting

| Problem | What to do |
|---|---|
| Processing is very slow | Use a lower preset, switch off mesh / textured model / contours, close other heavy apps. Check `4. Log console/Log.txt` to see which step takes the time. |
| Some photos are not calibrated | Check overlap, blur and GPS of those photos in the quality report; blurred or sky photos are often the cause. |
| Model is shifted or tilted | Check the GCP coordinate system and height system (ellipsoidal vs geoid) on the Trajectory screen. |
| 3D model looks grey | Re-open the Results screen; the viewer rebuilds its preview from the textured model. |
| Reprocess starts everything again | Look at the first lines of the log: a changed photo set or a forced full run rebuilds everything; a GCP-only change should show "GCPs changed: keeping the preset ...". |
| Anything else | Send `4. Log console/Log.txt` (or the run's `*_failed.txt`) with your report. |
