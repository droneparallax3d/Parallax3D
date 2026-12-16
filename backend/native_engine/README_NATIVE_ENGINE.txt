PARALLAX3D NATIVE ENGINE  (added 2026-10-22)
=================================================

What it is
  Parallax3D's own processing engine. It replaces the ODM / OpenSfM / OpenMVS
  processing path that the Processing button used to start. Written from scratch:
    sfm.py       photos -> cameras + tie points (COLMAP SfM library, pycolmap)
                 + georeferencing from geo.txt / EXIF GPS, GCP correction (gcp_list.txt)
    dense.py     dense matching: own rectification + semi-global matching per photo pair,
                 half-resolution fill where full resolution fails (trees, plain courts/roofs;
                 Balanced/High/Ultra), stereo partners chosen to cover the whole photo,
                 depth kept where >= 2 pairs agree; depth maps rebuilt when cameras/settings change
    fuse.py      depth maps -> dense point cloud (cross-view check, voxel merge)
    dem.py       DSM (top surface) + DTM (morphological ground filter)
    ortho.py     true orthophoto: z-buffer visibility, most-vertical view, seam
                 optimisation, exposure gains + local colour fields, multiband blending
    cloud.py     LAZ (map CRS) + PLY (viewer frame); top points coloured from the
                 orthophoto; empty top surface filled from DSM + ortho (class 64, synthetic)
    mesh.py      textured 2.5D mesh (roof/ground texture from the orthophoto, walls from photos);
                 decimation runs in its own process, grid adapts to the free memory
    contours.py  contour lines from the DTM
    report.py    odm_report/stats.json + parallax3d_report.pdf

Presets (Processing screen quality)
  Low        dense 1500 px, ortho 4x GSD, mesh 0.4 M triangles
  Balanced   dense 2000 px, ortho 2x GSD, mesh 1.2 M triangles
  High       dense 3000 px, ortho 1x GSD (about 2 cm), mesh 3 M triangles  <- the quality shown on 22 Oct
  Ultra High dense at full photo resolution, ortho 1x GSD, mesh 6 M triangles (slowest)

Outputs (same folders as before, so every screen keeps working)
  opensfm/reconstruction.json (+ reference_lla.json)   cameras / tie points
  odm_filterpoints/point_cloud.ply                      dense cloud (viewer frame)
  odm_georeferencing/odm_georeferenced_model.laz        dense cloud (map CRS, LAS 1.4)
  odm_dem/dsm.tif, dtm.tif
  odm_orthophoto/odm_orthophoto.tif (+ .kmz)
  odm_texturing/odm_textured_model_geo.obj (+ textures; map coords minus offset.txt)
  odm_meshing/odm_mesh.ply
  odm_contours.geojson
  odm_report/stats.json, parallax3d_report.pdf
  native/   working files (can be deleted after a run)

Libraries that are not in the backend venv (pycolmap 4.2.1, laspy 2.7, lazrs 0.8.2,
fast-simplification 0.2.0) are listed in native_engine/requirements.txt.
Install them into native_engine/_vendor with: tools/fetch_third_party.py --only native

No fallback: if the native engine cannot start, processing stops with an error.

Run by hand (for testing):
  backend\venv\Scripts\python.exe -X utf8 backend\native_engine\run_native.py --project-path <projects folder> <dataset> --quality high --dsm --dtm
  options: --skip-orthophoto --skip-3dmodel --skip-dense --skip-contours --skip-report --no-fill
           --rerun-all   --rerun-from <opensfm|openmvs|odm_filterpoints|odm_dem|odm_orthophoto|odm_georeferencing|odm_meshing>
  env PARALLAX3D_NATIVE_THREADS=N limits CPU use.
