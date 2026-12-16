# OpenDroneMap is the current mapping algorithm backend.

**Edit reconstruction quality here:**

- [`backend/algo/3d/`](../../algo/3d/) — sparse, dense, mesh, texture, georef
- [`backend/algo/2d/`](../../algo/2d/) — DEM + orthophoto

See [`backend/algo/README.md`](../../algo/README.md).

Vendor engine (shared libs / binaries — do not relocate casually):

- `backend/opendm/`
- `backend/SuperBuild/`
- `backend/run.py` (CLI entry)
- `backend/stages/odm_app.py` (pipeline wiring only)

This package (`mapping/algorithm/odm/`) only adapts that engine for the app:

- `runner.py` — build local/Docker commands from ProcessOptions
- `stages_bridge.py` — documents the stage entrypoint

To plug in another algorithm later:

1. Add `mapping/algorithm/<name>/`
2. Implement the same runner surface (build_command / ProcessOptions)
3. Point `mapping.service` / pipelines ProcessRunner at the new runner
