# Backend (processing engine)

This folder is the Parallax3D photogrammetry engine.

## Contents

| Path | Purpose |
|------|---------|
| `run.py` | CLI pipeline entry point |
| `opendm/` | Core libraries (photos, DEM, config, orthophoto helpers) |
| `stages/` | Ordered processing stages (dataset → SfM → MVS → ortho…) |
| `SuperBuild/` | Native dependencies (OpenSfM, OpenMVS, etc.) |
| `settings.yaml` | Default processing settings |
| `requirements.txt` | Python dependencies |
| `configure.py` / `configure.sh` | Build / install scripts |
| `tests/` | Unit tests |
| `win32env.bat` / `winrun.bat` | Windows runtime environment |

## Run from repo root

```bash
python run.py --project-path /path/to/datasets my_project
# or
python backend/run.py --project-path /path/to/datasets my_project
```

On Windows (native build):

```bat
run.bat --project-path C:\datasets my_project
```

## Local API (UI bridge)

```bash
pip install -r backend/api/requirements.txt
cd backend
set PYTHONPATH=%CD%   # Windows
python -m uvicorn api.server:app --host 127.0.0.1 --port 8787
```

See [api/README.md](api/README.md).

## Windows bundled engine (no Docker)

End users get the engine via the Setup installer (`configure.py dist`). Developers build it once:

```bat
cd backend
REM Requires Python 3.12, CMake, and Visual Studio C++ tools
python configure.py build
```

After a successful build, `SuperBuild\install\bin\opensfm` exists and the UI runs `run.py` locally.
Docker is disabled by default; set `PARALLAX3D_ALLOW_DOCKER=1` only as a temporary escape hatch.

```bash
# Linux
bash backend/configure.sh install
```
