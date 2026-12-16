# Local API

FastAPI bridge between the React UI and the processing engine.

```bat
pip install -r requirements.txt
cd ..
set PYTHONPATH=%CD%
python -m uvicorn api.server:app --host 127.0.0.1 --port 8787
```

Endpoints: `/api/health`, `/api/validate`, `/api/start`, `/api/stop`, `/api/status`, `/api/logs`, `/api/branding/logo`.

Desktop window launcher: `python api/desktop_app.py` (used by `Parallax3D.bat`).
