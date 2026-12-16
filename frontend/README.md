# Frontend (React + Vite)

Apple-inspired light UI for Parallax3D.

## Open as a desktop app (recommended)

From the repo root, double-click:

```
Parallax3D.bat
```

That script compiles the UI if needed, starts the backend, and opens a **native app window** via pywebview (not a browser).

## Develop with hot reload

Terminal 1 — API:

```bat
cd backend
set PYTHONPATH=%CD%
pip install -r api\requirements.txt
python -m uvicorn api.server:app --host 127.0.0.1 --port 8787
```

Terminal 2 — UI:

```bat
cd frontend
npm install
npm run dev
```

Then either open http://127.0.0.1:5173 in a browser, or point a pywebview window at that URL while developing.
