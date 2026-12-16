# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Background runs of Static processing, so the GPS - PPK screen can show live
progress (pass, fraction done, time left, fix / float / single) while rnx2rtkp
works, and can cancel it.

One small in-memory registry; finished jobs are kept for a while so the screen
can read the result, then dropped.
"""

from __future__ import annotations

import threading
import time
import uuid
from typing import Dict, Optional

from gnss.static_ppk import run_static_processing

_JOBS: Dict[str, Dict] = {}
_LOCK = threading.Lock()
_KEEP_SEC = 3600


def _prune() -> None:
    now = time.time()
    for job_id in [k for k, j in _JOBS.items() if j.get("finished") and now - j["finished"] > _KEEP_SEC]:
        _JOBS.pop(job_id, None)


def start_static_job(**kwargs) -> Dict:
    job_id = uuid.uuid4().hex[:12]
    cancel = threading.Event()
    job: Dict = {
        "id": job_id, "state": "running", "started": time.time(), "finished": None,
        "progress": {"phase": "starting", "fraction": 0.0}, "result": None, "error": None, "_cancel": cancel,
    }

    def on_progress(update: Dict) -> None:
        with _LOCK:
            merged = dict(job["progress"])
            merged.update(update)
            job["progress"] = merged

    def work() -> None:
        try:
            result = run_static_processing(**kwargs, progress=on_progress, cancel=cancel)
            with _LOCK:
                job["result"] = result
                job["state"] = "done"
        except Exception as exc:  # reported to the screen
            with _LOCK:
                job["error"] = str(exc)
                job["state"] = "cancelled" if cancel.is_set() else "error"
        finally:
            with _LOCK:
                job["finished"] = time.time()

    with _LOCK:
        _prune()
        _JOBS[job_id] = job
    threading.Thread(target=work, name="static-%s" % job_id, daemon=True).start()
    return {"job_id": job_id}


def static_job_status(job_id: str) -> Optional[Dict]:
    with _LOCK:
        job = _JOBS.get(job_id)
        if not job:
            return None
        end = job["finished"] or time.time()
        return {
            "job_id": job["id"], "state": job["state"], "elapsed_sec": round(end - job["started"], 1),
            "progress": dict(job["progress"]), "result": job["result"], "error": job["error"],
        }


def cancel_static_job(job_id: str) -> bool:
    with _LOCK:
        job = _JOBS.get(job_id)
        if not job or job["state"] != "running":
            return False
        job["_cancel"].set()
        return True
