# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Thin project-management services for the new UI.

These helpers create and inspect real ODM-style project folders without
touching the photogrammetry engines.
"""

from __future__ import annotations

import concurrent.futures
import json
import os
from opendm import layout_paths as _lp
import re
import shutil
import subprocess
import time
import sys
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

import mapping.products as products_mod
from opendm.jsonutil import json_default, make_json_safe
from pipelines.dataset import count_images, images_dir, validate_dataset
from opendm import project_images

IMAGE_EXTS = {".jpg", ".jpeg", ".tif", ".tiff", ".png"}
APP_DIR = Path(os.environ.get("APPDATA") or Path.home() / ".parallax3d") / "Parallax3D"
RECENT_FILE = APP_DIR / "recent_projects.json"
DEFAULT_PROJECTS_DIR = Path(os.environ.get("PARALLAX3D_PROJECTS_DIR", str(Path.home() / "Documents" / "Parallax3D Projects")))
RESERVED_WINDOWS_NAMES = {
    "CON",
    "PRN",
    "AUX",
    "NUL",
    *(f"COM{i}" for i in range(1, 10)),
    *(f"LPT{i}" for i in range(1, 10)),
}
PROJECT_STRUCTURE = [
    {"id": "images", "label": "Images", "paths": ["All_Geotagged_Images", "Images", "images"]},
    {"id": "geotagging", "label": "Geotagging Data", "paths": ["gps", "geo.txt"]},
    {"id": "processing", "label": "Processing Data", "paths": ["opensfm", "odm_openmvs", "odm_filterpoints", "odm_meshing"]},
    {"id": "results", "label": "Results", "paths": ["parallax3d_products", "odm_georeferencing", "odm_orthophoto", "odm_dem"]},
    {"id": "reports", "label": "Reports", "paths": ["odm_report"]},
    {"id": "logs", "label": "Logs", "paths": ["log.json"]},
]


def _safe_project_name(name: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_. -]+", "_", name.strip()).strip(" .")
    if not cleaned:
        raise ValueError("Enter a project name.")
    if cleaned in {".", ".."} or "/" in cleaned or "\\" in cleaned:
        raise ValueError("Project name contains invalid path characters.")
    if cleaned.upper() in RESERVED_WINDOWS_NAMES:
        raise ValueError(f"{cleaned} is a reserved Windows name.")
    return cleaned


def dataset_root(project_path: str, dataset_name: str) -> str:
    return os.path.join(project_path, dataset_name)


def _image_paths(folder: str) -> List[str]:
    if not folder or not os.path.isdir(folder):
        return []
    out = []
    try:
        for name in sorted(os.listdir(folder)):
            path = os.path.join(folder, name)
            if os.path.isfile(path) and os.path.splitext(name)[1].lower() in IMAGE_EXTS:
                out.append(path)
    except OSError:
        return []
    return out


def _count_path(path: Path) -> int:
    if path.is_file():
        return 1
    if not path.is_dir():
        return 0
    total = 0
    try:
        for child in path.rglob("*"):
            if child.is_file():
                total += 1
    except OSError:
        return total
    return total


def _structure_preview(root: Path) -> List[Dict[str, object]]:
    rows = []
    for item in PROJECT_STRUCTURE:
        count = 0
        seen = set()
        for rel in item["paths"]:
            path = root / str(rel)
            if path.exists():
                key = os.path.normcase(os.path.realpath(str(path)))
                if key in seen:  # Images/ and images/ are one folder on Windows
                    continue
                seen.add(key)
            count += _count_path(path)
        rows.append(
            {
                "id": item["id"],
                "label": item["label"],
                "count": count,
                "exists": any((root / str(rel)).exists() for rel in item["paths"]),
                "paths": item["paths"],
            }
        )
    return rows


def _can_write(folder: Path) -> bool:
    try:
        folder.mkdir(parents=True, exist_ok=True)
        probe = folder / ".parallax3d_write_test"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink(missing_ok=True)
        return True
    except OSError:
        return False


def preview_project(parent_path: str, project_name: str) -> Dict[str, object]:
    messages: List[str] = []
    status = "ready"
    parent_raw = (parent_path or "").strip()
    name_raw = (project_name or "").strip()
    parent = Path(parent_raw).expanduser() if parent_raw else None
    free_gb = None
    cleaned_name = ""

    if not parent_raw:
        status = "invalid_path"
        messages.append("Choose a project location.")
    elif parent is None or not parent.exists() or not parent.is_dir():
        status = "invalid_path"
        messages.append(f"Project location not found: {parent_raw}")
    elif not _can_write(parent):
        status = "not_writable"
        messages.append("Project location is not writable.")

    try:
        cleaned_name = _safe_project_name(name_raw)
    except ValueError as exc:
        if status == "ready":
            status = "invalid_name"
        messages.append(str(exc))

    root = (parent / cleaned_name) if parent is not None and cleaned_name else None
    if root is not None:
        if len(str(root)) >= 240:
            status = "path_too_long"
            messages.append("Project path is too long for reliable Windows processing.")
        if root.exists() and any(root.iterdir()):
            status = "already_exists"
            messages.append(f"Project folder already exists and is not empty: {root}")

    if parent is not None and parent.exists():
        try:
            usage = shutil.disk_usage(parent)
            free_gb = round(usage.free / (1024**3), 1)
            if usage.free < 1024**3:
                status = "insufficient_space"
                messages.append("Less than 1 GB free space is available.")
        except OSError:
            free_gb = None

    valid = status == "ready"
    if valid:
        messages.append("Folder is ready. All project data will be stored in this location.")

    return {
        "ok": True,
        "valid": valid,
        "status": status,
        "message": messages[0] if messages else "",
        "messages": messages,
        "parent_path": str(parent) if parent is not None else parent_raw,
        "project_name": cleaned_name or name_raw,
        "project_root": str(root) if root is not None else "",
        "exists": bool(root and root.exists()),
        "free_space_gb": free_gb,
        "structure": _structure_preview(root) if root is not None else _structure_preview(Path("__missing__")),
    }


def _geotagged_count(folder: str) -> int:
    if not folder or not os.path.isdir(folder):
        return 0
    try:
        import piexif
    except ImportError:
        return 0

    total = 0
    for path in _image_paths(folder):
        try:
            gps = (piexif.load(path).get("GPS") or {})
            if piexif.GPSIFD.GPSLatitude in gps and piexif.GPSIFD.GPSLongitude in gps:
                total += 1
        except Exception:
            continue
    return total


def _geotagged_count_from_geo_txt(root: str) -> int:
    geo_txt = os.path.join(root, "geo.txt")
    if not os.path.isfile(geo_txt):
        return 0
    try:
        with open(geo_txt, "r", encoding="utf-8", errors="ignore") as stream:
            total = 0
            for line in stream:
                stripped = line.strip()
                if not stripped or stripped.startswith("#") or stripped.upper().startswith("EPSG:"):
                    continue
                name = stripped.split()[0]
                if os.path.splitext(name)[1].lower() in IMAGE_EXTS:
                    total += 1
            return total
    except Exception:
        return 0


def _coordinate_system(root: str, products: Dict[str, object]) -> Optional[str]:
    geo = products.get("geo_txt")
    if isinstance(geo, str) and os.path.isfile(geo):
        return "WGS 84"
    reconstruction = products.get("reconstruction")
    if isinstance(reconstruction, str) and os.path.isfile(reconstruction):
        return "OpenSfM topocentric"
    if os.path.isfile(os.path.join(root, "coord.txt")):
        try:
            return Path(root, "coord.txt").read_text(encoding="utf-8", errors="ignore").strip()[:120] or None
        except OSError:
            return None
    return None


def _ensure_orthophoto_thumbnail(root: str, orthophoto_path: Optional[str]) -> Optional[str]:
    """Generate (and cache) a small orthomosaic thumbnail for the Recent
    Projects card, so the card shows the project's own processed output
    instead of a generic folder icon.

    Cached under <root>/parallax3d_preview/recent_thumb.png and regenerated
    only when missing or older than the source orthophoto, so repeated
    dashboard loads stay fast.
    """
    if not orthophoto_path or not os.path.isfile(orthophoto_path):
        return None
    preview_dir = _lp.find(root, "parallax3d_preview")
    thumb_name = "recent_thumb.png"
    thumb_path = os.path.join(preview_dir, thumb_name)
    try:
        if os.path.isfile(thumb_path) and os.path.getmtime(thumb_path) >= os.path.getmtime(orthophoto_path):
            return thumb_name
        os.makedirs(preview_dir, exist_ok=True)
        products_mod.make_ortho_preview(orthophoto_path, thumb_path, max_size=480)
        return thumb_name if os.path.isfile(thumb_path) else None
    except Exception:
        return None


def _ensure_area_thumbnail(root: str, geo_txt_path: Optional[str]) -> Optional[str]:
    """Generate (and cache) a plain satellite-map crop of the area a project's
    geotagged images cover -- no flight path drawn on it. Used as the Recent
    Projects card thumbnail when there is no processed orthomosaic yet (the
    project is still Draft/Queued/Processing), so the user can still tell at a
    glance roughly where that project's data is from.

    Cached under <root>/parallax3d_preview/area_thumb.png and regenerated only
    when missing or older than geo.txt.
    """
    if not geo_txt_path or not os.path.isfile(geo_txt_path):
        return None
    preview_dir = _lp.find(root, "parallax3d_preview")
    thumb_name = "area_thumb.png"
    thumb_path = os.path.join(preview_dir, thumb_name)
    try:
        if os.path.isfile(thumb_path) and os.path.getmtime(thumb_path) >= os.path.getmtime(geo_txt_path):
            return thumb_name
        os.makedirs(preview_dir, exist_ok=True)
        result = products_mod.make_area_preview(geo_txt_path, thumb_path)
        return thumb_name if result and os.path.isfile(thumb_path) else None
    except Exception:
        return None


def _project_created(root: str, stat) -> Optional[str]:
    """Date the project was made: the 'created' value Parallax3D wrote into parallax3d_project.json,
    else the folder's creation time. Opening or processing a project never changes it."""
    try:
        marker = json.loads(Path(_lp.find(str(root), "parallax3d_project.json")).read_text(encoding="utf-8"))
        value = str(marker.get("created") or "").strip()
        if value:
            datetime.fromisoformat(value)
            return value
    except Exception:
        pass
    return datetime.fromtimestamp(stat.st_ctime).isoformat() if stat else None



# ---- where the project's photos came from (one entry per source folder = one flight) ----
SOURCES_FILE = os.path.join("stored_data", "app_data", "source_folders.json")


def _sources_path(root: str) -> str:
    return os.path.join(root, SOURCES_FILE)


def _read_sources(root: str) -> List[Dict[str, object]]:
    try:
        with open(_sources_path(root), "r", encoding="utf-8") as handle:
            data = json.load(handle)
        items = data.get("folders") if isinstance(data, dict) else None
        return [i for i in (items or []) if isinstance(i, dict) and i.get("path")]
    except (OSError, ValueError):
        return []


def _write_sources(root: str, items: List[Dict[str, object]]) -> None:
    path = _sources_path(root)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(make_json_safe({"folders": items}), handle, indent=2, default=json_default)
    os.replace(tmp, path)


def _record_sources(root: str, pairs: List[Tuple[str, str]]) -> None:
    """pairs: (source photo, project copy). Grouped by the source photo's folder."""
    if not pairs:
        return
    items = _read_sources(root)
    by_path = {os.path.normcase(os.path.abspath(str(i["path"]))): i for i in items}
    now = datetime.now().isoformat(timespec="seconds")
    for src, dst in pairs:
        folder = os.path.abspath(os.path.dirname(src))
        key = os.path.normcase(folder)
        entry = by_path.get(key)
        if entry is None:
            entry = {"path": folder, "added": now, "files": []}
            items.append(entry)
            by_path[key] = entry
        files = entry.setdefault("files", [])
        name = os.path.basename(dst)
        if name not in files:
            files.append(name)
    _write_sources(root, items)


def _forget_sources(root: str, removed_paths: List[str]) -> None:
    names = {os.path.basename(p) for p in removed_paths}
    if not names:
        return
    items = _read_sources(root)
    if not items:
        return
    kept = []
    for entry in items:
        entry["files"] = [n for n in entry.get("files", []) if n not in names]
        if entry["files"]:
            kept.append(entry)
    _write_sources(root, kept)


def source_folders(root: str) -> List[Dict[str, object]]:
    """The folders the photos were added from, each one flight, with the project
    copies that are still there (full paths, so a screen can remove a whole flight)."""
    images = project_images.find(root)
    out = []
    for entry in _read_sources(root):
        paths = [os.path.join(images, n) for n in entry.get("files", [])] if images else []
        paths = [p for p in paths if os.path.isfile(p)]
        out.append({"path": entry["path"], "added": entry.get("added"), "count": len(paths), "files": paths})
    return out

def project_info(project_path: str, dataset_name: str) -> Dict[str, object]:
    root = dataset_root(project_path, dataset_name)
    images = images_dir(project_path, dataset_name)
    products = dict(products_mod.discover_products(project_path, dataset_name))
    thumb = _ensure_orthophoto_thumbnail(root, products.get("orthophoto"))
    if thumb:
        products["orthophoto_preview"] = thumb
    else:
        area_thumb = _ensure_area_thumbnail(root, products.get("geo_txt"))
        if area_thumb:
            products["area_preview"] = area_thumb
    stat = os.stat(root) if os.path.isdir(root) else None
    image_count = count_images(project_path, dataset_name)
    geo_txt_count = _geotagged_count_from_geo_txt(root)
    geotagged_count = geo_txt_count or (_geotagged_count(images) if image_count else 0)
    geotagged_count = min(image_count, geotagged_count)
    return {
        "project_path": project_path,
        "dataset_name": dataset_name,
        "root": root,
        "images_path": images if os.path.isdir(images) else None,
        "image_count": image_count,
        "geotagged_count": geotagged_count,
        "coordinate_system": _coordinate_system(root, products),
        "created": _project_created(root, stat),
        "modified": datetime.fromtimestamp(stat.st_mtime).isoformat() if stat else None,
        "products": products,
        "valid": validate_dataset(project_path, dataset_name) is None,
        "source_folders": source_folders(root),
    }


def _load_recent() -> List[Dict[str, str]]:
    try:
        data = json.loads(RECENT_FILE.read_text(encoding="utf-8"))
    except Exception:
        return []
    return [item for item in data if isinstance(item, dict)]


def _project_marker_exists(root: Path) -> bool:
    if not root.is_dir():
        return False
    marker = Path(_lp.find(str(root), "parallax3d_project.json"))
    if marker.is_file():
        return True
    return any((root / name).exists() for name in ("All_Geotagged_Images", "Images", "images", "gps", "geo.txt", "stored_data", "opensfm", "parallax3d_products", "odm_orthophoto", "odm_dem"))


def _discover_project_folders(recent_items: List[Dict[str, str]]) -> List[Dict[str, str]]:
    parents = []
    if DEFAULT_PROJECTS_DIR:
        parents.append(DEFAULT_PROJECTS_DIR)
    for item in recent_items:
        project_path = str(item.get("project_path") or "").strip()
        if project_path:
            parents.append(Path(project_path))

    discovered: List[Dict[str, str]] = []
    seen_parents = set()
    for parent in parents:
        try:
            parent = Path(parent).expanduser()
            parent_key = os.path.normcase(os.path.abspath(str(parent)))
        except OSError:
            continue
        if parent_key in seen_parents or not parent.is_dir():
            continue
        seen_parents.add(parent_key)
        try:
            children = sorted((child for child in parent.iterdir() if child.is_dir()), key=lambda child: child.stat().st_mtime, reverse=True)
        except OSError:
            continue
        for child in children:
            if _project_marker_exists(child):
                discovered.append({"project_path": str(parent), "dataset_name": child.name})
    return discovered


def _save_recent(items: List[Dict[str, str]]) -> None:
    APP_DIR.mkdir(parents=True, exist_ok=True)
    RECENT_FILE.write_text(json.dumps(make_json_safe(items[:12]), indent=2, default=json_default), encoding="utf-8")


def remember_project(project_path: str, dataset_name: str) -> None:
    if not project_path or not dataset_name:
        return
    next_item = {
        "project_path": project_path,
        "dataset_name": dataset_name,
        "last_opened": datetime.now().isoformat(),
    }
    existing = [
        item
        for item in _load_recent()
        if item.get("project_path") != project_path or item.get("dataset_name") != dataset_name
    ]
    _save_recent([next_item, *existing])


def recent_projects() -> Dict[str, object]:
    projects = []
    recent_items = _load_recent()
    candidate_items = [*recent_items, *_discover_project_folders(recent_items)]
    seen = set()
    for item in candidate_items:
        project_path = str(item.get("project_path") or "")
        dataset_name = str(item.get("dataset_name") or "")
        if not project_path or not dataset_name:
            continue
        key = (os.path.normcase(os.path.abspath(project_path)), dataset_name.lower())
        if key in seen:
            continue
        seen.add(key)
        root = dataset_root(project_path, dataset_name)
        if not os.path.isdir(root):
            continue
        info = project_info(project_path, dataset_name)
        info["last_opened"] = item.get("last_opened")
        projects.append(info)
        if len(projects) >= 12:
            break
    return {"ok": True, "projects": projects}


def create_project(parent_path: str, project_name: str) -> Dict[str, object]:
    preview = preview_project(parent_path, project_name)
    if not preview["valid"]:
        raise ValueError(str(preview["message"]))
    parent = os.path.abspath(parent_path.strip())
    dataset_name = _safe_project_name(project_name)
    root = os.path.join(parent, dataset_name)
    # A new project starts EMPTY: no Images/ (the photo folder is made when photos are added and is
    # All_Geotagged_Images once geotagged), no parallax3d_products/ (the step folders hold the products).
    os.makedirs(root, exist_ok=True)
    # No empty gps/ folder: GPS/PPK files are read from where the user keeps them; gps/ is only
    # looked into (auto-detect of .ubx/.pos/clicks.csv, gcp_list.txt) when the user creates it.
    marker = {
        "name": dataset_name,
        "created": datetime.now().isoformat(),
        "schema": "parallax3d-project-v1",
    }
    _marker_path = Path(_lp.prepare(root, "parallax3d_project.json"))
    _marker_path.write_text(json.dumps(make_json_safe(marker), indent=2, default=json_default), encoding="utf-8")
    remember_project(parent, dataset_name)
    return {"ok": True, "project": project_info(parent, dataset_name)}


def open_project(project_path: str, dataset_name: str) -> Dict[str, object]:
    root = dataset_root(project_path, dataset_name)
    if not os.path.isdir(root):
        raise ValueError(f"Project not found: {root}")
    remember_project(project_path, dataset_name)
    return {"ok": True, "project": project_info(project_path, dataset_name)}


def forget_project(project_path: str, dataset_name: str) -> None:
    remaining = [
        item
        for item in _load_recent()
        if item.get("project_path") != project_path or item.get("dataset_name") != dataset_name
    ]
    _save_recent(remaining)


def delete_project(project_path: str, dataset_name: str) -> Dict[str, object]:
    project_path = os.path.abspath(project_path.strip())
    dataset_name = _safe_project_name(dataset_name)
    root = os.path.abspath(dataset_root(project_path, dataset_name))
    parent = os.path.abspath(project_path)
    try:
        common = os.path.commonpath([parent, root])
    except ValueError as exc:
        raise ValueError("Invalid project path.") from exc
    if common != parent or root == parent:
        raise ValueError("Refusing to delete outside the selected projects folder.")
    if not os.path.isdir(root):
        forget_project(project_path, dataset_name)
        return {"ok": True, "deleted": False, "project_path": project_path, "dataset_name": dataset_name, "root": root}
    shutil.rmtree(root)
    forget_project(project_path, dataset_name)
    return {"ok": True, "deleted": True, "project_path": project_path, "dataset_name": dataset_name, "root": root}


def _same_imported_image(src: str, dst: str) -> bool:
    if not os.path.exists(dst):
        return False
    try:
        if os.path.samefile(src, dst):
            return True
    except OSError:
        pass
    try:
        src_stat = os.stat(src)
        dst_stat = os.stat(dst)
    except OSError:
        return False
    return src_stat.st_size == dst_stat.st_size and abs(src_stat.st_mtime - dst_stat.st_mtime) < 1.0


def _copy_file_fast(src: str, dst: str) -> None:
    """Copy one photo, letting the operating system do the work where it can.

    CPython's shutil moves the bytes through a user-space buffer; Windows' own
    CopyFileW hands the whole file to the kernel, which is quicker for the
    ~10 MB photos a survey is made of and keeps the timestamps (which
    _same_imported_image compares on a re-import). Anything unexpected falls
    back to shutil, so the copy still happens.
    """
    if sys.platform == "win32":
        try:
            import ctypes
            from ctypes import wintypes

            copy_file_w = ctypes.windll.kernel32.CopyFileW  # type: ignore[attr-defined]
            copy_file_w.argtypes = (wintypes.LPCWSTR, wintypes.LPCWSTR, wintypes.BOOL)
            copy_file_w.restype = wintypes.BOOL
            if copy_file_w(str(src), str(dst), False):
                return
        except Exception:  # noqa: BLE001
            pass
    shutil.copy2(src, dst)


def _import_workers(count: int) -> int:
    """How many photos to copy at once.

    Importing is disk work, not processor work: a few copies in flight keep
    the drive's queue full, which is a real gain on an SSD or NVMe, while too
    many only make a mechanical disk seek between files. PARALLAX3D_IMPORT_WORKERS
    overrides this; 1 puts the copies back to one at a time.
    """
    try:
        workers = int(os.environ.get("PARALLAX3D_IMPORT_WORKERS", "4"))
    except ValueError:
        workers = 4
    return max(1, min(workers, count))


def _plan_image_copy(src: str, dst_dir: str, taken: Set[str]) -> Optional[Tuple[str, bool]]:
    """Where this photo lands in the project, and whether it still has to be
    copied there (False when the same file is already imported).

    The names are worked out one after another -- that part is only stat calls
    -- so the copying itself can run in parallel without two photos racing for
    the same name.
    """
    if not os.path.isfile(src) or os.path.splitext(src)[1].lower() not in IMAGE_EXTS:
        return None
    base = os.path.basename(src)
    stem, ext = os.path.splitext(base)
    dst = os.path.join(dst_dir, base)
    index = 1
    while dst in taken or os.path.exists(dst):
        if dst not in taken and _same_imported_image(src, dst):
            return dst, False
        dst = os.path.join(dst_dir, f"{stem}_{index}{ext}")
        index += 1
    taken.add(dst)
    return dst, True


def import_images(project_path: str, dataset_name: str, source_folder: Optional[str], source_files: List[str],
                  scan_id: Optional[str] = None) -> Dict[str, object]:
    try:
        from geotag import service as _gp
    except Exception:  # noqa: BLE001
        _gp = None
    if _gp:
        _gp.progress_start(scan_id, 0, "prepare")
    try:
        return _import_images(project_path, dataset_name, source_folder, source_files, _gp, scan_id)
    finally:
        if _gp:
            _gp.progress_finish(scan_id)


def _account_import_limit() -> Tuple[Optional[int], str]:
    """(photos per dataset this account may use, "individual"/"commercial"). The number is the
    "images" value the admin set in Supabase; (None, "") if it cannot be read."""
    try:
        from licensing import get_current_license

        try:  # ask the server now, so a number the admin just changed is used at once (offline: saved answer)
            import auth_gate

            auth_gate.get_status(force=True)
        except Exception:  # noqa: BLE001
            pass
        lic = get_current_license()
        return int(lic["max_images"]), str(lic.get("tier") or "")
    except Exception:  # noqa: BLE001
        return None, ""


def _limit_message(limit: int, tier: str, added: int, skipped: int) -> str:
    head = f"Your account allows {limit:,} photos per dataset."
    if added:
        head += f" Only the first {added:,} new photo{'s' if added != 1 else ''} were added; {skipped:,} skipped."
    else:
        head += f" {skipped:,} photo{'s' if skipped != 1 else ''} not added."
    if tier == "individual":
        return head + " Ask the Parallax3D owner to raise your limit, or switch to an Organisation account."
    return head + " Ask the Parallax3D owner to raise your limit."


def _import_in_place(project_path: str, dataset_name: str, root: str, sources: List[str]) -> Optional[Dict[str, object]]:
    """Dec 2026: adding photos does NOT copy them (a survey is gigabytes: hours of copying) and does not
    create an All_Geotagged_Images folder. The photos stay in the folder the user picked; the project
    remembers that folder and which photos belong to it (opendm/project_images.set_source), exactly as
    geotagging does. Photos from more than one folder are hard-linked (instant, no extra space, same
    drive) into the project's photo folder; if that is not possible nothing is copied and the user is told.
    Returns None only for a project that already has a photo folder of its own (older projects): those
    keep the previous behaviour."""
    if project_images.find_local(root):
        return None
    photos: List[str] = []
    seen: Set[str] = set()
    for item in sources:
        path = os.path.abspath(str(item))
        key = os.path.normcase(path)
        if key in seen or not os.path.isfile(path) or os.path.splitext(path)[1].lower() not in IMAGE_EXTS:
            continue
        seen.add(key)
        photos.append(path)
    if not photos:
        raise ValueError("No supported image files were found.")
    folder0, kept0 = project_images._kept(root)
    have = {n.lower() for n in kept0}

    def _is_have(path: str) -> bool:
        return bool(folder0) and os.path.normcase(os.path.dirname(path)) == os.path.normcase(os.path.abspath(folder0)) \
            and os.path.basename(path).lower() in have

    present = [p for p in photos if _is_have(p)]
    new = [p for p in photos if not _is_have(p)]
    # Account limit: only the photos that fit are taken; the rest are skipped with a warning.
    limit, tier = _account_import_limit()
    skipped_by_limit = 0
    if limit is not None:
        remaining = max(0, limit - len(kept0))
        if len(new) > remaining:
            skipped_by_limit = len(new) - remaining
            new = new[:remaining]
    use = present + new
    if not use:
        if skipped_by_limit and limit is not None:
            raise ValueError(_limit_message(limit, tier, 0, skipped_by_limit))
        raise ValueError("No supported image files were found.")
    folders = {os.path.normcase(os.path.dirname(p)) for p in use}
    same_place = len(folders) == 1 and (not folder0 or next(iter(folders)) == os.path.normcase(os.path.abspath(folder0)))
    if same_place:
        folder = os.path.dirname(use[0])
        names = set(kept0) | {os.path.basename(p) for p in use}
        project_images.set_source(root, folder, names)
        paths = list(use)
        pairs = [(p, p) for p in use]
    else:
        dst_dir = project_images.local_dir(root)
        os.makedirs(dst_dir, exist_ok=True)
        todo = [os.path.join(folder0, n) for n in sorted(kept0)] if folder0 else []
        todo += use
        taken: Set[str] = set()
        paths, pairs = [], []
        for src in todo:
            planned = _plan_image_copy(src, dst_dir, taken)
            if planned is None:
                continue
            dst, needs_link = planned
            if needs_link:
                try:
                    os.link(src, dst)
                except OSError as exc:
                    raise ValueError(
                        "Photos from more than one folder are linked into the project, not copied, so all the "
                        f"photo folders must be on the same drive ({exc}). Pick the photos from one folder, "
                        "or keep them on one drive.") from exc
            paths.append(dst)
            pairs.append((src, dst))
    try:
        _record_sources(root, pairs)
    except OSError:
        pass
    remember_project(project_path, dataset_name)
    result: Dict[str, object] = {"ok": True, "imported": len(paths), "paths": paths, "copied": False,
                                 "project": project_info(project_path, dataset_name)}
    if skipped_by_limit and limit is not None:
        result["limit"] = {"max": limit, "tier": tier, "skipped": skipped_by_limit,
                           "message": _limit_message(limit, tier, len(new), skipped_by_limit)}
    return result


def _import_images(project_path, dataset_name, source_folder, source_files, _gp, scan_id) -> Dict[str, object]:
    root = dataset_root(project_path, dataset_name)
    if not os.path.isdir(root):
        raise ValueError(f"Project not found: {root}")
    sources = list(source_files or [])
    if source_folder:
        sources.extend(_image_paths(source_folder))
    if not sources:
        raise ValueError("Select an image folder or image files.")
    stay = _import_in_place(project_path, dataset_name, root, sources)
    if stay is not None:
        return stay
    dst_dir = project_images.local_dir(root)
    os.makedirs(dst_dir, exist_ok=True)
    copied: List[str] = []
    source_pairs_src: List[str] = []
    pending: List[Tuple[str, str]] = []
    taken: Set[str] = set()
    # Account limit: only the first photos that fit are taken; the rest are skipped with a warning.
    limit, tier = _account_import_limit()
    try:
        existing = count_images(project_path, dataset_name)
    except Exception:  # noqa: BLE001
        existing = 0
    remaining = None if limit is None else max(0, limit - existing)
    new_taken = 0
    skipped_by_limit = 0
    for src in sources:
        planned = _plan_image_copy(src, dst_dir, taken)
        if planned is None:
            continue
        dst, needs_copy = planned
        if needs_copy:
            if remaining is not None and new_taken >= remaining:
                taken.discard(dst)
                skipped_by_limit += 1
                continue
            new_taken += 1
        copied.append(dst)
        source_pairs_src.append(src)
        if needs_copy:
            pending.append((src, dst))
    if _gp:
        _gp.progress_set_phase(scan_id, "copy", len(copied))
        for _ in range(len(copied) - len(pending)):  # already in the project: counts as done
            _gp.progress_advance(scan_id)

    def _copy_one(pair):
        _copy_file_fast(*pair)
        if _gp:
            _gp.progress_advance(scan_id, os.path.basename(pair[1]))

    if pending:
        workers = _import_workers(len(pending))
        if workers > 1:
            with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
                for _ in pool.map(_copy_one, pending):
                    pass
        else:
            for pair in pending:
                _copy_one(pair)
    if not copied:
        if skipped_by_limit and limit is not None:
            raise ValueError(_limit_message(limit, tier, 0, skipped_by_limit))
        raise ValueError("No supported image files were found.")
    try:
        _record_sources(root, [(src, dst) for src, dst in zip(source_pairs_src, copied)])
    except OSError:
        pass
    remember_project(project_path, dataset_name)
    result: Dict[str, object] = {"ok": True, "imported": len(copied), "paths": copied, "project": project_info(project_path, dataset_name)}
    if skipped_by_limit and limit is not None:
        result["limit"] = {"max": limit, "tier": tier, "skipped": skipped_by_limit,
                           "message": _limit_message(limit, tier, new_taken, skipped_by_limit)}
    return result


def _photos_stay_put(root: str) -> bool:
    """The project has no photo folder of its own: its photos stay in the user's folder."""
    return not project_images.find_local(root) and bool(project_images.source(root)[0])


def remove_images(project_path: str, dataset_name: str, paths: List[str]) -> Dict[str, object]:
    root = dataset_root(project_path, dataset_name)
    if _photos_stay_put(root):          # the photo files are the user's: only the project's list changes
        names = [os.path.basename(str(p)) for p in (paths or [])]
        n = project_images.drop_names(root, names)
        remember_project(project_path, dataset_name)
        return {"ok": True, "removed": n, "paths": list(paths or []), "items": list(paths or []), "skipped": [],
                "failed": [], "project": project_info(project_path, dataset_name)}
    images = os.path.abspath(project_images.images_dir(root))
    if not os.path.isdir(images):
        raise ValueError(f"Project images folder not found: {images}")
    removed: List[str] = []
    removed_items: List[str] = []
    skipped: List[str] = []
    failed: List[str] = []
    seen: Set[str] = set()
    for item in paths or []:
        target = os.path.abspath(project_images.remap(root, item))
        key = os.path.normcase(target)
        if key in seen:
            continue
        seen.add(key)
        try:
            common = os.path.commonpath([images, target])
        except ValueError:
            common = ""
        if os.path.normcase(common) != os.path.normcase(images) or os.path.splitext(target)[1].lower() not in IMAGE_EXTS:
            skipped.append(item)
            continue
        if not os.path.isfile(target):
            skipped.append(item)
            continue
        # One locked photo (a thumbnail still being read, antivirus, Explorer preview)
        # must not stop the rest of the selection: retry briefly, then carry on and report it.
        err: Optional[OSError] = None
        for attempt in range(5):
            try:
                os.remove(target)
                err = None
                break
            except FileNotFoundError:
                err = None
                break
            except OSError as exc:
                err = exc
                time.sleep(0.2 * (attempt + 1))
        if err is not None:
            failed.append(item)
            continue
        removed.append(target)
        removed_items.append(item)
    try:
        _forget_sources(root, removed)
    except OSError:
        pass
    remember_project(project_path, dataset_name)
    return {"ok": True, "removed": len(removed), "paths": removed, "items": removed_items, "skipped": skipped,
            "failed": failed, "project": project_info(project_path, dataset_name)}


EXCLUDED_DIRNAME = "excluded_images"
EXCLUDED_RECORD = "excluded.json"


def _excluded_record(folder: str) -> List[Dict[str, object]]:
    try:
        with open(os.path.join(folder, EXCLUDED_RECORD), "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, list) else []
    except (OSError, ValueError):
        return []


def _write_excluded_record(folder: str, records: List[Dict[str, object]]) -> None:
    with open(os.path.join(folder, EXCLUDED_RECORD), "w", encoding="utf-8") as handle:
        json.dump(make_json_safe(records), handle, indent=2, default=json_default)


def exclude_images(project_path: str, dataset_name: str, items: List[Dict[str, object]]) -> Dict[str, object]:
    """Set photos aside from processing WITHOUT deleting anything: the
    project's copy moves from <dataset>/images to <dataset>/excluded_images and
    the reason is recorded in excluded_images/excluded.json. Raw photos outside
    the project are never touched; restore_excluded_images puts them back."""
    root = dataset_root(project_path, dataset_name)
    if _photos_stay_put(root):          # nothing is moved: the photo leaves the project's list, with its reason
        recs = [{"name": os.path.basename(str(it.get("path") or "")), "stored_as": os.path.basename(str(it.get("path") or "")),
                 "reason": str(it.get("reason") or "manual"), "detail": str(it.get("detail") or ""),
                 "excluded_at": datetime.now().isoformat(timespec="seconds")} for it in (items or []) if it.get("path")]
        project_images.drop_names(root, [r["name"] for r in recs], record=recs)
        remember_project(project_path, dataset_name)
        return {"ok": True, "excluded": len(recs), "items": recs, "skipped": [], "folder": project_images.source(root)[0],
                "project": project_info(project_path, dataset_name)}
    images = os.path.abspath(project_images.images_dir(root))
    folder = os.path.join(root, EXCLUDED_DIRNAME)
    if not os.path.isdir(images):
        raise ValueError(f"Project images folder not found: {images}")
    os.makedirs(folder, exist_ok=True)
    records = _excluded_record(folder)
    moved: List[Dict[str, object]] = []
    skipped: List[str] = []
    for item in items or []:
        target = os.path.abspath(project_images.remap(root, str(item.get("path") or "")))
        try:
            inside = os.path.commonpath([images, target]) == images
        except ValueError:
            inside = False
        if not inside or not os.path.isfile(target) or os.path.splitext(target)[1].lower() not in IMAGE_EXTS:
            skipped.append(str(item.get("path") or ""))
            continue
        name = os.path.basename(target)
        dest = os.path.join(folder, name)
        stem, ext = os.path.splitext(name)
        n = 1
        while os.path.exists(dest):
            dest = os.path.join(folder, f"{stem}_{n}{ext}")
            n += 1
        os.replace(target, dest)
        record = {
            "name": name,
            "stored_as": os.path.basename(dest),
            "reason": str(item.get("reason") or "manual"),
            "detail": str(item.get("detail") or ""),
            "excluded_at": datetime.now().isoformat(timespec="seconds"),
        }
        records.append(record)
        moved.append(record)
    if moved:
        _write_excluded_record(folder, records)
    remember_project(project_path, dataset_name)
    return {"ok": True, "excluded": len(moved), "items": moved, "skipped": skipped,
            "folder": folder, "project": project_info(project_path, dataset_name)}


def restore_excluded_images(project_path: str, dataset_name: str,
                            names: Optional[List[str]] = None) -> Dict[str, object]:
    """Move set-aside photos back into <dataset>/images (all, or the given names)."""
    root = dataset_root(project_path, dataset_name)
    if _photos_stay_put(root):
        back = project_images.restore_names(root, {str(n) for n in names} if names else None)
        remember_project(project_path, dataset_name)
        return {"ok": True, "restored": len(back), "names": back, "project": project_info(project_path, dataset_name)}
    images = os.path.abspath(project_images.images_dir(root))
    folder = os.path.join(root, EXCLUDED_DIRNAME)
    records = _excluded_record(folder)
    wanted = {str(n) for n in names} if names else None
    restored: List[str] = []
    kept: List[Dict[str, object]] = []
    for record in records:
        if wanted is not None and record.get("name") not in wanted and record.get("stored_as") not in wanted:
            kept.append(record)
            continue
        src = os.path.join(folder, str(record.get("stored_as") or record.get("name")))
        dest = os.path.join(images, str(record.get("name")))
        if os.path.isfile(src) and not os.path.exists(dest):
            os.replace(src, dest)
            restored.append(str(record.get("name")))
        else:
            kept.append(record)
    if os.path.isdir(folder):
        _write_excluded_record(folder, kept)
    remember_project(project_path, dataset_name)
    return {"ok": True, "restored": len(restored), "names": restored,
            "project": project_info(project_path, dataset_name)}


def open_folder(path: str) -> Dict[str, object]:
    target = os.path.abspath(path.strip())
    if not os.path.isdir(target):
        raise ValueError(f"Folder not found: {target}")
    if sys.platform == "win32":
        os.startfile(target)  # type: ignore[attr-defined]
    elif sys.platform == "darwin":
        subprocess.Popen(["open", target])
    else:
        subprocess.Popen(["xdg-open", target])
    return {"ok": True, "path": target}
