# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
Parallax3D desktop launcher.

One click: ensure frontend build → start API → open native maximized window.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

# Photo folder names of a project (opendm/project_images.py): All_Geotagged_Images/
# after geotagging, Images/ before, images/ in older projects.
_PHOTO_DIRS = ("All_Geotagged_Images", "Images", "images")


def _photo_dir(folder) -> "str | None":
    try:
        names = [e.name for e in Path(folder).iterdir() if e.is_dir()]
    except OSError:
        return None
    lower = {n.lower(): n for n in names}
    for want in _PHOTO_DIRS:          # spelled as on disk (Windows ignores case)
        real = want if want in names else lower.get(want.lower())
        if real:
            return str(Path(folder) / real)
    return None


def _is_photo_dirname(name) -> bool:
    return str(name).lower() in {n.lower() for n in _PHOTO_DIRS}

REPO_ROOT = Path(__file__).resolve().parents[2]
BACKEND_ROOT = REPO_ROOT / "backend"
FRONTEND_ROOT = REPO_ROOT / "frontend"
DIST_DIR = FRONTEND_ROOT / "dist"
LOGO_ICO = REPO_ROOT / "logo.ico"
SHORTCUT_PATH = REPO_ROOT / "Parallax3D.lnk"
PORT = int(os.environ.get("PARALLAX3D_PORT", "8787"))
HOST = "127.0.0.1"
URL = f"http://{HOST}:{PORT}"
APP_ID = "Parallax3D.Desktop.App.1"

_window = None

# Remembers the last folder the user actually picked images from (native
# "Add Images"/"Add Folder" dialogs), so the dialog reopens there next time
# instead of always starting at the OS home folder. Persisted to disk (not
# just in-memory) so it also survives an app restart.
LAST_IMAGES_FOLDER_FILE = BACKEND_ROOT / ".parallax3d_last_images_folder.json"


def _load_last_images_folder() -> str | None:
    try:
        import json

        data = json.loads(LAST_IMAGES_FOLDER_FILE.read_text(encoding="utf-8"))
        folder = data.get("folder")
        if folder and Path(folder).is_dir():
            return folder
    except Exception:
        pass
    return None


def _save_last_images_folder(folder: str) -> None:
    try:
        import json

        LAST_IMAGES_FOLDER_FILE.write_text(json.dumps({"folder": folder}), encoding="utf-8")
    except Exception:
        pass


def log(msg: str) -> None:
    print(f"[Parallax3D] {msg}", flush=True)


def set_windows_app_id() -> None:
    if sys.platform != "win32":
        return
    try:
        import ctypes

        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_ID)
    except Exception:
        pass


def disable_window_power_throttling() -> None:
    """
    Windows can throttle a minimized app's whole process tree ("Power
    Throttling" / EcoQoS). This app spawns the actual processing subprocess
    from this same process tree, so without opting out, minimizing the
    window can visibly slow or stall an in-progress job even though nothing
    in the app itself paused it. Best-effort: never raises, changes nothing
    about processing behavior/results.
    """
    if sys.platform != "win32":
        return
    try:
        import ctypes
        from ctypes import wintypes

        PROCESS_POWER_THROTTLING_CURRENT_VERSION = 1
        PROCESS_POWER_THROTTLING_EXECUTION_SPEED = 0x1
        ProcessPowerThrottling = 4

        class PROCESS_POWER_THROTTLING_STATE(ctypes.Structure):
            _fields_ = [
                ("Version", wintypes.ULONG),
                ("ControlMask", wintypes.ULONG),
                ("StateMask", wintypes.ULONG),
            ]

        state = PROCESS_POWER_THROTTLING_STATE(
            Version=PROCESS_POWER_THROTTLING_CURRENT_VERSION,
            ControlMask=PROCESS_POWER_THROTTLING_EXECUTION_SPEED,
            StateMask=0,  # 0 = do not throttle execution speed
        )
        # GetCurrentProcess() returns a pseudo-handle valid for this call.
        handle = ctypes.windll.kernel32.GetCurrentProcess()
        ctypes.windll.kernel32.SetProcessInformation(
            handle,
            ProcessPowerThrottling,
            ctypes.byref(state),
            ctypes.sizeof(state),
        )
    except Exception:
        pass


def ensure_shortcut_with_icon() -> None:
    """Create/update a .lnk with our icon so Windows can show it on the taskbar."""
    if sys.platform != "win32" or not LOGO_ICO.is_file():
        return
    bat = REPO_ROOT / "Parallax3D.bat"
    if not bat.is_file():
        return
    ps = f"""
$ErrorActionPreference = 'Stop'
$ws = New-Object -ComObject WScript.Shell
$sc = $ws.CreateShortcut('{SHORTCUT_PATH.as_posix()}')
$sc.TargetPath = '{bat.as_posix()}'
$sc.WorkingDirectory = '{REPO_ROOT.as_posix()}'
$sc.IconLocation = '{LOGO_ICO.as_posix()},0'
$sc.Description = 'Parallax3D'
$sc.Save()
"""
    try:
        subprocess.run(
            ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps],
            check=False,
            capture_output=True,
            text=True,
        )
    except Exception:
        pass


def _set_hwnd_icons(hwnd: int, ico_path: str) -> None:
    import ctypes

    IMAGE_ICON = 1
    LR_LOADFROMFILE = 0x0010
    WM_SETICON = 0x0080
    ICON_SMALL = 0
    ICON_BIG = 1
    LoadImageW = ctypes.windll.user32.LoadImageW
    SendMessageW = ctypes.windll.user32.SendMessageW
    DestroyIcon = ctypes.windll.user32.DestroyIcon

    for size, which in ((256, ICON_BIG), (32, ICON_BIG), (16, ICON_SMALL)):
        hicon = LoadImageW(0, ico_path, IMAGE_ICON, size, size, LR_LOADFROMFILE)
        if hicon:
            SendMessageW(hwnd, WM_SETICON, which, hicon)


def apply_window_icon(window=None) -> None:
    """Best-effort HWND icon set. Avoid pythonnet / EnumWindows (can freeze WebView2)."""
    if sys.platform != "win32" or not LOGO_ICO.is_file():
        return
    try:
        import ctypes

        hwnd = ctypes.windll.user32.FindWindowW(None, "Parallax3D")
        if hwnd:
            _set_hwnd_icons(int(hwnd), str(LOGO_ICO))
    except Exception:
        pass


class DesktopApi:
    """JS bridge for native dialogs."""

    def browse_folder(self, title: str = "Select dataset or project folder"):
        import webview

        win = _window
        if win is None:
            return None
        try:
            result = win.create_file_dialog(
                webview.FOLDER_DIALOG,
                allow_multiple=False,
                directory=str(Path.home()),
            )
        except TypeError:
            result = win.create_file_dialog(webview.FOLDER_DIALOG)
        if not result:
            return None
        path = result[0] if isinstance(result, (list, tuple)) else result
        return self._interpret_dataset_path(str(path))

    def browse_directory(self, title: str = "Select folder", directory: str | None = None):
        """Return the raw selected folder path (for GNSS base/CORS, not dataset layout)."""
        import webview

        win = _window
        if win is None:
            return None
        start = directory if directory and Path(directory).is_dir() else str(Path.home())
        try:
            result = win.create_file_dialog(
                webview.FOLDER_DIALOG,
                allow_multiple=False,
                directory=start,
            )
        except TypeError:
            result = win.create_file_dialog(webview.FOLDER_DIALOG)
        if not result:
            return None
        path = result[0] if isinstance(result, (list, tuple)) else result
        return {"path": str(Path(path))}

    def browse_obs_file(self, title: str = "Select base observation (.O / .obs)", directory: str | None = None):
        """Pick a RINEX observation file (.obs / .YYo). Folder dialogs hide files — use this instead."""
        # pywebview filters are picky; allow All files so .26O shows on Windows.
        picked = self._browse_open_file(
            title,
            ("RINEX / observation (*.obs;*.26O;*.25O;*.24O)", "All files (*.*)"),
            directory=directory,
        )
        if not picked:
            return None
        return {"path": picked["path"]}

    def browse_obs_files(self, title: str = "Select observation files (.O / .obs)", directory: str | None = None):
        import webview

        win = _window
        if win is None:
            return None
        start = directory if directory and Path(directory).is_dir() else str(Path.home())
        try:
            result = win.create_file_dialog(
                webview.OPEN_DIALOG,
                allow_multiple=True,
                directory=start,
            )
        except TypeError:
            result = win.create_file_dialog(webview.OPEN_DIALOG, allow_multiple=True)
        if not result:
            return None
        raw_paths = result if isinstance(result, (list, tuple)) else [result]
        paths = [str(Path(p)) for p in raw_paths]
        obs = [p for p in paths if Path(p).suffix.lower() == ".obs" or Path(p).suffix.lower().endswith("o")]
        return {"paths": obs or paths}

    def browse_project_parent(self):
        return self.browse_folder("Select project folder (parent of dataset)")

    def browse_images_folder(self, title: str = "Select folder with images"):
        import webview

        win = _window
        if win is None:
            return None
        start_dir = _load_last_images_folder() or str(Path.home())
        try:
            result = win.create_file_dialog(
                webview.FOLDER_DIALOG,
                allow_multiple=False,
                directory=start_dir,
            )
        except TypeError:
            result = win.create_file_dialog(webview.FOLDER_DIALOG)
        if not result:
            return None
        path = Path(result[0] if isinstance(result, (list, tuple)) else result)
        _save_last_images_folder(str(path))
        return self._interpret_images_import(str(path))

    def browse_image_files(self, title: str = "Select image files"):
        import webview

        win = _window
        if win is None:
            return None
        start_dir = _load_last_images_folder() or str(Path.home())
        try:
            result = win.create_file_dialog(
                webview.OPEN_DIALOG,
                allow_multiple=True,
                directory=start_dir,
                file_types=(
                    "Image files (*.jpg;*.jpeg;*.tif;*.tiff;*.png)",
                    "All files (*.*)",
                ),
            )
        except (TypeError, ValueError):
            result = win.create_file_dialog(webview.OPEN_DIALOG, allow_multiple=True)
        if not result:
            return None
        files = [str(p) for p in (result if isinstance(result, (list, tuple)) else [result])]
        if not files:
            return None
        folder = str(Path(files[0]).parent)
        _save_last_images_folder(folder)
        layout = self._interpret_images_import(folder)
        layout["image_files"] = files
        layout["images_path"] = folder
        return layout

    def browse_ubx_file(self, title: str = "Select UBX GPS log", directory: str | None = None):
        picked = self._browse_open_file(
            title,
            ("UBX files (*.ubx)", "All files (*.*)"),
            directory=directory,
        )
        if not picked:
            return None
        ubx = Path(picked["path"])
        out = {"path": str(ubx)}
        # Auto-suggest sibling Euclid files next to the UBX
        folder = ubx.parent
        stem = ubx.stem
        for name in (
            f"{stem}.clicks.csv",
            f"{stem}_clicks.csv",
        ):
            cand = folder / name
            if cand.is_file():
                out["clicks_csv"] = str(cand)
                break
        if "clicks_csv" not in out:
            for cand in folder.glob("*.clicks.csv"):
                out["clicks_csv"] = str(cand)
                break
            if "clicks_csv" not in out:
                for cand in folder.glob("*clicks*.csv"):
                    out["clicks_csv"] = str(cand)
                    break
        # Full trajectory first (<stem>.pos); its _events.pos sidecar is picked
        # up automatically for image matching. trajectory/ is where Parallax3D
        # writes its own PPK output.
        for d in (folder / "trajectory", folder):
            for name in (f"{stem}.pos", f"{stem}_events.pos"):
                cand = d / name
                if cand.is_file():
                    out["pos"] = str(cand)
                    break
            if "pos" in out:
                break
        return out

    def browse_ubx_files(self, title: str = "Select UBX GPS logs", directory: str | None = None):
        import webview

        win = _window
        if win is None:
            return None
        start_dir = directory if directory and Path(directory).is_dir() else str(Path.home())
        try:
            result = win.create_file_dialog(
                webview.OPEN_DIALOG,
                allow_multiple=True,
                directory=start_dir,
                file_types=("UBX files (*.ubx)", "All files (*.*)"),
            )
        except (TypeError, ValueError):
            result = win.create_file_dialog(webview.OPEN_DIALOG, allow_multiple=True)
        if not result:
            return None
        files = [str(p) for p in (result if isinstance(result, (list, tuple)) else [result])]
        ubx_files = [p for p in files if Path(p).suffix.lower() == ".ubx"]
        if not ubx_files:
            return {"paths": [], "error": "Select one or more .ubx files"}
        first = Path(ubx_files[0])
        folder = first.parent
        clicks = []
        for cand in folder.glob("*.clicks.csv"):
            clicks.append(str(cand))
        if not clicks:
            for cand in folder.glob("*clicks*.csv"):
                clicks.append(str(cand))
        pos = []
        for ubx in ubx_files:
            stem = Path(ubx).stem
            found = None
            for d in (Path(ubx).parent / "trajectory", Path(ubx).parent):
                for name in (f"{stem}.pos", f"{stem}_events.pos"):
                    cand = d / name
                    if cand.is_file():
                        found = str(cand)
                        break
                if found:
                    break
            if found:
                pos.append(found)
        return {"paths": ubx_files, "clicks_csv": clicks, "pos": pos, "folder": str(folder)}

    def browse_clicks_csv(self, title: str = "Select clicks CSV", directory: str | None = None):
        # pywebview only allows simple extensions like *.csv (not *.clicks.csv)
        return self._browse_open_file(
            title,
            ("CSV files (*.csv)", "All files (*.*)"),
            directory=directory,
        )

    def browse_gnss_file(self, title: str = "Select file", kind: str = "any", directory: str | None = None):
        """One GNSS input for the Kinematic / Static / Stop & Go / Convert modes.
        kind: obs (RINEX observation), nav (RINEX navigation), csv, log (UBX / RTCM3)."""
        years = range(15, 40)
        types = {
            "obs": ("RINEX observation (*.obs;*.rnx;%s)" % ";".join("*.%02dO" % y for y in years),),
            "nav": ("RINEX navigation (*.nav;*.rnx;%s)" % ";".join(
                "*.%02d%s" % (y, t) for y in years for t in ("P", "N", "G", "L", "C", "J")),),
            "csv": ("CSV files (*.csv)",),
            "log": ("Raw GNSS log (*.ubx;*.rtcm3;*.rtcm)",),
            # Static processing receiver: a raw UBX log or a RINEX observation file.
            "raw": ("Raw log or RINEX observation (*.ubx;*.obs;*.rnx;%s)" % ";".join("*.%02dO" % y for y in years),),
        }.get(kind, ())
        return self._browse_open_file(title, types + ("All files (*.*)",), directory=directory)

    def browse_gnss_files(self, title: str = "Select files", kind: str = "any", directory: str | None = None):
        """Several GNSS inputs at once (e.g. all navigation files of a base station)."""
        import webview

        win = _window
        if win is None:
            return None
        years = range(15, 40)
        types = {
            "obs": ("RINEX observation (*.obs;*.rnx;%s)" % ";".join("*.%02dO" % y for y in years),),
            "nav": ("RINEX navigation (*.nav;*.rnx;%s)" % ";".join(
                "*.%02d%s" % (y, t) for y in years for t in ("P", "N", "G", "L", "C", "J", "Q", "I", "H")),),
        }.get(kind, ()) + ("All files (*.*)",)
        start_dir = directory if directory and Path(directory).is_dir() else str(Path.home())
        try:
            result = win.create_file_dialog(webview.OPEN_DIALOG, allow_multiple=True, directory=start_dir, file_types=types)
        except (TypeError, ValueError):
            result = win.create_file_dialog(webview.OPEN_DIALOG, allow_multiple=True)
        if not result:
            return None
        files = [str(Path(p)) for p in (result if isinstance(result, (list, tuple)) else [result])]
        return {"paths": files}

    def browse_gcp_file(self, title: str = "Select GCP points file", directory: str | None = None):
        # Ground-coordinate GCP import (survey export from RTK/RTS field units, e.g. RTK-receiver CSV).
        # Path selection only here — parsing/conversion into the project gcp_list.txt is separate.
        return self._browse_open_file(
            title,
            ("GCP files (*.txt;*.csv;*.xlsx;*.xls;*.dat;*.pts;*.xyz;*.gcp)", "Text files (*.txt;*.csv;*.dat;*.pts;*.xyz;*.gcp)", "Excel (*.xlsx;*.xls)", "All files (*.*)"),
            directory=directory,
        )

    def browse_ply_file(self, title: str = "Open point cloud (.ply)", directory: str | None = None):
        picked = self._browse_open_file(
            title,
            ("PLY point cloud (*.ply)", "All files (*.*)"),
            directory=directory,
        )
        if not picked:
            return None
        path = Path(picked["path"])
        if path.suffix.lower() != ".ply":
            return {"path": str(path), "error": "Select a .ply point cloud file"}
        return {"path": str(path), "name": path.name}

    def _browse_open_file(
        self,
        title: str,
        file_types: tuple,
        directory: str | None = None,
    ):
        import webview

        win = _window
        if win is None:
            return None
        start_dir = directory if directory and Path(directory).is_dir() else str(Path.home())
        try:
            result = win.create_file_dialog(
                webview.OPEN_DIALOG,
                allow_multiple=False,
                directory=start_dir,
                file_types=file_types,
            )
        except (TypeError, ValueError):
            try:
                result = win.create_file_dialog(
                    webview.OPEN_DIALOG,
                    allow_multiple=False,
                    directory=start_dir,
                    file_types=("All files (*.*)",),
                )
            except Exception:
                result = win.create_file_dialog(webview.OPEN_DIALOG)
        if not result:
            return None
        path = result[0] if isinstance(result, (list, tuple)) else result
        return {"path": str(path)}

    @staticmethod
    def _interpret_images_import(path: str) -> dict:
        """Map a selected folder to project/dataset/images for the wizard."""
        p = Path(path)
        if _is_photo_dirname(p.name) and p.is_dir():
            dataset = p.parent
            return {
                "project_path": str(dataset.parent),
                "dataset_name": dataset.name,
                "images_path": str(p),
                "image_files": None,
            }
        if _photo_dir(p):
            return {
                "project_path": str(p.parent),
                "dataset_name": p.name,
                "images_path": _photo_dir(p),
                "image_files": None,
            }
        # Flat folder of images = dataset root
        return {
            "project_path": str(p.parent),
            "dataset_name": p.name,
            "images_path": str(p),
            "image_files": None,
        }

    @staticmethod
    def _has_images(path: Path) -> bool:
        try:
            return any(
                f.is_file()
                and f.suffix.lower() in {".jpg", ".jpeg", ".tif", ".tiff", ".png"}
                for f in path.iterdir()
            )
        except OSError:
            return False

    @staticmethod
    def _has_existing_products(path: Path) -> bool:
        known_files = (
            path / "parallax3d_products" / "parallax3d_dense_cloud.ply",
            path / "parallax3d_products" / "parallax3d_georeferenced_cloud.laz",
            path / "parallax3d_products" / "parallax3d_georeferenced_cloud.las",
            path / "parallax3d_products" / "parallax3d_orthomosaic.tif",
            path / "parallax3d_products" / "parallax3d_orthomosaic.png",
            path / "parallax3d_preview" / "general_engine_point_cloud.ply",
            path / "2. Dense cloud & mesh" / "point_cloud" / "point_cloud.ply",
            path / "2. Dense cloud & mesh" / "point_cloud" / "georeferenced_model.laz",
            path / "3. DSM & orthomosaic" / "orthomosaic" / "orthophoto.tif",
            path / "odm_filterpoints" / "point_cloud.ply",
            path / "odm_georeferencing" / "odm_georeferenced_model.ply",
            path / "odm_georeferencing" / "odm_georeferenced_model.laz",
            path / "odm_georeferencing" / "odm_georeferenced_model.las",
            path / "odm_orthophoto" / "odm_orthophoto.tif",
            path / "odm_orthophoto" / "odm_orthophoto.png",
            path / "opensfm" / "undistorted" / "depthmaps" / "merged.ply",
            path / "opensfm" / "undistorted" / "openmvs" / "scene_dense.ply",
            path / "odm_openmvs" / "scene_dense.ply",
        )
        if any(f.is_file() for f in known_files):
            return True
        product_dirs = (path / "parallax3d_products", path / "parallax3d_preview")
        for folder in product_dirs:
            if not folder.is_dir():
                continue
            try:
                for f in folder.iterdir():
                    if not f.is_file():
                        continue
                    name = f.name.lower()
                    suffix = f.suffix.lower()
                    if suffix in {".ply", ".las", ".laz"}:
                        return True
                    if suffix in {".tif", ".tiff", ".png", ".jpg", ".jpeg"} and (
                        "ortho" in name or "mosaic" in name
                    ):
                        return True
            except OSError:
                continue
        try:
            for f in path.iterdir():
                if not f.is_file():
                    continue
                name = f.name.lower()
                suffix = f.suffix.lower()
                if suffix in {".ply", ".las", ".laz"}:
                    return True
                if suffix in {".tif", ".tiff", ".png", ".jpg", ".jpeg"} and (
                    "ortho" in name or "mosaic" in name
                ):
                    return True
        except OSError:
            pass
        return False

    @classmethod
    def _dataset_score(cls, path: Path) -> int:
        score = 0
        if _photo_dir(path):
            score += 20
        if cls._has_images(path):
            score += 10
        if cls._has_existing_products(path):
            score += 50
        if (path / "geo.txt").is_file():
            score += 5
        return score

    @classmethod
    def _find_dataset_under_project(cls, path: Path) -> Path | None:
        if cls._dataset_score(path) > 0:
            return path
        try:
            candidates = [p for p in path.iterdir() if p.is_dir()]
        except OSError:
            return None
        ranked = sorted(
            ((cls._dataset_score(p), p) for p in candidates),
            key=lambda item: (item[0], item[1].stat().st_mtime if item[1].exists() else 0),
            reverse=True,
        )
        for score, candidate in ranked:
            if score > 0:
                return candidate
        return None

    @staticmethod
    def _interpret_dataset_path(path: str) -> dict:
        p = Path(path)
        # If user picked .../dataset/images → project=parent.parent, dataset=parent.name
        if _is_photo_dirname(p.name) and p.is_dir():
            dataset = p.parent
            return {
                "project_path": str(dataset.parent),
                "dataset_name": dataset.name,
                "images_path": str(p),
                "has_products": DesktopApi._has_existing_products(dataset),
            }
        # If user picked .../dataset (contains images)
        if _photo_dir(p):
            return {
                "project_path": str(p.parent),
                "dataset_name": p.name,
                "images_path": _photo_dir(p),
                "has_products": DesktopApi._has_existing_products(p),
            }
        # Flat dataset with images in the folder itself
        has_img = DesktopApi._has_images(p)
        if has_img:
            return {
                "project_path": str(p.parent),
                "dataset_name": p.name,
                "images_path": str(p),
                "has_products": DesktopApi._has_existing_products(p),
            }
        dataset = DesktopApi._find_dataset_under_project(p)
        if dataset is not None:
            images = Path(_photo_dir(dataset) or (dataset / "Images"))
            return {
                "project_path": str(dataset.parent),
                "dataset_name": dataset.name,
                "images_path": str(images if images.is_dir() else dataset) if images.is_dir() or DesktopApi._has_images(dataset) else None,
                "has_products": DesktopApi._has_existing_products(dataset),
            }
        # Otherwise treat as project parent folder
        return {
            "project_path": str(p),
            "dataset_name": "",
            "images_path": None,
            "has_products": False,
        }


def ensure_python_deps() -> None:
    def _ensure_gdal() -> None:
        try:
            from osgeo import gdal  # noqa: F401
            return
        except ImportError:
            pass
        log("Installing GDAL Windows wheel via gdal-installer…")
        log("(Do NOT use: pip install osgeo — that package is a stub and will fail.)")
        subprocess.check_call(
            [sys.executable, "-m", "pip", "install", "gdal-installer"],
            cwd=str(REPO_ROOT),
        )
        install_gdal = shutil.which("install-gdal") or shutil.which("install-gdal.exe")
        if not install_gdal:
            candidate = Path(sys.executable).resolve().parent / "Scripts" / "install-gdal.exe"
            if candidate.is_file():
                install_gdal = str(candidate)
        if not install_gdal:
            raise RuntimeError(
                "GDAL (osgeo) is required. On Windows run:\n"
                "  pip install gdal-installer\n"
                "  install-gdal\n"
                "Do not run: pip install osgeo"
            )
        subprocess.check_call([install_gdal], cwd=str(REPO_ROOT))
        try:
            from osgeo import gdal  # noqa: F401
        except ImportError as exc:
            raise RuntimeError(
                "GDAL install finished but `from osgeo import gdal` still fails. "
                "Restart the terminal and try again."
            ) from exc

    try:
        import fastapi  # noqa: F401
        import uvicorn  # noqa: F401
        import webview  # noqa: F401
        import piexif  # noqa: F401
        import pyubx2  # noqa: F401
        try:
            import vmem  # noqa: F401
        except ImportError:
            import psutil  # noqa: F401
    except ImportError:
        req = BACKEND_ROOT / "api" / "requirements.txt"
        log("Installing desktop/API Python packages…")
        subprocess.check_call(
            [sys.executable, "-m", "pip", "install", "-r", str(req)],
            cwd=str(REPO_ROOT),
        )
    _ensure_gdal()


def npm_cmd() -> str:
    npm = shutil.which("npm") or shutil.which("npm.cmd")
    if not npm:
        raise RuntimeError(
            "npm was not found. Install Node.js from https://nodejs.org and try again "
            "(only needed to rebuild the UI; a packaged install should already include frontend/dist)."
        )
    return npm


def ensure_frontend(rebuild: bool = False) -> None:
    """
    Prefer a prebuilt frontend/dist (installer / prior build).
    Only invoke npm when a rebuild is requested or dist is missing.
    """
    dist_index = DIST_DIR / "index.html"
    if dist_index.is_file() and not rebuild:
        log("Frontend build found — skipping npm.")
        return

    if not FRONTEND_ROOT.joinpath("package.json").is_file():
        raise RuntimeError(
            f"UI is missing.\nExpected prebuilt files at:\n  {dist_index}\n"
            f"Or frontend sources at:\n  {FRONTEND_ROOT / 'package.json'}\n"
            "Reinstall Parallax3D, or build with: cd frontend && npm install && npm run build"
        )

    npm = npm_cmd()
    if not (FRONTEND_ROOT / "node_modules").is_dir():
        log("Installing frontend packages (npm install)…")
        subprocess.check_call([npm, "install"], cwd=str(FRONTEND_ROOT), shell=False)

    log("Building frontend (npm run build)…")
    subprocess.check_call([npm, "run", "build"], cwd=str(FRONTEND_ROOT), shell=False)
    if not dist_index.is_file():
        raise RuntimeError(f"Frontend build did not produce {dist_index}")


def wait_for_api(timeout: float = 60.0) -> None:
    deadline = time.time() + timeout
    last_err = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(f"{URL}/api/health", timeout=1.5) as resp:
                if resp.status == 200:
                    return
        except Exception as exc:  # noqa: BLE001
            last_err = exc
            time.sleep(0.35)
    raise RuntimeError(f"API did not start on {URL}: {last_err}")


def _api_alive() -> bool:
    try:
        with urllib.request.urlopen(f"{URL}/api/health", timeout=1.5) as resp:
            return resp.status == 200
    except Exception:  # noqa: BLE001
        return False


def _api_detach() -> bool:
    """Tell the backend this window closed. False when the backend did not answer."""
    try:
        req = urllib.request.Request(f"{URL}/api/desktop/detach", data=b"", method="POST")
        with urllib.request.urlopen(req, timeout=5) as resp:
            import json

            info = json.loads(resp.read().decode("utf-8") or "{}")
        if info.get("running"):
            log("%s run(s) still going: the backend keeps running for them." % info["running"])
        return True
    except Exception:  # noqa: BLE001
        return False


def start_api(python_exe: str | None = None) -> subprocess.Popen:
    env = os.environ.copy()
    existing = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = str(BACKEND_ROOT) + (os.pathsep + existing if existing else "")
    env["PARALLAX3D_PORT"] = str(PORT)
    # Keep SuperBuild bins off PATH for the API host process (WebView parent).
    # Processing jobs inject engine PATH separately in launcher.apply_win32_engine_env.
    py = python_exe or sys.executable
    log(f"Starting backend API on {URL} …")
    log_dir = REPO_ROOT / "backend" / "api" / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    api_log = open(log_dir / "api.log", "a", encoding="utf-8", errors="replace")
    creationflags = 0
    if sys.platform == "win32":
        creationflags = subprocess.CREATE_NEW_PROCESS_GROUP  # type: ignore[attr-defined]
    return subprocess.Popen(
        [
            py,
            "-m",
            "uvicorn",
            "api.server:app",
            "--host",
            HOST,
            "--port",
            str(PORT),
            "--app-dir",
            str(BACKEND_ROOT),
        ],
        cwd=str(BACKEND_ROOT),
        env=env,
        stdout=api_log,
        stderr=api_log,
        creationflags=creationflags,
    )


def stop_api(proc: subprocess.Popen | None) -> None:
    if not proc or proc.poll() is not None:
        return
    try:
        if sys.platform == "win32":
            subprocess.run(
                ["taskkill", "/PID", str(proc.pid), "/T", "/F"],
                capture_output=True,
                check=False,
            )
        else:
            proc.terminate()
            proc.wait(timeout=8)
    except Exception:
        pass


def open_desktop_window() -> None:
    global _window
    import webview

    api = DesktopApi()
    log("Opening Parallax3D app window…")
    window_kwargs = dict(
        title="Parallax3D",
        url=URL,
        js_api=api,
        width=1440,
        height=900,
        min_size=(1100, 720),
        maximized=True,
        background_color="#F5F5F7",
        text_select=True,
    )
    try:
        if LOGO_ICO.is_file():
            _window = webview.create_window(**window_kwargs, icon=str(LOGO_ICO))
        else:
            _window = webview.create_window(**window_kwargs)
    except TypeError:
        _window = webview.create_window(**window_kwargs)

    def _on_shown():
        def _later():
            time.sleep(0.8)
            try:
                apply_window_icon(_window)
            except Exception:
                pass

        threading.Thread(target=_later, daemon=True).start()

    try:
        _window.events.shown += _on_shown
    except Exception:
        pass

    start_kwargs = {"debug": False}
    if LOGO_ICO.is_file():
        start_kwargs["icon"] = str(LOGO_ICO)
    try:
        webview.start(**start_kwargs)
    except TypeError:
        start_kwargs.pop("icon", None)
        webview.start(**start_kwargs)


def _sanitize_ui_path() -> None:
    """Remove SuperBuild bin dirs from PATH so WebView2 does not load engine DLLs."""
    if sys.platform != "win32":
        return
    sb = str((BACKEND_ROOT / "SuperBuild" / "install" / "bin").resolve()).lower()
    parts = []
    for p in os.environ.get("PATH", "").split(os.pathsep):
        if not p:
            continue
        low = p.replace("/", "\\").lower()
        if sb and sb in low:
            continue
        if "superbuild\\install\\bin" in low:
            continue
        parts.append(p)
    os.environ["PATH"] = os.pathsep.join(parts)


def main() -> int:
    set_windows_app_id()
    disable_window_power_throttling()
    _sanitize_ui_path()
    ensure_shortcut_with_icon()
    os.chdir(REPO_ROOT)
    rebuild = "--rebuild" in sys.argv or os.environ.get("PARALLAX3D_REBUILD") == "1"

    try:
        ensure_python_deps()
        ensure_frontend(rebuild=rebuild)
    except Exception as exc:
        log(f"Setup failed: {exc}")
        if sys.platform == "win32":
            input("Press Enter to close…")
        return 1

    api = None
    try:
        if _api_alive():
            # another Parallax3D window is open: use its backend (its runs keep going)
            log(f"Using the Parallax3D backend that is already running on {URL}.")
        else:
            api = start_api(python_exe=sys.executable)
            wait_for_api()
        open_desktop_window()
    except Exception as exc:
        log(f"Launch failed: {exc}")
        if sys.platform == "win32":
            input("Press Enter to close…")
        if api is not None:
            stop_api(api)
        return 1
    # Window closed. Never kill the backend here: another window may use it and runs may be going.
    # It stops by itself once no window and no run is left (server.py, /api/desktop/detach).
    if not _api_detach() and api is not None:
        log("Shutting down backend…")
        stop_api(api)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
