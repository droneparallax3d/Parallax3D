# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Parallax3D's own quality report.

Replaces the OpenSfM-generated PDF, which lived in SuperBuild/install and was
therefore wiped by every rebuild, and which reported a different, thinner set
of figures than a survey deliverable is expected to carry.

Every number here is READ from an artefact the run actually produced --
stats.json, gps_residuals.csv, options.json, benchmark.txt, proj.txt, the
OpenSfM stats figures. Nothing is estimated, and a value whose artefact is
missing is printed as "Not available" rather than filled in with a plausible
number: a quality report that guesses is worse than one with gaps.
"""

from __future__ import annotations

import csv
import json
import logging
import math
import os
from opendm import layout_paths as _lp
import platform
import re
from datetime import datetime
from typing import Any, Dict, List, Optional, Sequence, Tuple

from fpdf import FPDF

PAPER = (255, 255, 255)
ACCENT = (0, 134, 148)
NAVY = (12, 28, 54)
TEAL_DEEP = (7, 84, 108)
INK = (17, 32, 58)
MUTED = (92, 108, 130)
SOFT = (146, 160, 178)
RULE = (219, 228, 237)
HEAD_BG = (235, 244, 248)
SHADE = (245, 249, 251)
OK_GREEN = (14, 146, 98)
OK_BG = (222, 243, 234)
WARN_AMBER = (224, 142, 12)
WARN_BG = (253, 241, 215)
WARN_INK = (92, 71, 6)
BAD_RED = (204, 56, 60)

NA = "Not available"


def _quiet_report_dependency_logs() -> None:
    """Keep third-party PDF/plot debug chatter out of the user console."""
    for name in (
        "matplotlib",
        "matplotlib.font_manager",
        "PIL",
        "fpdf",
        "fpdf.fpdf",
    ):
        logging.getLogger(name).setLevel(logging.WARNING)


_quiet_report_dependency_logs()


# --------------------------------------------------------------------------
# input readers -- each one returns None/{} when its artefact is absent
# --------------------------------------------------------------------------

def _read_json(path: str) -> Optional[Dict]:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _read_benchmark(path: str, reused: Optional[set] = None) -> List[Tuple[str, float]]:
    """Latest runtime of every stage, in the order the stages ran.

    A partial rerun (a GCP update) appends a "# partial rerun" marker; a stage
    whose latest time is from before the last marker was not redone, and its
    name is added to `reused` so the report can say so.
    """
    latest: Dict[str, float] = {}
    order: List[str] = []
    stamp: Dict[str, int] = {}
    epoch = 0
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                if line.startswith("# partial rerun"):
                    epoch += 1
                    continue
                if "runtime:" not in line:
                    continue
                name, _, rest = line.partition("runtime:")
                try:
                    seconds = float(rest.strip().split()[0])
                except (ValueError, IndexError):
                    continue
                name = name.strip()
                if name not in latest:
                    order.append(name)
                latest[name] = seconds
                stamp[name] = epoch
    except OSError:
        pass
    if reused is not None:
        reused.update(n for n in order if stamp[n] < epoch)
    return [(n, latest[n]) for n in order]


def _read_text(path: str) -> Optional[str]:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except OSError:
        return None


def _matched_per_image(pair_csv: str) -> Dict[str, float]:
    """Verified matches per image, summed over every pair it appears in.

    This is the same quantity reference software reports as "matched 2D keypoints per
    image"; it is computed from the real per-pair match log rather than
    inferred from the feature counts.
    """
    totals: Dict[str, int] = {}
    try:
        with open(pair_csv, "r", encoding="utf-8", errors="replace", newline="") as f:
            for row in csv.DictReader(f):
                try:
                    verified = int(float(row.get("verified_matches") or 0))
                except (TypeError, ValueError):
                    continue
                for key in ("image_a", "image_b"):
                    name = row.get(key)
                    if name:
                        totals[name] = totals.get(name, 0) + verified
    except OSError:
        return {}
    if not totals:
        return {}
    values = sorted(totals.values())
    n = len(values)
    return {
        "min": float(values[0]),
        "max": float(values[-1]),
        "mean": float(sum(values)) / n,
        "median": float(values[n // 2] if n % 2 else (values[n // 2 - 1] + values[n // 2]) / 2.0),
        "images": n,
    }


def _gps_residual_histogram(csv_path: str, accuracy_m: Optional[float] = None,
                            rejected_out: Optional[List[Tuple[str, float, float, float]]] = None
                            ) -> Tuple[List[List[str]], Dict[str, Dict[str, float]]]:
    """Distribution of per-image geolocation error, in metres, per axis.

    Mirrors the reference software's "Absolute Geolocation Variance": what share of the images
    fall inside each error band, plus mean / sigma / RMS per axis.

    3 Dec 2026: like the reference software, images whose GPS was rejected as an outlier
    (gps_inlier = False) are left out of the bands and the statistics; they are returned in
    rejected_out so the report can list them. Bands run from -1.5 to +1.5 x the largest image
    accuracy (accuracy_m) when it is known. Cadastre: one photo with a 59 m GPS error had made
    the X RMS 7.05 m; without it 1.85 m (reference 2.13 m, which also leaves that photo out).
    """
    dx: List[float] = []
    dy: List[float] = []
    dz: List[float] = []
    try:
        with open(csv_path, "r", encoding="utf-8", errors="replace", newline="") as f:
            for row in csv.DictReader(f):
                try:
                    vx, vy, vz = float(row["dx"]), float(row["dy"]), float(row["dz"])
                except (KeyError, TypeError, ValueError):
                    continue
                if str(row.get("gps_inlier", "true")).strip().lower() == "false":
                    if rejected_out is not None:
                        rejected_out.append((str(row.get("image_name", "")), vx, vy, vz))
                    continue
                dx.append(vx)
                dy.append(vy)
                dz.append(vz)
    except OSError:
        return [], {}
    if not dx:
        return [], {}

    if accuracy_m and accuracy_m > 0:
        step = 1.5 * float(accuracy_m) / 5.0
    else:
        spread = max(max(abs(v) for v in axis) for axis in (dx, dy, dz))
        step = max(spread / 5.0, 1e-6)
    edges = [-math.inf] + [round(step * k, 4) for k in range(-5, 6)] + [math.inf]

    rows: List[List[str]] = []
    total = float(len(dx))
    for lo, hi in zip(edges[:-1], edges[1:]):
        def share(values: Sequence[float]) -> str:
            hits = sum(1 for v in values if lo <= v < hi)
            return "%.2f" % (hits / total * 100.0)
        rows.append([
            "-" if lo == -math.inf else "%.3f" % lo,
            "-" if hi == math.inf else "%.3f" % hi,
            share(dx), share(dy), share(dz),
        ])

    def summarise(values: Sequence[float]) -> Dict[str, float]:
        n = float(len(values))
        mean = sum(values) / n
        var = sum((v - mean) ** 2 for v in values) / n
        rms = math.sqrt(sum(v * v for v in values) / n)
        return {"mean": mean, "sigma": math.sqrt(var), "rms": rms, "n": n}

    return rows, {"x": summarise(dx), "y": summarise(dy), "z": summarise(dz)}


def _relative_geolocation(csv_path: str, xy_sigma: Optional[float],
                          z_sigma: Optional[float]) -> Tuple[List[List[str]], List[float]]:
    """Each image's geolocation error measured in its OWN accuracy.

    The absolute table says how many metres an image moved; this says whether
    that move is within what the receiver claimed. An error of 4 m is fine for
    a 5 m prior and alarming for a 0.05 m one, so this is the honest check of
    whether the GPS and the reconstruction agree. Mirrors the reference software's "Relative
    Geolocation Variance": the share of images inside 1, 2 and 3 times their
    accuracy, per axis.
    """
    if not xy_sigma or not z_sigma:
        return [], []
    dx: List[float] = []
    dy: List[float] = []
    dz: List[float] = []
    try:
        with open(csv_path, "r", encoding="utf-8", errors="replace", newline="") as f:
            for row in csv.DictReader(f):
                try:
                    dx.append(float(row["dx"]))
                    dy.append(float(row["dy"]))
                    dz.append(float(row["dz"]))
                except (KeyError, TypeError, ValueError):
                    continue
    except OSError:
        return [], []
    if not dx:
        return [], []

    total = float(len(dx))
    axes = ((dx, float(xy_sigma)), (dy, float(xy_sigma)), (dz, float(z_sigma)))
    rows: List[List[str]] = []
    for k in (1, 2, 3):
        shares = []
        for values, sigma in axes:
            hits = sum(1 for v in values if abs(v) <= k * sigma)
            shares.append("%.2f" % (hits / total * 100.0))
        rows.append(["[-%.2f, %.2f]" % (k, k)] + shares)
    return rows, [float(xy_sigma), float(xy_sigma), float(z_sigma)]


def _image_position_rows(csv_path: str) -> List[Dict[str, Any]]:
    """Recorded and bundle-adjusted image positions in one coordinate frame.

    gps_x/y/z are the initial image geolocation values after the same project
    coordinate transform used for the residual calculation. opt_x/y/z are the
    optimized camera centres from bundle adjustment in that same frame.
    """
    rows: List[Dict[str, Any]] = []
    try:
        with open(csv_path, "r", encoding="utf-8", errors="replace", newline="") as f:
            for row in csv.DictReader(f):
                try:
                    rows.append({
                        "image_name": row.get("image_name") or "",
                        "gps_x": float(row["gps_x"]),
                        "gps_y": float(row["gps_y"]),
                        "gps_z": float(row["gps_z"]),
                        "opt_x": float(row["opt_x"]),
                        "opt_y": float(row["opt_y"]),
                        "opt_z": float(row["opt_z"]),
                        "horizontal_error": float(row["horizontal_error"]),
                        "total_3d_error": float(row["total_3d_error"]),
                        "gps_inlier": str(row.get("gps_inlier", "")).strip().lower() == "true",
                    })
                except (KeyError, TypeError, ValueError):
                    continue
    except OSError:
        return []
    return sorted(rows, key=lambda r: r["image_name"])


# --------------------------------------------------------------------------
# geolocation figures (standard "Geolocation Details" visuals)
# --------------------------------------------------------------------------

_BLUE = "#2a78d6"      # initial (recorded) positions
_GREEN = "#1f9e4a"     # computed (bundle-adjusted) positions
_TRACK = "#35c435"     # flight line through the initial positions
_PLOT_BG = "#f2faf2"
_AXIS_INK = "#52514e"
_AXIS_COLORS = ("#2a78d6", "#eb6834", "#1baf7a")   # X / Y / Z bars


def _pyplot():
    _quiet_report_dependency_logs()
    import matplotlib

    try:
        matplotlib.use("Agg", force=True)
    except Exception:
        pass
    _quiet_report_dependency_logs()
    import matplotlib.pyplot as plt

    return plt


def _flight_order(project_root: str, rows: List[Dict[str, Any]]) -> Tuple[List[Dict[str, Any]], str]:
    """Images in capture order. Uses EXIF capture time when the images carry
    real, distinct times; many cameras write one default date for every
    image, and then the file-name order (the camera's counter) is used."""
    times: Dict[str, float] = {}
    for row in rows:
        data = _read_json(_lp.find(project_root, "opensfm", "exif", row["image_name"] + ".exif")) or {}
        value = data.get("capture_time")
        if isinstance(value, (int, float)) and value > 0:
            times[row["image_name"]] = float(value)
    if len(set(times.values())) >= max(2, int(0.8 * len(rows))):
        ordered = sorted(rows, key=lambda r: (times.get(r["image_name"], math.inf), r["image_name"]))
        return ordered, "capture time"
    return sorted(rows, key=lambda r: r["image_name"]), "image file name"


def _nice_length(span: float) -> float:
    target = max(span / 5.0, 1e-6)
    base = 10 ** math.floor(math.log10(target))
    for step in (1, 2, 5, 10):
        if base * step >= target:
            return base * step
    return base * 10


def _scale_bar(ax, xlim: Tuple[float, float], ylim: Tuple[float, float]) -> None:
    length = _nice_length(xlim[1] - xlim[0])
    x0 = xlim[0] + 0.03 * (xlim[1] - xlim[0])
    y0 = ylim[0] + 0.05 * (ylim[1] - ylim[0])
    ax.plot([x0, x0 + length], [y0, y0], color="#222222", lw=2, solid_capstyle="butt", zorder=5)
    label = ("%g m" % length) if length >= 1 else ("%g cm" % (length * 100))
    ax.text(x0 + length / 2.0, y0 + 0.02 * (ylim[1] - ylim[0]), label, ha="center", va="bottom",
            fontsize=6.5, color="#222222", zorder=6, bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="none", alpha=0.85))


def _padded(values: Sequence[float], pad_ratio: float = 0.06, minimum: float = 1.0) -> Tuple[float, float]:
    lo, hi = min(values), max(values)
    span = max(hi - lo, minimum)
    mid = (lo + hi) / 2.0
    half = span / 2.0 * (1.0 + 2 * pad_ratio)
    return mid - half, mid + half


def _frame(ax) -> None:
    ax.set_facecolor(_PLOT_BG)
    for spine in ax.spines.values():
        spine.set_color("#222222")
        spine.set_linewidth(0.8)


def plot_initial_positions(project_root: str, rows: List[Dict[str, Any]], out_png: str) -> Optional[str]:
    """Top view of the recorded image positions, joined in capture order and
    starting from the large dot (reference software Figure "Initial Image Positions")."""
    if len(rows) < 2:
        return None
    ordered, order_by = _flight_order(project_root, rows)
    xs = [r["gps_x"] for r in ordered]
    ys = [r["gps_y"] for r in ordered]
    xlim = _padded(xs)
    ylim = _padded(ys)
    aspect = (ylim[1] - ylim[0]) / (xlim[1] - xlim[0])
    plt = _pyplot()
    fig, ax = plt.subplots(figsize=(7.2, max(2.4, min(7.0, 7.2 * aspect))), dpi=200)
    _frame(ax)
    ax.plot(xs, ys, color=_TRACK, lw=1.1, zorder=1)
    ax.scatter(xs, ys, s=5, color=_BLUE, zorder=2, linewidths=0)
    ax.scatter(xs[:1], ys[:1], s=46, color=_BLUE, zorder=3, edgecolors="white", linewidths=0.8)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xticks([])
    ax.set_yticks([])
    _scale_bar(ax, xlim, ylim)
    fig.savefig(out_png, bbox_inches="tight", pad_inches=0.04, facecolor="white")
    plt.close(fig)
    return order_by


def plot_computed_positions(rows: List[Dict[str, Any]], gcps: List[Dict[str, Any]], out_png: str) -> bool:
    """Initial vs computed image positions, and surveyed vs computed GCPs, in a
    top view (XY) with a front view (XZ) below and a side view (YZ) at the right."""
    if not rows:
        return False
    plt = _pyplot()
    from matplotlib.lines import Line2D

    all_x = [r["gps_x"] for r in rows] + [r["opt_x"] for r in rows]
    all_y = [r["gps_y"] for r in rows] + [r["opt_y"] for r in rows]
    all_z = [r["gps_z"] for r in rows] + [r["opt_z"] for r in rows]
    for g in gcps:
        all_x += [g["x"], g["cx"]]
        all_y += [g["y"], g["cy"]]
        all_z += [g["z"], g["cz"]]
    xlim, ylim, zlim = _padded(all_x), _padded(all_y), _padded(all_z, 0.12)
    ratio = (ylim[1] - ylim[0]) / (xlim[1] - xlim[0])
    ratio = max(0.35, min(ratio, 1.6))
    side = 0.24
    width = 7.2
    height = width * (ratio + side) / (1.0 + side)

    fig = plt.figure(figsize=(width, height), dpi=200)
    grid = fig.add_gridspec(2, 2, width_ratios=[1.0, side], height_ratios=[ratio, side],
                            wspace=0.03, hspace=0.03)
    top = fig.add_subplot(grid[0, 0])
    front = fig.add_subplot(grid[1, 0])
    right = fig.add_subplot(grid[0, 1])

    def draw(ax, key_a: str, key_b: str, gkey_a: str, gkey_b: str, name_gcps: bool = False) -> None:
        _frame(ax)
        ax.scatter([r["gps_" + key_a] for r in rows], [r["gps_" + key_b] for r in rows],
                   s=7, color=_BLUE, linewidths=0, zorder=2)
        ax.scatter([r["opt_" + key_a] for r in rows], [r["opt_" + key_b] for r in rows],
                   s=16, facecolors="none", edgecolors=_GREEN, linewidths=0.7, zorder=3)
        if gcps:
            ax.scatter([g[gkey_a] for g in gcps], [g[gkey_b] for g in gcps],
                       s=46, marker="x", color=_BLUE, linewidths=1.1, zorder=4)
            ax.scatter([g["c" + gkey_a] for g in gcps], [g["c" + gkey_b] for g in gcps],
                       s=46, marker="+", color=_GREEN, linewidths=1.1, zorder=5)
            # Which marker is which GCP: named in the top view, the one with
            # room for it. In the front and side views the points of a survey
            # sit almost on top of each other and the names would only overlap.
            if name_gcps:
                for g in gcps:
                    label = str(g.get("label") or "").strip()
                    if not label:
                        continue
                    ax.annotate(label, (g[gkey_a], g[gkey_b]), textcoords="offset points",
                                xytext=(6, 5), fontsize=6, color=_AXIS_INK, zorder=6,
                                bbox=dict(boxstyle="round,pad=0.15", facecolor="white",
                                          edgecolor="none", alpha=0.75))

    draw(top, "x", "y", "x", "y", name_gcps=True)
    top.set_xlim(*xlim)
    top.set_ylim(*ylim)
    top.set_xticks([])
    top.set_yticks([])
    top.text(0.01, 0.985, "Top view (XY)", transform=top.transAxes, ha="left", va="top",
             fontsize=6.5, color=_AXIS_INK, zorder=6, bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="none", alpha=0.85))
    _scale_bar(top, xlim, ylim)

    draw(front, "x", "z", "x", "z")
    front.set_xlim(*xlim)
    front.set_ylim(*zlim)
    front.set_xticks([])
    front.tick_params(axis="y", labelsize=5.5, colors=_AXIS_INK, length=2)
    front.set_ylabel("Z [m]", fontsize=6, color=_AXIS_INK)
    front.text(0.99, 0.06, "Front view (XZ)", transform=front.transAxes, ha="right", va="bottom",
               fontsize=6.5, color=_AXIS_INK, zorder=6, bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="none", alpha=0.85))

    draw(right, "z", "y", "z", "y")
    right.set_xlim(*zlim)
    right.set_ylim(*ylim)
    right.set_yticks([])
    right.tick_params(axis="x", labelsize=5.5, colors=_AXIS_INK, length=2, labelrotation=90)
    right.set_xlabel("Z [m]", fontsize=6, color=_AXIS_INK)
    right.text(0.5, 0.985, "Side (YZ)", transform=right.transAxes, ha="center", va="top",
               fontsize=6.0, color=_AXIS_INK, zorder=6, bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="none", alpha=0.85))

    handles = [
        Line2D([], [], marker="o", ls="none", color=_BLUE, markersize=4, label="Initial image position"),
        Line2D([], [], marker="o", ls="none", markerfacecolor="none", markeredgecolor=_GREEN,
               markersize=5, label="Computed image position"),
    ]
    if gcps:
        handles += [
            Line2D([], [], marker="x", ls="none", color=_BLUE, markersize=6, label="GCP surveyed position"),
            Line2D([], [], marker="+", ls="none", color=_GREEN, markersize=7, label="GCP computed position"),
        ]
    fig.legend(handles=handles, loc="upper center", ncol=len(handles), fontsize=6.5, frameon=False,
               bbox_to_anchor=(0.5, 0.06))
    fig.savefig(out_png, bbox_inches="tight", pad_inches=0.05, facecolor="white")
    plt.close(fig)
    return True


def plot_geolocation_variance(rows: List[List[str]], out_png: str) -> bool:
    """Share of images per geolocation-error band, for X, Y and Z (the same
    numbers as the Absolute Geolocation Variance table)."""
    if not rows:
        return False
    plt = _pyplot()
    labels = []
    for lo, hi, *_ in rows:
        if lo == "-":
            labels.append("< %s" % hi)
        elif hi == "-":
            labels.append("≥ %s" % lo)
        else:
            labels.append("%s to %s" % (lo, hi))
    series = [[float(r[2 + k]) for r in rows] for k in range(3)]
    fig, ax = plt.subplots(figsize=(7.2, 2.9), dpi=200)
    count = len(rows)
    bar = 0.26
    for k, (name, color) in enumerate(zip(("X", "Y", "Z"), _AXIS_COLORS)):
        xs = [i + (k - 1) * bar for i in range(count)]
        ax.bar(xs, series[k], width=bar * 0.92, color=color, label=name, edgecolor="white", linewidth=0.6, zorder=2)
    ax.set_xticks(range(count))
    ax.set_xticklabels(labels, fontsize=5.8, rotation=35, ha="right", color=_AXIS_INK)
    ax.set_ylabel("Images [%]", fontsize=7, color=_AXIS_INK)
    ax.set_xlabel("Geolocation error band [m]", fontsize=7, color=_AXIS_INK)
    ax.tick_params(axis="y", labelsize=6, colors=_AXIS_INK, length=0)
    ax.tick_params(axis="x", length=0)
    ax.set_ylim(0, max(max(s) for s in series) * 1.12 or 1)
    ax.grid(axis="y", color="#e4e4e0", linewidth=0.6, zorder=0)
    for spine in ("top", "right", "left"):
        ax.spines[spine].set_visible(False)
    ax.spines["bottom"].set_color("#b8b8b2")
    ax.legend(fontsize=7, frameon=False, ncol=3, loc="upper right")
    fig.savefig(out_png, bbox_inches="tight", pad_inches=0.05, facecolor="white")
    plt.close(fig)
    return True


def _gcp_plot_points(gcp_json: Any) -> List[Dict[str, Any]]:
    """Surveyed GCP coordinates and where the reconstruction triangulated them
    (surveyed + error), in the reconstruction frame the camera rows use."""
    points = []
    entries = gcp_json if isinstance(gcp_json, list) else (gcp_json or {}).get("points", []) if isinstance(gcp_json, dict) else []
    for entry in entries or []:
        coords = entry.get("coordinates") or []
        error = entry.get("error") or []
        if len(coords) < 3 or len(error) < 3:
            continue
        try:
            x, y, z = (float(v) for v in coords[:3])
            ex, ey, ez = (float(v) for v in error[:3])
        except (TypeError, ValueError):
            continue
        points.append({"label": str(entry.get("id") or ""), "x": x, "y": y, "z": z,
                       "cx": x + ex, "cy": y + ey, "cz": z + ez})
    return points


# --------------------------------------------------------------------------

def _memory_gb() -> str:
    """Installed RAM, when the host exposes it -- never a guess."""
    try:
        import psutil

        return "%.1f GB" % (psutil.virtual_memory().total / (1024 ** 3))
    except Exception:
        pass
    try:
        return "%.1f GB" % (os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / (1024 ** 3))
    except (AttributeError, ValueError, OSError):
        return NA


def _fmt(value: Any, digits: int = 3, suffix: str = "") -> str:
    if value is None:
        return NA
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, int):
        return "{:,}{}".format(value, suffix)
    if isinstance(value, float):
        if value != value or value in (math.inf, -math.inf):
            return NA
        return "{:,.{d}f}{}".format(value, suffix, d=digits)
    text = str(value).strip()
    return text if text else NA


def _hms(seconds: Optional[float]) -> str:
    if not seconds or seconds != seconds:
        return NA
    seconds = int(round(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return "%02dm:%02ds" % (m, s) if h == 0 else "%02dh:%02dm:%02ds" % (h, m, s)


_STAGE_NAMES = {
    "opensfm": "Photo matching and cameras",
    "openmvs": "Dense point cloud",
    "odm_filterpoints": "Point cloud filtering",
    "odm_dem": "Elevation models (DSM / DTM)",
    "odm_orthophoto": "Orthomosaic",
    "odm_georeferencing": "Georeferencing",
    "odm_meshing": "3D mesh",
    "mvs_texturing": "Texturing",
    "odm_contours": "Contours",
}


_LOGO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "report", "parallax3d_logo.png")


def _logo(pdf, x: float, y: float, size: float) -> bool:
    """Parallax3D logo (rounded square) at x, y, `size` mm. False when the file is missing, so a
    report is never lost over a logo."""
    try:
        if os.path.isfile(_LOGO):
            pdf.image(_LOGO, x=x, y=y, w=size, h=size)
            return True
    except Exception:  # noqa: BLE001
        pass
    return False


class _Pdf(FPDF):
    """Clean technical report: white sheet, navy text, teal accent."""

    run_right = ""
    foot_left = "Parallax3D Quality Report"

    def _tracked(self, text, x, y, w, size, style="", colour=None, spacing=0.4, align="L"):
        self.set_font("Helvetica", style, size)
        self.set_text_color(*(colour or INK))
        self.set_char_spacing(spacing)
        self.set_xy(x, y)
        self.cell(w, 4, text, align=align)
        self.set_char_spacing(0)

    def header(self) -> None:
        if self.page_no() > 1:
            if not _logo(self, 14, 9.6, 5.6):
                self.set_fill_color(*ACCENT)
                self.rect(14, 10.8, 3.2, 3.2, style="F", round_corners=True, corner_radius=0.9)
            self._tracked("PARALLAX3D", 21, 10.4, 40, 6.8, "B", NAVY, 1.2)
            self._tracked("Quality Report", 46, 10.4, 60, 6.8, "", SOFT, 0.2)
            self._tracked(str(self.run_right), 14, 10.4, 182, 6.8, "", MUTED, 0.2, "R")
            self.set_draw_color(*RULE)
            self.set_line_width(0.25)
            self.line(14, 16.2, 196, 16.2)
            self.set_draw_color(*ACCENT)
            self.set_line_width(0.6)
            self.line(14, 16.2, 30, 16.2)
            self.set_line_width(0.2)
            self.set_y(23)
        else:
            self.set_y(14)

    def footer(self) -> None:
        self.set_draw_color(*RULE)
        self.set_line_width(0.2)
        self.line(14, self.h - 14.5, 196, self.h - 14.5)
        self._tracked(self.foot_left, 14, self.h - 12.2, 140, 6.6, "", SOFT, 0.2)
        self._tracked("Page %d of {nb}" % self.page_no(), 14, self.h - 12.2, 182, 6.6, "B", MUTED, 0.2, "R")


class ParallaxReport:
    def __init__(self, project_root: str, osfm_stats_dir: str, stats: Optional[Dict] = None):
        self.root = project_root
        self.figures = osfm_stats_dir
        self.stats = stats or _read_json(_lp.find(project_root, "odm_report", "stats.json")) or {}

        self.geo_summary = _read_json(
            _lp.find(project_root, "odm_georeferencing", "gps_residuals_summary.json")
        ) or {}
        self.geo_csv = _lp.find(project_root, "odm_georeferencing", "gps_residuals.csv")
        self.options = _read_json(os.path.join(project_root, "options.json")) or {}
        self.benchmark_reused: set = set()
        self.benchmark = _read_benchmark(os.path.join(project_root, "benchmark.txt"), self.benchmark_reused)
        self.proj = _read_text(_lp.find(project_root, "odm_georeferencing", "proj.txt"))
        self.feature_summary = _read_json(os.path.join(osfm_stats_dir, "feature_summary.json")) or {}
        self.match_summary = _read_json(
            os.path.join(osfm_stats_dir, "feature_matching_summary.json")
        ) or {}
        self.matched_stats = _matched_per_image(os.path.join(osfm_stats_dir, "image_pair_matches.csv"))
        self.pc_info = _read_json(
            _lp.find(project_root, "odm_georeferencing", "odm_georeferenced_model.info.json")
        ) or {}
        # Photo height system (Ellipsoidal / Orthometric + geoid model) chosen in
        # the Geotagging step, and what the last GCP import did with it.
        try:
            from opendm import height_datum as height_datum_mod

            self.height_setting = height_datum_mod.read(project_root)
            self.gcp_import_meta = height_datum_mod.read_gcp_import_meta(project_root) or {}
            self.height_warnings = height_datum_mod.gcp_consistency_warnings(project_root, self.height_setting)
        except Exception:
            self.height_setting = None
            self.gcp_import_meta = {}
            self.height_warnings = []

        project = _latin1(os.path.basename(os.path.normpath(project_root)))
        stamp = str(((self.stats.get("processing_statistics") or {}).get("date")) or "").split(" at ")[0].strip()
        self.pdf = _Pdf("P", "mm", "A4")
        self.pdf.run_right = "%s  -  %s" % (project, stamp or datetime.now().strftime("%d/%m/%Y"))
        self.pdf.foot_left = "Parallax3D Quality Report  |  %s" % project
        self.pdf.alias_nb_pages()
        self.pdf.set_auto_page_break(True, margin=18)
        self.pdf.set_margins(14, 14, 14)
        self.pdf.add_page()
        self.width = 182
        self._figure_no = 0
        self._section = 0
        self._x0, self._w = 14.0, float(self.width)

    # ---------------------------------------------------------------- layout

    @property
    def _lean(self) -> bool:
        return os.environ.get("PARALLAX3D_REPORT_DETAIL", "").strip().lower() != "full"

    def _limit(self) -> float:
        return self.pdf.h - 18

    def _need(self, mm: float) -> None:
        """Start a new page when `mm` of content would not fit below the cursor."""
        if self.pdf.get_y() + mm > self._limit():
            self.pdf.add_page()

    def _h1(self, text: str, keep: float = 36.0) -> None:
        p = self.pdf
        self._need(keep)
        self._section += 1
        p.ln(5)
        y = p.get_y()
        p.set_fill_color(*ACCENT)
        p.rect(14, y, 7.4, 7.4, style="F", round_corners=True, corner_radius=2.2)
        p._tracked(str(self._section), 14, y + 1.75, 7.4, 9, "B", (255, 255, 255), 0, "C")
        p._tracked(_latin1(text), 24.4, y + 0.4, 160, 14, "B", NAVY, 0)
        p.set_draw_color(*RULE)
        p.set_line_width(0.25)
        p.line(14, y + 10.2, 14 + self.width, y + 10.2)
        p.set_draw_color(*ACCENT)
        p.set_line_width(0.7)
        p.line(14, y + 10.2, 38, y + 10.2)
        p.set_line_width(0.2)
        p.set_y(y + 13.2)
        self._x0, self._w = 14.0, float(self.width)

    def _h2(self, text: str, keep: float = 26.0) -> None:
        p = self.pdf
        self._need(keep)
        p.ln(3)
        y = p.get_y()
        p.set_fill_color(*ACCENT)
        p.rect(self._x0, y + 1.5, 3.2, 1.0, style="F", round_corners=True, corner_radius=0.5)
        p._tracked(_latin1(text).upper(), self._x0 + 5.2, y, self._w - 6, 7, "B", NAVY, 0.7)
        p.set_y(y + 5.8)

    def _note(self, text: str) -> None:
        p = self.pdf
        p.set_font("Helvetica", "", 7)
        p.set_text_color(*MUTED)
        p.set_x(self._x0)
        p.multi_cell(self._w, 3.4, _latin1(text), new_x="LMARGIN", new_y="NEXT")
        p.ln(1.4)

    def _warn(self, text: str) -> None:
        p = self.pdf
        text = _latin1(text)
        p.set_font("Helvetica", "", 7.4)
        lines = p.multi_cell(self._w - 24, 3.6, text, split_only=True)
        h = len(lines) * 3.6 + 4.6
        self._need(h + 2)
        y = p.get_y()
        p.set_fill_color(*WARN_BG)
        p.rect(self._x0, y, self._w, h, style="F", round_corners=True, corner_radius=2.0)
        p.set_fill_color(*WARN_AMBER)
        p.rect(self._x0, y + 2.0, 1.1, h - 4.0, style="F", round_corners=True, corner_radius=0.5)
        p._tracked("NOTICE", self._x0 + 4.5, y + 2.4, 16, 5.8, "B", WARN_AMBER, 0.8)
        p.set_font("Helvetica", "", 7.4)
        p.set_text_color(*WARN_INK)
        p.set_xy(self._x0 + 21.5, y + 2.3)
        p.multi_cell(self._w - 25, 3.6, text, new_x="LMARGIN", new_y="NEXT")
        p.set_y(y + h + 2.2)

    def _cell_lines(self, width: float, text: str, size: float, bold: bool) -> List[str]:
        self.pdf.set_font("Helvetica", "B" if bold else "", size)
        text = text if text != "" else " "
        return self.pdf.multi_cell(max(width, 1.0), 3.7, text, split_only=True) or [" "]

    def _table(self, headers: Optional[Sequence[str]], rows: Sequence[Sequence[str]],
               widths: Optional[Sequence[float]] = None, status_col: Optional[int] = None,
               shade_from: Optional[int] = None, x: Optional[float] = None,
               width: Optional[float] = None,
               highlight: Optional[Sequence[str]] = None) -> None:
        if not rows:
            self._note(NA)
            return
        p = self.pdf
        x = self._x0 if x is None else x
        total = float(width if width is not None else self._w)
        columns = len(rows[0])
        kv = headers is None and columns == 2 and status_col is None
        if not widths:
            widths = [0.46, 0.54] if columns == 2 else [1.0 / columns] * columns
        scale = total / float(sum(widths))
        widths = [w * scale for w in widths]
        pad = 0.0 if kv else 1.8

        def head() -> None:
            if not headers:
                return
            p.set_font("Helvetica", "B", 6.6)
            counts = [len(p.multi_cell(max(w - 2 * pad, 1.0), 3.3, _latin1(h) or " ", split_only=True) or [" "])
                      for w, h in zip(widths, headers)]
            height = max(6.2, max(counts) * 3.3 + 3.0)
            self._need(height + 6)
            y = p.get_y()
            p.set_fill_color(*HEAD_BG)
            p.rect(x, y, total, height, style="F", round_corners=True, corner_radius=1.6)
            p.set_text_color(*TEAL_DEEP)
            cx = x
            for i, (w, h) in enumerate(zip(widths, headers)):
                p.set_xy(cx + pad, y + 1.5)
                p.multi_cell(max(w - 2 * pad, 1.0), 3.3, _latin1(h), align="L" if i == 0 else "R",
                             new_x="LMARGIN", new_y="NEXT")
                cx += w
            p.set_y(y + height)

        head()
        for index, row in enumerate(rows):
            cells = [_latin1(c) for c in row]
            lines_per = []
            for i, (w, text) in enumerate(zip(widths, cells)):
                if status_col is not None and i == status_col:
                    lines_per.append(1)
                    continue
                bold = (i == 1) if kv else (i == 0)
                lines_per.append(len(self._cell_lines(w - 2 * pad, text, 7.6, bold)))
            height = max(5.6, max(lines_per) * 3.7 + 2.0)
            if p.get_y() + height > self._limit():
                p.add_page()
                head()
            y = p.get_y()
            if shade_from is not None and index >= shade_from:
                p.set_fill_color(*SHADE)
                p.rect(x, y, total, height, style="F")
            if highlight and str(row[0]) in highlight:
                p.set_fill_color(255, 235, 59)
                p.rect(x, y, total, height, style="F")
            cx = x
            for i, (w, text) in enumerate(zip(widths, cells)):
                if status_col is not None and i == status_col:
                    colour, back = {"PASS": (OK_GREEN, OK_BG), "CHECK": (WARN_AMBER, WARN_BG)}.get(
                        text, (BAD_RED, (249, 226, 226)))
                    label = {"PASS": "Good", "CHECK": "Review"}.get(text, "Poor")
                    pw = 13.0
                    p.set_fill_color(*back)
                    p.rect(cx + w - pw - 0.4, y + (height - 4.4) / 2.0, pw, 4.4, style="F",
                           round_corners=True, corner_radius=2.2)
                    p.set_font("Helvetica", "B", 6.4)
                    p.set_text_color(*colour)
                    p.set_xy(cx + w - pw - 0.4, y + (height - 4.4) / 2.0)
                    p.cell(pw, 4.4, label, align="C")
                else:
                    bold = (i == 1) if kv else (i == 0)
                    p.set_font("Helvetica", "B" if bold else "", 7.6)
                    p.set_text_color(*INK)
                    p.set_xy(cx + pad, y + 1.0)
                    p.multi_cell(max(w - 2 * pad, 1.0), 3.7, text, align="L" if i == 0 else "R",
                                 new_x="LMARGIN", new_y="NEXT")
                cx += w
            p.set_draw_color(*RULE)
            p.set_line_width(0.2)
            p.line(x, y + height, x + total, y + height)
            p.set_y(y + height)
        p.ln(2.2)

    def _image_ratio(self, path: str) -> float:
        try:
            from PIL import Image

            with Image.open(path) as probe:
                if probe.width:
                    return probe.height / float(probe.width)
        except Exception:
            pass
        return 1.0

    def _keep_with_figure(self, filename: str, width: float) -> None:
        """Start a new page when a heading followed by this figure would not
        fit, so the heading never sits alone at the bottom of a page."""
        path = os.path.join(self.figures, filename)
        if not os.path.isfile(path):
            return
        self._need(width * self._image_ratio(path) + 24)

    def _draw_figure(self, path: str, caption: str, x: float, y: float, width: float, boxed: bool) -> float:
        """Draw one figure and its caption inside the column [x, x + width]; returns the bottom y."""
        p = self.pdf
        ratio = self._image_ratio(path)
        pad = 2.6 if boxed else 0.0
        iw = width - 2 * pad
        ih = iw * ratio
        if boxed:
            p.set_fill_color(*SHADE)
            p.set_draw_color(*RULE)
            p.set_line_width(0.25)
            p.rect(x, y, width, ih + 2 * pad, style="DF", round_corners=True, corner_radius=2.4)
            p.set_line_width(0.2)
        p.image(path, x=x + pad, y=y + pad, w=iw)
        y2 = y + ih + 2 * pad + 1.6
        self._figure_no += 1
        tag = "Fig. %d" % self._figure_no
        p._tracked(tag, x, y2, 14, 6.8, "B", ACCENT, 0.2)
        p.set_font("Helvetica", "", 6.8)
        p.set_text_color(*MUTED)
        p.set_xy(x + 10.5, y2)
        p.multi_cell(width - 10.5, 3.3, _latin1(re.sub(r"^Figure \d+:\s*", "", caption)),
                     align="L", new_x="LMARGIN", new_y="NEXT")
        return p.get_y()

    def _figure(self, filename: str, caption: str, width: float = 130, boxed: bool = False) -> bool:
        """One figure, shown as it is (no frame unless `boxed`), centred in the current column."""
        path = os.path.join(self.figures, filename)
        if not os.path.isfile(path):
            return False
        try:
            width = min(float(width), self._w)
            height = width * self._image_ratio(path) + (5.2 if boxed else 0.0) + 12
            self._need(height)
            x = self._x0 + (self._w - width) / 2.0
            bottom = self._draw_figure(path, caption, x, self.pdf.get_y(), width, boxed)
            self.pdf.set_y(bottom + 2.4)
            return True
        except Exception:
            return False

    def _figure_row(self, items: Sequence[Tuple[str, str]], boxed: bool = False, scale: float = 1.0) -> bool:
        """Two figures side by side."""
        found = [(os.path.join(self.figures, f), c) for f, c in items if os.path.isfile(os.path.join(self.figures, f))]
        if not found:
            return False
        if len(found) == 1:
            return self._figure(items[0][0] if os.path.isfile(os.path.join(self.figures, items[0][0])) else items[1][0],
                                found[0][1], 112, boxed)
        gap = 6.0
        col = (self._w - gap) / 2.0 * scale            # scale < 1: the pair is drawn smaller and centred
        left = self._x0 + (self._w - (2 * col + gap)) / 2.0
        tallest = max(col * self._image_ratio(path) for path, _ in found) + (5.2 if boxed else 0.0)
        self._need(tallest + (9.5 if scale < 1.0 else 14))
        y0 = self.pdf.get_y()
        bottoms = []
        for i, (path, caption) in enumerate(found):
            bottoms.append(self._draw_figure(path, caption, left + i * (col + gap), y0, col, boxed))
        self.pdf.set_y(max(bottoms) + 2.4)
        return True

    def _cols(self, left, right, estimate: float = 60.0, gap: float = 8.0) -> None:
        """Two side-by-side blocks. Each block is a callable that draws itself
        inside the current column (self._x0 / self._w)."""
        p = self.pdf
        self._need(estimate)
        page, y0 = p.page_no(), p.get_y()
        half = (self.width - gap) / 2.0
        self._x0, self._w = 14.0, half
        left()
        y1 = p.get_y()
        if p.page_no() != page:
            self._x0, self._w = 14.0, float(self.width)
            right()
            return
        p.set_y(y0)
        self._x0, self._w = 14.0 + half + gap, half
        right()
        y2 = p.get_y() if p.page_no() == page else y1
        self._x0, self._w = 14.0, float(self.width)
        p.set_y(max(y1, y2))

    # --------------------------------------------------------------- content

    def _title(self) -> None:
        p = self.pdf
        proc = self.stats.get("processing_statistics", {}) or {}
        odm = self.stats.get("odm_processing_statistics", {}) or {}
        gcp = self._gcp_summary()
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        project = _latin1(os.path.basename(os.path.normpath(self.root)))
        cameras = _latin1(", ".join(sorted((self.stats.get("camera_errors") or {}).keys())) or NA)

        W = float(p.w)
        band = 56.0
        steps = 105
        for s in range(steps):
            f = s / float(steps - 1)
            p.set_fill_color(int(NAVY[0] + (TEAL_DEEP[0] - NAVY[0]) * f), int(NAVY[1] + (TEAL_DEEP[1] - NAVY[1]) * f),
                             int(NAVY[2] + (TEAL_DEEP[2] - NAVY[2]) * f))
            p.rect(s * W / steps, 0, W / steps + 0.4, band, style="F")
        # faint contour lines, a nod to the terrain this report describes
        p.set_line_width(0.25)
        for i in range(16):
            base = 6 + i * 5.2
            prev = None
            for k in range(0, 71):
                x = k * W / 70.0
                yy = base + 5.5 * math.sin(x * 0.034 + i * 0.55) + 3.2 * math.sin(x * 0.081 + i * 0.9) + x * 0.045
                pt = (x, yy)
                if prev and 0 <= prev[1] <= band and 0 <= pt[1] <= band:
                    with p.local_context(stroke_opacity=0.10 + 0.08 * (i % 3 == 0)):
                        p.set_draw_color(150, 225, 232)
                        p.line(prev[0], prev[1], pt[0], pt[1])
                prev = pt
        if not _logo(p, 14, 10.8, 9.6):          # the Parallax3D logo, top left of the cover
            p.set_fill_color(*ACCENT)
            p.rect(14, 13.6, 4.2, 4.2, style="F", round_corners=True, corner_radius=1.2)
        p._tracked("PARALLAX3D", 26.4, 13.6, 60, 8, "B", (255, 255, 255), 1.8)
        p._tracked("Photogrammetry  |  Mapping deliverable", 14, 13.6, 182, 6.6, "", (176, 208, 220), 0.3, "R")
        p._tracked("Quality Report", 14, 27, 182, 30, "B", (255, 255, 255), 0)
        # the project name sits right next to "Quality Report", on the same line
        p.set_font("Helvetica", "B", 30)
        title_w = p.get_string_width("Quality Report")
        px = 14 + title_w + 6
        room = 196 - px                      # from the end of the title to the right margin
        size = 28                            # big; shrinks until the whole name fits on this one line
        p.set_font("Helvetica", "B", size)
        while p.get_string_width(project) > room and size > 9:
            size -= 1
            p.set_font("Helvetica", "B", size)
        base_shift = (30 - size) * 0.3528 * 0.35        # same baseline as the big title
        p._tracked(project, px, 27 + base_shift, room, size, "B", (150, 255, 255), 0, "R")   # flush right
        p._tracked("Processed %s" % _latin1(_fmt(proc.get("date"))), 14, 39.5, 110, 7, "", (190, 214, 226), 0.2)

        gsd = odm.get("average_gsd")
        area = proc.get("area")
        shots, initial = rec.get("reconstructed_shots_count"), rec.get("initial_shots_count")
        if gcp and isinstance((gcp.get("all_gcps") or {}).get("rms", {}).get("horizontal"), (int, float)):
            accuracy = ("%.3f m" % gcp["all_gcps"]["rms"]["horizontal"], "GCP 2D RMS (%s GCPs)" % _fmt(gcp.get("total_gcps")))
        else:
            horizontal = ((self.geo_summary.get("accepted_images") or {}).get("rms") or {}).get("horizontal")
            accuracy = (("%.2f m" % horizontal) if isinstance(horizontal, (int, float)) else NA, "GPS horizontal RMS")
        tiles = [
            (NA if gsd is None else "%.2f cm" % gsd, "Average GSD"),
            (NA if area is None else "%.2f ha" % (area / 1e4), "Area covered"),
            ("%s / %s" % (_fmt(shots), _fmt(initial)) if shots is not None else NA, "Images calibrated"),
            accuracy,
            (_hms(proc.get("steps_times", {}).get("Total Time")), "Initial processing"),
            (odm.get("total_time_human") or _hms(odm.get("total_time")), "Total processing time"),
        ]
        gap = 4.0
        cw = (self.width - 2 * gap) / 3.0
        ch = 19.0
        top = 46.0
        for i, (value, label) in enumerate(tiles):
            col, row = i % 3, i // 3
            tx, ty = 14 + col * (cw + gap), top + row * (ch + gap)
            with p.local_context(fill_opacity=0.10):
                p.set_fill_color(12, 28, 54)
                p.rect(tx + 0.4, ty + 0.9, cw, ch, style="F", round_corners=True, corner_radius=3.0)
            p.set_fill_color(255, 255, 255)
            p.set_draw_color(*RULE)
            p.set_line_width(0.25)
            p.rect(tx, ty, cw, ch, style="DF", round_corners=True, corner_radius=3.0)
            p.set_fill_color(*ACCENT)
            p.rect(tx + 4.2, ty + 4.0, 1.0, 11.0, style="F", round_corners=True, corner_radius=0.5)
            p._tracked(_latin1(label), tx + 7.6, ty + 3.4, cw - 9, 6.2, "", MUTED, 0.2)
            p.set_font("Helvetica", "B", 15)
            p.set_text_color(*NAVY)
            p.set_xy(tx + 7.6, ty + 8.4)
            p.cell(cw - 9, 8, _latin1(value))
        p.set_line_width(0.2)
        p.set_y(top + 2 * ch + gap + 6)

    def _summary(self) -> None:
        proc = self.stats.get("processing_statistics", {}) or {}
        odm = self.stats.get("odm_processing_statistics", {}) or {}
        cameras = ", ".join(sorted((self.stats.get("camera_errors") or {}).keys())) or NA
        area = proc.get("area")
        gsd = odm.get("average_gsd")

        self._h1("Summary")
        self._table(None, [
            ["Project", os.path.basename(os.path.normpath(self.root))],
            ["Processed", _fmt(proc.get("date"))],
            ["Camera Model Name(s)", cameras],
            ["Average Ground Sampling Distance (GSD)",
             NA if gsd is None else "%.2f cm / %.2f in" % (gsd, gsd / 2.54)],
            ["Area Covered",
             NA if area is None else "%.4f km2 / %.4f ha / %.4f acres"
             % (area / 1e6, area / 1e4, area / 4046.8564224)],
            ["Time for Initial Processing (without report)", _hms(proc.get("steps_times", {}).get("Total Time"))],
            ["Total Processing Time", odm.get("total_time_human") or _hms(odm.get("total_time"))],
        ])

    def _quality_check(self) -> None:
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        feats = self.stats.get("features_statistics", {}) or {}
        detected = (feats.get("detected_features") or {}).get("median")
        shots = rec.get("reconstructed_shots_count")
        initial = rec.get("initial_shots_count")

        rows: List[List[str]] = []
        chips: List[Tuple[str, str, str]] = []

        status = "PASS" if (detected or 0) >= 5000 else "CHECK"
        rows.append(["Images",
                     NA if detected is None else "median of %s keypoints per image" % _fmt(int(detected)), status])
        chips.append(("Keypoints", NA if detected is None else "%s median" % _fmt(int(detected)), status))

        if shots is not None and initial:
            pct = shots / float(initial) * 100.0
            status = "PASS" if pct >= 95 else ("CHECK" if pct >= 80 else "FAIL")
            rows.append(["Dataset", "%s out of %s images calibrated (%.0f%%)" % (_fmt(shots), _fmt(initial), pct), status])
            chips.append(("Calibrated", "%s / %s" % (_fmt(shots), _fmt(initial)), status))
        else:
            rows.append(["Dataset", NA, "FAIL"])
            chips.append(("Calibrated", NA, "FAIL"))

        drift = self._camera_optimization_drift()
        status = "PASS" if (drift is not None and drift < 5) else ("CHECK" if drift is not None else "FAIL")
        rows.append(["Camera Optimization",
                     NA if drift is None else "%.1f%% relative difference between initial and optimized internal parameters" % drift,
                     status])
        chips.append(("Optimization", NA if drift is None else "%.1f%% change" % drift, status))

        if self.matched_stats:
            median = self.matched_stats["median"]
            status = "PASS" if median >= 1000 else "CHECK"
            rows.append(["Matching", "median of %s matches per calibrated image" % _fmt(int(median)), status])
            chips.append(("Matching", "%s / image" % _fmt(int(median)), status))
        else:
            rows.append(["Matching", NA, "FAIL"])
            chips.append(("Matching", NA, "FAIL"))

        status = self._georeferencing_status()
        rows.append(["Georeferencing", self._georeferencing_line(), status])
        gcp = self._gcp_summary()
        horizontal = ((gcp.get("all_gcps") or {}).get("rms") or {}).get("horizontal") if gcp else None
        chips.append(("Georeferencing", ("2D RMS %.1f cm" % (horizontal * 100.0)) if isinstance(horizontal, (int, float))
                      else "GPS only", status))

        self._h2("Quality Check")
        self._table(None, rows, widths=[42, 122, 18], status_col=2)
        self._gauges(chips)

    def _gauges(self, chips: Sequence[Tuple[str, str, str]]) -> None:
        p = self.pdf
        gap = 3.0
        w = (self.width - gap * (len(chips) - 1)) / float(len(chips))
        self._need(18)
        y = p.get_y() + 1.0
        for i, (title, value, status) in enumerate(chips):
            x = 14 + i * (w + gap)
            colour, back = {"PASS": (OK_GREEN, OK_BG), "CHECK": (WARN_AMBER, WARN_BG)}.get(status, (BAD_RED, (249, 226, 226)))
            p.set_fill_color(*HEAD_BG)
            p.rect(x, y, w, 13.0, style="F", round_corners=True, corner_radius=2.4)
            p.set_fill_color(*colour)
            p.ellipse(x + 2.6, y + 2.7, 1.8, 1.8, style="F")
            p._tracked(_latin1(title), x + 5.8, y + 2.0, w - 7, 6.0, "", MUTED, 0.2)
            p.set_font("Helvetica", "B", 8.2)
            p.set_text_color(*NAVY)
            p.set_xy(x + 2.6, y + 6.6)
            p.cell(w - 4, 4, _latin1(value))
        p.set_y(y + 16.0)

    def _stage_time(self, stage: str) -> str:
        seconds = dict(self.benchmark).get(stage)
        text = _hms(seconds)
        if text != NA and stage in self.benchmark_reused:
            text += " (previous run)"
        return text

    def _camera_optimization_drift(self) -> Optional[float]:
        """Largest relative change between an initial and optimized camera
        parameter, as a percentage -- the same health signal reference software reports."""
        cameras = self.stats.get("camera_errors") or {}
        worst = None
        for values in cameras.values():
            initial = values.get("initial_values") or {}
            optimized = values.get("optimized_values") or {}
            # focal only (the usual camera-optimisation quality check). Before 23 Nov 2026 the distortion / principal point
            # starts were always 0 and so skipped anyway; with camera-database starts they are not 0, and
            # a relative change of a tiny k1 would swamp the focal signal.
            for key in ("focal",):
                a, b = initial.get(key), optimized.get(key)
                if a in (None, 0) or b is None:
                    continue
                change = abs(b - a) / abs(a) * 100.0
                worst = change if worst is None else max(worst, change)
        return worst

    def _gcp_summary(self) -> Dict[str, Any]:
        """Accuracy of the GCP-controlled solution (odm_georeferencing/gcp_residuals_summary.json)."""
        if not (self.stats.get("reconstruction_statistics") or {}).get("has_gcp"):
            return {}
        summary = _read_json(_lp.find(self.root, "odm_georeferencing", "gcp_residuals_summary.json")) or {}
        return summary if (summary.get("all_gcps") or {}).get("rms") else {}

    def _gsd_m(self) -> Optional[float]:
        gsd_cm = (self.stats.get("odm_processing_statistics") or {}).get("average_gsd")
        try:
            return float(gsd_cm) / 100.0 if gsd_cm else None
        except (TypeError, ValueError):
            return None

    def _georeferencing_line(self) -> str:
        gcp = self._gcp_summary()
        if gcp:
            rms = gcp["all_gcps"]["rms"]
            axes = [rms.get(k) for k in ("x", "y", "z")]
            if all(isinstance(v, (int, float)) for v in axes):
                # Same yardstick as the reference software's quality check (average of the axis
                # RMS), with the 2D (horizontal) RMS next to it -- the figure a
                # plan or an orthomosaic is judged on.
                text = "yes, %s GCPs, mean RMS error = %.3f m (X %.1f, Y %.1f, Z %.1f cm; 2D %.1f cm)" % (
                    _fmt(gcp.get("total_gcps")), sum(axes) / 3.0, axes[0] * 100, axes[1] * 100, axes[2] * 100,
                    rms.get("horizontal", float("nan")) * 100)
                gsd, working = self._gcp_scoring_gsd_m()
                if gsd:
                    text += "; %.1f GSD%s" % (sum(axes) / 3.0 / gsd, " at the processing resolution" if working else "")
                return text
            return "%s GCPs used, GCP RMS %.1f cm (XY %.1f cm, Z %.1f cm)" % (
                _fmt(gcp.get("total_gcps")), rms.get("total_3d", float("nan")) * 100,
                rms.get("horizontal", float("nan")) * 100, rms.get("z", float("nan")) * 100)
        rms = ((self.geo_summary.get("accepted_images") or {}).get("rms") or {})
        if not rms:
            return NA
        return "GPS only, no GCPs, horizontal RMS %.3f m, 3D RMS %.3f m" % (
            rms.get("horizontal", float("nan")), rms.get("total_3d", float("nan")))

    def _gcp_scoring_gsd_m(self):
        """GSD the GCP accuracy is judged against, and whether it is the working one.
        The cameras are solved on photos scaled to the preset's working size, so a mark
        can only be located to about a pixel of THAT size; judging a Low/Balanced run by
        the full-size photo GSD fails it for a limit of its own resolution. Projects
        made before working_gsd was recorded keep the photo GSD."""
        ops = self.stats.get("odm_processing_statistics") or {}
        try:
            working = float(ops.get("working_gsd") or 0) / 100.0
        except (TypeError, ValueError):
            working = 0.0
        if working > 0:
            return working, True
        return self._gsd_m(), False

    def _georeferencing_status(self) -> str:
        gcp = self._gcp_summary()
        if gcp:
            # the reference software's yardstick: the mean of the X, Y and Z RMS (the figure shown in
            # the line) in ground sampling distances -- PASS up to 2 GSD, CHECK up to 4.
            rms = gcp["all_gcps"]["rms"]
            axes = [rms.get(k) for k in ("x", "y", "z")]
            if not all(isinstance(v, (int, float)) for v in axes):
                return "FAIL"
            error = sum(axes) / 3.0
            gsd = self._gcp_scoring_gsd_m()[0] or 0.02
            return "PASS" if error <= 2 * gsd else ("CHECK" if error <= 4 * gsd else "FAIL")
        rms = ((self.geo_summary.get("accepted_images") or {}).get("rms") or {})
        horizontal = rms.get("horizontal")
        if horizontal is None:
            return "FAIL"
        return "PASS" if horizontal < 2.0 else ("CHECK" if horizontal < 10.0 else "FAIL")

    def _preview(self) -> None:
        # keep the heading with its figures, but only as much room as they really need: the preview
        # follows the Quality Check on page 1 when it fits there (no empty half page)
        figs = [os.path.join(self.figures, f) for f in ("ortho.png", "dsm.png")]
        figs = [f for f in figs if os.path.isfile(f)]
        col = (self._w - 6.0) / 2.0
        scale = 1.0
        need = (max(col * self._image_ratio(f) for f in figs) + 5.2 + 14 + 12) if len(figs) == 2 else 82
        if len(figs) == 2:
            # not enough room left on this page: draw the pair a little smaller (down to 72 %) rather than
            # leave the rest of the page empty and start the preview on the next one
            ratio = max(self._image_ratio(f) for f in figs)
            avail = self._limit() - self.pdf.get_y() - 3 - 5.8 - 9.5 - 5.2 - 0.6   # heading, caption, frame, margin
            fit = (avail / ratio) / col
            if fit < 1.0 and fit >= 0.72:
                scale = fit
                need = 20
        self._h2("Results Preview", keep=need)
        shown = self._figure_row([
            ("ortho.png", "Figure 1: Orthomosaic generated from the reconstructed cameras."),
            ("dsm.png", "Figure 2: Digital Surface Model, coloured by elevation with hillshade."),
        ], boxed=True, scale=scale)
        if not shown:
            self._note("No preview imagery was produced by this run.")

    def _calibration(self) -> None:
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        self._h1("Calibration Details", keep=80)

        def left() -> None:
            self._table(None, [
                ["Number of Calibrated Images", "%s out of %s" % (_fmt(rec.get("reconstructed_shots_count")), _fmt(rec.get("initial_shots_count")))],
                ["Number of Geolocated Images", _fmt(self.geo_summary.get("total_images"))],
                ["Reconstruction Components", _fmt(rec.get("components"))],
                ["Images with GPS", _fmt(rec.get("has_gps"))],
                ["Ground Control Points used", _fmt(rec.get("has_gcp"))],
            ])

        def right() -> None:
            self._figure("overlap.png", "Figure 3: Number of overlapping images per orthomosaic pixel. "
                                        "Low-overlap areas reconstruct less reliably.", self._w, boxed=True)

        self._cols(left, right, estimate=62)

    def _histogram(self, histogram: Dict[Any, Any]) -> None:
        """Share of the 3D points seen in 2, 3, 4 ... images, as bars and a compact table."""
        items = sorted(((int(k), int(v)) for k, v in histogram.items()), key=lambda kv: kv[0])
        if not items:
            self._note(NA)
            return
        p = self.pdf
        self._need(62)
        x0, w, h = self._x0, self._w, 24.0
        y0 = p.get_y() + 1.0
        peak = float(max(v for _, v in items)) or 1.0
        slot = w / len(items)
        p.set_fill_color(*ACCENT)
        for i, (_, v) in enumerate(items):
            bh = max(0.35, v / peak * h)
            p.rect(x0 + i * slot + slot * 0.12, y0 + h - bh, slot * 0.76, bh, style="F", round_corners=bh > 1.6, corner_radius=0.5)
        p.set_draw_color(*RULE)
        p.line(x0, y0 + h + 0.2, x0 + w, y0 + h + 0.2)
        p.set_font("Helvetica", "", 5.6)
        p.set_text_color(*MUTED)
        for i, (k, _) in enumerate(items):
            p.set_xy(x0 + i * slot, y0 + h + 0.8)
            p.cell(slot, 2.6, str(k), align="C")
        p.set_xy(x0, y0 + h + 4.0)
        p.set_font("Helvetica", "", 6.6)
        p.cell(w, 3.4, "Number of images observing a 3D point", align="C", new_x="LMARGIN", new_y="NEXT")
        p.ln(1.6)
        per_row = 7
        cw = w / per_row
        for start in range(0, len(items), per_row):
            y = p.get_y()
            self._need(5.2)
            y = p.get_y()
            for i, (k, v) in enumerate(items[start:start + per_row]):
                cx = x0 + i * cw
                p.set_font("Helvetica", "", 6.4)
                p.set_text_color(*MUTED)
                p.set_xy(cx, y)
                p.cell(cw - 3, 4.4, "In %d img" % k)
                p.set_font("Helvetica", "B", 6.6)
                p.set_text_color(*INK)
                p.set_xy(cx, y)
                p.cell(cw - 3, 4.4, _fmt(v), align="R")
                p.set_draw_color(*RULE)
                p.line(cx, y + 4.6, cx + cw - 3, y + 4.6)
            p.set_y(y + 5.0)
        p.ln(1.5)

    def _stage_table(self) -> None:
        rows = [(name, seconds) for name, seconds in self.benchmark if seconds > 0]
        if not rows:
            self._note(NA)
            return
        p = self.pdf
        peak = max(s for _, s in rows) or 1.0
        x0, w = self._x0, self._w
        name_w, time_w = w * 0.38, 20.0
        bar_w = w - name_w - time_w - 2.0
        for name, seconds in rows + [("Total", sum(s for _, s in self.benchmark))]:
            total = name == "Total"
            self._need(7)
            y = p.get_y()
            friendly = _STAGE_NAMES.get(name, name)
            label = _latin1(friendly + (" (previous run)" if name in self.benchmark_reused else ""))
            p.set_font("Helvetica", "B" if total else "", 7.4)
            p.set_text_color(*INK if total else MUTED)
            p.set_xy(x0, y + 0.8)
            p.cell(name_w, 4.4, label)
            if not total:
                p.set_fill_color(*ACCENT)
                bw = max(0.8, bar_w * seconds / peak)
                p.rect(x0 + name_w, y + 2.2, bw, 1.6, style="F", round_corners=bw > 3.0, corner_radius=0.8)
            p.set_font("Helvetica", "B", 7.4)
            p.set_text_color(*INK)
            p.set_xy(x0 + w - time_w, y + 0.8)
            p.cell(time_w, 4.4, _hms(seconds), align="R")
            p.set_draw_color(*RULE)
            p.line(x0, y + 5.8, x0 + w, y + 5.8)
            p.set_y(y + 5.8)
        p.ln(2.2)

    def _height_diagram(self, x: float, y: float, w: float, h: float) -> None:
        """h = H + N: ellipsoid, geoid and terrain, drawn natively."""
        p = self.pdf
        p.set_fill_color(*HEAD_BG)
        p.rect(x, y, w, h, style="F", round_corners=True, corner_radius=2.0)
        steps = 40
        left, span = x + 27.0, w - 27.0 - 17.0

        def line(base: float, amp: float, phase: float) -> List[Tuple[float, float]]:
            return [(left + span * i / steps, y + base + amp * math.sin(phase + i / steps * 4.0)) for i in range(steps + 1)]

        terrain = line(h * 0.22, 1.4, 2.0)
        geoid = line(h * 0.55, 0.9, 1.0)
        ellipsoid = line(h * 0.86, 0.5, 0.3)
        p.set_fill_color(214, 225, 242)
        p.polygon(terrain + list(reversed(geoid)), style="F")
        p.set_line_width(0.45)
        p.set_draw_color(*ACCENT)
        p.polyline(terrain)
        p.set_draw_color(*OK_GREEN)
        p.polyline(geoid)
        p.set_draw_color(*SOFT)
        p.set_dash_pattern(dash=1.4, gap=1.0)
        p.polyline(ellipsoid)
        p.set_dash_pattern()
        p.set_line_width(0.2)
        p.set_font("Helvetica", "", 5.8)
        for text, colour, point in (("Terrain surface", ACCENT, terrain[0]),
                                    ("Geoid (sea level)", OK_GREEN, geoid[0]),
                                    ("Ellipsoid (WGS84)", SOFT, ellipsoid[0])):
            p.set_text_color(*colour)
            p.set_xy(x + 2.5, point[1] - 1.5)
            p.cell(24, 3, text)
        ax = left + span + 4.0
        t_y, g_y, e_y = terrain[-1][1], geoid[-1][1], ellipsoid[-1][1]
        for xx, y1, y2, colour, label in ((ax, t_y, e_y, INK, "h"), (ax + 5.0, t_y, g_y, WARN_AMBER, "H"),
                                          (ax + 10.0, g_y, e_y, SOFT, "N")):
            p.set_draw_color(*colour)
            p.set_line_width(0.45)
            p.line(xx, y1, xx, y2)
            p.line(xx - 0.9, y1, xx + 0.9, y1)
            p.line(xx - 0.9, y2, xx + 0.9, y2)
            p.set_line_width(0.2)
            p.set_font("Helvetica", "B", 7)
            p.set_text_color(*colour)
            p.set_xy(xx - 1.5, y + h - 4.2)
            p.cell(3, 3, label, align="C")

    def _bundle(self) -> None:
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        self._h2("Bundle Block Adjustment Details", keep=40)
        self._table(None, [
            ["Number of 2D Keypoint Observations for Bundle Block Adjustment", _fmt(rec.get("observations_count"))],
            ["Number of 3D Points for Bundle Block Adjustment", _fmt(rec.get("reconstructed_points_count"))],
            ["Mean Reprojection Error [pixels]", _fmt(rec.get("reprojection_error_pixels"))],
            ["Average Track Length", _fmt(rec.get("average_track_length"))],
            ["Average Track Length (3+ images)", _fmt(rec.get("average_track_length_over_two"))],
        ], widths=[116, 66])

        self._h2("Internal Camera Parameters")
        for name, values in (self.stats.get("camera_errors") or {}).items():
            initial = values.get("initial_values") or {}
            optimized = values.get("optimized_values") or {}
            keys = ["focal", "cx", "cy", "k1", "k2", "k3", "p1", "p2"]
            self.pdf.set_font("Helvetica", "B", 8.5)
            self.pdf.set_text_color(*INK)
            self.pdf.multi_cell(self.width, 5, name)
            self._table(
                ["", "Focal", "cx", "cy", "R1", "R2", "R3", "T1", "T2"],
                [
                    ["Initial Values"] + [_fmt(initial.get(k), 4) for k in keys],
                    ["Optimized Values"] + [_fmt(optimized.get(k), 4) for k in keys],
                ],
                widths=[28] + [18.9] * 8,
            )
        if not self._lean:
            self._note("Values are normalised by image width, as the reconstruction stores them. "
                       "Bundle-adjustment uncertainties (sigma) and the parameter correlation matrix "
                       "are not produced by this pipeline and are therefore omitted rather than estimated.")

        self._h2("2D Keypoints Table")
        feats = (self.stats.get("features_statistics") or {}).get("detected_features") or {}
        matched = self.matched_stats
        rows = []
        for label, key in (("Median", "median"), ("Min", "min"), ("Max", "max"), ("Mean", "mean")):
            rows.append([
                label,
                _fmt(int(feats[key])) if feats.get(key) is not None else NA,
                _fmt(int(matched[key])) if matched.get(key) is not None else NA,
            ])
        self._table(["", "Number of 2D Keypoints per Image", "Number of Matched 2D Keypoints per Image"],
                    rows, widths=[32, 75, 75])

        self._h2("3D Points from 2D Keypoint Matches", keep=78)
        histogram = rec.get("histogram_track_length") or {}
        self._histogram(histogram)

    def _geolocation(self) -> None:
        self._h1("Geolocation Details")

        gcp_json = _read_json(os.path.join(self.figures, "ground_control_points.json"))
        residuals = None
        if gcp_json:
            try:
                from api.gcp_residuals import gcp_residuals

                residuals = gcp_residuals(self.root)
            except Exception:
                residuals = None
        if residuals:
            # Error of the point triangulated from its image marks against the
            # surveyed coordinate, and how far each mark sits from where the
            # solved camera reprojects the surveyed point. Metres, like the
            # survey file itself, so the numbers can be read against the GCP
            # accuracies they were given.
            def m3(value: Any) -> str:
                return "%.3f" % value if isinstance(value, (int, float)) else NA

            def m4(value: Any) -> str:
                return "%.4f" % value if isinstance(value, (int, float)) else NA

            # What accuracy each GCP was given in the solve, and how its marks
            # were placed: by hand, or carried over and matched on the target
            # in the other photos.
            try:
                from opendm import gcp_accuracy as gcp_accuracy_mod

                accuracies = gcp_accuracy_mod.read(self.root)
            except Exception:
                accuracies = {}
            solve = (self._gcp_summary() or {})
            default_h, default_v = solve.get("gcp_xy_sigma_m"), solve.get("gcp_z_sigma_m")
            mark_status = _read_json(_lp.find(self.root, "parallax3d_preview", "gcp_mark_status.json")) or {}

            summary = residuals["summary"]
            rows = []
            for label, item in sorted(residuals["per_gcp"].items()):
                saved = accuracies.get(label) or {}
                acc_h = saved.get("h") if saved.get("h") is not None else default_h
                acc_v = saved.get("v") if saved.get("v") is not None else default_v
                accuracy = "%s/ %s" % (m3(acc_h), m3(acc_v)) if acc_h is not None or acc_v is not None else NA
                states = (mark_status.get(label) or {}).values()
                total = len(states)
                auto = sum(1 for state in states if str(state) != "manual")
                rows.append([
                    "%s (3D)" % _fmt(label),
                    accuracy,
                    m3(item.get("dx_m")), m3(item.get("dy_m")), m3(item.get("dz_m")),
                    m3(item.get("horizontal_m")),
                    _fmt(item.get("mean_reprojection_px"), 3),
                    "%d / %d" % (auto, total) if total else NA,
                ])
            rows.append(["Mean [m]", "", m4(summary.get("mean_x_m")), m4(summary.get("mean_y_m")),
                         m4(summary.get("mean_z_m")), "", "", ""])
            # The middle GCP: one bad point cannot drag it the way it drags the
            # mean and the RMS, so it says what a typical GCP really is.
            rows.append(["Median [m]", "", m4(summary.get("median_x_m")), m4(summary.get("median_y_m")),
                         m4(summary.get("median_z_m")), m4(summary.get("median_horizontal_m")), "", ""])
            rows.append(["Sigma [m]", "", m4(summary.get("sigma_x_m")), m4(summary.get("sigma_y_m")),
                         m4(summary.get("sigma_z_m")), "", "", ""])
            rows.append(["RMS Error [m]", "", m4(summary.get("rms_x_m")), m4(summary.get("rms_y_m")),
                         m4(summary.get("rms_z_m")), m4(summary.get("rms_horizontal_m")),
                         _fmt(summary.get("mean_reprojection_px"), 3), ""])

            self._h2("Ground Control Points")
            # The combined column is the 2D (horizontal) error -- what a plan,
            # an orthomosaic and a setting-out job are judged on. The 3D figure
            # is still reported in the note below, so nothing is lost.
            share = [0.12, 0.15, 0.115, 0.115, 0.115, 0.10, 0.145, 0.14]
            self._table(
                ["GCP Name", "Accuracy XY/Z [m]", "Error X [m]", "Error Y [m]", "Error Z [m]",
                 "2D [m]", "Projection Error [pixel]", "Verified/Marked"],
                rows,
                widths=[self.width * part for part in share],
                shade_from=len(residuals["per_gcp"]),
            )
            if summary.get("mean_rms_m") is not None:
                self._note("Mean RMS error (average of the X, Y and Z RMS) = %.3f m; combined 2D (horizontal) RMS = "
                           "%.3f m; combined 3D RMS = %.3f m. Verified/Marked counts the calibrated images where the "
                           "mark was carried over from your marks and matched on the target itself, against the total "
                           "marks used. These are fit residuals of the GCPs used in the solve -- independent accuracy "
                           "needs check points that are not used as GCPs."
                           % (summary["mean_rms_m"], summary.get("rms_horizontal_m") or float("nan"),
                              summary.get("rms_3d_m") or float("nan")))
        elif gcp_json:
            rows = []
            for entry in (gcp_json if isinstance(gcp_json, list) else gcp_json.get("points", [])):
                error = entry.get("error") or [None, None, None]
                observations = entry.get("observations")
                rows.append([
                    _fmt(entry.get("id") or entry.get("label")),
                    _fmt(error[0], 3), _fmt(error[1], 3), _fmt(error[2], 3),
                    _fmt(len(observations) if isinstance(observations, list) else observations),
                ])
            self._h2("Ground Control Points")
            self._table(["GCP", "Error X [m]", "Error Y [m]", "Error Z [m]", "Observations"], rows)
        else:
            self._h2("Ground Control Points")
            self._note("This project was georeferenced from image geolocation only; no GCPs were used.")

        position_rows = _image_position_rows(self.geo_csv)
        gcp_points = _gcp_plot_points(gcp_json)

        order_by = None
        if position_rows:
            try:
                order_by = plot_initial_positions(self.root, position_rows,
                                                  os.path.join(self.figures, "p3d_initial_positions.png"))
            except Exception:
                order_by = None
        drawn = False
        if position_rows:
            try:
                drawn = plot_computed_positions(position_rows, gcp_points,
                                                os.path.join(self.figures, "p3d_computed_positions.png"))
            except Exception:
                drawn = False

        pair = []
        if os.path.isfile(os.path.join(self.figures, "matchgraph.png")):
            pair.append(("matchgraph.png", "Figure 4: Computed image positions with links between matched images. "
                                           "Darker links carry more matched keypoints."))
        if order_by:
            pair.append(("p3d_initial_positions.png",
                         "Figure 5: Top view of the initial image positions. The green line follows the images in "
                         "%s order, starting from the large blue dot." % order_by))
        if not pair or not self._figure_row(pair):
            self._note("Initial image positions were not available. The GPS residual file was not written by this run.")

        if drawn:
            self._keep_with_figure("p3d_computed_positions.png", 112)
        self._h2("Computed Image/GCP Positions")
        if drawn:
            caption = ("Offset between initial (blue dots) and computed (green circles) image positions"
                       + (", and between the GCPs' surveyed (blue x) and computed (green +) positions"
                          if gcp_points else "")
                       + ", in the top view (XY), front view (XZ) and side view (YZ).")
            self._figure("p3d_computed_positions.png", "Figure 6: " + caption, 112)
            self._note("Uncertainty ellipses are not drawn: this pipeline does not compute bundle-adjustment "
                       "covariances, so position uncertainties are not reported rather than estimated.")
        else:
            self._note(NA)

        accs = [float(v) for v in (self.geo_summary.get("xy_sigma_m"), self.geo_summary.get("z_sigma_m"))
                if isinstance(v, (int, float)) and v > 0]
        rejected: List[Tuple[str, float, float, float]] = []
        rows, summary = _gps_residual_histogram(self.geo_csv, max(accs) if accs else None, rejected)
        self._h2("Absolute Geolocation Variance")
        if rows:
            # Mean / Sigma / RMS go in the same table as the bands, under the
            # same X, Y and Z headers, so it is clear which column is which
            # axis. The second column stays empty on those rows.
            n_bands = len(rows)
            share = [0.17, 0.17, 0.22, 0.22, 0.22]
            widths = [self.width * part for part in share]
            for label, key in (("Mean Error [m]", "mean"), ("Sigma [m]", "sigma"), ("RMS Error [m]", "rms")):
                rows.append([label, "",
                             "%.6f" % summary["x"][key], "%.6f" % summary["y"][key], "%.6f" % summary["z"][key]])
            self._table(["Min Error [m]", "Max Error [m]",
                         "Geolocation Error X [%]", "Geolocation Error Y [%]", "Geolocation Error Z [%]"],
                        rows, widths=widths, shade_from=n_bands)
            self._note("Geolocation error is the difference between an image's recorded position and the position "
                       "the bundle adjustment computed for it. "
                       + ("Min Error and Max Error are bands between -1.5 and 1.5 times the largest image accuracy. "
                          if accs else "The bands are sized from this dataset's own spread. ")
                       + "Images whose recorded position was rejected as an outlier are not counted. "
                       "These errors do not describe the accuracy of the reconstructed 3D points.")
            if rejected:
                self._table(["Rejected image (GPS outlier)", "Error X [m]", "Error Y [m]", "Error Z [m]"],
                            [[name, "%.3f" % ex, "%.3f" % ey, "%.3f" % ez] for name, ex, ey, ez in rejected],
                            widths=[self.width * 0.34] + [self.width * 0.22] * 3)
                self._note("%d of %d images left out of the table above: their recorded position is far from where "
                           "the photos place them (more than 3 times the GPS accuracy)."
                           % (len(rejected), len(rejected) + int(summary["x"]["n"])))

            # The part of the error that is the same for every image: the whole
            # block sitting off by a fixed amount, which is what a GCP solve or
            # a datum correction removes.
            self._table(["Geolocation Bias", "X", "Y", "Z"],
                        [["Translation [m]", "%.6f" % summary["x"]["mean"],
                          "%.6f" % summary["y"]["mean"], "%.6f" % summary["z"]["mean"]]],
                        widths=[self.width * 0.34] + [self.width * 0.22] * 3)
            self._note("Bias between the images' recorded and computed geolocation, in the output coordinate system.")
        else:
            self._note(NA)

        relative_rows, accuracies = _relative_geolocation(
            self.geo_csv, self.geo_summary.get("xy_sigma_m"), self.geo_summary.get("z_sigma_m"))
        if relative_rows:
            self._h2("Relative Geolocation Variance")
            relative_rows.append(["Mean of Geolocation Accuracy [m]"] + ["%.6f" % v for v in accuracies])
            # One accuracy is given to every image here, so its spread is zero.
            # The row is kept so the table reads the same as a survey report
            # where each image carries its own accuracy.
            relative_rows.append(["Sigma of Geolocation Accuracy [m]"] + ["%.6f" % 0.0 for _ in accuracies])
            self._table(["Relative Geolocation Error", "Images X [%]", "Images Y [%]", "Images Z [%]"],
                        relative_rows,
                        widths=[self.width * 0.37] + [self.width * 0.21] * 3)
            self._note("Images X, Y, Z is the share of images whose geolocation error stays within 1, 2 and 3 times "
                       "the accuracy their geolocation was given. This is the check of whether the recorded "
                       "positions and the reconstruction agree within what the receiver claimed.")

        accepted = self.geo_summary.get("gps_accepted")
        if accepted is not None:
            self._h2("Geolocation Summary")
            self._table(None, [
                ["Images accepted as GPS inliers", _fmt(accepted)],
                ["Images rejected as GPS outliers", _fmt(self.geo_summary.get("gps_rejected"))],
                ["GPS accuracy prior XY / Z [m]",
                 "%s / %s" % (_fmt(self.geo_summary.get("xy_sigma_m")), _fmt(self.geo_summary.get("z_sigma_m")))],
                ["GCP accuracy prior XY / Z [m]",
                 "%s / %s" % (_fmt(self.geo_summary.get("gcp_xy_sigma_m")), _fmt(self.geo_summary.get("gcp_z_sigma_m")))],
            ])

    def _initial_processing(self) -> None:
        self._h1("Initial Processing Details", keep=84)

        def system() -> None:
            self._h2("System Information")
            self._table(None, [
                ["Operating System", "%s %s (%s)" % (platform.system(), platform.release(), platform.machine())],
                ["Processor", platform.processor() or platform.machine() or NA],
                ["Installed Memory", _memory_gb()],
                ["CPU cores used (max concurrency)", _fmt(self.options.get("max_concurrency"))],
                ["Compute mode", _fmt(os.environ.get("PARALLAX3D_GENERAL_ENGINE_MODE"))],
                ["Compute device", _fmt(os.environ.get("PARALLAX3D_GENERAL_ENGINE_DEVICE"))],
            ], widths=[0.4, 0.6])

        def coordinates() -> None:
            height_name = (self.height_setting or {}).get("description") or NA
            self._h2("Coordinate Systems")
            self._table(None, [
                ["Image Coordinate System", "WGS 84"],
                ["Photo GPS Height System", _latin1(height_name)],
                ["Output Coordinate System", self.proj or NA],
                ["Output Height Reference (DSM / point cloud)", _latin1(height_name)],
            ], widths=[0.4, 0.6])

        if self._lean:
            coordinates()
        else:
            self._cols(system, coordinates, estimate=58)
        self._height_system()

        options = [
            ["Feature Type", _fmt(self.options.get("feature_type"))],
            ["Feature Quality", _fmt(self.options.get("feature_quality"))],
            ["Feature Scale", _fmt(self.feature_summary.get("feature_scale"))],
            ["Target Keypoints per Image", _fmt(self.feature_summary.get("target_features"))],
            ["GPS Accuracy Setting [m]", _fmt(self.options.get("gps_accuracy"))],
        ]
        matching = [
            ["Matcher Type", _fmt(self.options.get("matcher_type"))],
            ["Matcher Backend", _fmt(self.match_summary.get("matcher_backend_used"))],
            ["Descriptor Matcher", _fmt(self.match_summary.get("descriptor_matcher_used"))],
            ["Image Pairs Attempted / Verified",
             "%s / %s" % (_fmt(self.match_summary.get("total_image_pairs_attempted")),
                          _fmt(self.match_summary.get("total_verified_pairs")))],
            ["Average Inlier Ratio", _fmt(self.match_summary.get("average_inlier_ratio"))],
        ]
        if self._lean:
            options = options[:4]
            matching = [matching[0], matching[3], matching[4]]
        self._h2("Processing Options", keep=48)
        self._cols(lambda: self._table(None, options, widths=[0.5, 0.5]),
                   lambda: self._table(None, matching, widths=[0.45, 0.55]), estimate=44)

    def _densification(self) -> None:
        self._h1("Point Cloud Densification Details", keep=72)
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        points = ((self.pc_info.get("stats") or {}).get("statistic") or [])
        count = None
        for entry in points:
            if entry.get("count"):
                count = int(entry["count"])
                break

        area = (self.stats.get("processing_statistics") or {}).get("area")
        density = (count / area) if (count and area) else None

        def options() -> None:
            self._h2("Processing Options")
            self._table(None, [
                ["Point Cloud Quality", _fmt(self.options.get("pc_quality"))],
                ["Point Cloud Filter [m]", _fmt(self.options.get("pc_filter"))],
            ] + ([] if self._lean else [
                ["Fast Orthophoto (sparse only)", _fmt(self.options.get("fast_orthophoto"))],
                ["3D Mesh Requested", _fmt(self.options.get("use_3dmesh"))],
            ]))

        def results() -> None:
            self._h2("Results")
            self._table(None, [
                ["Number of 3D Densified Points", _fmt(count)],
                ["Average Density [points per m2]", _fmt(density, 2)],
                ["Sparse Points (bundle adjustment)", _fmt(rec.get("reconstructed_points_count"))],
                ["Time for Point Cloud Densification", self._stage_time("openmvs")],
                ["Time for Mesh Generation", self._stage_time("odm_meshing")],
                ["Time for Texturing", self._stage_time("mvs_texturing")],
            ], highlight=["Number of 3D Densified Points"])

        self._cols(options, results, estimate=56)

    def _dem_figures(self) -> List[Tuple[str, str]]:
        """Elevation distribution and contour sample, both drawn from the DSM / DTM
        rasters this run produced. A raster that cannot be read gives no figure."""
        out: List[Tuple[str, str]] = []

        def read(name: str):
            path = _lp.find(self.root, "odm_dem", name)
            if not os.path.isfile(path):
                return None
            try:
                if os.path.getsize(path) > 1_200_000_000:
                    return None   # too large to read just for a report figure
                import numpy as np

                data = None
                try:
                    import cv2

                    data = cv2.imread(path, cv2.IMREAD_UNCHANGED)
                except Exception:
                    data = None
                if data is None:
                    from PIL import Image

                    Image.MAX_IMAGE_PIXELS = None
                    data = np.array(Image.open(path))
                if data.ndim == 3:
                    data = data[..., 0]
                step = max(1, int(max(data.shape) / 1400))
                data = data[::step, ::step].astype("float64")
                data[~np.isfinite(data) | (data < -1000.0) | (data > 20000.0)] = np.nan
                return data if np.isfinite(data).sum() > 100 else None
            except Exception:
                return None

        try:
            import numpy as np

            dsm, dtm = read("dsm.tif"), read("dtm.tif")
            if dsm is None and dtm is None:
                return out
            plt = _pyplot()
            paper = "#FFFFFF"
            ink = "#6B6657"

            fig, ax = plt.subplots(figsize=(4.4, 2.5), dpi=220)
            fig.patch.set_facecolor(paper)
            ax.set_facecolor(paper)
            for data, label, colour in ((dsm, "DSM", "#1B4F9C"), (dtm, "DTM", "#1A6B3F")):
                if data is None:
                    continue
                values = data[np.isfinite(data)]
                counts, edges = np.histogram(values, bins=60)
                centres = (edges[:-1] + edges[1:]) / 2.0
                share = counts / float(counts.sum()) * 100.0
                ax.fill_between(centres, share, color=colour, alpha=0.22, linewidth=0)
                ax.plot(centres, share, color=colour, linewidth=1.5, label=label)
            ax.set_xlabel("Elevation [m]", color=ink, fontsize=8)
            ax.set_ylabel("Share of raster pixels [%]", color=ink, fontsize=8)
            ax.tick_params(colors=ink, labelsize=7)
            ax.grid(color="#E7E1D3", linewidth=0.6)
            ax.legend(frameon=False, fontsize=8)
            for side in ("top", "right"):
                ax.spines[side].set_visible(False)
            for side in ("left", "bottom"):
                ax.spines[side].set_color("#CFC8B6")
            fig.tight_layout()
            path = os.path.join(self.figures, "p3d_elevation_distribution.png")
            fig.savefig(path, facecolor=paper)
            plt.close(fig)
            out.append(("p3d_elevation_distribution.png",
                        "DSM and DTM elevation distributions (share of raster pixels per elevation)."))
        except Exception:
            pass

        try:
            import numpy as np

            source = dsm if dsm is not None else None
            if source is not None:
                plt = _pyplot()
                filled = np.where(np.isfinite(source), source, np.nanmean(source))
                try:
                    import cv2

                    k = max(3, int(min(filled.shape) / 90) | 1)
                    filled = cv2.GaussianBlur(filled, (k, k), 0)
                except Exception:
                    pass
                masked = np.where(np.isfinite(source), filled, np.nan)
                lo, hi = float(np.nanmin(masked)), float(np.nanmax(masked))
                raw = max((hi - lo) / 14.0, 1e-3)
                interval = raw
                for step in (0.1, 0.2, 0.25, 0.5, 1, 2, 2.5, 5, 10, 20, 25, 50, 100, 200, 500):
                    if step >= raw:
                        interval = step
                        break
                levels = np.arange(math.floor(lo / interval) * interval, hi + interval, interval)
                index = [v for i, v in enumerate(levels) if i % 5 == 0]
                fig, ax = plt.subplots(figsize=(4.4, 2.9), dpi=220)
                fig.patch.set_facecolor("#FFFFFF")
                ax.set_facecolor("#FFFFFF")
                ax.contour(masked, levels=levels, colors="#1B4F9C", linewidths=0.35)
                ax.contour(masked, levels=index, colors="#1B4F9C", linewidths=0.9)
                ax.set_aspect("equal")
                ax.invert_yaxis()
                ax.axis("off")
                fig.tight_layout(pad=0.3)
                path = os.path.join(self.figures, "p3d_contours_sample.png")
                fig.savefig(path, facecolor="#FFFFFF")
                plt.close(fig)
                out.append(("p3d_contours_sample.png",
                            "Contour lines drawn from the DSM at a %g m interval; thicker lines are index contours "
                            "(every 5th)." % interval))
        except Exception:
            pass
        return out

    def _dsm_ortho(self) -> None:
        self._h1("DSM, Orthomosaic and Contour Details", keep=90)
        gsd = (self.stats.get("odm_processing_statistics") or {}).get("average_gsd")
        resolution = self.options.get("dem_resolution")
        ortho_resolution = self.options.get("orthophoto_resolution")

        def options() -> None:
            self._h2("Processing Options")
            self._table(None, [
                ["DSM Resolution [cm/pixel]", _fmt(resolution, 2)],
                ["Orthomosaic Resolution [cm/pixel]", _fmt(ortho_resolution, 2)],
                ["Average GSD [cm/pixel]", _fmt(gsd, 3)],
                ["Raster DSM Generated", _fmt(self.options.get("dsm"))],
                ["Raster DTM Generated", _fmt(self.options.get("dtm"))],
            ] + ([] if self._lean else [
                ["DEM Gap-fill Steps", _fmt(self.options.get("dem_gapfill_steps"))],
                ["DEM Decimation", _fmt(self.options.get("dem_decimation"))],
            ]), widths=[0.58, 0.42])

        def stages() -> None:
            self._h2("Processing Time per Stage")
            self._stage_table()

        self._cols(options, stages, estimate=78)

        def stats() -> None:
            for statistic, label in (("dsm_statistics", "DSM"), ("dtm_statistics", "DTM")):
                values = self.stats.get(statistic)
                if not values:
                    continue
                self._h2("%s Elevation Statistics" % label)
                self._table(None, [
                    ["Minimum [m]", _fmt(values.get("min"))],
                    ["Maximum [m]", _fmt(values.get("max"))],
                    ["Mean [m]", _fmt(values.get("mean"))],
                    ["Standard Deviation [m]", _fmt(values.get("stddev"))],
                ])

        def dtm() -> None:
            self._figure("dtm.png", "Figure 7: Digital Terrain Model (bare earth), coloured by elevation.",
                         self._w, boxed=True)

        self._cols(stats, dtm, estimate=84)
        extra = self._dem_figures()
        if extra:
            self._figure_row([(f, "Figure %d: %s" % (8 + i, c)) for i, (f, c) in enumerate(extra)])

    # ------------------------------------------------------------------ run

    def _height_system(self) -> None:
        """Which height system the photos' GPS altitudes are in, and how the GCP
        heights were brought into it (opendm/height_datum.py, api/gcps.py)."""
        self._h2("Height System (Vertical Datum)")
        setting = self.height_setting or {}
        datum = setting.get("photo_height_datum")
        if not datum:
            self._note("The photo height system could not be read for this project.")
            return
        chosen = "set in the Geotagging step" if setting.get("source") == "saved" else "default - not changed by the user"
        rows = [
            ["Project height system", "%s (%s)" % (setting.get("description") or datum, chosen)],
            ["Geoid model", setting.get("geoid_model") if datum == "orthometric" else "Not used (ellipsoidal heights)"],
        ]
        applied = {}
        try:
            from opendm import photo_heights as photo_heights_mod

            applied = photo_heights_mod.read_applied(self.root) or {}
        except Exception:
            applied = {}
        if applied:
            rows.append(["Photo GPS heights as recorded", "%s (%s)" % (applied.get("from") or NA, applied.get("source") or NA)])
            if applied.get("converted"):
                rows.append(["Photo GPS heights used", "Converted to %s (%s images, N %s..%s m)" % (
                    applied.get("to"), applied.get("images"), _fmt(applied.get("undulation_min_m"), 2),
                    _fmt(applied.get("undulation_max_m"), 2))])
            else:
                rows.append(["Photo GPS heights used", "As recorded (%s)" % (applied.get("reason") or "no conversion")])
            if applied.get("gcp_height_system"):
                rows.append(["GCP height system", "%s (%s)" % (applied.get("gcp_height_system"),
                                                              applied.get("gcp_height_system_how") or "")])
        meta = self.gcp_import_meta or {}
        height = meta.get("height") or {}
        crs = meta.get("crs") or {}
        if meta and os.path.isfile(os.path.join(self.root, "gcp_list.txt")):
            file_datum = height.get("file_elevation_datum") or "unknown"
            file_model = height.get("file_geoid_model")
            columns = ", ".join(c for c in (height.get("file_elevation_column"), height.get("file_ellipsoidal_column")) if c)
            sources = height.get("height_sources") or {}
            undulation = height.get("geoid_undulation_m")
            rows += [
                ["GCP file", os.path.basename(str(meta.get("source_file") or NA))],
                ["GCP file height columns", columns or "None"],
                ["GCP file elevation system", file_datum + (" (%s)" % file_model if file_model else "")],
                ["GCP heights written as", height.get("photo_height_system") or NA],
                ["How GCP heights were obtained", "; ".join(
                    "%d %s" % (count, _HEIGHT_SOURCE_TEXT.get(key, key)) for key, count in sorted(sources.items())
                ) or NA],
                ["Geoid undulation N (h - H)", "%s m (%s)" % (_fmt(undulation), {
                    "file": "from the GCP file's ellipsoidal and elevation columns",
                    "geoid_grid": "from the PROJ geoid grid",
                }.get(height.get("geoid_undulation_source"), "source not recorded")) if undulation is not None else "Not needed / not available"],
                ["GCP UTM zone", "%s (%s)" % (crs.get("utm_zone") or NA, _ZONE_SOURCE_TEXT.get(crs.get("zone_source"), crs.get("zone_source") or NA))],
            ]
        else:
            rows.append(["GCP file", "No GCP file imported"])
        self._table(None, [[_latin1(a), _latin1(str(b))] for a, b in rows], widths=[62, self.width - 62])
        warnings = list(self.height_warnings or []) + list(meta.get("warnings") or []) + list(applied.get("warnings") or [])
        for warning in warnings:
            self._warn(_latin1(warning))

        def explain() -> None:
            self._note(
                "h = H + N. Ellipsoidal height h is what GNSS/PPK measures above the WGS84 ellipsoid; orthometric height H "
                "is above mean sea level (the geoid). The geoid undulation N is tens of metres and varies by location, so "
                "photo GPS heights and GCP heights must be in the same system or the whole model shifts vertically."
            )

        def diagram() -> None:
            y = self.pdf.get_y()
            self._height_diagram(self._x0, y, self._w, 30.0)
            self.pdf.set_y(y + 31.0)

        if not self._lean:
            self._cols(explain, diagram, estimate=32)


    # ------------------------------------------------------- concise report

    def _c_quality(self) -> None:
        """Quality check in plain, short lines."""
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        feats = self.stats.get("features_statistics", {}) or {}
        detected = (feats.get("detected_features") or {}).get("median")
        shots, initial = rec.get("reconstructed_shots_count"), rec.get("initial_shots_count")
        rows: List[List[str]] = []
        status = "PASS" if (detected or 0) >= 5000 else "CHECK"
        rows.append(["Image features", NA if detected is None else "%s keypoints per image" % _fmt(int(detected)), status])
        if shots is not None and initial:
            pct = shots / float(initial) * 100.0
            status = "PASS" if pct >= 95 else ("CHECK" if pct >= 80 else "FAIL")
            rows.append(["Calibration", "%s of %s images (%.0f%%)" % (_fmt(shots), _fmt(initial), pct), status])
        else:
            rows.append(["Calibration", NA, "FAIL"])
        drift = self._camera_optimization_drift()
        status = "PASS" if (drift is not None and drift < 5) else ("CHECK" if drift is not None else "FAIL")
        rows.append(["Camera model", NA if drift is None else "%.1f%% change after optimisation" % drift, status])
        if self.matched_stats:
            median = self.matched_stats["median"]
            rows.append(["Image matching", "%s matches per image" % _fmt(int(median)), "PASS" if median >= 1000 else "CHECK"])
        else:
            rows.append(["Image matching", NA, "FAIL"])
        gcp = self._gcp_summary()
        horizontal = ((gcp.get("all_gcps") or {}).get("rms") or {}).get("horizontal") if gcp else None
        if isinstance(horizontal, (int, float)):
            detail = "%s GCPs, %.1f cm horizontal RMS" % (_fmt(gcp.get("total_gcps")), horizontal * 100.0)
        else:
            detail = "GPS only, no GCPs"
        rows.append(["Georeferencing", detail, self._georeferencing_status()])
        self._h1("Quality Check", keep=60)
        self._table(None, rows, widths=[40, 120, 22], status_col=2)

    def _c_results(self) -> None:
        self._h1("Results", keep=100)
        shown = self._figure_row([
            ("ortho.png", "Orthomosaic."),
            ("dsm.png", "Digital Surface Model, coloured by elevation."),
        ], boxed=True)
        if not shown:
            self._note("No preview imagery was produced by this run.")
        extra = [("dtm.png", "Digital Terrain Model (bare earth).")]
        try:
            contour = [item for item in self._dem_figures() if "ontour" in item[1]]
        except Exception:
            contour = []
        self._figure_row(extra + contour[:1], boxed=True)

    def _c_accuracy(self) -> None:
        self._h1("Accuracy", keep=60)
        gcp = self._gcp_summary()
        rows: List[List[str]] = []
        if gcp:
            rms = gcp["all_gcps"]["rms"]
            rows.append(["Method", "Ground control points (%s)" % _fmt(gcp.get("total_gcps"))])
            if isinstance(rms.get("horizontal"), (int, float)):
                rows.append(["Horizontal accuracy (RMS)", "%.1f cm" % (rms["horizontal"] * 100.0)])
            if isinstance(rms.get("z"), (int, float)):
                rows.append(["Vertical accuracy (RMS)", "%.1f cm" % (rms["z"] * 100.0)])
        else:
            rows.append(["Method", "Image GPS positions only (no GCPs)"])
            rms = ((self.geo_summary.get("accepted_images") or {}).get("rms") or {})
            if isinstance(rms.get("horizontal"), (int, float)):
                rows.append(["Horizontal GPS error (RMS)", "%.2f m" % rms["horizontal"]])
        total = self.geo_summary.get("total_images")
        accepted = self.geo_summary.get("gps_accepted")
        if total is not None and accepted is not None:
            rows.append(["Images with usable GPS", "%s of %s" % (_fmt(accepted), _fmt(total))])
        rec = self.stats.get("reconstruction_statistics", {}) or {}
        if rec.get("reprojection_error_pixels") is not None:
            rows.append(["Reprojection error", "%.2f px" % rec["reprojection_error_pixels"]])
        self._table(None, rows, widths=[0.5, 0.5])

    def _friendly_crs(self) -> str:
        text = self.proj or ""
        m = re.search(r"\+zone=(\d+)", text)
        if m and "+proj=utm" in text:
            datum = "WGS 84" if "WGS84" in text.upper() else ""
            return "UTM zone %s%s%s" % (m.group(1), "S" if "+south" in text else "N", " (%s)" % datum if datum else "")
        return text or NA

    def _c_processing(self) -> None:
        self._h1("Processing", keep=100)
        height_name = (self.height_setting or {}).get("description") or NA
        rows = [
            ["Feature quality", _fmt(self.options.get("feature_quality"))],
            ["Point cloud quality", _fmt(self.options.get("pc_quality"))],
            ["Orthomosaic resolution", "%s cm / px" % _fmt(self.options.get("orthophoto_resolution"), 2)],
            ["Coordinate system", self._friendly_crs()],
            ["Height reference", _latin1(height_name)],
        ]
        self._table(None, rows, widths=[0.4, 0.6])
        self._h2("Time per stage")
        self._stage_table()

    def generate(self) -> None:
        self._title()
        mode = os.environ.get("PARALLAX3D_REPORT_DETAIL", "").strip().lower()
        if mode != "concise":
            self._summary()
            self._quality_check()
            self._preview()
            self._initial_processing()
            self._calibration()
            self._bundle()
            self._geolocation()
            self._densification()
            self._dsm_ortho()
            return
        # PARALLAX3D_REPORT_DETAIL=concise gives the 2-page summary; =full keeps every technical table.
        self._c_quality()
        self._c_results()
        self._c_accuracy()
        self._c_processing()

    def save(self, path: str) -> str:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.pdf.output(path)
        return path


_HEIGHT_SOURCE_TEXT = {
    "ellipsoidal_column": "from the file's ellipsoidal height column",
    "elevation_column": "from the file's elevation column (already in this system)",
    "converted_file_undulation": "converted with the file's own geoid undulation",
    "converted_geoid_grid": "converted with the PROJ geoid grid",
    "converted_geoid_model": "converted between geoid models via the ellipsoid",
    "unconverted_orthometric": "NOT converted (orthometric kept as given)",
    "unconverted_ellipsoidal": "NOT converted (ellipsoidal kept as given)",
    "geoid_model_mismatch_kept": "NOT converted (other geoid model kept as given)",
    "datum_unknown": "used as given (file does not state its height system)",
    "missing": "without a height in the file (0 m used)",
}

_ZONE_SOURCE_TEXT = {
    "project_gcp_list": "project's GCP list",
    "project_reconstruction": "project's reconstruction",
    "file_crs": "GCP file CRS column",
    "file_easting_northing": "GCP file Easting/Northing, checked against Lat/Lon",
    "file_lat_lon": "GCP file Latitude/Longitude",
    "photo_gps": "photo GPS",
}


def _latin1(text: Any) -> str:
    """FPDF core fonts are Latin-1 only."""
    return str(text).replace("\u2013", "-").replace("\u2014", "-").encode("latin-1", "replace").decode("latin-1")


def export_report(project_root: str, osfm_stats_dir: str, out_pdf: str,
                  stats: Optional[Dict] = None) -> str:
    report = ParallaxReport(project_root, osfm_stats_dir, stats)
    report.generate()
    return report.save(out_pdf)
