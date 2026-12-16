# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Match graph visuals from stats/image_pair_matches.csv (read only; no engine change).
Usage: python matchgraph.py <image_pair_matches.csv> <out_dir>
Outputs: matchgraph_static.png, matchgraph_snapshot.png, matchgraph_live.gif
"""
import csv, io, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import networkx as nx
from PIL import Image

BG, GREEN, AMBER, RED, BLUE = "#0b0f14", "#5DCAA5", "#EF9F27", "#F09595", "#378ADD"
DIM, DIM2, TXT = "#222b36", "#1a2230", "#c9d3df"

src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
rows = []
for r in csv.DictReader(open(src, encoding="utf-8")):
    ver = int(float(r["verified_matches"] or 0))
    ratio = float(r["inlier_ratio"]) if r["inlier_ratio"] else 0.0
    kind = "fail" if ver == 0 else ("strong" if ratio >= 0.9 else "weak")
    rows.append((r["image_a"], r["image_b"], kind))
N = len(rows)
G = nx.Graph()
for a, b, k in rows:
    G.add_edge(a, b, kind=k)
pos = nx.kamada_kawai_layout(G)          # computed ONCE on the full graph, reused for every frame
nodes = list(G.nodes())
deg = dict(G.degree())
n_str = sum(1 for r in rows if r[2] == "strong"); n_weak = sum(1 for r in rows if r[2] == "weak"); n_fail = N - n_str - n_weak
COL = {"strong": GREEN, "weak": AMBER, "fail": RED}


def segs(sub):
    return [[pos[a], pos[b]] for a, b, _ in sub]


def render(cut, mode):
    """mode 'static': full graph, nodes sized by degree. 'live': first `cut` rows done, rest dim dotted."""
    fig = plt.figure(figsize=(10, 7.6), dpi=100, facecolor=BG)
    ax = fig.add_axes([0, 0.08, 1, 0.84]); ax.set_facecolor(BG); ax.axis("off")
    done, todo = rows[:cut], rows[cut:]
    if mode == "live" and todo:
        ax.add_collection(LineCollection(segs(todo), colors=DIM, linewidths=0.5, linestyles=":", zorder=1))
    for kind in ("strong", "weak", "fail"):
        sub = [r for r in done if r[2] == kind]
        if sub:
            ax.add_collection(LineCollection(segs(sub), colors=COL[kind], linewidths=1.0 if kind != "strong" else 0.7,
                                             alpha=0.75 if kind == "strong" else 0.95, linestyles="--" if kind == "fail" else "-", zorder=2))
    xs = [pos[n][0] for n in nodes]; ys = [pos[n][1] for n in nodes]
    if mode == "static":
        ax.scatter(xs, ys, s=[30 + 5 * deg[n] for n in nodes], c=BLUE, edgecolors=BG, linewidths=0.8, zorder=3)
        title = "Match graph: %d images, %d candidate pairs" % (len(nodes), N)
        hud = "strong %d (inlier ratio >= 0.9)   weak %d   failed %d (0 verified matches)" % (n_str, n_weak, n_fail)
    else:
        touched = set()
        for a, b, _ in done:
            touched.update((a, b))
        ax.scatter([pos[n][0] for n in nodes if n not in touched], [pos[n][1] for n in nodes if n not in touched], s=14, c=DIM2, zorder=3)
        ax.scatter([pos[n][0] for n in touched], [pos[n][1] for n in touched], s=34, c=BLUE, edgecolors=BG, linewidths=0.6, zorder=4)
        if done:
            a, b, _ = done[-1]
            for n in (a, b):
                ax.scatter([pos[n][0]], [pos[n][1]], s=330, c="white", alpha=0.18, zorder=5)
                ax.scatter([pos[n][0]], [pos[n][1]], s=70, c="white", edgecolors=BLUE, linewidths=1.2, zorder=6)
        title = "Matching live view (replayed from the real pair list)"
        hud = "%d / %d pairs checked    %d / %d images touched" % (cut, N, len(touched), len(nodes))
    ax.autoscale_view(); ax.margins(0.05)
    fig.text(0.03, 0.955, title, color=TXT, fontsize=13, fontweight="bold", va="center")
    fig.text(0.03, 0.045, hud, color=TXT, fontsize=10.5, va="center")
    # legend
    lx = 0.62
    for i, (lab, c, ls) in enumerate((("strong", GREEN, "-"), ("weak", AMBER, "-"), ("failed", RED, "--"))):
        fig.add_artist(plt.Line2D([lx + i * 0.12, lx + i * 0.12 + 0.03], [0.955, 0.955], color=c, lw=2, ls=ls, transform=fig.transFigure))
        fig.text(lx + i * 0.12 + 0.036, 0.955, lab, color=TXT, fontsize=9.5, va="center")
    if mode == "live":                    # progress bar
        fig.add_artist(plt.Rectangle((0.62, 0.035), 0.35, 0.02, color=DIM, transform=fig.transFigure))
        fig.add_artist(plt.Rectangle((0.62, 0.035), 0.35 * cut / N, 0.02, color=GREEN, transform=fig.transFigure))
    buf = io.BytesIO(); fig.savefig(buf, format="png", facecolor=BG); plt.close(fig); buf.seek(0)
    return Image.open(buf).convert("RGB")


render(N, "static").save(os.path.join(out, "matchgraph_static.png"))
render(N // 2, "live").save(os.path.join(out, "matchgraph_snapshot.png"))
cuts = [round(N * i / 40) for i in range(0, 41)]
frames = [render(c, "live") for c in cuts]
frames += [frames[-1]] * 6                      # hold the last frame
pal = [f.quantize(colors=128, method=Image.Quantize.MEDIANCUT) for f in frames]
pal[0].save(os.path.join(out, "matchgraph_live.gif"), save_all=True, append_images=pal[1:], duration=220, loop=0, optimize=True)
print("components:", nx.number_connected_components(G), "nodes", len(nodes), "edges", N, "strong/weak/fail", n_str, n_weak, n_fail)
