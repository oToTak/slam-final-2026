#!/usr/bin/env python3
"""Figures from results/analysis/per_seq.csv (run aggregate.py first).

Usage: python scripts/analysis/figures.py [--analysis results/analysis]
Writes PNG (for slides/markdown) and PDF (for LaTeX) into <analysis>/figures/.
"""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

METHODS = [("orbslam3", "mono", "ORB-SLAM3 mono"), ("orbslam3", "mono_inertial", "ORB-SLAM3 mono-inertial"),
           ("dso", "mono", "DSO"), ("dpvo", "mono", "DPVO"), ("dpvslam", "mono", "DPV-SLAM"),
           ("openvins", "mono_inertial", "OpenVINS"), ("wheel_odom", "odom", "Wheel odometry")]
TWILIGHT = {"seq05", "seq08", "seq13"}


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    seqs = sorted({r["seq"] for r in rows})
    return rows, seqs


def grid(rows, seqs, field):
    g = np.full((len(METHODS), len(seqs)), np.nan)
    bad = np.zeros_like(g, dtype=bool)
    for r in rows:
        key = (r["method"], r["mode"])
        i = [m[:2] for m in METHODS].index(key)
        j = seqs.index(r["seq"])
        if r[field]:
            g[i, j] = float(r[field])
        bad[i, j] = int(r["n_valid"]) == 0
    return g, bad


def heatmap(ax, g, bad, seqs, title, cmap, vmin, vmax, fmt, cbar_label):
    im = ax.imshow(np.ma.masked_invalid(g), cmap=cmap, vmin=vmin, vmax=vmax, aspect="auto")
    for i in range(g.shape[0]):
        for j in range(g.shape[1]):
            txt = "fail" if bad[i, j] and np.isnan(g[i, j]) else ("" if np.isnan(g[i, j]) else fmt.format(g[i, j]))
            if txt:
                v = g[i, j]
                dark = not np.isnan(v) and (v - vmin) / (vmax - vmin) > 0.6
                ax.text(j, i, txt, ha="center", va="center", fontsize=7, color="white" if dark else "black")
    ax.set_xticks(range(len(seqs)), [s.replace("seq", "") + ("*" if s in TWILIGHT else "") for s in seqs])
    ax.set_yticks(range(len(METHODS)), [m[2] for m in METHODS])
    ax.set_xlabel("sequence (* = twilight)")
    ax.set_title(title)
    plt.colorbar(im, ax=ax, label=cbar_label, fraction=0.03)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--analysis", default="results/analysis")
    a = ap.parse_args()
    rows, seqs = load(Path(a.analysis) / "per_seq.csv")
    out = Path(a.analysis) / "figures"
    out.mkdir(exist_ok=True)

    g, bad = grid(rows, seqs, "ate_pct_path")
    fig, ax = plt.subplots(figsize=(11, 3.8))
    heatmap(ax, g, bad, seqs, "Median ATE, % of path length (valid runs only)",
            "viridis_r", 0, 15, "{:.1f}", "ATE / path, %")
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(out / f"ate_pct_heatmap.{ext}", dpi=200)

    g, bad = grid(rows, seqs, "coverage_med")
    fig, ax = plt.subplots(figsize=(11, 3.8))
    heatmap(ax, g, np.zeros_like(bad), seqs, "Median coverage (share of sequence time with a pose)",
            "magma", 0, 1, "{:.2f}", "coverage")
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(out / f"coverage_heatmap.{ext}", dpi=200)

    # accuracy vs coverage: the survivorship effect in one picture
    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    for k, (m, mode, label) in enumerate(METHODS):
        pts = [(float(r["coverage_med"]), float(r["ate_pct_path"]), r["seq"] in TWILIGHT)
               for r in rows if r["method"] == m and r["mode"] == mode and r["ate_pct_path"]]
        if not pts:
            continue
        c = f"C{k}"
        ax.scatter([p[0] for p in pts if not p[2]], [p[1] for p in pts if not p[2]], c=c, label=label, s=22)
        ax.scatter([p[0] for p in pts if p[2]], [p[1] for p in pts if p[2]], c=c, marker="x", s=40)
    ax.set_yscale("log")
    ax.set_xlabel("median coverage")
    ax.set_ylabel("median ATE, % of path (log)")
    ax.set_title("Accuracy vs coverage per sequence (x = twilight)")
    ax.legend(fontsize=7, loc="upper left")
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(out / f"ate_vs_coverage.{ext}", dpi=200)
    print(f"wrote figures to {out}")


if __name__ == "__main__":
    main()
