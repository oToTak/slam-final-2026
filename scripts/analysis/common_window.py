#!/usr/bin/env python3
"""ATE on a COMMON time window: every method is scored only on GT stamps that all compared runs cover.

Plain ATE favours methods that track only an easy part of a sequence (see FINDINGS.md, section 1). Here, per
sequence, the GT stamps matched (|dt| <= 0.02 s, as evo) by EVERY valid run of the compared methods are kept, each run
is re-aligned on exactly those stamps (Sim(3) for mono, SE(3) for inertial/odometry, like scripts/eval.py of the team)
and its RMSE is reported together with the window size.

Usage: python scripts/analysis/common_window.py [--methods orbslam3:mono,dso:mono,dpvo:mono,dpvslam:mono] \
          [--traj-root data/team_2026-11-20/results] [--gt-root ~/slam-data/ucu_tum] [--out results/analysis]
Sequences without groundtruth.txt under --gt-root are skipped (exported progressively).
"""
import argparse
import csv
import statistics as st
from pathlib import Path

import numpy as np

T_MAX_DIFF = 0.02
DIVERGED_FRAC = 0.5


def load_tum(p):
    a = np.loadtxt(p, comments="#", ndmin=2)
    return a[:, 0], a[:, 1:4]


def match(t_est, t_gt):
    """dict gt_index -> est_index for GT stamps with an estimate within T_MAX_DIFF."""
    out = {}
    if len(t_est) == 0:
        return out
    idx = np.searchsorted(t_est, t_gt)
    for j, (tg, i) in enumerate(zip(t_gt, idx)):
        cands = [k for k in (i - 1, i) if 0 <= k < len(t_est)]
        k = min(cands, key=lambda k: abs(t_est[k] - tg))
        if abs(t_est[k] - tg) <= T_MAX_DIFF:
            out[j] = k
    return out


def align_rmse(src, dst, scale):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    U, D, Vt = np.linalg.svd(xd.T @ xs / len(src))
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    s = np.trace(np.diag(D) @ S) / ((xs ** 2).sum() / len(src)) if scale else 1.0
    t = mu_d - s * R @ mu_s
    e = dst - ((s * (R @ src.T)).T + t)
    return float(np.sqrt((np.linalg.norm(e, axis=1) ** 2).mean()))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--methods", default="orbslam3:mono,dso:mono,dpvo:mono,dpvslam:mono")
    ap.add_argument("--traj-root", default="data/team_2026-11-20/results")
    ap.add_argument("--summary", default="results/team_2026-11-20/summaries/summary_all.csv")
    ap.add_argument("--gt-root", default=str(Path.home() / "slam-data/ucu_tum"))
    ap.add_argument("--out", default="results/analysis")
    a = ap.parse_args()
    methods = [tuple(m.split(":")) for m in a.methods.split(",")]
    summ = {(r["method"], r["mode"], r["seq"], r["run"]): r for r in csv.DictReader(open(a.summary))
            if r["dataset"] == "ucu"}
    rows = []
    for gt in sorted(Path(a.gt_root).expanduser().glob("seq*/groundtruth.txt")):
        seq = gt.parent.name
        t_gt, x_gt = load_tum(gt)
        plen = float(np.linalg.norm(np.diff(x_gt, axis=0), axis=1).sum())
        runs = []
        for m, mode in methods:
            for p in sorted((Path(a.traj_root) / m / mode / "ucu" / seq).glob("traj_run*.txt")):
                run = p.stem.replace("traj_run", "")
                s = summ.get((m, mode, seq, run))
                if not s or s["tracking_lost"] == "true" or not s["ate_rmse_m"]:
                    continue
                if float(s["ate_rmse_m"]) > DIVERGED_FRAC * plen:
                    continue
                t, x = load_tum(p)
                runs.append((m, mode, run, x, match(t, t_gt), float(s["ate_rmse_m"])))
        if not runs:
            continue
        common = set(range(len(t_gt)))
        for r in runs:
            common &= set(r[4])
        common = sorted(common)
        for m, mode, run, x, mt, ate_full in runs:
            rmse = align_rmse(x[[mt[j] for j in common]], x_gt[common], scale=(mode == "mono")) if len(common) >= 10 else None
            rows.append({"seq": seq, "method": m, "mode": mode, "run": run, "n_gt": len(t_gt), "n_common": len(common),
                         "common_frac": round(len(common) / len(t_gt), 3), "ate_full_m": ate_full,
                         "ate_common_m": round(rmse, 3) if rmse is not None else ""})
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "common_window_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    agg = {}
    for r in rows:
        agg.setdefault((r["seq"], r["method"], r["mode"]), []).append(r)
    with open(out / "common_window.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq", "method", "mode", "n_runs", "common_frac", "ate_full_med_m", "ate_common_med_m"])
        for (seq, m, mode), rs in sorted(agg.items()):
            vals = [r["ate_common_m"] for r in rs if r["ate_common_m"] != ""]
            w.writerow([seq, m, mode, len(rs), rs[0]["common_frac"], round(st.median(r["ate_full_m"] for r in rs), 3),
                        round(st.median(vals), 3) if vals else ""])
    print(f"{len(rows)} runs on {len({r['seq'] for r in rows})} sequences -> {out}/common_window*.csv")


if __name__ == "__main__":
    main()
