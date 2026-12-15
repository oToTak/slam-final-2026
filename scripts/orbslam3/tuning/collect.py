#!/usr/bin/env python3
"""Collect the tuning runs ($DATA_ROOT/exp/tune_<variant>/results) into one CSV + a per-variant/seq median table.

Usage: python scripts/orbslam3/tuning/collect.py [--data ~/slam-data] [--out results/orbslam3/tuning]
Per run: ATE, frame-based coverage (poses / frames), the pipeline's time-span coverage, tracking_lost and drift from the team eval (summary.csv / summary_extra.csv of the variant),
plus the ORB-SLAM3 state histogram from the run log (frames NOT_INITIALIZED=1, OK=2, RECENTLY_LOST=3, LOST=4).
A run is 'diverged' when ATE > 0.5 * GT path length of the sequence (same rule as scripts/analysis/aggregate.py).
"""
import argparse
import csv
import re
import statistics as st
from pathlib import Path

import numpy as np

DIVERGED_FRAC = 0.5


def gt_len(seq_dir):
    a = np.loadtxt(seq_dir / "groundtruth.txt", comments="#")
    return float(np.linalg.norm(np.diff(a[:, 1:4], axis=0), axis=1).sum())


def hist_from_log(logs, variant, seq, run):
    """state histogram of the matching run log written by run.sh (the newest one)."""
    cands = sorted(logs.glob(f"orbslam3_mono_inertial_{seq}_run{run}_*.log"))
    for p in reversed(cands):
        txt = p.read_text(errors="replace")
        if f"tuning/UCU_mono_inertial_{variant if variant != 'pace1' else 'base'}.yaml" not in txt:
            continue
        if variant == "pace1" and "pace=1" not in txt:
            continue
        if variant == "base" and "pace=1" in txt:
            continue
        m = re.search(r"state_hist=([0-9:,\-]+)", txt)
        if m:
            return dict((int(k), int(v)) for k, v in (x.split(":") for x in m.group(1).split(",")))
    return {}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--data", default=str(Path.home() / "slam-data"))
    ap.add_argument("--out", default="results/orbslam3/tuning")
    a = ap.parse_args()
    data, out = Path(a.data).expanduser(), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows, lens = [], {}
    for vdir in sorted(data.glob("exp/tune_*")):
        variant = vdir.name[len("tune_"):]
        summ, ex = vdir / "results/summary.csv", vdir / "results/summary_extra.csv"
        summary = {(r["seq"], r["run"]): r for r in csv.DictReader(open(summ))} if summ.exists() else {}
        extra = {(r["seq"], r["run"]): r for r in csv.DictReader(open(ex))} if ex.exists() else {}
        # every run leaves a log; a run whose driver failed (no trajectory) has no summary row -> tracking_lost
        attempts = sorted({m.groups() for p in (vdir / "root/logs").glob("orbslam3_mono_inertial_*_run*_*.log")
                           for m in [re.match(r"orbslam3_mono_inertial_(seq\d+)_run(\d+)_", p.name)] if m})
        for seq, run in attempts:
            r = summary.get((seq, run), {"ate_rmse_m": "", "coverage": "0.00", "tracking_lost": "true"})
            if seq not in lens:
                lens[seq] = gt_len(data / "ucu_tum" / seq)
            ate = float(r["ate_rmse_m"]) if r["ate_rmse_m"] else None
            lost = r["tracking_lost"] == "true"
            h = hist_from_log(vdir / "root/logs", variant, seq, run)
            n = sum(h.values()) or None
            e = extra.get((seq, run), {})
            # frame-based coverage (see scripts/analysis/aggregate.py): poses / frames of rgb.txt
            frames = n
            cov = (int(e["n_poses"]) / frames) if (e.get("n_poses") and frames) else 0.0
            rows.append({
                "variant": variant, "seq": seq, "run": run, "ate_m": r["ate_rmse_m"], "coverage": f"{cov:.2f}",
                "coverage_time": r["coverage"],
                "tracking_lost": r["tracking_lost"],
                "diverged": (not lost and ate is not None and ate > DIVERGED_FRAC * lens[seq]),
                "ate_pct_path": f"{100 * ate / lens[seq]:.2f}" if ate is not None else "",
                "drift100_m": e.get("drift100_m", ""),
                "frac_not_init": f"{h.get(1, 0) / n:.3f}" if n else "",
                "frac_ok": f"{h.get(2, 0) / n:.3f}" if n else "",
                "frac_lost": f"{(h.get(3, 0) + h.get(4, 0)) / n:.3f}" if n else "",
                "gt_path_m": f"{lens[seq]:.0f}",
            })
    if not rows:
        raise SystemExit("no tuning results found")
    with open(out / "runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    def med(xs):
        xs = [float(x) for x in xs if x not in ("", None)]
        return f"{st.median(xs):.2f}" if xs else ""

    groups = {}
    for r in rows:
        groups.setdefault((r["variant"], r["seq"]), []).append(r)
    with open(out / "by_variant.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["variant", "seq", "n_runs", "n_failed", "n_diverged", "ate_pct_path_med_valid",
                    "coverage_med", "frac_not_init_med", "frac_ok_med"])
        for (v, s), rs in sorted(groups.items(), key=lambda kv: (kv[0][1], kv[0][0])):
            valid = [r for r in rs if r["tracking_lost"] != "true" and not r["diverged"]]
            w.writerow([v, s, len(rs), sum(r["tracking_lost"] == "true" for r in rs), sum(r["diverged"] for r in rs),
                        med(r["ate_pct_path"] for r in valid), med(r["coverage"] for r in rs),
                        med(r["frac_not_init"] for r in rs), med(r["frac_ok"] for r in rs)])
    # totals per variant over all sequences: robustness first (failed + diverged), then accuracy of valid runs
    with open(out / "variant_totals.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["variant", "n_runs", "n_failed", "n_diverged", "bad_pct", "ate_pct_path_med_valid",
                    "coverage_med", "seqs"])
        for v in sorted({r["variant"] for r in rows}):
            rs = [r for r in rows if r["variant"] == v]
            valid = [r for r in rs if r["tracking_lost"] != "true" and not r["diverged"]]
            nf = sum(r["tracking_lost"] == "true" for r in rs)
            nd = sum(r["diverged"] for r in rs)
            w.writerow([v, len(rs), nf, nd, f"{100 * (nf + nd) / len(rs):.0f}", med(r["ate_pct_path"] for r in valid),
                        med(r["coverage"] for r in rs), " ".join(sorted({r["seq"] for r in rs}))])
    print(f"{len(rows)} runs -> {out}/runs.csv, by_variant.csv, variant_totals.csv")


if __name__ == "__main__":
    main()
