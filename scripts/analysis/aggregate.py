#!/usr/bin/env python3
"""Aggregate the team benchmark snapshot into per-sequence, per-method and paired-condition tables.

Usage (from the repo root, slam venv):
    python scripts/analysis/aggregate.py [--snapshot results/team_2026-11-20] \
        [--traj-root data/team_2026-11-20/results] [--out results/analysis]

Inputs: summaries/summary_all.csv and summary_extra_all.csv of the snapshot, configs/sequences.csv,
and (optional) wheel-odometry trajectories, used only as a path-length proxy until GNSS GT is exported.

Definitions (kept explicit because they drive every conclusion):
  * failed run     tracking_lost=true in the summary (no usable trajectory, no ATE);
  * diverged run   ATE > DIVERGED_FRAC * path length (trajectory exists, but is meaningless);
  * valid run      neither failed nor diverged; medians below use valid runs only;
  * coverage       share of the sequence FRAMES with a pose: n_poses (summary_extra) / frames in rgb.txt.
                   The pipeline's own `coverage` is a time span ratio (t_last - t_first of the trajectory over that of
                   rgb.txt); it is kept as coverage_time but not used, because rgb.txt of some sequences has isolated
                   frames far from the rest (seq02: the first frame is 96 s before the second), which makes the span
                   ratio depend on whether a method happened to output a pose for that frame.
  * path length    GNSS GT path (groundtruth.txt under --gt-root) when exported, else wheel odometry as a proxy.
"""
import re
import argparse
import csv
import math
import statistics as st
from collections import defaultdict
from pathlib import Path

DIVERGED_FRAC = 0.5  # ATE above half of the path length cannot be a tracking result

PARADIGM = {
    ("orbslam3", "mono"): "feature-based",
    ("orbslam3", "mono_inertial"): "feature-based VIO (optimisation)",
    ("dso", "mono"): "direct",
    ("dpvo", "mono"): "learning-based VO",
    ("dpvslam", "mono"): "learning-based SLAM",
    ("openvins", "mono_inertial"): "filter-based VIO",
    ("wheel_odom", "odom"): "baseline (no camera)",
}
ORDER = list(PARADIGM)

PAIRS = [  # (question, reference seq, changed seq)
    ("lighting", "seq04", "seq05"), ("lighting", "seq06", "seq08"), ("lighting", "seq11", "seq13"),
    ("direction", "seq02", "seq03"), ("direction", "seq06", "seq07"), ("direction", "seq11", "seq12"),
    ("environment", "seq02", "seq06"),
]


def fnum(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def path_length(traj):
    """Length of the XY path of a TUM trajectory (m)."""
    prev, total = None, 0.0
    with open(traj) as f:
        for line in f:
            p = line.split()
            if len(p) < 4 or p[0].startswith("#"):
                continue
            xy = (float(p[1]), float(p[2]))
            if prev:
                total += math.dist(prev, xy)
            prev = xy
    return total


def med(vals):
    vals = [v for v in vals if v is not None]
    return st.median(vals) if vals else None


def fmt(x, nd=2):
    return "" if x is None else f"{x:.{nd}f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--snapshot", default="results/team_2026-11-20")
    ap.add_argument("--traj-root", default="data/team_2026-11-20/results")
    ap.add_argument("--sequences", default="configs/sequences.csv")
    ap.add_argument("--gt-root", default=str(Path.home() / "slam-data/ucu_tum"))
    ap.add_argument("--out", default="results/analysis")
    a = ap.parse_args()
    snap, out = Path(a.snapshot), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    seqs = {r["seq"]: r for r in read_csv(a.sequences)}
    for s in seqs:
        gt = Path(a.gt_root).expanduser() / s / "groundtruth.txt"
        odom = Path(a.traj_root) / "wheel_odom/odom/ucu" / s / "traj_run1.txt"
        src = gt if gt.exists() else odom
        seqs[s]["path_m"] = path_length(src) if src.exists() else None
        seqs[s]["path_src"] = "gnss_gt" if src == gt else "wheel_odom"
        # number of frames in rgb.txt, as counted by the ORB-SLAM3 driver ("ORB3_STATS frames=N" in meta.yaml notes)
        meta = snap / "orbslam3/mono/ucu" / s / "meta.yaml"
        m = re.search(r"frames=(\d+)", meta.read_text()) if meta.exists() else None
        seqs[s]["frames"] = int(m.group(1)) if m else None

    extra = {(r["method"], r["mode"], r["seq"], r["run"]): r
             for r in read_csv(snap / "summaries/summary_extra_all.csv") if r["dataset"] == "ucu"}
    runs = defaultdict(list)
    for r in read_csv(snap / "summaries/summary_all.csv"):
        if r["dataset"] != "ucu":
            continue
        key = (r["method"], r["mode"], r["seq"])
        e = extra.get(key + (r["run"],), {})
        ate, plen = fnum(r["ate_rmse_m"]), seqs[r["seq"]]["path_m"]
        failed = r["tracking_lost"] == "true"
        diverged = (not failed and ate is not None and plen is not None and ate > DIVERGED_FRAC * plen)
        n_poses, frames = fnum(e.get("n_poses")), seqs[r["seq"]]["frames"]
        cov = (n_poses / frames) if (n_poses is not None and frames) else (0.0 if failed else None)
        runs[key].append({
            "run": r["run"], "host": r["host"], "ate": ate, "cov": cov, "cov_time": fnum(r["coverage"]),
            "failed": failed, "diverged": diverged,
            "d50": fnum(e.get("drift50_m")), "d100": fnum(e.get("drift100_m")),
        })

    # per (method, mode, seq)
    per_seq = {}
    for key, rs in runs.items():
        ok = [x for x in rs if not x["failed"] and not x["diverged"]]
        plen = seqs[key[2]]["path_m"]
        m_ate = med([x["ate"] for x in ok])
        per_seq[key] = {
            "n_runs": len(rs), "n_failed": sum(x["failed"] for x in rs),
            "n_diverged": sum(x["diverged"] for x in rs), "n_valid": len(ok),
            "ate_med": m_ate,
            "ate_min": min((x["ate"] for x in ok), default=None),
            "ate_max": max((x["ate"] for x in ok), default=None),
            "ate_pct": (100 * m_ate / plen) if (m_ate is not None and plen) else None,
            "cov_med": med([x["cov"] for x in rs]),
            "cov_time_med": med([x["cov_time"] for x in rs]),
            "d50_med": med([x["d50"] for x in ok]), "d100_med": med([x["d100"] for x in ok]),
        }

    cols = ["method", "mode", "paradigm", "seq", "environment", "lighting", "direction", "path_m",
            "n_runs", "n_valid", "n_failed", "n_diverged", "ate_med", "ate_min", "ate_max",
            "ate_pct_path", "coverage_med", "coverage_time_med", "drift50_med", "drift100_med", "path_src"]
    with open(out / "per_seq.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for mm in ORDER:
            for s in seqs:
                p = per_seq.get(mm + (s,))
                if not p:
                    continue
                q = seqs[s]
                w.writerow([*mm, PARADIGM[mm], s, q["environment"], q["lighting"], q["direction"],
                            fmt(q["path_m"], 0), p["n_runs"], p["n_valid"], p["n_failed"], p["n_diverged"],
                            fmt(p["ate_med"], 3), fmt(p["ate_min"], 3), fmt(p["ate_max"], 3),
                            fmt(p["ate_pct"]), fmt(p["cov_med"]), fmt(p["cov_time_med"]), fmt(p["d50_med"], 3),
                            fmt(p["d100_med"], 3), q["path_src"]])

    # per method (over sequences), plus per environment / lighting groups
    def group_stats(mm, sel):
        ps = [per_seq[mm + (s,)] for s in seqs if sel(seqs[s]) and mm + (s,) in per_seq]
        n = sum(p["n_runs"] for p in ps)
        return {
            "seqs": len(ps), "runs": n,
            "valid_pct": 100 * sum(p["n_valid"] for p in ps) / n if n else None,
            "failed": sum(p["n_failed"] for p in ps), "diverged": sum(p["n_diverged"] for p in ps),
            "ate_pct_med": med([p["ate_pct"] for p in ps]),
            "cov_med": med([p["cov_med"] for p in ps]),
            "d100_med": med([p["d100_med"] for p in ps]),
        }

    groups = [("all", lambda q: True),
              ("campus", lambda q: q["environment"] == "campus"),
              ("park", lambda q: q["environment"] == "park"),
              ("linear", lambda q: q["environment"] == "linear"),
              ("day", lambda q: q["lighting"] == "day"),
              ("twilight", lambda q: q["lighting"] == "twilight")]
    with open(out / "per_method.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["method", "mode", "paradigm", "group", "n_seqs", "n_runs", "valid_pct", "n_failed",
                    "n_diverged", "ate_pct_path_med", "coverage_med", "drift100_med"])
        for mm in ORDER:
            for g, sel in groups:
                s = group_stats(mm, sel)
                w.writerow([*mm, PARADIGM[mm], g, s["seqs"], s["runs"], fmt(s["valid_pct"], 0), s["failed"],
                            s["diverged"], fmt(s["ate_pct_med"]), fmt(s["cov_med"]), fmt(s["d100_med"], 3)])

    # paired conditions: ratio of median ATE (changed / reference), coverage delta, failures
    with open(out / "pairs.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["question", "ref_seq", "changed_seq", "method", "mode", "ate_ref", "ate_changed",
                    "ate_ratio", "cov_ref", "cov_changed", "cov_delta", "bad_ref", "bad_changed"])
        for qn, r_seq, c_seq in PAIRS:
            for mm in ORDER:
                pr, pc = per_seq.get(mm + (r_seq,)), per_seq.get(mm + (c_seq,))
                if not pr or not pc:
                    continue
                ratio = (pc["ate_med"] / pr["ate_med"]) if (pr["ate_med"] and pc["ate_med"] is not None) else None
                dc = (pc["cov_med"] - pr["cov_med"]) if (pr["cov_med"] is not None and pc["cov_med"] is not None) else None
                w.writerow([qn, r_seq, c_seq, *mm, fmt(pr["ate_med"], 3), fmt(pc["ate_med"], 3), fmt(ratio),
                            fmt(pr["cov_med"]), fmt(pc["cov_med"]), fmt(dc),
                            pr["n_failed"] + pr["n_diverged"], pc["n_failed"] + pc["n_diverged"]])

    print(f"wrote {out}/per_seq.csv, per_method.csv, pairs.csv "
          f"({len(runs)} method-seq cells, {sum(len(v) for v in runs.values())} runs)")


if __name__ == "__main__":
    main()
