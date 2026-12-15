#!/usr/bin/env python3
"""Evaluate a multi-session relocalization run of ORB-SLAM3 mono (run_reloc.sh outputs).

Protocol ("relocalization in known places"), one ORB-SLAM3 process with two sessions (run_reloc.sh):
  1. session 0 (map): seq A is mapped from scratch;
  2. session 1 (loc): after System::ChangeDataset() seq B starts a new map; when ORB-SLAM3 recognises a place of A,
     it merges the new map into A's map (place recognition + map merging);
  3. at the end the final keyframes of all maps are dumped (frames.txt.kf). The keyframes of A in A's map are aligned
     to GNSS GT once (Sim(3), like ATE for mono; GT interpolated at keyframe times) -> transform S_A;
  4. the keyframes of B that ended up in A's map are in A's frame; S_A is applied to them WITHOUT re-alignment and
     compared with B's GT. A small error means B was placed in the right part of the known map, not only tracked.
Metrics: merged = some final map holds keyframes of both sessions; time and GT distance travelled by B before the merge
(online log); share of B frames tracked; share of B keyframes placed in A's map; their position error
(median / RMSE / p90).
(B's own ATE is NOT used: it would re-align B and hide a wrong placement.)

Usage: python scripts/orbslam3/reloc/eval_reloc.py --run seq04_then_seq05_r1 --seq-a seq04 --seq-b seq05 \
          [--data ~/slam-data] [--out results/orbslam3/reloc/summary.csv]
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np

T_MAX_DIFF = 0.02  # s, same association threshold as the team eval (evo --t_max_diff 0.02)


def first_frame_time(seq_dir):
    with open(seq_dir / "rgb.txt") as f:
        for line in f:
            if line.strip() and not line.startswith("#"):
                return float(line.split()[0])
    raise SystemExit(f"empty {seq_dir}/rgb.txt")


def read_gt(seq_dir):
    a = np.loadtxt(seq_dir / "groundtruth.txt", comments="#")
    return a[:, 0], a[:, 1:4]


def read_frames(path, session, t0):
    """(idx, t_abs, state, map_id, map_kfs, xyz|None) of one session of frames.txt."""
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                continue
            p = line.split()
            if int(p[0]) != session:
                continue
            rows.append((int(p[1]), t0 + float(p[2]), int(p[3]), int(p[4]), int(p[5]),
                         [float(x) for x in p[6:9]] if len(p) >= 9 else None))
    return rows


def associate(t_est, t_gt):
    """index pairs (i_est, j_gt): for every GT stamp the nearest estimate within T_MAX_DIFF."""
    pairs = []
    if len(t_est) == 0:
        return pairs
    for j, tg in enumerate(t_gt):
        i = int(np.searchsorted(t_est, tg))
        best = min((k for k in (i - 1, i) if 0 <= k < len(t_est)), key=lambda k: abs(t_est[k] - tg))
        if abs(t_est[best] - tg) <= T_MAX_DIFF:
            pairs.append((best, j))
    return pairs


def umeyama(src, dst, with_scale=True):
    """s, R, t minimising |dst - (s R src + t)|  (Umeyama 1991)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    s = (np.trace(np.diag(D) @ S) / (xs ** 2).sum() * len(src)) if with_scale else 1.0
    return s, R, mu_d - s * R @ mu_s


def gt_at(t, x, t_gt, x_gt):
    """keyframes inside the GT span and GT positions linearly interpolated at their times (GT is 1 Hz)."""
    m = (t >= t_gt[0]) & (t <= t_gt[-1])
    t, x = t[m], x[m]
    y = np.stack([np.interp(t, t_gt, x_gt[:, i]) for i in range(3)], axis=1)
    return t, x, y


def path_len(xyz):
    return float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()) if len(xyz) > 1 else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--data", default=str(Path.home() / "slam-data"))
    ap.add_argument("--run", required=True, help="run name (reloc/runs/<name>/frames.txt)")
    ap.add_argument("--seq-a", required=True)
    ap.add_argument("--seq-b", required=True)
    ap.add_argument("--out", help="append one row to this CSV")
    a = ap.parse_args()
    data = Path(a.data).expanduser()
    da, db = data / "ucu_tum" / a.seq_a, data / "ucu_tum" / a.seq_b
    frames = data / "reloc/runs" / a.run / "frames.txt"
    fa = read_frames(frames, 0, first_frame_time(da))
    fb = read_frames(frames, 1, first_frame_time(db))

    tga, ga = read_gt(da)
    tgb, gb = read_gt(db)
    tb0, tb_end = fb[0][1], fb[-1][1]

    # 1. final keyframes (map kf session t x y z ...). A cross-session merge happened iff some final map holds
    #    keyframes of BOTH sessions; that map (most session-1 keyframes) is "the map of A" for the evaluation.
    #    Without a shared map, map A = the map with most session-0 keyframes (for map_ate only).
    kf = np.loadtxt(str(frames) + ".kf", comments="#", ndmin=2)
    maps = sorted(set(kf[:, 0].astype(int)))
    n0 = {m: int(((kf[:, 0] == m) & (kf[:, 2] == 0)).sum()) for m in maps}
    n1 = {m: int(((kf[:, 0] == m) & (kf[:, 2] == 1)).sum()) for m in maps}
    shared = [m for m in maps if n0[m] > 0 and n1[m] > 0]
    map_a = max(shared, key=lambda m: n1[m]) if shared else max(maps, key=lambda m: n0[m])
    ka = kf[(kf[:, 0] == map_a) & (kf[:, 2] == 0)]
    ta, xa, ya = gt_at(ka[:, 3] + first_frame_time(da), ka[:, 4:7], tga, ga)
    if len(ta) < 10:
        raise SystemExit(f"map session: only {len(ta)} keyframes inside the GT span")
    s, R, t = umeyama(xa, ya)
    err_a = np.linalg.norm((s * (R @ xa.T)).T + t - ya, axis=1)
    # keyframes of session 1 placed in A's map, scored with S_A and NO re-alignment
    kb = kf[(kf[:, 0] == map_a) & (kf[:, 2] == 1)] if shared else np.zeros((0, kf.shape[1]))
    tb, xb, yb = gt_at(kb[:, 3] + first_frame_time(db), kb[:, 4:7], tgb, gb) if len(kb) else ([], [], [])
    e = np.linalg.norm((s * (R @ np.asarray(xb).T)).T + t - yb, axis=1) if len(tb) else np.array([])
    n_kf_b = int((kf[:, 2] == 1).sum())

    # 2. merge moment (online log): first session-1 frame tracked in the (final) shared map while that map already
    #    holds most of A's keyframes (the map id of the merged map is kept until the end on this commit)
    merge_idx = None
    if shared:
        merge_idx = next((k for k, r in enumerate(fb) if r[3] == map_a and r[4] >= 0.5 * len(ka)), None)

    row = {"seq_a": a.seq_a, "seq_b": a.seq_b, "run": a.run, "maps_a": sum(1 for m in maps if n0[m] > 0),
           "map_kfs_a": len(ka), "map_ate_m": round(float(np.sqrt((err_a ** 2).mean())), 3),
           "merged": bool(shared),
           "t_merge_s": round(fb[merge_idx][1] - tb0, 2) if merge_idx is not None else "",
           "dist_merge_m": round(path_len(gb[tgb <= fb[merge_idx][1]]), 1) if merge_idx is not None else "",
           "b_frames_tracked": round(sum(1 for r in fb if r[2] == 2) / len(fb), 3),
           "b_kfs_in_map_a": len(kb), "b_kfs_total": n_kf_b,
           "b_kfs_in_map_a_frac": round(len(kb) / n_kf_b, 3) if n_kf_b else 0.0,
           "err_med_m": round(float(np.median(e)), 3) if len(e) else "",
           "err_rmse_m": round(float(np.sqrt((e ** 2).mean())), 3) if len(e) else "",
           "err_p90_m": round(float(np.percentile(e, 90)), 3) if len(e) else ""}
    row["seq_b_duration_s"] = round(tb_end - tb0, 1)
    for k, v in row.items():
        print(f"{k:18s} {v}")
    if a.out:
        out = Path(a.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        new = not out.exists()
        with open(out, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)


if __name__ == "__main__":
    main()
