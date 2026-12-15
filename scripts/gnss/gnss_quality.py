#!/usr/bin/env python3
"""Reliability of the GNSS ground truth of a UCU sequence, read directly from its .mcap.

Reads only /gnss (sensor_msgs/NavSatFix, raw receiver output) and /pose (PoseWithCovarianceStamped, the topic that
export_tum.py writes to groundtruth.txt). Per sequence it reports:
  * fix status distribution of /gnss (-1 no fix, 0 fix, 1 SBAS, 2 GBAS/RTK) and the number of messages;
  * horizontal / vertical standard deviation of /pose from its covariance (median, p90, max);
  * GT gaps (dt > 1.5 s at a nominal 1 Hz) and jumps (implied speed > MAX_SPEED: the Husky cannot drive that fast);
and writes the per-message table for later per-segment use.

Usage: python -I scripts/gnss/gnss_quality.py <sequence-N dir with .mcap> <seqNN> --out results/gnss [--per-msg-dir DIR]
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

MAX_SPEED = 2.5  # m/s; Husky A200 top speed is 1.0 m/s, so more than 2.5 m/s between GT fixes is a jump
GAP_S = 1.5


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag_dir")
    ap.add_argument("seq")
    ap.add_argument("--out", default="results/gnss")
    ap.add_argument("--per-msg-dir", help="write <seq>_pose.csv and <seq>_gnss.csv here (large, keep out of git)")
    a = ap.parse_args()
    ts = get_typestore(Stores.ROS2_HUMBLE)
    gnss, pose = [], []
    with Reader(a.bag_dir) as r:
        conns = [c for c in r.connections if c.topic in ("/gnss", "/pose")]
        for c, t, raw in r.messages(connections=conns):
            m = ts.deserialize_cdr(raw, c.msgtype)
            if c.topic == "/gnss":
                cov = m.position_covariance
                gnss.append((t * 1e-9, int(m.status.status), int(m.status.service), m.latitude, m.longitude,
                             m.altitude, math.sqrt(max(cov[0], 0)), math.sqrt(max(cov[4], 0)),
                             math.sqrt(max(cov[8], 0)), int(m.position_covariance_type)))
            else:
                p, cov = m.pose.pose.position, m.pose.covariance
                pose.append((t * 1e-9, p.x, p.y, p.z, math.sqrt(max(cov[0], 0)), math.sqrt(max(cov[7], 0)),
                             math.sqrt(max(cov[14], 0))))
    if not pose:
        raise SystemExit("no /pose messages")
    P = np.array(pose)
    G = np.array(gnss) if gnss else np.zeros((0, 10))
    dt = np.diff(P[:, 0])
    step = np.linalg.norm(np.diff(P[:, 1:3], axis=0), axis=1)
    speed = step / np.maximum(dt, 1e-6)
    h_std = np.hypot(P[:, 4], P[:, 5])
    status = {k: int((G[:, 1] == k).sum()) for k in (-1, 0, 1, 2)} if len(G) else {}
    row = {
        "seq": a.seq, "n_pose": len(P), "duration_s": round(P[-1, 0] - P[0, 0], 1),
        "path_m": round(float(step.sum()), 1),
        "n_gnss": len(G), "fix_none": status.get(-1, 0), "fix_plain": status.get(0, 0),
        "fix_sbas": status.get(1, 0), "fix_gbas": status.get(2, 0),
        "h_std_med_m": round(float(np.median(h_std)), 3), "h_std_p90_m": round(float(np.percentile(h_std, 90)), 3),
        "h_std_max_m": round(float(h_std.max()), 3), "v_std_med_m": round(float(np.median(P[:, 6])), 3),
        "n_gaps": int((dt > GAP_S).sum()), "max_gap_s": round(float(dt.max()), 2),
        "n_jumps": int((speed > MAX_SPEED).sum()), "max_speed_mps": round(float(speed.max()), 2),
        "gnss_cov_type": int(np.median(G[:, 9])) if len(G) else "",
    }
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    f = out / "gnss_quality.csv"
    old = [r for r in csv.DictReader(open(f))] if f.exists() else []
    old = [r for r in old if r["seq"] != a.seq] + [{k: str(v) for k, v in row.items()}]
    old.sort(key=lambda r: r["seq"])
    with open(f, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row))
        w.writeheader()
        w.writerows(old)
    if a.per_msg_dir:
        d = Path(a.per_msg_dir)
        d.mkdir(parents=True, exist_ok=True)
        np.savetxt(d / f"{a.seq}_pose.csv", P, delimiter=",", fmt="%.9f",
                   header="t,x,y,z,std_x,std_y,std_z", comments="")
        np.savetxt(d / f"{a.seq}_gnss.csv", G, delimiter=",", fmt="%.9f",
                   header="t,status,service,lat,lon,alt,std_e,std_n,std_u,cov_type", comments="")
    for k, v in row.items():
        print(f"{k:16s} {v}")


if __name__ == "__main__":
    main()
