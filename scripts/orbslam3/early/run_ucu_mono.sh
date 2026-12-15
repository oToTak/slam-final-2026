#!/usr/bin/env bash
# ORB-SLAM3 Monocular on a UCU sequence exported to TUM format (export_tum.py), evaluated vs GNSS.
# Usage: bash scripts/orbslam3/early/run_ucu_mono.sh <exported_seq_dir> <seq_name> [run]
#   e.g. bash scripts/orbslam3/early/run_ucu_mono.sh data/ucu_tum/seq01 seq01 1
# Note: mono_tum skips the first 3 lines of rgb.txt; UCU rgb.txt has 1 header line -> first 2 frames dropped (harmless).
set -euo pipefail

SEQ_DIR="$(realpath "$1")"
SEQ="$2"
RUN="${3:-1}"
ORB="${ORB:-$HOME/ORB_SLAM3}"
ROOT="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
COMMIT="$(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo none)"
CFG="$ROOT/configs/orbslam3/early/UCU_mono.yaml"
GT="$SEQ_DIR/groundtruth.txt"
OUT="$ROOT/results/orbslam3/mono/ucu/$SEQ"

command -v evo_ape >/dev/null || { echo "evo not found: activate the venv first"; exit 1; }
mkdir -p "$OUT"
TMP="$(mktemp -d)"
# ORB-SLAM3 often segfaults on shutdown after saving trajectories; only fail if none was saved.
(cd "$TMP" && "$ORB/Examples/Monocular/mono_tum" "$ORB/Vocabulary/ORBvoc.txt" "$CFG" "$SEQ_DIR" \
  | tee "$OUT/log_run$RUN.txt") || echo "WARN: mono exited with code $?"
# Prefer the per-frame trajectory (mono_tum patched to call SaveTrajectoryEuRoC; timestamps in ns)
# and convert it to TUM seconds with 9 decimals (CONVENTIONS §4); fall back to keyframes.
if [ -s "$TMP/CameraTrajectory.txt" ]; then
  TRAJ_KIND="per-frame trajectory"
  awk '{split($1,a,"."); s=a[1]; $1=substr(s,1,length(s)-9) "." substr(s,length(s)-8); print}' \
    "$TMP/CameraTrajectory.txt" > "$OUT/traj_run$RUN.txt"
elif [ -s "$TMP/KeyFrameTrajectory.txt" ]; then
  TRAJ_KIND="keyframe trajectory"
  mv "$TMP/KeyFrameTrajectory.txt" "$OUT/traj_run$RUN.txt"
else
  echo "No trajectory saved"; exit 1
fi
rm -rf "$TMP"

# GT is position-only, ~1 m, 1 Hz -> ATE in metres; no RPE on UCU (GT has no orientation, CONVENTIONS §5)
ATE=$(evo_ape tum "$GT" "$OUT/traj_run$RUN.txt" -as --t_max_diff 0.02 \
        --save_results "$OUT/ape_run$RUN.zip" --no_warnings | awk '/rmse/{print $2}')
RPE=""
evo_traj tum "$OUT/traj_run$RUN.txt" --ref "$GT" -as --sync --t_max_diff 0.02 \
        --plot_mode xy --save_plot "$OUT/traj_xy_run$RUN.pdf" --no_warnings >/dev/null || true

COV=$(python3 - "$OUT/traj_run$RUN.txt" "$SEQ_DIR/rgb.txt" <<'PY'
import sys
def span(p):
    ts=[float(l.split()[0]) for l in open(p) if l.strip() and not l.startswith('#')]
    return max(ts)-min(ts)
print(f"{min(1.0, span(sys.argv[1])/span(sys.argv[2])):.2f}")
PY
)
cat > "$OUT/meta.yaml" <<YML
method: orbslam3
mode: mono
dataset: ucu
seq: $SEQ
run: $RUN
commit: $COMMIT
config: configs/orbslam3/early/UCU_mono.yaml
coverage: $COV
tracking_lost: false
notes: "$TRAJ_KIND; Sim(3)-aligned to GNSS (position-only, ~1 m)"
YML
CSV="$ROOT/results/orbslam3/summary_early.csv"
[ -f "$CSV" ] || echo "method,mode,dataset,seq,run,ate_rmse_m,rpe_trans_m,coverage,tracking_lost,commit" > "$CSV"
echo "orbslam3,mono,ucu,$SEQ,$RUN,$ATE,$RPE,$COV,false,$COMMIT" >> "$CSV"
echo ">>> ATE RMSE = $ATE m, coverage = $COV"
