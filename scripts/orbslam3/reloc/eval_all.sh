#!/usr/bin/env bash
# Re-evaluate every finished relocalization run (reloc/runs/<seqA>_then_<seqB>_r<N>) into one CSV.
# Usage: eval_all.sh [out_csv=results/orbslam3/reloc/runs.csv]   (from the repo root, slam venv python)
set -uo pipefail
out=${1:-results/orbslam3/reloc/runs.csv}
data=${DATA_ROOT:-$HOME/slam-data}
py=${PY:-$HOME/venvs/slam/bin/python}
mkdir -p "$(dirname "$out")"; rm -f "$out"
for d in "$data"/reloc/runs/*_then_*_r*; do
  n=$(basename "$d"); [ -f "$d/frames.txt.kf" ] || { echo "skip $n (unfinished)"; continue; }
  a=${n%%_then_*}; b=${n#*_then_}; b=${b%_r*}
  "$py" "$(dirname "$0")/eval_reloc.py" --data "$data" --run "$n" --seq-a "$a" --seq-b "$b" --out "$out" > /dev/null \
    || echo "FAILED $n"
done
echo "wrote $out"
