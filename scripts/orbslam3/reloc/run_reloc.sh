#!/usr/bin/env bash
# Multi-session relocalization with ORB-SLAM3 mono (team settings UCU_mono.yaml, local build):
# one process runs <seqA> (map session) and then <seqB> (localisation session) as consecutive sessions.
# Usage: run_reloc.sh <seqA> <seqB> <name>
# Outputs: $DATA_ROOT/reloc/runs/<name>/{frames.txt,log.txt,settings.yaml}
# Env: DATA_ROOT=~/slam-data TEAM_REPO=~/slam-project-methods ORB3_DIR=~/ORB_SLAM3
#      RELOC_BIN=~/opt/orbslam3_reloc/build/orbslam3_reloc PACE=0
set -euo pipefail
seq_a=$1; seq_b=$2; name=$3
data=${DATA_ROOT:-$HOME/slam-data}; team=${TEAM_REPO:-$HOME/slam-project-methods}
orb=${ORB3_DIR:-$HOME/ORB_SLAM3}; bin=${RELOC_BIN:-$HOME/opt/orbslam3_reloc/build/orbslam3_reloc}
run="$data/reloc/runs/$name"
mkdir -p "$run"
[ ! -e "$run/frames.txt" ] || { echo "$run/frames.txt exists, refusing to overwrite" >&2; exit 1; }
cp "$team/configs/orbslam3/UCU_mono.yaml" "$run/settings.yaml"
export LD_LIBRARY_PATH="$orb/lib:$orb/Thirdparty/DBoW2/lib:$orb/Thirdparty/g2o/lib:${LD_LIBRARY_PATH:-}"
{ echo "seq_a=$seq_a seq_b=$seq_b team_commit=$(git -C "$team" rev-parse --short HEAD) pace=${PACE:-0} $(date '+%F %T')"
  "$bin" "$orb/Vocabulary/ORBvoc.txt" "$run/settings.yaml" "$run/frames.txt" \
         "$data/ucu_tum/$seq_a" "$data/ucu_tum/$seq_b" --pace "${PACE:-0}"
} > "$run/log.txt" 2>&1
grep -E "RELOC_(SESSION|STATS|MAPS|CRASH)" "$run/log.txt"
