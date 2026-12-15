#!/usr/bin/env bash
# One ORB-SLAM3 run through the TEAM pipeline (oToTak/slam-project-methods, used read-only)
# with the local ORB-SLAM3 build and a tuning variant of the settings.
# Usage: team_run.sh <variant> <seq> <run>
#   variant: a file configs/orbslam3/tuning/UCU_mono_inertial_<variant>.yaml, or 'pace1'
#            (= base settings fed at real-time pace, ORB3_PACE=1)
# Env (defaults): TEAM_REPO=~/slam-project-methods DATA_ROOT=~/slam-data ORB3_DIR=~/ORB_SLAM3
#                 ORB3_BIN=~/opt/orbslam3_team/bin/orbslam3_tum (team driver built against ORB3_DIR)
# Results: $DATA_ROOT/exp/tune_<variant>/results/orbslam3/mono_inertial/ucu/<seq>/ + summary.csv
set -euo pipefail
variant=$1; seq=$2; run=$3
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "${TEAM_REPO:-$HOME/slam-project-methods}"
source scripts/setup/env.sh
shared=${DATA_ROOT_OVERRIDE:-$HOME/slam-data}
# Each variant gets its own DATA_ROOT: run.sh keeps the raw driver output in $DATA_ROOT/orbslam3_work/<mode>/<ds>/<seq>/run<R>,
# so two variants running the same seq/run in parallel would otherwise overwrite each other's raw trajectory.
vroot=$shared/exp/tune_$variant/root
mkdir -p "$vroot/logs"           # own logs too: run.sh names logs by seq/run/second, parallel runs would collide
ln -sfn "$shared/ucu_tum" "$vroot/ucu_tum"
export DATA_ROOT=$vroot PATH=$HOME/venvs/slam/bin:$PATH
export ORB3_DIR=${ORB3_DIR_OVERRIDE:-$HOME/ORB_SLAM3} ORB3_BIN=${ORB3_BIN_OVERRIDE:-$HOME/opt/orbslam3_team/bin/orbslam3_tum}
source scripts/orbslam3/env_orbslam3.sh
if [ "$variant" = pace1 ]; then
  export ORB3_PACE=1 ORB3_SETTINGS=$here/configs/orbslam3/tuning/UCU_mono_inertial_base.yaml
else
  export ORB3_SETTINGS=$here/configs/orbslam3/tuning/UCU_mono_inertial_$variant.yaml
fi
[ -f "$ORB3_SETTINGS" ] || { echo "no settings $ORB3_SETTINGS" >&2; exit 2; }
export RESULTS_ROOT=$shared/exp/tune_$variant/results QUEUE_MODE=mono_inertial
mkdir -p "$RESULTS_ROOT"
bash scripts/orbslam3/run.sh ucu "$seq" --run "$run"
