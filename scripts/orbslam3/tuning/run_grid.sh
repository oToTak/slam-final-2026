#!/usr/bin/env bash
# Run a grid of tuning jobs, JOBS at a time. Each job line: "<variant> <seq> <run>".
# Usage: run_grid.sh <jobs_file> [JOBS=2]   (logs: $DATA_ROOT/logs/tune_*.log)
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
logs=${DATA_ROOT_OVERRIDE:-$HOME/slam-data}/logs; mkdir -p "$logs"
grep -vE '^\s*(#|$)' "$1" | xargs -P "${JOBS:-2}" -L 1 bash -c \
  'bash "'"$here"'/team_run.sh" "$0" "$1" "$2" > "'"$logs"'/tune_$0_$1_run$2.log" 2>&1; echo "$(date +%T) $0 $1 run$2 exit=$?"'
echo "GRID_DONE $(date '+%F %T')"
