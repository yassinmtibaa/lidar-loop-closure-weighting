#!/usr/bin/env bash
# Experiment R-ICP (DECISIONS 2026-12-27): 8 odometry-only runs, 3 jobs, resumable. results/rate/R_<seq>_s<stride>.jsonl
set -euo pipefail
cd "$(dirname "$0")/.."; mkdir -p results/rate
one() { set -- $1; f=results/rate/R_$2_s$3.jsonl; [ -s "$f" ] && return 0
  .venv-counters/bin/python scripts/rate_test.py $1 $2 $3 $f.part > results/rate/R_$2_s$3.log 2>&1 && mv $f.part $f; echo "done $2 s$3 $(date -Is)"; }
export -f one
printf "%s\n" "nclt 2012-04-29 1" "nclt 2012-04-29 2" "kitti 00 1" "kitti 00 2" "kitti 08 1" "kitti 08 2" "kitti 05 1" "kitti 05 2" | xargs -P 3 -I{} bash -c 'one "{}"'
echo "R ALLDONE $(date -Is)"
