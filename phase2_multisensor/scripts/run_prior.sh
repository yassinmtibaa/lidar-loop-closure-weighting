#!/usr/bin/env bash
# Experiment V (DECISIONS 2026-12-27): 10 odometry-only runs in .venv-counters, all in parallel with 2 TBB threads each
# (counts, not timing; unpinned). results/prior/V_<seq>_<mode>.{jsonl,npz,log}. Resumable.
set -euo pipefail
cd "$(dirname "$0")/.."; mkdir -p results/prior
one() { set -- $1; p=results/prior/V_$2_$3; [ -s "$p.npz" ] && return 0
  KS_THREADS=2 .venv-counters/bin/python scripts/prior_test.py $1 $2 $3 $p > $p.log 2>&1; echo "done $2 $3 $(date -Is)"; }
export -f one
printf "%s\n" "nclt 2012-08-04 cv" "nclt 2012-08-04 oracle" "nclt 2012-08-04 odom" "nclt 2012-08-04 imu" \
  "nclt 2012-04-29 cv" "nclt 2012-04-29 oracle" "nclt 2012-04-29 odom" "nclt 2012-04-29 imu" \
  "kitti 00 cv" "kitti 00 oracle" | xargs -P 10 -I{} bash -c 'one "{}"'
echo "V ALLDONE $(date -Is)"
