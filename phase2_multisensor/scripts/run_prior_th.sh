#!/usr/bin/env bash
# Experiment V-th (DECISIONS 2026-12-28): fixed threshold 0.5 m, odometry only, counters build, 2 TBB threads each,
# in parallel (counts, not timing). Starts only after experiment K has ended (no timing run may share the machine).
set -euo pipefail
cd "$(dirname "$0")/.."; mkdir -p results/prior
until grep -q "K ALLDONE" results/tradeoff/K_driver.out 2>/dev/null || ! pgrep -f run_tradeoff.sh >/dev/null; do sleep 60; done
one() { set -- $1; p=results/prior/VT_$2_$3_fix0.5; [ -s "$p.npz" ] && return 0
  KS_FIXED_TH=0.5 KS_THREADS=2 .venv-counters/bin/python scripts/prior_test.py $1 $2 $3 $p > $p.log 2>&1; echo "done $2 $3 $(date -Is)"; }
export -f one
printf "%s\n" "nclt 2012-04-29 cv" "nclt 2012-04-29 imu" "kitti 00 cv" | xargs -P 3 -I{} bash -c 'one "{}"'
echo "VT ALLDONE $(date -Is)"
