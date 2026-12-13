#!/usr/bin/env bash
# Experiment H main runs (DECISIONS 2026-11-14 / 2026-11-30): 3 patched KISS-ICP passes (HX0, HX4), then
# 9 KISS-SLAM runs with KS_ODOM_INFO=hessian (3 per tune session), 2 jobs at a time. A job starts only on AC power.
# usage: [START="2026-12-01 00:00"] ./scripts/run_hessian_main.sh   (run it under systemd-inhibit, detached)
cd "$(dirname "$0")/.."
export ROOT=$PWD
waitac() {
  local said=0
  until [ "$(cat /sys/class/power_supply/AC/online)" = 1 ]; do
    [ $said = 0 ] && echo "PAUSED_NO_AC $(date -Is) before $1" && said=1
    sleep 30
  done
  [ $said = 1 ] && echo "RESUMED_AC $(date -Is)"
  return 0
}
export -f waitac
if [ -n "${START:-}" ]; then
  echo "waiting for $START (now $(date -Is))"
  until [ "$(date +%s)" -ge "$(date -d "$START" +%s)" ]; do sleep 30; done
fi
echo "START $(date -Is)"
printf "%s\n" 2012-01-15 2012-04-29 2012-08-04 | xargs -P 2 -I{} bash -c '
  waitac pass_{}
  /usr/bin/time -v -o results/hessian_pass_{}.time .venv-hessian/bin/python -W ignore scripts/hessian_pass.py {} \
    results/hessian_pass_{}.npz > results/hessian_pass_{}.log 2>&1
  echo "pass {} done $(date -Is) $(grep -E "Elapsed|Exit status" results/hessian_pass_{}.time | tr -s " " | tr "\n" ";")"
'
printf "%s\n" 1:2012-01-15 1:2012-04-29 1:2012-08-04 2:2012-01-15 2:2012-04-29 2:2012-08-04 \
  3:2012-01-15 3:2012-04-29 3:2012-08-04 | xargs -P 2 -I{} bash -c '
  r=${1%%:*}; s=${1#*:}; waitac slam_r${r}_$s
  OUT=$ROOT/results/slam_hessian_r${r}_seq$s
  TMP=$(mktemp /tmp/slam_hessian_r${r}_${s}_XXXX.yaml)
  sed "s|^out_dir:.*|out_dir: $OUT|" configs/kiss_slam_default.yaml > "$TMP"
  KS_ODOM_INFO=hessian /usr/bin/time -v -o $OUT.time .venv-hessian/bin/kiss_slam_pipeline --dataloader nclt \
    --config "$TMP" $ROOT/data/nclt/$s > $OUT.log 2>&1
  rm -f "$TMP"
  echo "slam r$r $s done $(date -Is) $(grep -E "Elapsed|Maximum resident|Exit status" $OUT.time | tr -s " " | tr "\n" ";")"
' _ {}
echo ALLDONE $(date -Is)
