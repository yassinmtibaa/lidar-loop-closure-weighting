#!/usr/bin/env bash
# Experiment T (DECISIONS 2026-11-27): ONE timed KISS-SLAM run in .venv-hessian, pinned to physical P-cores.
# usage: ./scripts/run_timing.sh <name> <I|W|H> <P2|P4> <kitti|nclt> <seq> <on|off>
#   kitti seq = 00 / 05 / 08; nclt seq = 2012-01-15 ...
# Writes results/timing/<name>.{log,time,sysstate} and, with timing on, <name>.jsonl. Run one at a time.
set -euo pipefail
cd "$(dirname "$0")/.."
NAME=$1; COND=$2; PLAT=$3; DL=$4; SEQ=$5; TIMING=$6; ROOT=$PWD
OUT=$ROOT/results/timing; mkdir -p "$OUT"
# Physical P-cores, one thread per core, no SMT siblings, CPU 0 avoided (lscpu, logged 2026-11-27)
case $PLAT in P2) CPUS=4,6; NT=2 ;; P4) CPUS=2,4,6,8; NT=4 ;; *) echo "bad platform"; exit 1 ;; esac
case $COND in
  I) export KISS_ICP_HESSIAN=0 ;;
  W) export KISS_ICP_HESSIAN=0 KS_ODOM_INFO=1,1,1,1e3,1e3,1e3 KS_CLOSURE_INFO=1,1,1,1e3,1e3,1e3 ;;
  H) export KISS_ICP_HESSIAN=1 KS_ODOM_INFO=hessian ;;
  *) echo "bad condition"; exit 1 ;;
esac
if [ "$TIMING" = on ]; then export KS_TIMING=$OUT/$NAME.jsonl; else unset KS_TIMING; fi
case $DL in
  kitti) DATA=(--dataloader kitti --sequence "$SEQ" "$ROOT/../data/kitti/dataset") ;;
  nclt) DATA=(--dataloader nclt "$ROOT/data/nclt/$SEQ") ;;
esac
CFG=$(mktemp /tmp/timing_${NAME}_XXXX.yaml)
sed -e "s|^out_dir:.*|out_dir: $OUT/${NAME}_seq$SEQ|" -e "s|max_num_threads: 0|max_num_threads: $NT|" \
  configs/kiss_slam_default.yaml > "$CFG"
{
  date -Is; echo "cond=$COND plat=$PLAT cpus=$CPUS threads=$NT timing=$TIMING"
  for c in ${CPUS//,/ }; do
    echo "cpu$c governor=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/scaling_governor)" \
      "epp=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/energy_performance_preference)" \
      "cur_khz=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/scaling_cur_freq)" \
      "min_khz=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/scaling_min_freq)" \
      "max_khz=$(cat /sys/devices/system/cpu/cpu$c/cpufreq/scaling_max_freq)"
  done
  echo "no_turbo=$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)"
  echo "loadavg=$(cat /proc/loadavg)"
  env | grep -E '^(KISS_ICP_HESSIAN|KS_)' | sort
} > "$OUT/$NAME.sysstate"
/usr/bin/time -v -o "$OUT/$NAME.time" taskset -c "$CPUS" .venv-hessian/bin/kiss_slam_pipeline "${DATA[@]}" \
  --config "$CFG" > "$OUT/$NAME.log" 2>&1
rm -f "$CFG"
echo "$NAME: $(grep -E 'Elapsed' "$OUT/$NAME.time" | awk '{print $NF}') wall, \
$(grep -E 'Maximum resident' "$OUT/$NAME.time" | awk '{print $NF}') kB peak RSS"
