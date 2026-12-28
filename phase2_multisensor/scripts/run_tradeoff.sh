#!/usr/bin/env bash
# Experiment K (DECISIONS 2026-12-27): accuracy vs computation at P2 (CPUs 4,6, 2 threads), condition I, timed build
# (.venv-hessian; stride, prior and stage timers are env-gated and off by default), ONE job at a time.
# Each run waits for AC power and the 2.6 GHz pin (sudo scripts/pin_freq.sh) and for no other experiment process.
# usage: ./scripts/run_tradeoff.sh [runlist]   default list below; resumable (runs with a .time file are skipped);
#        touch results/tradeoff/STOP to stop before the next run.
# run spec: <name> <kitti|nclt> <seq> <cfg> [stages]   cfg: D (default), S2 (every 2nd scan), C20 (max 20 ICP iterations),
#           P:<npy> (motion prior file)
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD; OUT=$ROOT/results/tradeoff; mkdir -p "$OUT"
pinned() { for c in 4 6; do d=/sys/devices/system/cpu/cpu$c/cpufreq
  [ "$(cat $d/scaling_min_freq)" = 2600000 ] && [ "$(cat $d/scaling_max_freq)" = 2600000 ] || return 1; done
  [ "$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)" = 1 ]; }
ready() { [ "$(cat /sys/class/power_supply/A*/online)" = 1 ] && pinned && ! pgrep -r R,S,D -f "prior_test.py|rate_test.py|run_counters.sh" >/dev/null; }  # stopped (SIGSTOP) processes do not block
one() {
  local name=$1 dl=$2 seq=$3 cfgk=$4 stages=${5:-}
  [ -s "$OUT/$name.time" ] && { echo "skip $name"; return 0; }
  until ready; do [ -e "$OUT/STOP" ] && exit 0; sleep 30; done
  [ -e "$OUT/STOP" ] && exit 0
  local data cfg; case $dl in kitti) data=(--dataloader kitti --sequence "$seq" "$ROOT/../data/kitti/dataset") ;;
    nclt) data=(--dataloader nclt "$ROOT/data/nclt/$seq") ;; esac
  cfg=$(mktemp /tmp/tradeoff_${name}_XXXX.yaml)
  sed -e "s|^out_dir:.*|out_dir: $OUT/${name}_seq$seq|" -e "s|max_num_threads: 0|max_num_threads: 2|" configs/kiss_slam_default.yaml > "$cfg"
  local envs=(KISS_ICP_HESSIAN=0 KS_TIMING="$OUT/$name.jsonl")
  case $cfgk in D) ;; S2) envs+=(KS_STRIDE=2) ;; C20) sed -i "s|max_num_iterations: 500|max_num_iterations: 20|" "$cfg" ;;
    P:*) envs+=(KS_PRIOR="${cfgk#P:}") ;; *) echo "bad cfg $cfgk"; exit 1 ;; esac
  [ -n "$stages" ] && envs+=(KS_STAGES="$OUT/$name.stages.jsonl")
  { date -Is; echo "name=$name dl=$dl seq=$seq cfg=$cfgk cpus=4,6 threads=2"
    for c in 4 6; do d=/sys/devices/system/cpu/cpu$c/cpufreq
      echo "cpu$c governor=$(cat $d/scaling_governor) cur_khz=$(cat $d/scaling_cur_freq) min_khz=$(cat $d/scaling_min_freq) max_khz=$(cat $d/scaling_max_freq)"; done
    echo "no_turbo=$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)"; echo "loadavg=$(cat /proc/loadavg)"
    printf "%s\n" "${envs[@]}"; grep -E "max_num_iterations|max_num_threads" "$cfg"; } > "$OUT/$name.sysstate"
  env -u KS_ODOM_INFO -u KS_CLOSURE_INFO -u KS_STRIDE -u KS_PRIOR -u KS_STAGES "${envs[@]}" \
    /usr/bin/time -v -o "$OUT/$name.time.part" taskset -c 4,6 .venv-hessian/bin/kiss_slam_pipeline "${data[@]}" \
    --config "$cfg" > "$OUT/$name.log" 2>&1 < /dev/null
  mv "$OUT/$name.time.part" "$OUT/$name.time"; rm -f "$cfg"
  echo "$name: $(grep Elapsed "$OUT/$name.time" | awk '{print $NF}') wall $(date -Is)"
}
LIST=${1:-scripts/tradeoff_runs.txt}
echo "K START $(date -Is)"
while read -r spec; do [ -z "$spec" ] || [ "${spec:0:1}" = "#" ] && continue; one $spec; done < "$LIST"
echo "K ALLDONE $(date -Is)"
