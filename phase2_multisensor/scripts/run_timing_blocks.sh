#!/usr/bin/env bash
# Experiment T blocks (DECISIONS 2026-11-27): 3 conditions x 6 sequences x 2 platforms x 3 runs, ONE job at a time,
# timing on, via scripts/run_timing.sh. KITTI first, then NCLT; per sequence P2 then P4. Condition order rotates per run
# (r1 I,W,H; r2 W,H,I; r3 H,I,W) so slow drift (thermal, background load) does not line up with one condition.
# Plus the build reference: the pipx 2.1 env, condition I, timing off, once per sequence at P4.
# Resumable: a run whose .time exists is skipped. Stops before the next run if results/timing/STOP exists.
# A run starts only on AC power and with the CPU frequency pinned. usage: ./scripts/run_timing_blocks.sh   (detached, under systemd-inhibit)
cd "$(dirname "$0")/.."
ROOT=$PWD; OUT=$ROOT/results/timing
waitac() {
  local said=0
  until [ "$(cat /sys/class/power_supply/AC/online)" = 1 ]; do
    [ $said = 0 ] && echo "PAUSED_NO_AC $(date -Is) before $1" && said=1
    sleep 30
  done
  [ $said = 1 ] && echo "RESUMED_AC $(date -Is)"
  return 0
}
# Fixed frequency (DECISIONS 2026-12-13): turbo off, CPUs 2,4,6,8 governor performance, min = max = 2.6 GHz (base).
# Set by Yassine with sudo (scripts/pin_freq.sh); a run waits until the pin is in place (it is lost on reboot).
pinned() {
  local c
  [ "$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)" = 1 ] || return 1
  for c in 2 4 6 8; do
    local d=/sys/devices/system/cpu/cpu$c/cpufreq
    [ "$(cat $d/scaling_governor)" = performance ] && [ "$(cat $d/scaling_min_freq)" = 2600000 ] \
      && [ "$(cat $d/scaling_max_freq)" = 2600000 ] || return 1
  done
}
waitpin() {
  local said=0
  until pinned; do
    [ $said = 0 ] && echo "PAUSED_NOT_PINNED $(date -Is) before $1" && said=1
    sleep 30
  done
  [ $said = 1 ] && echo "RESUMED_PINNED $(date -Is)"
  return 0
}
ref() {  # pipx kiss-slam, condition I, pinned to P4, timing off
  local name=Tref_I_P4_$2 dl=$1 seq=$2 cfg data
  [ -e "$OUT/$name.time" ] && return 0
  case $dl in
    kitti) data=(--dataloader kitti --sequence "$seq" "$ROOT/../data/kitti/dataset") ;;
    nclt) data=(--dataloader nclt "$ROOT/data/nclt/$seq") ;;
  esac
  cfg=$(mktemp /tmp/timing_${name}_XXXX.yaml)
  sed -e "s|^out_dir:.*|out_dir: $OUT/${name}_seq$seq|" -e "s|max_num_threads: 0|max_num_threads: 4|" \
    configs/kiss_slam_default.yaml > "$cfg"
  { date -Is; echo "cond=I plat=P4 cpus=2,4,6,8 threads=4 timing=off build=pipx"; echo "loadavg=$(cat /proc/loadavg)"; } \
    > "$OUT/$name.sysstate"
  env -u KS_ODOM_INFO -u KS_CLOSURE_INFO -u KS_TIMING /usr/bin/time -v -o "$OUT/$name.time" taskset -c 2,4,6,8 \
    "$HOME/.local/bin/kiss_slam_pipeline" "${data[@]}" --config "$cfg" > "$OUT/$name.log" 2>&1
  rm -f "$cfg"
  echo "$name: $(grep Elapsed "$OUT/$name.time" | awk '{print $NF}') wall"
}
mkdir -p "$OUT"
echo "T START $(date -Is)"
for spec in kitti:00 kitti:05 kitti:08 nclt:2012-04-29 nclt:2012-08-04 nclt:2012-01-15; do
  dl=${spec%%:*}; seq=${spec#*:}; short=$seq
  for plat in P2 P4; do
    for r in 1 2 3; do
      case $r in 1) order="I W H" ;; 2) order="W H I" ;; 3) order="H I W" ;; esac
      for c in $order; do
        name=T_${c}_${plat}_${short}_r$r
        [ -e "$OUT/$name.time" ] && continue
        [ -e "$OUT/STOP" ] && { echo "STOPPED $(date -Is) before $name"; exit 0; }
        waitac "$name"; waitpin "$name"
        echo "$(date -Is) $(scripts/run_timing.sh "$name" "$c" "$plat" "$dl" "$seq" on 2>&1 | tail -1)"
      done
    done
  done
  [ -e "$OUT/STOP" ] && { echo "STOPPED $(date -Is) before Tref $seq"; exit 0; }
  waitac "Tref_$seq"; waitpin "Tref_$seq"
  echo "$(date -Is) $(ref "$dl" "$seq")"
done
echo "T ALLDONE $(date -Is)"
