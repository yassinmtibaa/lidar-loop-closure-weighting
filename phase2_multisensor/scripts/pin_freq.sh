#!/usr/bin/env bash
# Experiment T fixed frequency (DECISIONS 2026-12-13). Run with sudo:  sudo ./scripts/pin_freq.sh        (pin)
#                                                                      sudo ./scripts/pin_freq.sh undo   (restore)
# Pin: turbo off; CPUs 2,4,6,8 (the P2/P4 cores) governor performance, min = max = 2.6 GHz (base frequency).
# Lost on reboot. Undo restores turbo on, powersave, cpuinfo min-max (the state logged on 2026-11-30).
set -e
if [ "${1:-}" = undo ]; then
  for c in 2 4 6 8; do d=/sys/devices/system/cpu/cpu$c/cpufreq
    cat $d/cpuinfo_min_freq > $d/scaling_min_freq; cat $d/cpuinfo_max_freq > $d/scaling_max_freq; echo powersave > $d/scaling_governor; done
  echo 0 > /sys/devices/system/cpu/intel_pstate/no_turbo
else
  echo 1 > /sys/devices/system/cpu/intel_pstate/no_turbo
  for c in 2 4 6 8; do d=/sys/devices/system/cpu/cpu$c/cpufreq
    echo performance > $d/scaling_governor; echo 2600000 > $d/scaling_max_freq; echo 2600000 > $d/scaling_min_freq; done
fi
for c in 2 4 6 8; do d=/sys/devices/system/cpu/cpu$c/cpufreq
  echo "cpu$c $(cat $d/scaling_governor) $(cat $d/scaling_min_freq)-$(cat $d/scaling_max_freq) kHz"; done
echo "no_turbo=$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)"
