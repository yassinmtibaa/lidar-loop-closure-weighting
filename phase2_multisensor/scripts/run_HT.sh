#!/usr/bin/env bash
# Experiment H main runs, then the T blocks (T is one job at a time, so it starts only after H has finished).
# usage: setsid nohup systemd-inhibit --what=sleep:idle --why="exp H+T" ./scripts/run_HT.sh > results/HT_driver.out 2>&1 &
cd "$(dirname "$0")/.."
scripts/run_hessian_main.sh > results/hessian_main.out 2>&1
scripts/run_timing_blocks.sh > results/timing/T_blocks.out 2>&1
