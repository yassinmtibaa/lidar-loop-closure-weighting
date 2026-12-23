#!/usr/bin/env bash
# Experiment C (DECISIONS 2026-12-23): one KISS-SLAM run per T sequence in .venv-counters, condition I,
# max_num_threads 4, 3 jobs in parallel, unpinned (counts, not timing). Writes results/counters/C_<seq>.{jsonl,time}.
# usage: ./scripts/run_counters.sh            (resumable: sequences with a .time file are skipped)
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD; OUT=$ROOT/results/counters; mkdir -p "$OUT"
one() {
  seq=$1; [ -s "$OUT/C_$seq.time" ] && { echo "skip $seq"; return 0; }
  case $seq in 20*) data=(--dataloader nclt "$ROOT/data/nclt/$seq") ;; *) data=(--dataloader kitti --sequence "$seq" "$ROOT/../data/kitti/dataset") ;; esac
  cfg=$(mktemp /tmp/counters_${seq}_XXXX.yaml)
  sed -e "s|^out_dir:.*|out_dir: $OUT/C_${seq}_seq|" -e "s|max_num_threads: 0|max_num_threads: 4|" configs/kiss_slam_default.yaml > "$cfg"
  KISS_ICP_HESSIAN=0 KS_COUNTERS="$OUT/C_$seq.jsonl.part" /usr/bin/time -v -o "$OUT/C_$seq.time.part" \
    .venv-counters/bin/kiss_slam_pipeline "${data[@]}" --config "$cfg" > "$OUT/C_$seq.log" 2>&1
  mv "$OUT/C_$seq.jsonl.part" "$OUT/C_$seq.jsonl"; mv "$OUT/C_$seq.time.part" "$OUT/C_$seq.time"; rm -f "$cfg"
  echo "done $seq $(date -Is)"
}
export -f one; export ROOT OUT
printf "%s\n" 2012-01-15 2012-08-04 2012-04-29 00 08 05 | xargs -P 3 -I{} bash -c 'one {}'
echo "C ALLDONE $(date -Is)"
