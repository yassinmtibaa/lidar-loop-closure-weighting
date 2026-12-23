#!/usr/bin/env python3
"""Post-hoc temporal structure of deadline misses in the experiment T traces.

Written 2026-12-23 after the T verdicts and after an outside review asked for temporal dependence of misses.
Not registered; descriptive only. No new runs: re-reads results/timing/T_[IWH]_P[24]_*_r[123].jsonl.

Per run (miss = per-scan processing time > period_ms(seq)):
  - p95 of processing time
  - P(miss), P(miss | previous scan missed), P(miss | previous scan met)  -> temporal dependence
  - weakly-hard view: the largest number of misses observed in any window of K consecutive scans,
    for K = 10 and K = 100 (an observed (m, K) value, not a guarantee)
Writes results/timing/T_weaklyhard.csv and T_weaklyhard_summary.csv (min-max over the 3 runs).
"""
import csv, glob, json, os, re
from collections import defaultdict
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TD = os.path.join(HERE, "..", "results", "timing")
# Scan period of the stream KISS-SLAM reads (corrected 2026-12-23, DECISIONS "NCLT scan period"):
# KITTI 10 Hz (times.txt median 103.6-104.2 ms; 100 ms nominal, as before); NCLT velodyne_sync 5 Hz
# (one file per Ladybug3 image, file timestamps 200.0 ms apart), so 200 ms. Before this, 100 ms was used for both.
def period_ms(seq):
    return 200.0 if seq.startswith("20") else 100.0


PERIOD_MS = None  # unused; period_ms(seq) per run
KS = (10, 100)


def load(path):
    return np.array([json.loads(l)["total"] / 1e6 for l in open(path) if '"scan"' in l])


def max_in_window(miss, k):
    if len(miss) < k:
        return int(miss.sum())
    c = np.convolve(miss.astype(int), np.ones(k, int), "valid")
    return int(c.max())


rows = []
for p in sorted(glob.glob(os.path.join(TD, "T_[IWH]_P[24]_*_r[123].jsonl"))):
    m = re.match(r"T_([IWH])_P([24])_(.+)_r(\d)\.jsonl", os.path.basename(p))
    cond, P, seq, r = m.groups()
    lat = load(p)
    miss = lat > period_ms(seq)
    prev, cur = miss[:-1], miss[1:]
    pm_m = cur[prev].mean() if prev.any() else float("nan")
    pm_h = cur[~prev].mean() if (~prev).any() else float("nan")
    row = dict(cond=cond, cores=P, seq=seq, run=r, n=len(lat), p95=np.percentile(lat, 95),
               p_miss=miss.mean(), p_miss_after_miss=pm_m, p_miss_after_hit=pm_h)
    for k in KS:
        row[f"max_miss_in_{k}"] = max_in_window(miss, k)
    rows.append(row)

with open(os.path.join(TD, "T_weaklyhard.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

g = defaultdict(list)
for r in rows:
    g[(r["seq"], r["cores"], r["cond"])].append(r)
keys = ["p95", "p_miss", "p_miss_after_miss", "p_miss_after_hit"] + [f"max_miss_in_{k}" for k in KS]
summ = []
for (seq, P, cond), rs in sorted(g.items()):
    d = dict(seq=seq, cores=P, cond=cond)
    for k in keys:
        v = np.array([x[k] for x in rs], float)
        d[k + "_min"], d[k + "_max"] = np.nanmin(v), np.nanmax(v)
    summ.append(d)
with open(os.path.join(TD, "T_weaklyhard_summary.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(summ[0])); w.writeheader(); w.writerows(summ)
for d in summ:
    print(f"{d['seq']:>11} P{d['cores']} {d['cond']}  p95 {d['p95_min']:6.1f}-{d['p95_max']:6.1f}  "
          f"P(m) {d['p_miss_min']:.3f}-{d['p_miss_max']:.3f}  P(m|m) {d['p_miss_after_miss_min']:.2f}-{d['p_miss_after_miss_max']:.2f}  "
          f"P(m|h) {d['p_miss_after_hit_min']:.3f}-{d['p_miss_after_hit_max']:.3f}  "
          f"m/10 {d['max_miss_in_10_min']:.0f}-{d['max_miss_in_10_max']:.0f}  m/100 {d['max_miss_in_100_min']:.0f}-{d['max_miss_in_100_max']:.0f}")
