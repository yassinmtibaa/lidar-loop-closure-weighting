#!/usr/bin/env python3
"""usage: timing_summary.py <results/timing/NAME> ...   (experiment T, DECISIONS 2026-11-27)
Per run: wall time and peak RSS (/usr/bin/time -v) and, if NAME.jsonl exists, the per-scan statistics:
median, p99, max of total latency (ms), share of scans over 100 ms, scans with a local-map burst,
median/max optimization time per closure (ms), fine_grained_optimization (s), median Hessian time (ms)."""
import json
import os
import sys

import numpy as np


def wall_rss(name):
    wall = rss = None
    for line in open(name + ".time"):
        if "Elapsed (wall clock)" in line:
            parts = [float(x) for x in line.rsplit(" ", 1)[1].split(":")]
            wall = sum(p * 60 ** i for i, p in enumerate(reversed(parts)))
        if "Maximum resident set size" in line:
            rss = int(line.rsplit(" ", 1)[1])
    return wall, rss


def summary(name):
    wall, rss = wall_rss(name)
    row = {"run": os.path.basename(name), "wall_s": wall, "peak_rss_mb": rss / 1024}
    if os.path.exists(name + ".jsonl"):
        ev = [json.loads(line) for line in open(name + ".jsonl")]
        scans = [e for e in ev if e["ev"] == "scan"]
        tot = np.array([e["total"] for e in scans]) / 1e6
        opt = np.array([e["optimize"] for e in ev if e["ev"] == "node" and e["optimize"] is not None]) / 1e6
        fine = [e["ns"] for e in ev if e["ev"] == "fine_grained_optimization"]
        row.update(
            scans=len(tot), median_ms=np.median(tot), p99_ms=np.percentile(tot, 99), max_ms=tot.max(),
            over100_pct=100 * (tot > 100).mean(), bursts=sum(e["burst"] > 0 for e in scans),
            closures=len(opt), opt_median_ms=np.median(opt) if len(opt) else float("nan"),
            opt_max_ms=opt.max() if len(opt) else float("nan"), fine_s=fine[0] / 1e9 if fine else float("nan"),
            hessian_median_ms=np.median([e["hessian"] for e in scans]) / 1e6,
        )
    return row


if __name__ == "__main__":
    rows = [summary(n) for n in sys.argv[1:]]
    keys = list(dict.fromkeys(k for r in rows for k in r))
    print(",".join(keys))
    for r in rows:
        print(",".join(f"{r[k]:.4g}" if isinstance(r.get(k), float) else str(r.get(k, "")) for k in keys))
