#!/usr/bin/env python3
"""usage: timing_judge.py <T_summary.csv>   (experiment T, DECISIONS 2026-11-27)
Per sequence and platform: 3-run range and mean of each statistic for I, W, H, and the registered rule:
a difference counts only if the 3-run ranges do not overlap AND the means differ by more than 5%.
Prints the per-cell table, then T-a .. T-g on the sequences present."""
import csv
import sys
from collections import defaultdict

import numpy as np

rows = list(csv.DictReader(open(sys.argv[1])))
cell = defaultdict(list)  # (cond, plat, seq) -> rows
for r in rows:
    _, c, p, rest = r["run"].split("_", 3)
    cell[(c, p, rest.rsplit("_r", 1)[0])].append(r)
seqs = sorted({k[2] for k in cell}, key=lambda s: (len(s) > 2, s))
kitti = [s for s in seqs if len(s) == 2]
nclt = [s for s in seqs if len(s) > 2]


def vals(c, p, s, k):
    return np.array([float(r[k]) for r in cell[(c, p, s)]])


def differs(a, b):
    """+1 a above b, -1 below, 0 within noise (registered rule)."""
    if len(a) < 3 or len(b) < 3:
        return None
    if a.min() > b.max() and a.mean() > 1.05 * b.mean():
        return 1
    if a.max() < b.min() and a.mean() < 0.95 * b.mean():
        return -1
    return 0


stats = ["median_ms", "p99_ms", "max_ms", "over100_pct", "opt_median_ms", "peak_rss_mb", "wall_s", "hessian_median_ms"]
print("seq,plat,cond,n," + ",".join(f"{k}_min,{k}_max" for k in stats))
for s in seqs:
    for p in ("P2", "P4"):
        for c in "IWH":
            if (c, p, s) not in cell:
                continue
            print(f"{s},{p},{c},{len(cell[(c, p, s)])}," + ",".join(
                f"{vals(c, p, s, k).min():.4g},{vals(c, p, s, k).max():.4g}" for k in stats))
print()


def verdict(name, ok, detail):
    print(f"{name}: {'MET' if ok else 'NOT MET'}  {detail}")


d = [(s, p, k, differs(vals("W", p, s, k), vals("I", p, s, k))) for s in seqs for p in ("P2", "P4")
     for k in ("median_ms", "p99_ms")]
verdict("T-a (W vs I median, p99 within noise everywhere)", all(x[3] == 0 for x in d),
        "; ".join(f"{s} {p} {k}={v:+d}" for s, p, k, v in d if v))
d = []
for s in seqs:
    for p in ("P2", "P4"):
        if vals("I", p, s, "closures").min() >= 3:
            w, i = vals("W", p, s, "opt_median_ms").mean(), vals("I", p, s, "opt_median_ms").mean()
            d.append((s, p, 100 * (w / i - 1)))
verdict("T-b (W vs I opt median per closure < 20% apart)", all(abs(x[2]) < 20 for x in d),
        "; ".join(f"{s} {p} {x:+.1f}%" for s, p, x in d))
d = []
for s in seqs:
    h, i = vals("H", "P2", s, "median_ms"), vals("I", "P2", s, "median_ms")
    d.append((s, differs(h, i), 100 * (h.mean() / i.mean() - 1)))
verdict("T-c (H vs I P2 median higher beyond noise, by < 20%)", all(v == 1 and x < 20 for _, v, x in d),
        "; ".join(f"{s} rule={v:+d} {x:+.1f}%" for s, v, x in d))
d = [(s, vals("I", "P2", s, "p99_ms").max()) for s in kitti]
verdict("T-d (P2 I p99 < 100 ms on every KITTI seq, all runs)", all(x < 100 for _, x in d),
        "; ".join(f"{s} worst p99 {x:.1f} ms" for s, x in d))
d = [(s, vals("I", "P2", s, "max_ms").max()) for s in kitti]
verdict("T-e (P2 I max > 100 ms on >= 1 KITTI seq)", any(x > 100 for _, x in d),
        "; ".join(f"{s} max {x:.0f} ms" for s, x in d))
d = [(s, p, 100 * (vals("W", p, s, "peak_rss_mb").mean() / vals("I", p, s, "peak_rss_mb").mean() - 1))
     for s in seqs for p in ("P2", "P4")]
verdict("T-f (W vs I peak RSS within 5%)", all(abs(x) <= 5 for *_, x in d),
        "; ".join(f"{s} {p} {x:+.1f}%" for s, p, x in d))
d = [(c, p, max(vals(c, p, s, "median_ms").mean() for s in nclt), min(vals(c, p, s, "median_ms").mean() for s in kitti))
     for c in "IWH" for p in ("P2", "P4")] if nclt and kitti else []
verdict(f"T-g (NCLT median < KITTI median; NCLT sessions present: {','.join(nclt) or 'none'})",
        bool(d) and all(n < k for _, _, n, k in d),
        "; ".join(f"{c} {p} slowest NCLT {n:.1f} vs fastest KITTI {k:.1f} ms" for c, p, n, k in d))
