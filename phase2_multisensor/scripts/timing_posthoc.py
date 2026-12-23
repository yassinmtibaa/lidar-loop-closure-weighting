#!/usr/bin/env python3
"""Post-hoc real-time analysis of the experiment T traces (results/timing/T_*.jsonl).

Written 2026-12-23, AFTER the T verdicts (2026-12-18). Nothing here was registered; it is descriptive
and is labelled post hoc in DECISIONS.md and in the paper. No new runs: it only re-reads the per-scan traces.

Per run it computes:
  - per-scan latency: mean, median, p99, max, coefficient of variation, p99/median
  - deadline misses (> PERIOD_MS): share, split into local-map boundary scans (burst > 0) and ordinary scans,
    number of miss episodes and the longest run of consecutive misses
  - where the time goes: share of total processing time in register_frame (KISS-ICP), the rest of
    process_scan, and the local-map burst (closure detection + node generation + optimization)
  - utilization = mean latency / PERIOD_MS (> 1 means the pipeline cannot keep up on average)
  - two simple scan-arrival models replayed on the measured latencies (scans arrive every PERIOD_MS,
    one worker): FIFO queue -> response time (waiting + processing) p99 / max and final backlog;
    latest-only (a scan arriving while the worker is busy replaces any waiting scan) -> share of scans dropped.
    These are replays of measured execution times under an idealized arrival model, not measurements.
Outputs results/timing/T_posthoc.csv (per run) and T_posthoc_summary.csv (per sequence x platform x condition,
min-max over the 3 runs), and prints the summary.
"""
import csv, json, os, glob, sys
from collections import defaultdict
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TD = os.path.join(HERE, "..", "results", "timing")
# Scan period of the stream KISS-SLAM reads (corrected 2026-12-23, DECISIONS "NCLT scan period"):
# KITTI 10 Hz (times.txt median 103.6-104.2 ms; 100 ms nominal, as before); NCLT velodyne_sync 5 Hz
# (one file per Ladybug3 image, file timestamps 200.0 ms apart), so 200 ms. Before this, 100 ms was used for both.
def period_ms(seq):
    return 200.0 if seq.startswith("20") else 100.0


PERIOD_MS = 100.0  # set per sequence in main()


def load(path):
    tot, reg, rest, burst = [], [], [], []
    with open(path) as f:
        for line in f:
            e = json.loads(line)
            if e["ev"] != "scan":
                continue
            tot.append(e["total"] / 1e6); reg.append(e["register_frame"] / 1e6)
            rest.append(e["rest"] / 1e6); burst.append(e["burst"] / 1e6)
    return [np.array(x) for x in (tot, reg, rest, burst)]


def runs_of_true(mask):
    """lengths of consecutive True runs"""
    out, n = [], 0
    for m in mask:
        if m:
            n += 1
        elif n:
            out.append(n); n = 0
    if n:
        out.append(n)
    return out


def fifo(lat):
    """scans arrive at k*PERIOD; one worker, FIFO. response = finish - arrival."""
    t_free, resp = 0.0, np.empty(len(lat))
    for k, c in enumerate(lat):
        a = k * PERIOD_MS
        start = max(a, t_free)
        t_free = start + c
        resp[k] = t_free - a
    backlog_end = (t_free - (len(lat) - 1) * PERIOD_MS) / PERIOD_MS  # scans' worth of work still queued
    return resp, max(backlog_end, 0.0)


def latest_only(lat):
    """scan k arrives at k*PERIOD; if the worker is busy, it waits in a 1-slot buffer that a newer scan
    overwrites. Returns share of scans never processed."""
    t_free, waiting, processed = 0.0, None, 0
    n = len(lat)
    for k in range(n):
        a = k * PERIOD_MS
        # let the worker drain the waiting scan if it frees up before this arrival
        while waiting is not None and t_free <= a:
            t_free = max(t_free, waiting * PERIOD_MS) + lat[waiting]; processed += 1; waiting = None
        if t_free <= a:
            t_free = a + lat[k]; processed += 1
        else:
            waiting = k  # overwrites (drops) any older waiting scan
    if waiting is not None:
        processed += 1
    return 1.0 - processed / n


def analyse(path):
    tot, reg, rest, burst = load(path)
    miss = tot > PERIOD_MS
    boundary = burst > 0
    ep = runs_of_true(miss)
    resp, backlog = fifo(tot)
    s = tot.sum()
    return {
        "scans": len(tot),
        "mean_ms": tot.mean(), "median_ms": np.median(tot), "p99_ms": np.percentile(tot, 99), "max_ms": tot.max(),
        "cv": tot.std() / tot.mean(), "p99_over_median": np.percentile(tot, 99) / np.median(tot),
        "miss_pct": 100 * miss.mean(),
        "miss_boundary_pct_of_misses": 100 * (miss & boundary).sum() / max(miss.sum(), 1),
        "boundary_miss_pct": 100 * (miss & boundary).sum() / max(boundary.sum(), 1),
        "ordinary_miss_pct": 100 * (miss & ~boundary).sum() / max((~boundary).sum(), 1),
        "miss_episodes": len(ep), "max_consecutive_misses": max(ep) if ep else 0,
        "share_register_pct": 100 * reg.sum() / s, "share_rest_pct": 100 * rest.sum() / s,
        "share_burst_pct": 100 * burst.sum() / s,
        "register_median_ms": np.median(reg), "max_ordinary_ms": tot[~boundary].max(),
        "utilization": tot.mean() / PERIOD_MS,
        "fifo_resp_p99_ms": np.percentile(resp, 99), "fifo_resp_max_ms": resp.max(), "fifo_backlog_end_scans": backlog,
        "latest_only_drop_pct": 100 * latest_only(tot),
    }


def main():
    rows = []
    for p in sorted(glob.glob(os.path.join(TD, "T_[IWH]_P[24]_*_r[123].jsonl"))):
        name = os.path.basename(p)[:-6]
        _, cond, plat, rest = name.split("_", 3)
        seq, r = rest.rsplit("_", 1)
        global PERIOD_MS
        PERIOD_MS = period_ms(seq)
        d = analyse(p); d.update(run=name, cond=cond, plat=plat, seq=seq, rep=r, period_ms=PERIOD_MS)
        rows.append(d)
    keys = ["run", "seq", "plat", "cond", "rep", "period_ms"] + [k for k in rows[0] if k not in ("run", "seq", "plat", "cond", "rep", "period_ms")]
    with open(os.path.join(TD, "T_posthoc.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, keys); w.writeheader()
        for d in rows:
            w.writerow({k: (f"{v:.4g}" if isinstance(v, float) else v) for k, v in d.items()})
    g = defaultdict(list)
    for d in rows:
        g[(d["seq"], d["plat"], d["cond"])].append(d)
    metrics = [k for k in keys[6:]]
    with open(os.path.join(TD, "T_posthoc_summary.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["seq", "plat", "cond", "n"] + [f"{m}_{x}" for m in metrics for x in ("min", "max")])
        for k in sorted(g):
            v = g[k]
            w.writerow(list(k) + [len(v)] + [f"{f(float(d[m]) for d in v):.4g}" for m in metrics for f in (min, max)])
    # printed summary, condition I
    order = ["00", "05", "08", "2012-01-15", "2012-04-29", "2012-08-04"]
    show = ["mean_ms", "cv", "p99_over_median", "miss_pct", "miss_boundary_pct_of_misses", "ordinary_miss_pct",
            "max_consecutive_misses", "share_register_pct", "share_burst_pct", "utilization",
            "fifo_resp_max_ms", "fifo_backlog_end_scans", "latest_only_drop_pct", "max_ordinary_ms"]
    for cond in ("I", "W", "H"):
        print(f"== condition {cond}: min-max over 3 runs")
        for seq in order:
            for plat in ("P2", "P4"):
                v = g[(seq, plat, cond)]
                cells = [f"{m}={min(d[m] for d in v):.3g}-{max(d[m] for d in v):.3g}" for m in show]
                print(seq, plat, " ".join(cells))
    # 2 -> 4 core speedup, condition I, means over runs
    print("== speedup P2->P4 (condition I, ratio of 3-run means)")
    for seq in order:
        a, b = g[(seq, "P2", "I")], g[(seq, "P4", "I")]
        f = lambda v, m: np.mean([d[m] for d in v])
        print(seq, " ".join(f"{m}={f(a,m)/f(b,m):.2f}" for m in ("median_ms", "p99_ms", "max_ms", "register_median_ms")))


if __name__ == "__main__":
    main()
