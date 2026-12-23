#!/usr/bin/env python3
"""Post-hoc paper figure (2026-12-23, not registered): per-scan latency over the run and where the time goes.
(a) rolling median of per-scan latency (window 50 scans) over scan index, condition I, run 1, for KITTI 08 and
    NCLT 2012-04-29 at P2 and P4, with the 100 ms (KITTI) and 200 ms (NCLT) periods;
(b) share of total processing time in KISS-ICP registration, the rest of process_scan, and local-map bursts
    (closure detection, node generation, optimization), condition I, P2, run 1, all six sequences.
Usage: python3 scripts/plot_timing_posthoc.py [outdir]   (default ../paper/figures)"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
TD = os.path.join(HERE, "..", "results", "timing")
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "..", "paper", "figures")


def load(run):
    tot, reg, rest, burst = [], [], [], []
    with open(os.path.join(TD, run + ".jsonl")) as f:
        for line in f:
            e = json.loads(line)
            if e["ev"] == "scan":
                tot.append(e["total"] / 1e6); reg.append(e["register_frame"] / 1e6)
                rest.append(e["rest"] / 1e6); burst.append(e["burst"] / 1e6)
    return [np.array(x) for x in (tot, reg, rest, burst)]


def rolling_median(x, w=50):
    from numpy.lib.stride_tricks import sliding_window_view
    return np.median(sliding_window_view(x, w), axis=1)


plt.rcParams.update({"font.size": 8, "pdf.fonttype": 42})
fig, (a, b) = plt.subplots(1, 2, figsize=(7.0, 2.7), gridspec_kw={"width_ratios": [1.6, 1]})
for seq, label, c in [("08", "KITTI 08", "#2ca02c"), ("2012-04-29", "NCLT 2012-04-29", "#ff7f0e")]:
    for plat, ls in [("P2", "-"), ("P4", "--")]:
        tot = load(f"T_I_{plat}_{seq}_r1")[0]
        rm = rolling_median(tot)
        a.plot(np.arange(len(rm)) / len(rm), rm, color=c, ls=ls, lw=1.0,
               label=f"{label}, {'2' if plat == 'P2' else '4'} cores")
a.axhline(100, color="#2ca02c", lw=0.8, ls=":")
a.text(0.01, 82, "100 ms (KITTI period)", fontsize=7, color="#2ca02c", backgroundcolor="white")
a.axhline(200, color="#ff7f0e", lw=0.8, ls=":")
a.text(0.01, 212, "200 ms (NCLT period)", fontsize=7, color="#ff7f0e", backgroundcolor="white")
a.set_yscale("log"); a.set_ylim(10, 1000)
a.set_xlabel("position in the run (fraction of scans)")
a.set_ylabel("per-scan latency (ms),\nrolling median of 50 scans")
a.legend(fontsize=6.5, frameon=False, loc="upper right", ncol=2)
a.grid(alpha=0.3, which="both", lw=0.4)
a.set_title("(a) latency over the run", fontsize=8)

seqs = [("00", "K 00"), ("05", "K 05"), ("08", "K 08"), ("2012-01-15", "N 01-15"), ("2012-04-29", "N 04-29"),
        ("2012-08-04", "N 08-04")]
shares = []
for seq, _ in seqs:
    tot, reg, rest, burst = load(f"T_I_P2_{seq}_r1")
    s = tot.sum(); shares.append([reg.sum() / s, rest.sum() / s, burst.sum() / s])
shares = 100 * np.array(shares)
x = np.arange(len(seqs)); bottom = np.zeros(len(seqs))
for i, (lab, col) in enumerate([("registration (KISS-ICP)", "#4c72b0"), ("rest of scan", "#dd8452"),
                                ("local-map burst", "#c44e52")]):
    b.bar(x, shares[:, i], bottom=bottom, color=col, label=lab, width=0.7)
    bottom += shares[:, i]
b.set_xticks(x); b.set_xticklabels([l for _, l in seqs], rotation=45, ha="right")
b.set_ylabel("share of processing time (%)"); b.set_ylim(0, 100)
b.legend(fontsize=6.5, frameon=True, framealpha=0.95, loc="lower left")
b.set_title("(b) where the time goes (2 cores)", fontsize=8)
fig.tight_layout()
os.makedirs(OUT, exist_ok=True)
for ext in ("pdf", "png"):
    fig.savefig(os.path.join(OUT, f"timing_posthoc.{ext}"), dpi=300)
print("wrote", os.path.join(OUT, "timing_posthoc.{pdf,png}"))
print("time shares (register, rest, burst) %, I, P2, r1:")
for (seq, l), sh in zip(seqs, shares):
    print(f"  {l:8s} {sh[0]:5.1f} {sh[1]:5.1f} {sh[2]:5.1f}")
