#!/usr/bin/env python3
"""Paper figure for experiment T: per-scan latency ECDF, condition I, run 1, P2 and P4.
Also prints descriptive closure-detection times (closer.compute) per sequence (condition I, P2, all runs).
Usage: python3 scripts/plot_timing_figure.py [outdir]   (default ../paper/figures)"""
import json, sys, os, glob
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
TD = os.path.join(HERE, "..", "results", "timing")
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "..", "paper", "figures")
SEQS = [("00", "KITTI 00"), ("05", "KITTI 05"), ("08", "KITTI 08"),
        ("2012-01-15", "NCLT 2012-01-15"), ("2012-04-29", "NCLT 2012-04-29"), ("2012-08-04", "NCLT 2012-08-04")]
STY = {"00": ("#1f77b4", "-"), "05": ("#ff7f0e", "-"), "08": ("#2ca02c", "-"),
       "2012-01-15": ("#1f77b4", "--"), "2012-04-29": ("#ff7f0e", "--"), "2012-08-04": ("#2ca02c", "--")}

def load(run):
    scans, closer = [], []
    with open(os.path.join(TD, run + ".jsonl")) as f:
        for line in f:
            e = json.loads(line)
            if e["ev"] == "scan":
                scans.append(e["total"] / 1e6)
            elif e["ev"] == "node" and e.get("closer") is not None:
                closer.append(e["closer"] / 1e6)
    return np.array(scans), np.array(closer)

plt.rcParams.update({"font.size": 8, "pdf.fonttype": 42})
fig, axes = plt.subplots(1, 2, figsize=(7.0, 2.6), sharey=True)
for ax, plat in zip(axes, ["P2", "P4"]):
    for seq, label in SEQS:
        lat, _ = load(f"T_I_{plat}_{seq}_r1")
        x = np.sort(lat); y = np.arange(1, len(x) + 1) / len(x)
        c, ls = STY[seq]
        ax.plot(x, y, color=c, ls=ls, lw=1.2, label=label)
    ax.axvline(100, color="k", lw=0.8, ls="-.")
    ax.text(104, 0.04, "100 ms\nKITTI period", fontsize=7)
    ax.axvline(200, color="k", lw=0.8, ls=":")
    ax.text(208, 0.20, "200 ms\nNCLT period", fontsize=7)
    ax.set_xscale("log"); ax.set_xlim(5, 10000)
    ax.set_xlabel("per-scan latency (ms), log scale")
    ax.set_title({"P2": "two cores (P2)", "P4": "four cores (P4)"}[plat])
    ax.grid(alpha=0.3, which="both", lw=0.4)
axes[0].set_ylabel("fraction of scans")
axes[0].legend(loc="upper left", fontsize=6.5, frameon=False)
fig.tight_layout()
os.makedirs(OUT, exist_ok=True)
for ext in ("pdf", "png"):
    fig.savefig(os.path.join(OUT, f"timing_ecdf.{ext}"), dpi=300)
print("wrote", os.path.join(OUT, "timing_ecdf.{pdf,png}"))

print("closer.compute per local-map node, condition I, P2, runs r1-r3 pooled (ms): median / max / nodes")
for seq, label in SEQS:
    allc = np.concatenate([load(f"T_I_P2_{seq}_r{r}")[1] for r in (1, 2, 3)])
    print(f"  {label:16s} {np.median(allc):7.1f} / {allc.max():7.1f} / {len(allc)//3}")
