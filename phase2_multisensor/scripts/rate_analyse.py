#!/usr/bin/env python3
# run with .venv-counters/bin/python
"""Experiment R (DECISIONS 2026-12-27): R-ICP table and verdicts R1-R3 as registered.
Reads results/rate/R_<seq>_s<stride>.jsonl (scripts/run_rate.sh) and results/rate/R_gt.txt (scripts/rate_gt.py).
Writes results/rate/R_verdicts.txt."""
import json, os, re
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); RD = os.path.join(HERE, "..", "results", "rate")
out = []
P = lambda t: (out.append(t), print(t))
def load(seq, s):
    r = [json.loads(l) for l in open(os.path.join(RD, f"R_{seq}_s{s}.jsonl"))]
    return {k: np.array([x[k] for x in r], float) for k in r[0]}
M = {}
P("R-ICP, odometry only, medians: scans sigma(m) iterations dev_r(rad) dev_t(m) step_r(rad) step_t(m) pts/query map_pts n_source")
for seq in ("00", "05", "08", "2012-04-29"):
    for s in (1, 2):
        c = load(seq, s)
        pq = c["neighbor_points"] / np.maximum(c["iterations"] * c["n_source"], 1)
        M[(seq, s)] = {k: float(np.median(c[k])) for k in ("sigma", "iterations")}
        P(f"{seq} stride {s}: {len(c['sigma'])} {np.median(c['sigma']):.2f} {np.median(c['iterations']):.0f} "
          f"{np.median(c['dev_r']):.4f} {np.median(c['dev_t']):.3f} {np.median(c['step_r']):.4f} {np.median(c['step_t']):.3f} "
          f"{np.median(pq):.0f} {np.median(c['map_points']):.3g} {np.median(c['n_source']):.0f}")
r1 = all(M[(k, 2)]["sigma"] < 2.2 and M[(k, 2)]["iterations"] < 25 for k in ("00", "05", "08"))
r2 = all(M[("2012-04-29", 2)][m] > M[("2012-04-29", 1)][m] for m in ("sigma", "iterations"))
gt = {}
for line in open(os.path.join(RD, "R_gt.txt")):
    m = re.match(r"(KITTI|NCLT) (\S+) 0\.1: (\S+)", line)
    if m:
        gt[(m.group(1), m.group(2))] = float(m.group(3))
kit = [v for (d, _), v in gt.items() if d == "KITTI"]; ncl = [v for (d, _), v in gt.items() if d == "NCLT"]
ratio = min(ncl) / max(kit)
r3 = ratio >= 3
P(f"R1 {'MET' if r1 else 'NOT MET'}: KITTI 5 Hz sigma " + " / ".join(f"{M[(k, 2)]['sigma']:.2f}" for k in ("00", "05", "08"))
  + " m, iterations " + " / ".join(f"{M[(k, 2)]['iterations']:.0f}" for k in ("00", "05", "08")))
P(f"R2 {'MET' if r2 else 'NOT MET'}: NCLT 2012-04-29 sigma {M[('2012-04-29', 1)]['sigma']:.2f} -> {M[('2012-04-29', 2)]['sigma']:.2f} m, "
  f"iterations {M[('2012-04-29', 1)]['iterations']:.0f} -> {M[('2012-04-29', 2)]['iterations']:.0f} (5 -> 2.5 Hz)")
P(f"R3 {'MET' if r3 else 'NOT MET'}: smallest NCLT/KITTI ratio of GT CV rotation error at 0.1 s = {ratio:.2f} (>= 3)")
kitti_sigma_max = max(M[(k, 2)]["sigma"] for k in ("00", "05", "08"))
acc = ("mainly the platform's motion; the 5 Hz rate adds to it" if r1 and r3 else
       "the rate alone can explain it" if kitti_sigma_max >= 3 else "both, not separated")
P("Acceptance: " + acc)
open(os.path.join(RD, "R_verdicts.txt"), "w").write("\n".join(out) + "\n")
