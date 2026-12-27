#!/usr/bin/env python3
# run with .venv-counters/bin/python
"""Experiment C, POST HOC (written after the C verdicts, NOT registered; DECISIONS 2026-12-27).
1) Prediction quality of KISS-ICP's constant-velocity guess (model deviation) and the adaptive threshold per sequence.
2) A cost model with a hash-lookup term, fitted on KITTI (I, P4, r1) and applied to NCLT:
   reg = a * neighbor_points + b * (27 * iterations * n_source) + c * n_down + d.
Writes results/counters/C_posthoc.txt."""
import json, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); R = os.path.join(HERE, "..", "results")
K = ["00", "05", "08"]; N = ["2012-01-15", "2012-04-29", "2012-08-04"]
def C(s):
    r = [json.loads(l) for l in open(os.path.join(R, "counters", f"C_{s}.jsonl"))]
    return {k: np.array([x[k] for x in r], float) for k in r[0]}
def T(s, p="P4", r=1):
    return np.array([json.loads(l)["register_frame"] for l in open(os.path.join(R, "timing", f"T_I_{p}_{s}_r{r}.jsonl")) if '"scan"' in l]) / 1e6
D = {s: C(s) for s in K + N}; out = []
P = lambda t: (out.append(t), print(t))
P("seq: median model deviation t (m), r (rad); 2*max_range*sin(r/2) (m); sigma (m); step t (m), r (rad); iterations; map points")
for s in K + N:
    c = D[s]
    P(f"{s}: {np.median(c['dev_t']):.3f} {np.median(c['dev_r']):.4f} {np.median(200 * np.sin(c['dev_r'] / 2)):.2f} "
      f"{np.median(c['sigma']):.2f} {np.median(c['step_t']):.3f} {np.median(c['step_r']):.4f} {np.median(c['iterations']):.0f} {np.median(c['map_points']):.3g}")
X = lambda c: np.c_[c["neighbor_points"], 27 * c["iterations"] * c["n_source"], c["n_down"], np.ones(len(c["n_down"]))]
co, *_ = np.linalg.lstsq(np.vstack([X(D[s]) for s in K]), np.concatenate([T(s) for s in K]), rcond=None)
P(f"fit on KITTI (P4 r1): reg_ms = {co[0]:.3e} W + {co[1]:.3e} lookups + {co[2]:.3e} n_down + {co[3]:.3f}")
for s in N:
    p = X(D[s]) @ co; t = T(s)
    P(f"  {s}: predicted mean {p.mean():.1f} / observed {t.mean():.1f} ms ({100 * (p.mean() / t.mean() - 1):+.0f}%), "
      f"median {np.median(p):.1f} / {np.median(t):.1f} ms ({100 * (np.median(p) / np.median(t) - 1):+.0f}%)")
open(os.path.join(R, "counters", "C_posthoc.txt"), "w").write("\n".join(out) + "\n")
