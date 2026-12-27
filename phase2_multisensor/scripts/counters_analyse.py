#!/usr/bin/env python3
# run with .venv-counters/bin/python (needs scipy)
"""Experiment C (DECISIONS 2026-12-23): judge C1-C6 from the counter runs (results/counters/C_<seq>.jsonl)
and the existing T traces (results/timing/T_I_P{2,4}_<seq>_r{1,2,3}.jsonl, condition I).

Writes results/counters/C_summary.csv (per sequence) and C_verdicts.txt, and prints both.
Rules are the ones registered; nothing here is tuned after seeing the counts.
"""
import csv, json, os, sys
import numpy as np
from scipy.stats import spearmanr

HERE = os.path.dirname(os.path.abspath(__file__))
CD = os.path.join(HERE, "..", "results", "counters")
TD = os.path.join(HERE, "..", "results", "timing")
KITTI = ["00", "05", "08"]
NCLT = ["2012-01-15", "2012-04-29", "2012-08-04"]


def counters(seq):
    rows = [json.loads(l) for l in open(os.path.join(CD, f"C_{seq}.jsonl"))]
    keys = rows[0].keys()
    return {k: np.array([r[k] for r in rows], float) for k in keys}


def reg(seq, plat, r):
    p = os.path.join(TD, f"T_I_{plat}_{seq}_r{r}.jsonl")
    return np.array([json.loads(l)["register_frame"] for l in open(p) if '"scan"' in l], float) / 1e6


C = {s: counters(s) for s in KITTI + NCLT}
for s, c in C.items():
    it = np.maximum(c["iterations"], 1)
    c["per_query"] = c["neighbor_points"] / (it * np.maximum(c["n_source"], 1))
    c["per_query"][c["iterations"] == 0] = np.nan

summary, out = [], []
P = lambda *a: (out.append(" ".join(str(x) for x in a)), print(*a))
for s in KITTI + NCLT:
    c = C[s]
    d = dict(seq=s, scans=len(c["n_raw"]))
    for k in ("n_raw", "n_pre", "n_down", "n_source", "iterations", "neighbor_points", "per_query",
              "map_voxels", "map_points", "sigma", "step_t", "step_r", "dev_t", "dev_r", "final_correspondences"):
        d[f"{k}_median"] = float(np.nanmedian(c[k])); d[f"{k}_mean"] = float(np.nanmean(c[k]))
    for plat in ("P2", "P4"):
        meds = [np.median(reg(s, plat, r)) for r in (1, 2, 3)]
        d[f"reg_median_{plat}"] = float(np.mean(meds))
        d[f"reg_mean_{plat}_r1"] = float(reg(s, plat, 1).mean())
    summary.append(d)
S = {d["seq"]: d for d in summary}
with open(os.path.join(CD, "C_summary.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, list(summary[0])); w.writeheader()
    w.writerows([{k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in d.items()} for d in summary])
P("seq scans | median: n_raw n_source iterations per_query W_scan(1e6) map_points sigma step_t step_r | reg P4 P2 ms")
for d in summary:
    P(d["seq"], d["scans"], "|", *(f"{d[k + '_median']:.4g}" for k in ("n_raw", "n_source", "iterations", "per_query")),
      f"{d['neighbor_points_median'] / 1e6:.3g}", *(f"{d[k + '_median']:.4g}" for k in ("map_points", "sigma", "step_t", "step_r")),
      "|", f"{d['reg_median_P4']:.1f}", f"{d['reg_median_P2']:.1f}")

pool = lambda k: np.nanmedian(np.concatenate([C[s][k] for s in KITTI]))
V = {}
# C1, C2, C3
V["C1"] = all(S[n]["n_source_median"] < min(S[k]["n_source_median"] for k in KITTI) for n in NCLT)
V["C2"] = all(S[n]["iterations_median"] > max(S[k]["iterations_median"] for k in KITTI) for n in NCLT)
V["C3"] = all(S[n]["per_query_median"] >= 1.5 * max(S[k]["per_query_median"] for k in KITTI) for n in NCLT)
# C4
W_k = pool("neighbor_points")
c4 = {}
for plat in ("P4", "P2"):
    # registered: reg medians = mean over r1-r3 of each run's median; KITTI pooled per run
    reg_k = np.mean([np.median(np.concatenate([reg(k, plat, r) for k in KITTI])) for r in (1, 2, 3)])
    for n in NCLT:
        rw = S[n]["neighbor_points_median"] / W_k
        rt = S[n][f"reg_median_{plat}"] / reg_k
        c4[(plat, n)] = (rw, rt, rw / rt)
V["C4"] = all(0.8 <= c4[("P4", n)][2] <= 1.25 for n in NCLT)
P("C4 (W ratio, reg ratio, W/reg) vs pooled KITTI:")
for (plat, n), v in c4.items():
    P(f"  {plat} {n}: {v[0]:.2f} {v[1]:.2f} {v[2]:.2f}")
# C5
c5 = {}
for s in KITTI + NCLT:
    t = reg(s, "P4", 1); w = C[s]["neighbor_points"]
    c5[s] = spearmanr(w, t)[0] if len(t) == len(w) else None
judged = [v for v in c5.values() if v is not None]
V["C5"] = (all(v >= 0.8 for v in judged) if len(judged) == 6 else
           f"not judged on {[s for s, v in c5.items() if v is None]} (scan counts differ)")
P("C5 Spearman(W_scan, reg P4 r1):", {s: (None if v is None else round(v, 3)) for s, v in c5.items()},
  {s: (len(C[s]["n_raw"]), len(reg(s, "P4", 1))) for s in c5 if c5[s] is None})
# C6
X, y = [], []
for k in KITTI:
    t = reg(k, "P4", 1); c = C[k]
    if len(t) != len(c["n_raw"]):
        V["C6"] = f"not judged ({k}: scan counts differ)"; break
    X.append(np.c_[c["neighbor_points"], c["n_down"], np.ones(len(t))]); y.append(t)
else:
    coef, *_ = np.linalg.lstsq(np.vstack(X), np.concatenate(y), rcond=None)
    P(f"C6 fit on KITTI (P4 r1): reg_ms = {coef[0]:.3e} * W_scan + {coef[1]:.3e} * n_down + {coef[2]:.3f}")
    ok = True
    for n in NCLT:
        c = C[n]; pred = (coef[0] * c["neighbor_points"] + coef[1] * c["n_down"] + coef[2]).mean()
        obs = S[n]["reg_mean_P4_r1"]; ok &= abs(pred / obs - 1) <= 0.25
        P(f"  {n}: predicted mean {pred:.1f} ms, observed {obs:.1f} ms, {100 * (pred / obs - 1):+.1f}%")
    V["C6"] = bool(ok)
# descriptive split of the W ratio
P("Split of median ratios NCLT / pooled KITTI (descriptive): n_source x iterations x per_query ~ W_scan")
for n in NCLT:
    r = {k: S[n][f"{k}_median"] / pool(k) for k in ("n_source", "iterations", "per_query", "neighbor_points")}
    P(f"  {n}: " + " ".join(f"{k} {v:.2f}" for k, v in r.items()))
for k in ("C1", "C2", "C3", "C4", "C5", "C6"):
    v = V[k]; P(k, "MET" if v is True else ("NOT MET" if v is False else v))
acc = V["C4"] is True and V["C6"] is True
P("Acceptance:", "the workload counts explain the NCLT slowdown" if acc else "the counts do not fully explain it")
open(os.path.join(CD, "C_verdicts.txt"), "w").write("\n".join(out) + "\n")
