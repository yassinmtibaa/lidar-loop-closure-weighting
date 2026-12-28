#!/usr/bin/env python3
# run with .venv-counters/bin/python
"""Experiment V-th (DECISIONS 2026-12-28): KISS-ICP odometry with a fixed 0.5 m threshold against the adaptive runs of
experiment V (same guess, same build, same counters). Medians per run, verdicts VT1-VT2 as registered and, descriptive,
the share of the NCLT-KITTI iteration gap the fixed threshold removes and the odometry-only ATE.
VT1 is judged on the cv run, where only the threshold differs from the adaptive cv run (clarification logged before any
V-th run); the imu run is descriptive.
Reads results/prior/V_<seq>_<mode>.{jsonl,npz} and VT_<seq>_<mode>_fix0.5.{jsonl,npz}. Writes results/prior/VT_verdicts.txt."""
import json, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, "..", "results", "prior")
RUNS = [("2012-04-29", "cv"), ("2012-04-29", "imu"), ("00", "cv")]
out = []
P = lambda t: (out.append(t), print(t))


def counts(name):
    r = [json.loads(l) for l in open(os.path.join(D, name + ".jsonl"))]
    return {k: np.array([x[k] for x in r], float) for k in r[0]}


def ate(name):
    z = np.load(os.path.join(D, name + ".npz"))
    p, g = z["poses"][:, :3, 3], z["gt"][:, :3, 3]
    mp, mg = p.mean(0), g.mean(0)
    u, _, vt = np.linalg.svd((g - mg).T @ (p - mp))
    R = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt  # rotation taking estimate to ground truth (Umeyama, no scale)
    e = (p - mp) @ R.T + mg - g
    return float(np.sqrt((e ** 2).sum(1).mean()))


med = {}
P("medians over all scans: scans | sigma (m) | iterations (median / p90 / max) | rotation deviation (rad) | "
  "translation deviation (m) | final correspondences | neighbour points (1e6) | odometry-only ATE (m)")
for seq, mode in RUNS:
    for th, name in (("adaptive", f"V_{seq}_{mode}"), ("fixed 0.5", f"VT_{seq}_{mode}_fix0.5")):
        c = counts(name)
        d = {k: float(np.median(c[k])) for k in ("sigma", "iterations", "dev_r", "dev_t", "final_correspondences",
                                                  "neighbor_points")}
        d["ate"] = ate(name)
        med[(seq, mode, th)] = d
        P(f"{seq} {mode} {th}: {len(c['sigma'])} | {d['sigma']:.2f} | {d['iterations']:.0f} / "
          f"{np.percentile(c['iterations'], 90):.0f} / {c['iterations'].max():.0f} | {d['dev_r']:.4f} | {d['dev_t']:.3f} | "
          f"{d['final_correspondences']:.0f} | {d['neighbor_points'] / 1e6:.2f} | {d['ate']:.2f}")
it = lambda s, m, th: med[(s, m, th)]["iterations"]
VT = {
    "VT1": it("2012-04-29", "cv", "fixed 0.5") <= 0.7 * it("2012-04-29", "cv", "adaptive"),
    "VT2": abs(it("00", "cv", "fixed 0.5") / it("00", "cv", "adaptive") - 1) <= 0.15,
}
for seq, mode in RUNS:
    a, f = it(seq, mode, "adaptive"), it(seq, mode, "fixed 0.5")
    P(f"{seq} {mode}: iterations adaptive {a:.0f} -> fixed 0.5 m {f:.0f} ({100 * (f / a - 1):+.0f}%)")
gap = it("2012-04-29", "cv", "adaptive") - it("00", "cv", "adaptive")
for mode in ("cv", "imu"):
    rem = it("2012-04-29", "cv", "adaptive") - it("2012-04-29", mode, "fixed 0.5")
    P(f"share of the 2012-04-29 - KITTI 00 iteration gap (adaptive cv, {gap:.0f} iterations) removed by the fixed "
      f"threshold with the {mode} guess: {100 * rem / gap:.0f}%")
for k, v in VT.items():
    P(f"{k} {'MET' if v else 'NOT MET'}")
P("Acceptance: " + ("the width of the adaptive threshold drives NCLT's extra iterations" if VT["VT1"] else
                    "neither a better guess nor a KITTI-like threshold removes NCLT's extra iterations; the cause stays open"))
P("ATE is descriptive (rigid alignment, odometry only); a fixed threshold is not proposed as a fix.")
open(os.path.join(D, "VT_verdicts.txt"), "w").write("\n".join(out) + "\n")
