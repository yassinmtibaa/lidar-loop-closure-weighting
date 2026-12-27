#!/usr/bin/env python3
# run with .venv-counters/bin/python
"""Experiment V (DECISIONS 2026-12-27): medians per run and verdicts V1-V5 as registered, plus (descriptive) the share
of the NCLT-KITTI iteration gap removed by the oracle guess and the odometry-only ATE of cv / odom / imu.
Reads results/prior/V_<seq>_<mode>.{jsonl,npz}. Writes results/prior/V_verdicts.txt."""
import json, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, "..", "results", "prior")
NCLT = ["2012-04-29", "2012-08-04"]; MODES = ["cv", "oracle", "odom", "imu"]
out = []
P = lambda t: (out.append(t), print(t))


def counts(seq, mode):
    r = [json.loads(l) for l in open(os.path.join(D, f"V_{seq}_{mode}.jsonl"))]
    return {k: np.array([x[k] for x in r], float) for k in r[0]}


def ate(seq, mode):
    z = np.load(os.path.join(D, f"V_{seq}_{mode}.npz"))
    p, g = z["poses"][:, :3, 3], z["gt"][:, :3, 3]
    mp, mg = p.mean(0), g.mean(0)
    u, _, vt = np.linalg.svd((g - mg).T @ (p - mp))
    R = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt  # rotation taking estimate to ground truth (Umeyama, no scale)
    e = (p - mp) @ R.T + mg - g
    return float(np.sqrt((e ** 2).sum(1).mean()))


med = {}
P("medians: scans | sigma (m) | iterations | rotation deviation (rad) | translation deviation (m) | neighbour points (1e6)")
for seq, modes in [(s, MODES) for s in NCLT] + [("00", ["cv", "oracle"])]:
    for m in modes:
        c = counts(seq, m)
        med[(seq, m)] = {k: float(np.median(c[k])) for k in ("sigma", "iterations", "dev_r", "dev_t", "neighbor_points")}
        d = med[(seq, m)]
        P(f"{seq} {m}: {len(c['sigma'])} | {d['sigma']:.2f} | {d['iterations']:.0f} | {d['dev_r']:.4f} | {d['dev_t']:.3f} | "
          f"{d['neighbor_points'] / 1e6:.2f}")
it = lambda s, m: med[(s, m)]["iterations"]
sg = lambda s, m: med[(s, m)]["sigma"]
V = {
    "V1": all(it(s, "oracle") <= 0.7 * it(s, "cv") for s in NCLT),
    "V2": all(sg(s, "oracle") <= 0.7 * sg(s, "cv") for s in NCLT),
    "V3": all(it(s, "oracle") > it("00", "oracle") for s in NCLT),
    "V4": all(abs(it(s, "odom") / it(s, "oracle") - 1) <= 0.10 for s in NCLT),
    "V5": all(sg(s, "imu") < sg(s, "odom") for s in NCLT),
}
for s in NCLT:
    gap = it(s, "cv") - it("00", "cv")
    rem = it(s, "cv") - it(s, "oracle")
    P(f"{s}: iterations cv {it(s, 'cv'):.0f} -> oracle {it(s, 'oracle'):.0f} ({100 * (it(s, 'oracle') / it(s, 'cv') - 1):+.0f}%), "
      f"sigma {sg(s, 'cv'):.2f} -> {sg(s, 'oracle'):.2f} m ({100 * (sg(s, 'oracle') / sg(s, 'cv') - 1):+.0f}%); "
      f"share of the gap to KITTI 00 (cv) removed by the oracle: {100 * rem / gap:.0f}%")
P(f"KITTI 00: iterations cv {it('00', 'cv'):.0f} -> oracle {it('00', 'oracle'):.0f}; sigma {sg('00', 'cv'):.2f} -> {sg('00', 'oracle'):.2f} m")
for k, v in V.items():
    P(f"{k} {'MET' if v else 'NOT MET'}")
P("Acceptance: " + ("a better motion guess removes a substantial part of NCLT's extra iterations (tested by intervention)"
                    if V["V1"] else "a better guess does not remove most of the extra iterations; the post-hoc link from "
                    "the guess to the iterations is not supported, and what drives the iterations stays open"))
P("Odometry-only ATE (m, rigid alignment, descriptive; oracle not a fair accuracy number):")
for s in NCLT:
    P(f"  {s}: " + " ".join(f"{m} {ate(s, m):.2f}" for m in ("cv", "odom", "imu")))
P(f"  00: cv {ate('00', 'cv'):.2f}")
open(os.path.join(D, "V_verdicts.txt"), "w").write("\n".join(out) + "\n")
