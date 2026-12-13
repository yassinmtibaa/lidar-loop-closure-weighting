#!/usr/bin/env python3
"""usage: .venv/bin/python scripts/hessian_shape.py <pass.npz> ...   (experiment H, DECISIONS 2026-11-14)
HX0: per frame, H_body = Ad_T^T H_map Ad_T (rotation in rad, GTSAM convention up to order);
     median of trace(rotation block) / trace(translation block); share of frames where the 1e-3 clamp binds
     (smallest eigenvalue of hessian_ equal to 1e-3).
HX4: NEES of the per-frame relative motion against ground truth, e = Log(Z_gt^-1 Z_est) (right perturbation,
     Sophus order), NEES = e^T H_body e with Sigma = H_body^-1 (state dim 6). Frames with non-finite GT dropped."""
import os
import sys

import gtsam
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "third_party", "kiss_slam_hessian"))
import hessian_info  # noqa: E402

print("pass,frames,hx0_median_ratio,hx0_p5,hx0_p95,clamp_pct,hx4_nees_median,hx4_nees_mean,hx4_frames")
for path in sys.argv[1:]:
    d = np.load(path)
    P, Hm, ok, G = d["poses"], d["H_map"], d["computed"], d["gt"]
    idx = np.flatnonzero(ok)
    Hb = np.array([hessian_info.map_to_body(Hm[k], P[k]) for k in idx])
    ratio = np.trace(Hb[:, 3:, 3:], axis1=1, axis2=2) / np.trace(Hb[:, :3, :3], axis1=1, axis2=2)
    clamp = np.array([np.linalg.eigvalsh(Hm[k]).min() <= 1e-3 * (1 + 1e-9) for k in idx])
    nees = []
    for j, k in enumerate(idx):
        if k == 0 or not (np.isfinite(G[k - 1]).all() and np.isfinite(G[k]).all()):
            continue
        Ze = np.linalg.inv(P[k - 1]) @ P[k]
        Zg = np.linalg.inv(G[k - 1]) @ G[k]
        lg = gtsam.Pose3.Logmap(gtsam.Pose3(np.linalg.inv(Zg) @ Ze))  # (rot, trans)
        e = np.r_[lg[3:], lg[:3]]
        nees.append(e @ Hb[j] @ e)
    nees = np.array(nees)
    print(f"{os.path.basename(path)},{len(idx)},{np.median(ratio):.1f},{np.percentile(ratio, 5):.1f},"
          f"{np.percentile(ratio, 95):.1f},{100 * clamp.mean():.3f},{np.median(nees):.4g},{nees.mean():.4g},{len(nees)}")
