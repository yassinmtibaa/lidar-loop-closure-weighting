#!/usr/bin/env python3
"""Experiment R-GT (DECISIONS 2026-12-27): constant-velocity prediction error of the ground-truth trajectories.
Predict T(k+1) = T(k) T(k-1)^-1 T(k) at spacing dt; error = T_pred^-1 T(k+1); median rotation (rad) and translation (m).
KITTI 00/05/08 poses (10 Hz; dt 0.2 s = every other pose); NCLT ground truth (~150 Hz), nearest sample to each time.
Writes results/rate/R_gt.txt. run with .venv-counters/bin/python"""
import os
import numpy as np
from scipy.spatial.transform import Rotation
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..")
out = []
P = lambda t: (out.append(t), print(t))

def cv_err(T):
    pred = T[1:-1] @ np.linalg.inv(T[:-2]) @ T[1:-1]
    E = np.linalg.inv(pred) @ T[2:]
    rot = np.arccos(np.clip((np.trace(E[:, :3, :3], axis1=1, axis2=2) - 1) / 2, -1, 1))
    step = np.linalg.inv(T[:-1]) @ T[1:]
    srot = np.arccos(np.clip((np.trace(step[:, :3, :3], axis1=1, axis2=2) - 1) / 2, -1, 1))
    return np.median(rot), np.median(np.linalg.norm(E[:, :3, 3], axis=1)), np.median(srot), np.median(np.linalg.norm(step[:, :3, 3], axis=1))

def kitti(seq):
    p = np.loadtxt(os.path.join(ROOT, "..", "data", "kitti", "dataset", "poses", f"{seq}.txt")).reshape(-1, 3, 4)
    T = np.tile(np.eye(4), (len(p), 1, 1)); T[:, :3, :] = p
    return T

def nclt(seq, dt):
    g = np.loadtxt(os.path.join(ROOT, "data", "nclt", "ground_truth", f"groundtruth_{seq}.csv"), delimiter=",")
    g = g[np.all(np.isfinite(g), axis=1)]
    t = g[:, 0] / 1e6
    grid = np.arange(t[0], t[-1], dt)
    idx = np.clip(np.searchsorted(t, grid), 0, len(t) - 1)
    s = g[idx]
    T = np.tile(np.eye(4), (len(s), 1, 1))
    T[:, :3, :3] = Rotation.from_euler("ZYX", s[:, [6, 5, 4]]).as_matrix(); T[:, :3, 3] = s[:, 1:4]
    return T

P("seq dt(s): median CV rotation error (rad), translation error (m) | median step rotation (rad), translation (m)")
for seq in ("00", "05", "08"):
    T = kitti(seq)
    for dt, TT in ((0.1, T), (0.2, T[::2])):
        r, tr, sr, st = cv_err(TT); P(f"KITTI {seq} {dt}: {r:.5f} {tr:.4f} | {sr:.4f} {st:.3f}")
for seq in ("2012-01-15", "2012-04-29", "2012-08-04"):
    for dt in (0.1, 0.2):
        r, tr, sr, st = cv_err(nclt(seq, dt)); P(f"NCLT {seq} {dt}: {r:.5f} {tr:.4f} | {sr:.4f} {st:.3f}")
os.makedirs(os.path.join(ROOT, "results", "rate"), exist_ok=True)
open(os.path.join(ROOT, "results", "rate", "R_gt.txt"), "w").write("\n".join(out) + "\n")
