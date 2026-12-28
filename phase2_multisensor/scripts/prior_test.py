#!/usr/bin/env python3
"""Experiment V (DECISIONS 2026-12-27): does a better initial guess remove NCLT's extra ICP iterations?
usage: .venv-counters/bin/python scripts/prior_test.py <kitti|nclt> <seq> <cv|oracle|odom|imu> <out_prefix>

KISS-ICP odometry only (default KISS-ICP config, max_num_threads KS_THREADS (default 4), Hessian off), every scan. The initial guess of
scan k is last_pose @ last_delta; KISS-ICP sets last_delta to its own last estimate (constant velocity, "cv").
  oracle: last_delta := relative ground-truth motion from scan k-1 to scan k (the loader's gt_poses, KISS frame)
  odom:   last_delta := relative motion of NCLT's odometry_mu_100hz.csv (wheels + gyro, 6-DOF, ~100 Hz), nearest
          sample to each scan time, converted to the KISS frame like the loader's ground truth (F T F, F = diag(1,-1,-1))
  imu:    as odom, but the rotation is replaced by the integrated MS25 gyro (ms25.csv, ~50 Hz, raw rates, no bias
          correction) between the two scan times
ICP still estimates the pose; only its starting point changes. Writes <out_prefix>.jsonl (counters build: one line
per register_frame) and <out_prefix>.npz (estimated poses, ground truth)."""
import os, sys
from pathlib import Path
import numpy as np
dl, seq, mode, prefix = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
os.environ["KS_COUNTERS"] = prefix + ".jsonl"; os.environ["KISS_ICP_HESSIAN"] = "0"
from kiss_icp.config import load_config
from kiss_icp.datasets import dataset_factory
from kiss_icp.kiss_icp import KissICP
from scipy.spatial.transform import Rotation
from tqdm import tqdm
here = Path(__file__).resolve().parent.parent
if dl == "kitti":
    ds = dataset_factory(dataloader="kitti", data_dir=here.parent / "data/kitti/dataset", sequence=seq)
else:
    ds = dataset_factory(dataloader="nclt", data_dir=here / "data/nclt" / seq)
gt = np.asarray(ds.gt_poses, dtype=float)
n = min(len(ds), int(os.environ.get("KS_N", len(ds))))  # KS_N: frame limit (smoke test only)
F = np.diag([1.0, -1.0, -1.0, 1.0])
if mode == "oracle":
    ref = gt
elif mode in ("odom", "imu"):
    assert dl == "nclt"
    od = np.loadtxt(here / "data/nclt" / seq / "odometry_mu_100hz.csv", delimiter=",")
    od = od[np.all(np.isfinite(od), axis=1)]
    idx = np.clip(np.searchsorted(od[:, 0], ds.timestamps), 1, len(od) - 1)
    idx -= (ds.timestamps - od[idx - 1, 0]) < (od[idx, 0] - ds.timestamps)  # nearest sample
    s = od[idx]
    T = np.tile(np.eye(4), (len(s), 1, 1))
    T[:, :3, :3] = Rotation.from_euler("ZYX", s[:, [6, 5, 4]]).as_matrix(); T[:, :3, 3] = s[:, 1:4]
    if mode == "imu":
        g = np.loadtxt(here / "data/nclt" / seq / "ms25.csv", delimiter=",")
        g = g[np.all(np.isfinite(g), axis=1)]
        q = [Rotation.identity()]
        for i in range(1, len(g)):  # body-frame orientation relative to the first sample, integrated sample by sample
            q.append(q[-1] * Rotation.from_rotvec(g[i, 7:10] * (g[i, 0] - g[i - 1, 0]) * 1e-6))
        Q = Rotation.concatenate(q)
        j = np.clip(np.searchsorted(g[:, 0], ds.timestamps), 1, len(g) - 1)
        j -= (ds.timestamps - g[j - 1, 0]) < (g[j, 0] - ds.timestamps)
        Rg = Q[j].as_matrix()
        # keep the odometry translation step, replace the rotation step: build a chain whose relative motions have the
        # odometry translation (in the previous body frame) and the gyro rotation
        T2 = np.tile(np.eye(4), (len(s), 1, 1)); T2[0] = T[0]
        for k in range(1, len(s)):
            d = np.linalg.inv(T[k - 1]) @ T[k]
            d[:3, :3] = Rg[k - 1].T @ Rg[k]
            T2[k] = T2[k - 1] @ d
        T = T2
    ref = F @ T @ F
else:
    ref = None
def rel(a, b):
    # relative motion a^-1 b with its rotation projected back onto SO(3): the loader's ground truth is float32 and
    # Sophus aborts on a rotation that is not orthogonal to double precision
    d = np.linalg.inv(a) @ b
    u, _, vt = np.linalg.svd(d[:3, :3])
    d[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    return d
cfg = load_config(None); cfg.registration.max_num_threads = int(os.environ.get("KS_THREADS", 4))
if os.environ.get("KS_FIXED_TH"):  # experiment V-th: fixed correspondence threshold / kernel (m) instead of adaptive
    cfg.adaptive_threshold.fixed_threshold = float(os.environ["KS_FIXED_TH"])
odo = KissICP(config=cfg)
poses = np.zeros((n, 4, 4))
for k in tqdm(range(n), mininterval=10):
    if ref is not None and k > 0:
        odo.last_delta = rel(ref[k - 1], ref[k])
    odo.register_frame(*ds[k])
    poses[k] = odo.last_pose
np.savez_compressed(prefix + ".npz", poses=poses, gt=gt)
