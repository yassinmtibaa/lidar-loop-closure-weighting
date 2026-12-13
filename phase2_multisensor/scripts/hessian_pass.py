#!/usr/bin/env python3
"""usage: .venv-hessian/bin/python scripts/hessian_pass.py <seq> <out.npz> [n_frames]   (experiment H: HX0, HX4)
One patched KISS-ICP pass (default config, same loop as kiss_icp_pipeline) on an NCLT session. Saves per frame the
pose, the map-frame ICP-Hessian (hessian_, before any frame change), whether it was computed, and the loader's
ground truth (KISS frame). Frame 0 has no Hessian (empty map)."""
import sys
from pathlib import Path

import numpy as np
from kiss_icp.config import load_config
from kiss_icp.datasets import dataset_factory
from kiss_icp.kiss_icp import KissICP
from tqdm import trange

seq, out = sys.argv[1], sys.argv[2]
dataset = dataset_factory(dataloader="nclt", data_dir=Path("data/nclt") / seq)
odometry = KissICP(config=load_config(None))
n = int(sys.argv[3]) if len(sys.argv) > 3 else len(dataset)  # optional frame limit (smoke test)
poses = np.zeros((n, 4, 4))
H_map = np.zeros((n, 6, 6))
computed = np.zeros(n, dtype=bool)
for idx in trange(n):
    had_map = not odometry.local_map.empty()
    odometry.register_frame(*dataset[idx])
    poses[idx] = odometry.last_pose
    H_map[idx] = odometry.registration.hessian
    computed[idx] = had_map
np.savez_compressed(out, poses=poses, H_map=H_map, computed=computed, gt=np.asarray(dataset.gt_poses, float))
