#!/usr/bin/env python3
"""Experiment R-ICP (DECISIONS 2026-12-27). usage: .venv-counters/bin/python scripts/rate_test.py <kitti|nclt> <seq> <stride> <out.jsonl>
KISS-ICP odometry only (default KISS-ICP config, max_num_threads 4, Hessian off) on every <stride>-th scan; the
counters build writes one JSON line per register_frame (KS_COUNTERS is set here)."""
import os, sys
from pathlib import Path
dl, seq, stride, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
os.environ["KS_COUNTERS"] = out; os.environ["KISS_ICP_HESSIAN"] = "0"
from kiss_icp.config import load_config
from kiss_icp.datasets import dataset_factory
from kiss_icp.kiss_icp import KissICP
from tqdm import tqdm
here = Path(__file__).resolve().parent.parent
if dl == "kitti":
    ds = dataset_factory(dataloader="kitti", data_dir=here.parent / "data/kitti/dataset", sequence=seq)
else:
    ds = dataset_factory(dataloader="nclt", data_dir=here / "data/nclt" / seq)
cfg = load_config(None); cfg.registration.max_num_threads = 4
odo = KissICP(config=cfg)
for i in tqdm(range(0, len(ds), stride), mininterval=10):
    odo.register_frame(*ds[i])
