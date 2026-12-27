#!/usr/bin/env python3
# run with .venv-counters/bin/python
"""Experiment R, POST HOC (after the R verdicts, NOT registered; DECISIONS 2026-12-27). Ground truth only:
CV rotation error at 0.1 / 0.2 / 0.4 s (NCLT 2012-04-29, KITTI 00), its split over body axes at 0.1 and 0.2 s,
and the spectral peak of the NCLT roll and pitch rates (2012-04-29, ground truth resampled at 100 Hz).
Writes results/rate/R_posthoc.txt. Indicative only: both ground truths are smoothed SLAM solutions."""
import os
import numpy as np
from scipy.spatial.transform import Rotation
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..")
src = open(os.path.join(HERE, "rate_gt.py")).read().split('P("seq dt(s)')[0]
ns = {"__file__": os.path.join(HERE, "rate_gt.py")}; exec(src, ns)
cv_err, kitti, nclt = ns["cv_err"], ns["kitti"], ns["nclt"]
out = []
P = lambda t: (out.append(t), print(t))
def axes(T):
    pred = T[1:-1] @ np.linalg.inv(T[:-2]) @ T[1:-1]
    E = np.linalg.inv(pred) @ T[2:]
    return np.median(np.abs(Rotation.from_matrix(E[:, :3, :3]).as_rotvec()), axis=0)
P("CV rotation error (rad), median, at 0.1 / 0.2 / 0.4 s")
P("  NCLT 2012-04-29: " + " / ".join(f"{cv_err(nclt('2012-04-29', dt))[0]:.4f}" for dt in (0.1, 0.2, 0.4)))
T = kitti("00"); P("  KITTI 00: " + " / ".join(f"{cv_err(T[::k])[0]:.4f}" for k in (1, 2, 4)))
P("Median |rotation error| per body axis (rad). NCLT body frame x fwd, y right, z down: roll, pitch, yaw. "
  "KITTI camera frame x right, y down, z fwd: pitch, yaw, roll")
for s in ("2012-01-15", "2012-04-29", "2012-08-04"):
    for dt in (0.1, 0.2):
        P(f"  NCLT {s} {dt}: " + " ".join(f"{v:.4f}" for v in axes(nclt(s, dt))))
for s in ("00", "05", "08"):
    T = kitti(s)
    for k, dt in ((1, 0.1), (2, 0.2)):
        P(f"  KITTI {s} {dt}: " + " ".join(f"{v:.4f}" for v in axes(T[::k])))
g = np.loadtxt(os.path.join(ROOT, "data", "nclt", "ground_truth", "groundtruth_2012-04-29.csv"), delimiter=",")
g = g[np.all(np.isfinite(g), axis=1)]; t = g[:, 0] / 1e6; grid = np.arange(t[0], t[-1], 0.01)
for name, col in (("roll", 4), ("pitch", 5)):
    x = np.diff(np.interp(grid, t, g[:, col])) / 0.01; x -= x.mean()
    f = np.fft.rfftfreq(len(x), 0.01); pw = np.abs(np.fft.rfft(x)) ** 2; b = (f > 0.3) & (f < 20)
    P(f"NCLT 2012-04-29 {name}-rate spectral peak (0.3-20 Hz): {f[b][np.argmax(pw[b])]:.2f} Hz")
open(os.path.join(ROOT, "results", "rate", "R_posthoc.txt"), "w").write("\n".join(out) + "\n")
