#!/usr/bin/env python3
"""Experiment F (10 Hz NCLT): split an NCLT velodyne_hits.bin into one scan per sensor revolution.
usage: .venv-counters/bin/python scripts/hits_scans.py <session>    -> data/nclt/<session>/hits_scans/{index.npy,points.npy}

velodyne_hits.bin (NCLT paper, file formats): packets of a 24-byte header (4 x uint16 magic 44444, uint32 num_hits,
uint64 utime of the last firing, 4 bytes padding) followed by num_hits points of 8 bytes (uint16 x, y, z with
x = 0.005 * raw - 100 m, in the SENSOR frame; uint8 intensity; uint8 laser id). Not motion compensated.
A revolution ends where the azimuth of a packet's first point wraps (crosses the same angle again). Each scan keeps its
points in the sensor frame and the time of its last packet. Points are flipped like the velodyne_sync loader
(x, -y, -z) so that both streams use the same KISS frame convention; nothing else is changed."""
import os, sys
import numpy as np

session = sys.argv[1]
here = os.path.dirname(os.path.abspath(__file__))
d = os.path.join(here, "..", "data", "nclt", session)
raw = np.memmap(os.path.join(d, "velodyne_hits.bin"), dtype=np.uint8, mode="r")
n = len(raw)
# pass 1: packet offsets
offs, utimes, counts = [], [], []
o = 0
while o + 24 <= n:
    hdr = raw[o:o + 24]
    if not (hdr[0:8].view(np.uint16) == 44444).all():
        raise SystemExit(f"bad magic at byte {o}")
    k = int(hdr[8:12].view(np.uint32)[0]); t = int(hdr[12:20].view(np.uint64)[0])
    offs.append(o + 24); utimes.append(t); counts.append(k)
    o += 24 + 8 * k
offs, utimes, counts = np.array(offs), np.array(utimes), np.array(counts)
print(f"{len(offs)} packets, {counts.sum()} points, {(utimes[-1] - utimes[0]) / 1e6:.1f} s")
# azimuth of each packet's first point
keep = counts > 0
first = np.stack([raw[o:o + 4].view(np.uint16) for o in offs[keep]]).astype(float) * 0.005 - 100.0
az = np.full(len(offs), np.nan); az[keep] = np.arctan2(first[:, 1], first[:, 0])
# revolution boundary: the azimuth jumps by more than pi between consecutive non-empty packets (wrap at +-pi), whatever
# the direction of rotation
idx = np.flatnonzero(keep)
wrap = np.zeros(len(offs), bool)
wrap[idx[1:]] = np.abs(np.diff(az[idx])) > np.pi
starts = np.r_[0, np.flatnonzero(wrap)]
ends = np.r_[starts[1:], len(offs)]
print(f"{len(starts)} revolutions, median duration {np.median(np.diff(utimes[starts])) / 1e3:.1f} ms")
out = os.path.join(d, "hits_scans"); os.makedirs(out, exist_ok=True)
index = np.zeros((len(starts), 3), np.int64)  # utime of last packet, first point, number of points
pts_total = int(counts.sum())
P = np.lib.format.open_memmap(os.path.join(out, "points.npy"), mode="w+", dtype=np.float32, shape=(pts_total, 3))
w = 0
for r, (a, b) in enumerate(zip(starts, ends)):
    w0 = w
    for o, k in zip(offs[a:b], counts[a:b]):
        if k:
            xyz = raw[o:o + 8 * k].view(np.uint16).reshape(k, 4)[:, :3].astype(np.float32) * 0.005 - 100.0
            P[w:w + k] = xyz * np.array([1, -1, -1], np.float32); w += k
    index[r] = (utimes[b - 1], w0, w - w0)
P.flush()
np.save(os.path.join(out, "index.npy"), index)
print(f"wrote {len(index)} scans to {out}")
