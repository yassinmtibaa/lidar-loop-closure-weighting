#!/usr/bin/env python3
# run with .venv-counters/bin/python (needs evo_ape on PATH: ~/.local/bin)
"""Experiment K (DECISIONS 2026-12-27): gate K0, stage timings, and the accuracy-vs-computation table with verdicts
K1-K6 as registered. Baseline = T_I_P2_<seq>_r1-r3 (results/timing). Writes results/tradeoff/K_summary.csv and
K_verdicts.txt."""
import csv, glob, json, os, re, subprocess
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..")
TD = os.path.join(ROOT, "results", "timing"); KD = os.path.join(ROOT, "results", "tradeoff")
MAIN_TD = os.environ.get("T_RUNS", "/home/yassine/lidar_loop/phase2_multisensor/results/timing")  # T output dirs
SEQS = ["00", "05", "2012-04-29"]
out = []
P = lambda t: (out.append(t), print(t))


def scans(path):
    return [json.loads(l) for l in open(path) if '"scan"' in l]


def period(seq, cfg):
    return (200.0 if seq.startswith("20") else 100.0) * (2 if cfg == "S2" else 1)


def accuracy(run_dir, seq):
    d = os.path.join(run_dir, "latest")
    r = subprocess.run(["evo_ape", "kitti", f"{d}/{seq}_gt_kitti.txt", f"{d}/{seq}_poses_kitti.txt", "-a"],
                       capture_output=True, text=True)
    ate = float(re.search(r"rmse\s+([0-9.]+)", r.stdout).group(1))
    log = open(f"{d}/result_metrics.log").read()
    kt = float(re.search(r"Average Translation Error\s*\|\s*([0-9.]+)", log).group(1))
    cl = int(re.search(r"closures found\s*\|\s*([0-9]+)", log).group(1))
    return ate, kt, cl


def stats(jsonl, seq, cfg, run_dir):
    s = scans(jsonl)
    tot = np.array([e["total"] for e in s]) / 1e6
    ate, kt, cl = accuracy(run_dir, seq)
    return dict(scans=len(tot), total_s=tot.sum() / 1e3, mean_ms=tot.mean(), median_ms=np.median(tot),
                p99_ms=np.percentile(tot, 99), max_ms=tot.max(), miss_pct=100 * (tot > period(seq, cfg)).mean(),
                ate_m=ate, kitti_pct=kt, closures=cl)


rows = []
for seq in SEQS:
    for r in (1, 2, 3):
        name = f"T_I_P2_{seq}_r{r}"
        rows.append(dict(cfg="D(T)", seq=seq, rep=r, **stats(f"{TD}/{name}.jsonl", seq, "D", f"{MAIN_TD}/{name}_seq{seq}")))
    for cfg in ("S2", "C20"):
        for r in (1, 2, 3):
            name = f"K_{cfg}_{seq}_r{r}"
            if os.path.exists(f"{KD}/{name}.time"):
                rows.append(dict(cfg=cfg, seq=seq, rep=r, **stats(f"{KD}/{name}.jsonl", seq, cfg, f"{KD}/{name}_seq{seq}")))
with open(os.path.join(KD, "K_summary.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, list(rows[0])); w.writeheader()
    w.writerows([{k: (f"{v:.4g}" if isinstance(v, float) else v) for k, v in d.items()} for d in rows])
g = lambda cfg, seq, k: np.array([d[k] for d in rows if d["cfg"] == cfg and d["seq"] == seq])
P("cfg seq: total s | mean ms | median | p99 | max | miss % (period of processed stream) | ATE m | KITTI % | closures (min-max over runs)")
for seq in SEQS:
    for cfg in ("D(T)", "S2", "C20"):
        if len(g(cfg, seq, "mean_ms")) == 0:
            continue
        P(f"{cfg} {seq}: " + " | ".join(f"{g(cfg, seq, k).min():.4g}-{g(cfg, seq, k).max():.4g}" for k in
                                         ("total_s", "mean_ms", "median_ms", "p99_ms", "max_ms", "miss_pct", "ate_m", "kitti_pct", "closures")))


def differs(a, b):  # registered rule for timing: ranges disjoint AND means > 5% apart
    return (a.max() < b.min() or b.max() < a.min()) and abs(a.mean() / b.mean() - 1) > 0.05


def disjoint(a, b):
    return a.max() < b.min() or b.max() < a.min()


V = {}
have = lambda cfg: all(len(g(cfg, s, "mean_ms")) == 3 for s in SEQS)
if have("S2"):
    V["K1"] = all(differs(g("S2", s, "total_s"), g("D(T)", s, "total_s")) and
                  g("S2", s, "total_s").mean() <= 0.6 * g("D(T)", s, "total_s").mean() for s in SEQS)
    V["K2"] = all(disjoint(g("S2", s, "kitti_pct"), g("D(T)", s, "kitti_pct")) and
                  g("S2", s, "kitti_pct").mean() > g("D(T)", s, "kitti_pct").mean() for s in ("00", "05"))
    V["K3"] = not disjoint(g("S2", "2012-04-29", "ate_m"), g("D(T)", "2012-04-29", "ate_m"))
    V["K6"] = all(g("S2", s, "miss_pct").max() < 1 for s in ("00", "05")) and g("S2", "2012-04-29", "miss_pct").max() < 5
if have("C20"):
    a, b = g("C20", "2012-04-29", "mean_ms"), g("D(T)", "2012-04-29", "mean_ms")
    V["K4"] = differs(a, b) and a.mean() <= 0.75 * b.mean() and all(
        abs(g("C20", s, "mean_ms").mean() / g("D(T)", s, "mean_ms").mean() - 1) < 0.10 for s in ("00", "05"))
    V["K5"] = all(not disjoint(g("C20", "2012-04-29", k), g("D(T)", "2012-04-29", k)) for k in ("ate_m", "kitti_pct"))
for k in sorted(V):
    P(f"{k} {'MET' if V[k] else 'NOT MET'}")
# gate K0
k0 = f"{KD}/K0_D_05.jsonl"
if os.path.exists(k0):
    t = np.array([e["total"] for e in scans(k0)]) / 1e6
    base = [np.array([e["total"] for e in scans(f"{TD}/T_I_P2_05_r{r}.jsonl")]) / 1e6 for r in (1, 2, 3)]
    bm, bp = np.mean([np.median(x) for x in base]), np.mean([np.percentile(x, 99) for x in base])
    ok = abs(np.median(t) / bm - 1) <= 0.05 and abs(np.percentile(t, 99) / bp - 1) <= 0.05
    P(f"K0 {'MET' if ok else 'NOT MET'}: median {np.median(t):.2f} vs {bm:.2f} ms, p99 {np.percentile(t, 99):.2f} vs {bp:.2f} ms")
# stage timings (descriptive). Odometry (register_frame) stages from KS_STAGES; the rest of the scan from the KS_TIMING
# record of the same scan: slam_map = KISS-SLAM's per-scan mapping (downsample + voxel-grid integration), node_burst =
# local-map split with closure search (only on some scans), odom_other = register_frame minus its four stages.
P("stage timings (descriptive): share of the summed per-scan total | median ms | mean ms")
for f in sorted(glob.glob(f"{KD}/*.stages.jsonl")):
    name = os.path.basename(f)[:-len(".stages.jsonl")]
    st, sc = [json.loads(l) for l in open(f)], scans(f"{KD}/{name}.jsonl")
    n = min(len(st), len(sc))
    col = {k: np.array([r[k] for r in st[:n]], float) / 1e6 for k in st[0]}
    col["odom_other"] = np.array([e["register_frame"] for e in sc[:n]], float) / 1e6 - sum(col[k] for k in st[0])
    col["slam_map"] = np.array([e["rest"] for e in sc[:n]], float) / 1e6
    col["node_burst"] = np.array([e["burst"] for e in sc[:n]], float) / 1e6
    tot = np.array([e["total"] for e in sc[:n]], float) / 1e6
    P(f"stages {name} ({n} scans, {len(st)} stage records, {len(sc)} timing records; total median {np.median(tot):.2f} ms, "
      f"mean {tot.mean():.2f} ms): " + "; ".join(f"{k} {100 * v.sum() / tot.sum():.1f}% | {np.median(v):.2f} | {v.mean():.2f}"
                                                 for k, v in col.items()))
open(os.path.join(KD, "K_verdicts.txt"), "w").write("\n".join(out) + "\n")
