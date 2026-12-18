# Status (update at the end of every session)

**Last update:** 2026-12-18
**Current phase:** 2.4 tune-session sweep COMPLETE (all 31 subsets; non-L ones on the cortex VM 2026-12-18)
**Done:** structure, dataset choice (NCLT), smoke test (ATE 0.17% of path), split fixed, 2.1 predictions
written, tune + validation sessions unpacked.

## Next action
0. 2026-11-27: target = Springer Real-Time Systems special issue (deadline 2026-12-31). Experiment T (timing)
   registered and experiment H finalized in DECISIONS 2026-11-27.
   DONE 2026-11-30 (DECISIONS 2026-11-30): H build in .venv-hessian (KISS-ICP 1.3.0 + only the snippet's Hessian
   block: the posted file targets a forked KISS-ICP API), gates G1 MET (baseline reproduced at every digit),
   G2 MET (3.0e-11), timing instrumentation, gate T0 MET (-2.3%). Cores P2 = 4,6; P4 = 2,4,6,8.
   DONE 2026-12-13: experiment H: HX0 NOT MET (clamp binds 11-43%), HX1 NOT MET, HX2 MET, HX3 NOT MET, HX4 MET;
   H not better than identity or W (no validation). DONE 2026-12-18: experiment T (108 runs, 2.6 GHz fixed):
   T-a, b, e, f MET; T-c, d, g NOT MET (NCLT per-scan median 92-156 ms at 2 cores). See DECISIONS 2026-12-13/18.
   NEXT: put H and T into paper/main.tex (replace the PENDING placeholders). Frequency pin: undo with
   `sudo scripts/pin_freq.sh undo`.
1. `pipx inject kiss-slam scipy` (the NCLT loader needs it in the KISS-SLAM env too).
2. DONE: KISS-ICP baseline (ATE 0.13 / 0.15 / 0.57% of path), see DECISIONS.
3. DONE: KISS-SLAM default x3. P2.1a met, P2.1b mostly, P2.1c not met; SLAM noise large (see DECISIONS).
4. DONE: W=1e3 x3 on tune: better on 2012-04-29, within noise elsewhere (prediction met).
5. DONE: validation passed (W not worse; after the 6-run 05-26 recheck everything is within noise).
6. DONE 2026-10-25: test sessions run once. P2.1d NOT MET (KITTI mean -4.0% but 2012-06-15 ATE mean +14.9%);
   see DECISIONS 2026-10-25. Test sessions are used up: never rerun them for 2.1.
7. NEXT: write up Phase 2.1 as-is.
8. DONE 2026-10-25 (Phase 2.2, tune sessions + smoke session only):
   - GTSAM backbone (fusion/graph.py) rebuilds KISS-SLAM's two-stage optimization from its g2o files: 18/18 tune
     graphs reproduce KISS-SLAM (worst keypose 0.0096 m, ATE diff 0.0011 m). Needed the g2o half-angle information
     conversion (first attempt failed; see DECISIONS). P2.2c (odometry chain vs KISS-ICP) NOT MET on 2012-08-04.
   - NCLT readers (fusion/nclt.py) for wheels, FOG, IMU, standard GPS; factor helpers (fusion/sensors.py);
     12 tests pass (tests/). Wheels+FOG dead reckoning 1.08% of path (P2.2d met), wheels-only 9.2x worse (P2.2e met).
9. DONE 2026-10-25: L+I end to end on the smoke session (scripts/li_smoke.py): runs, P2.2f met; metric changes
   mixed (ATE -15%, KITTI +5.8%) with placeholder noise, not a result. Phase 2.2 exit criteria met.
10. DONE 2026-10-25 (2.3, smoke session only): per-sensor noise estimated; all 31 subsets run. Solver: Dogleg with
   QR (Cholesky stalled or threw on IMU subsets); 28/31 converge (not WG, WFG, LIWG). No subset beats L alone
   (1.92 m ATE); 19 of 61 decided additions make things worse (P2.3d met, P2.3c not met). See DECISIONS.
11. DONE 2026-10-25: noise model v2 (drift-equivalent sigmas over 50-frame windows + wheel scale 0.925): damage
   much smaller (L+W 131 -> 20 m, L+I 34 -> 3.3 m) but 18 of 65 additions still worse; P2.3h/i/j not met, k met.
12. DONE 2026-10-25: noise model v3 (turn-dependent wheel sigma, GPS correlation inflation x7.1): GPS harm halved
   (L+G 7.8 -> 3.9 m) but 18 additions still worse; P2.5a/b/c not met.
13. DONE 2026-10-25: IMU axis check: axes are as assumed (gyro correlations +0.95/+0.99/+1.00); acc_x test
   inconclusive (P2.3m), exploratory 2 s smoothing +0.76. Wheel-vs-IMU disagreement is not an axis bug.
14. DONE 2026-10-26: wheel tilt test: tilt is not the cause (leveled factor changes I+L subsets by < 0.5%; I+W still
   348 m). P2.3n(1) not met, (2)(3) met. Body-frame wheel factor stays.
15. DONE 2026-10-26: IMU noise test (v4: densities while moving, x15): L+I now better than L (1.18 vs 1.93 m);
   I+W 242 -> 162 m; 16 worse additions. P2.4a/b/c met. Remaining harm: wheels, GPS on LiDAR, FOG on LiDAR.
16. DONE 2026-10-27: wheel calibration (v5: per-wheel scales + track width): wheel heading bias was the wheel
   problem (W 111 -> 25 m, LW 18.5 -> 2.55 m, WF 1.85 m). All 31 converge. Remaining harm: GPS (9 of 15
   additions worse), IMU without LiDAR (I+W 127 m). P2.6a met, b/c/d not met.
17. DONE 2026-10-27: step 2, supercomputer kit for the 2.4 tune-session sweep (supercomputer/README.md,
   run_tune.sh, scripts/subsets_run.py); protocol and predictions T1-T5 registered. Not run yet.
18. DONE 2026-10-27: step 3, Phase 2.1 written up in docs/report/report.tex (section 7 "Replication on NCLT",
   abstract, limitations, conclusion; g2o half-angle note). report.pdf rebuilt (7 pages).
19. DONE 2026-10-27: kit completed: position NEES, three weightings (predicted/fixed/identity), smoothness factor only
   without L and I, 2D-GPS fallback rule; local dry run on 2012-04-29 passed (results/dryrun_*). T6, T7 registered.
20. DONE 2026-11-01: laptop tune sweep, 16 L subsets x 3 weightings (results/tune_verdicts.txt): T1, T2, T5 not met;
   T3 would fail, T7 holds so far; T4, T6 partial. Smoke gains did not transfer. Identity NEES unreliable (singular).
21. NEXT (Yassine's choice, 2026-11-01): WAIT for the supercomputer, then `JOBS=32 supercomputer/run_tune.sh` for the 15
   subsets without L. Copy results/*.jsonl and noise_v5_*.json along, so the 16 L subsets are not rerun. No more
   modelling until then. Afterwards: judge T3, T4, T6, T7; the IMU question (helps on one session, hurts on two) is open.
22. 2026-11-14: maintainer posted the ICP-Hessian (J^T J) snippet on #61 and closed the issue (one config for the
   32-beam LiDAR, no tuning). Snippet saved in third_party/retro_slam_icp_hessian/. Experiment H (ICP-Hessian vs
   identity vs W=1e3 in KISS-SLAM, tune sessions only, 3 runs, untuned) DRAFTED in DECISIONS (2026-11-14): gates
   G1-G2, predictions H0-H4, acceptance rule. NOTHING RUN. Waiting for Yassine's OK on the draft and for laptop time
   (Remote Control). Item 21 (supercomputer sweep) is unchanged.
23. DONE 2026-12-18: item 21 run on the cortex VM (ai-lab-0, /data/y.mtibaa/lidar-loop; see DECISIONS 2026-12-17/18):
   15 non-L subsets x 3 weightings x 3 tune sessions. T3, T4, T6 NOT MET, T7 MET (results/tune_verdicts.txt).
   VM velodyne_sync/ folders hold empty name-only files: never run KISS-ICP there. NEXT: Phase 2.5 (January).
All 9 sessions are on disk. Test sessions were run once (2026-10-25); never rerun them for 2.1.

## Facts to remember
- Fusion code runs in phase2_multisensor/.venv (uv Python 3.12.15; gtsam 4.3.0, numpy 2.5.4, scipy 1.18.1,
  pytest 9.1.1; pinned in requirements-fusion.txt). Created 2026-10-25. Tests: `.venv/bin/python -m pytest -q tests`.
- g2o (KISS-SLAM) rotation information weights the half angle: divide by 4 for GTSAM (W=1e3 -> 250).
- KISS-ICP/KISS-SLAM frame k = nclt.lidar_timestamps()[k]; KISS frame = NCLT body/velodyne with diag(1,-1,-1) flip.
- kvh.csv heading is counterclockwise-positive; the reader negates it. Wheel track width 0.6125 m (fitted, frozen).
- LiDAR-to-IMU rotation: sensors.fit_imu_rotation(), ~diag(1,-1,-1) plus 0.7 deg yaw (fitted on 2013-01-10).
- Wheel speeds read ~8% long on 2013-01-10 (scale not calibrated yet).
- Disk: 404 GB free (2026-10-11). velodyne_hits.bin deleted after unpacking (see DECISIONS).
- KISS-ICP nclt loader: data/nclt/<date>/velodyne_sync/<timestamp>.bin and
  data/nclt/ground_truth/groundtruth_<date>.csv; needs scipy (kiss-icp env: installed).
- Sensor files per session: ms25.csv (IMU), kvh.csv (fiber-optic gyro), wheels.csv, odometry_mu/cov.csv
  (wheel odometry + covariance), gps.csv, gps_rtk.csv (excluded: feeds ground truth).
- Use *_kitti.txt with evo; KISS-ICP's TUM timestamps on NCLT are frame indices.
- ~37 frames/s KISS-ICP on NCLT: 2012-01-15 (33.6k scans) ~15 min.
- KISS-SLAM in this machine is the patched one: KS_ODOM_INFO / KS_CLOSURE_INFO env vars, unset = original.
- Experiments H/T use phase2_multisensor/.venv-hessian (scripts/build_hessian_env.sh): KISS_ICP_HESSIAN=0 switches
  the Hessian off, KS_ODOM_INFO=hessian uses it, KS_TIMING=<file.jsonl> times events. Runner: scripts/run_timing.sh.

## Open questions
- Bako Motors role and the 92% figure for the CV (applications, separate).

## For whoever picks this up (Yassine or Claude)
Read README.md, then this file, then the last entries of DECISIONS.md. Phase 1 lives in the repo root.
