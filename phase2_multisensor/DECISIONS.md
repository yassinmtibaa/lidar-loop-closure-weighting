# Decisions and predictions (Phase 2)

## 2026-10-10: project start
- Question and hypothesis as in README.md.
- Primary dataset NCLT, secondary HeLiPR (see DATASETS.md).
- RTK GPS excluded from fusion inputs (feeds ground truth). Camera deferred (size).
- Phase 1 conventions kept: predictions before runs, fixed split, noise bands, test set once.
- Fusion framework for 2.2+: GTSAM (KISS-SLAM cannot fuse non-LiDAR sensors).

## 2026-10-10: Phase 2.0 predictions (fixed before download)
- P2.0a: KISS-ICP runs on an NCLT session via `--dataloader nclt` without code changes.
- P2.0b: the ground-truth CSV can be converted to a format evo reads, and KISS-ICP odometry ATE on a full
  session is under 1% of path length (~55 m on 5.5 km). If it is far larger, suspect frame or timestamp
  alignment before blaming the method.

## 2026-10-10: Phase 2.0 smoke test result (session 2013-01-10)
- P2.0a met: `kiss_icp_pipeline --dataloader nclt` ran unchanged (after `pipx inject kiss-icp scipy`).
  5104 scans, 37 frames/s.
- P2.0b met: ATE 1.926 m on a 1138.8 m ground-truth path = 0.17% (prediction < 1%). Max error 6.55 m.
  Independent check (own Umeyama alignment) reproduces 1.926 m.
- KITTI translation metric 1.874% (KITTI seqs were 0.28-0.82%): HDL-32E is sparser, campus scenes differ.
- Estimated per-frame path is 11.5% longer than ground truth, but the ratio is 1.006 at 5-frame and 1.001
  at 10-frame spacing: per-frame jitter, not a scale error.
- KISS-ICP writes frame indices (dt = 1) as TUM timestamps on NCLT: use the KITTI-format files with evo.
- 325 revisit pairs (< 3 m apart, > 60 s apart, 1-in-10 subsampling) in this short session: loops exist.

## 2026-10-10: NCLT split (fixed before downloading; spans seasons; avoids the two sessions whose
## listed sizes look like typos, 2012-02-04 and 2012-03-31)
- Smoke / development: 2013-01-10
- Tune:     2012-01-15, 2012-04-29, 2012-08-04
- Validate: 2012-05-26, 2012-10-28
- Test (run once at the end): 2012-02-12, 2012-06-15, 2013-04-05
- Download: Velodyne + sensors + ground truth + covariance only (~110 GB Velodyne total). No images.

## 2026-10-10: Phase 2.1 predictions (replicate Phase 1 on NCLT, LiDAR only), fixed before any 2.1 run
- P2.1a: default KISS-SLAM finds closures on every tune session (same campus, many revisits).
- P2.1b: default KISS-SLAM improves ATE vs KISS-ICP on every tune session.
- P2.1c: default KISS-SLAM raises the KITTI translation metric vs KISS-ICP on at least 2 of 3 tune sessions
  (the Phase 1 effect).
- P2.1d (main): rotation weighting W=1e3 (chosen on KITTI, NOT re-tuned) lowers the KITTI translation metric
  vs default KISS-SLAM on the test sessions on average, without raising ATE by more than 10% on any.
- Noise: KISS-SLAM reruns on each tune session (x3) before any comparison.

## 2026-10-11: data download
- velodyne_hits.bin (raw packets, ~21 GB per long session) deleted after unpacking: KISS-ICP reads only
  velodyne_sync/. Re-download a session if per-point timestamps are ever needed (deskew).
- Unpacked so far: 2013-01-10 (5120 scans), 2012-01-15 (33612), 2012-04-29 (12971), 2012-08-04 (24116),
  2012-05-26 (26544), 2012-10-28 (25691). Test sessions still downloading. Disk 404 GB free.
- Tuning runs may start now; validation and test sessions are not run until their phase.

## 2026-10-11: all 9 sessions downloaded and unpacked (2013-04-05: 20901 scans); disk 371 GB free.

## 2026-10-11: KISS-ICP baseline on tune sessions (results/icp_baseline.csv)
| session | path | ATE | ATE % path | RPE100 rmse | KITTI trans |
|---|---|---|---|---|---|
| 2012-01-15 | 7.54 km | 9.85 m | 0.13% | 4.27 m | 1.48% |
| 2012-04-29 | 3.17 km | 4.61 m | 0.15% | 1.82 m | 1.38% |
| 2012-08-04 | 5.47 km | 30.89 m | 0.57% | 2.42 m | 1.74% |
- Local error is ~2x KITTI's (100 m RPE median ~1.8-2.1 m vs ~0.4-1.0 m on KITTI): sparser 32-beam LiDAR.
- RPE100 rmse is tail-driven: 2012-01-15 median 1.89 m but rmse 4.27 m; 2012-08-04 has 4 segments > 5 m and
  max ATE 90 m (one bad stretch, not checked yet). Ground truth has no jumps (max step 0.69 m).

## 2026-10-11: default KISS-SLAM x3 on tune sessions (results/slam_default_r1..3.csv)
| session | ICP ATE | SLAM ATE r1/r2/r3 | ICP KITTI | SLAM KITTI r1/r2/r3 | closures |
|---|---|---|---|---|---|
| 2012-01-15 | 9.85 | 3.08 / 2.61 / 2.32 | 1.482 | 1.397 / 1.397 / 1.395 | 13/13/15 |
| 2012-04-29 | 4.61 | 6.37 / 2.14 / 2.01 | 1.383 | 1.474 / 1.437 / 1.415 | 3/3/3 |
| 2012-08-04 | 30.89 | 3.74 / 2.92 / 5.96 | 1.735 | 1.775 / 1.638 / 1.887 | 6/7/5 |
- P2.1a (closures on every tune session): MET.
- P2.1b (SLAM improves ATE on every tune session): MOSTLY MET, 8 of 9 runs; 2012-04-29 run 1 worse (6.37 vs 4.61).
- P2.1c (SLAM raises KITTI metric on >= 2 of 3): NOT MET. Clear rise only on 2012-04-29 (+2..7%, all 3 runs);
  2012-01-15 improves (-6%, all runs, RPE100 4.27 -> ~2.3 m: closures remove the bad tail);
  2012-08-04 straddles the baseline (1.638..1.887). The KITTI effect does not transfer cleanly to NCLT.
- NOISE is much larger than on KITTI: ATE 2.0-6.4 m on 2012-04-29 with the SAME closure count (3/3/3), KITTI
  metric spread 14% on 2012-08-04. Cause unknown (multi-threaded ICP or closure verification randomness).

## 2026-10-11: comparison rule under this noise (fixed before running W=1e3)
- Every configuration is run 3x on the tune sessions. A difference counts only if the 3-run ranges of the
  two configurations do not overlap; otherwise it is reported as "within noise".
- Prediction for W=1e3 (KITTI's choice, not re-tuned) on tune sessions: KITTI metric range on 2012-04-29 falls
  entirely below default's (1.415-1.474); on the other two, within noise. ATE: within noise or better.

## 2026-10-14: W=1e3 x3 on tune sessions (results/w_rot1e3_r1..3.csv) vs default x3
| session | KITTI % default (3 runs) | KITTI % W=1e3 (3 runs) | ATE default | ATE W=1e3 | verdict (non-overlap rule) |
|---|---|---|---|---|---|
| 2012-01-15 | 1.395-1.397 | 1.373-1.413 | 2.32-3.08 | 2.71-3.08 | within noise |
| 2012-04-29 | 1.415-1.474 | 1.398-1.408 | 2.01-6.37 | 1.74-2.00 | BETTER on both (ranges do not overlap) |
| 2012-08-04 | 1.638-1.887 | 1.666-1.762 | 2.92-5.96 | 2.60-5.42 | within noise |
- Prediction (04-29 KITTI range entirely below default's; others within noise; ATE within noise or better): MET.
- On 04-29 (the session where closures cost local accuracy) W=1e3 recovers ~2/3 of the gap to odometry
  (default mean 1.442%, W mean 1.403%, odometry 1.383%) and removes the 6.37 m ATE outlier.
- Observation (not pre-registered): W=1e3 runs look less spread (04-29 ATE 1.74-2.00 vs 2.01-6.37;
  08-04 KITTI 1.666-1.762 vs 1.638-1.887). 3 runs each is too few to claim it.
- Closure counts unchanged (13-16 / 3 / 6-7).

## 2026-10-14: validation rule and secondary prediction (fixed before validation runs)
- Validation sessions 2012-05-26, 2012-10-28: default x3 and W=1e3 x3 each.
- Pass: on each validation session, W=1e3 is not worse than default beyond noise (ranges overlap or W better)
  on KITTI metric and ATE. Fail on either session -> report, do not re-tune W.
- Secondary (now pre-registered): W=1e3 3-run ATE range is narrower than default's on both validation sessions.

## 2026-10-14: validation results (2012-05-26, 2012-10-28), default x3 vs W=1e3 x3
- 2012-05-26: all 6 runs crashed AFTER writing poses, in KISS-ICP's ground-truth TUM export: the ground-truth CSV
  starts with 2 NaN rows. Metrics computed with scripts/metrics.py (drops NaN frames, 1 frame dropped). The script
  reproduces eval.sh exactly for ATE and the KITTI metric (checked on 3 earlier runs); its RPE100 definition differs
  from evo's, so RPE is not used for 05-26. Accepted closures (from the log): default 10/11/10, W=1e3 10/11/10.
| session | KITTI % default | KITTI % W=1e3 | ATE default | ATE W=1e3 | verdict |
|---|---|---|---|---|---|
| 2012-05-26 | 1.333-1.409 | 1.293-1.352 | 2.39-3.49 | 1.44-2.25 | KITTI within noise (W lower); ATE BETTER (no overlap) |
| 2012-10-28 | 1.369-1.394 | 1.344-1.371 | 1.71-3.12 | 1.70-2.04 | within noise on both (W lower/tighter) |
- Validation rule (W not worse beyond noise on either session): PASSED.
- Secondary (W ATE range narrower than default's on both): MET (05-26 0.81 vs 1.10 m; 10-28 0.34 vs 1.41 m).
- Fix for test: NaN rows removed from groundtruth CSVs of 2012-05-26 (2 rows), 2012-02-12 (1), 2012-06-15 (2);
  originals kept as *.orig_with_nan. Done BEFORE any test run.

## 2026-10-14: test protocol (fixed before running)
- Test sessions 2012-02-12, 2012-06-15, 2013-04-05: default x3 and W=1e3 x3, run once, reported as-is.
- P2.1d (registered 2026-10-10): W=1e3 lowers the KITTI metric vs default on the test sessions on average, without
  raising ATE by more than 10% on any. Evaluated on 3-run means; per-session non-overlap verdicts reported too.

## 2026-10-18: OS upgrade and reproducibility recheck (BEFORE any test run)
- System upgraded to Ubuntu 26.04.1 (system Python 3.14.4, ROS 2 Lyrical). All pipx tools broke (venvs built on 3.12).
- Reinstalled on uv-managed Python 3.12 with the SAME pinned versions: kiss-icp 1.3.0, kiss-slam 0.0.2, evo 1.37.1.
  Patched pipeline.py / slam.py restored from docs/patched_backup/ (copied before reinstall). NumPy now 2.5.4
  (kiss-icp, evo) and 2.2.6 (kiss-slam); previous NumPy versions were not recorded (lesson: record them).
- Check: scripts/check_env.sh. Weighting verified in the output pose graph (rotation info = 1000 in W run, 1 in default).
- Recheck on 2012-05-26, 1 run each, scored with metrics.py (old runs re-scored with the same script: values match the
  table above; old runs dropped 1 NaN GT frame, new runs 0 since the CSV fix):
  | run | ATE m | KITTI % | closures | old 3-run range (ATE / KITTI) | inside? |
  |---|---|---|---|---|---|
  | default | 2.450 | 1.357 | 10 | 2.39-3.49 / 1.333-1.409 | yes / yes |
  | W=1e3 | 2.571 | 1.356 | 11 | 1.44-2.25 / 1.293-1.352 | NO / NO (just above) |
- Reading: one run cannot separate "software change shifted W" from "3 runs underestimated run-to-run noise".
  Either way, the 05-26 verdict "ATE BETTER (no overlap)" no longer holds on the 4 W runs pooled (1.44-2.57 overlaps
  default 2.39-3.49). Treat 05-26 ATE as "within noise" until resolved. Validation rule (W not worse) still passes.
- Plan, fixed now: 2 more runs of each on 05-26 (3 new per condition). Environment accepted as equivalent if, for both
  conditions, the new 3-run range overlaps the old 3-run range on ATE and KITTI. If accepted: report 05-26 with all
  6 runs per condition and proceed to the test sessions on this environment. If not: stop, investigate the NumPy /
  dependency difference (try matching old versions) before any test run. No test run until this is settled.

## 2026-10-18 (later): recheck result -> environment ACCEPTED
- 2 more runs per condition on 2012-05-26 (4 run in parallel; weighting verified in each pose graph).
  | condition | new 3 runs ATE m | new KITTI % | old 3 runs ATE / KITTI | overlap? |
  |---|---|---|---|---|
  | default | 2.450, 3.756, 3.469 | 1.357, 1.422, 1.376 | 2.39-3.49 / 1.333-1.409 | yes / yes |
  | W=1e3 | 2.571, 1.769, 2.586 | 1.356, 1.331, 1.383 | 1.44-2.25 / 1.293-1.352 | yes / yes |
- Rule (fixed before these runs): overlap on both metrics for both conditions -> ACCEPTED. Test sessions run on the
  new environment.
- 2012-05-26 now reported on all 6 runs per condition:
  default ATE 2.39-3.76 (mean 3.17), KITTI 1.333-1.422 (mean 1.377);
  W=1e3  ATE 1.44-2.59 (mean 2.13), KITTI 1.293-1.383 (mean 1.343).
  Verdict changes from "ATE BETTER (no overlap)" to "within noise by the non-overlap rule; W mean ATE 33% lower,
  W lower on KITTI mean". Earlier claim retracted. Lesson: 3 runs underestimated KISS-SLAM's run-to-run spread on NCLT.
- Consequence for the test protocol: keep 3 runs per condition as registered (P2.1d is on means), but report the
  6-run 05-26 spread alongside as the noise reference.

## 2026-10-25: TEST result (2012-02-12, 2012-06-15, 2013-04-05), default x3 vs W=1e3 x3, run once -> P2.1d NOT MET
- Run once, no re-tuning, on the accepted 2026-10-18 environment (check_env.sh --smoke passed before the runs).
  6 runs in parallel per round, 3 rounds (scripts/run_test_once.sh). Weighting verified in every pose graph
  (rotation info 1000 in all 9 W runs, 1 in all 9 default runs). No crashes, no NaN frames dropped.
  Scored by scripts/summarize_test.py (metrics.py) -> results/test_summary.txt; eval.sh CSVs in results/*_test.csv.
| session | KITTI % default | KITTI % W=1e3 | ATE m default | ATE m W=1e3 | ATE mean change | closures d / W |
|---|---|---|---|---|---|---|
| 2012-02-12 | 1.609-1.715 (1.658) | 1.563-1.601 (1.580) | 2.870-3.605 (3.257) | 3.044-3.797 (3.308) | +1.6% | 8/8/8 / 8/8/8 |
| 2012-06-15 | 1.239-1.266 (1.250) | 1.196-1.253 (1.232) | 2.026-2.047 (2.033) | 2.064-2.565 (2.336) | +14.9% | 1/1/1 / 1/1/1 |
| 2013-04-05 | 2.089-2.130 (2.113) | 1.775-2.431 (2.006) | 9.192-9.784 (9.568) | 4.919-14.368 (8.340) | -12.8% | 4/4/3 / 4/4/2 |
- P2.1d part 1 (KITTI metric lower on average): yes, 1.674% -> 1.606% (-4.0%); W mean lower on all 3 sessions.
- P2.1d part 2 (no session with ATE mean raised > 10%): FAILS on 2012-06-15 (+14.9%). => P2.1d NOT MET.
- Non-overlap verdicts: 02-12 KITTI W BETTER, ATE within noise; 06-15 ATE W WORSE (W min 2.064 > default max 2.047),
  KITTI within noise; 04-05 both within noise.
- Honest reading:
  - The 06-15 ATE failure is real by the rule but small in absolute terms (+0.30 m mean; the non-overlap margin is
    0.017 m). Default happened to be very repeatable there (spread 0.02 m, 1 closure); the 6-run 05-26 noise reference
    spread is ~1.4 m. It still counts: the rule was fixed in advance and is not relaxed afterwards.
  - The validation observation "W runs are tighter" does NOT hold on test: on 04-05 W is far MORE spread (ATE
    4.9-14.4 m, KITTI 1.775-2.431%); W r1 is worse than every default run on both metrics, r2/r3 better than every
    default run. The -12.8% ATE mean there rests on 2 of 3 runs and is within noise.
  - The KITTI-metric gain is consistent in sign (3/3 sessions) but small (-1.4 to -5.1%) and beyond noise on 1 of 3.
  - Conclusion: rotation weighting W=1e3 chosen on KITTI does not transfer to NCLT as a reliable improvement.
    It does not clearly hurt local accuracy and may help it slightly; it does not reliably keep global accuracy.
    Not to be claimed as an improvement on NCLT.
- Not explored (would be post-hoc): why 04-05 W r1 diverged (same 4 closures as r2); a W below 1e3; more runs.

## 2026-10-25: Phase 2.2 start (GTSAM backbone + NCLT sensor readers). Fixed BEFORE any GTSAM run.
- Scope agreed with Yassine: (a) GTSAM pose graph taking KISS-ICP odometry + loop-closure factors, checked against the
  identity-weighting KISS-SLAM baseline on the TUNE sessions only; (b) readers for IMU, FOG, wheels, standard GPS
  (RTK stays excluded), wheels + FOG first, unit-tested on the smoke session 2013-01-10. Test sessions are spent:
  never used in 2.2. No full sweeps here (supercomputer).
- Environment: separate uv venv `phase2_multisensor/.venv` (uv Python 3.12.15): gtsam 4.3.0, numpy 2.5.4,
  scipy 1.18.1, pytest 9.1.1. The KISS tools (pipx venvs) are untouched.
- What KISS-SLAM outputs (read from its code, kiss_slam 0.0.2): stage 1 = keypose graph (one node per ~100 m local
  map, odometry factor per local map, closure factors, node 0 fixed), written to local_maps/local_map_graph.g2o with
  the final keyposes. Stage 2 = per-frame graph: per-frame odometry factors, and in each local map the last frame is
  held fixed at (optimized keypose x local end pose); written to trajectory.g2o (vertices = the output poses, equal to
  <seq>_poses.npy to 5e-4, the g2o text precision). Edge convention checked: measurement = inv(T_i) T_j.
  Information order in g2o is (translation, rotation); GTSAM Pose3 tangent order is (rotation, translation).
- Reproduction check: GTSAM rebuilds both stages from the factors in those two g2o files (no new KISS-SLAM runs, no
  new closure detection) for the 9 existing default runs (identity weights) on the 3 tune sessions, plus the 9 existing
  W=1e3 runs (rotation information 1000 on odometry), which also checks the information-order permutation.
  Stage 1: Levenberg-Marquardt from the odometry-chain initial guess (not from KISS-SLAM's answer).
- Acceptance (each of the 18 graphs, fixed now; tolerances are not widened afterwards):
  - A1: stage-1 keyposes vs KISS-SLAM's final keyposes: max translation difference < 0.10 m and max rotation
    difference < 0.1 deg.
  - A2: final per-frame trajectory scored with the same code as metrics.py: |ATE difference| < 0.02 m and
    |KITTI-metric difference| < 0.002 percentage points vs KISS-SLAM's own output. For scale: the smallest 3-run
    spread on tune sessions is 0.76 m ATE (default, 2012-01-15) and 0.002 pp KITTI (same session).
  - Determinism: two GTSAM runs on the same graph agree to < 1e-9 m.
  - Pass = all 18 meet A1 and A2. Any failure is reported with its cause (iterations, local minimum, conventions).
- P2.2c (secondary): the odometry-only chain (each default run's per-frame odometry, no closures) has a KITTI metric
  within 5% of the KISS-ICP baseline on each tune session, for all 3 runs. ATE is reported without a prediction
  (one bad stretch drives 2012-08-04's 30.9 m).
- Sensor readers, all developed and checked on 2013-01-10 only. Predictions:
  - P2.2d: wheel speed + FOG heading 2D dead reckoning on 2013-01-10 has 2D ATE (SE2-aligned) under 5% of the
    ground-truth path (1138.8 m), i.e. < 57 m.
  - P2.2e: wheel-only dead reckoning (heading from differential wheel speed) is at least 3x worse in 2D ATE than
    wheels + FOG. Its track width is fitted on 2013-01-10 against FOG yaw rate (in-sample; frozen afterwards and
    written here when fitted).

## 2026-10-25: Phase 2.2 GTSAM reproduction result (tune sessions only) -> PASSED after a convention fix
- scripts/gtsam_reproduce.py -> results/gtsam_reproduction.csv / .txt, results/gtsam_odom_chain.csv.
- First attempt FAILED A1 on most graphs: the g2o information matrix was only permuted (t,R) -> (R,t). Keyposes then
  differed by up to 3.35 m (2012-04-29 default r1) and ATE by up to 1.04 m. Diagnosis: GTSAM reached the same minimum
  from the odometry guess and from KISS-SLAM's answer, with a LOWER cost than KISS-SLAM's answer, so KISS-SLAM was
  minimizing a different cost, not stopping early. Cause: KISS-SLAM's C++ uses g2o EdgeSE3 (symbols checked in
  kiss_slam_pybind.so), whose rotation error is the quaternion vector part (~angle/2), while GTSAM's BetweenFactor
  uses the angle. Fix: rotation information x 1/4 (cross terms x 1/2) when converting g2o information
  (fusion/graph.py, info_g2o_to_gtsam). The permute-only results stay in the CSV (mapping=permute_only):
  A1 6/18, A2 8/18. Tolerances were not changed.
- With the conversion (mapping=quaternion), all 18 graphs (9 default + 9 W=1e3):
  | check | worst over 18 graphs | tolerance | result |
  |---|---|---|---|
  | A1 keypose translation | 0.0096 m | 0.10 m | 18/18 |
  | A1 keypose rotation | 0.0026 deg | 0.1 deg | 18/18 |
  | A2 ATE difference | 0.0011 m | 0.02 m | 18/18 |
  | A2 KITTI-metric difference | 0.00005 pp | 0.002 pp | 18/18 |
  | any frame, position difference | 0.0103 m | (reported) | |
  | determinism (two GTSAM runs) | 0 m | 1e-9 m | met |
- Meaning: given KISS-SLAM's own odometry and closure factors, the GTSAM backbone reproduces its trajectories and
  metrics far below run-to-run noise. Closure DETECTION is still KISS-SLAM's; 2.2 does not replace it.
- Lesson for later phases: any covariance fed to GTSAM is on the angle (radians), not g2o's half-angle. The W=1e3
  rotation information from Phase 1 equals 250 in GTSAM's convention.
- P2.2c (odometry chain KITTI within 5% of KISS-ICP on each tune session): NOT MET, 6/9 runs.
  2012-01-15 and 2012-04-29 met in all runs (-4.2% to +0.5%); 2012-08-04 failed in all 3 runs: chain KITTI
  1.959 / 1.619 / 2.061 % vs KISS-ICP 1.735 % (+12.9 / -6.7 / +18.8 %). Chain ATE 08-04: 15.4 / 21.4 / 13.6 m vs
  KISS-ICP 30.9 m.
  Observation (not pre-registered, not a claim): on 2012-08-04 KISS-SLAM's own odometry differs a lot from run to run,
  so part of KISS-SLAM's run-to-run spread there comes from odometry, not only from closures; the final SLAM KITTI
  order of the 3 runs (r2 < r1 < r3) matches the chain's. Checking this would need its own pre-registered test.

## 2026-10-25: sensor-reader conventions found on 2013-01-10 (before evaluating P2.2d / P2.2e)
- kvh.csv heading is counterclockwise-positive: its increments correlate -0.999 with ground-truth yaw. The reader
  negates it so FOG heading, ground-truth yaw and the z-down body frame agree (heading grows turning right).
- Ground truth is NED-like: direction of motion atan2(dy, dx) matches ground-truth yaw (median offset -0.001 rad).
- Wheel track width fitted against FOG yaw rate (samples moving > 0.2 m/s): b = 0.6125 m. FROZEN for P2.2e and later.
- Seen while checking units (before P2.2d was evaluated): wheel-integrated distance 1233.6 m vs ground-truth path
  1138.8 m, i.e. wheel speeds read ~8% high on this session. Not corrected (P2.2d is evaluated as registered);
  a wheel scale factor is a Phase 2.3 calibration question.
- IMU (ms25) at rest: |acc| = 9.805 m/s^2, gyro mean < 0.004 rad/s per axis (first 30 samples).
- GPS (gps.csv): mode 2 (2940 rows) or 3 (4246 rows); num_sats is always 0 on this session (unused); one 39.6 s gap.

## 2026-10-25: L+I end to end on the smoke session (fixed BEFORE the first L+I run)
- Yassine asked to continue and push straight to master. Smoke session 2013-01-10 only (not in the split).
- LiDAR-to-IMU rotation estimated on 2013-01-10 (in-sample): 1 s LiDAR rotations (KISS-ICP smoke run) vs gyro
  integration (bias = mean of the first second at rest), 734 windows turning > 0.05 rad, Kabsch fit.
  R_LI ~ diag(1, -1, -1) (the KISS flip) with a 0.7 deg yaw and 0.2 deg pitch offset; median residual 0.019 rad on
  windows averaging 0.17 rad. Lever arm ignored (slow platform). Frozen for the L+I runs.
- Graph: one Pose3 + velocity per LiDAR frame (5104 frames), per-frame KISS-ICP odometry as BetweenFactorPose3,
  IMU preintegration (ImuFactor) between consecutive frames, bias with a random-walk factor between frames, gravity-
  aligned start (roll/pitch from the accelerometer at rest), zero-velocity and bias priors at the start. Noise values
  are placeholders (LiDAR 0.002 rad / 0.02 m per frame; IMU as in sensors.imu_params), NOT tuned on the outcome.
- P2.2f: (1) L+I runs end to end with finite output for every frame; (2) its KITTI metric is within +-10% of L-only
  (the KISS-ICP smoke run, 1.874%). No improvement is predicted or claimed: noise values are placeholders.
  L-only through the same GTSAM graph (IMU factors switched off) must equal the KISS-ICP trajectory (< 1 mm).

## 2026-10-25: L+I smoke result (scripts/li_smoke.py -> results/li_smoke_2013-01-10.txt) -> P2.2f MET
| run | ATE m | RPE100 m | KITTI % |
|---|---|---|---|
| KISS-ICP (input) | 1.926 | | 1.874 |
| L-only through GTSAM | 1.926 | 2.539 | 1.874 |
| L+I | 1.630 | 2.018 | 1.983 |
- L-only through GTSAM equals KISS-ICP to 4e-12 m. L+I runs end to end, all frames finite. KITTI +5.8% (within the
  +-10% band); ATE -15%, RPE100 -21%. 16 s for 5104 frames, batch.
- Reading: the exit criterion "L+I runs end to end" is met. The metric changes are NOT a result: one session,
  one KISS-ICP input run, placeholder noise, in-sample R_LI, and they point in opposite directions (ATE and RPE
  better, KITTI worse). GTSAM is deterministic, so the 3-run rule applies once there are 3 KISS-ICP inputs to compare.
- preintegrate() now uses zero-order hold over [t0, t1) (the first version skipped the gap before the first sample).

## 2026-10-25: Phase 2.3 on the smoke session (fixed BEFORE any subset run)
- Yassine said start 2.3. Everything below runs on 2013-01-10 only (development session, not in the split). Tune-
  session sweeps (2.4) wait for the supercomputer. Nothing here is a headline result: one session, noise estimated
  on the same session.
- Inputs: 3 new KISS-ICP runs on 2013-01-10 in the current environment (icp_smoke_r1..r3; the 2026-10-10 smoke run
  predates the OS upgrade and is not used). GTSAM is deterministic, so the 3 inputs give the noise band.
- Graph (scripts/subsets_smoke.py): one node per LiDAR frame time, NCLT body frame (x fwd, y right, z down), NED
  navigation frame. Factors per sensor: L = KISS-ICP per-frame odometry rotated into the body frame with R_LI;
  I = ImuFactor + bias random walk; W = planar between factor from wheels only (heading from the wheel speed
  difference, track width 0.6125 m); F = relative-yaw factor; G = GPSFactor at the node nearest the fix (< 50 ms),
  local NED from the first 3D fix. Always present in every subset: a very weak smoothness factor between consecutive
  nodes (1 rad, 10 m per frame) so subsets that do not observe some axes stay solvable, and a prior on the first
  node (identity; roll/pitch from the accelerometer when I is in the subset; yaw and position free when G is in it).
- Noise: one value per sensor, estimated on 2013-01-10 against ground truth (robust sigma = 1.4826 x MAD of per-frame
  residuals); IMU densities from the first second at rest; GPS per fix mode. Written to results/noise_2013-01-10.txt
  and frozen for all subsets. Wheel scale (~8% long) NOT corrected.
- Metrics: ATE (SE3-aligned), RPE100 and KITTI metric against ground truth body poses at the frame times (metrics.py).
- Comparison rule (as Phase 1/2.1): "S+x worse than S" only if the 3-run ATE ranges do not overlap (min of S+x > max
  of S); "better" symmetrically; else within noise.
- Predictions:
  - P2.3a: all 31 subsets run end to end with finite poses for all 3 inputs.
  - P2.3b: subsets without a direct translation source (I, F, I+F) have ATE > 5% of path (57 m): they cannot
    localize. Reported, not dropped.
  - P2.3c: adding G never makes a subset worse (non-overlap rule), over the 15 pairs S -> S+G with S non-empty.
  - P2.3d: adding a sensor is NOT always harmless: at least one of the 75 additions S -> S+x (S non-empty) is worse
    by the non-overlap rule. (Single fixed noise per sensor, biased wheels: the project hypothesis says this happens.)

## 2026-10-25: Phase 2.3 smoke, facts found AFTER the noise step and BEFORE any subset run
- The 3 new KISS-ICP smoke runs are bit-identical (ATE 1.926369 m, KITTI 1.874% each, same as 2026-10-10).
  KISS-ICP is deterministic here; the KISS-SLAM run-to-run noise in 2.1 must come from the SLAM side (closures).
  So the 3-run noise band on the smoke session is ZERO and the non-overlap rule would count any difference.
  Rule amended now, before any subset is run: "worse"/"better" needs non-overlapping ranges AND a mean ATE change
  of more than 5%. P2.3c and P2.3d are judged with the amended rule; the plain non-overlap count is reported too.
- Noise estimated (results/noise_2013-01-10.txt): L per frame 0.012 rad yaw, 0.07 m x; W 0.0076 m x, 0.0071 rad
  yaw; F 0.0011 rad yaw; G 3D fixes 2.8 / 2.6 / 4.6 m (N/E/D), 2D fixes 3.4 / 6.6 m; IMU 0.0008 (acc) and
  0.0008 (gyro) densities at rest.
- Finding: the LiDAR per-frame error is pose JITTER, not drift: lag-1 autocorrelation of the yaw residual -0.69
  (x: -0.74); the yaw error summed over 10 frames has the same spread as over 1 frame (0.012 rad), over 50 frames
  0.018. A white-noise per-frame sigma therefore overstates LiDAR drift by ~10x per second and will underweight
  LiDAR against FOG and wheels. Kept as registered (one robust per-frame sigma); this is the kind of error the
  Phase 2.5 covariance prediction has to model (correlated errors, or factors over longer intervals).

## 2026-10-25: Phase 2.3 smoke result (results/subsets_smoke_2013-01-10.csv, subsets_verdicts_2013-01-10.txt)
- First pass INVALID: LM stopped at 50 iterations far from the optimum on several subsets (e.g. W+F 131 m at 50
  iterations vs 20.1 m converged from two different starts). Kept as subsets_smoke_2013-01-10_lm50_unconverged.csv.
  Fix (solver only, noise and predictions unchanged): each step is initialized at the local optimum of that step's
  L/W/F factors, LM up to 500 iterations, convergence recorded per run.
- Second pass: all 31 subsets x 3 inputs finite; 16/31 converged. NOT converged in 500 iterations: I, IF, IG, IW, LI,
  WG, IFG, IWF, IWG, LIF, LIW, WFG, IWFG, LIWF, LIWG (most subsets with the IMU). Their numbers are reported in the CSV
  but not judged. Every L subset gave identical results on the 3 inputs (KISS-ICP is deterministic here).
| subset | ATE m | KITTI % | | subset | ATE m | KITTI % |
|---|---|---|---|---|---|---|
| L | 1.93 | 1.56 | | LG | 10.62 | 10.10 |
| W | 112.6 | 75.0 | | LFG | 10.14 | 9.39 |
| F | 143.3 | 56.2 | | LWG | 10.41 | 31.72 |
| G | 11.98 | 72.37 | | LWF | 21.28 | 7.60 |
| LF | 3.70 | 2.07 | | LWFG | 10.07 | 18.49 |
| LW | 131.6 | 77.3 | | LIG | 9.51 | 5.70 |
| WF | 20.10 | 7.88 | | LIFG | 9.13 | 4.34 |
| FG | 11.98 | 12.94 | | LIWFG | 6.70 | 6.37 |
  (KITTI % here is against ground-truth body poses, so L reads 1.56, not KISS-ICP's 1.87 in its own frame.)
- P2.3a (all finite): MET. Convergence was not part of P2.3a; 15/31 did not converge, reported above.
- P2.3b (I, F, I+F cannot localize, ATE > 57 m): MET for all three (143 m each; I and IF did not converge).
- P2.3c (adding G never worse): NOT MET. Worse on 2 of the 5 decided pairs: L -> LG (1.93 -> 10.62 m) and
  LF -> LFG (3.70 -> 10.14 m); 10 of 15 pairs undecided (no convergence).
- P2.3d (some addition worse): MET. 7 of 26 decided additions are worse, 13 better, 6 within (49 undecided).
  Worse: L+F, L+G, LF+G, L+W, LF+W, W+L, WF+L. The worst: L -> L+W, 1.93 -> 131.6 m.
- Reading (one session, noise estimated in-sample, one fixed sigma per sensor):
  - The harm comes from the weights. The per-frame LiDAR sigma is ~10x too pessimistic about drift because its
    error is jitter (see the entry above), so wheels (biased 8% long, heading from the wheel difference) and FOG take
    over heading and translation. Adding them to L then replaces a good estimate with a worse one. GPS (2.6-4.6 m
    sigmas, correlated errors) likewise pulls a 1.9 m-ATE LiDAR trajectory towards its own ~10 m error.
  - This matches the project hypothesis (fixed weights can make an added sensor harmful) but does not test it:
    the weights here are miscalibrated in a known direction, not "physically sensible". It motivates 2.5.
  - W + L worse than W alone (112.6 -> 131.6 m) is not explained yet; not investigated (would be post hoc).
- Open problems before 2.4: (1) a solver that converges with the IMU (iSAM2, keyframes, or better velocity/bias
  start); (2) a LiDAR noise model for correlated per-frame error (e.g. factors over 1 s instead of per frame).
  Both need their own predictions before use. The 2.3 exit criterion "noise band per subset" is only partly met:
  on the smoke session the band is zero (deterministic inputs); tune sessions need KISS-SLAM inputs or a sweep.

## 2026-10-25: Phase 2.3 smoke, IMU convergence fix (fixed BEFORE re-running the subsets)
- Yassine: go on with the next step (the IMU convergence fix, recommended).
- Diagnosis on L+I: LM drops the cost 1e6x in 3 iterations, then creeps (relative decrease ~1e-5 per iteration,
  lambda stuck at 0.1) for hundreds of iterations. Gauss-Newton and Dogleg throw "indeterminate linear system"
  near the last velocities: the graph is badly conditioned, mixing 1e-6 sigmas (first-node prior) with 1e3 sigmas
  ("loose" axes), a 1e9 ratio. On W+G, Dogleg reaches cost 37.6 where LM stops at 2662 after 500 iterations.
- Fix (numerical only; sensor noise unchanged): first-node position prior with G 1e3 -> 100 m; other loose axes 1e3 -> 10 (rad or m per frame; the always-on smoothness
  factor already bounds those axes at 1 rad / 10 m); first-node prior 1e-6 -> 1e-3. Solver: Dogleg first, LM if
  Dogleg throws; 500 iterations, relative tolerance 1e-8, as before.
- Predictions:
  - P2.3e: at least 12 of the 15 non-converged subsets converge.
  - P2.3f (the fix must not change the answer where there was one): every subset that converged before changes ATE
    by less than 1%. If one changes by more, the earlier converged numbers were not optima either, and all verdicts
    use the new numbers.
- P2.3c and P2.3d are then re-judged on all decided pairs with the same amended rule; earlier verdicts stay in the
  record.

## 2026-10-25: result of the conditioning fix -> P2.3e NOT MET, P2.3f NOT MET; second fix registered
- Re-run (superseded by the QR pass below; kept as
  subsets_smoke_2013-01-10_pass3.csv): 0 of the 15 subsets converged (P2.3e NOT MET). Dogleg still threw
  "indeterminate" on every IMU subset and fell back to LM, which crept to 500 iterations as before.
- P2.3f NOT MET: G (-1.9%), FG (-2.1%), LWG (+2.4%) moved by more than 1%; others < 0.5%. W+G, which had not
  converged, moved from 43.1 to 12.8 m (Dogleg). So "loose" sigmas and the G start prior are not purely numerical.
- Diagnosis after: Dogleg with a QR linear solver (instead of Cholesky) converges on L+I in 18 iterations to a LOWER
  cost (35028.4 vs LM's 35030.6 after 500 iterations) with ATE 33.6 m instead of 1.71 m. So LM's L+I answer was
  not the optimum: it was stuck near its LiDAR start. With these noise values the optimum lets the trajectory bend
  for almost no cost (LiDAR per-frame sigmas are large, see the jitter entry; the gyro bias can walk). Earlier L+I
  numbers (including li_smoke's, with different placeholder noise) say nothing about the optimum of this model.
- Second fix, fixed now before re-running: Dogleg with MULTIFRONTAL_QR for every subset (LM + QR as fallback),
  everything else as in the conditioning fix. Prediction P2.3g: at least 12 of the 15 converge. P2.3c/d are then
  judged on this pass. No further solver changes in this session whatever the outcome.

## 2026-10-25: QR-solver pass (final for this session) -> P2.3g MET; verdicts re-judged
- results/subsets_smoke_2013-01-10.csv, subsets_verdicts_2013-01-10.txt (earlier passes: *_lm50_unconverged,
  *_pass2, *_pass3). 28/31 converge; 12 of the 15 earlier non-converged subsets now converge (P2.3g: MET, exactly at
  the bar). Still not converged: WG, WFG, LIWG (500 iterations).
| subset | ATE m | KITTI % | | subset | ATE m | KITTI % |
|---|---|---|---|---|---|---|
| L | 1.92 | 1.57 | | LI | 33.64 | 7.19 |
| LF | 3.70 | 2.07 | | LIF | 1.98 | 1.71 |
| LG | 10.57 | 10.05 | | LIG | 9.53 | 5.69 |
| LW | 131.6 | 77.3 | | LIW | 124.2 | 76.1 |
| LFG | 10.13 | 9.52 | | LIFG | 9.13 | 4.36 |
| WF | 20.10 | 7.88 | | LIWF | 25.36 | 10.20 |
| G | 11.76 | 71.92 | | LIWFG | 6.73 | 6.40 |
- P2.3a MET (all finite). P2.3b MET (I 141.4, F 143.3, I+F 141.8 m; all converged now).
- P2.3c NOT MET: adding G is worse on 3 of 12 decided pairs (L, LF, LIF -> +G), better on 9, 3 undecided.
- P2.3d MET: 19 of 61 decided additions are worse, 34 better, 8 within, 14 undecided. Adding W is worse in 7 of 12
  decided pairs, adding I in 6 of 12.
- Reading: with ONE fixed sigma per sensor, estimated honestly against ground truth on this session, adding a sensor
  is often harmful, and no subset beats LiDAR alone (1.92 m); the closest is L+I+F (1.98 m). Main causes, both inferred, not tested: (1) the LiDAR per-frame sigma
  ignores that its error is jitter, so LiDAR is underweighted; (2) the wheel factor carries an uncorrected ~8% scale
  error and a wheel-difference heading. L+I alone is now 33.6 m: at its optimum the IMU's gyro bias walk plus the
  weak LiDAR weight let heading drift. This is a single session with in-sample noise: it motivates 2.5 (modelled,
  per-constraint covariances), it does not test the hypothesis.
- Stopped here as registered (no more solver changes this session).

## 2026-10-25: noise model v2 (drift-equivalent sigmas + wheel scale), fixed BEFORE any v2 run
- Yassine: go on (LiDAR noise model and wheel calibration). Smoke session only, in-sample, same solver
  (Dogleg + QR, 500 iterations), same graph, same comparison rule. Results go to *_v2 files; v1 stays.
- Wheel scale: one factor s on both wheel speeds = median over frames moving > 0.2 m of (ground-truth distance /
  wheel distance). Applied to the W factor; then W noise is re-estimated.
- Drift-equivalent sigmas for the relative sensors (L, W, F): residuals are composed over non-overlapping windows of
  N = 50 frames (10 s at the 5 Hz frame rate) and the per-frame sigma is robust_sigma(window residual) / sqrt(50).
  This weights each sensor by how fast its error accumulates, not by its frame-to-frame jitter. N = 50 is chosen
  now, not tuned. GPS and IMU noise unchanged.
- Predictions (v2 vs v1 on the smoke session):
  - P2.3h: L -> L+W is no longer worse (within or better).
  - P2.3i: fewer than 10 decided additions are worse (v1: 19 of 61).
  - P2.3j: L+I ATE is within 10% of L alone (v1: 33.6 vs 1.92 m).
  - P2.3k: L -> L+G is still worse (GPS noise unchanged, its ~5 m errors are larger than LiDAR's 1.9 m ATE).

## 2026-10-25: noise model v2 result (results/*_v2.*) -> P2.3h, P2.3i, P2.3j NOT MET; P2.3k MET
- Estimated (noise_2013-01-10_v2.txt): wheel scale 0.925 (wheels read 8.1% long). Drift-equivalent per-frame
  sigmas: L yaw 0.0026 rad (v1 0.012), L x/y 0.017/0.028 m (v1 0.070/0.048); W x 0.026 m, yaw 0.015 rad; F yaw
  0.0020 rad (v1 0.0011). LiDAR now weighs ~20x more relative to its v1 weight.
- 30/31 converge (only WG does not).
| subset | ATE v1 | ATE v2 | | subset | ATE v1 | ATE v2 |
|---|---|---|---|---|---|---|
| L | 1.92 | 1.93 | | LIF | 1.98 | 1.81 |
| LW | 131.6 | 20.07 | | LIG | 9.53 | 7.00 |
| LI | 33.64 | 3.27 | | LWF | 21.28 | 9.14 |
| LF | 3.70 | 2.62 | | LIWF | 25.36 | 8.62 |
| LG | 10.57 | 7.82 | | LIWFG | 6.73 | 6.69 |
| WF | 20.10 | 12.19 | | IWF | 177.6 | 205.4 |
  (L moved 1.919 -> 1.926 because Dogleg stops at a slightly different point; both converged.)
- P2.3h NOT MET: L -> L+W still worse (1.93 -> 20.07 m), though 6.6x less harmful than v1.
- P2.3i NOT MET: 18 of 65 decided additions worse (v1: 19 of 61); 38 better, 14 within.
- P2.3j NOT MET: L+I 3.27 m vs L 1.93 m (+70%), though 10x better than v1.
- P2.3k MET: L -> L+G still worse (1.93 -> 7.82 m).
- Not pre-registered, observed: adding L never makes a subset worse in v2 (14 better, 1 undecided); L+I+F (1.81 m)
  is the first subset below L alone (1.93 m), by 6%, one session, in-sample noise: not a claim.
- Reading: weighting by drift instead of jitter cut most of the damage (L+W 131 -> 20 m, L+I 34 -> 3.3 m) but did not
  make added sensors harmless. One sigma per sensor still cannot express what remains: wheels lose heading on turns
  and slip (W alone 111 m even after scaling), GPS errors are correlated over minutes, and the IMU bias walk is a
  placeholder. Per-constraint covariance (2.5) is the next tool; the IMU bias walk and GPS correlation are open
  noise-model questions to register before any tune-session run.

## 2026-10-25: noise model v3 = first per-measurement noise (2.5 preview), fixed BEFORE any v3 run
- Yassine: do the recommendation (per-measurement noise on the smoke session). Smoke only, in-sample: ground truth
  is used to FIT the model's few parameters, never at run time. Same graph, solver and rule as v2; *_v3 files.
- Built on v2 (wheel scale 0.925, drift-equivalent L and F sigmas, IMU unchanged). Two changes:
  - W, per frame: sigma_k = s * (a + b * u_k) for each W component, u_k = |wheel-derived yaw change| in the frame
    (the wheel factor's own data, so W-only subsets can use it). a, b: least-squares line through the per-frame
    robust residual sigma in 5 quantile bins of u; s rescales so the median frame keeps its v2 drift-equivalent sigma.
  - G, per fix: sigmas x sqrt(max(1, tau * rate)), tau = first lag (s) where the autocorrelation of the 3D-fix
    residual drops below 1/e, rate = fixes per second. Correlated fixes then count as fewer independent ones.
- No NEES yet (needs marginal covariances on 5104 nodes; deferred to tune-session runs).
- Predictions (v3 vs v2):
  - P2.5a: L -> L+W is no longer worse.
  - P2.5b: L -> L+G is no longer worse.
  - P2.5c: fewer than 10 decided additions are worse (v2: 18 of 65).

## 2026-10-25: noise model v3 result (results/*_v3.*) -> P2.5a, P2.5b, P2.5c NOT MET
- Fitted (noise_2013-01-10_v3.txt): W sigmas grow with the wheel-derived turn (per-frame yaw sigma 0.012-0.039 rad,
  x 0.022-0.053 m); GPS 3D-fix residual correlation time 16 s at 3.2 fixes/s -> GPS sigmas x7.1.
- 30/31 converge (IWG does not).
| subset | ATE v2 | ATE v3 | | subset | ATE v2 | ATE v3 |
|---|---|---|---|---|---|---|
| L | 1.93 | 1.93 | | LIG | 7.00 | 3.51 |
| LW | 20.07 | 18.54 | | LIFG | 6.84 | 3.31 |
| LG | 7.82 | 3.89 | | LIWG | 6.85 | 3.60 |
| LFG | 7.57 | 4.01 | | LIWFG | 6.69 | 3.39 |
| IWFG | 10.46 | 5.55 | | IW | 227.7 | 242.2 |
- P2.5a NOT MET: L -> L+W still worse (18.5 m). The turn-dependent wheel sigma barely changed anything.
- P2.5b NOT MET: L -> L+G still worse (3.89 m), but GPS harm halved in every L subset (e.g. LG 7.8 -> 3.9 m).
- P2.5c NOT MET: 18 of 65 decided additions worse (same count as v2); 40 better (v2 38).
- Reading: modelling GPS correlation is the one change here that clearly helped. Wheels remain harmful with any of
  the three models; adding W to I is the worst case (I+W 242 m, worse than either alone), which looks less like
  noise weighting and more like a disagreement between the IMU and wheel factors.
- Open check, NOT concluded: IMU acc_x correlates -0.75 with wheel-derived forward acceleration, where +1 would be
  expected for an x-forward IMU; gyro_z correlates +0.99 with the FOG rate and acc_y +0.15 with v x yaw rate (both
  as expected). The Segway pitches when it accelerates, which could explain acc_x, or the IMU x axis could be
  reversed. To be settled with a registered test before more fusion runs that use I with W.

## 2026-10-25: IMU axis test (fixed BEFORE running it)
- Yassine: do the recommended check. Smoke session only.
- Test: predict the IMU's specific force from ground truth, f = R_gt^T (a_gt - g), with a_gt the second derivative
  of ground-truth position (NED, smoothed over 0.5 s), g = (0, 0, 9.81) and R_gt the ground-truth attitude, so
  Segway pitch is included. Also predict the angular rate from ground-truth attitude. Correlate each predicted axis
  with the measured ms25 axis (same smoothing), over the whole session.
- P2.3m: the IMU is x-forward as assumed: corr(acc_x, f_x) > +0.5 and corr(gyro_z, w_z) > +0.5.
  If corr(acc_x, f_x) < -0.5 the x axis is reversed (then y too, since gyro_z is fine): the reader is fixed and the
  I subsets of noise model v3 are re-run with the same predictions as v3. Between -0.5 and 0.5: inconclusive,
  nothing changes.

## 2026-10-25: IMU axis test result (results/imu_axis_check_2013-01-10.txt) -> P2.3m INCONCLUSIVE on acc_x;
## axes as assumed, no reader change
- Registered test (0.5 s smoothing): gyro vs ground-truth rate x +0.946, y +0.993, z +0.997 (all three axes match
  an x-forward, y-right, z-down frame; a reversed x would also flip y and give negative x/y rate correlations).
  acc vs predicted specific force: x +0.067, y +0.692, z -0.041. acc_x is between -0.5 and +0.5: INCONCLUSIVE by the
  rule, so nothing changes. Cause: ground-truth position differentiated twice is too noisy at 0.5 s (predicted
  forward-acceleration std 87 m/s^2).
- Exploratory, not registered: with 2 s smoothing, acc correlations are x +0.76, y +0.73, z +0.59 (5 s: +0.61,
  +0.71, +0.55). Together with the gyro this supports x-forward. The -0.75 against wheel acceleration is then the
  Segway's pitch: tilting while it accelerates puts gravity on acc_x (std 0.60 m/s^2 from tilt alone).
- So the IMU + wheels damage (I+W 242 m) is NOT an axis bug. Remaining suspects, not tested: the IMU noise and bias
  walk are placeholders/at-rest values; the wheel factor is planar in the body frame, but on a pitching Segway the
  wheels measure motion along the ground, not along body x.

## 2026-10-25: wheel tilt test (fixed BEFORE running it)
- Yassine: do the test. Smoke session, noise model v3, same solver and rule.
- Input fact (ground truth, checked before predicting): Segway pitch mean -1.2 deg, std 3.5 deg, |pitch| p99 12.3 deg;
  roll std 1.6 deg.
- Change: a "leveled" wheel factor (CustomFactor) replaces the body-frame planar one: it compares the wheel
  increment (dx, dy, dyaw) with the motion between the two nodes expressed in the gravity-level, yaw-only frame of
  the first node (horizontal displacement and yaw change), so pitch and roll no longer enter. Same per-frame sigmas.
  Run on the 16 subsets that contain W; *_v3tilt files.
- Prediction P2.3n: tilt is NOT the cause. With pitch mostly under 4 deg, the body-frame error is about 1 - cos(pitch)
  (< 0.3% typical, ~2% at 12 deg), so: (1) every W subset changes ATE by less than 10%; (2) I+W stays worse than W
  alone; (3) L+W stays worse than L.

## 2026-10-26: wheel tilt test result (results/wheel_tilt_test_2013-01-10.txt, subsets_smoke_2013-01-10_v3tilt.csv)
- Runs were cut off twice by session restarts and once by a reboot; the last two (IW, IWG) ran as a user systemd
  unit. All 16 W subsets have results; IWG did not converge (500 iterations), as in v3. Rows from the interrupted
  logs are kept (*_interrupted.log); the CSV has no RPE column for this test.
- P2.3n(1) NOT MET: 8 of 16 W subsets changed ATE by >= 10% (e.g. WF 12.4 -> 118.6 m, LWF 9.1 -> 34.3 m,
  LW 18.5 -> 41.4 m, WFG 11.0 -> 7.1 m).
- P2.3n(2) MET: I+W is still far worse than W alone (348.0 vs 110.8 m; v3 242.2).
- P2.3n(3) MET: L+W still worse than L (41.4 vs 1.93 m).
- Reading: tilt is not what makes the wheels harmful. Where the graph knows the tilt (subsets with I and L: LIW,
  LIWF, LIWG, LIWFG) the leveled factor changes ATE by 0.3-0.4%. The large changes are in subsets that do NOT
  observe pitch/roll (no IMU), where the leveled factor leaves pitch/roll to the weak smoothness factor and the FOG's
  body-z yaw no longer matches the leveled yaw: a modelling side effect, not evidence about tilt. The body-frame
  wheel factor stays the default. The I+W conflict remains unexplained; next suspects are the IMU noise/bias walk.

## 2026-10-26: IMU noise test = noise model v4 (fixed BEFORE any v4 run)
- Yassine: yes, test it. Smoke session, same graph, solver (Dogleg + QR) and rule; *_v4 files.
- v4 = v3 with the IMU white-noise densities taken while MOVING instead of from the first second at rest:
  std of the 1 s high-pass of each axis on samples with wheel speed > 0.5 m/s (84% of the session), mean over axes,
  x sqrt(dt). Measured before predicting: acc 0.0116 m/s^2/sqrt(Hz) (v3 0.00079, x15), gyro 0.0125 rad/s/sqrt(Hz)
  (v3 0.00080, x16). This is an upper bound: the high-pass keeps some real motion (Segway pitch oscillation).
  Bias random walk unchanged (placeholder).
- Only the 16 subsets with I are re-run; the other 15 are identical to v3 and copied.
- Predictions:
  - P2.4a: L -> L+I is no longer worse (v3: 1.93 -> 3.27 m).
  - P2.4b: I+W improves on v3 by more than 5% (v3 242.2 m).
  - P2.4c: fewer than 18 decided additions are worse (v3: 18 of 65).

## 2026-10-26: IMU noise test result (results/*_v4.*) -> P2.4a, P2.4b, P2.4c MET
- 16 I subsets re-run (user systemd unit, uninterrupted); the 15 others copied from v3. 30/31 converge (not IWG).
| subset | ATE v3 | ATE v4 | | subset | ATE v3 | ATE v4 |
|---|---|---|---|---|---|---|
| L (unchanged) | 1.93 | 1.93 | | IW | 242.2 | 162.0 |
| LI | 3.27 | 1.18 | | IWF | 220.9 | 140.9 |
| LIF | 1.81 | 1.26 | | LIW | 22.29 | 18.07 |
| LIG | 3.51 | 3.55 | | LIWF | 8.67 | 7.85 |
| LIWFG | 3.39 | 3.35 | | IWFG | 5.55 | 5.02 |
- P2.4a MET: L -> L+I is now BETTER (1.93 -> 1.18 m, -39%; KITTI in the CSV). First clear gain from adding a sensor
  to LiDAR on this session.
- P2.4b MET: I+W 242.2 -> 162.0 m (-33%), but still worse than W alone (110.8 m).
- P2.4c MET: 16 of 65 decided additions worse (v3: 18); 41 better, 13 within.
- Reading: the at-rest IMU noise (15x too small while moving) made the IMU overconfident; with moving-noise densities
  the IMU helps LiDAR. What stays harmful: W (6 worse additions; I+W still worse than either alone), G added to any
  L subset (4), F added to L or L+I (2). All one session, in-sample noise, single fixed bias walk: not a result yet.
  Best subset so far: L+I 1.18 m (L alone 1.93 m).

## 2026-10-27: wheel diagnosis (step 1 of 3 agreed with Yassine: wheels, tune-session prep, 2.1 write-up)
- Found before any new run (smoke session, per-frame wheel increments vs ground truth):
  - The wheel-derived heading has a large systematic drift: summed over the session it turns +20.3 rad while ground
    truth turns -1.48 rad (FOG -1.46). That is a constant yaw-rate bias, as from unequal left/right wheel radii.
  - Turns are under-read: median wheel/ground-truth yaw ratio while turning 0.85 (v1), and 0.79 since v2, because
    the v2 wheel scale (0.925, meant for distance) was also applied to the heading. That was a mistake in v2-v4.
  - The noise estimate subtracts the median residual (robust sigma), so this bias never entered the W sigma: the
    W factor was confident about a biased heading. This explains why adding W hurts and why I+W is worse than either
    alone (the IMU and the wheels disagree on heading by a drift the wheel noise says cannot exist).
- Fix = noise model v5 (v4 plus): per-wheel calibration, fitted on 2013-01-10 against ground truth (in-sample, as
  the v2 scale): s_left, s_right (speed scales) and track width b, by least squares on per-frame distance and yaw
  (frames moving > 0.2 m). The calibrated wheels replace the v2 scale; W noise is then re-estimated as in v3.
- Predictions (v5 vs v4, smoke session, same graph/solver/rule; all 31 subsets re-run):
  - P2.6a: W alone ATE drops below 50 m (v4 110.8 m).
  - P2.6b: I+W is no longer worse than W alone.
  - P2.6c: L -> L+W is no longer worse (v4: 1.93 -> 18.5 m).
  - P2.6d: fewer than 10 decided additions are worse (v4: 16 of 65).

## 2026-10-27: wheel calibration result (noise model v5, results/*_v5.*) -> P2.6a MET; P2.6b, c, d NOT MET
- Calibration (noise_2013-01-10_v5.txt): s_left 0.9195, s_right 0.9294, track width 0.5553 m (was 0.6125 fitted
  against FOG without a bias term). Session heading from wheels: -1.12 rad (ground truth -1.48; before +20.3).
- All 31 subsets converge (first time). Selected ATE (m), v4 -> v5:
  W 110.8 -> 24.95; WF 12.4 -> 1.85; LW 18.5 -> 2.55; LIW 18.1 -> 1.95; LWF 9.07 -> 2.64; LIWF 7.85 -> 1.31;
  IWG 17.8 -> 5.24; IW 162.0 -> 126.8; IWF 140.9 -> 126.2. L 1.93, LI 1.18 unchanged.
- P2.6a MET: W alone 24.95 m (< 50 m).
- P2.6b NOT MET: I+W 126.8 m, still far worse than W alone (24.95 m). Likewise WF -> IWF 1.85 -> 126.2 m.
- P2.6c NOT MET: L -> L+W 1.93 -> 2.55 m (+33%), much smaller harm than before (18.5 m).
- P2.6d NOT MET: 18 of 75 additions worse (all decided now; v4 16 of 65 decided).
- Reading:
  - The wheel heading bias was the main wheel problem: every wheel subset with L or F improved 4-10x. Wheels + FOG
    alone reaches 1.85 m, slightly better than LiDAR alone (1.93 m). In-sample calibration, one session.
  - GPS is now the most common harm: adding G is worse in 9 of 15 pairs. The good subsets sit at 1.2-2.6 m and GPS
    (2.6-4.6 m sigma before inflation, correlated) pulls them to 3.3-4.0 m. The x7.1 inflation is not enough.
  - The IMU harms subsets WITHOUT LiDAR (I+W 127 m, IWF 126 m) but helps with LiDAR (L+I 1.18 m). Without LiDAR the
    IMU's velocity and attitude are only tied to wheels' planar increments; a remaining IMU modelling problem (bias
    walk placeholder, zero-velocity prior only at the start). Not investigated.
- Step 1 (wheels) stops here as agreed; next is step 2 (tune-session preparation).

## 2026-10-27: 2.4 tune-session protocol (step 2 of 3), fixed BEFORE any tune-session sweep
- Kit: supercomputer/run_tune.sh + README. scripts/subsets_run.py generalizes the smoke sweep to any session and
  reproduces the smoke v5 numbers exactly (checked on L, LI, LW, WF, LIWFG).
- Sessions: tune only (2012-01-15, 2012-04-29, 2012-08-04). Inputs: 3 new KISS-ICP runs per session (icp_tune_r1..3).
- Noise: model v5 fitted per tune session (ground truth of that session; wheel calibration, drift-equivalent L/W/F,
  turn-dependent W, GPS correlation inflation, IMU densities while moving); each session is run with the AVERAGE of the
  OTHER two sessions' fits (leave-one-out), so no session is scored with noise fitted on itself.
- Rule: as before (3-run ATE ranges do not overlap AND mean change > 5%); a subset counts only if all its runs converge.
- Predictions (per tune session, from the smoke results):
  - T1: L -> L+I is better on at least 2 of 3 sessions.
  - T2: L -> L+G is worse on at least 2 of 3 sessions.
  - T3: on every session, fewer than 25% of the decided additions are worse (smoke v5: 18 of 75 = 24%).
  - T4: at least 28 of 31 subsets converge on every session.
  - T5: KISS-ICP is deterministic on each tune session (3 runs bit-identical), as on the smoke session.

## 2026-10-27: kit completed before the supercomputer (agreed with Yassine: NEES, weightings, dry run)
- NEES: position NEES every 50 frames (fusion/subsets.py position_nees): e = ground-truth minus estimated position in
  the estimate's body frame, S = translation block of the Pose3 marginal from the sparse Gauss-Newton Hessian at the
  estimate (gtsam.Marginals' Cholesky fails on IMU subsets; the sparse LU gives identical numbers where Marginals
  works, checked on L). Ground truth anchored to the first pose without GPS, shifted by the mean offset with GPS.
  Consistent: mean ~3, ~95% under 7.815.
- Weightings (scripts/subsets_run.py --weights): predicted = v5 as fitted; fixed = one sigma per sensor (no turn-
  dependent wheel sigma, no GPS inflation); identity = unit sigma on every observed axis of L, W, F, G (IMU keeps its
  densities). Wheel calibration in all three.
- Change found while testing identity: the always-on smoothness factor (1 rad, 10 m per frame) competed with unit
  weights (identity L alone gave 141.7 m instead of the odometry's 1.93 m). It is now added only to subsets without
  L and I (which observe all axes). Checked: predicted-weight results unchanged (L 1.926, LI 1.182, LW 2.555 vs 2.554,
  LG 3.894, LIF 1.256, LIWFG 3.285 m).
- Smoke observations (in-sample, not results): predicted weights give NEES 0.19 (L), 0.48 (LW): over-cautious;
  17.5 (LI), 23.4 (LG), 25.2 (LIWFG): over-confident. Identity weights: LI 27.1 m, LW 14.1 m ATE.
- Added predictions for the tune-session sweep (with T1-T5):
  - T6: on every tune session, identity weights make more additions worse than predicted weights do.
  - T7: predicted weights do NOT yet give consistent uncertainty: on every tune session, fewer than half of the
    converged subsets have mean NEES within [1, 9].
- Found in the dry-run noise fit (2012-04-29): only 14 of 11,550 GPS fixes are 2D, giving 2D sigmas of 0.22 / 0.12 m,
  tighter than the 3D fixes. Rule added before any sweep uses it: with fewer than 100 2D fixes, the 2D sigmas are
  set to the 3D-fix north/east sigmas. Smoke fit unaffected (1,012 2D fixes). The dry-run JSON predates the rule.
- Dry run so far: KISS-ICP on 2012-04-29 bit-identical over 3 runs (ATE 4.609996 m, = the 2026-10-11 baseline);
  3 parallel runs took 25 min.
- Dry run finished (results/dryrun_*; noise fitted on 2012-04-29 itself, 7 LiDAR subsets): the pipeline runs end to
  end for all three weightings, with NEES. Runtimes in supercomputer/README.md. Observed, NOT a result and NOT used
  to change T1-T7 (in-sample noise, partial sweep, and the 2D-GPS rule was not yet in the JSON): on this session
  L+I is worse than L (17.5 vs 4.61 m ATE) under predicted weights, unlike the smoke session; L+G 3.65 m and
  L+I+W+F+G 3.10 m are better than L; identity weights again much worse with I (88 m) and W (57 m).

## 2026-10-31: tune-session sweep started on the laptop, LiDAR subsets only (fixed BEFORE the run)
- Yassine chose to start locally, before supercomputer access. Protocol exactly as registered (2026-10-27): leave-one-
  out noise, three weightings, NEES every 50 frames, same rule; nothing re-tuned, T1-T7 unchanged. Tune sessions only.
- Scope: the 16 subsets containing L, 3 inputs each. The 15 others (the slow IMU-without-LiDAR ones among them) wait
  for the supercomputer; their cost on 13-33k frames does not fit the laptop.
- Effect on the predictions: T1, T2, T5 can be judged fully. T3, T4, T6, T7 are defined over all subsets, so here they
  get a PARTIAL reading over the L subsets only, labelled as such; the verdicts wait for the full sweep.
- 4 parallel jobs (30 GB RAM, about 10 GB free when starting).

## 2026-10-31: CORRECTION and T5 verdict -> T5 NOT MET as worded (repeatable to ~1e-11 m)
- Earlier entries and the report said KISS-ICP runs are "bit-identical". That was wrong: it was inferred from metrics
  printed to 6 decimals, never compared bit by bit. The pose files differ from frame 1 on. Max difference between
  runs: 6e-13 m (2013-01-10), 2.5e-12 (2012-01-15), 2.5e-12 (2012-04-29), 7.5e-12 (2012-08-04), all four sessions.
  ATE and KITTI metrics agree to all printed digits. So KISS-ICP is repeatable to rounding error, not bit-identical.
- T5 ("3 runs bit-identical") is NOT MET as worded. Practical consequence unchanged: the 3 inputs give no noise band.
- Also corrected: the 2026-10-25 line that run-to-run KISS-SLAM noise "must come from the SLAM side (closures)". It
  conflicts with the 2026-10-25 P2.2c observation that KISS-SLAM's OWN odometry varies between runs (2012-08-04,
  1.62-2.06%). The spread arises inside KISS-SLAM; closures alone are not established as the cause. Report section 7
  reworded accordingly.

## 2026-10-31: laptop run stopped by out-of-memory, restarted (implementation only)
- 4 parallel jobs peaked at 22 GB on 2012-01-15 and the kernel killed the service after 15 finished runs. Restarted
  with 2 jobs. Runs now save as they finish (.jsonl) and resume after a crash or reboot. No settings changed; the
  15 runs are repeated. Partial log kept: results/subsets_2012-01-15_oom_stopped_20261031.log.

## 2026-11-01: tune-session sweep on the laptop (L subsets), results/tune_verdicts.txt -> T1, T2 NOT MET
- 432 runs (16 L subsets x 3 inputs x 3 weightings x 3 sessions), leave-one-out noise, no re-tuning. Finished
  2026-10-31 20:59, about 6 h at 2 jobs. Scope and partial readings as registered 2026-10-31.
- T1 NOT MET: L -> L+I worse on 2012-01-15 (9.85 -> 32.9 m) and 2012-04-29 (4.61 -> 12.7 m), better on 2012-08-04
  (30.9 -> 19.0 m). The smoke gain (1.93 -> 1.18 m) did not transfer.
- T2 NOT MET: L -> L+G worse on 2012-01-15 (17.8 m), better on 2012-04-29 (3.78 m) and 2012-08-04 (21.4 m).
- T5 NOT MET as worded (entry of 2026-10-31).
- Partial readings over the 32 additions among L subsets, verdicts wait for the full sweep:
  - T3: worse 47%, 22%, 38% under predicted weights (registered bound < 25% on every session): would fail as it stands.
  - T4: 16/16 converge under predicted on all sessions. Fixed 11/16 on 2012-01-15; identity 8/16, 12/16, 12/16.
  - T6: worse counts identity vs predicted 7 vs 15, 8 vs 7, 10 vs 12: holds on one session only by the registered count.
    The count is misleading because identity leaves 12-20 pairs undecided; as a share of decided pairs identity is
    higher everywhere (58/47, 40/22, 50/38%). Recorded as-is, the wording is not changed afterwards.
  - T7: subsets with mean NEES in [1, 9]: 1/16, 3/16, 0/16: holds so far.
- What weighting did (mean ATE, predicted | fixed | identity): L+I 32.9 | 32.9 | 264 (2012-01-15); L+W 25.2 | 28.0 | 158;
  L+G 17.8 | 36.9 | 102; L+I+G 20.5 | 27.5 | 101 (2012-08-04). Predicted beat fixed on every G subset shown (fixed
  and predicted differ only in W and G) and identity was far worse wherever I or W was present. NEES: L alone is
  over-cautious (0.03-0.12); I and G subsets are over-confident (8.5-2600).
- Caveat on NEES under identity: values are unreliable. One mean is negative (L+I+F 2012-04-29, -0.49), impossible for
  a positive-definite covariance, so the Hessian is numerically singular there. Do not use identity NEES until fixed.
- Reading: the smoke-session picture was over-fitted to one session, as feared. On these sessions no single sensor
  addition is reliably good. Weighting clearly matters, predicted > fixed > identity on ATE, but predicted weights do
  not make added sensors safe. The hypothesis stays unconfirmed; 2012-08-04's L baseline has a known bad stretch.

## 2026-11-14: ICP-Hessian information on KISS-SLAM (2.5 start), DRAFT, fixed BEFORE any run; nothing run yet
- Source: KISS-SLAM maintainer (PRBonn/kiss-slam#61, closing reply 2026-11-14) posted the Registration.cpp behind
  Retro-SLAM's `icp-hessian` ablation: H = (sum w_i J_i^T J_i) / N at the converged ICP pose, eigenvalues clamped at
  1e-3. Saved verbatim in third_party/retro_slam_icp_hessian/ (MIT header kept; notes on frames there). Not built yet.
- Maintainer guidance: use the same config for the 32-beam HDL-32E, no per-dataset tuning (a smaller KISS-ICP
  voxel_size "may help slightly", but their experiments use one parameter set). We follow that: configs/
  kiss_slam_default.yaml unchanged (voxel_size null). The issue is closed; reopen only to report results.
- Prior evidence, and why it is weak here: Retro-SLAM's table (arXiv 2607.13516, revised) has icp-hessian vs
  iso-info at ATE better 9 / worse 8, RPE worse 13 / equal 2 / better 2 of 17, single runs, no ranges. Their graph is
  consecutive-pose; ours is KISS-SLAM's (local-map edges ~100 m, then per-frame stage). Different graph, so the prior
  only gives a direction.
- This is narrower than draft step R2 (analysis 2026-11-04): KISS-SLAM graph only, no Retro-SLAM code (not public).
  R0-R3 stay unregistered drafts.

### Design
- Sessions: tune only (2012-01-15, 2012-04-29, 2012-08-04). Validation/test not touched by this entry.
- Conditions (KISS-SLAM 0.0.2, default config, 3 runs each):
  - I = identity everywhere (KISS-SLAM default). Reuse results/slam_default_r1..3.csv if gate G1 passes.
  - W = W=1e3 diag(1,1,1,1e3,1e3,1e3) on odometry AND closures, as in 2.1. Reuse results/w_rot1e3_r1..3.csv if G1 passes.
  - H = ICP-Hessian on odometry factors, identity on closures (= KISS-SLAM's closure default). New, 3 runs.
    - per-frame factors (second stage): H of frame k, converted to the body frame with the adjoint
      (H_body = Ad_T^T H_map Ad_T), reordered and converted to g2o's half-angle convention.
    - local-map factors (first stage): first-order propagation of the per-frame covariances H_body^-1 along the
      local trajectory, then inverted. This propagation is OUR choice (the maintainer said porting Retro-SLAM to
      KISS-SLAM's 100 m edges needs changes); it is labelled as ours wherever reported.
  - Note: H vs I differs only in odometry information; H vs W differs in odometry AND closures.
- Untuned: the snippet as received. No scale factor on H, no change to the clamp, N-normalization, voxel size or any
  other parameter, before or after seeing results.
- Metrics: ATE (aligned) and KITTI % (the 2.1 metrics, scripts/eval.sh), per run.
- Rule (2.1 rule): a difference counts only if the 3-run ranges do not overlap; otherwise "within noise".

### Gates (if one fails: stop, log, fix only the implementation, re-register before going on)
- G1 build: KISS-ICP built from source with the snippet (separate venv; the pipx env stays untouched), Hessian computed
  but unused, reproduces results/icp_baseline.csv ATE and KITTI % on all 3 tune sessions to the printed digits. If it
  does not, I and W are rerun 3x in the new build instead of reused.
- G2 frames (synthetic, no data): H_body from the adjoint equals J^T J built from body-frame points to 1e-9
  (relative), and a GTSAM between-factor with it has the expected whitened error for a known perturbation.

### Predictions
- H0 shape (one patched KISS-ICP pass per session, no SLAM): median over frames of trace(rot) / trace(trans) of
  H_body (GTSAM convention, rotation per rad^2) lies in [50, 1000] on every tune session (expected ~ (2/3) * mean
  weighted squared point range; W=1e3 g2o = 250 in this convention). The clamp binds on < 1% of frames.
- H1 local accuracy (direction of the paper's RPE result): H has worse KITTI % than I beyond noise on at least 2 of 3
  sessions. Low confidence: the graph differs from theirs.
- H2 ATE vs identity: within noise on at least 2 of 3 sessions (paper: 9 better / 8 worse).
- H3 vs fixed: H vs W within noise on both metrics on at least 2 of 3 sessions (both weight rotation ~100x+ over
  translation if H0 holds).
- H4 consistency (no SLAM; per-frame relative motion vs ground truth, Sigma = H_body^-1): median NEES < 0.6 (state
  dim 6) on every session, i.e. strongly UNDER-confident, because dividing by N and having no residual variance makes
  the absolute scale arbitrary. This corrects the 2026-11-04 analysis, which called J^T J "overconfident".

### Acceptance (decided now)
- "H is better than identity on the tune sessions" only if H beats I beyond noise on ATE or KITTI % on at least 2 of
  3 sessions AND is not worse beyond noise on either metric on any session. Same wording for "better than W".
- Only if "better than identity" holds: write a separate validation entry (2012-05-26, 2012-10-28) before running it.
  Otherwise the result is recorded as not better, and no variant (scaled H, other clamp, propagation without the
  chain) is tried without a new registered entry labelled as tuned.
- Any outcome is reported as-is, including in a reopened #61 if Yassine wants.

### Cost (laptop, needs Remote Control on Yassine's laptop; not started)
- Build + bindings + KISS-SLAM patch (KS_ODOM_INFO=hessian), G2 test: no data.
- 3 patched KISS-ICP passes (G1, H0, H4): ~1 h at 2 jobs. 9 KISS-SLAM H runs: several hours at 2 jobs (2 jobs, not 4:
  the 2026-10-31 OOM).

## 2026-11-27: target venue and experiment T (timing cost of the weightings), fixed BEFORE any run; nothing run yet
- Context: Yassine approved (2026-11-27) targeting the Springer *Real-Time Systems* special issue "African Perspectives on
  Real-Time and Cyber-Physical Systems" (deadline 2026-12-31). The paper has no timing results; this entry adds them.
  Fit assessment and plan: Claude Doc "Real-Time Systems special issue: fit and plan" (project thread, 2026-11-27).
- Question: what does each weighting cost in time and memory on a constrained CPU, and does it change how often the
  online pipeline exceeds the LiDAR period (100 ms, 10 Hz on both KITTI and NCLT)?
- Accuracy is NOT judged here. Trajectories from T runs are not used for any accuracy claim (accuracy comes from the
  KITTI split, P2.1d and experiment H). No validation or test session of NCLT is touched.

### Design
- Conditions: I = identity (default), W = diag(1,1,1,1e3,1e3,1e3) on all factors (as in 2.1), H = ICP-Hessian odometry
  information (experiment H, 2026-11-14). H enters T only after experiment H's gates G1 and G2 pass; otherwise T reports
  I vs W only and says so.
- Build: all three conditions timed in the same build (the experiment-H source build, Hessian computation switched off
  for I and W), so build differences cannot masquerade as weighting cost. The pipx 2.1 environment is timed once with I
  as a reference for the build itself.
- Data: KITTI 00, 05, 08 (closures; 08 is a test sequence, used here only for timing) and the NCLT tune sessions
  2012-01-15, 2012-04-29, 2012-08-04.
- Platforms (each condition x sequence run 3 times, ONE job at a time, no other user load):
  - P2: laptop pinned to 2 cores (taskset), KISS-ICP max_num_threads = 2.
  - P4: laptop pinned to 4 cores, max_num_threads = 4.
  - Cores: physical performance cores only, one thread per core (no SMT siblings), chosen once from lscpu and listed in
    the log. CPU governor and turbo state recorded before every block; set to a fixed frequency if Yassine allows the
    root change, otherwise recorded as-is and stated as a limitation.
  - Optional, same protocol: an embedded board (if one is available) and Ayoub's VM (if access arrives). Each gets its
    own entry here before its first run.
  - max_num_threads is a config change for timing only. It can change summation order; any accuracy difference it
    causes is not interpreted.
- What is timed (time.perf_counter_ns, written per event to a .jsonl, flushed at the end of the run, not per event):
  - per scan, online: register_frame, the rest of process_scan, and the total including any generate_new_node burst;
  - per local-map boundary: closure detection (closer.compute) and pose-graph optimization (optimize_pose_graph);
    optimizer iterations if the g2o wrapper exposes them, otherwise time only;
  - offline: fine_grained_optimization once per run, reported separately (it runs after the sequence ends, so it is
    not part of the online deadline);
  - for H: the Hessian computation per scan, separately;
  - peak RSS of the process (/usr/bin/time -v).
  - Data loading is excluded (scans preloaded per frame before timing starts) so disk speed does not enter.
- Statistics per run: median, 99th percentile and maximum of per-scan total latency; share of scans over 100 ms;
  median and maximum optimization time per closure; peak RSS. Across the 3 runs: the range of each statistic.
- Rule: a timing difference counts only if the 3-run ranges of the statistic do not overlap AND the means differ by more
  than 5%. Otherwise "within noise".

### Gate
- T0 instrumentation overhead: on KITTI 05, P4, condition I, total wall time with timing on vs off (3 runs each). The
  instrumentation is accepted if the mean overhead is under 2%. If not: stop, reduce the instrumentation, re-register.

### Predictions (confidence in brackets)
- T-a (high): W vs I, per-scan median and 99th percentile within noise on every sequence and platform (the weighting is
  a constant matrix and is only used at local-map boundaries).
- T-b (low): W vs I, median optimization time per closure differs by less than 20% on every sequence with at least 3
  closures; direction not predicted.
- T-c (medium): H vs I, per-scan median latency higher beyond noise on every sequence at P2, and by less than 20% of
  I's median (one pass over the correspondences versus several ICP iterations).
- T-d (medium): at P2, condition I, the 99th-percentile per-scan latency is under 100 ms on every KITTI sequence.
- T-e (medium): at P2, condition I, the MAXIMUM per-scan latency exceeds 100 ms on at least one KITTI sequence,
  because closure detection and optimization run inside the scan that ends a local map.
- T-f (high): peak RSS of W vs I within 5% on every sequence.
- T-g (medium): median per-scan latency on NCLT (HDL-32E) is lower than on KITTI (HDL-64E) for the same condition and
  platform.

### Reporting
- Every prediction judged by the rule above and logged here, met or not. Timings are observed values on this hardware,
  not WCET bounds, and the paper will say so.
- Cost: laptop, needs Remote Control. Roughly 3 conditions x 6 sequences x 2 platforms x 3 runs = 108 sequential runs;
  estimate one to two days of laptop time, to be measured on the first block and logged.

## 2026-11-27: experiment H (2026-11-14) finalized for the paper; labels renamed, content unchanged
- Yassine approved running experiment H as drafted on 2026-11-14 (tune sessions only, untuned, gates G1-G2 first).
- The draft's prediction labels H0-H4 clash with the paper's hypotheses H1-H4 (report.tex, revised 2026-11-27). They
  are renamed HX0-HX4 (HX0 shape, HX1 local accuracy, HX2 ATE vs identity, HX3 vs fixed, HX4 consistency). Wording,
  thresholds, gates and acceptance rule are unchanged.
- H's accuracy runs (2 jobs in parallel, as registered) are separate from T's timing runs (one job at a time).

## 2026-11-30: experiment H build, gates G1 and G2, experiment T instrumentation and gate T0 -> G1, G2, T0 MET
Implementation and gates only. No H accuracy run and no T timing block has been run.

### Build (environment changes)
- New venv phase2_multisensor/.venv-hessian (uv, Python 3.12.15). The pipx kiss-icp / kiss-slam envs are untouched.
  Rebuild: scripts/build_hessian_env.sh. Python packages pinned to the pipx kiss-slam env
  (third_party/kiss_slam_hessian/requirements-hessian.txt, numpy 2.2.6, open3d 0.20.0); kiss-slam 0.0.2 and
  map_closures 2.2.0 wheels from PyPI.
- KISS-ICP v1.3.0 (git tag) built from source with scikit-build-core 0.12.2 (the generator of the PyPI wheel),
  pybind11 3.1.0, gcc 15.2. System Eigen 3.4.0, TBB 2022.3, robin-map 1.4.1; Sophus 1.24.6 fetched by the build.
- IMPLEMENTATION CHOICE (ours, found before any run): the Registration.cpp posted on #61 does not compile against any
  released KISS-ICP (v1.1.0 to v1.3.0 and master checked). It is written for a different VoxelHashMap API
  (GetClosestNeighbor(point, max_distance) returning an optional, Size()), apparently a fork, and its ICP loop also
  differs (thread-local data association, block size 32). We therefore keep KISS-ICP 1.3.0's own ICP loop and add
  only the snippet's post-convergence block verbatim (one more data association + J^T J at the converged pose,
  divide by N, eigenvalues clamped at 1e-3), plus a one-line VoxelHashMap::Size() for fitness_. The returned pose is
  unchanged by construction; G1 checks it. Patch: third_party/kiss_icp_hessian/kiss-icp-v1.3.0-hessian.patch.
- Switches: KISS_ICP_HESSIAN=0 turns the Hessian computation off (T conditions I and W); default on.
  KS_ODOM_INFO=hessian in the patched KISS-SLAM (third_party/kiss_slam_hessian/slam.py, hessian_info.py): per-frame
  H_body = Ad_T^T H_map Ad_T, local-map factors by first-order propagation of H_body^-1 along the local trajectory
  (ours), g2o half-angle conversion (rotation x4, cross x2). KS_ODOM_INFO=<6 diag values> and KS_CLOSURE_INFO keep
  their 2.1 meaning. The Hessian time per scan is measured in C++ with std::chrono::steady_clock (same clock as
  time.perf_counter_ns on Linux), since it runs inside AlignPointsToMap.

### G2 frames (tests/test_hessian_frames.py, synthetic, Hessian from the compiled binding) -> MET
- H_body from the adjoint vs J^T J / N from body-frame points: relative error 3.0e-11 (bound 1e-9). Without the
  adjoint the error is 34, so the test separates the frames.
- GTSAM BetweenFactorPose3 with to_gtsam(H_body): error equals 0.5 xi^T H xi to ~1e-12 relative for perturbations of
  1e-4 and 1e-2. The g2o cost agrees to first order, and fusion/graph.info_g2o_to_gtsam(to_g2o(H)) returns
  to_gtsam(H). The propagation matches a finite-difference Jacobian along a 5-step chain (1e-6). All 16 tests pass (13 old, 3 new).

### G1 build (results/hessian_g1.csv, Hessian computed but unused) -> MET
- Patched KISS-ICP pipeline, 3 tune sessions, 2 jobs in parallel: ATE, RPE100 and KITTI % equal
  results/icp_baseline.csv at every printed digit on all 3 sessions (9.847329 / 4.609996 / 30.888730 m;
  1.482 / 1.383 / 1.735 %). So I and W are reused from 2.1 as registered.
- Wall time (2 jobs, AC power): 2012-01-15 26:01, 2012-04-29 12:10, 2012-08-04 13:10; peak RSS 0.22-0.29 GB.
- A first G1 attempt on 2026-11-27 was killed when the laptop went into hybrid sleep at 09:58 (on battery; it had
  slowed from ~13 to 3-6 frames/s per job). Not used. Since then long runs are started detached under
  `systemd-inhibit --what=sleep:idle` (no sudo), on AC power only.

### T instrumentation and platform (as registered in 2026-11-27)
- Timed with time.perf_counter_ns in the patched slam.py / pipeline.py, only when KS_TIMING=<file> is set; written to
  .jsonl after the run. Per scan: register_frame, rest of process_scan, generate_new_node burst, total, Hessian time.
  Per local-map boundary: closer.compute, optimize_pose_graph (g2o iterations not exposed by the wrapper: time only).
  Once per run: fine_grained_optimization. Peak RSS from /usr/bin/time -v. Runner: scripts/run_timing.sh; summary:
  scripts/timing_summary.py.
- Interpretation of "scans preloaded": each scan is loaded (dataloader) before its timer starts; the whole sequence is
  not held in memory, which would dominate peak RSS (KITTI 05 is 5.2 GB). Disk speed is outside every timed event.
- CPU: Intel i7-13650HX, 6 P-cores (CPUs 0-11, 2 threads each), 8 E-cores (CPUs 12-19). One thread per P-core,
  CPU 0 avoided: P2 = CPUs 4,6; P4 = CPUs 2,4,6,8 (max 4.9 GHz on CPUs 4,6; 4.7 GHz on 2,8). The SMT siblings
  (5,7,3,9) are left idle by us but cannot be isolated from other processes without root.
- Governor powersave (intel_pstate active), turbo on (no_turbo=0), not changed (no sudo). EPP read balance_power on
  2026-11-27 (on battery) and performance during T0 on 2026-11-30 (on AC): the desktop power profile sets it. It is
  recorded per run in results/timing/<run>.sysstate. Limitation for the paper: no fixed frequency.
- Only the laptop: no embedded board available (Yassine, 2026-11-30).

### T0 instrumentation overhead (KITTI 05, P4, condition I, off/on interleaved, one at a time) -> MET
- Wall time (s), off: 69.76, 62.95, 62.35 (mean 65.02); on: 65.77, 62.29, 62.48 (mean 63.51). Overhead -2.3%
  (on faster), under the 2% bound. The first run (off_r1) is the slowest; it started 25 s after G1 ended (1-min
  load average 12.8). Without the r1 pair: 62.65 vs 62.39 s, -0.4%. Either way accepted.
- Peak RSS 1.21 GB in all 6 runs. KITTI metrics identical in all 6 runs (0.517 %, ATE 0.661 m).
- Observed in the timed runs (not judged; T0 is not a T block): 2761 scans, per-scan median 16.1-16.3 ms,
  p99 34.4-35.6 ms, max 253-260 ms, 0.58% of scans over 100 ms, 18 local-map bursts, 5 closures (optimization
  0.29-0.34 ms median), fine_grained_optimization 0.039 s. Files: results/timing/T0_*.jsonl, T0_summary.csv.

## 2026-12-13: experiment H main runs and experiment T blocks started (implementation only, nothing judged)
- The H main run scheduled for 2026-12-01 never ran: the AC gate paused it (laptop on battery) and the process later
  died (results/hessian_main_aborted_2026-12-01.out). No H output existed. Restarted 2026-12-13 12:02 on AC power.
- Driver: scripts/run_HT.sh, detached under `systemd-inhibit --what=sleep:idle` (no sudo): scripts/run_hessian_main.sh
  (3 patched KISS-ICP passes for HX0/HX4, then 9 KISS-SLAM KS_ODOM_INFO=hessian runs, 2 jobs at a time, as registered),
  then scripts/run_timing_blocks.sh (T, one job at a time).
- T run order (ours, fixed before any T block): KITTI 00, 05, 08, then NCLT 2012-04-29, 2012-08-04, 2012-01-15; per
  sequence P2 then P4; condition order rotated per run (r1 I,W,H; r2 W,H,I; r3 H,I,W). Build reference (pipx 2.1 env,
  condition I, timing off, P4) once per sequence after its blocks. Every T run waits for AC power; resumable (runs with
  a .time file are skipped); `touch results/timing/STOP` stops it before the next run.
- Environment unchanged since 2026-11-30 (check_env.sh --smoke passed 2026-12-13; .venv-hessian 200-frame pass smoke
  run OK, not a result). CPU frequency still NOT pinned (no sudo): governor powersave, turbo on, as logged 2026-11-30.
- Background load at start: a desktop VM (qemu, ~4 GB RSS, ~20% of one CPU) and Firefox were running, load average
  ~1.7. Logged per T run in its .sysstate (loadavg). Not a user job pinned to our cores, but not "no other load" either.
- 2026-12-13 (before any T block): Yassine allowed the root change, so T runs at a FIXED frequency, as the 2026-11-27
  entry allows: turbo off (no_turbo=1), CPUs 2,4,6,8 governor performance, min = max = 2.6 GHz (the base frequency;
  the highest frequency every P2/P4 core can hold without turbo). Our choice of value. Set with
  `sudo scripts/pin_freq.sh` (undo: `sudo scripts/pin_freq.sh undo`); lost on reboot, so run_timing_blocks.sh waits
  before each run until the pin is in place, and every .sysstate now records min_khz and max_khz. T0 (2026-11-30) ran
  at turbo; it was a relative overhead gate and is not rerun. T latencies will be higher than T0's (2.6 vs up to 4.9 GHz).

## 2026-12-13: experiment H, HX0 and HX4 (patched KISS-ICP passes, no SLAM) -> HX0 NOT MET (clamp), HX4 MET
- Passes (results/hessian_pass_<seq>.time committed; .log and .npz on the laptop only (gitignored), 2 jobs, AC): 2012-01-15 37:01, 2012-04-29 15:52, 2012-08-04 20:16;
  exit 0. Script: scripts/hessian_shape.py -> results/hessian_shape.csv.
- HX0 ratio trace(rot)/trace(trans) of H_body, median over frames: 713.7 / 710.3 / 581.5 (5-95%: 315-1085, 419-968,
  274-870). Inside [50, 1000] on every session. Clamp share: 31.7% / 11.0% / 43.1% of frames, registered bound < 1%.
  HX0 is NOT MET as worded (the clamp part fails on all three sessions; the ratio part holds).
- Where the clamp binds (checked once, not changed): the clamped eigenvector is the map-frame vertical translation
  (mean |component| 0.99-1.00 on z) on 2012-04-29 and 2012-08-04. Counting "<= 1e-3" includes values a hair below
  1e-3 from the eigen-reconstruction round-off; exact-1e-3 alone is lower (7.7% / 23.4%) but still far above 1%.
  No change to the clamp: H is untuned, as registered.
- HX4 median NEES (state dim 6, Sigma = H_body^-1): 0.294 / 0.455 / 0.322 (means 0.54 / 0.74 / 0.62), all < 0.6:
  MET (under-confident, as predicted).

## 2026-12-13: experiment H, KISS-SLAM runs -> HX1 NOT MET, HX2 MET, HX3 NOT MET; H NOT better than I or W
- 9 runs KS_ODOM_INFO=hessian (results/slam_hessian_r1..3.csv, scripts/eval.sh), 2 jobs, AC, all exit 0, wall
  17 / 20 / 37 min per run (04-29 / 08-04 / 01-15), peak RSS 1.7-2.2 GB. I and W reused from 2.1 (G1 met).
- KITTI % (r1, r2, r3)            I                       W                       H
  2012-01-15                      1.397 1.397 1.395       1.413 1.391 1.373       1.595 1.660 1.590
  2012-04-29                      1.474 1.437 1.415       1.403 1.408 1.398       1.428 1.431 1.425
  2012-08-04                      1.775 1.638 1.887       1.666 1.762 1.748       1.940 1.709 1.929
- ATE m                           I                       W                       H
  2012-01-15                      3.085 2.610 2.317       3.083 2.709 2.713       3.062 2.966 3.377
  2012-04-29                      6.368 2.136 2.014       1.996 1.898 1.735       2.182 2.191 2.110
  2012-08-04                      3.735 2.919 5.961       2.601 5.416 5.321       3.663 3.153 5.406
- Range rule: H vs I: KITTI worse beyond noise on 2012-01-15 (1.590-1.660 vs 1.395-1.397), within noise on the other two;
  ATE within noise on all three. H vs W: KITTI worse on 2012-01-15 and 2012-04-29, ATE worse on 2012-04-29
  (2.110-2.191 vs 1.735-1.996); 2012-08-04 within noise on both.
- HX1 (H worse KITTI than I on >= 2 of 3): 1 of 3 -> NOT MET. HX2 (ATE vs I within noise on >= 2 of 3): 3 of 3 -> MET.
  HX3 (H vs W within noise on both metrics on >= 2 of 3): 1 of 3 -> NOT MET (H is worse than W where it differs).
- Acceptance: H beats I nowhere and is worse on one session -> "not better than identity". H beats W nowhere ->
  "not better than W". So no validation entry, and no variant (scaled H, other clamp) without a new entry labelled tuned.

## 2026-12-13: T driver bug, first T start discarded (implementation only)
- run_timing_blocks.sh's pin check reused the loop variable `c` (CPU numbers) and overwrote the condition, so every T run
  exited at once with "bad condition" (no run started, no .time written) and the driver went straight on to the pipx
  reference for KITTI 00, out of the registered order. Killed after ~1 min; its files moved to
  results/timing/aborted_2026-12-13/ and not used. Fix: `local c`. Restarted 14:32 with T_I_P2_00_r1.
- 2026-12-13 14:36: T paused at Yassine's request. Done and kept: T_I_P2_00_r1 (3:47.55 wall, 1.27 GB). T_W_P2_00_r1 was
  killed mid-run; its files are in results/timing/aborted_2026-12-13/ and not used (it reruns on resume).
  Resume: `rm results/timing/STOP`, then relaunch run_timing_blocks.sh detached under systemd-inhibit (it skips done runs).
- 2026-12-16: T resumed 18:11 after a reboot (pin re-applied by Yassine, 18:15). Paused again at Yassine's request
  19:29: KITTI 00 complete (18 runs + Tref), KITTI 05 P2 8 of 9 runs. T_I_P2_05_r3 killed mid-run; its files in
  results/timing/aborted_2026-12-13/, not used (reruns on resume).

## 2026-12-17: experiment T, INTERIM (KITTI 00/05/08 complete, NCLT 2012-04-29 complete; 2 NCLT sessions still running)
- 72 of 108 runs, all exit 0, 2.6 GHz pin held throughout (.sysstate). Summary: results/timing/T_summary_partial.csv
  (scripts/timing_summary.py); rule applied by scripts/timing_judge.py (ranges disjoint AND means > 5% apart) ->
  results/timing/T_judge_partial.txt. Final verdicts after all 6 sequences; these can only change where NCLT enters.
- T-a MET so far (W vs I median and p99 within noise everywhere). T-b MET so far (-10.2% to -0.7%). T-f MET so far
  (-0.7% to +1.8%).
- T-c NOT MET so far: H's P2 median is above I's with disjoint ranges on all four sequences, but only by
  +2.7% to +4.9%, under the 5% part of the rule, so "within noise" by the registered rule on every sequence. The
  Hessian block itself costs 1.5-2.0 ms per scan at P2 (median), 0.8-1.1 ms at P4 (KITTI); 3.2 ms on 2012-04-29 P2.
- T-d NOT MET: P2, I, worst-run p99 101.2 / 100.1 / 147.9 ms on 00 / 05 / 08 (08 clearly over; 00 and 05 straddle).
- T-e MET: P2, I, maximum 659 / 498 / 1050 ms on 00 / 05 / 08 (all > 100 ms).
- T-g NOT MET on the session present and far off: 2012-04-29 per-scan median is 155 ms at P2 and 84 ms at P4 (I),
  vs 36-47 / 25-31 ms on KITTI; 77% of NCLT scans at P2 and 37% at P4 exceed 100 ms. Not explained yet and not
  investigated (no extra runs); data loading is outside the timers, so it is inside KISS-ICP/KISS-SLAM per scan.
- 2026-12-18 16:46: power-profiles-daemon was restarted (sudo, by hand) during T_H_P4_2012-01-15_r3 (15:57-16:49) and
  set CPUs 2,4,6,8 back to the powersave governor; min = max = 2.6 GHz and no_turbo = 1 stayed in place. The run is
  KEPT: its last ~3 min ran under powersave with the 2.6 GHz floor, and its last 3000 scans (median 60.0 ms, p99
  195.7 ms) lie inside r1/r2 at the same scan indices (56.1-60.8, 192.2-207.4 ms); whole-run median 77.8 ms vs
  76.3 / 81.1 ms. The driver paused (PAUSED_NOT_PINNED 16:49) until the pin was re-applied (16:59), then went on.


## 2026-12-17: 2.4 sweep, 15 subsets without L, started on the cortex VM (implementation only, nothing judged)
- Machine: ai-lab-0 ("cortex", shared lab VM; Ubuntu 24.04, 24 cores, 62 GB RAM, no swap). It was busy with another
  user's jobs (load ~28, ~14 GB free), so: 3 jobs, nice 19, oom_score_adj 1000, and a watchdog that stops the sweep
  if MemAvailable < 3 GB (it resumes from the .jsonl files). Driver: /data/y.mtibaa/run_sweep.sh in tmux, calling
  `ONLY=<15 subsets> supercomputer/run_tune.sh sweep`. Protocol, noise files and T1-T7 exactly as registered
  (2026-10-27); no new prediction. Tune sessions only.
- Env: system Python 3.12.3 venv (laptop: uv 3.12.15) with requirements-fusion.txt (gtsam 4.3.0, numpy 2.5.4, scipy
  1.18.1). KISS-ICP 1.3.0, KISS-SLAM 0.0.2, evo 1.37.1 in venvs under /data/y.mtibaa/envs with the two patches from
  docs/patched_backup/ copied in; not used by this sweep. Tests: 14 pass, 2 fail only because .venv-hessian (exp. H)
  is not built there.
- Data: the sweep reads only the CSVs (ms25, kvh, wheels, gps), ground truth and the laptop's 9 KISS-ICP pose files
  (results/icp_tune_r*_seq*), copied from the laptop (md5 identical). velodyne_sync/ holds EMPTY files with the scan
  names only (nclt.lidar_timestamps reads the names): never run KISS-ICP on the VM copies.
- Reproduction check before the sweep: L, L+I, L+W on 2012-04-29 (predicted) rerun on the VM vs the laptop rows: L
  identical to all digits; L+I/L+W ATE differ by <= 6e-6 m, NEES by <= 6e-4 (same size as the laptop's own run-to-run
  spread). Accepted.

## 2026-12-18: experiment T, FINAL -> T-a, T-b, T-e, T-f MET; T-c, T-d, T-g NOT MET
- All 108 runs + 6 build references done (T ALLDONE 19:36), all exit 0, 2.6 GHz pin (one governor reset, logged above).
  results/timing/T_summary.csv (scripts/timing_summary.py), verdicts results/timing/T_judge.txt (scripts/timing_judge.py,
  rule: 3-run ranges disjoint AND means > 5% apart). Supersedes the 2026-12-17 interim; KITTI verdicts unchanged.
- T-a MET: W vs I per-scan median and p99 within noise on all 6 sequences x 2 platforms.
- T-b MET: W vs I median optimization per closure -12.8% to +0.9% (all within 20%).
- T-c NOT MET: H's P2 median is +0.3% to +4.9% over I (KITTI +3.4/+4.9/+4.4%, NCLT +0.3/+2.7/+0.7%), never > 5%, so
  "within noise" by the rule on every sequence. The Hessian block itself (median per scan): 1.5-2.0 ms at P2 and
  0.8-1.1 ms at P4 on KITTI, 2.3-3.2 ms at P2 and 1.2-1.6 ms at P4 on NCLT.
- T-d NOT MET: P2, I, worst-run p99 101.2 / 100.1 / 147.9 ms on KITTI 00 / 05 / 08.
- T-e MET: P2, I, maximum 659 / 498 / 1050 ms on KITTI 00 / 05 / 08.
- T-f MET: W vs I peak RSS -0.7% to +1.8%. Peak RSS ~1.2-1.3 GB on KITTI, 1.7-2.2 GB on NCLT.
- T-g NOT MET on every condition and platform: NCLT per-scan median (I) is 136-144 / 92-96 / 154-156 ms at P2 and
  74-79 / 53-54 / 83-84 ms at P4 on 2012-01-15 / 2012-08-04 / 2012-04-29, vs 36-47 ms (P2) and 24-31 ms (P4) on KITTI.
  So at 2.6 GHz, 45-77% of NCLT scans at P2 and 13-38% at P4 exceed the 100 ms LiDAR period. Cause not investigated.
- Build reference (pipx 2.1 env, I, timing off, P4, wall time): +5.7% to +11.5% over the source build's I runs (timing
  on), on every sequence. The source build is not slower than the build used for the accuracy results.
- Observed values on this laptop (i7-13650HX, 2.6 GHz fixed, turbo off), not WCET bounds.

## 2026-12-18: experiment T, descriptive numbers for the paper (post hoc, nothing judged, no new prediction)
- Written after the T verdicts, only to describe where the latency goes; no prediction or rule depends on them.
- closer.compute (MapClosures detection) per local-map node, condition I, P2, r1-r3 pooled, median / max (ms):
  KITTI 00 148 / 562, 05 139 / 408, 08 169 / 738; NCLT 2012-01-15 581 / 6178, 2012-04-29 339 / 4751,
  2012-08-04 398 / 3427. Optimization per closure stays under 1 ms (T-b), so the per-scan maxima (T-e) come from
  closure detection and local-map generation inside the boundary scan, not from the pose-graph solve.
- Figure paper/figures/timing_ecdf.{pdf,png}: per-scan latency ECDF, condition I, run 1, P2 and P4, all 6 sequences
  (scripts/plot_timing_figure.py, which also prints the numbers above).
- Checked on r1 at P2, condition I (KITTI 00, 08, NCLT 2012-04-29): the slowest scan of each run is a local-map
  boundary scan (659 ms of which 626 ms burst; 984 / 839; 4829 / 4496). The slowest non-boundary scan is 117 / 214 /
  1218 ms, so deadline misses also occur outside boundaries; NCLT's high median is per-scan work, not bursts.

## 2026-12-18: 2.4 tune-session sweep COMPLETE (31 subsets) -> T3, T4, T6 NOT MET; T7 MET (results/tune_verdicts.txt)
- Cortex run (setup: entry 2026-12-17). Attempt 1 (3 jobs) was stopped by the watchdog on 2026-12-17 22:29 UTC
  (MemAvailable 1 GB, machine shared; 7 runs saved). Relaunched 2026-12-18 15:52 UTC at 10 jobs (Yassine's OK), machine
  idle; finished 19:53 UTC, exit 0, 4.0 h, peak 9.5 GB. Nothing re-tuned. Subsets without L do not depend on the
  KISS-ICP input, so subsets_run.py runs them once per weighting and copies the row to runs 2-3 (as designed in
  2026-10-27): 135 new optimizations, 3 sessions x 3 weightings x 15. Their 3-run "range" is a point, so the rule
  reduces to the 5% part for pairs of two non-L subsets.
- scripts/tune_verdicts.py now gives the final verdicts (labels only changed; counting code unchanged).
- T3 NOT MET: worse share of decided additions under predicted weights 35% / 20% / 27% (bound < 25% on every
  session). 2012-04-29 meets it alone.
- T4 NOT MET: converged under predicted 22/31, 29/31, 23/31 (bound >= 28 every session); fixed 15, 28, 22; identity 12,
  24, 18. Non-convergence = the 500-iteration cap, mostly subsets with I or G and no L.
- T6 NOT MET as worded: worse counts identity vs predicted 10 vs 15, 10 vs 13, 11 vs 12. Same caveat as 2026-11-01:
  identity leaves 28-55 additions undecided (non-convergence); as a share of decided additions identity is higher on
  2012-01-15 and 2012-08-04 (50/35, 38/27%) and about equal on 2012-04-29 (21/20%). Wording not changed afterwards.
- T7 MET: subsets with mean NEES in [1, 9] under predicted 2/22, 7/29, 1/23 converged (under half everywhere).
- T1, T2 (NOT MET) and T5 (NOT MET as worded) unchanged: they involve L subsets only.
- Non-L subsets, predicted, ATE m (* = not converged): 2012-01-15 W+F 27, I+W+F+G 23, I+W+G 32*, rest 94-2082;
  2012-04-29 G-containing subsets 7-12 m (still worse than L alone, 4.61 m), W+F 16, I alone 1597*;
  2012-08-04 W+F 51, I+W+F+G 27 (better than L alone, 30.9 m), I+W+G 30*. F, I, I+F cannot localize alone (yaw-only
  or unaided inertial: 211-2082 m), reported, not dropped (PLAN).
- Reading: without LiDAR only wheels+FOG(+IMU+GPS) is usable; on 2012-08-04 I+W+F+G beats LiDAR alone (27 vs 31 m)
  because L has the known bad stretch there. Convergence, not only accuracy, is the main failure of the current
  noise model on the IMU/GPS subsets. Phase 2.4 table is complete; 2.5 (per-constraint covariance) is next.

## 2026-12-23: post-hoc real-time analysis of the T traces for the restructured paper (NOT registered, nothing judged)
- Context: Prof. Noura's feedback (relayed by Yassine 2026-12-23) asks to refocus the paper on real-time performance,
  timing predictability and resource-constrained SLAM. The T predictions (T-a to T-g, 2026-11-27) stay the only
  registered timing claims and their verdicts are unchanged. Everything below was computed AFTER those verdicts, from the
  existing 108 T traces only (no new runs), and is labelled post hoc in the paper.
- Scripts: scripts/timing_posthoc.py -> results/timing/T_posthoc.csv, T_posthoc_summary.csv;
  scripts/plot_timing_posthoc.py -> paper/figures/timing_posthoc.{pdf,png}.
- Condition I, min-max over 3 runs (W and H within a few percent of I on every metric):
  - Variability: coefficient of variation of per-scan latency 0.61-0.79 (KITTI) and 0.68-0.91 (NCLT); p99/median
    2.3-3.2 (KITTI) and 3.4-4.4 (NCLT).
  - Where the time goes (share of total processing time, P2): KISS-ICP registration 82-86% on KITTI and 96-97% on NCLT;
    local-map bursts (closure detection, node generation, optimization) 3.5-4.1% on KITTI and 0.7-1.2% on NCLT.
    So NCLT's extra cost is in the front-end registration. WHY is not answered here (thread "Run Hessian and timing
    experiments" investigates it).
  - Deadline misses: at P4 on KITTI 00/05 every miss is a local-map boundary scan (100%), on 08 93%; at P2 on KITTI 08,
    89% of misses are ordinary scans (5.3% of ordinary scans miss), in runs of up to 7-10 consecutive scans. On NCLT
    >99% of misses are ordinary scans, in runs of up to 1080-1400 consecutive scans at P2 (2012-01-15/04-29) and
    97-466 at P4.
  - Utilization (mean latency / 100 ms): KITTI 0.40-0.55 (P2), 0.27-0.36 (P4); NCLT 1.04-1.83 (P2), 0.60-0.99 (P4).
    Above 1 the pipeline cannot keep up on average.
  - Replays under an idealized arrival model (scan every 100 ms, one worker; measured execution times reused, which
    ignores that skipping scans would change ICP cost and accuracy): FIFO queue -> on NCLT at P2 the backlog grows
    without bound (thousands of scans queued at the end); latest-only (newest scan replaces a waiting one) drops
    0.6-1.7% of scans on KITTI and 16-37% (P2) / 3-13% (P4) on NCLT. On NCLT 2012-04-29 at P4
    (utilization 0.98-0.99) the FIFO backlog also still holds 690-760 scans at the end of the run.
  - 2 -> 4 cores (ratio of 3-run means): median latency 1.44-1.53x lower on KITTI and 1.76-1.84x on NCLT; p99
    1.62-1.74x and 1.88-1.99x; registration median 1.56-1.65x and 1.82-1.88x.
  - In all 108 T runs, the slowest scan is a local-map burst scan (checked over every run, all conditions).
  - Max latency (set by burst scans) drops only 1.25-1.43x from P2 to P4 on KITTI (1.66-1.92x on NCLT).

## 2026-12-23: post-hoc temporal dependence of misses (NOT registered, nothing judged)
- Prompted by an outside pre-submission review (old manuscript version) asking for temporal structure of misses.
  Script scripts/timing_weaklyhard.py; outputs results/timing/T_weaklyhard.csv and T_weaklyhard_summary.csv.
  No new runs; re-reads the 108 T traces. Miss = per-scan processing time > 100 ms.
- P(miss | previous miss) vs P(miss | previous met): NCLT 0.83-0.93 vs 0.14-0.28 (P2), 0.56-0.81 vs 0.06-0.15 (P4);
  KITTI 08 P2 0.28-0.37 vs 0.04-0.05; KITTI P4 0 (misses isolated). Misses are strongly dependent on NCLT.
- Observed weakly-hard view: max misses in any 10 / 100 consecutive scans: KITTI P4 1 (one config 2) / 2-4;
  NCLT every config has a 100-scan window with 99-100 misses. Observations, not guarantees.
- Side finding: KITTI 08 P2 miss share I 5.9% vs H 7.2% (ranges disjoint): a 4.4% median increase near the threshold
  gives ~22% more misses. Elsewhere miss shares differ by a few percent between weightings.
- Paper text also corrected (no new data): timing model paragraph (implicit deadline = period, processing time not
  sensor-to-output latency, FIFO backlog recurrence), T0 wording (overhead -2.3% vs <2% slowdown rule), NEES compared
  with chi2(6) median 5.35, closure audit scope (00/02/05 only), W in g2o convention (=250 angle-axis).

## 2026-12-23: CORRECTION, NCLT scan period is 200 ms (5 Hz), not 100 ms; post-hoc deadline numbers recomputed
- Found while starting the NCLT-vs-KITTI cost question (entry below), before any new run. The 2026-11-27 entry assumed
  "100 ms, 10 Hz on both KITTI and NCLT". That holds for the sensor, not for the stream KISS-SLAM reads on NCLT.
- Checked: velodyne_sync file names (UTIME) on the three T sessions are 200.0 ms apart (median; p1-p99 199.8-200.3 ms;
  4.99 Hz over the whole session). KITTI times.txt: median 103.6-104.2 ms on 00/05/08.
- NCLT paper (Carlevaris-Bianco et al., IJRR 2016, Sec. 2 and the file-format section): the HDL-32E spins at 10 Hz; the
  Ladybug3 records at 5 Hz; velodyne_sync holds one file per camera image with one revolution of hits (the previous
  0.1 s), already motion-compensated and in the Segway body frame. So velodyne_sync is a camera-synchronized 5 Hz
  subsample of a 10 Hz sensor (every other revolution). velodyne_hits.bin (the full packet stream) is NOT on the laptop
  (only velodyne_sync was downloaded), so the raw rate was not checked locally.
- Consequence: the stream processed in T arrives every 200 ms, so the deadline for NCLT is 200 ms. Our choice (ours,
  stated in the paper): judge NCLT against the period of the stream actually processed. KISS-ICP is not given
  per-point timestamps on either dataset (both dataloaders return none), so it deskews neither; NCLT scans come
  pre-compensated by the dataset.
- Registered T verdicts: T-a, T-b, T-c, T-f, T-g compare latencies, not deadlines, so they are unchanged. T-d and T-e are
  KITTI-only, unchanged. Only the 2026-12-23 post-hoc NCLT deadline numbers change.
- scripts/timing_posthoc.py and scripts/timing_weaklyhard.py now use period_ms(seq) (KITTI 100, NCLT 200); outputs
  overwritten (T_posthoc*.csv, T_weaklyhard*.csv; KITTI rows unchanged). Condition I, min-max over 3 runs, NCLT
  (01-15 / 04-29 / 08-04), still post hoc:
  - utilization (mean / 200 ms): P2 0.81-0.86 / 0.91 / 0.52-0.55; P4 0.43-0.46 / 0.49 / 0.30. Below 1 everywhere.
  - miss share (> 200 ms): P2 29.8-33.1 / 32.6-33.1 / 9.0-11.2 %; P4 5.0-6.5 / 5.7-5.9 / 1.0 %. Ordinary scans are
    still >97% of misses at P2 (86-98% at P4).
  - longest run of consecutive misses: P2 413-443 / 193-229 / 44-138; P4 31-45 / 12-14 / 7.
  - P(miss | previous miss) vs P(miss | previous met): P2 0.53-0.78 vs 0.05-0.13; P4 0.25-0.48 vs 0.01-0.04.
    Misses are still strongly clustered. Max misses in 100 consecutive scans: P2 97-100, P4 47-93.
  - FIFO replay: backlog at the end of the run is under one scan except 2012-04-29 P2 (430-445 scans), but the
    worst response time is still 2.0e3 to 3.9e5 ms (long busy stretches). Latest-only drops: P2 2.0-11 %, P4 0.35-1.5 %.
- Superseded: in the first 2026-12-23 entry, the NCLT miss shares, utilization > 1, "backlog grows without bound",
  consecutive-miss runs and latest-only drops; in the second, the NCLT conditional probabilities and window counts.

## 2026-12-23: experiment C (workload counters: why NCLT registration costs 3-4x KITTI's), fixed BEFORE any C run
- Question (Prof. Noura's feedback, relayed by Yassine): why does KISS-SLAM take longer per scan on NCLT (HDL-32E) than
  on KITTI (HDL-64E)? T measured it (T-g NOT MET) and the post-hoc analysis put 94-97% of NCLT time in KISS-ICP
  registration, but nothing explains it. Known before this entry (input files only, no run): raw points per scan
  median 122-126k on KITTI 00/05/08 vs 49-52k on NCLT 01-15/04-29/08-04, i.e. NCLT has ~2.4x FEWER points.
- Hypotheses (ours): per-scan registration cost ~ ICP iterations x source points x points scanned per neighbour query
  (KISS-ICP 1.3.0 visits all points in the 27 voxels around each query). NCLT might need more iterations (twice the
  motion between processed scans, Segway pitch) and/or scan more points per query (slow platform: voxels fill up to
  max_points_per_voxel = 20; close-range campus structure).
- Build: phase2_multisensor/.venv-counters (scripts/build_counters_env.sh) = the .venv-hessian build plus
  third_party/kiss_icp_counters (one more patch). Per register_frame call, with KS_COUNTERS=<file>: n_raw, n_pre
  (after range filter), n_down (map points added), n_source (ICP source points), local-map voxels and points before
  ICP, sigma, ICP iterations, neighbor_points (sum over iterations and source points of points in the 27 visited
  voxels), correspondences (sum over iterations), final correspondences, model deviation and step (translation m,
  rotation rad). The counters cost time, so this build is NOT timed; .venv-hessian (T build) is untouched.
- Runs: KISS-SLAM, configs/kiss_slam_default.yaml with max_num_threads 4, condition I (KISS_ICP_HESSIAN=0), the six T
  sequences (KITTI 00/05/08, NCLT 2012-01-15/04-29/08-04), once each. Counts do not need pinning or one-job-at-a-time;
  run 3 jobs in parallel. TBB summation order can perturb poses slightly, so counts are close to, not identical with,
  the T runs. Timings come from the existing T traces (no new timing run); scans are matched by index.
- W_scan = neighbor_points of a scan (the work of all neighbour searches). "KITTI" = the three KITTI sequences pooled.
  reg = per-scan register_frame time from the T traces, condition I.
- Predictions (confidence):
  - C1 (high): median n_source lower on each NCLT session than on each KITTI sequence.
  - C2 (medium): median ICP iterations per scan higher on each NCLT session than on each KITTI sequence.
  - C3 (medium): median points per neighbour query (neighbor_points / (iterations x n_source)) at least 1.5x higher on
    each NCLT session than on each KITTI sequence.
  - C4 (medium, main): for each NCLT session, (median W_scan NCLT / median W_scan KITTI) is within a factor
    [0.8, 1.25] of (median reg NCLT / median reg KITTI); reg medians = mean over r1-r3 of each run's median; judged at
    P4, P2 reported.
  - C5 (medium): within each of the six sequences, Spearman correlation of per-scan W_scan with per-scan reg (T, I, P4,
    r1) >= 0.8. Needs equal scan counts in the C run and the T trace; otherwise not judged, and said so.
  - C6 (medium): a least-squares fit reg = a W_scan + b n_down + c on the three KITTI sequences (I, P4, r1, all scans)
    predicts each NCLT session's mean reg (I, P4, r1) within +-25%.
- Acceptance: C4 and C6 met on all three NCLT sessions -> "the workload counts explain the NCLT slowdown", and C1-C3
  say which factor (descriptive split of the W_scan ratio into n_source x iterations x points per query). If C4 or C6
  fails on any session -> "the counts do not fully explain it"; the paper says the cause is partly open. Any timing run
  (e.g. cache or memory effects) would need its own entry first.
- Cost: laptop, 3 jobs, unpinned, est. 1-1.5 h. Analysis: scripts/counters_analyse.py.

## 2026-12-23: paper text corrected for the 200 ms NCLT period
- main.tex: timing model states the per-dataset period (KITTI 100 ms, NCLT 200 ms, velodyne_sync 5 Hz), that the
  registered 100 ms NCLT assumption was wrong and found after the verdicts, and that the NCLT deadline numbers are a
  post-hoc correction. Abstract, Sec. 4, Tables 2/3, clustering, temporal-dependence, utilization/pacing, discussion,
  limitations and conclusion now use the numbers from the CORRECTION entry above (T_posthoc / T_weaklyhard CSVs).
  Figures from ec4ddda (200 ms line). Limitation added: the 10 Hz stream (100 ms, half the motion) was not measured.

## 2026-12-27: experiment C run and verdicts -> C2, C3, C5, C6 MET; C1, C4 NOT MET; "counts do not fully explain it"
- Run (Yassine's "run", 2026-12-27): laptop, AC, under systemd-inhibit, 3 jobs, unpinned, 15:43-16:14 CET. All six exit
  0; wall 2:07-3:22 (KITTI), 18:16 / 22:40 / 30:37 (NCLT 04-29 / 08-04 / 01-15); peak RSS 1.24-2.17 GB. Scan counts
  equal the T traces on all six (4541 / 2761 / 4071 / 33463 / 12962 / 24014), so C5 and C6 are judged.
  Files: results/counters/C_<seq>.{jsonl,time}; verdicts results/counters/C_verdicts.txt, C_summary.csv
  (scripts/counters_analyse.py; one change after the run: the C6 verdict was printed as "True", now "MET").
- Medians, KITTI 00/05/08 vs NCLT 01-15/04-29/08-04: raw points 122-126k vs 49-52k; ICP source points 1502/1675/1979
  vs 2255/2246/1852; ICP iterations 16/14/15 vs 42/46/35 (none at the 500 cap); points per neighbour query 133-137 vs
  214-235; neighbour points per scan 3.2-4.3e6 vs 14-24e6; local-map points 1.2-1.5e5 vs 3.4-4.1e5; sigma 0.35-0.50 m
  vs 4.3-4.8 m.
- C1 NOT MET: NCLT has MORE ICP source points on 01-15 and 04-29 (fewer raw points, but they fill more 1.5 m voxels).
- C2 MET: iterations 2.3-3.1x KITTI's (pooled medians).
- C3 MET: points per query 1.59-1.75x the pooled KITTI median, and 214-235 vs at most 137 on any KITTI sequence (>= 1.5x each).
- C4 NOT MET: neighbour-points ratio NCLT/KITTI 6.19 / 6.77 / 4.08 vs register_frame ratio 3.48 / 3.86 / 2.41 at P4
  (W/reg 1.70-1.78; P2 1.49-1.52). Counted work overstates the time ratio by ~1.7x.
- C5 MET: Spearman(W_scan, reg P4 r1) 0.968 / 0.965 / 0.978 / 0.940 / 0.905 / 0.937.
- C6 MET: KITTI-fitted reg = 3.81e-6 W + 8.18e-4 n_down + 0.80 predicts NCLT mean reg +19.0 / +21.3 / +21.9 %.
- Acceptance as registered: C4 failed -> "the workload counts do not fully explain the NCLT slowdown". The direction
  and the within-run ordering are explained (C5, C6), the size of the ratio is not by W alone.

## 2026-12-27: experiment C, POST HOC (after the verdicts, NOT registered, nothing judged)
- scripts/counters_posthoc.py -> results/counters/C_posthoc.txt.
- Why so many iterations: KISS-ICP's constant-velocity guess is much worse on NCLT. Median model deviation (guess vs
  ICP result) 0.17-0.20 m and 0.031-0.038 rad on NCLT vs 0.03 m and 0.002-0.003 rad on KITTI; median rotation step per
  processed scan 0.028-0.030 vs 0.004-0.006 rad. KISS-ICP's adaptive threshold scales rotation error by the max range
  (2 * 100 m * sin(r/2) = 3.1-3.7 m vs 0.2-0.3 m), so sigma is ~10x KITTI's (4.3-4.8 vs 0.35-0.50 m): correspondences
  up to 3 sigma (~13-15 m) are kept and the robust kernel is wide, and ICP needs 35-46 iterations instead of 14-16.
  We cannot separate the two causes of the bad guess with the data here: the Segway's motion (pitching, turning in
  place) and the 5 Hz stream (200 ms between processed scans; the 10 Hz velodyne_hits.bin is not on the laptop).
- Why each iteration costs more: the local map holds 2.2-3.4x more points (slow platform: voxels fill to the
  20-point cap), so 1.6-1.75x more points per query; 1.1-1.4x more source points.
- Why W overstates time (C4): a cost model with a hash-lookup term (27 voxel lookups per query per iteration),
  reg = 2.09e-6 W + 1.02e-5 lookups + 4.79e-4 n_down + 2.40, fitted on KITTI only (I, P4, r1), predicts NCLT mean reg
  +1 / +2 / +6 % and median +3 / +5 / +8 %. Lookups grow 2.6-4.2x on NCLT (iterations x source points, median ratios), W 4.1-6.8x. So with
  per-lookup and per-point costs separated, the counts account for the NCLT registration time to within 8%.
  This model was chosen after seeing C4 fail; it is exploratory and labelled so in the paper.

## 2026-12-27: paper "Why NCLT is slower" paragraph written from experiment C
- Registered verdicts reported first (C1, C4 not met; C2, C3, C5, C6 met; "counts do not fully explain it"); the
  motion-guess mechanism and the hash-lookup cost model are labelled post hoc; motion vs 5 Hz stream left open.
  Limitations and conclusion updated to match; discussion names a better motion prior as an untested lever.
  No PENDING left in main.tex.
## 2026-12-27: experiment R (scan rate vs platform: why KISS-ICP's motion guess is poor on NCLT), fixed BEFORE any R run
- Question (Yassine, 2026-12-27): is NCLT's bad constant-velocity guess (C post hoc: rotation deviation ~10x KITTI's,
  sigma ~10x, ~3x ICP iterations) caused by the 5 Hz stream or by the Segway's motion? The 10 Hz NCLT lidar
  (velodyne_hits.bin) is not on the laptop, so two indirect tests:
  - R-ICP: KISS-ICP odometry only (no SLAM; default KISS-ICP config, max_num_threads 4, counters build, condition I)
    at the native rate (stride 1) and at half the rate (stride 2: every other scan) on KITTI 00/05/08 (10 -> 5 Hz) and
    NCLT 2012-04-29 (5 -> 2.5 Hz). Medians of sigma, ICP iterations, model deviation. scripts/rate_test.py,
    scripts/run_rate.sh, 3 jobs, laptop on AC, unpinned (counts, not timing). Est. 30 min.
  - R-GT: constant-velocity prediction error of the ground-truth trajectories (no lidar): predict pose k+1 from k and
    k-1 at spacing dt, compare with the truth; median rotation and translation error at dt = 0.1 s and 0.2 s, KITTI
    00/05/08 (poses at 10 Hz; 0.2 s by taking every other pose) and NCLT 2012-01-15/04-29/08-04 (ground truth ~150 Hz,
    interpolated by the dataset; we take the nearest ground-truth sample to each time, no further interpolation). scripts/rate_gt.py.
    Caveat: both ground truths are smoothed SLAM solutions, so fast vibration is under-represented.
- Predictions (confidence):
  - R1 (medium): KITTI at 5 Hz: median sigma < 2.2 m and median iterations < 25 on every KITTI sequence (rate alone does
    not make a car look like NCLT; NCLT at 5 Hz has 4.3-4.8 m and 35-46 in the C runs).
  - R2 (medium): NCLT 2012-04-29 at 2.5 Hz has higher median sigma and iterations than at 5 Hz (odometry-only runs).
  - R3 (medium): R-GT median rotation prediction error of NCLT at dt = 0.1 s is >= 3x KITTI's at dt = 0.1 s on every
    pair of sequences (the Segway's motion is harder to predict even at the sensor's full rate).
- Acceptance: R1 and R3 met -> "mainly the platform's motion; the 5 Hz rate adds to it" (R2 tells by how much).
  KITTI at 5 Hz reaching sigma >= 3 m on any sequence -> "the rate alone can explain it". Otherwise "both, not separated".

## 2026-12-27: experiment R verdicts -> R1, R3 MET; R2 NOT MET; "mainly the platform's motion; the 5 Hz rate adds to it"
- R-GT ran first (scripts/rate_gt.py, seconds, ground truth only); R-ICP: 8 odometry-only runs, laptop on AC, under
  systemd-inhibit, 3 jobs, 16:26-16:45 CET, all exit 0 (scripts/run_rate.sh). Verdicts by scripts/rate_analyse.py ->
  results/rate/R_verdicts.txt (written after the runs; it applies the registered rules unchanged). Files:
  results/rate/R_<seq>_s<stride>.jsonl, R_gt.txt.
- R-ICP medians (sigma m / iterations / rotation deviation rad), native rate -> half rate:
  KITTI 00 0.50/16/0.0032 -> 1.34/18/0.0086; 05 0.35/15/0.0021 -> 0.90/17/0.0055; 08 0.38/17/0.0025 -> 0.98/18/0.0065;
  NCLT 2012-04-29 4.85/46/0.0376 -> 6.30/42/0.0402. (The odometry-only 5 Hz NCLT run matches the C KISS-SLAM run:
  sigma 4.85, 46 iterations.)
- R-GT median constant-velocity rotation error (rad) at 0.1 -> 0.2 s: KITTI 00 0.0032 -> 0.0093, 05 0.0023 -> 0.0061,
  08 0.0025 -> 0.0070; NCLT 01-15 0.0128 -> 0.0354, 04-29 0.0165 -> 0.0450, 08-04 0.0132 -> 0.0367.
- R1 MET: KITTI at 5 Hz, sigma 1.34 / 0.90 / 0.98 m (< 2.2), iterations 18 / 17 / 18 (< 25).
- R2 NOT MET: NCLT 2012-04-29 at 2.5 Hz, sigma rose (4.85 -> 6.30 m) but iterations fell (46 -> 42); both had to rise.
- R3 MET: at the sensor's full 10 Hz spacing (0.1 s), NCLT's ground-truth CV rotation error is 4.0-7.2x KITTI's
  (smallest pairwise ratio 4.0, bound 3).
- Acceptance as registered: R1 and R3 met -> "mainly the platform's motion; the 5 Hz rate adds to it". KITTI at 5 Hz
  never came near NCLT (sigma at most 1.34 m vs 4.85 m; 17-18 vs 46 iterations).
- How much the rate adds (descriptive): halving the rate multiplies the ground-truth CV rotation error by 2.6-2.9x on
  both datasets; on KITTI, ICP sigma by 2.6-2.7x but iterations only by +1 to +3. So processing every scan of the 10 Hz
  NCLT stream would shrink the guess error roughly 2.7x (ground truth), but NCLT at 10 Hz would still be 4-7x KITTI's.
  Not measured with lidar: the 10 Hz NCLT stream (velodyne_hits.bin) is not on the laptop.

## 2026-12-27: experiment R, POST HOC (after the verdicts, NOT registered, nothing judged)
- scripts/rate_posthoc.py -> results/rate/R_posthoc.txt. Ground truth only; both ground truths are smoothed SLAM
  solutions, so this is indicative.
- NCLT's CV rotation error stops growing beyond 0.2 s (2012-04-29: 0.0165 / 0.0450 / 0.0438 rad at 0.1 / 0.2 / 0.4 s;
  KITTI 00 keeps growing: 0.0032 / 0.0093 / 0.0201). This fits R2: from 5 to 2.5 Hz the ICP rotation deviation barely
  changes (0.0376 -> 0.0402), so iterations do not rise.
- On NCLT the error is mostly about the roll and yaw axes (0.2 s: roll 0.015-0.023, yaw 0.016-0.020, pitch 0.008 rad,
  median |component|, dataset body frame x forward, z down). The 2012-04-29 roll rate has its spectral peak at 1.95 Hz
  (pitch 0.86 Hz): a side-to-side rocking of about 2 Hz would make a constant-velocity guess poor at any rate near or
  below the sensor's 10 Hz. Hypothesis only; not tested.

## 2026-12-27: paper updated with experiment R
- "Why NCLT is slower" gains a second paragraph: R1, R3 met, R2 not met; registered reading "mainly the platform's
  motion; the 5 Hz rate adds to it"; caveats (no 10 Hz NCLT lidar run, smoothed ground truth, guess->iterations link
  post hoc). Limitations and the discussion's motion-prior sentence updated. Roll-rocking hypothesis not in the paper.
## 2026-12-27: experiment V (does a better motion guess remove NCLT's extra ICP iterations?), fixed BEFORE the V runs
- Why: the paper's link "poor constant-velocity guess -> wide adaptive threshold -> ~3x ICP iterations" is post hoc
  (C and R post-hoc entries). V tests it by intervention, and tests the paper's untested remedy "a better motion
  prior, for example from an IMU" (Yassine asked on 2026-12-27 for all tests the paper still needs).
- Design: KISS-ICP odometry only (default KISS-ICP config as in R-ICP, counters build, condition I, every scan), only
  the initial guess changes; ICP still estimates the pose. scripts/prior_test.py, scripts/run_prior.sh (10 runs in
  parallel, 2 TBB threads each, unpinned: counts, not timing). Modes:
  - cv: KISS-ICP's own constant-velocity guess (baseline);
  - oracle: relative ground-truth motion between the two scans (loader ground truth, rotation re-projected onto SO(3));
  - odom: relative motion from NCLT's odometry_mu_100hz.csv (onboard wheel odometry + gyro, 6-DOF), nearest sample;
  - imu: odom translation with the rotation from the raw MS25 gyro (ms25.csv, ~50 Hz) integrated between the scans.
  Sessions: NCLT 2012-04-29 and 2012-08-04 (tuning sessions), all four modes; KITTI 00 cv and oracle (control).
- Seen before writing the predictions (implementation smoke test, smoke session 2013-01-10, first 400 scans, not a
  result): medians cv / oracle / odom / imu: sigma 2.17 / 1.27 / 1.27 / 1.10 m, iterations 27 / 24 / 24 / 24,
  rotation deviation 0.0214 / 0.0127 / 0.0128 / 0.0109 rad. KITTI 05 first 300 scans cv / oracle: iterations 16 / 13.
  An abort on the first oracle attempt (Sophus: float32 ground-truth rotation not orthogonal) was fixed by re-projecting
  the relative rotation onto SO(3).
- Predictions (confidence), medians over all scans of each run:
  - V1 (low, after the smoke test): the oracle guess lowers NCLT ICP iterations by >= 30% vs cv on both sessions
    (the mechanism as the paper words it).
  - V2 (medium): the oracle guess lowers NCLT sigma by >= 30% vs cv on both sessions.
  - V3 (medium): with the oracle guess NCLT still needs more iterations than KITTI 00 with the oracle guess, on both
    sessions (the guess does not account for the whole gap).
  - V4 (medium): odom gives iterations within +-10% of oracle on both sessions.
  - V5 (low): imu gives lower sigma than odom on both sessions.
- Acceptance: V1 met -> "a better motion guess removes a substantial part of NCLT's extra iterations (tested by
  intervention)". V1 not met -> "a better guess does not remove most of the extra iterations; the post-hoc link from
  the guess to the iterations is not supported, and what drives the iterations stays open". In both cases we report
  the share of the NCLT-KITTI iteration gap that the oracle removes, and (descriptive, not judged) the odometry-only
  ATE of cv / odom / imu (oracle ATE is not a fair accuracy number and is not reported as one).
- Est. 30-40 min on the laptop (AC). Analysis: scripts/prior_analyse.py.

## 2026-12-27: experiment K (accuracy vs computation, and stage timings), fixed BEFORE any K run
- Why: Prof. Noura's feedback (relayed by Yassine, 2026-12-23) asks for an accuracy-computation trade-off; the paper
  says skipping scans or lowering the per-scan registration cost would trade accuracy for timeliness, but did not
  measure it. The outside review asked for finer stage timings. Yassine asked on 2026-12-27 for all tests still needed.
- Build: the T build (.venv-hessian), with three env-gated additions that are off unless set (environment change,
  logged here): KS_STRIDE=<k> (process every k-th scan; dataset, ground truth and frame timestamps strided alike) and
  KS_PRIOR=<npy> (per-scan motion prior) in third_party/kiss_slam_hessian/pipeline.py; KS_STAGES=<file> (per
  register_frame: preprocess, voxelize, ICP, update, perf_counter_ns) in third_party/kiss_icp_hessian/kiss_icp.py,
  copied by scripts/build_hessian_env.sh. With none set, the code path is T's apart from one None check per scan.
- Protocol as T: P2 (CPUs 4,6, max_num_threads 2), condition I, 2.6 GHz pin (sudo scripts/pin_freq.sh, by Yassine),
  turbo off, AC power, ONE job at a time and only when no other experiment runs (scripts/run_tradeoff.sh waits for all
  of these before each run). Run list and order: scripts/tradeoff_runs.txt.
- Gate K0: KITTI 05, default config, stage timers on, one run: per-scan median and p99 within 5% of the mean of
  T_I_P2_05_r1-r3. If not: stop, log, fix the implementation only.
- Stage timings (descriptive, not judged): default config with stage timers, r1, on KITTI 00, KITTI 05 (= K0) and NCLT
  2012-04-29.
- Knobs, 3 runs each, on KITTI 00, KITTI 05 and NCLT 2012-04-29 (tuning session; KITTI 08 is a test sequence and is
  not used for accuracy): S2 = every 2nd scan (KITTI 5 Hz, NCLT 2.5 Hz; the stream's period doubles to 200 / 400 ms);
  C20 = at most 20 ICP iterations per scan (default 500). Baseline: T_I_P2 r1-r3 (same build, same pin, same config).
- Metrics: total processing time (sum of per-scan totals), per-scan median / p99 / max, share of scans over the period
  of the processed stream (KITTI 100 ms x stride, NCLT 200 ms x stride); accuracy ATE (evo_ape kitti -a), KITTI %
  (pipeline log), closures. Rule as T: a difference counts if the 3-run ranges are disjoint AND the means differ by
  more than 5% (timing); for accuracy, disjoint ranges.
- Predictions (confidence):
  - K1 (high): S2 lowers total processing time by >= 40% vs baseline on all three sequences.
  - K2 (medium): S2 makes the KITTI % worse beyond noise on KITTI 00 and 05.
  - K3 (low): S2 leaves NCLT 2012-04-29 ATE within noise.
  - K4 (medium): C20 lowers NCLT 2012-04-29 mean per-scan time by >= 25% (beyond noise) and changes KITTI 00 and 05
    mean per-scan time by less than 10%.
  - K5 (low): C20 leaves NCLT 2012-04-29 ATE and KITTI % within noise.
  - K6 (low): with S2, the share of scans over the doubled period is under 1% on KITTI and under 5% on NCLT.
- A motion-prior configuration (P) is added only if experiment V shows a prior lowers the iterations, by an amendment
  registered before its runs.
- Est. 3.7 h of laptop time at P2, after V ends. Analysis: scripts/tradeoff_analyse.py.

## 2026-12-28: V and K, implementation log (nothing judged)
- The laptop slept overnight (2026-12-27 evening to 2026-12-28 ~13:00) although the runs were under systemd-inhibit
  (logind ignores inhibitors for the lid switch by default). The ten V runs were paused, not lost: at 13:12 the 2012-04-29
  runs were at 72-80% and the 2012-08-04 runs at 54-61%. Counts do not depend on timing, so V is unaffected.
- Yassine pinned the clock (2.6 GHz, turbo off, governor performance on CPUs 2,4,6,8) and asked to start the runs
  (2026-12-28 13:12). To let K run on an otherwise idle machine without waiting ~1 h more, the four V 2012-08-04 runs
  were paused with SIGSTOP at 13:13 and are resumed with SIGCONT after K ends (results/prior/V_resume.out); the
  2012-04-29 V runs finish first. run_tradeoff.sh's idle check now ignores stopped processes (pgrep -r R,S,D).
- Desktop load at K start: Firefox at about two cores; logged per run in each .sysstate (loadavg). Gate K0 checks
  that per-scan timing still matches T's within 5%.

## 2026-12-28: experiment V-th (does the wide adaptive threshold drive NCLT's iterations?), fixed BEFORE the V-th runs
- Seen before writing this (V runs done so far; V verdicts wait for 2012-08-04): on NCLT 2012-04-29 the oracle guess
  cuts median iterations only 46 -> 41 (sigma 4.85 -> 3.31 m), odometry 41, gyro 40 (sigma 2.61 m); on KITTI 00
  16 -> 14. Even with the true motion as the guess, ICP's result differs from it by 0.025 rad (median) on NCLT
  against 0.001 rad on KITTI. KISS-ICP's sigma is a running RMS over the whole run, so it is nearly constant within a
  run (3-5 m for 93% of NCLT scans); per scan, iterations follow the deviation (Spearman 0.48), not sigma (-0.03).
- Test: KISS-ICP odometry only, counters build, adaptive threshold replaced by a fixed one of 0.5 m (KITTI's adaptive
  sigma is 0.35-0.50 m), on NCLT 2012-04-29 with the cv and the imu guess, and on KITTI 00 with cv (control).
  scripts/run_prior_th.sh (starts after experiment K ends; 3 runs in parallel, 2 threads each). Same counters as V.
- Predictions (confidence):
  - VT1 (low): with the 0.5 m threshold, NCLT 2012-04-29 median iterations fall by >= 30% vs the adaptive cv run (46).
  - VT2 (medium): KITTI 00 with the 0.5 m threshold: median iterations within +-15% of the adaptive cv run (16).
- Acceptance: VT1 met -> "the width of the adaptive threshold drives NCLT's extra iterations"; not met -> "neither a
  better guess nor a KITTI-like threshold removes NCLT's extra iterations; the cause stays open". Odometry-only ATE is
  reported descriptively (a fixed threshold is not proposed as a fix).
- Clarification (2026-12-28 ~15:20, before any V-th run; K still running): VT1 is judged on the cv run with the fixed
  threshold, where only the threshold differs from the adaptive cv run; the imu run with the fixed threshold is
  descriptive. Also descriptive: the share of the 2012-04-29 vs KITTI 00 iteration gap (adaptive cv) that the fixed
  threshold removes, as V reports for the oracle guess. Analysis: scripts/prior_th_analyse.py.

## 2026-12-28: experiment K run and verdicts -> K0, K1, K3, K4, K6 MET; K2, K5 NOT MET
- Runs: all 21 (K0, two stage-timed default runs, 18 knob runs) on 2026-12-28 13:33-16:36, one at a time, P2 (CPUs 4,6,
  2 threads), 2.6 GHz pin, turbo off, AC; no failure. Load average at each run start 1.6-3.1 (Firefox at about two
  cores); the first three runs started while the 15-min load average was still decaying from the paused V runs (5-10).
  Files: results/tradeoff/K_verdicts.txt, K_summary.csv, per-scan *.jsonl, *.stages.jsonl, *.sysstate, *.time.
- Gate K0 MET: KITTI 05 median 37.43 vs 37.75 ms (T_I_P2_05 mean), p99 97.27 vs 98.33 ms.
- Ranges over 3 runs (baseline D = T_I_P2 r1-r3): total s | mean ms | p99 ms | share over the period of the processed
  stream | ATE m | KITTI % | closures
  - KITTI 00: D 181.2-187.4 | 39.9-41.3 | 90.8-101.2 | 0.88-1.04% | 0.907-0.932 | 0.573-0.577 | 7;
    S2 95.4-96.3 | 42.0-42.4 | 165-168 | 0.62% | 1.166 | 0.651 | 6; C20 175.9-177.5 | 38.7-39.1 | 71.9-72.2 | 0.70% |
    0.880-0.904 | 0.570-0.572 | 6.
  - KITTI 05: D 115.3-118.9 | 41.8-43.1 | 96.4-100.1 | 0.91-1.01% | 0.661 | 0.517 | 5; S2 59.5-60.1 | 43.1-43.5 |
    153-164 | 0.65% | 0.597 | 0.456 | 5; C20 112.4-112.8 | 40.7-40.9 | 81.0-82.2 | 0.69-0.72% | 0.641-0.642 | 0.504 | 5.
  - NCLT 2012-04-29: D 2357-2368 | 181.8-182.7 | 560-567 | 32.6-33.1% | 2.18-12.12 | 1.425-1.723 | 3;
    S2 960-969 | 148.1-149.5 | 447-456 | 1.71-1.87% (over 400 ms) | 1.27-3.52 | 1.422-1.611 | 3;
    C20 1139-1156 | 87.9-89.2 | 182-194 | 0.41-0.77% | 20.0-24.6 | 5.77-6.83 | 1-2.
- K1 MET: S2 total time -48% (00), -49% (05), -59% (2012-04-29), ranges disjoint.
- K2 NOT MET: S2 makes the KITTI % worse on 00 (0.573-0.577 -> 0.651) but better on 05 (0.517 -> 0.456).
- K3 MET: S2 NCLT ATE 1.27-3.52 m overlaps the baseline 2.18-12.12 m. Weak: the baseline spread is wide.
- K4 MET: C20 NCLT mean per-scan time -51% (182 -> 88 ms, disjoint); KITTI 00 and 05 mean -4% (under 10%; also
  under the 5% rule, so no counted timing difference on KITTI).
- K5 NOT MET: C20 NCLT ATE 20.0-24.6 m (baseline 2.18-12.12) and KITTI % 5.77-6.83 (baseline 1.425-1.723), about 4x
  worse, closures 1-2 instead of 3.
- K6 MET: S2 share of scans over the doubled period 0.62% (00), 0.65% (05), 1.71-1.87% (2012-04-29).
- Reading (descriptive, no acceptance sentence was registered for K): skipping every second scan halves the total
  compute everywhere; on KITTI the per-scan cost does not fall (mean +2 to +4%, p99 +60 to +74%, since each scan
  carries twice the motion) but the doubled period absorbs it; accuracy changes are mixed on KITTI and within NCLT's
  wide noise. Capping ICP at 20 iterations is nearly free on KITTI (p99 -17 to -25%, accuracy unchanged) but on NCLT
  it buys real time (0.4-0.8% over 200 ms instead of 33%) at a ~4x loss in KITTI %: NCLT's extra iterations do
  needed work.
- Stage timings (descriptive; share of the summed per-scan total, median ms), stage-timed default runs r1:
  - KITTI 00: ICP 67.2% (24.5), voxelize 10.0% (4.1), preprocess 2.1% (0.8), odometry map update 3.5% (1.4),
    SLAM mapping 13.1% (5.3), node/closure bursts 4.1%; per-scan median 36.3 ms.
  - KITTI 05 (K0): ICP 66.9% (25.2), voxelize 10.1% (4.2), preprocess 2.0% (0.8), update 3.7% (1.5), SLAM mapping
    13.4% (5.5), bursts 4.0%; median 37.4 ms.
  - NCLT 2012-04-29: ICP 94.6% (144.8), voxelize 1.2% (2.1), preprocess 0.3% (0.5), update 1.1% (2.0), SLAM mapping
    2.1% (3.7), bursts 0.8%; median 153.2 ms. Every stage other than ICP is cheaper on NCLT.
  The stage table was extended after seeing the r1 stage data with the rest of each scan (SLAM mapping, bursts) from
  the timing records of the same scans; descriptive only.
- Motion-prior configuration P: not run. Decided before K started (2026-12-28 ~13:30), logged now: V on 2012-04-29
  showed the oracle guess cuts median iterations only 46 -> 41 (-11%) and the gyro guess 46 -> 40 (-13%), so the
  expected time saving is far below the two knobs tested; no amendment was registered.

## 2026-12-28: paper updated with experiment K (drafted before the V / V-th verdicts)
- New Section "Trading accuracy for time" (H6 = K1-K6; table of D/S2/C20), stage timings added to "Where the time
  goes", abstract (147 words), RQ, contributions, discussion resource axis, verdict table, limitations, conclusion.
  The motion-prior sentence in the discussion and the "Why NCLT is slower" wording wait for V / V-th.
## 2026-12-28: experiment V verdicts -> V3, V4, V5 MET; V1, V2 NOT MET; "a better guess does not remove most of the extra iterations"
- Runs: all ten complete (KITTI 00 cv / oracle on 2026-12-27; NCLT 2012-04-29 four modes by 13:34 on 2026-12-28;
  NCLT 2012-08-04 four modes paused by SIGSTOP during K, resumed 16:37, done 17:06). Scan counts: 4541 / 12962 / 24014.
  Files: results/prior/V_verdicts.txt, V_<seq>_<mode>.jsonl (counters) and .npz (poses, ground truth), V_driver.out.
- Medians (sigma m | iterations | rotation deviation rad | translation deviation m | neighbour points 1e6):
  - 2012-04-29: cv 4.85 | 46 | 0.0376 | 0.202 | 24.5; oracle 3.31 | 41 | 0.0250 | 0.115 | 21.6;
    odom 3.34 | 41 | 0.0253 | 0.115 | 21.7; imu 2.61 | 40 | 0.0196 | 0.113 | 21.1.
  - 2012-08-04: cv 4.29 | 36 | 0.0313 | 0.167 | 14.6; oracle 3.09 | 33 | 0.0239 | 0.098 | 13.6;
    odom 3.11 | 33 | 0.0241 | 0.098 | 13.6; imu 2.53 | 32 | 0.0199 | 0.098 | 13.2.
  - KITTI 00: cv 0.50 | 16 | 0.0032 | 0.034 | 3.4; oracle 0.32 | 14 | 0.0010 | 0.021 | 2.9.
- V1 NOT MET: the oracle guess lowers NCLT iterations by 11% (46 -> 41) and 8% (36 -> 33), not >= 30%.
- V2 NOT MET: the oracle guess lowers NCLT sigma by 32% (2012-04-29) but 28% (2012-08-04); needed >= 30% on both.
- V3 MET: with the oracle guess NCLT still needs 41 / 33 iterations against KITTI 00's 14.
- V4 MET: odom gives the same median iterations as oracle on both sessions (41, 33).
- V5 MET: imu gives lower sigma than odom on both sessions (2.61 vs 3.34, 2.53 vs 3.11 m).
- Acceptance (V1 not met): "a better guess does not remove most of the extra iterations; the post-hoc link from the
  guess to the iterations is not supported, and what drives the iterations stays open". The oracle removes 17%
  (2012-04-29) and 15% (2012-08-04) of the NCLT - KITTI 00 iteration gap (cv).
- Descriptive (not judged): odometry-only ATE (rigid alignment) cv / odom / imu: 2012-04-29 4.61 / 1.42 / 1.33 m;
  2012-08-04 30.89 / 18.68 / 14.83 m; KITTI 00 cv 3.50 m. A better guess improves odometry accuracy 2-3x on NCLT
  although it barely changes the iterations: an IMU or wheel-odometry prior helps accuracy, not computation.
- Consequence for the paper: the sentence that the poor constant-velocity guess explains NCLT's extra iterations has
  to go or be weakened to "is associated with" (post hoc), and the remedy "a better motion prior lowers the cost" is
  not supported; the remedy is supported for accuracy only.

## 2026-12-28: experiment V-th verdicts -> VT2 MET; VT1 NOT MET; "neither a better guess nor a KITTI-like threshold removes NCLT's extra iterations; the cause stays open"
- Runs: all three complete (KITTI 00 cv done 16:44; NCLT 2012-04-29 imu 17:40 and cv 17:51), started after K ended,
  in parallel with the resumed V 2012-08-04 runs until 17:06 (counts, not timing). Files: results/prior/VT_verdicts.txt,
  VT_<seq>_<mode>_fix0.5.jsonl and .npz, VT_driver.out.
- Medians over all scans (iterations median / p90 / max | rotation deviation rad | final correspondences | neighbour
  points 1e6 | odometry-only ATE m), adaptive vs fixed 0.5 m:
  - 2012-04-29 cv: 46 / 77 / 228 | 0.0376 | 2243 | 24.5 | 4.61 vs 58 / 105 / 392 | 0.0376 | 2242 | 30.5 | 4.05.
  - 2012-04-29 imu: 40 / 68 / 265 | 0.0196 | 2243 | 21.1 | 1.33 vs 46 / 83 / 388 | 0.0194 | 2242 | 24.1 | 1.14.
  - KITTI 00 cv: 16 / 24 / 48 | 0.0032 | 1483 | 3.43 | 3.50 vs 16 / 24 / 55 | 0.0032 | 1483 | 3.45 | 3.40.
- VT1 NOT MET: the fixed 0.5 m threshold raises NCLT median iterations by 26% (46 -> 58) instead of lowering them
  (+15% with the imu guess, 40 -> 46).
- VT2 MET: KITTI 00 unchanged (16 -> 16).
- Acceptance (VT1 not met): "neither a better guess nor a KITTI-like threshold removes NCLT's extra iterations; the
  cause stays open". The fixed threshold widens the 2012-04-29 - KITTI 00 gap (cv) by 40%; with the imu guess it
  removes none of it.
- Descriptive (not judged, single runs): the number of final correspondences is the same under both thresholds (almost
  every downsampled point lies within 1.5 m at convergence), so the threshold mainly changes the kernel's weighting,
  not which points are used; odometry-only ATE is slightly lower with the fixed threshold.
- Consequence for the paper: the chain "poor guess -> wide adaptive threshold -> more iterations" is not supported by
  intervention (V and V-th) and should be dropped. Supported: NCLT needs 2.2-3.3x the iterations and 1.6-1.7x the
  neighbour points per query (C); ICP is 95% of NCLT scan time against 67% on KITTI (K stages); capping iterations
  makes NCLT real time at ~4x drift (K); a better prior improves odometry accuracy 2-3x but not the iterations (V).
  What drives the extra iterations is open.

## 2026-12-28: paper final revision with V and V-th
- "Why NCLT is slower": V (V1, V2 not met) and V-th (VT1 not met, one session) reported; the chain "poor guess ->
  wide threshold -> more iterations" is no longer stated as a reason; cause of the extra iterations left open.
  Discussion: motion prior = accuracy remedy (ATEs quoted), not computation. Limitations updated. No PENDING.
