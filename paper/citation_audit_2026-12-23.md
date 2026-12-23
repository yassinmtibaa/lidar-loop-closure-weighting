# Citation-to-claim audit (2026-12-23)

Each sentence in main.tex that cites a source was checked against that source (abstract, full text where reachable, or released code). Verdicts: **OK** = supported as written; **FIXED** = changed in main.tex; **NOTE** = supported but worth knowing.

| # | Source | Claim in the paper (before) | Verdict | What the source says / change made |
|---|---|---|---|---|
| 1 | Gupta et al. 2026b (Retro-SLAM, RA-L) | "their run-time cost has not been reported"; "do not report run time" | **FIXED (was wrong)** | Paper reports ICP + information estimation together: up to 65 ms/scan (Table V: 65.3±14.4, 36.6±18.2, 25.9±13.7 ms). Now: run time reported only together with registration, not as a separate cost. |
| 2 | Gupta et al. 2026b | Ablation gains "large on some sequences and none on others" / "absent on others" | **FIXED (overstated)** | Isotropic variant is worse on all 8 sequences in Table II; gap large on some (SB 22.13 vs 1.61 m), small on others (Sejong 173.4 vs 169.1; KAIST 2.79 vs 2.67). Now "large on some, small on others". |
| 3 | Gupta et al. 2026b | Sampled local Hessian; no KITTI/NCLT; no consistency test | OK | Fits a local quadratic by sampling the ICP cost; datasets MulRan, HeLiPR, Apollo, Newer College; no NEES/consistency test. Checked against arXiv v2. I could not open the IEEE early-access PDF, so recheck against it if the numbers changed. |
| 4 | Guadagnino et al. 2025 (KISS-SLAM) | Pose graph "whose factors all use identity information matrices" | **FIXED (not in paper)** | The paper does not state the information matrices; this comes from the released code (confirmed by the maintainer on GitHub). Now "in the released code (version 0.0.2)". |
| 5 | Vizzo 2023; Guadagnino 2025 | Faster than sensor frame rate on all presented datasets; no latency distributions | OK | Both abstracts: "operates faster than the sensor frame rate in all presented datasets". KISS-SLAM gives no numeric run times and no percentiles. |
| 6 | KISS-SLAM maintainers (GitHub issue #61, not cited) | "better estimators were left out because they were too slow" | **FIXED (wording)** | Maintainer: "other existing methods were too expensive to incorporate with real-time constraints". Wording now follows that. Not cited formally, because the issue shows Yassine's GitHub name (double-anonymous). |
| 7 | Huang et al. 2010 | "pose-graph SLAM becomes linear once orientations are known" | **FIXED (not stated)** | The paper identifies orientation (error) as a main source of SLAM's nonlinearity, but does not state that claim. Now "identify robot orientation as a main source of the nonlinearity of SLAM". |
| 8 | Rosen et al. 2019 (SE-Sync) | Noise model has separate rotational and translational precisions | OK | Langevin rotation noise with concentration κ_ij, Gaussian translation noise with precision τ_ij, per edge. |
| 9 | Brossard et al. 2020 | Closed-form estimates found "overconfident" | **FIXED (more precise)** | Abstract: assuming white sensor noise leads to overoptimism (bias). Now says exactly that. |
| 10 | Landry et al. 2019 (CELLO-3D) | Grouped as "found overconfident and corrected" | **FIXED** | Data-driven ICP covariance, better than closed forms; it does not state the direction of the error. Now "estimated ICP covariances from data". |
| 11 | Qiu et al. 2025 (MAC-VO) | Grouped with ICP covariance correction | **FIXED (misattributed)** | Stereo *visual* odometry with learned matching uncertainty, not ICP. Now cited as related work on learned uncertainty for VO. |
| 12 | Zhao et al. 2025 (SuperLoc) | Grouped with ICP covariance correction | **FIXED (misattributed)** | Predicts LiDAR alignment risk before optimization; says nothing about covariance overconfidence. Now cited for that. |
| 13 | Rønning et al. 2026 (preprint) | "LiDAR-inertial filter covariances 2–7 orders of magnitude too tight" | **FIXED (minor)** | "2 to 7 orders of magnitude too tight" is stated, but one of the four filters (I2EKF-LO) is LiDAR-only. Now "LiDAR(-inertial) odometry filters". Still a preprint. |
| 14 | Censi 2007 | Closed-form ICP covariance from the cost Hessian | OK | That is the paper's method. |
| 15 | Zhang & Singh 2016 | Information per direction depends on scene geometry | OK | Degeneracy is measured from the eigenvalues of the constraint matrix, which depends on the environment. |
| 16 | LIO-SAM, Cartographer, hdl_graph_slam | Rotation weighted more heavily with hand-picked constants in source configurations | OK / NOTE | Checked in the source code on 2026-11-01 (docs/related_work.md lists file and line). The papers themselves are cited only to identify the systems. |
| 17 | Sünderhauf 2012; Agarwal 2013; Yang 2020 | Robust back-ends reweight or reject outlier closures | OK | Switchable constraints, DCS, GNC. |
| 18 | Xu et al. 2022 (FAST-LIO2) | Mean per-scan times on a quad-core ARM board for 10 Hz datasets incl. NCLT; occasional overruns at 100 Hz | OK | Khadas VIM3 quad-core Cortex-A73; Table VI "average processing time per scan" incl. nclt; Sec. VII-B1 says the ARM run "occasionally exceeds the sampling period 10 ms". |
| 19 | Zhou et al. 2025; Sier et al. 2023; Takano 2026 | Timing paragraph | OK (checked 2026-12-18) | Checked when the paragraph was written; not rechecked today. Takano is still a preprint. |
| 20 | Geiger 2012; Carlevaris-Bianco 2016 | Dataset table (HDL-64E car; HDL-32E Segway; GPS/INS vs LiDAR+RTK ground truth) | OK | Matches both dataset papers. |
| 21 | Kümmerle 2011; Dellaert (GTSAM); Grupp (evo) | Frameworks and tools | OK | — |

**Bibliography changes made alongside the audit:**
- DOIs and page/volume data checked against Crossref and added for 27 of 30 entries. The three without a DOI are evo (software) and the Rønning and Takano preprints.
- MapClosures (IJRR) author list corrected to Gupta, Guadagnino, Mersch, Trekel, Malladi, Stachniss.
- Retro-SLAM is now cited as RA-L 2026 (early access, doi 10.1109/LRA.2026.3762828).
- The two Gupta et al. 2026 entries are now labelled 2026a and 2026b, because they had printed identically.
