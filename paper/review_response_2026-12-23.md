# Response to the pre-submission review (23 Dec 2026)

The review was written on the **old** manuscript ("When Accurate Loop Closures Hurt Local Accuracy…"). The restructured version ("Where the Deadline Goes…", ced28dc) already covered part of it. This table shows the status of every remark in the current version (commit listed in the reply).

| Remark | Status | Where / what |
|---|---|---|
| Reframe around timing; one RQ on timing; new title | **Already done** (restructure 23 Dec) | Title, RQ, H1–H5 timing-first, Sections 4–7. The reviewer's proposed title is an option; we kept ours. |
| M1 meaning of the 100 ms threshold | **Done now** | New "Timing model" paragraph (Sec. 3): one periodic task, T = 100 ms, implicit deadline = period, output = per-scan pose; closure detection runs in the same job in KISS-SLAM but could be asynchronous; it is a scan-period threshold, not a vehicle deadline. |
| M2 processing time vs online response time | **Done now** (FIFO replay already existed) | Same paragraph: we measure processing time, not sensor-to-output latency; FIFO backlog recurrence B[k+1] = max(0, B[k]+C[k]−T) stated as a model-based illustration. |
| M3 stage breakdown, workload counters, NCLT cause | **Partly** | Registration / rest / burst shares, detection vs optimization were already in. Finer stages (voxelization, correspondence search) and counters (points per scan, ICP iterations, map size) **are not in the traces**: they need new instrumented runs on the laptop. NCLT cause is still the one PENDING paragraph (other thread). |
| Burst / consecutive-miss analysis | **Already done + extended** | Longest miss runs were in. **New post-hoc analysis:** P(miss after a miss) 0.83–0.93 vs 0.06–0.28 after a met scan on NCLT; weakly-hard view (max misses in any 10/100 scans). Linked to Markov and weakly-hard RT literature. |
| M4 statistics (3 runs, ranges) | **Limitation stated** | No confidence intervals possible from 3 runs; units are sequences/sessions. More NCLT runs need the laptop. |
| M5 closure audit too broad | **Done** | The text now says the audit covered 00/02/05 only; validation/test closures were not audited. Abstract never claimed it. |
| M6 Hessian conclusion; NEES reference | **Done** | Hessian result qualified as one untuned configuration; NEES medians compared with χ²₆ median 5.35 (means 0.54–0.74 vs 6). |
| M7 external validity | **Done (text)** | Limitations: no embedded generalization, core restriction does not isolate interference. Embedded-board replication not feasible before the deadline. |
| M8 KITTI 09 change; weight convention; 2.3% vs 2% | **Done** | 09: residual pipeline difference (−0.4% to +2.5%) stated as not traced. W is in g2o's half-angle convention (= 250 in angle-axis), stated once. T0: the rule bounds *slowdown*; overhead was −2.3% (timed runs faster). |
| Related work: RT task models, miss probability | **Done** | Added Gomez et al. 2026 (RTS, ROS 2 MPSoC model), Friebe et al. 2024 (RTS, Markov deadline-miss bounds), Bernat et al. 2001 (weakly hard). DOIs verified on Crossref. |
| New finding from the review's angle | **Added** | KITTI 08, 2 cores: Hessian weights raise misses 5.9% → 7.2% (~22%) from a 4.4% median increase: small costs matter near the threshold. Text that said "few percent at most" corrected. |
| ≥50% African-affiliated authors | **Yassine / Noura** | Admin: confirm when the author list is set. |
| Anonymity of repo and documents | **Yassine must check** | 263 files in the repo contain your name, MedTech, Noura's name or home paths (LICENSE, paper/title_page.tex, results/*.time, patches, DECISIONS.md). The anonymous.4open.science mirror must list those terms for replacement, and title_page.tex should be excluded. I could not open the mirror from here to check it. |
| Title page, declarations, data statement | **Partly** | Data availability statement is in; declarations go on the title page / portal. |
| Deadline-aware scheduling mechanism | **Not done** | Future work (the paper already names moving detection off the critical path as untested). |
