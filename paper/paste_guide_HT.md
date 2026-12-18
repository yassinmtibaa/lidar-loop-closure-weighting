# Paste guide: experiments H and T into the Overleaf paper (2026-12-18)

Each block says where it goes in Overleaf. They are taken from the compiled, checked `main.tex` in this folder (also in repo `paper/main.tex`), which compiles to 18 pages with no errors or overfull boxes.

**Figure to add:** upload `timing_ecdf.pdf` (this folder) into Overleaf's `figures/` folder. Block 5 includes it with `\includegraphics[width=\linewidth]{timing_ecdf.pdf}`. A PNG copy is here too if you want to look at it.

**Tables:** two new tables (Experiment H ranges, run-time cost), both inside blocks 4 and 5. No new packages needed (`booktabs` already loaded).

**Still pending after this (not touched):** the related-work paragraph on timing of LiDAR SLAM on constrained platforms (needs a sourced survey) and the anonymized repository link.

## 1. Abstract

Replace the whole `\abstract{...}` block (it ends just before `\keywords`). 144 words.

```latex
\abstract{Pose-graph LiDAR SLAM corrects drift with loop closures, and each constraint's information matrix
decides where a correction goes, yet many open-source systems use identity matrices. In KISS-SLAM, loop
closure can reduce local accuracy even when every closure is correct. We ask whether the rotation-to-translation
weighting explains this, whether a fixed rotation weight corrects it on held-out data and on a second dataset,
and what fixed and per-scan Hessian weights cost on two or four CPU cores. Every prediction was
registered before its run. On held-out KITTI sequence 08, a weight chosen on tuning data lowers local error from
0.954\% to 0.841\% and ATE from 2.52\,m to 2.13\,m. On NCLT, it fails its transfer test, and untuned Hessian
weights are no better than identity. Neither weighting adds more than 5\% per-scan latency, but on two cores
45--77\% of NCLT scans exceed the 100\,ms LiDAR period.}
```

## 2. Introduction, hypotheses H5 and H6

In the `description` list under **Hypotheses**, replace the two items `\item[H5 ...]` and `\item[H6 ...]` (both still contain `\pending{final wording ...}`).

```latex
  \item[H5 (Hessian weights).] On the NCLT tuning sessions, untuned ICP-Hessian odometry weights give ATE within
        noise of identity weights but worse local accuracy, are within noise of the fixed weight, and yield
        under-confident covariances.
  \item[H6 (run-time cost).] On two or four cores, the fixed weight adds no measurable per-scan latency,
        optimization time or memory over identity weights, while ICP-Hessian weights add a measurable per-scan
        cost of less than 20\%. With identity weights on two cores, the 99th-percentile latency stays under the
        100\,ms LiDAR period on KITTI while the maximum exceeds it, and NCLT's 32-beam scans are processed faster
        than KITTI's 64-beam scans.
```

## 3. Experimental setup, Timing protocol (correction)

Replace the whole `\paragraph{Timing protocol.}` paragraph. The old text says the clock was NOT fixed; it was fixed at 2.6 GHz with turbo off (you allowed the root change on 13 Dec), so the old text is now wrong.

```latex
\paragraph{Timing protocol.} Timing runs restrict the process to two (P2) or four (P4) performance cores, one
hardware thread per core, with the registration thread count set to match; they run one at a time, on mains
power, with no other experiment running (desktop applications stayed open; the one-minute load average, recorded
for every run, had a median of 2.2). The clock of the timing cores was fixed at the 2.6\,GHz base frequency with
turbo disabled, so that frequency scaling cannot masquerade as a weighting cost; the setting was checked before
every run, and the one run during which the governor was reset is kept after a check that its latencies match the
other runs at the same scans. Each sequence, platform and weighting was run three times, with the order of the
weightings rotated between repeats. Events are timed with a monotonic nanosecond clock and written to disk at
the end of each run; each scan is loaded before its timer starts. Peak memory is the process's peak resident
set size. Before any timing run, the instrumentation overhead was measured on KITTI~05 (P4, identity weights,
three runs with and without timing): the timed runs were 2.3\% faster on average, within run-to-run variation and
inside the pre-registered 2\% bound (this check ran before the clock was fixed). All three weightings are timed in
the same source build, with the Hessian computation switched off for identity and $W$. Measured maxima are observations on this hardware, not worst-case execution
time bounds.
```

## 4. Section H5 (ICP-Hessian weights), results

Keep `\paragraph{Protocol.}` as it is. Replace the line `\paragraph{Results.} \pending{experiment H results ...}` with this (two paragraphs, Table 5, verdict sentence).

```latex
\paragraph{Shape and consistency of the weights.} Before any SLAM run, one KISS-ICP pass per session measured the
weights themselves. The median ratio of rotational to translational information (trace of each block, rotation per
rad$^2$) is 714, 710 and 582 on the three sessions, inside the predicted range of 50--1000; in the same convention
$W=10^3$ corresponds to 250, so the Hessian weights rotation two to three times more heavily than the fixed weight.
The eigenvalue clamp, predicted to bind on fewer than 1\% of frames, binds on 32\%, 11\% and 43\%, mostly on vertical
translation; that prediction is not met, and the clamp was not changed. Against ground-truth frame-to-frame motion,
the median NEES is 0.29--0.46 (a consistent six-dimensional covariance would give a mean of 6): the normalized
Hessian is strongly under-confident, as predicted.

\paragraph{Accuracy.} Table~\ref{tab:hessian} gives the three-run ranges. Against identity, the Hessian weights leave
ATE within noise on all three sessions but worsen local error beyond noise on 2012-01-15; the prediction that they
would worsen local error on at least two sessions is therefore not met. Against $W=10^3$, they are worse beyond noise
in local error on 2012-01-15 and 2012-04-29 and in ATE on 2012-04-29, and within noise on 2012-08-04; the prediction
that the two would be within noise on at least two sessions is not met. By the acceptance rule, untuned ICP-Hessian
weights are better than neither identity nor the fixed weight on the NCLT tuning sessions. As registered, no
validation runs and no tuned variant (scaled Hessian, other clamp) followed.

\begin{table}[h]
\caption{Experiment H on the NCLT tuning sessions: ranges over three runs for identity (I), fixed $W=10^3$ (W) and
untuned ICP-Hessian odometry weights (H). I and W are the runs of Table~\ref{tab:nclt}. Italic: H worse than I beyond
noise; $^\dagger$: H worse than W beyond noise. H is better than I or W beyond noise nowhere.}\label{tab:hessian}
\small
\setlength{\tabcolsep}{4pt}
\begin{tabular}{lcccccc}
\toprule
 & \multicolumn{3}{c}{KITTI trans.\ error (\%)} & \multicolumn{3}{c}{ATE (m)} \\
\cmidrule(lr){2-4}\cmidrule(lr){5-7}
Session & I & W & H & I & W & H \\
\midrule
2012-01-15 & 1.395--1.397 & 1.373--1.413 & \textit{1.590--1.660}$^\dagger$ & 2.32--3.08 & 2.71--3.08 & 2.97--3.38 \\
2012-04-29 & 1.415--1.474 & 1.398--1.408 & 1.425--1.431$^\dagger$ & 2.01--6.37 & 1.74--2.00 & 2.11--2.19$^\dagger$ \\
2012-08-04 & 1.638--1.887 & 1.666--1.762 & 1.709--1.940 & 2.92--5.96 & 2.60--5.42 & 3.15--5.41 \\
\bottomrule
\end{tabular}
\end{table}

H5 is partly supported: the ATE and consistency predictions hold, the local-accuracy and fixed-weight predictions do
not, and the Hessian weights do not improve on either alternative. This holds for the graph used here, with our
propagation for local-map factors; it does not contradict the gains reported by \citet{gupta2026retroslam} on a
different graph and different datasets.
```

## 5. Section H6 (run-time cost), results

Replace `\paragraph{Results.} \pending{experiment T results ...}` with this (protocol, Table 6, Figure 2, four paragraphs). **Needs the figure file `timing_ecdf.pdf` uploaded to your Overleaf `figures/` folder.**

```latex
\paragraph{Protocol.} Identity, $W=10^3$ and Hessian weights were timed on KITTI 00, 05 and 08 and on the three NCLT
tuning sessions, at P2 and P4, three runs each (108 runs), with the protocol of Section~\ref{sec:setup}. Accuracy is
not judged from these runs. Table~\ref{tab:timing} gives the identity baseline and the relative cost of the other two
weightings; Figure~\ref{fig:timing} shows the distribution of per-scan latency.

\begin{table}[h]
\caption{Run-time cost at a fixed 2.6\,GHz. Left: identity weights (I), ranges over three runs of the per-scan
median, worst-run 99th percentile (p99) and maximum, share of scans over the 100\,ms LiDAR period, and peak memory.
Right: change of the mean per-scan median for $W=10^3$ and Hessian (H) weights relative to I, and the median time of
the Hessian computation per scan. K: KITTI; N: NCLT session 2012-MM-DD. No change reaches the 5\% threshold of the comparison rule.}\label{tab:timing}
\footnotesize
\setlength{\tabcolsep}{3pt}
\begin{tabular}{llrrrrrrrr}
\toprule
 & & \multicolumn{5}{c}{Identity (I)} & \multicolumn{3}{c}{Cost vs I} \\
\cmidrule(lr){3-7}\cmidrule(lr){8-10}
Seq. & Cores & Median & p99 & Max & $>$100\,ms & RSS & W & H & Hess. \\
 & & (ms) & (ms) & (ms) & & (GB) & & & (ms) \\
\midrule
K 00 & 2 & 35.6--36.5 & 101 & 659 & 0.9--1.0\% & 1.2 & $-$0.8\% & +3.4\% & 1.5 \\
         & 4 & 24.1--25.4 & 60 & 492 & 0.7\% & 1.3 & $-$1.2\% & +3.2\% & 0.8 \\
K 05 & 2 & 37.1--38.3 & 100 & 498 & 0.9--1.0\% & 1.2 & $-$0.9\% & +4.9\% & 1.7 \\
         & 4 & 24.8--24.9 & 57 & 397 & 0.7\% & 1.2 & +0.1\% & +4.0\% & 0.9 \\
K 08 & 2 & 46.5--47.6 & 148 & 1050 & 5.9\% & 1.3 & $-$0.7\% & +4.4\% & 2.0 \\
         & 4 & 30.6 & 84 & 707 & 0.7\% & 1.3 & 0.0\% & +4.1\% & 1.1 \\
\midrule
N 01-15 & 2 & 136--144 & 620 & 6488 & 64--66\% & 2.1 & $-$3.4\% & +0.3\% & 3.0 \\
                & 4 & 74--79 & 320 & 3579 & 33--37\% & 2.1 & +1.2\% & +2.7\% & 1.6 \\
N 04-29 & 2 & 154--156 & 567 & 5332 & 77\% & 1.7 & $-$2.9\% & +2.7\% & 3.2 \\
                & 4 & 83--84 & 302 & 3177 & 37--38\% & 1.7 & $-$2.4\% & +1.1\% & 1.6 \\
N 08-04 & 2 & 92--96 & 384 & 3687 & 45--48\% & 1.7 & $-$0.3\% & +0.7\% & 2.3 \\
                & 4 & 53--54 & 200 & 2252 & 13--14\% & 1.7 & $-$1.1\% & +2.7\% & 1.2 \\
\bottomrule
\end{tabular}
\end{table}

\begin{figure}[h]
\centering
\includegraphics[width=\linewidth]{timing_ecdf.pdf}
\caption{Distribution of per-scan latency with identity weights (first run of each configuration) on two cores
(left) and four cores (right) at a fixed 2.6\,GHz. Solid: KITTI (64 beams); dashed: NCLT (32 beams). Dotted line:
the 100\,ms LiDAR period. The $W=10^3$ and Hessian curves lie within a few percent of these and are omitted.}
\label{fig:timing}
\end{figure}

\paragraph{Fixed weight.} $W=10^3$ leaves the per-scan median and 99th percentile within noise of identity on all six
sequences and both platforms, changes the median optimization time per closure by $-12.8\%$ to $+0.9\%$ (predicted:
within 20\%), and changes peak memory by $-0.7\%$ to $+1.8\%$ (predicted: within 5\%). All three predictions are met:
the fixed weight is free at run time.

\paragraph{Hessian weights.} The Hessian computation itself takes 1.5--2.0\,ms per scan on two cores and
0.8--1.1\,ms on four on KITTI, and 2.3--3.2\,ms and 1.2--1.6\,ms on NCLT. On two cores it raises the per-scan median
by 3.4--4.9\% on KITTI and 0.3--2.7\% on NCLT. The prediction was an increase beyond noise; since no increase exceeds
the 5\% threshold of the comparison rule, it is not met. The Hessian weights cost less than predicted, not more.

\paragraph{Deadlines.} With identity weights on two cores, the worst-run 99th percentile is 101\,ms on KITTI 00,
100\,ms on 05 and 148\,ms on 08, so the prediction that it stays under 100\,ms on every KITTI sequence is not met. The
maximum exceeds 100\,ms on every KITTI sequence (498--1050\,ms), as predicted. The slowest scan of a run is one that
closes a local map: on those scans, loop-closure detection takes a median of 139--169\,ms on KITTI and 339--581\,ms on
NCLT, while the pose-graph optimization takes under 1\,ms. Deadline misses also occur on ordinary scans: in the first two-core run, the slowest
scan that did not close a local map took 117\,ms on KITTI 00 and 214\,ms on 08. Contrary to the prediction, NCLT is the slower dataset despite its 32-beam sensor: its per-scan
median is 92--156\,ms on two cores and 53--84\,ms on four, against 36--48\,ms and 24--31\,ms on KITTI, so 45--77\% of
NCLT scans on two cores and 13--38\% on four exceed the LiDAR period. Data loading is outside the timers, so this cost is
inside KISS-ICP and KISS-SLAM; its cause was not investigated.

H6 is partly supported: the fixed weight is free at run time, but the Hessian cost is below the threshold the
prediction required, and two of the three deadline predictions fail. On this CPU at 2.6\,GHz, neither weighting
decides whether the pipeline meets a 10\,Hz deadline; the sensor data and the closure-detection step do.
```

## 6. Discussion, verdict table rows

In Table `tab:verdicts`, replace the two rows starting `H5 &` and `H6 &`.

```latex
H5 & Untuned ICP-Hessian weights: ATE as identity, worse local error, as fixed $W$, under-confident & Partly: ATE and under-confidence met; better than neither I nor $W$ \\
H6 & Fixed $W$ free at run time; Hessian costlier; KITTI p99 within 100\,ms; NCLT faster & Partly: $W$ free; Hessian $<$5\%; p99 and NCLT not met \\
```

## 7. Discussion, final paragraph

Replace `\pending{discussion of the accuracy--cost trade-off ...}` (end of the Discussion text) with this. The sentence before it (`This reading is an interpretation, not something the experiments tested.`) stays.

```latex
The per-scan Hessian weights, the obvious geometry-dependent alternative, did not help on NCLT either: untuned, they
were better than neither identity nor the fixed weight, and their absolute scale was far from consistent. Run time is
not what separates the three weightings. The fixed weight costs nothing measurable, and the Hessian adds 1--3\,ms per
scan, under 5\% of the median. What decides whether the pipeline keeps up with a 10\,Hz sensor on two cores at
2.6\,GHz is the data and the loop-closure detection step: on KITTI, 0.7--6\% of scans miss the period, with
closure detection producing spikes of up to a second; on NCLT, 45--77\% of scans miss it on two cores, mostly outside
those spikes. For a resource-constrained deployment, the cost of a weighting choice is therefore negligible next to the cost
of the front-end and the closure detector, and an accuracy gain from weighting, where it exists, comes at no run-time
price. Why NCLT's 32-beam scans are slower to process than KITTI's 64-beam scans was not investigated; differences in
point density after voxelization or in the motion of the platform are possible explanations that were not tested.
```

## 8. Limitations

Replace the sentence that starts `Timing was measured on a core-restricted laptop CPU without a fixed clock frequency` (through `...worst-case execution time bounds.`) with this.

```latex
The Hessian weights were tested untuned, on NCLT tuning sessions only, with our own propagation for
local-map factors; their eigenvalue clamp bound far more often than predicted, and a tuned or scaled variant might
behave differently. Timing was measured on one laptop CPU restricted to two or four cores at a fixed 2.6\,GHz, with
desktop applications open, not on embedded hardware; measured maxima are not worst-case execution time bounds, and the
cause of the high per-scan cost on NCLT was not investigated.
```

## 9. Conclusion

Replace the last sentence `NCLT, a single fixed weight ... global accuracy.` plus `\pending{conclusion on Hessian weights and run-time cost}` with this.

```latex
NCLT, a single fixed weight chosen on KITTI lowers local error slightly but does not reliably keep global accuracy,
and untuned per-scan ICP-Hessian weights do no better than identity or the fixed weight. At run time, the fixed weight
is free and the Hessian weights add less than 5\% per-scan latency; on two cores at 2.6\,GHz, deadline misses come from
the data and from loop-closure detection, not from the weighting.
```
