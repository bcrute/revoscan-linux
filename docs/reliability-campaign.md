# The reliability campaign of September 2026

This document consolidates the 2026-09 reliability campaign records (the 31 `reliability-*.md` files), now in `docs/archive/`.
It keeps every result, decision and evidence root; the archived originals keep the per-cell tables, predeclared protocols and integrity inventories.

## 1. What the campaign was

Between 8 and 10 September 2026 a sequence of autonomous agent sessions tried
to make the live hand-held tracker (`scanner3d.multiview` chain: compacted
stride sampling to 900 points, point-to-plane ICP with ten-neighbour PCA
normals on the GPU, a 1.5 nominal-unit voxel, a 1,800-point model reference
built from eight retained frames, adjacent/keyframe/model candidates with
agreement arbitration, 60..300 depth band) register reliably enough to release.
The roadmap of 8 September declared the destination as "reliable acquisition
and reconstruction inside an explicitly tested operating envelope, including
handheld use", with safe refusal outside the envelope counted as part of
reliability and a silently bent scan counted as failure.

The campaign ran in four phases, all offline replays of saved recordings with
the production source frozen: global loop-closure corrections (L1 to G2) on
the existing 1,171-frame 14 ms recording and the older adverse and hand-held
recordings; a diagnostic round that acquired fresh recordings (static faces A
and B, slow-turntable C, the six-minute D) and tested sampling and settling
corrections (S1 to S3) and a model-normal change (R1, R2); a closed 3 x 2 x 2
combination experiment (F1, 60 cells); and a mechanism campaign M1 to M27 with
a six-case longer/hand-held Stage B for any Stage A survivor. M27 was suspended
at the owner's request on 9 September at 16:18 UTC with 37 of 80 cells scored.

Totals through M26: 695 changed trajectories, 139 whole configurations, 14,595
fixed pair checks, 134 exact observation controls, one Stage A survivor (M21),
which Stage B rejected. No quality-qualified candidate exists, and no
production tracking algorithm, calibration, firmware, scanner setting or live
mesh was changed by any of it.

### The five Stage A recordings

Every mechanism was judged on the same five recordings and the same 105 fixed
raw pairs. The pairs are revisits selected from raw image matching, not from
the tracker, and each is scored as the fraction of covalid points agreeing
within 1.5 nominal mm after applying the accepted poses.

| Case | What it is | Inputs | Fixed pairs | Role |
| --- | --- | ---: | ---: | --- |
| Static A | Fixed camera, object face A, turntable off, 20 ms, acquired 2026-09-08 as a preflight | 320 | 20 | Adverse: production drifts 27.39 nominal mm on it; must clear 90% on all twenty, no regression guard |
| Static B | Fixed camera, face B after the owner turned the object, same day | 320 | 20 | Good control |
| Moving A1 | Earlier good 20 ms turntable control | 628 settled | 13 | Good control |
| Moving A2 | Second good 20 ms turntable control | 628 settled | 14 | Good control |
| Moving C | Turntable at its slowest setting, 640 deliveries, about 111.5 s per turn, acquired 2026-09-08 | 628 settled | 15 original + 23 common | Good control; on its own the baseline is inconclusive because only 22 endpoint-separated pairs exist against the 25 required |

All five are 20/20 ms, gain 24, auto exposure off, at the baseline 4.51 raw fps.
They are development data reused across every experiment, not blind holdouts.

### The pass criterion

A whole configuration passed Stage A only if it:

- accepted every required input on every recording (2,524 inputs);
- scored at least 90% within 1.5 nominal mm on every fixed pair (the historical
  75% "coherent" flag was explicitly retired as a promotion verdict);
- lost no more than one percentage point on any originally good control pair
  (static A, being adverse, had only the 90% floor);
- reproduced the baseline exactly in observation mode before any changed run;
- was one setting for all five recordings: no per-recording method switch,
  no newly chosen best pair, no tightened crop, no imputed missing pose.

A Stage A survivor then had to pass Stage B, the six longer and hand-held
cases, under the same rules:

| Stage B case | Inputs | Fixed pairs |
| --- | ---: | ---: |
| Slow turntable D (six minutes, about three turns) | 1,609 | 65 |
| Development extended (14 ms) | 1,171 | 103 |
| Old adverse motion | 2,703 | 165 |
| Later adverse motion | 2,359 | 147 |
| Hand-held with pauses | 188 | 0 (no usable revisit roster) |
| Combined hand-held and table | 303 | 0 |

Beyond Stage B the roadmap still required live integration, five fresh
fixed-camera and five fresh hand-held loops, 15 and 30 minute endurance with
raw depth compared early/middle/late, and CAD checks on a confirmed target.
None of those stages was ever entered.

## 2. Every experiment

All evidence roots are directories under `/home/ben/scans/diagnostics/`. Each
root holds the protocol written before execution, the frozen executing source,
every per-cell report, every fixed-pair score, the failed attempts, and a
sealed manifest. The seal is file integrity, not a measurement certificate.

### First round: global loop corrections (8 September)

| Id | Approach | Meant to fix | Key number | Outcome | Evidence root |
| --- | --- | --- | --- | --- | --- |
| Audit | Reproduce the 1,171-frame GPU replay; audit every saved candidate at every checked pair | Locate the first and strongest divergence | At the worst extended pair adjacent/keyframe/model give 76.92 / 74.14 / 76.45%: no saved alternative repairs it | Completed; shared placement bias demonstrated | `20260908-reliability-roadmap` |
| L1 | SE(3) pose graph (59 nodes, 69 edges) with 12 proposed raw loop closures, even/odd split between fit and validation | Accumulated drift in the 14 ms extended recording (weakest revisit 76.45% against 99.94% raw identity) | 11 of 12 closures pass the gates; optimiser exhausts 100 iterations, objective 139.438 to 0.442, yet worst geometric edge 1.344 rad / 468.37 nominal mm | Rejected, nonconvergent | same |
| L2 | Graph objective in measured surface displacement (four moment-matched landmarks per cloud) | Same, with a physically meaningful objective | 100 evaluations exhausted; objective 14.8587 to 0.22895; worst surface edge RMS 0.81238 nominal mm | Rejected, nonconvergent | same |
| L3 | L2 objective with analytic Jacobians and damped joint LM updates | Same | Held-out minimum 76.45% to 93.99%, all 22 credible pairs above 92.25%; but good controls A1/A2 lose up to 2.14 / 1.45 points at existing pairs | Rejected for unconditional integration | same |
| G1 | L3 applied only when the fit set is already inconsistent; consistent scans keep exact poses | Avoid damaging good scans | Controls take the no-op branch exactly; development loses one held-out pair 99.49% to 93.99% (5.50 points); old/later adverse minima 35.58 / 75.63%; hand-held uncheckable | Rejected | same |
| G2 | Raw proposals every 32 accepted frames, up to 256 nodes | Too few constraints | Extended: 16 links, weakest 96.06% but another pair 88.17% and losses up to 11.01 points elsewhere; old adverse: 77 links, 69.00%; later adverse: 62 links, 91.89% with good-pair loss 3.01 points | Rejected | same, plus `20260908-reliability-source-supplement` |

The first round's conclusion: minimising a pose-graph objective and fitting raw
loop endpoints do not preserve the intervening geometry; this does not prove
every loop-closure method fails, and none of it touches live local tracking.

### Diagnostic round: fresh recordings and sampling (8 September)

| Id | Approach | Meant to fix | Key number | Outcome | Evidence root |
| --- | --- | --- | --- | --- | --- |
| D3/D4 | Trace the unchanged solver at every credible pair and the last eight hand-held frames; sub-fit the image quadrants | Does residual convergence mean pose convergence | Hand-held frame 183: residual 1.36891 after 11 iterations, but last surface step 0.78464 and one further step 1.22673 nominal mm; raw agreement 43.40%; quadrant sub-fits disagree with the full frame by 5.81 / 3.82 / 2.92 / 13.10 nominal mm; no audited loop angle exceeds 0.5 rad | Diagnosis only | `20260908-reliability-registration` |
| S1 | Require surface movement below the residual threshold before accepting | Premature acceptance | A1 624/628 accepted, weakest revisit 8.92% (originally 96.50%); A2 stops at 366 of 628; hand-held with pauses 180/186 | Rejected | same |
| Static A | Fresh 320-frame stationary preflight | Have a known-identity control | Production accepts all 320 yet maximum apparent surface motion 27.3894 nominal mm; weakest check 69.0011% against raw identity 99.2376%; compacted stride retains 1.87% of its sampled pixel locations between adjacent frames while raw valid pixels retain 98.17% | New adverse case | same |
| S2 | One fixed integer rank per absolute pixel, same per-frame count | Sampling turnover | Static: 0.1960 nominal mm, 97.50%; A1 96.96% but another pair loses 2.292 points; A2 13.72%; pose divergence from baseline exceeds 1.5 nominal mm at frame 101 and reaches 18.7442 | Rejected | same |
| S3 | Coarse-to-fine hierarchical grid order of absolute pixels | S2's clustering (9.98 to 13.41% of samples within two pixels of a neighbour) | Static 0.4242 nominal mm, 97.3701%; A1 98.5705% (worst regression 0.6851); A2 97.8655% but pair 113/625 loses 1.5024 points | Rejected, "close" | same |
| Thermal | 5, 15 and 30 minute raw acquisitions at 20 ms | Gate 6 endurance evidence | 4.517 fps throughout; chips 62.0/61.3, 65.1/64.4, 66.0/65.3 C; after 30 minutes overall return retention 99.046% but fringe retention 92.700% and edge retention 94.900% (worst minute 94.449%); depth change p50/p90/p99 0.1625 / 0.3875 / 1.1194 nominal mm | Completed; edge loss reported, not qualified | same |
| Journal | `diagnostics/capture-evidence.jsonl` in the GUI: delivery indices, hashes, decisions, GPU messages; 256 recovery raw copies | Gate 1 provenance | 0.897 ms per journal cycle (p95 0.948) | Retained in production | same |
| Face B | 320-frame stationary recording of a different face after the owner turned the object | Is the face-A drift scene dependent | Production 0.6909 nominal mm / 93.8444% (face A: 27.3894 / 69.00%); S2 0.05544 / 99.7801%; S3 0.06444 / 99.7801%; production sampled-pixel retention 1.9956% versus 98.4462 / 98.3352% for S2/S3 | Face B is far more stable; sampling turnover alone does not explain face A | `20260908-reliability-view-b` |
| D5 | 48 identity-start adjacent fits, local information matrices | Is a conditioning cutoff a usable guard | Production median normalized condition 95.10 on A versus 38.56 on B; but S3 on face A has condition 268.57 with median adjacent movement only 0.02363 mm | No cutoff can classify; none installed | same |
| C | 640-delivery slowest-turntable recording | A moving control with raw revisits | Production weakest 95.3936% over 15 original pairs and 96.5137% over 23 common pairs; S2 21.8060%; S3 17.0824 / 17.1324%; S2 and S3 have no 90% saved alternative (ranges 21.28 to 41.94 and 16.80 to 41.51%); S2/S3 diverge from production by 21.88 and 30.20 nominal mm at sources 355/353 | Production passes but inconclusive (22 separated pairs of 25); samplers rejected on rotation | `20260908-reliability-slow-turntable` |
| D | Six-minute, 1,621-delivery recording, about three turns | Does a longer loop expose hidden error | Production accepts all 1,609 settled inputs with no tracking loss; original 25-pair audit weakest 15.3518%; common 40-pair audit 15 pairs below 90%, weakest 15.0215% at 330/827 against raw identity above 98.9969%; none of the 75 saved alternatives at the nine bad original pairs reaches 90% | Production fails geometry while accepting every frame | same |
| D trace | 160 direct same-view fits at the 40 D pairs, both directions, identity and recorded starts | Is the local fit or the history at fault | All 160 exceed 90% (weakest 90.6128%); worst pair 330/827 goes from the recorded 15.02% to 99.54% in five iterations from the same bad start, 99.60% from identity | The local solver can align the pair; the accumulated reference history cannot | same |
| Speed | Serial offline replay of D | Is throughput the blocker | Preparation plus tracking mean 93.86 ms, p95 137.32, max 163.64 (about 10.65 fps of processing against 4.52 fps acquisition) | Not the blocker | same |
| Timing | 627 adjacent C pairs by host arrival gap | Should the motion prior scale with time | Short gaps median 60.43 ms, raw change 0.220, fitted travel 0.653 nominal mm; long gaps 382.62 ms, 0.140, 0.420; correlation -0.697 | Time scaling of the prior contradicted; none added | same |
| R1 | Reconstruct the ordinary model at all 40 D endpoints; compare pooled PCA normals with native-frame normals | Does normal provenance differ at bad sections | Median angular difference 6.163 degrees at the 25 good checks, 9.232 at the 15 bad; representative-owner source mixing 71 to 86% | Difference justified R2, not a defect proof | `20260908-reliability-reference-model` |
| R2 | Give each voxel centroid its nearest contributor's native-frame normal | Model-normal bias | A1 weakest 96.5703%, worst regression 1.2990 points (99.2556 to 97.9566 at 104/624); A2 97.3714%, regression 1.6572 (99.7736 to 98.1164 at 17/529); first pose difference at source 4, keyframe history differs from source 24, reference sets differ at 603 of 628 sources; intervening placements differ by up to 7.545 nominal mm | Rejected on both good controls | same |

### Combination experiment F1 (8 September)

The owner authorized combinations after R2. F1 crossed sampling (stride, S2
rank, S3 grid) with ordinary-model normals (pooled, R2 native) and convergence
(residual, S1 settling): 12 configurations on all five recordings, 60 cells,
with six pilot cells reproducing the archive exactly. Evidence root:
`20260908-reliability-factorial`. Weakest fixed-pair agreement (%):

| Sampling / normals / convergence | Static A | Static B | A1 | A2 | C |
| --- | ---: | ---: | ---: | ---: | ---: |
| stride / pooled / residual (production) | 69.00 | 93.84 | 96.50 | 98.48 | 95.39 |
| stride / pooled / settling | 44.00 (2 checks missing) | 94.74 | 8.92 | missing | 91.02 |
| stride / native / residual | 70.41 | 95.97 | 96.57 | 97.37 | 0.07 |
| stride / native / settling | 38.82 | 95.10 | 93.76 | 96.51 | 86.57 |
| rank / pooled / residual | 97.50 | 99.78 | 96.96 | 13.72 | 21.81 |
| rank / pooled / settling | 97.56 | 99.78 | 97.00 | 95.03 | 16.10 |
| rank / native / residual | 99.24 | 99.78 | 94.63 | 40.45 | 15.93 |
| rank / native / settling | 99.24 | 99.78 | 30.14 | 8.19 | 17.03 |
| grid / pooled / residual | 97.37 | 99.78 | 98.57 | 97.87 | 17.08 |
| grid / pooled / settling | 97.43 | 99.78 | 99.28 | 97.96 | 12.12 |
| grid / native / residual | 97.37 | 99.78 | 98.65 | 42.82 | 2.95 |
| grid / native / settling | 97.43 | 99.78 | 15.45 | 35.13 | 16.42 |

Outcome: rejected, no survivor. Every rank and grid configuration passes both
static cells; none clears the moving controls, and C rejects every nonbaseline
row. Of 1,260 pair records 1,244 were checkable, 517 below 90%, 16 missing.
Interactions were large in both directions: on A2 pair 113/625 rank alone scores
13.7161% and rank plus settling 95.0327% (+81.3166 points); on C pair 17/520
baseline, settling, native and native plus settling score 99.8921, 99.8380,
0.0820 and 99.8921% (interaction +99.8643 points); rank plus native normals
reduces static A's apparent surface motion to 0.0757 nominal mm. The combined
rank/native/settling row accepts every one of the 628 inputs on A1 and A2
while its geometry falls to 30.14 and 8.19%.

### Mechanism campaign M1 to M27 (8 to 9 September)

Unless stated, each phase crossed its mechanism with the 900/1,800 source
capacities ("ordinary"/"dense") and the original/centered finite update on
grid/pooled/residual, ran its exact observation controls first, kept all 105
pairs per configuration, and computed all declared interaction contrasts.
"Passes n" counts the five Stage A cases a whole configuration passed; 5 is a
survivor. M1 to M15 and the M16 preparation share one root.

| Id | Approach | Meant to fix | Key number | Outcome | Evidence root |
| --- | --- | --- | --- | --- | --- |
| M1 | Linearized rigid update around the matched-point centroid | Camera-origin-dependent finite translation terms | Grid: A 97.37, B 99.78, A1 98.26, A2 98.74, C 15.82; stride keeps C at 98.15 but static A 78.48; surface updates differ from the original by up to 0.2438 nominal mm | Rejected; best passes 4 | `20260908-reliability-mechanisms` |
| M2 | Symmetric source/target-normal objective (Rusinkiewicz) | Asymmetric point-to-plane bias | Grid C 32.89%; rank/native C 0.4173% with statics above 99%; rank/settling refuses one input on A1 and A2 | Rejected | same |
| M3 | Source planarity weights, normal-direction balance, both (60 trajectories) | Badly conditioned correspondences | Best passes 3; A1 pair 9/529 with rank/settling: centering 29.77%, each weight alone 99.74%, both together 16.99%; C pair 107/610 with stride: 21.65 and 88.00% alone, 98.50% together | Rejected; interactions large both ways | same |
| M4 | Nearest actual contributor instead of the voxel centroid | Averaging across frames | Grid passes 4; C 15.85% (original) / 29.14% (centered) | Rejected | same |
| M5 | Normal-oriented covariance residual (bounded Generalized ICP, plane ratio 0.0004) | Plane-only residual | No configuration passes more than 3; grid A2 8.37%, C 17.20% | Rejected | same |
| M6 | Reciprocal nearest-neighbour filter | One-sided correspondences | No configuration passes more than 2; stride passes none; agreement can approach zero with every input accepted | Rejected | same |
| M7 | Double incoming and retained budgets to 1,800 | Unused sampling capacity (stride/static B leaves a median 597 points unused) | Original grid passes 4: A1/A2/C 99.16 / 98.91 / 98.66%, A 97.26%; static B above 96.91% but five pairs lose more than one point, max 2.474 | Rejected; static B binding | same |
| M8 | Stratified fill of the ordinary model allocation | Model sampling gaps | Grid passes 3; C 21.15% | Rejected | same |
| M9 | M7 capacity plus M8 stratification | Declared combination | Centered grid passes 4: A1/A2/C 98.86 / 98.69 / 98.84%, A 95.07%, B 96.75% but loses 2.974 points; A2 pair 113/625 corners 98.74 / 96.93 / 39.70 / 99.75% | Rejected | same |
| M10 | Native-pixel grid selection of ordinary model points | Model membership turnover (49% to about 97% retention) | Dense: static B 83.51 / 84.41%, C 13.24 / 14.79% | Rejected; stable membership is not better registration | same |
| M11 | Voxelize the retained union before the 1,800 budget | Hundreds of unused model cells | Dense passes 4 (A, B, A1, A2) with B at 99.78%; C 30.43 / 30.42% | Rejected | same |
| M12 | Separate preparation, fitting-source and retention caps | Which M7 component helps | Prep 1,800 / source 900 / retention 1,800 original passes 4: A 96.51, A1/A2 98.52 / 98.98, C 97.62%; B 95.58% but loses 3.48 points; all six fail static B's guard | Rejected | same |
| M13 | Twenty-neighbour normals | Normal support scale (median support radius 3.68 to 4.96 nominal mm) | Dense passes 4 with every moving case; B 96.62 / 96.73% losing 2.714 / 2.710 points; ordinary A2 9.17 / 5.12% | Rejected | same |
| M14 | Exact-count stable retained-pixel sampling crossed with normal support | Retained-cloud turnover | Centered/ten passes 4 but B 90.80% losing 7.779 points; twenty-neighbour variants C 39.96 / 11.44%, B 89.20 / 89.77% | Rejected | same |
| M15 | Density crossed with the S1 settling stop | Missing interaction | Ordinary/centered C 22.626%; dense/original B loses 2.654, C 31.123%; dense/centered B loses 2.598, A2 1.426 | Rejected | same |
| M16 | Rotation-aware covariance descent with Armijo backtracking | M5's rotated objective rising 8,093 times | 110,226 nonincreasing steps, zero failed; grid C 98.9523% but A1/A2 7.9181 / 6.2363%; stride A 83.5355% | Rejected; descent is not correctness | `20260909-reliability-covariance-descent` |
| M17 | M11 voxel-first model plus M13 twenty-neighbour normals | Complementary partial passes | Ordinary A1 0%, A2 13.8739 / 11.5891%, C 6.4849 / 3.3948%; dense original A1 98.5897% but A2 41.5995, C 4.9603%; dense centered A2 99.5460% but A1 0%, C 7.0234% | Rejected; benefits do not add | `20260909-reliability-voxel-normal-combination` |
| M18 | Fixed coarse-to-fine voxel pyramid 6.0 / 3.0 / 1.5 | Local minima | Ordinary C 43.5243 / 28.9001%; dense original passes 4 (A1/A2/C 99.3007 / 98.6521 / 98.8413%) but B loses 1.9122; dense centered loses 2.3095 / 1.0345 / 1.7815 on B/A1/A2 | Rejected | `20260909-reliability-multiscale` |
| M19 | Valid-source-normal eligibility; sign-invariant 45 degree compatibility filter | Incompatible correspondences | Best passes 4: dense centered eligibility A1/A2/C 98.954 / 99.114 / 98.205% but B loses 2.023; dense original angle B loses 2.239; eligibility removes 0.0718 to 0.3610% of correspondences, the angle filter 0.5511 to 7.5694% | Rejected; small filters still change the history | `20260909-reliability-normal-compatibility` |
| M20 | Huber and Cauchy residual weighting at a predeclared scale | Outlier residuals | All eight keep the statics, none keeps C; dense Huber original A1 99.156, A2 97.381 (loses 1.986), C 28.123%; 142,921 strictly decreasing steps, zero failed | Rejected | `20260909-reliability-robust-residual` |
| M21 | Solve the reverse problem first, invert it to seed the unchanged forward fit | Asymmetric initialization | Ordinary/centered: A 97.434, B 99.780, A1 98.389, A2 98.222, C 97.673%, losses 0.501 / 0.770 / 0.893 points, all 2,524 inputs accepted; ordinary/original loses 3.448 on A1; dense original A2 80.260, C 27.230; dense centered A2 34.805 | The only Stage A survivor; narrowest margin 0.1074 points | `20260909-reliability-reverse-seed` |
| M21 B | Six-case Stage B of the survivor | Qualification | D 56.898% (18 of 65 pairs below 90%, 10 regressions); development 35.011% (24 of 103; worst pair is adjacent 520/521, 99.231 to 35.011%); old adverse 1.186% (33 of 165, 42 regressions); later adverse 7.776% (20 of 147, 27); hand-held with pauses 186/188 accepted; combined 93/303 then stop after three refusals at returns of 5.26 / 6.77 / 6.72% of the frame | Rejected on all four long cases | `20260909-reliability-reverse-seed-stage-b` |
| M22 | Double the ordinary model budget to 3,600 with GPU routing raised from 2,048 to 4,096 points | Model budget discarding reference samples | Dense passes 4: A 99.238, B 99.780, A1 97.919, A2 99.463, C 31.184% (original); ordinary A1 0.000%; dense static B median occupied voxels 1,227 to about 1,602 | Rejected | `20260909-reliability-model-capacity` |
| M23 | Plane residual plus 0.1 times squared 3-D displacement | Tangential slip | Best passes 1: dense original A1 84.881, A2 97.602, C 34.186%; dense B loses 1.55446 / 1.49670, A2 1.76517 / 2.57144; 73,919 of 73,920 steps nonincreasing (one rise of 1.5e-17) | Rejected | `20260909-reliability-mixed-metric` |
| M24 | Squared taper of covariance weight to zero at the twenty-neighbour boundary | Abrupt patch-membership effects | Best passes 3: dense original A 96.059, B 96.963, A1 99.248, A2 97.253, C 98.719% with B losing 2.75980; ordinary original C 8.579% | Rejected | `20260909-reliability-normal-taper` |
| M25 | Reverse initialization crossed with adjacent-first preference inside the agreeing candidate cluster | Every one of M21 Stage B's 32 failing local pairs had a guard-preserving adjacent alternative | All eight keep the statics and fail every moving case: A1 0.27 to 4.35%, A2 1.80 to 3.13%, C 1.76 to 6.37%; 20,105 adjacent selections, zero model selections where adjacent agreed | Rejected; the endpoint oracle never predicted the changed history | `20260909-reliability-seed-selection` (conditional Stage B adapter, no runs: `-stage-b`) |
| M26 | Bounded 3 x 3 depth median (in band, span at most one voxel) crossed with reverse seed | Image-domain noise, motivated by optional vendor preprocessing | Two configurations pass 4: 900/forward/centered A1/A2 98.4026 / 98.0011 but C 23.8944%; 900/reverse/original C 98.9631 but A2 6.5397%; 543,355,576 of 1,009,866,984 eligible pixel occurrences change | Rejected | `20260909-reliability-depth-median` |
| Normal review | Immediate 3 x 3 image-gradient directions versus PCA on all 192 clouds, no pose fit | Is an organized normal feasible | Available at 77.35 to 88.95% of locations; median 11.99 to 23.34 degrees from PCA10; on stationary pairs the gradient varies 6.26 to 7.54 degrees against 0.64 to 1.23 for PCA | Argues against unsmoothed substitution | `20260909-organized-normal-review` |
| Plane review | 5 x 5, 11 x 11, 21 x 21 image-window planes, hybrid and confidence blends with PCA10 | Larger organized support | 21 x 21 same-subset variation 0.187 to 0.195 degrees versus 0.414 to 0.553 for PCA20, but radius 10 available at only 30.3%; hard switching raises the switch-subset p95 from 27.79 to 53.22 degrees (A/900); the confidence taper brings those tails back near PCA10 (A/900 median/p95 0.846 / 18.425 to 0.742 / 18.374) | Feasible as a blend; motivated M27 | `20260909-organized-plane-review` |
| Preflight | Transport of raw-backed directions into the fused model with accepted-frame and pixel ownership | A coordinate-keyed normal cache cannot tell forward-model from reverse-current targets | All 40 R1 model states reproduce exactly; radius 5 contributes to 34,338 of 55,897 model normals, radius 10 to 15,620 | Completed; no trajectory | `20260909-organized-model-preflight` |
| M27 | Raw-backed image-plane directions (radius 5/10, weight 0.5/1) for forward model fits with pooled PCA fallback, crossed with capacity and seed: 16 configurations, 80 runs | Model-normal quality | Ten parent replays and all twenty observation controls exact; 37 cells scored, 39 child reports complete when suspended | Paused at the owner's request; no matrix audit, nothing counted | `20260909-reliability-organized-model` |
| M27 B | Conditional Stage B wrapper and input inventory | Prepare qualification | Inventory interrupted at 7,011 of 8,333 inputs; 283 dense preparations of up to 1,834 points fail because the new adapter treats the approximate 1,800 target as a hard cap | Draft; adapter contract bug recorded, not fixed | `20260909-reliability-organized-model-stage-b` |

### Side reviews in the same family

| Id | What | Key finding | Evidence root |
| --- | --- | --- | --- |
| Calibration semantics | Vendor conversion source at the pinned commit; the fifteen preserved metric fixtures | Same axial-depth pinhole conversion as ours, no distortion polynomial; all 1,038,206 nonzero points match float64 exactly; float32 rounding moves a coordinate by at most 0.00001936 nominal mm; raw depth code scale is 0.004999999888241291 nominal units, not 0.01 | `20260909-calibration-semantics-review` |
| Signal timing | Six Stage B capture folders | No RGB, IR or inertial stream exists in any recording; all nine PNGs are depth renders; kernel and host timestamps alternate in opposite phase (D: kernel 382.828 / 60.058 ms, host 59.844 / 382.810 ms); dequeue lags the kernel stamp by a median 65.897 ms; the tracker's `offer` API takes no timestamp | in `20260909-reliability-normal-taper` |
| Delivery parity | 640 stationary inputs | Median odd-minus-even depth offset 0.00516 / 0.00541 nominal mm; cross-capture correlation 0.0174 | in `20260909-reliability-voxel-normal-combination` |
| Prediction audit | F1/M1/M7 grid trajectories | No saved motion-prior seed and no travel-gate decision relying on the prediction allowance in twenty runs | in `20260908-reliability-mechanisms` |
| Association ideas | Literature only | Projective (camera-ray) association as in KinectFusion and initialization-aware ICP covariance (Brossard et al.) recorded as untested hypotheses | none |
| Discussion checkpoint | Process state at the 16:18 UTC pause | M27 controller suspended; the campaign's own assessment, quoted in section 3 | `20260909-reliability-organized-model-stage-b/discussion-checkpoint.json` |
| Mapper transfer | What transfers to the sibling mapper project | Evaluation patterns transfer, MINI settings do not; 0.5 degree yaw at 20 m is 0.17 m and 50 ms at 3 m/s is 0.15 m, both material against the mapper's decimetre gates | none |
| Preservation | Early `/tmp` throughput and tracking reports | Copied and sealed | `20260909-historical-throughput-preservation`, `20260909-historical-tracking-preservation` |

The official installer and device-file firmware reviews of 9 September share
the learning log's evidence map but belong to the firmware record, not to this
campaign.

### Owner decisions during the campaign

- 8 September: authorized the roadmap's autonomous stages 0 to 3 with physical
  scanner use permitted, but no firmware flashing, no commit or push, no
  dependency installation and no live mesh; turned the object to expose face B;
  started the turntable at its slowest setting and left it running.
- 8 September: authorized testing combinations after R2 (F1).
- 9 September: asked for a living learning index; at 16:18 UTC paused M27 to
  discuss progress versus churn and whether the hardware was responsible; then
  clarified that findings also serve the mapper project.
- 10 September: set the priority to usable component scans for chassis layout
  and set mapper research aside; accepted the fixed component criteria (the
  below-0.3% requirement). The campaign was never resumed.

## 3. What was learned

### Why the gates passed bad registrations

The central finding is that every acceptance signal the tracker possessed could
be satisfied by a wrong trajectory. Each point below was demonstrated on the
recordings, not inferred.

1. Frame acceptance is not geometry. Nearly every configuration accepted all
   2,524 Stage A inputs, and production accepted all 1,609 D inputs with no
   tracking loss while 15 of 40 revisits scored as low as 15.02%. Nothing is
   promoted for accepting frames.
2. Residual convergence is not pose convergence. Hand-held fit 183 stopped at
   residual 1.36891 with the surface still moving 0.78 nominal mm per step and
   quadrant sub-fits disagreeing by up to 13.10 nominal mm. At development pair
   520/521 the chosen model candidate had plane residual 0.646 and the rejected
   adjacent candidate 0.0667; both passed every gate.
3. A rejoined face does not qualify the views between. C passes all 38 of its
   checks while D, the same scene for three turns, fails 15 of 40. Validation
   must run throughout the loop, and checks used to fit a closure can never be
   reused as validation.
4. The reference history amplifies small changes. In R2 the first differing
   pose is at source 4, keyframe history differs from source 24, reference sets
   differ at 603 of 628 sources, and intervening placements differ by 7.545
   nominal mm while both runs still score above 96% on their revisits. M19's
   filters removed as little as 0.07% of correspondences and still changed
   whole trajectories.
5. The local solver is not the broken part. At D's worst pair the unchanged
   solver reaches 99.54% from the recorded bad relative pose in five
   iterations; all 160 same-view fits exceed 90%. What fails is the accumulated
   model and reference state the live tracker fits against.
6. Saved alternatives cannot repair late history. At D's nine bad original
   pairs none of 75 saved candidates reaches 90%; in M21 Stage B all 32 failing
   local pairs had a guard-preserving adjacent alternative but only one of
   seven bad development revisit endpoints did, and M25 showed that preferring
   those alternatives throughout a new history accumulates its own drift
   (every moving case below 7%).
7. Sampling turnover is real but not sufficient. The compacted stride replaces
   98% of its sampled pixels every frame; identical face-A raw data registers
   with 27.39 nominal mm apparent motion under production sampling and 0.42
   under the hierarchical grid. Yet face B drifts only 0.69 with the same
   sampler, and every stable sampler broke a moving control.
8. Arithmetic descent is not correctness. M16 (110,226 steps), M20 (142,921)
   and M23 (73,919 of 73,920) all descend monotonically and all fail.
9. Conditioning does not classify. Condition ratios of good and failed
   trajectories overlap and are sometimes ordered the wrong way (good
   grid/static A median 219.76 against failed stride/static A 91.65); S3 on
   face A has worse conditioning (268.57) and better placement. Full-rank
   biased correspondences still give a wrong pose; no cutoff was tuned.
10. Static B's regression guard, not a low minimum, rejected most dense
    variants (M7, M9, M12, M13, M18, M19, M22, M23, M24); C rejected most
    ordinary ones. Every mechanism that fixed one broke the other.
11. Combination effects are large and non-additive: A2 pair 113/625 scores
    13.72% with rank alone and 95.03% with settling added; C pair 17/520 has an
    interaction of +99.86 points; M21's reverse seed survived only with the
    centered update; M17's two four-case components combined to zero on A1.
    The owner's combination hypothesis was warranted and still produced no
    survivor.
12. There is no time or side-channel signal to fuse. Host arrival gaps are
    anticorrelated with raw change (-0.697 on C, -0.912 and -0.840 on the
    statics), kernel and host clocks alternate in opposite phase, no recording
    contains colour, IR or inertial data, and no motion-prior seed ever decided
    an acceptance in the audited runs. A time-aware prior would be a new
    algorithm, not a rescaling.
13. Processing speed was never the blocker: 93.86 ms mean per frame against a
    222 ms delivery period, with GPU normals verified active in every run.
14. Hardware failure was not established: about 13 raw fps had already crossed
    the same USB2 link at 7 ms, and severe pose errors occur on stable saved
    data. The proposed discriminator, a same-device comparison against the
    official software with the table stopped and then one controlled motion,
    was recorded but never executed.

### The campaign's own verdict

The discussion checkpoint of 9 September states the lesson that ended the
campaign: "More variations of the same local fitting family cannot by themselves
determine whether the measurement, scene assumptions, or tracking architecture
is the primary limitation. Reused development scores and software test counts
must not substitute for that causal distinction." The roadmap's closing
instruction was the same in advance: do not repeat the keyframe-budget,
preference, untrimmed, point-to-point or archival-exclusion sweeps under new
names, and do not relax a threshold so that a selected recording passes.

The defensible negative statement, from the mapper synthesis, is narrow: a
specific recorded intervention did not preserve the declared cases under the
stated guards. It is not "robust losses do not work", "all normal smoothing
fails", "global mapping cannot help" or "the scanner hardware is bad". The 139
configurations share five recordings and most of one pipeline; they are not
139 independent validations. What the campaign did leave in production is the
method (protocol before execution, exact observation controls, whole
trajectories judged on every fixed pair, throughput and acceptance and
residual and geometry kept as separate verdicts), the capture-evidence journal,
test isolation that blocks unmocked device opens, and the fixed-anchor revisit
tool `scanner_frozen_revisits.py`.

## 4. Superseded and contradicted claims

- The roadmap's present-state paragraph says "two recent slow-turntable
  controls accept all 628 settled frames, with weakest sampled revisit
  agreement 96.50% / 98.48%". Those are the A1 and A2 weakest original pairs
  (F1's baseline row: A1 96.50, A2 98.48), not the slowest-turntable recording
  C, for which `reliability-slow-turntable.md` gives production 95.39% over 15
  original pairs and 96.51% over 23 common pairs. The figures describe different
  recordings and the roadmap's label is the loose one; both are kept here under
  their own recordings.
- The roadmap quotes the 14 ms mode at 6.60 fps; the learning log's hardware
  bullet gives 6.59 fps for the same 20/14/14/20 ms block. The edge-retention
  result (73.97 to 74.74% against a 95% requirement) is the same in both.
- The early optimistic moving-view retention estimate for faster timings is
  superseded by the stopped-table comparison: 7 to 10 ms persistently lost 17
  to 24% of baseline-stable pixels, and that mask includes support, so it is
  not "25% of the printed part lost".
- The historical 75%-within-1.5-nominal-mm "coherent" flag is retired as a
  promotion verdict in favour of the 90% margin with the one-point regression
  guard; it survives only as a legacy field in old reports.
- M21's headline "first complete Stage A survivor" is superseded by its Stage B
  rejection on all four long cases; M7's "promising partial result" and S3's
  "close" are likewise rejected configurations.
- The apparent 2,048-point GPU normal limit is a routing and cache-eligibility
  condition in `icp_plane.py`, not a hardware limit.
- The raw depth code scale is 0.004999999888241291 nominal units; the earlier
  0.01 is wrong, and a code step is not a sensor noise standard deviation.
- The original archived hand-held acceptances were 185 of 188 (pauses) and 284
  of 303 (combined); M21 Stage B's 186 and 93 are the changed run.
- The learning log's "next" actions were checkpoint-specific and are explicitly
  historical; the campaign was not resumed and M27 has no final audit. The
  log's head is dominated by the 10 September component, staircase and can
  measurements, which belong to the component acceptance and metric validation
  records and are not consolidated here.
- The campaign's standing conclusion that "release is blocked at registration"
  and that the next prerequisite is "a method that preserves local geometry
  while handling inconsistent reference history" was true of the chain tracker
  it tested. Section 5 records that the turntable problem was solved by
  abandoning the chain for that case rather than by repairing it.

## 5. What was resolved elsewhere

The campaign never found a local-fitting change that survived, and its own
verdict was that more of the same could not decide between measurement, scene
and architecture. Two later changes resolved the turntable half by changing
the architecture. The turntable model (`scanner3d.turntable`, motivated by the
2026-09-04 captures the chain registered as a smear, now the default path of
`scanner3d reconstruct`) registers a full turn as one rigid object about one
fixed axis with five unknowns for the whole sweep, taking axis and centre
directly from 60 degree pairs and the rate from period pairs; on the CAD target
it reaches 0.50 mm RMS and 0.75 degree orthogonality where the chain gave 0.63
mm and 1.45 degrees, and on the white model it holds frames one turn apart to
0.11 mm where the chain had 5% agreement and 22 mm. The joint refinement of
2026-09-24 then solved every frame's angle and the centre together by
point-to-plane Gauss-Newton about the fixed axis, removing the model's 0.25 to
0.38 mm centre bias (synthetic base widths -0.384 / -0.349 mm to +0.003 /
+0.004 mm; the 2026-09-10 capture -0.485 / -0.380 mm to +0.136 / +0.241 mm
against the calipers). That path uses the campaign's own ingredients, period
pairs by time and direct same-view fits, which the D trace had shown succeed
where the chain's history fails. The hand-held half was reframed rather than
repaired: since 2026-09-30 a tracking loss starts a new piece instead of
stopping the scan, and Reconstruct joins or drops pieces by evidence. See
`docs/registration.md` for the turntable model and refinement and
`docs/tracking.md` for pieces and recovery. The campaign's archived recordings
were not re-registered under either change in any record consolidated here,
and the hardware-versus-host question raised at the pause was answered
separately by the cue-ball metric work in `docs/metric-validation.md`.
