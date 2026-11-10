# Per-frame depth and the processing studies

This document consolidates depth-to-pointcloud.md, phantom-aliases.md, depth-temporal.md, depth-completion.md, depth-completeness-benchmark.md, weighted-tsdf-input.md, temporal-weighted-upper-bound.md, surface-oracle.md and shell-discriminant.md (now under docs/archive/) with the per-frame findings of the 2026-09-03 to 2026-09-11 sessions.
Registration, the readiness gates and fusion are in docs/registration.md; the unit and scale validation is in docs/archive/metric-validation.md and docs/archive/cue-ball-scale-20260911.md.

## What a depth frame is

The device streams Y16 depth at 640 x 400, 512,000 bytes per frame, little-endian unsigned 16-bit codes in row-major order. A code of zero is "no return": on nine early frames zeros were 79.5% of the 2,304,000 samples and up to 97.6% of a frame, only three codes below 50 appeared (smallest 17), and 81 to 99.8% of interior zeros had all four neighbours zero, which is a sensor telling you it saw nothing there and not a thin surface. The deprojection is the pinhole arithmetic of `scanner3d.depth_metric` with the device's reported intrinsics:

| Quantity | Value | Note |
| --- | --- | --- |
| fx, fy | 898.6829833984375 | identical on both axes as reported |
| cx | 42.43747329711914 | 277.56 px left of the image centre; fields of view -2.70 to +33.58 degrees horizontally and plus or minus 12.5 vertically if true |
| cy | 192.8326873779297 | |
| depth scale | float32(1/200) = 0.004999999888241291 | bit-identical to the SDK's 0.005f fallback |
| exclusions | `no_return`, `non_finite_distance`, `point_limit`, `non_finite_coordinate` | every excluded sample is counted by reason |

The scale puts codes into millimetres: a 58.0 mm can measured 57.7 (best -0.49% at 241.5 mm standoff), which settled the unit on 2026-08-24 (docs/archive/metric-validation.md). A worked frame from before that (`ad0aea91`): 89,070 points, 166,930 zeros, extent x -3.09 to 72.55, y -42.64 to 27.46, z 0.42 to 254.57 units, raw codes 84 to 50,913. `scanner3d depth-frame-to-ply` writes any raw frame as a cloud with the reasons in its header. The reported principal point was the subject of docs/archive/principal-point.md: if the true cx were the centre the reported one would impose a shear of 0.3089 x z across the image, which a plane fit cannot detect because a shear maps planes to planes; the cue-ball work of 2026-09-11 measured the scale instead.

Since 2026-09-11 every deprojection in the window, `reconstruct` and the gate tool applies the cue-ball metric correction `scanner3d.metric_correction.CUE_BALL_20260911` (x 0.9985, y 0.9945, z 0.9985, which is fy x 0.996 and depth x 1.0015), with `--no-metric-correction` as the control. The ball read 0.4 to 0.5% small at every exposure and x read 0.3 to 0.4% larger than y, image-fixed; the fused ball under the correction reads +0.26% on the clean partial-turn capture and -0.16% under the refined turntable model (docs/registration.md). The correction is derived from one object; the platform disagrees with it by 0.3 to 0.4% of scale, and that is an open problem there, not here.

## The clip, the envelope and the plausibility verdicts

`DEPTH_CLIP_NEAR` and `DEPTH_CLIP_FAR` are 60 and 300 mm (`scanner3d.preparation`), and a capture may carry a narrower `DepthBand`. The plausibility envelope of `scanner3d.depth_plausibility` is 100 to 200 mm, the sensor's published working range (it was 84 to 290 until 2026-10-15), deliberately narrower than the clip: the clip decides what is discarded, the envelope what is worth remarking on, so the module can report on the clip's own behaviour. The old numbers came from a nine-frame histogram of a clean capture (p0.1 60.6, p1 65.5, p5 149.6, p50 173.3, p99 218.3 units) and described a range the device does not have; the new ones are the vendor's specification and are not a swept characterisation of this unit either, which is still listed as a limit. Against them every capture on disk (median depth 180 to 273 mm) now earns the `outside envelope` sentence. The default clip stays at 60 to 300: it is also the band every existing capture reconstructs with, adopted captures and sweeps before 2026-11-09 record no band, so they keep it. Since 2026-11-09 the sweep records its band as the window does, and `scanner3d reconstruct` uses a capture's recorded band before the config (`--depth-band`, then the capture's record, then the config, then 60 to 300). The window's own Reconstruct still uses its depth controls. The narrower default for new captures is now a recipe choice (docs/roadmap.md, Stage 1).

The verdicts (`plausible`, `detached cluster`, `outside envelope`, `static region`, `no returns`) and their history belong to docs/registration.md. The per-frame facts behind them: on the four failed captures of 2026-08-31 and 2026-09-01 the intruding returns were about 60 units away with the object at 180, 4,600 of them (4.7% of the frame), and that minority dominated the cloud's covariance (principal-extent ratio 1.05; orientation candidates ranking 1.00 to 1.11x where the clean capture separated them by 1.15x). Across the captures of the time: `20260827-152842` and `20260828-062457` plausible on every frame; `20260831-215029` 0.9% outside the envelope on frame 0; `20260901-094953` 2.3% detached; `20260901-145316` 4.7% detached; `20260901-180235` outside the envelope in a dimmer room. Those near returns were not an object.

## Fringe-order aliases

The near returns on the 2026-09 turntable captures obey one law. Measured on `20260903-142612` (2,515 affected pixels) and `20260902-224804` (2,422): the far surface sits at 259.7 and 259.8 units, the two phantom populations at 107.2 / 73.3 and 106.8 / 73.3, and in reciprocal depth the shifts are 0.00540 / 0.01043 and 0.00542 / 0.01071 per unit, a ratio of 1.93 and 1.98. That is

```
1/z_bad - 1/z_true = k * D,   D = 0.0054 mm^-1,   k = 1, 2
```

the signature of a structured-light decoder assigning a fringe to the wrong order, since the fringe phase is linear in reciprocal depth. Fitting the alias model to the pixels gives 7.2 to 7.7 mm RMS against 12.5 to 13.2 for a constant-ratio model, and the law was replicated on two captures, so it is the decoder and not the optics. The implications: a surface at 250 mm aliases to 106 and 68 mm, one at 300 to 114 and 71, one at 480 to 134 and 78; far faces beyond about 220 mm are at risk and the CAD target sits at about 215, which is why the phantoms were always the background and never the target. The 60 mm near clip passes every order-one alias of anything at the far clip, and raising the clip hides the fault; memory rule: never raise `DEPTH_CLIP_NEAR` for this.

The control is at the source. With a matte black cloth about 30 cm behind the turntable on 2026-09-04 (`20260904-020845`) the share of returns under 84 mm fell from 0.8 to 1.0% to 0.00%, there was nothing between 84 and 130, and the depth histogram had a single mode from 160 to 260. An empty or black background and the subject nearer than the backdrop are the operating rule. The coprocessor's `id_msg_algo_set_z_range` and background-threshold messages would remove the aliases in firmware; they are untested, the 2026-08 setter sweep needed a power cycle to recover, and the projector cannot be switched off from the host.

## Incidence, noise and the exposure ripple

Three facts about a single frame, each of which replaced a wrong earlier reading.

Noise is small and incidence-dependent. The 1.06 to 1.40 mm standard deviation on the target's base top on 2026-09-03 (`20260902-224804`) was not noise: the frames were tilted 4 to 20 degrees by the misregistration, and the plane fit measured the smear. Re-registered, the same face reads 0.58 mm median with 2.6 degrees of tilt, and the plateau top at 16 to 29 degrees incidence reads 0.23 to 0.30 mm. Coherent frames scatter 0.25 to 0.6 mm in the camera frame; the raw code step is 0.010 mm. The horizontal faces of a level viewpoint are seen at 60 to 67 degrees incidence, and raising the scanner to 30 to 45 degrees is the physical lever. Judge a frame in the camera frame on a face chosen without the CAD.

The l3/l2 eigenvalue statistic (0.78 on the base top) cannot distinguish a noisy plane from a volume and was withdrawn as evidence of either.

The 20 ms power-on exposure saturates white PLA (`20260910-staircase-downward-iRDqsk`, 2026-09-10). Per-frame sigma is 0.022 to 0.026 mm at both exposures, so the effect is a bias: the per-pixel difference of the 20 ms and 10 ms medians is a vertical stripe ripple of period 10 to 13 px, p5 / p95 -0.45 / +0.35 mm and plus or minus 0.8 on the ramp, fringe-periodic. The ramp plane reads 0.41 mm RMS at 20 ms against 0.039 at 10 ms (0.15 mm peak to peak remains), plane parallelism 3 degrees against 0.8; the plateau top shows no ripple at either. The glossy cue ball shows 0.002 to 0.004 mm of it, so exposure is not why the ball reads small. `scanner3d sweep --exposure-ms` sets exposure in-stream (`scanner3d.depth_exposure`, setter 0x911, `TIMINGS_US` 7,000 to 20,000; live-verified at 10 ms on 2026-09-24); the window's capture-only exposure choice is fake-tested only, and a stream close followed by immediate control writes hangs the device's USB stack, so exposure is switched inside one open stream and never through a reopen.

## Coverage of a frame and of a capture

The depth-completeness benchmark (2026-08-29, code removed 2026-10-15 under tag `backup/20261015-pre-baseline`; ten cases, 27 candidates, 17 refusals, acceptance at 0.95 of the truth surface, about 7.5 s) measured what a single frame and a sequence actually return on the recorded capture `20260828-110641`: median single-frame coverage 18.72% of the pixels, a 9-frame union 61.12%, a 17-frame union 74.02%, and 11.54% of the image never returning in any frame. A live frame on 2026-08-29 returned 117,099 of 256,000 pixels (45.7%). The holes are mostly real absence (specular, oblique or out-of-range surface) and not dropouts between valid returns, which every processing study below ran into.

## Where the processing studies ended

All five were synthetic or replayed on a twelve-frame capture, and none changed what ships; their code was removed on 2026-10-15 (tag `backup/20261015-pre-baseline`) and the conclusions below stand as the record. The pipeline fuses raw frames at their accepted poses and nothing else; `scanner3d.depth_temporal`, `scanner3d.depth_completion` and `TsdfVolume.integrate_weighted` exist, are tested, and are not called by any reconstruction path.

### Temporal filtering

`scanner3d.depth_temporal` carries a previous frame's valid depths into the current frame's holes by reprojecting them through the relative pose, with a per-pixel confidence (cap 0.99). Results on the synthetic benchmark: on `multiview` it recovers 16 pixels, all within one code; with `max_reprojection` at 0.5 px it is safe, and at 0.6 px the recovered count rises from 16 to 195 while the worst error rises from 1 to 205 codes, so 0.5 is the default. Under motion (`temporal-motion`) a naive carry makes a 5,632-code error; the reprojecting carry recovers 284 against the 265 owed and is right. A counterfactual tracker fed the filtered frames got worse: frame 2's pose error went from 1.09 to 2.38 degrees (a dense-nearest carry 8.53, naive 13.49). Conclusion: safe when gated, no benefit to tracking, left unwired.

### Weighted TSDF input

`TsdfVolume.integrate_weighted` takes per-sample weights by provenance: measured 1.0, temporally carried 0.5 x confidence (0.1 to 0.495), spatially completed 0 (excluded), missing 0. Replayed on `multiview-object` (16 reconstructions) it added 225 voxel updates and changed nothing observable: observed voxels 3,099 against 3,099, vertices 333 against 333, coverage 0.96476 unchanged; with the measured support withheld the weighted field held 1,949 voxels against 2,174. On `aperture` the weighted field was byte-identical to the uniform one, and a uniform counterfactual that integrated the completed samples at full weight gave 8,457 against 8,445 voxels and 897 against 893 vertices. The export keeps raw frames.

### The temporal-weighted upper bound

The strongest case for the two together, on the real capture `20260827-152842` (12 frames, numpy backend, 2026-08-31, identity control exact): temporal carry accepted 220,217 of 1,648,267 holes, fusion gained 10,023 voxels, and the extracted surface had 17,897 vertices and 30,975 triangles against 17,912 and 31,000 from raw frames, with the supported fraction 0.99793 against 0.99793 and the isolated fraction 0.001954 to 0.001956 (count unchanged). Decision recorded as `rejected_worse_observable_proxies`: more input, a smaller surface, no gain. The eight-nearest source rule and the uncalibrated quality of 1.0 for a carried sample were noted as the study's own weaknesses.

### Spatial completion

`scanner3d.depth_completion` fills holes whose eight neighbours agree on a plane, rejecting a fill whose residual exceeds `max_residual_codes` (2). On the benchmark:

| Case | Holes | Recovered | Returned pixels before to after | Note |
| --- | --- | --- | --- | --- |
| plane-fronto | 230 | 107 | 730 to 837 | 10,287 of 18,630 work units |
| plane-oblique | 225 | 105 | 735 to 840 | worst error 1 code |
| curved | 782 | 0 | | planar test refuses a curve |
| depth-step | 195 | 64 | 765 to 829 | |
| narrow-slot | 125 | 42 | 835 to 877 | |
| aperture | 2 | 2 | | one false fill: a 9 x 9 aperture is byte-identical to a hole from inside the frame |
| multiview | 473 | 0 | | |

It fails the benchmark's `supported_fraction` on every masked case because the holes it can fill are the small ones and the holes that matter are the large ones. Unwired.

### The surface oracle

Seven synthetic cases with exact truth (2026-08-30, CI job `tests/surface_oracle_harness.py`) asked whether the TSDF extractor is faithful and whether the fused mesh beats the frames' own points. It withdrew two of its own earlier conclusions: "the extractor emits an unsupported shell" (p95 0.353 at 86% support was measured against the wrong reference; against the object it is p95 0.061 at 97.3%), and "prune unsupported shells" (six of seven shells with no supporting view at the appliance's resolution are analytically correct surface). What stood: at the appliance's chosen voxel (0.0352 to 0.0370 on the scene, finer than the 0.10 the cases declared) the extraction p95 delta ran -0.0265 to +0.0091 with zero unsupported vertices; on exact input the raw dots read p95 0.0023, a 10-voxel-budget mesh 0.0613 and the appliance's mesh 0.0193; fusion beats the dots under depth noise (0.0950 to 0.0828) and under combined noise (0.1238 to 0.1077) and loses elsewhere; bridging triangles appeared only under pose error on the coarse grid (54 vertices, 76 triangles) and none at the appliance resolution; false shells sat 0.30 to 0.53 off and one survived at the appliance resolution (outliers, 40 faces); a 0.41 shortfall in z extent was not attributed; the `RAMPED_BEHIND` weight policy lost 92% of a pillar and uniform is the export's policy. Recommendation: keep the dots primary and the mesh a presentation of them. Its physical replay the same day put the twelve frames of `20260827-152842` through fusion (voxel 0.545, 14,370,048 voxels, 73,170 vertices, return rate 46.3%) and found the turntable fixture's frame 3 and `20260828-110641`'s frame 1 unplaceable under the tracker's own gates (21.994 / 24.158 and a jump against 15.600).

### The shell discriminant

The study's code was removed on 2026-10-15 (tag `backup/20261015-pre-baseline`); this is its record.

A sealed attempt to find a rule that prunes false closed shells without touching correct ones: 27 members at two resolutions, 776 closed shells, 140 without view support (117 false, 2,224 faces; 23 correct, 476 faces); the appliance-resolution training set 32 records (712 false, 316 correct faces) and the holdout 41 (624, 152). Of 195 predeclared rules, none was eligible (27,300 decisions against a 40,000 ceiling); the predeclared upper-bound member `sealed-outlier-185-p43` produced no closed shell and could not be measured; a truth-fed pilot prune on `outliers-140-p17` removed 100 false faces for +0.2207 percentage points of vertex accuracy with 92 correct faces untouched, which bounds what any rule could gain. Round one had inspected the holdout and was discarded. No pruning ships, and no physical capture has a shell population to apply one to.

## Summary of standing conclusions

| Topic | Stands | Withdrawn |
| --- | --- | --- |
| units | codes x 0.005 are millimetres, validated on a can and the cue ball | |
| principal point | reported cx accepted; a shear would be invisible to plane fits | |
| metric correction | fy x 0.996, depth x 1.0015 from the cue ball; control flag always | that it is complete: the platform disagrees by 0.3 to 0.4% |
| near returns | fringe-order aliases, D = 0.0054 mm^-1, cured by the absorber | "foreign object in view"; "the target's ramp too close" as the general cause |
| noise | 0.25 to 0.6 mm per coherent frame, incidence-dependent | 1.1 to 1.4 mm "noise" on the base plate; the l3/l2 volume statistic |
| exposure | 20 ms ripples white PLA by 0.5 mm; 10 ms is ten times flatter | that exposure explains the small cue ball |
| temporal, completion, weighting | safe when gated, no observable gain, unwired | |
| extractor | faithful to within a fraction of a voxel; mesh inside tolerance at the shipped resolution | "unsupported shell"; "prune shells" |
| fusion | inflates and never shrinks; was never the problem, its input was | |
