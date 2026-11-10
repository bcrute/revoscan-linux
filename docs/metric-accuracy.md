# Metric accuracy: references, sensor measurements, the correction, and what is still open

This document consolidates the 2026-08 to 2026-09 metric records (can, principal point, platform, staircase, pocket, cue ball, turntable widths) now in `docs/archive/`.
It is the current statement of the dimensional accuracy of this unit (Revopoint MINI, serial A22704522A6F00A64) and the pipeline that reads it, as of 2026-10-15, with the Stage 1 instrument report of 2026-11-09 first.

## Instrument report at the working range (Stage 1, 2026-11-09)

The first measurements inside the MINI's published 100-200 mm range. Everything
below this section was measured at 186-273 mm unless it says otherwise. Setup:
the printed platform target on the owner's turntable, median depth about 172 mm pooled
over a turn (per-frame medians 162-182 mm as the target turns),
scanner on the powered hub (USB 2, no sequence drops on any capture), 10 ms
exposure. Evidence root `/home/ben/scans/diagnostics/20261109-setup-check/`;
the pass lines for each question were written in docs/roadmap.md before the data.

| Question | Result | Evidence | Decides |
| --- | --- | --- | --- |
| Noise against distance (R1) | Plane-patch RMS (8 x 8 px, p25 per 5 mm bin): 0.024-0.028 mm from 140 to 200 mm, then 0.028 at 200-205, 0.033 at 205-210, 0.044 at 220-225. The bin medians, where steep walls confound incidence with depth, are 0.030-0.035 mm at 165-200 and 0.047-0.055 at 140-155. About a tenth of the smallest tolerance (0.372 mm on the ball). | `turn-10ms-r3-163mm/r1-noise.json`, 118 frames, 161787 patches | Distance chosen on view size inside 140-200 mm: about 160 |
| Alias phantoms (R4) | None: 99.93% of 6.1 M returns at 140-250 mm, 0.00% below 135 mm, 0.06% at 250-300, nothing beyond. | 59 frames of `turn-10ms-r3-163mm` | Band 60-250; background rule kept |
| Frame rate (R6) | Delivery follows the frame time, not the exposure: 4.61 fps at 20 ms, 9.04 fps at 10 ms (2205 deliveries in 245 s). Timing read back 10000/10000/0 at delivery 0, restored in the stream and verified. | `r6-a1-20ft-10ms`, `r6-b-10ft-10ms`, `r6-a2-20ft-10ms`, `r6-step1.json` | 10 ms frame time |
| Cost of the faster rate (R6) | Noise (p25, 150-200 mm): 0.0243 mm at 9 fps against 0.0251 and 0.0241 at 4.6 fps, ratio 0.99 (A to A 0.96). Median returns in band: 0.944 of the 4.6 fps mean (A to A 1.09). Both inside the run-to-run spread. | as above | none measurable |
| Delivery timing | Frames arrive in pairs: 58/376 ms gaps at a 20 ms frame time, 60/162 ms at 10 ms, while the object turns near-evenly between them. `turntable.frame_angles` detects the pairing and unpairs it. | step test on `turn-10ms`; R6 | angles never from raw delivery times |
| Registration at range (R3d, R6) | Turntable model coherent (weakest image-matched pair 100% within 1.5 mm) at both rates: 478.35 frames a turn against an image period of 478 at 4.6 fps, 944.12 against 945 at 9 fps; axis scatter 0.12 and 0.11 degrees. | `reconstruct-r3d.json`, `r6-b-10ft-10ms/reconstruct-r6.json` | Stage 2 can start |
| Return fraction against distance | Not measured: no frame says what should have returned. On the white target, returns are not the limit; on metal they are (about 2%), and that is Stage 5's question. | none | moved to Stage 5 |
| Below 140 mm | Not measured at this setup. Nothing in R1 points to a gain worth the smaller view. | none | open, for small features (Stage 5) |
| Metric correction (R2) | 2026-11-10, `ball-02`, 25 single-frame sphere fits at about 165 mm: corrected median 57.310 mm (+0.045 mm, +0.078%), inside the 0.15% line; factory 57.006 mm (-0.452%), the same undersize as at 209-221 mm in September. On fused data the factory deprojection reads `ball-10` at 57.706 (+0.441, outside tolerance). | `/home/ben/scans/diagnostics/20261110-stage2/ball/r2/` | kept, frozen for Stage 2 |
| Consistency (Stage 2) | 2026-11-10, five acquisitions each of the printed platform and the cue ball, lifted off and replaced between runs: platform X 91.673 to 91.843 (spread 0.170 of 0.238 allowed), Y 81.695 to 81.811 (0.116 of 0.223); ball 57.278 to 57.336 (0.058 of 0.186). All in tolerance, all coherent (99.6-99.9%). Both platform widths rise from the first run to the fifth. | `/home/ben/scans/diagnostics/20261110-stage2/fleet/` | Stage 2's measured lines pass |
| Thermal state | No capture records time since power-on; the R6 runs ran warm, one after another. | | uncontrolled, as in section 3 |

The recipe these choose is frozen in [capture-guide.md](capture-guide.md#the-frozen-turntable-recipe-stage-1-of-docsroadmapmd-2026-11-09).

## 1. Acceptance criteria, owner tolerance, scorecard

### The four criteria (agreed 2026-09-10)

1. **Dimensional accuracy.** Absolute relative error below 0.003 on each preselected,
   physically measured, observable dimension, compared against the actual object and not
   nominal CAD. No averaging away a failing dimension, no rescaling a scan to its own
   reference.
2. **Repeatability and transfer.** Three independent acquisitions of the same object meet
   the limits under one fixed acquisition and processing recipe, then a different
   component is checked. Reprocessing one recording, neighbouring frames, or three stages
   of one experiment are not three acquisitions. Any calibration is frozen before the
   held-out check.
3. **Useful observed geometry.** The component's exterior and mounting references are
   observed well enough to position it and check clearances in CAD. Hidden, filled or
   CAD-inferred geometry is not a measurement.
4. **Usable Linux workflow.** Capture, stop, save, reopen and export without unexplained
   reconnects or repeated parameter tuning. Units and dimensions are checked after CAD
   import.

### The owner's tolerance (set 2026-09-16)

**0.2 mm plus 0.3% of the dimension**, described as "reasonable for now". The owner
designs 1/10 and 1/18 RC parts and needs chassis-clearance features to fit; this is a
working number, not a specification. Criterion 1 was written against a bare 0.3% before
the tolerance existed, so both limits are quoted where results are scored.

| Reference dimension | Owner limit (0.2 mm + 0.3%) | Bare 0.3% limit |
| --- | ---: | ---: |
| Cue ball 57.265 mm | 0.372 mm | 0.172 mm |
| Platform X 91.77 mm | 0.475 mm | 0.275 mm |
| Platform Y 81.74 mm | 0.445 mm | 0.245 mm |
| Can 58.0 mm | 0.374 mm | 0.174 mm |
| Tread spacing 9.90 mm | 0.230 mm | 0.030 mm |
| Pocket depth 12.10 mm | 0.236 mm | 0.036 mm |

### Scorecard (state on 2026-10-15)

| Criterion | Evidence | Status |
| --- | --- | --- |
| Dimensions | The product's own turntable registration (joint angles + centre refinement, metric correction on, unchanged 2026-09-09 mid-height scorer) on the three 2026-09-10 platform turns reads X/Y **+0.136/+0.241, +0.095/+0.181 (10 ms), +0.148/+0.231 mm** against 91.77/81.74 mm calipers. All inside the owner limit and the bare 0.3%; the first turn's Y clears the 0.3% by 0.004 mm. The full-turn cue ball under the same registration reads **57.174 mm (−0.091 mm, −0.16%)** against a 0.372 mm limit. | **Passing on reanalysis; fresh acquisitions owed.** The three turns are one stream, each platform width rests on one caliper reading, and every capture scored was taken at 200-273 mm median depth, outside the MINI's published 100-200 mm working distance, at the 20 ms power-on exposure except the 10 ms turn. |
| Repeatability and transfer | The three 2026-09-10 turns agree to 0.05 mm on X and 0.06 mm on Y under the new registration, but they are one stream. No different component has been checked. | Not met |
| Required geometry | About 95% of CAD points observed and 23-24 of 24 surfaces inside 1.5 mm on the 2026-09-10 turns. Pocket-floor visibility remains pose- and exposure-dependent (0-16% observed from 20 degrees of elevation; 59-64% of a fixed floor patch from a steep view at 10 ms). | Not qualified |
| Linux workflow | `scanner3d sweep --exposure-ms` sets depth exposure in-stream and restores it (verified live at 10 ms). The application's Reconstruct and export use the refined registration. No capture-to-CAD delivery has been made with it. | Partially demonstrated |

No criterion is passed on fresh data. Everything in the Dimensions row is a reanalysis of
captures taken before the registration fix, and the honest next step is the capture
campaign in section 6, not another reanalysis.

## 2. The references and their uncertainties

The decisive fact about the references, recorded 2026-09-10 and never overturned: the
print plus one caliper reading per wall carries about as much uncertainty as the 0.3%
criterion itself, so no comparison against the print can pass or fail decisively. The
cue ball is the trusted reference. The owner's calipers are analog (vernier or dial),
resolve 0.01-0.02 mm, and have served extensive 1/10 and 1/18 RC design work; the
uncertainty sits in the measured object and the unrecorded contact positions, never in
the instrument, and reference-uncertainty arguments are not to be aimed at it.

| Reference | Reading | Uncertainty and standing |
| --- | --- | --- |
| **Cue ball** (owner's pool table) | 57.265 mm, from 57.25-57.28 mm at several orientations | Taken as ±0.015 mm. Ground sphere, glossy, never saturates (fringe ripple 0.002-0.004 mm rms at 7, 10 and 20 ms). **The trusted reference.** Immune to edge erosion and coating. |
| Striped ball | 57.00 mm calipers | White polar cap is partial and the band edge contaminates the fit: reads 56.64 mm per frame (rms 0.04), 0.6-4% large fused. **Not a reference.** Coloured balls and the 8-ball do not return under blue light. |
| Printed platform, overall (print of 2026-08-31) | X 91.90, Y 81.85, Z 55.85 mm | One reading each. Print deviates −0.10/−0.15/−0.15 mm from nominal. Not a prism: the mid-height widths differ by 0.1 mm. Elephant's foot and local warp make the maximum extent an ambiguous datum. |
| Printed platform, mid-height (2026-09-09) | X 91.77, Y 81.74 mm, "halfway up the platform" | One reading per wall, contact positions unrecorded. The datum the scorer uses. Under the refined registration Y reads about 0.09 mm further over its caliper than X on every turn; unexplained, and a second reading along each wall is the cheapest test. |
| Pocket depth | 12.10 mm | One reading. Concave feature; inter-reflection bias suspected (section 3). **Not a depth reference.** |
| Staircase treads, underside to top (2026-09-10) | 16.08 and 25.98 mm; difference 9.90 mm | One reading each; a common underside datum is assumed. Repeated, location-identified readings (front, centre, back of each tread) were requested and never supplied. 0.3% of 9.90 mm is 0.03 mm, below what one reading can support. |
| Base-to-plateau step | nominal 16 mm (CAD 15.957 with print correction) | No caliper reading exists. Not a reference. |
| Aluminium drink can (2026-08-24) | 58.0 mm body, five readings, ±0.05 mm | Flanges cropped. Sprayed captures have an unmeasured coating thickness. Every fit lands "inconclusive" under the harness rules; see section 3. |
| Reference not yet acquired | two bearing balls on a bar, or a gauge block / 1-2-3 block | Proposed 2026-09-10 for a centre-to-centre lateral reference and a plane-spacing reference; superseded by the cue ball for sphere work. A certified plane spacing of 40-80 mm would still be the clean depth-direction check. |

## 3. What is measured about the sensor

Each row gives the date, the number, one evidence root, and whether the result stands.
"Factory" means the device's own record (`fx = fy = 898.683`, `cx = 42.437`,
`cy = 192.833` for 640 x 400, depth 0.005 mm per code as float32 1/200), with no
correction. All plane-angle sweeps use the same construction: deproject the same frames
under a candidate parameter, extract the dominant planes per frame, and read the median
deviation from 90 degrees of the closest near-perpendicular pair; the curve must have one
basin, and the `cy` control proves the method has discriminating power.

| Quantity | Date | Result | Evidence root | Status |
| --- | --- | --- | --- | --- |
| Depth unit | 2026-08-24 | Millimetres: 0.005 mm per code (float32 1/200). A 58.0 mm can reads 57.7 mm, ruling out any other unit by orders of magnitude. | `tests/fixtures/metric/` (manifest with sha256 per frame) | Stands |
| Principal point `cx` | 2026-09-02 | Factory 42.44 sits in the basin: 0.37 deg at factory, 0.36 deg at the sampled best (70 px), 3.50 deg at the frame centre (320 px). The `x += 0.3089 z` shear hypothesis is dead. | `/home/ben/scans/scan/20260901-201341`, 26 frames | Stands |
| Principal point `cy` (control) | 2026-09-02 | 0.29 deg at factory 192.83 against 1.15-1.47 deg 40 px away. | `/home/ben/scans/scan/20260901-201341` | Stands |
| Focal length `fx = fy` | 2026-09-03 | 0.279 deg at factory, 0.273 deg at 99%, 0.539 deg at 101%, 1.213 deg at 103%. Factory `fx` right to about 1%. | `/home/ben/scans/scan/20260902-224804`, 36 frames | Stands to its stated precision; see the 2026-09-24 lead below |
| `fx` lead | 2026-09-24 | The cue ball's orbit reads 0.75% longer along the optical axis than across the image (twice-per-turn radial pattern, 0.13 mm, long axis within 2 deg of the optical axis). On the 10 ms turn the views agree best at `fx` x 0.995 (joint rms 0.080 vs 0.086 mm). Both say `fx` is about 0.5% too large. Not applied. | `/home/ben/scans/diagnostics/20260924-axis-and-width/` (`balls-20ms-a`, `fx_scan.py`) | **Unresolved**; inside the 1% precision of the 2026-09-03 sweep, but contradicts the 2026-09-11 orbit result (next row) |
| Camera-x versus depth scale | 2026-09-11 | The ball's orbit over 163 deg of turn is a circle to 0.02 mm rms with axis ratio 1.0002: camera x and depth share one scale to better than 0.05%. | `/home/ben/scans/diagnostics/20260911-ballpair-turn-2006232181/` | **Contradicted** by the 2026-09-24 orbit (0.75% anisotropy). The 2026-09-24 capture is full turns at decimate 1 (830 frames) with a 34.8 mm orbit radius; the 2026-09-11 one is a 163 deg arc on which an ellipse's axis ratio is weakly constrained. Neither has been re-run. Both numbers stand as recorded. |
| Radial distortion `k1` | 2026-09-03 | The sweep has a basin at k1 = 0.05 (0.235 deg vs 0.279 deg at zero) and the plane residual agrees (0.311 vs 0.313). Applied end to end, frame 162 of the same capture becomes unplaceable (references disagree by 6.258 mm against a 5.200 mm gate) and the sweep is refused; the k1 = 0 control places all 190 frames. | `/home/ben/scans/scan/20260902-224804` | **Not a usable correction.** Something varies radially; scaling x and y by a radial term while leaving device-computed z alone is not its description. `/data/camparam/Distort.bin` has never been read. |
| Depth-scale linearity | 2026-09-03 | Under `z' = z (1 + a (z − 200)/100)` the basin is at a = 0: 0.279 deg against 0.323 deg at −0.5%/100 mm and 0.586 deg at +0.5%/100 mm. Linear to roughly 0.5% per 100 mm. | `/home/ben/scans/scan/20260902-224804` | Stands |
| Can diameter, factory deprojection | 2026-08-24, replayed 2026-09-10 | Sprayed 241.5 mm: 57.717 mm (−0.49%). Bare 122.7 mm: 57.705 (−0.51%). Bare 244.1 mm: 57.441 (−0.96%). Bare 98.1 mm: 56.64-56.66 (−2.30 to −2.34% on the retained frames; the original seven-frame mean was 56.689, −2.26%). Sprayed 125 mm: 61.93 (rejected, fit uncertainty 2.82). Sprayed 95 mm: 29.37 (rejected, 0.8% yield, saturated). All 16 retained frames reproduce to three decimals on both historical and current source; every verdict INCONCLUSIVE under the harness at both 0.5 mm and 0.174 mm. | `/home/ben/scans/diagnostics/20260910-can-replay-2JXPFA/` | Numbers stand. The reading that the bare curve's minimum near 120 mm was a calibration sweet spot, and that the shear indicator said anything about `cx`, were **withdrawn** 2026-08-24: the residual's sign flipped between bare (−0.21) and sprayed (+0.13) at the same pose, and a lens property cannot change sign when the target is painted. |
| Can undersize, support and tails | 2026-09-10 | Ideal 58 mm cylinder through the exact original selected pixels recovers 58 mm to 0.000213 mm in all 14 usable cases: missing support does not explain the error. A one-pass gross-tail refit moves the sprayed-far mean by −0.003 mm (to 57.713) and makes the bare means smaller (bare 120: 57.705 to 57.458). | `/home/ben/scans/diagnostics/20260910-can-support-NKJ6NM/` | Stands: the can's undersize is neither support nor tails. Cause not assigned (coating, geometry, optics, calibration all open). Investigation stopped. |
| Cue ball, single frame, factory | 2026-09-11 | 56.98 mm (−0.49%) at 209 mm; 57.04 mm (−0.39%) at 221 mm. Identical at 20, 10 and 7 ms; frame-to-frame sigma 0.003 mm. | `/home/ben/scans/diagnostics/20260911-cueball-bracket-2930410420/`, `.../20260911-cueball-rotated-138616680/` | Stands |
| Lateral anisotropy, image-fixed | 2026-09-11 | Residual quadrupole's long axis stays within 15 deg of image horizontal when the ball is turned a quarter turn: image x reads 0.3-0.4% larger than image y (ellipsoid ratio 1.004). A rendered 57.265 mm ball with measured-over-true x 0.9985, y 0.9945, z 0.9985 reproduces both the 56.98 mm sphere fit and the 1.004 ratio. | same roots | Stands as the basis of the correction. The vertical factor rests on the residual pattern and the render model; a stacked pair or a scanner rolled 90 deg would measure it directly, and neither has been done. |
| Cue ball, single frame, corrected | 2026-09-11 to 2026-09-24 | +0.03% at 209 mm, +0.11% at 221 mm, +0.17% on the 133-frame turn (2026-09-11); +0.16% thinned per-frame median (2026-09-16); +0.18% per-frame median on the full turn (2026-09-24). | as above; `/home/ben/scans/diagnostics/20260916-cueball-fused/` | Stands. A small residual that grows with range remains unmapped; mapping it needs the same ball at three or four distances. |
| Cue ball, fused through the frame-by-frame chain | 2026-09-16 | Corrected: 57.415 mm (+0.26%) on the clean 150-frame capture, 57.603 (+0.59%) on the drifted 256-frame one. Factory: 57.474 (+0.36%) and 57.264 (0.00%). Fused diameter exceeds the per-frame median by 0.06-0.43 mm in all four runs. | `/home/ben/scans/diagnostics/20260916-cueball-fused/` | Stands: fusion inflates a sphere, never shrinks it. The long-turn number is a robust fit on a smear (p90 centre scatter 4.6-4.7 mm) and nothing rests on it. |
| Cue ball, full turn, turntable model | 2026-09-24 | Product model 57.084 (−0.181 mm); model + measured angles 57.182 (−0.083); joint refinement 57.174 (−0.091, −0.16%). Per-frame median 57.369 (+0.18%). | `/home/ben/scans/diagnostics/20260924-axis-and-width/` | Stands. Inside tolerance. Note the sign: the registered ball reads under its per-frame value here, unlike the chain-fused ball of 2026-09-16. |
| Exposure bias on white PLA | 2026-09-09/10 | 20 ms minus 10 ms per-pixel medians show a vertical-stripe ripple, period 10-13 px, p5/p95 −0.45/+0.35 mm over the image and ±0.8 mm on the ramp; frame-to-frame sigma 0.022-0.026 mm at both exposures, so it is bias. Ramp plane RMS 0.41 mm at 20 ms, 0.039 mm at 10 ms; a 0.15 mm ptp ripple remains at 10 ms. Fixed-pixel control: lower-tread RMS 0.243/0.027/0.243 mm at 20/10/20 ms with an unchanged mask. Pocket plateau RMS 0.52 to 0.039 mm; pocket-floor patch returns 0.7% to 58.8%. On initially stable plateau pixels the 10 ms depth differs from 20 ms by p90 0.94 mm. Dimmer surfaces show no ripple: brightness-driven saturation (auto exposure reads off; exposure pinned at 20000 us from power-on). | `/home/ben/scans/diagnostics/20260910-staircase-downward-iRDqsk/`, `.../20260909-pocket-exposure-Fe9kV9/` | Stands. 20 ms data on white prints is unqualified for shape work. Every app capture on disk ran at 20 ms; the app config has never held `depth_exposure_ms`. |
| Exposure on the cue ball | 2026-09-11 | None: diameter identical at 20/10/7 ms, ripple 0.002-0.004 mm rms. | `.../20260911-cueball-bracket-2930410420/` | Stands. Exposure is a material effect; it does not explain the ball's undersize and must not be tuned to fix size. |
| Sprayed-target yield versus standoff | 2026-08-24 | Sprayed can yield 0.8% at 95 mm, 17.4% at 125 mm, 28.1% at 241 mm; bare aluminium 40% at 123 mm. Matte white close in saturates; bare metal throws light away and keeps the sensor in range. | `tests/fixtures/metric/` | Stands, as an exposure-control finding. Spray helps at range and hurts close in while the exposure is fixed at 20 ms. |
| Thermal drift | 2026-09-07 | Matched-pixel median-depth p90 shift, warm block versus initial, 0.15-0.26 mm (0.16-0.17 on the 14 ms candidate, 0.23-0.26 on the 20 ms endpoints); cooler block 0.085-0.15 mm. Signed medians only +0.02 mm with mixed spatial sign: not a uniform translation. Partly reverses on cooling. CPU/NPU readings 58-64 C across the campaign; projector temperature is never measured. | `/home/ben/scans/diagnostics/20260907-thorough/` (`p5-retry-{initial,warm,cooldown}-quality/`) | Observed, uncorrected. One heat/cool sequence cannot separate optical drift from thermomechanical fixture motion, and no correction model exists. |
| Pocket depth, single frame | 2026-09-09 | 11.974 / 11.977 / 11.975 mm medians (two views, 120 frames at 10 ms) against 12.10 mm: −0.126 mm (−1.0%). Plateau-patch choice moves it by up to 0.08 mm; planes 0.6-1.4 deg from parallel. | `.../20260909-pocket-exposure-Fe9kV9/` | Number stands; not a reference (concave, inter-reflection, one caliper reading, 0.7% of 12.1 mm is only 0.085 mm). |
| Staircase tread spacing, single frame | 2026-09-10 | Second (more downward) view at 10 ms: 9.931 mm against provisional 9.90 (+0.031 mm, +0.32%); forward medians 9.919-9.965 across patch pairs. First view: 10.243 mm with planes 2.5 deg from parallel (10.58 evaluated the other way). | `.../20260910-staircase-downward-iRDqsk/`, `.../20260910-staircase-check-0aO0EY/` | Inconclusive: patch and direction dependence plus an unqualified reference. The requested repeat readings never arrived. |
| Base-to-plateau step, single frame | 2026-09-09 | 15.78-16.01 mm across six base/plateau patch pairs (support dependence 0.23 mm) at 10 ms. On the fused `20260902-224804` cloud: 15.981/15.999 mm against CAD 15.957 (+0.024/+0.042 mm). | `.../20260909-pocket-exposure-Fe9kV9/`; `/home/ben/scans/scan/20260902-224804` | No caliper reading exists for this step. The fused figure was taken on a registration later shown to be a smear and is not corroborated on any other capture. |
| Operating distance | 2026-10-15 audit | Raw-frame medians over 15 capture roots: app and sweep captures 200-230 mm, hand-held attempts 230 and 273 mm, cue ball 186-221 mm, white model 205 mm. One capture (`20260924-144314`, 180 mm) inside the published 100-200 mm working distance. Earlier measurement (capture-checklist): self-agreement 1.7x better at ~140 mm than at ~250 mm; the checklist put the implied distance range at ~84-290 mm with a median of ~117 mm. | capture roots under `/home/ben/scans/` | Stands. Every number in this document, including the correction, was taken outside the sensor's envelope. The fringe-order alias law (D = 0.0054 mm^-1, one order spanning roughly 100-200 mm) matches the vendor range. |
| Shear indicator, single view | 2026-08-24 | Before the fix the single-view correlation saturated at 0.25 under a 0.35 threshold and reported `reliable = True` for the largest possible `cx` error (277 px). After the fix it fires at a 1 px error (correlation 0.65-0.83) and stays quiet on a clean sphere; the coefficient still reads 64-69% of the injected shear. | `scanner3d.simulate` renders, harness generator | Stands as a tool property: a single-view shear coefficient is a lower bound. Moot for `cx`, which the plane-angle sweep settled. |

Three remarks on the table.

The `cx`, `cy`, `fx` and depth-linearity sweeps are single-frame and need no registration,
so they survived the 2026-09-03 discovery that the registrations of that era were smears.
Everything in that era measured on fused clouds did not (section 5).

The can is the one object whose undersize has not been assigned. It was measured under the
factory deprojection; the correction adds +0.15% along x and z, which would take the best
sprayed case from −0.49% to about −0.34%, still short, and the sprayed coating thickness
was never measured. No further can acquisition is planned.

Thermal drift sits in the table because it is the one sensor effect of the right size
(0.1-0.26 mm) that has never been controlled in any size measurement: no size experiment
recorded the time since power-on, and the scanner was both cold (brackets of a minute)
and warm (three-minute sweeps) across the record.

## 4. The metric correction

### What it is

`scanner3d.metric_correction.CUE_BALL_20260911` carries measured-over-true factors along
the camera axes for serial A22704522A6F00A64: **x 0.9985, y 0.9945, z 0.9985**. It is
applied at deprojection time as **`fx` unchanged** (0.9985/0.9985), **`fy` x 0.9960**
(895.08 px) and **depth scale x 1.0015** (0.0050075 mm per code). It is the default: the
window (live preparation, reconstruction, fusion mask, coherence check, export
provenance), `scanner3d reconstruct` (clouds, period detection, coherence, report under
`registration.deprojection`) and `tools/target_gate.py` all deproject under it. The
control is `--no-metric-correction` on the last two; the GUI has no switch. Every report
names the deprojection it used. Nothing touches the factory record or the device.

A capture records no serial, so the correction is never checked against the unit that
took the frames.

### What it rests on

- Sphere fits of the cue ball at two poses (209 and 221 mm): 56.98 and 57.04 mm against
  57.265, with an image-fixed horizontal-over-vertical residual.
- A rendered sphere through the same pipeline reproducing both the fitted diameter and
  the 1.004 ratio only at approximately those three factors. A sphere fit follows the apex
  curvature, so a lateral-only error shows up about 1.5x amplified in the diameter and an
  isotropic error 1:1; the 0.55% vertical term explains most of the −0.49%, the isotropic
  part is only −0.15%.
- The 2026-09-11 orbit (x and z share a scale to 0.05%), which is why `fx` was left alone
  and the x and z factors were set equal.
- Exposure independence on the ball, which rules out saturation as the cause.

One object, one session, one range band (186-221 mm), outside the published working
distance, with the sensor state (time since power-on) unrecorded.

### What supports it since

- The CAD gate on `20260904-020845` is unchanged (0.513 vs 0.502 mm RMS, 23/24 surfaces
  both ways), as expected: a placed nearest-point gate absorbs a sub-percent scale on a
  92 mm object. The outer faces' orthogonality moves toward the CAD (east 0.16 vs 0.32 deg).
  The gate confirms the correction breaks nothing; it cannot judge it.
- The fused cue ball (2026-09-16) is inside tolerance corrected (+0.26% on the clean
  capture). Per-frame centre scatter after registration is a third of the factory record's
  (p90 0.18 vs 0.60 mm) on that one capture: a ball that deprojects rounder aligns more
  consistently. One capture; suggestive.
- The support-plane search was fragile under it (a 0.4% rescale flipped a synthetic bed
  from found to missed) and was fixed the same day with a coarse-to-fine window (policy v2).

### What contradicts it

- **The platform under the refined registration (2026-09-24).** On the first 20 ms turn
  the joint solve reads **−0.114/+0.010 mm under the factory record** and
  **+0.138/+0.242 mm corrected**. The platform sits on its calipers without the correction
  and 0.14-0.24 mm over them with it; both are inside the owner's tolerance. The ball needs
  the correction (−0.49% raw) and the platform does not, and under the joint solve the two
  objects disagree by about 0.3-0.45% on scale (ball −0.16%, platform +0.05% to +0.30%).
  This is unresolved. The platform's own uncertainty (one reading per wall, non-prismatic
  print, Y 0.09 mm further over its caliper than X) is of this size, so repeated caliper
  readings along each wall are the cheapest discriminator.
- **The 2026-09-24 orbit anisotropy** (0.75% longer along the optical axis) contradicts
  the 2026-09-11 orbit (equal to 0.05%) on which the x = z assumption rests.
- **The `fx` lead.** The 10 ms turn's views agree best at `fx` x 0.995. But `fx` cannot
  move alone: at `fx` x 0.995 the full-turn cue ball fused under the joint solve reads
  **57.509 mm (+0.43%)** against 57.174 (−0.16%) at the current `fx`, even though its
  sphere fits more tightly (rms 0.074 vs 0.081 mm). A lateral correction therefore needs a
  matching global (depth) scale.

### The open two-parameter question

The record now contains two one-parameter fits of the same unit that disagree: the
2026-09-11 fit (fy only, x = z) and the 2026-09-24 lead (fx x 0.995 plus an unknown
depth scale). The right calibration is a two-parameter one, lateral scale plus global
scale, solved against the ball and the platform together, with the ball at three or four
ranges inside the working distance so the range-dependent residual is mapped rather than
absorbed. Until that is done the baked-in correction is the better of the two available
one-parameter fits for the ball and a slight over-correction for the platform, and every
size result must be reported with its `--no-metric-correction` control beside it.

## 5. Chronology of size-error attributions and retractions

Three times a size error blamed on the sensor turned out to be registration. The pattern
is the point: a coherent physical story fitted to one registration's output survives until
something independent of that registration is measured.

| Date | Observation | Attributed to | What happened |
| --- | --- | --- | --- |
| 2026-08-24 | Can −0.49% to −2.26% across distance and surface | A principal-point shear; a calibration "sweet spot" near 120 mm | **Withdrawn the same day.** The residual's sign flipped between bare (−0.21) and sprayed (+0.13) at the same pose; a lens property cannot do that. Constant scale and constant shear both ruled out by their distance signatures. No model offered. |
| 2026-09-02 | Fused cloud 1.1-1.4 mm from CAD; 450-frame sweep worse than 190 (1.40 vs 1.22 mm); freeing scale pulls 0.986 for 0.001 mm | "Fusion produces a volume" (λ3/λ2 0.78); then "the ceiling is per-frame geometry": a single frame is as far from the CAD as the fusion (1.69-1.92 vs 1.77 mm), residual rising with image column, so an unmodelled radial term | **Retracted 2026-09-03.** The registrations were smears: the chain recovered 2.67 deg per frame against the image-period truth of 2.85 deg, the mirrored CAD fitted the cloud as well as the real one (1.13 vs 1.14 mm), and the λ3/λ2 statistic cannot tell a plane with 0.65 mm noise (reads 0.76) from a volume. The 450-frame, coarse-to-fine, per-frame-ceiling and TSDF findings were all measured on smears. The k1 basin was tried as the radial term and made a frame unplaceable. Coherent registration reads 0.80 mm RMS (2026-09-03), 0.63 with the background removed (2026-09-04), 0.50 under the turntable model (2026-09-04 evening). |
| 2026-09-09 | Platform −0.88/−0.78 mm (−0.96%) on `20260904-020845`; fresh repeat −0.66/−0.57 mm (−0.72/−0.70%) against mid-height calipers, 0.09/0.10 mm from the first | Left open: "not proof of a uniform depth-scale fault"; "no ~1% compensation authorised" | Thinning, the 60-300 mm band and the saved pose/CAD transforms changed widths by under 0.008 mm; all 597 transforms proper rigid. A raw-plane spindle solve with free wall offsets moved widths by +0.30/+0.28 mm on the same frames, showing estimator sensitivity. The mid-height clarification explained only 0.13/0.11 mm. |
| 2026-09-10 | 10 ms full turn −3.02/−3.20 mm with 6.3 deg orthogonality | The exposure | **Software.** The estimator returned after four rounds with its centre still moving 6.278 mm against a 0.5 mm criterion. Continued to round six: −1.10/−1.00 mm. With the fixture shared from the 20 ms turns: −0.75/−0.63 mm, within 0.003 mm of the 20 ms average. The common 0.6-0.8 mm shortfall stayed unassigned. |
| 2026-09-10 | Can replay and support test | Spatial support, outlying returns | Ruled out (ideal cylinder through the real pixels to 0.0002 mm; tail refit −0.003 mm). Stationary-reference review: no saved view supplies an independent lateral datum; the pocket-block outline fails outward support on two edges in 99.3-100% of transects. Investigation stopped. |
| 2026-09-11 | Cue ball −0.49% at every exposure | The sensor: image-fixed anisotropy, x 0.9985, y 0.9945, z 0.9985 | Correction applied product-wide. Conclusion drawn: raw depth is within 0.2% after it, so "the 0.8% platform undersize is the pipeline's". |
| 2026-09-16 | Fused cue ball +0.26% corrected, larger than per frame in all four runs | Nothing shrinks: fusion inflates | The platform's 0.66/0.57 mm shortfall lies along x and depth where the correction is only 0.15% (about 0.14 mm), so the correction was never going to close it. Left to the width estimator or the print. |
| 2026-09-24 | Synthetic turntable sweep (exact render, 0.03 mm noise, 405 frames): product model erodes widths −0.384/−0.349 mm with the axis right (0.026 deg) and the rate right (0.006%) | **The turntable registration's centre estimate**, biased 0.24-0.28 mm toward or away from the camera; a centre error erodes every width by twice itself. The "0.4 mm quarter-turn floor" previously blamed on the sensor was this (synthetic quarter-turn disagreement 0.24 mm on perfect data). | Joint angles-plus-centre solve: synthetic widths +0.006/+0.001 mm; real turns from −0.49/−0.38 to +0.14/+0.24 mm, all inside tolerance. Ported into `scanner3d.turntable` the same day. Also found: frames arrive in 53/386 ms pairs but are exposed near-evenly (delivery-time angles off ±0.34 deg), and the platter wobbles 0.43 deg per turn; widths are first-order insensitive to angle errors (under 0.006 mm), curved objects are not. |
| 2026-10-15 | Every capture on disk at 200-273 mm median depth; every app capture at 20 ms | Operating envelope | The registration campaigns, the gates and the correction were all tuned outside the sensor's published working distance and at a saturating exposure. Not a retraction of any number; a statement about the conditions they were taken under. |

The net position after the chronology: of the original 0.7-0.9% platform shortfall, about
0.6-0.7 mm was the turntable centre, 0.1-0.2 mm was the mid-height datum, and the sensor's
contribution along the width axes is 0.15% (0.14 mm) if the correction is right and
nothing if the platform's own factory-deprojection result is taken at face value. The
cue ball's −0.49% single-frame undersize is the only size error that still rests on the
sensor, and it does.

## 6. Open items

Each item names what would close it.

1. **Fresh acquisitions under the fixed recipe.** Three independent captures of the
   platform and one of the cue ball, each a full slow turn, at 120-150 mm standoff and
   10 ms exposure (`depth_exposure_ms = 10` under `[captures]`, or
   `scanner3d sweep --exposure-ms 10`), scored with and without the correction. Then a
   different component. This is the only route from "passing on reanalysis" to passing.
2. **The two-parameter calibration.** Lateral scale (`fx`) and global scale solved
   together against the ball at three or four ranges inside the working distance and the
   platform in the same session. Closes the `fx` lead, the range-dependent residual
   (+0.03% at 209 mm to +0.17-0.18% on turns) and the ball-versus-platform disagreement.
3. **The orbit contradiction.** 2026-09-11: x and z equal to 0.05% on a 163 deg arc.
   2026-09-24: 0.75% longer along the optical axis on full turns. One full-turn orbit of
   the ball inside the working distance, fitted both ways, decides it.
4. **Repeated caliper readings on the platform walls**, front, centre and back of each
   wall at mid-height. The Y-over-X offset of 0.09 mm and the 0.3-0.45% ball-versus-platform
   gap are both of the size one reading cannot resolve.
5. **Lens distortion.** `/data/camparam/Distort.bin` has never been read (it needs the
   interface detached from `uvcvideo`, a separate authorisation from streaming). Reading it
   would settle the model instead of fitting one; the k1 sweep showed that fitting one
   from plane angles is not sufficient.
6. **Thermal state.** No size measurement records time since power-on. A warm-up series
   on the cue ball (fits every minute for fifteen minutes from a cold start) would say
   whether the 0.15-0.26 mm depth shift moves a diameter.
7. **The correction's provenance.** Captures record no serial; the GUI cannot turn the
   correction off; and every app capture on disk ran at 20 ms (the application has a capture-only exposure choice that has not been live-tested). Record the serial and
   exposure in `scan.scanner3d`, and show a distance readout next to the rotation-speed
   readout so the operator can stay inside 100-200 mm.
8. **The staircase and pocket references.** Repeated, location-identified tread readings
   were requested on 2026-09-10 and never supplied. The pocket depth is a concave feature
   and should not be used as a depth reference again. A certified plane spacing (gauge
   block or 1-2-3 block, 40-80 mm) remains the clean depth-direction check if one is wanted.
9. **The turntable model's 90-degree agreement report** (0.27/0.60/0.40 mm on the three
   turns after refinement) is not a registration measure as it stands: it thins each frame
   to 700 points and gates at 6 mm, so at 44% overlap points find partners on the wrong
   surface. A denser measure on the same pairs reads 0.078 mm. Left unchanged.
10. **Hand-held accuracy.** No saved hand-held capture shows a calibrated object. A
    hand-held scan of the platform or the ball through the same scorer is the capture that
    would give a number.
11. **The can.** Its −0.49% (sprayed, 241 mm) remains unassigned and will stay so; no
    further can acquisition is planned. If anyone returns to it, the coating thickness
    must be measured first.
12. **The chalk-coated platform** (translucency test) was never run; it became secondary
    once the registration explained the shortfall. The owner's real parts are metal and
    return about 2% under blue light without chalk, so coating is a live question for the
    workflow even if not for the calibration.
