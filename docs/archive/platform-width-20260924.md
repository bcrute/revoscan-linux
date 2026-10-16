# The platform's missing half-millimetre was the turntable registration — 2026-09-24

The printed platform has read 0.5-0.9 mm small on its 91.77/81.74 mm mid-height
widths in every turntable reconstruction since 2026-09-09, while the cue ball
through the frame-by-frame chain read inside the tolerance
([cue-ball-fused-20260916.md](cue-ball-fused-20260916.md)). Today's result: most
of that shortfall was made by `scanner3d.turntable` itself. Its estimate of the
rotation centre is biased by a quarter of a millimetre, and a centre displaced
toward or away from the camera erodes every width by twice that amount. A joint
solve for all frame angles and the centre removes the bias. On synthetic data it
recovers the true widths to 0.006 mm. On all three 2026-09-10 platform turns it
puts both widths inside the owner's tolerance, and inside the checklist's 0.3%.

Evidence, scripts and logs: `/home/ben/scans/diagnostics/20260924-axis-and-width/`.
Sealed evidence roots from 2026-09-09/10 were read, never written.

## Synthetic: the software alone shrinks the platform

`synthetic_platform.py` renders a 92 × 82 × 6 mm base with three asymmetric blocks,
by exact vectorised ray-box intersection through the factory pinhole. The camera
looks 23.6° down at an axis about 225 mm away, with 253.5 frames per turn over 1.5
turns, 0.03 mm Gaussian depth noise and the device's depth quantisation. The frames
then go through the product path (`prepare_frame`, `register_turntable`, fusion) and
the base walls are fitted at mid-height in the true object frame.

| Poses | X (true 92) | Y (true 82) | Centre off the true axis |
| --- | ---: | ---: | ---: |
| True | 92.0002 | 82.0004 | — |
| Product model (CONVERGED_MM 0.5, stopped after 2 rounds) | 91.616 (−0.384) | 81.651 (−0.349) | 0.28 mm |
| Product model forced to converge (0.02 mm, 4 rounds) | 91.699 (−0.301) | 81.725 (−0.275) | 0.24 mm |
| Model + angles measured from the frames | 91.631 (−0.369) | 81.642 (−0.358) | 0.28 mm |
| **Joint angles + centre** | **92.006 (+0.006)** | **82.001 (+0.001)** | < 0.01 mm |

The model's axis (0.026° off) and rate (0.006% off) are right. The centre is not,
and it stays wrong when the model is allowed to converge. The estimator's fixed
point is biased. That estimator is a 6-DOF point-to-plane ICP between frames 60°
apart, trimmed to the closest 60% of correspondences, with the centre then solved
from (I − R) c = t. With the biased centre, frames a quarter turn apart disagree by
0.24 mm on perfect data. That is most of the "0.4 mm quarter-turn floor" previously
attributed to the sensor.

The joint solve (`refine_joint` in `angle_refine.py`) constrains every frame pair
to a pure rotation φ_k − φ_j about the shared axis through the shared centre. It
minimises point-to-plane residuals over pairs 3-90° apart plus one-turn pairs by
Gauss-Newton, over all frame angles and the centre's two components, with Huber
weights and correspondence gates narrowing from 2 to 0.8 mm. It converges in six
iterations and takes 11 s on 405 frames.

## Real captures

The three turns of the sealed 2026-09-10 bracket
(`20260909-component-exposure-turn-3mDF8j`, 405 frames each, unchanged 60-300 mm
band) were run through the unchanged 2026-09-09 scorer: `tools/target_gate.py`
placement and opposing base planes at mid-height, against the owner's calipers.
All use the metric-corrected deprojection the product applies.

| Turn | Product model X / Y (mm) | **Joint X / Y (mm)** | Joint rms | Centre moved |
| --- | --- | --- | ---: | --- |
| 20 ms, first | −0.485 / −0.380 | **+0.138 / +0.242** | 0.140 | 0.37 mm, 0.36 away from the camera |
| 10 ms | −0.873 / −0.781 | **+0.046 / +0.126** | 0.084 | 0.53 mm, 0.51 away from the camera |
| 20 ms, last | −0.534 / −0.442 | **+0.068 / +0.142** | 0.147 | 0.36 mm, 0.34 away from the camera |

The owner's tolerance (0.2 mm + 0.3%) is 0.475 mm on X and 0.445 mm on Y. The
checklist's 0.3% is 0.275 and 0.245 mm. Under the joint solve every turn passes
both, and the three turns agree to within 0.1 mm. The CAD gate's RMS also improves
on every turn (0.440 → 0.413, 0.467 → 0.427, 0.453 → 0.441 mm). Those three turns
are one stream, so they are not the checklist's three independent acquisitions.

Factory-deprojection control on the first 20 ms turn: the product model gives
−0.663 / −0.544 mm, reproducing the sealed 2026-09-10 numbers exactly. The joint
solve gives **−0.114 / +0.010**, with the centre moving 0.34 mm, 0.32 mm of it away
from the camera. Under the joint solve, then, the platform sits on its calipers
without the metric correction and 0.14-0.24 mm over them with it. The correction
was derived from the cue ball, and the two objects disagree by about 0.3-0.4% on
the scale (below).

The 10 ms turn was the one rejected on 2026-09-10 as about 1 mm undersized. Under
the joint solve it is the closest to the calipers, and its views agree best
(joint rms 0.084 against 0.14 mm at 20 ms): the saturation ripple is gone. Y reads
about 0.09 mm further over its calipers than X on every turn. That is not
explained here. The print, where a single caliper reading was taken, is one
candidate, and the lateral-scale lead below is another.

## Frame times are not exposure times

A cue ball on cord-wrap stands, orbiting 34.8 mm from the axis, was captured today
at decimate 1 (`balls-20ms-a`, 830 frames, 121.4 s per turn). Its per-frame sphere
centres give the axis and each frame's angle with no alignment at all
(`ball_axis.py`). The circle fits to 0.028 mm out of plane, and the striped ball's
orbit agrees on the axis line to within 0.06 mm.

- The host receives frames in pairs, 53 ms and 386 ms apart. The ball shows they
  were exposed close to evenly: frames arriving after the short gap sit 230 ms
  apart in angle from those arriving after the long gap. Angles from delivery
  times, which the model uses whenever the spacing varies, are therefore off by
  ±0.34° on alternate frames. The kernel's buffer timestamps pair the same way.
- The platter's speed also wobbles, by about 0.43° once per turn.
- Angles measured from the frames (1-DOF alignments about the fixed axis, solved
  as a graph) cut the error against the ball's angles from 0.44° to 0.20° rms.
  Part of what remains is the ball's own centre noise.

Widths are first-order insensitive to angle errors: the measured angles moved the
first 20 ms turn's widths by under 0.006 mm. Sizes of curved objects are not. The
full-turn cue ball, fused and fitted within 60° of incidence, reads:

| Registration | Diameter | vs 57.265 |
| --- | ---: | ---: |
| Per frame, median | 57.369 | +0.104 (+0.18%) |
| Product model | 57.084 | −0.181 |
| Model + measured angles | 57.182 | −0.083 |
| **Joint** | **57.174** | **−0.091 (−0.16%)** |

With the crash fix below, the product model now registers this capture. Its axis
agrees with the balls' to 0.027° and its centre line to 0.071 mm. It converged in
5 rounds, and on this scene the centre bias is small.

## Other changes today

- `scanner3d.turntable._align` now skips a pair whose points lose their partners
  inside the gate (`IcpPlaneCorrespondencesInsufficient`), as it already did for
  singular pairs. The ball capture used to end the whole registration with a
  traceback.
- `scanner3d sweep --exposure-ms MS` sets the depth exposure inside the open
  stream and restores 20 ms before `STREAMOFF`, following the sequence of the
  2026-09-09 `quiet_capture.py`. It was verified live at 10 ms: readback 10000 µs,
  13 settle deliveries discarded, restoration verified in-stream and after
  re-enumeration, identity stable, no transport fault. See
  `src/scanner3d/depth_exposure.py`. The desktop application still captures at
  20 ms.

## Open

- **Independent acquisitions.** The checklist wants three independent captures
  with one fixed recipe, then a different component. None exist yet under the
  joint solve.
- **The product, on the same turns.** With the stage in `register_turntable`
  (neighbour lag included), `product_widths.py` gives +0.136 / +0.241,
  +0.095 / +0.181 (10 ms) and +0.148 / +0.231 mm, with gate RMS 0.416, 0.407
  and 0.432 mm. The three turns agree to within 0.05 / 0.06 mm, all inside the
  owner's tolerance and the checklist's 0.3%. The first turn's Y passes the
  0.3% by 0.004 mm.
- **The product port.** The joint solve is now the last stage of
  `scanner3d.turntable.register_turntable`: `_angle_graph`, then `_joint`, after
  the rounds. It is skipped, and the statement says so, on the pure-python
  backend or without numpy/scipy. See
  [turntable-registration.md](turntable-registration.md). On the synthetic sweep
  the product's own poses give +0.003 / +0.004 mm. One fix went in during the
  port. At about 254 frames per turn every lag above rounds to an even number of
  frames, and pairs start at every second frame, so odd frames formed a graph of
  their own. With paired delivery times they stayed 0.87° off. `_index_lags` now
  always includes the one-frame lag, and every frame lands within 0.038° RMS of
  the truth.
- **A lateral-scale lead.** The ball's orbit reads 0.75% longer along the optical
  axis than across the image (a twice-per-turn radial pattern of 0.13 mm, long
  axis within 2° of the optical axis). On the 10 ms turn, rescaling fx shows the
  views agree best at fx × 0.995 (joint rms 0.080 against 0.086, quarter-turn
  median 0.075 against 0.078). Both point to fx about 0.5% too large. Neither is
  applied. fx cannot move alone: at fx × 0.995 the full-turn cue ball, fused under
  the joint solve, reads 57.509 mm (+0.43%), against 57.174 (−0.16%) at the
  current fx, although its sphere fits more tightly (rms 0.074 against 0.081 mm).
  A lateral correction therefore needs a matching global scale, which makes it a
  two-parameter calibration to be checked against the ball and the platform
  together.
- **Ball against platform.** Under the joint solve the ball reads −0.16% and the
  platform +0.05% to +0.30%, all inside tolerance. The 0.3-0.45% difference
  between the two objects is not resolved. Repeated caliper readings along each
  wall would settle the platform's side.
- **The product's lag agreement report is weak at 90°.** After refinement it
  reads 0.17 / 0.12 / 0.18 mm at 60° and 0.27 / 0.60 / 0.40 mm at 90° on the three
  turns. The 10 ms turn's joint solve converged cleanly: angles moved at most
  0.0017° in its last iteration, with a weighted residual of 0.083 mm. A denser
  measure on the same pairs (flat normals only, 2 mm gate, `fx_scan.py`) reads
  0.078 mm. The report thins each frame to 700 points and gates at 6 mm, so at
  44% overlap some points on surfaces only one frame sees find partners on the
  wrong surface. Its 90° number is not a registration measure as it stands; it
  was left unchanged today.
- **Not done:** the chalk-coated platform (translucency test). It became secondary
  once the registration explained the shortfall.

## Hand-held: drift, not the motion prior

The owner uses the scanner hand-held as well. The turntable is a convenience,
not the goal. Three results from the afternoon, all offline and all on saved
captures:

**The tracker's motion prior predicts worse than no motion, and changing it
does not help.** On the two 2026-09-07/08 hand-held recordings, the
constant-velocity prior (the last step, repeated) misplaces the next frame by a
median of 1.89 and 4.42 mm. Assuming no motion at all misplaces it by 1.26 and
2.85 mm. The pairing above is part of the reason, but hand motion at 4.5 fps is
close to unpredictable: the best damped prior tried (half the average of the
last two steps) beats no motion by only 5-10%. All 51 saved captures (12,277
frames) were replayed with the shipped prior and the damped one. Accepted frames
were 11,909 against 11,879, terminal losses 7 against 8, and 42 of the 51
captures came out identical, with the rest mixed in both directions. The prior
is not what limits hand-held tracking, and it was left alone.
(`/home/ben/scans/diagnostics/20260924-axis-and-width/handheld/`)

**The real problem is the drift of accepted poses.** On `20260907-001402`
(5 minutes, 8 ms timing, every one of its 2,703 frames accepted by the live
tracker), the scanner was fixed and the object turned, so the refined turntable
registration serves as ground truth. Against it, the live tracker's poses are
12.9 mm off at the median, 30.1 mm at p90 and 41.5 mm at worst, measured as RMS
displacement of each frame's own points, every third frame.

**A joint refinement of every pose removes it.** Each frame has six unknowns and
frame 0 is held. Point-to-plane residuals over neighbour pairs (lags 1-3) and
revisit pairs are solved by Gauss-Newton with Huber weights and gates narrowing
from 12 to 0.8 mm. Revisit pairs are frames at least 15 apart whose occupied
6 mm voxels overlap. (`global_refine.py`)

| Poses (901 frames of 20260907-001402) | Median | p90 | Max |
| --- | ---: | ---: | ---: |
| Live tracker | 12.9 mm | 30.1 mm | 41.5 mm |
| Joint refinement, one pass | 0.67 mm | 4.2 mm | 10.3 mm |
| **Two passes, revisit pairs re-selected in between** | **0.31 mm** | **0.45 mm** | 4.2 mm |

After the two passes every 300-frame segment sits at a 0.27-0.34 mm median. With
one pass, whole blocks of frames stayed 2-4 mm off. Revisit pairs chosen under
drifted poses are partly wrong, and choosing them again from better poses is
what removes the offset. Each pass takes about 110 s on 901 frames.

**In the product.** The stage is now the last step of
`scanner3d.pipeline.reconstruct_sweep` (`scanner3d/joint_refinement.py`, on by
default; `scanner3d reconstruct --no-joint-refinement` and the same flag on
`tools/target_gate.py` turn it off). Every fifth revisit pair is held out of
every pass. The refined poses are adopted only if the held-out pairs agree
better and the solve settled, meaning no frame moved more than 1 mm in its last
three iterations. Otherwise the input poses are kept and the record says why.
Withholding pairs made two passes unstable (0.26 or 0.84 mm median, depending on
which fifth was held out), so the product runs four. Captures over 1000 frames
are solved on a stride of keyframes, and the frames between take their two
keyframes' interpolated correction.

| 20260907-001402, every 3rd frame, against the turntable truth | Median | p90 | Max |
| --- | ---: | ---: | ---: |
| Live tracker | 12.9 mm | 30.1 mm | 41.5 mm |
| Product stage (four passes, 967 pairs held out: 0.119 → 0.048 mm, adopted) | **0.22 mm** | **0.33 mm** | **1.26 mm** |

On 20260906-163439, through the whole product pipeline, the stage was adopted:
held-out pairs went from 0.244 to 0.103 mm. It took 49 s of the 321 s total.
The held-out check measures agreement, not accuracy. A block of frames offset
together passes it, and it scored runs that left such a block 0.84 mm and
3.5 mm off as improvements. The four passes and the settle rule are what guard
against that; the check does not.

On real hand-held captures there is no ground truth, so the refinement was
scored on revisit pairs held out of both passes: every pair at least 15 frames
apart with (k + j) divisible by 5. It started from the live tracker's replayed
poses (`handheld_global.py`).

| Capture (240 frames, no turntable period) | Held-out revisits, tracker poses | After refinement | Held-out points within 1 mm |
| --- | --- | --- | --- |
| 20260906-163439 | 0.306 mm median of pair medians (p90 0.456) | 0.107 (p90 0.167) | 70% → 75% |
| 20260906-162418 | 0.226 (p90 0.464) | 0.106 (p90 0.159) | 68% → 73% |

The product's own frame-by-frame registration (`reconstruct_sweep`) refuses the
hand-carried capture `20260828-105933` outright. Frame 34 cannot be placed: two
references disagree by 5.9 mm, and a sweep with one unplaceable frame is refused
by design. The owner decided that exports should work as the live tracker does:
"if we can't place it, then just throw it out". A frame the references cannot
place is left out and recorded with its refusal. It is never integrated, and no
pose is estimated for it. It is no longer a reason to refuse the rest of the
sweep. `reconstruct_sweep` now does exactly that. It records each dropped
frame with the tracker's own refusal, fits the next frame against the last
placed one, and makes fusion, export, coherence, `--poses-out` and the target
gate use only placed frames. It refuses only when fewer than 3 frames are
placed. On 20260828-105933 that places 129 of 176 frames and drops 47: frame 34,
a few short runs, and the last 30, where the scanner lost the scene. That
capture found only 6 revisit pairs, too few to hold 4 out, so the joint stage
declined. Tried anyway with 2 held out, it never settled and moved frames about
100 mm, and the settle check refused it.

Not established yet: any hand-held accuracy number. No saved hand-held capture
shows a calibrated object. A hand-held scan of the platform or the cue ball,
through the same scorer, is the capture that would give one.

End to end, `scanner3d reconstruct` on 20260828-105933 now places 129 of 176
frames and lists every dropped frame with its refusal. It says why the joint
stage did not run (6 revisit pairs, 2 could be held out, 4 needed) and that
coherence is not checkable (a hand-held pass). The export is then refused by the
readiness gate `coverage_unsupported`: 0.188 of the occupied surface was seen by
at least 2 frames spanning 20°, against the 0.5 required. That is a verdict on
the capture's coverage, not a registration failure, and the command says to add
overlapping views from other angles.
