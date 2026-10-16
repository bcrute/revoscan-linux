# Cue ball through the registration pipeline — 2026-09-16

Does registration and merging shrink an object whose size is trusted? The
2026-09-11 measurement ([cue-ball-scale-20260911.md](cue-ball-scale-20260911.md))
settled the single-frame question: after the two-number correction the raw depth
is within about 0.2%. This run puts the same ball through the product's
registration path and fits a sphere to the fused cloud, corrected against the
factory record. Nothing here changes production code or the device; the script,
the four JSON reports and the logs are in
`/home/ben/scans/diagnostics/20260916-cueball-fused/`.

**Acceptance bar.** The owner set the tolerance on 2026-09-16 at 0.2 mm plus 0.3%
of the dimension. On the 57.265 mm cue ball that is 0.372 mm.

## What was run

The two ball-pair turntable captures from 2026-09-11, cue ball and striped ball
on the slow turntable, default settings: `20260911-ballpair-turn-2006232181` (150
frames) and `20260911-ballpair-longturn-69468320` (256 frames). Each was
prepared exactly as `scanner3d reconstruct` prepares it (2200-point thinning,
default 60-300 band) under both deprojections, and registered through the same
path `tools/target_gate.py` uses. Both captures are partial turns at about 550
frames per revolution, so the turntable model correctly refused them ("the frames
do not repeat") and the **frame-by-frame chain** registered them. That is the
weaker of the two registrations the product has; the one-axis turntable model was
not exercised.

The fused cue ball was found from the seed frame's own detection carried through
its pose, every fused point within 6 mm of the ball's surface was taken, and a
sphere was fitted with the reference tool's robust fit. Two fits are reported:
all points, and only points that lay within 60 degrees of incidence to the camera
that saw them (the reference tool's rim rule, applied per contributing frame).
Beside them, the same thinned points fitted frame by frame in their own camera
coordinates, which is what the sensor says with no registration in the way; and
the scatter of those per-frame centres once carried into the fused frame, which
is the misregistration itself.

## Result

Cue ball, diameter against 57.265 mm:

| Capture | Deprojection | Per-frame median | Fused, within rim | vs true | Tolerance |
| --- | --- | ---: | ---: | ---: | --- |
| turn, 150 | corrected | 57.355 (+0.16%) | **57.415** | **+0.150 mm (+0.26%)** | pass |
| turn, 150 | factory | 57.047 (−0.38%) | 57.474 | +0.209 mm (+0.36%) | pass |
| long turn, 256 | corrected | 57.357 (+0.16%) | **57.603** | **+0.338 mm (+0.59%)** | pass, at the edge |
| long turn, 256 | factory | 57.056 (−0.36%) | 57.264 | −0.001 mm (0.00%) | pass |

Per-frame centre scatter after registration, cue ball:

| Capture | Deprojection | median | p90 | max |
| --- | --- | ---: | ---: | ---: |
| turn, 150 | corrected | 0.07 mm | 0.18 mm | 0.43 mm |
| turn, 150 | factory | 0.12 mm | 0.60 mm | 0.92 mm |
| long turn, 256 | corrected | 0.18 mm | 4.7 mm | 5.5 mm |
| long turn, 256 | factory | 0.15 mm | 4.6 mm | 6.1 mm |

Fit rms on the fused ball was 0.05-0.07 mm against 0.028 mm per frame; the fused
fits rejected 3-16% of the selected points by residual.

## What it says

- **The pipeline does not shrink the ball.** In all four runs the fused diameter
  is larger than the per-frame median, by 0.06 to 0.43 mm. A smear of slightly
  misplaced shells fits to a bigger sphere, not a smaller one. Whatever makes the
  fused printed platform read 0.66/0.57 mm small on its 91/81 mm widths
  ([component-size-bias-results.md](component-size-bias-results.md)), it is not
  a shrinkage that registration and merging apply to an object in general.
- **Corrected, the fused ball is inside the tolerance on both captures**, by a
  wide margin on the clean one (+0.15 of 0.37 mm) and at the edge on the long
  turn (+0.34 mm). The long turn's margin is not a property of the sensor: its
  chain drifted, a tenth of its frames sit 4-6 mm off, and the fused number is
  what the robust fit made of that smear. The 150-frame capture is the clean
  measurement, and there the fused ball sits 0.06 mm over the per-frame value.
- **The correction makes the frames agree with each other better.** On the
  150-frame capture the corrected registration's centre scatter is a third of the
  factory record's (p90 0.18 vs 0.60 mm). A ball that deprojects rounder is
  easier to align. One capture; suggestive, not established.
- **The correction cannot be what fixes the platform width.** The platform's
  widths lie along the image's x and along depth, where the measured shortfall is
  0.15% - about 0.14 mm of the 0.66 mm. The 0.55% term is along the image's y,
  the platform's height. So the platform comparison the target-gate note asked
  for will move the widths by 0.1-0.2 mm, not 0.6, and the rest of that shortfall
  is in how the widths were taken from the fused cloud (the size-bias document
  already shows the raw-plane estimator moving them by 0.3 mm under its own
  assumptions) or in the print itself, which with calipers carries about the
  tolerance's own uncertainty.

## Not settled

- The turntable model, the registration the product uses on a full turn, was
  not tested: neither ball capture completes a revolution. A cue ball taken through
  one full slow turn (about 600 frames at this speed, or fewer at the 253-frame
  speed the platform reruns used) is the capture that would test it.
- The long turn's chain drift was not located or explained; it is reported as
  the scatter above and nothing rests on that capture's fused number.
- The striped ball is recorded in the reports and rests nothing: per frame it
  reads 0.2-0.7% small because its band edge contaminates the cap, fused it
  reads 0.6-4% large with 2-5x the cue ball's rms. It is not a reference.
- The per-frame corrected value here is +0.16% (thinned points, 60-degree rim),
  consistent with the +0.11 to +0.17% the 2026-09-11 document reports at this
  range; the small range-dependent residual noted there is still there and still
  unmapped.
