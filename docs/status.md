# Project status

Current state of the scanner project in one page. Written 2026-10-15 from a
read-only audit of the repository, the captures on disk and the application
log; it replaces the role of the 2026-09-10 checkpoint and the reliability
learning log, both now in `archive/`. Update this page, not a new checkpoint.

## Objective

Useful, dimensionally trustworthy scans of 1/10-scale RC crawler chassis
parts on Linux, captured hand-held in pieces (the turntable is a convenience,
not the goal). The parts are mostly metal.

## Acceptance criteria (owner, 2026-09-10 and 2026-09-16)

1. **Dimensions:** each preselected, physically measured dimension within
   0.2 mm + 0.3% of the dimension (owner tolerance of 2026-09-16; the original
   criterion was 0.3% alone).
2. **Repeatability:** three independent acquisitions of the same object under
   one fixed recipe, then a different component. Reprocessing one recording
   does not count.
3. **Useful geometry:** the exterior and mounting references needed to place
   the part in CAD are actually observed, not inferred.
4. **Usable workflow:** capture, stop, save, reopen, export and import into
   CAD without unexplained reconnects or parameter tuning.

## Scorecard

| Criterion | Evidence | Status |
| --- | --- | --- |
| Dimensions | 2026-11-10, Stage 2, under the frozen recipe: five acquisitions of the printed platform read X -0.097 to +0.073 mm and Y -0.045 to +0.071 mm against 91.77 / 81.74 mm calipers (limits 0.475 / 0.445); five of the cue ball read +0.013 to +0.071 mm against 57.265 (limit 0.372). The platform still rests on one caliper reading per wall. | Passing on fresh acquisitions of two easy shapes, on the turntable |
| Repeatability | The same ten: each object lifted off and put back between runs. Spread 0.170 mm (X) and 0.116 mm (Y) on the platform, 0.058 mm on the ball, each inside half its tolerance. Both platform widths rise from the first run to the fifth, inside the spread, cause not established (warm-up suspected). Nothing hand-held, no chassis part. | Met on the turntable for two easy shapes |
| Geometry | About 95% of CAD points observed on the platform; pocket floor visibility depends on pose and exposure. Nothing scanned on a real chassis part. | Not qualified |
| Workflow | Capture, reconstruct and export run from the application; `scanner3d sweep --exposure-ms` sets exposure in-stream. No capture-to-CAD delivery has been made with the current registration. | Partially demonstrated |

Details: [metric-accuracy.md](metric-accuracy.md).

## What works

- Capture over USB with no vendor software: depth stream, colour stream,
  project file per capture, in-stream exposure control from the CLI.
- Turntable reconstruction: the fixed-axis model with joint angle and centre
  refinement registers full turns coherently and lands the CAD target at
  0.50 mm RMS. [registration.md](registration.md).
- Hand-held in slow stretches, with loss recovery and scan-in-pieces whose
  joins are made offline. [tracking.md](tracking.md).
- TSDF fusion and mesh export (no colour: nothing in the product textures a mesh).

## What does not work yet

- **Hand-held reliability.** Every hand-held capture by the owner since
  2026-09-24 ended in a tracking loss. The tracker runs at 4.5 depth frames a
  second, accepted poses drift by millimetres, and a piece can still contain a
  wrong stretch that no gate sees. Since 2026-10-15 a contested adjacent step
  is checked by a seedless feature search, which catches the wrong-basin step
  found in 20260928-150210; slow rotation drift on a small surface patch is
  not caught (docs/tracking.md, open problem 1).
- **Independent dimensional evidence.** See the scorecard.
- **Metal parts.** Red anodised aluminium returned about 2% of pixels under
  the scanner's blue light (2026-10-01). Chalk spray is the practical fix and
  has not been tried.

## The 2026-10-15 audit finding

Every capture on disk was taken outside the sensor's published envelope, and
the application never left its power-on exposure.

| Capture | Median depth | Valid pixels |
| --- | ---: | ---: |
| Owner hand-held 2026-09-30 | 230 mm | 24% |
| Owner hand-held 2026-09-28 | 273 mm | 18% |
| Owner hand-held 2026-09-24 | 180 mm | 29% |
| White model 2026-09-04 | 205 mm | 35% |
| CAD target sweeps (five) | 200 to 213 mm | 30 to 36% |
| Cue ball bracket 2026-09-11 | 186 mm | 19% |
| Ball orbit 2026-09-24 | 216 mm | 20% |

The original Revopoint MINI is specified for 100 to 200 mm and up to 10 fps.
The capture checklist had measured a 1.7x self-agreement gain at 140 mm over
250 mm and set the median working distance at 117 mm; no capture applied it.
At the time of the audit the application had no distance readout, and its
envelope constants (84 to 290 mm) and default clip (60 to 300 mm) described a
range the device does not have. The same day the envelope became 100 to 200 mm
and the exposure default 10 ms (`d7f26e5`), and the window gained a distance
line above the rotation readout, the median depth in millimetres judged
against that range (`f172141`). Since 2026-11-09 the sweep records its band as the
window already did, and `scanner3d reconstruct` reads a capture's recorded band
before the config. The recipe's band is 60 to 250 (Stage 1, 2026-11-09),
passed to `reconstruct` explicitly; the default clip stays 60 to 300 for
captures that recorded no band. Since 2026-11-10 the window's depth controls
open on the recipe's 60 to 250 when the config states none, and the window's
Reconstruct uses the band a capture recorded, as the command does. The fringe-order alias law found on 2026-09-04 (one order per 0.0054
per mm of reciprocal depth) spans roughly 100 to 200 mm, so the phantom
returns are what scanning beyond range looks like.

Exposure is the second half. The 20 ms power-on exposure saturates white PLA
with a fringe-periodic bias of about 0.5 mm; 10 ms cuts plane RMS from 0.41 to
0.039 mm on the same pixels. It does not change the frame rate: delivery follows
the frame time, which the shipped path leaves at 20 ms, so a 10 ms capture still
delivers 4.6 fps (measured 2026-11-09). The September probes' 9 fps set the frame
time to 10 ms as well. `sweep --frame-time-ms 10` does that since 2026-11-09 and
delivered 9.04 fps live; the window reads the same setting from `[captures]
depth_frame_time_ms` (fake-tested, not yet live), and the sweep's 9 fps is the
Stage 1 recipe. The
application config had never held `depth_exposure_ms` and no capture record
carried one, so every application capture to that day ran at 20 ms. The 2026-09-10
full-turn test rejected 10 ms as undersized; that was an unconverged
registration, not the exposure.

Consequences: the registration campaigns, the gates and the metric correction
were all tuned on out-of-envelope, saturated data, and three size errors
blamed on the sensor turned out to be registration.

## Next steps, in order

The plan with stages and exit criteria is [roadmap.md](roadmap.md), and its
status log is the running record. In brief, as of 2026-11-10:

1. Done: Stage 0 (the application runs the in-range code) and the Stage 1
   measurements. The scanner sits at about 172 mm pooled over a turn of the
   target, noise is flat from 140 to 200 mm, no alias phantoms are seen, and a
   10 ms frame time gives 9.04 fps at no measured cost. The recipe is frozen in
   [capture-guide.md](capture-guide.md) and the instrument report heads
   [metric-accuracy.md](metric-accuracy.md).
2. Done 2026-11-10: Sitting 2 ([sitting-2.md](sitting-2.md)). The metric
   correction is kept (R2: +0.078% corrected against -0.452% factory on the
   ball at about 165 mm). The ten Stage 2 acquisitions pass the size, spread
   and coherence lines (scorecard above).
   The bad-capture line found two captures that used to come out as a mesh
   with no warning, and both are now refused: a wrong depth band (the
   turntable fit is refused at 60 degrees, 2.49 mm against 0.75, and the
   chain's result is refused as incoherent) and a subject moved part way
   (frames given the same pose hold depth images that disagree; the message
   names the fault). Frame spacing alone holds to 12 degrees a frame on
   replay and 24 degrees is refused; no replay has motion blur. The checks,
   their written lines and results are in the roadmap's status log.
   Outside the stages, the owner's 1/18 truck bed registers at full rate and
   has a mesh (`/home/ben/scans/diagnostics/20261110-truck-bed/fleet/`). Its
   inside width at the top reads 99.7 to 100.1 mm against 100 mm by the
   owner's calipers; the rear height (42 mm) could not be matched to two
   surfaces the mesh holds.
3. Then hand-held (Stage 3) at 9 fps. It starts by replaying the hand-held
   captures through the pose-matched check and counting what it refuses
   (the check is off for scans in pieces until it knows about pieces), then
   replay checks of the speed readout and the tracker at the higher rate.
   After it: a detailed printed part (Stage 4), chalk on metal (Stage 5),
   and the chassis (Stage 6).

## Housekeeping

- The working tree carried 29 days of uncommitted work (about 22k lines) on
  2026-10-15. Commit in small steps. Since 2026-10-16 branch `baseline`
  (tag `baseline-v1`, local) holds the tree with every gate green on the
  fleet; merging it and pushing are the owner's calls.
- The documentation was consolidated on 2026-10-15; originals are under
  `archive/` and are not maintained.
- Evidence lives outside git under `/home/ben/scans/` (59 GB); a clone does
  not carry it.
