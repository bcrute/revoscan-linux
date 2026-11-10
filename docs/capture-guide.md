# Capture guide: distance, exposure, background, subject, speed, and what the app tells you

Consolidates capture-checklist.md, coverage-and-subject.md, practical-component-scanning.md, scanner-validation-plan.md and the still-valid advice of handheld-reliability-plan.md (all now under docs/archive/).
Current as of 2026-11-09 (the frozen turntable recipe); every number carries its date and evidence root, and the registration and tracking mechanics live in docs/tracking.md.

## The recipe

### The frozen turntable recipe (Stage 1 of docs/roadmap.md, 2026-11-09)

Stage 2 runs every acquisition under this recipe and changes nothing in it. Each
line carries the measurement that chose it; the evidence root is
`/home/ben/scans/diagnostics/20261109-setup-check/`.

| Setting | Value | Chosen on |
| --- | --- | --- |
| Distance | the setup as it stands: the target's median depth about 172 mm pooled over a turn, per-frame medians 162-182 mm as it turns (the window's distance readout shows the per-frame one) | R1: plane noise is flat from 140 to 200 mm (p25 patch RMS 0.024-0.028 mm, about a tenth of the smallest tolerance) and rises past 200; inside that span, farther shows more of the part, which a 610 mm chassis needs |
| Exposure | 10 ms | 20 ms saturates white PLA (about 0.5 mm fringe ripple); unchanged since 2026-09 |
| Frame time | 10 ms (about 9 frames a second) | R6 step 1: 9.04 fps live; noise 0.99x and returns 0.94x the 20 ms frame time, inside the run-to-run spread; the turntable model coherent, 944.1 frames a turn against an image period of 945 |
| Depth band | 60-250 mm | R4: 99.93% of returns at 140-250 mm, none below 135 mm, 0.06% at 250-300; R3d and R6 registered coherently with it |
| Background | nothing within 50 cm behind the turntable, or matte black cloth | R4 found no alias phantoms in this setup; re-check on any new scene |
| Turntable | as it is: about 104 s a turn, about 945 frames a turn | the turntable model registered it coherently at this rate (R3d at 4.6 fps, R6 at 9) |
| Length | at least 2.2 turns per acquisition (about 230 s, about 2100 frames) | R3: a 1.3-turn capture came back incoherent before the timing fix; R3d and R6 used 2.45 and 2.3 turns |
| Registration | `scanner3d reconstruct` with the turntable model, `--depth-band 60 250` | R3d, R6 |
| Metric correction | decided by R2 on a dedicated cue-ball acquisition before the five held-out runs; until then every result is scored with and without it | criterion 2 in metric-accuracy.md: a calibration is frozen before the held-out check |

From the command line: `scanner3d sweep OUT --exposure-ms 10 --frame-time-ms 10
--decimate 1 --frames N --duration S`, or set `[captures] depth_exposure_ms = 10`
and `depth_frame_time_ms = 10` once for the window and the sweep. The window's
frame-time path has been tested against a fake scanner only.

The earlier advice of 120-150 mm stood on the vendor range and on a 2026-09
comparison of 140 against 250 mm. R1 measured the range in between and found no
reason to give up view size for it. Closer than 140 mm has not been measured at
this setup; it stays open as a Stage 5 question for small features, not a
recipe item.

### The three settings that matter anywhere

Three settings decide whether a capture is worth processing. The rest of this
guide is detail on them, or on what follows from them.

1. **Subject 140 to 200 mm from the sensor, about 170 as in the recipe.** The
   MINI is specified for 100-200 mm and every capture on disk before
   2026-11-09 sat at 200-273 mm, at or past the end of that range, where the
   noise rises. The application shows the median depth beside the rotation
   readout, under the preview.
2. **10 ms exposure for white or matte subjects.** That is the default for the
   window and for `scanner3d sweep`. Use 20 ms only for a dark or metallic
   subject you have not chalked: `depth_exposure_ms = 20` in the config file,
   or the window's exposure choice.
3. **An empty or black background.** Nothing within 50 cm behind the subject,
   or matte black cloth about 30 cm behind it. A far surface aliases back into
   the near range as phantom returns.

## The short version

| Decision | Do this | Why |
| --- | --- | --- |
| Working distance | 140-200 mm from the sensor to the subject, about 170 for the recipe; never past 200 mm | noise flat 140-200 mm and rising past 200 (R1, 2026-11-09); 140 mm measured 1.7x more self-consistent than 250 mm (2026-09); every capture before 2026-11-09 sat at 200-273 mm |
| Exposure | 10 ms (the default) for white or matte subjects; 20 ms for dark or metallic ones | 20 ms saturates white PLA and bends every frame by about 0.5 mm; exposure alone leaves the frame rate at about 4.6 fps |
| Frame time | 10 ms (`--frame-time-ms 10`, or `depth_frame_time_ms = 10`) | sets the delivery rate: 9.04 fps live at no measured cost in noise or returns (R6, 2026-11-09) |
| Background | matte, dark cloth hung at least 30 cm behind the subject, or nothing within 50 cm | a surface about 26 cm behind the turntable aliases to 60-130 mm and lands inside the near clip as phantoms |
| Subject | matte, light, asymmetric; chalk spray on metal and dark plastic | anodised aluminium and black plastic returned about 2% depth (2026-10-01); 63-98% of samples on an unprepared part were empty |
| Scale reference | a sphere (the cue ball) or an upright cylinder on the platform | the one shape whose fit tells you about shear and scale; a lying cylinder does not |
| Turntable speed | the turntable as it is, about 104 s a lap; at least 2.2 laps | the turntable model registered this speed coherently at 4.6 and 9 fps (R3d, R6, 2026-11-09); the app's speed readout was drawn for the frame-to-frame chain at 4.6 fps and calls it too slow at 9 fps, a Stage 3 item; two laps closed the held-out loop from 14.4 to 0.9 degrees |
| Hand-held speed | 2-3 cm/s, every frame kept, pause over scanned surface for 2 s after a loss | 2-5 cm/s with one frame in three was the limiter on 2026-09-04 |
| USB | a powered hub is fine; check `dropped_by_sequence` is 0 | the link is USB 2 at any port, so a root port adds no bandwidth; 641 frames through the powered hub had no drops (2026-11-09), though one earlier lap on a Realtek hub logged 28 |
| After a capture | the scanner is idle when the stream is closed; the preview is not restarted | there is no host-side emitter-off |

## Working distance

The MINI's depth unit is 1/200 mm (0.005 mm per count, 16-bit), so the deepest
code the sensor can write is 327.675 mm and the deepest committed returns seen
in real frames are about 290 mm. The vendor's published working range is
100-200 mm. That is the range the fringe projector and the factory calibration
were set for; a capture past it is not undefined, but everything measured on
this scanner says it is worse.

| Standoff (2026-09-01, `/home/ben/scans/scan/20260901-*` and the validation plan) | Pair RMSE | Overlap | Self-agreement |
| --- | --- | --- | --- |
| about 140 mm | 0.65 | 100% | 1.84 |
| about 250 mm | 0.723 | 94.8% | 3.07 |

Closer is 1.7x more self-consistent. The 58.0 mm can measured 57.705 mm at
122.7 mm standoff (-0.51%) and between -0.49% and -2.26% across 98, 123 and
244 mm (2026-09-02, `docs/archive/can-support-results.md`).

Where the captures actually were (2026-10-15 audit of every `scan.scanner3d`
and capture folder on disk): app and `sweep` captures at 200-230 mm median,
the owner's last two hand-held scans at 230 and 273 mm, the cue ball at
186-221 mm, the white model at 205 mm. Only `20260924-144314` (180 mm) was
inside the published range. Every tracking gate, the registration campaigns
and the metric correction were tuned on that data. Two things in the code
pointed the wrong way and should not be read as the envelope: the early
"84-290 mm" constants came from nine frames of one capture (the plausibility
check now uses the published 100-200 mm, changed 2026-10-15, and says so about
a frame outside it), and the clip `DEPTH_CLIP_NEAR` / `DEPTH_CLIP_FAR` of
60-300 mm is a plausibility filter, not a recommendation. The registration
depth band (the window's "depth band" control, replacing the sensor's 60-300;
its default is that same 60-300) is the band the registration uses; with a
subject 215 mm out, 130-275 made every frame agree where 60-300 did not. Set
it to bracket the subject with a margin, not to the clip: for the turntable
recipe at about 170 mm it is 60-250 (R4, 2026-11-09). Every capture records
its band and Reconstruct reads it back; the default stays 60-300, so set the
far end by hand. The near end is not raised: raising it would hide the
near-field phantoms.

Field of view at median depth: about 33 degrees across and 25 degrees down,
roughly 83 x 52 mm visible at 117 mm, proportionally more further out. The
principal point sits 6.6% across the frame from centre, so the view is lopsided
(`docs/archive/principal-point.md`). A subject of 40-70 mm across fills the
view at 150 mm; larger parts need the hand-held piece-by-piece workflow.

The application shows the median depth beside the rotation readout, under
the preview, so the distance is on screen before Capture is pressed; keep it
between 140 and 200 mm, about 170 for the recipe. (Before 2026-10-15 there was no distance readout, and
the median had to be read from the log or from `scanner3d reconstruct`
afterwards.) For a wall or bench mount at 45 degrees, a 12 inch mount height
puts the platform at about 431 mm, beyond what the sensor can represent; 8
inches gives 290 mm and is still too far; 6 inches gives about 212 mm.

## Exposure

The sensor powers on at 20 ms. Until 2026-10-15 nothing in the window
changed that (the config file had never held `depth_exposure_ms` and no
capture on disk records one), so every window capture to date ran at 20 ms.
Since then the default is 10 ms, for the window and for `scanner3d sweep`, and
20 ms has to be asked for.

| Exposure (2026-09-07, `/home/ben/scans/diagnostics/20260907-thorough/`) | Plane RMS, white PLA | Depth fps |
| --- | --- | --- |
| 20 ms, gain 24 (power-on) | 0.149-0.217 mm, fringe-periodic | 4.49 |
| 15 ms | 0.016-0.045 mm | 5.96 |
| 14 ms | 0.016-0.045 mm | about 6.6 |
| 12 ms | 0.016-0.045 mm | 7.75 |
| 10 ms, gain 32 | 0.016-0.045 mm | 9.14 |
| 7 ms | not measured on the plane; 12.95 fps over 15 minutes | 12.95 |

The 20 ms ripple is saturation: the fringes clip on a white surface, the phase
decode is biased by about +-0.5 mm with the fringe period, and the bias is in
every frame, so it averages out neither over frames nor over a sweep (memory
note, 2026-09-10; `exposure-saturation-ripple`). On the cue ball the plane RMS
was 0.41 mm at 20 ms against 0.039 mm at 10 ms. 10 ms is the choice for white
or matte subjects, and the default. Shorter exposure loses whole-image returns
at the frame's edges on a moving fringe (edge retention 74.7% at 14 ms against
98.2% at 20 ms on the 2026-09-08 stopped comparison,
`/home/ben/scans/diagnostics/20260908-stopped-timing-centered/`), and dark
parts return little light at any exposure, so a dark unprepared part may still
want 20 ms. Chalk it instead and use 10 ms.

How to set it:

- The window's capture exposure choice (7-20 ms in whole milliseconds). It
  starts at the config file's value, or 10 ms. The preview always runs at 20
  ms; a capture at another value adds about 10 s either side, discards the
  first 12 frames and 1 s while the sensor settles, and turns the colour camera
  off for that capture. The window's exposure path has been tested against a
  fake scanner only, so the first live capture from it is a Phase 2 step with
  the replug procedure at hand (docs/roadmap.md).
- `[captures] depth_exposure_ms` in the config file, read by the window and by
  `scanner3d sweep`. `scanner3d config --set-depth-exposure MS` writes it and
  `--unset-depth-exposure` returns to the default 10 ms. Stating `20` keeps the
  scanner's power-on exposure and sends no control at all.
- `scanner3d sweep` uses the file's value, or 10 ms; `--exposure-ms MS`
  overrides both, and `--exposure-ms 20` sends no control. 10 ms in-stream was
  live-verified through `sweep` on 2026-09-24. `--rgb` cannot be combined with
  a shortened exposure: named together they are refused, and a sweep that was
  left to the default keeps 20 ms and says so on stderr.
- `scanner3d sweep --frame-time-ms MS` (7 to 20) also shortens the frame time,
  which is what sets the delivery rate: 10 ms delivered 9.04 fps live on
  2026-11-09 with noise and returns within the run-to-run spread of 20 ms (R6 in
  docs/roadmap.md). The exposure may not exceed it; a default exposure that
  would is cut to it. `[captures] depth_frame_time_ms` (`scanner3d config
  --set-depth-frame-time MS`) sets it for the window and for `sweep`.

If the exposure fails to restore afterwards the app says so and asks for the
scanner to be unplugged and replugged (the "Scanner unplugged and replugged"
button clears the state). Never write a timing control straight after closing
the stream: that hangs the MINI's USB stack and only a replug recovers it
(memory note `usb-reopen-hang`). The app switches exposure inside one open
stream for that reason.

## Background and phantoms

Under the MINI's structured light, a surface far behind the subject does not
drop out: it aliases. The decoder's reciprocal-depth increment is
D = 0.0054 per mm, so a surface at 250 mm appears also at about 106 and 68 mm
(fringe orders 1 and 2), one at 480 mm at 134 and 78 mm. Since 2026-08-31 a
surface about 26 cm behind the turntable put phantoms at 60-130 mm, inside the
near clip, on two captures (memory note `near-field-obstruction`). They are
not optics and not noise; raising `DEPTH_CLIP_NEAR` would hide them by also
removing legitimate near returns, so do not.

What worked: a matte grey-black cloth hung 30 cm behind the turntable took the
near-range return fraction from 0.8-1.0% to 0.00% on `20260904-020845`. An
empty background (nothing within 50 cm) works as well. Hand-held views look
past a cloth sized for the turntable: frame 23 of `20260904-164506` has a band
of far returns across its top. For hand-held work the cloth has to cover
everything the camera can point at, or the room has to be far enough to fall
past the clip at every fringe order.

The scenery also costs coverage. Readiness divides the surface seen from two
directions by every occupied cell in the world frame; on a 190-frame turntable
sweep the subject's own bands scored 0.80 but the sweep was refused at 0.471
against 0.50 because the room outvoted the subject (2026-09-16). No threshold
fixes that; keep the room out of the depth band and out of view.

Light: indirect room light, no sunlight and no screens facing the subject.
Zero in a depth frame means no return, never "far".

## Preparing the subject

The projector is blue. What returns under it (2026-10-01, the ESC test): white
and light matte PLA returns almost everywhere; red anodised aluminium and a
black plastic case returned about 2% of their pixels; the turntable's white dot
markers return strongly. On an unprepared metal part 63-98% of samples were
empty. The owner's parts are mostly metal, so the standard is: chalk spray or
a matte developer spray before scanning, wiped off after. It costs nothing in
geometry at the 0.2 mm + 0.3% tolerance the owner set (2026-09-16).

Shape matters for registration. An object with no asymmetric feature has a
twin: turned by 180 degrees it fits itself to within about 1%, and the
turntable model and the piece joins both have refused or mis-joined on it
(the plain box in the synthetic join suite cannot be placed; the two-orientation
validation of 2026-09-02 produced a 179 degree wrong fit). Put something
asymmetric on or beside the part, and when scanning in two orientations keep
that feature in both. A single cylinder can be registered only if it sits
off-centre on the platform.

For a scale check, use a sphere or an upright cylinder. A sheared sphere of
radius 20 fits radius 20.2577 with RMS 1.59 against 0.0025 for a sound one;
an upright cylinder shows a shear as 161.7% of its radius, a lying one shows
nothing. The cue ball is the reference the metric correction (fy x 0.996,
depth x 1.0015, since 2026-09-11) was set on and the one the owner's tolerance
is judged on; the printed target (`reconstruction-target-v1`, 92 x 82 x 56 mm,
printed 91.90 / 81.85 / 55.85 and 91.77 / 81.74 at mid-height by the owner's
calipers, pocket 12.10) is a second data point, and a print plus one set of
calipers cannot resolve the 0.3% criterion on its own (memory note
`reference-object-gap`).

## Turntable or hand-held

The turntable is the convenience: the owner can leave it running. Hand-held is
the requirement, because the chassis parts do not fit a platform view and must
be scanned in pieces.

### Turntable

- Subject centred, or the asymmetric feature off-centre; the platform's white
  dots in view help the search but are not required.
- One lap at a speed the app calls good: the readout under the preview says
  "rotation speed: waiting for motion" until the subject moves, then good,
  too slow or too fast with "Speed the rotation up." or "Slow the rotation
  down." It measures travel per frame against the 3-9 noise-floor band the
  registration works in. At the 4.5 fps of a 20 ms frame time a lap in
  90-120 s gives about 2 degrees per frame. The band belongs to the
  frame-to-frame chain; the turntable model registered the owner's turntable
  at about 104 s a lap coherently at 4.6 and at 9 fps (0.38 degrees a frame at
  9; R6, 2026-11-09), where the readout says too slow. Whether the readout
  should scale with the frame rate is a Stage 3 question. Discrete steps over about
  20 degrees fail; 24 frames at 15 degrees work but drift 65 degrees over a lap
  at 7.8 degrees per frame against 23 at 3.9 (2026-09-02).
- At least 2.2 laps. The second lap closed the held-out loop from 14.4 to 0.9
  degrees and gives the joint refinement its revisit pairs.
- The frame-spacing controller ("hold spacing", off by default) is for the
  turntable, where every-frame travel sits below the band; leave it off
  hand-held.
- The turntable model (`scanner3d.turntable`, one axis and rate) is offered to
  a single-piece turntable capture and is the most accurate registration when
  the axis is found to 0.2 degrees and the centre to 0.5 mm; it is not offered
  to a capture in pieces.
- The platter wobbles about +-0.43 degrees per turn and frames arrive in
  53/386 ms pairs although captured evenly, so angles come from the data,
  never from delivery times (memory note `delivery-time-pairing`).

### Hand-held

- Keep every frame (the default since 2026-09-06). At one frame in three a
  hand moving at 2-5 cm/s put 6-36 mm and up to 11 degrees between kept
  frames and lost the object (2026-09-04).
- Move at 2-3 cm/s and keep the subject 140-200 mm away, about 170. Start slowly: the
  tracker's first fast step with nothing measured before it is a jump.
- Scan across a corner so the next face shares surface with this one.
- When the card says `TRACKING LOST - SEARCHING` or `Found it - confirming,
  hold still`, hold the scanner still over something already scanned; about
  2 s is enough. A loss never ends the scan: frames keep being written as a
  new piece.
- To turn the part, press Pause, turn it, press Resume, and start on surface
  the first piece saw, with some overlap. Or scan straight through the turn.
  Either way the capture is in pieces and Reconstruct joins them.
- A piece needs at least six placed frames to be joined; give each one a few
  dozen, with its landing on the other pieces first. A piece that lands on a
  side never seen, or on a side identical to one already seen, is left out
  with its reason.
- Do not try to scan a plain box face by face; the plain face has no place to
  land.

## What the app shows and does not show

| Shown | Where | Meaning |
| --- | --- | --- |
| Median depth | beside the rotation readout, under the preview | the median distance of the valid returns in the live frame, in mm; keep it at 140-200, about 170 |
| Rotation speed verdict | under the preview | travel per frame against the registration band; turntable only |
| Tracking status | the card | `TRACKING LOST - SEARCHING`, `Found it - confirming, hold still`, `PIECE n - NOT JOINED YET` with "keep scanning"; a piece is joined live only when two searches agree |
| Frames kept, accepted and dropped | the card and the capture ending | the ending counts frames and says how many times the spacing moved |
| Depth band | the window's control | the band the registration uses; default the sensor's 60-300 mm (see Working distance) |
| Exposure | the capture control | 10 ms unless changed (the config file's value, if it states one) |
| Preview idle | message after a capture | "Preview was NOT restarted: the scanner is idle. Press Preview to look again." |

Not shown: the per-frame return fraction; whether the piece will join offline
(only Reconstruct says); the exposure a past capture used (a capture at a
shortened exposure records it in `scan.scanner3d`; one at the 20 ms power-on
records nothing). The idle message is the whole story on idling:
there is no host-side emitter-off on this unit, a closed stream is the only
idle, and since 2026-09-05 no capture ending restarts the preview (before
that a finished capture restarted it and read as the scanner never shutting
off).

Hardware behaviour to expect: discrete back-to-back captures need about 2 s
between them (failures were always a short frame of 358,402 bytes, 280 of
400 rows); the device re-enumerates about 1.2 s after STREAMOFF; the quiet
stop takes 6 s; one lap on a Realtek hub logged 28 dropped frames against 0 at
the root port, and the can measured 56.641 mm through the hub and 56.689 direct;
641 frames through the owner's powered hub had no drops (2026-11-09), so watch the
capture's `dropped_by_sequence` rather than avoiding hubs.
Firmware v2.8.7.20220610; flashing is gated off.

## Reading the log

The application log is at `$XDG_STATE_HOME/scanner3d/scanner3d.log`, which
is `~/.local/state/scanner3d/scanner3d.log` by default. It is the ground truth
for what the capture did: on 2026-09-30 the owner reported that the Resume
never joined while the log showed it joined 4 s before Stop, after 17
searches. Look for:

- each kept frame's acceptance with the reference that placed it, or its
  refusal with the tracker's reason (`tracking_no_candidate`,
  `tracking_candidates_disagree`, `tracking_model_rescue_unsupported`,
  `tracking_frame_empty`, `tracking_frame_unusable`);
- `tracking lost` with the three failures, then the piece start;
- each search's verdict, duration and runner-up margin, and the confirmation
  or withdrawal;
- the cadence span at the end of a capture (how many times the spacing moved
  and how many were refusals), which is not written to the capture folder;
- the exposure switch and its restoration.

In the capture folder, `scan.scanner3d` is the project file `reconstruct` and
`export` take; `tracking-loss.json` and `segment-*/piece.json`, `join.json`,
`piece-end.json` describe pieces; `diagnostics/` holds every delivery so a
search can be replayed. After Reconstruct, `reconstruction.json` carries each
piece's outcome under `pieces` and the dropped frames with their reasons.
`scanner3d reconstruct --ignore-live-joins` and `--no-joint-refinement` show
what each stage contributed; `--no-metric-correction` is the control for the
cue-ball correction. The app runs the repository's code through an editable
install and must be restarted to pick up a change.

## Before pressing Capture

1. Subject chalked if metal or dark; asymmetric feature in view; cue ball or
   upright cylinder on the platform if the scan is to be measured.
2. Median depth readout at 140-200 mm, about 170; depth band bracketing the
   subject (60-250 at the recipe's distance).
3. Empty room or matte black cloth behind; no sunlight or screens.
4. Exposure 10 ms (the default) for a white or matte part; 20 ms only for a dark
   or metallic one you have not chalked.
5. Scanner on the owner's powered hub (it always runs at USB 2 speed; the hub
   is for power, owner 2026-11-09); 2 s since the last stream.
6. Turntable: speed readout good, two laps. Hand-held: every frame, 2-3 cm/s,
   start slow, scan across corners, pause over scanned surface after a loss.
7. Afterwards: the preview stays off; read the log, then Reconstruct.
