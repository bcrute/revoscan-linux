# Tracking: live placement, loss, recovery, pieces and offline joins

Consolidates tracking.md, tracking-loss.md, tracking-performance.md, frame-spacing.md, adaptive-capture.md, handheld-reliability-plan.md, handheld-reliability-results.md and the hand-held parts of scanner-validation-results.md (all now under docs/archive/).
Current as of 2026-10-15; dated numbers carry their capture or diagnostics root.

## Where things stand

The live tracker places each frame by agreement between independent references
and refuses a frame it cannot place. Three refusals in a row are a tracking
loss. Since 2026-09-30 a loss, or an operator's Pause and Resume, starts a new
piece at once: frames keep being written and tracked in the piece's own
coordinates, a background search tries to join the piece to what was scanned
before, and Reconstruct joins the pieces afterwards by evidence or leaves one
out with its reason. Nothing waits on a search and nothing guesses a pose.

What is measured, not promised: the scanner delivers about 4.5 depth frames a
second at its 20 ms power-on exposure, which is what every app capture has run
at; hand motion at that rate is nearly unpredictable, so the constant-velocity
prior is worth less than no prior; the real hand-held problem is drift of
accepted poses (about 8 mm between revisits on a five-minute scan), which the
joint refinement reduces to 0.2-0.3 mm against turntable truth; and the
operating envelope the whole thing was tuned in sits outside the sensor's
published 100-200 mm working range (see "Open problems").

## The owner's rules

These are requirements, stated by the owner, and every design decision below
is subordinate to them.

| Rule | Stated | What it means in code |
| --- | --- | --- |
| A frame that cannot be placed is thrown out, never integrated and never a reason to refuse the whole sweep | 2026-09-24 | `reconstruct_sweep` records dropped frames with the tracker's refusal, consumers take the placed subset, and a sweep is refused only when fewer than `MIN_PLACED_FRAMES` (3) place. Never relax a placement gate to keep a frame. |
| A tracking loss must never end a hand-held scan | 2026-09-24 | Recovery has no attempt or time ceiling; since 2026-09-30 a loss starts a new piece and the scan carries on at once. |
| Scanning in pieces must join: scan one side, turn the part 90 degrees, scan the other side with some overlap | 2026-09-24 | Pause, turn, Resume (or scan straight through the turn) yields pieces that Reconstruct joins by the feature search, confirmed by halves, then refined jointly. |
| Hand-held has to work; the turntable is a convenience that lets the owner work on other things while the scan runs | 2026-09-24 | Judge changes on many hand-held recordings and on drift against truth, never on turntable survival alone. |
| A join has to be right; the joint refinement makes it precise afterwards | 2026-10-01 | Join gates test correctness (every wrong join measured so far was 8.7 degrees or more off), not precision. |

The owner's real targets are RC chassis parts, mostly metal, scanned hand-held
in pieces.

## Live tracking

### Frame rate, and what a hand does between frames

The MINI delivers about 4.5 depth frames a second at the 20 ms power-on
exposure (each frame needs a full fringe sequence; measured 4.49-4.51 fps on
every capture since 2026-09-06). Delivery follows the frame time, not the
exposure: probes that shortened both delivered about 6.6 fps at 14 ms, 9.1 fps
at 10 ms and 12.95 fps at 7 ms (acquisition only, 2026-09-07,
`/home/ben/scans/diagnostics/20260907-thorough/`). The shipped path sets the
exposure only and leaves the frame time at 20 ms, so a 10 ms capture still
delivers 4.6 fps (641 frames, 2026-11-09). `sweep --frame-time-ms 10` delivered
9.04 fps live the same day; the window reads `[captures] depth_frame_time_ms`
(fake-tested, not yet live). Every app capture to
2026-10-15 ran at 20 ms: the config file had never held `depth_exposure_ms`
and no `scan.scanner3d` recorded one (audit of that day). The default is 10 ms
since then, and no live app capture at 10 ms exists yet. So the tracker has
only ever seen frames 0.22 s apart, and a hand at 3 cm/s moves 7 mm per frame.

Measured independently of the tracker by a wide-reach ICP between consecutive
kept frames on the two hand-held captures of 2026-09-04
(`/home/ben/scans/scan/20260904-120924`, `-164506`): 4-14 mm of surface travel
and 6-36 mm of camera translation with up to 11 degrees of turn per kept frame
at the then default of one frame in three (0.67 s apart); 2-12 mm when every
frame is seen. Frames 23 and 24 of 164506 were unfittable at 12, 25 and 40 mm
reach: the view had changed by most of the target's width in 0.67 s. No gate
can bridge that; only spacing or speed can.

### Three references and a mutual agreement

`scanner3d.tracking` is one deterministic, bounded module used by the live
capture, by the tentative chain of a relocalization and by `reconstruct_sweep`.
For each ordinary frame it forms up to three candidate placements, each a
refinement from a stated initial transform, and decides between them.

| Candidate | Reference | Why |
| --- | --- | --- |
| `adjacent` | the previous accepted frame | the most direct measurement, when it works |
| `keyframe` | one accepted frame chosen for its viewpoint, nearest the predicted pose | a second opinion from somewhere the previous frame is not |
| `model` | a bounded sample of several accepted frames in model coordinates | the only reference broader than one view, so the only one that does not accumulate drift |

Each candidate must be finite, converged, inside the residual gate, well
matched and used, overlapped with its reference, and not a jump (the travel
gate). Survivors are grouped into the largest sets in which every pair agrees
with every other; one largest group places the frame, two comparable groups
refuse it, and a lone dissenter is outvoted and named in the record. The pose
comes from the broadest reference in the agreeing group, in the order
`model`, `adjacent`, `keyframe` (`PREFERENCE_ORDER`; the earlier module
overview that put keyframe second was wrong and was corrected 2026-09-07). A
`model`-only survivor is a rescue and must span at least three accepted
viewpoints and overlap the frame by 0.55.

| Gate or bound | Value | Source |
| --- | --- | --- |
| noise floor | 0.65 depth units (mm) | `pipeline.NOISE_FLOOR` |
| residual gate | 2.60 (4 x noise) | `relocalize.LOCAL_RESIDUAL_MULTIPLE` |
| matched and used fractions | 0.55 and 0.40 | `relocalize` |
| reference overlap | 0.35; 0.55 for a model-only rescue | `tracking.MIN_REFERENCE_OVERLAP`, `RESCUE_MIN_OVERLAP` |
| travel gate | 15.6 (24 x noise) | `tracking.MAX_TRAVEL_MULTIPLE` |
| agreement gate between candidates | 5.20 (8 x noise) | `tracking.AGREEMENT_RESIDUAL_MULTIPLE` |
| ambiguity margin for tied groups and coarse rankings | 1.15x | `multiview.AMBIGUITY_MARGIN` |
| convergence threshold | 0.0065 (a hundredth of the noise floor, absolute) | `tracking.CONVERGENCE_NOISE_FRACTION` |
| keyframes held | 12 (anchor and newest two never evicted) | `MAX_KEYFRAMES`, `PROTECTED_RECENT_KEYFRAMES` |
| accepted clouds retained | 32 | `MAX_RETAINED_CLOUDS` |
| points per candidate source, model reference | 900, 1800 | `CANDIDATE_SOURCE_POINTS`, `MODEL_REFERENCE_POINTS` |
| frames per model reference | 8 | `MAX_REFERENCE_FRAMES` |
| ICP solves per frame | 3, or 4 with the prior retry; at most 3 more when the adjacent check acts | policy |
| adjacent check margin | 2.0x on the feature search's misfit | `tracking.ADJACENT_CHECK_MARGIN` |

Convergence is stated in absolute units because the solver's default of a
fraction of the target's extent reported healthy fits as unconverged at fifty
iterations; at a hundredth of the noise floor the same fits converge in five
to nine iterations with residuals equal to three decimals. Every bound reaches
the durable record as a schema-versioned `TrackingPolicy` (schema 6), so a
capture's decisions and a reconstruction's can be seen to have run the same
one.

### The adjacent check (2026-10-15)

Every refinement here starts from a seed, and the adjacent one starts from the
identity. When the identity lies in the wrong basin the adjacent solve
converges somewhere wrong with a passable fit, the keyframe and model solves
are seeded from that answer, and either they refuse (the adjacent answer then
stands alone) or they follow it and outvote the one reference that did not.
The travel gate cannot see it when the camera swings round the object, because
the surface barely moves.

Measured on 20260928-150210's Resume piece (deliveries 133-303 as one piece):
delivery 172 was placed by the adjacent reference alone at 17.5 degrees and
52 mm from 171 (residual 2.12, matched 0.77); the same two clouds hold a
minimum at 4.1 degrees and 6.5 mm (residual 0.41, matched 1.00) that neither
undamped nor damped Gauss-Newton steps from the identity reach. At delivery
288 the adjacent and the model it had seeded agreed at 23 degrees and outvoted
the keyframe.

So a contested decision - the adjacent candidate the only survivor, or the
survivors disagreeing beyond the agreement gate - has its adjacent answer
checked by a pairwise feature search of the same two frames, which needs no
seed (`IncrementalTracker._check_adjacent`, about 0.4 s). The search's best
placement is acted on only when it is elsewhere, the tracker's placement fits
`ADJACENT_CHECK_MARGIN` (2.0) times worse on the search's own misfit, and the
adjacent refinement started from the search's placement clears the fit's own
gates. If it clears travel too it replaces the adjacent candidate; if only
travel refuses it, the adjacent candidate is refused (the frame is thrown out,
per the owner's rule). Either way the keyframe and model candidates are formed
again from the corrected starting pose and the ordinary decision runs, every
gate unchanged. The verdict is on the decision (`adjacent_check`) and the
counts in the reconstruction's tracking record (`adjacent_checks`). It runs
only on the scipy backend and not in the adjacent-only tentative chain.

Effect on the Resume piece: deliveries 172-174 refused, 175 and 288 replaced;
windows 133-240 searched into the first side now agree within 1.7 degrees (14
of 16, against the 19 degrees 133-164 were out before); revisit pairs re-fitted
directly went from 387 to 653 with the median surface move 0.87 to 0.46 mm and
pairs over the agreement gate 5.2% to 1.5%.

Why 2.0 and not the 1.15 ranking margin, measured over 13 captures judged by
re-fitting overlapping non-neighbour pairs: the two wrong placements were
2.5-3.0x and 5.6x worse, and the one change that improved 20260908-045034 was
2.19x; every change at 1.16-1.92x (11, in five captures, both fits poor)
improved nothing the judge could see, and one at 1.25x refused frame 12 of
20260930-160546's second piece and lost the nine consistent frames after it.
At 2.0 the other eleven captures reconstruct exactly as before.

### Keyframes by motion and novelty

A frame becomes a keyframe when its pose is further than the keyframe motion
gate (6 degrees, 6 noise floors) from every existing keyframe, or when it
overlapped the model reference under 0.60 while out of the stationary band.
Among the unprotected keyframes the one closest to another is evicted. Every
insert, retain and evict decision is recorded with its measurement.

### The motion prior, and why it is not the lever

The tracker keeps one constant-velocity estimate, the step between the last
two accepted frames (there is no IMU on this unit). It seeds the keyframe and
model solves from `previous_pose o velocity` and may retry a refused adjacent
solve once from it. The identity-seeded adjacent attempt stays first so that
`reconstruct_sweep` can pre-fit adjacent pairs across worker processes and
still agree with the live chain. The prior is withheld with no continuous
chain, past three delivery steps since the last acceptance, past the travel
gate, or inside the stationary band (1 degree, 1 noise floor; a turntable is
not in it, since the object moves).

Measured 2026-09-24 on two hand-held recordings (`20260908-045034`,
`20260907-181004`, replayed CPU-only with the factory deprojection), the
prediction error of the shipped prior was 1.89 / 4.42 mm median against
1.26 / 2.85 mm for no prior at all (identity); a half-weight average of the
last two steps gave 1.15-1.19 / 2.66-2.73 mm. Hand motion at 4.5 fps is nearly
unpredictable and the shipped prior is worse than none. But replaying all 51
saved captures (12,277 frames) with the shipped prior against the damped one
gave 11,909 against 11,879 accepted frames, 7 against 8 terminal losses, 42
of 51 identical and the rest mixed both ways
(`/home/ben/scans/diagnostics/20260924-axis-and-width/handheld/`). The prior
is not the bottleneck and single-recording outcomes are chaotic, so it was
left as shipped. Do not re-tune it.

### The travel gate is judged against the prediction (2026-09-04)

The travel gate used to measure surface travel since the last accepted frame,
which made it the speed limit for a carried scanner: replaying the turntable
capture `20260904-020845` at larger strides, a 23-degree step placed at 15.706
against 15.600 was refused and the capture lost; the hand-held
`20260828-105933` died the same way at frame 70 (20.662 against 15.600); and
20260904-120924 was refused live at 19.9 and 25.9 mm. In every case the
solver had found the frame.

Now, where a prediction exists, a placement is refused as a jump only when it
is far from the last accepted frame AND far from where the prediction put it
(`travel_from_prediction`, recorded beside `travel`). The prediction itself
may exceed one gate and is discarded past three (`MAX_PRIOR_TRAVEL_MULTIPLE`;
46.8 units in one step is about 21 cm/s, where a fringe frame is
motion-corrupted anyway). A first fast step with no measured velocity is still
a jump, so a capture has to start moving before it moves fast. The prior is
formed after three refused gates rather than one. Replays: the speed ramp
built from 020845 runs to its end (36 of 38 placed through 23 and 28 degrees
per frame, the last two refused by reference disagreement, not travel);
20260904-120924 places 42 of 44; 105933 places 67 where it placed 65 and still
ends at frame 70, a jump by both readings. The residual, overlap and agreement
gates did not change.

### Bounded coarse recovery inside the tracker

Three refusals (nothing survived, survivors disagreed, an unsupported
model-only rescue) and one accepted case (tied groups with a distinctly
tighter member) are offered once to a coarse-to-fine recovery before they
stand. It builds two reference sets that share no accepted frame, each dealt
alternately across the capture and each required to span at least one
keyframe motion gate of viewpoint; ranks 25 orientations plus the last
accepted pose as a prior by the shared coarse score (a truncated mean over all
sampled points, misses costing a bounded `SCORE_MISS_CELLS`); requires both
`coarse_align`'s own verdict and the coverage margin to clear 1.15x against
the best genuinely different hypothesis, measured again on the hypothesis
actually admitted; refines up to four hypotheses within nine ICP solves; and
requires the second partition to confirm the placement inside the ordinary
agreement gate. It changes where refinement starts and nothing else. A frame
every reference called a jump is declined without a search.

Measured on `20260828-105933` (first 80 frames): 7 of 11 recovery attempts
placed (frames 29, 41, 42, 46, 47, 61, 62), each keeping the chain alive; the
ordinary references then place 32-35, which an earlier version lost at 34. On
`20260831-202514` (fixed scanner, spinning target, 38 frames, lost live) the
recovery at frame 31 clears a 2.108x score margin, 4.092x coverage margin and
0.169 disjoint disagreement and the replay accepts 38/38. On
`20260831-175352` the tie margin places frame 88 (pair diameters 1.620 against
4.760, 2.94x apart) and the replay accepts 91/91. None of these establishes
that an accepted pose is correct; each establishes why the loss was declared
and that independent evidence supports the continuation.

### Frame spacing

The capture keeps one delivery in `decimate` (a countdown, not a modulo, so a
changing spacing has one meaning). The optional "hold spacing" controller
(`CadenceController`) moves the spacing between 1 and 10 to hold the measured
travel inside the band the registration is measured to work in (3-9 noise
floors, `pipeline.TRAVEL_MIN_MULTIPLE` / `TRAVEL_MAX_MULTIPLE`, aiming at
their geometric mean): over the band it goes finer at once and
proportionally; under it, three frames in a row earn one coarser step; a
refused frame halves the spacing at once. It never touches a tracking gate
and it can never end the run. The capture's ending says how many times the
spacing moved and how many of those were refusals.

The defaults moved twice. Until 2026-09-04 the app kept one frame in three
with the controller off; the two hand-held captures of that day put hold
spacing on by default because at 0.67 s apart a hand lost overlap that every
frame would have kept. On 2026-09-06 the throughput work (below) changed the
default to every frame with the controller off, because coarsening while a
hand pauses discards the overlap needed when it starts moving again, before
the controller can react. That is the current state: `gui.DEFAULT_DECIMATE`
is 1 and the checkbox starts unticked. The controller remains available for a
deliberate turntable capture, where every-frame travel sits below the band.
The spacing span reaches the log and the operator but not the capture folder.

### Throughput (2026-09-06)

The GUI capture path delivered 1.84 fps against the camera's 4.5 while it
prepared frames in scalar Python, recomputed normals, created threads inside
ICP and built a live mesh. After NumPy preparation (230 to 25 ms a frame), a
bounded normal cache, a single SciPy query worker, immediate buffer return and
a 50 ms model-refresh duty, the headless capture job ran at 4.50 fps with
240/240 accepted (`/home/ben/scans/scan/20260906-163439`), and the visible
window at 3.80 then 4.49 fps once experimental live meshing was removed
outright (`20260906-171316`, 359/359 tracked, point-model builds 97 ms median
against about 700 ms with the mesh). Median live tracking time is 120-175 ms
a frame on CPU. Batched normal eigensolves on the RX 9070 XT through OpenGL
compute cut tracking to about 90 ms a frame with zero pose difference against
CPU on identical recordings (measured with the since-removed gpu_tracking_probe); nearest-neighbour
offload was slower and is not used. All accelerations were held to identical
decisions and poses on `20260828-105933` and the turntable captures; none
widened a gate. Changing the V4L2 frame interval (15, 10, 5 fps requested)
left delivery at 4.475 fps; the cadence is the exposure's, and only the
exposure control changes it.

### What a refusal does

Nothing. A refused frame appends no pose, touches no keyframe, slides no
retained cloud. Live, it enters the failure streak with the tracker's account
of which references were tried; offline, `reconstruct_sweep` drops it,
records it, and goes on.

## Tracking loss and recovery

### Detection

Three consecutive selected frames that could not be placed
(`capture_sequence.TRACKING_LOSS_STREAK`), by any of three routes: alignment
attempted and failed (`failure_type` is the exception class), the frame
deprojected to nothing (`EmptyTrackingInput`), or preparation raised
(`UnusableTrackingInput`). A frame interrupted by Stop is none of them. One
accepted frame resets the streak. The cumulative failure count the log keeps
is not used, because it rises on a healthy capture.

The capture this exists because of is `/home/ben/scans/scan/20260828-105933`
(2026-08-28): 51 frames aligned, then every frame for two minutes failed,
first on a point-to-plane singularity in translation z (the view had gone
planar) and then with no usable correspondence, while the previews moved, the
counter climbed and 120 frames were written into a scan related to the rest
by nothing. The failure was never that alignment failed; it was that nothing
on screen or on disk said so.

### Containment and the record

The moment the third failure lands nothing more is written into that run and
`tracking-loss.json` is written beside it (the capture root or the piece's own
`segment-*` directory; one per run, never overwritten, whole or not at all).
Only once it is on disk does the capture say it lost tracking; a capture that
cannot write it fails loudly rather than ending quietly. The record carries
the threshold, `last_aligned_frame_index`, the first and triggering indices,
one entry per failure with its type and message, `classified_by` (scanner3d's
own live alignment, nothing from the hardware), and the limitation that no
pose bridges the failed continuation. The three frames stay on disk as
evidence and are never part of the scan; the reader
(`read_capture_sequence`) checks them against the record and refuses anything
loss-record-shaped it cannot read as a loss record. A capture that ends while
lost reconstructs up to its last aligned frame (`CaptureSequence.ended_in_loss`,
since 2026-09-24); a capture in which nothing aligned is still refused.

### A capture in pieces (since 2026-09-30)

A Resume and a tracking loss each start the next `segment-*` directory; the
capture root is piece 1. Straight after the loss record, a `piece.json`
(schema 1) is published saying the piece was started by `resume` or
`tracking_loss`, naming the loss record it follows, and `joined: false`,
`transform: null`. The next frame is the piece's first, written, counted and
tracked by a fresh tracker anchored on it under every ordinary gate. A
`join.json` is written only if the live search joined the piece; a
`piece-end.json` records frames written and tracked and `too_few_to_join`
when fewer than `MIN_PIECE_FRAMES` (6) were tracked. The reader hands a
capture in pieces over as `CaptureSequence.pieces`, never as one chain, and
reads a capture from before 2026-09-30 as pieces whose joins are their
recorded bridges. The card says `PIECE 2 - NOT JOINED YET` and "keep
scanning"; Pause works again once the piece has eight tracked frames
(`MIN_PAUSE_REFERENCE_CLOUDS`). The turntable model is not offered to a
capture with pieces as a whole: one axis cannot describe a reposition. Since
2026-11-13 each piece is offered to it on its own, at Reconstruct (below).

### The live search

While the current piece is not joined and the joined model has at least eight
frames, the capture searches for the piece in the joined model on its own
thread, one search at a time, over a snapshot of the newest twelve of the
piece's tracked frames (window of 24, `gui.HELD_FRAMES`), throttled to half
the wall clock (next start after max(0.5 s, last duration);
`RECOVERY_SEARCH_DUTY`, `RECOVERY_SEARCH_MIN_GAP_S`). It is the relocalization
a Resume always used (`scanner3d.relocalize`, schema 2), with every gate:
convergence, residual (4 x noise), matched 0.55, used 0.40, overlap 0.35 and
0.20 per held frame, refined runner-up margin 1.25x, coarse ambiguity margin
1.15x, every held frame agreeing. Since the piece's tracker places the frames,
no answer is too old and held frames are never restarted or cut; those rules
belonged to the held-frames era below.

**Two searches must agree.** Replaying the first loss of
`/home/ben/scans/scan/20260924-144314` through the same code (the replay
reproduces the live bridge to 0.000 degrees), four windows drawn from the
same ten deliveries were each accepted, residual 0.49-1.01 and runner-up
margins 1.5-3.5x, and placed the same frames 6.8-13.2 degrees and 4.4-29.9 mm
apart. At most one is right. So an acceptance joins only when a later search,
sharing at least `CONFIRM_SHARED_FRAMES` (3) of its frames and holding at
least one frame tracked after its answer came back, is accepted too and puts
every shared frame within the same-placement tolerance: 3 degrees and three
noise floors, 1.95 mm (`relocalize.SAME_POSE_DEGREES`, `SAME_POSE_DISTANCE_MULTIPLE`,
`gui.CONFIRMATION_RULE`). A later search that puts the shared frames elsewhere,
accepted or refused, withdraws it. The "after its answer" condition exists
because a first version that confirmed on nearly the same frames joined
`20260928-150210` 8.7 degrees and 36 mm wrong (two searches over deliveries
172-183 and 177-189 agreed to 0.38 degrees and 1.05 mm with each other).

**Placements from local shape (2026-09-28).** Until then every candidate came
from the two clouds' principal frames and centroids plus 24 octahedral turns,
which is right for a whole object picked up and put down and wrong for a view
of a new side: on `20260928-150210` (109 frames, Pause, the target turned
about 90 degrees, Resume at 0.5 cm/s with good mapping) all eight searches
were refused for coarse ambiguity at 1.00-1.13x against 1.15, and so were four
more after turning back to 45 degrees. `scanner3d.feature_search` now reduces
both clouds to 2.5 mm voxels, fits camera-facing normals, computes FPFH
descriptors over 12.5 mm, matches them mutually, draws 200,000 RANSAC
three-pair samples from a fixed seed, keeps 256 hypotheses, refits and settles
eight distinct ones by a short gated point-to-plane fit beside the four best
principal-frame orientations, and scores every settled placement by its
misfit: each held point's squared distance to the scanned surface capped at
the overlap tolerance (MSAC), and ten times the cap where a majority of the
model's cameras saw straight through the point's position. It only proposes;
the gates decide, and two were added because a wrong join got through
without them: the search's leader must win the refinement, and at most 2% of
held points may land in space the model saw through (`MAX_CONTRADICTED`). The
free-space gate is what separates a part's new side from its old side
upside-down: on a synthetic target turned 90 degrees and seen from a side the
first pass never saw, the half-turned placement had misfit 1.19 against the
truth's 1.48 and two searches in a row confirmed it; it put 2.7-4.7% of the
frames in seen-through space, the truth 0.0%, and every real confirmed
placement at most 0.9%.

**Cost.** A whole relocalization on the default scipy backend took 0.3-1.0 s
(median 0.53 s) before the feature search, 0.8-1.5 s with it (up to 4.2 s on a
loaded host), and since the 2026-09-29 vectorisation 0.3-0.4 s (median 0.35-
0.40 s over 196 recorded searches, bit-identical decisions; `math.fsum` and
`**2` kept wherever a number feeds a gate). About 0.67 s on one core; the rest
needs spare cores. On the pure-python backend a search takes about 5.1 s and
the feature search is not added; live joining is effectively unavailable
there.

**Held frames that disagree are cut (2026-09-28).** When a refused search's
refined placement lands some held frames on the model (over the 0.20
per-frame gate) and not others, the held chain is cut at its most strained
local link (strain = max(residual/2.60, 0.55/matched, 0.40/used); sound links
measured 0.55-0.56, the four wrong ones 0.87-0.99) and re-anchored after it.
On 150210's first Resume the live chain had linked delivery 145 to 135 at
residual 2.57 against 2.60, 16 degrees and 85 mm wrong, and every search
holding both sides was refused until the cut. It cannot make a join, only
remove frames. What it does not catch: an accepted search spanning a wrong
link whose far-side frame still overlaps by 0.20; the only lever there is the
per-frame gate, left for the owner.

### The history of the recovery policy

| Period | Policy | What ended it |
| --- | --- | --- |
| to 2026-09-24 | Recovery once, bounded by `MAX_ATTEMPTS` (8) and `MAX_TENTATIVE_SECONDS` (180); then `TRACKING LOST and NOT recovered` until Stop | 20260924-144314: recovered from its first loss, spent its eight searches in five seconds after the second and sat lost for 64 more deliveries while the owner kept scanning |
| 2026-09-24 | Recovery persists until a placement is accepted, confirmed and published, or Stop; stale answers (5 s, 12 frames) dropped; held segment restarts after two unchained frames; two-search confirmation | 150210: a Resume still had the eight-search budget and could not place a new side |
| 2026-09-28 | Resume searches by the recovery's rules, no budget; feature search; cut rule | Replays joined both Resumes at about 1 s a search and neither at 2.4 s: frames arriving during a search were not held, so slow searches broke the chain |
| 2026-09-29 | Search three times faster | Live test 20260930-160546: the Resume joined after 32 s and 17 searches (the owner pressed Stop 4 s later saying nothing worked); eight acceptances went unconfirmed, seven held-frame restarts began on frames dropped during searches |
| 2026-09-30 | Every delivery held during searches, acceptance waits for any later sharing search | Replayed through the capture itself it did not join sooner at any timing: consecutive placements of a hand-held partial view scatter about 1 degree and 2-4 mm at the camera against the 1.95 mm tolerance, and loosening it lets the 36 mm join in |
| 2026-09-30 | Pieces: never wait; live search best-effort; offline joins | current |

Replaying 20260930-160546's Resume through the capture closure with searches
answered at 0.5-1.6 s and the live durations rotated: the old code joined at
9.1-16.1 s in three of nine timings, the new at 10.6-16.1 s in four; its
accepted searches missed each other by 2.5, 3.5 and 4.1 mm. The recovery at
delivery 91 joined at 4.4 s in both. The iteration cap stayed at 50: at 100
and 200 iterations, of eight convergence-only refusals seven still do not
converge (a slow drift, not a search one iteration short), and other searches
change their refusal reasons, so the cap does not meet the bar of changing
only what fails on convergence.

Nor would searching longer have saved 144314's second loss: replaying every
delivery kept after it, 74 of 75 searches were refused by the coarse
ambiguity margin at 1.00-1.14x. The view never showed anything that sits only
one way on the model.

## Offline joins and joint refinement

### Joining pieces at Reconstruct (`scanner3d.pieces.assemble_capture`)

Both `scanner3d reconstruct` and the window's Reconstruct hand a capture of
more than one piece to it.

1. Each piece is registered on its own by `reconstruct_sweep` (the live
   tracker's policy, unplaceable frames dropped with reasons, revisits, the
   joint refinement) in its own coordinates. A piece with fewer than six
   placed frames is left out.
2. The largest piece is the anchor. Every other piece is searched for in the
   assembly by the same relocalization, over windows of eight of its frames
   every four (`WINDOW_FRAMES`, `WINDOW_STEP`), with offline budgets: 4,500
   segment points, 12,000 reference points, 400,000 RANSAC samples, 200
   refinement iterations (it still has to converge). The accepted window with
   the most overlap says where the piece goes; the whole-piece placement is
   that placement refined over every point of every frame that lands on the
   assembly (fitted to samples, 160546's pieces moved 0.3-1.0 degrees with the
   sample) and held to the search's convergence, residual, matched, used and
   overlap gates. Where the accepted windows name more than one distinct
   placement (apart by more than 3 degrees or 1.95 mm at a frame), the choice
   is no longer one window's: see "A choice among distinct placements" below.
3. Self-confirmation replaces two agreeing searches. The landing frames are
   split into two disjoint halves of alternate frames (an earlier-and-later
   split refused a piece placed within 0.23 degrees of truth because the later
   frames alone were ambiguous), each searched from nothing and refined over
   its own frames; both must be accepted and both must put the piece's own
   surface within 2.0 mm RMS (`HALF_SURFACE_RMS_MM`) of where the whole piece
   puts it. Until 2026-10-01 the halves were held to the camera-side 3 degrees
   and 1.95 mm, which half a degree of rotation about a part 22 cm away
   spends, and it left out pieces whose halves agreed on the part to a
   millimetre.
4. A live join is re-checked the same way: the refinement must leave it within
   3 degrees and 1.95 mm, and the halves must confirm it; otherwise it is set
   aside and the piece is searched for offline. `--ignore-live-joins` sets
   every recorded join aside.
5. Greedy, best first: the confirming piece with the most frames on the
   assembly joins, the rest are tried again against the grown assembly, and a
   piece that cannot be joined safely is left out with its reason (its frames
   dropped as `piece_not_joined`). The largest joined assembly is exported.
6. One joint refinement over every placed frame of every joined piece, with
   revisit pairs across the seams.

Since 2026-11-12 a confirmed piece is joined at a placement fitted once more
on the surfaces both sides saw from the same side (below); whether it joins is
decided before that, by the gates above, which the fit does not touch.

**A part scanned on the turntable in more than one pose** (since 2026-11-13).
Scan the part, Pause, turn it over, Resume, scan it again: two pieces, each a
turn of the turntable. In step 1 each piece is offered to the turntable model
first (`register_turntable` on the piece's own clouds, frames and times, as a
capture in one piece is); a piece that is no turn, whose model is refused, or
on which the attempt fails is registered frame by frame as before, and the
record says which (`registration` under each piece: `turntable` or `frame by
frame`). `--no-turntable` makes no attempt. For a piece the model took:

- It is rigid under its one axis and rate, so it is joined on a thinned copy:
  at most 384 of its frames when it is the anchor, 192 otherwise, by uniform
  stride (`JOIN_ANCHOR_FRAMES`, `JOIN_PIECE_FRAMES`; the strides the first
  such join was shown on). Steps 2 to 5 run on those frames as they are. The
  one motion the join finds then places every frame of the piece
  (`joined_on_frames` in the record says how many the join saw).
- Step 6 is skipped for an assembly that holds such a piece, with the reason
  in the record: refining frames one by one across the join would undo the
  one axis they were given.
- A recorded live join names two frames the thinned copies need not hold; it
  is then not consulted and the piece is searched for, which the record says.

A piece registered frame by frame is joined on all its frames and refined
across the join, exactly as before. Not built: anything live for a second
pose (the live search lacks the facing tests), and a button for it; Pause and
Resume are how a second pose is started.

The CLI prints one line per piece (`the anchor`, `joined live`, `joined
offline`, `LEFT OUT` with the reason, the halves and their spread) and
`reconstruction.json` carries the same under `pieces`.

**Known truth** (`tests/partial_overlap_scene.py`, 27 scenes run 2026-10-01,
ray-cast boxes through this unit's factory pinhole with 0.3 mm noise and a
hand-held wobble, a first pass of 24 frames along one side, the object turned
90 degrees and moved a few millimetres, a second pass): 14 scenes joined, every
frame of every joined piece within 2.13 mm RMS and 0.61 degrees of truth on its
own points (including each piece's own tracking drift), halves agreeing to 0.4
mm RMS or better; 13 refused and left out, among them every view of a side
never seen before, the plain box's new side, one flat face and two scenes
whose one half could not be placed although the whole was placed right (0.12
and 0.15 degrees from truth). No piece joined in the wrong place. Two limits
show: below about 60% overlap the unchanged refinement settles about a degree
off even when started on the truth (it keeps the best 60% of correspondences,
so the never-seen side finds partners and pulls), and a new side that is the
same as an old side cannot be placed (the plain box's best is a quarter turn
off and fits perfectly; the runner-up gate refuses it).

**The real captures, joined offline** (replayed with `scanner3d reconstruct`,
scipy, depth band 60-300; 150210 was never scanned in pieces, so each Resume
was rebuilt as a two-piece capture from its `diagnostics/` deliveries):

| Capture, piece | Outcome | Halves against the whole, on the piece's surface |
| --- | --- | --- |
| 150210 second Resume, 53 frames | joined offline, 49 frames at 0.78 overlap | 0.26 and 0.29 mm RMS |
| 150210 first Resume: the first 109 frames joined to the Resume piece (163 of 171 placed, the anchor) | joined offline, 109 frames at 0.89 overlap | 0.36 and 1.09 mm RMS |
| 160546 piece 2, the recovered frames 91-111 | joined offline, 21 frames at 0.97 overlap | 0.26 and 0.26 mm RMS |
| 160546 piece 3, the Resume, 112-139 | joined offline, 27 frames at 0.84 overlap | 1.49 and 0.81 mm RMS |

160546's Resume piece sits within 2.13 mm RMS (median) and 0.5-1.0 degrees of
where the live capture's journal had it, mapped through frames 0-79 of piece
1; a wrong join would be tens of millimetres off. Its live recovery bridge,
composed through frame 87's offline pose, is 15.2 degrees and 64 mm from the
offline placement, but mapped through the live poses of frames 0-79 it agrees
to 0.74 degrees and 1.17 mm: the live recovery was right, and a recorded join
is only as good as the offline pose of the one frame it was recorded against
(offline registration placed frames 85-87 15-16 degrees from the live poses in
the stretch where tracking was about to lose the object). Readiness then
refused 160546 for coverage (0.45 of the surface seen from two directions
against 0.50) and 150210's first Resume likewise (0.38); 150210's second
Resume passed (162 frames).

### A choice among distinct placements (since 2026-11-12)

Until 2026-11-12 the one accepted window with the most overlap said where a
piece goes. On a part with a look-alike that is a coin toss: the truck bed
scanned upright and again turned over, its ends out of frame, has two
placements 179.6 degrees apart, and the whole scan was put end for end in every
run (1.67 to 1.84 mm residual at 0.45 overlap) while its halves landed the
right way round, so the cross-check refused the join every time.

Now `_search` keeps every accepted window, `_distinct` groups them into
placements that differ (by more than 3 degrees or 1.95 mm at a frame,
`placement_agreement`), and where there is more than one `_choose` refines the
best three (`MAX_CANDIDATES`, for cost only) over the frames and takes the one
that clears the refinement's gates with the most overlap, then the least
residual. A search with one distinct placement returns what it always did and
fits nothing more. The record lists every candidate, weighed or not. On the
bed the end-for-end candidate fits at 1.835 mm and 0.45 overlap and the right
one at 0.811 and 0.55; the whole then lies 0.02 to 0.07 degrees from the
reference in all three joins tried.

Its limits. "Distinct" splits one placement into several (windows place a
piece to half a degree and a few millimetres): five of the bed's seven were
the right way round, so the three weighed need not include every real
alternative. And a half of a single turn of the bed (39 frames) still cannot
be told end for end by any of its windows, so a join of one turn against one
turn is refused; with both turns of each scan it is made.

### The placement from surfaces that face the same way (since 2026-11-12)

The refinement that confirms a piece pairs each point with the nearest point
of the assembly whichever way it faces. Where the piece shows the other face
of a sheet the assembly already holds (a floor seen from above and then,
turned over, from below) those pairs pull the two faces together through the
sheet. On the bed the confirmed placement lay 1.5 to 1.7 mm RMS and half a
degree from the one that fits the surfaces both scans saw from the same side.

So once a piece is confirmed, and only then, `_facing_fit` fits its placement
once more on pairs that face the same way and no others: every point carries a
normal turned toward the camera that saw it, and a point of the piece is
paired with the nearest of its eight nearest assembly points inside the gate
whose normal lies within 60 degrees of its own (`FACING_COSINE`, the
turntable's `SAME_FACING`). Point-to-plane, Huber weights, gates 2.0, 1.5 then
1.0 mm, to a step under 0.001 mm or 30 rounds. It is used only where it ended
on its own, on at least 2,000 pairs, and moved the piece's surface no further
than the 2.0 mm its halves were held to; otherwise the confirmed placement
stands and the record (`facing_fit` beside the placement) says why. Which
pieces join is decided before it runs, by gates it does not touch.

The normals matter as much as the pairs. A normal taken from a point's
nearest neighbours among all the frames of a scan spans both faces of a wall
a millimetre thick: on the upright bed one normal in seven was more than 30
degrees out, on exactly the surfaces the two scans share, and the fit built
that way left the floor between the scans tilted (0.10 to 1.65 mm thick). So
a normal is taken first from the point's twelve nearest in its own frame (one
frame sees one face), turned toward that frame's camera, and then again from
those of its 24 nearest among every frame whose first normal lies within 60
degrees of its own, where there are eight. A neighbourhood has to be of one
face, as a pair has.

| Measured 2026-11-12 | Result |
| --- | --- |
| The bed, upright and turned over, all frames of both (`tools/join_scans.py`) | joined; the surfaces both scans saw from the same side 0.060 mm apart (median), 0.243 at the 95th percentile; two turns of one scan read 0.040 / 0.144 |
| The sheet between the two scans | 1.03 mm (0.61 to 1.58, 5th to 95th percentile) |
| Known truth, 18 two-piece scenes, the pieces given their true poses | the confirmed placement 0.030 to 0.133 mm RMS from the truth, the fit 0.012 to 0.035, nearer in all 18, in 7 to 15 rounds |
| The same scenes, the pieces registered by the tracker | 0.20 to 1.83 before, 0.22 to 1.78 after: the piece's own drift is the error and the fit does not touch it |
| 160546, the real capture scanned in pieces | the same pieces joined; the fit was still moving at 30 rounds on both and was not used |

Its limits. On 160546 the fit, let run, ends after 58 and 75 rounds 0.8 and
1.4 mm from the confirmed placement; that capture has no truth, its anchor's
registration is known to be smeared in places, and nothing says which
placement is right, so the cap stays and the fit is left unused there. The
overlap measure still counts a sheet's other face as overlap (generous toward
joining; it moves no placement). Evidence:
`/home/ben/scans/diagnostics/20261112-truck-bed-flip/facing/`; lines and runs
in docs/roadmap.md (C1 to C3, P1 to P3).

### The last fit has no way round (since 2026-11-13)

The same-facing fit above is point-to-plane one way: the piece's points
against the assembly's normals. Any fit made one way leans by which side is
held still. On the bed, swapping the two scans' roles moved the answer 0.08 to
0.18 mm RMS at the piece's surface, and the registration clouds it reads
(2,200 points a frame, many beside edges) moved it another 0.10 mm from what
the depth images' own points give; other frames of the same scans moved it
0.02 to 0.05. That, not a fit stopping short, was why the product's join of a
two-pose capture and the tool's join of the same two scans lay 0.20 mm apart.

So where the same-facing fit was used, and only there, `_both_ways_fit` fits
once more with no direction. Each round pairs the piece's points with the
assembly (the residual along the assembly's normals) and the assembly's points
with the piece (along the piece's normals), same-facing pairs only, the first
of 16 neighbours within 1.5 mm; each set keeps its nearest 0.9 and carries the
same total weight; one motion is solved from both, about the piece's middle,
to a step under 0.001 mm or 30 rounds. Its points are read from the depth
images where the caller hands them over (`DepthImages`: about 3,000 a frame,
spread evenly over the image, normals from the image itself), which the
command line, the window, `tools/headless_export.py` and `tools/join_scans.py`
all do; without them it reads the registration clouds. A fit that did not
settle, that would leave the piece further than 2.0 mm RMS from where it was
confirmed, or that raised leaves the same-facing fit's placement, and the
record (`both_ways` under `facing_fit`) says why.

| Measured 2026-11-13, the bed in two poses | Result |
| --- | --- |
| The product's join (`bed-both`, one paused capture) against the tool's (`bed-01` and `bed-02-flipped`, other frames) | 0.010 mm RMS at the piece's surface (0.20 before) |
| Either against a dense fit made separately, from another start with another sample | 0.028 and 0.031 mm RMS |
| The fit's roles swapped | 0.0002 mm RMS |

What it does not show: that the place is right. The bed has no CAD, and two
joins agreeing shows one place, not the true one.

### Two scans of one object (`tools/join_scans.py`)

A part scanned once on the turntable, then turned over and scanned again: each
scan is registered on its own (the turntable model's poses, as
`tools/headless_export.py --poses-out` writes them) and the tool finds the one
rigid motion that puts the second on the first with the piece join above,
every gate as it is; the two scans go in as two pieces whose registration is
the poses given. It exits 0 joined, 1 not joined (the record says why), 2
unusable input. The flipped scan needs the turntable's same-facing pairs
(docs/registration.md) before it is worth joining: without them its own centre
was 0.66 mm out.

### Joint refinement (`scanner3d.joint_refinement`, the last stage of `reconstruct_sweep`)

Six degrees of freedom per frame, frame 0 held; point-to-plane over neighbour
lags 1-3 and revisit pairs found by voxel overlap (6 mm voxels, at least 15
frames apart, overlap 0.35, up to six per frame); correspondence gates
descending 12 to 0.8 mm; Huber weighting; four passes with revisit pairs
re-selected from the previous pass's poses (two passes were unstable once
every fifth revisit pair is held out); adopted only if the held-out pairs
(`HOLD_OUT_EVERY` 5, at least 4) agree better than before AND the solve
settled (under 1 mm of movement over the last three iterations). Captures
over 1,000 frames are solved on a keyframe stride. `--no-joint-refinement` on
`reconstruct` and `target_gate` is the control.

Measured 2026-09-24 against turntable truth (the refined turntable model's
poses) on `/home/ben/scans/scan/20260907-001402` (five minutes, 8 ms, about
10 fps, every frame accepted, image-matched revisits 8 mm apart): tracker
poses 12.9 / 30.1 / 41.5 mm (median / p90 / max) to 0.22 / 0.33 / 1.26 mm
after the ported four-pass stage (the two-pass prototype gave 0.31 / 0.45 /
4.2, and a single pass 0.67 / 4.2 / 10.3 with block offsets of 2-4 mm). On
the real hand-held `20260906-163439` and `-162418` (240 frames, started from
tracker replay poses) held-out revisit pairs went from 0.244 to 0.103 mm and
0.226 to 0.106 mm median. On `20260828-105933` the stage declines (only six
revisit pairs). The limit, stated plainly: held-out agreement cannot see a
block of frames offset together.

### Dropping unplaceable frames offline

`reconstruct_sweep` used to raise `SweepFrameUnplaceable` and refuse the whole
hand-carried `20260828-105933` over frame 34, whose candidates were 5.9 mm
apart. Since 2026-09-24 it places 129 of 176 and drops 47, each recorded with
the tracker's refusal; fusion, export and scoring use only placed frames; the
sweep is refused only when fewer than three place.

## Measured limits

| Quantity | Value | Evidence |
| --- | --- | --- |
| Depth delivery at 20 ms (the app's exposure to date) | 4.49-4.51 fps; vendor says up to 10 | every capture since 2026-09-06; 20260907-thorough P0 |
| Delivery at 14, 10, 7 ms | 6.6, 9.1, 12.95 fps | 20260907-thorough P1, P5 (acquisition only) |
| Motion a hand puts between frames | 2-12 mm at every frame; 6-36 mm and up to 11 degrees at one in three | 20260904-120924, -164506 (wide-reach ICP) |
| Placement scatter of a hand-held partial view, consecutive searches | about 1 degree, 2-4 mm at the camera | 20260930-160546 replays; synthetic suite |
| Live join tolerance | 3 degrees, 1.95 mm at the camera between two searches | `relocalize.SAME_POSE_*` |
| Offline join tolerance | halves within 2.0 mm RMS on the piece's surface | `pieces.HALF_SURFACE_RMS_MM` |
| Offline join accuracy, synthetic | within 2.13 mm RMS and 0.61 degrees of truth, 14 of 27 scenes joined, none wrong | tests/partial_overlap_scene.py, 2026-10-01 |
| Partial-overlap refinement bias below 60% overlap | about 1 degree | synthetic tall object at 0.50 |
| Drift of accepted poses, unrefined | 8 mm between image-matched revisits; weakest 25.6% within 1.5 mm at stride 1, 11.9% over 2,703 frames | 20260907-001402 (20260907-thorough P3) |
| Drift after joint refinement | 0.22 / 0.33 / 1.26 mm vs truth | 20260907-001402, 2026-09-24 |
| Live tracking cost | 120-175 ms a frame CPU, about 90 ms with GPU normals | 20260906-171316 replays |
| Relocalization search cost | 0.3-0.4 s scipy (0.67 s one core); 5.1 s pure python | 150210 and 144314 replays, 2026-09-29 |
| Prediction error of the motion prior on hand-held frames | shipped 1.89 / 4.42 mm; none 1.26 / 2.85 mm | 20260908-045034, 20260907-181004, 2026-09-24 |
| Turntable revisit coherence with the production tracker | weakest matched pair 64.6% (14 ms, 1,171 frames), 73.6% and 76.1% (two six-minute 14 ms captures), 82.6-98.8% (20 ms controls) | 20260907-motion-centered, 20260907-tracking-reliability |

## The captures this was measured on

| Capture | Kind | Why it matters |
| --- | --- | --- |
| /home/ben/scans/scan/20260828-105933 | hand-held, mapper chassis, 176 frames | the silent loss; tracker and loss detection exist because of it; now 129/176 placed with 47 dropped |
| 20260831-175352, 20260831-202514 | fixed scanner, spun target | false losses from the tie decision and the PCA warning; both replay whole |
| 20260904-120924, 20260904-164506 | hand-held, one in three | the travel gate fix; the spacing limit |
| 20260906-163439, -164722, -165225, -171316 | turntable, throughput work | 4.5 fps reached in the window; live mesh removed |
| 20260907-001402 | turntable, five minutes at 8 ms | the drift measurement and the joint refinement's truth |
| 20260907-181004, 20260908-045034 | hand-held and mixed | reference-health experiment; prior measurement |
| 20260924-144314 | hand-held, two losses | persistent recovery; the four-placement ambiguity that forced confirmation |
| 20260928-150210 | hand-held, Pause, 90-degree turn, Resume | feature search; cut rule; the intra-piece fault and the adjacent check |
| 20260930-160546 | hand-held, loss, Pause, Resume | the pivot to pieces; offline joins verified against the journal |
| /home/ben/scans/diagnostics/20260907-thorough, -motion-low, -motion-reframed, -motion-centered, -tracking-reliability | turntable validation campaign | exposure knee, P3 drift, rejected retention and fitting profiles |
| 20260908-reference-health, -stopped-timing-abba, -stopped-timing-centered, -moving-low-abba | hand-held dropout and 14 ms comparisons | rejected reference-health policy; 14 ms retained as finalist, not default |
| 20260924-axis-and-width/handheld | 51-capture replay batch | the prior is not the lever; global_refine.py prototype |

## What was tried and rejected

| Date | Tried | Result | Evidence |
| --- | --- | --- | --- |
| 2026-09 | Accepting a distinctly tighter member of tied consensus groups at once; treating a near-equal PCA extent as proof of ambiguity | both turned instability into false losses; recovery now arbitrates the tie first, the PCA extent is a warning | 20260831-202514, -175352 |
| 2026-09-06 | Live occupancy meshing during capture | point-model builds 700 ms, 2.86 fps; removed outright | 20260906-165225, -171316 |
| 2026-09-06 | GPU nearest-neighbour offload | slightly slower (3.16 vs 3.05 s); batched normal eigensolves kept instead | gpu_tracking_probe reports (tool removed 2026-10-15, in tag backup/20261015-pre-baseline) |
| 2026-09-06 | V4L2 frame-interval requests at 15, 10, 5 fps | delivery unchanged at 4.475 fps | camera_cadence_probe (tool removed 2026-10-15, in the backup tag) |
| 2026-09-07 | Retaining 64 keyframes / 96 clouds (`retention64`) | 58.3% to 90.2% on the development recording, but 6.4% to 1.0% on the 2,703-frame recording and 76.1% to 30.8% on a fresh six-minute one | 20260907-tracking-reliability |
| 2026-09-07 | `stable64` eviction, keyframe-first preference, no model candidate, untrimmed ICP (keep 1.0), point-to-point fitting | every one fails the 75%-within-1.5 mm dense revisit gate on at least one recording; the model candidate removed gives 0% | 20260907-tracking-reliability |
| 2026-09-07 | 14 ms / gain 24 as a faster default | clean-reference gates met narrowly on three stationary views (edge retention 95.2-96.9%, MAD at 1.5x) but edge returns fall 18 points on a moving fringe and the revisit test at 14 ms scored 64.6%; kept as a provisional finalist, 20 ms retained | 20260907-thorough, 20260908-stopped-timing-centered, 20260908-moving-low-abba |
| 2026-09-08 | Keeping low-return-yield frames out of keyframes and model references (`return-health`) | removed the terminal streak on 20260908-045034 but stopped 20260907-181004 at 218 of 303; rejected, do not tune | 20260908-reference-health |
| 2026-09-24 | Re-tuning the constant-velocity prior (parity, damped average) | lower prediction error, no change in outcome across 51 captures; single recordings chaotic | 20260924-axis-and-width/handheld |
| 2026-09-24 | A bounded recovery (8 searches, 180 s) | gave up while the owner kept scanning | 20260924-144314 |
| 2026-09-28 | Principal-frame candidates only | cannot place a view of a new side; feature search added, no gate lowered, two added | 20260928-150210 |
| 2026-09-30 | Starting the confirming search the moment an answer came back, over nearly the same frames | joined 150210 8.7 degrees and 36 mm wrong; the confirming search must hold a later frame | 20260928-150210 replays |
| 2026-09-30 | Holding every delivery during searches | correct but no faster: the 1.95 mm tolerance, not the held frames, is what a Resume waits on | 20260930-160546 replays |
| 2026-09-30 | Refinement iteration cap 100 or 200 | changes refusal reasons elsewhere, rescues none of the convergence-only refusals; stays 50 | 196 + 114 + 104 searches |
| 2026-10-01 | Confirming an offline join by earlier and later halves at the camera tolerance | refused right placements (1.09 and 1.49 mm RMS halves left out) and one placed within 0.23 degrees; alternate halves at 2.0 mm RMS on the surface instead | partial_overlap_scene.py; 150210, 160546 |
| 2026-09-01 | A learned model for adaptive capture parameters | argued down: the proposal step is arithmetic over a depth histogram, and the project had no baseline to compare a model against; the exposure setter has since been bound (`scanner3d.depth_exposure`), the controller has not been built | adaptive-capture.md (archived) |

## Open problems

1. **Intra-piece chain faults.** The wrong-basin adjacent step (150210's
   Resume, deliveries 172 and 288) is caught by the adjacent check above. Two
   faults remain in that piece. Deliveries 242-279 track a small patch (40-200
   cells of 2.5 mm voxels) where model placements rotate 3-9 degrees a step
   while the search says about 1 and the surface moves only 1-2 mm, so no gate
   sees it; many of those frames are near-singular, and `SINGULAR_PIVOT_RATIO`
   (1e-9) refuses only exact singularity. A minimum surface-extent or
   conditioning gate is the candidate fix, untested and risky for small
   objects. The tail, 286-299, is still 5-7 degrees out against the rest.
2. **Block offsets invisible to held-out agreement.** The joint refinement is
   adopted on held-out revisit pairs, and a block of frames offset together
   satisfies them; the single-pass result on 001402 carried 2-4 mm blocks.
3. **Every capture so far is 20 ms / 4.5 fps data.** Every app capture to
   2026-10-15 ran at the power-on exposure that saturates white PLA
   (fringe-periodic bias of about 0.5 mm, plane RMS 0.149-0.217 mm at 20 ms
   against 0.016-0.045 mm at 10-15 ms, 20260907-thorough) and caps delivery at
   4.5 fps. A 10 ms exposure alone does not raise that (4.6 fps on 2026-11-09;
   the frame time sets the rate). Since 2026-10-15 it is the default for the window
   and for `scanner3d sweep` (`depth_exposure_ms = 20` under `[captures]` keeps
   the old behaviour); the sweep path was live-verified on 2026-09-24, the
   window's is fake-tested only, and the first live 10 ms app capture is a Phase
   2 step of docs/roadmap.md. Every number on this page is from 20 ms data.
4. **The operating envelope.** The 2026-10-15 audit found every capture on disk
   at 200-273 mm median depth against the MINI's published 100-200 mm; only
   20260924-144314 (180 mm) was inside. The gates, the registration campaigns
   and the metric correction were all tuned on data taken outside the sensor's
   envelope, and the app has no distance readout. See docs/capture-guide.md.
5. **Partial-overlap refinement bias.** Below about 60% overlap the refinement
   settles about a degree off; a refinement trimmed to the shared surface would
   change what matched, used and residual measure, so it is the owner's
   decision.
6. **An accepted search across a wrong link.** The cut rule acts on refusals;
   an acceptance holding a wrong link's far-side frame at 0.21 overlap was seen
   once in replay and withdrawn by a later restart, but nothing acts on it.
7. **No independently timed hand-held speed envelope.** Stage P4 of the
   2026-09-07 plan (2, 5, 10, 20, 40 mm/s along a measured path) was never
   executed; every hand-held number here is from unmeasured motion.
8. **Metal parts.** On 2026-10-01 a red anodised aluminium ESC in a black case
   returned about 2% depth under the MINI's blue light; the owner's parts are
   mostly metal and will need chalk (docs/capture-guide.md).
9. **Coverage counts scenery.** The readiness coverage gate (0.50 of the
   surface seen from two directions) divides by every occupied cell in the
   world frame, so a turntable with the room in view under-reports and a
   hand-held scan against a wall over-reports; the TSDF already distinguishes
   carved from unobserved space and the coverage module does not use it. The
   split verdict, carved-volume coverage and a declared subject volume
   (archived coverage-and-subject.md) are not built.
10. **Bit reproducibility across backends.** Keyframe selection is a threshold
    on a continuous measurement, so python and scipy backends can retain
    different keyframes from the first lap-closing revisit; the suite asserts
    per-frame decisions rather than totals.
11. **The cadence span is not on disk.** How the spacing moved during a capture
    reaches the log and the operator, not the capture folder.
12. **Pure-python live joins.** A 5.1 s search cannot join a hand-held piece
    live; the scipy backend is required for that.

## What this deliberately does not do

No pose fallback, no point-to-point fallback for singular geometry, no relaxed
gate, no fabricated transform, no change to TSDF fusion. The live search
reuses the pause path's gates and lowers none; the offline join uses the same
gates and replaces the confirmation with halves; the feature search lowered no
gate and added two. Nothing recovers the excluded frames: their poses were
never established and are not estimated afterwards. A refusal is preferable to
a guessed pose, because the alternative failure is silent: a model that looks
like a scan, joined at the wrong angle, with a small residual beside it.

## Reading a real capture

`tests/tracking_replay.py` replays a capture's raw frames through the exact
live preparation (`preparation.prepare_frame` at `gui.PREVIEW_POINTS`, 900
points) and prints per frame which candidates formed, which agreed, which
reference placed it and the exact refusal; it stops where the appliance stops.

```bash
.venv/bin/python -m tests.tracking_replay --capture /home/ben/scans/scan/20260828-105933
.venv/bin/python -m tests.tracking_replay --frames 40 --json
```

When a hand-held capture loses tracking, first check the project record's
`decimate` and `hold_cadence` and the per-kept-frame motion (a wide-reach ICP
between consecutive kept frames) before touching a gate; replay with the
tracker to separate the gate from the geometry. For a Resume or a loss, the
application log (`~/.local/state/scanner3d/scanner3d.log`) is the ground
truth: on 2026-09-30 the owner reported that nothing worked while the log
showed the Resume joined 4 s before Stop. The capture's `diagnostics/`
deliveries and journal poses allow every live search to be replayed offline,
and `scanner3d reconstruct` with `--ignore-live-joins` and
`--no-joint-refinement` isolates what each stage contributes. The app runs the
repository's code through an editable install but must be restarted to pick
up a change.
