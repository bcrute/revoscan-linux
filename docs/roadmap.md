# Roadmap: from easy shapes to a scanned RC crawler chassis

Written 2026-11-09 after a review of the repository, the agent notes and fresh
captures from the owner's adjusted setup. It replaces the plan of 2026-10-15,
whose Phases 0 and 1 are finished; that page, with its full status log, is
`git show 38b4ba5:docs/roadmap.md`. [GOAL.md](../GOAL.md) is the standing
instruction that executes this page. Update this page in place.

Much of what follows is research, not construction. Stages say what has to be
true before moving on, and the [research register](#research-register) says
what is not yet known. A stage can end by proving an approach does not work.

## The end state

A scan of the owner's 1/10-scale RC crawler chassis, captured hand-held in
pieces on Linux, that can be used in CAD to design parts that fit. The chassis
has never been attempted. The owner's order of work, 2026-11-09: the basic
"easy" shapes work consistently first.

"Reliable" means all five of these, by the owner's criteria in
[status.md](status.md) plus a fifth this plan adds:

1. **Dimensions.** Every preselected dimension within 0.2 mm + 0.3%.
2. **Repeatable.** Three independent acquisitions of one object under one fixed
   recipe, then a different component.
3. **Observed geometry.** The exterior and mounting references needed in CAD are
   measured, not inferred.
4. **Usable workflow.** Capture, stop, save, reopen, export and import into CAD
   with no unexplained reconnects and no parameter tuning.
5. **Never silently wrong.** A scan that is bad says so. The worst failures in
   this project's history were scans that passed every check and were wrong
   (65 degrees out with healthy numbers, a mirrored CAD fitting as well as the
   real one). An attempt that fails loudly costs a retry; one that fails quietly
   costs a part that does not fit.

## The size of the problem

| Dimension | Tolerance | As a fraction |
| ---: | ---: | ---: |
| 10 mm | 0.23 mm | 2.3% |
| 50 mm | 0.35 mm | 0.70% |
| 100 mm | 0.50 mm | 0.50% |
| 200 mm | 0.80 mm | 0.40% |
| 300 mm | 1.10 mm | 0.37% |
| 610 mm | 2.03 mm | 0.33% |

The full image covers 85 x 53 mm at 120 mm, 107 x 67 mm at 150 mm and
125 x 78 mm at 175 mm (fx = 898.7 pixels). The chassis is an SCX10-based 8x8,
steel and aluminium, about 610 mm long and 150 mm wide without wheels (owner, 2026-11-09). That is
five or six full views long and about two wide on each face, before overlap, and
at 2 to 3 cm/s a single pass along it takes 20 to 30 seconds, so a whole chassis
is minutes of scanning and thousands of frames. The owner reports that it has a lot of detail (2026-11-09), so
long featureless stretches, the classic weakness of geometry-only registration,
are not a concern for this part. Two things differ from anything tested so far:

- **Everything measured to date fits in a view or two.** Detail makes each step
  easier to place, but nothing yet shows that error stays near 0.33% across
  several views, and the owner's tolerance over the full length is about 2 mm.
  Hand-held accepted poses disagreed by about 8 mm on revisits in September.
- **Scale.** Reconstructing 628 frames took about 7 minutes today. A whole chassis
  is several times that many frames, spread across many pieces.
- **Detail has its own costs.** Occlusion and shadowing between the projector and
  the cameras, thin walls, deep pockets and small holes. A pocket floor on the
  printed target was 0 to 16% observed from 20 degrees of elevation, and fusion
  has been seen to inflate, never shrink, what it fuses. Mounting holes are what
  the owner needs in CAD, so what is measured and what is inferred has to be known.

So the plan puts a **detailed part bigger than one view** between the easy shapes
and the chassis, to meet those on a white or matte part with known dimensions
before they are mixed up with bare metal.

## Where things stand (measured 2026-11-09)

Two live captures of the owner's adjusted setup, 10 ms exposure, `baseline` code at 2d922db,
under `/home/ben/scans/diagnostics/20261109-setup-check/`:

| Measure | Result | Reading |
| --- | --- | --- |
| Distance | median 174 mm; 94.7% of returns at 150 to 200 mm | inside the published range, past the 120 to 150 mm recipe; the earlier audit found 200 to 273 mm |
| Valid pixels | 34% | about the same as the best earlier captures |
| Local noise (second difference) | 0.023 mm | against 0.05 and 0.07 mm on two September captures; different scenes, so indicative only |
| Exposure control | written, read back and restored in-stream, no drops | first live 10 ms capture on this tree (through the CLI, not yet the application) |
| Delivery | 4.61 fps | no faster than 20 ms: see Stage 1, frame rate |
| Turntable registration | **INCOHERENT** (12% agreement against 75% required); turntable model not converged | capture was only 1.3 laps (a lap is about 105 s and 485 frames), and the model's rate was off (784 frames per turn against the image period's 485). Not a verdict yet |

Two defects this exposed, both fixed the same day:

- **The report said `ready: true` beside `INCOHERENT`.** Readiness does not consult
  coherence, and the application's export passed it only to the progress log, so an
  incoherent scan could export as if good, breaking criterion 5. Fixed in d3af14d:
  the command line and the window refuse to publish when coherence is False. Seen
  refusing live on R3c.
- **The turntable model's rate.** The cause was paired delivery times rather than
  the seed alone: frames arrive 0.058 and 0.376 s apart, alternately, and are taken
  much closer to even. Fixed in 07814c1 (`frame_angles` unpairs them; the seed's
  rate comes from the image period). On a clean 2.45-lap capture the model reads
  478.35 frames per turn against the period's 478, coherent at 100% (R3d in the
  status log). The committed code before the fix read 1573.60 on the same capture.

## Stages

| Stage | Question it answers | Who | Exit in brief |
| --- | --- | --- | --- |
| 0. Right code | Is the app running the in-range fixes? | done 2026-11-09 | working branch fast-forwarded to `baseline` |
| 1. The instrument at this range | What does the sensor actually do here? | agent | incoherent scans refused; noise and returns against distance; correction kept, refitted or dropped |
| 2. Easy shapes, turntable | Is the result consistent, not just good once? | agent, owner swaps objects | five of five acquisitions in tolerance, ball and target |
| 3. Easy shapes, hand-held | Does it survive a human? | owner's hands, agent's analysis | eight of ten pass, no silent failures |
| 4. A detailed part bigger than one view | Do joins hold across views, and are the details actually seen? | agent, one print or existing part | longest span and features in tolerance, three times |
| 5. Real surfaces | Can it see metal, and at what cost in accuracy? | agent, one sitting | return fraction and coating bias known |
| 6. The chassis | Does it all hold on the real thing? | together | the five criteria met |

Stages 1 to 4 are in order; each one's data is the input to the next. Stage 5
needs only Stage 1, so it can run alongside 3 and 4.

### Stage 0: right code

Done 2026-11-09. The `baseline` branch held the fixes from October (distance
readout, 100 to 200 mm envelope, 10 ms default, pieces and readiness fixes), and
the application launched from the main checkout had none of them until
`handheld-and-depth-band` was fast-forwarded to it.

The scanner stays on the owner's powered hub. It always links at USB 2 speed, so
a root port offers no bandwidth gain and the hub supplies the power. The 641
frames delivered through the hub on 2026-11-09 had no sequence drops. The one
report of hub trouble (28 dropped frames in a lap) is a single earlier capture.
Every capture records `dropped_by_sequence`; a non-zero count is investigated
when it happens.

### Stage 1: the instrument at this range

Nothing is tuned here; it is measured.

- **Noise and returns against distance.** One tilted surface spans a range of
  depths in a single capture, so the curve comes from the existing setup. A
  sitting extends it toward 120 mm.
- **Choose the working distance on evidence.** The recipe says 120 to 150 mm.
  The setup sat at about 174 mm and was moved to about 163 mm on 2026-11-09
  (median depth of the turntable captures), inside the published 100 to 200 mm
  but past the recipe. Closer is less noisy but shows less of the part
  per frame, and a 610 mm chassis rewards a large view, so the choice is a
  trade-off to measure rather than a move to 120 mm by default. Decided
  2026-11-09 on R1: the setup as it stands, a pooled median depth of about 172 mm
  on the target (noise flat from 140 to 200 mm). Below 140 mm
  moves to Stage 5 as a small-feature question; it is no longer a recipe item.
- **Metric correction.** The baked-in correction (fy x 0.996, depth x 1.0015)
  was fitted at 186 to 216 mm with saturated data. Measure the cue ball at the
  chosen range and keep, refit or drop it, on this data only. R2's lines are in
  the status log (2026-11-09); its acquisition opens Sitting 2 and is held out of
  the five Stage 2 runs.
- **Phantoms.** Do the fringe-order aliases persist inside the range with the
  current background? (Question R4 below.)
- **Frame rate.** Delivery follows the frame-time register, not the exposure
  (hardware.md section 5). `sweep --exposure-ms 10` holds the frame time at 20 ms,
  and it delivered 4.61 fps on 2026-11-09, so the statements that 10 ms doubles
  the rate were wrong for the shipped path (corrected the same day in status.md,
  tracking.md, capture-guide.md and the README). Add a frame-time setting (a 10 ms frame time gave 9 fps in the September probes),
  verify it live, restore in the right order, and measure whether it changes the
  noise. Both the sweep and the application need it. Sweep done 2026-11-09
  (`--frame-time-ms`, live 9.04 fps, R6 step 1); the window reads
  `[captures] depth_frame_time_ms`, fake-tested, not yet live.
- **Tooling.** A campaign runner so the owner only lifts and replaces the object:
  it detects a settled, rotating scene, captures, reconstructs, scores and files
  the result. Record `capture.depth_band` in every capture and read it back
  (the open item from Phase 1.5; done 2026-11-09 for the sweep and the command
  line, the window already recorded it); the default far clip can now follow the
  recipe. Done 2026-11-09: `tools/turntable_sitting.py` is the owner's whole part
  (prompt, lift, Enter, one recipe sweep per acquisition, refusing while the
  window holds the scanner); `tools/turntable_campaign.py` reconstructs and
  `score`s each one through `tools/stage2_score.py` (the September ball and
  width scorers, kept in the repository and capped in memory), with and
  without the correction.

Exit: a one-page instrument report in [metric-accuracy.md](metric-accuracy.md);
one written recipe of distance, exposure, band and speed, frozen for Stage 2.
State 2026-11-09: the report and the recipe are written
([capture-guide.md](capture-guide.md#the-frozen-turntable-recipe-stage-1-of-docsroadmapmd-2026-11-09));
the correction line waits on R2, the first acquisition of Sitting 2.

### Stage 2: easy shapes on the turntable, consistently

Cue ball and printed target, **five independent acquisitions each** (lifted and
replaced between runs), one frozen recipe, no parameter changes.

Exit, on all ten acquisitions:

- every dimension in tolerance: ball diameter 57.265 mm within 0.372 mm; target
  X and Y within 0.475 and 0.445 mm;
- the spread across the five is no more than half the tolerance;
- registration coherent by the image-period ground truth;
- the tree's own readiness verdict agrees with the score. A deliberately bad
  capture (too fast, wrong band, subject moved) is refused or flagged.

The earlier "pass" is one stream of three turns reprocessed, on saturated data,
so this is the first real test of repeatability. If it fails, the failure is the
next piece of research. Stage 3 does not start on an inconsistent turntable.

### Stage 3: easy shapes hand-held, consistently

Every hand-held capture so far ran at 4.5 frames a second. With the frame-time
change from Stage 1, the tracker gets about 9 for the first time, a condition it
has never been tested in on a live hand. The agent prepares everything so the
owner's part is one sitting of captures.

- The Stage 2 meshes become **ground truth**: each hand-held frame is placed
  against the known shape, so drift is measured in millimetres rather than
  inferred from survival.
- Judge changes across the whole recording bank and never on one capture.
  Outcomes on single recordings are chaotic, per the 51-capture replay.
- In order: drift of accepted poses; the intra-piece faults of tracking.md open
  problem 1 (minimum-extent or conditioning gate); loss and recovery; the join
  through a 90 degree turn; review item 7 (strain cut, half-turn gates). Each
  change is proved on replay before the owner captures again.

Exit: **eight of ten** hand-held scans, across the ball and target, pass the
Stage 2 dimensional limits; the other two are flagged by the software; and at
least one includes a Pause, 90 degree turn and join.

### Stage 4: a detailed part bigger than one view

A white or matte part with ribs, pockets, holes and bosses, about 300 mm long
(half the chassis), whose dimensions can be checked without the scanner. An
existing printed RC part is the cheapest choice; otherwise the agent designs one
in the style of `reference/targets/reconstruction_v1`, in two pieces bolted
together if the printer needs it. Calipers will not span the longest dimension
of this part or the chassis; a steel rule is enough at these tolerances, or a
pair of measured reference spheres.

Scanned hand-held in pieces, including a turn of the part, under the frozen
recipe. This stage measures:

- the error across the longest span, against the tolerance (1.1 mm at 300 mm);
- which holes, pockets and undersides are observed, from which viewing angles,
  and how small a hole comes back measured rather than guessed;
- what the fusion does to edges, thin walls and small features;
- a viewing path that covers a detailed part, written down as the recipe for
  Stage 6. It starts from R9: a low ring (about 30 degrees) and a high ring
  (about 60 degrees, which is what reaches pocket floors), with faces that look
  into narrow gaps either seen with the part turned on its side or reported as
  inferred. R8 (synthetic) adds that a piece need not end over its start for
  the span, and that the joint refinement must have run and been accepted.

Exit: the longest span and the preselected features in tolerance on three
independent acquisitions.

If the details are good and only the span fails, the next thing to try is a rigid
printed fixture beside the part, with spheres at measured spacing, which gives
references that do not depend on the chain. If that fails as well, stop and bring
the owner the pivot, with data: accurate sections placed in CAD on caliper-measured
datums, or a newer sensor (the owner's money and call).

### Stage 5: real surfaces

Red anodised aluminium returned about 2% of pixels under the blue projector.
Chalk or scanning spray is the proposed fix and has never been tested.

- On a spare metal part, not the chassis: return fraction bare and coated.
- Coating bias: measure an object with a known dimension before and after.
- 10 ms against 20 ms on the coated part.
- Thin features and holes: how small a mounting hole is measured rather than
  inferred at the chosen range and fusion settings.

Exit: a preparation recipe with a measured bias, recorded in the capture guide.

### Stage 6: the chassis

Only after Stages 2 to 5 pass.

Chalk spray on the chassis is approved (owner, 2026-11-09).

1. One section of the chassis that fits in a few views, hand-held.
   First useful CAD result, and the first check of the mounting references.
2. Half the chassis, then the whole of it, with the Stage 4 viewing recipe.
   Preselected dimensions scored against calipers, and the full length and width
   against a steel rule.
3. Three independent acquisitions in a row under one recipe, then a second
   component.
4. The owner imports the mesh into CAD, checks the dimensions and designs against
   it. Update the capture guide and status page. Tag `working-v1`.

## Research register

Each question gets its pass and fail lines written down before the data is
looked at, the cheapest test first (simulation, then replay of the bank, then a
live capture of what is on the turntable, then an owner sitting), and a result
recorded here even when it is negative.

| # | Question | Cheapest test | Decides | State |
| --- | --- | --- | --- | --- |
| R1 | Noise and return fraction against distance at 10 ms | tilted surface in one capture; sitting for 120 mm | working distance | answered for the recipe: noise flat 140-200 mm (p25 0.025 mm), rising past 200; about 160 mm chosen (2026-11-09). Return fraction and <140 mm moved to Stage 5 |
| R2 | Is the metric correction valid in range? | cue ball at the chosen range | keep, refit or drop | answered 2026-11-10 (Sitting 2): kept and frozen; the ball reads +0.078% corrected against -0.452% factory at about 165 mm |
| R3 | Does the turntable model hold at range and 10 ms? | capture of at least 2.2 laps (230 s at the current speed) | Stage 2 | answered 2026-11-10: yes; ten acquisitions of 2.4 turns coherent at 99.6 to 99.9% and in tolerance (a 1.3-lap capture came back incoherent on 2026-11-09, which is why the recipe asks for 2.2 turns or more) |
| R4 | Do alias phantoms persist in range? | scene statistics; empty background | band and background rule | none in the current setup at 163 mm (2026-11-09); re-check per scene |
| R5 | How much accuracy does fusion cost? ("fusion inflates, never shrinks") | synthetic, then ball | fusion settings | synthetic answered (2026-11-09): the mesh holds the points within 0.07 mm up to 0.84 mm voxels; at 1.05 (the whole chassis in one field) short faces alias by up to 0.33 mm, so a finer field for large parts is a Stage 4 item (done 2026-11-09: the export and the window fuse such parts in blocks at 0.45 mm); random 0.5 degree pose error inflates the ball 0.07 mm. Real ball: Sitting 2 |
| R6 | Does a 10 ms frame time (about 9 fps; exposure alone leaves 4.6) cost anything in noise, and does it improve hand-held tracking? | live turntable A/B; then a hand-held sitting | Stage 1 recipe, Stage 3 | step 1 passed (2026-11-09): no cost, recipe takes it; step 2a passed on replay (every frame may be offered; mid-turn drift grows as a random walk, 5.5 degrees at stride 1 against 3.7 at 2); step 2b hand-held open (Stage 3) |
| R7 | Can a conditioning gate catch small-patch drift without refusing good frames on small objects? | replay bank with drift ground truth | tracker | open |
| R8 | How much error accumulates across several views of a detailed part? | synthetic detailed part (the simulator needs a mesh shape and a hand-held path), then real | Stage 4 | synthetic answered (2026-11-10): on three target copies 276 mm long, the window's registration holds the span to 0.09 mm with both rings, 0.07 with one, 0.05 from half a loop with no revisit; without the joint refinement the same frames are 3.3 mm out (95th percentile) and the span up to 1.75 mm, so the refinement stays on in every recipe; the device's drift is not reproduced by clean depth. Real: Stage 4 |
| R9 | How much of a detailed part is actually observed, and from which angles? | synthetic visibility, then printed part | viewing recipe | synthetic answered for the printed target (2026-11-09): rings at 30 and 60 degrees see 96.6% from two directions, within 0.5 points of every ring from 10 to 90 combined (97.0%); the 60 degree ring is what reaches the pocket floor (0% to 95%); about 3% (faces looking into narrow gaps) is seen from no ring. Real check: Sitting 3's target captures through the target gate |
| R10 | Smallest hole and thinnest wall measured rather than inferred | printed hole and wall gauge | Stage 6 expectations | synthetic answered (2026-11-11): within one truncation of an outside edge the mesh stands proud, so holes in a 2 mm plate read 0.34 to 0.38 mm small under the shipped 3 voxels and in tolerance under 2, while hole centres hold to 0.04 mm; the replay on the device's own target (step 3) does not show it, that target having no thin plate or hole, so the truncation stays at 3; open for the forecast on the detailed part and the printed gauge |
| R11 | Coating return and bias on steel and aluminium | spare part, one sitting | Stage 5 | open |
| R12 | Does reconstruction scale to thousands of frames in many pieces, in acceptable time and memory? | concatenated recordings; profile the 7 minute run | Stage 4, Stage 6 | open; the tiled field (2026-11-09) fuses 574 mm at 0.45 mm in 0.61 GB, but at about 1.2 s a frame; step 1 (2026-11-09) failed, so every frame is fused (2300 target frames take 44 min); step 2 (2026-11-09) spreads blocks over processes with an identical mesh, 2 times faster on this loaded PC, short of its 0.3 s a frame line; the export and the window use the tiled field for large parts (2026-11-09); step 3 failed on the writers' 128 MiB byte ceiling and step 4 (2026-11-10) raised it and the tiled vertex ceiling to the writers' 4M/8M counts: a 2.46M-vertex surface exports in 200 s at 6.0 GB, 0.022 mm median from the truth; step 5 (2026-11-10) cached lattice offsets, bit-identical but 19.1% faster against a 20% line, dropped. Time decided by default 2026-11-10 (agent, owner may override): about 0.5 s a frame, some 30 minutes for a chassis export on 8 processes, is accepted for Stage 6; reopened if the owner objects or Stage 4 shows exports blocking iteration. What remains is Stage 6's real run |

## Ground rules

- **The agent runs the scanner as needed, without asking** (owner, 2026-11-09).
  Check first that the application is not holding it. Use the `sweep` path, which
  keeps exposure changes inside one stream; never send controls just after a
  stream closes (a hang needs a physical replug).
- **What the agent cannot do** is move objects, change the distance, spray a part
  or hold the scanner. Those are batched into owner sittings, below.
- **Nothing is tuned on out-of-range data**, and no gate is relaxed to keep a
  frame. The owner's rules in [tracking.md](tracking.md) stand: drop unplaceable
  frames, a loss never ends a scan, a wrong join is worse than none.
- **Registration is judged by the image period, or by known geometry**, never by
  closure or nearest-point distance alone.
- **One capture is an anecdote.** Tracker changes are judged on the replay bank.
- **Every result is scored against the tolerance**, and claims stay in step with
  the evidence: a passing reprocessing is not a passing acquisition.
- **Suites and gates run on the fleet**, targeted tests while developing and the
  full suite once when a feature is done. Evidence stays under `/home/ben/scans/`.

## Owner sittings

Everything that needs the owner is grouped here. Between sittings the agent
works on defaults that can be undone.

| Sitting | Needed | Default if unanswered |
| --- | --- | --- |
| 1. Done 2026-11-09 | Merge approved. Chassis about 610 x 150 mm, steel and aluminium. Bars accepted (5 of 5 turntable, 8 of 10 hand-held). Chalk spray on the chassis approved. The USB stays on the powered hub. Picking the chassis dimensions to score is still to come. | score length, width and the hole patterns the agent proposes at Stage 6 |
| 2. Done 2026-11-10 | [sitting-2.md](sitting-2.md): the ball and target acquisitions, the moved-subject capture, and the truck bed at the owner's request. Stage 2's exit is met | none |
| 3. Stage 3 | About ten hand-held captures: [sitting-3.md](sitting-3.md), drafted 2026-11-09, Stage 2 passed 2026-11-10, so it is ready when the replay count below is read; its first capture checks the window runs at 9 fps | Stage 3 waits; agent works replay and Stage 4 simulation |
| 4. Stage 4 | Offer or print a detailed test part; caliper its dimensions; hand-held captures | simulation only |
| 5. Stage 5 | Coat and measure a spare metal part | Stage 5 waits |
| 6. Stage 6 | The chassis, and the CAD import | none |

## Carried over from Phase 1

Review item 7 (Stage 3); the first live 10 ms capture from the application
(Sitting 3's capture 1 checks it; the CLI's was made on 2026-11-09).

Looked at 2026-11-10, review item 7 (the review's items 1 and 2), left for
Stage 3 as ordered: both change live tracking and are judged on replay of
in-range hand-held captures, which do not exist yet. Recorded so Stage 3
starts from it: the half-turn gap (item 2) is real, since without the feature
search neither the free-space gate nor the leader-must-win gate runs; of the
four joins any capture recorded, the two from before the feature search were
principal-only and one of them (2026-08-28) is the known wrong join, and both
since (2026-09-30) were ranked by the feature search. Refusing every
principal-only join would end recovery on the pure-python backend (scipy is an
optional extra) and changes about 25 relocalization tests; the narrower fix to
try first is to refuse a principal-only placement on an array backend, where
falling back means the feature search failed or had no model, and keep the
recorded fallback on pure python.

Done 2026-11-10, the clip remainder: the window's depth controls open on the
recipe's band (60 to 250, `DepthBand.recipe()`) when the config states none, so
a new capture records the recipe; the window's Reconstruct uses the band a
capture recorded, as the command line already did, and the controls only for a
capture that recorded none (the log line says which). The sensor default (60
to 300) stays for the command line on captures with no record, so no older
capture is silently re-clipped. Tests in `tests/test_gui_depth_band.py`.

Closed 2026-11-10 (agent, owner may override): a cancel point for a running
search (review item 13's remainder) is not worth its code. The latency half was
fixed in `f172141` (searches run beside each other on up to four daemon
threads, so a new piece no longer queues behind an abandoned search); what is
left is the abandoned search's own CPU, and a live search costs 0.3 to 0.4 s
on the scipy backend (tracking.md, 2026-09-29 replays).

Decided 2026-11-10 (agent, reversible, owner may override): a turntable fit
whose joint solve hit its step cap or diverged is exported with
`converged: false`, as a fit whose round budget ran out already was; one whose
angles were unobservable (the ball's centre-only solve) is not counted against
it. Only the record reads the flag; no gate does. Basis: claims stay in step
with the evidence, and the model's own rule that a fit measured not to be
settled is not called settled. `TurntableRegistration.settled`, with a test.

## Status log

- 2026-10-15 and 16: Phases 0 and 1 done; every gate green on the fleet at
  `15a7c16`, tag `baseline-v1`. Full log at `38b4ba5`.
- 2026-11-09: review of the repository and notes; this plan and GOAL.md written.
  Owner directions: run the scanner as needed; easy shapes consistent before the
  chassis; the chassis is detailed, so long featureless stretches are not a concern.
  First live captures of the adjusted setup, recorded above. Owner answers the
  same day: merge approved; chassis about 610 x 150 mm, steel and aluminium;
  consistency bars accepted; chalk spray approved on the chassis; goal approved.
- 2026-11-09, R3 written before the data. Capture: at least 2.2 laps, 10 ms, band
  60 to 250, code unchanged from the 1.3-lap run. Pass: coherence verdict coherent
  (at least 75% agreement), the turntable model converged, and its frames per turn
  within 1% of the image period. Fail: any of those missing. If it fails with the
  full laps, lap count is ruled out as the cause and the seed is next.
- 2026-11-09, step test on the 1.3-lap capture, 400 adjacent pairs: the object
  turned 0.96 degrees after a short delivery gap (0.058 s) and 0.56 after a long one
  (0.376 s). Delivery times do not describe when frames were taken, and the seed's
  rate per interval is formed from them. R3b, written before the data: replace paired
  delivery times with times smoothed over the pair (1-2-1 weights). Pass on that same
  capture: the seed within 2% of 360 / 485 degrees per frame, and frames per turn
  within 1% of 485. Coherence is reported; with 1.3 laps it may still fail.
- 2026-11-09, the first R3 capture (`turn-10ms-2p3laps`, 1112 frames, no drops,
  10 ms read back) is void for R3. The owner moved the scanner closer during it:
  median depth stepped from 173.5 to 162.8 mm across frames 68 to 78, and only
  frames after 80 match their copies one turn later (0.03 to 0.1 mm, against
  8 to 10 mm before frame 68). Its reconstruct was stopped and the capture is kept
  as evidence. Its period at the new distance is about 481 frames. R3 is re-run
  unchanged as `turn-10ms-r3-163mm`: 260 s, about 2.5 laps, committed code at HEAD
  (not the uncommitted coherence gate), with the pass lines above.
- 2026-11-09, R3b result on `turn-10ms` (628 frames, 1.3 laps), smoothed times
  as a patch (`reconstruct-paired-tau.json`): frames per turn 485.12 against the
  image period of 485, a pass. The seed came out at 0.822 degrees per frame against
  0.742, 10.7% out, which fails the 2% line. The rounds recovered from it where
  before they did not: the old seed was 31% out. Coherence went from INCOHERENT
  (11.7% agreement) to coherent (99.6%; the weakest pair 100% within 1.5). The
  smoothed times sit within 0.1 of the frame index, so the model used frame order.
  Verdict: paired delivery times were the cause of this capture's incoherence. The
  seed is still loose, and that is a separate item. The fix is now in
  `turntable.frame_angles` (`paired_delivery`, `_unpaired`), with tests.
  Unverified: R3 at full laps with the fix.
- 2026-11-09, R3c written before the data. The seed's rate is taken from the image
  period (360 degrees per period, spanned in tau). The chain keeps the axis, the
  centre and the direction of turn. Test on `turn-10ms` with the timing fix switched
  off, i.e. the original paired times, so that the seed alone is judged. Pass:
  coherence coherent and frames per turn within 1% of 485. Fail: either missing,
  in which case paired times break the model even from a right rate, and both
  fixes are needed.
- 2026-11-09, R3c result (`reconstruct-r3c-seed-only.json`): fail. The seed's rate
  came from the period (0.229 degrees per tau unit; the chain read 0.513), but the
  rounds diverged: 1975.76 frames per turn, not converged, and coherence INCOHERENT
  at 5%. Raw paired times are scaled by the median gap, which here is the 58 ms
  short one, so tau steps alternate about 1 and 6 and no single rate fits them. The
  timing fix is the necessary one. The period seed only tightens a seed the rounds
  already recover from, so it stays in on that basis and must not be credited
  with coherence. Also seen in that run: the new coherence gate refused to publish,
  live, with its refusal text, so criterion 5 now holds on the command line.
- 2026-11-09, R3 result on `turn-10ms-r3-163mm` (1180 frames, 2.45 laps at
  about 163 mm, no drops, 10 ms read back; committed code at 2d922db): fail on
  the pre-registered line. Coherence passed (coherent, the weakest pair 99% within
  1.5) and the model settled in 7 rounds. But it read 1573.60 frames per turn,
  in tau units built from paired delivery times, against an image period of 478
  frames. No round found frames one revolution apart. The refinement then moved
  the angles 21.6 degrees RMS (38.1 at most) from rate x tau, and that is what
  rescued coherence. Lap count is ruled out as the cause; the model's rate is
  wrong because of the paired times, as R3b and R3c showed.
- 2026-11-09, R3d written before the data. The code with both fixes (unpaired
  times and the period seed), on the clean R3 capture `turn-10ms-r3-163mm`
  (1180 frames, about 2.45 laps, period about 478). Pass: coherent, the model
  converged, and frames per turn within 1% of the image period. Fail: any missing.
  This is the first of the five Stage 2 turntable runs only if Stage 1's recipe
  is frozen by then; until then it is evidence for the fix, not a Stage 2 count.
- 2026-11-09, R3d result (`reconstruct-r3d.json`, `poses-r3d.json`; code at
  07814c1): pass. Coherent (the weakest pair 100% within 1.5). Settled in 3 rounds
  where R3 took 7. 478.35 frames per turn against the image period of 478 (0.07%).
  Axis scatter 0.12 degrees against R3's 1.81. The refinement moved the angles only
  0.18 degrees RMS (0.50 at most) from rate x tau, against R3's 21.6, so the model
  is now right before the refinement. Seed 0.753 degrees per frame from the period;
  the chain read 0.653, 13% out. The capture counts as evidence for the fix, not
  as a Stage 2 run (no frozen recipe yet).
- 2026-11-09, R1 method written before the data. Noise is the RMS residual of
  a plane fitted to each fully valid 8 x 8 pixel patch of depth, taken as the
  median per 5 mm bin of patch depth. That median is robust to the minority of
  patches that straddle an edge. Data: every 10th frame of `turn-10ms-r3-163mm`
  (10 ms, the platform's ramp and walls span about 140 to 210 mm). The return
  fraction is not measured this way, since no frame says what should have
  returned. Reading: if noise at 200 mm is more than 1.3 times noise at 150 mm,
  closer is better for the recipe; otherwise distance is chosen on view size.
- 2026-11-09, R1 first result (`turn-10ms-r3-163mm/r1-noise.json`, 118 frames,
  161787 patches). The p25 patch RMS is flat at 0.024 to 0.028 mm from 140 to
  200 mm, then rises: 0.033 at 205 to 210 mm, 0.044 at 220 to 225. The median is
  0.030 to 0.035 mm from 165 to 200 mm and 0.047 to 0.055 mm from 140 to 155 mm.
  In this scene the nearest surfaces are the steep walls, so incidence is
  confounded with depth there. Reading on the pre-registered line: 200 mm is not
  1.3 times noisier than 150 mm (p25 1.05 times, median 0.84 times), so inside
  140 to 200 mm the distance is chosen on view size, and beyond 200 mm the noise
  rises. All of it is about a tenth of the smallest tolerance (0.372 mm on the
  ball). Still open: below 140 mm (a sitting), the return fraction, and an
  incidence-matched check.
- 2026-11-09, R4 first result (59 frames of `turn-10ms-r3-163mm`, 6.1 M returns):
  no alias phantoms in the current setup. 99.93% of returns lie at 140 to 250 mm,
  0.00% below 135 mm (where order-1 aliases of a background about 26 cm behind
  would land, near 128 mm) and 0.06% at 250 to 300 mm, with nothing beyond. The
  background returns nothing at this distance. The rule stands as the recipe's
  background rule: keep the space behind the turntable empty or black. It is
  re-checked on any new scene, the chassis included.
- 2026-11-09, R6 step 1 written before the data. `sweep --frame-time-ms` now
  writes a shorter frame time with the exposure: exposure first when shortening,
  frame time first when restoring (hardware.md section 4), each read back, and
  tested on the fake device, including an invariant that the exposure never
  exceeds the frame time. Live plan, same scene, same distance (about 163 mm),
  decimate 1, one after another: A = 20 ms frame time / 10 ms exposure for 60 s;
  B = 10 ms / 10 ms for about 2.2 laps; A again for 60 s. Pass lines:
  (1) safety: B reads back 10000 / 10000 / 0 at the write, its restoration is
  verified, and the second A's baseline reads 20000 / 20000 / 0. A failure stops
  frame-time work and is reported; it is not retried. (2) rate: B delivers at
  least 8.5 frames a second (September: 8.99 to 9.07). (3) noise: the R1 metric's
  p25 patch RMS, averaged over the 5 mm bins from 150 to 200 mm, is at most 1.25
  times the mean of the two A runs. (4) returns: B's median per-frame count of
  depths in the band is at least 0.9 times the A mean (September: 28.0% against
  29.1 to 29.8%, 0.95). (5) the turntable model on B: coherent and frames per turn
  within 1% of the image period. Reading: (1) to (5) pass and the recipe takes the
  10 ms frame time, and Stage 3 hand-held runs get about 9 frames a second.
  (3) or (4) fails and the recipe stays at 20 ms; hand-held at 10 ms is then
  judged on its own in Stage 3. (5) alone failing is a registration defect at the
  higher rate, not an instrument one, and is worked on before the recipe freezes.
- 2026-11-09, R6 step 1 result (`r6-a1-20ft-10ms`, `r6-b-10ft-10ms`,
  `r6-a2-20ft-10ms`, `r6-step1.json`; code at b1f6ac9): pass on all five lines.
  (1) B read back 10000 / 10000 / 0 at delivery 0 and restored in the stream; A2's
  baseline read 20000 / 20000 / 0. (2) 9.04 frames a second (2205 deliveries in
  245 s; A 4.61). (3) p25 patch RMS over 150-200 mm: B 0.0243 mm against A
  0.0251 and 0.0241, ratio 0.99 (A to A 0.96). (4) median returns in band: B 0.944
  of the A mean (A to A 1.09). (5) turntable model on B (`reconstruct-r6.json`):
  coherent (weakest pair 100% within 1.5), 944.12 frames per turn against an image
  period of 945 (0.09%), 5 rounds, axis scatter 0.11 degrees, refinement 0.56
  degrees RMS from rate x tau. Delivery stays paired at 10 ms (60 / 162 ms gaps),
  and `paired_delivery` detects it. The recipe takes the 10 ms frame time. Found on
  the way: the product then refused to publish B on `pose_motion_below_noise`,
  "0 of 2191 adjacent steps moved by more than the 0.65 noise floor (median
  travel 0.227)". The gate counted adjacent steps, so the same motion passed at 4.6
  frames a second and failed at 9. It now counts a step as moving when the surface
  has travelled the floor since the last moving step, so finely sampled motion
  counts as the motion it is, and jitter about one place still counts nothing.
  The same rate dependence sits in `pipeline.travel_verdict` (the speed readout:
  "too slow" under 1.95 per frame, so at 9 frames a second it would ask for twice
  the speed) and may sit in the live tracker's frame-to-frame alignment, whose
  per-step noise the band in pipeline.py was drawn against. Both are Stage 3
  questions, to settle on replay before the hand-held sitting; the turntable
  model does not use either. B reconstructed again with the fix
  (`reconstruct-r6b.json`, `poses-r6b.json`): ready, no failures, 548 of 2191
  steps counted as moving (the surface travels the floor about every fourth
  frame), and the same registration (944.12 frames per turn).
- 2026-11-09, the Stage 1 recipe frozen (capture-guide.md) and the instrument
  report written (metric-accuracy.md, first section): the setup as it stands, 10 ms
  exposure, 10 ms frame time, band 60-250, the turntable as it is (about 104 s
  a turn), at least 2.2 turns. Plan change: the 120 mm step leaves Sitting 2.
  R1 found the noise flat from 140 to 200 mm at about a tenth of the smallest
  tolerance, so a closer recipe would give up view for nothing measurable; the
  question returns in Stage 5 for small holes. Return fraction against distance
  moves there too, since only metal is short of returns.
- 2026-11-09, R2 written before the data. Acquisition: the first ball
  acquisition of Sitting 2 (`ball-01`), recipe as frozen, held out of the five
  Stage 2 ball runs (`ball-02` to `ball-06`). Measure: the median single-frame
  sphere diameter from `tools/stage2_score.py ball` (no registration or fusion
  in it, as the correction was fitted), corrected and factory; the fused
  diameter reported beside. Lines, against 57.265 mm: keep the correction if
  the corrected median is within 0.15% (0.086 mm, half the bare criterion);
  drop it if the factory median is within 0.15% and the corrected is not;
  otherwise refit one global scale on the three factors so the corrected median
  reads 57.265, and freeze that before any of `ball-02` to `ball-06` is
  scored. The correction is not touched again in Stage 2 whatever the five say.
- 2026-11-09, correction to "about 163 mm". That figure was one frame's median
  at one angle of the turning target. Over a turn the per-frame medians run
  162-182 mm on both `r6-b-10ft-10ms` and the sitting dry run
  (`20261109-sitting-dryrun/target/target-01`), pooled 171.3 and 172.7 mm. The
  scanner has not moved; the recipe's distance is the setup as it stands, about
  172 mm pooled on the target, and the sitting script now pools 24 frames and
  compares each acquisition with the sitting's first. The dry run itself (one
  recipe sweep through `tools/turntable_sitting.py`, live): 2300 frames kept,
  no drops, 10000 / 10000 / 0 read back and restored in the stream; `adopt`
  found a period of 936 frames, 2.46 turns.
- 2026-11-09, R6 step 2a written before the data (replay; the hand-held sitting
  is step 2b). Does the live tracker drift more when every frame of a 9 fps
  stream is offered? Data: `r6-b-10ft-10ms` (9.04 fps, 0.38 degrees and a median
  0.23 mm of surface travel per frame). The window's tracker
  (`IncrementalTracker`, scipy backend, 900 preview points, corrected
  deprojection, band 60-250) is offered every frame at stride 1, 2, 4 and 8
  (9.0, 4.5, 2.3 and 1.1 fps of the same motion), with no stop at a loss.
  Reference: the coherent turntable model's poses (`poses-r6b.json`). Measures
  per stride: accepted of offered, terminal losses (three refusals in a row),
  and the rotation between the tracker's pose and the reference at the accepted
  frame nearest one turn (frame 944) and at the last. Expectation: per-step
  errors add as a random walk, so stride 1 drifts about 1.4 times stride 2 per
  turn. Pass (every frame may be kept at 9 fps): stride 1's drift at one turn is
  at most 1.5 times stride 2's, or under 0.5 degrees, and stride 1 has no
  terminal loss that stride 2 lacks. Fail: the hand-held recipe at 9 fps keeps
  a spacing (decimate 2 or the hold-spacing controller), decided before the
  Stage 3 sitting. A turntable's motion is smooth; what a hand does to the
  motion prior is left to step 2b.
- 2026-11-09, R6 step 2a result (`r6-step2a.json` beside the capture). Passes:
  every frame of the 9 fps stream may be offered to the live tracker. At one
  turn stride 1 is 0.12 degrees from the turntable model against 0.19 at
  stride 2 (0.12 and 0.14 at strides 8 and 4), and no stride had a terminal
  loss (every frame accepted at every stride). Outside the lines, and recorded
  so it is not lost: the worst error partway through a turn grows as the
  spacing shrinks, 2.5, 3.3, 3.7 and 5.5 degrees at strides 8, 4, 2 and 1, about
  the square root of the step count, as a random walk would. The tracker's 12
  keyframes pull it back when the view returns, which is why the one-turn
  figure stays small. So for a hand-held scan that never revisits a view,
  finer spacing costs drift, and this bears on Stage 3's drift work, not on
  the recipe. The speed readout and the cadence band stay as they are until
  the Stage 3 replay: per-step travel is not wrong as a drift signal, only as a
  speed instruction.
- 2026-11-09, R5 written before the data (simulation). The mesh the owner takes
  into CAD is the TSDF zero level set from `reconstruction_export`, at a voxel
  size chosen from the extent to fit 256^3 cells: 0.30 mm for a 70 mm scene
  (the ball alone), 0.45 for the target with its platform, 0.84 for half the
  chassis and 1.05 for the whole (arithmetic, `choose_tsdf_resolution`). Does
  the mesh hold the dimensions the points hold? Synthetic: the cue ball
  (57.265) and a 91.77 x 81.74 x 12 box, rendered by `simulate` under exact
  turntable poses with 0.05 mm depth jitter (twice the measured floor), fused
  and extracted exactly as the export does, at the export's own voxel and
  forced to 0.45, 0.84 and 1.05. Measures: sphere fit to the mesh vertices; box
  widths by the mid-height opposing-face scorer on the vertices; the same on
  the fused points as the control. Pass (the mesh may be scored and trusted at
  that voxel): every dimension within 0.1 mm (a quarter of the smallest
  tolerance) of the points' reading. Fail at a voxel: dimensions at that size
  are read from the points, and Stage 4 gets a work item for a finer field over
  a large part (tiles, or a sparse field). Separately, and with no pass line,
  how far a pose error of 0.1 to 0.5 degrees per frame inflates the fused
  ball, as the budget the registration has to meet.
- 2026-11-09, R5 result (`/home/ben/scans/diagnostics/20261109-r5-mesh/`,
  36 frames a turn, camera 30 degrees above the table). Passes up to 0.84 mm,
  fails at 1.05. The ball mesh reads within 0.018 mm of the points at every
  voxel (0.24, 0.45, 0.84, 1.05). The 6 mm target base, whose mid-height
  faces span about six voxels at the coarsest size, reads within 0.05 mm at
  0.29 and 0.84, and 0.28 mm wide in X at 1.05. A diagnostic run after the
  verdict, re-fusing the box with the grid origin shifted by a quarter, a half
  and three quarters of a voxel, shows it is systematic aliasing, not chance:
  the error moves with where the grid falls, from -0.07 to +0.05 mm at 0.84 and
  from -0.04 to +0.33 mm at 1.05 (`r5-grid-shift.json`). So the whole chassis
  in one field, which the export would fuse at 1.05 mm, would put up to 0.33 mm
  of grid error on short faces. Half the chassis, at 0.84, is just inside, but
  with little margin. Dimensions at 1.05 mm are read from the points, and
  Stage 4 has a work item: a finer field over a large part (tiles of the same
  field at 0.5 mm or finer, or a sparse field), proved on the same synthetic
  box. Pose budget, from the ball with random per-frame rotation about the
  table centre: 0.1, 0.25 and 0.5 degrees inflate the fused points by 0.015,
  0.036 and 0.069 mm and the 0.24 mm mesh by 0.010, 0.028 and 0.048. Random
  per-frame error is cheap. The registration's risk is correlated error
  (drift, a wrong axis), which this does not model.
- 2026-11-09, the tiled field written before it is built (Stage 4 item from
  R5). The same TSDF, cut into blocks of 64 voxels on one lattice, allocated
  only where placed points fall, and marched block by block with one shared
  sample plane between neighbours, so no cube is lost or doubled at a seam.
  Pass: (1) on the synthetic ball scene at the export's own voxel, the tiled
  mesh is the dense mesh (same vertices within 1e-6 mm and the same face
  count); (2) the synthetic target base at 0.45 mm reads within 0.07 mm on all
  four grid shifts; (3) a synthetic scene 600 mm long fuses at 0.45 mm in
  under 8 GB and under an hour on this PC for 36 frames. Fail on (1) or (2):
  the module is not used. Fail on (3) alone: it is used for half the chassis
  and the whole is read from the points until R12.
- 2026-11-09, the tiled field result (`src/scanner3d/tiled_tsdf.py`; evidence
  `tiled-check-*.json` beside R5's). All three lines pass. (1) On the ball scene
  at the export's 0.24 mm voxel the tiled mesh is the dense mesh: 182,172
  vertices and 347,334 faces in both, the farthest vertex 6e-14 mm from its
  twin. (2) The target base at 0.45 mm reads -0.047 to -0.021 mm in X and
  -0.029 to -0.024 in Y over the four grid shifts. (3) A synthetic part 574 mm
  long (five ribbed 6 mm bases, 36 frames from a camera sliding along it at two
  tilts) fused at 0.45 mm in 45 s and 0.61 GB, in 84 blocks of 29 mm, 376,240
  vertices. Two things this does not settle, and they go to R12: time grows with
  frames times blocks in view, so a real chassis pass of a few thousand frames
  would take hours at this rate; and a whole chassis at 0.45 mm will likely pass
  the 1,000,000-vertex ceiling of `tsdf_surface`.
  Not yet used by the export: only parts over about 330 mm need it, which
  starts at Stage 4, and it is wired in together with the R12 answers (time
  per frame, mesh size) so the export changes once, with the record of its
  integration and extraction evidence carried over.
- 2026-11-09, R12 step 1 written before the data. Does the mesh need every
  frame of a 9 fps acquisition? Data: the dry-run target acquisition
  (`20261109-sitting-dryrun/target/target-01`, 2300 frames, 2.46 turns, coherent
  poses from the turntable model), corrected deprojection, band 60-250, tiled
  field at 0.45 mm (the target's own dense voxel). Fused from every frame, every
  4th (575) and every 8th (288). Measure: each stride's mesh against the
  all-frames mesh, as the distance of its vertices along the all-frames
  surface normal, over the vertices within 1 mm of the all-frames surface
  (what lies farther is coverage, reported apart); plus seconds per frame and
  peak memory. Pass (the export may fuse a subset): stride 4 within a median
  0.02 mm and a 95th percentile of 0.05 mm, with no more than 1% of its
  vertices farther than 1 mm. Fail: every frame is fused, and the time is
  R12's to cut another way. Stride 8 is reported, not judged.
- 2026-11-09, R12 step 1 result (evidence
  `20261109-sitting-dryrun/target/r12-step1/r12-step1.json` and the three
  meshes beside it). Fail: stride 4 reads a median 0.024 mm (line 0.02) and a
  95th percentile 0.18 mm (line 0.05) from the all-frames surface, with 0.21%
  of its vertices farther than 1 mm (line 1%). Every frame is fused. Stride 8,
  reported: median 0.031 mm, 95th percentile 0.20 mm, 0.32% farther than 1 mm.
  Time and memory: 1.16 s a frame for all 2300 frames (44 min), 1.19 s at
  either stride, 0.68 GB at most; 135 blocks, 48 with surface, 195,781
  vertices. Recorded outside the lines, not used to move them: the stride-4
  differences are small against the owner's tolerance (0.37 mm and up), so the
  line was strict; the time per frame does not fall with fewer frames, so the
  cost is per frame and per block in view, and that is where R12 cuts next.
- 2026-11-09, R12 step 2 written before the data. Can the tiled field use this
  PC's cores without changing its mesh? Change: on each frame, the blocks it can
  touch are integrated by a pool of threads, each block still taking the frames
  in order. Data: the first 200 frames of the dry-run target-01, as step 1, on
  step 1's lattice. Pass: at 8 workers the mesh equals the one-worker mesh (same
  vertex and face counts, no vertex more than 1e-9 mm from its twin) and takes
  at most 0.3 s a frame. Fail on equality: the change is dropped. Fail on time
  alone: worker processes are tried next.
- 2026-11-09, R12 step 2 result (evidence `target/r12-step2.json` beside step
  1's). Equality passes; time fails. Threads first: the 8-worker mesh was the
  one-worker mesh exactly, but only 1.6 times faster (0.73 to 0.47 s a frame),
  because integration is about 90% of the time (profiled) and numpy's 65k-voxel
  chunks hold the interpreter lock too often. Worker processes next, as written:
  each process fuses and marches a share of the blocks over every frame in
  order, and the merge runs in block order, so the mesh is identical to the
  vertex order (101,879 vertices, 190,442 faces, largest difference 0.0 mm).
  0.86 to 0.44 s a frame, 2.0 times, against the 0.3 s line. Recorded outside
  the lines: the PC carried a load average of 14 to 16 from other work through
  both runs, so 8 processes did not get 8 cores. Kept anyway, because it changes
  nothing in the mesh and halves the time (`tiled_surface(..., workers=N)`,
  spawned processes; a long acquisition should be passed as a lazy sequence of
  frames, since each process is sent the sequence once). R12's time question
  stays open: a whole-chassis export of a few thousand frames is still about an
  hour on this PC as it is loaded.
- 2026-11-09, the capped width scorer's memory, on synthetic data only (the
  owner has not yet said width scoring may resume on real captures). A 600,000
  point cloud (the scorer's cap) of the CAD target with 0.05 mm noise on a
  table plane went through `tools/target_gate.py` with `--cache` and the
  mid-height scorer under a 16 GB address-space limit: peak 0.54 GB in 61 s
  and 2.9 GB in 76 s for two arrangements of the cloud, against 15 and 21 GB
  for the uncapped September scorer on 2.4 M points. Neither synthetic cloud
  was placed correctly (with no poses the gate seeds from the support plane,
  and it seated the synthetic part upside down or off its faces), so the
  widths it read are not evidence; real clouds carry their poses. Evidence:
  `/home/ben/scans/diagnostics/20261109-scorer-memory/`.
- 2026-11-09, the tiled field in the export, written before the code. Rule: the
  export keeps its one dense field unless that field's voxel would be coarser
  than 0.84 mm (R5's largest voxel that held 0.07 mm); past that it fuses in
  blocks at 0.45 mm (R5, tiled-check and R12's voxel), with the same readiness
  gates, the same surface-against-evidence gate at the tiled voxel, the same
  per-frame progress line (so the window's Stop still cancels between frames,
  at most one batch late) and a record that names the tiled field and its
  evidence. Pass: (1) every existing export, GUI and readiness test passes
  unchanged, since none of them is large enough to change path; (2) a
  synthetic part whose dense voxel would pass 0.84 mm exports through the tiled
  path, passes the surface gate, and its record says so; (3) a progress
  callback that raises mid-fusion leaves no output directory and no worker
  process. Fail on (1): the rule is wrong and the change is not kept.
  Amended before any test ran: the direct API tiles only when its caller asks
  (`tiled_above_voxel`), because a caller-lowered `voxel_budget` (the window's
  128^3, and the test suites' smaller ones) coarsens the dense voxel without the
  part being large. The window asks, at 0.84 mm: at its 128^3 budget a part
  about 300 mm long (Stage 4) would otherwise mesh near 0.96 mm, past R5's
  limit. Line (1) then covers the window's tests too, at their own scenes.
- 2026-11-09, the tiled field in the export, result: FAIL on line (1). Fleet
  job 453353a2 (core): 312 passed, 4 failed. One failure is an existing test,
  `test_gui_reconstruct_export.py::test_a_proved_bed_is_absent_from_the_exported_mesh_not_only_from_the_poses`:
  it runs the window at a 32^3 budget for speed, where its 35 mm scene's dense
  voxel is 1.24 mm, so the window tiled (0.45 mm) and no longer matched its
  dense control. The prediction "none of them is large enough to change path"
  was wrong: the window's rule judged the budget in effect, not the part. The
  other three were faults in the new test file (a progress filter that also
  matched "8/8 fused frames", a missing `parents=True`). Two existing tests also
  gained an `isinstance` narrowing line each for mypy (the export's fields are
  now unions); no assertion changed. Per the rule this form is not kept. The
  diff, the new tests and the fleet log are in
  `/home/ben/scans/diagnostics/20261109-tiled-export/`.
- 2026-11-09, the tiled field in the export, second attempt, written before its
  code. Rule: the window tiles when the part's dense voxel AT THE WINDOW'S
  PRODUCTION BUDGET (128^3, captured when the module loads) would be coarser
  than 0.84 mm; the dense path keeps the budget in effect. A test that lowers
  the window's budget for speed then fuses as before, because its scene is not
  a large part; a part about 300 mm long still tiles. The direct API takes the
  reference budget as an argument (default: its own `voxel_budget`). Pass:
  (1) every existing export, GUI and readiness test passes, with no change
  beyond the two narrowing lines above; (2) as before, with the record also
  naming the reference budget; (3) as before; (4) a window test whose scene is
  larger than 0.84 mm at 128^3 exports tiled. Fail on (1) or (4): not kept,
  and the wiring waits for Stage 4 with the owner told.
- 2026-11-09, the tiled field in the export, second attempt, result: PASS on
  all four lines. Full suite on the fleet (job 3f7a9b8a, core): 5522 passed,
  45 skipped, ruff, format and mypy clean; the existing export, GUI and
  readiness tests pass with no change beyond the two narrowing lines. (2) The
  synthetic sphere, past 0.84 mm at its test budget, exports tiled at 0.45 mm
  with one and with two workers, passes the surface gate, has a median distance
  to the true sphere under 0.09 mm, and its record names the tiled field, the
  threshold and the budget it was judged at; one and two workers write the same
  mesh. (3) A progress callback that raises at the first fused frame leaves no
  output, no staging directory and no worker process. (4) A window export of a
  part spanning about 340 mm, at the window's production budget, is fused in
  blocks and says so in the report and the record. Judged at the module ceiling
  the same sphere stays dense and identical to a plain export. Kept. The window
  now meshes any part whose 128^3 dense voxel would pass 0.84 mm at 0.45 mm in
  blocks; the 1M-vertex mesh ceiling for a whole chassis is still open (R12).
  Evidence: `/home/ben/scans/diagnostics/20261109-tiled-export/`.
- 2026-11-09, R9 step 1 (synthetic visibility), written before the code that
  measures it. Question: under the written recipes, how much of a detailed
  part is observed, from which angles, and what would close the gap? Part: the
  printed target v1 at print scale; its 12,000 reference points with normals
  and surface IDs (bed face excluded) are the surface. Views: the image centre
  on the part's bounding-box centre at 170 mm camera depth (the recipe), the
  factory intrinsics, band 60-250 mm. Plan A, turntable: one ring at 30 degrees
  elevation, 36 views. Plan B, the Sitting 3 hand-held recipe: rings at 30 and
  60 degrees, 24 views each. A point is observed from a view when it is in the
  frame and the band, faces the camera at no more than 70 degrees incidence,
  and is not hidden (z-buffer of the part's own mesh, 0.5 mm plus the depth
  change across one pixel). Measures: the fraction of reference points seen by
  at least 2 views, overall and per surface; the incidence of the best view
  per point; then single rings from 10 to 90 degrees to say which elevation
  each surface needs. Pass for plan B (the recipe covers a detailed part):
  at least 97% of points overall and at least 90% on every surface seen by 2
  or more views. Fail: the surfaces short of 90% and the ring that closes them
  go into the Stage 4 viewing recipe and Sitting 3's notes before either is
  used. Plan A has no pass line; Stage 2 scores the bases, which it is expected
  to see. Limits: no projector-camera shadowing (the MINI's baseline is not
  known here), no reflectance, so this is an upper bound on what is returned.
- 2026-11-09, R9 step 1 result: FAIL as registered, and the method is at fault.
  Plan B saw 87.0% of points from 2 or more views (plan A 86.1%); 11 surfaces
  were short of 90%, led by the outer walls (east 9%, west 6%). Those walls are
  the base slab's 6 mm edges: at 170 mm the frame is about 121 x 76 mm, so a
  view aimed at the bounding-box centre crops the near base edge out of the
  picture (the view square-on to the east wall had it 0% in frame and 100%
  facing). An operator sweeps across the part, which one aim point does not
  model. What does stand: the 60 degree ring takes the pocket floor from 0%
  (plan A) to 95% and its walls to 91%; tops, the ramp and the bump are 97-100%
  in both plans. Evidence: `/home/ben/scans/diagnostics/20261109-r9-visibility/`
  (r9-step1.json; the roadmap as it stood before the run).
- 2026-11-09, R9 step 2, written before it is run. Step 1 unchanged except the
  aim: each view direction is aimed at 9 points, a 3 x 3 grid at x = -30, 0,
  30 mm, y = -27, 0, 27 mm and mid-height (z = 28 mm), standing for the sweep
  across the part; a point counts as seen from a DIRECTION if any of its aims
  sees it, and "2 or more views" counts directions. The single-ring sweep uses
  12 directions a ring. Same pass lines (plan B: 97% overall, 90% on every
  surface). Fail: the surfaces short of 90% are named, with the ring that
  closes each (from the sweep) or "not seen from any ring" (geometric
  occlusion, to be scanned with the part turned or reported as inferred).
- 2026-11-09, R9 step 2 result: FAIL by 0.4 points, and the line sat at the
  ceiling. Plan B saw 96.6% of points from 2 or more directions (plan A 94.9%);
  six surfaces were short of 90%: plateau side 81%, 3 mm rail side 87%, 6 mm
  rail side 88%, step sides 2 mm 82%, 10 mm 55%, 5 mm 50%. The fail clause's
  naming, from the union of every ring from 10 to 90 degrees (972 views): that
  union reaches only 97.0% (97.1% from one direction), and 350 points are seen
  from no ring at all (plateau side 237, ramp side 38, step sides 31, 21 and 9,
  6 mm rail side 14): faces that look into the narrow gaps beside the ramp and
  the plateau. Those five surfaces are "not seen from any ring"; the 3 mm rail
  side closes only with several rings combined (100% in the union, no single
  ring above 78%). The 60 degree ring is what reaches the pocket floor (0% in
  plan A, 95% in B) and its walls (69% to over 97%). Consequence, as
  registered: the Stage 4 viewing recipe starts from the two rings and names
  gap-facing faces as needing the part turned on its side or reported as
  inferred; Sitting 3's notes say the same, and none of those faces is scored
  there. The pass line was set without knowing the geometric ceiling; R9's
  real check is Sitting 3's target captures through the target gate. Evidence:
  `/home/ben/scans/diagnostics/20261109-r9-visibility/` (r9-step2.json,
  r9-step2-union.json and the script that made it).
- 2026-11-10, R8 step 1 (synthetic), written before its code. Question: how
  much error does the window's frame-by-frame registration accumulate across a
  detailed part several views long, when nothing else is wrong? Part: three
  copies of the printed target in a row along x, 4 mm apart: as printed,
  turned 90 degrees, and mirrored (so no copy can be mistaken for another by a
  rigid motion), about 276 x 92 x 56 mm, nothing under it. Path: a hand-held
  stadium loop around it at 30 degrees elevation, then one at 60, the image
  centre on the part's long centreline at 170 mm camera depth, 2.5 cm/s of
  camera travel at 9 fps, with a smooth hand wobble (1 degree, 3 mm). Frames
  rendered by `simulate_mesh` with factory intrinsics, Gaussian depth noise of
  0.05 mm per pixel, and prepared and registered exactly as the window does
  (`prepare_frame` at the window's point count, band 60-250,
  `reconstruct_sweep`, backend auto). Measures: (a) the span: copy 1's and copy
  3's reference points, each placed by the frame that looks most squarely at
  that copy, and the distance between the two placed centroids against the
  truth (about 184 mm centre to centre); (b) every placed frame's aim point
  after the best rigid fit of all of them to the truth: median, 95th
  percentile and worst; (c) frames dropped. Pass (the chain can hold a part of
  Stage 4's size when nothing else is wrong): span error at most 1.1 mm (the
  tolerance at 300 mm) and the 95th percentile at most 1.1 mm. Fail: Stage 4
  plans the sphere fixture from its first capture rather than as a fallback,
  and step 2 finds which stage (tracker, pose graph, refinement) makes the
  error. Limits: synthetic depth is far cleaner than the device's, so a pass
  says only that the arithmetic can; a fail is informative.
- 2026-11-10, R8 step 1 result: PASS. All 850 frames placed. The span
  between the end copies (183.957 mm) came back within 0.001 mm from the two
  registered frames and within -0.08 to +0.09 mm over all 89,112 pairs of
  frames near the two copies; every frame's aim point within 0.008 mm
  (median), 0.025 (95th percentile), 0.084 at worst, after the best rigid fit.
  Render 850 frames on 8 processes, then registration with joint refinement
  (165 s for the refinement alone). Outside the lines, and the reason for
  step 2: the joint refinement moved the frames 1.38 mm (median) and 4.70 mm
  at most, so the chain before it was millimetres out even here, and the
  revisits the two loops give are what hold the span. As registered, this
  says only that the arithmetic can hold a Stage 4 span; the hand-held drift
  seen on the device (about 8 mm in September) comes from something this
  simulation leaves out. Evidence: `/home/ben/scans/diagnostics/20261110-r8-span/`.
- 2026-11-10, R8 step 2 (synthetic), written before it is run. The same part,
  path, noise and registration as step 1, re-rendered identically, registered
  three more ways: (i) all frames, joint refinement off; (ii) the 30 degree
  ring only (one loop, whose only revisit is its own closure); (iii) the first
  half of that ring only (along one side and round one end, no revisit at
  all: a piece of a scan in pieces). Measures as step 1, plus for (iii) the
  span from the frames that exist. No pass line: it decides the Stage 4
  recipe. If (iii)'s span error passes 1.1 mm, every piece of a hand-held
  scan must end over ground it started on (or revisit the previous piece);
  if (ii) passes 1.1 mm, a single loop is not enough and the second ring is
  required for the span, not only for visibility.
- 2026-11-10, R8 step 2 result. Span error between the end copies over all
  pairs of frames near them (minimum, 5th, median, 95th percentile, maximum)
  and aim residual after the best rigid fit (median, 95th, worst):
  (i) all 850 frames, joint refinement off: span -1.22, -0.06, +0.67, +1.15,
  +1.75 mm; aim 0.64, 3.34, 3.77 mm. (ii) the 30 degree ring only (482
  frames): span -0.07 to +0.04 mm; aim 0.012, 0.030, 0.088. (iii) its first
  half only, no revisit (241 frames): span -0.05 to +0.05 mm over 352 pairs;
  aim 0.010, 0.030, 0.080. All frames placed in every variant. Decisions, as
  registered: (iii) is inside 1.1 mm, so a piece of a hand-held scan does not
  have to end over its start for the span's sake; (ii) is inside 1.1 mm, so
  the second ring is required for visibility (R9), not for the span. Outside
  the rules, and the finding that matters: the joint refinement is what holds
  the chain. Without it the same frames are 3.3 mm out at the 95th percentile
  and the span is wrong by up to 1.75 mm; with it a half loop with no revisit
  holds to 0.05 mm. The refinement is the window's default and stays on in
  every Stage 4 recipe; a run that reports it rejected or skipped is read as
  untrusted. As in step 1, the device's drift (about 8 mm in September) is
  not reproduced by clean synthetic depth, so this bounds the arithmetic, not
  the device; R8's real check is Stage 4's longest span on the real part.
  Evidence: `r8-step2.json` and `run-step2.log` in
  `/home/ben/scans/diagnostics/20261110-r8-span/`.
- 2026-11-10, R12 step 3 (the mesh ceiling), written before its code. The
  tiled field refuses a merged surface past 1,000,000 vertices (the dense
  extractor's ceiling, set where Python tuples reach about 150 MiB). Measured
  density: the ball mesh at 0.24 mm held 182,172 vertices on about 10,300 mm2,
  one vertex per voxel area, so at 0.45 mm about 4.9 per mm2 and the ceiling
  is about 0.2 m2 of observed surface; the two frame rails of a 610 mm chassis
  alone are about 0.1 m2. Change: the tiled path's ceiling becomes the
  writers' own (`scanner3d.mesh.MAX_VERTICES` and `MAX_FACES`, 4M and 8M,
  about 0.8 m2); the dense path keeps its ceiling. Measured on a synthetic
  ridged plate 600 x 300 mm (sinusoidal ridges of 5 mm amplitude, 10 mm crest
  to trough, every 12 mm; about 0.34 m2 of surface), rendered with `simulate_mesh` at 170 mm camera depth from views
  tilted both ways across the ridges, 0.05 mm depth noise, true poses, through
  `export_reconstruction` with the window's tiling decision. Pass: (1) the
  merged mesh has more than 1,000,000 vertices (if not, the scene is too
  small and is enlarged: not a pass); (2) both mesh files are written and the
  median distance of the mesh vertices to the true surface is at most 0.07 mm
  (R5's line); (3) peak memory of the export and its workers under 8 GB, and
  the whole export under an hour on this PC; (4) the existing export and tiled
  tests pass unchanged on the fleet. Fail on (2) or (3): the ceiling stays,
  and a whole chassis is meshed in two halves or read from the points until a
  streaming writer exists.
- 2026-11-10, R12 step 3 result: FAIL on line (2), no mesh file written. The
  merge itself worked: 210 frames, 242 blocks, 2,460,962 vertices and
  4,844,833 faces, the export 125 s at 5.2 GB peak (lines 1 and 3 inside).
  The writer then refused the ASCII PLY: 259,605,826 bytes against the mesh
  writers' 128 MiB output ceiling (`scanner3d.mesh.MAX_OUTPUT_BYTES`), which
  binds long before their 4M vertex and 8M face caps (an ASCII OBJ at those
  caps is about 400 MB). Also measured: 6.8 vertices per mm2, not the 4.9
  estimated, so the old ceiling is about 0.15 m2 and even half a chassis
  would likely pass it; meshing in halves is therefore no fallback. As
  registered, the ceiling change is reverted (diff kept as
  `step3-ceiling.diff`). Evidence: `/home/ben/scans/diagnostics/20261110-r12-ceiling/`.
- 2026-11-10, R12 step 4, written before it is run. Step 3's change plus the
  mesh writers' output ceiling raised from 128 MiB to 512 MiB, enough for an
  ASCII file at the 4M vertex and 8M face caps, so the count caps bind before
  the byte cap (the payload is built in memory, so the memory line covers it).
  The point cloud's own ceiling is unchanged. Same scene, tool and lines as
  step 3: (1) more than 1,000,000 vertices; (2) both mesh files written and
  the median distance of the vertices to the true surface at most 0.07 mm;
  (3) peak memory under 8 GB and the export under an hour; (4) the export,
  tiled and mesh tests pass unchanged on the fleet. Fail on (2) or (3): both
  ceilings stay, and Stage 6 needs a streaming binary writer before the whole
  chassis is meshed.
- 2026-11-10, R12 step 4 result: PASS on all four lines. (1) 2,460,962
  vertices and 4,844,833 faces from 210 frames in 242 blocks at 0.45 mm.
  (2) Both files written (ASCII PLY 259.6 MB, OBJ 264.5 MB); vertex distance
  to the true ridged surface 0.022 mm median, 0.11 at the 95th percentile,
  0.16 at the 99th. (3) Export 200 s at 6.0 GB peak, the export and its
  workers together. (4) The mesh, tiled and export tests, 200 of them, pass
  on the fleet (job 4cb47c1b), and the full suite (5531 passed, 45 skipped,
  job 0f3ed869). The tiled path now meshes up to 4M vertices
  and 8M faces, about 0.6 m2 at the 6.8 vertices per mm2 measured here: room
  for a whole chassis if its observed surface is under about 0.6 m2, which
  Stage 6 measures. Files of this size are slow to open in some CAD tools;
  whether the owner wants a lighter mesh is a question for Sitting 6, not
  answered here. The tool (unchanged from step 3) writes `r12-step3.json`;
  step 4's is in `step4/` beside the run log and the export record.
- 2026-11-10, R12 step 5 (fusion time), written before its code. Measured
  first: one 65-cubed block integrates in 16.6 ms, of which 5.7 ms (34%) is
  re-deriving every voxel's lattice indices and offsets, which are the same
  for every block of a tiled field and every frame. Change: the numpy
  integration takes those per-chunk arrays from a per-process cache when the
  volume is small enough (a block, not a dense 256-cubed field, which would
  cost 400 MB), computed by the same expressions, so the field is unchanged
  bit for bit. Data: the R12 ridged-plate scene, its first 60 frames, fused
  tiled in one process with the cache off and on. Pass: (1) every block's
  TSDF and weight arrays are identical bit for bit and the meshes are equal
  (same vertices and faces in the same order); (2) the fusion time falls by
  at least 20%. Fail on (1): dropped. Fail on (2) alone: dropped, as not
  worth the code.
- 2026-11-10, R12 step 5 result: FAIL on line (2) alone; the change is
  dropped as registered (diff kept as `step5/offset-cache.diff`). (1) passes:
  the 60-frame meshes are equal (908,460 vertices, same order) and three
  blocks' TSDF and weight arrays are identical bit for bit. (2) misses by a
  point: 37.8 s and 36.2 s with the cache off, 29.9 s with it on, a saving of
  19.1% against the 20% line (0.50 s a frame in one process; load average
  about 3.5). R12's time question stays open and is not on the critical
  path: a chassis export of a few thousand frames is about half an hour on 8
  processes. A larger cut needs a different kernel (fewer float64
  temporaries, or skipping voxels a frame cannot change), not more caching.
- 2026-11-10, Sitting 2, written during the capture and before anything is
  scored. The agent ran each sweep through `tools/turntable_sitting.py`
  (`--runs 1 --start N`) on the owner's "go", target first because it was
  already on the turntable. `target-01` to `target-05`: 2300 frames each, no
  drops, pooled depth 169.8-172.6 mm, periods 942-953 frames, 2.41-2.44 turns,
  none disturbed. **Deviation from R2's pre-registration:** `ball-01` (160.6 mm,
  no drops) has the top of the ball cut off by the image's top edge in every
  frame (the chord at row 0 is 58% of the ball's widest chord at the median,
  69% at most, so 10-14% of its height is missing). R2's measure is the median
  single-frame sphere fit, decided to 0.086 mm, and a cropped cap is not what
  the line was written for. The owner lowered the ball; a ten-second check
  (`20261110-preflight/ball-check-101447`) shows it whole with 35-40 rows to
  spare. So R2 is decided on `ball-02`, the first acquisition with the whole
  ball in view. `ball-01` is kept and scored as a side measurement of what
  the crop costs; it decides nothing. The sitting script's prompt and
  docs/sitting-2.md did say "fully in view" but nothing checked it; the check
  belongs in the script.
- 2026-11-10, second deviation, also before any score. `scanner3d reconstruct`
  on `ball-02` refused it, rightly: a lone ball on a black turntable gives the
  turntable model nothing to seed from ("frames 191 and 192 could not be
  aligned"), the frame-by-frame fallback cannot see the rotation, and readiness
  fails on coverage (0.227 against 0.500), so no poses are written and
  `stage2_score.py ball` has nothing to fuse under. The sitting script and
  docs/sitting-2.md asked for one ball; that was the agent's error. The
  2026-09-24 full turn the product registered (`balls-20ms-a`) had the 12-ball
  touching the cue ball, and the owner asked "is it just one ball or is it both
  again?" before the first run. So: R2 stays on `ball-02` (its measure is
  single-frame fits and needs no poses; they are computed without poses);
  `ball-03`, also a lone ball, is a spare for the same measure; the five
  held-out Stage 2 ball runs are `ball-04` to `ball-08`, taken with the
  12-ball touching the cue ball, and are the ones fused and scored. The
  tolerance, the spread line and the coherence and readiness lines are
  unchanged. (Superseded the same day by the third deviation below: the
  two-ball runs were refused too, and the held-out runs are `ball-06` to
  `ball-10`.)
- 2026-11-10, third deviation, also before any size is read. The two-ball run
  `ball-04` was refused as INCOHERENT (weakest pair 0% within 1.5 mm, offset
  29.8 mm): the turntable model's 60-degree pairs scattered the axis by 10-12
  degrees, it read 821 frames per turn against an image period of 986, and
  the joint solve moved angles by 20.7 degrees RMS without settling. At 155 mm
  the 12-ball is half out of the image for much of the turn; on 2026-09-24, at
  216 mm, most of both balls was in view. `ball-05` is the same setup and is
  expected to fail the same way; both are kept as failed-registration cases.
  The loaded turntable also turns slower: periods 942-953 frames with the
  target, 953-959 with one ball, 984-986 with two. With a small block beside
  the cue ball (owner's choice of object, to be recorded), `ball-06`
  registered: model settled in 2 rounds, axis scatter 0.32 degrees, 956.51
  frames per turn against a period of 957, coherent at 100%, ready. A blind
  run of `stage2_score.py ball` on it (sizes not read; output under
  `ball/blind/`) found the ball with an inlier fraction of 0.994. So the five
  held-out Stage 2 ball runs are `ball-06` to `ball-10`, cue ball with the
  block; R2 stays on `ball-02`. The refusals of `ball-02` and `ball-04` are
  two live cases of criterion 5 (a registration that cannot be trusted says
  so) on captures that were otherwise clean.
- 2026-11-10, **R2 result: keep the correction.** `tools/r2_single_frame.py`
  is the single-frame half of `stage2_score.py ball` without the poses a lone
  ball cannot have (checked blind on `ball-06`: the same fits, median and
  spread as the scorer). On `ball-02`, 25 fits: corrected median 57.310 mm
  (+0.045 mm, +0.078%), inside the 0.15% line (0.086 mm); factory 57.006 mm
  (-0.452%), the same undersize as at 209-221 mm in September (-0.39 to
  -0.49%). So the 2026-09-11 correction (fy x 0.996, depth x 1.0015) holds at
  about 165 mm on unsaturated data and is frozen for Stage 2. Beside it, and
  deciding nothing: the spare `ball-03` reads 57.328 corrected (+0.109%),
  57.049 factory; the cropped `ball-01` reads 57.360 corrected (+0.166%),
  57.115 factory, which would have crossed the line into a refit, so the crop
  costs about 0.05 mm on this measure and the retake was needed. Spread across
  the 25 fits of one capture is 0.20-0.29 mm. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/ball/r2/`.
- 2026-11-10, noted before any target width is read (the first width job is
  still running on the fleet). A check added to the sitting script after
  `ball-01` (fewest clear image rows above the subject) shows the printed
  target's tall end reaching the top edge of the picture in 20-34% of the
  frames of every one of `target-01` to `target-05`, the part of each turn
  when that end is on the far side. The 2026-11-09 recipe captures were the
  same (22-29% on the turns the recipe was frozen on), so this is the frozen
  setup as it stood and not a change in today's; nobody had looked. The widths
  are read at mid-height and the far-side frames are a minority of the views
  of the top, so no effect on X and Y is expected, and the pass lines are
  unchanged. If a width fails, the crop is the first thing to rule out, by
  rescoring without the cropped frames. The ball runs `ball-02` to `ball-10`
  have 6 or more clear rows; only `ball-01` touched the edge.
- 2026-11-10, observed while the scores were pending, nothing changed. Every
  accepted turntable fit today reports `converged: false`: the joint solve
  ends at its 8-step cap with the centre settled (last step 0.00003-0.0002 mm
  against 0.001) and the largest angle step at 0.0003-0.0015 degrees against
  the 0.0001 it is judged by. That limit came from synthetic sweeps, where
  each step is six to eight times smaller than the last; on 2300 real frames
  the largest of 2300 angle steps stops shrinking near 0.001 degrees, which is
  0.002 mm at the target's radius. The poses are coherent and ready, so the
  flag is reporting the limit and not the fit. Left as it is until Stage 2 is
  judged, so the registration under the scores is the one that was frozen;
  then the limit is to be set from real captures (or judged on the median
  step) and the 2026-11-09 and 2026-11-10 turns re-run to confirm the poses do
  not move.
- 2026-11-10, outside the stages, at the owner's request: the 1/18-scale truck
  bed that the vendor's software never registered, on the turntable at the
  frozen recipe (`bed-01`, 2300 frames, 925.5 frames a turn). Not a stage
  exit and nothing is tuned on it. The first reconstruction (fleet, every
  other frame, because 2300 frames of a part this size do not fit one job
  archive) was refused as INCOHERENT, and the cause is the image-period
  finder and not the bed: `coherence.image_period` takes each sampled frame's
  best later match at any lag, and a frame early enough to have a match two
  turns on can prefer it. At every other frame the turn is 462.5 frames, so
  the one-turn revisit falls half a frame out and the two-turn one lands
  exactly; three of the five samples could reach two turns, all three took it
  (lags 926, 926, 925 against 463, 463), the period came out 925 of 1150
  frames, and the model was seeded at half the true rate (axis scatter 8-16
  degrees, centre moving 3-19 mm a round). The coherence check, which samples
  25 frames, read 463 and refused the result, as it should. On all 2300
  frames two of five samples take two turns (1852, 1851) and the median holds
  at 926; one more would flip it, so the frozen recipe's 2.4 turns sits next
  to this, and a capture of 2.5 turns or more is exposed. Left as it is until
  Stage 2 is judged, so the five target runs are scored on one code; then the
  finder is to take the first revisit (the best match near the first later
  frame that beats the neighbour) instead of the best anywhere, with a test
  at a half-integer period and at three turns. The bed's first 1950 frames at
  full rate (2.1 turns, period read as 926) are queued. Evidence:
  `/home/ben/scans/diagnostics/20261110-truck-bed/fleet/`.
- 2026-11-10, the bed at full rate, and the control. The first 1950 frames
  (2.1 turns) through `tools/headless_export.py` on the fleet: period 926,
  the model settled in 2 rounds (axis scatter 0.22 degrees, centre moved 0.05
  mm), neighbours 0.06 mm apart, frames one turn apart 0.06 mm at overlap
  1.00, and the coherence check reads 100% within 1.5 mm on its weakest pair
  (frames 352 and 1277, median offset +0.02 mm). The control, `target-02` at
  every other frame through the same tool, is coherent too (period 475, an
  integer, 100%, +0.01 mm), so skipping frames is not what broke the first
  bed run; the two-turn period was. Neither run wrote a mesh: the export
  refused both at the cloud writer's ceiling (`pointcloud.MAX_POINTS`,
  2,048,000 placed points; 3,866,451 and 2,373,869 here). A subject on which
  no support plane is removed keeps about 2000 points a frame, so the ceiling
  is about 1000 frames, and the frozen recipe's 2300 cannot be exported by
  the window at all; nobody had, because Stage 2 is scored from poses by
  `tools/stage2_score.py`. To be fixed in the tree after Stage 2 is judged
  (thin the written cloud to fit, after registration; the mesh is fused from
  the full frames). Until then `tools/headless_export.py --thin-cloud-to-fit`
  does exactly that, and the bed is queued again with it.
- 2026-11-10, the Stage 2 exit's bad-capture line, written before any of it
  is run. No deliberately bad capture was taken in Sitting 2. Three were bad
  by accident and all three were refused: a lone ball (nothing to register),
  two balls half out of view (INCOHERENT), and the bed reconstructed at half
  its true rate (INCOHERENT). The three kinds the exit names are replayed
  from today's frames through `tools/headless_export.py --thin-cloud-to-fit`
  on the fleet, which is the window's path:
  (a) wrong band: `target-02`, every other frame, band 60-168 mm, where the
  subject's in-band depths run 148 to 212 with a median of 168, so the far
  half of everything is cut;
  (b) too fast: `target-02`, every eighth frame (288 frames, 3.0 degrees a
  frame, the turntable at eight times its speed as far as the frame spacing
  goes; no motion blur, which a real fast turn would add);
  (c) subject moved: frames 0-1149 of `target-02` followed by frames
  1150-2299 of `target-03` under `target-02`'s frame times, every other
  frame: the same part lifted and replaced half-way through one capture.
  Pass, for each: the tool exits 1 (refused, by any gate), or exits 0 with a
  statement in its summary or the export's record that names the fault. A
  mesh written with nothing said is a fail of this line for that kind, and
  the missing check becomes work before Stage 3. One exception is read as a
  pass of a different kind and said so: (b) registering coherently and
  exporting a sound mesh means 3 degrees a frame is not too fast, and the
  replay is repeated at every sixteenth frame.
  (Added before the jobs are submitted: the every-sixteenth-frame replay is
  run in the same job as (b) to save a place in the queue, and both are
  reported whichever way (b) goes.)
- 2026-11-10, **Stage 2 scores: the three measured lines pass on all ten
  acquisitions; the bad-capture line does not, so Stage 2 is not closed.**
  Widths and diameters by `tools/stage2_score.py` on the fleet (targets at
  every other frame, 1150 of 2300; the ball on all 2300), poses from
  `scanner3d reconstruct` at full rate, corrected deprojection:

  | run | X 91.77 | Y 81.74 | run | ball 57.265 |
  |---|---|---|---|---|
  | `target-01` | 91.673 (-0.097) | 81.695 (-0.045) | `ball-06` | 57.278 (+0.013) |
  | `target-02` | 91.725 (-0.045) | 81.728 (-0.012) | `ball-07` | 57.314 (+0.049) |
  | `target-03` | 91.686 (-0.084) | 81.730 (-0.010) | `ball-08` | 57.336 (+0.071) |
  | `target-04` | 91.767 (-0.003) | 81.766 (+0.026) | `ball-09` | 57.321 (+0.056) |
  | `target-05` | 91.843 (+0.073) | 81.811 (+0.071) | `ball-10` | 57.321 (+0.056) |
  | spread | 0.170 of 0.238 | 0.116 of 0.223 | spread | 0.058 of 0.186 |

  (1) Every dimension in tolerance (0.475, 0.445, 0.372). (2) Every spread
  inside half the tolerance. (3) All ten coherent, 99.6-99.9% revisit
  agreement. (4, first half) The tree's readiness said ready on all ten, and
  the target gate's accuracy and orthogonality lines pass on all five, so
  readiness agrees with the score. Without the correction the targets read
  +0.18 to +0.36 mm (inside tolerance, farther out) and `ball-10` reads
  57.706 (+0.441, outside), so R2's decision stands on fused data too.
  Two things seen and not acted on: both target widths rise from the first
  run to the fifth (X +0.170, Y +0.116; the ball does not after its first
  run), which is inside the spread line but reads as a trend, warm-up being
  the first suspect; and `target-01` was scored before the scorer's memory
  fix (`target_gate.local_normals` asked for every point's neighbours at
  once, 15 GiB on a 600k cloud, and now asks in blocks of 20,000: the normals
  are identical, tested, and the peak is 1.3 GiB). Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/`.
- 2026-11-10, the bad-capture replays, read against the line written above.
  (a) Wrong band: **FAIL.** A mesh was written (70,629 vertices), the record
  says ready and coherent (96%), and the mesh is a smear
  (`bad-captures/preview-wrong-band.png`). The turntable model's rounds never
  settled (axis scatter 17.7 degrees, centre still moving 2.2 mm, axis fitted
  along the line of sight) and that is said, but only as `converged: false`,
  which every good fit also carries today because of the joint solve's limit
  (entry above), so nothing a reader could act on names the fault. Why the
  coherence check passed: frames a turn apart get the same pose from a
  one-axis model whatever its axis, so on a turntable fit the image-period
  check tests the rate and nothing else. The model's own card does see it:
  frames 60 degrees apart land 2.49 mm apart here, 2.58 on the bed at half
  rate and 2.43 on (b) at sixteen, against 0.10, 0.10 and 0.14 on the three
  sound fits read today (90 degrees: 2.2-2.8 against 0.31-0.36).
  (b) Too fast: every eighth frame (3.0 degrees a frame) registers, is
  coherent (99%) and writes a sound mesh, so that is not too fast; every
  sixteenth (6.1 degrees) is refused as INCOHERENT. **PASS**, as the
  exception written above.
  (c) Subject moved: **FAIL.** The images repeat for too few sampled frames
  to give a period, so the turntable model is not tried, the frame-by-frame
  chain places 1128 of 1150 frames (22 dropped at the join), the coherence
  check is "not checkable", readiness passes, and a mesh is written
  (310,598 vertices) with the part in it twice (`preview-moved.png`).
  Nothing says so.
  Work before Stage 3, each proved on these three replays and on the ten
  good captures before it is kept: (1) a turntable fit whose rounds did not
  settle is not published as a turntable fit (it is refused, or handed to
  the frame-by-frame chain, where the coherence check means something);
  (2) a check that frames given the same pose hold the same image, the
  converse of the image-period check, which is what a moved subject and a
  doubled surface break and which needs no period; (3) the joint solve's
  limit set from real captures so `converged` carries information; (4) the
  period finder's first-revisit rule; (5) the export's cloud ceiling. No
  pass line changes. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/bad-captures/`.
- 2026-11-10, the truck bed has a mesh. `bed-01`, first 1950 frames, through
  `tools/headless_export.py --thin-cloud-to-fit` on the fleet: 247,961
  vertices and 473,136 faces at 0.45 mm in 153 blocks, readiness ready
  (surface supported 94%, evidence explained 99.5%), coherent 100%. Floor
  ribs, wheel arches, rails and the tailgate end are sharp in the preview;
  the turntable disc under it is in the mesh too, because no support plane
  is removed from a subject that fills the picture, and there are loose
  specks around it. No dimension of the bed has been checked against a
  caliper. Mesh, record, poses and preview:
  `/home/ben/scans/diagnostics/20261110-truck-bed/fleet/bed-01-mesh/`.
- 2026-11-10, the first of the two missing checks, written before its code.
  Rule: a turntable fit is refused as a turntable fit
  (`TurntableUnusable`, so every caller hands the capture to the
  frame-by-frame chain, as it already does for a seed that finds no circle)
  when its own card shows frames 60 degrees apart landing more than 0.75 mm
  apart (median point-to-plane distance, the card's existing measure). Basis:
  every turntable fit logged under `/home/ben/scans` was read. Sound fits
  (today's ten, the bed at full rate, the two controls, the September
  captures): 0.06 to 0.23 mm at 60 degrees. Fits known to be wrong (the bed
  at half rate, the wrong band, every sixteenth frame, the two-ball run
  `ball-04`): 2.43 to 2.58. The limit is the geometric mean of 0.23 and 2.43.
  The 90 degree lag is not used: sound target fits read up to 0.54 there at
  47% overlap, so it separates less. Whether the rounds settled is not used
  either: four September fits did not settle and were sound (0.22-0.23).
  The 60 degree lag is where a one-axis model is not right by construction,
  which the one-turn lag is. Pass: (1) by the recorded cards, none of the
  sound fits above is refused (arithmetic on numbers already on disk, no
  re-run); (2) the wrong-band replay no longer writes a mesh from the
  turntable model: it is refused, or the chain's result is refused, or the
  chain writes a mesh that the preview shows to be sound; (3) the turntable,
  coherence and export tests pass on the fleet with a new test of the rule.
  A smear published by the chain instead is a fail of (2) and goes to the
  second check.
- 2026-11-10, the second missing check, written before its code. The
  coherence check asks whether frames with the same image got the same pose;
  the converse is not asked anywhere: whether frames given the same pose hold
  the same image. A subject moved part-way, or a surface fused twice, breaks
  the second and not the first (the image never repeats, so the first has
  nothing to say and reports "not checkable"). Rule, inside
  `check_coherence` so that every caller gets it: for 25 frames spread over
  the sweep, the later frame whose pose has left (more than 30 degrees of
  rotation away) and come back nearest (within 5 degrees) is projected into
  the sampled frame exactly as an image-matched revisit is, and judged by
  the same line with no new number: the weakest pair needs 75% of its points
  within 1.5 mm. A failure refuses publication as an incoherent registration
  does. A sweep where no pose comes back is not judged by it. Captures
  scanned in pieces are left out for now (frames of different pieces share
  the object and not the table under it). Pass: (1) the moved-subject replay
  is refused; (2) the sound replays (`target-02` at every other and every
  eighth frame) and the bed at full rate are not, and the ten Stage 2
  captures are not when re-checked from their recorded poses; (3) the
  coherence, turntable, export, CLI and window reconstruct tests pass on the
  fleet with new tests of the rule. If (1) fails because the share of
  disagreeing points is under a quarter (the table agrees, the part does
  not), the rule as written is not enough and that is reported, not tuned.
- 2026-11-10, the period finder's first-revisit rule, written before its
  code. Fault: `image_period` takes, for each sampled frame, the best match
  among ALL later frames. A sweep of more than two turns holds two revisits
  of an early frame, and the second can match better than the first: on the
  bed at every other frame the turn is 462.5 frames, so the one-turn match is
  half a frame off and the two-turn match (925) is exact, and the finder read
  two turns for one (refused INCOHERENT, the capture was sound). Survey
  before the rule, on 17 sequences (the ten Stage 2 captures, `ball-01`,
  `ball-04`, the bed at full rate and every other frame, `target-02` at
  every 2nd, 8th and 16th frame), eight sampled frames each, the match score
  at every lag: scores dip below the neighbour's only at whole turns (one
  to three frames wide), with no dip anywhere else, the rectangular target's
  half turn included; at FULL rate the global best is already the two-turn
  match for one or two samples of eight in eleven of thirteen captures, so the
  frozen recipe was passing on the median alone. Rule: for each sampled
  frame, the first later frame (at least the minimum lag away) that matches
  better than the frame's own neighbour starts the revisit, and the best
  match within the minimum lag after it is the revisit; a sample with no
  such frame keeps its global best and stays not credible, as now. No new
  number. Pass: (1) on the survey's 17 sequences the rule's pick is the
  one-turn dip for at least seven samples of eight, and the bed at every
  other frame reads 462 or 463 (the survey applied the rule as it scored,
  so this one was read before it was written: it is the basis, and the
  lines that follow are the test); (2) the bed at every other frame, through
  the headless tool on the fleet, is no longer refused and registers
  coherently, and `target-02` at every other frame still does; (3) the
  period the new rule reads on each of the ten Stage 2 captures is within
  two frames of the one recorded in its reconstruct log, so their seeds do
  not move; (4) new tests at a half-integer period and at three turns pass
  on the fleet with the coherence and turntable tests.
- 2026-11-10, the export's cloud ceiling, written before its code. Fault:
  the export writes the placed registration clouds as one point cloud and
  refuses past the writer's 2,048,000 points. At about 2000 points a frame
  that is about 1000 frames, so the window cannot export a capture taken
  under the frozen recipe (2300 frames) whenever the subject fills the
  picture (the bed, 1950 frames: 3,866,451 points, refused). The headless
  tool got an opt-in flag for it on the fleet; the window has nothing. Rule,
  in `export_reconstruction` so that every caller gets it: when the placed
  points pass the ceiling, the WRITTEN cloud keeps every n-th point of each
  frame, the same share of every frame, down to the ceiling. Nothing else
  changes: the extent, the readiness gates and the fusion read the full
  clouds and the full frames, as now. The cloud file's own provenance and
  the record say what was thinned, from how many points to how many. The
  ceiling itself is not raised. The tool's flag goes. Pass: (1) the bed at
  full rate (1950 frames) exports through the headless tool with no flag,
  ready, with a cloud of at most 2,048,000 points and a record that names
  the thinning; (2) a capture under the ceiling is written exactly as
  before: the existing export tests pass with one change, the test that
  asserted the refusal; (3) by a new test, an export thinned by a lowered
  ceiling has the same mesh, vertex for vertex, as the same export
  unthinned; (4) the export, tool and window export tests pass on the fleet.
- 2026-11-10, the joint solve's angle limit, written before its change.
  Fault: `converged` on a turntable fit is false for every real capture,
  sound or not, so it says nothing. The joint solve calls itself converged
  when a step at the last gate moves no angle by more than 0.0001 degrees
  and the centre by no more than 0.001 mm; those were set on synthetic
  sweeps, whose steps shrink six to eight times each. Every joint solve
  logged under `/home/ben/scans` with its last step on record was read:
  the eleven sound fits (the ten Stage 2 captures and the bed at full rate)
  end with the centre moving 0.0000 to 0.0002 mm (inside its limit) and the
  angles 0.0003 to 0.0024 degrees (3 to 24 times over theirs), halving each
  step; the three wrong fits (`ball-04`, the bed at half rate, the wrong
  band) end at 0.41 to 3.96 degrees and 0.019 to 1.19 mm. Change: the angle
  limit becomes 0.01 degrees, set by what it moves and not by the gap: 0.01
  degrees turns a point 60 mm from the axis by 0.010 mm, a twentieth of the
  0.2 mm tolerance, and with steps halving about as much again is left. It
  is 4 times the worst sound fit and a fortieth of the best wrong one. The
  centre limit stays. The limit is only a label: the solve takes all eight
  steps either way (the early stop is off), so no pose can change. Pass:
  (1) by the logged last steps, the eleven sound fits read converged and
  the three wrong ones do not (arithmetic on numbers on disk); (2)
  `target-02` at every other frame, run on the fleet before and after,
  returns the same poses to the last digit; (3) the turntable tests pass on
  the fleet, the test of a start too far out moved from 10 mm (which now
  settles inside the limit, 0.002 degrees) to 25 mm (3.1 degrees).
- 2026-11-10, a consequence of the second check, noted before Stage 3 and
  not measured. The pose-matched check runs on every capture that is not
  scanned in pieces, so a hand-held pass in one piece gets it too. Hand-held
  poses are known to drift by millimetres (docs/tracking.md), and a pass that
  comes back to a view after drifting will now be refused where it used to
  be published with the surface in it twice. That is the check doing what it
  is for, but how often it refuses the hand-held captures on disk is unknown,
  and the owner's rule for hand-held is to drop what cannot be placed and
  keep the rest, not to refuse the scan. Stage 3 starts by replaying the
  hand-held captures through it and counting; if it refuses sound-looking
  passes, the remedy to try first is dropping the frames of the stretch that
  disagrees, not loosening the line.
- 2026-11-10, the first check's result: PASS on its three lines. (1) By the
  recorded cards every sound fit reads 0.06 to 0.23 mm at 60 degrees, under
  0.75. (2) The wrong-band replay (`target-02`, every other frame, band
  60-168) on the fleet: the turntable fit is refused ("frames 60 degrees
  apart (79 frames) land 2.49 mm apart"), the frame-by-frame chain places
  all 1150 frames, and the coherence check then refuses the chain's result
  (weakest image-matched pair 3% within 1.5 mm, frames 48 and 523). No mesh
  is written, where one of 70,629 vertices was. (3) 161 passed, 1 skipped
  (the turntable, coherence, tool, CLI and window reconstruct and export
  tests). The run took 997 s, the chain most of it. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/checks/gate1/`.
- 2026-11-10, the period rule on the fleet, and what it changes in the
  bad-capture record. Pass line (2), first half: the bed at every other frame
  (1150 frames) is no longer refused. Period 463, turntable model settled in
  2 rounds, coherent (weakest image-matched pair 99.8%, weakest pose-matched
  pair 99.8% of 15), 60 degrees 0.18 mm, mesh 243,535 vertices, ribs and
  arches sharp in the preview. Its placed clouds held 2,269,384 points and
  the export thinned the written cloud to 2,047,406 by itself, which is the
  cloud-ceiling change working with no flag. 163 passed, 1 skipped (the
  turntable, coherence, tool and export tests with the new ones). Pass lines
  (1) and (3) were read locally: the ten Stage 2 captures read within one
  frame of their recorded periods (`checks/period-recheck-new-rule.txt`).
  Not expected: `target-02` at every sixteenth frame, which the bad-capture
  record above calls refused, now registers (period 59 where the old finder
  read 119, two turns for one), is coherent (99.1%, pose-matched 99.3%),
  reads 0.10 mm at 60 degrees and writes a sound-looking mesh (151,194
  vertices, `checks/fix-c/preview-x16.png`). So that refusal was the period
  finder's fault and not the speed, and the 2.43 mm quoted for it in the
  first check's basis was a fit at half the true rate: a wrong fit, as the
  basis used it, but wrong for that reason. By the exception written in the
  bad-capture line, 6.1 degrees a frame is then not too fast either, and the
  replay is repeated, written here before it is run: `target-02` at every
  32nd frame (72 frames, 12 degrees a frame) and every 64th (36 frames, 24
  degrees, under the period finder's 20-frame minimum lag, so no turntable
  model is expected). Pass for each, as the line has it: refused, or a mesh
  with the fault named, or sound. Sound is judged this time by numbers and
  not by a preview alone: against the full-rate poses of the same frames
  (`target-02/poses.json`), both taken relative to their first frame, a
  point 170 mm in front of the camera lands within 0.5 mm at the median and
  1.5 mm at the worst (the coherence check's own tolerance). The every
  sixteenth and every eighth replays are held to the same numbers.
  Evidence: `/home/ben/scans/diagnostics/20261110-stage2/fleet/checks/fix-c/`.
- 2026-11-10, the cloud ceiling's result: PASS on its four lines, and two
  lines of other changes read from the same run. The bed at full rate (1950
  frames) through the headless tool with no flag, on the tree with all five
  changes: exported, ready, the written cloud 2,047,034 points of 3,866,451
  placed, the record's `point_cloud_thinning` and the cloud's own provenance
  both saying so. The mesh is the earlier one line for line (247,961
  vertices, 473,136 faces; the two OBJ files differ only in the header
  comment that now names the thinning), and all 1950 poses equal the earlier
  run's to the last digit, so neither the period rule nor the joint limit
  moved a pose (the joint limit's line (2), on the bed; `target-02` at every
  other frame follows). The joint solve now reads "converged at step 7" on
  it (last step 0.0024 degrees, 0.00004 mm), as it does on the bed at every
  other frame (0.0017) and `target-02` at every sixteenth (0.0018). The
  pose-matched check does not refuse it: 13 pairs, the weakest 99.7% (the
  second check's line (2) for the bed). The bed at every other frame gives
  the full-rate poses back: a point 170 mm in front of the camera lands
  0.028 mm away at the median and 0.096 mm at the worst over the 975 frames
  the two share. Lines (2) to (4): the export, tool and window export tests
  passed in the run recorded above (163), with the new test that a thinned
  export has the unthinned mesh vertex for vertex. Evidence:
  `/home/ben/scans/diagnostics/20261110-truck-bed/fleet/bed-01-full-no-flag/`.
- 2026-11-10, the faster replays, read against the lines written before
  them. Against the full-rate poses of the same frames (a point 170 mm in
  front of the camera; lines: 0.5 mm at the median, 1.5 mm at the worst):
  every sixteenth frame (6.1 degrees a frame) 0.030 and 0.137 mm, sound;
  every 32nd (12.1 degrees, 72 frames) 0.033 and 0.125 mm, sound, coherent
  (99.6% image-matched and pose-matched), 0.11 mm at 60 degrees, mesh
  143,021 vertices; every 64th (24 degrees, 36 frames) **refused**: the
  period finder cannot hold a 14.8-frame turn under its 20-frame minimum lag
  and reads 25, the turntable fit made from that is refused by the first
  check (2.28 mm at 60 degrees), the chain places 29 frames and drops 7, and
  the coherence check refuses what it placed (image-matched 0%,
  pose-matched 5%; its poses are 75 mm from the full-rate ones at the
  median). So for frame spacing alone the registration holds to 12 degrees a
  frame and what is past it is refused: (b) of the bad-capture line passes,
  by refusal at 24 degrees and soundness below. A real fast turn adds motion
  blur, which no replay has. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/checks/fix-d/`.
- 2026-11-10, the second check's result: PASS on its three lines. On the
  fleet, through the headless tool with both checks in the tree: (1) the
  moved-subject replay is **refused**. No period, so no turntable model; the
  chain places 1128 of 1150 frames as before; the image-matched check has
  nothing to compare, as before; the pose-matched check finds 14 pairs and
  the weakest holds 13% of its points within 1.5 mm (frames 235 and 722,
  median offset 5.85 mm). The refusal says "Frames that were given the same
  pose hold depth images that disagree" and "The subject moved during the
  capture, or the registration put two views of it in one place", with the
  advice to capture again without touching the subject or to scan in
  pieces. No mesh, where one of 310,598 vertices with the part in it twice
  was. (2) The sound replays are not refused: `target-02` at every other
  frame (pose-matched weakest 99.7% of 15 pairs) and every eighth (99.8%),
  the bed at full rate (99.7% of 13, entry above), and the ten Stage 2
  captures from their recorded poses (99.6 to 100%, 15 pairs each, read
  locally before the fleet run, `checks/pose_recheck.py`). (3) 165 passed, 1
  skipped. The wrong-band replay is refused on both counts in the same run
  (the first check, then image-matched 3% and pose-matched 2% on the
  chain's result). Against the full-rate poses, every other frame lands
  0.017 mm at the median and 0.094 at the worst, every eighth 0.020 and
  0.113. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/checks/pose-a/`.
- 2026-11-10, the full suite, once, with the five changes in the tree (the
  owner's rule: targeted tests while developing, the whole suite when the
  work is done). On the fleet (heavy, 1903 s): 5560 passed, 45 skipped (the
  USB nodes, the Tk display and fixtures the guest does not have), ruff
  check and ruff format clean, mypy clean on `src`. Nothing failed, so
  nothing was fixed after it. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/checks/full-suite.log`
  and `full-suite.receipt.json` beside it.
- 2026-11-10, Stage 3's first count, written before it is run (it is run
  only once Stage 2 is recorded as met). What: the 51 saved application
  captures of the 2026-09-24 replay (12,277 frames; none scanned in pieces),
  each through the window's registration (the turntable model, else the
  frame-by-frame chain) and both coherence checks, with the 60-300 band they
  were captured under, on the fleet, with no export. Every one of them is
  outside the range and at 20 ms, so this is a count of what the new check
  does to them and **nothing is tuned on it**. Counted per capture: turntable
  or chain, frames placed and dropped, the image-matched verdict, the
  pose-matched verdict with its pairs. New refusals are captures the
  pose-matched check refuses and the image-matched check does not (those are
  the ones the window used to publish, readiness allowing). Recorded per
  pose-matched pair, for telling a real refusal from a false one: how far
  apart the two cameras stand in the model (the check pairs frames by
  rotation alone, within 5 degrees; on a turntable the same rotation is the
  same place, in the hand it need not be), the rotation between them, and
  the share within 1.5 mm. What each outcome means, fixed now:
  (1) no new refusals: the check stays as it is for a hand-held pass in one
  piece; (2) new refusals whose refused pairs have the cameras in the same
  place: the surface really is in the model twice by more than 1.5 mm, the
  refusal is right, and the work is Stage 3's first item (drift of accepted
  poses) with the owner's rule as the remedy, dropping the stretch that
  disagrees and keeping the rest; (3) new refusals whose refused pairs have
  the cameras standing apart while pairs with the cameras together agree:
  the pair rule is comparing views that are not the same view (one hides
  from the other what it sees past an edge), and it gets a position
  condition, set from geometry and not from this bank, written down with its
  own lines first, one of which is that no turntable result recorded above
  changes. No outcome loosens the 1.5 mm / 75% line.
- 2026-11-10, the last two open lines, and the bad captures once more on the
  final tree (all five changes; fleet, heavy, 2753 s). `target-02` at every
  other frame: registered by the turntable model (period 475, 3 rounds),
  coherent (image-matched 99.8% of 25 pairs, pose-matched 99.7% of 15),
  exported (170,161 vertices, the cloud thinned 2,373,869 to 2,047,440), so
  the period rule's line (2) holds on it as on the bed. Its 1150 poses equal
  the run before the joint limit changed to the last digit (1150 of 1150
  entries identical, as are the 288 of every eighth frame), and the solve
  now reads "converged at step 7" (last step 0.0012 degrees): the joint
  limit's line (2). **Both PASS; all five changes have met every line
  written for them.** The moved subject is refused (pose-matched, 13% in the
  weakest of 14 pairs, frames 235 and 722), the wrong band is refused (the
  first check at 2.49 mm, then both coherence checks on the chain's result,
  3% and 2%), every eighth frame is exported coherent. Evidence:
  `/home/ben/scans/diagnostics/20261110-stage2/fleet/checks/fix-a/`.
- 2026-11-10, **Stage 2's exit is met.** No pass line was changed. On all ten
  acquisitions (five of the ball, five of the target, lifted and replaced):
  every dimension in tolerance (ball 57.278 to 57.336 against 57.265 within
  0.372; target X 91.673 to 91.843 against 91.77 within 0.475, Y 81.695 to
  81.811 against 81.74 within 0.445); the spread across each five inside
  half the tolerance; registration coherent by the image period (99.6 to
  99.9%) and, since today, by the pose-matched check as well (99.6 to
  100%); the readiness verdict agreeing with the score. The deliberately bad
  captures: wrong band refused; subject moved refused; too fast refused at
  24 degrees a frame and sound by numbers at 3, 6, 12 degrees a frame
  (0.02 to 0.03 mm at the median from the full-rate poses). Two of the
  three came out as a mesh with no warning when first replayed; that was the
  failure the line exists to find, and the two checks, the period rule, the
  cloud ceiling and the joint limit above are what it cost. What the line
  does not cover: every "too fast" is a replay with frames left out, so
  motion blur at a real fast turn is untested, and the bad captures are one
  of each. Stage 3 may start.
- 2026-11-10, the truck bed against the owner's calipers (outside the
  stages; the owner gave two numbers and said exact ones are hard on its
  curves). The mesh was put in the bed's own frame (the floor plane, the
  long axis) and read with `checks/measure.py`. **Inside width at the top,
  100 mm by calipers:** the mesh reads 99.66 to 100.12 mm at ten stations
  along 90 mm of the bed, 1.5 to 7 mm below the rail top (median 99.8 to
  99.9), so -0.1 to -0.3 mm against a 0.5 mm tolerance: inside. It also
  shows the taper the owner named (99.4 to 99.6 mm near the floor). **Height
  at the rear, 42 mm by calipers: not checked.** No pair of surfaces in the
  mesh is 42 mm apart at the rear: the rear posts stand about 36 mm above
  the rear deck, the rails 19.7 to 20.6 mm above the floor, and the left
  side is seen down to about 48 mm below the rail. The scanner looked from
  above, so the underside is not in the mesh, and a height taken to the
  bottom of the bed cannot be read from it; which two points the jaws were
  on is the owner's to say. One correction to the entry above: the round
  flat area taken for the turntable disc is the bed's own lower rear deck
  (parallel to the floor within 0.5 degrees, 11.4 mm below it); the disc is
  not in the mesh, and the bed sat 3.9 degrees off square to the turntable
  axis. Evidence: `/home/ben/scans/diagnostics/20261110-truck-bed/checks/`.
- 2026-11-10, Stage 3's first count, read against what was written before
  it: **outcome (2), the check stays as it is, and no false refusal was
  found.** All 51 captures ran (five fleet jobs, 12,277 frames read). What
  the bank is: 22 of the 51 repeat and register with the turntable model, so
  they are turntable captures, not hand-held ones; 29 are registered frame
  by frame. The pose-matched check had pairs to compare on 28 captures (all
  22 turntable ones, 6 of the 29 others) and refuses 6. Three of the 6 the
  image-matched check refuses too. **Three are new refusals:**
  `20260827-212323` (one pair, 10% within 1.5 mm, median offset +2.66 mm),
  `20260828-105933` (two pairs, 5% and 6%, offsets +6.95 and -6.95 mm, after
  47 of 176 frames were dropped) and `20260906-165225` (a turntable capture:
  18 pairs at 97% or better, one at 53%, frames 74 and 239, cameras 2.2 mm
  and 0.6 degrees apart; the two depth images themselves differ by
  millimetres over parts of the picture, so the model gave one pose to two
  different views, and the 25 image-matched samples had missed it). Is the
  rotation-only pairing comparing views that are not the same view? In the
  two hand-held refusals the cameras stand 13 to 26 mm apart, but 15 pairs
  in two other captures (`20260831-215029`, `20260904-120602`) stand 11 to
  48 mm apart and agree at 92 to 99% with median offsets of 0.00 to 0.03 mm.
  So standing apart does not make a pair disagree, the refused pairs are off
  by 2.7 and 7 mm, and outcome (3) is not what happened: no position
  condition is added. What the count shows beyond its lines: 21 of the 29
  frame-by-frame captures never come back to an earlier view, so **neither
  check says anything about them** and they stay "not checkable", as before.
  A hand-held pass is only checked if it revisits; Sitting 3's captures end
  over the surface they started on, which gives the check its pairs. Drift
  in the refused passes is Stage 3's first item, with the owner's rule as
  the remedy (drop the stretch that disagrees, keep the rest). Evidence:
  `/home/ben/scans/diagnostics/20261110-stage3/count/` (`hh-count.txt` is
  the table).
- 2026-11-10, the speed readout at 9 frames a second, settled from results
  already on disk (no new run). The question from 2026-11-09 was whether
  `pipeline.travel_verdict` (good between 1.95 and 5.85 of surface travel a
  frame) misleads at 9 frames a second. For the frame-by-frame chain it does
  not: the quantity is per frame, and R6 step 2a showed why on 9 fps frames,
  the worst error partway through a turn growing as the spacing shrinks
  (2.5, 3.3, 3.7, 5.5 degrees at 2.1, 1.1, 0.5 and 0.3 mm a frame). Too
  close is a real fault of a chain that does not revisit, at any rate.
  Sitting 3's scripted 2-3 cm/s is 2.2 to 3.3 mm a frame at 9.04 fps, so the
  readout reads GOOD at the scripted speed and TOO SLOW under about
  1.8 cm/s, which is the right instruction. Decision (agent, the owner may
  override): the band and the readout stay as they are for Sitting 3, and
  the sitting script says what the readout should show. What stays wrong
  and is left: on the turntable recipe (104 s a lap, about 0.3 mm a frame)
  the window says ROTATION TOO SLOW although the turntable model registers
  it; that readout was drawn for the chain. It misleads nobody in Stage 3
  (the turntable is stopped) and is a wording fix for when the window is
  next used for a turntable capture.
- 2026-11-10, the drift tool for Stage 3 (`tools/drift_against_truth.py`), its
  method and its lines, **written before it has read a frame**. The stage
  places each hand-held frame against the known shape so that drift is read
  in millimetres. *The truth.* For the target it is the CAD mesh
  (`reference/targets/reconstruction_v1`, sampled about every 0.25 mm, with
  the print's predeclared axis scales), not a Stage 2 mesh as the stage text
  has it: Stage 2 measured the print within 0.1 mm of it, it has exact
  normals and no noise, and it does not hold the turntable. If line (a)
  fails on the print's own shape, the truth becomes a Stage 2 acquisition's
  fused surface, with the same lines. For the ball it is the ball: a sphere
  fitted to each frame at the known diameter; its centre, carried through
  the frame's pose, should stay in one place (a sphere says nothing about
  rotation, so the ball reads position only). *The measurement, target.*
  Each frame is deprojected as reconstruct deprojects it (metric correction,
  band 60-250), thinned to 8000 points, and fitted to the truth on its own,
  point to plane, at correspondence widths of 6, 3 and 1.5 mm, using only
  truth that faces the camera and leaving out returns within 1 mm of the
  base plane (the table). It starts from the frame before it, carried by the
  recorded motion between the two, or from the CAD placed on the fused cloud
  when that fails. A frame is **measurable** when at least 300 points match
  at no more than 1.0 mm rms, and its weakest direction is held: the
  smallest eigenvalue of the normalised normal matrix at least 0.02, and the
  standard error in that direction (residual over the root of points times
  eigenvalue) no more than 0.15 mm. Other frames are counted and not scored.
  The error of a frame is how far its recorded pose puts the centre of the
  surface it saw from where the fit puts it, after one rigid alignment of
  the whole capture to the truth: the **overall** alignment (least squares
  over the measurable frames, refitted without frames past three times the
  median) says whether the poses agree with each other, the **from the
  start** alignment (the first 20 measurable frames) says how far they have
  wandered. The rotation between the two poses is reported beside it.
  *Lines, on Stage 2 captures at every other frame, fleet.*
  (a) Floor, target: `target-02` and `target-03` under the turntable poses
  that passed Stage 2: at least 75% of frames measurable; overall error at
  the median no more than 0.30 mm and at the 95th percentile no more than
  0.75 mm (half the coherence line), on each.
  (b) A known error comes back: `target-02` with the frames at positions
  400-499 displaced by 2.0 mm along the camera's x and 1.0 degree about the
  camera's y through the point 170 mm ahead: on those frames the reported
  error is within 0.25 mm of the displacement put in (at the median) and
  the rotation within 0.15 degrees of 1.0; on the others the error differs
  from (a) by no more than 0.1 mm at the 95th percentile.
  (c) A bad registration reads bad: the wrong-band chain poses of
  `target-02` and the moved-subject poses of `moved-01` (both refused by the
  coherence checks) each read more than 1.5 mm at the 95th percentile.
  (d) Floor, ball: `ball-10` under its Stage 2 poses: at least 75% of
  frames give a sphere; the centre's distance from its median position no
  more than 0.30 mm at the median and 0.75 mm at the 95th percentile.
  (e) A known error comes back, ball: `ball-10` with positions 400-499
  moved 2.0 mm along the camera's x: those frames read within 0.25 mm of
  2.0 at the median.
  A floor that fails is not papered over by widening it: the cause is found
  first (the print against the CAD, the turntable poses, or the tool), and
  the tool is not used to judge a hand-held capture until (a) to (e) hold.
- 2026-11-10, the pose-matched check inside pieces: the change and its lines,
  written before it. The check is switched off for any capture in more than
  one piece, because pieces share the object and not the table under it. A
  tracking loss that recovers starts a new piece, so one loss in a hand-held
  pass switches the check off for the whole pass, and Sitting 3's captures
  10 and 11 (Pause, turn, Resume) have it off by design. Inside a piece
  nothing was moved, so the reason only holds for a pair that straddles two
  pieces. Change: the pairs are taken inside a piece and never across two.
  Lines: (1) a capture in one piece gets exactly the pairs it got before;
  (2) two pieces with the subject moved between them, each sound in itself:
  the check runs, finds its pairs inside the pieces and none across, and is
  coherent; (3) the subject moved inside one of two pieces: refused;
  (4) nothing recorded above changes, because no capture scored so far is in
  pieces (the 51-capture count met none). The 1.5 mm / 75% line is the same.
- 2026-11-10, found while preparing Sitting 3: the window would have run it
  at 4.5 frames a second. The window takes its frame time from `[captures]
  depth_frame_time_ms` and the owner's config file had no such line, so the
  window was still on the power-on 20 ms (the sweep was given
  `--frame-time-ms 10` by the sitting script each time). The frozen recipe
  says to set it once for the window and the sweep (capture-guide.md), so it
  is set: `scanner3d config --set-depth-frame-time 10` on 2026-11-10
  (`--unset-depth-frame-time` undoes it; the file as it was is kept with the
  session's notes). Decision by the agent from the frozen recipe; the owner
  may override. The window's path to the scanner is the same exposure session
  the sweep uses, live at 10/10 since 2026-11-09, but the window itself has
  only driven it against a fake scanner, so Sitting 3's first capture stays a
  frame-rate check, read with the capture's frame times.
- 2026-11-10, the drift tool's first reading (fleet job `drift-1`, core,
  549 s; evidence `20261110-stage3/drift/drift-1`), and what is done about
  the line it fails, **written before the next run is read**.
  (a) **fails on the share, passes on the error.** `target-02`: 791 of 1150
  frames measurable (69%), overall median 0.085 mm, 95th percentile 0.186,
  worst 0.213; `target-03`: 736 of 1150 (64%), 0.113 / 0.201 / 0.240. The
  line asks for 75%. Every frame is placed (rms 0.07 mm at the median, about
  7200 points matched), and every frame that is not measurable fails on the
  eigenvalue alone (359 and 414 frames under 0.02; the standard error is
  never over 0.03 mm against its 0.15). They come in runs of 40 to 60 frames
  that recur every half turn and every turn, so they are views of the print
  (most likely square on to a side, where little surface stops it sliding
  sideways), not a fault in the capture. The fallback written for (a) does
  not apply: it is for the print's shape disagreeing with the CAD, and a
  fused surface has the same views.
  (b) passes on `target-02`: the 56 measurable displaced frames read
  1.98 mm against 2.02 put in and 1.02 degrees against 1.0; the other 735
  differ from (a) by 0.007 mm at the 95th percentile.
  (c), first half, passes: the wrong-band chain poses read 17.8 mm at the
  median and 23.9 at the 95th percentile.
  Two of the tool's 13 tests failed, both the test's own mistake: the
  synthetic ball sat on the optical axis, which the factory record puts
  42 pixels from the image's left edge, so three of eight views cropped it
  and gave no sphere. The ball is moved to the middle of the image.
  *What is not known* is whether the 0.02 gate is right, that is whether the
  fits it leaves out are in fact wrong. It was a guess written before any
  frame; nothing has tested it. *The test, lines first.* The tool reports,
  beside the scored frames and never in the alignment or the score, the
  error of each placed frame the gate leaves out, and the direction it is
  weakest in. Read on `target-02` and `target-03` under the same poses, and
  on `target-02` with positions 340-520 displaced as in (b) (the stretch
  holds two whole runs), in three bins of eigenvalue: 0.01-0.02, 0.005-0.01,
  under 0.005. A bin is **sound** when, on both captures, its frames read no
  more than 0.30 mm at the median and 0.75 at the 95th percentile (line (a)'s
  own numbers), and its displaced frames read within 0.25 mm and 0.15
  degrees of what was put in, at the median. The gate moves down to the
  lowest edge for which that bin and every bin above it is sound, and no
  further. Lines (a) and (b) are then read as written, 75% included, on
  captures the tool has not seen: (a) on `target-01`, `target-04` and
  `target-05`, (b) on `target-04`. If the 0.01-0.02 bin is not sound the
  gate stays, 64-69% is what the print gives from a turntable, and the
  question of the share comes back here before anything else changes. The
  0.30 / 0.75 mm, the 0.25 mm and the 1.5 mm lines do not move either way.
- 2026-11-10, the drift tool's second reading (fleet jobs `drift-2` and
  `drift-3`, evidence beside the first), the gate test's answer, and what
  the tool may be used for.
  (c), second half, passes: the moved-subject poses of `moved-01` read
  8.6 mm at the median and 52 mm at the 95th percentile.
  (d) **fails on the share, passes on the error**: 840 of 1150 `ball-10`
  frames give a sphere (73% against 75%); the centre stays within 0.16 mm
  of its place at the median, 0.24 at the 95th percentile, worst 0.27. The
  frames with no sphere are one run of about 110 positions in each turn
  (155-264, 631-740, 1109 on): the stretch where the companion block
  crosses the ball in the image and no disc is left to find.
  (e) passes: 2.0 mm put in reads 2.17 at the median.
  The targeted tests pass on the fleet (128, one skipped), the two ball
  tests among them.
  *The gate test.* Frames the gate leaves out, undisplaced, in millimetres
  (median / 95th percentile / worst):

  | Eigenvalue | `target-02` | `target-03` |
  | --- | --- | --- |
  | 0.02 and up (scored) | 0.085 / 0.186 / 0.213 (791) | 0.113 / 0.201 / 0.240 (736) |
  | 0.01-0.02 | 0.075 / 0.160 / 0.182 (231) | 0.110 / 0.147 / 0.158 (260) |
  | 0.005-0.01 | 0.111 / 0.161 / 0.192 (85) | 0.130 / 0.157 / 0.200 (115) |
  | under 0.005 | 0.127 / 0.177 / 0.246 (43) | 0.100 / 0.238 / 0.243 (39) |

  Every bin is inside 0.30 / 0.75 on both captures, and the weakest
  direction is a slide in the plane of the table, as guessed. Displaced
  (`target-02`, 340-520), read minus put in at the median: +0.01, -0.09 and
  +0.12 mm in the three bins, inside 0.25. The rotation read 0.81, 0.92 and
  1.00 degrees against 1.0: **the 0.01-0.02 bin misses the 0.15-degree part
  of the rule by 0.04**. By the rule as it was written the bin is not
  sound, so **the gate stays at 0.02**.
  That miss is not the gate's doing, and the record says so rather than
  using it: the scored frames at positions 340-352 (eigenvalue 0.02-0.05)
  read 0.74-0.79 degrees too. Over positions 336-372 of `target-02` the
  turntable pose and the single-frame fit disagree by 0.25-0.28 degrees
  whatever the eigenvalue (0.12 elsewhere), in the direction opposite to the
  turn put in, and that stretch is where most of the bin's displaced frames
  lie. The clause was badly made: a frame's fit is the same displaced or
  not, so its displaced reading can say nothing its undisplaced reading has
  not. No second rule is written to get the answer the first did not give.
  *The share, which comes back here.* Lines (a) and (d) are met on error
  and not on the share (69%, 64%, 73% against 75%), and they are recorded as
  that; 75% is not re-set lower. Both causes are found and both are the
  object's views, not the capture, the poses or the tool: the print side on,
  the block crossing the ball. How many frames of a turntable capture can be
  read says little about a hand-held one, whose views are its own.
  **Decision (agent; the owner may override):** the tool is used on
  hand-held captures with what was shown and no more. Its verdict on a
  capture covers the frames it read; it states the share it read and the
  longest stretch it did not, and such a stretch is called unread, never
  sound. A frame the gate leaves out is shown with its reading beside the
  others and counts in no score; on these two captures the frames left out
  read no more than 0.25 mm under sound poses, as the scored ones did, which
  is how far such a reading is to be trusted. This replaces "not used until (a) to (e) hold" for the share
  alone: the 0.30 / 0.75 mm floors, the known error coming back and bad
  registrations reading bad all hold.
- 2026-11-10, the drift tool, the pose-matched check inside pieces and the
  scorer's reading of captures in pieces are complete: the full suite on the
  fleet passes (5581 passed, 45 skipped, 1903 s; ruff, format and mypy
  clean; `20261110-stage3/drift/full-suite.log`). The pieces lines (1) to
  (3) hold in the tests written for them; (4) holds by construction. The
  tool's report now names the longest stretch it did not read.
- 2026-11-10, the bank read in millimetres, **written before it is run**.
  What: `tools/drift_against_truth.py target` on all 51 saved captures,
  every frame, under the poses the first count registered (band 60-300, as
  the count used). Why: "drift of accepted poses" is Stage 3's first item
  and has only ever been inferred; this says which saved captures have a
  ground truth and what it reads. What it is not: the bank is out of range
  (200-273 mm, 20 ms exposure), so nothing is tuned on it, the tool's floor
  there is not the one measured above, and nobody has recorded what each
  capture is of. Definitions, fixed now. A capture is **of the printed
  target** when at least half its frames are placed and the placed frames
  match a median of at least 4000 points; any other capture is listed as
  not read and says nothing. **The floor out of range** is what the tool
  reads on the captures of the target that the turntable model registers
  and both coherence checks pass: the largest 95th-percentile overall
  error among them. Lines:
  (1) Where the tool and the checks both speak, do they agree? A capture
  of the target that either check refuses should read more than 1.5 mm at
  the 95th percentile, overall; one that the checks pass should read no
  more than 1.5 mm. Each disagreement is named. A passed capture that
  reads over is the kind that matters: the software would have let it by.
  (2) The captures neither check can speak about (21 in the count): how
  many of those that are of the target read over 1.5 mm.
  (3) For every capture read: the error from the start beside the overall
  one, which is what says drift rather than scatter.
  If the floor out of range is itself over 0.75 mm, the readings are given
  with that floor beside them and (1) is read only where the error is
  clear of it by a factor of two. Nothing in the tracker or the checks
  changes on this run alone; it picks the captures the replay work has
  ground truth for.
- 2026-11-10, the bank read in millimetres, against what was written before
  it (five fleet jobs, all 51 captures; evidence
  `20261110-stage3/drift/bank`, `bank-drift.txt` is the table).
  **What the bank is.** 30 of the 51 captures are of the printed target by
  the definition; 21 are of something else and are not read. **None of the
  30 is hand-held.** 16 register with the turntable model, and the other 14,
  registered frame by frame, turn steadily about one axis (every step's
  axis within 0.6 degrees of the mean, the camera's height steady to
  0.34 mm; `bank-motion-all.txt`), which a hand does not do: they are
  turntable captures of less than a turn. The captures that move like a
  hand (about a dozen) are all among the 21 of unknown objects. So the bank
  gives no ground truth for hand-held drift at all, and Sitting 3's
  captures will be the first that do.
  **The floor out of range** is 0.82 mm by its definition: 13 of the 14
  turntable captures that pass both checks read 0.14 to 0.28 mm at the
  95th percentile, and `20260831-175352` reads 0.82, at its first and last
  frames. That is over 0.75, so (1) is read only clear of 1.64 mm.
  (1) **Passed by the checks: 15 read, none over** (the largest is that
  0.82). **Refused: 2 read.** `20260904-220515` reads 22 mm, agreeing.
  `20260906-165225` reads 0.21 mm at the 95th percentile, which by the line
  is a disagreement, and is not one frame by frame: frames 239 to 242 read
  5.2 to 6.9 mm and 11 to 14 degrees, every other frame about 0.11 mm, and
  239 is the frame of the pair the check refused. The line used the wrong
  statistic for a fault four frames long; the check was right, which also
  settles the first count's doubt about that capture. In `220515` too the
  fault is one stretch (frames 0 to 90 of 975 read 7 to 27 mm, the rest
  0.06 to 0.16). In both, the owner's rule would drop the stretch and keep
  the rest.
  (2) **Not checkable by either check: 13 read, 2 over.**
  `20260901-145316` wanders steadily to 14.9 mm (63 frames).
  `20260906-161626` is two halves that each hold together and stand 5.0 mm
  apart, the step falling in an 18-frame stretch the tool cannot read.
  Three more read between the floor and the line (0.76, 0.84, 1.01 mm);
  two of them also step, by 0.7 and 0.4 mm, across an unread stretch. Eight
  read 0.41 mm or less.
  (3) From the start against overall is in the table; the two shapes of
  fault above (a steady wander, and a step across a weakly held stretch)
  are what it separates.
  **What follows.** The frame-by-frame chain, on turntable motion at 4.5
  frames a second, came out within 0.65 mm of its start in 10 of 14
  captures and failed four ways in the other four, and the checks could
  speak about one of the 14. These 14 are the only replay captures with a
  ground truth; they are out of range and not hand-held, so they can show
  whether a mechanism works (dropping a stretch, catching a step) and
  cannot set a threshold. The 51-capture replay results recorded earlier as
  hand-held are, for the captures of the target, results on turntable
  motion.
- 2026-11-10, dropping the stretch that disagrees (the owner's rule for a
  refused pass): the mechanism and its lines, **written before it is run**.
  Today a capture the coherence check refuses is refused whole. The bank
  shows the fault is often a stretch: four frames of 359, ninety of 975.
  *Mechanism, run only when the check refuses.* Every frame, not 25 samples,
  is paired with the frame nearest its pose at each of the next two times
  the view comes back (the check's own rule: left by 30 degrees, back
  within 5, inside one piece), and each pair is judged as the check judges
  it (75% within 1.5 mm). A frame is **vouched for** when it has a passing
  pair with a frame that is kept. Failing pairs are resolved by removing
  frames, the one with most failing pairs first (then the larger share of
  its pairs failing; frames still tied all go), until no failing pair is
  left. **The stretch** is each removed frame and the frames beside it that
  nothing vouches for, out to the nearest vouched frame on each side: a
  frame nobody vouches for, next to one shown wrong, is not kept on trust.
  The rest is accepted only if it is more than half the frames and the
  ordinary check on it does not refuse; otherwise the capture stays refused
  as now. The numbers are the check's own except "two returns" and "more
  than half"; neither is fitted to a capture.
  *Lines.* The drift tool is the truth and a frame is right at 1.5 mm or
  less. (1) `20260906-165225`: frames 239-242 are dropped, no more than 8
  frames in all, and every kept frame the tool reads is right.
  (2) `20260904-220515`: every frame the tool read over 1.5 mm is dropped,
  no more than 182 frames in all (twice the stretch), and every kept frame
  read is right. (3) No harm: run although nothing refused, on the 14
  turntable captures of the target that pass and on `target-02` and
  `target-03`, it would drop no more than 1% of any capture. (4) Bad stays
  bad or what is kept is right: on the wrong-band poses of `target-02` and
  on `moved-01`, the capture stays refused, or every kept frame the tool
  reads is right. (5) The refused captures of unknown objects are reported
  (share dropped, accepted or not) with no line, since nothing says what is
  right there. It goes into reconstruct, the window and the export only
  after (1) to (4) hold, and it is a mechanism shown on turntable motion:
  what it does for a hand-held pass is Sitting 3's to say.
- 2026-11-10, dropping the stretch that disagrees, read against its lines
  (five fleet jobs; evidence `20261110-stage3/drift/drop`, `drop-read.txt`
  is the table; its 15 tests pass on the fleet). **(1), (2) and (4) hold,
  (3) does not, so it is not put into reconstruct, the window or the
  export.**
  (1) `20260906-165225`: frames 239-242 dropped, 5 dropped in all (frame 51
  as well), and the 354 kept read 1.26 mm at worst.
  (2) `20260904-220515`: all of frames 0-90 dropped, 103 in all, and the
  872 kept read 0.35 mm at worst, where the capture as registered read
  22 mm at the 95th percentile.
  (4) Both bad captures stay refused: `moved-01` would keep 324 of 1128
  (not more than half) and the wrong-band `target-02` would keep 920 that
  the ordinary check still refuses. What each would have kept is wrong by
  the tool (15 and 45 mm), so the two guards are what holds there, not the
  removal: on a smeared registration the removal alone leaves a wrong rest.
  (3) Fifteen of the sixteen sound captures have no failing pair among 57
  to 4897 judged and nothing would be dropped. **`20260831-175352` would
  lose 15 of its 91 frames (16.5% against 1%)**, though the check passes it
  and so the mechanism would never run on it. Cause, found: one pair fails
  (frames 40 and 90). Frame 90, the last, reads 1.17 mm by the tool and
  frame 40 reads 0.13; neither has another pair to say which is wrong, so
  both go, and the 13 frames beside 40 that nothing vouches for (the
  capture ends at 1.7 turns) go with it. Fourteen right frames for one
  doubtful one. The same thing in small is frame 51 of `165225`: right by
  the tool (0.08 mm), and dropped rather than frame 243 (1.26 mm) because
  it had fewer pairs to speak for it.
  (5) The four refused captures of unknown objects all stay refused: 0 to
  6 frames of 91 to 151 are vouched for, so there is no rest to keep.
  *What this comes to.* On a turntable capture of two turns or more with
  one bad stretch, the rule does what the owner asked and what is kept is
  right. Where a frame has one pair only, it cannot tell which of two is
  wrong and pays for the doubt in right frames; and where little is
  vouched for (every hand-like capture in the bank) it keeps nothing. The
  rule is not changed and re-read on the same sixteen captures to make (3)
  pass. The module, its tests and `tools/drop_disagreeing.py` stay as a
  tool; whether and how it goes into the product is decided on Sitting 3's
  hand-held captures, which are in range and have a ground truth.
- 2026-11-10, R10 step 1 (synthetic), written before its code. Question:
  how small a hole and how thin a wall does the export hand back measured,
  when the depth is clean and every frame is placed exactly, so that only
  the fusion and the views stand between the part and the mesh? Part: a
  hole and wall gauge that can also be printed for the real check
  (`reference/targets/hole_wall_gauge_v1`): a plate 96 x 60 x 5 mm with
  eight through holes in a row (1.5, 2, 2.5, 3, 4, 5, 6 and 8 mm, 12 mm
  apart) and six standing walls 8 mm high and 20 mm long (0.6, 0.8, 1, 1.5,
  2 and 3 mm thick, 14 mm apart), nothing under or behind it. Views: the
  Sitting 3 and Stage 4 recipe, rings at 30 and 60 degrees elevation, 72
  views each, the image centre on the middle of the plate's top at 170 mm,
  factory intrinsics, band 60-250, Gaussian depth noise of 0.05 mm, the true
  poses. Exported by `export_reconstruction` twice: (A) as the window would
  for the gauge alone (its budget of 128^3 voxels, one dense field), and (B)
  in blocks at 0.45 mm, which is the field a chassis gets. Measures, from the
  mesh's vertices in the gauge's own frame. A hole: the vertices between 0.5
  and 2.0 mm below the top and within 1 mm outside its nominal radius; it is
  **resolved** when they fill at least 9 of 12 sectors of 30 degrees round
  its axis, and then a least-squares circle gives its diameter and its
  centre. A wall: the vertices between 3 and 6 mm above the plate, over the
  middle 14 mm of its length, within 1.5 mm outside its nominal faces; it is
  resolved with 20 or more on each face, and its thickness is the distance
  between the two faces' medians. **Measured** means resolved, the size
  within the owner's tolerance (0.2 mm + 0.3%), and for a hole the centre
  within 0.2 mm of where it is. Pass (the fusion does not stand between a
  scan and an M3-sized mounting hole): in both A and B the 3 mm hole and
  every larger one is measured, and the 2 mm wall and the 3 mm wall are
  measured. Fail: the smallest hole and wall that are measured, with all
  larger ones, go into the Stage 4 part and the Stage 6 expectations as the
  floor; a hole whose centre holds to 0.2 mm while its diameter does not is
  scored by position and its diameter reported as inferred; and if the
  3 mm hole's centre does not hold either, step 2 fuses the hole row at a
  finer voxel to say whether a finer field is the fix. Limits: an upper
  bound. No matching window (the device computes each depth from a patch of
  the pattern, which blurs features of a few pixels; a pixel is 0.19 mm
  here), no shadow between projector and camera, no misplacement, through
  holes onto nothing, and the two rings see a hole's wall at most 1.7
  diameters down. The real check is the printed gauge.
- 2026-11-11, R10 step 1, one deviation, recorded before the registered run.
  The views as written (one aim at the middle of the plate) crop the plate's
  ends: the frame is about 121 x 76 mm at 170 mm and the row is 96 mm long,
  which a single rendered frame showed before anything was measured (the
  same fault as R9 step 1). Each direction is therefore aimed at three
  points along the row (x = -30, 0 and 30 mm), 36 directions a ring, 216
  frames. Nothing else changes. Said plainly: the tool was first run once on
  24 frames (4 directions a ring) to see that it runs, and that run printed
  its table, so those numbers were seen before this entry was written; the
  three aims were already in the tool, and no measure or line was touched
  after it.
- 2026-11-11, R10 step 1 result: PASS on its lines, with little to spare on
  the holes, and a finding beside the lines that matters more. 216 frames,
  81 s on this PC. (A) one dense field at 0.395 mm, (B) blocks at 0.45 mm:
  holes of 3, 4, 5, 6 and 8 mm read -0.151, -0.145, -0.142, -0.142, -0.136
  (A) and -0.168, -0.166, -0.152, -0.136, -0.127 mm (B) against tolerances
  of 0.209 to 0.224, every centre within 0.041 mm; walls of 2 and 3 mm read
  -0.035 and -0.047 (A), -0.034 and -0.057 (B). Smallest hole measured with
  all larger ones: 2 mm (A), 2.5 mm (B); thinnest wall: 0.6 mm (A), 0.8 mm
  (B). The open plate is within 0.009 mm (95th percentile). **Every hole
  reads small by about the same 0.15 mm whatever its size, and the cause
  was found**: read slice by slice down the hole, the wall is right to
  0.02 mm (3.01, 5.01, 8.01 mm) from about one truncation distance below the
  rim (1.19 mm in A, 1.35 in B) to the bottom, and above that it stands
  into the hole by up to 0.19 mm a side (2.63 mm for the 3 mm hole, 7.69
  for the 8 mm), with the rim itself rounded off (3.4 to 4.0 mm at the top
  face). The walls show the same thing at their crowns: right at
  mid-height, 0.07 to 0.25 mm thick within a truncation distance of the top
  edge. Mechanism: a ray that meets a face close to an edge at a slant
  carries on under that face and out through the neighbouring one, and the
  fusion marks one truncation distance along it as inside the part, so
  free space beside every outside edge is counted partly solid. The
  registered band (0.5 to 2 mm below the rim) straddled the two regimes,
  which is why the pass is thin. What this changes: a hole's **position**
  holds to 0.04 mm at every size down to 1.5 mm, so mounting holes are
  scored by position; a diameter or a width is good where it is read more
  than a truncation distance from an edge (the mid-height reading Stage 2's
  scorer already takes), and a plate thinner than about 2.7 mm has no such
  place on a hole's wall. Limits as registered: clean depth and true poses,
  an upper bound. Evidence: `/home/ben/scans/diagnostics/20261111-r10-gauge/`
  (`step1/r10-step1.json`, `run.log`, the vertices; `smoke-24-frames` is the
  first run named above).
- 2026-11-11, R10 step 2 (synthetic), written before its code. Step 1 put
  the error within one truncation distance of an edge, and a chassis plate
  is about as thick as that zone. Questions: what does a hole in a thin
  plate come back as under the field a chassis gets, and which lever
  shrinks the zone, a shorter truncation or a finer voxel? Parts: the gauge
  as it is (5 mm plate) and the same gauge with its plate 2 mm thick. Views,
  noise and poses as step 1 (216 frames). Fused by `tiled_surface`, the
  function the export calls for a large part, with the export's own
  weights and band, four ways: voxel 0.45 or 0.30 mm, truncation 3 or 2
  voxels (0.45 with 3 is what ships). Measures, from the mesh's vertices.
  A hole's whole wall: the vertices from 0.25 mm below the rim to 0.25 mm
  above the plate's underside, within 1 mm outside the nominal radius;
  resolved with 9 of 12 sectors filled; diameter and centre by a
  least-squares circle; and, beside it, the worst 0.25 mm slice. The
  plate's width (60 mm): the distance between the medians of its two long
  edge faces over the same heights, |x| within 40 mm. A wall near its
  crown: its thickness from 1.5 to 0.25 mm below the crown, over the middle
  14 mm. Cover: the share of 1 mm squares of the open plate (beyond the
  walls) that hold a vertex. A way of fusing **holds** when, on the 2 mm
  plate, every hole of 3 mm and more has its diameter within tolerance and
  its centre within 0.2 mm, the width is within tolerance (0.38 mm), the 2
  and 3 mm walls are within tolerance near the crown, and cover is 99% or
  more. Decisions. What ships holds: nothing changes. It does not, and a
  2-voxel truncation at 0.45 holds: the shorter truncation is proposed as a
  change to the fusion, and before it ships it is replayed on Stage 2's ten
  acquisitions on the fleet, where every scored dimension must stay within
  tolerance (three voxels were chosen so that a surface coarsens rather
  than vanishes, and that has to survive). Only 0.30 holds: a finer field
  is the lever, and its cost (about 3.4 times the voxels) goes to the owner
  with the numbers. Nothing holds: holes in thin plates are scored by
  position only and a thin plate's width carries a stated allowance, both
  written into Stages 4 and 6. Limits as step 1.
- 2026-11-11, R10 step 2 result (216 frames a plate, 4 min on this PC;
  `step2/r10-step2.json` and `run.log` in the R10 folder). **What ships does
  not hold on a 2 mm plate; the same voxel with a 2-voxel truncation does.**
  On the 2 mm plate, holes of 3 mm and more, the plate's 60 mm width, and
  the 2 and 3 mm walls near their crowns:
  voxel 0.45, truncation 3 voxels (1.35 mm, what ships): holes -0.34 to
  -0.38 mm against 0.21 to 0.22, worst slice -0.67; width +0.75 against
  0.38; walls +0.14 and +0.17. Does not hold.
  Voxel 0.45, truncation 2 voxels (0.9 mm): holes -0.08 to -0.10; width
  +0.10; walls -0.03 and -0.07. Holds.
  Voxel 0.30, truncation 3 voxels (0.9 mm): holes -0.09 to -0.10; width
  +0.06; walls +0.05 and +0.10. Holds.
  Voxel 0.30, truncation 2 voxels (0.6 mm): holes -0.02 to -0.03; width
  +0.01; walls -0.01 and -0.03. Holds.
  Every hole's centre is within 0.03 mm in the three that hold (0.12 at
  worst in what ships), cover is 100% in all four, and on the 5 mm plate
  all four hold (what ships reads the holes -0.06 to -0.07 over the whole
  wall). So the error follows the truncation distance, not the voxel: 1.35,
  0.9 and 0.6 mm give -0.36, -0.09 and -0.03 mm on a thin plate's hole, and
  the two ways with 0.9 mm agree whichever voxel made it. The shorter
  truncation costs nothing in time (19 against 22 s) where the finer voxel
  costs 2.3 times the vertices and twice the time. Decision, as registered:
  the 2-voxel truncation is proposed as a change to the fusion and is not
  made until it has been replayed on Stage 2's ten acquisitions on the
  fleet with every scored dimension still within tolerance; its lines are
  written before that replay. Said plainly, as for step 1: the tool was run
  once on 12 frames to see that it runs, and that run printed which ways
  held (the same four answers), before the registered run.
- 2026-11-11, R10 step 3 (replay on the device's own captures), written
  before its code. A correction first: step 2 said the shorter truncation
  would be replayed with "every scored dimension" of Stage 2 still in
  tolerance, but Stage 2's scorers read the placed points and never the
  mesh, so that line could not fail. This replay reads the mesh. Data:
  Stage 2's five target acquisitions and `ball-10`, as packed for the fleet
  (every second frame), each under the turntable poses its Stage 2 run
  recorded. Each is fused twice by `tiled_surface` at 0.45 mm with the
  export's weights and band, truncation 3 voxels and 2, on one lattice
  (`tools/r10_truncation_replay.py`). The target's mesh is placed on the CAD
  as printed (the drift tool's placement, then a point-to-plane fit of the
  3-voxel mesh's open faces; the one placement serves both meshes). For
  each vertex more than 1 mm above the table: its distance from the CAD
  along the normal of the nearest CAD point (positive is proud). **Open
  face**: 2.5 mm or more from every sharp CAD edge. **Near an outside
  edge**: within 1.35 mm of a convex one. **Shell**: no CAD within 1 mm.
  **Cover**: the share of CAD points with a vertex within 0.6 mm. **Base
  width**, X and Y, from the vertices on the base's side faces at
  mid-height (2 to 4 mm up) and near its top edge (0.25 to 1.35 mm below
  it). The ball: a sphere fitted to the mesh's vertices.
  (1) The mechanism, on the device: on every target acquisition the mean
  distance near outside edges is smaller under 2 voxels than under 3, and
  the base's width near its top edge is nearer its mid-height width.
  (2) No harm, on every acquisition, 2 voxels against 3: open-face median
  no worse by more than 0.01 mm and 95th percentile by more than 0.03;
  shells no higher by more than 0.5 points; cover no lower by more than
  0.5 points; mid-height X and Y within tolerance of the owner's calipers
  (91.77 and 81.74, 0.475 and 0.445) under both; the ball's diameter within
  0.372 of 57.265 under both and the two within 0.05 of each other.
  Both hold: the export and the window fuse with a 2-voxel truncation, the
  tests that state three are changed with the reason, and the full suite
  runs. (1) fails: the mechanism is not shown on the device, nothing
  changes, and Stage 4's printed gauge decides. (2) fails: nothing changes
  and the measure that failed is the next question. One ball is a control,
  not a sample: it has no edge for the change to act on.
- 2026-11-11, R10 step 3, said before the registered run: the replay tool
  was run once on this PC on `target-02`, every 16th frame of the full
  capture (144 frames, not the registered 1150), to see that it runs, and
  that run printed its numbers. Near outside edges the mean went from
  +0.017 to -0.008 mm and the 95th percentile from 0.26 to 0.18; open faces
  did not move (median 0.060 and 0.059, 95th percentile 0.159 and 0.158);
  shells 1.6% to 1.1%; cover 91.2% and 91.1%; mid-height X 91.648 under
  both, Y 81.614 and 81.617. The width near the top edge less the
  mid-height width: X +0.023 to +0.004, Y -0.001 to -0.030, so the second
  half of line (1) failed on that sample (Y moved 0.03 mm away). The lines
  stand as written and the registered run on the fleet decides; "smaller"
  in line (1) is read as smaller in size, which is what the tool computes
  and was before this run. The sample is filed as `step3/smoke-target-02-
  stride16.json`.
- 2026-11-11, the full suite on the fleet (core, 31 min) with the
  disagreement module in the tree at `1f8c14f`: 5595 passed, 45 skipped
  (no display, no USB), ruff and mypy clean. Log:
  `20261110-stage3/drift/drop/full-suite-1f8c14f.log`.
- 2026-11-11, Stage 4's part (agent; the owner may override by offering a
  printed part of their own). Stage 4 asks for a detailed part about 300 mm
  long whose dimensions can be checked without the scanner, an existing RC
  part if there is one, otherwise one the agent designs. None has been
  offered, so one is designed, and the question goes to the owner with this
  as the default: `reference/targets/detailed_part_v1` (generator, three
  STLs, manifest). Two pieces of 150 x 64 mm that butt at x = 0, located by
  a tongue and held by a splice plate and four M3 x 10 screws driven into
  2.7 mm pilots, so each print fits a 180 mm bed. A 3 mm plate (R10: the
  thin plate is where the fusion's lip costs most) with a 16 mm rail along
  one side, lips, five ribs (1.2 to 3 mm), a 0.8 mm fin, two blocks with
  pockets (7 and 4 mm deep), three steps, five bosses with bores, through
  holes of 2 to 6 mm in the plate and one of 4 mm through a 10 mm block,
  and a slot. Every piece is a plan with a height, so it prints flat with
  no supports; nothing repeats along the length (slid along itself by
  15 mm or more, its height map is 3.4 mm RMS from itself at best). The
  manifest lists 52 dimensions to measure on the print, each with its tool:
  the length by steel rule, the rest by calipers, bores under 3 mm by drill
  shanks. What it does not have: holes through the rail's side, undersides,
  and sloped or curved faces; the chassis's side holes wait for Stage 6's
  first section.
- 2026-11-11, Stage 4's part before it is printed (synthetic, R8's method
  on the designed part), written before its code. Question: can the
  window's registration hold this part at all? It is far flatter than R8's
  three targets (62% of its plan is the 3 mm plate, nothing stands above
  16 mm), and it will lie on something. Same path, speed, wobble, noise,
  preparation and registration as R8 step 1 (two stadium loops, 30 then 60
  degrees, 170 mm, 2.5 cm/s at 9 fps, 0.05 mm noise, `reconstruct_sweep`),
  the image centre on the part's centreline 5 mm up, on the assembled part
  (i) with nothing under it and (ii) lying on a table (a slab 700 x 500 mm
  whose edges stay outside the band). Measures as R8 step 1: (a) the span
  between the middles of the two end walls' tops (297 mm), each placed by
  the frame that looks most squarely at it, and over all pairs of frames
  aimed within 3 mm of the two ends; (b) every placed frame's aim point
  after the best rigid fit to the truth; (c) frames dropped. Pass, each
  variant: span error at most 1.1 mm and the 95th percentile of (b) at
  most 1.1 mm. (i) fails: the part is too flat to register even alone, and
  it is redesigned (taller, more relief) before the owner is asked to print
  anything. (i) passes and (ii) fails: the table is what breaks it, and
  Stage 4 needs the support taken out before registration, or the part
  stood off the table, settled before the sitting. Both pass: the design
  goes to the owner as it is. Limit, as R8: clean depth says only that the
  arithmetic can.
- 2026-11-11, Stage 4's part check, said before the registered run: the
  tool (`tools/stage4_part_check.py`) was run once on this PC on every 12th
  frame with nothing under the part (85 frames, 33 mm of camera travel
  between them, which is not the registered path) to see that it runs, and
  it printed its numbers: 34 of 85 frames placed and the rest lost, the
  span meaningless. At that spacing the tracker has too little shared view
  to follow anything, so it says nothing about the part; the registered run
  on the fleet (every frame, both variants) decides.
- 2026-11-11, Stage 4's scorer and forecast (synthetic), written before
  either is run on a fused scan. The scorer (`tools/stage4_score.py`)
  places a scan on the part's design only to find each feature, then reads
  76 dimensions locally, as calipers would: thickness between a wall's own
  two faces, openings between a pocket's own walls, a circle fitted to a
  bore's own wall from 0.25 to 2.75 mm below its rim (R10 step 2's whole
  wall), heights above the plate beside the feature, the length between the
  end walls' outer faces, and distances between hole centres up to 274 mm.
  A reading is resolved when both faces have 20 points or a circle is seen
  in 9 of 12 sectors; it is held against the print's measured value where
  a print record gives one, else the design, under 0.2 mm + 0.3%. Line on
  the scorer itself (a test): on points sampled from the design it reads
  every dimension within 0.02 mm, placed or displaced, and a stretched scan
  reads stretched. The forecast (`tools/stage4_forecast.py`): the part,
  alone and on a table, rendered from the recipe's two rings (30 and 60
  degrees, 36 directions each) at ten aims 30 mm apart along its length
  (720 frames, 170 mm, 0.05 mm noise), fused under the true poses at
  0.45 mm with 3 voxels of truncation and with 2, each mesh scored against
  the design. The registration is not in it. No pass line on the part: it
  is the forecast. What it decides: (a) Stage 4's preselected features are
  chosen from the readings that come back resolved and in tolerance on this
  clean scan under the fusion that ships when Stage 4 is run; a reading
  that fails here cannot be an exit feature, and is reported as what the
  method does not measure. (b) R10 on this part: the bores in the 3 mm
  plate are expected small under 3 voxels and nearer under 2; if they are
  not, R10's synthetic finding does not carry to this part and that is
  recorded. (c) The table: a reading that is in tolerance alone and not on
  the table is a finding about the support, to settle before the sitting.
- 2026-11-11, forecast smokes, recorded because they printed numbers before
  the registered run: 40 frames (2 directions of 36), run here to see that
  the tool ran. Alone: 3 voxels 69 of 76 resolved, 55 in tolerance, bores
  9 of 19 in tolerance; 2 voxels 61 resolved, 61 in tolerance, bores 19 of
  19. On the table: 3 voxels 72 resolved, 69 in tolerance, bores 19 of 19;
  2 voxels 63 resolved, 63 in tolerance, bores 19 of 19. Forty frames are
  not the recipe and neither is a forecast; no line is moved by them.
  Reports: `20261111-stage4-part/forecast-smoke-40-{bare,table}.json`.
- 2026-11-11, the scorer's own line, before any registered run: its test
  failed on a part lying on a table. The placement took "up" from the
  scan's principal axes, which the rail tilts by 2 to 4 degrees; over a
  table's length that is more than the part's height, the far end of the
  table came in as part, and the part was placed end for end (300 mm out)
  with most readings unresolved. Fixed in the scorer, not by a wider gate:
  up is the normal of the scan's widest flat (the plate's top or the table,
  which are parallel), the part is what stands within its own height of the
  highest points, the fit is finished on what lies above 1.5 mm in the
  part's frame, and the four ways round are judged in both directions
  (scan to design and design to scan). Probe: a table larger and denser
  than the part, centred or not, 0.1 and 0.3 mm of noise, two poses: the
  part comes back within 0.011 mm every time, and alone as before. The
  test now carries a table wider than the part and off its centre. The
  part's manifest lists what the scorer reads under the same names (78
  dimensions, 76 of them scored; the two single-piece lengths are for the
  print only), heights taken with the depth rod from the plate beside the
  feature, as the scorer takes them. Added to the forecast before it is
  run: each fused mesh is moved to an arbitrary pose and placed by the
  scorer. Line: the part's corners come back within 0.1 mm and no reading
  changes its verdict; otherwise the placement is fixed before a sitting
  depends on it. (On the 40-frame table smoke: 0.003 and 0.007 mm, none.)
- 2026-11-11, R10 step 3, the registered run (fleet, three jobs, 1150
  frames each, both truncations on one lattice). **(1) fails; (2) holds on
  every acquisition; nothing changes.** Under 2 voxels against 3:

  | Acquisition | Edge mean, mm | Edge p95 | Shells, % | X top less mid | Y top less mid |
  | --- | --- | --- | --- | --- | --- |
  | target-01 | +0.012 to -0.017 | 0.309 to 0.216 | 3.51 to 2.58 | +0.032 to +0.012 | +0.001 to -0.019 |
  | target-02 | +0.025 to -0.004 | 0.304 to 0.216 | 4.15 to 3.01 | +0.023 to +0.005 | +0.008 to -0.019 |
  | target-03 | +0.019 to -0.011 | 0.318 to 0.214 | 3.40 to 2.42 | +0.036 to +0.015 | -0.006 to -0.022 |
  | target-04 | +0.026 to +0.001 | 0.301 to 0.219 | 4.06 to 2.96 | +0.040 to +0.009 | -0.002 to -0.024 |
  | target-05 | +0.031 to +0.005 | 0.302 to 0.215 | 3.97 to 2.84 | +0.031 to +0.012 | -0.006 to -0.028 |

  Line (1), first half (edge mean smaller in size): fails on `target-01`
  (0.012 to 0.017), holds on the other four. Second half (top-edge width
  nearer mid-height): fails on all five, because Y, which stood within
  0.01 mm of its mid-height width under 3 voxels, reads 0.02 to 0.03 mm
  under it at 2; X does come nearer on all five. Line (2): open-face
  median within 0.001 mm and p95 within 0.007 on every acquisition, shells
  lower by about a point, cover within 0.11 points, mid-height widths
  inside tolerance and within 0.006 mm of each other, and the ball 57.322
  and 57.317 mm (+0.057, +0.052). What the run does show, without moving
  the line: the shorter truncation pulls the surface near outside edges in
  by 0.025 to 0.03 mm and trims the worst 5% there from 0.30 to 0.22 mm on
  every acquisition, a tenth of what the synthetic gauge shows on a thin
  plate. This target has no thin plate and no hole, so it cannot show the
  finding that matters; the mechanism is not shown on the device, the
  shipped truncation stays at 3 voxels, and Stage 4's forecast on the
  detailed part and then the printed gauge decide. Evidence:
  `20261111-r10-gauge/step3/` (six reports, three fleet logs; the first
  submission died before reading data, on the packs' stride).
- 2026-11-11, Stage 4's forecast, the registered run (fleet, 720 frames;
  the three targeted test files, 30 tests, passed in the same job).

  | Variant | Truncation | Resolved of 76 | In tolerance | Bores in tolerance | Bore error, mm |
  | --- | --- | --- | --- | --- | --- |
  | alone | 3 voxels | 73 | 72 | 19 of 19 | -0.09 to -0.19 |
  | alone | 2 voxels | 73 | 73 | 19 of 19 | -0.02 to -0.07 |
  | on the table | 3 voxels | 74 | 73 | 19 of 19 | -0.10 to -0.16 |
  | on the table | 2 voxels | 74 | 74 | 19 of 19 | -0.03 to -0.06 |

  (a) What a clean scan measures: every thickness (0.8 mm fin to 3 mm
  walls), opening, size, depth, span and spacing, the length to 0.04 mm and
  the 274 mm spacing to 0.04 mm. Out of tolerance under 3 voxels and in
  under 2: the slot's 6 mm opening alone (-0.244) and the 14 mm boss's
  diameter on the table (+0.285). Not resolved under either: three boss
  heights alone and two others on the table; the scorer finds too few
  vertices on the strip of plate it takes as the datum beside a boss, a
  limit of the scorer and not of the scan, to be widened with its own test
  before the sitting. (b) R10 carries to this part in direction and not in
  size: every bore reads small under 3 voxels and 0.06 to 0.13 mm nearer
  under 2, but all are inside tolerance under both, so on a 3 mm plate seen
  from two rings the shipped truncation costs about half the tolerance and
  does not fail it. Together with step 3 this leaves the shipped fusion as
  it is; the printed gauge still decides for thinner plate. (c) The table:
  nothing in tolerance alone goes out on it except that boss diameter at 3
  voxels; the two widths read 0.09 mm narrower on the table, inside
  tolerance. The placement check passed: corners back within 0.017 mm, the
  largest change in any reading 0.0015 mm, no verdict changed. Evidence:
  `20261111-stage4-part/forecast/`.
- 2026-11-11, Stage 4's part before it is printed, the registered run
  (fleet, 1014 frames each). **Both fail, grossly.** Alone: 983 placed,
  span error -118.6 mm, aim residual p95 183.6 mm. On the table: 952
  placed, span error -109.2 mm, p95 225.1 mm. As registered, the owner is
  not asked to print this part. The cause was looked for before anything
  else was changed, on the first 110 frames (a straight pass along the
  part at 30 degrees, registered here, 79 placed), each frame's placement
  held against the truth: the placement slides along the part's length
  from the first frames, 0.7 mm a frame at frame 5 and 2.2 to 2.5 of the
  2.8 mm travelled by frame 15, with rotation, height and the other axis
  correct to 0.03 degrees and 0.02 mm; every one of those frames is
  reported as placed. Three things were measured behind it:
  (1) **The thinning aliases.** `prepare_frame` keeps every Nth valid
  pixel in raster order; when N nearly divides the row length (N = 71:
  640 = 9 x 71 + 1) the kept points fall in vertical stripes 13 mm apart
  with gaps 2.8 times the even spacing. 22 of the first 110 frames are
  striped (43 to 51, 59, 60, 84 to 87 among them), a striped frame matches
  its neighbour at the true pose with 39% of its points more than 3 mm
  from any neighbour, and the frames that could not be placed (44, 52 to
  84) follow them. This is in every capture's preparation, not only here.
  (2) **Nine hundred points are too few for this shape.** One frame onto
  the one before, from the truth as the seed: at the tracker's 900 points
  the fit loses 0.58 of 2.77 mm at frame 5; with all 2200 it loses 0.09.
  The part is a plate, a rail and lips that do not change along the
  length; what fixes a frame along it are rib and block faces a few
  millimetres wide, seen edge-on from the side, and at 3 mm between points
  they carry a handful of points. (3) **The slide feeds itself.** Later
  frames are fitted to the model built from the earlier ones, already
  smeared along the length, and to a motion prediction that has learned
  the slide; the loss grows from 25% of the travel to all of it.
  The straight pass also reported 132 revisit pairs, where there is no
  revisit: along a shape that does not change, any two views agree.
  What this is not: the support filter (not applied alone; the plate's top
  is kept), the clouds (every prepared point within 0.6 mm of the design),
  or the tool (R8's three copies of the target, 276 mm, held 0.09 mm under
  the same path and code). **Decision (agent; the owner may override):**
  the part is not redesigned to be easier. A chassis rail is this shape,
  long and unchanging with small features across it, so a part the tracker
  can only hold when it is made unlike the chassis would hide what Stage 6
  will meet. The part stays; the fault is taken as the tracker's and the
  preparation's, and the part is the test they must pass before it is
  printed. This is R7's question with a ground truth it did not have.
  Evidence: `20261111-stage4-part/part-check/` and its `diagnosis/`.
- 2026-11-11, the scorer's boss heights: the top of a boss is now read
  from the ring round its bore and its datum from the ring of plate round
  the boss, in place of a strip to one side that held about 18 vertices of
  a mesh against the 20 a reading needs. A test holds the scorer to a scan
  as sparse as a mesh (a fifth of the design's points: every reading
  resolved, within 0.05 mm). The four forecast meshes scored again: 76 of
  76 resolved in each; in tolerance 75, 76, 75, 76 (alone at 3 and 2
  voxels, on the table at 3 and 2), the same two readings out as before.
- 2026-11-11, the striped thinning on real captures: every saved capture
  read (113 captures, every 10th frame, 8585 frames). Three frames are
  striped by the same measure (0.03%; two of 13 in `scan/20260828-110641`,
  one of 27 in `scan/20260907-181004`); the median gap is 0.92 of the even
  spacing on Stage 2's targets, the balls and the truck bed. The alias
  needs a frame filled edge to edge, which the synthetic part gives and the
  bank almost never does. Cause (1) above is real and belongs to the
  simulation's frames; it is not what moved any saved capture, and causes
  (2) and (3) are the ones to fix.
- 2026-11-11, **one frame onto the one before, without sliding: what was
  tried by hand, and the registered test.** Smoke runs first, recorded as
  such (scratch scripts, straight pass of the part alone, not registered).
  (a) The shipped pair fit (900 points, voxel 1.5 mm, normals from each
  point's ten neighbours in the thinned cloud) from no motion as the seed,
  27 pairs: median loss along the part 0.03 mm, rms 0.99, worst the whole
  step (-3.5 of 2.8 mm); with 2200 points no better (rms 1.45). The losses
  are whole steps in a stretch (aim x = -26 to +18 mm, the lands and the
  splice) where less than a tenth of the surface faces along the part.
  (b) The same fit rebuilt on what the depth image holds: every pixel as a
  target point with its normal taken from its neighbours in the image, not
  from a thinned cloud. From the truth as the seed it stays at the truth
  (53 pairs: rms 0.004 mm, worst 0.01), so the minimum is where it should
  be, which the shipped fit's is not (0.58 mm lost from the truth at frame
  5). From no motion it still loses the whole step on the same five pairs
  of 53: the minimum is right and too narrow to fall into from 2.8 mm
  away. (c) A search finds it: after the fit, the fit is restarted from
  offsets along the direction the matched normals constrain least (-6 to
  +6 mm in 0.5 mm steps) and the one whose points lie closest to the
  surface is kept (mean distance along the normal, capped at 1 mm). All 53
  pairs then land within 0.01 mm; the slid answers cost 0.18 to 0.21
  against 0.05 at the truth, so the two are told apart by a wide margin.
  (d) On a real capture (Stage 2's `target-01`, 23 pairs 8 frames apart,
  0.3 to 1.7 mm of travel): the image-normal fit differs from the accepted
  poses' own relative motion by 0.012 mm median, 0.09 worst, with normals
  from a 5-pixel window (0.014 / 0.08 unsmoothed, 0.024 / 0.14 at 9
  pixels); the shipped pair fit by 0.17 median, 1.7 worst. The accepted
  poses are the product's own, refined over the whole capture, and not an
  independent truth; that a fit which never saw them agrees to a hundredth
  of a millimetre speaks for both. (e) Which source points: spread evenly
  over the image, the fit's rotation error per pair is 0.005 to 0.007
  degrees (sd) with a mean of 0.002; picked to balance the normals'
  directions it is 0.009 to 0.019 with a mean of 0.008 about the direction
  of travel, which over 44 frames had turned the chain 0.42 degrees. Even
  sampling for the fit. A chain of these fits over 44 frames stayed within
  0.06 mm at the frame's centre.

  **Mechanism under test** (a module beside the tracker, `scanner3d.
  dense_fit`; nothing the product runs changes until the lines below and
  the product's own are met): points and normals from the depth image
  (normals over a 5-pixel window, pixels beside a depth step of more than
  1 mm left out); source 2200 points spread evenly over the image; target
  every such point of the reference frame; point-to-plane on nearest
  neighbours within 3 mm, the worst tenth trimmed; then the search of (c)
  and a last fit within 1 mm.

  **Registered tests and lines**, written before the module:
  T1, pairs with the truth (fleet): every adjacent pair of the part
  check's path (1013), alone and on the table, from two seeds: the true
  motion of the step before, and no motion. Error is the displacement of
  the frame's centre against the truth. Lines, each seed and each scene:
  no pair beyond 0.3 mm (a slide is 2.8); 99% of pairs within 0.05 mm; the
  mean error along the direction of travel within 0.005 mm in size (108
  frames of it are half the span's tolerance).
  T2, the chain (fleet): the part check's path placed by this fit alone,
  each frame onto the latest keyframe (a new keyframe when fewer than 70%
  of the frame's points find the keyframe within 1 mm), with no loop
  closure and no refinement; scored exactly as the part check scores.
  Line: the part check's own (span error and aim-residual p95 both within
  1.1 mm), alone and on the table. This is harder than the product needs,
  which closes loops; if T1 passes and T2 fails by drift and not by a
  slide, the fit still goes forward and the closures must carry it, and
  that is said here before the run.
  T3, real captures, no harm (this PC, the captures are here; light):
  Stage 2's five target acquisitions and `ball-10`, pairs 8 frames apart
  starting every 25th frame, against the accepted poses' relative motion
  at the frame's centre, beside the shipped pair fit on the same pairs.
  Lines, each acquisition: median within 0.05 mm, 95% within 0.2 mm, and
  both no worse than the shipped pair fit's. `ball-10` is the hard one: a
  ball constrains no rotation, so there the search has something to get
  wrong.
  After these: the fit goes into the tracker and the closures behind a
  switch that is off, and the product's own lines decide whether it is
  turned on: the part check (both scenes), R8's three copies (0.09 mm
  now), Stage 2's six acquisitions in tolerance, and the bank placed no
  worse. Those are registered with their numbers when the switch exists.
- 2026-11-11, the full suite on the R10 and Stage 4 preparation work
  (fleet, job `39baa5d9`, 30 minutes): 5626 passed, 45 skipped (no scanner,
  no display), lint, format and types clean. It ran on the tree as it stood
  before the entry above was written; since then the part check's scoring
  was lifted into a function of its own (`measure`, so the chain test can
  score with it), which no test covers and lint passes. Evidence:
  `20261111-stage4-part/full-suite-stage4-prep.log`.
