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
- 2026-11-11, **the fit of the entry above, amended before any registered
  run: edges, what the reference could not see, and what nothing holds.**
  No registered test has been run; what follows is smokes (this PC, the
  module as it stood at each step, recorded as such) and the changes they
  forced. T1 and T2 and their lines stand as registered. T3's lines are
  amended at the end of this entry, with the reason, before its run.
  (f) The module as first written (5-pixel window, no edges), part alone:
  T1's first 70 frames met its lines from both seeds (median 0.005 mm,
  worst 0.018, mean along the travel -0.0015; no pair needed a restart, so
  the search was not exercised). T2's first 330 frames: all placed, 17
  keyframes, span error +0.304 mm, aim residual p95 0.232, worst 0.259;
  0.39 s a frame, most of it the search.
  (g) A chain's seeds are products of fits and of their inverses, and an
  inverse taken as the transpose of a rotation a hair off square is a hair
  further off; through the prediction that grew from 1e-6 to overflow in
  twenty frames. Every seed is made a rotation again before it is used.
  (h) Scenes made to break it: a plate with a rail and a lip that do not
  change along 300 mm, its ends out of every view, and across it (i) one
  fin 0.8 mm thick, (ii) two ribs, (iii) a rib every 4 mm, (iv) nothing.
  On normals alone the fit slid the whole 2.8 mm step on (i) from any seed,
  the truth included, and its cost preferred the slide (0.034 against 0.048
  at the truth); on (ii) it lost 2.1 mm from no motion. A fin's faces are
  seen edge-on, and the 5-pixel window with its mask erased what was left
  of them: nothing faced along the plate.
  (i) So each frame also carries its EDGE points (the near side of a depth
  step of more than 1 mm, or of a patch of no return of 50 pixels or more),
  matched edge to edge, and the window went to 3 pixels. Then (i) 0.037 mm,
  (ii) 0.015, (iii) 0.026 from any seed. Two defects were left: a 4 mm step
  (beyond the 3 mm gate) was not recovered, and on (iv), where nothing
  marks the place, a true seed was abandoned for a place 3 mm away that
  cost less (0.043 against 0.101).
  (j) Their causes. Source points beyond the reference's image were counted
  at the cap, which favours whichever placement overlaps most: not having
  moved. And an edge point is where its pixel is, not where the edge is:
  two frames taken from the same place share the staircase along an edge
  (0.06 mm apart there, 0.17 mm apart 3 mm away, up to 0.48 on a surface
  seen aslant), which reads on every edge point at once as evidence for not
  having moved. Remedies: a point the reference could not have seen is left
  out of the solve and of the cost; a restart is judged point by point
  against the seeded fit over the points both count, each cost counted as
  at least 0.5 mm, and replaces it only when closer by 5 standard errors.
  After: (i) 0.006, (ii) 0.010, the 4 mm step 0.023 (restart kept at 19
  standard errors), (iii) 0.008, (iv) the seed kept from the truth (0.019)
  and from no motion.
  (k) The chain smoke after (j) collapsed (span error -170 mm, 60 frames
  refused). The cause was mine and in the tool's reading of the fit, not in
  the fit: I had changed "matched" to count only the points the reference
  could see, so the keyframe was never renewed and ran out. Pairs up to 28
  frames apart (a quarter of the view shared) land within 0.08 mm.
  "Matched" is again the share of all the frame's points. Then T2's first
  330 frames: all placed, 16 keyframes, span error -0.267 mm, aim residual
  p95 0.17, worst 0.421 (frame 220, after three restarts); T1's first 70:
  median 0.007, worst 0.023, mean along the travel -0.0018.
  (l) Real captures, a thin sample (pairs 8 apart from every 180th frame,
  13 each). `target-01`: median 0.018 mm, worst 0.043, against the shipped
  pair fit's 0.148 and 1.07. `ball-10`: three pairs 0.9 to 1.45 mm from the
  accepted poses, where the shipped fit is 1.2 to 2.1 mm from them. The
  cause is the edges. The outline of a ball is where the ball turns out of
  sight; it stays where it is while the ball turns under it. At the
  accepted motion (a 3 degree turn) 830 of 1415 edge points lay more than
  half a millimetre from the reference's; matched outline to outline they
  said the ball had not turned, outvoted the small block that said it had,
  and carried the fit 1.24 mm away from the accepted motion it was seeded
  with. How steeply the surface falls away at an edge pixel does not tell
  an outline from an edge: the sensor loses the ball at a median of 62
  degrees and 44% of its outline is steeper than 70, against 16% of
  `target-01`'s edges and 49% of scene (iii)'s.
  (m) Remedy: an edge point is asked only what the surface cannot answer.
  Its distance from the reference's edge counts along a direction by
  1 - s / 0.05, where s is the share of the matched surface facing that
  direction (mean squared cosine), and not at all from s = 0.05 up. Along
  the plate of (i) that is the plate's length (s = 0.002); on the ball it
  is nothing (s = 0.12 or more). The ball's pairs with the block in view
  improved (0.032 and 0.061 mm to 0.010 and 0.018). The pairs with nothing
  but the ball in view did not: nothing in such a pair holds the turn, and
  a fit that follows what little speaks for it wandered 0.25 to 0.53 mm
  from a true seed. A survey off T3's grid (pairs 8 apart from frames
  12 + 60k, 38 each on `ball-10`, `target-01`, `target-03`) put a number on
  "holds": for each of the fit's six directions (a turn counted in
  millimetres at the cloud's radius about its centre), the sum of the rows'
  squared response to a millimetre along it over the number of surface
  points. Six ball pairs had a direction at 0.0005 to 0.0012 and all six
  wandered; from 0.0063 up every ball pair ended within 0.035 mm of the
  accepted seed; the targets were never below 0.038 and ended within 0.077.
  So: where the fit ended, a direction held by less than 0.003 is put back
  where the seed had it and the rest solved again with it fixed, and the
  fit reports how many directions it held back. Asked on the way instead of
  at the end it froze a pair that is held once the rest has settled (0.013
  to 0.338 mm), so it is asked at the end. After: from the accepted motion
  as the seed all 38 ball pairs end within 0.035 mm; from no motion 8 are
  beyond 0.05 mm and every one of them reports a direction held back (six
  with nothing but the ball in view, off by the turn itself, 1.8 to
  2.0 mm; two partly held, 0.06 and 0.2).
  (n) The module as it now stands, the same smokes again. The scenes of
  (h): one fin 0.005 mm, two ribs 0.007, the 4 mm step 0.024 (restart kept
  at 22 standard errors), a rib every 4 mm 0.004 (the surface answers there
  and the edges are not asked), nothing across it: the seed kept, 0.006
  from the truth. A ball alone (synthetic, 56 mm): three directions held
  back and the seed's turn kept; with a block beside it a 3 degree turn is
  found from no motion and nothing is held back. T1's first 70 frames, both
  seeds: median 0.005 mm, 95% within 0.010, worst 0.016, mean along the
  travel -0.0015, no restart, nothing held back, edges asked on 61 of 69
  pairs. T2's first 330: all placed, 16 keyframes, nothing held back, 13
  frames restarted, span error -0.260 mm, aim residual p95 0.394, worst
  0.421; 0.6 s a frame. `target-01`, the thin sample of (l): median
  0.014 mm, worst 0.045 (shipped 0.148 and 1.07), nothing held back, and
  the same from the accepted motion as the seed. `ball-10`, the same
  sample: ten pairs of 13 hold everything and end within 0.022 mm of the
  accepted poses (shipped, the same ten: median 0.058, worst 0.135); three
  hold directions back, two of them all three turns, and from no motion
  those two sit where the seed was, the whole turn away (2.01 and 1.90 mm;
  shipped 2.09 and 1.15, unsaid); the third 0.047. From the accepted motion
  all 13 end within 0.022 mm. One thing here was not foreseen and fails a
  line as written: over all 13 pairs the fit's 95% from no motion (1.95 mm)
  is worse than the shipped fit's (1.56), because the shipped fit went
  part of the way on one of the two pairs that nothing holds, by what
  cannot be told from luck (it is 1.15 and 2.09 mm off on the two).

  **Mechanism as amended** (`scanner3d.dense_fit`; this replaces
  "Mechanism under test" above): points and normals from the depth image,
  normals over a 3-pixel window, pixels beside a depth step of more than
  1 mm left out of the surface and kept, on the near side, as edge points,
  as are pixels on the near side of a patch of no return of 50 pixels or
  more. Target: every surface point of the reference and all its edge
  points. Source: 2200 surface points, picked to balance the directions
  their normals face while the fit is caught and searched and spread evenly
  over the image for the last fit, and at most 1500 edge points. Surface
  points are matched to the nearest and counted along its normal, within
  3 mm and then 1 mm, the worst tenth trimmed; edge points edge to edge at
  a quarter of the weight, and only along directions fewer than 0.05 of the
  matched normals face. A point that falls outside the reference frame's
  image (2 pixels' margin) is in neither the solve nor the cost. The search
  is (c)'s, and a restart replaces the seeded fit only when closer by 5
  standard errors point by point, each cost counted as at least 0.5 mm.
  Where the last fit ended, a direction held by less than 0.003 is put back
  where the seed had it, the rest solved again, and the count reported.
  Every seed is made a rotation again before use.

  **T3 as amended, before its registered run.** What T3 was written to
  show is no harm on real captures; its lines assumed every pair is held,
  and the survey of (m) shows that a ball with nothing beside it in view
  holds no turn, for this fit or for any (the shipped fit is 1.2 to 2.1 mm
  off on the same pairs and does not say so). A fit cannot be asked to
  find from no motion what the frames do not contain; it can be asked to
  say so, to be right wherever it does not say so, and to do no harm to a
  good seed. So, each acquisition, same pairs and same reference as
  registered: (1) no pair refused, from either seed; (2) over the pairs
  where the fit from no motion holds nothing back, median within 0.05 mm
  and 95% within 0.2 mm; (3) no pair from no motion further than 0.2 mm
  from the accepted poses without a direction reported held back; (4) from
  the accepted motion as the seed, over all pairs, median within 0.05 mm
  and 95% within 0.2 mm; (5) over the pairs of (2), median and 95% no
  worse than the shipped pair fit's on those same pairs. The lines as
  first registered are computed and printed beside these over all pairs,
  and where they fail it is said. What this gives up is said too: on pairs
  it holds back the fit is no better than its seed, so the product must
  give it one (the tracker's prediction; a closure without one must refuse
  a fit that held anything back), and that is a line for the product's
  test, not this one.
- 2026-11-11, **the fit's T3, the registered run** (this PC, the module as
  amended above; 92 pairs an acquisition, 8 frames apart from every 25th
  frame, 2 minutes each). All six meet the amended lines; the five targets
  also meet the lines as first registered; `ball-10` fails two of those, as
  the amendment said it would. Distance from the accepted poses' relative
  motion at the frame's centre, median / 95% / worst in mm:

  | acquisition | fit, from no motion | shipped pair fit, same pairs | held back | restarts kept |
  |---|---|---|---|---|
  | `target-01` | 0.015 / 0.051 / 0.079 | 0.130 / 0.902 / 2.762 | 0 | 5 |
  | `target-02` | 0.015 / 0.044 / 0.105 | 0.114 / 1.791 / 2.220 | 0 | 6 |
  | `target-03` | 0.017 / 0.065 / 0.108 | 0.146 / 1.660 / 2.972 | 0 | 6 |
  | `target-04` | 0.015 / 0.048 / 0.087 | 0.166 / 1.699 / 3.484 | 0 | 4 |
  | `target-05` | 0.016 / 0.062 / 0.082 | 0.138 / 1.661 / 2.503 | 0 | 3 |
  | `ball-10`, 74 pairs all held | 0.012 / 0.033 / 0.070 | 0.070 / 0.213 / 0.956 | | |
  | `ball-10`, all 92 | 0.015 / 1.980 / 2.049 | 0.098 / 1.488 / 2.247 | 18 pairs | 2 |

  From the accepted motion as the seed the targets end where they end from
  no motion (the same figures to the third decimal), and all 92 ball pairs
  end within 0.038 mm (median 0.012; 16 pairs hold a direction back and
  keep the seed's there). No pair of any acquisition is further than 0.2 mm
  from the accepted poses without saying it held a direction back. The
  ball's 18 are two runs of frames (650 to 858 and 1600 to 1808) where the
  block is out of sight: from no motion 15 of them sit the whole turn away
  (1.8 to 2.0 mm), which is what holding back means with no motion as the
  seed, and the shipped fit on the same 18 is 0.17 to 2.25 mm off and says
  nothing. As first registered, `ball-10` fails "95% within 0.2 mm" (1.98)
  and "no worse than the shipped fit" (95%: 1.98 against 1.49), on those
  pairs alone. Two things not asked for and worth keeping: on the printed
  target the shipped pair fit is a tenth of a millimetre off at the median
  and one to three millimetres off on its worst pairs of every acquisition
  (the real counterpart of the part's slide; the accepted poses were made
  by the turntable model, not by it), and the restarts that mattered (18 to
  23 standard errors, 1.5 to 3 mm) are all on pairs where under 2% of the
  surface faces the direction searched; the other restarts recorded as kept
  are just over the 5 and end where the seeded fit ends. Two ball pairs
  (850 and 1800) kept a restart at 11 and 9 standard errors and are 0.38
  and 0.05 mm off from no motion, each reporting one direction held back:
  the search moving a fit that the frames do not hold, said and not hidden,
  and not seen from the accepted seed. Evidence:
  `20261111-stage4-part/dense-fit/registered/t3/`, with the module and tool
  as run (and their hashes) in `dense-fit/module-as-registered/`.
- 2026-11-11, **the fit's T1 and T2, the registered run: T2 on the table
  fails, by a slide; its cause; the fit amended, and all three tests to be
  run again** (fleet, core, the module as it stood for T3 above).
  T1, 1013 adjacent pairs a scene, from both seeds, met its three lines on
  both scenes. In mm at the frame's centre against the truth:

  | scene | median | 99% (line 0.05) | worst (line 0.3) | mean along travel (line 0.005) |
  |---|---|---|---|---|
  | part alone | 0.0040 | 0.0115 | 0.0160 | -0.00045 |
  | on the table | 0.0046 | 0.0179 | 0.0352 | -0.0007 |

  No pair kept a restart or held a direction back; edges were heard on 590
  and 702 pairs. T2, the chain: alone, all 1014 placed on 46 keyframes,
  span error -0.151 mm, aim residual median 0.21, 95% 0.515, worst 0.591
  (pass, line 1.1). On the table, all 1014 placed on 58 keyframes, span
  error -0.152 mm, aim residual median 0.931, **95% 2.23**, worst 2.286:
  **fail**. The span is right because both of its ends lie after the fault;
  over all pairs of frames the span error runs from -3.18 to +2.77 mm,
  which is one step of 3 mm and not drift. The registration said a failure
  by a slide is not carried forward for the closures to mend, so the cause
  was found first.

  **Cause** (this PC, the table chain run again with every frame held
  against the truth). One fit: frame 290 onto keyframe 277, 22 mm along
  from it, ends 2.98 mm from the truth, and every later frame carries it
  (2.78 to 2.95 mm to the end). Its seed was 0.07 mm from the truth. From
  that seed the first solve (partners within 3 mm) walked 2.36 mm in
  fifteen rounds; the same solve without the edge points stayed at 0.011
  mm, and from the true seed the whole fit ends 0.05 mm away, so there are
  two minima and the edges led to the wrong one. At the truth, of the
  frame's edge points inside the keyframe's image, 64% have a keyframe edge
  within 3 mm and 41% within 0.5 mm. Those without are on two walls (640 of
  the 719 between x = 140 and 150, 252 of the 390 between 100 and 110,
  heights 4 to 9 mm), and where they project the keyframe's camera saw
  something 8 to 15 mm nearer: they are rib faces turned towards the frame
  and away from the keyframe, hidden from it behind their own rib. A wall
  seen aslant is edge points all over (each pixel more than 1 mm deeper
  than the next), so a hidden face is some hundreds of them with the
  edges of the rib's near face a rib's thickness away, and they carry the
  fit that far. Made again on the tests' plate with one rib 3 mm thick and
  14 tall, the frame and its reference 22 mm apart on either side of it:
  from the TRUE seed the fit ends 2.97 mm away (1.96 for a rib 2 mm
  thick). Not looked into: why the chain of the part alone met no such
  pair (same ribs, other keyframes); it passed, it was not shown immune.

  **Amendment.** The fit already leaves out a point that falls outside the
  reference's image, because the reference could not have seen it. It now
  also leaves out a point the reference's camera had something in front
  of: each frame's view keeps the furthest return at each pixel and its
  eight neighbours, and a source point more than 3 mm beyond that is
  hidden, in every solve and in the cost. First tried with the allowance
  equal to each solve's own gate (1 mm in the fine solves): it mends frame
  290 and breaks an existing test, the 2.8 mm step along the one-fin plate
  from no seed, which ends 0.56 mm short. A frame a fraction of a
  millimetre out of place across a wall seen aslant has that wall many
  millimetres behind the reference's along the ray, and those are the
  points that bring it home. At 3 mm in every solve the step from no seed
  ends 0.013 mm away (0.005 before the amendment). What it does not do,
  said now: a face hidden by less than 3 mm along the ray (a thin plate
  seen nearly square from both sides) is still counted, and a wall more
  than 3 mm behind the reference's along the ray pulls nothing until the
  rest of the frame has brought it nearer.

  Smokes on the amended module (this PC, recorded as such): the chain from
  keyframe 277 on its own seeds, frames 278 to 293, each 0.001 to 0.056 mm
  from the truth (290: 0.053, cost 0.126 against 0.222); the rib scene from
  the true seed 0.03 to 0.06 mm over nine arrangements (rib 3 or 2 mm, a
  second fin or none, three pairs of places); the module's 21 tests and the
  tracker switch's 7 by hand, with one new test that fails without the
  amendment (the rib scene: unseen, 2.5 to 3.5 mm; seen, under 0.1).
  T1, T2 and T3 and their lines stand as written, T3's as amended above. A
  change of mechanism voids the runs before it: all three are run again on
  this module, and the runs above stay recorded as runs of the earlier
  one. Evidence: `20261111-stage4-part/dense-fit/registered/t1-t2/`,
  `dense-fit/t2-table-cause/`, and the module as amended with its hashes in
  `dense-fit/module-as-amended-hidden/`.
- 2026-11-11, **the fit's T3 again, on the amended module** (this PC, the
  module of `dense-fit/module-as-amended-hidden/`, the tool unchanged). All
  six acquisitions meet the amended lines, and no figure moved by more than
  0.002 mm from the run above. In mm, median / 95% / worst over 92 pairs:

  | acquisition | fit, from no motion | shipped pair fit, same pairs | restarts kept |
  |---|---|---|---|
  | target-01 | 0.015 / 0.051 / 0.078 | 0.130 / 0.902 / 2.762 | 6 |
  | target-02 | 0.015 / 0.043 / 0.103 | 0.114 / 1.791 / 2.220 | 6 |
  | target-03 | 0.017 / 0.065 / 0.108 | 0.146 / 1.660 / 2.972 | 6 |
  | target-04 | 0.015 / 0.048 / 0.088 | 0.166 / 1.699 / 3.484 | 4 |
  | target-05 | 0.016 / 0.061 / 0.082 | 0.138 / 1.661 / 2.503 | 3 |
  | ball-10, where nothing is held back (74) | 0.012 / 0.033 / 0.070 | 0.070 / 0.213 / 0.956 | 2 |

  `ball-10` over all 92 pairs is 0.015 / 1.980 / 2.049 with 18 held back
  (the block out of view, the turn left where no motion put it and said to
  be), and from the accepted poses 0.012 / 0.031 / 0.038 with 16 held
  back; as before it fails two of the lines as first registered (95% and
  no worse than shipped over all pairs) and meets the amended ones. T1 and
  T2 on this module are on the fleet. Evidence:
  `20261111-stage4-part/dense-fit/registered-2/t3/`.
- 2026-11-11, **the pipeline has handed the pose graph its chain backwards
  since its first commit; mended.** Found while writing the closures of
  the entry below, by checking which way round an edge is read. A
  `PoseEdge(i, j, T)` holds T carrying frame i's coordinates into frame
  j's: `edge_residual` reads it so, and the revisit detector's edges are
  so. `reconstruct_sweep` built each step of the chain as frame i's
  coordinates into frame i-1's, the inverse, from 2026-08-25 on. Held
  against a chain that turns 3 degrees and travels 2.8 mm a frame, the
  chain's own steps as the pipeline wrote them disagree with the chain by
  6 degrees and 5.6 to 5.8 mm each; written the right way round, by
  nothing. Its cost, on poses that are exactly right: a two-lap orbit of 80
  frames at 170 mm with ten true closures between the laps, optimised from
  the truth, ends 242 mm from it (244 with the robust weights); with the
  steps the right way round, 0.0. Why it was not seen: the result is kept
  only when the held-out revisits agree better after than before, in
  rotation alone, so on most captures a graph fed this was refused and the
  chain returned (the suite's looping fixture: refused until now, and now
  accepted, held-out median 0.384 to 0.260 degrees); and the turntable
  model does not use this graph. Where it was accepted it was accepted on
  rotation, whatever it did to position. The steps are now written as the
  graph reads them, with a test that the chain handed over agrees with
  itself to 1e-6. **This changes the shipped path with the switch off**:
  wherever revisits are found the optimiser now works on a true graph, so
  the shipped figures recorded before today (R8's 0.09 mm, the part
  check's -118.6 mm) are figures of the old graph, and the controls below
  are run again and not quoted. Not changed, and a weakness: the held-out
  comparison still reads rotation only. Evidence:
  `20261111-stage4-part/dense-fit/switch/edge-probe.log`.
- 2026-11-11, **the switch: the fit in the tracker, and closures the chain
  offers and the fit signs.** What exists, off by default
  (`IncrementalTracker(dense=True)`, `reconstruct_sweep(dense_frame=...)`,
  `--dense` on the part check and on R8's step 1): each candidate the
  tracker would fit on thinned clouds is fitted by `fit_pair` on the depth
  images instead (the last keyframe, or the model's frames merged, each
  with its own view), and read by the gates a thinned fit is read by. On
  the part's first 110 frames alone (a straight pass, tracker only) all
  110 are placed, each within 0.165 mm of the truth; the shipped tracker
  places 79 and is 265 mm out by the end.
  Three things between that and a registered sweep, each found on those
  110 frames through the whole pipeline (smokes; they printed numbers):
  (1) **The revisit detector signs pairs that are not revisits.** Given the
  TRUE poses of the straight pass it verified 48 of 60 candidates, every
  one a pair of frames 103 to 130 mm apart along the part, its closure off
  by that much, rmse 1.2 to 1.5 mm: a plate, a rail and a lip look the same
  from anywhere along them to thinned clouds. Through the pipeline, with
  the tracker's 110 good placements going in, the frames came out 88 mm
  from the truth (median; 280 at worst). So with the switch on, revisits
  are not searched for by appearance. The chain offers them: two frames at
  least the usual gap apart in the sweep that the chain has looking at the
  same place (the detector's own 12 degrees and 20 mm), one later partner
  a frame, at most 60 spread along the sweep. Each is fitted by `fit_pair`
  from where the chain has it and believed only when the fit exists, holds
  no direction back, passes the adjacent gates, and its place is marked
  (below). What this gives up, said now: a revisit the chain has drifted
  from by more than the fit reaches (3 mm, 6 along the direction least
  held) is offered from the wrong place and refused, and the chain goes
  out uncorrected and says so.
  (2) **The joint refinement undoes the fit** (agent; the owner may
  override). It fits thinned clouds pair by pair, the fit the dense one
  replaces: with the switch on and refinement run, frames 10 and 20 were
  0.029 and 0.009 mm from the truth and frame 30 was 22 mm; given frames
  at the truth, its passes moved them 0.2 to 0.7 mm. With the switch on it
  is not run, and the report says so and why.
  (3) **Where nothing marks the place the fit agrees with any seed, and
  that is not a closure.** The first test of the closures failed: two
  frames 39 mm apart along the tests' plate with one fin, given to the
  chain as the same place, came back signed (0.96 matched, nothing held
  back, moved 0.005 mm). The fit asks edge points about the direction the
  surface does not face, each against the nearest edge point of the
  reference; the rail's and the lip's edges run along that direction, so
  every point of them has a partner wherever the frame is, and their rows
  speak for the direction (0.099 against the 0.003 that holds it; 0.0014
  without the edges) on a plate with nothing on it as on one with a fin in
  the wrong place. From a seed worth keeping that is the right answer, and
  T1 to T3 measure that; as evidence that the seed was right it is none,
  and a closure that is the chain holds the chain where it is against the
  closures that would correct it. `fit_pair` is not changed (T1 to T3
  stand for it). Added beside it, `marked_by`: the frame's points, costed
  as the fit's own search costs a restart, where the fit put them and 2 mm
  either way along the direction it holds least; the place is marked when
  both shifts cost by 5 standard errors, the figure the search already
  asks of a restart, set before these were measured and not moved after:

  | pairs | marked, standard errors |
  |---|---|
  | one fin, true places, 0 to 14 mm apart | 19.1 to 23.8 |
  | one wall 3 mm thick, true places | 12.9 to 14.0 |
  | ribs every 4 mm, true places | 10.9 to 14.4 |
  | Stage 2 targets 01 and 04, real, 8 frames apart (184 pairs) | 7.4 at the least, median 31 |
  | `ball-10` with its block, real (76 pairs not held back) | 43.8 at the least, median 51 |
  | plate with nothing on it, any placing | 0.0 |
  | one fin or one wall, 14 to 56 mm apart, placed together | -2.1 to 0.5 |
  | ribs every 4 mm, 14 to 56 mm apart, placed together | 13.4 to 15.2 |

  The last row is the limit, said now: a pattern that repeats marks every
  one of its places alike, and a chain out by whole periods of it is signed
  there (the fit's own test already says a repeated pattern keeps the fit
  its seed led to). And the least real figure, 7.4, is not far above 5: a
  true closure on a part with little across its weakest direction can be
  refused, which costs a correction and not a wrong one.
  Tests by hand on this PC (the suite runs on the fleet): the module's 22,
  the switch's and the closures' 11, the pipeline's new one. Evidence:
  `20261111-stage4-part/dense-fit/switch/` (the probes), `dense-fit/smokes/`.
- 2026-11-11, **the switch's own lines, written before any run of them.**
  The entry that registered T1 to T3 said the product's lines are given
  their numbers when the switch exists. Synthetic first; every run on the
  fleet, the shipped control run beside it on the same code (the graph's
  mend above changes it).
  P1, the part check with `--dense`, alone and on the table, all 1014
  frames: its own two lines (span error at most 1.1 mm, aim residual 95%
  at most 1.1 mm) and at least 964 frames placed (95%: the owner's rule
  drops a frame that cannot be placed, and a check passed on the easy
  frames alone is not passed). Reported beside them: closures offered,
  tried, signed and refused by reason, whether the graph was kept, and the
  span over all pairs of frames at the two ends.
  P2, R8's step 1 with `--dense`, 850 frames: its own two lines (1.1 mm
  both) with all 850 placed, as the shipped path placed them; and no harm
  on the shape the shipped path already holds, as a figure: aim residual
  95% at most 0.1 mm (shipped before the mend: 0.025; four times that, a
  tenth of the tolerance) and the span over all pairs within 0.3 mm
  (shipped: -0.08 to +0.09). R8 has two loops, so this is also the first
  run in which true revisits are offered and signed: none signed is a fail
  of the closures whatever the span reads.
  If P1 fails by a slide or a step, the cause is found before anything is
  changed, as for T2. If it fails by drift with the closures signed and the
  graph kept, the graph is what is looked at next; with the closures
  refused, their reach. Time is reported and has no line yet: the fit
  takes 0.9 s and the tracker 2.7 s a frame, which the window cannot live
  with, and making it faster changes the mechanism and voids T1 to T3, so
  it waits for these.
  P3 and P4, the real captures (Stage 2's six placed frame by frame, and
  the bank placed no worse), need the switch on the command line, which
  does not exist yet; their numbers are written when it does and before
  either is run.
- 2026-11-11, a smoke of the switch through the whole pipeline, recorded
  because it printed numbers (this PC, the part's first 110 frames alone,
  a straight pass; not a registered run). Switch on: 110 of 110 placed,
  centre error against the truth 0.081 mm (median), 0.174 (95%), 0.190 at
  worst, no closure offered (there is no revisit, and the chain says so),
  refinement not run, 251 s. Before the three changes of the entry above
  the same frames came out 88 mm (median) from the truth. Switch off, on
  the mended graph: 79 placed, 13.5 mm (median) and 199 at worst, 16
  revisits found on a pass that has none (before the mend: 87.8 and 267).
  Evidence: `20261111-stage4-part/dense-fit/switch/smoke-part-110-bare-closures.*`.
- 2026-11-11, **the fit's T1 and T2 again, on the module amended for
  hidden faces: T2 alone now fails, by a step; its cause; the fit amended
  a second time, and all three tests to be run a third.** (Fleet, heavy,
  the module of `dense-fit/module-as-amended-hidden/`; this run was
  submitted before the closures, the graph's mend and `marked_by`, none of
  which it uses.) T1 met its lines on both scenes as before (alone: median
  0.0040, 99% 0.0115, worst 0.0160, mean along travel -0.00046; on the
  table: 0.0046, 0.0179, 0.0353, -0.0007; nothing held back or refused).
  T2 on the table, which failed, passes: all 1014 placed on 58 keyframes,
  span error -0.181 mm (all pairs -0.254 to -0.148), aim residual median
  0.112, 95% 0.254, worst 0.314. T2 alone, which passed, **fails**: all
  1014 placed on 47 keyframes, span error +3.023 mm (all pairs -3.52 to
  +3.53), aim residual median 3.1, **95% 12.2**, worst 12.4.
  **Cause** (this PC, the chain alone run again with every frame held
  against the truth). Three fits step, each a frame onto a keyframe taken
  from far round the part's end, where the camera turns about it: frame
  220 onto keyframe 136 (86 degrees of azimuth apart; 0.6 mm), 777 and 778
  onto 703 (128 degrees; 2.8 and 3.0 mm, and 778 becomes the next
  keyframe), 984 onto 902 (126 degrees; 2.1 mm). The 12 mm is the second
  of these turned through the rest of the lap. Each fails from the TRUE
  seed, with the hidden-face test and without it (2.8, 2.1 and 2.7 mm
  either way before the search), and stays at the truth without the edge
  points (0.015, 0.039, 0.049): the amendment did not cause it, the run
  before it met no such pair by the luck of where its keyframes fell,
  which that entry said had not been looked into. What the edges say
  there: at the true placement 180 to 270 of a frame's edge points have
  their nearest keyframe edge more than 1 mm off, 2.1 mm on average and
  all one way, across the part, on the tops of the rail (4 mm wide) and
  the ribs. Seen from one side a rail shows the edge along one side of its
  top, where the surface drops away from the camera; from the other side
  it shows the other edge. Nearest edge to nearest edge, the frame is
  drawn across by the rail's width. It comes on at once and not by
  degrees: onto keyframe 136 every sixth frame up to 80 degrees of azimuth
  round fits to 0.002 to 0.03 mm from the truth with the edges or without,
  and the frame at 86 walks 2.2; onto 703 they hold to 0.04 up to 125
  degrees. The keyframe rule (70% matched) keeps a keyframe that far round
  because at 60 degrees of elevation the plate's top is seen from every
  side.
  **Amendment.** Each edge point now carries which way the surface drops
  away from it across the image, and its partner is the nearest reference
  edge, among the 16 nearest, that drops within 60 degrees of the same
  way; one with none has no partner, in the solve and in the cost. At the
  true placement the right partners agree by 0.78 and more (0.46 at the
  worst twentieth on the pairs furthest round) and the wrong ones sit at
  -0.5 to 0.3. Tried first with any drop on the same side (cosine above
  zero): two of the three fits come home (0.13, 0.11 mm) and 220 onto 136
  is left 0.34 out, its wrong partners at 0.3; at 60 degrees the three end
  0.018, 0.094 and 0.096 mm from the truth, from the truth as the seed.
  This also answers the table's frame 290 by another road (its hidden
  wall's edges drop the other way from the rib's near edge); the
  hidden-face test stays, being true of surface points as well. Two new
  tests fail without it (the tests' plate with its fin from opposite
  sides at 60 degrees: 0.03 mm, 0.45 with nearest partners). Not changed:
  T2's keyframe rule, which is the test's and not the product's. Said now:
  a frame and a reference from opposite sides share few edges at all, so
  along a shape only edges mark, such a pair is held back or refused more
  often than before, which is the honest answer (the tests' bare plate
  from opposite sides now reports a direction held back where it reported
  none and walked 4.7 mm).
  T1, T2 and T3 and their lines stand as written. All three are run again
  on this module; the two runs before stay recorded as runs of the
  modules they were. `marked_by` and the closures use the same partners,
  and the table of the entry above was measured before this amendment:
  it is measured again with them. Evidence:
  `20261111-stage4-part/dense-fit/registered-2/t1-t2/`,
  `dense-fit/t2-bare-cause/`.
- 2026-11-11, **the twice-amended fit on T2's chain, here, before the
  third run: on the table it holds, alone it still steps; the cause is the
  chain's keyframe rule and not the fit; the rule amended, T2's lines as
  written.** (This PC, both chains with every frame held against the
  truth; a smoke, not the registered run.) On the table: all 1013 fits
  placed on 58 keyframes, 0.108 mm from the truth in the middle, 0.305 at
  worst, the worst single fit 0.136 from its keyframe. Alone: the three
  steps of the entry above are gone, and one new one: frames 795 to 797
  onto keyframe 703 end 1.9, 5.0 and 1.9 mm out, and the chain carries
  3.0 mm from there to the end.
  **Cause.** Keyframe 703 is the last frame before the camera turns about
  the part's end at 60 degrees of elevation, and it is still the keyframe
  160 degrees of azimuth later: looking that steeply down, 78% of every
  frame round the end finds the plate's top, so the 70% rule never lets it
  go. By then the two views face each other across the part. Nothing they
  both see faces across it (0.5 to 4% of the matched surface), so that
  direction is held by edges alone, and the edges the two views have are
  mostly different ones: at the true placement, of 478 partnered edge
  points 126 have their partner 1 to 3 mm off and 70 more 0.3 to 1 mm, and
  they drop the same way as their partners (0.58 to 0.79), so the
  same-side rule passes them. They are not the two sides of one rail: one
  view has a wall's top edge where it hides what is behind, the other has
  the face below that edge where it stands against nothing (the end
  face's points 2.5 to 3 mm under the end wall's top edge are the
  plainest), and both drop outward. Fitted from the TRUE seed onto 703 the
  frames are within 0.013 mm up to 62 degrees round, 0.07 at 107, 0.10 to
  0.47 from 137 to 157, the fit's cost below the truth's own; the chain's
  seed, 0.5 mm out by then, tips frame 795 into another hollow. On the
  table there is no background to stand against and the chain holds.
  **What is changed, and what is not.** The fit is not changed: an edge
  seen as a step from one side and as an outline from the other cannot be
  told apart by which way it drops, and a rule on how far round the
  reference was seen from has no number that this was not just tuned to.
  T2's chain is changed, the registered wording amended: a new keyframe
  when fewer than 70% of the frame's points find the keyframe, **or when
  the frame has turned more than 30 degrees from it**. This is the test's
  rule coming towards the product's and not past it: the tracker keeps a
  keyframe every 6 degrees and fits onto the nearest. The entry above said
  this rule was not changed; it is now, on this evidence, before the third
  run and with its lines untouched. Smoke of the amended chain alone over
  the three ends it has to round, each begun at the truth: frames 700 to
  830 on 8 keyframes, 0.104 mm at worst, the worst single fit 0.053 from
  its keyframe; 100 to 290, 0.135 and 0.070; 900 to 1013, 0.054 and 0.031.
  T2 as first registered is not run again on this module: alone it fails,
  as above. **Left open, and said:** the product's model reference is the
  nearest 8 of at most 12 keyframes and the recent frames, so on a long
  capture it can hold a frame from far round; there the recent frames'
  edges are nearer than the wrong ones and are taken first, which the
  part check with the switch on (P1) will show or not.
  `marked_by` measured again with the same-side partners: rendered pairs
  at their true places 10.9 to 24.0 standard errors (10.9 to 23.8 before),
  Stage 2's `target-01` and `target-04` 7.4 and 8.6 at the least, 29.8 and
  30.4 in the middle, `ball-10` 43.8 and 50.6; a bare plate 0.0; one fin
  or one wall slid 14 to 56 mm, -3.9 to 0.5 (-2.1 to 0.5); the ribs slid
  whole periods 13.4 to 15.2 as before. The line of 5 stands.
  Evidence: `20261111-stage4-part/dense-fit/t2-bare-cause/`
  (`chain-debug-*-after.*`, `arc_probe.py`, `edge_bias_probe*.py`,
  `arc-chain-probe-bare.log`), `dense-fit/switch/mark-*-drops.log`.
- 2026-11-11, **the fit's T1, T2 and T3 a third time, on the module with
  same-side edges and the chain with its turn rule: all three meet their
  lines.** (T1 and T2 on the fleet, heavy; T3 on this PC; the module of
  `dense-fit/module-as-amended-drops/`, hashes there.) T1, each seed and
  each scene, 1013 pairs, none refused or held back: alone, median 0.0040
  mm, 99% 0.0116, worst 0.0160, mean along travel -0.00046; on the table
  0.0046, 0.0175, 0.0352, -0.0007. T2, the chain as amended in the entry
  above (not the chain first registered, which alone still fails): alone,
  all 1014 placed on 63 keyframes, none held back, span error -0.122 mm
  (all pairs of frames at the two ends -0.329 to -0.044), aim residual
  median 0.124, 95% 0.232, worst 0.314; on the table, 67 keyframes, span
  -0.208 (-0.263 to -0.137), aim residual 0.118, 0.199, 0.245. Both
  within 1.1 mm, and by five times. T3, six acquisitions, 92 pairs each
  eight frames apart: the five targets median 0.015 to 0.019 mm, 95% 0.045
  to 0.063, worst 0.074 to 0.126 (the shipped pair fit on the same pairs:
  median 0.11 to 0.17, 95% 0.90 to 1.79); `ball-10` to the digit what it
  was (0.012, 0.033, 0.070 where every direction is held, 18 pairs held
  back about the ball's own axis, as amended for it). The targeted tests
  beside it on the fleet: 68 passed, the command-line switch's among
  them, which had not been run anywhere. The fit took 0.59 s a pair on
  the fleet's guest. Three runs, three modules; each failure was a cause
  found and recorded before the next: hidden faces, the two sides of a
  rail, and the test chain's own keyframe held too far round. The switch
  goes to its own lines, P2 and then P1, one fleet job at a time.
  Evidence: `20261111-stage4-part/dense-fit/registered-3/`.
- 2026-11-11, **P2, the switch on R8's two loops: met, every line, and the
  closures' first true revisits all signed.** (Fleet, core; R8's step 1
  with `--dense`, the module of `module-as-amended-drops/`.) All 850
  frames placed, none dropped. Span error +0.011 mm (line 1.1); over all
  89112 pairs of frames at the two ends -0.031 to +0.038 (line: within
  0.3; shipped before the graph's mend -0.08 to +0.09). Aim residual
  median 0.016, 95% 0.037 (lines 1.1 and, for no harm, 0.1), worst 0.053.
  Closures: 29 offered by the chain, 29 tried, 29 signed, none refused.
  Registration took 1530 s for 850 frames on the fleet's guest (1.8 s a
  frame), which has no line. The shipped control on this code is in the
  job after P1's and is recorded when it is back; this entry's verdict
  does not wait on it, its lines being the switch's own. Evidence:
  `20261111-stage4-part/dense-fit/switch/p2/`.
- 2026-11-11, **P1, the part check with the switch on: alone it is met;
  on the table it fails, by losing its place at frame 275 and never
  finding it again.** (Fleet, core, one job a scene; the module of
  `module-as-amended-drops/`.) Alone: all 1014 frames placed (913 by the
  model reference, 100 adjacent), span error -0.135 mm (all pairs -0.160
  to -0.081), aim residual median 0.088, 95% 0.165, worst 0.175; 29
  closures offered, 29 signed (marked by 26 to 50 standard errors, each
  within 0.03 mm of where the chain had it), the graph kept, its robust
  fit setting one of the 29 aside, which one not reported; 2243 s. This
  is the scene the shipped tracker slid 118 mm along. On the table: 275
  of 1014 placed, against a line of 964. Frames 0 to 274 read well (span
  between frames 1 and 242 -0.117 mm, aim residual 95% 0.082), frame 275
  has no candidate, and every frame after it is refused, most with no
  reference tried ("too little of the frame lies on the reference"): the
  tracker offers each next frame from where it last stood, which the
  camera has left. No closure is offered, there being no second pass among
  the placed. Two faults, then, and the second is the owner's rule broken
  (a loss must never end a scan): why frame 275 had no candidate, at the
  end of the turn round the part's right end, and why nothing re-found the
  place. The cause of each is found before anything is changed. Evidence:
  `20261111-stage4-part/dense-fit/switch/p1/`.
- 2026-11-11, **why P1 lost its place on the table: the table itself came
  and went, a fault of the check's scene; and a frame that is mostly new
  is refused however well it fits, a fault of the tracker's that the scene
  only uncovered. The scene is mended; every on-table run is to be run
  again; the tracker's is recorded and left for Stage 3.** (This PC: the
  first 290 frames through the pipeline again, which lost frame 275 as
  the fleet did, then the pairs and the images themselves.)
  The check's table was a slab whose top was two triangles 700 mm long,
  and the renderer drops a triangle with a corner behind the camera and
  does not clip it. So the top went out by half or whole whenever the
  camera looked away from a corner of the table: of the first lap's 572
  frames about half hold less than half the table they should, frames
  around 182 to 274 hold none of it, and at frame 275 all of it is back
  at once (64672 points in frame 274, 183676 in 275). The second lap, at
  60 degrees, loses it near the ends of both straight passes. Frame 275
  fitted onto 274 is 0.007 mm from the truth with every direction held;
  36% of it finds 274, because the other 64% is table 274 does not have,
  and the tracker's gate asks 55% of the frame to land on its reference,
  for the adjacent, the keyframe and the model alike. Every later frame
  holds the table too and is offered against the same last placed frame,
  so each is refused in turn; the coarse recovery finds the orientation
  and is refused by the same gate (0.35). T2's chain has no such gate and
  took a new keyframe there, which is why T2 on the table passed over it.
  **The scene.** Its top is now in 25 mm cells (`stage4_part_check.slab`),
  which a triangle reaching behind the camera cannot bring inside the
  band; rendered again every 26th frame, each holds 217 to 256 thousand
  returns where the scene as it was held 65 to 256. This changes what "on
  the table" has meant in every run so far: T1 and T2 on the table (three
  runs), P1 on the table and the shipped part check on the table were all
  of a table that came and went. They stay recorded as runs of that
  scene. The causes found on it (hidden faces at frame 290, the same-side
  edges) were shown on pairs fitted from the truth and stand. T1, T2 and
  P1 on the table are run again on the mended scene, lines as written;
  alone, and R8, have no table and stand.
  **The tracker.** That a frame cannot be placed because most of it is
  new, when all of what it was placed against lies inside it, is a fault
  whatever uncovered it: a bench coming inside the depth band as the
  scanner tips towards it would do the same, and after it nothing is
  placed again, which is the owner's rule broken (a loss must never end a
  scan). It is in the gates the shipped path shares, so it is not changed
  on the strength of a scene that was wrong. Recorded for Stage 3 with
  the first thing to try: count the overlap from whichever of the two
  holds the other (the share of the reference's points, among those the
  frame's camera could see, that find the frame), judged on Sitting 3's
  hand-held captures and on a scene built to do it honestly.
  Evidence: `20261111-stage4-part/dense-fit/switch/p1/table-cause/`.
- 2026-11-11, **P3 and P4, the switch on real captures: their lines,
  written before either is run.** The switch is on the command line now
  (`reconstruct --no-turntable --dense-fit`). That command writes no poses
  for a registration its checks refuse, and a failed run is the one that
  most needs reading, so both run through a helper that takes the
  command's steps up to the coherence check and writes the poses whatever
  the checks say (`fbf_check.py`, filed with the evidence). Every capture
  is placed frame by frame and never by the turntable model, switch on and
  switch off in the same job on the same code, and both sets of poses are
  read by `tools/drift_against_truth.py` against the CAD or the ball.
  **P3, Stage 2's six in range**: the five target acquisitions and
  `ball-10` with its block, band 60-250, from the fleet's packs, which
  hold every second frame (about 1150 of 2300: twice the step between
  frames that the recipe's rate gives, said because it is the harder case
  and is not what the window would be given). The tool's floor on these
  captures under the turntable model's poses is 0.19 to 0.20 mm at the
  95th percentile for the target and 0.24 for the ball. Lines, switch on,
  each of the six:
  (a) at least 95% of the frames placed;
  (b) error from the start, 95th percentile over the frames the tool
  reads, at most 0.45 mm on a target and 0.37 on the ball: the tighter of
  each object's own Stage 2 tolerances, with the tool's floor inside it,
  so about a quarter of a millimetre is left for the chain over 2.2 turns;
  (c) no worse than the switch off by more than 0.1 mm at that same
  figure, wherever the switch off places 95% too;
  (d) the coherence check does not refuse a capture that meets (b).
  Five of six is not a pass: a capture that fails is looked at frame by
  frame for a step or a slide and the cause found before anything changes,
  as for T2. Reported without a line: the switch off (the first reading of
  the shipped chain on captures in range), frames held back, closures
  offered, tried, signed and refused by reason, whether the graph was
  kept, and the time. `ball-10` is read knowing that nothing holds the
  ball's turn while its block is out of view (18 of T3's pairs): its
  centre is what the tool reads, and a wander there fails (b) like any
  other.
  **P4, the bank, no harm out of range**: the 14 captures of the target
  that the bank reading found registered frame by frame (4.5 frames a
  second, 20 ms, 200 to 273 mm), band 60-300 as that reading used. Nothing
  is tuned on them. Lines: of the captures the switch off holds within
  1.64 mm from the start at the 95th percentile (twice the floor out of
  range, the figure the bank reading was read clear of), none reads over
  1.64 with the switch on, and each places at least 95% of the frames the
  switch off places. The switch off is run again and not taken from the
  bank reading, because the graph's mend changed it. Reported: the four
  captures that reading found failing, each way. P4 failing is a reason to
  leave the switch off for captures like these and say so, and not by
  itself a reason to change the fit on data out of range.
  Order on the fleet, one job at a time: the three runs on the mended
  table, then P3, then P4.
  A smoke, recorded because it printed numbers (this PC, every second one
  of `target-01`'s first 28 frames, to see that the helper runs): 14 of 14
  placed each way; the switch on read 0.01 mm at the 95th percentile and
  worst, the switch off's poses were not read. No revisit, so it says
  nothing of (b).
- 2026-11-11, the shipped path beside P2 and P1, on the same code (fleet,
  core; the switch off, the graph's mend in). **R8**: 850 placed, span
  error -0.002 mm (all pairs -0.076 to +0.096), aim residual 0.008 median,
  0.023 at 95%, 0.084 worst, 1301 s. So on the shape the shipped path
  holds, the switch reads 0.037 against 0.023 at 95% and -0.031 to +0.038
  against -0.076 to +0.096 over all pairs: P2's no-harm figures stand as
  met beside their control, and the switch took 1530 s to the shipped
  path's 1301. **The part alone**: 983 of 1014 placed, span error
  -215 mm, aim residual 72 mm median and 183 at 95%; 34 revisits found
  and the joint refinement adopted. The switch on the same frames: 1014
  placed, -0.135 mm, 0.165 at 95%. **The part on the table as it was**
  (the table that came and went): 952 placed, -109 mm, 225 at 95%; kept
  as a run of that scene and run again on the mended one.
  Evidence: `dense-fit/switch/p2/r8-shipped/`, `switch/p1/shipped-control/`.
- 2026-11-11, **the fit's T1 and T2 on the mended table: both meet their
  lines.** (Fleet, core; the module of `module-as-amended-drops/`, the
  chain's turn rule, the table in 25 mm cells; lines as written.)
  T1, each frame onto the one before, 1013 pairs: median 0.0055 mm, 99%
  0.0191, worst 0.0352, mean along travel -0.0006, none refused, none held
  back, the same from no motion (8 restarts). The table as it was read
  0.0046, 0.0175, 0.0352.
  T2, the chain: all 1014 placed on 72 keyframes, span error -0.195 mm
  (all pairs -0.313 to -0.159), aim residual 0.149 median, 0.247 at 95%,
  0.265 worst, nothing held back, 9 restarts. The table as it was read
  -0.208 on 67 keyframes. A table that is always there changes little for
  the fit and the chain, as it should: they never asked a frame to land on
  its reference by a share.
  Evidence: `20261111-stage4-part/dense-fit/mended-table/t1-t2/`.
- 2026-11-11, **P1 on the mended table: met.** (Fleet, core, the switch
  on, all 1014 frames, lines as written.) 1014 placed (841 by the model,
  172 adjacent), none dropped, no recovery needed; span error -0.154 mm
  (all pairs -0.222 to -0.114), aim residual 0.079 median, 0.109 at 95%,
  0.125 worst; 29 closures offered, 29 tried, 29 signed (marked by 35 to
  51 standard errors), none refused; 2275 s. The graph was not kept: the
  optimisation made the held-out agreement worse by a thousandth of a
  degree (0.015 to 0.016) and the chained poses were returned, so these
  figures are the chain's own, and they are inside the lines without the
  closures' help. Alone the graph was kept. That check is rotation-only
  and is working at the size of its own noise here; it stays on the open
  list and is not touched on this.
  So P1 stands met on both scenes and P2 met, on a part the shipped path
  places 215 mm short. What P1 does not show is said under the table's
  cause above: a frame that is mostly new is still refused, and no scene
  here now asks that of the tracker.
  Evidence: `20261111-stage4-part/dense-fit/mended-table/p1/`.
- 2026-11-11, the shipped path on the mended table, beside P1 (fleet,
  core, same code, switch off): 928 of 1014 placed (7 coarse recoveries),
  span error -255 mm, aim residual 58 mm median and 202 at 95%. The switch
  on the same frames: 1014 placed, -0.154 mm, 0.109 at 95%. Evidence:
  `dense-fit/mended-table/p1-shipped/`.
- 2026-11-11, a correction to P3's entry, written with the first of its
  three jobs read (`target-01`, `ball-10`) and the other two not: the
  floor quoted there (0.19 to 0.20 mm) is the tool's under the overall
  alignment, and line (b) is read from the start. Under the turntable
  model's own poses the tool reads, from the start at the 95th percentile,
  0.22 mm on `target-02`, 0.41 on `target-03` and 0.29 on `ball-10`
  (`20261110-stage3/drift/`). So (b) at 0.45 leaves `target-03` 0.04 mm
  and not the quarter of a millimetre the entry said. The line is not
  moved: it was written before the data and a capture that reads over it
  fails it. What the accepted poses read on the same capture is given
  beside each result, so that a chain no worse than the turntable model
  is told from one that drifted.
- 2026-11-11, **P3, the first of three jobs: `target-01` meets its lines;
  `ball-10` fails (d), and (a) was a line it could not have met. The
  cause is not the fit: for about 100 frames of each turn nothing in the
  picture holds the turn, and the tracker places those frames on its
  prediction instead of dropping them.** (Fleet, core, 1150 frames each,
  the switch on and off on the same code.)

  | | placed | from the start, median / 95% / worst mm | overall 95% | coherence | closures |
  |---|---|---|---|---|---|
  | `target-01`, switch on | 1150 | 0.12 / 0.44 / 0.57 | 0.29 | coherent | 690 offered, 60 tried, 60 signed (7.3 to 55), 5 set aside by the robust fit |
  | `target-01`, switch off | 1150 | 0.15 / 0.45 / 0.87 | 0.44 | coherent | joint refinement adopted |
  | `ball-10`, switch on | 1150 | 0.09 / 0.20 / 0.25 | 0.20 | **incoherent**, 33 mm between frames a turn apart | none offered |
  | `ball-10`, switch off | 1150 | 31 / 83 / 84 | 63 | incoherent | joint refinement not adopted |

  `target-01`: (a) met, (b) 0.44 against 0.45, (c) 0.44 against the
  switch off's 0.45, (d) coherent; the chain's whole turn is 869.4 degrees
  to the accepted poses' 869.0. 744 of 1150 frames are read (65%), the
  longest stretch unread 60 frames; the 406 the tool's gate leaves out
  read 0.31 at 95% beside. It is inside (b) by a hundredth of a
  millimetre, and what the accepted poses read from the start on this
  capture has not been measured yet; it is, before P3 is summed up.
  `ball-10`: the tool reads the ball's centre, which the chain holds to
  0.20 mm where the turntable model's own poses read 0.29. That meets (b),
  and the check refuses the capture, so (d) fails. The check is right.
  Against the accepted poses in blocks of 50 frames the chain turns as
  they do (within 1%) except over frames 300 to 550 and 800 to 950, once a
  turn, where it turns 0.77 to 1.72 times as far and steps of 4 to 7 mm
  appear; with the turn wrong, the block is laid down in two places and
  the chain never comes back to an earlier pose, so no closure is offered.
  Each frame of 291 to 570 fitted onto the one before (this PC): from
  frame 327 to 426 every fit holds back two or three of its six
  directions, from the accepted motion and from the carried one alike,
  and none outside it does. Those are the frames in which the block is
  behind the ball: what is left is a ball, and nothing says how far it
  has turned. Carried pair to pair the turn through the stretch comes out
  about 2.5 degrees short of 75, which is 3 mm at the block: too far for
  the check, from the best any frame-by-frame fit can do there. The
  tracker did worse than that because it fits onto its model, and after
  the stretch the model holds the block where the wrong turn put it.
  So the fit said these frames could not be placed (`held_back`), and the
  tracker placed them: the record carries `held_back` as evidence and not
  as a gate (decided when T3's lines were amended for these same pairs).
  That is the owner's rule not applied: a frame that cannot be placed is
  thrown out. And (a) for this capture was written without counting: 200
  of 1150 frames (17%) are in the two stretches, so 95% placed and a
  coherent result cannot both be had frame by frame, by any fit. The line
  stands failed as written; it is not rewritten after the result.
  The shipped chain on `ball-10`, for the record: the ball's centre
  wanders 83 mm; it is the first reading of the shipped path frame by
  frame on a capture in range.
  **What follows, and what does not.** Nothing changes under the two jobs
  still to run (`target-02` to `05`), which are read on the mechanism as
  registered. After them: the rule (a dense fit that held a direction
  back is not a placement; the frame is dropped and recorded) and what it
  needs to be worth anything, re-finding the place when the block comes
  back, are written with their lines before they are run. That second
  half is Stage 3's loss and recovery, with the overlap gate's fault
  beside it. `docs/sitting-3.md` now asks for the block kept in view on
  three of the four ball captures and hidden on the fourth, so the
  sitting gives both with a ground truth (agent; the owner may override).
  Evidence: `20261111-stage4-part/dense-fit/switch/p3/a/`, `p3/ball-cause/`.
- 2026-11-11, **P3, the second of three jobs: `target-02` and `target-03`
  fail (b), with the switch on and with it off. The chain is 0.6 to
  0.75 mm out for most of each turn and back within 0.05 mm where the
  turn ends; it goes wrong where the target is square-on to the scanner
  and nothing in the picture faces across it.** (Fleet, core, 1150 frames
  each, the switch on and off on the same code.)

  | | placed | from the start, median / 95% / worst mm | overall 95% | accepted poses, from the start 95% | coherence | closures |
  | --- | --- | --- | --- | --- | --- | --- |
  | `target-02`, on | 1150 | 0.58 / 0.76 / 0.78 | 0.42 | 0.22 | coherent | 60 tried, 60 signed |
  | `target-02`, off | 1150 | 0.20 / 0.76 / 2.39 | 0.73 | | coherent (weakest pair 92%) | |
  | `target-03`, on | 1150 | 0.33 / 0.63 / 0.69 | 0.32 | 0.41 | coherent | 60 tried, 60 signed |
  | `target-03`, off | 1150 | 0.22 / 0.58 / 2.98 | 0.59 | | coherent (weakest pair 76%, one point over its line) | |

  Against the lines: (a) met on both. (b) **failed on both**, 0.76 and
  0.63 against 0.45. (c) met (0.00 and 0.05 mm worse than the switch off
  at that figure). (d) has nothing to judge, since neither meets (b); the
  coherence check passed both, so it passes a chain that is 0.75 mm out
  (its own line is 1.5 mm). With `ball-10` that is three of six failed:
  **P3 is failed whatever `target-04` and `target-05` read.** They are
  still run and read as registered.
  The accepted poses' readings the last entry promised (local, the same
  tool, `p3/accepted/`): from the start at 95%, 0.29 mm on `target-01`,
  0.18 on `target-04`, 0.20 on `target-05`. So `target-01`'s chain at
  0.44 met its line and is still 0.15 mm worse than the turntable model.

  **Where it goes wrong.** In blocks of 40 frames the error from the
  start on `target-02` reads 0.04, 0.05, 0.08, then 0.69, 0.62, 0.58,
  0.75, 0.74, 0.42, 0.40 and 0.03 where the turn ends; the second and
  third turns repeat the first to 0.02 mm (each frame is placed on what
  the first turn built). The step is at frames 100 to 123, 17 degrees of
  turn: each frame's motion departs from the accepted one by 0.02 to
  0.06 mm, mostly one way across the image, and the sum is 0.43 mm.
  Frames 107 to 118 are ones the drift tool reports as unread. On
  `target-03` the error is there after the unread stretch 34 to 92 and
  steps again at 272 to 275. In these frames the matched surface faces
  the least held direction (across the image, to within 30 degrees) with
  a mean squared cosine of 0.007 to 0.02, where a third is even, and the
  edges carry 0.55 to 0.86 of what is said along it. The agent's reading:
  the target is square-on, its side walls are edge-on and unseen, and
  where the scanner is across the target is held by outlines alone.

  **What was tried to find the cause** (probes on the saved captures, no
  module changed; `p3/square-on/`).
  1. *A pair fitted straight across the stretch.* On `target-02`, frame
     123 onto 100, 125 onto 95 and 135 onto 85 end 0.09, 0.23 and 0.13 mm
     from the accepted motion, where the chain is 0.45, 0.51 and 0.58
     out, and they end there whether started from the accepted motion or
     from the chain's. So on that capture the error is gathered step by
     step. On `target-03` and `target-01` it is not so clean: pairs
     across their stretches end 0.20 to 0.35 mm from the accepted motion
     at 23 to 34 degrees apart and 0.64 and 0.72 at 49, the other way
     from the chain. Across a square-on stretch neither a chain of steps
     nor one wide pair is good to 0.45 mm.
  2. *Edge points on the far side of a shadow.* The module makes an edge
     point of any pixel beside a patch that returned nothing. Where the
     next surface across the patch is nearer, the pixel is on the far
     side of a shadow, and where a shadow's line falls is not a place on
     the object. About 15% of a frame's edge points are of this kind (550
     to 980 of 4000 to 6400); the synthetic scenes have none, the
     renderer casts no shadow. With them left out of both frames,
     consecutive pairs from the accepted motion, mean offset a step
     across the image: `target-02` 100 to 124, -0.0123 mm to +0.0032
     (summed -0.30 to +0.08); `target-03` 70 to 96, -0.0160 to +0.0026,
     with +0.009 and -0.013 a step left in the other two directions;
     `target-03` 262 to 282, -0.0092 to +0.0008; `target-01` 165 to 200,
     +0.0177 to +0.0281, the other sign and worse; a stretch of
     `target-02` that is not square-on (200 to 224), -0.0026 to -0.0009.
     So these points are a cause on three of four stretches and not the
     whole of it. Wide pairs are not improved by leaving them out.

  **What it means.** The distance between two opposite walls of a box is
  carried across the square-on view by edges: the frames before see one
  wall, the frames after the other, and no frame sees both. The
  turntable model has the rigid turn to carry it; a hand-held scan does
  not. An edge is placed to a pixel, 0.4 mm here, and a lean of a few
  hundredths of a millimetre a step through 25 to 35 steps is the 0.3 to
  0.6 mm measured. The target's X and Y, which Stage 3 scores (limits
  0.475 and 0.445 mm), are such distances. The shipped path is no better
  at 95% and three to four times worse at its worst frame.

  **What follows, and what does not.** Nothing changes under
  `target-04`, `target-05` and P4. After them, with lines written before
  anything is run: shadow-side points out of the fit's edges (a change
  of mechanism, so T1 to T3, P1 and P2 are run again), judged on the
  step offsets of every square-on stretch of the five targets and on the
  chain's reading from the start; and the rule for frames the fit could
  not hold, from the last entry. Whether the first reaches 0.45 mm is
  not known: `target-01`'s stretch says not by itself. What would carry
  a place across a square-on view (ties wider than a step, each weighted
  by what its fit held) is not designed here; Sitting 3's two rings
  cross corners at two heights and are the data to design it on.
  Evidence: `20261111-stage4-part/dense-fit/switch/p3/b/`,
  `p3/square-on/`, `p3/accepted/`.
- 2026-11-11, **P4 is put off, and the next mechanism's lines, written
  before it is built or run.** (Agent; the owner may override. Written
  while `target-04` and `target-05` are still on the fleet, unread.)

  **P4 is not run now.** P3 has failed, what mends it changes the fit and
  the tracker, and a change of mechanism voids the runs before it: P4 on
  today's mechanism would be seven fleet hours read once and thrown
  away. Its lines stand as written and it is run on the mechanism that
  passes P3. Nothing of P4 has been run or read.

  **Module 4, two changes.**
  1. *The far side of a gap is not an edge.* In the synthetic scenes a
     depth step has its near and far pixels side by side, and only the
     near one is an edge point. The scanner leaves a band of no return at
     a step (its own shadow, and pixels it drops at the jump), so on real
     frames the far pixel borders a patch of no return and the module has
     been making an edge point of it. Rule: a pixel beside a patch of no
     return is not an edge on that account when the first return across
     the patch, along that row or column and within 60 pixels, is nearer
     than the pixel by more than the step (1 mm). 60 is the reach the
     probe was written with before any frame was read; measured since on
     36 frames, the gaps are 6 pixels at the median below a pixel and 20
     to 24 beside it, and returns further across than that are other
     things in the picture, not the near side of the gap.
  2. *A fit that held a direction back is not a placement.* In the
     tracker, a dense candidate whose fit reports `held_back` above zero
     is refused, whatever its reference; the frame is then dropped and
     recorded as any refused frame is. Nothing re-finds the place yet:
     after a stretch of dropped frames the travel gate (15.6 mm from the
     last placed frame) refuses everything until the view comes back to
     where it was lost. Re-finding is Stage 3's and is not in this
     module.

  **Lines.** All of these are run on the one changed module; none is
  read before all the code is in.
  - *Unchanged and run again:* T1, T2 and T3 on both scenes as registered
    for module 3; P1 alone and on the mended table; P2. Each must meet
    the lines it met.
  - *P3 on the five targets,* (a) to (d) as registered, nothing moved.
    What the probe forecasts, said before the run: the step on
    `target-02` and `target-03` should shrink; `target-01`'s pairs leaned
    further with these points out, so it may read worse than 0.44 and
    fail. Five of five is the pass.
  - *`ball-10`,* which (a) as written could never fit: (i) the coherence
    check does not refuse what is placed; (ii) the ball's centre from the
    start is within 0.37 mm at 95% over the placed frames; (iii) at least
    320 of the first 327 frames are placed (the rule costs nothing while
    the block is in view); (iv) no placed frame's chosen fit held a
    direction back. Reported and not a line: how many frames are placed
    after the first hidden stretch. The forecast is few, about 15 where
    the second turn comes back to frame 326's view, so about 30% of the
    capture placed. That is the owner's first rule kept (an unplaceable
    frame is dropped, the sweep is not refused) and the second (a loss
    never ends the scan) still broken, and it is said so in the result.
  - Order on the fleet: T1 to T3; `target-02` and `target-03` with
    `ball-10`; the other three targets; P1 and P2. A failure of the
    targets' lines stops the queue there, the cause is looked for, and P1
    and P2 are not spent on a module that will change again.
- 2026-11-11, **module 4's T3: met on all six.** (This PC, as T3 was run
  before; the module of `dense-fit/module-4/`, hashes there; both changes
  in.) Six acquisitions, 92 pairs each eight frames apart. The five
  targets: median 0.013 to 0.016 mm from the accepted motion (module 3:
  0.015 to 0.019), 95% 0.039 to 0.071 (0.045 to 0.063), worst 0.049 to
  0.113 (0.074 to 0.126); no pair held back; the fit kept a restart on 6
  pairs where it had on 27. Not every figure fell: `target-03`'s 95% went
  0.059 to 0.071 and `target-04`'s 0.045 to 0.057. `ball-10` is to the
  digit what it was, the edges not being asked on a ball. T1 and T2 and
  the targeted tests go to the fleet when `target-04` and `target-05`
  come off it. Evidence: `20261111-stage4-part/dense-fit/module-4/t3/`.
- 2026-11-11, **P3, the third of three jobs: `target-04` and `target-05`
  fail (b) too, and `target-04` fails (c). P3 summed up: one of six met
  its lines.** (Fleet, core, 1150 frames each, the switch on and off on
  the same code, module 3: the job was submitted before module 4 was
  written.)

  | | placed | from the start, median / 95% / worst mm | overall 95% | accepted poses, from the start 95% | coherence | closures |
  | --- | --- | --- | --- | --- | --- | --- |
  | `target-04`, on | 1150 | 0.64 / 0.81 / 1.41 | 0.46 | 0.18 | coherent | 60 tried, 60 signed |
  | `target-04`, off | 1150 | 0.20 / 0.57 / 1.85 | 0.52 | | coherent (weakest pair 93%) | |
  | `target-05`, on | 1150 | 0.16 / 0.56 / 0.63 | 0.33 | 0.20 | coherent | 60 tried, 60 signed |
  | `target-05`, off | 1150 | 0.22 / 0.85 / 1.53 | 0.79 | | coherent (weakest pair 88%) | |

  Against the lines: (a) met on both. (b) **failed on both**, 0.81 and
  0.56 against 0.45. (c) **failed on `target-04`**, where the switch on
  reads 0.24 mm worse than the switch off at that figure (the switch
  off's median there is 0.20 against 0.64: its chain is out for less of
  the turn, and further when it is); met on `target-05` (0.29 better).
  (d) nothing to judge. No frame held back, no closure refused, the
  graph not kept on either (as on the others).
  It is the same fault. In blocks of 40 frames `target-04` reads 0.01,
  0.02, 0.05, then 0.72, 0.67, 0.79, 0.68, 0.63, 0.62, 1.21, 0.52, 0.61
  and 0.03 where the turn ends, the second turn the same to 0.03 mm;
  `target-05` holds 0.01 to 0.12 for 240 frames, then 0.55, 0.47, 0.41,
  0.58, 0.37, 0.49 and back to 0.01. Each steps up across a stretch the
  tool cannot read (the square-on view) and comes back at the turn's end.
  **P3 as registered: failed.** `target-01` met its lines (0.44); the
  other four targets failed (b) at 0.56 to 0.81 and `ball-10` was refused
  by the coherence check. The switch off, read in these three jobs for
  the first time on captures in range, fails (b) on all five targets
  (0.452 on `target-01`, 0.57 to 0.85 on the others, whose worst frames
  are 1.5 to 3.0 mm out), so the shipped chain is no fallback: with the
  turntable model off, neither places a turn of the target inside the
  line. Module 4's runs are the next reading, and its forecast stands as
  written. Evidence: `20261111-stage4-part/dense-fit/switch/p3/c/`.
- 2026-11-11, **the dense fit's speed, looked at while the fleet ran:
  where the time goes, what the GPU buys, and two things that need no
  GPU.** (Owner's ask. This PC; smokes that printed numbers, recorded
  plainly. No line, nothing registered, and the module's files are not
  touched: every variant is a scratch copy of `fit_pair` patched in from
  outside. One 50-frame slice of `target-02`, frames 200 to 298 at every
  second frame, on four cores as the fleet's guests have, and real pairs
  of Stage 2's captures.)
  *Where it goes.* The tracker's run on the slice is 173 to 193 s, 85%
  of it in 185 fits (2.9 a frame and the closures) at 0.80 to 0.89 s a
  fit. A fit is 0.09 s without the restart search and 0.84 with it: 24
  restarts of 8 rounds, each round one nearest-neighbour search for 2200
  points (1.7 ms), one 16-nearest search for about 1200 edge points
  (0.9 ms) and 2 to 3 ms of small-array arithmetic.
  *The fleet has no GPU to give.* A probe sent with the helper's
  `--profile gpu` stayed queued, Core and Heavy both answering
  `ci_profile_executor_unqualified`, and was withdrawn. Qualifying one is
  the CI agent's work, not this session's.
  *The GPU here* (Radeon RX 9070 XT, the OpenGL 4.3 compute route the
  live normals already use, fp64): an exact nearest neighbour through a
  grid of gate-sized cells returns the kd-tree's index on 52,800 of
  52,800 queries and takes 7 ms for all 24 restarts' points against 77.
  With the restarts solved together and both searches on the GPU a fit
  is 0.20 to 0.41 s on the pairs tried and 0.32 through the tracker; the
  slice runs in 81 s and its poses are the unchanged module's to the
  byte. On the eight T3 pairs that keep a restart and two more of
  `ball-10`'s (all four of the ball's hold a direction back) it keeps
  the same restart, holds the same directions and ends within 2e-13 mm. What is left is the arithmetic on
  the CPU (0.24 s of a fit); the same batching on the kd-tree with four
  workers gains little (0.59 to 0.94 s where the module takes 0.82 to
  0.90). More than about 2.5 times
  needs the residuals and normal equations in the shader as well, which
  is a rewrite of the solve and is not worth making while the fit still
  changes from module to module.
  *Without a GPU, on the fleet as it is.* (1) The restarts on a thread
  pool, chosen afterwards in the module's order: the slice in 114 s for
  193, the poses identical to the byte. (2) A job's two captures side by
  side in the four-core guest: two unchanged runs end together in 173 s,
  what one takes, with identical poses; two with two restart threads
  each in 117 s, against 345 one after the other. The fleet-side runner
  has the side-by-side option now (it runs each capture's chain as its
  own process, so what a run writes is what it writes alone) and module
  4's real-capture jobs use it. The thread pool is a change to
  `dense_fit.py` and waits until module 4's registered runs are off the
  fleet, since they are tied to the module's hashes; it goes in then
  with a test that the answer is the unthreaded one bit for bit.
  Evidence: `20261111-stage4-part/dense-fit/speed/`.
- 2026-11-11, **owner's decision: this project's test runs may run on
  this PC, the app may use this PC's GPU, and no GPU goes onto the
  fleet.** ("For this project specifically, due to its unique nature,
  testing can be on this pc (and the app itself can use the pc's gpu). I
  don't want to add another variable (gpu) to the fleet as we only
  recently got it relatively stable on just normal builds.") The prompt
  for a fleet GPU executor is withdrawn. What changes for module 4,
  written before any of its real-capture runs is read: its P3 runs (the
  five targets and `ball-10`) are run here and not on the fleet, all six
  side by side, from the same packs of every second frame, by the same
  runner and helper, on the module as hashed in `dense-fit/module-4/`,
  CPU only, nothing threaded or batched. The lines are the ones
  registered; only where the runs happen and how many at once differ.
  T1 and T2 with the targeted tests were already on the fleet and stay
  there. P1 and P2 follow here if the targets' lines are met.
- 2026-11-11, **module 4's T1 and T2: met on both scenes, and the
  targeted tests pass.** (Fleet, heavy, the module of
  `dense-fit/module-4/`.) T1, one frame onto the one before, 1013 pairs
  each: alone, worst 0.017 mm, every pair within 0.05, mean along the
  travel -0.0005; on the table, worst 0.035, every pair within 0.05,
  -0.0006; none refused, none restarted, none held back, from either
  seed. T2, the chain: alone 1014 of 1014 placed, span -0.148 mm
  (module 3: -0.12), aim 95% 0.246; on the table 1014 placed, -0.195
  (-0.21), 0.247. 182 targeted tests pass, the two new ones among them.
  With T3 that is the unchanged lines met; the real captures are next.
  Evidence: `20261111-stage4-part/dense-fit/module-4/t1-t2/`.
- 2026-11-11, **module 4's P3: three of five targets meet their lines,
  `target-03` and `target-04` fail (b) and (c). P3 on module 4: failed.
  P1 and P2 are not run.** (This PC, 16:49 to 17:55, the six side by side
  as registered, 3612 to 3748 s a target and 1493 s for the ball, 1.58
  GiB at the most a run; the module's hashes checked unchanged after the
  runs.)

  | | placed | from the start, median / 95% / worst mm | overall 95% | module 3, 95% | switch off, 95% | accepted poses, 95% | closures |
  | --- | --- | --- | --- | --- | --- | --- | --- |
  | `target-01` | 1150 | 0.25 / 0.36 / 0.50 | 0.24 | 0.44 | 0.45 | 0.29 | 60 tried, 60 signed |
  | `target-02` | 1150 | 0.19 / 0.31 / 0.35 | 0.21 | 0.76 | 0.76 | 0.22 | 60, 60 |
  | `target-03` | 1150 | 0.30 / 0.70 / 0.78 | 0.26 | 0.63 | 0.58 | 0.41 | 60, 60 |
  | `target-04` | 1150 | 0.88 / 1.03 / 1.11 | 0.62 | 0.81 | 0.57 | 0.18 | 60, 60 |
  | `target-05` | 1150 | 0.22 / 0.28 / 0.39 | 0.20 | 0.56 | 0.85 | 0.20 | 60, 60 |

  All five coherent, no frame dropped, 3443 fits each, 32 frames held.
  Against the lines: (a) met on all five. (b) met on `target-01`, `-02`
  and `-05`; **failed on `target-03` (0.70) and `target-04` (1.03)**.
  (c) failed on the same two, 0.12 and 0.46 mm worse than the switch
  off. (d) nothing to judge on those two. The forecast was wrong twice:
  `target-03` did not shrink (0.63 to 0.70) and `target-01`, which might
  have read worse, improved (0.44 to 0.36). `target-02` shrank as said.
  In blocks of 40 frames `target-04` reads 0.01, 0.01, 0.04, then 1.02,
  1.02, 1.00, 0.93, 0.87, 0.83, 0.25, 0.24, 0.31 and 0.01 at the turn's
  end: the same step across the square-on view as module 3's, larger.
  `target-03` rises slowly from frame 80 to 280 (0.18 to 0.68) and falls
  back.
  `ball-10`: 335 of 1150 placed, 815 dropped. (i) the coherence check
  reports "not checkable" on what is placed: it does not refuse it, and
  it does not check it either. (ii) 0.157 mm at 95% over the 211
  measurable of the 335 (median 0.094): met. (iii) 326 of the first 327
  placed: met. (iv) met: a second run with every decision recorded
  (poses identical to the registered run's to the byte) has all 334
  placed frames after the anchor placed by a candidate that held nothing
  back; every candidate of every dropped frame that failed a gate failed
  `unheld` (592), `travel` (16) or `overlap` (3). Not a line: 7 frames
  are placed after the first hidden stretch (800 to 805 and 807), 29% of
  the capture, against a forecast of about 15 and 30%. The owner's first
  rule is kept and the second (a loss never ends the scan) is still
  broken.
  Evidence: `20261111-stage4-part/dense-fit/module-4/p3/`.
- 2026-11-11, **the cause looked for, as the queue's rule asks: at
  square-on the fit reads the sideways motion short, and edge points that
  are not places on the object carry most of it.** (Probes on the saved
  captures that printed numbers, recorded plainly; no module changed.
  Offsets are of a consecutive pair's fit from the accepted motion, at a
  point 170 mm ahead, started from the accepted motion. Scripts, logs and
  pictures: `module-4/p3/cause/`.)

  **What is measured.** On `target-04`, frames 100 to 130, one step
  carries the target 0.33 mm across the image and the pair fit reads it
  0.052 mm short on average (summed 1.56 mm over 30 steps), always the
  same way: towards no motion. `target-03` 160 to 190 reads 0.042 short,
  `target-01` 165 to 200 0.030; `target-04` 40 to 70, `target-02` 100 to
  130 and `target-05` 240 to 270 read within 0.004. Where the surface
  holds every direction the edges are not heard at all and nothing
  leans.

  **What an edge point is on these frames.** Half of a frame's 4000 to
  4700 edge points are below image row 280, at the target's foot and on
  the turntable in front of it: a ragged line and a scatter of returns
  that changes every frame. An edge point is called *confirmed* here
  when, carried by the accepted poses into the frame some frames away,
  an edge point of that frame dropping the same way lies within 0.3 mm:
  the same place on the object, seen as an edge from another view. On
  `target-04` 100 to 130, 42 to 54% are confirmed (63 to 77% above row
  280, 25 to 35% below), whether the other frame is 1, 2, 3, 10 or 20
  away and at 0.15 mm as at 0.3. With only confirmed edge points in both
  frames of a pair the mean offset a step is:

  | | as made | confirmed only, both frames | confirmed only, the reference alone |
  | --- | --- | --- | --- |
  | `target-04` 100 to 130 | +0.052 | +0.014 | +0.023 |
  | `target-03` 160 to 190 | +0.042 | +0.013 | +0.022 |
  | `target-01` 165 to 200 | +0.030 | +0.012 | +0.021 |
  | `target-05` 240 to 270 | -0.001 | -0.000 | -0.001 |
  | `target-02` 100 to 130 (frames 10 apart) | +0.004 | +0.009 | |
  | `target-04` 40 to 70 (edges not heard) | -0.001 | -0.001 | |

  (Three frames apart except where said; at 1, 2, 10 and 20 apart
  `target-04` reads +0.019, +0.015, +0.018, +0.017.) So the points that
  are not places carry two thirds to three quarters of the lean. What is
  left, 0.012 to 0.014 a step, is 4% of the step and is not resolved:
  the accepted poses are themselves 0.18 to 0.41 mm from the CAD over a
  turn.

  **Why such points lean it.** A scatter of returns, or the line where
  the scanner's returns give out, sits in the same part of the image in
  both frames whatever the object did between them. Each point finds a
  partner near where it is, and together they say nothing moved.

  **The edge of what the scanner returns, found on the way.** Right of
  image column a + k / depth nothing is ever returned (rows 100 to 200:
  92.1 + 78973 / depth; rows 200 to 300: 106.5 + 76478 / depth; to 0.7
  and 1.2 columns rms, the same to the column in all six captures over
  168 to 205 mm), nor left of column 23. It is a limit of the scanner's
  second eye, fixed in the camera. `target-04`'s right-hand end crosses
  it from frame 117: the 82 mm face's end-to-end width on row 245 reads
  83.9 mm at frame 96 (the near end shows a sliver of the side wall),
  82.7 at 112, 83.1 at 116 (square-on), then 82.3, 81.3, 80.7 and 80.1
  at 136, and carried into frame 100 the right outline moves 3.5 mm
  along the object while the left stays within 0.2 mm. The module makes
  edge points of the pixels along this limit (about 100 a frame, 170
  late in the stretch). Leaving them out alone takes the lean from 0.052
  to 0.042: a cause, and a fifth of it.

  **The tracker's zigzag.** A slice of `target-04` (frames 0 to 140, every
  candidate recorded) has all 45 frames from 96 placed by the model
  reference, whose steps go +0.2, -0.2 mm across the image by turns
  (standard deviation 0.148, mean +0.018) while the adjacent candidate
  reads a steady +0.042 (0.025) and the keyframe one -0.062 (0.077). The
  model reference is seven frames from 23 to 76 degrees earlier and one
  or two recent ones, and its members alternate with the frame's parity:
  18, 22, 30, 36, 42, 70 with k-4 and k-3 on even frames; 12, 18, 22,
  30, 36, 42, 70 with k-2 on odd. Two references 0.35 mm apart across
  the image take turns. Recorded, not changed.

  **Looked at and ruled out** (each with its probe in `cause/`): the pair
  fit settling on pixel positions (it ends in the same place from starts
  0.6 mm either side); any one kind of edge point by what made it or how
  its surface faces (steps out +0.051, voids out +0.077, grazing out
  +0.058, facing out +0.095); a depth pattern fixed to the pixels (there
  is one, 0.045 mm rms, and taking it out leaves +0.055); edges fixed to
  their pixels (4 to 6% of the foot's are). Partial and not adopted:
  patches of return under 50 pixels blanked (+0.036), edge points asked
  only across their own line (+0.032), edge points below row 320 or 280
  left out (+0.021, +0.015: the same finding by position, which is not a
  rule a hand-held scan could use).
- 2026-11-11, **module 5, written before it is built or run: an edge
  point speaks only where it is a place on the object.** (Agent; the
  owner may override.)

  **The rule.** An edge point is a *place* when a frame the tracker
  already holds, from which the view has moved, has an edge point there
  too. The tracker has no accepted poses to carry points with: it uses
  its own, and only the frames it holds.
  1. When a frame is accepted, its edge points are judged against the
     four most recent held frames whose view has moved its edge points
     by at least 0.6 mm at the median (twice the tolerance; two steps of
     these captures). A point is a place when one of them has an edge
     point dropping the same way within 0.3 mm of where the point is
     carried; it is left as it was made when none of those frames could
     have seen it; otherwise it is not a place. Those frames' own points
     are judged against the new frame the same way. A frame no held
     frame has judged keeps its edge points as made (the first frames of
     a scan).
  2. A reference, of one frame or of several, is built from its frames'
     places.
  3. A fit is made twice: as now against that reference; then the
     offered frame's own edge points are judged from where the first fit
     put it, and the fit is run again from the first answer, without the
     restart search, with only its places. When no held frame can judge
     the offered frame the first answer stands.
  0.3 mm and the two-frame view are the probe's, read on `target-04`
  before this was written and not moved since; one, two, three, ten and
  twenty frames and 0.15 mm read alike there. Closures offered by the
  chain are fitted as they were. The limit of the scanner's returns is
  not given to the module: its points are not places and go by the rule.

  **Lines.** All run on the one changed module; none read before all the
  code is in.
  - *Unchanged and run again:* T1, T2 and T3 as registered. Each must
    meet the lines it met. The synthetic scenes have no scatter, so T1
    and T2 are forecast within 0.01 mm of module 4's; T3's pairs are
    eight frames apart on real frames and are forecast no worse at 95%.
  - *P3 on the five targets,* (a) to (d) as registered, nothing moved;
    five of five is the pass. The forecast, said before the run: the
    pair's lean falls to between a quarter and a half on `target-04`,
    `-03` and `-01`; the chain's reading is not forecast from that with
    any confidence, since the model reference places these frames and
    its zigzag is not understood. `target-04` and `target-03` should
    read better than 1.03 and 0.70; whether both come inside 0.45 is
    not known, and `target-04` is the less likely. `-01`, `-02` and
    `-05` should stay inside (`-02`'s pairs read 0.005 worse with
    confirmed points only, the one sign against).
  - *`ball-10`,* (i) to (iv) as registered for module 4; frames placed
    after the first hidden stretch reported, forecast unchanged (the
    edges are not asked on a ball).
  - Run on this PC, the six side by side, as module 4's were. A failure
    of the targets' lines stops there and the cause is looked for; P1
    and P2 follow only a pass.
- 2026-11-11, **module 5 built; T1 to T3 stand as module 4's and are
  not run again, said before any of its real-capture runs is started.**
  The rule is in `dense_track.py` (the references the tracker's fits are
  made against) and one line of `tracking.py` (an accepted frame is
  handed over with its pose). `dense_fit.py` and `tools/dense_fit_study.py`
  are module 4's to the byte (hashes in `dense-fit/module-5/`), and T1,
  T2 and T3 call the pair fit alone: none goes through the references or
  the tracker, so run again they would print module 4's figures. The
  line "run again" is therefore met by identity and this is a deviation
  from its wording. What does go through the changed code is the
  targeted tests (three new: an edge point no other view has is left out
  of a reference; a frame nothing has judged keeps its edge points; a
  fit is made again on the offered frame's places), queued on the fleet,
  and the real captures. A smoke here of the dense tracker's fifteen
  test functions, called directly, passed; on the one-fin plate with 84
  edge points added at the same place in every frame's image, 1 to 10 of
  them are kept and 85 to 95% of the frame's own. P3 on the five targets
  and `ball-10` is started on this PC as registered.
- 2026-11-11, **module 5's targeted tests pass on the fleet; its P3: one
  of five targets meets its lines. P3 on module 5: failed, and worse than
  module 4's three. P1 and P2 are not run.** Tests: 185 passed (module
  4's 182 and the three new), ruff and mypy clean, on Core then Heavy
  (`dense-fit/module-5/tests/`). P3 on this PC, 18:52 to 20:06, the six
  side by side as registered, 3927 to 4279 s a target and 1782 s for the
  ball, 1.49 GiB at the most; the module's hashes checked unchanged after
  the runs.

  | | placed | from the start, median / 95% / worst mm | overall 95% | module 4, 95% | switch off, 95% | closures |
  | --- | --- | --- | --- | --- | --- | --- |
  | `target-01` | 1150 | 0.39 / 0.55 / 0.70 | 0.43 | 0.36 | 0.45 | 60 tried, 60 signed |
  | `target-02` | 1150 | 0.22 / 0.38 / 0.75 | 0.33 | 0.31 | 0.76 | 60, 60 |
  | `target-03` | 1150 | 0.64 / 0.98 / 1.02 | 0.38 | 0.70 | 0.58 | 60, 60 |
  | `target-04` | 1150 | 0.61 / 0.68 / 0.70 | 0.40 | 1.03 | 0.57 | 60, 60 |
  | `target-05` | 1150 | 0.42 / 0.51 / 0.54 | 0.30 | 0.28 | 0.85 | 60, 60 |

  All five coherent, no frame dropped, 6885 fits each (every fit made
  twice), 32 frames held. Against the lines: (a) met on all five. (b)
  met on `target-02` alone; **failed on `-01` (0.55), `-03` (0.98),
  `-04` (0.68) and `-05` (0.51)**. (c) failed on `-01`, `-03` and `-04`
  (0.102, 0.40 and 0.115 mm worse than the switch off). (d) nothing to
  judge on the four. The forecast against what happened: `target-04`
  read better as said (1.03 to 0.68) and did not come inside, as thought
  likely; `target-03` was to read better and read worse (0.70 to 0.98);
  `-01` and `-05` were to stay inside and both left (0.36 to 0.55, 0.28
  to 0.51). Three of four forecasts wrong: what was learned on pairs
  three frames apart did not carry to the chain, which the forecast said
  it could not vouch for and then vouched for anyway.
  `ball-10`: 333 of 1150 placed. (i) "not checkable", as before. (ii)
  0.157 mm at 95% over 209 measurable (median 0.101): met. (iii) all of
  the first 332 placed: met. (iv) not read: it needs a second run with
  every decision recorded, and the module has failed on the targets. One
  frame placed after the first hidden stretch (804), against module 4's
  seven.
  Evidence: `20261111-stage4-part/dense-fit/module-5/p3/`.
- 2026-11-11 and 12, **the cause of module 5's failure looked for: the
  lean is a pull that acts only while the reference is nearer than the
  fit's own gate, and module 5 trimmed points where it should have moved
  the reference.** (Probes on the saved captures that printed numbers,
  recorded plainly; no module changed. Scripts, logs and records:
  `dense-fit/module-5/p3/cause/`.)

  **Where module 5's extra error enters.** On `target-01`, `-03` and
  `-05` the chain gains 0.1 to 0.3 mm across the image in frames 30 to
  80, over square-on views module 4 had crossed without loss, and reads
  0.1 to 0.4 mm further off in depth and height by mid-turn. Two slices
  (`target-03` frames 0 to 110, `target-05` 0 to 70) run under both
  modules with every fit written down: module 5's first pass (reference
  of places, the frame as made) reads the step 0.001 to 0.023 mm long on
  the model reference, its second pass (the frame's places too) 0.002 to
  0.011 short, and module 4's one pass read within 0.008 either way.
  The adjacent reference leans +0.006 to +0.022 after both passes.
  Trimming edge points moved a lean of a few hundredths of a step from
  one sign to the other; a chain keeps whatever is left, every step.

  **The measurement that was missing.** Every earlier probe fitted
  consecutive frames. Fitted instead onto the frame 1, 2, 4, 8 and 16
  before it, from the accepted motion, as the module makes the frames
  (mean offset of a pair across the image, mm; one step is 0.32):

  | | 1 | 2 | 4 | 8 | 16 |
  | --- | --- | --- | --- | --- | --- |
  | `target-04` 100 to 130 | +0.052 | +0.058 | -0.003 | +0.062 | +0.144 |
  | `target-03` 160 to 190 | +0.043 | +0.009 | +0.016 | +0.049 | +0.119 |
  | `target-03` 45 to 85 | +0.021 | +0.003 | +0.008 | +0.025 | +0.088 |
  | `target-05` 10 to 45 | +0.027 | +0.006 | -0.002 | +0.019 | +0.095 |
  | `target-04` 40 to 70 (edges not heard) | -0.001 | -0.002 | -0.003 | -0.005 | +0.003 |

  One step apart the fit loses 7 to 16% of the motion; four apart, under
  1.3% (0.3% on `target-04`); it then grows slowly, 2 to 4% at sixteen.
  The edge points' partner is looked for within 1 mm in the last solves
  (`FINE_GATE_MM`). A point that sits in the same part of the image in
  both frames (scatter at the foot, the line where returns give out) is
  0.32 mm from itself after one step and 0.63 after two, inside that
  gate, and pairs with itself; after four steps it is 1.2 mm away and
  cannot. That is why confirmed points helped a pair of consecutive
  frames, and why it is the wrong cure: the points do no harm from far
  enough, and from too near no trimming finds them all.

  **Chains, not pairs** (the lesson of module 5's forecast). Seven
  stretches, each chained three ways from eight frames given their
  accepted poses: on the frame before; on the most recent frame the view
  has moved from by 1.25 mm (the median over the frame's points, under a
  constant-velocity seed: three frames back here); on the four most
  recent such frames merged. Size of the departure from the accepted
  pose at the stretch's end, mm:

  | | on the frame before | one frame, far | four frames, far |
  | --- | --- | --- | --- |
  | `target-01` 25 to 75 | 1.01 | 0.26 | 0.16 |
  | `target-01` 140 to 215 | 1.36 | 0.32 | 0.15 |
  | `target-02` 95 to 140 | 0.09 | 0.22 | 0.19 |
  | `target-03` 20 to 110 | 1.07 | 0.13 | 0.12 |
  | `target-03` 140 to 200 | 2.00 | 0.14 | 0.12 |
  | `target-04` 80 to 150 | 1.97 | 0.17 | 0.08 |
  | `target-05` 0 to 60 | 1.15 | 0.14 | 0.10 |

  Six of seven fall from 1.0 to 2.0 mm to 0.08 to 0.16; `target-02`'s,
  which had no lean, reads 0.10 worse (it over-reads by 0.17 across the
  image). 1.25 mm was chosen before these ran, as the gate and a quarter;
  no other value was tried.

  **What this says of the tracker.** Its adjacent reference is one step
  away, always. Its model reference holds one or two recent frames two
  to four steps back, by the frame's parity, which is the zigzag found
  under module 4: one inside the gate, the other at its edge. A hand
  moving the scanner a few millimetres a frame is outside the gate
  already; a turntable at this rate, or a slow hand, is inside it.
- 2026-11-12, **module 6, written before it is built or run: no
  reference nearer than the fit's gate.** (Agent; the owner may
  override.) Module 6 is module 4 with this rule and without module 5's
  (places and the second pass are taken out: they failed, and from far
  enough the points they trimmed cannot pair with themselves).

  **The rule.** A held frame is *near* the offered frame when, under the
  fit's seed, a sample of the offered frame's surface points (400,
  spread over its image, as the probe took them) lies within 1.25 mm of
  where that frame had them, at the median: 1.25 times `FINE_GATE_MM`,
  the probe's value, not moved. A held frame can *stand in* when it is
  not near and could have seen more than half of that sample
  (`View.sees`): a guard the probe did not need and a scan in pieces
  does, where the most recent frame that is not near may be looking at
  another part of the object altogether.
  1. A reference of one frame that is near is replaced by the most
     recent held frame that can stand in, and the answer is handed back
     in the coordinates of the frame asked for, through the two frames'
     poses.
  2. In a reference of several frames, each near member is replaced by
     the most recent held frame that can stand in and is not a member
     already; where there is none left it is dropped, unless that would
     leave the reference empty.
  3. When no held frame is far enough the reference stands as given (the
     first frames of a scan; a scanner held still, where a pull towards
     no motion is the right answer).
  The tracker hands each accepted frame over with its pose (module 5's
  one line in `tracking.py`, kept). Closures are fitted as they were:
  their frames are a turn apart.

  **Lines.** All on the one changed module; none read before all the
  code is in.
  - *T1, T2, T3:* `dense_fit.py` and `tools/dense_fit_study.py` stay
    module 4's to the byte and those tests call the pair fit alone, so
    they stand by identity, as recorded for module 5. Said now, before
    the build.
  - *Targeted tests* on the fleet: module 4's, with new ones for the
    rule (a near single reference is replaced and the answer comes back
    in the asked frame's coordinates; with no far frame the reference
    stands; a merged reference's near members are replaced), and module
    5's three taken out with its mechanism.
  - *P3 on the five targets,* (a) to (d) as registered, nothing moved;
    five of five is the pass. Forecast, with the warning that three of
    the last four were wrong and that the probe's chains had no
    keyframes and the tracker's have: `target-04`, `-03`, `-01` and
    `-05` read inside 0.45; `target-02` is the least sure (the probe
    read it 0.10 worse and it stood at 0.31), and `target-03`'s line is
    the tightest against what the accepted poses themselves read there
    (0.41).
  - *`ball-10`,* (i) to (iv) as registered for module 4, (iv) read this
    time; the count placed forecast within ten of 335.
  - Run on this PC, the six side by side. A failure of the targets'
    lines stops there and the cause is looked for; P1 and P2 follow only
    a pass, and are run again because the rule changes which frames the
    synthetic chains are fitted on.
- 2026-11-12, **module 6 built, said before any of its real-capture
  runs is read.** `dense_track.py` is module 4's with the rule (`FAR_MM`
  1.25, `FAR_SAMPLE` 400, `FAR_SEEN` 0.5) and frames held with their
  poses; `tracking.py` is module 5's (the one line that hands the pose
  over); `dense_fit.py` and `tools/dense_fit_study.py` are module 4's to
  the byte. Hashes and copies in `dense-fit/module-6/`. The synthetic
  tests' frames are 2.8 mm apart, outside the gate, so the rule does
  nothing in the tests module 4 had; four new ones place frames 0.4 mm
  apart (a near single reference is replaced and the answer comes back
  in the asked frame's coordinates; nothing far enough held and the
  reference stands; near members of several replaced or left out; a
  frame looking elsewhere does not stand in). A smoke here of the dense
  tracker's sixteen test functions, called directly: fifteen passed and
  one new test failed on its own mistake (it looked up a frame in a list
  that did not hold it), mended, then passed. Ruff and mypy clean here.
  The targeted tests are queued on the fleet (accepted on Heavy) and P3
  on the five targets and `ball-10` is started on this PC at 08:17, the
  ball's run recording every decision so that (iv) is read.
- 2026-11-12, **module 6's targeted tests pass on the fleet; its P3:
  four of five targets meet their lines, `target-03` reads 0.505 against
  0.45. P3 on module 6: failed. P1 and P2 are not run.** Tests: 186
  passed in 381 s (Heavy), ruff and mypy clean
  (`dense-fit/module-6/tests/`). P3 on this PC, 08:17 to 09:24, the six
  side by side, 3690 to 3937 s a target and 1699 s the ball, peak 1.57
  GiB a run; the module's seven hashes unchanged after it. Every target:
  1150 of 1150 placed, coherent, 3443 fits, 60 closures tried and 60
  signed, nothing refused.

  | | from the start: median / 95% / worst | overall 95% | module 4, 95% | switch off, 95% | accepted poses, 95% | module 6 less the switch off |
  | --- | --- | --- | --- | --- | --- | --- |
  | `target-01` | 0.19 / 0.335 / 0.45 | 0.29 | 0.36 | 0.45 | 0.29 | -0.116 |
  | `target-02` | 0.25 / 0.387 / 0.42 | 0.21 | 0.31 | 0.76 | 0.22 | -0.371 |
  | `target-03` | 0.23 / 0.505 / 0.65 | 0.17 | 0.70 | 0.58 | 0.41 | -0.072 |
  | `target-04` | 0.22 / 0.394 / 0.48 | 0.19 | 1.03 | 0.57 | 0.18 | -0.175 |
  | `target-05` | 0.23 / 0.328 / 0.37 | 0.16 | 0.28 | 0.85 | 0.20 | -0.522 |

  (a) met on all five. (b) met on four, failed on `target-03` by 0.055.
  (c) met on all five: the first module better than the switch off on
  every target. (d) nothing refused. Against the forecast: `target-04`,
  `-01` and `-05` inside as said; `target-02` inside (it was the least
  sure); `target-03` outside (it was said to be inside, with its line
  named as the tightest).
  `ball-10`: 332 of 1150 placed (forecast within ten of 335). (i) not
  checkable, as before. (ii) 0.159 mm at the 95th percentile over the 208
  frames the tool reads (median 0.095): met. (iii) 331 of the first 332
  frames placed (frame 328 dropped): met. (iv) read this time from the
  recorded decisions: every one of the 331 frames placed after the
  anchor was chosen with nothing held back (model 324, adjacent 6,
  keyframe 1): met. The dropped frames' failed gates: unheld 539, travel
  50, overlap 16; one frame is placed after the hidden stretch (789).
  Re-finding after a hidden stretch is as open as it was.
  Evidence: `20261111-stage4-part/dense-fit/module-6/p3/`.
- 2026-11-12, **the cause looked for on `target-03`, as the rule asks:
  no step and no slide; a once-per-turn bow that the turntable model's
  own poses carry, and a smaller one of the chain's on top of it.**
  Read from the files of the run; nothing new was fitted.
  - *The reading from the start, by blocks of 50 frames, median of the
    frames the tool reads* (`cause/profile-target-03.log`). Module 6:
    0.02, 0.08, 0.14, 0.24, 0.29, 0.48, 0.39, 0.33, 0.20, 0.07, 0.06 over
    the first turn and 0.10, 0.16, 0.24, 0.33, 0.46, 0.35, 0.31, 0.15,
    0.06 over the second. The accepted poses, same frames: 0.03, 0.13,
    0.17, 0.21, 0.26, 0.42, 0.34, 0.30, 0.12, 0.04, 0.05 and 0.14, 0.17,
    0.23, 0.27, 0.40, 0.29, 0.30, 0.09, 0.05. Both rise to the half turn
    and come back to 0.03 to 0.07 at each whole one. The accepted poses
    are one axis and one rate with no chain in them, so in them this is
    not drift: it is in the yardstick (the alignment made on the first 20
    frames reaching across the target, or the CAD fitted frame by frame
    to a print that is not the CAD; the two are not told apart here).
  - *Module 6 less the accepted poses, frame by frame, on the 736 frames
    both read:* median +0.030 mm, 95th percentile +0.120, largest +0.240
    (frames 749 and 752, the half turn of the second turn; the same
    place in the first turn reads +0.12). That is the chain's own share.
  - *Step by step against the accepted motion*
    (`cause/step-departures-target-03.log`): no block of 50 steps sums
    to more than 0.25 mm in any direction (0.005 mm a step; the slides
    of modules 4 and 5 were 0.03 to 0.06 a step), and the largest
    single steps are 0.24 (387), 0.23 (441), 0.20 (775) and 0.17 (807).
    Frames 748 to 770 carry a ripple of about 0.08 mm every third frame,
    not explained here.
  - *The same subtraction on the other four at the 95th percentile:*
    module 6 reads +0.05 (`target-01`), +0.17 (`-02`), +0.21 (`-04`) and
    +0.13 (`-05`) over the accepted poses, and +0.09 on `target-03`. So
    `target-03` is where the chain stands second closest to the turntable
    model, and it fails because the model itself reads 0.41 there and
    the line leaves 0.04, as the correction of 2026-11-11 said before
    this capture was first read.
  - *What it says.* The square-on slide is gone from all five. What is
    left is a bow of 0.1 to 0.2 mm between closures a turn apart, a few
    thousandths of a millimetre a fit; on a turntable nothing but the
    turn's own closures ties the half turn to the start, and those are
    in use. No change to the pair fit is proposed from this.
  **The line is not moved and module 6 stands as failed on P3.** Whether
  (b) is to be read against what the accepted poses read on the same
  capture is a question for the owner, taken to the next checkpoint with
  the reading below beside it.
  Evidence: `dense-fit/module-6/p3/cause/`.
- 2026-11-12, **the five targets' widths under module 6's poses,
  registered before it is run.** (b) reads poses on a yardstick whose
  own floor is 0.18 to 0.41 mm; the owner's tolerance is on the
  dimensions. So the product's own score is taken: `tools/stage2_score.py
  target` on each of the five captures, the same 1150 frames Stage 2
  scored, band 60-250, 600 000 points, the corrected deprojection, with
  module 6's frame-by-frame poses in place of the turntable model's and
  nothing else changed. It reads the gate (coherence, accuracy,
  orthogonality) and the two mid-height widths against the owner's
  calipers, 91.77 within 0.475 and 81.74 within 0.445. Stage 2's scores
  on the same frames: X -0.097, -0.045, -0.084, -0.003, +0.073 and Y
  -0.045, -0.012, -0.010, +0.026, +0.071 (`target-01` to `-05`).
  Lines: the gate passes and both widths are in tolerance on each of
  the five. Reported beside Stage 2's. Forecast: all five in tolerance,
  each width within 0.1 mm of Stage 2's. This does not turn P3's failure
  into a pass; it says whether 0.505 on that yardstick costs anything in
  what the owner measures. Run on this PC, one at a time (Stage 2's runs
  took 3 minutes and 1.34 GiB each on the fleet's hosts, inside what the
  owner allowed here on 2026-11-11).
- 2026-11-12, **a deviation, recorded before any of it is read: P1 and
  P2 are run on module 6 although its P3 stands failed.** The rule was
  that they follow only a pass. Reason: the cause found on `target-03`
  proposes no change to the fit or the tracker, so module 6 is the
  module the owner's answer on line (b) will be about, and whether its
  rule (no reference nearer than the gate) costs anything on the
  synthetic part and on R8 is not known: both were last run on the
  module before module 4. They are run as information and make no pass
  of module 6. Lines as registered on 2026-11-11, nothing moved: P1, the
  part check with `--dense`, alone and on the mended table, all 1014
  frames (span error and aim residual 95% at most 1.1 mm, at least 964
  placed); P2, R8's step 1 with `--dense`, 850 frames (1.1 mm both, all
  850 placed, aim residual 95% at most 0.1 mm, span over all pairs within
  0.3 mm, closures signed). What they read before: alone -0.135 mm and
  0.165; on the table -0.154 and 0.109; R8 +0.011 and 0.037, 29 of 29
  closures signed each. Forecast: all met; the frames of these scenes
  are further apart than the gate for most of each run, so the rule
  should act on few of them and the figures move by hundredths. This PC,
  the three side by side. (agent; the owner may override.)
- 2026-11-12, **the five targets' widths under module 6's poses: the
  gate passes and both widths are in tolerance on all five; the forecast
  of how close to Stage 2's they would sit was wrong, and the five are
  less alike than Stage 2's five.** (This PC, one at a time, 215 to 252 s
  and 1.9 to 2.0 GiB each; 1150 frames, 600 000 points, band 60-250,
  corrected deprojection, as registered.)

  | | X error, module 6 | X, Stage 2 | Y error, module 6 | Y, Stage 2 | gate: coherence, accuracy, orthogonality |
  | --- | --- | --- | --- | --- | --- |
  | `target-01` | -0.188 | -0.097 | +0.149 | -0.045 | 99.2%, 24 of 24, 1.32 deg: pass |
  | `target-02` | +0.111 | -0.045 | +0.303 | -0.012 | 99.5%, 24 of 24, 1.43 deg: pass |
  | `target-03` | +0.009 | -0.084 | +0.013 | -0.010 | 99.6%, 24 of 24, 1.47 deg: pass |
  | `target-04` | -0.123 | -0.003 | +0.153 | +0.026 | 99.8%, 24 of 24, 1.51 deg: pass |
  | `target-05` | -0.136 | +0.073 | +0.011 | +0.071 | 99.5%, 24 of 24, 1.83 deg: pass |

  Lines (gate passes, X within 0.475, Y within 0.445): met on five of
  five. The largest error is `target-02`'s Y, +0.303, two thirds of its
  tolerance. Forecast (each width within 0.1 mm of Stage 2's): wrong on
  six of the ten, by up to 0.32. Not a line of this reading but Stage
  2's own, so said: the five span 0.30 mm in X and 0.29 in Y, over half
  the tolerance (0.24 and 0.22), where Stage 2's five span 0.17 and
  0.12. A chain placed frame by frame is in tolerance on these and is
  not as repeatable as the turntable model. `target-03`, the one that
  failed (b), reads the best widths of the five, and `target-02`, which
  met (b) with room, the worst: the pose yardstick from the start and
  the widths do not rank the captures alike. Evidence:
  `dense-fit/module-6/widths/`.
- 2026-11-12, **P1 and P2 on module 6, run out of order as said above:
  every line met.** (This PC, 09:35 to 10:32, the three side by side;
  the module's hashes unchanged after it.)

  | | placed | span error | span, all pairs | aim residual: median / 95% / worst | closures | before module 4 |
  | --- | --- | --- | --- | --- | --- | --- |
  | P1, the part alone | 1014 of 1014 | -0.144 mm | -0.168 to -0.096 | 0.075 / 0.091 / 0.101 | 29 offered, 29 signed | -0.135, 0.165 at 95% |
  | P1, the part on the table | 1014 of 1014 | -0.178 | -0.253 to -0.127 | 0.096 / 0.134 / 0.166 | 29, 29 | -0.154, 0.109 |
  | P2, R8's two loops | 850 of 850 | +0.018 | -0.018 to +0.047 | 0.011 / 0.028 / 0.047 | 29, 29 | +0.011, 0.037 |

  Lines: P1 span and aim residual 95% at most 1.1 mm with at least 964
  placed, both scenes: met. P2 1.1 mm both, all 850 placed, aim residual
  95% at most 0.1, span over all pairs within 0.3, closures signed: met.
  Forecast (figures move by hundredths): so. Alone the model reference
  placed 915 frames and the adjacent 98; on the table 842 and 171; no
  rescue and no coarse recovery in either. 2889, 3151 and 2085 s of
  registration. These make no pass of module 6: its P3 stands failed on
  `target-03`. Evidence: `dense-fit/module-6/p1-p2/`.
- 2026-11-12, **why `ball-10` loses its place again one frame after
  finding it, read from module 6's recorded decisions and a probe of the
  pair fit; no change made by this entry.** The ball hides its block
  from frame 332; every frame after is offered from where the tracker
  last stood and holds nothing, which is right while the block is
  hidden. Frame 789 (the view of frame 314, a turn on) is placed, 0.20
  mm from the turntable model's pose. Frame 790 is refused on all three
  references with every turn held back. The probe (`fit_pair` alone,
  the turntable model's poses as truth; it printed numbers:
  `dense-fit/module-6/refind/ball-probe.log`): frame 790 fitted on 789,
  the frame the tracker asked for, 0.6 mm of view away, holds everything
  and lands 0.01 mm off from a start of no motion; fitted on frame 331,
  10.1 mm of view away, it holds nothing from any start. Module 6's rule
  finds 789 nearer than the gate and replaces it with the most recent
  held frame that is not, and after a re-find the most recent such frame
  is the last one before the loss, wherever that was: here 331. In a
  steady chain the most recent far frame is the nearest far frame, 1.3
  to 1.9 mm away; the rule said "most recent" and meant that. On this
  scene the fit holds from the true start at 2.4 and 5.1 mm of view and
  not at 9.4 or 15.6, and from a start 5 mm out at none of them.
- 2026-11-12, **module 7, written before it is built or run: a stand-in
  is no further than the fit reaches.** One rule added to module 6's: a
  held frame stands in for a near one only when the view has moved from
  it by no more than `FAR_REACH_MM`, 3.0 mm, the distance inside which
  the fit looks for a partner at its coarsest (`COARSE_GATE_MM`); the
  measure is the one `FAR_MM` uses. With none inside it the reference
  asked for stands, as it does now when nothing far is held. For a
  reference of several (added while building, before any run): a near
  member that nothing replaces is left out, as now, only when a member
  within the reach remains; with none, it is kept, because the other
  members are then all too far to hold the frame by themselves. What is
  known of that distance before the run: pairs of the targets 2.6 mm of
  view apart read 0.015 to 0.019 mm from the accepted poses, and the
  lean grows again by 5 mm (2 to 4% of the motion). No other value is
  tried. A frame placed on a near reference leans by a few hundredths of
  a millimetre a step until frames far enough are held again, four steps
  on a turntable; that is the cost taken for not losing the place.
  `dense_fit.py`, `tools/dense_fit_study.py`, `tracking.py` and
  `pipeline.py` stay module 6's to the byte.
  **Lines.**
  - *T1, T2, T3* stand by identity, as for modules 5 and 6.
  - *Targeted tests* on the fleet: module 6's, and a new one (a far
    frame beyond the reach does not stand in and the reference asked for
    stands; one inside the reach, though older, does).
  - *P3 on the five targets:* in a steady turn every stand-in is 1.3 to
    1.9 mm away, so the rule should never act: the poses are to be
    module 6's to the last digit on all five. If so, module 6's figures,
    its failure on `target-03` and its widths stand for module 7 and
    nothing is read again. If any pose differs, (a) to (d) are read
    afresh on that capture and where the rule acted is found.
  - *P1 and P2:* run again, lines as registered. Their frames are
    further apart, so a second stand-in of a merged reference can lie
    beyond 3 mm: identity is not forecast, figures within hundredths
    are.
  - *`ball-10`,* (i) to (iv) as registered for module 6. Forecast: the
    frames from 790 until the block hides again (about 806) are placed,
    so 340 to 350 placed against 332, and nothing more: every later
    frame is still offered from where the tracker last stood. A count
    below 332, or a placed frame over 0.37 mm at the 95th percentile,
    fails it.
  - Run on this PC: the five targets and the ball side by side, then P1
    and P2.
- 2026-11-12, **module 7 built, said before any of its runs is read.**
  `dense_track.py` is module 6's with `FAR_REACH_MM` (3.0) in the
  stand-in search and the rule for a reference of several as amended in
  the entry above; `test_dense_track.py` has one new test (a far frame
  beyond the reach does not stand in, alone or among several, and one
  inside the reach does though it was placed earlier); the other five
  files are module 6's to the byte. Hashes and copies in
  `dense-fit/module-7/`. A smoke here of the dense tracker's seventeen
  test functions, called directly: seventeen passed. Ruff and mypy clean
  here. The targeted tests are on the fleet (accepted on Core), and the
  five targets and `ball-10` are started on this PC, the ball's run
  recording every decision.
- 2026-11-12, **module 7's targeted tests pass on the fleet; its
  real-capture run was stopped at the owner's word at 11:31, 53 minutes
  in, before any target had finished. Module 7 is unproven and its
  forecast for the ball was wrong.** Tests: 187 passed in 339 s (Core),
  ruff and mypy clean (`dense-fit/module-7/tests/`). Of the six runs
  only `ball-10` had finished (1745 s): 332 of 1150 placed, the same
  count as module 6 and not the 340 to 350 forecast; 0.159 mm at the
  95th percentile over 208 frames; 331 of the first 332; every placed
  frame chosen with nothing held back. The one frame placed after the
  first loss is 805 and no longer 789, so the bound changed which frame
  finds the place and did not keep it afterwards: the reading of frame
  790 above explains module 6's second loss and is not the whole of why
  the place is not kept. Its lines (i) to (iv) are met as module 6's
  were; the count is not below 332. The five targets were not read:
  whether their poses are module 6's to the last digit is not known. P1
  and P2 were not run on it. The working tree holds module 7's
  `dense_track.py`; module 6's is in `dense-fit/module-6/`. No further
  run is started without the owner's word. Evidence:
  `dense-fit/module-7/p3-stopped/`.
- 2026-11-12, **module 7's run on the five targets is resumed at the
  owner's word, said before it is read.** The owner asked at 13:10
  whether the tests could resume, after moving this PC's swap into
  compressed memory (the stop was for the disk the swapping used, not
  for the run). Deviation from the registered run: the ball is not run
  again; its result from the stopped run stands, each capture being its
  own process on the same bytes (hashes checked against
  `dense-fit/module-7/SHA256SUMS` before the start). The five targets
  run side by side as before, now inside a 10 GB memory limit with swap
  disallowed (`systemd-run --user --scope -p MemoryMax=10G -p
  MemorySwapMax=0`), so a run that outgrows it ends alone; the earlier
  runs peaked at 1.5 GiB a capture. Lines as registered: the poses are
  forecast module 6's to the last digit on all five. P1 and P2 follow
  under the same limit.
- 2026-11-12, **module 7 is dropped and the working tree is module 6's
  again (agent; the owner may override).** The resumed run was stopped
  by me at 13:23, ten minutes in, with no capture finished and nothing
  read, after the owner asked why the check takes two hours. The answer
  is that it should not have been run at all: module 7 was built to
  keep the place on `ball-10` after frame 789 and on its one result it
  does not (332 placed, as module 6), so two hours of every core would
  have proved only that a rule which does nothing useful also does no
  harm. `dense_track.py` and `test_dense_track.py` are module 6's to
  the byte again (checked against `dense-fit/module-6/SHA256SUMS`);
  module 7's copies stay in `dense-fit/module-7/` for Stage 3, where
  re-finding is to be judged on Sitting 3's data. Module 6's results
  stand as recorded: P1 and P2 met, P3 four of five.
  **What the stopped run showed about this PC.** Inside its 10 GB limit
  the run peaked at 7.96 GiB, and that was enough to fill the 32 GB
  compressed swap and put 5.8 GB on the disk again: the PC had 15 GB
  available before the start, and what is swapped here compresses only
  2.2 to 1 (30.3 GB held in 13.5), so making 8 GB of room means
  swapping about 17. Five captures side by side do not fit on this PC
  as it is loaded now. From here: one capture at a time here while
  developing (1.5 GiB), on a slice where a slice answers the question;
  the full set once, when a module is complete, as the owner's rule on
  suites already says.
  **Why a check takes an hour.** 1150 frames, 2.9 fits a frame, 0.85 s
  a fit (24 restarts of 8 rounds; 0.09 s without them): about 47
  minutes of one core's work for one capture, and the five side by side
  fill the twenty cores, 62 to 66 minutes. The three synthetic checks
  are the second hour. The same 47 minutes is what the product would
  take over a two-minute capture with the switch on, so the time is the
  product's problem and not only the tests'. The measured ways down are
  in `dense-fit/speed/` (GPU searches 2.4 times with identical poses,
  threads 1.5 times) and none is in the module; that is the next piece
  of work, before any further change to what the fit decides.
- 2026-11-12, **module 8, written before it is built or run: the fit's
  restarts on threads, and nothing it decides changed.** `fit_pair`'s 24
  restarts are independent of one another and the choice among them is
  made afterwards in a fixed order; module 8 hands them to a thread
  pool and makes the choice in that same order. No constant, gate or
  rule changes; `dense_track.py`, `tracking.py` and `pipeline.py` stay
  module 6's to the byte and only `dense_fit.py` (and its test) differ.
  The number of threads is a setting of the module; with one thread the
  restarts run in the loop they run in now. The GPU searches (2.4 times
  on the prototype) are not in this module: threads come first because
  they need nothing the fleet lacks, and what they leave is measured
  before the GPU is taken up.
  **Before building, a probe of speed only:** the scratch prototype
  (`dense-fit/speed/fast_fit.py`) on the 50-frame slice of `target-02`
  under module 6's tracker, one run at a time, at 1, 4, 8, 12 and 23
  threads on all of this PC's cores, each run's poses hashed. It picks
  the default thread count and nothing else.
  **Lines.**
  - *Identity on the slice:* the poses file is the same to the byte at
    every thread count, and the same as with one thread. A single
    differing byte fails the module.
  - *Identity in a test:* on the fleet, a fit with threads returns the
    `DenseFit` of a fit without, field for field and bit for bit, on
    pairs where a restart is kept and where none is; with module 6's
    targeted tests.
  - *Identity on a whole capture:* `target-03` alone on this PC, inside
    a memory limit, its 1150 poses the same to the byte as module 6's
    filed `target-03-fbf-dense-poses.json`. If so, every result of
    module 6 stands for module 8 (T1 to T3, P1, P2, P3 and the widths)
    and none is run again.
  - *Speed* is reported, not a line. Known from the prototype on four
    cores: 0.89 s a fit to 0.48. Forecast on twenty cores at the best
    count: under 0.30 s a fit, so `target-03` alone in under 25 minutes
    against the 62 to 66 the five took side by side.
- 2026-11-12, **module 8's probe of speed: threads halve a fit and
  stop there; my forecast was wrong.** The prototype on the 50-frame
  slice (185 fits), one run at a time on all twenty cores, inside a
  3 GB limit:

  | threads | whole run | a fit |
  | --- | --- | --- |
  | 1 | 177.5 s | 0.810 s |
  | 4 | 98.1 s | 0.402 s |
  | 8 | 96.4 s | 0.390 s |
  | 12 | 98.8 s | 0.398 s |
  | 23 | 103.8 s | 0.424 s |

  The poses file is the same to the byte in all five (`76ad40d615c1`).
  Under 0.30 s a fit was forecast and 0.39 is what there is: the
  searches run side by side and the arithmetic between them does not,
  so more than four threads buy nothing. The default is four. A whole
  capture is then about half an hour alone and not the "under 25
  minutes" forecast with it. The run outside the fits is 24 to 28 s of
  the slice either way. Evidence: `dense-fit/module-8/probe/`.
- 2026-11-12, **module 8 built, said before its runs are read.**
  `dense_fit.py` gains `RESTART_THREADS` (four, and no more than the
  machine's cores), `restart_threads()` to read or set it and a pool
  made when first needed (and again after a fork); `fit_pair`'s loop
  over the restarts becomes a function of one restart, asked of each
  on the pool, and the choice among the answers in the order the loop
  had. `test_dense_fit.py` has one new test: five pairs (a restart
  kept, none kept, nothing marking the place, the ball with its block,
  the ball alone with directions held back) fitted on one, two and
  seven threads, every field of every fit the same to the bit. The
  other five files are module 6's to the byte; hashes and copies in
  `dense-fit/module-8/`. Ruff and mypy clean here; a smoke of the two
  test files' functions called directly: 38 passed. Started: the
  targeted tests on the fleet, and the slice through the module itself
  at one and four threads.
- 2026-11-12, **module 8, identity on the slice: met.** Through the
  module itself, under a 3 GB limit: one thread 166.0 s (0.776 s a
  fit), four threads 98.5 s (0.399 s a fit); both poses files are
  `76ad40d615c1`, the probe's. (A first attempt failed in my scratch
  runner, which lacked the guard a forked helper needs, and printed
  nothing of the fit.) The fleet took the targeted tests on Core;
  `target-03` alone is started on this PC at 13:43 inside a 3 GB limit,
  its poses to be hashed against module 6's (`8c2836d07a32`).
  Evidence: `dense-fit/module-8/slice/`.
- 2026-11-12, **module 8's targeted tests pass on the fleet:** 187
  passed in 306 s on Core (module 6's 186 and the new one), ruff and
  mypy clean (`dense-fit/module-8/tests/`).
- 2026-11-12, **module 9, written before it is built or run: the fit
  on this PC's GPU.** The owner asked why a GPU task is on the CPU. The
  answer recorded: yesterday's prototype moved only the searches to the
  GPU so that the poses stayed the same to the byte, and that left the
  gain at 0.32 s a fit; threads were then taken first for being small.
  That order undersold the GPU. Measured today on one pair of
  `target-02` (frames 400 and 404) with the prototype's GPU searches:
  205 ms a fit, of which the per-point arithmetic of the restarts still
  done in numpy is 94 ms (carrying and the view test 15, residuals and
  trimming 38, centre, rows and normal matrix 41), the GPU searches 19,
  the small solves 8, and the fit's other solves (one start each, on
  the CPU) about 84. Module 9 moves the per-point work of every solve
  round to compute shaders: carrying, the view test, the search, the
  residual, and the sums a round needs, for every start at once; the
  CPU keeps the trimming thresholds and the six-by-six solve. The same
  path serves the solves of one start and the costs. It is a second
  implementation beside the CPU's, chosen by a switch that is off
  unless asked for; the CPU's stays the reference and is what the fleet
  runs. The arithmetic is summed in another order, so the answer is the
  CPU's to rounding and not to the bit.
  **Lines.**
  - *Pairs:* on T3's ten hard pairs and on forty pairs of the slice,
    the GPU fit keeps the same restart and holds back the same number
    of directions as the CPU fit, and moves no point of the frame by
    more than 1e-6 mm from where the CPU fit puts it. Forecast: under
    1e-9. One pair outside fails the module.
  - *Slice:* through the tracker, every frame of the 50 gets the same
    decision as on the CPU and no pose differs by more than 1e-6 mm at
    the target's distance.
  - *Whole capture:* `target-03` alone: the same decision on all 1150
    frames and no pose more than 0.001 mm from module 8's. If so,
    module 6's results stand for the GPU path (no line of P1 to P3 or
    of the widths is within 0.001 mm of its figure).
  - *Tests:* the CPU's tests unchanged on the fleet; the GPU path's
    tests skip where there is no GPU and are smoked here.
  - *Speed* is reported. Forecast: under 0.15 s a fit on the slice
    (0.40 on four threads, 0.78 on one).
- 2026-11-12, **module 9's engine built, and its pairs named before
  any is fitted on the GPU.** `scanner3d.dense_gpu` (OpenGL 4.3 compute
  shaders in double precision, on this PC's Radeon through PySide6's
  offscreen context and PyOpenGL): one pass carries the surface points,
  asks the target's cameras and finds each its partner in a grid of
  cells; one does the same for the edge points by the drop rule; one
  takes the sums of a round, 64 lanes a start. What was measured while
  it was built, on two pairs of `target-02` (frames 400 onto 404 and
  onto 410; probes, no line read from them): solves of one start at
  both gates, a search of 24 starts, the costs, and frozen directions
  about a given centre all end within 5.7e-14 mm of the CPU's, the
  counted points the same. Two things found on the way. The driver's
  double division is good to about nine digits only, which showed as
  1e-7 in the radius and in the view test's pixel; every division a
  result hangs on is now corrected by one step (`q + (a - q b) / b`),
  and the square root likewise. The sums taken by one thread a start
  took 26 ms; across 64 lanes 1.35 ms. A search of 24 starts over
  eight rounds: 42 to 52 ms against the CPU's 376 to 390; the costs 14
  to 18 ms against 91 to 108. The seam in `fit_pair` is drafted on a
  copy (the working tree is not touched while `target-03` runs on it):
  on those same two pairs the whole GPU fit is the CPU's to 5.1e-14 mm
  with the same restart and nothing held back, at 0.14 to 0.16 s a fit
  while the CPU run has four cores. Of that, about 0.09 s is waiting
  on the GPU's answers: a round of one start costs more there (about
  3.5 ms, three round trips) than on the CPU (about 2 ms); the gain is
  all in the 24 starts at once.
  **The pairs, named now.** *T3's ten hard pairs* are, from T3's filed
  third run (`dense-fit/registered-3/t3/`, pairs 8 frames apart, fitted
  from no motion as T3 fits them), the six kept restarts nearest the
  five-sigma line, where rounding could turn the choice: `target-03`
  500-508 and 750-758, `target-04` 400-408 and 2250-2258, `target-05`
  450-458 (all 5.1) and `target-01` 775-783 (5.3); and four of
  `ball-10` that hold directions back: 650-658 (two), 675-683 (three),
  850-858 (one, with a restart kept) and 1600-1608 (two). *The forty
  pairs of the slice* are frames 202 to 280 of `target-02`, each onto
  the frame two before it, fitted from no motion and again from the
  CPU fit of the pair before (the tracker's way): 79 fits.
- 2026-11-12, **module 8's whole capture: identical.** `target-03`
  alone on this PC, four restart threads, inside a 3 GB limit: 2073 s
  (34.6 minutes; peak 1.55 GiB), its poses file `8c2836d07a32`, which
  is module 6's. All three of module 8's identity lines are met, so
  module 6's results stand for it unchanged. The forecast of under 25
  minutes was wrong (the GPU probes above ran beside it for its last
  quarter of an hour, which accounts for a little of it and not for
  ten minutes). Evidence: `dense-fit/module-8/capture/`.
- 2026-11-12, **module 9's seam built, and a gap in my own gate
  closed.** `dense_fit.fit_on("gpu")` (the CPU unless asked; a GPU that
  cannot be had says why and the fits stay on the CPU; a forked child
  fits on the CPU) and `reconstruct --dense-fit-on gpu`. Tests: the
  seam through an engine that answers the CPU's way gives the
  reference's fits to the bit and runs everywhere; the shader tests
  run where `SCANNER3D_TEST_GPU=1` asks, as the repository's other GPU
  tests do. Smoked here by direct call: the new tests, and the 38 of
  the fit and the tracker. Found while doing it: the repository's gate
  is `mypy` over `src` and `tests`, and my fleet script had been
  running `mypy src`; eleven complaints had stood in the dense tests
  since yesterday. All are annotations, none changes what a test
  asserts; they are fixed, and the script now runs the repository's
  command.
- 2026-11-12, **module 9, the Pairs line, first run: FAILED, by a
  fault in my shader, not by rounding.** 89 fits (the ten hard pairs
  and the slice's 79): the same restart and the same number of
  directions held back on all 89, but six ended 3e-4 to 1e-3 mm from
  the CPU's (`target-05` 450-458, and the slice's 212-214 seeded,
  228-230 and 236-238 each way); the other 83 within 1.3e-13. One pair
  outside fails the line, and the line is not moved. (Also read from
  it: on the module as it stands only two of the ten "hard" pairs
  still keep a restart, 5.07 and 11.2 sigmas; T3's third run was of
  the module before the hidden faces and the outline. They were named
  from that run and are kept as named.)
  The cause, traced on `target-05` 450-458: every solve of the fit
  agreed to 6e-14 until the last, which started 3e-14 from the CPU's
  start and ended 5.6e-4 away; the points seen, their partners and the
  edge partners were all the same. The edge points kept are those no
  further than the nine-tenths quantile of their distances; with 971
  paired the quantile is the 874th distance itself, and its point is
  kept. My sums shader was given the quantile and compared each
  point's squared distance, taken again, with its square: in the last
  bit that drops the very point the quantile is. It happens whenever
  one more than a multiple of ten edge points are paired where the fit
  settles, hence six in 89. The surface points were not affected (the
  shader compares the stored residual the quantile was taken of).
  The repair: the CPU, which takes the quantile, also says point by
  point which edge points are kept, by the reference's own test on the
  numbers the quantile was taken of, and the shader is told. On the
  traced pair the round then ends 3.2e-14 mm from the CPU's. A test
  that puts 61 starts through one round, some with the quantile on a
  distance, fails on the first engine and passes on the repaired one.
  The run above is void; the Pairs line is run again in full on the
  repaired module, its hashes filed afresh (`dense-fit/module-9/`; the
  first run, its hashes and the traces in `first-run/`).
- 2026-11-12, **module 9, the Pairs line again, on the repaired
  module: met.** The same 89 fits: the same restart and the same
  directions held back on all 89, and no point further than 1.22e-13
  mm from where the CPU fit puts it (forecast under 1e-9: right).
  Speed in that check, the CPU on four threads against the GPU: 0.30
  to 0.39 s a fit against 0.17 to 0.31; on the slice's pairs 0.335
  against 0.192. Evidence: `dense-fit/module-9/pairs/`.
- 2026-11-12, **module 9, the Slice line: FAILED as written, and the
  cause is in the tracker, not in the fit.** The CPU path of module 9
  gives the slice's poses to the bit (`76ad40d615c1`, as modules 6 and
  8). The GPU path: 50 of 50 placed, the same count of fits (143 and
  42), of references kept, of closures offered, tried and signed (the
  same pairs), and poses up to 0.0226 mm from the CPU's (frames 0 to
  24 within 1e-13, frame 25 at 0.009, most frames after 31 at 0.002 to
  0.02). The line is 1e-6 mm; it fails, and is not moved. Speed: 71.3
  s for the slice against 96.3 on four threads, 0.256 s a fit against
  0.393 (forecast under 0.15: wrong; see below).
  Traced (`dense-fit/module-9/slice/`): every one of the 185 fits,
  made both ways from the same input, agrees to 1.0e-13 mm, along the
  CPU's run and along the GPU's; the GPU run repeats itself to the
  bit. The runs part at one place: with twelve keyframes held, the
  tracker evicts "the keyframe closest to another keyframe, ties to
  the lowest index" (`IncrementalTracker._evict`). The closest pair
  was keyframes 6 and 8. Each of the two has the other as its nearest,
  at the same distance, so this is always a tie between them; but the
  distance is taken from one pose to the other (`a.inverse() @ b`),
  and from 6 to 8 it is 1.1904289292011294 where from 8 to 6 it is
  ...1305. The tie is therefore never seen as one, and which keyframe
  goes is decided by the sixteenth digit: the CPU run evicted 6, the
  GPU run, whose poses differ in the thirteenth, evicted 8. From there
  the model reference is made of other frames and the poses differ by
  hundredths of a millimetre. On random pose pairs the distance one
  way differs from the other in its last bits for 1010 of 2000.
  What this means beyond module 9: every result of the tracker so far,
  shipped fit and dense alike, carries this. The same capture on
  another machine, another numpy, or another order of arithmetic can
  evict the other keyframe of the closest pair and end hundredths of a
  millimetre elsewhere. It is small against the owner's tolerance
  (0.2 mm + 0.3%) and no verdict so far is that close, except
  `target-03`'s P3 (0.505 against 0.45), which is not within a few
  hundredths either. But it is why no second implementation of the
  fit could ever have met the Slice line, and my compare did not look
  at which keyframes were held, only at how many.
  Module 9's GPU fit stands as built (Pairs met); its Slice and Whole
  capture lines cannot be read until the tracker's tie is a tie. That
  is a change to the tracker, so it is its own module.
- 2026-11-12, **module 10, written before it is built or run: the
  eviction's tie made a tie.** `_evict` takes the distance between two
  keyframes one way round only (from the lower index to the higher),
  so the two keyframes of the closest pair score the same number to
  the bit and the lower index goes, as the rule has always said.
  Nothing else changes: not the distance, not the bound, not who is
  protected. It changes which keyframe is evicted wherever the
  sixteenth digit had been choosing the higher one, for the shipped
  fit as for the dense one, so module 6's registered results no longer
  stand by identity and are run again.
  **Lines.**
  - *Tests:* the score an eviction ranks by is the same for both
    keyframes of a pair on random poses, and of two keyframes equally
    close to each other the lower index goes whichever of the two
    distances is the smaller in its last bit. The targeted tests on
    the fleet, and, the tracker being shared with the shipped fit, the
    full suite once when the module is complete.
  - *Slice (module 9's line, with what it should have looked at):*
    CPU path and GPU path hold the same keyframes after every frame,
    choose the same model frames, make the same decisions, and no pose
    differs by more than 1e-6 mm.
  - *Whole capture (module 9's line):* `target-03`, CPU path against
    GPU path: the same keyframes and decisions on all 1150 frames and
    no pose more than 0.001 mm apart. If this fails, the fork is
    traced as above before anything else is run.
  - *Results:* the five targets of Stage 2 once on module 10, on the
    GPU path, one at a time inside a memory limit, read by P1 to P3
    and the widths exactly as written for module 6. Forecast: the same
    verdicts as module 6 (P1 and P2 met, P3 four of five with
    `target-03` near 0.5 against 0.45, the widths in tolerance), the
    figures moved by a few hundredths of a millimetre at most.
  - *Speed* is reported, for a whole capture.
  **Module 9's speed, as far as it is known.** A GPU fit is 0.19 to
  0.26 s where the forecast was 0.15. A search of 24 restarts takes
  about 45 ms there against 380 on one core; but a solve of one start
  costs more on the GPU than on the CPU (about 3.5 ms a round against
  2: three round trips to the card for some two thousand points), and
  a fit has about sixty such rounds. With the fits at a quarter of a
  second, what is left of a frame is no longer mostly the fit: of the
  slice's 71 s, 24 s are outside any fit (reading, the frames' normals
  and trees, the model reference, the closures' bookkeeping). That
  half second a frame is now the larger target, and is measured before
  the GPU's round is worked on further.
- 2026-11-12, **module 10 built; its Slice line: met.** The change is
  one method (`IncrementalTracker._keyframe_gap`: the distance between
  two keyframes, always from the lower index to the higher) and
  `_evict` ranking by it. Hashes in `dense-fit/module-10/SHA256SUMS`
  (`tracking.py` 740fe7b0cb7a; the fit, the GPU engine and the dense
  tracker are module 9's to the byte). Two tests added: the gap is the
  same number from either end of every pair, on poses where
  `_pose_distance` both ways is not; and of the closest pair the lower
  index is evicted on sixty walks, among them 32 where the distance
  from the lower to the higher is the larger in its last bits and 27
  where it is the smaller. Both fail on the rule as it was (checked by
  putting the old rule back) and pass on module 10. Called directly as
  a smoke, with the three eviction tests beside them; ruff and mypy
  (src and tests) clean. A first draft of the walk turned about the
  origin and showed no difference between the two ways round: with no
  translation in the poses the two are the same to the bit, so the
  walk turns about a spindle off the origin, as a turntable's is.
  **Slice** (the 50 frames of `target-02`, CPU path then GPU path):
  the same frames placed, fits, references kept, closures offered,
  tried and signed; the same keyframes held and the same model frames
  chosen at all 49 choices; no pose further than 9.98e-14 mm from the
  other path's (line: 1e-6). Evidence: `dense-fit/module-10/slice/`.
  Read beside it, not a line: module 10's CPU path is no longer module
  6's to the bit (`0b55b18078b0` against `76ad40d615c1`). At the
  eviction after frame 26 the old rule dropped keyframe 4 of the
  closest pair 2 and 4, the new one drops 2; the poses are the same to
  frame 42 and then up to 0.026 mm apart. That is the size of what the
  sixteenth digit had been deciding.
  The speeds this run printed (0.745 s a fit on the CPU, 0.337 on the
  GPU) are not the module's: the PC's load average was 33 from other
  work while it ran, against 0.393 and 0.256 on the same slice when it
  was quiet. Speed is read from a run on a quiet machine, or stated
  with the load.
  Now running: the Whole capture line (`target-03`, GPU path then CPU
  path, one at a time inside a 4 GB limit) and the targeted tests on
  the fleet.
- 2026-11-12, **module 10's Results line, made exact before anything
  of it is run.** As written it says "the five targets ... on the GPU
  path ... read by P1 to P3 and the widths". P1 and P2 are not read on
  the targets: they are the simulated part (alone, on its table) and
  R8's two loops, made by `tools/stage4_part_check.py --dense` and
  `tools/r8_span.py --dense`, which have no switch for where the fits
  are done. So: P3 and the widths are read on the five targets, fitted
  here on the GPU path, one at a time (`target-03`'s is the Whole
  capture line's own GPU run, not made twice); P1 and P2 are run on
  the fleet, on the CPU path, with their lines as registered for module
  6. `ball-10` is not part of the line (it is not one of the five, and
  what it shows, re-finding, is Stage 3's and not touched by module
  10). The lines and the forecast are unchanged.
- 2026-11-12, **module 10, the targeted tests on the fleet: met.** 206
  passed, 3 skipped (the three that need a real GPU, which the fleet
  has none of; they pass here by direct call on module 9's engine,
  which module 10 does not touch); ruff and mypy clean there. P1 and P2
  are submitted to the fleet behind them.
- 2026-11-12, **P1 and P2 on module 10: every line met; my forecast of
  how little they would move is wrong for the part on its table.**
  (Fleet, core, the three side by side on four cores, 42 minutes, CPU
  path.)

  | | placed | span error | span, all pairs | aim residual: median / 95% / worst | closures | module 6 |
  | --- | --- | --- | --- | --- | --- | --- |
  | P1, the part alone | 1014 of 1014 | -0.152 mm | -0.173 to -0.109 | 0.076 / 0.092 / 0.098 | 29 offered, 29 signed | -0.144; 0.075 / 0.091 / 0.101 |
  | P1, the part on the table | 1014 of 1014 | -0.160 | -0.219 to -0.110 | 0.090 / 0.197 / 0.272 | 29, 29 | -0.178; 0.096 / 0.134 / 0.166 |
  | P2, R8's two loops | 850 of 850 | +0.015 | -0.028 to +0.038 | 0.018 / 0.041 / 0.068 | 29, 29 | +0.018; 0.011 / 0.028 / 0.047 |

  Lines: P1 span and aim residual 95% at most 1.1 mm with at least 964
  placed, both scenes: met. P2 1.1 mm both, all 850 placed, aim
  residual 95% at most 0.1, span over all pairs within 0.3, closures
  signed: met. Forecast "the figures moved by a few hundredths of a
  millimetre at most": right for the spans (0.008, 0.018, 0.003) and
  for the part alone; wrong for the part on its table, whose aim
  residual at 95% went from 0.134 to 0.197 and whose worst frame from
  0.166 to 0.272 (frame 918), a tenth of a millimetre. So one keyframe
  held in place of its neighbour can move the far end of a 1014-frame
  chain by a tenth, not by hundredths; the slice (0.026 mm over 50
  frames) was too short to show it. Two things differ between these
  runs and module 6's, the module and the machine (the fleet's guest
  against this PC), and this run does not separate them. No rescue
  and no coarse recovery in either part scene; the model reference
  placed 892 and 846 frames. Evidence: `dense-fit/module-10/p1-p2/`.
- 2026-11-12, **module 10, the Whole capture line: met, and with it
  module 9's.** `target-03`, all 1150 frames, GPU path then CPU path,
  one at a time inside a 4 GB limit (peak 2.3 GB, nothing in swap):
  the same 1150 placed, 3443 tracker fits, 690 closures offered and 60
  tried and signed (the same pairs), the same keyframes held and the
  same model frames chosen at all 1149 choices, and no pose further
  than 4.0e-12 mm from the other path's (line: 0.001 mm). Evidence:
  `dense-fit/module-10/capture/`.
  **Speed, a whole capture** (the PC's load average 9 to 12 from other
  work, so these are not best figures): GPU path 1565 s, 3503 fits at
  0.259 s; CPU path on four threads 2106 s, 0.431 s a fit. So the fits
  are 908 s of the GPU run and 657 s are outside any fit: 0.57 s a
  frame of reading, normals, trees, references and closures, which the
  GPU does not touch. The whole run is 1.35 times faster where the fit
  is 1.7 times faster; module 9's forecast (0.15 s a fit) stays wrong.
  The four other targets follow on the GPU path, then P3 and the
  widths are read on the five.
- 2026-11-12, **where the time goes now, two probes run while the
  four targets are being fitted (so both shared the PC and the card
  with that run; shares are to be trusted more than seconds).** No
  code changed. Evidence: `dense-fit/module-10/profile/`.
  *The 50-frame slice on the GPU path under cProfile, 93 s:* the fits
  63 s (185, of which 42 are the closures'); building dense frames 11
  s (134 builds for 50 frames, because each closure builds its two
  frames again: a slice with 42 closures overstates this, a whole
  capture tries 60 for 1150 frames); the pose graph's optimisation 10
  s; the thinned preparation of each frame 5 s; references' trees and
  merging 6 s. Inside the fits: the three single-start solves take 33
  s, more than the search of 24 restarts (23 s), and 42 s of all of it
  is spent in read-backs from the card.
  *What a read-back is made of (15 fits of the synthetic pairs, a
  `glFinish` put before each read):* waiting for the card 3.38 s of
  4.61, copying 0.16 s. The wait is about 2 ms for a dispatch over
  2200 points and 2.6 ms for one over 52,800, so it is not the
  arithmetic: it is a fixed cost of each round trip, and a round makes
  three (the surface partners, the edge partners, the sums), because
  the two trimming thresholds are taken on the CPU in between. So the
  lever in the fit is one round trip a round in place of three, which
  needs the two thresholds on the card to the bit; or, cheaper and
  smaller, the single-start solves left on the CPU (about 2 ms a round
  there) and only the search sent to the card. Outside the fit the
  pose graph (pure Python, and it grows with the capture) and the
  frames' preparation are the candidates; a slice cannot size them for
  a whole capture, so one whole capture is profiled when the card is
  free, before anything is built. Whatever is built is its own module
  with its lines first.
- 2026-11-12, **a third probe, and module 11 written before it is
  built: on the GPU path only the search goes to the card.** One fit
  made four ways turn about on eleven pairs of the slice, unseeded and
  seeded (21 fits; the PC and the card shared with the targets' run,
  so the order is to be trusted more than the seconds;
  `dense-fit/module-10/profile/ways.py`, by patching, the module
  untouched):

  | | s a fit | against the CPU fit |
  | --- | --- | --- |
  | CPU, four threads | 0.368 | the reference |
  | GPU, module 9 | 0.301 | same restart and held-back 21 of 21, worst 6.4e-14 mm |
  | GPU with a `glFinish` before each read | 0.289 | the same; no gain worth having |
  | single-start solves and costs on the CPU, the search on the card | 0.215 | 21 of 21, and to the bit on all 21 |

  The mixed way is to the bit here because none of these fits keeps a
  restart, so the answer is made of CPU solves alone and the card only
  says that no restart is closer; a fit that keeps one starts its last
  solves from a GPU answer and is the CPU's to rounding.
  **Module 11.** With `fit_on("gpu")`, `fit_pair` sends the search of
  restarts (their solves and their costs) to the engine and does
  everything else itself, as on the CPU. The engine is unchanged; the
  CPU path is unchanged. **Lines.**
  - *Tests:* through the stand-in engine every fit is the reference's
    to the bit and the engine is asked for searches only; the three
    real-GPU tests pass here by direct call; the targeted tests on the
    fleet.
  - *Pairs:* module 9's 89 fits: the same restart and the same
    directions held back on all 89, no point further than 1e-9 mm from
    the CPU's. Forecast: to the bit on every fit that keeps no restart.
  - *Slice:* the CPU path gives module 10's poses to the bit
    (`0b55b18078b0`); the GPU path holds the same keyframes, chooses
    the same model frames, makes the same decisions, and no pose is
    further than 1e-6 mm from the CPU path's.
  - *Whole capture:* `target-03` on the GPU path against module 10's
    filed poses: the same keyframes and decisions on all 1150 frames,
    no pose more than 0.001 mm apart. Met, module 10's results stand
    for module 11: the tracker is module 10's to the byte and the CPU
    path is unchanged.
  - *Speed:* reported with the load. Forecast for `target-03` whole at
    a load like today's: about 1300 s (1565 on module 10), 0.19 s a
    fit.
  The same run times, with plain clocks round them and no profiler,
  the parts of a frame outside the fit (reading and preparing, dense
  frames, references, the closures' bookkeeping, the pose graph), which
  is the measurement the last entry asked for.
- 2026-11-12, **module 11 drafted beside the working tree, and its
  Pairs and Slice lines run on the draft.** The working tree is being
  read by the targets' run (each target is a new process importing
  it), so module 11 is not put in until that run ends. The draft is
  `dense_fit.py` 8483c4f2f482 (module 8's `fit_pair` with one branch:
  the search goes to the engine when there is one) and
  `test_dense_gpu.py` with the seam's test asking that the engine sees
  searches only; both filed in `dense-fit/module-11/`, and run from a
  copy of the tree that differs from the working tree in those two
  files alone. If the files put into the working tree have these
  hashes the lines below stand; if not they are run again.
  *Smoke, by direct call:* the seam's tests and the three real-GPU
  tests pass. *Pairs:* the same restart and directions held back on 89
  of 89; 87 to the bit, the two that keep a restart 4.3e-14 and
  4.8e-14 mm from the CPU's (line 1e-9; forecast right). 0.199 s a fit
  on the slice's pairs against 0.346 on the CPU. *Slice:* the CPU path
  gives module 10's poses to the bit (`0b55b18078b0`); the GPU path
  holds the same keyframes and chooses the same model frames at all 49
  choices, the same decisions, no pose further than 1.1e-13 mm. Both
  met. Still to run when the tree is free: the targeted tests on the
  fleet and the Whole capture line.
  *Where the slice's 76 s go on the GPU path* (plain clocks, load 13):
  fits 46 s (0.250 s each); dense frames built 16 s (134 builds, 0.12
  s each, 84 of them the closures building frames the tracker had
  already built); the pose graph 4 s; references' trees and merging 4
  s; thinned preparation 3 s; the rest 3 s. On the CPU path the same
  parts are 77, 16, 4, 4, 3. So building a frame's dense image is the
  largest part after the fit; what the pose graph costs on a whole
  capture the slice does not say.
- 2026-11-12, **module 10's Results line: P3 four of five targets, as
  module 6, with `target-03` further out (0.613 against 0.45, where
  module 6 read 0.505); the widths in tolerance on all five. P3 on
  module 10: failed. The forecast was right on the verdicts and wrong
  on how far a figure would move.** Fitted here on the GPU path, one
  at a time inside a 4 GB limit, 16:07 to 17:39, no run stopped by the
  limit; the module's twelve hashes unchanged after it. Every target:
  1150 of 1150 placed, coherent, 3443 fits, 60 closures tried and 60
  signed, nothing refused.

  | | from the start: median / 95% / worst | module 6 | overall 95% | less module 6, frame by frame: median / 95% | whole run, a fit |
  | --- | --- | --- | --- | --- | --- |
  | `target-01` | 0.19 / 0.337 / 0.42 | 0.19 / 0.335 / 0.45 | 0.29 | +0.001 / +0.035 | 1559 s, 0.279 |
  | `target-02` | 0.25 / 0.366 / 0.41 | 0.25 / 0.387 / 0.42 | 0.22 | -0.009 / +0.020 | 1345 s, 0.262 |
  | `target-03` | 0.34 / 0.613 / 0.81 | 0.23 / 0.505 / 0.65 | 0.21 | +0.079 / +0.161 | 1565 s, 0.259 |
  | `target-04` | 0.20 / 0.403 / 0.49 | 0.22 / 0.394 / 0.48 | 0.14 | +0.000 / +0.017 | 1298 s, 0.239 |
  | `target-05` | 0.19 / 0.272 / 0.35 | 0.23 / 0.328 / 0.37 | 0.15 | -0.024 / +0.029 | 1324 s, 0.259 |

  (a) met on all five. (b) met on four, failed on `target-03` by 0.163.
  (c) met on all five against the switch off as it was recorded (0.45,
  0.76, 0.58, 0.57, 0.85); the switch off was not run again, though
  module 10 changes its evictions too. (d) nothing refused. Load 9 to
  11 while fitting.
  *Against the forecast.* Four targets moved by 0.06 mm or less at the
  95th percentile, as said. `target-03` moved by 0.108 there and by
  0.10 at the median: "a few hundredths at most" was wrong for it.
  *The cause looked for on `target-03`, as the rule asks*
  (`dense-fit/module-10/cause/`, read from the run's files, nothing
  fitted): no step and no slide. No block of 50 steps sums to more
  than 0.28 mm against the accepted motion in any direction (module 6:
  0.25); the largest single steps are 0.43 (440), 0.33 (766) and 0.25
  (940). It is the same once-per-turn bow, larger: by blocks of 50
  frames the reading from the start is 0.01, 0.11, 0.22, 0.31, 0.42,
  0.65, 0.49, 0.44, 0.15, 0.06, 0.06 over the first turn where module 6
  read 0.02, 0.08, 0.14, 0.24, 0.29, 0.48, 0.39, 0.33, 0.20, 0.07, 0.06
  and the accepted poses 0.03, 0.13, 0.17, 0.21, 0.26, 0.42, 0.34,
  0.30, 0.12, 0.04, 0.05; it comes back to 0.06 at each whole turn, as
  they do. Less the accepted poses, frame by frame on the 736 frames
  both read: median +0.111, 95th percentile +0.246, largest +0.388
  (frame 767); module 6's were +0.029, +0.120, +0.240. The extra over
  module 6 gathers between frames 100 and 300 at about a thousandth of
  a millimetre a frame and is gone at the closure.
  *What it says.* Between the closures of one turn and the next the
  chain bows by an amount that depends on which keyframes it holds:
  one different eviction rule, nothing else, moves the half turn of
  `target-03` by 0.1 to 0.17 mm and the other four by a few hundredths.
  Module 6's 0.505 was this capture with the sixteenth digit choosing;
  0.613 is the same capture with the rule choosing. Neither is nearer
  the truth for a reason; the chain's own share at a half turn is 0.1
  to 0.25 mm on these captures, and the yardstick's 0.41 on `target-03`
  is under both. No change to the fit or the tracker is proposed from
  this, and the line is not moved.
  *The widths* (`tools/stage2_score.py target`, the same 1150 frames,
  600 000 points, 17:49 to 18:13, peak 2.0 GB each): the gate passes
  and both widths are in tolerance on all five.

  | | X error (tolerance 0.475): module 10 / module 6 / Stage 2 | Y error (tolerance 0.445): module 10 / module 6 / Stage 2 |
  | --- | --- | --- |
  | `target-01` | -0.187 / -0.188 / -0.097 | +0.159 / +0.149 / -0.045 |
  | `target-02` | +0.097 / +0.111 / -0.045 | +0.270 / +0.303 / -0.012 |
  | `target-03` | -0.009 / +0.009 / -0.084 | -0.139 / +0.013 / -0.010 |
  | `target-04` | -0.074 / -0.123 / -0.003 | +0.166 / +0.153 / +0.026 |
  | `target-05` | -0.092 / -0.136 / +0.073 | -0.021 / +0.011 / +0.071 |

  The largest is `target-02`'s Y at 0.270 of 0.445. `target-03`'s Y
  moved by 0.152 with its bow; every other width by 0.05 or less.
  So module 10 stands where module 6 stood: P1 and P2 met, P3 four of
  five, the widths in tolerance, and the question for the owner about
  reading (b) beside the accepted poses is as it was, with `target-03`
  now 0.25 over them at the 95th percentile and not 0.12. Still owed
  for module 10: the full suite once on the fleet, run when module 11
  is in so that it is not run twice.
  Evidence: `dense-fit/module-10/results/`, `widths/`, `cause/`.
- 2026-11-12, **module 11 in the working tree; its Tests and Whole
  capture lines: met. Module 10's results stand for module 11. The
  speed forecast was wrong, and the run was made under another
  project's load.** The two files put in have the draft's hashes
  (`dense_fit.py` 8483c4f2f482, `test_dense_gpu.py` cd595edce6d8), so
  the Pairs and Slice lines stand as run on the draft; ruff and mypy
  clean; hashes in `dense-fit/module-11/SHA256SUMS`. *Tests:* 206
  passed, 3 skipped on the fleet (the three that need a real GPU, which
  pass here by direct call on these files), ruff and mypy clean there
  (`dense-fit/module-11/tests/`). *Whole capture:* `target-03` on the
  GPU path, inside a 4 GB limit, against module 10's filed runs: the
  same keyframes held and the same model frames chosen at all 1149
  choices, the same decisions and closures, no pose further than
  3.0e-12 mm from module 10's GPU path and 5.8e-12 from its CPU path
  (line 0.001). Poses `424c6f01cbf9`.
  *Speed:* 1465 s whole, 0.228 s a fit; forecast 1300 s and 0.19, so
  wrong as measured. The load was 33 when it began (another project's
  jobs on this PC's 20 cores) and 9 when it ended, so this is not a
  clean figure either way; module 10 took 1565 s at 0.259 at load 9 to
  12.
  *Where the 1465 s go* (plain clocks, the same run): fits 800 s (3503);
  **the pose graph 310 s, in one call**; the references' trees and
  merging 103 s; the thinned preparation 103 s; dense frames built 99 s
  (1270 builds, 0.078 s each); the closures' own bookkeeping under 10 s;
  the coherence check 7 s; the rest about 40 s. The slice could not
  show the pose graph's cost (4 s of 76 there); on a whole capture it
  is a fifth of the run and the largest part after the fits. It is the
  same graph and the same optimiser the shipped fit uses, and it ends
  "not converged" here as it did on modules 6 and 10 (`converged:
  false` in every summary since the dense closures were added; the
  poses it gives are the ones P1 to P3 and the widths read).
  Both are for a later module with its own lines; nothing is changed
  here. Evidence: `dense-fit/module-11/capture/`.
  Now: the full suite once on the fleet, for modules 10 and 11
  together.
- 2026-11-12, outside the stages, at the owner's request ("scan the
  bed on the turntable, then flip it and scan it again and make sure
  they match up"): **the truck bed upside down (`bed-02-flipped`,
  2300 frames, the frozen recipe, 18:47) to be joined to `bed-01`
  (upright, 2026-11-10) as one model. Method and lines written before
  the flipped capture is registered or any join is computed.** Not a
  stage exit and nothing is tuned on it. The capture itself: 2300 kept
  of 2313 delivered, none dropped or short; the subject at 150 to 196
  mm (median by frame; `bed-01` 136 to 184), inside the band, the same
  period (about 920 frames a turn); the owner says the scanner may
  have moved since `bed-01`, which the method does not depend on.
  **Method.** Each scan is registered alone by the turntable model, as
  `bed-01` was. The join is one rigid motion of the whole of `bed-02`,
  found by what joins hand-held pieces (`scanner3d.pieces.assemble`:
  windows of eight frames searched from nothing against the other
  scan, the placement refined over every frame that lands on it, and
  confirmed by placing two disjoint halves independently), with every
  gate as it is, handed the two scans as two pieces whose own
  registration is the turntable model's poses. No joint refinement
  across the scans: each stays as rigid as the turntable model made
  it. Frames are thinned for the search, chosen here for cost and
  before any data: every sixth of `bed-01`'s first 1950 (325 frames,
  the anchor) and every twelfth of `bed-02` (192 frames, so a window
  of eight spans about 38 degrees of turn). A tool beside the product
  (`tools/join_scans.py`), not a command yet.
  **Lines.**
  - *J1:* `bed-02` alone is accepted by the turntable model and not
    refused by the coherence check.
  - *J2:* the join is made, by the piece join's own gates unchanged:
    joined offline, both halves accepted. A refusal is reported with
    its reason and no gate is relaxed for it.
  - *J3, the same answer from other data:* the join made from the
    first turn of each scan and the join made from the second turn of
    each (no frame in common on either side) put `bed-02`'s surface in
    the same place: over `bed-02`'s points, moved by no more than 0.3
    mm RMS and 0.6 mm at the worst point; and each within the same of
    the join made from all the thinned frames.
  - *J4, the shared surfaces lie together:* of `bed-02`'s points that
    have a `bed-01` point within 1.5 mm (the coherence check's
    distance), the distance to `bed-01`'s surface there (to the plane
    through the nearest points) is at most 0.15 mm at the median and
    0.5 mm at the 95th percentile. Beside it, without a line: the same
    measure of `bed-01`'s first turn against its second (the floor),
    and the share of `bed-02` that is shared.
  - *Reported without a line:* the floor's thickness (the inside
    floor is `bed-01`'s alone and the underside `bed-02`'s alone, so
    only the join gives it) at stations along and across the bed, its
    spread being a check on tilt and height that no shared surface
    makes; and the rear height against the owner's 42 mm, if the two
    surfaces it spans can now be told.
  **Forecast.** J1 met. J2 joined. J3 about 0.2 mm RMS, weakest along
  the height of the walls, which are the shared surface and run
  nearly straight up (the arches, flares and rail lips are what hold
  it). J4 about 0.1 mm at the median. If J2 refuses, the next thing
  tried is a search of the whole scan at once, which is another
  mechanism and gets its own lines.
- 2026-11-12, the bed's join, **a deviation to J4's measure and a
  smoke, both recorded before `bed-02` has poses or any join of the
  two scans exists.** *Deviation:* J4 counts a point of `bed-02` as
  on a shared surface when a `bed-01` point lies within 1.5 mm AND
  faces the same way (normals within 60 degrees, each turned toward
  the camera that saw it). As first written it asked only for the
  1.5 mm; but a floor or wall of about that thickness puts its two
  sides that near each other, and they are not one surface. The
  numbers of the line are unchanged. Normals are taken from each
  point's twelve nearest in the placed clouds (2200 points a frame,
  every sixth frame of `bed-01`, every twelfth of `bed-02`), and the
  distance is along `bed-01`'s normal at its nearest point.
  *Smoke of the tool's own arithmetic* (it prints numbers, so it is
  said): `bed-01`'s first turn, every twelfth frame, as the anchor;
  the other scan is the same turn's frames 6, 30, 54 ... (none in
  common) with every pose moved by one known motion (160 degrees
  about a tilted axis and 314 mm). Joined offline in 23 s, 39 of 39
  frames on the assembly at 0.97 overlap, halves 0.05 and 0.01 mm RMS
  from the whole; the motion returned is the known one's inverse to
  0.04 degrees and 0.06 to 0.09 mm at four points of the scene. This
  is a whole overlap and says only that the tool hands the scans over
  and reads the motion back the right way round.
- 2026-11-12, the bed's join, **results: J1 met, J2 refused twice and
  made once, J4 failed, and the cause is in `bed-02`'s own
  registration, not in the join.** Evidence under
  `/home/ben/scans/diagnostics/20261112-truck-bed-flip/` (`join/` holds
  every record, tool and picture named here).
  *J1, met:* `bed-02-flipped` (2300 frames kept of 2313, subject at
  150 to 196 mm) is accepted by the turntable model: 928.33 frames a
  turn, settled in 2 rounds, axis scatter 0.45 degrees, neighbours
  0.06 mm, coherent at 99 %. Its mesh alone was REFUSED by a readiness
  gate (`surface_unsupported_by_evidence`: 0.852 of the fused surface
  within 2.34 of a registered point, 0.900 required; 50 minutes).
  *J2:* all thinned frames, LEFT OUT (the two halves agree with each
  other and land 119.76 mm RMS / 179.68 degrees from the whole); first
  turn of each, LEFT OUT (one half 119.53 mm / 179.57 degrees from the
  whole, the other 0.23 mm); second turn of each, JOINED (78 frames on
  the assembly at 0.54 overlap, halves 0.05 and 0.06 mm RMS from the
  whole, refinement 0.636 RMS). No gate was relaxed. There are two
  placements, 179.6 degrees apart about `bed-01`'s turntable axis: the
  bed end for end (its ends are not in the frame, the owner said so
  before the join). Every half but one, and one whole of three, chose
  the placement called Y here (refinement 0.64 RMS, overlap 0.54);
  two wholes and one half chose X (1.71 to 1.87 RMS, overlap 0.46).
  Cross-sections (`sections-Y.png`, `sections-X.png`) show the flipped
  scan following the upright scan's profile under Y and not under X.
  The cross-check refused X each time it appeared, which is what it is
  for; the search preferring one window's overlap to the whole piece's
  fit is why X appeared at all.
  *J3, not read:* it needs a join from each turn; one exists.
  *J4, failed:* under the join as made (Y), share 0.205, 0.587 mm at
  the median and 1.171 at the 95th percentile, against 0.15 and 0.5;
  the floor (`bed-01`'s first turn on its second) is 0.043 and 0.158
  at a share of 0.967.
  *A second deviation, made after those numbers and said as such:*
  normals taken from the merged cloud mix the two sides of a thin
  wall, so the measure was taken again with each point's normal from
  its own depth image (`scanner3d.dense_fit.dense_frame`, 3000 points
  a frame; `facing_measure.py`). Floor 0.040 and 0.144 at a share of
  1.000; the join as made 0.617 and 1.194 at 0.205. It fails either
  way.
  *Forecast, wrong twice:* J2 was forecast joined and was refused in
  two of three; J4 was forecast about 0.1 mm and reads 0.6.
  *Cause, by probes (they print numbers, so each is said):*
  (1) The join as made has pulled the floor's two sides together: of
  `bed-02`'s points with an opposite-facing `bed-01` surface straight
  behind them (103,451), that surface is 0.15 mm away at the median.
  The sheet is about 1.1 mm (below).
  (2) Where the scans face the same way (the outer skins of the two
  side walls, 20 % of `bed-02`), `bed-02` lies INSIDE `bed-01` on both
  walls at once, 0.55 to 0.81 mm (`signed.py`). A least-squares split
  of that offset into a slip and one offset along the normal
  (`decompose.py`) gives the uniform offset -0.62 to -0.65 mm: the
  flipped scan is about 1.3 mm narrower than the upright one. No
  rigid motion mends that: `bed-02` fitted again to `bed-01` on
  same-facing partners alone still stands 0.32 mm off at the median,
  after turning 3.7 degrees, and puts 35 % of its underside above the
  floor's top (`facing_centre.py`, "rigid alone").
  (3) With `bed-02`'s centre of rotation free as well (two components
  across its axis; each of its frames moves by (I - R_k) d;
  `bed-01` untouched): 0.048 mm at the median and 0.197 at the 95th
  percentile, at the floor and inside J4's numbers; the centre moved
  0.79 mm away from the camera and 0.16 across; and the sheet between
  the opposite faces, which the fit never saw, reads 1.10 mm at the
  median, 0.85 to 1.70 from the 5th to the 95th percentile, 0.03 % of
  176,310 readings on the wrong side (`sections-centre.png`: white
  the upright scan, orange the join as made, green with the centre
  moved).
  (4) `bed-01`'s own refinement moved its centre 0.72 mm away from the
  camera and 0.12 across, ending still (4e-5 mm a step). `bed-02`'s
  moved 0.05 mm in all, held 261 frames as insensitive, and was still
  creeping 0.013 mm a step at its cap. So the model's first centre
  has the same error in both scans, and the refinement mended it on
  the upright bed and not on the flipped one.
  So: `bed-02` as registered is a scan with its centre 0.8 mm out,
  about 1.3 to 1.6 mm too narrow, and J4 measured that. J4 stays
  failed and its line is not moved; (3) is a probe that used
  `bed-01` as the truth, not a join.
  *Not established:* why the refinement left `bed-02`'s centre where
  it was. Suspected, unverified: its pairs take the nearest point
  whichever way it faces, and the flipped bed shows the camera both
  faces of its outer skin (the outside, and the inside from below,
  1.1 mm apart and inside every gate of the joint solve), which
  the upright bed does not. The same blindness is (1) in the join.
  Next is a probe of exactly that on `bed-02` alone, with nothing of
  `bed-01` in it; a change to either mechanism gets its own lines
  first.
- 2026-11-12, module 11, **the full suite on the fleet: 6 failed,
  5676 passed, 48 skipped; all six are test doubles.** The tracker's
  `offer` and `seed` take a `dense` keyword since the dense fit went
  behind the tracker's switch, and three stand-in trackers in
  `tests/test_joint_refinement.py` and
  `tests/test_pipeline_dropped_frames.py` did not (TypeError). The
  stand-ins take it now; no product code changed. The two files on
  the fleet after: 38 passed. (A first rerun, 1 failed of 38: one
  stand-in's `seed` had been missed.) The whole suite was not run a
  third time: the change is to those two files only.
- 2026-11-12, the bed's join, **the suspicion holds on `bed-02`
  alone, and the join is run again under the same lines.** A probe,
  not the product (`centre/centre_probe.py` beside the capture; it
  prints numbers, so it is said): `bed-02`'s turntable registration
  with one thing changed, the joint solve keeping a pair of points
  only where the two frames' surfaces face the same way (each normal
  turned toward the camera, the turned frame's within 60 degrees of
  its partner's). Nothing of `bed-01` is in it. The centre moved
  0.66 mm (0.64 away from the camera) and came to rest (0.0012 mm
  in the last step, where the product's own solve was still creeping
  0.013), weighted residual 0.099 mm against 0.111; 263 frames held
  as before. The fit to `bed-01` had asked for 0.79 mm the same way,
  and `bed-01`'s own refinement moved 0.72. So the product's solve
  was held near the model's centre by pairs of the skin's two faces.
  *The run that follows, written before it:* the three joins and J4
  again, the join's code untouched, `bed-02`'s poses from the probe
  (`centre/bed-02-facing-poses.json`), `bed-01` as before, same
  frames and thinning, records under `join2/`. J2, J3 and J4 are read
  as written (J4 with each point's normal from its own depth image,
  the deviation already recorded). The earlier joins are of the
  registration the probe replaces and stay on file as that.
  *Forecast:* the centre is 0.15 mm short of what the two scans
  asked for, so the walls will stand about 0.15 mm apart: J4 near
  its line at the median, either side of it. The join still cannot
  tell the floor's two sides apart, so it will still pull them
  together where it can, and the end-for-end placement can still
  appear: one refusal of three would not surprise.
- 2026-11-12, the bed's join run again on the probe's poses,
  **J2 refused three of three; the two scans do lie together, and
  the join as built does not find it.** Records under `join2/`.
  *J2, refused:* all frames and the first turns, the whole lands end
  for end (whole-piece refinement 1.84 and 1.68 RMS at 0.45 and 0.46
  overlap) while both halves land the other way round and agree with
  each other (179.5 to 179.7 degrees and 120 mm RMS from the whole);
  second turns, the whole lands the right way (0.69 RMS, 0.53
  overlap), one half agrees at 0.14 mm RMS, the other is not placed
  (its refinement's best fit is not the placement its search ranked
  first). No gate relaxed. *J3, not read:* no join.
  *J4, read on the right-way-round whole placement the cross-check
  refused, so it is a probe and no line's result:* 0.240 mm at the
  median and 0.878 at the 95th percentile at a share of 0.215; the
  floor's two sides 0.18 mm apart at the median, pulled together as
  before. That placement fitted again on same-facing partners alone
  (`facing_measure.py`, a rigid motion and nothing else, 1.66 mm RMS
  and 0.52 degrees from the join's): **0.057 mm at the median and
  0.237 at the 95th percentile** (the floor is 0.040 and 0.144; J4's
  numbers are 0.15 and 0.5), and the sheet between the faces 1.06 mm
  at the median, 0.78 to 1.59 from the 5th to the 95th percentile
  over 180,784 readings (`sections-mated.png`: white the upright
  scan, orange the join's placement, green the same-facing fit).
  *Forecast:* J4 "near its line" was wrong on the join's placement
  (0.24) and the walls' 0.15 mm did not appear after the same-facing
  fit (0.057); "one refusal of three" was wrong, it was three.
  *What is established:* the upright and the flipped scan are one
  shape to 0.06 mm where both saw a surface, once (a) the flipped
  scan's centre is solved from same-facing pairs and (b) the
  placement is fitted on same-facing pairs. *What the join lacks,*
  each its own mechanism with lines before it is built: (1) the
  joint solve of `scanner3d.turntable` pairs faces whichever way they
  look; (2) so do the join's refinement and its overlap count
  (`scanner3d.pieces._refine`, `_Assembly.overlap`); (3) the search
  takes the one window with the most overlap, where the whole
  piece's fit tells the two placements apart by a wide margin (0.69
  against 1.68 to 1.84 RMS) and the halves already vote for the
  right one.
- 2026-11-12, **same-facing pairs in the turntable refinement: the
  mechanism and its lines, before it is built.** The first of the
  three things the bed's join lacks, and the only one of them in the
  turntable model. *Mechanism:* a frame's normals
  (`scanner3d.turntable._surface`) are turned toward the camera (the
  origin of the frame's own cloud). In both places the refinement
  pairs points of two frames (`_turn_between`, the angle about the
  fixed axis; `_joint_equations`, the joint solve) a pair is kept
  only where the turned frame's normal lies within 60 degrees of its
  partner's (`SAME_FACING` = 0.5, the cosine; the 60 degrees the
  dense fit's edges and the probe both use, not tuned here). Nothing
  else changes: gates, lags, weights, stops, the sensitivity floor.
  The probe changed the joint solve only; the angle graph is added
  because it pairs the same way, and that difference from the probe
  is why F2 has a band and not the probe's number.
  *Lines.*
  - *F1, tests:* `tests/test_turntable*.py` pass on the fleet as
    they are, plus new ones: normals face the camera; a pair of
    opposite-facing sheets a millimetre apart gives no pair; a
    turntable sweep of a thin open shell seen from outside and
    through its opening has its centre found with the test and is
    left out by more than twice as much with it switched off. The
    existing scenes are solid bodies with every point in every
    frame, seen or not; a line of them moving is reported, not
    edited to pass.
  - *F2, `bed-02`:* the centre moves 0.55 to 0.75 mm away from the
    camera from the model's, and the last step of the joint solve is
    under 0.005 mm.
  - *F3, no harm where no sheet shows both faces:* `bed-01` (first
    1950 frames) and Stage 2's `target-01` to `target-05`, each
    registered twice by the same code in one process, the test on
    and off (`SAME_FACING` at -2 keeps every pair; that the off run
    is the product as it was is checked on `bed-02`, whose filed
    centre it must return to 1e-6 mm). Each frame's cloud centroid,
    placed by the two registrations, moves by no more than 0.05 mm
    at the worst frame. Stage 2's width and CAD results then stand;
    a capture over 0.05 mm is scored again before anything is said
    of it.
  - *F4, the bed's join again:* J2 to J4 as written, on the
    product's poses of `bed-02`; reported whatever they read, since
    the join's own two lacks are still there.
  *Forecast.* F1 met, with one or two existing tests' pair counts
  moving. F2 0.62 to 0.68. F3: `bed-01` moves most (it shows the
  rim bead and rails from both sides), 0.02 to 0.04 mm; the targets
  (solid blocks) under 0.01. F4 as `join2/`: refused.
- 2026-11-12, same-facing pairs in the turntable refinement, **built;
  a smoke of the new tests on this PC (it prints numbers, so it is
  said).** `scanner3d.turntable`: `SAME_FACING`, `_same_facing`, the
  normals of `_surface` turned toward the camera, the test in
  `_turn_between` and `_joint_equations`; ruff and mypy clean over
  the tree. The synthetic sheet scene (two walls 1 mm through and a
  block, each frame holding what faces the camera, 950 to 1900
  points a frame, 100 frames): from 0.5 mm toward the camera, from
  the axis and from 0.5 mm the other way the joint solve with the
  test ends on the axis (0.000 mm, converged, residual 0.040); with
  every pair kept it ends 0.055 mm off from all three starts, out of
  steps and still moving 0.09 mm a step, residual 0.070. That is
  the stall and the bias in small, a tenth of the flipped bed's:
  the scene has no surface as oblique as the bed's skin, and it was
  not reworked to look worse. The test written on a guess (off by
  more than 0.2 mm) was wrong and now asserts what F1 says (found
  with the test; out by more than twice as much, not at rest, and
  half again the residual without it).
- 2026-11-12, same-facing pairs, **F1 on the fleet: 83 passed, 3
  failed, and the three are existing tests; F1 is not met as it was
  written.** The forecast said one or two and named pair counts; it
  was three and none was a count. All three are on the solid test
  scenes, whose frames hold every point of the body, the faces the
  camera could not see among them. A face that turns through edge-on
  between two frames is turned toward the camera on opposite sides
  in the two, so its points are no pair (554 of 906 flat partners
  kept at a 60 degree lag); in a capture those points are in one
  frame only. What moved (`smoke_std.py`, on this PC):
  the standard scene's solve ends where it did (centre 0.0012 mm
  off against 0.0006, worst angle 0.0164 against 0.0173 degrees,
  residual 0.0664 against 0.0663) but starts at 0.112 where it
  started at 0.147, so "the residual halved" fails in two tests
  (0.066 against 0.056); and the eleven-frame scene's worst angle
  is 0.025 degrees against a 0.02 assertion (from 0.04 out).
  *Deviation, said before the rerun:* F1 said a moved line would be
  reported and not edited to pass. It is reported here; and the
  three assertions are changed, because a red suite is no place to
  leave them: the two residual lines to "under 0.65 of the start",
  the angle to 0.03, each with its reason beside it in the test.
  Nothing in the product was changed to make them pass. The loss of
  about four tenths of the pairs is real on scenes built that way
  and is none on a capture; F3 is the line that says whether real
  captures lose anything.
- 2026-11-12, **the join chooses between distinct placements on the
  whole piece: the mechanism and its lines, before it is built.**
  The third of the three lacks, taken second because it is the
  smaller change. *Mechanism* (`scanner3d.pieces`): the search still
  places every window from nothing, with every gate as it is, but
  hands back every placement a window was accepted at. Those are
  grouped into distinct placements (two are one placement when
  `placement_agreement` says the piece's frames agree under them),
  the best window of each group standing for it by the search's own
  key (overlap, then residual), and at most the three best groups
  are kept. Where there is one group, nothing changes and nothing
  more is computed. Where there are several, each is refined over
  the frames it is being chosen for (the whole piece: its frames
  that land under that placement; a half: the half's frames) with
  `_refine` as it is, and the one whose refinement clears its gates
  with the most overlap, then the least residual, is taken; if none
  clears, the search's first stands as now. Every candidate and its
  figures go in the record. No gate moves, the cross-check by halves
  is as it is, and a half is chosen the same way as the whole.
  *Why it is not a tuning to the bed:* a window is eight frames; the
  rule gives the choice between placements the search itself
  accepted to the evidence of all the frames, which is what the
  refinement was built to weigh (2026-09-30).
  *Lines.*
  - *C1, tests:* `tests/test_pieces.py`, `test_capture_pieces.py`
    and `test_cli_reconstruct_pieces.py` pass on the fleet as they
    are, plus: of two distinct placements the one the whole piece
    fits better is taken though a window overlapped more at the
    other; with one distinct placement no further refinement is
    asked for.
  - *C2, the bed:* the three joins again (`bed-02`'s poses from the
    product, F2's run). In every join the whole and every half that
    is placed land the same way round as `join2/whole-turn-2.json`
    (within 5 degrees). Whether each join is then made is reported;
    the join still cannot tell a sheet's faces apart.
  - *C3, no harm:* the two saved captures scanned in pieces
    (`20260928-150210`, `20260930-160546`), assembled before and
    after: the same pieces joined and left out; a piece whose
    windows gave one distinct placement has the same placement to
    the last digit; a piece with several is listed with each.
  *Forecast.* C1 met. C2 met, and the joins of all frames and of the
  first turns are then made (their halves already agreed with each
  other); the second turns' is still refused on its unplaced half.
  C3: every piece has one distinct placement.
- 2026-11-12, **the joined piece is put where its same-facing
  surfaces say: the mechanism and its lines, before it is built.**
  The second of the three lacks. *Mechanism* (`scanner3d.pieces`):
  nothing in the search, the refinement's gates or the cross-check
  by halves changes, so which pieces join and which are left out is
  decided as it is now. Once a piece is confirmed, its placement is
  fitted once more from where it was confirmed: every point of the
  piece's frames on the assembly and every point of the assembly,
  each with a normal (twelve nearest in its own scan) turned toward
  the camera that saw it; a point of the piece is paired with the
  nearest of its eight nearest assembly points, inside the gate,
  whose normal lies within 60 degrees of its own (cosine over 0.5,
  the turntable's `SAME_FACING`); point-to-plane, Huber weights as
  the turntable's solve, gates 2.0, 1.5 then 1.0 mm, to a step under
  0.001 mm on the piece's surface or thirty rounds; directions the
  pairs do not determine (under 1e-8 of the largest eigenvalue) take
  no step. The fitted placement is used only where it ended on its
  own (not at the cap), on at least 2,000 pairs, and leaves the
  piece's own surface within `HALF_SURFACE_RMS_MM` of where it was
  confirmed, the tolerance the halves were held to; otherwise the
  confirmed placement stands as now, and the record says which and
  why. The whole of it is recorded beside the placement. Left
  alone, on purpose: the overlap measure still counts a sheet's
  other face as overlap. That is generous toward joining and moves
  no placement; it stays an open item.
  *Why:* the refinement's pairs take the nearest point whichever way
  it faces, so a floor seen from above in one scan and from below in
  the other is pulled face onto face: 1.66 mm RMS and 0.52 degrees
  on the bed (`join2/`), where the same-facing fit from that very
  placement left 0.057 / 0.237 mm.
  *Lines.*
  - *P1, tests:* the join's three test files pass on the fleet as
    they are, plus: a sheet 1 mm thick seen from above by one piece
    and from below by the other, with a wall both saw from the same
    side, started with the faces glued, ends within 0.1 mm of the
    truth, and the same start without the facing test stays over
    0.5 mm away; under 2,000 pairs the confirmed placement stands
    and the record says so; a fit that would move the surface more
    than the tolerance is not used.
  - *P2, the bed:* every one of the three joins that is made is
    measured as J4 was (`facing_measure.py`): the shared
    same-facing surfaces of the two scans within 0.15 mm median and
    0.5 mm at the 95th percentile, J4's own line.
  - *P3, no harm:* the two saved captures scanned in pieces: the
    same pieces joined and left out as before (it cannot be
    otherwise, and is checked); each joined piece's surface moves
    under 0.65 mm RMS (the noise floor) between the confirmed
    placement and the one used. A piece over that is examined
    before anything is said of it.
  *Forecast.* P1 met. P2 0.06 / 0.24 mm on each join made. P3 0.1 to
  0.3 mm a piece.
- 2026-11-12, **same-facing pairs in the turntable refinement: F1
  and F2.** *F1* (fleet job `6ec8d024…`, the three assertions
  changed as recorded above): `tests/test_turntable*.py` 86 passed.
  Met on the second run, not as it was written. *F2*
  (`facing/bed-02.json`, `.log`; the capture registered twice in one
  process, 19 min 09 s for the two, peak 2.7 GB, another session
  loading this PC): with the test, `bed-02`'s centre moves 0.661 mm
  from the model's, 0.641 of it away from the camera and 0.164
  across, and the last joint step moves it 0.0013 mm: **met** (0.55
  to 0.75; under 0.005). The forecast (0.62 to 0.68) held. With the
  test off the same process returns the filed centre
  `[60.92054803699397, -68.59388131176767, 164.56666878015506]` to
  the last digit, moved 0.048 mm from the model's and still moving
  0.0126 mm at the last step: the run compares what it says it
  compares. Between the two registrations a frame's cloud centroid
  lies 0.97 mm apart at the median and 1.40 at the worst
  (frame 1395): twice the centre's move at the far side of the
  turn, as a centre error must read. Both runs end at the cap
  (`joint_outcome` "cap"), as every capture of this length has; the
  facing run's last step is ten times the smaller. F3 and F4 are
  next, on these poses (`facing/bed-02-facing-poses.json`).
- 2026-11-12, **the join's choice between distinct placements: built,
  C1.** `scanner3d.pieces`: `_search` keeps every accepted window,
  `_distinct` groups them, `_choose` weighs the best three
  (`MAX_CANDIDATES`); a search with one distinct placement returns
  what it returned before and asks for nothing more, and a
  refinement the choice ran is handed on to the confirmation and not
  run twice. The record carries every candidate (`candidates` under
  the placement; a half says it in its words). The scan-join glue is
  now `tools/join_scans.py` with `tests/test_join_scans.py` (five
  tests; the join stood in for). Smoke, here, by a scratch runner
  calling the test functions (`flip/smoke_pieces.py`,
  `smoke_join_tool.py`): the six new join tests and the five tool
  tests pass. *C1* (fleet job `718253a6…`, submitted before the tool
  and its tests were added): the join's three test files, 56 passed,
  the six new ones among them: **met**. ruff and mypy clean (254
  files).
- 2026-11-12, **the bed's join on the product's poses: F4, and C2.**
  `bed-02` on the poses the product now gives it (F2's run),
  `bed-01` as it was, strides 6 and 12 as before; records and logs
  in `facing/join-as-it-was/` and `facing/join-choice/`,
  `run_joins.sh` beside them. *F4* (the join as it was, the choice
  held to one candidate, which is the old rule): refused in all
  three, as forecast. The whole lands end for end every time
  (179.6 degrees from `join2/whole-turn-2.json`; 1.84, 1.67 and
  1.70 mm, overlap 0.45 to 0.46) and the halves that are placed
  land the right way round. So the turntable's fix alone changes
  the scan, not the join. *C2* (the choice, three candidates):
  - all frames: the windows were accepted at seven distinct
    placements; of the three weighed the end-for-end one fits at
    1.835 mm and 0.45 overlap over 186 frames and the other two at
    0.811 and 0.55 over 192. The whole is 0.07 degrees and 0.08 mm
    from the reference, both halves agree with it (0.04 and 0.08 mm
    RMS on the surface), and the join is **made** (58 s).
  - first turns: two distinct placements, 1.674 / 0.46 against
    0.702 / 0.54; the whole is 0.03 degrees from the reference; one
    half agrees to 0.04 mm, the other is not placed (in every
    window of it the search's first rank and its refinement's best
    fit were different placements, so neither was used). Refused.
  - second turns: four distinct placements, 1.697 / 0.46 against
    0.692 and 0.693 / 0.53; the whole is 0.02 degrees from the
    reference; neither half is placed (every window of each ranked
    its best placement under the 1.15 margin over a different one:
    1.09x and 1.00x). Refused.
  **C2 is met**: every whole and every half that is placed lands
  the right way round (0.02 to 0.07 degrees from the reference,
  line 5). The forecast of what would then be joined was wrong
  twice: the first turns' join is refused, and the second turns'
  on both halves, not one. *What the refusals are:* with one turn
  at stride 12 a half is 39 frames 9.3 degrees apart, nine windows
  of 65 degrees of turn each, on a part whose two ends look alike;
  the search says it cannot tell, which is its job. With both turns
  a half is 96 frames and some window of each can tell. So the
  product joins the two scans when it is given all of both, and
  J3 (each turn alone against all) has nothing to read. Not chased
  further here: a half's windows refused only for ambiguity could
  be weighed over the half as accepted ones now are, and that
  would be a change to a gate, with its own lines.
  *An observation against the mechanism as built:* "distinct" by
  `placement_agreement` (3 degrees and 1.95 mm at each frame's
  camera) splits one placement into several, since windows place a
  piece to half a degree and a few mm: of the seven distinct
  placements of the all-frames join five are the right way round,
  0.3 to 0.85 degrees from the reference, and two of the three
  weighed refined to the same fit. The right way round was among
  the three here in every join; nothing guarantees it, and the cap
  is there for cost only (a candidate costs a few seconds). Left
  as built, recorded as its limit; the count of placements not
  weighed is in every record.
- 2026-11-12, **C3 and P3, a deviation before either is run.** Both
  lines name "the two saved captures scanned in pieces". Only
  `20260930-160546` is one (the root and two segments). `150210`
  was never scanned in pieces: its Resumes were rebuilt as
  two-piece captures from its `diagnostics/` deliveries on
  2026-10-01 (docs/tracking.md), and those rebuilt captures were
  not kept. So C3 and P3 are read on `160546` alone, its pieces
  registered once and assembled three times in one process (as the
  join was; with the choice; with the choice and the same-facing
  fit: `facing/pieces_no_harm.py`), and on the known-truth scenes
  of `tests/test_pieces.py`, which run on the fleet with the
  mechanisms in place. One capture is an anecdote; the lines are
  read as written on it and said to be on one capture. Hand-held
  pieces of Sitting 3 are the next real evidence.
- 2026-11-12, **the same-facing fit of a joined piece: built, P1, and
  P2 on the bed, which its own measure tool does not let stand.**
  `scanner3d.pieces._facing_fit`, run by `_confirm` once a piece is
  confirmed; the record is `facing_fit` beside the placement, with
  `confirmed_transform`. Smoke here (scratch runner
  `flip/smoke_facing.py`): the tray of 1 mm sheet started with its
  faces glued goes from 1.005 to 0.004 mm of the truth in five
  rounds on 15,950 pairs; the four new tests pass. *P1* (fleet job
  `d1baf286…`): the join's three files and the tool's, 65 passed,
  the existing ones as they were: **met**. *P2*
  (`facing/join-facing/`): the three joins decide as in C2 (all
  frames made, the single turns refused the same ways). On the one
  made, the fit ends on its own after 19 rounds on 79,522 pairs
  (0.21 of the piece's points), 0.150 mm weighted RMS, and moves
  the piece's surface 1.25 mm RMS and 0.91 degrees from where it
  was confirmed. Measured as J4 was (`measure-all.json`): the
  shared same-facing surfaces lie 0.072 mm apart at the median and
  0.350 at the 95th percentile, so **P2's line is met** (0.15 and
  0.5; the forecast 0.06 / 0.24 was not reached). But the same
  tool's own refit from there moves the scan a further 0.94 mm RMS
  and 0.79 degrees, to 0.057 / 0.237 mm, and the sheet between the
  two scans reads 0.93 mm with a spread of 0.10 to 1.65 (5th to
  95th percentile) under the product's placement against 1.07
  (0.78 to 1.59) after the refit. A sheet that thins to a tenth of
  a millimetre along its length is a tilt, not a sheet: the line
  is met and the placement is still not right, and the line was
  too loose to say so. The cause is looked for before anything
  changes. *Probe 1* (`facing/facing_probe.py`, `.log`; the
  join's state rebuilt without the search): the fit as built
  reproduces the product's placement to 0.000 mm; with no stop it
  is in the same place after 30 and after 120 rounds (steps of
  0.00002 mm); with the gates ending at 1.5 mm, or sixteen
  neighbours looked through, it ends 0.13 to 0.16 mm away and
  still 0.92 to 1.07 mm from the tool's refit; started ON the
  tool's refit it walks back to within 0.002 mm of its own end.
  So it is not the stop, the gates or the start: the two fits
  have different best placements, and what differs between them
  is their points and normals (the product's: the thinned
  registration clouds, each normal from a point's twelve nearest
  among every frame of its scan; the tool's: 3,000 points a frame
  with the depth image's own normals). The upright scan holds
  both faces of every wall a millimetre apart, and a
  neighbourhood taken among all its frames spans both. Probe 2
  reads that.
- 2026-11-12, **probe 2: it is the normals; the mechanism changes,
  and its runs so far are void.** `facing/facing_probe2.py`, `.log`:
  the product's fit of the bed with three kinds of normal, each
  from the confirmed placement and from the tool's refit.
  | Normals | Upright scan's normals over 30 deg from per-frame | Pairs | Weighted RMS | Ends, from the tool's refit |
  | --- | --- | --- | --- | --- |
  | as built: twelve nearest among every frame | 14.7% (2.8% over 60) | 79,522 | 0.150 mm | 0.951 mm RMS |
  | twelve nearest in the point's own frame | - | 76,377 | 0.124 | 0.585 |
  | per frame, then the 24 nearest among every frame that face the same way (eight at least) | 6.6% (0.9%) | 73,321 | 0.107 | 0.203 |
  Each kind ends in the same place from either start (to 0.003
  mm). The upright scan holds both faces of every wall, and a
  neighbourhood among all its frames takes points of both: one
  normal in seven is then more than 30 degrees out, on exactly
  the surfaces the two scans share. It is the fault this whole
  block is about, inside its own remedy: a neighbourhood has to
  be of one face as a pair has. *The change:* a point's normal is
  first taken from its twelve nearest in its own frame (one frame
  sees one face) and turned toward that frame's camera, then
  taken again from those of its 24 nearest among every frame of
  the scan whose first normal lies within 60 degrees of its own,
  where there are eight; otherwise the first stands. Nothing else
  of the fit changes. *Void:* P1's and P2's runs above, for the
  fit (the decisions they showed are C2's and stand). *Lines
  again.* P1 as written, on the fleet. P2 as written (0.15 / 0.5),
  **and**, since it was shown too loose to see a tilt: the sheet
  between the two scans, 5th to 95th percentile of its thickness,
  spans no more under the product's placement than after the
  tool's own refit plus 0.2 mm (the constant of the owner's
  tolerance). How far the tool's refit then moves the scan is
  reported without a line: it is another estimate, not the truth.
  P3 as written, on `160546`. *Forecast:* P2 0.06 / 0.25; the
  spread within 0.1 mm of the refit's; the refit moves it about
  0.2 mm; P3 0.1 to 0.3 mm a piece.
- 2026-11-12, **the rebuilt fit: P1 and P2 met; the two scans of
  the bed are mated by the product to 0.06 mm.** *P1:* fleet job
  `756086f0a3877c378431f8f57b933bfa` (heavy; `tests/test_pieces.py`,
  `tests/test_join_scans.py`), 66 passed, with the test the change
  brought (a wall seen from both sides: every normal within 10
  degrees of its face, and more than a quarter over 30 degrees
  with the facing test taken out). *P2:* `facing/join-facing2/`
  (`run_joins.sh`, the join tool as it stands, bed-01's filed
  poses, bed-02's facing poses). The decisions are C2's to the
  word: all frames joined (7 distinct placements, 3 weighed), each
  turn alone refused. The fit of the all-frames join settled on
  73,321 pairs at 0.107 mm weighted RMS and moved the piece's
  surface 1.54 mm RMS and 0.56 degrees from where it was
  confirmed. Measured by the tool that is not the product
  (`measure-all.json`, `.log`): the surfaces both scans saw from
  the same side lie 0.060 mm apart at the median and 0.243 at the
  95th percentile (line 0.15 / 0.5, **met**; forecast 0.06 / 0.25,
  held), against 0.040 / 0.144 between two turns of one scan; the
  sheet between the scans reads 1.03 mm, 0.61 to 1.58 from the
  5th to the 95th percentile, a span of 0.97 against the tool's
  refit's 0.81 (1.07; 0.78 to 1.59) plus 0.2: **met** (the
  forecast, within 0.1 of the refit's, was wrong: 0.15). The
  tool's refit moves the scan 0.200 mm RMS and 0.17 degrees from
  the product's placement, to 0.057 / 0.237: the two estimates
  now differ by what the forecast said (0.2), where the first
  build's differed by 0.94. Pictures: `sections-product.png`,
  `sections-product-zoom.png` (the upright scan white, the turned
  one as the product joined it green). The joins took 56 to 110 s
  and 0.5 to 1.1 GB here.
- 2026-11-12, **no harm on the capture scanned in pieces: C3 met; P3
  met only because the fit was not used, and why is read against
  known truth.** `facing/no-harm/pieces-160546.json`, `.log`
  (`pieces_no_harm.py`: `20260930-160546`, its pieces registered
  once and assembled three ways in one process; 6 min, 1.0 GB).
  *A run thrown away first:* the script had no main guard, so each
  worker process ran it again, and it did not hand the kept
  registrations to the join; its log is kept as
  `pieces-160546.unguarded-run.log` and nothing is read from it.
  *C3:* pieces 2 and 3 are joined offline under all three, at the
  same overlap (0.98, 0.84): **met**. Both had two distinct
  placements, so no piece is the single-placement case that must
  be identical; piece 3 is identical to the last digit anyway (the
  choice took the search's first), and piece 2's choice took the
  other candidate (residual 0.782 against 0.787) and lies 0.06
  degrees and 0.11 mm from where it was: two windows' refinements
  of one placement, the split recorded under C2. *P3:* in neither
  piece was the fit used: it was still moving after 30 rounds
  (last steps 0.006 and 0.025 mm) and the confirmed placement
  stands, so each piece's surface moved 0 between the confirmed
  placement and the one used and the line is **met**, as written.
  The forecast (0.1 to 0.3 mm a piece) was wrong, and the line is
  met by the cap, not by the fit: where it stood at round 30 it
  had carried the pieces 0.74 and 1.21 mm RMS (1.1 and 1.4
  degrees). That is over the line's 0.65, so it is examined.
  *Probe, rounds* (`pieces_probe_rounds.py`,
  `pieces-160546-rounds.json`; the cap at 30, 120 and 480, nothing
  else changed): the fit does end, after 58 and 75 rounds, 0.76
  and 1.42 mm RMS (1.13 and 1.44 degrees) from the confirmed
  placement, the same place at 120 and 480; both are inside the
  2.0 mm it may move a piece, so with a higher cap they would be
  used. No truth exists for this capture: neither placement can be
  called the right one from it.
  *Probe, known truth* (`facing_truth.py`, `facing-truth.json`,
  `.log`; the join's own scenes, `tests/partial_overlap_scene.py`:
  three box-built objects by three azimuths by two elevations, two
  hand-held arcs of 24 frames a quarter turn apart, 0.3 mm noise;
  solid objects, so no sheet shows two faces; 18 scenes, every one
  joined; 6 min, 0.4 GB). At the moment the product would run the
  fit, the confirmed placement and the fit's are each compared
  with the true one over the piece's own surface.
  | Pieces registered by | Confirmed, from the truth | The fit, from the truth | The fit nearer | Rounds |
  | --- | --- | --- | --- | --- |
  | their true poses (the join alone) | 0.030 to 0.133 mm RMS | 0.012 to 0.035 | 18 of 18 | 7 to 15 |
  | the live tracker (as the join's tests) | 0.20 to 1.83 | 0.22 to 1.78 | 12 of 18; the other six within 0.02 mm | 8 to 18 |
  The fit settled in every one, far inside the cap, and moved the
  piece 0.03 to 0.13 mm. Where the pieces themselves are right it
  takes the join from about a twentieth of a millimetre to about a
  fiftieth; where a piece carries its own tracking drift (0.2 to
  1.8 mm here) that drift is the error and the fit neither mends
  nor worsens it. *Read together:* on good pieces the fit ends in
  about ten rounds a few hundredths of a millimetre away; on
  `160546` it creeps for 58 to 75 rounds to a place a millimetre
  and more away. `160546`'s anchor is the piece whose offline
  registration is known to be smeared in its last frames (frames
  85 to 87 fifteen degrees from their live poses, seven frames
  dropped, the joint refinement moving frames up to 12.8 mm), and
  a fit that walks slowly between the layers of a smeared surface
  is what that would look like; it is not shown. *Decision (agent;
  the owner may override):* nothing changes. The cap of 30 stays as
  built: every fit on a surface that is right ended in 18 rounds or
  fewer, and a fit still moving at 30 is left unused, which on the
  one real capture is the cautious side. No line moves, and the
  cap is not tuned on a capture with no truth: Sitting 3's
  hand-held captures against the target are the first that can
  say whether a hand-held piece's fit should be let run on.
- 2026-11-12, `bed-02`'s own export, **the refusal's cause looked
  for; the rerun written before it.** The flipped capture's export
  by `tools/headless_export.py` (before the same-facing pairs) was
  refused by readiness: `surface_unsupported_by_evidence`, 0.852 of
  the fused surface on its points against the 0.900 the policy
  asks (`bed-02-flipped-export.json`, `.log`; 50 min, 8 GB cap).
  That registration had the centre 0.66 mm out, which puts every
  wall down twice 1.3 mm apart at opposite sides of the turn: a
  doubled surface is what that gate is for. *The rerun:* the same
  tool on the same capture with the tree as it stands (the
  turntable's same-facing pairs), nothing else changed, summary
  `bed-02-flipped-export-facing.json`. No line: it is the product's
  gate that says. *Forecast:* exported, the gate over 0.90, since
  the upright scan of the same skin passed it and the centre is
  what differed. If it is refused again the cause is not the
  centre, and the next suspect is the skin itself, both faces
  inside one truncation band of the field (1.35 mm at 0.45 mm
  voxels against a 1.03 mm sheet).
- 2026-11-12, **the full suite on the fleet, once, for the block
  (the turntable's same-facing pairs, the join's choice, the
  same-facing fit and its normals, `tools/join_scans.py`): 5701
  passed, 48 skipped, none failed.** Job
  `bc58531b1786f52e869ba87209607bf8` (heavy, 35 min 45 s). ruff and
  mypy clean here before it (254 files).
- 2026-11-12, **same-facing pairs in the turntable refinement: F3
  met on all six; Stage 2's width and CAD results stand.**
  `facing/no-harm/` (`facing_registers.py`: each capture registered
  twice in one process, the test on and off; 18 to 34 min and 2.3
  to 2.8 GB a capture here, one at a time).
  | Capture | Frames | A frame's cloud centroid between the two, worst | Median | Centre from the model's, with / without |
  | --- | --- | --- | --- | --- |
  | `bed-01` | 1950 | 0.010 mm (frame 1149) | 0.005 | 0.736 / 0.733 mm |
  | `target-01` | 2300 | 0.019 (471) | 0.012 | 0.277 / 0.269 |
  | `target-02` | 2300 | 0.021 (1571) | 0.014 | 0.299 / 0.289 |
  | `target-03` | 2300 | 0.019 (1297) | 0.012 | 0.209 / 0.201 |
  | `target-04` | 2300 | 0.020 (1447) | 0.015 | 0.338 / 0.328 |
  | `target-05` | 2300 | 0.017 (1431) | 0.013 | 0.373 / 0.365 |
  Line: no more than 0.05 mm at the worst frame: **met**, the worst
  of the six 0.021. No capture is over it, so none is scored again.
  The forecast was wrong both ways: `bed-01` was to move most (0.02
  to 0.04) and moved least; the targets were to stay under 0.01 and
  moved 0.017 to 0.021. On the targets the test moves the centre
  about 0.01 mm further from the model's, and the solve with it
  ends on a last step ten times smaller (0.00002 against 0.0002
  mm), as on `bed-02`. Every run converged. With F1, F2 and F4
  above, the block's lines are all read.
- 2026-11-13, `bed-02`'s own export with the same-facing pairs:
  **refused again, by the same gate at the same figure; the cause
  is not the centre, and the forecast was wrong.**
  `bed-02-flipped-export-facing.json`, `.log` (47 min, 3.7 GB peak
  under the 8 GB cap). The registration is F2's (centre 0.661 mm
  from the model's, coherent, 99% of revisit points within 1.5
  mm); the field is 187 blocks, 407,279 vertices; and
  `surface_unsupported_by_evidence` reads 0.849 of the fused
  surface within 2.34 mm of a registered point (median 0.80 mm),
  against 0.852 (median 0.93) before and the 0.900 the policy asks.
  So moving every wall 1.3 mm changed the median and not the
  share: about 15% of the fused surface lies where the 64 sampled
  frames hold no point within 2.34 mm, whichever registration.
  That is surface the gate's evidence never saw, not surface put
  down twice. *Next, before anything changes:* where that 15% is.
  The export is run once more with the gate's own inputs written
  out (the fused vertices and the evidence sample it is judged
  against; `surface_evidence` wrapped, nothing else touched), and
  the unsupported vertices are looked at. Suspects, none shown:
  the sheet's two faces inside one truncation band; surface from
  frames between the 64 sampled; what the bed rests on.
- 2026-11-13, `bed-02`'s export, **the cause: the gate's evidence
  sample, not the surface.** `export-probe/` beside the capture
  (`export_probe.py`: the export as it is, the gate's two inputs
  written out as it is asked; refused at the same 0.849, 47 min).
  `gate_look.py`: the vertices without a sampled point near them
  are not one place: 10 to 40% of every slab of the bed along every
  axis, most at its edges. `gate_dense.py`: the same fused vertices
  against the same frames taken densely (every 8th frame, every 5th
  pixel each way, masked and banded as the fusion's are: 1.16
  million points against the gate's 51,742): 0.9907 lie within the
  gate's 2.34 mm (median 0.22 mm, 99th percentile 2.29), and of the
  vertices the gate's sample leaves unsupported 92% have a dense
  point inside the tolerance. So the fused surface sits on the
  points it was fused from; the gate's sample does not reach them.
  *Why here:* the sample is 64 frames by one pixel in 125 whatever
  the capture, about 800 points a frame 2.2 mm apart on a surface
  seen square on and far sparser on one seen steeply, and the
  comparison is at the field's truncation (1.35 mm cells, 2.34 mm).
  The gate's own note says a bigger object gets a bigger cell,
  because truncation followed the extent; since the export fuses in
  blocks (2026-11-09) the voxel stays 0.45 mm on any extent and the
  surface grows under a sample that does not. The upright bed
  (248 thousand vertices, its walls seen from above) passed;
  turned over it is 407 thousand vertices, much of it the inside
  of walls seen at a slant from below. Nothing changes yet: the
  gate itself is probed next at denser samples, and a change to
  what it samples gets its own lines.
- 2026-11-13, the gate probed at denser samples (probes; numbers
  read before any line was written, so none of this is a result).
  `export-probe/` beside `bed-02-flipped`: `gate_budget.py` (the
  product's `fusion_evidence_sample` and `surface_evidence` on the
  saved `bed-02` surface, only the policy's three budget fields
  varied), `gate_pool.py` (the same on six exports already on disk
  whose poses were saved beside them: `bed-01` twice, `target-02`
  at four frame strides), `gate_shift.py` (`bed-01`'s mesh moved,
  scaled and part lifted, the evidence unmoved), `slant_smoke2.py`
  (one synthetic frame of a plane).
  - The shipped budget reproduces every record to the last digit
    on the six (0.9367 to 0.9832 supported) and reads 0.852 on
    `bed-02`'s saved surface against the export's 0.849 (the
    surface was saved in float32).
  - *What the evidence missed.* At the shipped budget `bed-02`'s
    surface fills 37,713 comparison cells and its evidence 18,695:
    the sample reaches half the cells the surface occupies.
  - *The ceiling matters as much as the sample.* A denser sample
    under the shipped ceiling (`surface_sample_points` 20000)
    passes `bed-02` at 0.958 to 0.994, but only because the thinned
    evidence goes over the ceiling, the cell doubles to 2.7 mm and
    the tolerance to 4.68 mm: a looser test, not a better-fed one.
    With the ceiling at 200000 the cell stays 1.35 mm and the
    tolerance 2.34 mm.
  - *The first dense budget was a bad pattern, and one frame showed
    it.* 16384 pixels a frame is a raster stride of 16, which
    divides the 640-pixel row: the samples fall in columns 16
    pixels apart, not a lattice. One synthetic frame of a plane
    seen square on at 170 mm reads 0.658 supported at that stride
    (0.716 at the shipped 125, whose lattice is 9.4 by 13.5
    pixels); strides 13, 17, 19, 23 and 27 read 1.000. The real
    captures hid it (256 frames at different angles smear the
    columns: `bed-02` 0.971), and the first pass over the six
    exports was at that stride (`pool/first-pass-stride-16/`, not
    used). Stride 13 (19693 pixels a frame; lattice 3.2 by 4.1
    pixels, about 1.1 by 1.4 mm at 170 mm: one sample to a
    comparison cell on a surface seen square on) is the one kept.
  - *`bed-02` by frames and stride* (ceiling 200000, cell 1.35,
    tolerance 2.34 throughout; supported / explained):
    | frames | stride 13 | stride 23 |
    | --- | --- | --- |
    | 64 | 0.948 / 0.930 | 0.929 / 0.945 |
    | 128 | 0.979 / 0.899 | 0.964 / 0.919 |
    | 256 | 0.988 / 0.873 | 0.978 / 0.897 |
    256 frames at stride 13 reads what the independent dense sample
    read (0.9907): the figure has stopped being the sample's. The
    explained share falls as the sample grows (stray returns fill
    cells the surface never occupied; a cell counts once however
    many points are in it) and stays far above its 0.6.
  - *The six exports at 256 frames, stride 13:* supported 0.9940,
    0.9961 (`bed-01`), 0.9958, 0.9996, 0.9999, 0.9997
    (`target-02`), against 0.9367 to 0.9832 as recorded; explained
    0.940 to 0.972 against 0.995 to 0.997. None changes side.
  - *Does the denser sample still see a surface that is not where
    the frames put it?* `bed-01`'s mesh, shipped then dense
    (supported; R = refused):
    | case | shipped | dense |
    | --- | --- | --- |
    | as exported | 0.937 | 0.994 |
    | moved 3 / 6 / 10 mm along x | 0.813 / 0.722 / 0.636 R | 0.893 / 0.806 / 0.706 R |
    | moved 3 / 6 / 10 mm along y | 0.558 / 0.325 / 0.198 R | 0.647 / 0.412 / 0.283 R |
    | moved 3 / 6 / 10 mm along z | 0.682 / 0.498 / 0.234 R | 0.772 / 0.609 / 0.317 R |
    | scaled 3% about the centroid | 0.866 R | 0.953 passes |
    | scaled 5% | 0.609 R | 0.711 R |
    | a fifth lifted 40 mm | 0.755 R | 0.797 R |
    One refusal is lost: the 3% scale, which moves nine tenths of
    the vertices less than the 2.34 mm tolerance (3.7 mm at the
    farthest), below what the gate says it sees (docs/registration.md: "a uniform scale
    error; anything below about two truncations"). The shipped
    sample refused it only because it started 0.06 short. The 3 mm
    move along x (along the floor) is refused by 0.007. Said
    plainly: with a sample that reaches the surface, sound exports
    read 0.994 to 0.9999, so a defect must be the policy's 10% of
    the surface to be refused, where on these captures it took 4 to
    8% while the sample was thin. The 0.900 line is not moved in
    either direction here (agent; the owner may override): there
    is no real defective export to set a tighter one on.
  - The pre-fix exports of the deliberately bad captures (wrong
    band, subject moved) could not be put through: no poses were
    saved with them, and both are refused by coherence today,
    before this gate is reached.
- 2026-11-13, **Block E: the surface gate's evidence sample.
  Mechanism, lines and forecast, written before it is built.**
  *Mechanism:* three defaults of `ReadinessPolicy` change and
  nothing else: `fusion_sample_frames` 64 to 256,
  `fusion_pixels_per_frame` 2048 to 19693 (raster stride 125 to
  13), `surface_sample_points` 20000 to 200000. No field is added
  (records carry their own policy and are read strictly by field,
  so every record on disk stays readable and stays judged by the
  policy it was written under). The tolerances, the two shares
  (0.900, 0.600) and the comparison are untouched. *Why these:*
  stride 13 is one sample to a comparison cell square on at the
  working distance and a lattice, not columns; 256 frames is where
  `bed-02`'s figure meets the independent dense reading; 200000
  keeps the cell from doubling on anything up to about 0.36 m2 of
  surface at this voxel (the bed is 0.07). *Cost:* at most 5.04
  million candidate pixels (3.2 times the points on `bed-02`: 1.98
  million, about 0.3 GB while the gate runs); 12 s in the probe
  with the frames' preparation, against an export of 47 min.
  *Limits, known now:* the frame budget is still a count, so a
  capture of 10,000 frames is sampled every 40th and a surface
  seen for under 4 s may have no evidence (a matter for Stage 5's
  captures, not tuned here); the whole chassis in one field may
  pass 200000 cells and coarsen as before, which the record
  states (`sample_cell`, `tolerance`).
  - **E1** (fleet, targeted): `tests/test_reconstruction_readiness.py`
    and the export's tests pass with the new defaults, with two
    tests added: one frame of a plane seen square on is supported
    (at least 0.99) under the default policy and under 0.90 under
    the budget it replaces; the default pixel stride does not
    divide the frame's width and its lattice's two shortest
    vectors are within a factor of 1.5 of each other.
  - **E2** (`bed-02` through the product, `tools/headless_export.py`
    as it is, 8 GB cap): exported, supported at least 0.900.
    Forecast: 0.985 to 0.990, explained 0.86 to 0.88, 46 to 50
    min, peak under 4.5 GB.
  - **E3** (no harm): the six exports on disk through the product's
    gate at its default policy: all pass both shares, at the
    probe's figures. And one capture never exported before,
    `target-03`, through the product: exported; forecast supported
    0.99 or more.
  - **E4** (teeth): `gate_shift.py` on `bed-01` at the default
    policy: every bodily move of 3 mm or more, the lifted fifth
    and the 5% scale are refused. The 3% scale passes (above).
  - The full suite once, when E1 to E4 are read.
- 2026-11-13, **Block T: a part scanned on the turntable in more
  than one pose, joined at Reconstruct. Mechanism, lines and
  forecast, written before it is built.** The owner's test
  (2026-11-12: scan the bed, turn it over, scan it again, see that
  they match) was met with a tool (`tools/join_scans.py`) on two
  separate captures. This puts the same thing where a capture
  made with Pause, turn the part, Resume ends up: a capture in
  pieces, at Reconstruct. As it stands such a capture has each
  piece registered frame by frame (the chain the turntable model
  replaced) and joined over every frame of every piece.
  *Mechanism,* all in `scanner3d.pieces` and its three callers:
  1. *Each piece is tried as a turn of the turntable first*
     (`register_turntable` on the piece's own clouds, frames and
     times), exactly as a capture in one piece is; a piece that is
     not one (`TurntableNotDetected`) or whose model is refused
     (`TurntableUnusable`) is registered frame by frame as today,
     and the record says which.
  2. *A piece the model registered is joined on a thinned copy of
     itself*: at most 384 of its frames when it is the anchor, 192
     otherwise, by uniform stride (the tool's strides 6 and 12 on
     the two bed scans, which is the only configuration this join
     has been shown on). The search, the choice, the refinement,
     the halves and the same-facing fit are what they are, on
     those frames. The piece is rigid under its model, so the one
     motion the join finds places every frame of it; the frames
     outside the copy are placed by that motion and by nothing
     else. A piece registered frame by frame is joined on all its
     frames, as today, so nothing changes for hand-held pieces.
  3. *Nothing is refined across a join that holds a piece the
     model registered* (the tool's `joint_refinement=False`):
     moving its frames one by one against another piece undoes
     the one axis they were given. The record says the refinement
     was skipped and why.
  4. `tools/headless_export.py` takes a capture in pieces through
     the same join the window uses (it refused them: "use the
     window"), so the line below is read through the product.
  A join the live search recorded for such a piece names frames
  the thinned copy may not hold; it is then not consulted and the
  piece is searched for, which the record says.
  *Not in this block:* the live side (what the window shows while
  the second pose is scanned; the live search lacks the facing
  tests), a button or wording for "another pose", and more than
  the two poses of one part on disk.
  *The test capture:* `20261113-bed-two-poses/bed-both`
  (`two_piece_capture.py` beside it): `bed-01`'s first 1950 frames
  as the capture root and `bed-02-flipped`'s 2300 as piece 2,
  started by resume and not joined, written by the product's own
  `publish_piece` and `record_piece_end`, frames copied with
  their times. The larger piece is the anchor, so here the
  flipped scan anchors and the upright one is joined to it, on
  384 and 178 frames: the tool's join the other way round, and so
  not a repeat of it.
  - **T1** (fleet, targeted): the pieces', export's, command line's
    and window's reconstruct tests pass, with tests added for: a
    piece that is a turn is registered by the model inside the
    join and one that is not falls back, the record saying which;
    every frame of a thinned piece carries the one motion its
    copy was joined by; pieces registered frame by frame come out
    of a run with the turntable attempt exactly as without it;
    the refinement across pieces is skipped, with its reason,
    when a member was registered by the model;
    `tools/headless_export.py` takes a capture in pieces.
  - **T2** (`bed-both` through `tools/headless_export.py`): both
    pieces registered by the model; the upright piece joined
    offline; surfaces both poses saw from the same side lie
    within 0.10 mm of each other at the median and 0.35 mm at the
    95th percentile (the tool's join: 0.060 and 0.243; within one
    scan 0.040 and 0.144); and the placement is within 0.10 mm
    rms, at the piece's surface, of the tool's join read the same
    way round. Forecast: joined; 0.06 to 0.09 mm median; within
    0.05 mm of the tool's.
  - **T3** (the same run's export, with Block E): coherent,
    exported, at least 0.900 of the surface supported. Forecast:
    0.98 or more; 4250 frames fused in 80 to 100 min; peak 7 to 9
    GB (run under a 12 GB cap, half of what is free).
  - **T4** (no harm): `20260930-160546`, the hand-held capture in
    three pieces, through the join with the turntable attempt
    made: no piece is taken for a turn, and the pieces joined and
    their placements are C3's, to the last digit. Forecast: so;
    the attempt adds under 30 s a piece.
  - **T5** (no line; a reading): the bed's skin in the two-pose
    mesh against the same skin in the points (1.03 mm between the
    two scans' points, 2026-11-12). *Why it is asked:* the fusion
    writes "behind the surface" for one truncation (1.35 mm)
    behind every sample (`scanner3d.tsdf`: accepted where the
    signed distance is over minus the truncation, every sample
    weighing 1), and this skin is thinner than that, so a voxel
    just outside one face is also "behind" the other face's
    samples. On paper each face of a sheet thinner than the
    truncation, seen from both sides, is pushed outward by up to
    the difference (0.3 mm here), which would be outside the
    owner's tolerance and is not R10's finding (its plates were 2
    mm and thicker). `bed-02`'s own mesh already holds walls seen
    from both sides, so it is read first, as soon as E2 has made
    it (`mesh_thickness.py`: wall thickness from the mesh's
    vertices against the registered points', cell by cell).
    Forecast: the mesh's walls read 0.2 to 0.6 mm thicker than
    the points' where the wall is under 1.35 mm, and the same
    within 0.1 mm where it is over 2.7 mm.
  - The full suite once, when T1 to T4 are read.
- 2026-11-13, **Block T as built, before any of its lines is
  read: two things the mechanism above did not say.**
  1. *A piece the turntable attempt fails on in any way is
     registered frame by frame*, not only one that is no turn or
     whose model is refused. The mechanism named those two; an
     attempt that raises anything else would have left the piece
     out of the scan ("registration failed"), and a piece must
     never be lost to an offer (the owner's rule that a frame or a
     piece that cannot be placed one way is not a reason to refuse
     more than itself). The record says the attempt failed and
     with what. Agent's decision; the owner may override.
  2. *The order pieces are joined in* (best first, by frames on
     the assembly) counts the frames of the copy a piece is joined
     on, so a turn thinned to 192 frames is ranked beside a
     hand-held piece by 192 and not by its 2000. It decides order
     only, never whether a piece joins. Left as it is; it matters
     only with three or more pieces of both kinds, which nothing
     on disk is.
  One older test said a capture in pieces is never offered to the
  turntable model (`tests/test_tracking_recovery.py`); it now says
  what is true: the capture as a whole never is, each piece is, and
  the stand-in there answers "not a turn". The window's and the
  command line's tests keep refusing the whole capture to the model
  and now read the frames and times handed to the join.
  *Smoke, not a line:* the thirteen new test functions of
  `tests/test_pieces.py` called directly on this PC
  (`t1_smoke.py`, a scratch script) pass; the first run failed two
  of them on the test's own sizes (a thinned copy of 4 frames is
  under the 6 the halves need), fixed in the test. ruff, the
  format check and mypy (254 files) are clean.
- 2026-11-13, **Block E read: E1 to E4 met; the flipped bed's own
  mesh exports.** No criterion moved; three defaults did (256
  frames, one pixel in 13, the cell held to 200000 points).
  - **E1 met.** Fleet job `b5876d1246a3adcb12f71b76d074bbd4`
    (heavy), the ten readiness and export test files: 314 passed
    in 93 s. ruff, the format check and mypy (254 files) clean.
    *Smoke, not a line:* the five test functions the change
    touches were called directly on this PC first (`e1_smoke.py`,
    a scratch script) and passed.
  - **E2 met.** `bed-02-flipped` through
    `tools/headless_export.py` as it stood, 8 GB cap: exported
    (407,279 vertices, `bed-02-flipped/reconstruction-0001`),
    supported 0.9880 against 0.900 (it was 0.852 and refused),
    explained 0.8731, cell 1.35 mm, 37,714 surface points against
    42,891 of evidence. Forecast 0.985 to 0.990 and 0.86 to 0.88:
    right. Forecast 46 to 50 min: 44 min 21 s (load average about
    20 from other sessions), just under. Forecast peak under 4.5
    GB: wrong, 4.70 GB.
  - **E3 met.** The six existing exports at the default policy:
    supported 0.9940 to 0.9999, explained 0.9403 to 0.9719, every
    one at the 1.35 mm cell (`block-e/e3-*.json`); and a fresh
    export of `target-03` through the product: exported (192,644
    vertices), supported 0.9969, explained 0.9641, 42 min 39 s,
    peak 4.59 GB.
  - **E4 met.** `bed-01`'s mesh at the default policy: as
    exported 0.994, passes; moved 3, 6 and 10 mm along x 0.893,
    0.806, 0.706; along y 0.647, 0.412, 0.283; along z 0.772,
    0.609, 0.317; scaled 5% 0.711; a fifth of it lifted 40 mm
    0.797: all refused. Scaled 3% 0.953, passes, as the line said
    it would (nine tenths of its vertices move under the 2.34 mm
    tolerance). `block-e/e4-bed-01-shift.json`.
  - The full suite is run once with Block T's, below.
  Evidence: `20261112-truck-bed-flip/export-probe/block-e/`.
- 2026-11-13, **T5's first reading, on `bed-02`'s own mesh: the
  fused mesh makes a wall thinner than the truncation, seen from
  both sides, thicker than the points do. Forecast right; outside
  the owner's tolerance for the thinnest walls; not fixed here.**
  `mesh_thickness.py` on E2's export against the same run's poses
  (every fourth frame, 1,116,799 points; 407,279 vertices), wall
  thickness from a surface point back along its normal to the
  surface facing the other way, once on the points and once on the
  mesh's vertices, compared in 4 mm cells holding five readings of
  each (604 cells). Mesh minus points, by the thickness the points
  give (`thickness_bins.py`):

  | points' wall, mm | cells | median | 10th to 90th percentile |
  |---|---|---|---|
  | under 0.8 | 15 | +0.47 | +0.27 to +0.72 |
  | 0.8 to 1.1 | 28 | +0.42 | +0.23 to +0.51 |
  | 1.1 to 1.35 | 172 | +0.17 | 0.00 to +0.31 |
  | 1.35 to 1.8 | 265 | +0.05 | -0.08 to +0.21 |
  | 1.8 to 2.7 | 120 | -0.03 | -0.16 to +0.07 |

  Under one truncation (215 cells) the median is +0.22 mm;
  over it +0.02. Forecast: 0.2 to 0.6 mm thicker under 1.35 mm:
  right. "The same within 0.1 mm over 2.7 mm" cannot be read:
  four cells, and a reading that looks 4 mm around itself does not
  hold a wall that thick; what can be said is that from 1.35 mm up
  the mesh and the points agree to 0.05 mm at the median. *What it
  means:* the registration and the join are not at fault (the
  points read the skin at 1.03 mm); the fusion writes "behind the
  surface" for one truncation at full weight, and a sheet thinner
  than that has each face pushed out by the other face's samples.
  A wall of 1 mm comes out of the mesh about 1.4 mm, against a
  tolerance of 0.2 mm. *What is done about it:* nothing in this
  block. It is a change to the fusion (a shorter band behind the
  surface, weights that fall off behind it, which
  `WeightPolicy.RAMPED_BEHIND` already is, or samples integrated
  only into the side they face), it belongs to Stage 4, it changes
  every mesh, and it gets its own lines before it is built. It is
  reported to the owner. Evidence:
  `20261113-bed-two-poses/thickness/`.
- 2026-11-13, **T1 met.** Fleet job
  `e3637d8c0f74ab53f57586338600c14e` (heavy), the fourteen test
  files of the pieces, the join tool, the headless export, the
  command line's and the window's reconstruct, pause and recovery:
  302 passed in 220 s. The submission before it
  (`bbedd2b18b7ac07eed5e09050d8769c9`) never ran a test: the
  worker's `incus launch` failed on heavy and the job ended in
  under a second; resubmitted unchanged. *Smoke, not a line:* the
  six test functions of `tests/test_headless_export.py` called
  directly on this PC (`t1_tool_smoke.py`) passed before the fleet
  run.
- 2026-11-13, **T2 read: the two poses join in the product; three
  of its four parts met, the placement against the tool's not
  (0.20 mm rms against 0.10). Cause found: the join's last fit
  stops about 0.2 mm short of the place its own surfaces define.**
  `bed-both` through `tools/headless_export.py` (12 GB cap).
  - *Both pieces registered by the model:* met. Piece 1 (upright)
    925.77 frames a turn, piece 2 (flipped) 928.33, each as the
    scan alone registers.
  - *The upright piece joined offline:* met. Joined on 178 of its
    1950 frames to the flipped piece's 384 of 2300; 12 distinct
    placements among its windows, 3 weighed; halves 0.07 and 0.08
    mm RMS from the whole; the same-facing fit took 90,141 pairs
    (0.135 mm weighted RMS) and moved the piece 1.44 mm RMS and
    0.46 degrees from where it was confirmed; no refinement across
    the pieces, with the reason. The join took 1024 s (two models
    of about 8 min, the join itself about a minute). Coherent.
  - *Same-side surfaces within 0.10 mm at the median and 0.35 at
    the 95th percentile:* met, 0.062 and 0.254 (the tool's join:
    0.060 and 0.243; the floor inside one scan 0.040 and 0.144;
    the skin reads 1.01 mm). Forecast 0.06 to 0.09: right. Read
    with `facing_measure.py`, the script the tool's join was read
    with, on the same frames.
  - *The placement within 0.10 mm rms of the tool's, at the
    piece's surface:* **not met**, 0.20 mm rms (0.31 at worst)
    over the flipped scan's points, the two scans' own
    registrations being the same in both runs (to 0.004 mm).
    Forecast "within 0.05": wrong. *Cause, found before anything
    changes* (`two_pose_optimum.py`): each join, refitted on its
    same-side partners by the measuring script (each point's
    normal from its own frame, 30 rounds, every point of the
    sample), moves about 0.20 mm, and the two refitted joins then
    lie 0.017 mm rms apart (0.031 at worst). So there is one
    place, both joins are about 0.2 mm from it in different
    directions, and the 0.10 line asked the join to repeat better
    than its last fit does. The same-side reading barely feels it
    (0.062 to 0.058 at the median), which is why J4 and this
    block's third part pass either way. The line is not moved.
    What would meet it is the join's same-facing fit carried to
    the place the measuring refit finds (per-frame normals, more
    rounds, more points); that is a change of mechanism with its
    own lines, and it is the next block, not this one.
  *A wrong instrument, recorded:* the first reading of the third
  part was by a script written for this block
  (`two_pose_measure.py`) that takes normals from the merged
  cloud. It read 0.076 and 0.753, a failure at the 95th
  percentile. The same script reads the tool's join 0.071 and
  0.703 (`two_pose_tail.py`), and the tail is one band along the
  part where the "same-side" partner is the other face of the 1 mm
  skin (signed distance -0.9 to -1.0 mm): the merged-cloud normal
  mixes the two faces of a thin wall, which is what
  `facing_measure.py` was written to avoid on 2026-11-12. That
  reading is set aside and the line is read with the instrument
  the reference figures came from. Its rigid-fit comparison of the
  two placements does not use normals and stands.
  Evidence: `20261113-bed-two-poses/run/`.
- 2026-11-13, **T3 met: the two poses export as one mesh.** The
  same run as T2: coherent (the weakest image-matched pair 100%
  within 1.5 mm; of the frames given one pose, the weakest pair
  99%), exported, 547,640 vertices and 1,049,949 faces at 0.45
  mm in 251 blocks (`bed-both/reconstruction-0001`), 0.9930 of
  the surface supported against 0.900, 0.8981 of the evidence
  explained, cell 1.35 mm. Forecast 0.98 or more: right. Forecast
  80 to 100 min: 79 min 36 s, just under. Forecast peak 7 to 9
  GB: right, 7.43 GB.
- 2026-11-13, **T5 on the two-pose mesh, and a correction to the
  first reading's "what it means": the mesh thickens a thin wall
  only where the wall was seen near square-on from both sides. The
  bed's floor, seen at a slant in both poses, comes out right.**
  `mesh_thickness.py` on `bed-both`'s export (every eighth frame,
  1,044,030 points; 547,640 vertices; 1187 cells): where the
  points give a wall under 1.35 mm (635 cells) the mesh reads it
  0.00 mm thicker at the median, not the +0.22 of `bed-02`'s own
  mesh. Split by the most square-on view any camera of the run had
  of the wall (`thickness_by_facing.py`), mesh minus points:

  | most square-on view, degrees off the normal | `bed-02` alone | the two poses |
  |---|---|---|
  | 0 to 15 | +0.20 (126 cells) | +0.19 (156) |
  | 15 to 30 | +0.22 (83) | +0.18 (36) |
  | 30 to 45 | (3 cells) | -0.05 (36) |
  | 45 to 60 | none | -0.09 (279) |
  | 60 to 90 | none | -0.02 (128) |

  *Why:* the fusion's distance is taken along the camera's depth,
  not along the surface normal, so a 1 mm sheet seen 45 degrees
  off its normal is 1.4 mm deep along the ray, past the 1.35 mm
  truncation, and the far face's samples never reach the voxels
  outside the near face. The floor of the bed is seen from a
  camera raised over the turntable, at 45 degrees and more in both
  poses; the side walls turn to face the camera. The first
  reading's sentence "a wall of 1 mm comes out of the mesh about
  1.4 mm" is true of walls seen within about 30 degrees of
  square-on from both sides and of nothing else; it is corrected
  here and stands corrected in the memory note. The forecast (0.2
  to 0.6 mm under 1.35 mm) was right for `bed-02` and wrong for
  the floor, for a reason the paper argument left out. *What it
  leaves:* thin walls seen square-on from both sides read about
  0.2 mm thick (0.4 to 0.5 under 1.1 mm, on 43 cells of
  `bed-02`), at or past the owner's tolerance; Stage 4's fusion,
  its own lines, as before. The reading's own limit: the points'
  thickness takes normals from the merged cloud, which mixes the
  faces of walls much under 1 mm, so the rows under 0.8 mm are
  few and soft.
- 2026-11-13, **T4 met: the turntable attempt leaves the hand-held
  capture in three pieces as it was.** `pieces_turn_attempt.py` on
  `20260930-160546` (137 frames; pieces of 88, 21 and 28), the
  join run without and with the attempt in one process: no piece
  is taken for a turn ("the N frames do not repeat: less than one
  turn of a turntable, or not a turntable at all", all three);
  every pose is the same to the last digit with and without; the
  placements are C3's record's to the last digit, and the pieces
  are anchor, joined offline, joined offline as there. The attempt
  took 0.2 s on piece 1 and under 0.05 s on the others. Forecast
  "so; under 30 s a piece": right. The runner's own line "piece
  records the same, with and without" reads false: the records
  differ only in the feature search's clock readings (seconds
  fields), which the runner compared with everything else; every
  other field is equal. 5 min 33 s for both runs, peak 1.0 GB.
  Record: `20261113-bed-two-poses/no-harm/`.
- 2026-11-13, **the full suite, for Blocks E and T: 5717 passed, 48
  skipped, in 34 min 30 s** (fleet job
  `fab7f7ce8b5765c26c6a72a76d0d9055`, heavy, the tree T4 ran on;
  nothing in `src`, `tests` or `tools` changed after). Block T's lines stand: T1, T3 and T4 met, T5 read, T2
  met in three parts and not in its placement, which the probes
  below take up.
- 2026-11-13, **probe, T2's unmet placement line: the dense refit
  is one place on disjoint halves of the points, and what
  separates the product's join from it is mostly a shift across
  the bed's width.** T2's entry called the two refitted joins "one
  place" on their agreeing to 0.017 mm; both refits used the same
  sampled points, so that showed one optimum of one sample and no
  more. `refit_repeat.py` on `run/facing-measure.npz`: the refit
  made again on disjoint random halves of the upright points and
  of the flipped points lands 0.007 to 0.017 mm rms from the first
  refit (0.033 worst), and the four half-fits 0.007 to 0.020 from
  each other (0.042 worst). So it is one place as far as the
  points go. Not shown: that other frames, or other registrations
  of the two turns, find it; every fit here stands on the same
  frames' poses. The first refit's motion of the flipped piece,
  along the bed's own axes (long, wide, thin): means -0.006,
  -0.146, +0.078 mm; rms 0.080, 0.163, 0.086. A shift across the
  width and a smaller one through the thickness, not a slide along
  the length.
- 2026-11-13, **probe, the same line: both the data and the
  estimator of the join's same-facing fit carry it off the dense
  refit, about half each.** `fit_ablation.py`, the frames of
  `facing_measure.py` (upright one in 6, flipped one in 12), four
  fits from the product's join: the data the product fits on (each
  frame's 2200-point registration cloud, normals by
  `pieces._seen_surface`) or the dense refit's (3000 points a
  frame from the depth image, each normal from its own image),
  under the product's estimator (the first same-facing of 8
  neighbours, gates 2 / 1.5 / 1 mm, Huber 1.5) or the refit's (of
  16, gate 1.5 mm, the worst tenth trimmed). Where each leaves the
  flipped piece, rms (worst) from the dense refit:

  | | the refit's estimator | the product's estimator |
  |---|---|---|
  | dense data | 0.000 (the refit itself) | 0.064 (0.134) |
  | the product's data | 0.095 (0.190) | 0.205 (0.388) |

  The last cell is the product's own fit on these frames, and it
  did not stay at the product's join (made on other frames, the
  upright piece moving): it moved 0.213 mm from it. So the
  product's fit lands some 0.2 mm apart on different frames of one
  capture, which is the size of T2's miss. The dense refit is the
  yardstick here and not a truth: no join of the bed has one. What
  can be measured is which fit is one place whatever frames it is
  given; `fit_frames_repeat.py` asks that next.
- 2026-11-13, **probes, the same line: each fit is one place on
  other frames, and none is one place when the two pieces swap
  roles. The dense refit is not the yardstick T2's entry took it
  for.** `fit_frames_repeat.py`: the four fits made again on
  frames halfway between the first set's (no frame or point
  shared; the two turns' registrations are), rms from the same
  fit on the first frames: dense data 0.024 (refit's estimator)
  and 0.023 (product's); the product's data 0.040 and 0.049. So
  the 0.213 mm the product's fit moved off the product's join in
  the ablation was not a scatter over frames. `fit_swapped.py`:
  the same four fits with the upright piece moving onto the
  flipped one, turned back, against the forward fit: dense data
  0.115 (refit's estimator) and 0.080 (product's); the product's
  data 0.142 and 0.178. The product's fit made that way round, as
  the product made it, stays 0.058 mm from the product's join. So
  every one of these fits leans one way or the other by which
  piece it treats as the fixed surface, by 0.08 to 0.18 mm, and
  the two refits that "agreed to 0.017 mm" agreed because both
  were made the same way round. T2's line (0.10 mm against the
  tool's join) set two such fits against each other. *Corrected:*
  T2's "the join's last fit stops about 0.2 mm short of one place"
  is withdrawn; what the readings show is a join known to 0.1 to
  0.2 mm on this part, with the direction of the fit as the
  largest term. The line is not moved. Next probe
  (`fit_symmetric.py`): one motion solved on both sets of pairs at
  once, which has no direction; whether it is one place on other
  frames and on either data.
- 2026-11-13, **probe: a fit with no direction is one place on
  other frames (0.018 mm dense, 0.032 the product's data); the two
  data still put it 0.10 mm apart.** `fit_symmetric.py`: each
  round pairs the flipped piece's points with the upright one
  along the upright one's normals and the upright one's points
  with the flipped one along the flipped one's, same-facing only,
  each set trimmed of its worst tenth and given the same total
  weight, one motion solved on both. Roles swapped: the same
  placement to 0.0002 mm, as the construction says. Other frames
  against the first: 0.018 mm rms (0.030 worst) on dense data,
  0.032 (0.050) on the product's. It lies 0.10 to 0.11 mm from the
  one-way dense refit, 0.22 from the product's join on dense data
  and 0.13 on the product's. The product's data against dense
  data, same fit: 0.096 mm on the first frames, 0.113 on the
  others, so a lean of the data and not a scatter. What in the
  data, the points kept or the way the normal is taken, is
  `fit_normals.py`'s question.
- 2026-11-13, **probe: of the 0.10 mm between the two data, which
  points are kept is the larger part (0.065) and how the normal is
  taken the smaller (0.034).** `fit_normals.py`: the dense frame's
  own points (the very points of `facing_measure.py`, to 0.00002
  mm), their normals taken the product's way
  (`pieces._seen_surface`), under the fit with no direction. From
  the same points with each normal taken from its own image: 0.034
  mm rms (0.052 worst). From the product's data: 0.065 (0.136).
  The cloud's normal lies 6 degrees from the image's at the
  median, 16 at the 90th percentile, and over 30 on 1.8% (upright)
  and 2.6% (flipped) of the points. The dense frame keeps a pixel
  only where every pixel of its window is in the band and no two
  neighbours step in depth; the registration cloud keeps points
  beside edges, where a structured-light pixel reads between the
  two surfaces. So there is a reason beyond agreement to fit on
  the dense frame's points: they are the ones that lie on one
  surface.
- 2026-11-13, **Block J: the join's last fit with no direction, on
  the depth images' own points. Mechanism, lines and forecast,
  written before it is built.** *What the probes above leave:* on
  the bed in two poses the placement a join ends at depends on
  which piece the fit treats as fixed (0.08 to 0.18 mm) and on
  which points it is given (0.10 mm), and on nothing else that
  was tried (other frames: 0.02 to 0.05 mm). T2's unmet line set
  two joins made opposite ways round against each other. A join
  should not have a way round.
  *Mechanism,* in `scanner3d.pieces` and its callers:
  1. *One more fit after the same-facing fit, where that fit was
     used,* starting where it ended: each round pairs the piece's
     points with the assembly along the assembly's normals and the
     assembly's points with the piece along the piece's,
     same-facing only (`FACING_COSINE`), the first such of 16
     neighbours within 1.5 mm; each set of pairs is trimmed of its
     worst tenth and given the same total weight; one motion is
     solved on both. At most 30 rounds, ended when a round moves
     the piece less than `FACING_SETTLED_MM`. This is
     `fit_symmetric.py`'s fit and nothing is changed from it but
     the stop.
  2. *Its points are the depth images' own* where the caller hands
     the join the capture's frames (the window, the command line
     and `tools/headless_export.py` all hold them): 3000 points of
     each frame of the join's copies, spread evenly over
     `dense_fit.dense_frame`'s points, each with the normal of its
     own image. Where the frames are not handed over, the
     registration clouds and `_seen_surface`'s normals, as the
     same-facing fit uses.
  3. *It is used on the same terms as the fit before it:* ended on
     its own, on at least `FACING_MIN_PAIRS` pairs each way, and
     the piece's surface left within `HALF_SURFACE_RMS_MM` of
     where it was confirmed; otherwise the same-facing fit's
     placement stands. The record says which, why, the pairs each
     way, and how far it moved the piece. Where the same-facing
     fit was not used this fit is not run, so a join that fit
     leaves alone (the hand-held capture `20260930-160546`) is
     left alone.
  *Not in this block:* the same-facing fit itself (its gates, its
  Huber weights and its data stay; it is what brings a piece from
  1.4 mm away to where this one starts, and this fit was only
  probed from there); the search, the choice and the halves; the
  turntable model's own pairs.
  - **J1** (fleet, targeted): the pieces', export's, command
    line's and window's reconstruct tests pass, with tests added
    for: the fit finds the same placement with the roles of the
    two sides swapped; it recovers a known small motion of a
    thin sheet seen from both sides, on same-facing pairs only;
    it is not run where the same-facing fit was not used; a fit
    that does not end or would move the piece too far leaves the
    same-facing fit's placement, with the reason; the depth
    images' points are used when the frames are handed over and
    the clouds when not.
  - **J2** (`bed-both` through `tools/headless_export.py`, and the
    tool's join of the two captures made again with the same
    code): the product's placement is within 0.10 mm rms, at the
    piece's surface, of the tool's (T2's line, unmoved, read as
    `two_pose_optimum.py` read it); and within 0.05 mm rms of
    `fit_symmetric.py`'s dense fit on the first frames. Forecast:
    0.03 to 0.06 mm from the tool's; 0.02 to 0.04 from the
    probe's.
  - **J3** (the same run): surfaces both poses saw from the same
    side, by `facing_measure.py`: no worse than T2's 0.062 mm
    median and 0.254 mm 95th percentile by more than 0.005 and
    0.010. Forecast: 0.058 to 0.062 and 0.24 to 0.26; the fit
    with no direction is not expected to read better here than
    the one-way refit, which was fitted on this very measure.
  - **J4** (no harm): `20260930-160546` through the join with the
    capture's frames handed over: the same-facing fit is unused
    on every join as in C3's record, this fit is not run, and the
    placements are C3's to the last digit.
  - **J5** (cost, on J2's run): the fit and the reading of its
    points add under 6 min to the join (17 min in T2) and the
    run's peak stays under 9 GB. Forecast: 3 to 5 min; peak as T3
    (7.4 GB, set by the fusion).
  - The full suite once, when J1 to J5 are read.
  *What J2 cannot show,* stated now: that the placement is right.
  The bed has no CAD and no join of it has a truth; J2 shows that
  two joins made opposite ways round, on different frames, come
  to one place. The owner's calipers on the floor's thickness
  (asked, not yet answered) are the only outside check in reach.
- 2026-11-13, **Block J as built, before any of its lines is
  read.** `scanner3d.pieces`: `_both_ways_fit` (the fit, on
  arrays), `_join_both_ways` (its use in a join and its record),
  `_placed_by_its_surfaces` (the same-facing fit, then this one
  where that was used), `DepthImages` and `_ImagePoints` (each
  frame's points and normals from its depth image, read once).
  `assemble(images=...)`; the window, the command line,
  `tools/headless_export.py` and `tools/join_scans.py` hand it
  over. The record of a join gains `facing_fit.both_ways`.
  *Deviations from the mechanism as written,* each before a score:
  - *The support plane.* Not in the mechanism: where the frames
    handed over are the frames as captured (the command line, the
    join tool), each image read is masked by the support plane its
    cloud was prepared with; the window and the headless export
    hand over the frames as they are fused, masked already. An
    image must not hold the table its cloud does not: the table
    lies elsewhere against the part in every pose. On the bed's
    captures the plane was removed from 0 of 4250 frames, so the
    probes' points and these are the same there.
  - *Which 3000 points.* The probe drew them at random; the
    product takes `DenseFrame.even`, one from each cell of a grid
    on the image, as the mechanism said ("spread evenly"), about
    3000 and not exactly.
  - *The solve.* The probe solved by least squares about the
    origin; the product solves about the piece's middle with the
    turn scaled by its reach and leaves undetermined directions
    unmoved, as the same-facing fit does. The same normal
    equations; a sheet alone no longer takes a step along itself.
  - *A stand-in agent decision:* a fit that raises leaves the
    same-facing fit's placement and the record says what was
    raised, as every other fit of the join does (agent; the owner
    may override).
  *Smoke, not a line:* the ten new tests of `tests/test_pieces.py`
  and the four older same-facing tests called directly on this PC,
  15 s: all pass. On the synthetic tray (a 1 mm floor seen from
  both sides, four leaning walls both saw) the fit brings a piece
  0.1 to 0.4 mm off to under 0.05 mm of the truth, pairs a third
  to two thirds of each side and none of the floor, and is the
  same placement to 0.005 mm with the sides swapped, also where
  one side holds surface the other lacks.
- 2026-11-13, **J1 met.** Fleet job
  `1a605e62de15292c92d528145e3bd757` (core), T1's fourteen test
  files: 312 passed in 194 s (T1's 302 and the ten new ones).
- 2026-11-13, **a preview, not a line: the tool's join made again
  with Block J's code lies 0.031 mm rms (0.051 worst) from the
  probe's dense fit.** `tools/join_scans.py` on `bed-01` and
  `bed-02-flipped` as on 2026-11-12 (325 and 192 frames, the
  upright scan the anchor): the same-facing fit as before (73,321
  pairs, moved 1.54 mm RMS), then the fit both ways on the depth
  images: settled in 10 rounds on 130,917 and 255,241 pairs, moved
  the piece's surface 0.29 mm RMS (0.53 at most) and 0.25
  degrees; the join took 128 s in a run of 2 min 44 s (110 s
  before), peak 1.7 GB. `j2_read.py` on the poses of T2's run
  (the product's new run was still fusing): the tool's new join
  against the probe's dense fit 0.031 mm; against the tool's own
  join before Block J 0.290; against the product's join before
  Block J 0.210. The probe moved the flipped piece on the upright
  one from the product's join, with points drawn at random; the
  tool moved it from its own same-facing fit, 0.28 mm away, with
  the product's even sample. Two starts, two samples, one place to
  0.03 mm.
- 2026-11-13, **J2 met: the product's join of `bed-both` lies 0.010
  mm rms (0.016 worst) from the tool's and 0.028 mm (0.047 worst)
  from the probe's dense fit.** Lines 0.10 and 0.05. `bed-both`
  through `tools/headless_export.py` with Block J's code; the poses
  read by `j2_read.py` as soon as the join had written them, while
  the run was still fusing (the placement is final at the join).
  In the product the same-facing fit took 90,141 pairs (0.135 mm
  weighted RMS) and moved the piece 1.44 mm RMS and 0.46 degrees;
  the fit both ways then ran on the depth images, 141,541 and
  259,088 pairs, and moved its surface 0.16 mm RMS. Before Block J
  the two joins lay 0.197 mm apart (T2 read 0.20); the product's
  new placement is 0.207 from its old one and the tool's new one
  0.290 from its old one. Both moved, to one place. The upright
  scan's own registration differs between this run and the tool's
  poses by 0.004 mm rms, the flipped scan's by nothing.
  *Forecast:* 0.03 to 0.06 from the tool's was wrong on the safe
  side (0.010); I had taken the tool's distance from the probe
  (0.031) as the floor, but the tool and the product share the
  fit and the even sample and differ only in which frames each
  holds, and the probe differs from both in its sample and start.
  0.02 to 0.04 from the probe's held (0.028). What this does not
  show stands as written under J2: one place, not the right
  place. Evidence: `blockj/j2.{json,log}`, `blockj/tool-join.json`,
  `blockj/bed-both-poses.json` under
  `/home/ben/scans/diagnostics/20261113-bed-two-poses/`.
- 2026-11-13, **J3 met: surfaces both poses saw from the same side
  lie 0.059 mm apart (median), 0.235 at the 95th percentile.**
  Lines 0.067 and 0.264 (T2 read 0.062 and 0.254). `facing_measure.py`
  on the run's poses, 114,150 same-side points, 19.8% of the flipped
  piece's. The measure's own one-way refit, started from this
  placement, ends where it ended in T2 (0.058 and 0.241, to the
  fifth digit) and that is 0.117 mm rms from here (0.201 from T2's
  placement): the one-way fit's lean, read once more, and it buys
  nothing on the measure it is fitted on (median 0.001 better, 95th
  percentile 0.006 worse). The sheet between the two poses reads
  1.065 mm (0.83 to 1.61, 5th to 95th percentile; T2 1.007, 0.68 to
  1.60). *Forecast:* 0.058 to 0.062 held for the median; 0.24 to
  0.26 for the 95th percentile was wrong on the safe side, and so
  was "not expected to read better than the one-way refit": at the
  95th percentile it does. Evidence: `blockj/facing-measure.{json,log}`.
- 2026-11-13, **J5 met: the fit both ways added 12 s to the join;
  the run peaked at 7.44 GB.** Lines under 6 min and under 9 GB.
  The join took 1035.6 s (T2: 1024 s), the run 76 min 54 s for
  4250 frames with other sessions loading this PC, exit 0. The
  export is ready: 549,299 vertices, 1,053,154 faces
  (`bed-both/reconstruction-0002`), the surface supported 0.993
  and the evidence explained 0.900, as T3 (0.993 and 0.898);
  coherence 0.997 on image-matched revisits. *Forecast:* 3 to 5
  min was wrong, fifteen times too long: I had scaled the tool's
  128 s join, most of which is its search and not this fit; the
  peak held (7.4 GB, the fusion's). Evidence:
  `blockj/bed-both-export.{json,log}`.
- 2026-11-13, **J4 met: no harm on `20260930-160546`.** The
  capture's three pieces through the join with and without its
  frames handed over (`pieces_with_images.py`, 5 min 31 s, peak
  1.0 GB): the same-facing fit is unused on both joins for C3's
  reason ("it was still moving after 30 rounds"), no fit both ways
  is run or recorded, every pose is the same to the last digit
  with and without, and the placements are C3's to the last digit.
  Evidence: `no-harm/pieces-160546-with-images.{json,log}`.
  **J1 to J5 are met.** Open as before: the fit has only been
  shown on one part, in one pair of poses, joined two ways; no
  join of the bed has a truth; the hand-held capture cannot use
  either fit until its same-facing fit settles (Sitting 3 data).
- 2026-11-13, **the full suite for Block J: 5727 passed, 48 skipped
  in 31 min 49 s.** Fleet job `bbfda111febc3b182a40f4808992d34d`
  (core), the tree J1 to J5 were read on (the 5717 of Blocks E and
  T and the ten new tests).
- 2026-11-14, **Block F: the bed into FreeCAD, before any other
  part is scanned** (owner, 2026-11-14: "Let's figure out the bed,
  first. I don't want to swap parts until we know we can assemble
  the cloud"). The owner's CAD on this PC is FreeCAD 1.1.4 (flatpak;
  their models are built by scripts under `~/cad`); the export is
  1,053,154 faces and 55 MB, and nothing here makes a lighter copy.
  A probe first, on `bed-both/reconstruction-0002`, in FreeCAD
  itself without its window (`Mesh.decimate`), no product code:
  copies at 500,000, 250,000, 100,000, 50,000 and 25,000 faces.
  Lines, written before any copy is made:
  - **F1** (shape kept): a copy is usable where 95% of the full
    mesh's vertices lie within 0.05 mm of the copy's surface and
    99.9% within 0.15 mm (the owner's tolerance is 0.2 mm + 0.3%;
    a copy may spend a quarter of the fixed part at its 95th
    percentile). The smallest copy that holds both is the one
    handed over. Forecast: 100,000 holds, 50,000 does not; the
    scan's own ripple (about 0.05 mm) is what a copy flattens
    first.
  - **F2** (it opens): that copy, read back into FreeCAD and saved
    as a document, has the full mesh's bounding box to 0.1 mm on
    each axis; the time to read it and the document's size are
    stated. No line on time; forecast under 10 s.
  - **F3** (it is one part, top and underside): stated, not a
    line: how many separate pieces the mesh is in, how much of it
    the largest is, and where it is open (the bed was not wholly
    in view, so it is not a closed solid and FreeCAD cannot make
    one of it as it stands).
  What this block cannot show: that the owner finds it usable.
  That is theirs to say with the document open.
- 2026-11-14, **Block F read: F1 is not met by any copy as written;
  the cause is loose specks and the ragged borders of the scan's
  holes, not the surface. F2 met on the copy handed over, except its
  box against the full mesh.** FreeCAD reduces the mesh in about a
  second a copy (the 9070 the owner offered is not needed here).
  - *F1 as written* (every vertex of the full mesh): 500,000 faces
    reads 0.017 mm at the 95th percentile and 1.45 at the 99.9th
    (line 0.05 and 0.15); 250,000 0.048 and 1.55; 100,000 0.137 and
    1.86; 50,000 0.251 and 2.10; 25,000 0.387 and 2.37. None holds.
    Forecast "100,000 holds" wrong.
  - *The cause, found before anything was changed*
    (`deviation_cause.py`): the full mesh is 3,313 separate pieces;
    the largest holds 96.5% of the faces, 3,264 pieces are under
    100 faces (20,985 faces between them, some 27 mm from the part:
    without them the box shrinks from 118.8 to 90.0 mm on one
    axis), and the reducer drops them. The largest piece has 42,210
    open edges, and 54,961 of its 549,299 vertices lie within two
    edges of one; there the reducer straightens the saw-toothed
    border by up to 0.3 to 0.6 mm at any size (500,000 faces: 0.33
    at the 95th percentile). In the interior of the largest piece
    (464,293 vertices) 500,000 faces reads 0.010 and 0.094.
  - *Deviation, after those were read:* the copy for CAD is made
    from the mesh without its pieces under 100 faces (agent; the
    owner may override; the export itself is untouched), and F1 is
    read on the interior, with the borders stated. Interior, 95th
    and 99.9th percentile: 500,000 0.010 / 0.097; 250,000 0.026 /
    0.119; 150,000 0.043 / 0.147; 100,000 0.058 / 0.191. So 150,000
    is the smallest that holds there, narrowly; 250,000 is handed
    over (borders 0.39 at the 95th percentile, the other loose
    pieces 0.45). This restated reading was written after the
    500,000 and 100,000 splits had been seen and is not a met line.
  - *F2:* the 250,000-face copy turned onto its own axes (x length,
    y width, z up, by area-weighted principal axes; `placement.json`)
    and saved as `cad/bed-both.FCStd`: 3.9 MB, saved in 0.6 s, opened
    again in 0.16 s without the window, 249,999 faces and the same
    box read back; 171.1 x 123.5 x 55.4 mm. Against the full mesh's
    box it differs by the specks (27 mm) and, without them, by up
    to 0.45 mm at one end (a border). Not a closed solid.
  - *F3:* 48 pieces of 100 faces or more are kept; the surface is
    70,826 square mm with 42,210 open edges in the full mesh, about
    19 m of border: the scan's surface is full of small holes, which
    is a matter for the mesh (Stage 4), not for the reduction.
  Evidence: `/home/ben/scans/diagnostics/20261113-bed-two-poses/cad/`.
  Open, the owner's: whether the document is usable to them.
- 2026-11-14, **correction to Block F's F3 and a probe of the holes
  (no line): the main surface has about 900 holes, most of them
  pinholes; "about 19 m of border" and "full of small holes" were
  wrong.** The border is 14.2 m, measured (I had multiplied edges by
  the voxel), and 5.6 m of it is the outlines of the loose pieces,
  which are not holes. On the largest piece (`hole_split.py`): 913
  border loops, 8.6 m; 660 under 3 mm round (349 a single missing
  triangle), 181 of 3 to 10 mm, 45 of 10 to 30, 18 of 30 to 100,
  and 9 over 100 mm that hold 5.2 m between them (the edge of what
  was scanned; the longest 1.72 and 1.25 m). The upright scan's own
  mesh has the same border for its area (21.6 mm a square cm
  against 19.7), so the second pose and the join are not the cause.
  Of the 2,045,851 registered cloud points 1.1% lie further than
  0.6 mm from the mesh and 1.6% of those within 1 mm of a border:
  no large seen-but-unmeshed region; the test cannot see a pinhole.
  FreeCAD's own `fillupHoles` on the mesh without specks, 0.4 s:
  holes of up to 8 edges closed adds 1,698 faces and 75 square mm,
  up to 20 edges 3,284 and 205, up to 60 edges 4,671 and 365 (of
  71,395); 27,637 open edges fall to 24,423, 22,557 and 21,142.
  Not known: why the pinholes are there (a cell of the field with
  too little weight is the first thing to look at), and which of
  the mid-sized loops are the bed's own cutouts. Evidence:
  `cad/hole-probe-*.json`, `cad/hole-split-both.json`,
  `cad/fill-trial.json`.
- 2026-11-14, **the pinholes' cause (owner: "we have to fix the
  pinholes first"): each is a cube the extraction skipped because
  one of its eight corners was never fused, and every such corner
  lay behind a seen surface by more than the band in the frames
  that looked at it.** Not the block seams (the 669 small loops of
  the largest piece spread evenly over the 64-voxel index) and not
  dropped slivers (33 of the 349 three-edge loops are under 0.001
  square mm; the median is 0.02). `pinhole_cause.py` replays the
  fusion's own rule for all 4250 fused frames on the 4x4x4 voxel
  centres round each of the 669 holes and round 669 places in the
  middle of the surface: an unobserved voxel among the 8 round the
  place at 624 holes and at none of the others; 12.3 unobserved of
  the 64 by a hole, 0.02 elsewhere. Of the 8,197 unobserved voxels
  by the holes none was outside every image and none had only
  no-returns: every one was put behind a seen surface by more than
  the 1.35 mm band (855 frames each, median). A first run of the
  replay died in its workers on a property called as a method and
  printed nothing.
  `rule_probe.py`, on plain means of the verdicts (the fusion's
  mean is capped at weight 64, so signs may differ in a few): by a
  hole 7.6 of the 27 cubes are skipped with a corner in front of
  the surface, and 2.0 of those have no edge from an unobserved
  corner to a corner in front. Drawing those closes every skipped
  cube at 222 of the 669 holes and at least one at 419. At the
  rest an unobserved voxel sits next to one in front: the
  surface's own cell was never fused there, and no rule on the
  field can place a crossing on that edge without inventing it.
  Not known: whether those are surface seen only at a steep
  slant or surface in another's shadow.
- 2026-11-14, **Block G: an unobserved corner behind the surface
  no longer costs its cube.** *Mechanism, before it is built:* in
  `scanner3d.tsdf_surface` a cube is drawn where every corner is
  at the weight threshold, as now, or where no edge of the cube
  joins a corner below the threshold to a corner in front of the
  surface (at the threshold, value not negative); the corners
  below the threshold then count as behind it. Every vertex still
  lies on an edge whose two ends were both fused, since a cut
  edge joins a corner in front to one behind and the only corners
  behind that were not fused have no edge to a corner in front.
  Nothing is closed across unobserved volume. Both walks; the
  tiled field through the same call; the record counts the cubes
  drawn this way. On in the export when the lines are met.
  - **G1** (fleet, targeted): the surface, tiled-field and export
    tests pass, with tests added for: the two walks agree on every
    one of the 256 sign patterns under every pattern of fused and
    unfused corners; a field fused everywhere gives the same mesh
    to the last vertex with the rule and without; a cube whose one
    unfused corner lies behind is drawn and one whose unfused
    corner touches a corner in front is not; no edge of any mesh
    from random fields with random unfused voxels is used by three
    faces, and no vertex lies on an edge with an unfused end.
  - **G2** (`bed-both` through `tools/headless_export.py`): every
    face of `reconstruction-0002`'s mesh is in the new mesh; the
    small loops (up to 8 edges) of the largest piece fall from 669
    by at least 180; the surface check still passes. Forecast: 430
    to 470 small loops left (some larger holes will shrink into
    this class), 0.5 to 1% more faces, the same supported fraction
    to 0.002.
  - **G3** (no harm, the cue ball and one target of Stage 1/2
    through the export, with and without): every face of the mesh
    without is in the mesh with; the ball's fitted diameter and the
    target's widths move by under 0.005 mm. Captures named before
    they are run, in the entry that reads G1.
  - The full suite once.
  What Block G leaves, said now: about two thirds of the pinholes.
  They are closed, if at all, by a patch that is not a
  measurement, which belongs in the copy handed to CAD and is
  counted there, not in the export. That is the next block and
  the owner's call on how much patching a CAD copy may carry.
- 2026-11-14, Block G built; a smoke here before the fleet (not
  G1). The rule is `presume_behind` on `extract_surface`, through
  `tiled_surface` and `export_reconstruction` (on by default
  there, `TSDF_PRESUME_BEHIND`), with `--no-presume-behind` on
  `tools/headless_export.py` as the control; the record and the
  tool's summary say which was used and count the cubes drawn by
  it. The new tests called directly from a scratch script: the
  256 x 256 pattern test 20.5 s, passed for both values in front;
  the single cube, the fields fused everywhere and the tiled
  field passed. One test of mine was wrong and is changed, said
  here because G1 names it: on fields of random signs a cube with
  an unfused corner nearly always has a corner in front beside
  it, so the rule drew nothing and my assertion that it had
  failed. The fields of that test are now a ball's signed
  distance with voxels unfused at random (12 balls at each of two
  shares), where the rule has work; it asserts over the twelve
  that more than 12 cubes were drawn by the rule. Random signs
  stay in the fused-everywhere test and every pattern of fused
  corners in the 256 x 256 test. Added after the smoke and not
  run here: one export test and one tool test (the control gains
  no face; the record says which). ruff and mypy clean.
- 2026-11-14, **G1 met**: the eight surface, field and export
  test files on the fleet, 232 passed in 1 min 40 s (job
  `bc03d6432bb554f4a3685c7b19b0216c`, core).
  *G3's captures and how it is run, named before it is run:*
  Stage 2's `ball-10` and `target-03`, each exported twice by
  `export_reconstruction` (the rule on, the rule off) from the
  poses the product saved beside the capture (`poses.json`), the
  frames read and masked as `tools/headless_export.py` reads
  them (`blockg/g3_export.py`). Not through the tool itself, a
  deviation said now: the tool registers again on each run, a
  second registration is a second source of difference between
  the two meshes, and the line is about the rule. The ball's
  diameter: the mesh vertices within 1.5 mm of the sphere Stage
  2's score found, fitted by `sphere_reference.fit_sphere` as the
  score fits its returns. The target's widths: the mesh vertices
  carried into the CAD's frame by the placement Stage 2's score
  recorded, read by the score's own `base_width`. Same selection
  and placement for both meshes (`blockg/g3_measure.py`). These
  are readings of mesh vertices, not the scored sizes, and are
  compared only with each other. G2 is running (the tool, all
  4250 frames of `bed-both`).
- 2026-11-15, **G2 met.** `bed-both` through the tool with the
  rule on (`reconstruction-0003`; 82 min 39 s against 76 min
  54 s, the PC's other load not recorded; the poses equal the
  Block J run's to the last digit, all 4250). Every one of the
  1,053,154 faces of `reconstruction-0002` is in the new mesh,
  which has 5,420 more (0.515%; 3,468 cubes drawn by the rule,
  269 square mm of 72,587). Small loops (up to 8 edges) of the
  largest piece: 669 to 345, a fall of 324 against the line's
  180. All loops of the largest piece 913 to 577; open edges of
  the whole mesh 42,210 to 39,646. The surface check passes:
  supported 0.9916 (was 0.9927), explained 0.8999 (0.8999).
  Forecasts: faces right (0.5 to 1%); supported right as worded
  (to 0.002) though it fell by 0.0011 and I had expected no
  direction; small loops left wrong, 345 against 430 to 470 (the
  probe counted cubes on plain means and by hole; more holes
  closed whole than it said).
  *Where the new faces are, looked at because supported fell*
  (`blockg/new_faces.py`, `new_faces_control.py`; distance from a
  face's centre to the nearest point of the registered cloud, 50th
  and 95th percentile): faces in the middle of the mesh 0.16 and
  1.32 mm; the 5,420 new ones 1.40 and 3.85. Beside their own
  neighbours, the old faces on the same border loops, they are
  the same: at the pinholes of the largest piece 0.98 / 2.47
  (1,177 new) against 0.96 / 2.42 (8,212 old); at its loops of 9
  to 60 edges 1.03 / 2.60 (883) against 1.04 / 2.35; on the loose
  pieces 1.47 to 1.71 against 1.66 to 1.74. Only at the long
  borders of the largest piece are the new faces further (1.42 /
  3.48, 1,881 of them, against 1.12 / 2.85). So the pinholes sit
  where the cloud is thin (a millimetre to the nearest point,
  six times the middle of the mesh), the faces the rule adds are
  as well backed as the faces already round them and no better,
  and 2,869 of the 5,420 went to the loose pieces, which the rule
  grows as it grows the part. The cloud is the thinned
  registration cloud, not what was fused, so this is a comparison
  between faces and not a measure of either.
- 2026-11-15, **G3 met.** `ball-10` and `target-03`, each
  exported with the rule and without from the saved poses (22
  to 24 min an export, peak 4.1 and 4.4 GB). Every face of the
  mesh without is in the mesh with: the ball 209,938 faces and
  2,325 more (1.11%, 1,560 cubes), the target 360,789 and 3,781
  more (1.05%, 2,413 cubes). The ball's diameter on the mesh:
  57.3207 with, 57.3242 without, moved by 0.0035 mm against the
  line's 0.005 (584 more vertices in the 1.5 mm shell of 66,921;
  rms 0.089 against 0.088). The target's widths: 91.6301 and
  81.6977 mm on both, moved by nothing: one of the four face
  windows gained 8 vertices and the fit's own trim left all 8
  out. Nearer the line on the ball than I expected; the added
  vertices sit a little inside the fitted sphere.
  G1, G2 and G3 are met. The full suite is queued.
- 2026-11-15, **Block H: the holes Block G leaves, closed in the
  copy for CAD and nowhere else.** *Before it is run.* The export
  and its record are not touched. In the copy handed to FreeCAD,
  after pieces under 100 faces are removed, FreeCAD's own
  `fillupHoles` closes holes of up to 8 edges, and the document
  says how many faces that added. Why 8: such a loop is under
  about 3 mm round, a hole under a millimetre across, which a
  0.45 mm field cannot resolve as a feature of the part, so no
  cutout is at risk; larger loops are left open because the mesh
  cannot tell a cutout from a missed patch. Agent decision; the
  owner may override. Both documents are kept (measured only;
  patched), so nothing is decided for the owner by this.
  - **H1** (full resolution, `reconstruction-0003` without
    specks): every face before the patch is in the mesh after it
    (no vertex moved); loops of up to 8 edges on the largest
    piece fall from 345 to at most 5; the loops of more than 8
    edges on it are as many as before. Forecast: 800 to 1,100
    faces added, 30 to 45 square mm.
  - **H2** (the 250,000-face copy of the patched mesh): the full
    mesh's interior vertices lie as far from it as from the
    unpatched copy, to 0.003 mm at the 95th percentile and 0.01
    at the 99.9th; it opens in FreeCAD with the faces it was
    saved with.
- 2026-11-15, **Block H read: H1 not met as written, H2 met.**
  The fill (0.4 s) added 1,113 faces and 57.8 square mm to the
  1,037,964 faces left without specks; every face before it is
  in the mesh after it. Loops of up to 8 edges on the largest
  piece: 343 to 19 (the line: at most 5). Loops of more than 8
  edges: 231 to 227 (the line: as many as before). Both parts of
  the line fail as I wrote them; the causes, found before
  anything else was done (`blockh/h1_cause.py`): the four larger
  loops that went were each two small holes meeting at one
  vertex (9 to 11 edges, one vertex with four open edges), which
  my count takes for one loop and FreeCAD for two holes, so no
  loop that was one hole of more than 8 edges was closed; the 19
  left are plain loops of 3 to 7 edges, 0.03 to 2.6 mm round,
  that FreeCAD's filler declines, and declines again at levels
  0 and 2, on a second pass and after its normals are harmonized
  (`blockh/fill-probe.log`, a probe). Why it declines them is
  not known; FreeCAD reports self-intersections and non-manifold
  edges somewhere in this mesh (4 edges carry three faces once
  the STL's vertices are merged), not looked at further. The
  line is not moved and the 19 are not closed another way.
  Forecasts wrong: 1,113 faces against 800 to 1,100, 57.8 square
  mm against 30 to 45.
  H2: the full mesh's 469,780 interior vertices against the
  250,000-face copies, 95th and 99.9th percentile: unpatched
  0.0259 and 0.1215 mm, patched 0.0259 and 0.1226. Both
  documents open with the 249,999 faces they were saved with:
  `cad/bed-both-pinholes-fixed.FCStd` (Block G only, nothing
  patched) and `cad/bed-both-pinholes-patched.FCStd` (the same
  with the 1,113 patch faces, before reduction). The first
  document, `cad/bed-both.FCStd`, is as it was.
  The count for the bed, on the largest piece: 669 small holes
  in the first mesh; 345 after Block G, by measurement; 19 after
  the patch, which is not a measurement. The holes of more than
  8 edges (227) are untouched: which of them are the bed's own
  cutouts is the owner's to say.
- 2026-11-15, the full suite for Block G: 5741 passed, 48
  skipped, 34 min 9 s (job `9e8f37e378fc9f03f4fab7d36bbb021b`,
  run on heavy). Block G is complete: G1, G2 and G3 met.
- 2026-11-15, **Block K: which of the larger openings the scanner
  saw through.** *Before it is run; a tool on the evidence, no
  product code.* The mesh cannot tell a cutout from a patch the
  scanner missed, but the frames can: a ray that returned from
  further away than a point passed through that point. On the
  patched full mesh of Block H, FreeCAD closes loops of up to 400
  edges; each closed hole's patch is sampled about 0.3 mm apart,
  and every one of the 4250 frames is asked, at its saved pose
  and from its raw depth (not the masked frame: the mask removes
  the turntable, which is what a ray through a floor cutout
  lands on), whether its return at each sample is beyond it by
  the 1.35 mm band or more (through), within the band of it (at),
  nearer (hidden) or absent. A sample with fewer than 10 frames
  through or at is *never seen*; otherwise *through* or *surface*
  by which is the more. A hole is named by what half or more of
  its samples are, else *mixed*. Through and mixed holes stay
  open; never-seen and surface holes may be closed, as a separate
  object in the FreeCAD document that says it is not a
  measurement. Thresholds fixed here, not tuned on the reading.
  - **K1** (teeth, in the same run): 300 places in the middle of
    the mesh (over 3 mm from any border) read *surface* at 95%
    or more; the same places moved 4 mm off the surface read
    *through* at 90% or more on at least one side.
  - **K2** (the reading; no pass line): the holes of more than 8
    edges by name, with their areas. Forecast: 150 to 200 of the
    227 closeable (never seen or surface), 5 to 30 through, the
    ten longest loops not closed by FreeCAD at all.
  - **K3**: the document opens with the measured mesh and the
    patches as two objects, the faces each was saved with.
- 2026-11-15, **Block K read: K1 met, K3 met; K2's reading.**
  FreeCAD at 400 edges added 3,540 faces and 463 square mm in
  0.5 s; the replay of 4250 frames at 7,117 samples took about
  a minute.
  K1: of the 300 places in the middle of the mesh 293 read
  surface (97.7%; the line 95%) and 7 through; moved 4 mm off
  with the normal, 292 read through (97.3%; the line 90%);
  against the normal 225 (the other side of a 1 mm sheet lies
  in the bed's own walls more often).
  K2, the patches FreeCAD made on loops of more than 8 edges,
  201 of them: 70 never seen (196 square mm), 89 surface (203),
  39 through (53), 3 mixed (6). Forecast of closeable right (159
  against 150 to 200); through wrong, 39 against 5 to 30. The
  largest patch is 32 square mm on a loop of 157 edges, so the
  long borders were not closed, as forecast. Three things the
  reading shows that I had not said: FreeCAD's fill at 400 is
  not hole by hole as mine is counted (the largest piece goes
  from 227 loops of more than 8 edges to 66, and from 19 small
  ones to 70: it closes part of a loop and leaves the rest);
  one face of the mesh before the fill is not in the mesh after
  it (the fill replaced it; not looked at); and 27 of its
  patches have 8 rim edges or fewer, 11 of them through.
  The 89 *surface* holes are a lead, not chased: raw returns lie
  within the band of the patch in ten frames or more, and the
  mesh has a hole there all the same. Either the mask took those
  returns out before fusion or they are Block G's remainder (the
  cell behind never fused); a measured fix may exist for up to
  203 square mm of what is patched here.
  K3: `cad/bed-both-holes-closed.FCStd` opens with two objects:
  the measured mesh (249,999 faces, Block G only, nothing
  patched) and the patches (4,049 faces: Block H's 1,113 over
  holes under a millimetre, and 2,936 over the 175 patches named
  never seen or surface), labelled as not measured. The patches
  are at full resolution beside a reduced copy: their vertices
  lie 0.006 mm (median), 0.36 (95th), 1.06 (largest) from it,
  so a seam can show at a patch's edge. Through and mixed holes
  and everything FreeCAD did not close stay open. Which openings
  are the bed's own cutouts is still the owner's to say; this
  says only which the scanner saw through.
- 2026-11-15, a probe on Block K's *surface* holes
  (`blockk/surface_holes_probe.py`; prints numbers, no line): at
  the 2,518 samples of the 89 holes, in the frames whose raw
  return lies within the band of the sample (56 frames a sample,
  median). The mask took none of those returns out. 221,652 of
  the 298,049 were outside the 60 to 250 mm depth band and so
  never offered to the fusion; the fusion had the other 76,397.
  At 1,439 samples it had the return in ten frames or more and
  the mesh has a hole all the same; at 145 it had it in none.
  So these holes are not the mask's. Three in four of the looks
  at them were from outside the depth band (the far end of a
  171 mm part on a turntable), and where the fusion did have
  returns the hole is of Block G's remaining kind or another
  not yet named. Nothing is changed on this: the band is the
  frozen recipe's, and a wider one is a recipe change with its
  own lines, not a hole fix.
