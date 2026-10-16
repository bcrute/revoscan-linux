# Offline reconstruction: registration, gates and fusion

This document consolidates turntable-registration.md, reconstruction-readiness.md, quality-harness.md, support-plane.md and depth-plausibility.md (now under docs/archive/) with the registration findings of the 2026-09-03 to 2026-09-24 sessions.
Live tracking, scanning in pieces and the joint refinement stage are covered in docs/tracking.md; per-frame depth and the completion studies are in docs/depth-processing.md.

## What happens when a capture is reconstructed

`scanner3d reconstruct`, the desktop window's Reconstruct and `tools/target_gate.py` all run the same sequence over a saved capture. Nothing in it opens the device.

| Stage | Module | What it decides |
| --- | --- | --- |
| Read the capture | `scanner3d.capture_sequence`, `scanner3d.pieces` | which frames are offered, where the capture was repositioned (bridges) or split into pieces, and whether a tracking loss ends it |
| Prepare each frame | `scanner3d.preparation` | deproject under the metric correction, clip to the depth band, thin to 2200 points, reject speckle, try the support-plane filter |
| Register | `scanner3d.turntable`, else `scanner3d.pipeline` | one axis and one rate if the frames prove a turn; otherwise a frame-by-frame chain with a pose graph and a joint refinement |
| Check coherence | `scanner3d.coherence` | whether frames one image period apart land on each other under the poses, judged from the images alone |
| Readiness | `scanner3d.reconstruction_readiness` | tracking, pose diversity, coverage and, after fusion, surface agreement; a failure refuses the export and leaves nothing on disk |
| Fuse and export | `scanner3d.tsdf`, `scanner3d.tsdf_surface`, `scanner3d.reconstruction_export` | a TSDF at a budget-derived voxel, a registered cloud and a mesh, one record saying what was done |

The order of the registration choice, from `cli.py`: a capture scanned in pieces is registered piece by piece and joined by evidence; a capture with recorded bridges is registered frame by frame through them; otherwise the turntable model is tried first and the chain is the fallback when the frames do not repeat (`--no-turntable` forces the chain). The turntable model takes no bridges, because one axis cannot describe a reposition.

Two numbers thread through every stage and are worth holding onto. The image period of a turntable sweep (126 to 127 frames on the 190-frame 2026-09 captures, 253.5 on the 405-frame bracket) is ground truth that needs no CAD: frames one period apart have the same depth image, so their poses must coincide. And the owner's tolerance for a dimension is 0.2 mm plus 0.3% (set 2026-09-16), which is 0.475 mm on the platform's 91.77 mm width and 0.445 mm on its 81.74 mm width.

## Preparation and the depth band

`scanner3d.preparation.prepare_frame` is the one path from a raw depth frame to a registration cloud, used by the window's capture, the tentative relocalization recovery, Reconstruct and `scanner3d reconstruct`. Its order is fixed and recorded on every result:

```
deproject -> depth clip -> deterministic thinning -> speckle filtering -> support-plane filtering
```

The deprojection is the pinhole arithmetic of `scanner3d.depth_metric` under the cue-ball metric correction of 2026-09-11 (`--no-metric-correction` is the control; see docs/depth-processing.md). The clip is `DEPTH_CLIP_NEAR` to `DEPTH_CLIP_FAR`, 60 to 300 mm, unless the capture states a `DepthBand`; the thinning keeps `RECONSTRUCT_POINTS`, 2200, per frame. A frame that caught nothing stops after the thinning and its record says the two filters were not run, which is a different fact from their having run and removed nothing.

The band exists because of what the clip let in. On 2026-09-02 and 2026-09-03 the room behind the turntable (a bottle, a cylinder, and the fringe-order phantoms described in docs/depth-processing.md) sat inside the 300 mm clip and was a second rigid body in every frame. The chain registered the object as a smear (next section). Re-registering `20260903-142612` with the clip patched to 130 to 275 mm made it consistent: step 2.85 degrees, poses one period apart within 1.1 degrees and 6 mm (p90), frame k+127 projected into frame k 99% within 1.5 mm, camera orbit a circle of radius 215 mm with 0.28 mm residual. That became `DepthBand`, `--depth-band NEAR FAR`, `[registration] depth_band` in the config file, the "keep depths ... to ... mm" spin boxes in the window's technical bar, and `scanner3d config --set-depth-band`.

The band is a downstream guard and not a lever. On 2026-09-04, with a matte cloth behind the subject (`20260904-020845`), the default 60 to 300 clip registered coherently and gave the best chain result to date, while the same frames clipped to 130 to 275, 130 to 330 or 60 to 275 were incoherent (2 to 7% agreement at frames 0 and 127, 20 to 32 mm off), all reporting held-out closure of 0.5 to 0.8 degrees. The same evening the white model (`20260904-182029`) was incoherent at the default band (4%, 13 mm), at 130 to 275 (2%, 15.5 mm) and at 100 to 260 (6%, 8 mm). The rule since then: do not spend runs on bands for a turntable capture that fails coherence; the registration itself was the fault, and the turntable model is the fix.

### The support-plane filter

`scanner3d.support_plane.suppress_support_plane` fits one plane per frame from that frame's own geometry and removes only the narrow band of points lying in it. It assumes no "up", crops no box, fills nothing and never touches the frames on disk. A fitted plane is acted on only when every gate agrees it is a surrounding support surface:

| Gate | Rejects |
| --- | --- |
| inlier count and fraction | a plane through a handful of points |
| two-dimensional spread across the frame | a compact planar face inside a bigger scene |
| footprint reaching beyond the geometry standing on it | the lid of a box |
| enough non-plane geometry left over | a frame pointed at a panel, whose one plane is the object |
| that geometry predominantly on one side | a plane cutting through the object |
| enough kept, bounded removal | a frame that is almost entirely bed |

Losing a bed costs one frame that still has its bed in it; removing a body panel costs the scan, so the filter withdraws on ambiguity. Because the fused mesh is built from the full-resolution frames and not from the decimated clouds, the same plane and band are masked out of an in-memory copy of each frame the filter applied to before fusion; a frame it withdrew on is fused exactly as captured. The reconstruction record carries one block per artifact (`registered_cloud` and `full_resolution_fusion`) so neither's counts can be read into the other's file.

Measured on real captures, the filter has never applied: to none of the 176 frames of the hand-carried `20260828-105933`, and to none of 8 frames sampled from the 190-frame turntable sweep `20260901-201341` (refusals: `off-plane-geometry-on-both-sides` 3, `too-few-inliers` 3, `spread-too-narrow` 2). The both-sides refusal is most likely the filter working, since the target's own base top is the dominant plane in those frames, with the turntable below it and the ramp above. On 2026-09-11 the search was found fragile (a 0.4% rescale from the metric correction flipped a rendered bed from found to missed on 1 of 7 and then 4 of 7 thinning budgets) and was rebuilt as a coarse-to-fine, density-placed window (policy version 2); over 96 runs on the 24 fixture frames the winning candidate's population grew in 92 and the refusals moved from `too-few-inliers` (40 to 11) to `off-plane-geometry-on-both-sides` (25 to 60). It still applies to none. No gate was loosened, and loosening them is the wrong repair.

The consequence stands: every downstream consumer runs on clouds that still contain the turntable and the room. On `20260901-201341` the fused cloud held 405,310 points, of which the 92 x 82 x 56 mm target is a small minority, and a connected-component search at 4 mm cells returned one component of 404,379 points spanning 385 mm. That is why the coverage gate is outvoted by scenery (docs/archive/coverage-and-subject.md) and why the CAD gate queries from the reference side.

## The chain pipeline

`scanner3d.pipeline.reconstruct_sweep` registers a sweep frame by frame. Each frame is placed by the live tracker's own policy (the identical thinned clouds the tracker's adjacent candidate would use) against the previous placed frame, a keyframe or the accepted model; revisits are then detected geometrically, with no assumption of a turntable or an angular step, and a robust pose graph pulls the chain toward them. Point-to-plane is the default matcher: on a real capture point-to-point drifted 14.4 degrees per lap where point-to-plane drifted 2.6.

The number it reports is held-out closure error: half of the verified revisit constraints are withheld from the optimisation and used only to score it. That is a stronger claim than self-consistency, and the module's own docstring records why it was chosen: a two-lap capture of the truck bed had per-pair rmse 0.65, 100% overlap and self-agreement residuals of 2 to 3, and was wrong by 65 degrees after one lap and 139 after two. It is still not accuracy. A depth-scale error closes perfectly and is uniformly the wrong size, and the turntable failures below passed it.

Since 2026-09-24 a frame the tracker refuses is dropped, recorded with the tracker's refusal and never integrated, and the following frames are still offered; the sweep is refused only when fewer than `MIN_PLACED_FRAMES` (3) can be placed. The owner's rule: "if we can't place it, then just throw it out". On `20260828-105933` frame 34 (references 5.9 mm apart) used to refuse the whole sweep; the chain now places 129 of 176 frames and drops 47, 17 scattered through it and the last 30 after the scanner lost the scene. The earlier readiness replay of the same capture recorded the older behaviour (frame 8 refused outright, three references disagreeing by 6.850 against a 5.200 gate; at stride 4 frame 1 refused for a 32.441 adjacent jump against 15.600).

The last stage of the chain is the joint refinement (`scanner3d.joint_refinement`, on by default, `--no-joint-refinement` to skip): every pose solved together from point-to-plane residuals over neighbour pairs one to three apart and revisit pairs, four passes with the revisits re-chosen between them, adopted only when revisit pairs withheld from every pass agree better and the solve has settled. Its validation used the turntable registration of `20260907-001402` as truth: the live tracker's poses sat 12.9 mm (median), 30.1 (p90) and 41.5 (worst) from it; the product stage brought that to 0.22, 0.33 and 1.26 mm, with the held-out score moving from 0.119 to 0.048 mm. The held-out check measures agreement and not accuracy: it scored runs that left a block of frames 0.84 mm and 3.5 mm off as improvements, which is why the stage runs four passes and a settle rule rather than trusting the check. docs/tracking.md has the stage in full, the hand-held results and the pieces mechanism.

## The turntable model

`scanner3d.turntable` registers a full turn as what it is: one rigid object turned about one fixed axis by an angle that grows with time. Five unknowns for the whole sweep where the chain has six per frame and only the frames' overlap to tie them together.

### Why

On 2026-09-04 a white model on the turntable (one large inclined face, a row of fine columns with slots between them, small discs on the plate) registered as a smear with the chain at every depth band, and a second sweep of it at a finer step did the same. The chain's total rotation was right (363 degrees per period, so not the 2026-09-03 under-rotation); its camera positions wandered off their circle, radius 211 to 224 mm (p10 to p90) against a true constant, orbit residual median 3.1 and p90 7.2 mm, out-of-plane RMS 9 mm where the coherent 2026-09-03 sweep read 0.28. Sixty revisits were verified, 30 used, 2 rejected: closures existed and did not hold the chain on the circle. The app's own run recorded the incoherent statement in the project file and still exported a 298k-point cloud and a 47.7k-vertex mesh, and fusing a smear erases exactly the thin walls and slots the operator was missing. The CAD target had registered coherently the same day at the default band and incoherently at every other. Single frames of both objects constrain a rigid motion equally weakly sideways (the weakest eigenvalue of the point-to-plane information matrix is a translation across the image, one thirtieth of the strongest), so the difference was not the frames but luck.

### The estimators

Each unknown comes from the measurement that determines it best, taken directly, because a residual minimisation cannot see two of them.

| Unknown | From | Why there |
| --- | --- | --- |
| axis direction | the rotation axes of direct point-to-plane alignments between frames 60 degrees apart (`PAIR_DEGREES`), every second frame, weighted by angle, the farthest fifth trimmed | a 2.8-degree step carries its rotation error straight into the axis direction; 60 degrees divides it by twenty and the frames still overlap by two thirds. Wider pairs get worse as overlap shrinks: 119 degrees apart the axes scatter by 3.7 degrees |
| centre | the same alignments: a rotation R about c has translation t = (I - R) c, solved in the plane across the axis by 2 by 2 normal equations | well conditioned at 60 degrees and hopeless at 2.8 |
| rate | frames one revolution apart, found by time: the rotation left between them after the model's own prediction is the rate error over a whole turn | the true period is fractional (126.68 frames, not 127) and nothing else measures it |
| seed | a chain of adjacent alignments over a quarter turn; the circle through its camera positions | the axis to half a degree and the centre to a few millimetres, which is all the estimators need to find their correspondences |

Rounds repeat until the centre moves less than `CONVERGED_MM` (0.5 mm), at most `MAX_ROUNDS` (8); a seed 13 mm off settles in three or four. After the first round the rate stays the period pairs' rather than being re-estimated from the 60-degree pairs, whose angles run a third of a percent low. The period pairs are found by time: for each frame the one nearest tau + 360/|rate|, and the discrepancy between the fitted and predicted transforms gives the signed leftover. An earlier residual test for the rate was insensitive at the 700-point density of the seed clouds.

### What the axis and centre must be, measured

The CAD gate amplifies an axis error about sixfold into face non-orthogonality (a 20 mm face smeared by a 100 mm lever), so it is a sharp instrument for the axis. Fits of the 2026-09-04 CAD capture, differing only in how the axis and centre were found:

| Axis and centre from | Axis off by | Centre off by | RMS | Orthogonality worst |
| --- | --- | --- | --- | --- |
| the chain's own 190-pose orbit, then a free residual fit | reference | reference | 0.61 mm | 0.87 deg, pass |
| a quarter-turn chain of adjacent alignments | 0.55 deg | 3.6 mm | 1.11 mm | 3.1 deg, fail |
| a full-turn chain, plain or loop-closed | 0.6 to 0.7 deg | 3.2 mm | 1.11 mm | 3.4 to 3.5 deg, fail |
| the turntable disc's mean normal | 0.80 deg | 1.8 mm | 1.06 mm | 2.9 deg, fail |
| the 60-degree pairs' axis, centre from residual fitting | 0.20 deg | 3.0 mm | 1.11 mm | 3.5 deg, fail |
| a centre 1.85 mm off, axis 0.22 deg off | 0.22 deg | 1.85 mm | 1.11 mm | 2.0 deg, pass |
| the direct estimators above | 0.09 deg | 0.6 mm | 0.50 mm | 0.75 deg, pass |

So the axis must be right to about two tenths of a degree and the centre to about half a millimetre. The frames' own residuals cannot see one of the two tilt directions at all (flat for two degrees at a quarter turn, because a 2 mm systematic floor between views 90 degrees apart swamps it), which is why a free five-parameter fit keeps whatever axis it was seeded with, and why the disc's normal, which precesses by a degree around the turn and is seen at one incidence, is not good enough either.

### Angles from time, and why time is not enough

The window's held spacing changes the interval between kept frames mid-capture, so a frame's index is no measure of its angle: the operator's capture had frames two to six deliveries apart. The model takes each frame's angle from its delivery time, in median intervals, whenever the times say the spacing varied. The times come from the project file's `frame_times_s`, recorded at capture end, and for older captures from the frame files' modification times (`scanner3d.project.capture_frame_times`); copying a capture without preserving file times loses the second source.

Delivery time is not exposure time. Measured on 2026-09-24 from a cue ball orbiting on the turntable (`balls-20ms-a`, 830 frames, 121.4 s per turn, `ball_axis.py` giving the axis and each frame's angle with no alignment at all): the host receives frames in pairs 53 ms and 386 ms apart, but the ball's orbit says they were captured about 283 and 159 ms apart, a fixed parity offset of about 0.185 degrees at 3 degrees per second. Angles from delivery times are therefore off by plus or minus 0.34 degrees on alternate frames, and the platter's own speed wobbles by about 0.43 degrees once per turn. The kernel's V4L2 buffer timestamps pair the same way, so no timestamp source fixes it. Widths are first-order insensitive to angle errors (measured angles moved the first 20 ms turn's widths by under 0.006 mm); sizes of curved objects and thin features are not, since a degree of angle error is about a millimetre of tangential smear at 60 mm radius.

### The refinement stage: every frame's angle, and the centre

The estimators leave two things wrong, both measured on 2026-09-24 (evidence `/home/ben/scans/diagnostics/20260924-axis-and-width/`, write-up docs/archive/platform-width-20260924.md).

The centre. On a synthetic sweep with exact truth (a 92 x 82 x 6 mm base with three blocks, rendered through the factory pinhole at the real captures' geometry: 23.6 degrees down, 253.5 frames per turn, 405 frames, 0.03 mm depth noise) the model had the axis to 0.026 degrees and the rate to 0.006%, but its centre sat 0.24 to 0.28 mm off the true axis, even when forced to converge (`CONVERGED_MM` 0.02, up to 15 rounds). Fused under the model's poses the base came out 0.384 and 0.349 mm narrow; under the true poses it is exact to 0.0004. A centre displaced toward or away from the camera erodes every width by twice itself, and the same bias read as widths 0.485 and 0.380 mm short of the calipers on the 2026-09-10 platform capture. With the biased centre, frames a quarter turn apart disagree by 0.24 mm on perfect data, which is most of the "0.4 mm quarter-turn floor" earlier attributed to the sensor. The estimator's fixed point is biased (6-DOF trimmed point-to-plane pairs, keep fraction 0.6, then (I - R) c = t), not only its early stop.

The angles, as above.

So once the rounds are done, `_refine` keeps the model's axis and measures the rest from the frames, in two steps:

1. `_angle_graph`: every frame's angle from one-parameter point-to-plane alignments about the fixed axis between frames 3, 8, 20, 45 and 60 degrees apart (`ANGLE_LAGS_DEGREES`) and one turn apart, solved as a one-dimensional graph in least squares with frame 0 held, weighted by each pair's information and then reweighted by the graph's own residuals. A pair with less than a twentieth of the median information (a disc or a sphere seen alone) is left out.
2. `_joint`: every angle and the centre's two components across the axis together, by Gauss-Newton on the residuals n . (R (p - c) + c - q) over pairs 3, 8, 20, 45, 60 and 90 degrees apart (every second frame) and one turn apart, correspondence gates narrowing from 2 to 0.8 mm, Huber weights, target normals only where the neighbourhood is flat.

| | Model | Refined |
| --- | --- | --- |
| synthetic sweep, base widths against the truth | -0.384 / -0.349 mm | +0.003 / +0.004 mm |
| 2026-09-10 capture, base widths against the calipers: 20 ms, first turn | -0.485 / -0.380 mm | +0.136 / +0.241 mm |
| the same, 10 ms turn | -0.873 / -0.781 mm | +0.095 / +0.181 mm |
| the same, 20 ms, last turn | -0.534 / -0.442 mm | +0.148 / +0.231 mm |

On the synthetic sweep the joint solve ends at 0.050 mm weighted RMS. On the 2026-09-10 capture the centre moved 0.37 mm, 0.36 of it away from the camera, and both widths grew by 0.62 mm. The three turns are one stream and not independent acquisitions; they are scored by the unchanged 2026-09-09 mid-height scorer with the metric correction applied, and the CAD gate's RMS improved on every turn (0.440 to 0.413, 0.467 to 0.427, 0.453 to 0.441 mm in the script; 0.416, 0.407 and 0.432 mm from the product's poses). The factory-deprojection control on the first turn gives -0.114 / +0.010 mm under the joint solve, so the platform sits on its calipers without the metric correction and 0.14 to 0.24 mm over them with it; the correction was derived from the cue ball and the two objects disagree by 0.3 to 0.4% on scale (open problems).

Both steps also pair every frame with its neighbour, and that was a fix found in the port. At about 254 frames per turn every lag above rounds to an even number of frames (2, 6, 14, 32, 42, 64, and 254 for a turn); pairs start at every second frame, so without the neighbour the odd frames formed a graph of their own and an offset common to all of them was never measured. Paired delivery times put exactly that offset there: on the synthetic sweep the odd frames stayed 0.87 degrees off; with the one-frame lag, which `_index_lags` always includes, every frame lands within 0.038 degrees RMS of the truth. Frames some capture's pairs still leave unjoined to frame 0 are counted (`unanchored_frames`) and named.

Since 2026-10-15 the joint solve also judges itself and says what the frames could not tell it (review items 3, 5 and 11 of code-review-20261015.md; the arithmetic is unchanged where nothing is held). It takes at most one Gauss-Newton step per gate and records how it ended: `converged` when a step at the last gate moved no angle by more than 1e-4 degrees and the centre by no more than 1e-3 mm (on the synthetic sweeps every step is six to eight times smaller than the one before, so the residual, flat from the third step, is not the test); `cap` when every step was taken and the last was still above those limits; `diverged` when the weighted residual rose twice running or an update was not finite, in which case the best iterate seen is kept, and the model comes back unrefined if that is the start. Early stopping exists but is off (`JOINT_EARLY_STOP`), so the solve still takes all eight steps. A frame whose matched surfaces barely move under a turn about the axis (sensitivity, the lever-weighted RMS cosine of normal against motion, under 0.15; it is 0 for a ball or a cylinder standing on the axis and 0.54 to 0.57 on the real fixture), or that is in no pair that kept points inside the gate, is held at its prior angle and named; the centre is held on the same floor; directions of the normal matrix under 1e-8 of its largest eigenvalue, which the pairs do not determine, take no step. When more than half the frames are held the subject is a surface of revolution, the angle graph measured noise, and the model's own angles stand while the centre is refined alone (`angles_refined` false); when nothing can be measured (an empty turntable) the model is returned unchanged with the reason. The pair set is the one the stage always used, now built once and deduplicated, and the record counts the frames resting on exactly one pair (at about 254 frames per turn, every odd frame) and those in none. The record carries `joint_outcome`, the kept step, the final angle and centre updates, the initial and final weighted residuals, `observable` with its reason, and the held, unpaired and single-pair frame counts; the statement says converged, did NOT converge, DIVERGED, held, or angles NOT refined. `as_reconstruction().converged` still reflects the model rounds only; whether `cap` or `diverged` should flip it is an open policy question.

The stage runs on numpy and scipy. On the pure-python backend, without either library, or with `register_turntable(..., refine=False)`, it is skipped, the poses stay the model's rate x tau about its own centre, and the statement says "NOT refined" and why. Otherwise the statement and the record (`refinement` in the registration dictionary) carry the centre's move resolved toward the camera and across its line of sight, the angles' RMS and largest change from rate x tau, and the joint solve's weighted RMS and iterations. The agreement report is computed on the refined poses.

### Agreement report, cost and limits

The module's own report card is point-to-plane agreement between frames at several lags (neighbours, a quarter turn, one turn), point-to-plane rather than point-to-point because at the clouds' sampling density the nearest point on a perfectly registered surface is a millimetre away. It is weak at 90 degrees: after refinement it reads 0.17 / 0.12 / 0.18 mm at 60 degrees and 0.27 / 0.60 / 0.40 mm at 90 on the three 2026-09-10 turns, because it thins each frame to 700 points and gates at 6 mm, and at 44% overlap points on surfaces only one frame sees find partners on the wrong surface. A denser measure on the same pairs (flat normals only, 2 mm gate) reads 0.078 mm. The 90-degree number is not a registration measure as it stands.

Cost: about 85 dense alignments per round on a 190-frame sweep, three or four rounds, plus the seed chain, 40 to 70 seconds on numpy or scipy; the refinement adds about 35 seconds on the 405-frame synthetic sweep (23 for the angle graph, 12 for the joint solve) against 63 to 74 for the seed and rounds.

It does nothing for a hand-held sweep (no axis), nothing for a partial turn (the frames must repeat for the model to be attempted; a sweep that stops short is registered frame by frame, as the 2026-09-11 ball-pair captures were), nothing for a capture in pieces or with bridges, and nothing about the sensor's own systematic errors between viewpoints.

## The coherence check

`scanner3d.coherence` exists because every score the pipeline reported on 2026-09-02 said the sweep was fine (smooth trajectory, converged loop closure, held-out closure 1.3 degrees, target gate 1.1 mm) while frames one revolution apart, whose depth images are identical to 0.15 mm median, had poses that disagreed by up to 24 cm. It judges the registration from the images alone:

1. `image_period`: the lag at which a frame's depth image best matches a later one, by median absolute depth difference over co-valid pixels (stride 8, at least 200 co-valid pixels). On a turntable that lag is one revolution and the match is better than the frame's own neighbour. A sweep that never comes back has no such lag and reports None: the check does not apply, which is a different fact from passing.
2. `period_agreement`: carry the revisit frame's points through its pose and back through the sampled frame's pose, project them, and compare with the depth the sampled frame recorded there. The share within `DEFAULT_TOLERANCE` (1.5 mm) is the agreement; a consistent registration reads 90 to 99% and a bent one 17 to 47%, so `DEFAULT_REQUIRED_AGREEMENT` is 0.75, and the weakest sampled pair is the verdict because one bent stretch is enough to smear the model.
3. `camera_orbit`: a circle fitted to the pose translations (at least 12 poses). A consistent turntable registration puts the camera centres on a circle about the spindle, and its normal and centre seed a placement search without a support plane or a CAD.

`check_coherence` samples 25 image positions (`COHERENCE_IMAGE_SAMPLES`) and projects every credible actual image match. The cheaper five-sample period finder plus four median-lag projections falsely passed a real 2,359-frame trajectory whose actual revisits agreed by only 31%, which is why the gate samples more widely than the period finder. The CLI reports the statement, the project file records it, and `tools/target_gate.py` refuses an incoherent sweep. On a turntable-model registration frames one period apart agree by construction, so there the check only confirms the rate.

## The readiness gates

`scanner3d.reconstruction_readiness` refuses a reconstruction that fails any of four gates, at every entry point (the window's Reconstruct, `scanner3d reconstruct`, and `export_reconstruction` itself), and a refusal leaves nothing on disk. It exists because three failures have the same shape as the 2026-08-28 capture that wrote frames for two minutes after tracking had stopped placing any: a result that looks exactly like a result.

| Gate | Reason code | Catches | Blind to |
| --- | --- | --- | --- |
| Tracking | `tracking_lost`, `tracking_loss_record_unusable` | a capture whose durable loss is followed by frames nothing places, reached through the direct API | a capture that lost tracking and never recorded it |
| Pose diversity | `pose_viewpoints_insufficient`, `pose_excursion_insufficient`, `pose_motion_below_noise` | identical, near-stationary, and stuck or repeated trajectories | a pose the registration got wrong and was confident about |
| Coverage | `coverage_unsupported` | occupied surface seen once, or only from one direction | anything missed entirely; unseen volume is not counted |
| Surface agreement | `surface_unsupported_by_evidence`, `surface_abandons_evidence` | a fused surface displaced, floating or lumpy relative to its own points | a uniform scale error; anything below about two truncations |

Every reason code has exactly one piece of advice in `ADVICE`, rendered by both front ends.

Tracking adds reach, not a second opinion: `read_capture_sequence` stays the sole authority on what closes a loss. Pose diversity asks three questions in the tracker's own vocabulary (`frame_travel`, `NOISE_FLOOR` 0.65, `TRAVEL_MIN_MULTIPLE` 3.0) over a fixed probe of 128 points: adjacent travel above the noise floor, the excursion of each probe point's whole track (not endpoint distance, which would refuse an orbit that returns to its start), and distinct viewpoints counted greedily against one scanning step, capped at 16. Coverage uses `scanner3d.coverage.coverage_map` over occupied cells only: a cell is supported when at least two frames put a point in it from directions at least 20 degrees apart, and half the occupied cells must be; the cell is the bounding diagonal over 32, floored at twice the point spacing, never the fusion voxel. Surface agreement is measured both ways against a sample deprojected from the full-resolution frames the volume was fused from (not the decimated registration cloud, which misses most of every frame by construction), with an inclusive tolerance that is the largest of the truncation, twice the noise floor and one comparison-cell diagonal: a gross check that sees a displacement of about two truncations and not half of one, and not a watertightness requirement.

The gates run inside `export_reconstruction` at two points: tracking, poses and coverage before a byte of field is allocated; surface agreement after extraction and before the output name is reserved. `scanner3d reconstruct` calls `evaluate_readiness` itself and writes no geometry. The record under `"readiness"` in `reconstruction.json` is schema-versioned and strict: `ready` is derived as "no gate failed", and the reader re-derives the reason set from the evidence under the record's own policy. Cost is bounded and CPU-only, 0.15 to 0.4 s on the synthetic fixtures.

What the gates say nothing about is physical accuracy. Every number is internal consistency; a reconstruction called ready can be the wrong size. On `20260828-105933` today the chain places 129 of 176 frames, the joint stage declines (6 revisit pairs, 2 could be held out, 4 needed), coherence is not checkable (no period), and the export is refused by `coverage_unsupported`: 0.188 of the occupied surface seen by at least two frames 20 degrees apart against the 0.5 required. That is a verdict on the capture's coverage, and the command says to add overlapping views.

### The quality instruments

`scanner3d.quality` holds the instruments the gates and the harnesses measure with, and owns no notion of "good": every threshold is supplied at the call site with a unit and a sentence saying what to do when it fails. Held-out closure catches poses that disagree with withheld revisits and is blind to any error the whole reconstruction shares (scale, a global misplacement, a missing side), because it is computed inside the reconstruction's own coordinates: a world scaled by 2% has an unchanged closure score. `cloud_agreement` is measured both ways because observed-to-reference is blind to a hole and reference-to-observed to invented geometry. `plane_roughness` is blind to scale and shear, since a shear maps planes to planes; `dimension_errors` and `landmark_offsets` need truth nobody supplies on a real capture. `audit_bridge_record` catches a historical relocalization decision that current policy would refuse, and found one on 2026-08-28: a bridge accepted at residual 0.515 with a 1.50x margin and matched fraction 1.00, wrong, with its own record saying `coarse_unambiguous: false` and a runner-up covering 0.598 against the winner's 0.483.

The fast tier (`tests/quality_harness.py` over ten JSON cases, a strict byte-identical report) ran in CI and proved the instruments, not the scanner; it was removed on 2026-10-15 (tag `backup/20261015-pre-baseline`) and the instruments' own unit tests remain. The opt-in physical tier (`tests/quality_replay.py`) reports and does not gate, because it has no truth: the 24-frame turntable fixture's "roughly 110 x 95 x 24 mm" is prose. The reference target under `reference/targets/reconstruction_v1/` (92 x 82 x 56 mm, a dense CAD surface, planar regions, landmarks and dimensions) is what `tools/target_gate.py` measures against; see docs/archive/target-gate.md.

## Plausibility verdicts

`scanner3d.depth_plausibility` is advisory: it decides nothing and refuses nothing, and appears only on screen and in the log during framing, before a capture starts. It exists because four consecutive sessions over two days (`20260831-215029`, `20260901-094953`, `20260901-145316`, `20260901-180235`) failed for the same reason while every panel said something true and useless: return health "usable, 36.5% of the frame", travel "ROTATION GOOD", tracker "2 independent references ... disagreed (14.530 apart) against the 5.200 gate". Returns about 60 mm away with the object at 180, 4,600 per frame (4.7%), dominated the cloud's covariance and made a deliberately asymmetric target look rotationally symmetric to `multiview.coarse_align`; the tracker refused correctly, and two days were lost anyway.

| Verdict | Condition |
| --- | --- |
| `detached cluster` | the depth histogram splits into a near group and a far group with an empty span (20 noise widths) between them, and the near group is a minority (at most half, at least 1%); without the minority rule the first version called an object standing clear of a wall an intruder |
| `outside envelope` | more than 2% of returns outside `ENVELOPE_NEAR` to `ENVELOPE_FAR`, 100 to 200 mm, the sensor's published range (84 to 290 until 2026-10-15); deliberately not the clip (60 to 300), so the module can report on the clip's own behaviour |
| `static region` | a cell of a 12 x 8 grid whose depth does not change across ten frames while most of the view moves: fixed to the camera, not the scene |

It never names a cause, never decides anything and implies no unit. It warned on frame 0 of each bad capture and never on the clean ones (`20260827-152842`, `20260828-062457`). Its first wording, "something is in the scanner's view much closer than the object", was wrong on 2026-09-01: the near returns were the target's own ramp with the scanner too close (46.5% of the scene inside the near limit), so a cluster more than `TOO_CLOSE_BELOW_ENVELOPE` below the near bound now names the distance and says to move back. Verified live after moving the standoff: returns below 84 mm 46.5% to 1.04%, return rate 20.5% to 30.6%, verdict `PLAUSIBLE`, tracking 30 of 30 frames at decimate 1 and 58 of 60 at decimate 3.

Raising `DEPTH_CLIP_NEAR` from 60 to 84 would have made the symptom vanish (replaying `20260901-145316` gives 64 of 64 frames placed against 61 of 64) and was refused for exactly that reason: it would have hidden a fault doubling every few hours. The near returns were later shown to be fringe-order aliases of the surface behind the turntable, and the absorber cloth is the fix at the source (docs/depth-processing.md).

## TSDF fusion and export

`scanner3d.reconstruction_export.export_reconstruction` fuses the full-resolution frames at the accepted poses into a projective truncated signed-distance volume with a running weighted mean (`scanner3d.tsdf`), extracts the surface with marching cubes (`scanner3d.tsdf_surface`), and writes `registered_cloud.ply`, `mesh.ply`, `mesh.obj` and `reconstruction.json` into a `reconstruction-NNNN` directory, atomically through a staging directory, so a refused or failed export leaves nothing. The constants it exports: truncation 3 voxels (`TRUNCATION_VOXELS`), a 4-voxel margin, depth window `TSDF_MIN_DEPTH` to `TSDF_MAX_DEPTH` (60 to 300 mm, or the capture's band), uniform weight policy, maximum accumulated weight 64, extraction minimum weight 1. `choose_tsdf_resolution` derives the voxel from the placed clouds' extent and a budget (the window's `RECONSTRUCT_VOXEL_BUDGET`, 128 cubed), coarsening by 2 to the power of one eighth per step until the field fits; the volume ceiling is 256 cubed, and the pure-Python backend is limited to 64 cubed. Poses map each frame's camera coordinates into the model frame, and the presentation half-turn `UPRIGHT_FROM_OPTICAL` is applied only to the written artifacts. The record carries the registration (the turntable model's dictionary, the chain's joint refinement, or "pieces"), the coherence report, the readiness record, the preparation summary for both artifacts, and the deprojection used.

Fusion was never the problem; its input was. On the 2026-09-03 coherent sweep the same frames fused at 0.5 mm voxels with 3 to 5 mm truncation, target-masked, extracted a surface at 0.93 mm RMS against the CAD with 96% coverage and read |v| 0.10 at the frames' own points. The synthetic surface oracle of 2026-08-30 (docs/depth-processing.md) reached the same attribution from the other side: the extractor reproduces the field it is handed to within a fraction of a voxel everywhere, the mesh at the appliance's resolution (voxel 0.035 on that scene) is inside tolerance at every vertex and every triangle interior on exact input, bridging triangles appear only under pose error and vanish at the appliance resolution, and fusion beats the dots exactly where averaging should help (under zero-mean noise) and loses under outliers. Fusion inflates a sphere and never shrinks it: the cue ball fused through the chain on the two 2026-09-11 ball-pair captures read 57.415 mm (+0.26%) on the clean 150-frame capture and 57.603 (+0.59%) on the drifted 256-frame one against 57.265, exceeding the per-frame median by 0.06 to 0.43 mm in all four runs, so a platform reading small is the registration's or the width estimator's and not the fusion's (docs/archive/cue-ball-fused-20260916.md).

`pointcloud.MAX_HEADER_BYTES` was raised from 8192 to 64 KiB on 2026-09-04 because the registration's limitation prose is written into the PLY header and the first coherent run overflowed it (8965 bytes).

## Failure modes and the ground truths that expose them

| Failure | What passed anyway | What exposed it | Date, evidence |
| --- | --- | --- | --- |
| the chain registers a turntable sweep as a smear of misplaced copies | smooth trajectory, converged loop closure, held-out closure 1.3 deg, CAD gate 1.11 mm RMS and 21/25 surfaces; a mirrored CAD (x to -x) fitted the cloud equally well (76 to 80% observed, 1.13 mm, 22/25) | the image period: frames one revolution apart agree to 0.15 mm median and must share a pose; they differed by up to 24 cm | 2026-09-03, `20260902-224804` |
| static room content inside the 300 mm clip is a second rigid body | the same scores | re-registering with a 130 to 275 mm clip: step 2.85 deg, k+127 into k 99% within 1.5 mm, orbit residual 0.28 mm | 2026-09-03, `20260903-142612` |
| the band fixes one capture and not the next; the chain wanders off the orbit with the right total rotation | held-out closure 0.5 to 0.8 deg at every band; the app still exported a cloud and a mesh | coherence 2 to 7%; orbit radius 211 to 224 mm, out-of-plane RMS 9 mm | 2026-09-04, `20260904-020845` at non-default bands, `20260904-182029` |
| the turntable model's centre is biased 0.25 mm and erodes widths 0.35 mm | the CAD gate (0.44 to 0.47 mm RMS), coherence by construction, a 0.24 mm quarter-turn agreement read as the sensor floor | a synthetic sweep with exact truth; calipers on the platform | 2026-09-24, `20260924-axis-and-width` |
| angles from delivery times are off plus or minus 0.34 deg on alternate frames | the model converged and the rate was right | a cue ball's orbit, which gives every frame's angle without alignment | 2026-09-24, `balls-20ms-a` |
| a surface 26 cm behind the turntable aliases to 60 to 130 mm | return health normal, tracker refusing correctly | the alias law in reciprocal depth, replicated on two captures; the absorber cloth took near returns from 0.8 to 1.0% to 0.00% | 2026-09-04, `20260903-142612`, `20260902-224804`, `20260904-020845` |
| the 20 ms power-on exposure saturates white PLA | per-frame sigma 0.022 to 0.026 mm at both exposures | the 20 minus 10 ms per-pixel difference: a fringe-periodic ripple of -0.45 to +0.35 mm, 0.41 mm plane RMS on the ramp at 20 ms against 0.039 at 10 ms | 2026-09-10, `20260910-staircase-downward-iRDqsk` |
| "1.1 to 1.4 mm noise" on the base plate | a plane fit in a plus or minus 3 mm band about the CAD plane | the frames were tilted 4 to 20 deg by misregistration; coherent frames scatter 0.25 to 0.6 mm in the camera frame | 2026-09-03, `20260902-224804` |
| the live tracker's accepted poses drift 12.9 mm median over five minutes | every frame accepted | the turntable registration of the same capture as truth | 2026-09-24, `20260907-001402` |
| an intruder or a too-close subject | return count normal, travel good | the depth histogram's detached near cluster | 2026-09-01, `20260901-145316` |

The lesson common to all of them: judge per-frame geometry in the camera frame on a face chosen without the CAD, judge a turntable registration by the image period, judge size on the cue ball and the calipers, and compare any gate result against its `--no-metric-correction` control before attributing a change to the sensor.

## What was tried and rejected

| Tried | Evidence | Outcome |
| --- | --- | --- |
| axis from adjacent-ICP chains, quarter or full turn, sparse or dense, loop-closed | 2026-09-04 CAD capture `20260904-020845`, gate | 0.5 to 1.1 deg off, 1.11 mm RMS, orthogonality 3.1 to 3.5 deg, fail |
| axis from the turntable disc's mean normal | same | 0.80 deg off (precesses about a degree, one incidence), 2.9 deg, fail |
| a free five-parameter residual fit of axis, centre and rate | same | keeps its seed: one tilt direction is flat for 2 deg under a 2 mm systematic floor between views 90 deg apart |
| the 60-degree axis with the centre from residual fitting or a coarse overlap grid | same | centre 3.0 mm off, 1.11 mm, fail; 1.85 mm off already doubles the RMS |
| pairs wider than 70 degrees for the axis | same | 119 deg apart the axes scatter 3.7 deg as overlap shrinks |
| re-estimating the rate from the 60-degree pairs after round one | same | their angles run 0.3% low; the period pairs by time keep it |
| a plus or minus residual test for the rate on period pairs | same | insensitive at 700-point density; replaced by the signed leftover of the fitted against predicted transform |
| the depth band as the cure for an incoherent turntable registration | `20260904-020845` at 130-275, 130-330, 60-275; `20260904-182029` at 60-300, 130-275, 100-260 | incoherent at 2 to 7% and 2 to 6% while closure read 0.5 to 0.8 deg |
| raising `DEPTH_CLIP_NEAR` from 60 to 84 to remove the near returns | replay of `20260901-145316` | 64/64 placed against 61/64, and it would have hidden a fault doubling every few hours; the cloth fixes the source |
| loosening the support-plane gates so the filter fires on real captures | `20260901-201341`, fixture frames, 96 runs | not done; it would risk removing a body panel; the filter's real-world hit rate is zero and nothing may assume its effect |
| a constant-ratio model of the near-field phantoms | `20260903-142612`, `20260902-224804` | 12.5 to 13.2 mm RMS against 7.2 to 7.7 for the reciprocal-depth alias model |
| the l3/l2 "volume" statistic as evidence the fusion produces a volume | docs/archive/target-gate.md, 2026-09-03 | cannot tell a plane with 0.65 mm noise (reads 0.76 at 2 mm radius) from a volume; withdrawn |
| five image samples plus four median-lag projections for the coherence gate | a 2,359-frame trajectory | falsely passed at 31% actual agreement; the gate now samples 25 positions and projects every credible match |
| the chain's `CONVERGED_MM` of 0.5 as the reason for the centre bias | synthetic sweep, forced to 0.02 mm and 15 rounds | still 0.24 mm biased; the estimator's fixed point is wrong, not its stop |

The synthetic processing studies (temporal carry, weighted fusion, spatial completion, the surface oracle and the shell discriminant) all ended negative and are in docs/depth-processing.md; the motion prior and the two-pass joint refinement are in docs/tracking.md.

## Current numbers on the reference captures

| Capture | Registration | Result | Date |
| --- | --- | --- | --- |
| CAD target `20260904-020845`, 190 frames, 1.5 turns, cloth behind | chain, default band | coherent; 0.63 mm RMS, 23/24 surfaces inside 1.5 mm, 95% observed, orthogonality 1.45 deg, base plate 0.25 mm | 2026-09-04 |
| the same | turntable model | 0.50 mm RMS, p95 0.89, 23/24, 95% observed, orthogonality 0.75 deg, base plate 0.11 mm; under the metric correction 0.513 against 0.502 mm, 0.70 against 0.75 deg (the gate absorbs a sub-percent scale) | 2026-09-04, 2026-09-11 |
| CAD target `20260903-142612`, chain at 130 to 275 mm | chain | coherent (weakest pair 83%); 0.80 mm RMS, p95 1.83, 22/24, 95% observed, orthogonality 0.95 deg, outer faces 0.19 to 0.39 mm RMS, base top 0.25 mm over 36k points; TSDF at 0.5 mm voxels 0.93 mm RMS, 96% coverage; pocket floor 13% observed, pocket wall 1.63 mm, 10 mm step side 1.55 mm | 2026-09-03 |
| CAD target `20260902-224804` | chain | default clip incoherent (period pairs up to 24 cm); with the band closure 1.30 to 0.76 deg but orbit residual 4 mm, period pairs up to 37 mm: not a clean reference | 2026-09-03 |
| white model `20260904-191849`, 180 frames | chain | incoherent, 5% agreement one turn apart, 22 mm | 2026-09-04 |
| the same | turntable model | point-to-plane medians: neighbours 0.10 mm, quarter turn 0.46, one turn 0.11 | 2026-09-04 |
| white model `20260904-182029`, 146 frames at held spacing | chain | incoherent, 4%, 13 mm | 2026-09-04 |
| the same | turntable model | 84.9 frames per turn from delivery times where the index said 75; neighbours 0.20 mm, one turn 0.26 | 2026-09-04 |
| platform bracket `20260909-component-exposure-turn-3mDF8j`, three turns of 405 frames (20 ms, 10 ms, 20 ms) | turntable model, refined, product poses | widths against calipers +0.136 / +0.241, +0.095 / +0.181, +0.148 / +0.231 mm (model alone -0.485 / -0.380, -0.873 / -0.781, -0.534 / -0.442); gate RMS 0.416, 0.407, 0.432 mm; all inside 0.475 / 0.445 mm tolerance and the 0.3% | 2026-09-24 |
| synthetic platform sweep, 405 frames, exact truth | turntable model, refined | widths +0.003 / +0.004 mm (model alone -0.384 / -0.349); joint RMS 0.050 mm; angles 0.038 deg RMS | 2026-09-24 |
| full-turn cue ball `balls-20ms-a`, 830 frames | turntable model, refined | 57.174 mm against 57.265 (-0.091, -0.16%); model alone 57.084; per-frame median 57.369; axis agrees with the balls' to 0.027 deg, centre line to 0.071 mm | 2026-09-24 |
| ball pair `20260911-ballpair-turn`, 150 frames, partial turn | chain, fused | cue ball 57.415 mm corrected (+0.26%); centre scatter p90 0.18 mm | 2026-09-16 |
| ball pair `20260911-ballpair-longturn`, 256 frames | chain, fused | 57.603 mm (+0.59%), chain drifted, centre scatter 4.6 mm: a robust fit on a smear | 2026-09-16 |
| `20260907-001402`, 2703 frames, every third | chain with joint refinement, against the turntable truth | 0.22 / 0.33 / 1.26 mm (median / p90 / max) from 12.9 / 30.1 / 41.5 | 2026-09-24 |
| hand-carried `20260828-105933`, 176 frames | chain | 129 placed, 47 dropped; joint stage declined; export refused `coverage_unsupported` 0.188 against 0.5 | 2026-09-24 |
| `20260827-152842`, 12 frames | chain | first capture to pass every readiness gate and reach fusion: voxel 0.545, 14.4 million voxels, 73,170 vertices | 2026-08-30 |

## Open problems

- Independent acquisitions. The checklist wants three independent captures under one fixed recipe, then a different component; none exist under the refined turntable model. The three 2026-09-10 turns are one stream.
- Ball against platform. Under the refined model the ball reads -0.16% and the platform +0.05 to +0.30%, both inside tolerance; the 0.3 to 0.45% difference is unresolved, and Y reads about 0.09 mm further over its calipers than X on every turn. Repeated caliper readings along each wall would settle the platform's side.
- A lateral-scale lead. The ball's orbit reads 0.75% longer along the optical axis than across the image, and on the 10 ms turn the views agree best at fx x 0.995; both point to fx about 0.5% too large. fx cannot move alone: at fx x 0.995 the fused cue ball reads 57.509 mm (+0.43%), so a lateral correction needs a matching global scale, a two-parameter calibration to be checked on the ball and the platform together. Not applied.
- The turntable model takes no bridges and no pieces, and nothing for a partial turn; those go to the chain, whose own accuracy on a trusted object is only known through the fused cue ball.
- No hand-held accuracy number exists: no saved hand-held capture shows a calibrated object (docs/tracking.md).
- The support-plane filter never applies on real captures, so scenery dominates the fused cloud and the coverage gate; subject isolation is done from the reference side in the gate tool and nowhere else.
