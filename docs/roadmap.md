# Roadmap: from the 2026-10-15 tree to a working scanner

Written 2026-10-15 by the agent session that audited the repository,
reviewed the uncommitted work and consolidated the documentation. It is the
plan the owner asked for: first a good baseline, then a working scanner. The
agent executes whatever needs no hardware and no owner decision and pauses
at the first step that does. Each phase has exit criteria, judged on the CI
fleet and on captures, never on the development PC alone. The status log at
the end is updated as work lands; update this page in place.

## What the two targets mean

**Good baseline.** Everything committed. The four gates green on the fleet
(`ruff format`, `ruff check`, `mypy`, `pytest`) and the three named CI
harness jobs either green or deliberately removed. Only code that a
production entry point reaches or a maintained document justifies. The
confirmed defects from [code-review-20261015.md](code-review-20261015.md)
fixed, or recorded as accepted with a reason. The application able to put
the operator inside the sensor's working range: a distance readout, the
envelope and clip set to the measured range, 10 ms exposure as the default.
Documentation that describes the tree as it is.

**Working scanner.** The owner's four acceptance criteria in
[status.md](status.md): every preselected dimension within 0.2 mm + 0.3%;
three independent acquisitions of one object plus a second component; the
exterior and mounting references actually observed; capture, save, reopen,
export and import into CAD without reconnects or parameter tuning.
Hand-held scanning in pieces is the goal; the turntable is the stepping
stone that proves the sensor and the registration before the tracker is
asked to.

## Ground rules

- Nothing is deleted before it is in git. Tag `backup/20261015-pre-baseline`
  holds the tree as found on 2026-10-15; branch `handheld-and-depth-band`
  carries it; branch `baseline` is where this plan executes; the owner
  merges explicitly.
- Removal rule. A module, tool or test goes when no production entry point
  (the application, the CLI commands README.md documents, the CI harness
  jobs) reaches it and no maintained document describes it as a live
  feature, or when [reliability-campaign.md](reliability-campaign.md)
  records the experiment it serves as rejected or superseded. Deleted, not
  moved: git history is the archive, and the backup tag names it.
- Suites and gates run on the fleet. Targeted tests locally while
  developing, the full suite once per finished step (owner rule).
- Nothing is tuned on out-of-range data. The 2026-10-15 audit found every
  capture on disk at 200 to 273 mm median depth against a 100 to 200 mm
  sensor and every application capture at the 20 ms power-on exposure. No
  registration, gate or sensor-correction change lands after Phase 1 until
  Phase 2 captures exist.
- Small commits with the attribution trailer. No push without the owner.

## Phase 0: backup (done 2026-10-15)

- `25456f5` Docs: 91 documents consolidated into ten pages; originals in
  `docs/archive/`.
- `2c42a8c` Checkpoint: the 29 days of uncommitted work, as found.
- Tag `backup/20261015-pre-baseline` on that commit. Local only.
- Branch `baseline` from it, in the worktree
  `.claude/worktrees/notes-cleanup`.

## Phase 1: baseline (agent; no hardware)

### 1.1 Gates

| Gate | Found | Target |
| --- | --- | --- |
| ruff check | green | green |
| ruff format | 32 files (31 already at the parent) | green (done, `a37173b`) |
| mypy strict | 289 errors in 41 files (284 at the parent) | 0 (done, `d2b8bf2`) |
| pytest on the fleet | 213 failed, 192 errors (217 and 189 at the parent) | 0 failed, 0 errors (done: 5314 passed, 37 skipped at `b3e741d`) |

### 1.2 Make the suite portable

The fleet failures split into three causes, none of them the product:

1. The fleet's Python has no tkinter and `viewer.py` imports it at module
   level, so every GUI module and the two harnesses that import the GUI
   fail to collect (31 modules, about 110 tests). Fix: import tkinter only
   where a Tk window is opened.
2. The fleet's interpreter is CPython 3.14.4; the development PC and the
   GitHub runners have 3.14.7. On 3.14.4 a frozen, slotted dataclass's
   generated `__setattr__` raises `TypeError: super(type, obj)` instead of
   `FrozenInstanceError` (test_geometry), and the USB-ownership family
   (about 190 tests across test_ownership, test_rgb_exposure_*,
   test_intrinsics, test_init_sequence, test_depth_scale,
   test_illumination_shutdown, test_control, test_cli) reports
   `DEVICE_REPLACED` where it expects the typed outcome, on both hosts. Fix:
   pin the interpreter the repository is developed on (`.python-version`,
   `requires-python`) so uv syncs it everywhere; confirm the family passes
   under 3.14.7 on the fleet.
3. Two tests assume the development PC: test_packaging lets `uv pip
   install` pick any Python (it picked 3.13 on the fleet), and
   test_reconstruction_export asserts a directory mode of not-0o700, which
   is false under umask 077. Fix both tests to state their assumptions.

Exit: the full suite on the fleet reports 0 failed and 0 errors, with the
GUI modules collected (`QT_QPA_PLATFORM=offscreen`, as ci.yml sets).

### 1.3 Prune

Reachability from `scanner3d.gui`, `scanner3d.cli` and `scanner3d.__main__`
covers 74 of 83 source modules (90,849 of 98,415 lines). The nine
unreachable modules (validation, quality, posegraph_lm, rgb_project,
coverage_view, usbmon_evidence, support, texture, keyframe; 7,566 lines)
are decided one by one against the removal rule, with the CI harness entry
points counted as production. The weight is elsewhere: 159,244 lines of
tests and 19,285 lines of tools, most of it the September campaign
(`tests/test_scanner_*`, `tools/scanner_*`) and the three self-testing
harnesses (surface oracle, shell discriminant, quality). The inventory and
the per-item decisions are recorded in the status log as they are made;
the campaign's rejected arms go, their production-side options go with
them, and the harness self-tests go while the harness entry points stay
only if a maintained document still relies on their verdicts.

Exit: every remaining test module exercises a path the product takes or a
CI harness job runs; mypy and the suite green after the removal; docs
updated to match.

### 1.4 Fix the confirmed defects

From [code-review-20261015.md](code-review-20261015.md), in this order,
each with a targeted test and a fleet run of the suite at the end of the
group:

1. A failed piece aborts the whole reconstruct (pieces.py catches only
   `PipelineNotAllowed`). Owner rule: drop the piece, keep the scan.
2. Keyframe interpolation ignores piece seams (joint_refinement `_between`).
3. Turntable refinement adopted without a convergence test, and no
   observability guard in the joint solve.
4. Stopping a reconstruction writes the capture ending into the wrong
   project file (gui `_was_stopped`).
5. `--frames` budget counts settle discards; scan.scanner3d missing on the
   exposure error path; the "not restored, replug" latch is memory only.
6. Readiness accepts one open loss anywhere; odd frames with one joint
   pair; the single search executor blocking the next piece; Stop ignored
   before the quiet window; dead state handlers.
7. The strain cut and stale-answer drop that are written but not wired, and
   the half-turn gates that vanish without features. These change live
   tracking behaviour and are validated on recorded captures by replay
   before they land, and on Phase 2 captures after.

### 1.5 In-range capture in the application

- A distance readout (median depth of the valid pixels) above the rotation
  readout, coloured against the working range (done, `f172141`).
- Envelope constants and the default clip set to the measured range
  (84 to 290 mm and 60 to 300 mm on 2026-10-15 against a 100 to 200 mm
  sensor). Envelope done (`d7f26e5`, 100 to 200). The clip waits: sweeps
  and adopted captures record no band and nothing reads a recorded one
  back, so a smaller default would silently re-clip every existing capture.
  Remainder, in order: record `capture.depth_band` in every capture block;
  reconstruct reads it (flag, then recorded, then config, then 60 to 300
  for captures that record none); then the far clip follows the recipe,
  with the value itself decided on Phase 2 captures.
- 10 ms as the default exposure for the window and `scanner3d sweep`
  (`d7f26e5`; `depth_exposure_ms = 20` or `--exposure-ms 20` keeps the
  power-on exposure and sends no control). The application's exposure path
  has been fake-tested only, so the first live 10 ms capture from the
  application is a Phase 2 step with the owner present and the replug
  procedure at hand.
- capture-guide.md states the recipe: subject at 120 to 150 mm, 10 ms,
  empty or black background (done, `d7f26e5`).

### 1.6 Exit and tag

All gates green on the fleet; the three harness jobs green or removed;
status.md and architecture.md describe the pruned tree; tag `baseline-v1`.
Done 2026-10-16: tag `baseline-v1` on `15a7c16` (see the status log).

## Phase 2: validation inside the envelope (owner present)

Nothing here is tuned; it is measured.

1. **Sensor at range.** Cue ball and printed platform on the turntable at
   120 to 150 mm, 10 ms, three full turns each, application capture.
   Record per-frame plane RMS on the platform, valid-pixel fraction, delivery
   rate, and the turntable registration's coherence verdict, beside the same
   numbers from the 2026-09 captures at 200+ mm.
2. **Dimensions.** Reconstruct both with the fixed recipe. Cue ball diameter
   against 57.265 mm; platform widths against the calipers. Decide, on this
   data only, whether the baked metric correction (fy x 0.996, depth x
   1.0015, fitted at 186 to 216 mm) is re-derived, kept or dropped.
3. **Repeatability.** Three independent platform acquisitions (lift, replace,
   recapture), scored against the tolerance. Then one chalked chassis part on
   the turntable for the geometry criterion.
4. **Hand-held at range.** The platform hand-held at 10 ms, three attempts,
   slow stretches. Record survival time, drift of accepted poses, every loss
   and whether the recovery found its way back.

Exit: dimensions inside tolerance on ball and platform; repeatability met on
the platform; hand-held survival and drift measured on in-range data.

Decisions this phase settles: the correction; the depth band; whether the
alias phantoms persist inside range; whether the turntable model holds on a
full-turn ball.

## Phase 3: hand-held reliability (agent on Phase 2 captures, owner iterations)

With in-range captures as the ground truth, in order: tracking at the 9 fps
the 10 ms exposure gives; accepted-pose drift (the real problem, per the
2026-09 campaign, not the motion prior); loss detection and recovery on
recorded losses; scan in pieces with offline joins; the strain cut and the
feature gates from 1.4 item 7 judged on replay. Then the chalked chassis
part hand-held, turned 90 degrees mid-scan, joined. Each tracker change is
replayed on the Phase 2 hand-held captures before the owner captures again.

Exit: a chassis part scanned hand-held in pieces, reconstructed and exported
with the exterior and mounting references observed, without reconnects or
parameter tuning.

## Phase 4: delivery

Three independent acquisitions of the chassis part and a second component;
dimensions scored; the mesh imported into CAD by the owner; the capture
guide and status page updated; tag `working-v1`.

## Status log

- 2026-10-15: Phase 0 done. Phase 1.1: format and lint green on the whole
  tree (`a37173b`, then every commit below); mypy 289 errors in 41 files down
  to 41 in 11 after the prune, cleanup in progress.
- 2026-10-15, Phase 1.2 done: tkinter imported only when a Tk window opens
  and CPython pinned at 3.14.7 for uv, the workflow and the fleet
  (`15128b8`); the six new mypy errors and the recovery test's patch
  (`667b15e`); the packaging and export tests state their host assumptions
  (`4dae434`). The USB-ownership family's 196 fleet failures were the fakes
  returning the literal descriptor 7, which `identity_drift` fstats: the
  fakes now open the stand-in node (`5d9abb7`). The 3.14.4 hypothesis held
  for test_geometry only. The full suite on the fleet at `b3e741d`: 5314
  passed, 37 skipped, 0 failed, 0 errors, 29 minutes on heavy.
- 2026-10-15, Phase 1.3 decisions, all under tag
  `backup/20261015-pre-baseline`: deleted rgb_project, coverage_view,
  support, keyframe, texture and the orphans they left (`fa6a665`); the
  September campaign's 58 test modules, 84 tools, posegraph_lm and the
  tests of the rejected return-health profile, GPU offload and cadence
  probe (`1fe85fd`, 147 files, 28,939 lines); the quality-harness job, the
  depth-completeness and shell-discriminant families with depth_completion,
  depth_temporal, tsdf_input and the weighted TSDF path (`92e0d4a`, 48
  files, 56,236 lines). Kept on purpose: quality and validation (the
  measurement instruments for Phase 2), usbmon_evidence (evidence decoder),
  the surface-oracle CI job (the one harness that regression-tests
  production code; its report is byte-identical), the frozen-revisits audit
  with its loader, target_gate, sphere_reference, the hardware, exposure and
  thermal probes and their analyses, and every CLI command README documents.
  CI is now three jobs: static, tests, surface-oracle.
- 2026-10-15, Phase 1.4 landed: item 1 pieces (`72a01c3`), item 2 joint
  refinement seams (`6ecae4e`), item 5 `--frames` and the error-path record
  (`3910695`), item 6 readiness (`f0a3030`: the review's "one open loss
  anywhere" was a misreading; the real defect was piece-closed losses not
  counted, which refused honest hand-held captures); item 4 and the latch
  and Stop wait in the GUI (`6af2e39`: the capture ending goes to its own
  project, Stop is honoured while waiting, the replug hold persists across
  restarts); item 3 turntable convergence, divergence and observability
  with the odd-frame pairing made visible (`8282b83`; the arithmetic is
  unchanged where nothing is held, early stop exists but is off, and
  `as_reconstruction().converged` still reflects the model rounds only).
  Item 6 remainder, the executor and the dead handlers, with the distance
  readout (`f172141`: 2 to 4 daemon search threads, a shared feature-model
  cache, the dead state handlers removed, the median depth judged against
  the envelope above the rotation readout; a running search still has no
  cancel point). Item 7 is deferred to Phase 3 by design.
- 2026-10-15, Phase 1.1 mypy: 0 errors on the whole tree (`d2b8bf2`).
- 2026-10-15, Phase 1.5: 10 ms default, 100 to 200 mm envelope, the recipe
  in the capture guide (`d7f26e5`); the clip remainder is recorded above.
- 2026-10-16, Phase 1.6 done. Gates on the fleet (heavy, CPython 3.14.7)
  at `15a7c16`: ruff format 370 files clean, ruff check clean, mypy strict
  0 errors in 230 files, pytest 5441 passed, 37 skipped, 0 failed, 0
  errors in 29.5 minutes; every skip is a host fact (no captures on the
  machine, no Tk display, no OpenGL context, no real depth frame, no
  uvcvideo.ko, one metric fixture not on the manifest). The surface-oracle
  job at the same commit: 7 of 7 cases pass, report byte-identical to the
  pre-prune one (sha256 119797dd...). Tag `baseline-v1` on `15a7c16`,
  local. Branch `baseline` is not merged or pushed; both are the owner's
  calls. Left open on purpose: the clip remainder (Phase 1.5), item 7
  (Phase 3), a cancel point for a running search, the
  `as_reconstruction().converged` policy, and the first live 10 ms capture
  from the application (Phase 2, owner present).
