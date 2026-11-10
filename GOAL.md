# Goal: a reliable scanner, proved on easy shapes, then the RC crawler chassis

Status: **approved by the owner 2026-11-09.** Work runs in
the worktree `.claude/worktrees/notes-cleanup`, branch `baseline`. The plan is
[docs/roadmap.md](docs/roadmap.md).

## Objective

Reach the end state in the roadmap: a scan of the owner's SCX10-based 8x8 crawler
chassis (steel and aluminium, detailed, about 610 x 150 mm without wheels), captured hand-held in pieces on Linux, good enough to design parts against
in CAD, from a scanner that is reliable on the five criteria the roadmap defines.
Easy shapes have to work consistently first (owner, 2026-11-09), and the chassis is
not attempted until the stages before it have passed.

This is mostly research. The job is to find out what is true and act on it, not to
work through a build list. A stage may end by showing that an approach does not work;
that is progress when it is written down and it changes the next step.

## Done means

1. Every stage exit in the roadmap (0 to 6) is recorded as met in its status log, each
   citing the capture directories and scored results that prove it.
2. The chassis meets criteria 1 to 5: dimensions in tolerance (0.2 mm + 0.3%), three
   independent acquisitions under one recipe and then a second component, mounting
   references observed, a capture-to-CAD workflow with no tuning or reconnects, and
   bad scans flagged by the software.
3. The owner has imported the mesh into CAD and confirmed it is usable.
4. The capture guide and status page describe only what was measured, and the full
   gates are green on the fleet at the tagged commit `working-v1`.

The owner's confirmation in item 3 cannot be inferred. The goal is not met without it.

## Read first

In order: `docs/status.md`, `docs/roadmap.md`, the agent memory index, `docs/capture-guide.md`,
then `docs/tracking.md` and `docs/registration.md` as the stage demands. Consult
`/home/ben/repositories/sdlc-lessons` when planning a block.

## What the agent may do without asking

- **Run the scanner whenever it is useful** (owner, 2026-11-09), after checking the
  application is not holding it. Use a single stream for exposure and timing changes
  and never send controls just after a stream closes; a hang needs a physical replug.
- Commit locally on `baseline`, in small commits. The owner's approval of this goal
  is permission for those commits and nothing more: **no push, no further merge into
  another branch without asking, no deleting evidence.** The owner approved one
  fast-forward of `handheld-and-depth-band` on 2026-11-09; before a sitting that uses
  the application, ask for another so it runs current code.
- Run CI on Core and Heavy with the fleet helper. Targeted tests while developing, the
  full suite once when a feature is done. No local suites or builds. Reconstructing a
  capture locally is normal work and is not a suite.
- Write evidence under `/home/ben/scans/diagnostics/<date>-<topic>/`, and tools under
  `tools/` when they are kept.
- Decide everything that is reversible, and record it per `answer-before-asking`.

## The research loop

For each open question in the roadmap's register:

1. Write the hypothesis, the measure, and the pass and fail lines **before looking at
   the data**. Put them in the register or the status log.
2. Use the cheapest test that can answer it: simulation, replay of the recording bank,
   a live capture of whatever is on the turntable, and only then an owner sitting.
3. Report the result against those lines, including negative and inconclusive results.
4. Change the plan when the evidence says so. Update the roadmap in place, and say what
   changed and why in its status log.

Do not repeat an investigation already in `docs/` or the archive without saying what is
different this time.

## Rules of evidence

These all come from things that went wrong on this project.

- Judge turntable registration by the image period, or against known geometry. Closure
  and nearest-point distances have been satisfied by scans that were badly wrong.
- A file saying something is true is a claim to check, including this file and the
  notes. Today's review found that "10 ms gives 9 fps" was false of the shipped path.
- Judge tracker changes across the recording bank, never on one capture.
- Reprocessing a recording is not a new acquisition. A pass on reanalysis is not a pass.
- Score every result against the tolerance, on references whose uncertainty is smaller
  than the tolerance. The cue ball is the reference; a print is a second data point.
- Say what was measured, on what, and how many times. Do not round "one good run" up to
  "works".

## Owner's rules that stand

- A frame that cannot be placed is dropped and recorded, never integrated, and never a
  reason to refuse the sweep. Do not relax a placement gate to keep a frame.
- A tracking loss never ends a hand-held scan. Scanning in pieces must join, including
  a turn of the part through 90 degrees. A wrong join is worse than none.
- Hand-held is the requirement; the turntable is a convenience and a source of truth.
- Keep unrelated owner changes. Keep every capture.

## Working with the owner

The owner's time is the scarcest thing here. The agent cannot move objects, change the
distance, coat a part or hold the scanner, so those are batched into the sittings listed
in the roadmap. Each sitting comes with a written script and takes as little of the
owner's time as possible. Between sittings, work continues on whatever does not need
them: simulation, replay, tooling, and analysis.

Before asking anything, use `answer-before-asking`. Questions go out batched, each with
a recommendation and a default.

## Stop and come back to the owner

Stop and report, with a recommendation, when:

- every remaining piece of work needs an owner sitting (the script for it is ready);
- a stage's bar cannot be met and the roadmap's stated fallback has also failed, so the
  pivot (sections on caliper datums, or a newer sensor) is the owner's call;
- a stage's pass line would have to change for the work to pass;
- something costs money or needs hardware the owner has not offered;
- the scanner is hung and needs a replug, and nothing else useful can proceed;
- the evidence contradicts one of the owner's rules, or the premise of this goal.
