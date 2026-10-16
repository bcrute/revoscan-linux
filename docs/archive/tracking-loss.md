# Tracking loss: when the scan stops knowing where the object is

Status: contained, then carried on as a new piece. A loss is always detected
and always recorded first. Since 2026-09-30 it no longer stops the scan: the
next frame starts a new PIECE at once — written, counted and tracked by a fresh
tracker — and Reconstruct joins the pieces by evidence afterwards, or leaves out
a piece it cannot place and says why (see "Scanning in pieces: the scan never
waits" and "Joining the pieces at Reconstruct"). A live search still tries to
join the new piece while scanning goes on, and nothing waits for it. Until
2026-09-30 the scan froze, held frames back and searched for the object until
it found it or the operator pressed Stop; that history is kept below, because
the live search and its confirmation rule are still what joins a piece live.
Nothing here is a promise that every piece can be joined — a refusal is
preferable to a guessed pose, and the last section says what is still
deliberately absent.

## The capture this exists because of

`/home/ben/scans/scan/20260828-105933`, on 2026-08-28.

Fifty-one frames were saved and aligned by 11:00:08. One second later, on
displayed frame 53, live alignment failed for the first time. It then failed on
every frame after that, for another two minutes, until the capture stopped at
176 frames. The early failures were a point-to-plane singularity in translation
z — the visible geometry had gone effectively planar, and a plane can slide
along itself without the fit noticing. The later ones had no usable
correspondence at all, because by then the view had moved well past the 12-unit
gate that adjacent alignment works within.

From the operator's chair none of that was visible. The depth and colour
previews kept moving. The frame counter kept climbing. The model in "What has
been scanned so far" simply stopped changing, which looks exactly like a slowly
turning object between refreshes. And the folder afterwards held 176 frames,
every one of which looked on disk precisely like a frame that had aligned.

The problem was never that alignment failed. Alignment failing on a frame is
ordinary. The problem was that 120-odd further frames were written into a scan
they are related to by *nothing at all*, and that nothing on screen or on disk
said so.

## How a loss is detected

**Three consecutive selected frames that could not be placed.** One is a bad
frame. Two is a bad moment — a hand across the view, a burst of noise. Three in
a row with nothing in between is the scan no longer knowing where the object is.

Three routes lead to the same streak, because the operator's symptom is the same
for all of them — a model that has stopped moving while the counter climbs:

- live alignment was attempted and failed (`failure_type` is the exception's
  class name, e.g. `RegistrationError`);
- the frame deprojected to no usable points, so there was nothing to align it by
  (`EmptyTrackingInput`);
- preparing that cloud raised before alignment was ever attempted
  (`UnusableTrackingInput`).

A frame the operator's **Stop** interrupts is none of them. Cancellation is not
a tracking failure and never completes a streak.

A single accepted frame anywhere in the run resets the streak to zero, so an
occasional dropout costs nothing. The threshold is
`scanner3d.capture_sequence.TRACKING_LOSS_STREAK`. Because every selected frame
is either accepted or recorded as one of the three failures above, the streak is
always a run of *numerically consecutive* frames — and the reader enforces that
shape on the record.

This is deliberately *not* the cumulative failure count the live log already
keeps. That number answers "how has this capture been going" and rises steadily
on a scan that is working fine; a capture that ended on it would end healthy
scans.

## What the capture does about it

Containment first, always, and then — since 2026-09-30 — a new piece, at once.

1. **Containment.** The moment the third failure lands, nothing more is written
   into the run that lost tracking, and no pose is placed in it. Stopping is
   always safe and always right, so nothing gates it.
2. **Reporting.** `tracking-loss.json` is written into that run — the capture
   root, or the piece's own `segment-*` directory. Only once it is on disk
   does the capture state that it lost tracking.
3. **The next piece.** Straight after, a new `segment-*` directory is
   published holding only a `piece.json` that says the piece was started by a
   tracking loss, names that loss record by its location and the SHA-256 of
   its bytes, and says the piece is NOT joined to anything and carries no
   transform. The next frame is the piece's first: written, counted and
   tracked by a fresh tracker anchored on it, under every ordinary gate.
   Nothing is held back and nothing waits for a search. A live search tries to
   join the piece to what was scanned before, in the background (see
   "Scanning in pieces: the scan never waits"); Reconstruct joins it by
   evidence whether or not that ever happens.

The three frames written while tracking was being lost stay on disk where they
are, and are never part of the scan: the loss record lists them, and the
capture's ending counts them apart. The previews and Stop are answered at the
ordinary rate throughout. The card says `PIECE 2 — NOT JOINED YET` and "Piece
2 — keep scanning; it will be joined to the rest when you reconstruct (sooner
if the scanner recognises the overlap).", with the loss beneath it. The model
panel shows the new piece on its own — no transform relates it to the rest yet
— until it is joined live, and then the whole joined model again. Pause works
again once the piece has eight tracked frames (`MIN_PAUSE_REFERENCE_CLOUDS`),
exactly as at the start of a capture.

That order matters because "this capture lost tracking" is a claim about the
disk: it sends the operator to a file and tells every later reader that the
folder explains itself. A capture that could not write the record therefore says
the opposite instead — that there is **no** record in the folder and nothing on
disk marks where these frames stop being one scan — and then fails the run with
that error rather than ending quietly. A piece directory that cannot be
published stops the capture the same way: a frame written without it would sit
in the last piece's directory as though it continued it.

Until 2026-09-30 the third failure froze the scan instead: the model stopped,
nothing more was written or counted, Pause went dead (`Pause (tracking lost)`),
and the frames that followed were held in memory while a search looked for the
object (the next sections). The owner's rule since then: a tracking loss must
never end the scan, and the operator must never wait on a search.

## What is left on disk

Every frame written before the loss stays exactly where it was. Nothing is
deleted, renamed, truncated, renumbered, rewritten or moved — not by this and
not by anything downstream.

Beside them, in the run that actually lost tracking — the capture root, or the
`segment-*` directory the capture was writing into — it writes one
`tracking-loss.json`. Per run rather than always at the root, so that a long
capture which loses tracking twice records both: an existing record is never
overwritten, and a second one at the root would either be refused or would
describe frames that are not in the directory it sits in. It is written
completely or not at all, and an existing one is never overwritten. It records:

| Field | What it is |
| --- | --- |
| `kind`, `schema_version` | So a file found loose is identifiable, and so a future format is refused rather than guessed at |
| `threshold` | The consecutive-failure count that was reached |
| `last_aligned_frame_index` | The accepted predecessor: the last frame that both reached disk and aligned. `-1` if nothing in the capture ever aligned |
| `first_failed_frame_index`, `triggering_frame_index` | Where the streak began and where it reached the threshold |
| `failures` | One entry per failure, on consecutive frames: the frame, the failure type, and its message, so the refusal can be *interpreted* later and not merely obeyed. Both texts are non-blank and bounded |
| `classified_by` | That this came from scanner3d's own live alignment, and that the projector, the camera and the object reported nothing. The record must never be read later as a hardware fault it never observed |
| `limitations` | Chiefly: **no pose bridges the failed continuation.** Nothing relates the frames after the loss to the frames before it, and no transform was estimated, interpolated or guessed to stand in for one |

If that record cannot be written, the capture **fails loudly** rather than
carrying on, and it never claims a loss it could not record. An unmarked capture
that has silently stopped tracking is the 2026-08-28 failure exactly, and it is
strictly worse than a capture that ends with an error on screen.

### A capture in pieces (since 2026-09-30)

A Resume and a tracking loss each start a new piece: the next `segment-*`
directory (`segment-0001`, `segment-0002`, … in the order they started). The
capture root is piece 1. Each piece directory holds its frames, numbered on from
the frames before it, and up to three small records, each written whole or not
at all and never overwritten:

| Record | Written | What it says |
| --- | --- | --- |
| `piece.json` (`scanner3d.capture-piece`, schema 1) | When the piece starts, before any frame of it | Its number, its first frame, `started_by` (`resume` or `tracking_loss`), for a loss the record it follows by location, SHA-256 and byte count (`after_loss`), and `joined: false`, `transform: null` with the limitation that nothing on disk relates its first frame to the frame before it |
| `join.json` (`scanner3d.piece-join`, schema 1) | Only if the live search joined the piece | The piece's first frame (`anchor_frame_index`), the frame of the live model it was placed against (`reference_frame_index`), the transform carrying the first into the second's coordinates, and the evidence: the accepted relocalization, the confirmation, and the live search's rules and counts (`piece_search`) |
| `piece-end.json` (`scanner3d.piece-end`, schema 1) | When the piece ends — the next one starts, or the capture ends | Frames written and tracked, the last frame, and `too_few_to_join` when fewer than six were tracked (`MIN_PIECE_FRAMES`: two disjoint halves of at least three) |

A capture that was never paused and never lost tracking has no piece
directory and is byte for byte what it always was. The reader
(`read_capture_sequence`) checks each piece against the one before it — its
number, that it starts at the frame after the last one on disk, and that a
piece after a loss names exactly the loss record of the run before it, by its
bytes — and refuses the capture rather than guess. It hands a capture in pieces
over as pieces (`CaptureSequence.pieces`), never as one chain: asking it for
the old boundary list refuses, because a piece is not a small step from the
frame before it. A capture written before 2026-09-30 reads as before, and its
pause and recovery segments are pieces whose joins are their recorded bridges.

## Scanning in pieces: the scan never waits (since 2026-09-30)

The owner's workflow for a part that cannot be seen whole: scan side A, Pause,
turn the part, Resume, keep scanning immediately, Stop, and let Reconstruct join
the pieces. Their rules still apply: "if we can't place it, then just throw it
out", and a tracking loss must never end the scan.

Live joining cannot carry that workflow by itself. The replays of 2026-09-30
("Every delivery held while searching", below) showed why: a hand-held partial
view places to about a degree and 2–4 mm at the camera, two searches have to
agree to within 1.95 mm before anything joins, and loosening that tolerance
lets wrong joins in — two searches over the same moment's frames confirmed a
placement 36 mm from the right one. So live joining stays best-effort, and the
operator never waits on it.

**A Resume, and a tracking loss, start a new piece at once.** The first frame
after Resume — or after the loss record is on disk — is the first frame of the
next piece: its directory and `piece.json` are published before it is written,
and it and every frame after it are written, counted and tracked by a fresh
tracker anchored on that first frame, under every ordinary gate. A frame that
tracker cannot place is left out of the model as any refused frame is (it is on
disk); three in a row is a tracking loss, which starts the next piece. Nothing
is held, and nothing waits.

**The live search is best-effort, in the background.** While the current piece
is not joined, and the joined model has at least eight frames to search
against, the capture searches for the piece in the joined model exactly as a
Resume did — the same relocalization, every gate, on its own thread, one
search at a time, at most half the wall clock (max(0.5 s, *d*) after a search
that took *d*) — over a snapshot of the newest twelve of the piece's tracked
frames, kept in a window of 24 (`HELD_FRAMES`). The confirmation rule is
unchanged (`CONFIRMATION_RULE`): an accepted search joins the piece only when a
later search, sharing frames with it and holding at least one frame tracked
after its answer came back, is accepted too and puts every frame both held in
the same place; it is withdrawn if a later search puts the shared frames
somewhere else, or once its frames have all left the window. Three things a
Resume used to need are gone, because the frames are now placed by the piece's
own tracker and are on disk in the piece's own coordinates: no answer is too
old to use (no 5 s or 12-frame staleness), and the held frames are never
restarted or cut (the piece's tracker decides which frames chain).

**A confirmed join** is written first, as `join.json` beside the piece record
— the placement of the piece's first frame against the newest frame of the
joined model, with the accepted relocalization, the confirmation and the
search's own record — and only then do the piece's frames join the live model.
The card says `PIECE 2 — JOINED`; a join that cannot be recorded joins nothing,
and the piece stays for Reconstruct. Reconstruct re-checks every live join
before it uses it.

**What the operator sees.** While a piece is not joined the card says
`PIECE 2 — NOT JOINED YET`, "Piece 2 — keep scanning; it will be joined to the
rest when you reconstruct (sooner if the scanner recognises the overlap).", and
"Keep scanning."; while an acceptance waits for its confirmation, "Found it —
confirming, hold still" and "Hold still a moment." Its detail says how many of
the piece's frames are tracked, how many searches have run, and the last one's
reason. The model panel shows the piece being scanned on its own until it is
joined, then everything joined so far.

**When a piece ends** — the next one starts, or the capture ends —
`piece-end.json` records how many of its frames were written and tracked. A
piece that tracked fewer than six (`MIN_PIECE_FRAMES`) cannot be confirmed by
two disjoint halves of three: it is recorded as too short to join, the log
says so, and Reconstruct leaves it out. The capture's ending says how many
pieces it holds, and that Reconstruct registers each on its own and joins them
by evidence, leaving out with its reason any piece it cannot place safely.

What the operator should do is in "What the operator should do", at the end of
"Scanning in pieces" below.

## Joining the pieces at Reconstruct (since 2026-09-30)

Both entry points — `scanner3d reconstruct` and the window's Reconstruct —
hand a capture of more than one piece to `scanner3d.pieces.assemble_capture`:
pieces since 2026-09-30, and a capture written before then whose pause or
recovery segments carry bridges, which are read as pieces joined live. One
turntable axis cannot describe a reposition, so the turntable model is not
offered.

1. **Each piece is registered on its own** by the ordinary sweep registration
   (`reconstruct_sweep`): the live tracker's policy, frames it cannot place
   left out with their reasons, revisits and the joint refinement, in the
   piece's own coordinates. A piece with fewer than six placed frames is left
   out.
2. **The largest piece is the anchor.** Every other piece is searched for in
   the assembly so far by the same relocalization a Resume uses — the feature
   search, the refinement and every gate, including the ambiguity margin and
   the free-space contradiction — over windows of eight of its frames, every
   four, with offline budgets: three times the segment points (4,500), three
   times the reference (12,000 points), twice the RANSAC samples (400,000),
   and four times the refinement's iterations (200; it still has to
   converge). The accepted window with the most overlap says where the piece
   goes. The whole-piece placement is that placement refined by the same
   point-to-plane fit over every point of every frame of the piece that lands
   on the assembly, against every point of the assembly, and held to the
   search's convergence, residual, matched, used and overlap gates. (Every
   point, because a sample is a choice: fitted to samples, the same frames of
   20260930-160546's pieces moved 0.3–1.0 degrees with the sample.)
3. **Self-confirmation replaces two agreeing searches.** The piece's frames
   that land on the assembly are split into two disjoint halves — alternate
   frames, so each covers what the piece showed — and each half is placed
   again independently: searched for from nothing, then refined over its own
   frames the same way. Both must be accepted, and both must put the piece's
   own surface where the whole piece puts it: every point of every placed
   frame of the piece, moved by the half's placement instead of the whole's,
   within 2.0 mm RMS (`HALF_SURFACE_RMS_MM`). The RMS, the largest move and
   the angle between the two placements are reported either way. (A split
   into earlier and later frames refused a piece the search had placed within
   0.23 degrees of the truth: the later frames alone were ambiguous, the view
   failing rather than the placement.)
4. **A live join is re-checked the same way.** Its placement stands in for the
   search's; the refinement must leave it where it was, within the
   relocalization's same-placement tolerance (3 degrees and 1.95 mm at the
   camera), and the halves must confirm it. A live join that does not confirm
   is not used and the piece is searched for offline instead.
   `--ignore-live-joins` sets every recorded join aside, to compare what the
   evidence alone does.

Until 2026-10-01 the halves were held to the relocalization's same-placement
tolerance at the camera — 3 degrees and 1.95 mm between the camera poses the
two placements give each frame. About 22 cm from the part that is spent by
half a degree of rotation about it, and a hand-held partial view places to
about a degree, so it left out pieces whose halves agreed on the part to a
millimetre or so (below). The owner's decision on 2026-10-01: a join has to be
RIGHT, and the joint refinement across the pieces makes it precise afterwards;
every wrong placement measured so far was far off — 8.7 degrees and 36 mm, 15
degrees and 64 mm, half turns. Every other gate is as it was.
5. **Greedy, best first.** Of the pieces that confirm, the one with the most
   frames on the assembly joins first, and the rest are tried again against
   the grown assembly. A piece that cannot be joined safely is left out with
   its reason; its frames are among the dropped ones, as `piece_not_joined`.
   The largest joined assembly is what is exported.
6. **One joint refinement over every placed frame of every joined piece**:
   neighbour pairs within a piece, and revisit pairs across pieces wherever
   they sit in the sequence, so the frames that overlap across a seam are what
   tighten it — adopted only if withheld revisits agree.

The CLI prints one line per piece — `the anchor`, `joined live`, `joined
offline` or `LEFT OUT` with the reason, the halves and their spread, and how a
recorded join compared — and `reconstruction.json` carries the same under
`pieces`, with each piece's placement, the refinement and the halves; the
window logs the same lines. A capture in pieces whose pieces all join is
exported whole; one with a piece left out is exported without it, and says so.

### Known truth: two pieces, a quarter turn apart

`tests/partial_overlap_scene.py`'s scenes (see "Known truth: synthetic scans
in pieces" below): a first pass of 24 frames along one side, the object turned
90 degrees and moved a few millimetres, and a second pass, each piece
registered by the live tracker alone. "Overlap" is the share of the second
pass within 1.95 mm of the first. The error against the truth is each frame of
piece 2 as joined against where it truly is, measured on that frame's own
points (RMS), with the worst rotation; it includes each piece's own tracking
drift. The halves are each half's placement against the whole's, on the
piece's own surface (RMS), with the angle between them. Run on 2026-10-01
with the surface criterion; every outcome is the one the camera criterion
gave on the scenes run under both.

| Second pass (24 frames unless noted) | Overlap | Outcome | Piece 2 against the truth | Halves against the whole |
| --- | --- | --- | --- | --- |
| Ramp object, across the corner, low | 0.68 | Joined | median 0.91 mm, worst 0.96 mm; ≤ 0.33° | 0.05 mm (0.07°), 0.04 mm (0.04°) |
| Ramp object, across the corner, higher, 16 frames | 0.75 | Joined | median 0.91 mm, worst 0.94 mm; ≤ 0.18° | 0.03 mm (0.05°), 0.04 mm (0.04°) |
| Ramp object, further round and higher, 16 frames | 0.73 | Joined | median 0.97 mm, worst 1.01 mm; ≤ 0.22° | 0.04 mm (0.06°), 0.06 mm (0.09°) |
| Ramp object, 45° round | 0.80 | Joined | median 0.62 mm, worst 0.71 mm; ≤ 0.34° | 0.03 mm (0.03°), 0.03 mm (0.03°) |
| Ramp object, 60° round | 0.72 | Joined | median 1.01 mm, worst 1.05 mm; ≤ 0.16° | 0.03 mm (0.03°), 0.03 mm (0.02°) |
| Ramp object, 75° round | 0.64 | Joined | median 0.59 mm, worst 1.03 mm; ≤ 0.34° | 0.05 mm (0.06°), 0.10 mm (0.17°) |
| Ramp object, 90° round | 0.57 | Joined | median 0.76 mm, worst 2.13 mm; ≤ 0.38° | 0.17 mm (0.12°), 0.21 mm (0.16°) |
| Ramp object, 110° round | 0.49 | Joined | median 0.70 mm, worst 1.85 mm; ≤ 0.27° | 0.36 mm (0.11°), 0.32 mm (0.02°) |
| Ramp object, 125° round | 0.42 | Joined | median 1.09 mm, worst 1.15 mm; ≤ 0.61° | 0.15 mm (0.03°), 0.30 mm (0.24°) |
| Ramp object, 150° round and high: its tops shared | 0.56 | Joined | median 0.55 mm, worst 0.60 mm; ≤ 0.23° | 0.10 mm (0.03°), 0.12 mm (0.11°) |
| Ramp object, whole object turned 120° and seen again | 1.00 | Joined | median 0.76 mm, worst 1.78 mm; ≤ 0.12° | 0.04 mm (0.07°), 0.04 mm (0.03°) |
| Tall object, across the corner | 0.60 | Joined | median 0.27 mm, worst 0.31 mm; ≤ 0.18° | 0.05 mm (0.03°), 0.02 mm (0.02°) |
| Tall object, 75° round | 0.50 | Joined | median 0.31 mm, worst 0.41 mm; ≤ 0.32° | 0.03 mm (0.05°), 0.05 mm (0.06°) |
| Target, across the corner | 0.76 | Joined | median 0.33 mm, worst 0.40 mm; ≤ 0.30° | 0.04 mm (0.05°), 0.03 mm (0.01°) |
| Ramp object across the corner, low, 16 frames | 0.68 | Left out: one half's search did not converge | | 0.06 mm (0.07°), not placed |
| Tall object across the corner, 16 frames | 0.60 | Left out: one half not placed | | not placed, 0.04 mm (0.05°) |
| Tall object, 90° and 105° round | 0.43, 0.39 | Left out: no window placed (ambiguous) | | |
| Target, a never-seen side, from 120°, 150° (16 and 24 frames), 180° | 0.46–0.59 | Left out: no window placed (the free-space contradiction, or ambiguous) | | |
| Target, a never-seen side, from 210° | 0.54 | Left out: one half not placed | | 0.07 mm (0.08°), not placed |
| Plain box, a new side (16 frames; and from 180°) and across the corner | 0.38–0.54 | Left out: no window placed (ambiguous) — from 180° and across the corner the second pass held more placed frames, so it was the anchor and the first was left out | | |
| One flat face | 1.00 | Left out: no window placed | | |

No piece was joined in the wrong place: every frame of every joined piece is
within 2.2 mm RMS of the truth on its own points, and within 0.61 degrees. The
two pieces left out with one half placed were placed right (0.12 and 0.15
degrees, under a millimetre, from the truth); one half could not be placed. On
synthetic scans the halves agree to 0.4 mm RMS or better wherever both are
placed, so the change of criterion moved none of these outcomes.

### The real captures, joined offline

Replayed from their saved frames with `scanner3d reconstruct` (scipy, depth
band 60–300); nothing was written under the capture folders. 20260928-150210
was never scanned in pieces, so each of its two Resumes was rebuilt as a
two-piece capture in a scratch folder: piece 1 its 109 frames, piece 2 that
Resume's deliveries from `diagnostics/`. Every piece now joins; under the
camera criterion two of them were left out.

| Capture, piece | Joined | Halves against the whole, on the piece's surface | At the camera (until 2026-10-01) |
| --- | --- | --- | --- |
| 150210 second Resume (deliveries 309–361, 53 frames) | Offline: 49 frames on the first 109 at 0.78 overlap | 0.26 mm RMS (0.54 at most, 0.11°); 0.29 mm RMS (1.08, 0.27°) | Joined: 0.62 mm and 1.27 mm |
| 150210 first Resume: the first 109 frames, joined to the Resume piece (deliveries 133–303, 163 of 171 frames placed, the larger, so the anchor) | Offline: 109 frames at 0.89 overlap | 0.36 mm RMS (1.65, 0.46°); 1.09 mm RMS (3.91, 1.63°) | Left out: 2.27 mm and 5.99 mm |
| 160546 piece 2, the recovered frames 91–111 | Offline: 21 frames at 0.97 overlap | 0.26 mm RMS (0.50, 0.20°); 0.26 mm RMS (0.47, 0.17°) | Joined: 0.62 mm and 0.70 mm |
| 160546 piece 3, the Resume, 112–139 | Offline: 27 frames at 0.84 overlap | 1.49 mm RMS (3.83, 1.66°); 0.81 mm RMS (2.06, 0.95°) | Left out: 6.32 mm and 3.54 mm |

20260930-160546 comes out the same with its recorded bridges in use or set
aside: neither bridge is confirmed (below), and both pieces are joined
offline — piece 3 first, to piece 1 alone, as the piece with more frames on
the assembly, then piece 2. The joint refinement across all three was adopted
(withheld pairs 0.191 to 0.159 mm), and readiness then refused the 132 frames
for coverage: 0.45 of the surface seen from two directions, against 0.50.
20260928-150210's second Resume passed readiness (162 frames, the joint
refinement adopted, withheld pairs 0.100 to 0.091 mm); its first Resume was
refused for coverage (0.38 against 0.50) after the joint refinement was
adopted (0.127 to 0.112 mm).

**Are the two new joins right?** Neither capture has a truth, so each was held
against independent evidence.

- 160546's Resume piece, against the live capture's own poses (its journal
  records every tracked frame's pose; mapped into the assembly through frames
  0–79 of piece 1): the 16 frames of piece 3 that were tracked live sit, as
  joined offline, within 2.13 mm RMS (median) and 3.14 mm (worst) of where the
  live capture had them, measured on each frame's own points, 0.5–1.0 degrees
  apart. Piece 1's own frames 0–79 sit 1.67 mm (median) from their live poses
  on the same measure. A wrong join would be tens of millimetres off.
- 150210's first Resume, against searches the other way round: eight-frame
  windows of the Resume piece searched for in the first 109 frames, every six
  deliveries. The 13 accepted from delivery 175 to 302 put the first side
  within 0.7–3.0 degrees and 0.9–4.3 mm RMS (on its own points) of the join.
  The 6 accepted from 133 to 170 put it 17 degrees and 40 mm RMS away — all
  of them, consistently — because the Resume piece's own registration is
  broken there: it could not place delivery 170, and registered 171 to 172 as
  a step of 17.0 degrees and 72 mm where fitting the two frames directly gives
  4.0 degrees and 6 mm (residual 0.29). The join agrees with the Resume piece
  after that break, which is two thirds of it; the 37 frames before it are 17
  degrees out inside the anchor itself, joined or not. Neither the halves nor
  any gate of the join can see a fault inside the anchor, and this one was
  already in the Resume piece's own registration (the sweep registration every
  piece starts from); readiness refused this capture for coverage, so nothing
  was published.

How the live bridges compare. The recovery bridge relates frame 91 to frame
87, and composed through frame 87's offline pose it puts piece 2 15.2 degrees
and 64 mm from the offline placement — but the offline registration of piece 1
places frames 85–87 15–16 degrees from where live tracking had them (the
capture's journal records every live pose: frames 0–72 agree with their
offline poses to within 1.2 degrees, and the two part from frame 76 on, 1.8–2.5
degrees at 76–79 and 5.3 at 81, the stretch where live tracking was about to
lose the object and the offline registration left out frames 80 and 82–84),
and mapped through the live poses of frames 0–79 instead, the live bridge
agrees with the offline placement to 0.74 degrees and 1.17 mm. The live
recovery was right; a recorded join is only as good as the offline pose of the
one frame it was recorded against. The pause bridge relates frame 112 to frame
111, which is in piece 2 and not yet placed when piece 3 joins, so it is not
compared; mapped through the live poses of frames 0–79, the live capture's
poses of piece 3 agree with its offline join as above.

## Until 2026-09-30: recovering by holding frames back

Until 2026-09-30 (the change above) a loss froze the scan and the frames after it
were held back while the capture searched for the object, and a Resume did the
same. What follows is that history, kept because the search, its throttle and
its confirmation rule are still what joins a piece live.


Once — and only once — `tracking-loss.json` is on disk, the capture enters a
distinct state, `recovering_tracking`, and looks for the object again. Stop and
both previews keep working at the ordinary rate, and Pause stays disabled and
relabelled `Pause (recovering tracking)`.

What it does is what a **Resume** after a pause does, because the problem is the
same problem: a small segment of frames has to be placed against a model it is
not a small step away from.

- The frames it collects are held in memory in the same bounded container, with
  the same frame and byte ceilings and the same sliding drop of the oldest
  frame. None of them is written, counted, posed or drawn. Since 2026-09-30
  that is every delivery, including those that arrive while a search runs
  (see "Every delivery held while searching").
- Each is chained to the one before it by the same judged local edge.
- The placement comes from the same strict global relocalization against the
  accepted model, off the stream thread, with the same overlap, residual,
  matched and used fractions, convergence, coarse ambiguity margin, runner-up
  margin and agreement from every held frame.

Nothing is relaxed, bypassed or duplicated to make a recovery succeed. If fewer
than `MIN_PAUSE_REFERENCE_CLOUDS` frames had aligned before the loss there is no
model to recognise the object by, and no search is attempted at all — the
capture says so at once.

### Until 2026-09-24: once, within bounds

The recovery used to be bounded exactly as an operator's Resume is, by
`relocalize.MAX_ATTEMPTS` (eight searches) and `MAX_TENTATIVE_SECONDS` (180 s),
and when either ran out the loss simply stood: the window said
`TRACKING LOST and NOT recovered`, the held frames were dropped and nothing more
was written until Stop. The clock was checked before every piece of work and
before any answer was looked at, so that a run of unusable frames or a search
that never came back could not keep the capture in `recovering_tracking`, and an
answer that arrived accepted after the deadline was dropped unlooked-at.

The reasoning was that nobody had asked for the recovery and nobody would end
one that was getting nowhere. Capture `/home/ben/scans/scan/20260924-144314`
showed what that cost. Frames 0–42 tracked; the operator got too close, tracking
was lost on frames 43–45 and recovered into `segment-0001`; it was lost again on
frames 50–52, and the second recovery spent its eight searches in five seconds
(25 deliveries). The owner went on scanning for another fourteen seconds (64
deliveries) into a capture that had stopped looking, and then pressed Stop on a
folder the reader refused whole. In their words: "I think I got too close, but
I would expect it to pick back up once I moved out - not just kill the whole
scan."

### Since 2026-09-24: until it is found, or Stop

The owner's decision, the same day: a recovery ends only when a relocalization
is accepted and published, or when the operator presses Stop (or the capture's
own frame count or 900-second stream ceiling ends the capture). The attempt
ceiling and the time ceiling are no longer reasons to end it — nor, since
2026-09-28, an operator's Resume (see "A Resume searches until it finds it") —
and every segment records that they did not bound its search
(`recovery_search.not_applied`, `resume_search.not_applied`).

What bounds a recovery now is what the looking may cost and how old an answer
may be. The numbers are `scanner3d.gui.RECOVERY_*`, and the measurements behind
them are this host replaying 20260924-144314's own frames: a search takes 0.32 to
1.00 s (median 0.53 s) on the default scipy backend, 0.65 s on numpy and 5.1 s
on pure python, and deprojecting and chaining one held frame costs about 0.08 s
on the stream thread — less than the 0.13 s an ordinary tracked frame costs.

Since 2026-09-28 a search on the scipy backend also runs the partial-overlap
feature search (see "Scanning in pieces"): 0.8–1.5 s, median 1.1 s, replaying
this capture and 20260928-150210, up to 2.6 s with the host loaded by other
work, and up to 4.2 s (median 2.3 s) with it loaded twice as heavily. Since
2026-09-29 the same search, deciding exactly the same things, takes about a
third of that: 0.3–0.4 s (see "What a search costs"). None of the bounds below
moved for either; a slow search costs a hand-held scan more than its own time
(see "Both Resumes, replayed through the capture itself").

- **One search at a time, on its own thread, and only with new evidence.** A
  search starts only when at least three frames are held, at least one frame has
  been held since the last search started, and no search is running. Until
  2026-09-30 frames that arrived while one was running were not held; since
  then they are, and each search is over a snapshot of the newest twelve (see
  "Every delivery held while searching").
- **Throttled by its own cost.** After a search that took *d* seconds the next
  may not start for another max(0.5 s, *d*) — searching occupies at most half the
  wall clock (`RECOVERY_SEARCH_DUTY`), and at most about one search a second on
  this host. A thread still contends for the interpreter lock with the stream
  thread and the window, and a recovery that searched back to back for minutes
  would take that time from the previews.
- **Stale answers are dropped, and the search is made again.** An answer is used
  only while it still describes where the scanner is: one that comes back more
  than 5 s after its search started (`RECOVERY_STALE_SECONDS`), or after more
  than 12 selected frames have been delivered (`RECOVERY_STALE_FRAMES`, a whole
  held segment's worth), is dropped unlooked-at — accepted or not, exactly as the
  old deadline dropped a late answer — and the next search is made over newer
  frames. On pure python a search is slower than those bounds at the MINI's full
  frame rate, and the status says so; nothing else is done about it.
- **The held segment follows the scanner.** One frame that will not chain to
  the last held frame is skipped, as a Resume skips it. Two in a row
  (`RECOVERY_RESTART_AFTER`) mean the scanner has moved on from what is held, and
  the held frames are dropped and a new segment starts from the newest frame.
  Without that, every later frame would be measured against a frame the scanner
  has left behind and fail, and the recovery would sit where it is until the
  capture ended. (Replaying 20260924-144314's second loss, the held frames stop
  chaining at delivery 133, fourteen seconds after the loss.) Since 2026-09-30
  the two are always consecutive deliveries, so a restart is the chain itself
  failing; until then the first frame after a search's dropped deliveries had
  to reach across the gap, and five of the seven restarts in the live Resume
  of 20260930-160546 began there.
- **A search that never comes back** is neither waited for nor doubled: a second
  search queued behind it on the one thread would change nothing. The status
  says how long it has been running, and Stop ends the capture as always.

### An accepted search has to be confirmed by a later one

Retrying without a limit gives a chance fit more chances, and 20260924-144314
measured how real that is. Replaying its first loss offline through the same
pieces (the replay reproduces the live bridge to 0.000 degrees and 0.000 mm),
four windows drawn from the same ten held deliveries were each ACCEPTED —
residual 0.49 to 1.01, runner-up margins 1.5x to 3.5x — and put the same frames
6.8 to 13.2 degrees and 4.4 to 29.9 mm apart. The live capture published one of
them (deliveries 47, 48, 49 and 53, which became frames 46–49; residual 0.489,
margin 3.53x); adding any one of the next three deliveries to it made the coarse
search ambiguous. At most one of those placements can be right.

So an accepted search now joins the scan only when a later search — sharing
frames with it and holding at least one frame it did not — is accepted too and
places every frame both held within the relocalization's own same-placement
tolerance (3 degrees and three noise floors, 1.95 mm):
`relocalize.placement_agreement`. No gate was lowered to pay for this. It costs
one more search — about a second when this was written, a third of a second
since 2026-09-29 — on a recovery that works.

Until 2026-09-30 only the NEXT search could confirm it, and any refusal
withdrew it. Since then (`CONFIRMATION_RULE`, written into every segment) an
acceptance waits until one of three things happens:

- a later accepted search that shares its frames puts them in the same place:
  it is confirmed, and the frames that search was over are published;
- a later search that shares its frames puts them somewhere else — an
  acceptance elsewhere, or a refusal whose best refined placement is elsewhere
  (a refusal says a gate did not clear, and where its best placement put the
  shared frames is still a measurement): it is withdrawn, and a later
  acceptance becomes the one waiting;
- its frames leave the held frames — any of them cut from the chain (the cut
  says the frames before it do not belong with those after), or all of them
  dropped by a restart or slid out of the held window: it is withdrawn.

A refusal that places nothing, or places the shared frames where the
acceptance did, leaves it waiting. The search that confirms it is an ordinary
search, at the throttle's pace, and it has to hold at least one frame
delivered after the acceptance's answer came back — as the next search always
did while the frames arriving during a search were dropped. Without that, two
searches over the same moment's frames can confirm each other. Replaying
20260928-150210's first Resume with every frame held and the confirming search
started the moment the first answer came back (a first version of this
change), two searches over deliveries 172–183 and 177–189 agreed to 0.38
degrees and 1.05 mm and published a placement 8.7 degrees and 36 mm from where
the frames that follow put the same chain (190–201: overlap 0.85, runner-up
5.3x; 205–216: 0.94, 6.9x; a search over 177–201 as one chain is refused as
ambiguous, and its best placement is within 1.1 degrees and 3.9 mm of theirs
and 8.1 degrees and 36 mm from the published one). The old code accepted views
of that stretch too, and never two alike. Its snapshot
is the newest twelve when they include three of the acceptance's frames;
otherwise — the search that found it was slow, or one after it was refused —
the twelve from three of its newest, then two, then one, as the searches go
on: each holding a frame delivered after the acceptance's answer, and a frame
newer than the last search held, so no search repeats another's evidence.

The same finding applies to an operator's Resume, and the owner decided the
same day that a Resume must confirm too. It uses the same rule, implemented
once (the capture's `confirm_acceptance`). Until 2026-09-28 a Resume otherwise
kept its own schedule — a search at every newly held frame, no throttle, a
first acceptance used whatever its age, only a confirming answer dropped when
stale — and its budget of eight searches or 180 seconds, with one allowance: an
acceptance found inside the budget was always allowed the one search that could
confirm it. Since 2026-09-28 it searches exactly as a recovery does (next
section). The staleness rule has a cost on the pure-python compute backend,
whose searches take about 5.1 s on this host: every answer arrives past the
5 s it is trusted for, so neither a Resume nor a recovery can publish there.
The default backend's searches took 0.3 to 1.0 s, 0.8 to 1.5 s with the
partial-overlap feature search (2026-09-28), and 0.3 to 0.4 s since
2026-09-29. While an acceptance waits for its confirmation the panel says
"Found it — confirming, hold still" (until 2026-09-30, "Found a placement;
confirming it with the next frames…").

### A Resume searches until it finds it (since 2026-09-28)

Capture 20260928-150210's first Resume spent its eight searches in eleven
seconds, every one refused, and the Resume ended with the operator still
showing the scanner the part. The owner's decision the same day: a Resume ends
only when a placement is accepted, confirmed and published, when the operator
pauses again, or when the capture ends — Stop, its own frame count, or the
900-second stream ceiling. Pause and Stop work at any moment, a search running
or not: a Pause abandons a running search (its answer reaches nothing) and the
next Resume starts again from nothing held.

It searches by the recovery's rules, implemented once for both:

- one search at a time, only once a frame has been held since the last one
  started, and throttled by its own cost — max(0.5 s, *d*) after a search that
  took *d* seconds;
- every answer more than 5 s or 12 selected frames old is dropped unlooked-at
  and the search made again — a first acceptance too, which a Resume used to
  take whatever its age;
- one frame that will not chain to the last held frame is skipped, and two in
  a row restart the held frames from the newest (a Resume used to skip every
  such frame: 20260928-150210's first Resume skipped six in a row and then
  chained a frame that did not belong — below);
- an acceptance joins only when a later search confirms it (the next one,
  until 2026-09-30), and there is no extra confirming search any more, because
  there is no budget for it to be an exception to.

The one way a Resume still ends by itself is a frame so large that the three a
search needs do not fit in `MAX_TENTATIVE_BYTES`: no search can ever be made,
so it says so once, spends nothing more, and asks for Pause twice or Stop.
`MAX_ATTEMPTS` and `MAX_TENTATIVE_SECONDS` stay in `relocalize` and in every
record's thresholds, so a record written under the old budget can still be
read against it; every Resume segment's `resume_search` names them under
`not_applied` and records what its search did — seconds and deliveries since
Resume, searches, stale answers dropped, unconfirmed acceptances, segment
restarts and chain cuts.

The card says "Searching for 14 s • 9 search(es) so far." (or "Found it —
confirming, hold still"), what to do ("Hold still over something you've
already scanned — about 2 s is enough.", since 2026-09-30), and under it how
long it has been searching, how many searches it has made, how many frames are
held and how many have been delivered since Resume — none of them in the scan —
what to do if nothing comes ("Hold still over something you've already scanned
— about 2 s is enough — and if nothing comes, over another part of it that does
not look like the rest. Pause to reposition again; Stop ends the scan, and
every frame written before the pause is safe.") and the last search's reason.
It no longer says "search 3 of 8".

### Held frames that disagree are cut back to the newest run (since 2026-09-28)

The first Resume of 20260928-150210 (see "Scanning in pieces" below) failed on
one wrong link: the chain had joined delivery 145 to 135 as neighbours, at
residual 2.57 against the 2.60 gate. Every search holding frames from both
sides was refused, because part of what was held landed on the model and part
did not, and no later frame could change that: the wrong link stays in the
chain until the window slides past it.

The rule (`relocalize.CUT_RULE`, written into every segment's search record):
when a search is refused and, under its refined placement, some held frames
land on the model and some do not — some under the per-frame overlap gate
(`MIN_FRAME_OVERLAP`, 0.20) and some at or over it
(`relocalize.frames_disagree`) — the held chain is cut at its most strained
judged local link (`relocalize.weakest_link`) and only the frames after it are
kept, re-anchored on the first of them. An acceptance waiting for
confirmation any of whose frames the cut drops is withdrawn with them (until
2026-09-30 the refusal had already withdrawn it), so nothing found before the
cut can be confirmed by what is found after it. Since 2026-09-30 the cut is
made in the frames that search was over, and the frames held since it began,
which come after them, are kept with the newest run. A recovery applies the
same rule.

A link's strain is how close it came to its own gates: the largest of its
residual over the 2.60 residual gate, the 0.55 matched-fraction gate over its
matched fraction, and the 0.40 used-fraction gate over its used fraction; 1.0
is at a gate. Ties go to the newest link, because what is kept is what comes
after the cut and the scanner is where the newest frames are. Why the weakest
link, and not "the frames that place together under the refined candidate":

- Held frames are related to each other by nothing but these links, so frames
  that disagree about where they belong mean a link is wrong, and a wrong link
  that cleared its gates cleared them near the edge. Measured on both Resumes
  of 20260928-150210: every held link whose frame then landed where its
  neighbours did sat at strain 0.55–0.56; the four whose frames did not — into
  deliveries 145, 169 and 182 in the first Resume, 323 in the second — at
  0.87–0.99.
- The candidate's own split keeps the wrong frame. Under the placement that
  fitted 145 onwards, the misplaced 135 still overlapped the model by 0.22,
  above the per-frame gate, where 133 and 134 did not: the frames that "placed
  together" were 135 onwards, and the false link would have stayed in the
  chain. And a single frame's own placement is not measured precisely enough to
  hold it to the same-answer tolerance.

No local-link gate and no placement gate changed. The kept frames are searched
again as more arrive, under every gate, and an acceptance over them still needs
a later search to confirm it: a cut only ever removes held frames, so it can
delay a join and cannot make one.

What it does not catch: a search that is ACCEPTED while holding frames on both
sides of a wrong link, because the frame on the far side still overlaps the
model by the per-frame gate's 0.20. In one replay of that Resume with the
search times measured on a loaded host, a search over 135 and 145–155 was
accepted with 135 at 0.21. It was not confirmed — the held frames started again
two searches later — and 135 would have slid out of the window a confirming
search holds, but nothing here acts on an acceptance. The only lever there is
the per-frame gate, a placement gate, so it is left for the owner.

### Every delivery held while searching (2026-09-30)

Superseded the same day by pieces (see "Scanning in pieces: the scan never
waits"): nothing is held any more, and the live search runs over a window of
the piece's tracked frames instead. What follows is the change and its
measurements, which are why live joining is now best-effort.

Capture `/home/ben/scans/scan/20260930-160546`: a hand-held scan, tracking lost
at delivery 91 and recovered 4.4 s later, then a Pause, and a Resume at
delivery 144 that joined only 31.4 s later (the app said 32 s), at deliveries
264–282, after 17 searches. In the owner's words: "I tried, but nothing. I even
moved all the way back to the side I had scanned and it didn't track."

Each search took 0.5–1.6 s in the app (median about 1 s, measured from which
deliveries the capture dropped), and every delivery that arrived while one ran
was dropped — 69 of the Resume's 143. Eight searches were accepted and not confirmed: four
because the very next search was refused (one because the held frames
disagreed, one on the runner-up margin, two on convergence), three because the
held frames restarted before a second search could hold them — five of the
seven restarts began at the first frame after a search's dropped deliveries,
the scanner having moved on during the search — and one because the next
acceptance put the frames 3.4 mm elsewhere.

What changed (the capture's `TentativeSegment`, `start_search`,
`confirm_acceptance`, `take_answer`; `HELD_FRAMES`, `CONFIRM_SHARED_FRAMES`):

- **Every delivery is held**, including while a search runs, in a window of
  24 frames (`HELD_FRAMES`: twelve, and as many again as an answer is trusted
  for; 12.3 MB of this scanner's frames, inside `MAX_TENTATIVE_BYTES`). Each
  search is over a snapshot of the newest twelve — the size every search has
  always been decided over — re-anchored on its first frame, and the frames
  published if it is confirmed are exactly that snapshot. An answer is used
  only while every frame it was asked about is still held; one whose frames
  have been cut or restarted away is dropped and counted
  (`answers_about_frames_no_longer_held`). The stale rule (5 s, 12 frames) is
  unchanged, and so is every placement gate and every local-link gate.
- **An acceptance waits for a later search**, not only the next one — see "An
  accepted search has to be confirmed by a later one". The search that
  confirms it has to hold a frame delivered after its answer came back; the
  panel says "Found it — confirming, hold still".
- **What arrived while the confirming search ran follows the join**, down the
  ordinary route, in order — written, counted and tracked by the ordinary
  tracker — where it used to be dropped, leaving the tracker a gap to bridge.
- **A restart is the chain failing**: the two frames that must fail to chain
  are now consecutive deliveries, never the far side of a search.
- **The card says what helps**: "Hold still over something you've already
  scanned — about 2 s is enough." (a Resume), "Move back to something you've
  already scanned and hold still over it — about 2 s is enough; it will pick up
  automatically. Stop ends the scan." (a recovery).

**Replayed through the capture itself** — the diagnostics' recorded deliveries
at their recorded times, through the real capture closure, as in "Both
Resumes, replayed through the capture itself"; nothing written under the
capture folder. The replay was first checked against the live run: the old
code, with each search's answer made visible at the delivery the live one was
taken at, reproduces the capture exactly — the recovery over 95–97 and
103–107 with a bit-identical bridge, all 17 Resume searches with the same
outcomes and numbers, the join at delivery 286 over 264–282, and every tracked
pose (116 frames, 0.000 degrees and 0.000 mm apart).

The Resume, from the live model at the Pause (seeded with the live poses; the
100 frames before it match to 0.000 mm); "live timing" is each search's answer
visible after the live searches' own durations, in order:

| | Old | New |
| --- | --- | --- |
| Live timing | 31.4 s, deliveries 264–282 (the live run); none at the modelled timing | none |
| Fixed 0.5 / 0.7 / 0.96 / 1.2 / 1.6 s | 9.1 / 15.5 / 16.1 s / none / none | 11.5 / 10.6 / 16.1 s / none / none |
| The live durations, rotated by 3 / 6 / 9 / 12 | none / 14.2 / 10.6 / 11.9 s | none / 14.2 / 14.2 s / none |

"None" is no join in the 35 s the capture ran on after Resume. The modelled
live timing charges each search its whole time in flight; the live run's own
throttle saw a little less, which is how it reached its 17th search, and the
old code replayed on the modelled timing does not join either. Holding every
frame did not make this Resume join sooner, and the reason is in the log: the
new code's accepted searches mostly failed to confirm one another by
disagreeing, over frames both held, by just more than the 1.95 mm tolerance —
2.5, 3.5 and 4.1 mm at the live timing, with rotations of 0.9–2.1 degrees —
and the old code's did the same (3.4 mm live). Its joins, where it made them
(177–212), agree with each other as closely as the old code's joins agree with
each other (median worst 0.8 degrees and 3.1 mm over the frames around the
joins, against 1.0 degrees and 3.1 mm) and with the live run's own accepted
search over 166–184 to within 0.5–0.9 degrees and 1.9–2.6 mm. The new code
tracks on from every join until delivery 241–243, where the operator moved
16–46 mm between frames and the ordinary tracker loses the object — as the old
code does wherever it gets that far; the live Resume was still searching then.
In four of the old code's six joins the tracker lost the object within ten
deliveries, across the gap its dropped frames left.

A first version of this change joined this Resume in 6.2–15.1 s at every
timing, 10.2 s at the live one. It started the confirming search the moment
the first answer came back, over the newest twelve frames — seven of them the
first search's and the five delivered by the time it answered, nothing from
the view the scanner reached a second later. Replaying 20260928-150210
(below), two such searches over deliveries
172–183 and 177–189 agreed and published a placement 8.7 degrees and 36 mm
from the right one: a view that sits on the model better in the wrong place
(overlap 0.6–0.7) than in the right one (0.3–0.5), confirmed by a second
look at the same view a second later. That is why the search that confirms an
acceptance now runs at the ordinary pace and must hold a frame delivered after
the answer: with it, the same replay joins in the right place, and this Resume
does not join faster than the old code did. What this capture needed to join
sooner was two searches that agree within the tolerance, and a hand-held
partial view places to about a degree and 2–4 mm at the camera (see "Known
truth" below), so the tolerance, not the held frames, is what it waited on.
Changing it is the owner's decision; nothing here changed it.

The first recovery (from the start of the capture, the loss at delivery 91):

| | Old | New |
| --- | --- | --- |
| Live timing | 4.4 s, deliveries 95–97 and 103–107 (the live run) | 4.4 s, deliveries 95–106 |
| Fixed 0.5 / 0.7 / 0.96 / 1.2 / 1.6 s | 5.8 / 4.0 / 4.8 s / none / none | 3.2 / 4.0 / 4.8 / 23.5 s / none |

("None": not by delivery 150, 14.6 s after the loss.) The new code publishes
every frame it held from 95 on, where the old one had dropped 98–102 during
its first search. After it, the ordinary tracker loses the object again at
delivery 118 in three of the new code's six timings, and at 112 or 118 in two
of the old code's — at 116 a 16.4 mm step, accepted live against a 15.6 mm
gate with a slightly different motion prior.

**20260928-150210 and 20260924-144314, replayed through the capture** at
1.0 s searches (the method of "Both Resumes, replayed through the capture
itself"), old against new:

| | Old | New |
| --- | --- | --- |
| First Resume | 6.2 s, 142–155; 0.32 degrees and 1.57 mm from the from-145 placement | 8.1 s, 153–164; 1.42 degrees and 3.48 mm from it, within 0.8–1.4 degrees and 1.7–2.5 mm of the old code's joins over the frames both hold |
| First Resume, live chain | 8.1 s, 145–165 | none: four searches over 194–232, overlap 0.89–0.94, runner-up 5.9–6.6x, each missed the tolerance against the one before by 0.02–0.14 mm |
| Second Resume | 4.0 s, 309–321 | 6.2 s, 318–329, confirmed at 0.15 degrees and 0.39 mm |
| 20260924-144314 | nothing published | nothing published |

No join in the wrong place, and fewer joins: the confirming search now shares
its frames with the one before it at the end of that one's segment, where two
placements of a partial view differ most. The synthetic suite — every refusal
case — gives records identical bit for bit, because the relocalization is
unchanged (the module is byte for byte the 2026-09-29 one).

**The refinement's iteration cap stays at 50.** Raising it was evaluated at 100
and 200 iterations on the 196 searches of the 20260928-150210 and
20260924-144314 replays, the 114 of the synthetic suite, and 104 from this
capture (all 19 the live capture made, and 85 from the replays): no search
changes between accepted and refused, but at 100 iterations four of the 196
and five synthetic refusal cases, and at 200 one and four, are refused for a
different set of reasons — searches that were not refused on convergence
alone — so the cap does not meet the bar of changing nothing but the searches
that fail only on convergence. Of the eight searches here refused on
convergence alone — the live Resume's seventh and fifteenth among them — seven
still do not converge at 100 or 200 iterations (the winning refinement is
still moving at the cap: a slow drift, not a search one iteration short), so a
higher cap would not have shortened the live Resume. The eighth, a search of
the first version's first recovery over 95–102, converges at 53 and is
accepted — 0.54 degrees and 2.15 mm from the acceptance before it, outside the
tolerance it would have had to confirm. The only convergence-only refusal
among the 196, in 20260924-144314, stays refused, for the runner-up margin too.

### What the operator is told

The status card says `TRACKING LOST — SEARCHING`, how long it has been
searching and how many frames have been left out of the scan so far (the three
written as tracking was lost, and every one delivered since) — or, once a
search has found the object, "Found it — confirming, hold still" — and what to
do: "Move back to something you've already scanned and hold still over it —
about 2 s is enough; it will pick up automatically. Stop ends the scan." (until
2026-09-30, "Move back so the scanner sees part of the object you have already
scanned; …"). The detail line under it names
the frame everything up to which is kept, how many frames are held, how many
searches have run and the last one's reason. There is no countdown, because
there is no deadline; the operator's one decision is whether to go on showing
the scanner the object or to press Stop.

### When it works

One ordinary `segment-*` directory appears, atomically: the held frames, the
bridge record, and inside it a `recovery` object that **binds** the segment to
the loss it closes. Only after that publication returns does the capture clear
the lost banner, add the frames to the count and the model, and carry on
scanning into the new segment. Since 2026-09-30 the frames held after the
published ones — those that arrived while the confirming search ran — then
follow them down the ordinary route, in order: written, counted and tracked by
the ordinary tracker from the frame before them, under every ordinary gate,
as if they had just arrived (a Resume does the same). Until then they were
dropped, and the tracker had to bridge the gap they left. Pause becomes
available again once the model panel reports enough accepted geometry, exactly
as at the start of a capture.

The window says `TRACKING RECOVERED`, how long it took, names the segment, and
names **how many frames were excluded**. That last number matters: the folder
now holds more frames than the scan does, and the capture's ending — whether it
ran to its frame count or was stopped — reports the two apart: how many frames
are reconstructable, and how many further files are on disk purely as the
evidence for the loss. Excluded frames are never counted as part of the scan,
and the count the operator was last shown while it ran never silently falls.

A publication that fails does **not** report a recovery. It fails the capture,
the loss stands, and nothing was written.

| `recovery` field | What it is |
| --- | --- |
| `kind`, `schema_version` | Versioned apart from the bridge and the loss records: three different things |
| `loss_record` | The path *relative to the capture* of the record this closes, its byte count and its SHA-256. The path is compared against the one rebuilt from the run, never followed |
| `predecessor_frame_index`, `segment_start_frame_index` | Repeated from the bridge beside it, so the two can be checked against each other |
| `excluded_frames` | Every frame written while tracking was lost: name, index, byte count and SHA-256, checked against the bytes on disk |
| `limitations` | That the excluded frames are on disk and not in the sequence, and that the seam came from a relocalization rather than from aligning the pair |

Beside it, in the bridge's `evidence`, a recovery since 2026-09-24 also carries
`confirmation` — the frames the two searches shared, the worst rotation and
translation between their placements, the tolerance and a summary of the
earlier search — and `recovery_search`: the rules above as data (since
2026-09-30 also `frames_held_while_searching`, `frames_held` and
`frames_searched`), and what this recovery did under them (seconds since the
loss, frames delivered, searches, stale answers dropped, answers about frames
no longer held, acceptances not confirmed, segments restarted, chains cut).

### When it does not

It keeps looking. Nothing is written, the model stays frozen, and the card keeps
saying what would help. If the operator presses Stop — or the capture reaches
its frame count or the stream's 900-second ceiling — the capture ends with the
loss standing, cleanly: no failure, no dialog, the loss record on disk, the
project file saying the capture lost tracking, and an ending that says how many
frames will reconstruct and how many were left out.

The only recovery that still ends by itself is one that can never succeed: a
frame so large that the three a decision needs would break the byte ceiling.
That cannot happen with this scanner's 512000-byte frames; if it did, the window
would say `TRACKING LOST and NOT recovered` and why.

### More than one

A long capture can lose tracking more than once, including inside a segment a
previous recovery published, and every loss is recoverable, any number of times.
Each run keeps its own record and is closed by its own recovery, so a second
episode neither overwrites the first nor goes unrecorded. Ordinary operator
pauses before, between and after recovered losses are unaffected and are never
mistaken for recoveries. Nothing counts recoveries: the one ceiling in the path
is the 999 segment names a capture may take, and a capture's 900-second stream
ceiling allows at most about 580 recoveries even at the minimum of three failed
and four held frames each.

## What reconstruction does with a loss

`scanner3d.capture_sequence.read_capture_sequence` is the single authority on
what a capture folder holds, and both reconstruction entry points — the CLI's
`scanner3d reconstruct` and the window's Reconstruct — go through it. Neither
carries a check of its own.

It reads a capture as ordered **runs**: the root sweep, then each segment. For
each run that recorded a loss it hands over the frames up to
`last_aligned_frame_index` and no further, keeps the failed frames on disk and
out of the sequence, and then asks what follows.

**A recovery segment.** The segment immediately after the run has to close that
exact loss. Closing means all of this agrees with the bytes on disk: the named
loss record's location and SHA-256, the excluded frames' indices, lengths and
digests, the predecessor and start indices, and the relocalization and
local-chain evidence a pause boundary already has to carry.

**Anything else.** A recovery is not valid merely because a bridge happens to
follow a loss. The frames in between are frames no pose was ever accepted for, so
a reader that closed a loss on adjacency alone would be deciding where somebody's
scan resumes from directory order. A missing, duplicated, stale, reordered,
symlinked, mismatched, partially published or policy-inconsistent recovery — or
an ordinary pause segment where a recovery should be — refuses the whole
capture.

**Nothing at all: the capture ended there.** Until 2026-09-24 this was refused
too, word for word as a loss nothing closed. It is now the ordinary ending of a
capture that was stopped while it was still looking, and the owner's rule for a
frame nothing can place — "if we can't place it, then just throw it out" —
applies to it: the run is checked against its record exactly as a recovery
would check it (the prefix ends at the frame the record names, the frames after
it are exactly the streak it lists, none missing and none extra, and a loss in a
segment begins after that segment's published batch), and the capture is handed
over as far as the last frame that aligned, with the streak left out and a
limitation saying so (`CaptureSequence.ended_in_loss`). Nothing is placed across
it, because nothing comes after it. A capture in which nothing aligned before
its loss has nothing to hand over and is still refused, and so is one with a
frame after the streak the record does not account for — the 2026-08-28
capture's shape.

A recovered capture is handed over with each seam expressed as an ordinary
boundary, so a reconstruction uses the recorded transform *instead of* fitting
that pair, and with capture limitations naming the exclusion and the recovery.
Registering across the seam would hand adjacent ICP two frames that are not a
small step apart, which does not fail — it returns a small residual and a
confident transform for a placement that is nonsense. For the same reason a
capture with any bridge is never offered to the turntable model
(`scanner3d.turntable`), which takes no bridges and would place the two sides of
a reposition about one axis as though nothing had moved: it is registered frame
by frame, through its bridges. Both entry points print the reader's own account
of a folder that lost tracking — which frames are on disk and not in the scan,
and where the capture ended.

The readiness gate asks the same reader, so its tracking evidence is either
"unresolved" (the reader refused) or resolved with every loss closed except, at
most, the one the capture ended in.

Anything loss-record-shaped that cannot be read as a loss record is refused too:
a symlink, a directory, an unparseable or wrong-kind JSON, an unknown schema
version, a record whose own numbers contradict each other or its own failure
list. Schema 1 has exactly one policy and the reader enforces all of it rather
than accepting whatever the file claims: the threshold must be the one threshold
of three, the failures must be one consecutive run of that length carrying
non-blank bounded text, the `classified_by` statement must be the one this
version publishes — a record naming the projector, the camera or the object as
the source of the classification is refused, not believed — and the
no-pose-bridge limitation must be present, because it is the entire content of
the refusal. The one fallback that must never happen is "cannot read it, so the
capture is fine" — that fallback *is* the original failure.

Captures with no loss record are completely unaffected, including legacy
captures and ones with accepted pause/relocalization segments. Reading a healthy
capture costs one `stat` that finds nothing.

**Since 2026-09-30, a loss followed by a piece.** The run that lost tracking is
checked against its record exactly as above — the prefix ends at the frame the
record names, and the frames after it are exactly the streak it lists — and
the next run must be a piece started by that loss and bound to that record by
its location and the SHA-256 of its bytes. The prefix is that piece's frames,
the streak is excluded, and the next piece starts at the frame after the
streak. Nothing is placed across the loss on the strength of adjacency: the
pieces are joined by evidence at Reconstruct ("Joining the pieces at
Reconstruct"), and one that cannot be joined is left out.

### 20260924-144314, reconstructed

Refused whole until the reader change above. Now `scanner3d reconstruct` reads 47 frames —
0–42, then 46–49 through the `segment-0001` bridge — and leaves out 43–45 and
50–52 as the evidence for the two losses. Every frame was placed (1 anchor, 3
adjacent, 42 model, 1 bridge), none dropped; one revisit was found, so there is
no held-out closure score; the joint refinement was adopted (withheld revisit
pairs 0.187 → 0.178 mm, frames moved 0.49 mm median and 2.03 mm at most); and
readiness passed. What it does not establish is that the bridge is right: it is
the live capture's one accepted search, and the neighbouring windows above
placed the same frames elsewhere. Under the confirmation rule it would not have
been published.

Since 2026-09-30 a recorded bridge is a live join that Reconstruct re-checks by
two disjoint halves of at least three frames, and `segment-0001` holds four:
the piece is left out with that reason, and the reconstruction is frames 0–42.

Nor would searching longer have saved the second loss. Replaying every delivery
the capture kept after it (60 to 148, nineteen and a half seconds) through the
new rules — the same gates, no confirmation needed to count — no search was
accepted at all: every one but a single non-converged fit was refused by the
coarse ambiguity margin, at 1.00x to 1.14x against the 1.15 required. The view
never showed the scanner anything that sits only one way on the model. A
persistent recovery keeps the scan waiting for that view; it cannot supply it.

## Scanning in pieces

"I also need to be able to scan in pieces. So for like the chassis I want to
scan, I scan from one side, then rotate 90 degrees, scan from that side (plus
some overlap) and it should piece them together." (the owner, 2026-09-24)

Since 2026-09-30 there are two ways to start a piece, and neither waits:

- **Deliberately: Pause, turn the part, Resume.** Nothing is recorded while
  paused. The first frame after Resume starts the next piece, and scanning
  carries on at once.
- **Automatically: keep scanning through the turn.** When the view changes too
  much for tracking, three failed frames record a loss and the next frame
  starts the next piece.

Either way the piece is joined live if two searches agree on where it sits in
what is already scanned, and otherwise at Reconstruct, by the same search with
more to work with and confirmed by halves; a piece that cannot be placed safely
is left out with its reason (see "Scanning in pieces: the scan never waits" and
"Joining the pieces at Reconstruct" above). Until 2026-09-30 both routes held
the frames back until two searches in a row placed them, and published them as
a `segment-*` with its bridge.

Either way a piece joins only by overlap with what is already scanned. Bring the
part round so the scanner sees some of the first side together with the new one
— an edge, a corner, a feature that does not look like the rest of the object.
A flat face or a repeated pattern is refused rather than guessed at.

The sections below are the search both joins use, how it came to place a view
of a new side, what it costs, and what it did on the captures it was measured
on — most of them before 2026-09-30, when it was the only way a piece could
join.

### Until 2026-09-28 a view of a new side could not be placed at all

"I moved at ~.5cm/s and it seemed to map pretty well until we got to the
resume. Even going back to a 45 with the previous scan didn't seem to work."
(the owner, 2026-09-28)

Capture `/home/ben/scans/scan/20260928-150210`: 109 frames tracked, Pause, the
printed target turned about 90 degrees, Resume. All eight searches of that
Resume were refused, and so were all four of a second one after the target was
turned back to about 45 degrees: eleven for coarse ambiguity — the best
orientation only 1.00x to 1.13x ahead of a genuinely different one against the
1.15 margin — and one for a refinement that never converged. Replaying the
capture offline (the live tracker over the saved frames reproduces every live
pose to 0.0000 degrees and 0.0000 mm; the held batches are the diagnostic
deliveries in the order the Resume held them) reproduces every one of those
twelve refusals exactly.

The reason is where the candidates came from. Every placement a relocalization
considered was built from the two clouds' principal frames and centroids, plus
the 24 octahedral turns of them. That is right when the whole object is picked
up and put down — the held frames then show roughly the shape the model does —
and wrong for a view of a new side, whose centroid and axes have nothing to do
with the model's. Every candidate started tens of millimetres from any
placement, they all scored alike, and the ambiguity gate refused — correctly,
since none of the candidates it was offered was the placement.

### Since 2026-09-28: placements from local shape

`scanner3d.feature_search`, used by `scanner3d.relocalize` on the scipy compute
backend (the default "auto" resolves to it):

- Both clouds are reduced to a 2.5 mm voxel grid, each point's normal is fitted
  from its neighbours and turned towards the camera that saw it, and each point
  gets an FPFH descriptor — how the normals within 12.5 mm turn relative to each
  other, which rigid motion does not change.
- Descriptors are matched mutually, and RANSAC draws 200,000 three-pair samples
  from a fixed seed, drops any whose edge lengths disagree between the two
  sides, solves the rest in batches and keeps the 256 best supported.
- Hypotheses are refitted on their own inliers and SETTLED — a short, tightly
  gated point-to-plane fit on the voxel clouds — in order of how much of the
  whole segment they bring near the model, skipping any that is a spelling of
  one already settled, until eight distinct ones are. The four best
  principal-frame orientations are settled beside them: they still cover the
  object picked up whole.
- Every settled placement is scored by its MISFIT: each held point's squared
  distance to the scanned surface, capped at the overlap tolerance squared (the
  MSAC score), and ten times that cap where a majority of the model's own
  cameras saw straight through where the point would be.

It is deterministic (a fixed seed, stable sorts) and it only proposes. What
DECIDES is unchanged:

- The ambiguity gate keeps its meaning and its 1.15 margin: the best placement
  against the best genuinely different one, measured on the search's own score
  (the misfit; lower is better, the margin is the rival's over the best's, as
  the coarse score's always was). "Genuinely different" is the same-placement
  tolerance two searches are held to — 3 degrees and 1.95 mm — judged where
  each candidate ends once refined, so two spellings of one placement are never
  called rivals.
- The refinement is the same ICP, and every gate after it is unchanged:
  convergence, residual, matched and used fractions, overlap, the refined
  runner-up margin, every held frame agreeing. So is the two-search
  confirmation a capture publishes under.

And two gates were added, each because a measurement showed a wrong join
getting through without it:

- **The search's leader has to win the refinement.** The search ranks by how
  the whole segment lands; the refinement's winner is the smallest trimmed
  residual. Where they disagree there is no single answer, and the 2026-08-28
  bridge was exactly a smaller residual over a placement that covered less.
- **Nothing the scan already looked through** (`MAX_CONTRADICTED`, 2%). On a
  real scan in pieces the TRUE placement leaves the new side uncovered — the
  model never saw it — and on an object nearly the same turned half round, the
  wrong placement lays the new side onto the old one and wins every surface
  measure there is. Measured on a synthetic stand-in for the printed target
  (below), turned 90 degrees and seen from a side the first pass never saw: the
  half-turned placement had misfit 1.19 against the truth's 1.48 and a refined
  residual of 0.29 against 0.54, and without this gate two searches in a row
  accepted it and agreed — a confirmed join, the object upside down. What gave
  it away was free space: it put 2.7–4.7% of the held frames in front of
  surfaces a majority of the model's views saw behind them. The truth put 0.0%
  there, and every placement the real captures below confirmed at most 0.9%. A
  single view seeing through a point does not count: a 900-point frame steps
  over thin detail, and with one view deciding, the frames of 20260924-144314's
  own model "contradicted" each other on 15–24% of their points.

On the pure-python backend a relocalization already takes about five seconds —
past the age at which a capture trusts an answer — so the feature search is not
added there; the principal frames alone are ranked, as before, and every record
says why (`search.feature_search_skipped_because`).

### What a search costs

On 2026-09-28, on this host, on the scipy backend, a whole relocalization took
0.8–1.5 s (median 1.1 s) replaying the two captures below, 0.9–2.6 s (median
1.5 s) over 99 searches with the machine otherwise busy (load average 10–12
from other work), and 1.1–4.2 s (median 2.3 s) over the same 99 at load
average about 20.

Since 2026-09-29 the same search takes about a third of that, and decides
exactly what it decided. On the batch the speed-up was measured on (deliveries
145–165 of 20260928-150210, measured the same way both times, the two runs
alternated): 1.44 s a search under the profiler before (2.04 s at load
average 17) and 0.39–0.40 s after; 0.89–0.94 s without the profiler before and
0.31–0.32 s after, at load average 9–17. Over all 196 searches the capture
made in the replays below, with the model's free space as the capture reads
it, the median went from 0.97 s to 0.35–0.40 s.
The model's feature cloud (0.4 s with a hundred frames accepted) is built once
per model on the search thread, and since 2026-09-29 as soon as a Resume or a
recovery begins, so it is ready before the first search needs it.

Where the time went, and what took it out — each change computes the same
numbers by the same arithmetic, so nothing about a decision could move:

- The refinement's ICP ran every iteration over Python tuples: now over numpy
  arrays, prepared once for all five starts instead of once each. The same
  KD-tree query on the same points, the same stable sort and trim, each
  dot product still summed by `math.fsum`, each residual still squared by the
  float power `**` (glibc's `pow`, which differs from `x * x` in about one
  square in a thousand, so this matters), the same sequential accumulation
  and the same 6×6 solve.
- The overlap and scoring grids (every overlap fraction, every coarse score)
  ran a dictionary lookup per point: now the same 27-cell blocks as arrays,
  every decision taken on the tuple loops' own arithmetic — an approximation
  only picks which candidates to compute exactly, and anything within 1e-12
  of a decision is computed exactly.
- Settling the twelve starts of a search, 360-odd KD-tree queries of 1,200
  points each, is most of what is left, and a query cannot be made cheaper
  without changing which of two equidistant points it returns. So the
  settling runs on four threads: the loop that decides which starts are
  settled runs in order exactly as before, and only collects what the threads
  settled ahead of it. RANSAC's batches, the refitting of its hypotheses and
  the five refinements run on threads the same way, and the held segment's
  feature cloud and the refinement's preparation start before the coarse
  ranking, which they do not depend on. On one thread the search now takes
  about 0.67 s; the rest of the gain needs spare cores.

What shows it is the same search: all 196 of those searches run by the
2026-09-28 code and by this, and all 114 searches of the synthetic suite below
(19 scenes, 3–8 held frames, every refusal case), give records identical bit
for bit — accepted or refused, every refusal, every gate's measurement, every
candidate, every placement the search ranked, the bridge. The live tracker,
which shares the ICP, geometry and grid code, replays three captures
(20260906-163439, 20260907-181004, 20260908-045034) with identical decisions
and poses. And each changed piece is held to its original by a test, number
for number.

The stale-answer bounds (5 s, 12 frames) are unchanged.

The record: a relocalization's `search` block names the method, the margin the
ambiguity was decided on, the best and rival misfits, coverages and contradicted
fractions, and the feature search's own counts and timings; each candidate
carries `search_misfit` and `search_coverage` beside the principal-frame
ranking's `coarse_score`. `thresholds` carries every constant the search ran
under. Relocalization records are schema 2; the capture reader and the bridge
audit read both (the audit re-applies the two new gates to records the feature
search ranked).

### 20260928-150210, replayed through it

**The second Resume ("going back to a 45")** — held deliveries 309, 310, 311:
accepted on the first search (misfit 0.29, 0.95 of the held frames on the
scanned surface, the nearest genuinely different placement 12x worse; refined
overlap 0.91, residual 0.284, runner-up 6.5x). The second search, one frame
more, accepted again and put the three shared frames within 0.24 degrees and
1.19 mm — confirmed. It would have published about three seconds after Resume
was pressed. The third search agreed with the second to 0.08 degrees.

**The first Resume** — its first search, over deliveries 133–135, is accepted
too (misfit 1.41, 0.69 on the surface, 2.4x ahead; refined overlap 0.65). Every
later search is refused, and correctly: the live chain had linked delivery 145
to 135 as an adjacent frame, at residual 2.57 against the 2.60 gate and a travel
of 14.6 against 15.6, and that link is wrong. Frames 133–135 and frames 145–169
each place cleanly on the model, 17 degrees apart, and the motion the two
placements imply between 135 and 145 differs from the link by 16 degrees and 85
mm. Every held segment containing both is internally inconsistent, and the
per-frame gate (every held frame must overlap) refuses it — the gate doing its
job. Searched from delivery 145 on, the same frames are placed on the first
search and confirmed on the third (0.12 degrees, 0.11 mm). Until the follow-up
below a Resume could not get there by itself: eight searches ended it before
the twelve-frame window slid past 135. Since then it searches on, starts its
held frames again when the scanner has moved on from them, and cuts them back
when they disagree (see "A Resume searches until it finds it" and the next
section).

### Both Resumes, replayed through the capture itself (after the follow-up)

The replays above call the relocalization directly on the frames the live
Resume held. These run the real capture closure over the recorded frames at
their recorded delivery times — real deprojection, the live tracker, the held
chain and its restart and cut, the throttle, the stale rule and the
confirmation — with only the stream, the model panel and the search thread
stood in for; the last makes each answer visible a fixed time after its search
started, 0.8, 1.0, 1.2, 1.6 or 2.4 s. (A search takes about 1.1 s on this host
idle, and took 1.1–4.2 s, median 2.3 s, with the host loaded by other work.)
Nothing was written under the capture folder.

- **The second Resume** joins as before with searches of 0.8–1.2 s: the same
  first acceptance over 309–311, confirmed by the next search (0.32–0.43
  degrees, 1.17–1.75 mm), 3.1–4.4 s after Resume; the three joins agree with
  each other to 0.22 degrees and 0.62 mm. With 1.6 s searches the second
  acceptance put the shared frames 2.21 mm from the first, over the 1.95 mm
  tolerance, and the scanner had moved on before a third; with 2.4 s searches
  no two searches held a frame in common, so none could confirm another.
- **The first Resume, as delivered**, never forms the false link: deliveries
  141 and 142 do not chain to 135, and the restart a Resume now shares with a
  recovery starts the held frames again at 142. With 0.8–1.0 s searches it
  joins 6.2–6.6 s after Resume with frames from 142–159, 0.32–0.43 degrees and
  1.47–1.57 mm from the from-145 placement above over the deliveries both hold.
  With 1.2–1.6 s searches the first placement is not confirmed before the
  scanner moves on, and it joins on a later view (deliveries 205–227) 20.8–22.6 s
  after Resume; with 2.4 s searches it does not join in the 37.6 s before the
  second Pause.
- **The first Resume with the live chain** — deliveries 136–144 withheld, as if
  they had arrived while a search ran, so that 145 is linked to 135 as it was
  live. The cut falls on exactly that link (strain 0.99; every other held link
  0.55–0.56) in all four timings whose refusal shows the held frames
  disagreeing (0.8–1.6 s), and drops 133–135. With 1.0 s searches the frames
  kept join 8.1 s after Resume (145, 150–155 and 161–165, confirmed at 0.27
  degrees and 0.78 mm), 0.70 degrees and 1.59 mm from the from-145 placement;
  in the other three timings later, 17.7–22.6 s after Resume, on a later view.
  With 2.4 s searches 134 and 135 overlapped the model by 0.21 and 0.25 under
  that search's placement, over the per-frame gate, so the refusal was not a
  disagreement, nothing was cut, and nothing joined.

Every join those replays published agrees with every other over the frames
they share within about a degree (0.14–1.02 degrees, 0.42–3.92 mm at the
camera; 15 of 23 pairs inside the same-placement tolerance) — the
spread partial overlap allows (see the synthetic table below), and no flip.

What the timings show is that a hand-held Resume needs its searches to be
quick, not only persistent. Frames delivered while a search runs were not
held, so the chain had to reach across every search, and the next search had
to hold some of the same frames before it could confirm. At about a second
both Resumes join; at 2.4 s neither did. Holding frames while a search runs
would change what an answer is about, so it was left as it was — until the
live Resume of 2026-09-30 (next section) showed what that cost, and each
search was made over a snapshot of the frames held, so that an answer is still
about exactly the frames it was asked about.

**At the search time since 2026-09-29** (the same replays with answers after
0.3, 0.4 and 0.5 s; see "What a search costs"):

- **The second Resume** joins 1.8–2.7 s after Resume, on the same first
  acceptance over 309–311, confirmed by the second search (0.37–0.50 degrees,
  1.38–1.78 mm).
- **The first Resume, as delivered**, joins 5.3–7.2 s after Resume, in every
  timing, with frames from 140–163 — the side of the part the owner was
  showing it — 0.51–0.84 degrees and 0.65–2.32 mm from the from-145 placement
  above over the deliveries both hold, and confirmed at 0.11–1.30 degrees and
  0.20–1.66 mm.
- **The first Resume with the live chain** cuts the false link from 135 to 145
  in every timing and joins 4.9–7.1 s after Resume with 145 onwards, 0.47–1.02
  degrees and 1.18–2.05 mm from the from-145 placement.

### 20260924-144314's first loss, replayed through it

The recovery deliveries 47–56 in order: the new search accepts the first
three-frame window with frame 47 0.08 degrees and 0.29 mm from where the live
bridge put it, refuses two windows on convergence, and accepts the rest; the
windows over 47–55 and 47–56 each confirm the one before them (0.51 and 0.42
degrees). Every accepted placement of frame 47 is within 0.08–0.61 degrees and
0.25–1.88 mm of the live bridge. The old search, over the same windows, refused
all but the last two — and accepted those 7.7 and 13.2 degrees from the live
bridge and 8.4 degrees from each other, the disagreement that made the
two-search confirmation necessary. The live bridge was, by this evidence, right.

Through the capture itself (the method above, 0.8–2.4 s searches), the replay
loses tracking at frames 43–45 as the live capture did, and the recovery's
first search, over 47–49, is accepted 0.08 degrees and 0.29 mm from the live
bridge in every timing — but no timing confirms it: this operator was moving
quickly, and by the next search the held frames had started again. With 0.8 s
searches the recovery publishes 10.5 s after the loss, over deliveries 73–90
(confirmed at 1.45 degrees and 1.77 mm), and the seven searches accepted over
that stretch across the four timings place it within 2.0 degrees and 3.3 mm of
each other; with 1.0–2.4 s searches it is still searching when the capture
ends. In one timing the cut fired where the held frames disagreed only because
the newest two had moved off the scanned surface: it kept those and dropped
frames that had landed, which the sliding window would have dropped a few
frames later, and it cannot make a join.

At the search time since 2026-09-29 (0.3–0.5 s) the first recovery is
confirmed: the search over 47–49 is accepted as before, the next one — over
47–49 and 52–54, or 52–55 — puts the shared frames within 0.25–0.44 degrees
and 0.61–1.24 mm of it, and the recovery publishes 2.1–2.3 s after the loss,
with delivery 47 0.26–0.45 degrees and 0.69–1.34 mm from where the live
bridge put it.

### Known truth: synthetic scans in pieces

`tests/partial_overlap_scene.py` renders boxes by exact ray–box intersection
through this unit's factory pinhole, with 0.3 mm depth noise and a hand-held
wobble: a first pass along one side, the object turned 90 degrees about its
vertical axis and moved a few millimetres, a second pass from elsewhere. Three
objects: the 92 x 82 x 6 base with three blocks used for the platform-width
work (nearly the same turned half round); the same base with a four-step ramp,
a split steps block and a post (not); and a taller set of posts and blocks, so
that walls rather than tops fill a view. Six searches per scene, three to eight
held frames. "Overlap" is the share of the second pass within 1.95 mm of the
first.

| Scene | Overlap | Outcome |
| --- | --- | --- |
| Ramp object, across the corner after the turn | 0.68 | First accepted on the 2nd search, confirmed on the 3rd and every one after; every acceptance within 0.24–0.37° of the truth |
| Ramp object, across the corner, higher | 0.66 | Confirmed on the 2nd search; every acceptance within 0.04–0.28° |
| Tall object, across the corner | 0.60 | Confirmed; within 0.37–0.62° (three of six just outside the camera-side tolerance, 1.98–2.31 mm) |
| Tall object, further round | 0.50 | Confirmed about a degree off (0.67–1.00°, 2.8–4.0 mm at the camera, about 1 mm at the object) |
| Ramp object, a never-seen side, tops shared only | 0.45 | All refused |
| Target, a never-seen side (five views, 30 searches) | 0.37–0.54 | All refused; in 16 the free-space gate was the only reason — each of those the half turn, 180° off |
| Target, across the corner | 0.65 | A first acceptance 0.84° off, not confirmed by the next; confirmed from the 3rd search on, within 0.10–0.35° |
| Plain box, a new side / across the corner | 0.38 / 0.54 | All refused |
| One flat face | 1.00 | All refused |
| Whole object turned 120° and seen from the same side again | 1.00 | Confirmed from the 2nd search; within 0.06–0.15° |

Two limits show in that table, and neither is hidden by the gates:

- **Below about 60% overlap the refinement sets the precision.** On the tall
  object at 50% overlap the confirmed placement is about a degree from the
  truth, and the unchanged refinement puts it there even when started ON the
  truth (0.99 degrees): its gate is an eighth of the model's extent and it
  keeps the best 60% of correspondences, so the side the model never saw finds
  partners and pulls. The search's own settled placement is within half a
  degree. A refinement that trimmed to the surface both views share would
  change what the matched, used and residual gates measure, so it is left as a
  decision for the owner rather than made here.
- **A new side that is the same as an old side cannot be placed.** On the plain
  box the search's best is a quarter turn off that fits perfectly — the data
  cannot tell the sides apart — and it is the unchanged refined runner-up gate
  that refuses it. On the target seen only from its new side, the true
  placement is never even proposed (3–6 of about 400 feature matches are true),
  and it is the free-space gate that refuses the half turn. Across the corner,
  with part of an already-scanned side in view, the same objects place and
  confirm.

### What the operator should do

Scan one side, Pause, turn the part, Resume, and keep scanning: every frame
after Resume is written, and there is nothing to wait for. A tracking loss
along the way costs three frames and starts a new piece; keep going.

For a piece to join — live, or at Reconstruct — it has to show the scanner
surface already scanned. Bring the scanner round to look ACROSS THE CORNER
between the side already scanned and the new one, a wall of the old side in
view and not only the top, and stay on it for a good part of the piece:
Reconstruct places a piece from windows of eight of its frames that land on
what is already scanned, and confirms it with two halves of those frames, so
a piece needs at least six frames that land, and does far better with a few
dozen. A piece that only shows a side never scanned, or the new side of a part
that looks nearly the same turned round, is left out at Reconstruct with its
reason, and moving to show more of the old side within the same piece is the
fix. If the card says "Found it — confirming, hold still", holding still for a
moment lets the piece join live, which is never required.

## What to do with a folder that was refused

Keep it. The prefix up to `last_aligned_frame_index` is real data, taken while
the scan knew where it was, and the record beside it is the evidence for where
it stopped being one sweep. Rescan the object; the refusal is telling you that
this capture cannot be made into one model, not that the frames are worthless.

A recovered folder, or one that ended while lost, is worth understanding rather
than tidying. It holds frames that are deliberately not in the scan — the ones
each loss record names — and deleting them breaks the binding or the check
against the record and refuses the capture. They are evidence, and they cost a
few files.

If the loss came early and repeatedly, the failure messages in the record are
worth reading. `singular in translation z` means the scanner was looking at
geometry that had gone effectively flat — move so that something with shape is
in view. Failures naming correspondence usually mean the view moved too far
between frames; slow down.

## What this deliberately does not do

No pose fallback. No point-to-point fallback for singular geometry. No relaxed
gate, no fabricated transform, no background or plane filter, no keyframe or
model tracker, and no change to TSDF fusion. The live search reuses the pause
path's gates exactly and lowers none of them — if it could only succeed by
relaxing one, it does not join — and adds the confirmation on top; the offline
join uses the same gates and replaces the confirmation with the halves.
Until 2026-09-28 there was no widened search either; since then the search also
proposes placements from local shape (see "Scanning in pieces"), and that
change lowered no gate and added two.

Since 2026-09-30 nothing waits on a search at all: a Resume and a tracking loss
start a new piece at once. Nothing guesses where a piece belongs: every frame of
a piece is written and tracked in the piece's own coordinates, and the piece is
joined to the rest only by evidence — two agreeing live searches, or the
offline search confirmed by two disjoint halves of the piece — or left out with
its reason. No tolerance was loosened for it.

Nothing here makes tracking itself more robust. A scan that keeps losing the
object will keep starting new pieces, and each of them has to be joined by
evidence or is left out; better tracking is a separate piece of work. And nothing here recovers the *excluded* frames. Their
poses were never established and are not estimated afterwards, so they stay raw
evidence beside the scan rather than becoming part of it.

Above all: **a refusal is preferable to a guessed pose.** Every gate here exists
because the alternative failure is silent — a model that looks like a scan,
joined at the wrong angle, with a small residual and a confident number beside
it.
