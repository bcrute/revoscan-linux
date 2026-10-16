# Handoff: notes-cleanup worktree (2026-10-15)

Branch `notes-cleanup`, worktree `.claude/worktrees/notes-cleanup`, based on
`41cde5a` plus a snapshot of the main checkout's uncommitted work taken at the
start of the session (47 modified tracked files, 21 untracked). Nothing is
committed. The main checkout was not touched.

## What changed here

- `docs/` consolidated from 91 documents (260k words) into 10 current pages
  plus `docs/README.md` (44k words). Originals moved with `git mv` to
  `docs/archive/` (92 files, including pre-rewrite copies of
  `architecture.md`, `tracking.md` and `README.md`).
- `README.md` rewritten from 17,944 to 3,667 words; every command and flag
  verified against `cli.py`.
- All markdown links in `docs/`, `docs/archive/` and `README.md` resolve
  (checked by script, zero broken).
- `.gitignore` gains `.claude/` so worktrees do not show as untracked.
- Code, tests and tools untouched. 29 comments, docstrings and one fixture
  manifest still cite old `docs/<name>.md` paths; the files now live under
  `docs/archive/<name>.md`. Fix those when next editing each file, not in a
  sweep, to avoid colliding with the other session's edits.

## Merging

The other session keeps editing the main checkout. As of the end of this
session it had not changed any file under `docs/` or `README.md` since the
snapshot (verified by reconstructing the snapshot and comparing), so taking
this branch's `docs/` and `README.md` wholesale loses nothing. If it edits a
doc later, re-apply that edit by hand into the consolidated page named in
`docs/archive/README.md`. For `src/`, `tests/`,
`tools/` take the main checkout's version; this branch has no intentional
changes there.

## Follow-ups the consolidation surfaced

- Memory and docs disagreed on the hold-spacing default; the app keeps every
  frame with the controller off. `docs/tracking.md` states the current truth.
- Contradictions left open with both numbers stated: camera-x versus depth
  scale (0.05% vs 0.75%), fx (right to 1% vs 0.5% too large), ball versus
  platform scale under the refined registration (0.3 to 0.45% apart), the can
  at -0.49%. See `docs/metric-accuracy.md`.
- `docs/status.md` carries the 2026-10-15 envelope finding and the ordered
  next steps.
