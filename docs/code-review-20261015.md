# Code review of the uncommitted tree, 2026-10-15

Scope: everything in the working tree that differs from `41cde5a` (about 22k
lines across src, tests and tools). Five read-only reviewers (one per slice),
every finding below re-read and confirmed by the overseer unless marked
"plausible". Nothing was changed. Line numbers are for the tree as of
2026-10-15 evening.

## Gates (CI fleet, hosts Core and Heavy; tree vs a `git archive HEAD` copy)

- `ruff check`: passes on both.
- `ruff format --check`: 32 files on the tree, 31 at HEAD. The one addition is
  src/scanner3d/turntable.py:582 (ruff 0.16 wants the Python 3.14
  unparenthesised `except A, B:` form). The other 31 are old tools/ and
  tests/ files, already failing at HEAD.
- `mypy` (strict, src + tests): 289 errors in 41 files on the tree, 284 in 35
  at HEAD. New: feature_search.py:542/566/1354/1385 (`np.bool_`/`np.float64`
  in annotations where numpy is only imported locally), relocalize.py:1018
  (Executor.submit signature), tests/test_turntable.py:317 (implicit
  re-export of icp_point_to_plane), test_geometry.py:1555,
  test_quality.py:1299, test_gui_readiness.py:116. No runtime effect.
- `pytest` (full, `--continue-on-collection-errors`, host Heavy): tree 213
  failed / 192 errors; HEAD 217 failed / 189 errors. The fleet hosts' Python
  3.14 has no tkinter, and viewer.py:66 imports it at module level, so every
  GUI test module (31 at HEAD, 34 on the tree), the surface-oracle and
  shell-discriminant harnesses (they import scanner3d.gui) and
  test_preparation's window tests error out there. The USB-ownership family
  (test_ownership, test_rgb_exposure_*, test_intrinsics, test_init_sequence,
  test_depth_scale, test_illumination_shutdown, test_control, test_cli
  firmware-version: about 190 failures) fails identically at HEAD with
  `DEVICE_REPLACED` from `identity_drift` (ownership.py:898), i.e. the sysfs
  fakes do not survive that host; not a tree regression. Diagnosed later the
  same day: the fakes return the literal descriptor 7, and `identity_drift`
  fstats whatever the pytest process has on descriptor 7 (on the fleet,
  `/dev/null`, device 1:3, against a regular-file snapshot of 0:0). A fake
  that opens the stand-in node fixes it. Also failing at HEAD:
  test_packaging (2), test_reconstruction_export (1),
  test_shell_discriminant_harness:780 regex, test_geometry (1).
- Net change by this tree: fixes 1 test_preparation, 1
  test_reconstruction_readiness and 2 test_tracking_recovery failures; one
  tree-only failure remains, test_tracking_recovery.py:1128
  (`assert [] == [9]`): the test monkeypatches `pipeline.reconstruct_sweep`,
  but pieces.py:91 imports the function by name, so the stub is never called
  on the pieces path. Test defect, not product, but it means the "joins by
  evidence never through bridges" claim has no passing test. Fixed later the
  same day: the test now patches `pieces.reconstruct_sweep` as well.
- Fleet detail: ci-fleet's inspect output is capped near 16 KB, so jobs must
  print compact summaries.

## Confirmed defects, most severe first

1. **Strain cut and stale-answer drop are not wired.** relocalize.py:692
   `weakest_link`, :729 `frames_disagree`, `CUT_RULE`, gui.py:1565
   `cut_before` have no caller in src; gui.py:1749 `delivered_at` is written
   at :6587 and never read. gui.py:791 names a `cut_chain` that does not
   exist. The docstrings (relocalize.py:175-200, feature_search
   `unavailable_reason`) describe behaviour the live path does not have. A
   false local link such as the 2026-09-28 case is never cut.
2. **Half-turn aliases pass when features are unavailable.** relocalize.py:1749
   and :1766: the free-space contradiction gate and the "search leader must
   win refinement" gate run only when `ranking.feature` is true. Pure-python
   backend, `model=None`, a failed `model_for_search` or any caught exception
   in `_feature_ranking` (:1606) falls back to principal-only ranking with
   neither gate, and two-search confirmation still publishes. The fallback is
   recorded but nothing refuses on it. The half-turn scene is only tested on
   the feature path.
3. **Keyframe interpolation ignores piece seams.** joint_refinement.py:741
   `_between` interpolates corrections by keyframe index with no `pieces`
   argument; it is used at :993 whenever `stride > 1` (more than 1000 placed
   frames). Non-keyframes beside a seam get a blend of two pieces'
   corrections; a piece shorter than the stride has no keyframe and is moved
   entirely by borrowed corrections. Record still says "adopted". Stride plus
   pieces has no test.
4. **Turntable refinement adopted without a convergence test.**
   turntable.py:1141-1170: fixed `len(JOINT_GATES_MM)` Gauss-Newton steps,
   guards only `isfinite` and `LinAlgError`; nothing checks the last step
   size, residual descent or how far the centre moved. `iterations` is a
   constant (test pins `== 8`). `as_reconstruction().converged` reflects the
   model rounds only.
5. **No observability guard in the joint solve.** turntable.py:1088: a 1e-9
   relative ridge is the only regularisation. For a rotationally symmetric
   subject (cue ball, cylinder on axis) the angle columns are near zero and
   the centre columns `(I-R)` vanish for one-turn pairs; the solve can move
   the centre by millimetres with a plausible weighted RMS. This is the
   untested full-turn-ball case. (plausible on effect size; confirmed on code)
6. **A failed piece aborts the whole reconstruct.** pieces.py:947-967 catches
   only `PipelineNotAllowed` per piece; cli.py:3196 catches only
   `ScannerError`. A `ValueError`, `LinAlgError` or `MemoryError` in one
   piece's registration, search, confirm or refinement tracebacks the run
   instead of dropping the piece. Contradicts the owner's drop rule. No
   concrete raiser found; the guard is simply absent.
7. **Stopping a reconstruction writes the capture ending into the wrong
   project file.** gui.py:3922 `_was_stopped` never checks `_capturing`; it
   calls `_finish_project` on `_project_path` (repointed to the chosen scan at
   :7501 / :5352) with `_capture_dir` and `_tracking_loss` from the last
   capture. Capture A, reconstruct B, Stop: B's file gets `stopped_early`,
   A's frame counts and possibly A's `tracking_lost`. Pre-existing at HEAD;
   this tree adds fields to the write.
8. **`--frames` budget counts settle discards.** depth_exposure.py:826
   `may_keep` discards the write delivery, 12 settle deliveries and the first
   second; cli.py ~2650 skips them without extending the stream. `sweep
   --exposure-ms 10 --frames 60` keeps about 46, exit 0, no warning. The
   project record's written count is honest; tests at
   test_depth_exposure.py:742/:754 assert the shortfall.
9. **scan.scanner3d only written on the no-error path** (cli.py ~2700-2719)
   while depth-exposure.json is always written, so an exposure fault leaves a
   capture folder without a project file.
10. **"Not restored, replug" latch is memory only** (gui.py:5069-5101). Close
    and reopen after a failed restore, and a 20 ms capture runs against a
    scanner possibly still at 10 ms with a project file saying 20 ms.
11. **Odd frames sit in exactly one joint pair** (turntable.py:856-867,
    1038): pairs start at even k with stride 2 and at ~254 frames/turn every
    lag but 1 is even. If that one pair fails the point or normal filter the
    frame silently keeps its graph angle; `unanchored_frames` does not count
    it.
12. **Readiness accepts one open loss anywhere** (reconstruction_readiness.py:794):
    `found - recovered in (0, 1)` is meant for "the loss the capture ended
    in", but the record has no field saying which loss was last, so a
    mid-capture open loss passes `from_dict`.
13. **One search executor blocks the next piece** (gui.py:1469
    `max_workers=1`, :6540 `abandon_search`): `cancel()` cannot stop a running
    search, so a new piece's `warm_model` and first search queue behind the
    abandoned one. Latency only. The thread is non-daemon and
    `shutdown(wait=False)` at :7261 leaves it alive past the window.
14. **Stop is ignored for up to ~60 s** before the quiet exposure window
    (gui.py:4911-4930, :5425): three 20 s waits and `prepare()` never call
    `worker.check()`.
15. **Dead state handlers** gui.py:3745-3860 for `TRACKING_LOST_STATE`,
    `RECOVERING_*`, `TRACKING_RECOVERED`; the capture emits only "running"
    and `TRACKING_LOSS_UNRECORDED_STATE` since the 2026-09-30 pivot. Tests
    drive states production never reaches.

## Plausible, not confirmed

- Adoption rule `after < before` with no margin, held-out pairs every 5th
  revisit regardless of piece, so a bent seam can be adopted on within-piece
  improvement (joint_refinement.py:964).
- Contradiction gate reads the start placement's `contradicted`, not the
  refined transform's; constant 0.0 when the model has no free space
  (relocalize.py:1749).
- Unbounded memory in feature_search `_refit` (256 x k x 3 arrays, no cap on
  k) and `_fpfh` `query_pairs` on thick clouds (:1202-1243, :804).
- Huber scale per pair per iteration, unnormalised across pairs, so a bad
  pair keeps full Hessian mass (turntable.py:1030-1062).
- `_Assembly.every_point` keeps every point of every frame as tuples and
  feeds the whole set to ICP three times per piece (pieces.py:312-344).
- `report_searching` un-presses the Pause button during a deferred pause
  (gui.py:6313, :3692).
- `start_piece` can call `end_piece()` twice on a failed publish (gui.py:6198,
  :7233).
- Transport OSError from the stream skips both exposure restores by design;
  non-OSError stalls are not treated as a fault (depth_exposure).

## Test gaps

- `refine_poses(pieces=...)` has zero tests; stride plus pieces untested.
- `_joint` never tested at 254-per-turn parity, on a symmetric subject, or
  on the `_RefinementFailed` path.
- Half-turn scene not run on the principal-only (no feature) path.
- test_cli_reconstruct_pieces stubs `assemble_capture`; no end-to-end drop
  in a non-first piece, no `--poses-out` on pieces, no `--stride`.
- GUI harness runs everything inline on one thread; no cross-thread Pause or
  Stop between frames; `Preview.wait` returns True immediately.
- depth exposure: no short-frame, transport-errno, signal or stall test;
  fake clock advances only on DQBUF.

## Checked and sound

Jacobians and signs in both solvers; wrap-around and gauge in the turntable
refinement; index bookkeeping across pieces, drops and `--poses-out`;
live-join composition; free-space ray convention; FPFH; deterministic RANSAC;
array-path bit-equivalence in multiview and icp_plane; exposure restore in
`finally` with exit 9; project writes atomic; search answers processed once;
`abandon_search` on piece boundaries; stream `before_streamoff` in `finally`.

## Resolution, 2026-10-15 and 16

Recorded on branch `baseline` (see [roadmap.md](roadmap.md), status log).
Numbers refer to the list of confirmed defects above.

| Item | Outcome |
| --- | --- |
| 1, 2 | Deferred to Phase 3 by design: both change live tracking and are judged on replay of Phase 2 captures first (roadmap 1.4, item 7). |
| 3 | Fixed, `6ecae4e`: keyframes and interpolation stay inside each piece; a piece with no keyframe is an error, not a borrowed correction. |
| 4, 5, 11 | Fixed, `8282b83`: the joint solve records converged, cap or diverged (best iterate kept), holds frames and the centre the pairs cannot measure, refines the centre alone on a surface of revolution, and counts unpaired and single-pair frames. Early stop exists but is off; `as_reconstruction().converged` still reflects the model rounds only. |
| 6 | Fixed, `72a01c3`: every per-piece stage is guarded, the piece is left out with the reason and the scan continues; a callback that raises (GUI Stop) still stops the run. |
| 7, 10, 14 | Fixed, `6af2e39`: the capture ending goes to the capture's own project file, the replug hold persists across restarts and refuses Preview until acknowledged, Stop is honoured while waiting for the firmware read, the previous stream and the colour grabber (the 14 s device wait is not sliced). |
| 8, 9 | Fixed, `3910695`: `--frames` counts deliveries after the settle and the record says so; the project file is written on the error path too. |
| 12 | A misreading: the reader already refuses an open loss followed by frames. The real defect, losses closed by a following piece not counted as recovered, which refused honest hand-held captures, is fixed in `f0a3030`. |
| 13, 15 | Fixed, `f172141`: two to four daemon search threads with a shared feature-model cache (a running search still has no cancel point); the dead state handlers and their constants removed. |

Test gaps: `refine_poses(pieces=...)` and stride with pieces (`6ecae4e`); `_joint` at 254 per turn, on a symmetric subject and on the failed path (`8282b83`); the depth-exposure short-frame, errno, signal and stall cases (`3910695`); the pieces drop cases on `pieces.py` (`72a01c3`; the CLI end-to-end run is still stubbed). Still open: the half-turn scene on the principal-only path (with item 2), and a cross-thread Pause or Stop in the GUI harness.
