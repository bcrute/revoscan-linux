# Sitting 2: the cue ball and the target on the turntable

Stage 2 of [roadmap.md](roadmap.md) asks whether the turntable gives the same
answer every time, not just once. That needs the object lifted off and put back
between captures, and only you can do that. This is your whole part, about an
hour beside the turntable, most of it waiting while it turns.

Everything else, from reconstruction and scoring to the write-up, happens
afterwards without you.

## Before you start (5 minutes)

1. **Close the scanner3d window** if it is open. The script will not capture
   while anything else holds the scanner.
2. **Leave the scanner where it is.** Where it stands is the recipe's
   distance: the target reads about 172 mm, pooled over a turn (frozen
   2026-11-09 in
   [capture-guide.md](capture-guide.md#the-frozen-turntable-recipe-stage-1-of-docsroadmapmd-2026-11-09)).
   If it gets knocked, the script notices that the median depth has changed
   since the first acquisition and says so.
3. **Clear the background.** Nothing within about 50 cm behind the turntable,
   or the black cloth. That is the same as on 2026-11-09.
4. **Find a seat for the cue ball** so it cannot roll while the turntable turns:
   a bottle cap, a short ring of tube or a ring of tape. It sits a little off
   the centre so that it orbits. **Put a small blocky object beside it**, a few
   centimetres away and also in view. A ball on its own cannot be registered
   (it looks the same from every side, so nothing shows the rotation), and at
   this distance two balls do not fit in the view; both were refused on
   2026-11-10 (docs/roadmap.md, status log, second and third deviations).
5. **Start the turntable** and leave it running at its usual speed (about 104 s
   a turn).
6. **Open a terminal in the repository**
   (`/home/ben/repositories/3d-scanner/.claude/worktrees/notes-cleanup`).

## Part 1: the cue ball, six acquisitions (about 30 minutes)

```
/home/ben/repositories/3d-scanner/.venv/bin/python tools/turntable_sitting.py ball ~/scans/diagnostics/20261110-stage2 --runs 6
```

Use the day's date in the folder name if it is not the 10th.

Each round the script asks you to lift the ball off and set it back. On the
first round you just place it. Then:

- set it on its seat, a little off centre, fully in view: the top of the ball
  must be clear of the top edge of the picture (on 2026-11-10 the first run was
  cropped there and could not be used for R2);
- take your hands away and press Enter;
- leave it alone for about 4 minutes 20 seconds while the script captures 2.4
  turns. The script then says how many frames it kept and anything worth a
  look.

The first ball acquisition decides the metric correction (R2). The other five
are the held-out runs scored under it.

## Part 2: the printed target, five acquisitions (about 25 minutes)

Take the ball and its seat off, put the printed target on, and run:

```
/home/ben/repositories/3d-scanner/.venv/bin/python tools/turntable_sitting.py target ~/scans/diagnostics/20261110-stage2 --runs 5
```

Each round: lift the target off, set it back roughly centred in any orientation,
hands away, Enter, wait.

## If something goes wrong

| The script says | Do this |
| --- | --- |
| "A program is holding the scanner" | Close the scanner3d window, then run the same command with `--start N` as printed |
| "The timing restore could not be verified" (exit 9) | Unplug the scanner from the hub, plug it back in, and tell the agent. Do not carry on. |
| Any other failed sweep | Stop and tell the agent; the log is `sitting.json` in the subject's folder |
| "has the scanner moved?" | Check nothing was knocked. Finish the round anyway; the agent will judge it |
| You bumped the object or the turntable mid-capture | Carry on, and mention which round; that run is re-done, not discarded |

Interrupted? Run the same command again with `--start N` for the next number.
The script never overwrites an acquisition.

## What happens afterwards (agent, no sitting)

The script puts each subject in a folder of its own (`.../20261110-stage2/ball/`
and `.../target/`). For each one, `tools/turntable_campaign.py adopt` checks
every acquisition repeats, holds 2.2 turns and was not disturbed;
`reconstruct` registers them one at a time (`--depth-band 60 250`); and
`score ball` or `score target` runs `tools/stage2_score.py` on each, with and
without the metric correction. R2 is decided first on `ball-01`, under the
lines written in the roadmap status log before the data. Then come the five
held-out ball runs and the five target runs, against the Stage 2 exit:

- every dimension in tolerance (ball 57.265 mm within 0.372, target X and Y
  within 0.475 and 0.445);
- spread across the five no more than half the tolerance;
- coherent by the image period;
- the software's own readiness verdict agrees with the score.

If it all passes, Stage 3 (hand-held) is prepared next. Its sitting needs the
window, so the agent will ask you first to bring the main checkout up to date.
