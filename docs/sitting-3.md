# Sitting 3: the cue ball and the target, hand-held

Stage 3 of [roadmap.md](roadmap.md) asks whether a hand-held scan of the easy
shapes comes out right most of the time: **eight of ten** within the Stage 2
limits, the other two flagged by the software, and at least one scan that
pauses, turns the part a quarter turn and joins up. Only you can hold the
scanner, so this is your part: ten captures with the scanner3d window, about
45 minutes.

This sitting comes after Stage 2 has passed (it showed the ball and the printed
target come out the right size, so their known shapes are the ground truth each
hand-held frame is checked against).
Before it, the agent asks you to bring the main checkout up to date, because the
window runs the main checkout's code.

## Before you start (5 minutes)

1. **Stop the turntable.** The object stays still; you move.
2. **Leave the background as for Sitting 2**: nothing within about 50 cm behind
   the object, or the black cloth.
3. **Open the scanner3d window** and press Preview. Check:
   - the median depth readout under the preview reads 140-200 mm, about 170,
     when you hold the scanner where you will scan from;
   - the depth band control reads **60-250** (the window opens there since
     2026-11-10 unless the config says otherwise; set it if not);
   - exposure 10 ms (the default).

   The 10 ms frame time, which is what gives about 9 frames a second, is set
   in the scanner's config file since 2026-11-10 (`depth_frame_time_ms = 10`
   in `~/.config/scanner3d/config.toml`; `scanner3d config` shows it). The
   window has only used it against a fake scanner so far, which is why
   capture 1 below is a check.
4. **Capture 1 is a check, not a scan.** Point the scanner at the target, press
   Capture, hold still for 10 seconds, press Stop, and tell the agent. It reads
   the capture's delivery times and confirms the window is running at about 9
   frames a second (the 10 ms frame time) before you go on. If it is at about
   4.5, stop there: the agent fixes the window first.

## How to move (every capture)

- Every frame kept (the default); the frame-spacing controller off.
- Start slowly over the middle of the object for 2-3 seconds before moving.
- Move at 2-3 cm/s, keeping the median depth about 170 mm. The speed line in
  the window (it is labelled ROTATION) should read GOOD, about 2-3 per frame.
  If it reads TOO SLOW, move a little faster; TOO FAST, slower.
- Go once around the object low (about 30 degrees above the table), then once
  around high (about 60 degrees), crossing corners rather than sweeping flat
  faces. That is about two minutes.
- Finish over the surface you started on, so the end overlaps the start.
- If the card says `TRACKING LOST - SEARCHING` or `Found it - confirming, hold
  still`: hold still over something already scanned for about 2 seconds, then
  carry on. Do not stop the capture; a loss never ends it.
- Press Stop, wait for the capture ending, then 2 seconds before the next
  Capture.

## The captures

| # | Object | What to do |
| --- | --- | --- |
| 1 | target | the 10-second frame-rate check above |
| 2-5 | cue ball on its seat, with the small blocky object beside it as in Sitting 2 | the two rings, as above |
| 6-9 | printed target, roughly centred | the two rings, as above |
| 10 | printed target | low ring; press **Pause**; turn the target a quarter turn on the table; press **Resume**; start over a face the first ring saw, then the high ring |
| 11 | printed target | as 10, the quarter turn the other way |

That is ten scans (2-11). Note the number of any capture where you bumped the
object or the scanner touched it; that one is redone, not discarded.

The ball needs its companion: a ball on its own looks the same from every side,
so nothing shows the software how the scanner has turned (refused on the
turntable on 2026-11-10). Keep the blocky object a few centimetres from the
ball and leave both where they are for all four captures.

On captures 2-4, keep the blocky object in the picture all the way round: on
the low ring, where it would pass behind the ball, lift the scanner until you
can see it over the ball, then come back down. With the object hidden the
picture is a ball on a flat table, and nothing in it says how far round the
scanner has gone (measured 2026-11-11 on `ball-10`: about 75 degrees of each
turn, and the frames placed through it came out up to 33 mm wrong). On capture
5, do the low ring flat and let the object go behind the ball: that one is
there to show what the software does with the stretch, and is expected to be
flagged.

## If something goes wrong

| What happens | Do this |
| --- | --- |
| The window cannot open the scanner | Close any other scanner3d window or terminal capture, then try again |
| The window freezes or the preview never comes back | Unplug the scanner from the hub, plug it back in, and tell the agent |
| Tracking keeps losing in the same place | Carry on to the end of the capture and mention where; that is data |
| Median depth drifts out of 140-200 | Ease back toward 170 without stopping |

## What happens afterwards (agent, no sitting)

Each capture is found in the scans folder by its time. The agent runs
Reconstruct on each, places every frame against the known shape of the same
object with `tools/drift_against_truth.py` (the target's CAD, the ball's
sphere), so drift is measured in millimetres on the frames that can be read
that way (about two in three on the turntable captures; a stretch it cannot
read is reported as unread, not as sound), scores the ball diameter and the
target's X and Y against the tolerance (ball 57.265 mm within 0.372, target
within 0.475 and 0.445), and checks whether the software's own verdict agrees.
Captures that fail are replayed through tracker changes on the whole bank, never
one at a time, and a second sitting of the same shape is asked for only once a
change has been proved on replay.

What the two rings can see was simulated beforehand (roadmap R9, 2026-11-09):
on the printed target they reach about 96.6% of the surface from two or more
directions. What they miss, mostly the faces of the steps and the plateau that
look into the gaps beside the ramp, no ring at any height sees either, so those
faces come back filled in rather than measured. None of them is scored here.
