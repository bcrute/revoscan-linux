"""An owner sitting on the turntable: one recipe sweep per acquisition, lifted between them.

Why this exists
---------------
Stage 2 of docs/roadmap.md needs independent acquisitions: the object lifted
off the turntable and put back between runs, which only the owner can do. This
script is the owner's whole part. It asks for the lift, waits for Enter, runs
one sweep under the frozen recipe (docs/capture-guide.md: 10 ms exposure, 10 ms
frame time, every frame kept, about 2.4 turns), says whether it looks right,
and asks for the next lift. Each subject gets a folder of its own under the
one named, which ``tools/turntable_campaign.py adopt`` then takes as a
campaign to reconstruct and score; nothing here registers anything.

Safety: the sweep is the only path that writes timing controls, and it does
so inside one open stream, waiting out the quiet window first (docs/hardware.md).
The script refuses to start a sweep while another program holds a video device
(the scanner3d window, most likely), and stops at the first sweep that fails.
A sweep that exits 9 could not verify the timing was restored: unplug the
scanner, plug it back in, and tell the agent.

Usage (from the repository root, in a terminal beside the turntable)::

    .venv/bin/python tools/turntable_sitting.py ball   ~/scans/diagnostics/<date>-stage2 --runs 6
    .venv/bin/python tools/turntable_sitting.py target ~/scans/diagnostics/<date>-stage2 --runs 5

``--start N`` resumes the numbering after an interrupted sitting.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from collections.abc import Callable
from pathlib import Path
from typing import Final

import numpy as np

ROOT: Final = Path(__file__).resolve().parents[1]

#: The frozen recipe (docs/capture-guide.md, 2026-11-09). 2300 deliveries at
#: 9.04 a second is 254 s, about 2.4 turns at 104.5 s a turn, over the 2.2 the
#: recipe asks for; the duration is a hard stop with room for the settle.
RECIPE: Final = (
    "--exposure-ms",
    "10",
    "--frame-time-ms",
    "10",
    "--decimate",
    "1",
    "--frames",
    "2300",
    "--duration",
    "300",
)
#: The recipe's distance span (docs/capture-guide.md), in millimetres.
RECIPE_SPAN_MM: Final = (140.0, 200.0)
#: A pooled median this far from the sitting's first acquisition of the same
#: subject is worth a question. One frame's median swings 162-182 mm as the
#: target turns (2026-11-09), so the median is pooled over :data:`DEPTH_FRAMES`
#: frames spread across the capture; re-placing the object moves it by a few
#: millimetres at most.
DEPTH_SHIFT_MM: Final = 5.0
DEPTH_FRAMES: Final = 24
#: The depth unit and the band the median is read in.
DEPTH_UNIT_MM: Final = 0.005
BAND_MM: Final = (60.0, 250.0)
#: The subject has to clear the top of the picture. On 2026-11-10 ``ball-01``
#: was cropped there (the top 10-14% of the ball out of view) and its
#: single-frame diameter read 0.09% above the uncropped run's, enough to have
#: changed R2. A row belongs to the subject when :data:`SUBJECT_PIXELS` of it
#: are in the band; fewer than :data:`TOP_MARGIN_ROWS` clear rows above the
#: first such row, in any sampled frame, is worth a note. The same day's good
#: ball runs had 6 rows or more. The printed target's tall end reaches the top
#: edge for part of every turn at the recipe's distance (all five runs that
#: day); that is noted too, without the advice to retake, since its widths are
#: read at mid-height.
FRAME_ROWS: Final = 400
TOP_MARGIN_ROWS: Final = 3
SUBJECT_PIXELS: Final = 40
#: Exit code of a sweep that could not verify the timing was restored.
EXIT_RESTORE_UNVERIFIED: Final = 9

PROMPTS: Final = {
    "ball": (
        "Lift the cue ball off (the first time, just place it), then set it back seated so "
        "it cannot roll - a bottle cap or a ring under it - a little off the turntable's "
        "centre and fully in view, with the small block beside it (a ball alone cannot be "
        "registered). Hands clear, then press Enter."
    ),
    "target": (
        "Lift the printed target off (the first time, just place it), then set it back on "
        "the turntable roughly centred, in any orientation. Hands clear, then press Enter."
    ),
}


def holders(devices: list[str] | None = None) -> list[str]:
    """Process ids holding a video device open, by ``fuser``; empty when none do."""
    paths = (
        devices
        if devices is not None
        else [str(path) for path in sorted(Path("/dev").glob("video*"))]
    )
    if not paths:
        return []
    found = subprocess.run(["fuser", *paths], capture_output=True, text=True, check=False)
    return found.stdout.split()


def median_depth_mm(capture: Path) -> float | None:
    """Median depth inside the band, pooled over frames spread across the capture."""
    frames = sorted(capture.glob("frame_*.raw"))
    if not frames:
        return None
    step = max(1, len(frames) // DEPTH_FRAMES)
    depth = (
        np.concatenate(
            [np.frombuffer(path.read_bytes(), dtype="<u2") for path in frames[::step]]
        ).astype(float)
        * DEPTH_UNIT_MM
    )
    inside = depth[(depth >= BAND_MM[0]) & (depth <= BAND_MM[1])]
    return float(np.median(inside)) if inside.size else None


def top_margin_rows(capture: Path) -> int | None:
    """Fewest clear image rows above the subject, over frames spread across the capture."""
    frames = sorted(capture.glob("frame_*.raw"))
    margins = []
    for path in frames[:: max(1, len(frames) // DEPTH_FRAMES)]:
        codes = np.frombuffer(path.read_bytes(), dtype="<u2")
        if codes.size % FRAME_ROWS:
            continue
        depth = codes.reshape(FRAME_ROWS, -1).astype(float) * DEPTH_UNIT_MM
        inside = (depth >= BAND_MM[0]) & (depth <= BAND_MM[1])
        rows = np.flatnonzero(inside.sum(axis=1) >= SUBJECT_PIXELS)
        if rows.size:
            margins.append(int(rows[0]))
    return min(margins) if margins else None


def check(
    record: dict[str, object],
    depth: float | None,
    first_depth: float | None = None,
    top_margin: int | None = None,
    subject: str = "ball",
) -> list[str]:
    """What about a finished sweep is worth the owner's attention, in plain words."""
    notes = []
    if record.get("dropped_by_sequence"):
        notes.append(f"{record['dropped_by_sequence']} frame(s) dropped on the way in")
    if record.get("stopped_early"):
        notes.append(f"stopped early: {record.get('stop_reason')}")
    if depth is None:
        notes.append("nothing in the depth band - is the object in view?")
    elif not RECIPE_SPAN_MM[0] <= depth <= RECIPE_SPAN_MM[1]:
        notes.append(
            f"median depth {depth:.0f} mm, outside the recipe's "
            f"{RECIPE_SPAN_MM[0]:.0f}-{RECIPE_SPAN_MM[1]:.0f}: has the scanner moved?"
        )
    elif first_depth is not None and abs(depth - first_depth) > DEPTH_SHIFT_MM:
        notes.append(
            f"median depth {depth:.0f} mm against {first_depth:.0f} on the first "
            "acquisition: has the scanner moved?"
        )
    if top_margin is not None and top_margin < TOP_MARGIN_ROWS:
        notes.append(
            f"the {subject} reaches the top edge of the picture ({top_margin} clear row(s)) "
            "and is cropped there"
            + (
                ": a cropped ball misreads its diameter - lower it or tilt the scanner, "
                "and take this one again"
                if subject == "ball"
                else " for part of the turn"
            )
        )
    return notes


def sweep_command(out: Path) -> list[str]:
    return [
        sys.executable,
        "-c",
        "import sys; sys.path.insert(0, sys.argv.pop(1)); "
        "from scanner3d.cli import main; sys.exit(main(sys.argv[1:]))",
        str(ROOT / "src"),
        "sweep",
        str(out),
        *RECIPE,
        "--json-out",
        str(out.with_name(out.name + ".sweep.json")),
    ]


def run(
    subject: str,
    out: Path,
    runs: int,
    start: int,
    *,
    ask: Callable[[str], str] = input,
    execute: Callable[[list[str]], int] = lambda command: (
        subprocess.run(command, check=False).returncode
    ),
    busy: Callable[[], list[str]] = holders,
) -> int:
    """The sitting. Returns 0 when every sweep ran, else the failing sweep's exit code."""
    out = out / subject
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / "sitting.json"
    log = json.loads(log_path.read_text()) if log_path.exists() else []
    for number in range(start, start + runs):
        capture = out / f"{subject}-{number:02d}"
        if capture.exists():
            print(f"{capture} exists already; use --start to continue after it.")
            return 2
        print(f"\n[{number - start + 1} of {runs}] {PROMPTS[subject]}")
        ask("> ")
        pids = busy()
        if pids:
            print(
                f"A program is holding the scanner (process {', '.join(pids)}). Close the "
                "scanner3d window, then run this again with --start "
                f"{number}."
            )
            return 3
        print(f"Capturing {capture.name}: about 4 minutes 20 seconds. Leave it turning.")
        began = time.time()
        code = execute(sweep_command(capture))
        record_path = capture.with_name(capture.name + ".sweep.json")
        record = json.loads(record_path.read_text()) if record_path.exists() else {}
        depth = median_depth_mm(capture)
        firsts = [entry["median_depth_mm"] for entry in log if entry.get("median_depth_mm")]
        margin = top_margin_rows(capture)
        notes = check(record, depth, firsts[0] if firsts else None, margin, subject)
        log.append(
            {
                "capture": str(capture),
                "exit": code,
                "seconds": round(time.time() - began, 1),
                "kept": record.get("kept"),
                "median_depth_mm": depth,
                "top_margin_rows": margin,
                "notes": notes,
            }
        )
        log_path.write_text(json.dumps(log, indent=1) + "\n")
        if code != 0:
            advice = (
                "The timing restore could not be verified: unplug the scanner, plug it back "
                "in, and tell the agent."
                if code == EXIT_RESTORE_UNVERIFIED
                else "Tell the agent; the log is in " + str(log_path) + "."
            )
            print(f"The sweep failed (exit {code}). {advice}")
            return code
        print(f"Done: {record.get('kept')} frames kept." + "".join(f"\n  note: {n}" for n in notes))
    print(f"\nAll {runs} {subject} acquisitions captured. The log is {log_path}.")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("subject", choices=sorted(PROMPTS))
    parser.add_argument("out", type=Path, help="folder the acquisitions go in")
    parser.add_argument("--runs", type=int, default=5)
    parser.add_argument("--start", type=int, default=1, help="number of the first acquisition")
    args = parser.parse_args(argv)
    return run(args.subject, args.out, args.runs, args.start)


if __name__ == "__main__":
    raise SystemExit(main())
