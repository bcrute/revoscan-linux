"""A turntable campaign from one long sweep: split at each lift, reconstruct each piece.

Why this exists
---------------
Stage 2 of docs/roadmap.md asks for five independent acquisitions of each easy
shape, the object lifted and replaced between them. Five separate sweeps would
mean five stream opens and closes and five times the operator at a terminal; a
close followed too soon by control writes has hung this scanner's USB stack
(see docs/hardware.md). So the campaign is ONE sweep, long enough for every
acquisition, while the owner lifts the object off and puts it back every few
minutes. This tool finds the lifts afterwards and cuts the sweep into the
acquisitions between them.

How a lift is found
-------------------
Neighbouring frames of a turning object differ by a fraction of a millimetre
(median 0.14 mm on 2026-11-09 at 4.6 fps). A hand, an object in the air or a
scanner knocked aside makes them differ by millimetres. Frames whose neighbour
difference is over :data:`LIFT_FACTOR` times the sweep's own median (and at
least :data:`LIFT_FLOOR_MM`) are disrupted; disruptions closer together than
:data:`MERGE_FRAMES` are one event; :data:`MARGIN_FRAMES` either side of an
event are discarded so a settling object is not kept. Each piece left must
repeat (an image period, :func:`scanner3d.coherence.image_period`) and hold at
least ``--min-laps`` turns of it, or it is reported and not used. On the
2026-11-09 capture where the scanner was moved mid-sweep, this finds frames 68
to 76 and nothing else; the period method placed the move at 68 to 78.

What it writes
--------------
``adopt`` takes a folder of acquisitions captured one sweep each (what
``tools/turntable_sitting.py`` writes) and checks each the same way, without
cutting anything. ``split`` writes one folder per acquisition holding links to
the frames, renumbered from zero, and a ``scan.scanner3d`` carrying that
piece's delivery times and the parent capture's depth band, so ``scanner3d
reconstruct`` treats each as an ordinary capture. ``campaign.json`` beside
them says what was cut and why.
``reconstruct`` runs ``scanner3d reconstruct`` on each piece in turn - never two
at once, since one 1180-frame registration and its scoring take most of this
machine's memory - ``score`` runs ``tools/stage2_score.py`` on each, with and
without the metric correction, and ``summary`` tabulates coherence, the
turntable model and the scores.
Nothing here opens a device.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Final

import numpy as np

ROOT: Final = Path(__file__).resolve().parents[1]


def _src() -> None:
    """Make the package importable from a checkout without installing it."""
    path = str(ROOT / "src")
    if path not in sys.path:
        sys.path.insert(0, path)


#: Pixel stride of the grid the neighbour difference is read on.
GRID_STRIDE: Final = 4
#: A neighbour difference over this many times the sweep's median is a disruption...
LIFT_FACTOR: Final = 4.0
#: ...and never under this, in millimetres, so a very quiet sweep is not cut on noise.
LIFT_FLOOR_MM: Final = 0.8
#: Disruptions closer than this are one event: a lift is the hand going in, the
#: object coming off, going back and the hand leaving, with quiet frames between.
MERGE_FRAMES: Final = 30
#: Frames dropped either side of an event, so the object has settled (about 3 s).
MARGIN_FRAMES: Final = 15
#: Fewest co-valid grid points for a neighbour difference to count.
MIN_COVALID: Final = 200
#: Name of the report ``split`` writes.
CAMPAIGN_NAME: Final = "campaign.json"


@dataclass(frozen=True)
class Piece:
    """One stretch of the sweep between lifts, in the parent capture's frame numbers."""

    first: int
    last: int  # inclusive
    period: int | None
    laps: float | None
    used: bool
    reason: str
    folder: str | None = None


def neighbour_differences(
    grids: np.ndarray, valid: np.ndarray, *, min_covalid: int = MIN_COVALID
) -> np.ndarray:
    """Median absolute depth difference of each frame and the next; inf where too few overlap."""
    out = np.full(len(grids) - 1, np.inf)
    for k in range(len(grids) - 1):
        both = valid[k] & valid[k + 1]
        if int(both.sum()) >= min_covalid:
            out[k] = float(np.median(np.abs(grids[k][both] - grids[k + 1][both])))
    return out


def disruptions(
    differences: np.ndarray,
    *,
    factor: float = LIFT_FACTOR,
    floor_mm: float = LIFT_FLOOR_MM,
    merge: int = MERGE_FRAMES,
) -> list[tuple[int, int]]:
    """Events as (first, last) frame pairs, inclusive, where the sweep was disturbed.

    A difference ``k`` joins frames ``k`` and ``k + 1``, so an event spanning
    differences ``a`` to ``b`` disturbs frames ``a`` to ``b + 1``.
    """
    finite = differences[np.isfinite(differences)]
    if finite.size == 0:
        return [(0, len(differences))] if len(differences) else []
    limit = max(floor_mm, factor * float(np.median(finite)))
    flagged = [k for k, d in enumerate(differences) if not np.isfinite(d) or d > limit]
    events: list[tuple[int, int]] = []
    for k in flagged:
        if events and k - events[-1][1] <= merge:
            events[-1] = (events[-1][0], k + 1)
        else:
            events.append((k, k + 1))
    return events


def stretches(
    frames: int, events: Sequence[tuple[int, int]], *, margin: int = MARGIN_FRAMES
) -> list[tuple[int, int]]:
    """The undisturbed (first, last) stretches between events, each trimmed by ``margin``.

    The sweep's own start and end are not trimmed: the stream's settle has
    already discarded its first deliveries, and nothing disturbs its end.
    """
    out: list[tuple[int, int]] = []
    start = 0
    for first, last in events:
        end = first - margin - 1
        if end >= start:
            out.append((start, end))
        start = last + margin + 1
    if start <= frames - 1:
        out.append((start, frames - 1))
    return out


def _load(
    paths: Sequence[Path], band: tuple[float, float], scale: float
) -> tuple[np.ndarray, np.ndarray]:
    grids = np.stack(
        [
            np.fromfile(path, dtype="<u2").reshape(400, 640)[::GRID_STRIDE, ::GRID_STRIDE]
            for path in paths
        ]
    ).astype(np.float32) * np.float32(scale)
    valid = (grids > band[0]) & (grids < band[1])
    return grids, valid


def _parent_record(capture: Path) -> dict:
    _src()
    from scanner3d.project import PROJECT_NAME, ProjectError, read_project

    path = capture / PROJECT_NAME
    if not path.exists():
        return {}
    try:
        return dict(read_project(path).capture)
    except ProjectError:
        return {}


def split(
    capture: Path,
    out: Path,
    *,
    band: tuple[float, float],
    min_laps: float,
    min_lag: int | None = None,
    margin: int = MARGIN_FRAMES,
) -> list[Piece]:
    """Cut ``capture`` at its lifts into acquisition folders under ``out``."""
    _src()
    from scanner3d.cli import DEPTH_SCALE_METRES
    from scanner3d.coherence import DEFAULT_MIN_LAG, image_period
    from scanner3d.project import DEPTH_BAND_KEY, FRAME_TIMES_KEY, write_project

    scale = DEPTH_SCALE_METRES  # millimetres per count, whatever its name says
    paths = sorted(capture.glob("frame_*.raw"))
    if len(paths) < 3:
        raise SystemExit(f"{capture} holds {len(paths)} frames; nothing to split")
    grids, valid = _load(paths, band, scale)
    differences = neighbour_differences(grids, valid)
    events = disruptions(differences)
    parent = _parent_record(capture)
    times = parent.get(FRAME_TIMES_KEY)
    if not (isinstance(times, list) and len(times) == len(paths)):
        times = None
    out.mkdir(parents=True, exist_ok=True)
    pieces: list[Piece] = []
    for number, (first, last) in enumerate(stretches(len(paths), events, margin=margin)):
        raws = [paths[k].read_bytes() for k in range(first, last + 1)]
        estimate = image_period(
            raws, depth_scale=DEPTH_SCALE_METRES, min_lag=min_lag or DEFAULT_MIN_LAG
        )
        frames = last - first + 1
        if estimate is None:
            pieces.append(Piece(first, last, None, None, False, "no image period: under one turn"))
            continue
        laps = frames / estimate.period
        if laps < min_laps:
            pieces.append(
                Piece(first, last, estimate.period, laps, False, f"{laps:.2f} laps < {min_laps}")
            )
            continue
        folder = out / f"acquisition-{number:02d}"
        folder.mkdir(exist_ok=True)
        for index, k in enumerate(range(first, last + 1)):
            link = folder / f"frame_{index:04d}.raw"
            if not link.exists():
                link.symlink_to(paths[k].resolve())
        record: dict[str, object] = {"parent": str(capture.resolve()), "frames": [first, last]}
        if times is not None:
            record[FRAME_TIMES_KEY] = [float(t) for t in times[first : last + 1]]
        if DEPTH_BAND_KEY in parent:
            record[DEPTH_BAND_KEY] = parent[DEPTH_BAND_KEY]
        write_project(folder, source="turntable-campaign split", capture=record)
        pieces.append(Piece(first, last, estimate.period, laps, True, "used", folder.name))
    finite = differences[np.isfinite(differences)]
    report = {
        "capture": str(capture.resolve()),
        "frames": len(paths),
        "neighbour_difference_median_mm": float(np.median(finite)) if finite.size else None,
        "events": [list(event) for event in events],
        "min_laps": min_laps,
        "margin_frames": margin,
        "pieces": [asdict(piece) for piece in pieces],
    }
    (out / CAMPAIGN_NAME).write_text(json.dumps(report, indent=1) + "\n")
    return pieces


def adopt(
    folder: Path,
    *,
    band: tuple[float, float],
    min_laps: float,
    min_lag: int | None = None,
) -> list[Piece]:
    """Take a folder of separate acquisitions (one sweep each) as a campaign.

    ``tools/turntable_sitting.py`` captures one sweep per acquisition, the
    object lifted between them, so there is nothing to cut. Each sweep is still
    checked the way ``split`` checks a piece: it must repeat and hold
    ``min_laps`` turns, and a disruption inside it (a bump, a hand, the scanner
    moved) leaves it unused with the frames named, to be captured again rather
    than scored. The frames stay where they are; ``campaign.json`` lists them.
    """
    _src()
    from scanner3d.cli import DEPTH_SCALE_METRES
    from scanner3d.coherence import DEFAULT_MIN_LAG, image_period

    acquisitions = sorted(
        path for path in folder.iterdir() if path.is_dir() and any(path.glob("frame_*.raw"))
    )
    pieces: list[Piece] = []
    for capture in acquisitions:
        paths = sorted(capture.glob("frame_*.raw"))
        last = len(paths) - 1
        grids, valid = _load(paths, band, DEPTH_SCALE_METRES)
        events = disruptions(neighbour_differences(grids, valid))
        if events:
            where = ", ".join(f"{first}-{end}" for first, end in events)
            pieces.append(
                Piece(0, last, None, None, False, f"disturbed at frames {where}", capture.name)
            )
            continue
        estimate = image_period(
            [path.read_bytes() for path in paths],
            depth_scale=DEPTH_SCALE_METRES,
            min_lag=min_lag or DEFAULT_MIN_LAG,
        )
        if estimate is None:
            pieces.append(
                Piece(0, last, None, None, False, "no image period: under one turn", capture.name)
            )
            continue
        laps = len(paths) / estimate.period
        used = laps >= min_laps
        reason = "used" if used else f"{laps:.2f} laps < {min_laps}"
        pieces.append(Piece(0, last, estimate.period, laps, used, reason, capture.name))
    report = {
        "adopted": str(folder.resolve()),
        "min_laps": min_laps,
        "pieces": [asdict(piece) for piece in pieces],
    }
    (folder / CAMPAIGN_NAME).write_text(json.dumps(report, indent=1) + "\n")
    return pieces


def reconstruct(out: Path, band: Sequence[float] | None, workers: int) -> int:
    """``scanner3d reconstruct`` on each used piece, one at a time; the worst exit code."""
    report = json.loads((out / CAMPAIGN_NAME).read_text())
    worst = 0
    for piece in report["pieces"]:
        if not piece["used"]:
            continue
        folder = out / piece["folder"]
        command = [
            sys.executable,
            "-c",
            "import sys; sys.path.insert(0, sys.argv.pop(1)); "
            "from scanner3d.cli import main; sys.exit(main(sys.argv[1:]))",
            str(ROOT / "src"),
            "reconstruct",
            str(folder),
            "--workers",
            str(workers),
            "--poses-out",
            str(folder / "poses.json"),
            "--json-out",
            str(folder / "reconstruct.json"),
        ]
        if band is not None:
            command += ["--depth-band", str(band[0]), str(band[1])]
        print(f"{piece['folder']}: frames {piece['first']}-{piece['last']}", flush=True)
        code = subprocess.run(command, check=False).returncode
        print(f"{piece['folder']}: exit {code}", flush=True)
        worst = max(worst, code)
    return worst


#: What ``score`` writes in each piece: the product's deprojection, and the
#: factory one as the control every size result is reported beside.
SCORE_NAMES: Final = {False: "score-{subject}.json", True: "score-{subject}-factory.json"}


def score(out: Path, subject: str, band: Sequence[float], stride: int | None) -> int:
    """``tools/stage2_score.py`` on each reconstructed piece, corrected and factory, in turn.

    One at a time, in its own process, because the width placement takes
    gigabytes and two together have run this machine out of memory. A piece
    reconstruct refused has no poses and is skipped. The exit code is the
    worst one: 1 when anything scored is out of tolerance, 2 when something
    could not be scored.
    """
    report = json.loads((out / CAMPAIGN_NAME).read_text())
    worst = 0
    for piece in report["pieces"]:
        folder = out / str(piece["folder"])
        poses = folder / "poses.json"
        if not piece["used"] or not poses.exists():
            continue
        for factory in (False, True):
            command = [
                sys.executable,
                str(ROOT / "tools" / "stage2_score.py"),
                subject,
                str(folder),
                str(poses),
                str(folder / SCORE_NAMES[factory].format(subject=subject)),
                "--band",
                str(band[0]),
                str(band[1]),
            ]
            if stride is not None:
                command += ["--stride", str(stride)]
            if factory:
                command.append("--no-metric-correction")
            label = "factory" if factory else "corrected"
            print(f"{piece['folder']} {label}:", flush=True)
            code = subprocess.run(command, check=False).returncode
            worst = max(worst, code)
    return worst


def _score_columns(folder: Path) -> dict[str, object]:
    """The scored dimensions of one piece, corrected and factory, as summary columns."""
    columns: dict[str, object] = {}
    for factory, suffix in ((False, ""), (True, "_factory")):
        for subject in ("ball", "target"):
            path = folder / SCORE_NAMES[factory].format(subject=subject)
            if not path.exists():
                continue
            scored = json.loads(path.read_text())
            if subject == "ball":
                columns["ball_error_mm" + suffix] = scored["error_mm"]
                columns["ball_inliers" + suffix] = scored["fused"]["inlier_fraction"]
            else:
                for width in scored.get("widths", []):
                    columns[f"{width['axis']}_error_mm{suffix}"] = width.get("error_mm")
            columns["in_tolerance" + suffix] = scored["in_tolerance"]
    return columns


def summary(out: Path) -> list[dict[str, object]]:
    """One row per piece: its frames, period, and what its reconstruction said."""
    report = json.loads((out / CAMPAIGN_NAME).read_text())
    rows: list[dict[str, object]] = []
    for piece in report["pieces"]:
        row: dict[str, object] = {
            "frames": f"{piece['first']}-{piece['last']}",
            "period": piece["period"],
            "laps": None if piece["laps"] is None else round(piece["laps"], 2),
            "used": piece["used"],
        }
        result = out / str(piece["folder"]) / "reconstruct.json" if piece["used"] else None
        if result is not None and result.exists():
            payload = json.loads(result.read_text())
            coherence = payload.get("coherence", {})
            registration = payload.get("registration", {})
            row["coherent"] = coherence.get("coherent")
            row["agreement"] = coherence.get("agreement")
            row["frames_per_turn"] = registration.get("frames_per_turn")
            row["model_converged"] = registration.get("converged")
            row["refused_by"] = payload.get("command", {}).get("refused_by")
            row.update(_score_columns(out / str(piece["folder"])))
        rows.append(row)
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    commands = parser.add_subparsers(dest="command", required=True)
    cut = commands.add_parser("split", help="cut a long sweep into acquisitions at each lift")
    cut.add_argument("capture", type=Path)
    cut.add_argument("out", type=Path)
    cut.add_argument("--band", type=float, nargs=2, default=(60.0, 250.0), metavar=("NEAR", "FAR"))
    cut.add_argument("--min-laps", type=float, default=2.0)
    cut.add_argument("--margin", type=int, default=MARGIN_FRAMES)
    take = commands.add_parser(
        "adopt", help="take a folder of one-sweep acquisitions as a campaign"
    )
    take.add_argument("folder", type=Path)
    take.add_argument("--band", type=float, nargs=2, default=(60.0, 250.0), metavar=("NEAR", "FAR"))
    take.add_argument("--min-laps", type=float, default=2.0)
    run = commands.add_parser("reconstruct", help="reconstruct each acquisition, one at a time")
    run.add_argument("out", type=Path)
    run.add_argument("--depth-band", type=float, nargs=2, metavar=("NEAR", "FAR"))
    run.add_argument("--workers", type=int, default=6)
    rate = commands.add_parser("score", help="score each reconstructed acquisition in turn")
    rate.add_argument("out", type=Path)
    rate.add_argument("subject", choices=("ball", "target"))
    rate.add_argument("--band", type=float, nargs=2, default=(60.0, 250.0), metavar=("NEAR", "FAR"))
    rate.add_argument("--stride", type=int, help="score every n-th posed frame")
    table = commands.add_parser("summary", help="tabulate the acquisitions' reconstructions")
    table.add_argument("out", type=Path)
    args = parser.parse_args(argv)
    if args.command in ("split", "adopt"):
        pieces = (
            split(
                args.capture,
                args.out,
                band=tuple(args.band),
                min_laps=args.min_laps,
                margin=args.margin,
            )
            if args.command == "split"
            else adopt(args.folder, band=tuple(args.band), min_laps=args.min_laps)
        )
        for piece in pieces:
            laps = "-" if piece.laps is None else f"{piece.laps:.2f}"
            print(
                f"frames {piece.first}-{piece.last}: period {piece.period}, laps {laps}, "
                f"{piece.reason}" + (f" -> {piece.folder}" if piece.folder else "")
            )
        return 0 if any(piece.used for piece in pieces) else 1
    if args.command == "reconstruct":
        return reconstruct(args.out, args.depth_band, args.workers)
    if args.command == "score":
        return score(args.out, args.subject, args.band, args.stride)
    for row in summary(args.out):
        print(json.dumps(row))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
