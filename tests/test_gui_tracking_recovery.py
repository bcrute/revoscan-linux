"""A live capture after it has lost the object: the next piece, and captures recovered before.

What this is about
------------------
Task 020 stopped the 2026-08-28 failure from being invisible: three consecutive
frames that cannot be placed publish one immutable ``tracking-loss.json``. From
2026-09-24 the capture then looked for the object again by HOLDING the frames it
was handed until two agreeing searches placed them, and wrote nothing meanwhile.

Since 2026-09-30 it does not wait: the loss ends the PIECE, never the scan. The
next piece starts at once, in its own directory, every frame after the loss is
written into it and tracked by its own tracker, and the live search that used
to gate everything only tries to join the piece sooner than Reconstruct would
(``test_gui_tracking_loss.py`` and ``test_gui_pause.py`` drive the rest). What
this file keeps:

- the loss record is published FIRST and the frames written as tracking was
  lost stay on disk and out of every piece;
- the live search of the piece after a loss: paced by its own cost, and a join
  only on two agreeing searches, recorded beside the piece;
- the endings of a capture whose piece after a loss was joined live;
- captures RECOVERED before 2026-09-30, with a recovery segment closing their
  loss: they still read back, and Reconstruct registers them piece by piece,
  re-checking the recovery's bridge as the recorded join it is.

How these drive it
------------------
The real :meth:`~scanner3d.gui.ScannerWindow._start_capture` and its callbacks,
the real dequeue loop against the scripted fake driver, the real publishers,
the real authoritative reader and the real GUI slots. Deprojection, adjacent
alignment and the relocalization DECISION are stubbed, for the reason they are
stubbed in ``test_gui_pause.py``.
"""

from __future__ import annotations

from itertools import pairwise
from pathlib import Path
from typing import cast

import pytest

pytest.importorskip("PySide6")

from scanner3d import capture_sequence as capture_sequence_module
from scanner3d import gui
from scanner3d.capture_sequence import (
    TrackingLossUnresolved,
    read_capture_sequence,
    read_tracking_loss,
)
from scanner3d.geometry import rotation_about_axis
from scanner3d.pieces import DepthImages, TurntableFrames
from scanner3d.relocalize import (
    MAX_ATTEMPTS,
    MAX_TENTATIVE_FRAMES,
)
from tests.fake_v4l2 import stream_kernel, stream_node, whole_frame
from tests.gui_harness import (
    CaptureWindow,
    accepting,
    alignments,
    capture_dir,
    clouds,
    decisions,
    live,
    mesh_budget,
    meshable_clouds,
    models,
    recording_assembly,
    recovery_clock,
    refusing,
    searches,
    sphere_raw_frame,
    start_capture,
    start_reconstruct,
    tentative_clouds,
)

__all__ = [
    "alignments",
    "capture_dir",
    "clouds",
    "decisions",
    "live",
    "mesh_budget",
    "meshable_clouds",
    "models",
    "recovery_clock",
    "searches",
    "stream_kernel",
    "stream_node",
    "tentative_clouds",
]

#: Autouse for the reason it is autouse in the pause tests: a search that ran on
#: a real thread would let the machine decide when the answer arrived.
pytestmark = pytest.mark.usefixtures("searches", "recovery_clock")

#: The bridge a scripted acceptance carries. Neither identity nor axis aligned,
#: so a capture that composed it the wrong way round, or dropped it, would not
#: accidentally still produce a plausible pose chain.
BRIDGE = rotation_about_axis((0.3, 0.7, 0.65), 0.7, through=(0.0, 0.0, 120.0))


def frames(count: int) -> tuple[object, ...]:
    """``count`` whole frames, each with a fill byte of its own."""
    return tuple(whole_frame(1 + index, buffer_index=index % 4) for index in range(count))


def run(window: CaptureWindow, stream_kernel, delivered: int) -> None:
    stream_kernel(frames(delivered))
    start_capture(window)


def capture_of(window: CaptureWindow) -> Path:
    return cast(Path, window._capture_dir)


def states(window: CaptureWindow) -> list[str]:
    return [state.state for state in window.pause_states]


def details(window: CaptureWindow) -> str:
    return "\n".join(state.detail for state in window.pause_states)


def saved(window: CaptureWindow) -> list[int]:
    return [cast(int, count) for (count,) in window.worker.saved.emitted]


#: The frames whose alignment fails, chosen so that the loss lands well after
#: the accepted-model threshold: attempts 12, 13 and 14 are frames 12, 13 and
#: 14, and by then 12 frames have aligned.
LOSING = {12, 13, 14}
#: What the loss those failures produce names: the last frame that aligned, and
#: the three that did not.
LAST_ALIGNED = 11
EXCLUDED = [12, 13, 14]


def losing_capture(
    window: CaptureWindow, stream_kernel, delivered: int, decisions, outcomes
) -> list[int]:
    """A capture that loses tracking at frame 14 and then decides ``outcomes``."""
    asked = decisions(outcomes)
    run(window, stream_kernel, delivered)
    return asked


# -- an accepted recovery ---------------------------------------------------


def test_the_failed_frames_stay_on_disk_and_stay_out_of_the_scan(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Not deleted, not renamed, not moved, and not quietly readmitted.

    They are the evidence for the loss. What the recovery changes is that the
    capture is readable again, not what happened to them.
    """
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=24)
    losing_capture(window, stream_kernel, 24, decisions, [accepting(BRIDGE)])

    on_disk = [int(path.stem.split("_")[1]) for path in window.raw_frames_on_disk()]
    assert on_disk == list(range(24))
    sequence = read_capture_sequence(capture_of(window))
    assert set(EXCLUDED).isdisjoint(frame.index for frame in sequence.frames)
    for frame in sequence.excluded:
        assert frame.path.parent == capture_of(window)


# -- when it cannot be done -------------------------------------------------


def test_the_search_never_stops_asking_but_only_with_new_frames_and_at_its_own_pace(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions, recovery_clock
) -> None:
    """Unbounded in count and in time; bounded in what it costs and repeats.

    Sixty deliveries at a quarter of a second each, every search refused. The
    old ceiling of eight searches is passed, but a search is never repeated at
    the frame rate: the recovery's own minimum gap spaces them two deliveries
    apart here, and each one is made over a segment holding a frame the last
    one did not see.
    """
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=60)
    asked = losing_capture(window, stream_kernel, 60, decisions, [refusing("no overlap")])

    # 45 deliveries after the loss; the first search waits for three held
    # frames, then one every RECOVERY_SEARCH_MIN_GAP_S = two deliveries.
    assert recovery_clock.step * 2 == gui.RECOVERY_SEARCH_MIN_GAP_S
    assert len(asked) > MAX_ATTEMPTS
    assert len(asked) == 1 + (45 - 3) // 2
    # The segment slides rather than growing, and each search has more evidence
    # than the one before until the ceiling is reached.
    assert asked == sorted(asked)
    assert max(asked) == MAX_TENTATIVE_FRAMES
    assert "NOT recovered" not in details(window)


# -- no deadline: what bounds a recovery instead -----------------------------
#
# A recovery used to end itself after eight searches or 180 seconds. Nothing
# ends it now but a published recovery or the capture ending. What it is
# bounded by instead is what a search may cost, how old an answer may be, and
# the evidence a new search needs - and none of those is a way to give up.


def test_searches_are_throttled_by_what_they_cost(
    stream_kernel,
    capture_dir: Path,
    live,
    tentative_clouds,
    recovery_clock,
    monkeypatch,
) -> None:
    """A slow search buys the previews at least as much time again before the next.

    Each search here takes two seconds of the recovery's clock. At a duty of
    one half, the next may not start until two more seconds have passed - eight
    deliveries at a quarter of a second - however many new frames have been
    held meanwhile.
    """
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=60)
    delivered = [0]
    window.worker.preview.connect(lambda _raw: delivered.__setitem__(0, delivered[0] + 1))
    calls: list[int] = []

    def decide(*_args: object, **_kwargs: object) -> object:
        calls.append(delivered[0])
        recovery_clock.advance(2.0)
        return refusing("no overlap")

    monkeypatch.setattr(gui, "relocalize", decide)
    run(window, stream_kernel, 60)

    assert len(calls) >= 3
    gaps = [later - earlier for earlier, later in pairwise(calls)]
    assert gui.RECOVERY_SEARCH_DUTY == 0.5
    assert all(gap >= 2.0 / recovery_clock.step for gap in gaps), gaps


# -- a match has to be confirmed before it is used ---------------------------
#
# Retrying without limit gives a chance fit more chances. On 20260924-144314 four
# accepted searches over neighbouring windows of the same held frames placed
# them up to 13 degrees and 30 mm apart. So an acceptance joins the scan only
# when the next search, holding at least one frame it did not, is accepted too
# and puts every frame both held in the same place.

#: A second placement, well outside the same-placement tolerance of BRIDGE.
ELSEWHERE = rotation_about_axis((0.3, 0.7, 0.65), 0.95, through=(0.0, 0.0, 120.0))


# -- every delivery held while searching (2026-09-30) ----------------------------


# -- the held segment follows the scanner ------------------------------------


# -- what the window does ---------------------------------------------------


def test_a_recovered_capture_ends_by_pointing_at_the_frames_rather_than_the_loss(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """The closing sentence follows the state the capture actually ended in."""
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=24)
    losing_capture(window, stream_kernel, 24, decisions, [accepting(BRIDGE)])

    assert "Press Reconstruct" in window.report


def test_a_recovered_capture_counts_the_scan_and_the_evidence_apart_when_it_ends(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """The folder holds more frames than the scan does, and the ending says so.

    The live counter had already shown every file written, excluded ones
    included. An ending that quietly reported only the reconstructable ones
    would look like frames had gone missing between the last heartbeat and the
    last sentence; one that reported only the total would be calling failure
    evidence part of the scan.
    """
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=24)
    losing_capture(window, stream_kernel, 24, decisions, [accepting(BRIDGE)])

    sequence = read_capture_sequence(capture_of(window))
    assert (len(sequence.frames), len(sequence.excluded)) == (21, 3)
    report = window.report
    assert "Captured 21 frames" in report
    assert "3 further frame(s) - 24 files in all - were written while tracking was lost" in report
    assert "NOT part of the 21 reconstructable frames" in report
    # The number the operator was last shown while it ran. It does not fall.
    assert saved(window)[-1] == 24
    assert len(window.raw_frames_on_disk()) == 24


# -- more than one episode, and pausing around them -------------------------


# -- the one reader decides for both entry points ---------------------------


# -- the window's own Reconstruct, over a folder a recovery closed ----------


def _recovered_capture_on_disk(root: Path) -> Path:
    """A finished capture: 9 aligned frames, 3 lost, then 3 recovered and 3 more.

    Built through the real publishers rather than by hand, so what Reconstruct
    reads back is what a capture would actually have left behind. Every frame is
    the same real 512000-byte render, because the export downstream reads these
    bytes and refuses anything shorter.
    """
    from scanner3d.capture_sequence import publish_recovery_segment, publish_tracking_loss
    from scanner3d.geometry import Rigid as _Rigid

    capture = root / "recovered-scan"
    capture.mkdir()
    raw = sphere_raw_frame()
    for index in range(12):
        (capture / f"frame_{index:04d}.raw").write_bytes(raw)
    publish_tracking_loss(
        capture,
        last_aligned_frame_index=8,
        failures=[
            capture_sequence_module.AlignmentFailure(
                frame_index=index,
                failure_type="RegistrationError",
                message="synthetic: point-to-plane singular in translation z",
            )
            for index in (9, 10, 11)
        ],
    )
    loss = read_tracking_loss(capture)
    assert loss is not None
    publish_recovery_segment(
        capture,
        loss_dir=capture,
        loss=loss,
        frames=[(12 + offset, raw) for offset in range(3)],
        transform=BRIDGE,
        evidence={
            **accepting(BRIDGE).as_dict(),
            "local_chain": {
                "gates": {"local_max_residual": 1.5},
                "edges": [
                    {
                        "frame": frame,
                        "rmse": 0.02,
                        "converged": True,
                        "iterations": 11,
                        "matched_fraction": 0.9,
                        "used_fraction": 0.8,
                        "resolved_backend": "python",
                        "accepted": True,
                        "refusals": [],
                    }
                    for frame in (1, 2)
                ],
                "anchor_frames": 1,
            },
        },
        limitations=("a synthetic recovery, published by this test",),
    )
    for index in range(15, 18):
        (capture / "segment-0001" / f"frame_{index:04d}.raw").write_bytes(raw)
    del _Rigid
    return capture


def test_the_window_reconstruct_refuses_a_capture_whose_loss_is_still_open(
    tmp_path: Path, meshable_clouds, mesh_budget, monkeypatch
) -> None:
    """The other half of the inheritance, through the window rather than the CLI."""
    capture = _recovered_capture_on_disk(tmp_path)
    (capture / "segment-0001" / "bridge.json").unlink()
    window = CaptureWindow(frames=1)

    with pytest.raises(TrackingLossUnresolved, match="segment-0001"):
        start_reconstruct(window, capture, monkeypatch)

    assert window.completed == []


def test_the_piece_after_a_loss_is_written_whole_and_joined_live_when_two_searches_agree(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """The whole arc since 2026-09-30: lost, a new piece at once, written, joined live.

    Frames 0-11 aligned, 12-14 lost, and piece 2 starts at frame 15: every
    frame after the loss is written into it as it arrives, and the live search
    joins it once two searches agree - recorded in its ``join.json``, against
    the last frame that aligned before the loss.
    """
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=24)
    losing_capture(window, stream_kernel, 24, decisions, [accepting(BRIDGE)])

    sequence = read_capture_sequence(capture_of(window))
    root, piece = sequence.pieces
    assert [frame.index for frame in root.frames] == list(range(LAST_ALIGNED + 1))
    assert [frame.index for frame in sequence.excluded] == EXCLUDED
    assert piece.started_by == "tracking_loss"
    assert [frame.index for frame in piece.frames] == list(range(15, 24))
    assert piece.join is not None
    assert (piece.join.anchor_index, piece.join.reference_index) == (15, LAST_ALIGNED)
    assert set(states(window)) <= {"running", "paused"}
    assert "was recognised and joined" in details(window)


def test_a_loss_before_there_is_enough_model_starts_a_piece_with_no_live_search(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Too little is joined to recognise anything against: the piece waits for Reconstruct."""
    live(failed_alignments={2, 3, 4})
    window = CaptureWindow(frames=20)
    asked = losing_capture(window, stream_kernel, 20, decisions, [accepting(BRIDGE)])

    assert asked == []
    sequence = read_capture_sequence(capture_of(window))
    assert len(sequence.pieces) == 2 and sequence.pieces[1].join is None
    assert len(window.raw_frames_on_disk()) == 20


def test_a_capture_whose_piece_after_a_loss_was_never_placed_reads_back_in_two_pieces(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Neither entry point carries a check of its own; both ask the reader."""
    live(failed_alignments=LOSING)
    window = CaptureWindow(frames=40)
    losing_capture(window, stream_kernel, 40, decisions, [refusing("no overlap")])

    sequence = read_capture_sequence(capture_of(window))
    assert [len(piece.frames) for piece in sequence.pieces] == [LAST_ALIGNED + 1, 25]
    assert [frame.index for frame in sequence.excluded] == EXCLUDED
    assert sequence.bridges == () and sequence.ended_in_loss is None
    with pytest.raises(capture_sequence_module.BridgeRecordUnusable, match="2 pieces"):
        sequence.boundaries()


def test_the_window_reconstruct_registers_a_recovered_capture_piece_by_piece(
    tmp_path: Path, meshable_clouds, mesh_budget, monkeypatch
) -> None:
    """A capture recovered before pieces existed: its recovery segment is a piece, re-checked.

    A glob of the root would register twelve frames - the nine that aligned AND
    the three written while tracking was lost. The reader hands over the nine
    and the six of the recovery segment, as two pieces, and the recovery's
    bridge is the second piece's recorded join, for the assembly to re-check.
    """
    seen = recording_assembly(monkeypatch)
    capture = _recovered_capture_on_disk(tmp_path)
    window = CaptureWindow(frames=1)

    start_reconstruct(window, capture, monkeypatch)

    assert len(seen) == 1 and seen[0]["clouds"] == 15
    sequence = cast(capture_sequence_module.CaptureSequence, seen[0]["sequence"])
    root, piece = sequence.pieces
    assert len(root.frames) == 9 and len(piece.frames) == 6
    assert piece.join is not None and piece.join.kind == "recovery-bridge"
    assert piece.join.transform == BRIDGE
    assert len(sorted(capture.rglob("frame_*.raw"))) == 18


def test_the_window_reconstruct_never_offers_a_capture_in_pieces_to_the_turntable_model(
    tmp_path: Path, meshable_clouds, mesh_budget, monkeypatch
) -> None:
    """One axis and one rate cannot describe a reposition: never the capture as one turn.

    Each piece is offered to the model on its own, inside the join, with the
    frames and times handed over here.
    """

    def turntable(*_args: object, **_kwargs: object) -> object:
        raise AssertionError("a capture in pieces was offered to the turntable model")

    seen = recording_assembly(monkeypatch)
    monkeypatch.setattr(gui, "register_turntable", turntable)
    capture = _recovered_capture_on_disk(tmp_path)
    window = CaptureWindow(frames=1)

    start_reconstruct(window, capture, monkeypatch)

    assert "one turntable axis cannot describe a reposition" in window.report
    assert "capture: This capture lost tracking 1 time(s)" in window.report
    (call,) = seen
    frames = cast(TurntableFrames, call["turntable"])
    assert len(frames.raws) == call["clouds"]
    assert frames.times is None or len(frames.times) == call["clouds"]
    assert frames.depth_scale > 0.0
    # And the frames as they are fused, as depth images, for the last fit of a join.
    images = cast(DepthImages, call["images"])
    assert len(images.raws) == call["clouds"] and images.supports is None
