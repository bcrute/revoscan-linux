"""Pausing a capture, moving the object, and joining the two halves honestly.

What this is about
------------------
The operator can reach roughly two thirds of an object on a turntable. The other
third is whatever the object is standing on, and the only way to scan it is to
pick the object up and put it down differently - at which point the assumption
every frame of a capture rests on, that this frame is a small step from the last
one, is simply false. Adjacent alignment handed that pair does not fail. It
returns a small residual and a confident transform for a placement that is
nonsense, and the resulting model looks like a scan.

So a pause is three separate promises, and this module is about all three:

- while paused, NOTHING happens. No file, no count, no pose, no model. The
  camera views keep moving, because framing the new position is the entire
  reason the operator asked for the pause.
- on resume, a few frames are held back and the capture visibly WAITS. They are
  in memory, they are not on disk, they are not in any count, and they are not
  in the picture, until a global relocalization against the model already
  accepted has cleared every named gate - and, since 2026-09-24, until the
  search after it has cleared them too and put the frames in the same place.
- when it does clear, the whole batch and its evidence appear at once - one
  directory rename - and the model updates immediately, because an operator who
  has just been told it worked has to be able to see that it worked.

And when it does NOT clear, the capture folder is byte for byte what it was
before the pause. That is the case worth most of these tests: a refusal that
leaves a trace is a refusal that has contaminated a scan.

How these drive it
------------------
Through the real :meth:`~scanner3d.gui.ScannerWindow._start_capture`, its real
``on_frame`` AND its real post-requeue ``after_frame``, the real dequeue loop
against the scripted fake driver, the real
:class:`~scanner3d.gui.PauseControl`, the real
:func:`~scanner3d.capture_sequence.publish_segment` and the real GUI slots.

The split between those two callbacks is itself under test here. ``on_frame``
runs while the driver's buffer is still owned by userspace, so it does the
deciding and nothing else; everything a resume actually costs - deprojecting a
held frame, chaining it, and the global search - happens in ``after_frame``,
once ``VIDIOC_QBUF`` has returned. The search then runs off the stream thread
entirely, on an executor :class:`~tests.gui_harness.HeldExecutor` stands in for,
so a test can either have the answer arrive inline or freeze one in flight and
ask what the capture managed to do meanwhile.

The operator's button presses are fired from a slot on the depth-preview
channel, which is offered every complete delivery - including while paused,
which is the point. A press therefore lands between the driver handing a buffer
over and ``on_frame`` seeing it, which is exactly where a real press lands
relative to a frame, and it makes "which frame did the pause take effect on" a
question with one answer rather than a race.

The relocalization DECISION is stubbed in most of these, and that is deliberate
rather than avoidance: the questions here are about the state machine - what is
written, what is counted, what is published, what is left behind - and a test
that cannot choose whether a decision accepts or refuses cannot ask them. The
evaluator's own correctness lives in ``test_relocalize.py``, and one test below
runs the whole thing for real against a known large reposition so that the two
halves are joined by something.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import replace
from itertools import pairwise
from pathlib import Path
from typing import cast

import pytest

pytest.importorskip("PySide6")

from scanner3d import gui, pipeline
from scanner3d.capture_sequence import (
    MIN_PIECE_FRAMES,
    PIECE_JOIN_RECORD_NAME,
    PIECE_RECORD_NAME,
    STAGING_PREFIX,
    BridgeBoundary,
    CaptureSequence,
    publish_segment,
    read_capture_sequence,
)
from scanner3d.geometry import Point, Rigid, rotation_about_axis
from scanner3d.gui import (
    MIN_PAUSE_REFERENCE_CLOUDS,
    PauseState,
    ReconstructionOutcome,
)
from scanner3d.multiview import CoarseAlignment, coarse_align
from scanner3d.pipeline import SweepReconstruction
from scanner3d.project import PROJECT_NAME
from scanner3d.relocalize import (
    MAX_TENTATIVE_BYTES,
    MAX_TENTATIVE_FRAMES,
    MIN_TENTATIVE_FRAMES,
    Relocalization,
    judge_local_edge,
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
    local_fit,
    mesh_budget,
    meshable_clouds,
    models,
    recording_assembly,
    recovery_clock,
    refusing,
    relocalization_candidate,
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


#: Autouse, so nothing below can accidentally race a real search thread: the
#: shared ``searches`` fixture runs a submitted relocalization inline unless a
#: test asks for it by name in order to hold one in flight.
pytestmark = pytest.mark.usefixtures("searches", "recovery_clock")


@pytest.fixture(autouse=True)
def _a_search_due_at_every_held_frame(recovery_clock) -> None:
    """Deliveries half a second apart: the search schedule's own minimum gap.

    Since 2026-09-28 a Resume searches by the automatic recovery's rules,
    including its throttle - the next search no sooner than
    ``RECOVERY_SEARCH_MIN_GAP_S`` after the last one finished - measured on the
    recovery's clock. At that pace every newly held frame is due for a search,
    as it was under the old Resume, so these tests go on asserting the state
    machine they were written for. The throttle itself is asserted where it is
    the subject (``tests/test_gui_tracking_recovery.py``, and the persistent
    Resume tests below).
    """
    recovery_clock.step = gui.RECOVERY_SEARCH_MIN_GAP_S


def frames(count: int) -> tuple[object, ...]:
    """``count`` whole frames, each with a fill byte of its own.

    The fill is the frame's identity all the way through: it is what the driver
    writes, what reaches disk, and what the stubbed deprojection below reads to
    decide which cloud this frame is. So a test can say which frame's geometry
    ended up where without threading an index through the capture.
    """
    return tuple(whole_frame(1 + index, buffer_index=index % 4) for index in range(count))


def _states(window: CaptureWindow) -> list[str]:
    return [state.state for state in window.pause_states]


def _details(window: CaptureWindow) -> str:
    return "\n".join(state.detail for state in window.pause_states)


# -- the operator ----------------------------------------------------------


def operating(window: CaptureWindow, script: dict[int, str]) -> list[int]:
    """Press Pause at the scripted deliveries, and record which they were.

    Wired to the depth-preview channel because that one is offered EVERY
    complete delivery, paused or not. A hook on the saved-frame count would go
    quiet at exactly the moment a test needs to press Resume.
    """
    pressed: list[int] = []
    seen = [0]

    def act(_raw: object) -> None:
        index = seen[0]
        seen[0] += 1
        action = script.get(index)
        if action == "pause":
            window.pause()
            pressed.append(index)
        elif action == "resume":
            window.resume()
            pressed.append(index)

    window.worker.preview.connect(act)
    return pressed


# -- stubbed deprojection and decisions ------------------------------------


def _run(
    window: CaptureWindow,
    kernel_factory,
    delivered: int,
    script: dict[int, str],
) -> list[int]:
    kernel_factory(frames(delivered))
    pressed = operating(window, script)
    start_capture(window)
    return pressed


# -- while paused, nothing happens -----------------------------------------


def test_a_paused_capture_writes_no_frame_moves_no_count_and_draws_no_model(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """The three things a pause exists to prevent, asserted as three counts.

    A pause that merely stopped the model refreshing, or merely stopped the
    counter, would look identical from the toolbar and would still be splicing
    frames of a moved object into the scan.
    """
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=16)
    _run(window, stream_kernel, 16, {10: "pause"})

    # Ten frames were committed before the pause; the six after it were not.
    assert len(window.frames_on_disk()) == 10
    assert [count for (count,) in window.worker.saved.emitted][-1] == 10
    assert not list(window._capture_dir.glob("segment-*"))  # type: ignore[union-attr]
    assert "paused" in _states(window)
    # Every delivery still reached the depth preview, paused or not: framing the
    # new position is what the operator paused in order to do.
    assert len(window.worker.preview.emitted) == 16


def test_the_model_stops_growing_while_paused_and_no_pose_is_placed(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """A pose placed for a frame taken after the object moved is the whole bug."""
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=18)
    _run(window, stream_kernel, 18, {9: "pause"})

    # The refresh schedule is 3 then every four alignments, so nine committed
    # frames produce exactly two models. Nothing after the pause produced a
    # third, and nothing after the pause raised the count either.
    aligned = [cast(gui.ModelSnapshot, s).aligned for (s,) in window.worker.coverage.emitted]
    assert aligned == [3, 7]


def test_a_pause_before_there_is_enough_scanned_is_refused_with_guidance(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Refused, not accepted-and-then-broken.

    A relocalization is measured against the model already accepted. Below a
    few frames there is no such model, so a pause taken then could only ever
    end in a refusal to resume - and by then the operator has already moved the
    object and cannot undo it.
    """
    live()
    asked = decisions([accepting(Rigid.identity())])
    window = CaptureWindow(frames=12)
    _run(window, stream_kernel, 12, {2: "pause", 6: "resume"})

    # Nothing was ever held back, and every frame reached disk.
    assert len(window.frames_on_disk()) == 12
    assert asked == []
    assert "Pause not taken" in window.report
    assert f"{MIN_PAUSE_REFERENCE_CLOUDS}" in _details(window)
    # And the toolbar put itself back up, without that looking like a press.
    assert window._pause_action.isChecked() is False


def test_a_refused_pause_puts_the_button_back_up_without_looking_like_a_press(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Setting the action would re-enter the handler and ask to resume a pause
    that never started. The signal is blocked across the change, and this is the
    only thing that checks it stays blocked."""
    live()
    decisions([accepting(Rigid.identity())])
    window = CaptureWindow(frames=10)
    _run(window, stream_kernel, 10, {1: "pause"})

    assert window._pause_action.isChecked() is False
    assert window._pause_action.blocked is False, "the block must be restored, not left on"


def test_a_pause_waits_for_a_frame_that_aligns_and_commits_the_ones_it_waits_through(
    stream_kernel, capture_dir: Path, clouds, alignments, models, tentative_clouds, decisions
) -> None:
    """A pause is taken at a frame that BOTH reached disk and aligned.

    The bridge is measured against the last aligned pose and recorded against
    the frame immediately before the segment, so those two have to be the same
    frame or the record describes a pair that does not exist. When the last
    committed frame did not align, the pause therefore waits - and the frames it
    waits through are committed normally, because dropping them would guarantee
    there is never another aligned frame and the wait could only ever end in a
    refusal.
    """
    alignments({9})
    models(set())
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=16)
    _run(window, stream_kernel, 16, {10: "pause"})

    # The ninth frame did not align, so the pause deferred and frame ten was
    # written anyway. Frame eleven onwards is where it took effect.
    assert len(window.frames_on_disk()) == 11
    assert "Pausing at the next frame that aligns" in _details(window)
    assert "paused" in _states(window)


# -- resuming holds frames back --------------------------------------------


def test_three_frames_are_required_before_a_decision_is_even_attempted(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """One noisy view will find somewhere plausible to sit on almost any model.

    The counts the evaluator was called with are the assertion: the first
    attempt is made with three frames, never one and never two.
    """
    live()
    asked = decisions([refusing("not enough evidence yet")])
    window = CaptureWindow(frames=20)
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    assert asked, "no decision was attempted at all"
    assert min(asked) >= MIN_TENTATIVE_FRAMES
    assert asked[0] == MIN_TENTATIVE_FRAMES
    # And each retry saw one more frame than the last: a retry that added no
    # evidence would be the same decision re-run at the frame rate.
    assert asked == sorted(asked)
    assert all(later > earlier for earlier, later in pairwise(asked))


# -- acceptance -------------------------------------------------------------


def test_ordinary_tracking_continues_from_the_bridged_pose(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """After acceptance the capture is an ordinary capture again.

    Frames go back to being written the moment they arrive, into the segment
    that now owns them, and the model keeps growing from the count the batch
    left it at rather than restarting.
    """
    live()
    decisions([accepting(Rigid.identity())])
    window = CaptureWindow(frames=22)
    _run(window, stream_kernel, 22, {10: "pause", 13: "resume"})

    sequence = read_capture_sequence(cast(Path, window._capture_dir))
    assert [frame.index for frame in sequence.frames] == list(range(19))
    # Every frame after the batch is in the segment directory and none of them
    # is in the boundary record: they are ordinary frames of an ordinary chain.
    after = [frame for frame in sequence.frames if frame.index >= 13]
    assert after and all(frame.segment == "segment-0001" for frame in after)
    # Fourteen is off the ordinary schedule - it is ten accepted frames plus the
    # confirmed batch of four - which is the immediate model acceptance
    # publishes, and the refreshes after it prove tracking simply carried on.
    aligned = [cast(gui.ModelSnapshot, s).aligned for (s,) in window.worker.coverage.emitted]
    assert 14 in aligned
    assert max(aligned) > 14


# -- a placement has to be confirmed before it is used ------------------------
#
# The owner's decision of 2026-09-24, after an automatic recovery was made to
# require it: one accepted search no longer joins a Resume to the scan. On
# capture 20260924-144314 four accepted searches over the same held frames
# placed them up to 13 degrees and 30 mm apart, so the search after an
# acceptance - holding at least one frame more - has to be accepted too and put
# every frame both held in the same place. The implementation is the recovery's
# own; these drive it through the Resume path.

#: Two placements well outside the same-placement tolerance of each other.
HERE = rotation_about_axis((0.0, 1.0, 0.0), 1.9, through=(0.0, 0.0, 120.0))
ELSEWHERE = rotation_about_axis((0.3, 0.7, 0.65), 0.95, through=(0.0, 0.0, 120.0))


# -- every delivery held while a search runs (2026-09-30) ---------------------
#
# The owner's live Resume of 2026-09-30 took 32 s to join. Each search took
# about a second, every delivery that arrived meanwhile was dropped, and the
# search after an acceptance was over what arrived after it - chained across a
# gap the operator's movement had broken, or restarted from scratch - so the
# frames an acceptance was about were gone before a second search could
# confirm it. Since then every delivery is held (``HELD_FRAMES``), each search
# is over a snapshot of the newest of them, and an acceptance waits for any
# later search that shares its frames. None of the gates changed.


def _refusal_placing(transform: Rigid | None) -> Relocalization:
    """A refusal whose best refined placement is ``transform`` - or that placed nothing."""
    refused = refusing(
        "a genuinely different placement fits almost as well (1.10x the winner's residual, "
        "under the 1.25 margin)"
    )
    if transform is None:
        return replace(refused, candidates=())
    return replace(refused, candidates=(replace(relocalization_candidate(), transform=transform),))


@pytest.mark.parametrize("placed", [None, HERE], ids=["places-nothing", "places-them-the-same"])
def test_an_acceptance_waits_through_a_refusal_that_does_not_contradict_it(
    stream_kernel, capture_dir: Path, live, decisions, placed: Rigid | None
) -> None:
    live()
    asked = decisions([accepting(HERE), _refusal_placing(placed), accepting(HERE)])
    window = CaptureWindow(frames=24)
    _run(window, stream_kernel, 24, {10: "pause", 13: "resume"})

    assert asked[:3] == [3, 4, 5]
    piece = read_capture_sequence(cast(Path, window._capture_dir)).pieces[1]
    assert piece.join is not None
    confirmation = cast(dict, piece.join.evidence["confirmation"])
    assert confirmation["frames_compared"] == 3
    assert piece.join.evidence["piece_search"]["unconfirmed_acceptances"] == 0  # type: ignore[index]


def test_a_refusal_that_puts_the_frames_elsewhere_withdraws_the_waiting_acceptance(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    live()
    asked = decisions(
        [accepting(HERE), _refusal_placing(ELSEWHERE), accepting(HERE), accepting(HERE)]
    )
    window = CaptureWindow(frames=24)
    _run(window, stream_kernel, 24, {10: "pause", 13: "resume"})

    assert asked[:4] == [3, 4, 5, 6]
    piece = read_capture_sequence(cast(Path, window._capture_dir)).pieces[1]
    assert piece.join is not None
    assert piece.join.evidence["piece_search"]["unconfirmed_acceptances"] == 1  # type: ignore[index]
    assert "it is not used" in _details(window)


# -- a Resume that does not give up by itself (2026-09-28) --------------------
#
# Until 2026-09-28 a Resume ended itself after eight searches or 180 seconds -
# with one extra search allowed past either, only to confirm an acceptance made
# on the last of them. The owner asked for a Resume to search the way the
# automatic recovery has since 2026-09-24: until a placement is published, the
# operator pauses again, or the capture ends. These pin that it does, by the
# recovery's own rules, and that nothing about what may join changed.


# -- refusal leaves nothing behind ------------------------------------------


def test_the_tentative_buffer_slides_rather_than_growing(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Held frames are bounded, and the bound drops the OLDEST.

    The segment has to keep describing where the scanner is now, which is what
    the operator is currently moving - so the newest frame is never the one
    refused.
    """
    live()
    asked = decisions([refusing("no overlap")])
    window = CaptureWindow(frames=40)
    _run(window, stream_kernel, 40, {10: "pause", 13: "resume"})

    assert asked
    assert max(asked) <= MAX_TENTATIVE_FRAMES


# -- races, stops and teardown ---------------------------------------------


def test_stop_while_paused_leaves_no_segment_and_no_staging_artifact(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Stop stops, and a pause in flight is not a half-written scan."""
    live()
    decisions([accepting(Rigid.identity())])
    window = CaptureWindow(frames=30)
    stream_kernel(frames(30))

    seen = [0]

    def act(_raw: object) -> None:
        index = seen[0]
        seen[0] += 1
        if index == 10:
            window.pause()
        elif index == 13:
            window._stop()

    window.worker.preview.connect(act)
    start_capture(window)

    assert window.stopped == 1
    assert window.completed == []
    capture = cast(Path, window._capture_dir)
    assert not list(capture.glob("segment-*"))
    assert not list(capture.glob(f"{STAGING_PREFIX}*"))
    assert len(window.frames_on_disk()) == 10
    assert "10 frames were already written" in window.report


# -- the search runs behind the requeue, and off this thread ---------------


def test_the_global_search_starts_only_after_the_buffer_went_back_to_the_driver(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions, searches
) -> None:
    """The one ordering that makes a slow match survivable.

    Deprojection, the local chain and the global search all used to run between
    ``VIDIOC_DQBUF`` and ``VIDIOC_QBUF``, so the driver was left holding no free
    buffer for the whole of a search - the depth view froze, deliveries backed
    up, and the Stop poll (which happens after the requeue) could not be
    reached. Here the search records how many buffers had been handed back at
    the instant it was submitted, and it is always all of them.
    """
    live()
    decisions([refusing("no overlap")])
    kernel = stream_kernel(frames(20))
    # Taken buffers and returned buffers, at the instant each search starts.
    searches.watch = lambda: (len(kernel.dequeued), len(kernel.requeued))
    window = CaptureWindow(frames=20)
    operating(window, {10: "pause", 13: "resume"})
    start_capture(window)

    assert searches.watched, "no search was ever submitted"
    # The whole claim, in one line: at the moment a global search begins,
    # userspace owns no buffer. Every one the driver handed over has gone back.
    assert all(taken == returned for taken, returned in searches.watched)
    # And searches happened DURING the run rather than only at the end of it,
    # so this is not trivially true of a stream that had already finished.
    assert len(searches.watched) >= 2
    assert min(taken for taken, _returned in searches.watched) < 20
    assert len(kernel.requeued) == len(kernel.dequeued) == 20


def test_the_worker_thread_is_shut_down_when_an_ordinary_capture_ends(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions, searches
) -> None:
    """And is never started at all by a capture that was never paused.

    A thread per capture that nothing ever asked for is a thread leaked once per
    scan, and the search is the only thing that needs one.
    """
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=8)
    _run(window, stream_kernel, 8, {})

    assert searches.submitted == 0
    assert searches.shutdowns == []


# -- the tentative segment has to chain to itself --------------------------


# -- held frames that disagree are cut back to the newest run (2026-09-28) ----
#
# 20260928-150210's first Resume: the local chain accepted delivery 145 as the
# next frame after 135 at residual 2.57 against the 2.60 gate, a false link, and
# every search holding frames from both sides was refused because some of them
# landed on the model and some did not. Now such a refusal cuts the chain at its
# most strained link and keeps only the frames after it.


# -- the bounds are bounds -------------------------------------------------


def test_the_byte_ceiling_holds_however_many_frames_arrive() -> None:
    """The bound is a bound, not a target the buffer settles above.

    Frames sized so that exactly the minimum number fit: the buffer fills to
    three and then slides, and the held total never crosses the ceiling however
    many more arrive.
    """
    segment = gui.TentativeSegment.empty()
    exactly_a_third = bytes(MAX_TENTATIVE_BYTES // MIN_TENTATIVE_FRAMES)

    for _ in range(MIN_TENTATIVE_FRAMES + 4):
        assert segment.add(exactly_a_third, ((0.0, 0.0, 1.0),), Rigid.identity(), None) == ""
        assert segment.held_bytes <= MAX_TENTATIVE_BYTES

    assert segment.frames == MIN_TENTATIVE_FRAMES
    assert segment.dropped == 4


def test_a_slid_segment_numbers_its_links_from_its_new_anchor() -> None:
    """A segment that has slid publishes a chain the reader accepts.

    A link's ``frame`` is its position IN THE SEGMENT, and the reader requires
    exactly positions 1 to n-1. The links used to keep the numbers they were
    added under, so a segment that had slid past its bound described a chain
    starting part-way along itself - unreachable while an eight-attempt ceiling
    ended every tentative segment before it could slide, and the first thing an
    automatic recovery that keeps searching would have published. Since
    2026-09-30 the bound is :data:`~scanner3d.gui.HELD_FRAMES`, and what is
    published is a search's snapshot of the newest of them, which must read
    back the same way.
    """
    from scanner3d.capture_sequence import _local_chain_from

    segment = gui.TentativeSegment.empty()
    for index in range(gui.HELD_FRAMES + 5):
        edge = None if index == 0 else judge_local_edge(local_fit(), frame=segment.frames)
        assert segment.add(bytes([index]), ((0.0, 0.0, 1.0),), Rigid.identity(), edge) == ""

    record = segment.chain_record()

    assert segment.frames == gui.HELD_FRAMES
    edges = cast(list[dict[str, object]], record["edges"])
    assert [edge["frame"] for edge in edges] == list(range(1, gui.HELD_FRAMES))
    assert record["anchor_frames"] == 1
    assert _local_chain_from(
        {"local_chain": record}, batch_count=segment.frames, what="a slid segment"
    )
    searched = segment.snapshot()
    assert searched.frames == MAX_TENTATIVE_FRAMES
    assert searched.raws == segment.raws[-MAX_TENTATIVE_FRAMES:]
    snapshot_record = searched.chain_record()
    snapshot_edges = cast(list[dict[str, object]], snapshot_record["edges"])
    assert [edge["frame"] for edge in snapshot_edges] == list(range(1, MAX_TENTATIVE_FRAMES))
    assert _local_chain_from(
        {"local_chain": snapshot_record}, batch_count=searched.frames, what="a snapshot"
    )


def test_a_cut_segment_is_re_anchored_on_the_frame_after_the_cut() -> None:
    """What is kept after a cut is a chain the reader accepts, anchored where it starts.

    Poses are re-expressed against the new anchor, links renumbered from it, the
    delivery indices go with their frames, and the frames cut are counted apart
    from the frames the sliding bound let go.
    """
    from scanner3d.capture_sequence import _local_chain_from

    segment = gui.TentativeSegment.empty()
    step = Rigid(rotation=Rigid.identity().rotation, translation=(1.0, 0.0, 0.0))
    pose = Rigid.identity()
    for index in range(6):
        edge = None if index == 0 else judge_local_edge(local_fit(), frame=segment.frames)
        assert (
            segment.add(bytes([index]), ((0.0, 0.0, 1.0),), pose, edge, delivery_index=40 + index)
            == ""
        )
        pose = pose.compose(step)

    assert segment.cut_before(4) == 4

    assert segment.frames == 2
    assert segment.delivery_indices == [44, 45]
    assert segment.raws == [bytes([4]), bytes([5])]
    assert segment.poses[0].translation == pytest.approx((0.0, 0.0, 0.0))
    assert segment.poses[1].translation == pytest.approx((1.0, 0.0, 0.0))
    assert segment.edges[0] is None
    assert segment.cut == 4 and segment.dropped == 0
    record = segment.chain_record()
    assert [edge["frame"] for edge in cast(list[dict[str, object]], record["edges"])] == [1]
    assert _local_chain_from({"local_chain": record}, batch_count=2, what="a cut segment")
    # Never past the newest frame: a cut keeps at least one to search on from.
    assert segment.cut_before(9) == 1
    assert segment.frames == 1 and segment.delivery_indices == [45]


def test_a_snapshot_is_the_newest_frames_re_anchored_and_the_held_frames_are_untouched() -> None:
    """What one search is over: a segment of its own, readable as the one it would publish.

    The newest twelve by default, or twelve from a given position; poses
    re-expressed against the snapshot's first frame, links renumbered from it,
    the raw bytes shared rather than copied - and the held frames exactly as
    they were, because frames go on arriving while the search runs.
    """
    from scanner3d.capture_sequence import _local_chain_from

    segment = gui.TentativeSegment.empty()
    step = Rigid(rotation=Rigid.identity().rotation, translation=(1.0, 0.0, 0.0))
    pose = Rigid.identity()
    for index in range(20):
        edge = None if index == 0 else judge_local_edge(local_fit(), frame=segment.frames)
        added = segment.add(
            bytes([index]), ((0.0, 0.0, 1.0),), pose, edge, delivery_index=100 + index
        )
        assert added == ""
        pose = pose.compose(step)
    held = (list(segment.delivery_indices), list(segment.poses), list(segment.edges))

    newest = segment.snapshot()
    assert newest.delivery_indices == list(range(108, 120))
    assert newest.raws[0] is segment.raws[8]
    assert newest.poses[0].translation == pytest.approx((0.0, 0.0, 0.0))
    assert newest.poses[-1].translation == pytest.approx((11.0, 0.0, 0.0))
    assert newest.edges[0] is None
    record = newest.chain_record()
    edges = cast(list[dict[str, object]], record["edges"])
    assert [edge["frame"] for edge in edges] == list(range(1, MAX_TENTATIVE_FRAMES))
    assert _local_chain_from({"local_chain": record}, batch_count=12, what="a snapshot")

    shifted = segment.snapshot(first=3)
    assert shifted.delivery_indices == list(range(103, 115))
    assert shifted.poses[0].translation == pytest.approx((0.0, 0.0, 0.0))
    assert segment.snapshot(first=15).delivery_indices == list(range(115, 120))
    assert segment.snapshot(limit=3).delivery_indices == [117, 118, 119]

    assert (list(segment.delivery_indices), list(segment.poses), list(segment.edges)) == held
    assert segment.holds([108, 119]) and not segment.holds([99, 108])
    assert not segment.holds([None])
    assert segment.position_of(100) == 0 and segment.position_of(119) == 19
    assert segment.position_of(120) is None and segment.position_of(None) is None


def test_a_frame_size_that_could_never_make_a_segment_is_refused_with_a_reason() -> None:
    """The ceiling used to stop applying in exactly the case it was written for.

    Below the minimum frame count the buffer refused to slide, so the minimum
    three frames were held at ANY size - and ``held_bytes`` was allowed to sit
    above ``MAX_TENTATIVE_BYTES`` indefinitely. Now a frame size that cannot
    make a decidable segment inside the ceiling is refused before it is held,
    and the operator is told why rather than left collecting forever.
    """
    segment = gui.TentativeSegment.empty()
    too_big = bytes(MAX_TENTATIVE_BYTES // 2)

    refused = segment.add(too_big, ((0.0, 0.0, 1.0),), Rigid.identity(), None)

    assert refused
    assert str(MAX_TENTATIVE_BYTES) in refused
    assert str(MIN_TENTATIVE_FRAMES) in refused
    assert segment.frames == 0
    assert segment.held_bytes == 0


def test_the_pause_control_is_dropped_when_the_capture_ends(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """A Pause pressed against a finished scan must reach nothing at all."""
    live()
    decisions([accepting(Rigid.identity())])
    window = CaptureWindow(frames=12)
    _run(window, stream_kernel, 12, {})

    assert window._pause is None
    assert window._pause_action.enabled is False
    # And pressing it now is a no-op rather than an exception or a stale request.
    window.pause()
    assert window._pause_action.isChecked() is False


# -- the real evaluator, against a known large reposition -------------------


#: A deliberately asymmetric object: an ellipsoid shell with three different
#: axis lengths and one lobe grown out of a single off-axis direction.
#:
#: The asymmetry is not decoration. A shape that maps onto itself under a half
#: turn offers several equally good placements, and the evaluator is written to
#: REFUSE those - so a symmetric test object cannot prove that a correct
#: placement is found, only that an ambiguous one is declined. Measured here,
#: this shape agrees with itself by at most 0.45 under any quarter or half turn
#: about any of seven axes, against 1.0 at the true placement.
def _object_points(
    count: int = 460,
    *,
    lobe: tuple[float, float, float] = (0.60, 0.50, 0.62),
    axes: tuple[float, float, float] = (15.0, 9.0, 6.0),
) -> tuple[Point, ...]:
    points: list[Point] = []
    golden = math.pi * (3.0 - math.sqrt(5.0))
    for index in range(count):
        y = 1.0 - 2.0 * (index + 0.5) / count
        ring = math.sqrt(max(0.0, 1.0 - y * y))
        angle = golden * index
        x, z = ring * math.cos(angle), ring * math.sin(angle)
        grow = 1.0 + 0.9 * max(0.0, lobe[0] * x + lobe[1] * y + lobe[2] * z)
        points.append((axes[0] * x * grow, axes[1] * y * grow, axes[2] * z * grow))
    return tuple(points)


OBJECT: tuple[Point, ...] = _object_points()
STANDOFF: Point = (0.0, 0.0, 130.0)


def _placement(angle: float, extra: Rigid | None = None) -> Rigid:
    """Where the object sits in the camera's frame at one turntable angle."""
    spin = rotation_about_axis((0.0, 1.0, 0.0), angle)
    shifted = Rigid.of(spin.rotation, STANDOFF)
    return shifted if extra is None else extra.compose(shifted)


def _reposition() -> Rigid:
    """The operator picking the object up and putting it down differently."""
    turn = rotation_about_axis((0.0, 0.0, 1.0), math.radians(115.0), through=STANDOFF)
    lean = rotation_about_axis((1.0, 0.0, 0.0), math.radians(28.0), through=STANDOFF)
    return turn.compose(lean)


# -- what the state payload itself promises ---------------------------------


def test_the_pause_state_the_capture_publishes_is_what_the_toolbar_follows() -> None:
    """The toolbar follows the CAPTURE, never the click.

    A window whose button reflected the request rather than the state would say
    "paused" over a capture that had refused the pause and was still writing.
    """
    window = CaptureWindow(frames=1)
    window._show_pause_state(
        PauseState(state="paused", detail="PAUSED after 9 frames", paused=True)
    )
    assert window._pause_action.isChecked() is True
    assert window._pause_label.text == "PAUSED after 9 frames"

    window._show_pause_state(PauseState(state="running", detail="Pause not taken", paused=False))
    assert window._pause_action.isChecked() is False


# -- what the toolbar action is CALLED --------------------------------------
#
# One checkable action does two opposite things, and the word on it is the only
# statement the window makes about which. On 2026-08-28 the owner paused a
# capture and the button went on saying "Pause" - an offer nothing behind it
# could honour, over a scan that was already stopped.


def test_the_action_says_resume_only_while_the_capture_says_it_is_paused() -> None:
    """The words follow the published STATE, through every state the capture publishes.

    ``running`` straight after ``paused`` is the one worth spelling out: the
    operator has pressed Resume, frames are being collected into the next piece,
    and pressing the control again would pause - so it says Pause, even though
    the capture is not yet joined to anything. (A ``relocalizing`` state used to
    stand for this step; the capture publishes none now, so the window no
    longer draws one.)
    """
    window = CaptureWindow(frames=1)
    assert window._pause_action.text == gui.PAUSE_TITLE

    window._show_pause_state(PauseState(state="paused", detail="PAUSED after 9", paused=True))
    assert window._pause_action.text == gui.RESUME_TITLE

    window._show_pause_state(PauseState(state="running", detail="Piece 2", paused=False))
    assert window._pause_action.text == gui.PAUSE_TITLE

    window._show_pause_state(PauseState(state="paused", detail="PAUSED again", paused=True))
    assert window._pause_action.text == gui.RESUME_TITLE

    window._show_pause_state(PauseState(state="running", detail="Pause not taken", paused=False))
    assert window._pause_action.text == gui.PAUSE_TITLE


def test_the_hover_text_names_the_control_the_operator_will_actually_see() -> None:
    """The tooltip is the only place the two-state control is explained.

    Asserted here because the wording is the part that has to be right and a
    stand-in toolbar cannot hover; a tooltip still telling the operator to
    "press it again" would be describing a button that no longer exists.
    """
    assert gui.RESUME_TITLE in gui.PAUSE_TOOLTIP
    assert "press it again" not in gui.PAUSE_TOOLTIP


def test_the_click_cannot_rename_the_action_ahead_of_the_capture() -> None:
    """A press is a request. The words wait for the answer.

    Between the press and the frame boundary the pause is actually taken at,
    the capture is still writing frames into the scan. A control that renamed
    itself on the click would be saying "Resume" over that, and would go on
    saying it if the pause were refused.
    """
    window = CaptureWindow(frames=1)
    window._pause = gui.PauseControl()

    window.pause()

    assert window._pause_action.isChecked() is True
    assert window._pause_action.text == gui.PAUSE_TITLE, (
        "the button was renamed by the click, before the capture had paused anything"
    )

    window._show_pause_state(
        PauseState(state="running", detail="Pause not taken: no boundary", paused=False)
    )

    assert window._pause_action.isChecked() is False
    assert window._pause_action.text == gui.PAUSE_TITLE


def test_the_action_goes_back_to_pause_when_a_capture_ends_while_paused() -> None:
    """A finished run cannot leave a Resume the next capture would inherit."""
    window = CaptureWindow(frames=1)
    window._pause = gui.PauseControl()
    window._pause_action.setEnabled(True)
    window._show_pause_state(PauseState(state="paused", detail="PAUSED after 9", paused=True))
    assert window._pause_action.text == gui.RESUME_TITLE

    window._busy(False)

    assert window._pause_action.text == gui.PAUSE_TITLE
    assert window._pause_action.isChecked() is False
    assert window._pause_action.enabled is False
    assert window._pause is None


def test_a_real_paused_capture_offers_resume_and_says_so_in_words(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Through the real capture: paused, renamed, and reset when the run ends.

    The titles are read as a SEQUENCE rather than at the end, because the end
    of a capture is a reset and would answer "Pause" whether the control had
    ever said anything else or not.
    """
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=16)
    _run(window, stream_kernel, 16, {10: "pause"})

    assert gui.RESUME_TITLE in window._pause_action.titles, (
        "the capture published a pause and the control never said Resume"
    )
    # And it is back to Pause now the run is over, with nothing to resume.
    assert window._pause_action.text == gui.PAUSE_TITLE

    paused = [state for state in window.pause_states if state.paused]
    assert paused, "this capture was supposed to reach the paused state"
    assert f"press {gui.RESUME_TITLE}" in paused[0].detail
    assert "press Pause again" not in _details(window)


def test_a_capture_starts_with_the_action_saying_pause(
    stream_kernel, capture_dir: Path, live, tentative_clouds, decisions
) -> None:
    """Whatever the window inherited, a new capture opens offering Pause."""
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=4)
    # As a previous run that ended while paused would have left it.
    window._pause_action.setChecked(True)
    window._pause_action.text = gui.RESUME_TITLE

    _run(window, stream_kernel, 4, {})

    assert window._pause_action.titles[0] == gui.PAUSE_TITLE, (
        "the capture started without correcting a stale Resume left by the last one"
    )
    assert window._pause_action.text == gui.PAUSE_TITLE


def test_the_tentative_buffer_re_anchors_its_chain_when_it_slides() -> None:
    """Dropping the frame the identity refers to without re-anchoring leaves
    every remaining pose expressed against a frame that is no longer there - an
    error that still aligns and is wrong by exactly the dropped step."""
    segment = gui.TentativeSegment.empty()
    steps = [
        Rigid.identity(),
        rotation_about_axis((0.0, 1.0, 0.0), 0.1, through=STANDOFF),
        rotation_about_axis((0.0, 1.0, 0.0), 0.2, through=STANDOFF),
    ]
    for index, pose in enumerate(steps):
        edge = None if index == 0 else judge_local_edge(local_fit(), frame=index)
        assert segment.add(bytes([index]) * 8, ((0.0, 0.0, 1.0),), pose, edge) == ""
    relative = steps[1].inverse().compose(steps[2])

    segment._drop_oldest()

    assert segment.frames == 2
    assert segment.poses[0].rotation_angle == pytest.approx(0.0, abs=1e-12)
    # And the link that described the step INTO the new anchor went with it: the
    # anchor is where this chain starts, and it has no link.
    assert segment.edges[0] is None
    assert segment.edges[1] is not None
    residual = segment.poses[1].inverse().compose(relative)
    assert residual.rotation_angle == pytest.approx(0.0, abs=1e-12)
    assert residual.translation_magnitude == pytest.approx(0.0, abs=1e-9)


def test_a_capture_that_is_never_paused_is_byte_for_byte_the_capture_it_always_was(
    stream_kernel, capture_dir: Path, live
) -> None:
    """The whole pause machinery must be invisible to an ordinary scan.

    Root directory, ``frame_NNNN.raw`` names from zero, no segment, no record,
    and no bridge - which is what keeps every capture taken before any of this
    existed reconstructing exactly as it did.
    """
    live()
    window = CaptureWindow(frames=7)
    _run(window, stream_kernel, 7, {})

    capture = cast(Path, window._capture_dir)
    assert sorted(path.name for path in capture.iterdir()) == [
        "diagnostics",
        *(f"frame_{index:04d}.raw" for index in range(7)),
        PROJECT_NAME,
    ]
    sequence = read_capture_sequence(capture)
    assert sequence.bridges == ()
    assert sequence.limitations == ()
    assert list(sequence.paths) == sorted(capture.glob("frame_*.raw"))


# -- what Reconstruct does with a capture that was repositioned -------------


def _synthetic_chain(batch_count: int) -> dict[str, object]:
    """The local chain a real capture would have recorded beside the bridge,
    for a hand-published batch. :func:`publish_segment` checks the shape the
    reader checks, so a test that publishes a boundary has to offer one.
    """
    return {
        "gates": {"note": "synthetic; this capture was published by a test"},
        "anchor_frames": 1,
        "edges": [
            {
                "frame": frame,
                "rmse": 0.02,
                "converged": True,
                "iterations": 9,
                "matched_fraction": 0.9,
                "used_fraction": 0.8,
                "resolved_backend": "python",
                "accepted": True,
                "refusals": [],
            }
            for frame in range(1, max(batch_count, 1))
        ],
    }


def _paused_capture(root: Path) -> Path:
    """A finished capture on disk: nine ordinary frames, then a boundary.

    Built through the real :func:`~scanner3d.capture_sequence.publish_segment`
    rather than by hand, so what these tests read back is what a capture would
    actually have left behind.

    Every frame is the SAME real, 512000-byte render :func:`sphere_raw_frame`
    returns, rather than the tiny fill-byte buffers this used to write: the
    tests that use this capture now run the real Reconstruct path end to end,
    including the export's TSDF fusion, which reads these bytes directly and
    refuses anything short of a real frame. The registration these tests care
    about is stubbed by :func:`_recording_registration` regardless of what the
    bytes say, so their content beyond "a real frame" carries no meaning here.
    """
    capture = root / "paused-scan"
    capture.mkdir()
    raw = sphere_raw_frame()
    for index in range(9):
        (capture / f"frame_{index:04d}.raw").write_bytes(raw)
    publish_segment(
        capture,
        frames=[(9 + offset, raw) for offset in range(3)],
        predecessor_index=8,
        transform=BRIDGE_TRANSFORM,
        evidence={**accepting(BRIDGE_TRANSFORM).as_dict(), "local_chain": _synthetic_chain(3)},
        limitations=("a synthetic boundary, published by this test",),
    )
    for index in range(12, 15):
        (capture / "segment-0001" / f"frame_{index:04d}.raw").write_bytes(raw)
    return capture


BRIDGE_TRANSFORM: Rigid = rotation_about_axis(
    (0.0, 1.0, 0.0), math.radians(112.0), through=STANDOFF
)


def _recording_registration(monkeypatch, *, bridges: tuple[str, ...] = ()):
    """Registration reduced to a recorder, so the WIRING is what is asserted.

    Reconstruct's job here is to hand the reader's frames and the reader's
    bridges to the pipeline and to carry what comes back into the export. What
    the pipeline then does with a bridge is ``test_pipeline_bridges.py``'s
    subject, and running it for real would make this test about ICP.
    """
    seen: list[dict[str, object]] = []

    def run(frame_clouds: Sequence[Sequence[Point]], **kwargs: object) -> SweepReconstruction:
        seen.append({"frames": len(frame_clouds), **kwargs})
        return SweepReconstruction(
            poses=tuple(
                rotation_about_axis((0.0, 1.0, 0.0), 0.05 * index, through=STANDOFF)
                for index in range(len(frame_clouds))
            ),
            frames=len(frame_clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=(
                "This sweep was REPOSITIONED 1 time(s) mid-capture (segment-0001 at frame 9).",
            ),
            bridges=bridges,
        )

    monkeypatch.setattr(pipeline, "reconstruct_sweep", run)
    return seen


def test_a_legacy_capture_reconstructs_with_no_bridges_at_all(
    tmp_path: Path, meshable_clouds, mesh_budget, monkeypatch
) -> None:
    """The path every capture taken before this feature existed still takes."""
    capture = tmp_path / "legacy-scan"
    capture.mkdir()
    raw = sphere_raw_frame()
    for index in range(9):
        (capture / f"frame_{index:04d}.raw").write_bytes(raw)
    seen = _recording_registration(monkeypatch)
    window = CaptureWindow(frames=1)
    start_reconstruct(window, capture, monkeypatch)

    assert seen[0]["frames"] == 9
    assert cast(Sequence[BridgeBoundary], seen[0]["bridges"]) == ()
    assert "relocalization bridge" not in window.report


def test_a_resume_starts_the_next_piece_at_once_and_writes_its_frames(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    """The owner's workflow, 2026-09-30: Pause, turn the part, Resume, keep scanning.

    Ten frames, a pause over three deliveries, and the Resume's very first
    frame is the first frame of piece 2: written at once into its own
    directory, counted, tracked by its own tracker, and drawn - nothing held,
    nothing waiting on a search, which here never places it.
    """
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=20)
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    capture = cast(Path, window._capture_dir)
    (piece_dir,) = sorted(capture.glob("segment-*"))
    record = json.loads((piece_dir / PIECE_RECORD_NAME).read_text())
    assert (record["piece"], record["started_by"], record["start_frame_index"]) == (2, "resume", 10)
    assert record["joined"] is False and record["transform"] is None
    assert sorted(path.name for path in piece_dir.glob("frame_*.raw")) == [
        f"frame_{index:04d}.raw" for index in range(10, 17)
    ]
    counts = [cast(int, count) for (count,) in window.worker.saved.emitted]
    assert counts[-7:] == list(range(11, 18))
    sequence = read_capture_sequence(capture)
    root, piece = sequence.pieces
    assert [frame.index for frame in root.frames] == list(range(10))
    assert [frame.index for frame in piece.frames] == list(range(10, 17))
    assert piece.join is None and not sequence.bridges


def test_each_piece_records_how_it_ended_and_whether_it_can_be_joined(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    """The root's end is recorded as the next piece starts, the last piece's as the capture ends."""
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=20)
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    root, piece = read_capture_sequence(cast(Path, window._capture_dir)).pieces
    assert root.end is not None and piece.end is not None
    assert (root.end.frames_written, root.end.frames_tracked) == (10, 10)
    assert (piece.end.frames_written, piece.end.frames_tracked) == (7, 7)
    assert not root.end.too_few_to_join and not piece.end.too_few_to_join


def test_a_piece_with_too_few_frames_to_join_is_recorded_as_such(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=20)
    pressed = operating(window, {10: "pause", 13: "resume"})
    window.worker.preview.connect(
        lambda _raw: window._stop() if len(window.worker.preview.emitted) == 16 else None
    )
    stream_kernel(frames(20))
    start_capture(window)

    assert pressed == [10, 13]
    piece = read_capture_sequence(cast(Path, window._capture_dir)).pieces[1]
    assert piece.end is not None and piece.end.too_few_to_join
    assert len(piece.frames) < MIN_PIECE_FRAMES
    assert "too short to join" in window.report


def test_a_piece_is_joined_live_once_a_later_search_confirms_it(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    """Accepted over its first three frames, confirmed over four: join.json, then the live model.

    With every chained pose the identity here, the placement recorded against
    the last frame before the pause is the accepted placement itself.
    """
    live()
    asked = decisions([accepting(HERE)])
    window = CaptureWindow(frames=20)
    joined_with: list[int] = []
    window.worker.pause_state.connect(
        lambda state: (
            joined_with.append(len(window.frames_on_disk()))
            if "was recognised and joined" in cast(gui.PauseState, state).detail
            else None
        )
    )
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    assert asked == [MIN_TENTATIVE_FRAMES, MIN_TENTATIVE_FRAMES + 1]
    capture = cast(Path, window._capture_dir)
    (piece_dir,) = sorted(capture.glob("segment-*"))
    assert (piece_dir / PIECE_JOIN_RECORD_NAME).is_file()
    piece = read_capture_sequence(capture).pieces[1]
    assert piece.join is not None
    assert (piece.join.anchor_index, piece.join.reference_index) == (10, 9)
    assert piece.join.transform.inverse().compose(HERE).rotation_angle == pytest.approx(
        0.0, abs=1e-9
    )
    confirmation = cast(dict, piece.join.evidence["confirmation"])
    assert confirmation["agree"] is True and confirmation["rule"] == gui.CONFIRMATION_RULE
    # Joined while frames were still arriving, and every frame was written anyway.
    assert joined_with and joined_with[0] < 17
    assert len(window.frames_on_disk()) == 17
    cards = [
        cast(gui.ScanStatus, payload[0]).title for payload in window.worker.scan_status.emitted
    ]
    assert "PIECE 2 — NOT JOINED YET" in cards and "PIECE 2 — JOINED" in cards


def test_two_acceptances_in_two_places_join_nothing_until_two_agree(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    """HERE, then ELSEWHERE twice: joined at ELSEWHERE, never at the first placement."""
    live()
    asked = decisions([accepting(HERE), accepting(ELSEWHERE), accepting(ELSEWHERE)])
    window = CaptureWindow(frames=20)
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    assert asked == [3, 4, 5]
    assert "put the same held frames in different places" in window.report
    piece = read_capture_sequence(cast(Path, window._capture_dir)).pieces[1]
    assert piece.join is not None
    assert piece.join.transform.inverse().compose(ELSEWHERE).rotation_angle == pytest.approx(
        0.0, abs=1e-9
    )


def test_a_piece_no_search_places_stays_unjoined_and_is_written_whole(
    stream_kernel, capture_dir: Path, live, decisions, recovery_clock
) -> None:
    """Refused at every search, at the search's own pace: nothing joined, nothing lost."""
    live()
    asked = decisions([refusing("the segment overlaps the accepted model by 0.03")])
    window = CaptureWindow(frames=40)
    _run(window, stream_kernel, 40, {10: "pause", 13: "resume"})

    assert asked and asked == sorted(asked)
    capture = cast(Path, window._capture_dir)
    (piece_dir,) = sorted(capture.glob("segment-*"))
    assert not (piece_dir / PIECE_JOIN_RECORD_NAME).exists()
    assert len(window.frames_on_disk()) == 37
    assert "Last search: not placed: the segment overlaps the accepted model by 0.03" in (
        _details(window)
    )


def test_a_pause_ends_the_piece_and_the_next_resume_starts_another(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    """Three pieces, each with its own directory, record and end."""
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=36)
    _run(window, stream_kernel, 36, {10: "pause", 13: "resume", 24: "pause", 27: "resume"})

    sequence = read_capture_sequence(cast(Path, window._capture_dir))
    assert [piece.number for piece in sequence.pieces] == [1, 2, 3]
    assert [piece.started_by for piece in sequence.pieces] == ["capture", "resume", "resume"]
    assert [len(piece.frames) for piece in sequence.pieces] == [10, 11, 9]
    assert all(piece.end is not None for piece in sequence.pieces)


def test_a_pause_and_a_resume_between_two_frames_still_start_a_new_piece(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    """The object may have moved in that instant: the epoch says so, and a piece starts."""
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=20)
    seen = [0]

    def act(_raw: object) -> None:
        seen[0] += 1
        if seen[0] == 11:
            window.pause()
            window.resume()

    window.worker.preview.connect(act)
    stream_kernel(frames(20))
    start_capture(window)

    sequence = read_capture_sequence(cast(Path, window._capture_dir))
    assert len(sequence.pieces) == 2


def test_stop_right_after_a_resume_leaves_the_piece_and_no_staging_artifact(
    stream_kernel, capture_dir: Path, live, decisions
) -> None:
    live()
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=20)

    def act(_raw: object) -> None:
        if len(window.worker.preview.emitted) == 14:
            window._stop()

    operating(window, {10: "pause", 13: "resume"})
    window.worker.preview.connect(act)
    stream_kernel(frames(20))
    start_capture(window)

    capture = cast(Path, window._capture_dir)
    assert window.stopped == 1
    assert not list(capture.glob(f"{STAGING_PREFIX}*"))
    assert not [p for p in capture.rglob(".*") if p.name.startswith(".record-staging-")]
    sequence = read_capture_sequence(capture)
    assert len(sequence.pieces) == 2 and sequence.pieces[1].end is not None


def test_a_search_still_running_never_holds_the_stream_or_stops_a_frame_being_written(
    stream_kernel, capture_dir: Path, live, decisions, searches
) -> None:
    """A search frozen in flight: every buffer goes back, every frame is written, no join."""
    live()
    decisions([accepting(Rigid.identity())])
    searches.immediate = False
    kernel = stream_kernel(frames(30))
    window = CaptureWindow(frames=30)
    operating(window, {10: "pause", 13: "resume"})
    in_flight: list[int] = []
    window.worker.preview.connect(lambda _raw: in_flight.append(searches.in_flight))
    start_capture(window)

    assert searches.submitted == 1 and max(in_flight) == 1
    assert len(kernel.requeued) == len(kernel.dequeued) == 30
    assert len(window.worker.preview.emitted) == 30
    assert len(window.frames_on_disk()) == 27
    assert not list(cast(Path, window._capture_dir).rglob(PIECE_JOIN_RECORD_NAME))


def test_an_answer_for_a_piece_that_has_ended_joins_nothing(
    stream_kernel, capture_dir: Path, live, decisions, searches
) -> None:
    """Piece 2's search is in flight when the operator pauses; its answer reaches nobody."""
    live()
    decisions([accepting(Rigid.identity())])
    searches.immediate = False
    window = CaptureWindow(frames=40)
    operating(window, {10: "pause", 13: "resume", 24: "pause", 27: "resume"})
    seen = [0]

    def drive(_raw: object) -> None:
        seen[0] += 1
        if seen[0] == 28 and searches.in_flight:
            searches.run()

    window.worker.preview.connect(drive)
    stream_kernel(frames(40))
    start_capture(window)

    capture = cast(Path, window._capture_dir)
    sequence = read_capture_sequence(capture)
    assert len(sequence.pieces) == 3
    assert sequence.pieces[1].join is None


def test_the_card_names_the_piece_and_says_keep_scanning(
    stream_kernel, capture_dir: Path, live, decisions, searches
) -> None:
    """The owner's words: the banner while a piece is unjoined, 'found it' while confirming."""
    live()
    decisions([accepting(HERE)])
    window = CaptureWindow(frames=24)
    cards: list[tuple[str, str, str]] = []

    def watch(_raw: object) -> None:
        if len(window.worker.preview.emitted) == 17:  # keep the confirming search in flight
            searches.immediate = False
        cards.append(
            (
                window._scan_status_title.text,
                window._scan_status_summary.text,
                window._scan_status_action.text,
            )
        )

    window.worker.preview.connect(watch)
    _run(window, stream_kernel, 24, {10: "pause", 13: "resume"})

    banner = (
        "Piece 2 — keep scanning; it will be joined to the rest when you reconstruct (sooner if "
        "the scanner recognises the overlap)."
    )
    assert ("PIECE 2 — NOT JOINED YET", banner, "Next: Keep scanning.") in cards
    assert (
        "PIECE 2 — NOT JOINED YET",
        gui.FOUND_CONFIRMING_SUMMARY,
        "Next: Hold still a moment.",
    ) in cards


def test_a_real_large_reposition_is_joined_live_at_the_known_transform(
    stream_kernel, capture_dir: Path, monkeypatch
) -> None:
    """The whole thing, for real, against a transform the test knows.

    Real deprojection stubbed to real geometry, real tracking, the real search
    and every gate. The object is picked up, turned 115 degrees about a
    different axis and leaned 28 degrees over; the piece after the Resume is
    joined live, and the join record carries the pair's true relative placement.
    """
    before = 9
    placements: dict[int, Rigid] = {}
    for index in range(before):
        placements[1 + index] = _placement(math.radians(5.0 * index))
    moved = _reposition()
    for offset in range(8):
        placements[1 + before + offset] = _placement(math.radians(5.0 * offset), extra=moved)

    def cloud_for(fill: int) -> tuple[Point, ...]:
        return tuple(placements[fill].apply_all(OBJECT))

    monkeypatch.setattr(
        gui, "_load_cloud", lambda path, _n, _band=None: cloud_for(path.read_bytes()[0])
    )
    monkeypatch.setattr(gui, "_cloud_from_bytes", lambda raw, _n, _band=None: cloud_for(raw[0]))

    window = CaptureWindow(frames=before + 8)
    _run(window, stream_kernel, before + 8, {before: "pause", before + 1: "resume"})

    capture = cast(Path, window._capture_dir)
    piece = read_capture_sequence(capture).pieces[1]
    assert piece.join is not None, "the reposition was not recognised: " + _details(window)[-600:]
    # Recorded against the last frame before the pause (fill 9), for the piece's
    # first frame (fill 11): that pair's true relative placement.
    truth = placements[before].compose(placements[before + 2].inverse())
    residual = piece.join.transform.inverse().compose(truth)
    assert math.degrees(residual.rotation_angle) < 4.0
    assert residual.translation_magnitude < 4.0


@pytest.mark.parametrize("case", ["no-shared-surface", "coarse-ambiguous"])
def test_a_reposition_the_evidence_cannot_place_is_never_joined_live(
    stream_kernel, capture_dir: Path, monkeypatch, case: str
) -> None:
    """A different object altogether, or a coarse ranking that cannot separate its winner.

    The piece is written whole either way - nothing is lost - and no join is
    recorded: Reconstruct gets its own chance at it, by its own rule.
    """
    before = 9
    placements: dict[int, Rigid] = {}
    for index in range(before):
        placements[1 + index] = _placement(math.radians(5.0 * index))
    moved = _reposition()
    for offset in range(6):
        placements[1 + before + offset] = _placement(math.radians(5.0 * offset), extra=moved)
    # Nothing it shares with what was scanned: another shape, lobed elsewhere.
    other = _object_points(lobe=(-0.3, 0.8, -0.5), axes=(8.0, 14.0, 10.0))

    def cloud_for(fill: int) -> tuple[Point, ...]:
        shape = other if case == "no-shared-surface" and fill > before else OBJECT
        return tuple(placements[fill].apply_all(shape))

    def ambiguous(source: Sequence[Point], target: Sequence[Point]) -> CoarseAlignment:
        return replace(coarse_align(source, target), unambiguous=False)

    monkeypatch.setattr(
        gui, "_load_cloud", lambda path, _n, _band=None: cloud_for(path.read_bytes()[0])
    )
    monkeypatch.setattr(gui, "_cloud_from_bytes", lambda raw, _n, _band=None: cloud_for(raw[0]))
    if case == "coarse-ambiguous":
        monkeypatch.setattr("scanner3d.relocalize.coarse_align", ambiguous)

    window = CaptureWindow(frames=before + 6)
    _run(window, stream_kernel, before + 6, {before: "pause", before + 1: "resume"})

    capture = cast(Path, window._capture_dir)
    assert not list(capture.rglob(PIECE_JOIN_RECORD_NAME))
    sequence = read_capture_sequence(capture)
    assert len(sequence.pieces[1].frames) == 5
    assert len(window.frames_on_disk()) == before + 5


def test_reconstruct_hands_a_capture_in_pieces_to_the_piece_assembly(
    tmp_path: Path, meshable_clouds, mesh_budget, monkeypatch
) -> None:
    """A capture with any segment is registered piece by piece, never as one chain."""
    capture = _paused_capture(tmp_path)
    seen = recording_assembly(monkeypatch)
    window = CaptureWindow(frames=1)
    start_reconstruct(window, capture, monkeypatch)

    assert len(seen) == 1
    sequence = cast(CaptureSequence, seen[0]["sequence"])
    assert [piece.number for piece in sequence.pieces] == [1, 2]
    assert seen[0]["clouds"] == 15
    assert "scanned in 2 pieces" in window.report
    assert "piece 2 (segment-0001" in window.report


def test_the_exported_record_names_each_piece_and_what_became_of_it(
    tmp_path: Path, meshable_clouds, mesh_budget, monkeypatch
) -> None:
    capture = _paused_capture(tmp_path)
    recording_assembly(monkeypatch)
    window = CaptureWindow(frames=1)
    start_reconstruct(window, capture, monkeypatch)

    export = cast(ReconstructionOutcome, window.completed[0]).export
    record = json.loads((export.directory / "reconstruction.json").read_text(encoding="utf-8"))
    pieces = record["registration"]["pieces"]
    assert [piece["status"] for piece in pieces] == ["anchor", "joined live"]
    assert "joined live" in window.report
