"""What a live capture does when it stops knowing where the object is.

The capture this is about
-------------------------
``/home/ben/scans/scan/20260828-105933``. Fifty-one frames saved and aligned by
11:00:08. The first live-alignment failure on displayed frame 53, one second
later. Then a failure on every frame after it - point-to-plane singular in
translation z at first, from geometry that had gone effectively planar, and
later no usable correspondence at all once the view had moved well past the
12-unit gate. The capture ran on to 176 frames. Depth and colour previews kept
moving, the frame counter kept climbing, and the model on screen simply stopped
changing. Nothing on disk, and nothing on screen, said why.

So the failure was not that alignment broke. Alignment breaking is ordinary and
a single frame that will not align is not worth stopping for. The failure was
that a capture went on producing 120-odd more frames which LOOK like a
continuation of the scan and are related to it by nothing at all.

What this file drives
---------------------
The real :meth:`~scanner3d.gui.ScannerWindow._start_capture`, its real
``on_frame``, the real dequeue loop against the scripted fake driver, the real
:func:`~scanner3d.capture_sequence.publish_tracking_loss` and the real GUI slots
that write the panel and move the toolbar. Deprojection, alignment and the
coverage build are stubbed for the reason they are stubbed in
``test_gui_live_model.py``: the question here is which frame the capture decides
on and what it stops doing, and a test that cannot choose which alignment fails
cannot ask it.

Alignment attempts are numbered from 1 in the order ICP is called, which is once
per frame after the first - frame 0 is the reference and is never aligned to
anything. So "attempt N fails" and "frame N failed to align" are the same
statement, and every scripted failure set below reads as frame numbers.

The record's own shape, and the reader's refusal of every way it can be wrong,
are in ``test_tracking_loss.py``.
"""

from __future__ import annotations

from pathlib import Path
from typing import cast

import pytest

pytest.importorskip("PySide6")

from scanner3d import capture_sequence as capture_sequence_module
from scanner3d import gui
from scanner3d.capture_sequence import (
    TRACKING_INPUT_EMPTY_TYPE,
    TRACKING_INPUT_UNUSABLE_TYPE,
    TRACKING_LOSS_RECORD_NAME,
    TRACKING_LOSS_STREAK,
    CaptureSequenceUnreadable,
    TrackingLossPublicationRefused,
    read_capture_sequence,
    read_tracking_loss,
)
from scanner3d.gui import (
    PAUSE_TITLE,
    PAUSE_TOOLTIP,
    TRACKING_LOSS_UNRECORDED_STATE,
    TRACKING_LOST_PAUSE_TITLE,
    TRACKING_LOST_STATE,
)
from scanner3d.tracking import TRACK_NO_CANDIDATE_TYPE
from tests.fake_v4l2 import stream_kernel, stream_node, whole_frame
from tests.gui_harness import (
    CaptureWindow,
    alignments,
    capture_dir,
    clouds,
    live,
    models,
    start_capture,
)

__all__ = [
    "alignments",
    "capture_dir",
    "clouds",
    "live",
    "models",
    "stream_kernel",
    "stream_node",
]


def frames(count: int) -> tuple[object, ...]:
    """``count`` whole frames, cycling the four buffers a real driver grants."""
    return tuple(whole_frame(1 + index % 250, buffer_index=index % 4) for index in range(count))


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


def tracking_input(
    monkeypatch: pytest.MonkeyPatch,
    *,
    empty: set[int] | None = None,
    raising: set[int] | None = None,
    stop_on: tuple[CaptureWindow, int] | None = None,
) -> None:
    """Make named frames deproject to nothing, or fail to deproject at all.

    Wraps whatever stub is already installed - the ``live`` fixture's, always,
    since this is called from the test body - so every other frame still yields
    the ordinary three-point cloud and the alignment script still means what it
    says. Frame numbers are the global frame indices written to disk.

    ``stop_on`` presses Stop from inside the deprojection of one frame, which is
    the only way to land a cancellation in the middle of a frame the capture is
    already halfway through classifying.
    """
    empty = empty or set()
    raising = raising or set()
    base = gui._load_cloud

    def load(
        path: Path, target_points: int, depth_band: object = None
    ) -> tuple[tuple[float, float, float], ...]:
        index = int(path.stem.split("_")[1])
        if stop_on is not None and index == stop_on[1]:
            stop_on[0]._stop()
            raise ValueError(f"synthetic deprojection failure on frame {index}")
        if index in raising:
            raise ValueError(f"synthetic deprojection failure on frame {index}")
        if index in empty:
            return ()
        return base(path, target_points, depth_band)  # type: ignore[arg-type]

    monkeypatch.setattr(gui, "_load_cloud", load)


# -- the threshold ----------------------------------------------------------


def test_two_consecutive_failures_are_a_dropout_and_not_a_loss(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Exactly below the threshold, and the capture is untouched by it.

    Two frames in a row that will not align is a bad moment - a hand across the
    view, a burst of noise - and a scan that ended there would be unusable for
    the ordinary case this has to survive.
    """
    window = CaptureWindow(frames=6)
    live(failed_alignments={1, 2})

    run(window, stream_kernel, 6)

    assert window._tracking_loss is None
    assert TRACKING_LOST_STATE not in states(window)
    assert read_tracking_loss(capture_of(window)) is None
    assert len(window.raw_frames_on_disk()) == 6
    assert saved(window) == [1, 2, 3, 4, 5, 6]


def test_the_primary_status_counts_a_dropout_before_it_becomes_a_loss(
    stream_kernel, capture_dir: Path, live
) -> None:
    """The operator gets the threshold and one action, not an ICP paragraph."""
    window = CaptureWindow(frames=6)
    live(failed_alignments={1, 2})

    run(window, stream_kernel, 6)

    statuses = [cast(gui.ScanStatus, payload[0]) for payload in window.worker.scan_status.emitted]
    titles = [status.title for status in statuses]
    assert "TRACKING WARNING — 1 OF 3" in titles
    assert "TRACKING WARNING — 2 OF 3" in titles
    restored = next(status for status in statuses if status.title == "TRACKING RESTORED")
    assert restored.summary == "Frame 3 aligned; the scan is connected again."
    assert restored.action == "Continue slowly with overlap to the previous view."
    assert all("candidate" not in status.summary.lower() for status in statuses)


def test_the_third_consecutive_failure_loses_tracking_at_that_frame(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Exactly at the threshold. The record names the frames, not a vague moment.

    Frame 0 is the reference and aligns by definition; frames 1, 2 and 3 fail in
    a row. The last accepted pose is therefore frame 0, the streak runs from
    frame 1 to frame 3, and the loss is entered on frame 3 - which is what makes
    the valid prefix a fact rather than an estimate.
    """
    window = CaptureWindow(frames=10)
    live(failed_alignments={1, 2, 3})

    run(window, stream_kernel, 10)

    loss = read_tracking_loss(capture_of(window))
    assert loss is not None
    assert loss.threshold == TRACKING_LOSS_STREAK
    assert loss.last_aligned_frame_index == 0
    assert loss.first_failed_frame_index == 1
    assert loss.triggering_frame_index == 3
    assert [failure.frame_index for failure in loss.failures] == [1, 2, 3]
    # The failure text the live path actually saw, kept so the refusal months
    # later can be interpreted rather than merely obeyed. It is the TRACKER's
    # account of the frame - which references were tried and what each of them
    # said - rather than the exception one solve happened to raise, because a
    # frame is placed by up to three references now and "ValueError" would not
    # say which of them failed or why.
    assert all("no reference placed this frame" in f.message for f in loss.failures)
    assert all(f.failure_type == TRACK_NO_CANDIDATE_TYPE for f in loss.failures)


def test_one_alignment_that_works_resets_the_streak(stream_kernel, capture_dir: Path, live) -> None:
    """Two, recover, two, recover. Never three in a row, so never a loss.

    The cumulative failure count reaches four here. A capture that decided on
    that number would end a scan that was working, which is why the streak is a
    separate variable from the count the live log already keeps.
    """
    window = CaptureWindow(frames=8)
    live(failed_alignments={1, 2, 4, 5})

    run(window, stream_kernel, 8)

    assert window._tracking_loss is None
    assert read_tracking_loss(capture_of(window)) is None
    assert len(window.raw_frames_on_disk()) == 8
    assert saved(window) == [1, 2, 3, 4, 5, 6, 7, 8]


# -- what stops, and what does not ------------------------------------------


def test_the_previews_keep_running_and_stop_still_ends_the_capture(
    stream_kernel, capture_dir: Path, live
) -> None:
    """A loss must not freeze the window, and Stop is answered at the ordinary rate."""
    window = CaptureWindow(frames=30)
    live(failed_alignments={1, 2, 3})
    seen = [0]

    def press(_raw: object) -> None:
        seen[0] += 1
        if seen[0] == 12:
            window._stop()

    window.worker.preview.connect(press)
    run(window, stream_kernel, 30)

    assert seen[0] >= 12
    assert window.stopped == 1
    assert window.completed == []
    # The frames after the loss went into the new piece, up to the Stop.
    sequence = read_capture_sequence(capture_of(window))
    assert len(sequence.pieces) == 2 and sequence.pieces[1].frames


# -- what the operator is told ----------------------------------------------


# -- the capture folder afterwards ------------------------------------------


def test_a_capture_that_never_loses_tracking_reads_back_exactly_as_it_always_did(
    stream_kernel, capture_dir: Path, live
) -> None:
    """The unaffected case, through the same path, so it cannot regress quietly."""
    window = CaptureWindow(frames=9)
    live()

    run(window, stream_kernel, 9)

    sequence = read_capture_sequence(capture_of(window))
    assert [frame.index for frame in sequence.frames] == list(range(9))
    assert sequence.bridges == ()
    assert sequence.limitations == ()


# -- a frame that cannot be placed at all -----------------------------------


def test_two_frames_that_deproject_to_nothing_are_a_dropout_and_not_a_loss(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Exactly below the threshold, by the other route into it."""
    window = CaptureWindow(frames=6)
    live()
    tracking_input(monkeypatch, empty={1, 2})

    run(window, stream_kernel, 6)

    assert window._tracking_loss is None
    assert read_tracking_loss(capture_of(window)) is None
    assert len(window.raw_frames_on_disk()) == 6


def test_three_frames_that_deproject_to_nothing_lose_tracking(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A frame with no usable cloud is a frame nothing placed, and three are a loss."""
    window = CaptureWindow(frames=12)
    live()
    tracking_input(monkeypatch, empty={1, 2, 3})

    run(window, stream_kernel, 12)

    loss = read_tracking_loss(capture_of(window))
    assert loss is not None
    assert loss.last_aligned_frame_index == 0
    assert [failure.frame_index for failure in loss.failures] == [1, 2, 3]
    assert [f.failure_type for f in loss.failures] == [TRACKING_INPUT_EMPTY_TYPE] * 3
    assert all("no usable points" in failure.message for failure in loss.failures)
    # And the scan went on in piece 2: every frame delivered is on disk.
    assert len(window.raw_frames_on_disk()) == 12
    assert len(read_capture_sequence(capture_of(window)).pieces) == 2


def test_three_deprojections_that_raise_lose_tracking_and_never_leave_the_callback(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    window = CaptureWindow(frames=12)
    live()
    tracking_input(monkeypatch, raising={1, 2, 3})

    run(window, stream_kernel, 12)

    loss = read_tracking_loss(capture_of(window))
    assert loss is not None
    assert [f.failure_type for f in loss.failures] == [TRACKING_INPUT_UNUSABLE_TYPE] * 3
    assert all("before alignment was attempted" in f.message for f in loss.failures)
    assert all("synthetic deprojection failure" in f.message for f in loss.failures)
    assert len(window.raw_frames_on_disk()) == 12


def test_one_usable_frame_resets_a_streak_of_unusable_ones(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Two, recover, two, recover - and the two kinds mixed, because a streak is
    a streak whatever each failure was."""
    window = CaptureWindow(frames=8)
    live()
    tracking_input(monkeypatch, empty={1, 4}, raising={2, 5})

    run(window, stream_kernel, 8)

    assert window._tracking_loss is None
    assert read_tracking_loss(capture_of(window)) is None
    assert len(window.raw_frames_on_disk()) == 8


def test_a_failed_alignment_and_unusable_frames_make_one_streak(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Three consecutive frames nothing could place, by three different routes."""
    window = CaptureWindow(frames=12)
    live(failed_alignments={1})
    tracking_input(monkeypatch, empty={2}, raising={3})

    run(window, stream_kernel, 12)

    loss = read_tracking_loss(capture_of(window))
    assert loss is not None
    assert [failure.frame_index for failure in loss.failures] == [1, 2, 3]
    assert [f.failure_type for f in loss.failures] == [
        TRACK_NO_CANDIDATE_TYPE,
        TRACKING_INPUT_EMPTY_TYPE,
        TRACKING_INPUT_UNUSABLE_TYPE,
    ]
    assert len(window.raw_frames_on_disk()) == 12


def test_a_stop_landing_inside_a_frame_is_not_the_third_failure(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Cancellation is not a tracking failure and must never complete a streak.

    Two frames have genuinely failed. The third fails only because the operator
    pressed Stop in the middle of it - so a capture that counted it would tell
    the owner their scan lost tracking when what actually happened is that they
    stopped it.
    """
    window = CaptureWindow(frames=12)
    live(failed_alignments={1, 2})
    tracking_input(monkeypatch, stop_on=(window, 3))

    run(window, stream_kernel, 12)

    assert window._tracking_loss is None
    assert window._tracking_loss_unrecorded is None
    assert TRACKING_LOST_STATE not in states(window)
    assert read_tracking_loss(capture_of(window)) is None
    assert window.stopped == 1


# -- when the loss itself cannot be written ---------------------------------


def test_a_loss_that_cannot_be_recorded_fails_the_capture_instead_of_continuing(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The one outcome worse than a lost capture is an unmarked lost capture.

    So a publication that fails does not leave the scan running and does not end
    it quietly: the capture stops and the job raises, which reaches the window's
    failure path and a dialog. The frames written before the loss are still
    untouched - failing loudly is not the same as undoing anything.
    """

    def refuse(*_args: object, **_kwargs: object) -> Path:
        raise TrackingLossPublicationRefused("the capture directory went read-only")

    monkeypatch.setattr(capture_sequence_module, "publish_tracking_loss", refuse)
    window = CaptureWindow(frames=20)
    live(failed_alignments=set(range(1, 21)))

    with pytest.raises(TrackingLossPublicationRefused, match="went read-only"):
        run(window, stream_kernel, 20)

    assert window.completed == []
    assert window.stopped == 0
    # Stopped at the loss rather than running on: only the four frames from
    # before it, and nothing after.
    assert len(window.raw_frames_on_disk()) == 4
    assert not (capture_of(window) / TRACKING_LOSS_RECORD_NAME).exists()
    assert "could NOT be written" in details(window)
    # The formal loss is never CLAIMED, because the thing it claims - a record
    # on disk - is not there. The state published says so in as many words, and
    # the window's recorded-loss field stays empty so no closing sentence sends
    # the operator to a file that does not exist.
    assert TRACKING_LOST_STATE not in states(window)
    assert states(window).count(TRACKING_LOSS_UNRECORDED_STATE) == 1
    assert window._tracking_loss is None
    assert window._tracking_loss_unrecorded is not None
    assert f"NO {TRACKING_LOSS_RECORD_NAME}" in details(window)
    # Pause is still taken away. Containment happened whatever the disk did.
    assert window._pause_action.text == TRACKING_LOST_PAUSE_TITLE
    assert not window._pause_action.enabled


def test_a_loss_that_cannot_be_recorded_still_stops_the_capture_writing(
    stream_kernel, capture_dir: Path, live, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Containment does not wait on the disk, and is not undone by it.

    The two halves are deliberately separable: stopping is always right and
    happens first, and REPORTING a loss is a claim about a file. This is the
    half that must hold either way - twenty frames delivered, four written, and
    nothing added to the model after the fourth.
    """

    def refuse(*_args: object, **_kwargs: object) -> Path:
        raise TrackingLossPublicationRefused("the capture directory went read-only")

    monkeypatch.setattr(capture_sequence_module, "publish_tracking_loss", refuse)
    window = CaptureWindow(frames=20)
    live(failed_alignments=set(range(1, 21)))

    with pytest.raises(TrackingLossPublicationRefused):
        run(window, stream_kernel, 20)

    assert saved(window) == [1, 2, 3, 4]
    assert len(window.raw_frames_on_disk()) == 4
    assert window.worker.coverage.emitted == []


def test_a_loss_starts_a_new_piece_and_every_later_frame_is_written_into_it(
    stream_kernel, capture_dir: Path, live
) -> None:
    """A loss never ends the scan (the owner, 2026-09-30): the next piece starts at once.

    Twenty frames delivered. Frame 0 anchors piece 1 and frames 1-3 fail, which
    is the loss; frame 4 anchors piece 2, in its own directory, and frames 4-19
    are written there and tracked by its own tracker. The three failed frames
    stay on disk as the evidence and out of every piece.
    """
    window = CaptureWindow(frames=20)
    live(failed_alignments={1, 2, 3})

    run(window, stream_kernel, 20)

    assert len(window.raw_frames_on_disk()) == 20
    assert saved(window) == list(range(1, 21))
    sequence = read_capture_sequence(capture_of(window))
    root, piece = sequence.pieces
    assert [frame.index for frame in root.frames] == [0]
    assert [frame.index for frame in sequence.excluded] == [1, 2, 3]
    assert piece.started_by == "tracking_loss" and piece.join is None
    assert [frame.index for frame in piece.frames] == list(range(4, 20))
    assert (capture_of(window) / TRACKING_LOSS_RECORD_NAME).is_file()
    # The new piece's own model reached the panel: it has enough frames.
    assert window.worker.coverage.emitted


def test_each_loss_is_recorded_once_in_the_piece_it_happened_in(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Nothing ever aligns to anything: every piece is its anchor and three failures.

    A fresh tracker anchors on its piece's first frame without aligning it, so
    each piece is one frame and a loss. Each loss is recorded once, in the
    directory of the piece that lost tracking, and each starts the next piece -
    the last of them with nothing in it, because the capture ended - so the
    capture never stops writing, and the formal lost state (which ends a scan)
    is never published.
    """
    window = CaptureWindow(frames=24)
    live(failed_alignments=set(range(1, 25)))

    run(window, stream_kernel, 24)

    records = sorted(capture_of(window).rglob(TRACKING_LOSS_RECORD_NAME))
    assert len(records) == 6
    assert TRACKING_LOST_STATE not in states(window)
    assert window.report.count("TRACKING LOST") == 6
    sequence = read_capture_sequence(capture_of(window))
    assert [len(piece.frames) for piece in sequence.pieces] == [1, 1, 1, 1, 1, 1, 0]
    assert all(piece.too_few_to_join for piece in sequence.pieces)
    assert len(window.raw_frames_on_disk()) == 24


def test_stopping_after_a_loss_says_the_scan_is_in_pieces_and_offers_reconstruct(
    stream_kernel, capture_dir: Path, live
) -> None:
    """The scan went on in a new piece, so the ending is the ordinary one - and says so."""
    window = CaptureWindow(frames=16)
    live(failed_alignments={1, 2, 3})
    seen = [0]

    def press(_raw: object) -> None:
        seen[0] += 1
        if seen[0] == 12:
            window._stop()

    window.worker.preview.connect(press)
    run(window, stream_kernel, 16)

    report = window.report
    assert "scanned in 2 pieces" in report
    assert "joins them by evidence" in report
    assert "lost track of where the object was" not in report
    assert "written while tracking was lost" in report


def test_a_capture_that_runs_to_its_own_end_after_a_loss_ends_the_ordinary_way(
    stream_kernel, capture_dir: Path, live
) -> None:
    window = CaptureWindow(frames=10)
    live(failed_alignments={1, 2, 3})

    run(window, stream_kernel, 10)

    assert window.completed, "the capture should have reached its own end"
    assert "Captured 7 frames" in window.report
    assert "scanned in 2 pieces" in window.report


def test_the_operator_is_told_tracking_was_lost_and_to_keep_scanning_the_new_piece(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Read literally by somebody deciding whether to keep scanning: yes, they should."""
    window = CaptureWindow(frames=12)
    live(failed_alignments={1, 2, 3})
    cards: list[tuple[str, str]] = []
    window.worker.preview.connect(
        lambda _raw: cards.append(
            (window._scan_status_title.text, window._scan_status_summary.text)
        )
    )

    run(window, stream_kernel, 12)

    said = details(window)
    assert "TRACKING LOST" in said
    assert "piece 2 starts now" in said
    assert "keep scanning" in said
    assert "safe on disk" in said
    assert (
        "PIECE 2 — NOT JOINED YET",
        "Piece 2 — keep scanning; it will be joined to the rest when you reconstruct (sooner "
        "if the scanner recognises the overlap).",
    ) in cards


def test_pause_stays_available_after_a_loss_because_the_scan_goes_on(
    stream_kernel, capture_dir: Path, live
) -> None:
    """The new piece is tracked by its own tracker: there is nothing for Pause to repair."""
    window = CaptureWindow(frames=12)
    live(failed_alignments={1, 2, 3})
    seen: list[tuple[str, bool]] = []
    window.worker.preview.connect(
        lambda _raw: seen.append((window._pause_action.text, window._pause_action.enabled))
    )

    run(window, stream_kernel, 12)

    assert TRACKING_LOST_PAUSE_TITLE not in window._pause_action.titles
    assert all(title == PAUSE_TITLE for title, _ in seen)
    assert window._pause_action.text == PAUSE_TITLE
    assert window._pause_action.tooltip == PAUSE_TOOLTIP


def test_a_pause_pressed_early_in_the_piece_after_a_loss_is_refused_with_a_reason(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Too little of the new piece has aligned for it to be worth ending yet."""
    window = CaptureWindow(frames=12)
    live(failed_alignments={1, 2, 3})
    seen = [0]

    def press(_raw: object) -> None:
        seen[0] += 1
        if seen[0] == 7:
            window.pause()

    window.worker.preview.connect(press)
    run(window, stream_kernel, 12)

    assert window._pause_action.isChecked() is False
    assert "frames of this piece have aligned so far" in details(window)
    assert len(window.raw_frames_on_disk()) == 12


def test_the_folder_a_capture_with_a_loss_leaves_reads_back_in_pieces(
    stream_kernel, capture_dir: Path, live
) -> None:
    """End to end through the reader both reconstruction entry points use."""
    window = CaptureWindow(frames=14)
    live(failed_alignments={1, 2, 3})

    run(window, stream_kernel, 14)

    sequence = read_capture_sequence(capture_of(window))
    assert [frame.index for frame in sequence.frames] == [0, *range(4, 14)]
    assert [frame.index for frame in sequence.excluded] == [1, 2, 3]
    assert sequence.ended_in_loss is None
    (loss,) = sequence.piece_losses
    assert loss.run is None
    assert any("started a new piece" in item for item in sequence.limitations)
    assert (capture_of(window) / TRACKING_LOSS_RECORD_NAME).is_file()


def test_a_lost_run_with_frames_after_its_streak_is_still_refused(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Frames the loss record does not account for are the 2026-08-28 shape, and refused.

    The capture writes the next frame into the next piece, never after the
    streak in the run that lost tracking - so a run holding one did not come
    from it, and the reader will not decide which of its frames are the scan.
    """
    window = CaptureWindow(frames=14)
    live(failed_alignments={1, 2, 3})
    run(window, stream_kernel, 14)
    (capture_of(window) / "frame_0099.raw").write_bytes(b"\x00" * 16)

    with pytest.raises(CaptureSequenceUnreadable):
        read_capture_sequence(capture_of(window))


def test_the_record_is_on_disk_before_the_next_piece_is_announced(
    stream_kernel, capture_dir: Path, live
) -> None:
    """Durable first, reported second - checked at the moment of the claim."""
    window = CaptureWindow(frames=20)
    live(failed_alignments={1, 2, 3})
    seen: list[tuple[str, bool]] = []

    def watch(state: object) -> None:
        published = cast(gui.PauseState, state)
        seen.append((published.detail, (capture_of(window) / TRACKING_LOSS_RECORD_NAME).exists()))

    window.worker.pause_state.connect(watch)

    run(window, stream_kernel, 20)

    announced = [existed for detail, existed in seen if "TRACKING LOST" in detail]
    assert announced and all(announced)
