"""Live evidence survives loss/Stop without altering the authoritative scan."""

import json
from pathlib import Path

import pytest

pytest.importorskip("PySide6")

from scanner3d import capture_evidence as evidence_module
from scanner3d.capture_sequence import read_capture_sequence
from scanner3d.geometry import Rigid
from scanner3d.gui import TentativeSegment
from scanner3d.v4l2_stream import StreamResult
from tests.fake_v4l2 import short_frame, stream_kernel, stream_node, whole_frame
from tests.gui_harness import (
    CaptureWindow,
    accepting,
    alignments,
    capture_dir,
    clouds,
    decisions,
    live,
    models,
    recovery_clock,
    refusing,
    searches,
    start_capture,
    tentative_clouds,
)

__all__ = [
    "alignments",
    "capture_dir",
    "clouds",
    "decisions",
    "live",
    "models",
    "recovery_clock",
    "searches",
    "stream_kernel",
    "stream_node",
    "tentative_clouds",
]


def journal(window):
    path = window._capture_dir / "diagnostics" / evidence_module.JOURNAL_NAME
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_short_deliveries_have_metadata_but_never_fabricated_raw(stream_kernel, capture_dir, live):
    live()
    window = CaptureWindow(frames=3)
    stream_kernel([whole_frame(10), short_frame(), whole_frame(11)])
    start_capture(window)
    rows = journal(window)
    assert len([r for r in rows if r["event"] == "delivery"]) == 2
    shorts = [r for r in rows if r["event"] == "short_delivery"]
    assert len(shorts) == 1 and shorts[0]["record"]["index"] == 1
    assert not shorts[0]["record"]["complete"]
    assert window._capture_dir is not None
    assert not list(window._capture_dir.rglob("delivery_*.raw"))


def test_diagnostic_open_failure_does_not_prevent_capture_or_cleanup(
    stream_kernel, capture_dir, live, monkeypatch
):
    live()
    original = Path.open

    def failed(path, *args, **kwargs):
        if path.name == evidence_module.JOURNAL_NAME:
            raise OSError("synthetic diagnostic disk failure")
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, "open", failed)
    window = CaptureWindow(frames=3)
    stream_kernel([whole_frame(i) for i in range(3)])
    start_capture(window)
    assert isinstance(window.result, StreamResult)
    assert window.result.delivered == 3
    assert window._capture_dir is not None
    assert len(read_capture_sequence(window._capture_dir).paths) == 3
    assert any("diagnostics incomplete" in str(r) for r in window.worker.progress.emitted)


def test_operator_stop_keeps_delivery_mapping_and_does_not_relabel_validity(
    stream_kernel, capture_dir, live
):
    live()
    window = CaptureWindow(frames=5)
    window.worker.saved.connect(lambda count: window._stop() if count == 2 else None)
    stream_kernel([whole_frame(i) for i in range(5)])
    start_capture(window)
    rows = journal(window)
    assert rows[-1]["outcome"]["stream_returned"]
    assert not rows[-1]["outcome"]["tracking_lost"]
    assert rows[-1]["deliveries_seen"] == 2
    assert window._capture_dir is not None
    assert len(read_capture_sequence(window._capture_dir).paths) == 2


def test_tentative_provenance_slides_with_the_raw_frames_and_clears():
    segment = TentativeSegment.empty()
    for index in range(3):
        segment.add(bytes([index]), (), Rigid.identity(), None, delivery_index=index + 20)
    segment._drop_oldest()
    assert segment.delivery_indices == [21, 22]
    assert segment.raws == [bytes([1]), bytes([2])]
    segment.clear()
    assert segment.delivery_indices == []


def test_every_delivery_after_a_loss_is_saved_into_the_next_piece_and_journaled(
    stream_kernel, capture_dir, live, tentative_clouds, decisions
):
    """Since 2026-09-30 nothing is held after a loss: the next piece writes every frame."""
    live(failed_alignments={12, 13, 14})
    decisions([refusing("no overlap")])
    window = CaptureWindow(frames=30)
    stream_kernel([whole_frame(i) for i in range(30)])
    start_capture(window)
    rows = journal(window)
    deliveries = [r for r in rows if r["event"] == "delivery"]
    assert [r["record"]["index"] for r in deliveries] == list(range(30))
    assert all(isinstance(r["monotonic_s"], float) for r in deliveries)
    assert [r["delivery_index"] for r in rows if r["event"] == "saved"] == list(range(30))
    assert len([r for r in rows if r["event"] == "tracking"]) == 30
    (started,) = [r for r in rows if r["event"] == "piece_started"]
    assert (started["piece"], started["started_by"], started["first_frame_index"]) == (
        2,
        "tracking_loss",
        15,
    )
    assert not rows[-1]["outcome"]["tracking_lost"]
    assert rows[-1]["diagnostic_raw_saved"] == 0
    capture = window._capture_dir
    assert capture is not None
    sequence = read_capture_sequence(capture)
    assert [frame.index for frame in sequence.frames] == [*range(12), *range(15, 30)]
    assert [frame.index for frame in sequence.excluded] == [12, 13, 14]
    assert not any("diagnostics" in str(path) for path in sequence.paths)


def test_a_live_join_is_journaled_with_the_record_it_wrote(
    stream_kernel, capture_dir, live, tentative_clouds, decisions, searches, recovery_clock
):
    """The piece after the loss is placed live: the join is on disk, and the journal names it."""
    live(failed_alignments={12, 13, 14})
    decisions([accepting(Rigid.identity())])
    window = CaptureWindow(frames=24)
    stream_kernel([whole_frame(i) for i in range(24)])
    start_capture(window)
    joined = [r for r in journal(window) if r["event"] == "piece_joined"]
    assert len(joined) == 1 and joined[0]["piece"] == 2
    assert window._capture_dir is not None
    sequence = read_capture_sequence(window._capture_dir)
    piece = sequence.pieces[1]
    assert piece.join is not None and piece.join.source == joined[0]["record"]
    assert (piece.join.anchor_index, piece.join.reference_index) == (15, 11)
    assert [frame.index for frame in sequence.excluded] == [12, 13, 14]
