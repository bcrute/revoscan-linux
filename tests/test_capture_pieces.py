"""A capture scanned in PIECES, on disk and read back (since 2026-09-30).

A Resume, and a tracking loss, start a new piece at once: a segment directory
created with a ``piece.json`` that says it is NOT joined and carries no
transform, its frames written as they arrive. A live search that places it
later records ``join.json`` beside it; a piece that ends records
``piece-end.json``. These pin the reader's side of that: what it accepts, what
it refuses, and that it never hands a piece over as though it continued the
frames before it.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from scanner3d.capture_sequence import (
    FRAME_TEMPLATE,
    MIN_PIECE_FRAMES,
    PIECE_END_RECORD_NAME,
    PIECE_JOIN_RECORD_NAME,
    PIECE_RECORD_NAME,
    STAGING_PREFIX,
    AlignmentFailure,
    BridgeRecordUnusable,
    CaptureSequenceUnreadable,
    SegmentPublicationRefused,
    TrackingLossUnresolved,
    publish_piece,
    publish_segment,
    publish_tracking_loss,
    read_capture_sequence,
    record_piece_end,
    record_piece_join,
)
from scanner3d.geometry import Rigid, rotation_about_axis


def frame_bytes(index: int) -> bytes:
    return bytes([index % 251]) * 64


def write_frames(directory: Path, indices: range | list[int]) -> None:
    for index in indices:
        (directory / FRAME_TEMPLATE.format(index=index)).write_bytes(frame_bytes(index))


def placement(seed: float) -> Rigid:
    return rotation_about_axis((0.3, 0.7, 0.65), math.radians(20.0 + seed), through=(1, 2, 90))


def join_evidence() -> dict[str, object]:
    return {
        "accepted": True,
        "thresholds": {"min_tentative_frames": 3},
        "candidates": [{"rmse": 0.3}],
        "confirmation": {"agree": True, "frames_compared": 3},
    }


def failures(indices: list[int]) -> list[AlignmentFailure]:
    return [
        AlignmentFailure(frame_index=index, failure_type="IcpNoConvergence", message="refused")
        for index in indices
    ]


def resumed_capture(root: Path, *, before: int = 10, after: int = 8) -> Path:
    """Frames 0..before-1 at the root, then a piece started by a Resume."""
    write_frames(root, range(before))
    piece = publish_piece(root, number=2, start_index=before, started_by="resume")
    write_frames(piece.directory, range(before, before + after))
    return piece.directory


def test_a_resumed_piece_reads_back_unjoined_with_every_frame_in_order(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path)

    sequence = read_capture_sequence(tmp_path)

    assert [frame.index for frame in sequence.frames] == list(range(18))
    assert sequence.in_pieces and not sequence.bridges
    root, piece = sequence.pieces
    assert (root.number, root.segment, root.started_by) == (1, None, "capture")
    assert [frame.index for frame in root.frames] == list(range(10))
    assert (piece.number, piece.segment, piece.started_by) == (2, directory.name, "resume")
    assert [frame.index for frame in piece.frames] == list(range(10, 18))
    assert piece.join is None
    record = json.loads((directory / PIECE_RECORD_NAME).read_text())
    assert record["joined"] is False and record["transform"] is None
    assert any("scanned in 2 pieces" in line for line in sequence.limitations)
    assert not list(tmp_path.glob(f"{STAGING_PREFIX}*"))


def test_a_capture_in_pieces_is_never_handed_to_a_chain_registration(tmp_path: Path) -> None:
    """There is nothing to put at the seam: the piece is not joined to the frame before it."""
    resumed_capture(tmp_path)
    sequence = read_capture_sequence(tmp_path)

    with pytest.raises(BridgeRecordUnusable, match="scanned in 2 pieces"):
        sequence.boundaries()


def test_an_empty_piece_is_a_piece_with_no_frames(tmp_path: Path) -> None:
    """Stop pressed the moment after Resume: the piece exists and holds nothing."""
    write_frames(tmp_path, range(6))
    publish_piece(tmp_path, number=2, start_index=6, started_by="resume")

    sequence = read_capture_sequence(tmp_path)

    assert len(sequence.pieces) == 2 and sequence.pieces[1].frames == ()
    assert sequence.pieces[1].too_few_to_join


def test_a_piece_after_a_tracking_loss_binds_it_and_leaves_the_streak_out(tmp_path: Path) -> None:
    write_frames(tmp_path, range(13))
    publish_tracking_loss(tmp_path, last_aligned_frame_index=9, failures=failures([10, 11, 12]))
    piece = publish_piece(
        tmp_path, number=2, start_index=13, started_by="tracking_loss", loss_dir=tmp_path
    )
    write_frames(piece.directory, range(13, 20))

    sequence = read_capture_sequence(tmp_path)

    assert [frame.index for frame in sequence.frames] == [*range(10), *range(13, 20)]
    assert [frame.index for frame in sequence.excluded] == [10, 11, 12]
    root, second = sequence.pieces
    assert root.lost is not None and [frame.index for frame in root.excluded] == [10, 11, 12]
    assert second.started_by == "tracking_loss"
    (loss,) = sequence.piece_losses
    assert loss.run is None
    assert any("started a new piece" in line for line in sequence.limitations)


def test_a_loss_followed_by_a_piece_that_does_not_name_it_is_refused(tmp_path: Path) -> None:
    write_frames(tmp_path, range(13))
    publish_tracking_loss(tmp_path, last_aligned_frame_index=9, failures=failures([10, 11, 12]))
    piece = publish_piece(tmp_path, number=2, start_index=13, started_by="resume")
    write_frames(piece.directory, range(13, 16))

    with pytest.raises(TrackingLossUnresolved):
        read_capture_sequence(tmp_path)


def test_a_piece_bound_to_a_loss_record_that_has_since_changed_is_refused(tmp_path: Path) -> None:
    write_frames(tmp_path, range(13))
    record = publish_tracking_loss(
        tmp_path, last_aligned_frame_index=9, failures=failures([10, 11, 12])
    )
    publish_piece(tmp_path, number=2, start_index=13, started_by="tracking_loss", loss_dir=tmp_path)
    edited = json.loads(record.read_text())
    edited["limitations"] = [*edited["limitations"], "edited afterwards"]
    record.chmod(0o600)
    record.write_text(json.dumps(edited))

    with pytest.raises(BridgeRecordUnusable, match="digest"):
        read_capture_sequence(tmp_path)


def test_a_piece_that_claims_a_loss_nothing_recorded_is_refused(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path)
    record = json.loads((directory / PIECE_RECORD_NAME).read_text())
    record["started_by"] = "tracking_loss"
    record["after_loss"] = {"record": "tracking-loss.json", "sha256": "0" * 64}
    (directory / PIECE_RECORD_NAME).chmod(0o600)
    (directory / PIECE_RECORD_NAME).write_text(json.dumps(record))

    with pytest.raises(BridgeRecordUnusable, match="recorded none"):
        read_capture_sequence(tmp_path)


@pytest.mark.parametrize(
    "change",
    [
        {"joined": True},
        {"transform": placement(0.0).as_dict()},
        {"started_by": "pause"},
        {"piece": 3},
        {"start_frame_index": 11},
        {"schema_version": 2},
    ],
)
def test_a_piece_record_that_says_anything_else_is_refused(
    tmp_path: Path, change: dict[str, object]
) -> None:
    directory = resumed_capture(tmp_path)
    record = json.loads((directory / PIECE_RECORD_NAME).read_text())
    record.update(change)
    (directory / PIECE_RECORD_NAME).chmod(0o600)
    (directory / PIECE_RECORD_NAME).write_text(json.dumps(record))

    with pytest.raises(CaptureSequenceUnreadable):
        read_capture_sequence(tmp_path)


def test_a_gap_inside_a_piece_is_a_missing_frame_and_is_refused(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path)
    (directory / FRAME_TEMPLATE.format(index=14)).unlink()

    with pytest.raises(BridgeRecordUnusable, match="consecutive run"):
        read_capture_sequence(tmp_path)


def test_a_directory_that_is_both_a_piece_and_a_boundary_is_refused(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path)
    (directory / "bridge.json").write_text("{}")

    with pytest.raises(BridgeRecordUnusable, match="either a piece or a boundary"):
        read_capture_sequence(tmp_path)


def test_a_live_join_is_read_back_and_checked_against_the_frames_it_names(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path)
    record_piece_join(
        directory,
        number=2,
        anchor_index=10,
        reference_index=4,
        transform=placement(1.0),
        evidence=join_evidence(),
        limitations=["placed live by two agreeing searches"],
    )

    piece = read_capture_sequence(tmp_path).pieces[1]

    assert piece.join is not None
    assert (piece.join.kind, piece.join.reference_index, piece.join.anchor_index) == (
        "live-join",
        4,
        10,
    )
    residual = piece.join.transform.inverse().compose(placement(1.0))
    assert residual.rotation_angle == pytest.approx(0.0, abs=1e-12)
    assert piece.join.source == f"{directory.name}/{PIECE_JOIN_RECORD_NAME}"


@pytest.mark.parametrize(
    ("anchor", "reference", "evidence", "match"),
    [
        (9, 4, join_evidence(), "not one of this piece's frames"),
        (10, 12, join_evidence(), "not a frame an earlier piece"),
        (10, 4, {**join_evidence(), "accepted": False}, "no accepted"),
        (10, 4, {k: v for k, v in join_evidence().items() if k != "confirmation"}, "confirmation"),
    ],
)
def test_a_join_record_that_does_not_hold_together_is_refused(
    tmp_path: Path, anchor: int, reference: int, evidence: dict[str, object], match: str
) -> None:
    directory = resumed_capture(tmp_path)
    record_piece_join(
        directory,
        number=2,
        anchor_index=anchor,
        reference_index=reference,
        transform=placement(1.0),
        evidence=evidence,
    )

    with pytest.raises(BridgeRecordUnusable, match=match):
        read_capture_sequence(tmp_path)


def test_a_join_is_recorded_once_and_never_written_over(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path)
    kwargs = {
        "number": 2,
        "anchor_index": 10,
        "reference_index": 4,
        "transform": placement(1.0),
        "evidence": join_evidence(),
    }
    record_piece_join(directory, **kwargs)  # type: ignore[arg-type]
    first = (directory / PIECE_JOIN_RECORD_NAME).read_bytes()

    with pytest.raises(FileExistsError):
        record_piece_join(directory, **{**kwargs, "transform": placement(5.0)})  # type: ignore[arg-type]

    assert (directory / PIECE_JOIN_RECORD_NAME).read_bytes() == first
    assert not [path for path in directory.iterdir() if path.name.startswith(".")]


def test_a_piece_end_record_says_whether_the_piece_can_be_joined(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path, after=4)
    record_piece_end(tmp_path, number=1, frames_written=10, frames_tracked=10, last_frame_index=9)
    record_piece_end(directory, number=2, frames_written=4, frames_tracked=4, last_frame_index=13)

    root, piece = read_capture_sequence(tmp_path).pieces

    assert root.end is not None and not root.end.too_few_to_join
    assert piece.end is not None and piece.end.too_few_to_join
    assert str(MIN_PIECE_FRAMES) in piece.end.reason
    assert json.loads((directory / PIECE_END_RECORD_NAME).read_text())["frames_tracked"] == 4


def test_a_piece_that_lost_tracking_before_anything_aligned_hands_over_nothing(
    tmp_path: Path,
) -> None:
    """The fresh tracker had nothing to anchor on: a piece with no frames, not a refused capture."""
    directory = resumed_capture(tmp_path, after=3)
    publish_tracking_loss(directory, last_aligned_frame_index=-1, failures=failures([10, 11, 12]))

    sequence = read_capture_sequence(tmp_path)

    assert [frame.index for frame in sequence.frames] == list(range(10))
    assert sequence.pieces[1].frames == ()
    assert sequence.ended_in_loss is not None
    assert [frame.index for frame in sequence.excluded] == [10, 11, 12]


def test_a_loss_inside_a_piece_then_another_piece_reads_back(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path, after=6)
    publish_tracking_loss(directory, last_aligned_frame_index=12, failures=failures([13, 14, 15]))
    third = publish_piece(
        tmp_path, number=3, start_index=16, started_by="tracking_loss", loss_dir=directory
    )
    write_frames(third.directory, range(16, 22))

    sequence = read_capture_sequence(tmp_path)

    assert [piece.number for piece in sequence.pieces] == [1, 2, 3]
    assert [frame.index for frame in sequence.pieces[1].frames] == [10, 11, 12]
    assert [frame.index for frame in sequence.excluded] == [13, 14, 15]
    assert sequence.piece_losses[0].run == directory.name


def test_striding_keeps_both_frames_a_live_join_relates(tmp_path: Path) -> None:
    directory = resumed_capture(tmp_path, before=12, after=9)
    record_piece_join(
        directory,
        number=2,
        anchor_index=13,
        reference_index=7,
        transform=placement(2.0),
        evidence=join_evidence(),
    )

    strided = read_capture_sequence(tmp_path).strided(4)

    kept = {frame.index for frame in strided.frames}
    assert {7, 13} <= kept
    assert {frame.index for frame in strided.pieces[1].frames} <= kept


def test_a_piece_cannot_be_published_after_a_loss_it_does_not_follow(tmp_path: Path) -> None:
    write_frames(tmp_path, range(13))
    publish_tracking_loss(tmp_path, last_aligned_frame_index=9, failures=failures([10, 11, 12]))

    with pytest.raises(SegmentPublicationRefused, match="ended at frame 12"):
        publish_piece(
            tmp_path, number=2, start_index=15, started_by="tracking_loss", loss_dir=tmp_path
        )
    assert not list(tmp_path.glob("segment-*"))


def test_a_legacy_boundary_is_a_piece_joined_by_the_search_that_published_it(
    tmp_path: Path,
) -> None:
    """Captures written before pieces existed: each boundary is a piece, its bridge its join."""
    write_frames(tmp_path, range(5))
    evidence = {
        "accepted": True,
        "thresholds": {"min_tentative_frames": 3},
        "candidates": [{"rmse": 0.2}],
        "local_chain": {
            "gates": {},
            "edges": [
                {
                    "frame": frame,
                    "rmse": 0.2,
                    "converged": True,
                    "iterations": 5,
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
    }
    publish_segment(
        tmp_path,
        frames=[(index, frame_bytes(index)) for index in (5, 6, 7)],
        predecessor_index=4,
        transform=placement(3.0),
        evidence=evidence,
    )

    sequence = read_capture_sequence(tmp_path)

    assert not sequence.in_pieces
    _root, piece = sequence.pieces
    assert piece.started_by == "pause" and piece.join is not None
    assert (piece.join.kind, piece.join.reference_index, piece.join.anchor_index) == (
        "pause-bridge",
        4,
        5,
    )
    assert len(sequence.boundaries()) == 1
