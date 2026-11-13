"""``scanner3d reconstruct`` on a capture scanned in pieces (since 2026-09-30).

Driven through :func:`scanner3d.cli.main` over real sphere frames written as
two pieces - the capture root and a piece a Resume started, which records that
it is not joined - with :func:`scanner3d.pieces.assemble_capture` stood in
for, so that what is under test is the command: a capture in pieces is joined
piece by piece and never registered as one chain or as a turntable,
``--ignore-live-joins`` reaches the assembly, and what became of each piece
reaches the report and the JSON.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Final

import pytest

import scanner3d.pieces as pieces_module
from scanner3d import pipeline, turntable
from scanner3d.capture_sequence import FRAME_TEMPLATE, CaptureSequence, publish_piece
from scanner3d.cli import DEPTH_SCALE_METRES, main
from scanner3d.geometry import Point, Rigid, rotation_about_axis
from scanner3d.joint_refinement import skipped
from scanner3d.pieces import (
    ANCHOR,
    LEFT_OUT,
    PIECE_LEFT_OUT_TYPE,
    DepthImages,
    TurntableFrames,
)
from scanner3d.pipeline import DroppedFrame, SweepReconstruction
from scanner3d.simulate import FACTORY_INTRINSICS, Sphere, render

_CENTRE: Final = (0.0, 0.0, 120.0)
_ROOT_FRAMES: Final = 4
_PIECE_FRAMES: Final = 4


def capture_in_pieces(tmp_path: Path) -> Path:
    """Real frames of one sphere: the capture root, then a piece a Resume started."""
    frames_dir = tmp_path / "capture"
    frames_dir.mkdir()
    raw = render(
        [Sphere(centre=_CENTRE, radius=20.0)],
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
    ).raw
    for index in range(_ROOT_FRAMES):
        (frames_dir / FRAME_TEMPLATE.format(index=index)).write_bytes(raw)
    piece = publish_piece(frames_dir, number=2, start_index=_ROOT_FRAMES, started_by="resume")
    for index in range(_ROOT_FRAMES, _ROOT_FRAMES + _PIECE_FRAMES):
        (piece.directory / FRAME_TEMPLATE.format(index=index)).write_bytes(raw)
    return frames_dir


def _turned(index: int) -> Rigid:
    return rotation_about_axis((0.0, 1.0, 0.0), 0.30 * index, through=_CENTRE)


_STATEMENTS: Final = (
    "piece 1 (the capture root, 4 of 4 frames placed): the anchor every other piece is joined to",
    "piece 2 (segment-0001, 4 of 4 frames placed): LEFT OUT - a synthetic reason.",
)


def _assembly(calls: list[dict[str, object]]) -> Callable[..., SweepReconstruction]:
    """A stand-in assembly that keeps piece 1 and leaves piece 2 out."""

    def run(
        sequence: CaptureSequence, clouds: Sequence[Sequence[Point]], **kwargs: object
    ) -> SweepReconstruction:
        calls.append(
            {
                "pieces": [piece.number for piece in sequence.as_pieces()],
                "joined": [piece.join is not None for piece in sequence.as_pieces()],
                "frames": len(clouds),
                **kwargs,
            }
        )
        placed = tuple(range(_ROOT_FRAMES))
        return SweepReconstruction(
            poses=tuple(_turned(k) for k in placed),
            frames=len(clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=("a synthetic assembly",),
            placed=placed,
            dropped=tuple(
                DroppedFrame(
                    k,
                    PIECE_LEFT_OUT_TYPE,
                    "piece 2 is not in the exported assembly: a synthetic reason",
                )
                for k in range(_ROOT_FRAMES, len(clouds))
            ),
            joint_refinement=skipped("a synthetic reason", len(placed)),
            pieces=(
                {"piece": 1, "status": ANCHOR, "statement": _STATEMENTS[0]},
                {"piece": 2, "status": LEFT_OUT, "statement": _STATEMENTS[1]},
            ),
        )

    return run


def _never(what: str) -> Callable[..., object]:
    def refuse(*_args: object, **_kwargs: object) -> object:
        raise AssertionError(f"a capture in pieces was handed to {what}")

    return refuse


@pytest.fixture
def pieced(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> tuple[Path, list[dict[str, object]]]:
    calls: list[dict[str, object]] = []
    monkeypatch.setattr(pieces_module, "assemble_capture", _assembly(calls))
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _never("one chain registration"))
    monkeypatch.setattr(turntable, "register_turntable", _never("the turntable model"))
    return capture_in_pieces(tmp_path), calls


def test_a_capture_in_pieces_is_joined_piece_by_piece_and_each_piece_is_reported(
    pieced: tuple[Path, list[dict[str, object]]], capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir, calls = pieced

    code = main(["reconstruct", str(frames_dir)])
    out = capsys.readouterr()

    assert code == 0, out.err
    (call,) = calls
    assert call["pieces"] == [1, 2] and call["joined"] == [False, False]
    assert call["frames"] == _ROOT_FRAMES + _PIECE_FRAMES
    assert call["use_live_joins"] is True
    # Each piece is offered to the turntable model inside the join: the frames
    # as they are fused, the depth scale and the times go with the clouds.
    frames = call["turntable"]
    assert isinstance(frames, TurntableFrames)
    assert len(frames.raws) == _ROOT_FRAMES + _PIECE_FRAMES
    assert frames.times is None or len(frames.times) == len(frames.raws)
    # The last fit of a join reads the depth images: the frames as captured, and the
    # support plane each cloud was prepared with, so that an image holds what its cloud does.
    images = call["images"]
    assert isinstance(images, DepthImages)
    assert len(images.raws) == _ROOT_FRAMES + _PIECE_FRAMES
    assert images.supports is not None and len(images.supports) == len(images.raws)
    assert "scanned in 2 pieces (0 with a join recorded during the capture)" in out.out
    assert "registering piece by piece" in out.err
    assert "PIECES (2):" in out.out
    for statement in _STATEMENTS:
        assert statement in out.out


def test_no_turntable_keeps_every_piece_frame_by_frame(
    pieced: tuple[Path, list[dict[str, object]]],
) -> None:
    frames_dir, calls = pieced

    assert main(["reconstruct", str(frames_dir), "--no-turntable"]) == 0

    assert [call["turntable"] for call in calls] == [None]
    # The depth images are not the turntable model's: the join still has them.
    assert isinstance(calls[0]["images"], DepthImages)


def test_ignore_live_joins_reaches_the_assembly(
    pieced: tuple[Path, list[dict[str, object]]], capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir, calls = pieced

    assert main(["reconstruct", str(frames_dir), "--ignore-live-joins"]) == 0

    assert [call["use_live_joins"] for call in calls] == [False]
    assert "the recorded joins set aside" in capsys.readouterr().out


def test_the_json_says_what_became_of_each_piece_and_names_the_frames_left_out(
    pieced: tuple[Path, list[dict[str, object]]], capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir, _calls = pieced

    assert main(["reconstruct", str(frames_dir), "--json"]) == 0

    payload = json.loads(capsys.readouterr().out)
    assert payload["registration"]["registration"] == "pieces"
    assert [piece["status"] for piece in payload["pieces"]] == [ANCHOR, LEFT_OUT]
    assert payload["placed_frames"] == list(range(_ROOT_FRAMES))
    left = payload["dropped_frames"]
    assert [item["frame"] for item in left] == list(range(_ROOT_FRAMES, 8))
    assert {item["failure_type"] for item in left} == {PIECE_LEFT_OUT_TYPE}
