"""Joining a capture's pieces offline, against scenes with known truth (since 2026-09-30).

The scenes are ``tests/partial_overlap_scene.py``'s: one side of an object
scanned along a hand-held arc (piece 1), the object turned a quarter turn and
moved a few millimetres, and a second arc of 24 frames looking across the
corner (piece 2) - so where piece 2 belongs in piece 1's frame is known
exactly. Each piece is registered here by the live tracker alone, the chain
:func:`scanner3d.pipeline.reconstruct_sweep` starts from, so that what is
tested is the JOIN: the windowed search with the offline budgets, every gate,
and the self-confirmation by two disjoint halves.
"""

from __future__ import annotations

import functools
import math
from collections.abc import Callable, Sequence
from typing import cast

import numpy as np
import pytest

pytest.importorskip("scipy")

import scanner3d.pieces as pieces_module
from scanner3d.capture_sequence import MIN_PIECE_FRAMES, PieceJoin
from scanner3d.geometry import Point, Rigid
from scanner3d.pieces import (
    ANCHOR,
    JOINED_LIVE,
    JOINED_OFFLINE,
    LEFT_OUT,
    PIECE_LEFT_OUT_TYPE,
    PieceInput,
    assemble,
)
from scanner3d.pipeline import DroppedFrame, SweepReconstruction
from scanner3d.tracking import IncrementalTracker
from tests.partial_overlap_scene import (
    ASYMMETRIC,
    PLAIN_BOX,
    TARGET,
    BoxSpec,
    Sweep,
    hand_held_arc,
    turned,
)


def tracked(
    clouds: Sequence[Sequence[Point]], _report: Callable[[str], None]
) -> SweepReconstruction:
    """One piece registered by the live tracker alone: fast, and what registration starts from."""
    tracker = IncrementalTracker(backend="scipy")
    poses: list[Rigid] = []
    placed: list[int] = []
    dropped: list[DroppedFrame] = []
    for index, cloud in enumerate(clouds):
        decision = tracker.offer(cloud)
        if decision.accepted and decision.pose is not None:
            poses.append(decision.pose)
            placed.append(index)
        else:
            dropped.append(
                DroppedFrame(index, decision.failure_type or "refused", decision.message())
            )
    return SweepReconstruction(
        poses=tuple(poses),
        frames=len(clouds),
        revisits_found=0,
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=False,
        limitations=(),
        placed=tuple(placed),
        dropped=tuple(dropped),
    )


class _Scene:
    """Two pieces of one object and the truth: every frame's pose in piece 1's first frame."""

    def __init__(
        self,
        boxes: Sequence[BoxSpec],
        *,
        first: tuple[float, float],
        first_elevation: float,
        azimuth: float,
        elevation: float,
        wobble: float = 2.0,
    ) -> None:
        self.first: Sweep = hand_held_arc(
            boxes,
            azimuths=np.linspace(first[0], first[1], 24),
            elevation=first_elevation,
            seed=1,
            wobble=wobble,
        )
        self.second: Sweep = hand_held_arc(
            boxes,
            azimuths=np.linspace(azimuth - 15.0, azimuth + 15.0, 24),
            elevation=elevation,
            placement=turned(90.0, shift=(4.0, -3.0, 0.0)),
            seed=7,
            wobble=wobble,
        )
        self.clouds = [*self.first.clouds, *self.second.clouds]
        base = self.first.cameras[0].inverse()
        self.truth = [
            base.compose(camera) for camera in (*self.first.cameras, *self.second.cameras)
        ]

    def pieces(self, join: PieceJoin | None = None) -> list[PieceInput]:
        return [
            PieceInput(1, None, "capture", tuple(range(24))),
            PieceInput(2, "segment-0001", "resume", tuple(range(24, 48)), join),
        ]

    def assemble(self, join: PieceJoin | None = None, **kwargs: object) -> SweepReconstruction:
        return assemble(
            self.pieces(join),
            self.clouds,
            list(range(48)),
            backend="scipy",
            register=tracked,
            **kwargs,  # type: ignore[arg-type]
        )

    def worst(self, result: SweepReconstruction, *, piece: int = 2) -> tuple[float, float]:
        """Worst rotation (degrees) and translation (mm) from the truth over a piece's frames."""
        low = 24 if piece == 2 else 0
        errors = [
            self.truth[position].inverse().compose(pose)
            for position, pose in zip(result.positions, result.poses, strict=True)
            if low <= position < low + 24
        ]
        assert errors, "the piece has no placed frame"
        return (
            max(math.degrees(error.rotation_angle) for error in errors),
            max(error.translation_magnitude for error in errors),
        )

    def live_join(self, error: Rigid | None = None) -> PieceJoin:
        """A recorded live join of piece 2's first frame against piece 1's last, from the truth."""
        transform = self.truth[23].inverse().compose(self.truth[24])
        if error is not None:
            transform = transform.compose(error)
        return PieceJoin(
            kind="live-join",
            reference_index=23,
            anchor_index=24,
            transform=transform,
            evidence={"accepted": True},
            limitations=(),
            source="segment-0001/join.json",
        )


@functools.cache
def _corner() -> _Scene:
    """The asymmetric object across the corner after a quarter turn: 72% of piece 2 overlaps."""
    return _Scene(
        ASYMMETRIC, first=(-100.0, -80.0), first_elevation=30.0, azimuth=60.0, elevation=10.0
    )


@functools.cache
def _corner_joined() -> SweepReconstruction:
    return _corner().assemble()


def test_a_quarter_turn_across_the_corner_joins_offline_where_it_truly_is() -> None:
    result = _corner_joined()

    anchor, second = result.pieces
    assert anchor["status"] == ANCHOR
    assert second["status"] == JOINED_OFFLINE, second["statement"]
    rotation, translation = _corner().worst(result)
    assert rotation < 1.0 and translation < 3.0
    halves = cast(list[dict[str, object]], second["halves"])
    assert [half["accepted"] for half in halves] == [True, True]
    assert all(half["agrees_with_the_whole_piece"] for half in halves)
    # Judged on the piece's own surface: RMS over its points, and the largest.
    assert all(
        cast(float, half["surface_rms"]) <= pieces_module.HALF_SURFACE_RMS_MM for half in halves
    )
    assert all(
        cast(float, half["surface_max"]) >= cast(float, half["surface_rms"]) for half in halves
    )
    # Joined at the search's placement refined over every frame that lands.
    refinement = cast(dict[str, object], second["refinement"])
    assert refinement["used"] is True and refinement["converged"] is True
    assert len(result.poses) == 48 and not result.dropped
    assert any("scanned in 2 pieces" in line for line in result.limitations)


def test_a_live_join_that_confirms_offline_is_used_and_said_to_be_live() -> None:
    result = _corner().assemble(_corner().live_join())

    second = result.pieces[1]
    assert second["status"] == JOINED_LIVE, second["statement"]
    assert "confirmed offline" in str(second["live_join"])
    rotation, translation = _corner().worst(result)
    assert rotation < 1.0 and translation < 3.0


def test_a_live_join_in_the_wrong_place_is_not_used_and_the_piece_is_searched_offline() -> None:
    wrong = Rigid.of(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 15.0))
    result = _corner().assemble(_corner().live_join(wrong))

    second = result.pieces[1]
    assert second["status"] == JOINED_OFFLINE, second["statement"]
    assert "NOT confirmed offline" in str(second["live_join"])
    rotation, translation = _corner().worst(result)
    assert rotation < 1.0 and translation < 3.0


def test_a_refinement_that_cannot_be_used_leaves_the_searched_placement_never_a_live_join(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A placement the search accepted stands without its refinement; a live join does not."""

    def not_converging(
        registered: object,
        frames: Sequence[int],
        initial: Rigid,
        assembly: object,
        clouds: object,
        *,
        backend: str,
    ) -> pieces_module._Refined:
        return pieces_module._Refined(
            None, {"frames": len(frames)}, "it used all 200 iterations and was still moving"
        )

    monkeypatch.setattr(pieces_module, "_refine", not_converging)
    result = _corner().assemble(_corner().live_join())

    second = result.pieces[1]
    assert second["status"] == JOINED_OFFLINE, second["statement"]
    assert "NOT confirmed offline" in str(second["live_join"])
    assert "still moving" in str(second["live_join"])
    assert cast(dict[str, object], second["refinement"])["used"] is False
    rotation, translation = _corner().worst(result)
    assert rotation < 1.0 and translation < 3.0


def test_live_joins_set_aside_are_compared_with_what_the_evidence_alone_did() -> None:
    result = _corner().assemble(_corner().live_join(), use_live_joins=False)

    second = result.pieces[1]
    assert second["status"] == JOINED_OFFLINE
    comparison = cast(dict[str, object] | None, second["live_comparison"])
    assert comparison is not None and comparison["agree"] is True
    assert "set aside" in str(second["live_join"])


@pytest.mark.parametrize(
    "scene",
    [
        pytest.param(
            lambda: _Scene(
                TARGET,
                first=(-105.0, -75.0),
                first_elevation=35.0,
                azimuth=150.0,
                elevation=18.0,
                wobble=3.0,
            ),
            id="near-symmetric-never-seen-side",
        ),
        pytest.param(
            lambda: _Scene(
                PLAIN_BOX,
                first=(-100.0, -80.0),
                first_elevation=30.0,
                azimuth=60.0,
                elevation=10.0,
            ),
            id="plain-box-new-side",
        ),
    ],
)
def test_a_piece_the_evidence_cannot_place_is_left_out_with_its_reason(
    scene: Callable[[], _Scene],
) -> None:
    result = scene().assemble()

    second = result.pieces[1]
    assert second["status"] == LEFT_OUT, second["statement"]
    assert second["reason"]
    assert result.positions and all(position < 24 for position in result.positions)
    # Every frame of the piece is among the dropped: those its own registration
    # could not place say so, and the rest that their piece was left out.
    left = [item for item in result.dropped if item.frame >= 24]
    assert [item.frame for item in left] == list(range(24, 48))
    assert PIECE_LEFT_OUT_TYPE in {item.failure_type for item in left}


def test_a_piece_with_too_few_frames_is_left_out_before_anything_is_searched() -> None:
    scene = _corner()
    pieces = [
        PieceInput(1, None, "capture", tuple(range(24))),
        PieceInput(2, "segment-0001", "resume", tuple(range(24, 24 + MIN_PIECE_FRAMES - 1))),
    ]

    result = assemble(
        pieces,
        scene.clouds[: 24 + MIN_PIECE_FRAMES - 1],
        list(range(24 + MIN_PIECE_FRAMES - 1)),
        backend="scipy",
        register=tracked,
    )

    second = result.pieces[1]
    assert second["status"] == LEFT_OUT
    assert f"under the {MIN_PIECE_FRAMES}" in str(second["reason"])
    assert second["placed"] == 0
