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
from dataclasses import replace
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
    Register,
    assemble,
)
from scanner3d.pipeline import DroppedFrame, PipelineNotAllowed, SweepReconstruction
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


# A stage that raises is a piece that cannot be placed (2026-10-15, review item 6): left out
# with the reason, and the other pieces carry on. The geometry is not what these test, so the
# pieces are tiny clouds registered at the identity and the stages under test are stood in for.


def in_place(
    clouds: Sequence[Sequence[Point]], _report: Callable[[str], None]
) -> SweepReconstruction:
    """Every frame placed at the identity: a registration that costs nothing."""
    return SweepReconstruction(
        poses=(Rigid.identity(),) * len(clouds),
        frames=len(clouds),
        revisits_found=0,
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=False,
        limitations=(),
        placed=tuple(range(len(clouds))),
    )


def raises(
    clouds: Sequence[Sequence[Point]], _report: Callable[[str], None]
) -> SweepReconstruction:
    raise ValueError("the registration went wrong")


def lopsided(
    clouds: Sequence[Sequence[Point]], report: Callable[[str], None]
) -> SweepReconstruction:
    """A registration that places one pose fewer than the frames it names."""
    done = in_place(clouds, report)
    return replace(done, poses=done.poses[:-1])


def in_turn(*registrars: Register) -> Register:
    """Each piece registered by the next of ``registrars``, the first piece by the first."""
    turns = iter(registrars)
    return lambda clouds, report: next(turns)(clouds, report)


def two_pieces(
    register: Register,
    *,
    sizes: tuple[int, int] = (24, 24),
    join: PieceJoin | None = None,
    **kwargs: object,
) -> SweepReconstruction:
    """Two pieces of tiny clouds, the second recorded as joined by ``join``."""
    first, second = sizes
    clouds = [[(float(k), 0.0, 100.0)] for k in range(first + second)]
    pieces = [
        PieceInput(1, None, "capture", tuple(range(first))),
        PieceInput(2, "segment-0001", "resume", tuple(range(first, first + second)), join),
    ]
    return assemble(
        pieces,
        clouds,
        list(range(first + second)),
        backend="scipy",
        register=register,
        **kwargs,  # type: ignore[arg-type]
    )


def blows_up(*_args: object, **_kwargs: object) -> object:
    raise RuntimeError("the stage blew up")


def finds_the_identity(
    _registered: object,
    frames: Sequence[int],
    _assembly: object,
    _clouds: object,
    *,
    backend: str,
) -> tuple[pieces_module._Placement, None]:
    """A search that places whatever it is handed where it already is."""
    return pieces_module._Placement(Rigid.identity(), None, tuple(frames)), None


def accepted_everywhere(monkeypatch: pytest.MonkeyPatch) -> None:
    """Every frame lands on the assembly, every search finds the identity, every fit holds."""
    refined = pieces_module._Refined(Rigid.identity(), {"frames": 0}, "")
    monkeypatch.setattr(
        pieces_module, "_landing", lambda registered, *_rest: (list(registered.positions), 1.0)
    )
    monkeypatch.setattr(pieces_module, "_search", finds_the_identity)
    monkeypatch.setattr(pieces_module, "_refine", lambda *_args, **_kwargs: refined)


@pytest.mark.parametrize(
    ("breaks", "reason"),
    [
        pytest.param(raises, "ValueError: the registration went wrong", id="raises"),
        pytest.param(lopsided, "ValueError: 23 poses for 24 placed frames", id="lopsided"),
    ],
)
def test_a_piece_whose_registration_goes_wrong_is_left_out_and_the_others_are_kept(
    breaks: Register, reason: str
) -> None:
    result = two_pieces(in_turn(in_place, breaks))

    anchor, second = result.pieces
    assert anchor["status"] == ANCHOR
    assert second["status"] == LEFT_OUT and second["placed"] == 0
    assert second["reason"] == f"registration failed: {reason}"
    assert result.positions == tuple(range(24))
    left = [item for item in result.dropped if item.frame >= 24]
    assert [item.frame for item in left] == list(range(24, 48))
    assert {item.failure_type for item in left} == {PIECE_LEFT_OUT_TYPE}
    assert all(f"registration failed: {reason}" in item.message for item in left)


def test_when_the_largest_piece_cannot_be_registered_the_next_piece_is_the_anchor() -> None:
    result = two_pieces(in_turn(raises, in_place), sizes=(24, 16))

    first, second = result.pieces
    assert first["status"] == LEFT_OUT and "ValueError" in str(first["reason"])
    assert second["status"] == ANCHOR
    assert result.positions == tuple(range(24, 40))


def test_a_capture_none_of_whose_pieces_registers_is_refused_as_before() -> None:
    with pytest.raises(PipelineNotAllowed, match="not one piece of this capture") as refused:
        two_pieces(in_turn(raises, raises))

    assert str(refused.value).count("registration failed: ValueError") == 2


@pytest.mark.parametrize(
    ("stage", "name"),
    [("search", "_search"), ("confirmation", "_confirm"), ("join", "_join")],
)
def test_a_stage_that_raises_leaves_its_piece_out_naming_the_stage(
    monkeypatch: pytest.MonkeyPatch, stage: str, name: str
) -> None:
    monkeypatch.setattr(pieces_module, "_search", finds_the_identity)
    monkeypatch.setattr(pieces_module, name, blows_up)

    result = two_pieces(in_place)

    anchor, second = result.pieces
    assert anchor["status"] == ANCHOR
    assert second["status"] == LEFT_OUT
    assert second["reason"] == f"{stage} failed: RuntimeError: the stage blew up"
    assert result.positions == tuple(range(24))


def fails_for_the_halves(
    registered: pieces_module._Registered,
    frames: Sequence[int],
    *rest: object,
    backend: str,
) -> tuple[pieces_module._Placement, None]:
    """A search that finds the whole piece and raises for either half of it."""
    if len(frames) < len(registered.positions):
        raise RuntimeError("the stage blew up")
    return finds_the_identity(registered, frames, *rest, backend=backend)


@pytest.mark.parametrize(
    ("stage", "name", "stub"),
    [
        pytest.param("half-split check", "_search", fails_for_the_halves, id="half-split-check"),
        pytest.param("surface motion", "_surface_motion", blows_up, id="surface-motion"),
    ],
)
def test_a_half_that_cannot_be_placed_or_compared_leaves_its_piece_out_naming_the_stage(
    monkeypatch: pytest.MonkeyPatch, stage: str, name: str, stub: Callable[..., object]
) -> None:
    accepted_everywhere(monkeypatch)
    monkeypatch.setattr(pieces_module, name, stub)

    result = two_pieces(in_place)

    second = result.pieces[1]
    assert second["status"] == LEFT_OUT
    assert second["reason"] == f"{stage} failed: RuntimeError: the stage blew up"
    halves = cast(list[dict[str, object]], second["halves"])
    assert [half["accepted"] for half in halves] == [False, False]
    assert result.positions == tuple(range(24))


def test_a_live_join_whose_check_raises_is_not_used_and_the_piece_is_searched_offline(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    accepted_everywhere(monkeypatch)
    confirm = pieces_module._confirm

    def confirm_unless_live(*args: object, searched: bool = True, **kwargs: object) -> object:
        if not searched:
            raise RuntimeError("the stage blew up")
        return confirm(*args, searched=searched, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(pieces_module, "_confirm", confirm_unless_live)
    join = PieceJoin(
        kind="live-join",
        reference_index=23,
        anchor_index=24,
        transform=Rigid.identity(),
        evidence={"accepted": True},
        limitations=(),
        source="segment-0001/join.json",
    )

    result = two_pieces(in_place, join=join)

    second = result.pieces[1]
    assert second["status"] == JOINED_OFFLINE, second["statement"]
    assert "NOT confirmed offline: confirmation failed: RuntimeError" in str(second["live_join"])


def test_a_joint_refinement_that_raises_leaves_the_joined_poses_and_says_why(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    accepted_everywhere(monkeypatch)
    monkeypatch.setattr("scanner3d.joint_refinement.refine_poses", blows_up)

    result = two_pieces(in_place)

    assert [piece["status"] for piece in result.pieces] == [ANCHOR, JOINED_OFFLINE]
    assert result.positions == tuple(range(48))
    assert all(pose == Rigid.identity() for pose in result.poses)
    refinement = result.joint_refinement
    assert refinement is not None and not refinement.ran and not refinement.adopted
    assert refinement.reason == "joint refinement failed: RuntimeError: the stage blew up"
    assert refinement.statement() in result.limitations


def test_what_the_progress_callback_raises_stops_the_run_and_is_no_pieces_failure() -> None:
    class Stopped(Exception):
        """What the window's Stop raises from its progress callback."""

    def talkative(
        clouds: Sequence[Sequence[Point]], report: Callable[[str], None]
    ) -> SweepReconstruction:
        report("working")
        return in_place(clouds, report)

    def stop(message: str) -> None:
        if message.startswith("  piece 1: "):
            raise Stopped

    with pytest.raises(Stopped):
        two_pieces(talkative, on_progress=stop)
