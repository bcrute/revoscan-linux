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
from scanner3d.geometry import Point, Rigid, rotation_about_axis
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


# -- pieces that are turns of the turntable (since 2026-11-13) -------------------------------------
#
# A part scanned on the turntable, turned over at Pause and scanned again is two
# pieces, each a turn. The model and the geometry are tested where they live;
# what is tested here is what the join does with a piece the model registered.

SPINDLE = rotation_about_axis((0.1, 1.0, 0.05), math.radians(7.0), through=(4.0, 0.0, 170.0))
CARRIED = rotation_about_axis((1.0, 0.2, 0.0), math.radians(170.0), through=(0.0, 3.0, 165.0))


def _a_turn(count: int) -> SweepReconstruction:
    """``count`` frames placed by one axis and one rate, as the turntable model places them."""
    poses = [Rigid.identity()]
    for _ in range(count - 1):
        poses.append(SPINDLE.compose(poses[-1]))
    return replace(
        in_place([()] * count, lambda _message: None),
        poses=tuple(poses),
        limitations=("One axis and one rate.",),
    )


def _turns(*taken: bool) -> Callable[..., SweepReconstruction | None]:
    """A stand-in for the model: each piece in turn is taken as a turn, or is not one."""
    answers = iter(taken)

    def as_a_turn(
        piece: PieceInput, own: Sequence[object], _frames: object, **_kwargs: object
    ) -> SweepReconstruction | None:
        return _a_turn(len(own)) if next(answers) else None

    return as_a_turn


def _found_at(
    placement: Rigid, seen: list[tuple[int, int]]
) -> Callable[..., tuple[pieces_module._Placement, None]]:
    """A search that finds ``placement`` and notes how many frames it was handed."""

    def search(
        registered: pieces_module._Registered,
        frames: Sequence[int],
        *_rest: object,
        backend: str,
    ) -> tuple[pieces_module._Placement, None]:
        seen.append((registered.piece.number, len(registered.positions)))
        return pieces_module._Placement(placement, None, tuple(frames)), None

    return search


def _with_turns(
    monkeypatch: pytest.MonkeyPatch,
    *taken: bool,
    seen: list[tuple[int, int]] | None = None,
    **kwargs: object,
) -> SweepReconstruction:
    """Two pieces of 24 frames joined on at most 8 and 6, the model standing in as ``taken``."""
    accepted_everywhere(monkeypatch)
    monkeypatch.setattr(pieces_module, "JOIN_ANCHOR_FRAMES", 8)
    monkeypatch.setattr(pieces_module, "JOIN_PIECE_FRAMES", 6)
    monkeypatch.setattr(pieces_module, "_as_a_turn", _turns(*taken))
    monkeypatch.setattr(pieces_module, "_search", _found_at(CARRIED, [] if seen is None else seen))
    monkeypatch.setattr(
        pieces_module, "_refine", lambda *_a, **_k: pieces_module._Refined(CARRIED, {}, "")
    )
    monkeypatch.setattr(pieces_module, "reconstruct_sweep", lambda own, **_k: _a_turn(len(own)))
    monkeypatch.setattr("scanner3d.joint_refinement.refine_poses", blows_up)
    clouds = [[(float(k), 0.0, 100.0)] for k in range(48)]
    pieces = [
        PieceInput(1, None, "capture", tuple(range(24))),
        PieceInput(
            2,
            "segment-0001",
            "resume",
            tuple(range(24, 48)),
            cast(PieceJoin | None, kwargs.get("join")),
        ),
    ]
    return assemble(
        pieces,
        clouds,
        list(range(48)),
        backend="scipy",
        turntable=pieces_module.TurntableFrames(raws=[b""] * 48, depth_scale=1.0),
    )


def _apart(first: Rigid, second: Rigid) -> float:
    """How far two poses are from each other: the larger of mm and of rotation in milliradians."""
    off = first.inverse().compose(second)
    return max(off.translation_magnitude, 1000.0 * off.rotation_angle)


def test_every_frame_of_a_turn_joined_on_a_thinned_copy_carries_the_one_motion_found(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    seen: list[tuple[int, int]] = []

    result = _with_turns(monkeypatch, True, True, seen=seen)

    anchor, second = result.pieces
    assert anchor["status"] == ANCHOR and second["status"] == JOINED_OFFLINE, second["statement"]
    # Joined on the copies: 8 of the anchor's frames and 6 of the other's.
    assert anchor["joined_on_frames"] == 8 and second["joined_on_frames"] == 6
    assert seen and {frames for _number, frames in seen} == {6}
    # Every frame of both is in the result, and the second's carry the one motion.
    assert result.positions == tuple(range(48))
    assert anchor["placed"] == 24 and second["placed"] == 24
    own = _a_turn(24).poses
    for position, pose in zip(result.positions, result.poses, strict=True):
        expected = own[position] if position < 24 else CARRIED.compose(own[position - 24])
        assert _apart(expected, pose) < 1e-9, position
    assert "joined on 6 of them" in str(second["statement"])
    assert any("joined on 6 of its 24 placed frames" in line for line in result.limitations)


def test_a_piece_the_model_takes_and_one_it_does_not_are_each_recorded_as_they_were_registered(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    seen: list[tuple[int, int]] = []

    result = _with_turns(monkeypatch, True, False, seen=seen)

    anchor, second = result.pieces
    assert anchor["registration"] == pieces_module.BY_TURNTABLE
    assert second["registration"] == pieces_module.BY_FRAMES
    assert "as a turn of the turntable" in str(anchor["statement"])
    assert "turntable" not in str(second["statement"])
    # The one registered frame by frame is joined on every frame of it, as it always was.
    assert second["joined_on_frames"] is None and anchor["joined_on_frames"] == 8
    assert {frames for number, frames in seen if number == 2} == {24}
    assert result.positions == tuple(range(48))


def test_nothing_is_refined_across_a_join_that_holds_a_turn_and_the_record_says_why(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # The refinement is stood in for by one that raises: it is not called at all.
    result = _with_turns(monkeypatch, True, False)

    refinement = result.joint_refinement
    assert refinement is not None and not refinement.ran and not refinement.adopted
    assert "registered as turns of the turntable" in refinement.reason
    assert "failed" not in refinement.reason
    assert refinement.statement() in result.limitations


def test_pieces_the_model_does_not_take_come_out_exactly_as_without_the_attempt(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    accepted_everywhere(monkeypatch)
    monkeypatch.setattr(pieces_module, "JOIN_ANCHOR_FRAMES", 8)
    monkeypatch.setattr(pieces_module, "JOIN_PIECE_FRAMES", 6)
    monkeypatch.setattr(pieces_module, "reconstruct_sweep", lambda own, **_k: _a_turn(len(own)))
    monkeypatch.setattr(pieces_module, "_search", _found_at(CARRIED, []))
    clouds = [[(float(k), 0.0, 100.0)] for k in range(48)]
    pieces = [
        PieceInput(1, None, "capture", tuple(range(24))),
        PieceInput(2, "segment-0001", "resume", tuple(range(24, 48))),
    ]

    def run(**kwargs: object) -> SweepReconstruction:
        return assemble(
            pieces,
            clouds,
            list(range(48)),
            backend="scipy",
            joint_refinement=False,
            **kwargs,  # type: ignore[arg-type]
        )

    without = run()
    monkeypatch.setattr(pieces_module, "_as_a_turn", _turns(False, False))
    attempted = run(turntable=pieces_module.TurntableFrames(raws=[b""] * 48, depth_scale=1.0))

    assert attempted.poses == without.poses and attempted.positions == without.positions
    assert attempted.pieces == without.pieces
    assert attempted.limitations == without.limitations
    assert [piece["registration"] for piece in attempted.pieces] == [pieces_module.BY_FRAMES] * 2
    assert [piece["joined_on_frames"] for piece in attempted.pieces] == [None, None]


def test_a_live_join_between_frames_the_thinned_copies_do_not_hold_is_not_consulted(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    join = PieceJoin(
        kind="live-join",
        reference_index=23,
        anchor_index=24,
        transform=Rigid.identity(),
        evidence={"accepted": True},
        limitations=(),
        source="segment-0001/join.json",
    )

    result = _with_turns(monkeypatch, True, True, join=join)

    second = result.pieces[1]
    assert second["status"] == JOINED_OFFLINE, second["statement"]
    assert "thinned copies" in str(second["live_join"])
    assert "not consulted" in str(second["live_join"])


def test_a_turn_is_offered_its_own_frames_and_times_from_its_first(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    handed: dict[str, object] = {}

    class _Model:
        def statement(self) -> str:
            return "one axis, one rate"

        def as_reconstruction(self) -> SweepReconstruction:
            return _a_turn(3)

    def model(own: Sequence[object], **kwargs: object) -> _Model:
        handed.update(kwargs, clouds=len(own))
        return _Model()

    monkeypatch.setattr("scanner3d.turntable.register_turntable", model)
    said: list[str] = []
    frames = pieces_module.TurntableFrames(
        raws=[b"a", b"b", b"c", b"d", b"e"], depth_scale=0.25, times=[0.0, 0.1, 5.0, 5.1, 5.3]
    )
    piece = PieceInput(2, "segment-0001", "resume", (2, 3, 4))

    result = pieces_module._as_a_turn(
        piece, [(), (), ()], frames, backend="scipy", progress=said.append
    )

    assert result is not None and len(result.poses) == 3
    assert handed["raws"] == [b"c", b"d", b"e"] and handed["depth_scale"] == 0.25
    assert handed["times"] == pytest.approx([0.0, 0.1, 0.3])
    assert handed["clouds"] == 3 and handed["backend"] == "scipy"
    assert said == ["one axis, one rate"]


@pytest.mark.parametrize(
    ("error", "said"),
    [
        pytest.param("TurntableNotDetected", "registering frame by frame: ", id="not-a-turn"),
        pytest.param("TurntableUnusable", "the turntable model was refused: ", id="refused"),
        pytest.param("RuntimeError", "the turntable attempt failed: RuntimeError: ", id="fails"),
    ],
)
def test_a_piece_that_is_no_turn_or_whose_model_is_refused_is_registered_frame_by_frame(
    monkeypatch: pytest.MonkeyPatch, error: str, said: str
) -> None:
    import scanner3d.turntable as turntable_module

    def refuses(*_args: object, **_kwargs: object) -> object:
        raise getattr(turntable_module, error, RuntimeError)("the frames do not repeat")

    monkeypatch.setattr(turntable_module, "register_turntable", refuses)
    heard: list[str] = []

    result = pieces_module._as_a_turn(
        PieceInput(1, None, "capture", (0, 1)),
        [(), ()],
        pieces_module.TurntableFrames(raws=[b"", b""], depth_scale=1.0),
        backend="scipy",
        progress=heard.append,
    )

    assert result is None
    assert len(heard) == 1 and said in heard[0] and "the frames do not repeat" in heard[0]


def test_a_piece_registered_frame_by_frame_is_never_thinned_however_long() -> None:
    whole = _frames_in_place(1000)

    assert pieces_module._join_view(whole, 192) is whole


def test_a_thinned_copy_keeps_the_first_frame_and_stays_inside_the_limit() -> None:
    whole = replace(_frames_in_place(2300), how=pieces_module.BY_TURNTABLE)

    view = pieces_module._join_view(whole, pieces_module.JOIN_ANCHOR_FRAMES)

    assert view.thinned and view.positions[0] == 0
    assert view.positions == list(range(0, 2300, 6)) and len(view.positions) == 384
    assert len(pieces_module._join_view(replace(whole), 192).positions) == 192
    # A turn short enough is joined on every frame of it.
    short = replace(_frames_in_place(192), how=pieces_module.BY_TURNTABLE)
    assert pieces_module._join_view(short, 192) is short


def test_a_thinned_piece_whose_frames_did_not_move_as_one_is_an_error() -> None:
    whole = replace(
        _frames_in_place(10),
        how=pieces_module.BY_TURNTABLE,
        poses=list(_a_turn(10).poses),
    )
    assembly = pieces_module._Assembly()
    moved = [CARRIED.compose(whole.poses[k]) for k in (0, 5)]
    assembly.add(2, [0, 5], moved, thinned=True)

    assert _apart(pieces_module._one_motion(whole, assembly), CARRIED) < 1e-9

    x, y, z = CARRIED.translation
    shifted = Rigid.of(CARRIED.rotation, (x + 0.5, y, z))
    assembly.add(2, [5], [shifted.compose(whole.poses[5])])
    with pytest.raises(ValueError, match="one piece moved as one cannot"):
        pieces_module._one_motion(whole, assembly)


# -- several distinct placements: the choice is the whole set of frames' (since 2026-11-12) --------
#
# The truck bed scanned upright and again turned over (2026-11-12): its ends are
# out of the picture and look alike, so windows of the second scan were accepted
# both the right way round and end for end, and the single best window was an
# end-for-end one. The search is stood in for here, window by window, so that
# what is tested is the choice and nothing else.


class _NoAssembly:
    """An assembly whose reference and model nobody reads: the search is a stand-in."""

    def reference(self, _clouds: object) -> tuple[Point, ...]:
        return ()

    def model(self, _clouds: object, _backend: str) -> None:
        return None


def _frames_in_place(count: int) -> pieces_module._Registered:
    """A piece of ``count`` placed frames, each where it is."""
    positions = list(range(count))
    return pieces_module._Registered(
        PieceInput(2, None, "the second scan", tuple(positions)),
        positions,
        [Rigid.identity()] * count,
        cast(SweepReconstruction, None),
    )


END_FOR_END = Rigid.of(((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)), (10.0, 0.0, 300.0))


def _windows_found_at(
    monkeypatch: pytest.MonkeyPatch, found: dict[int, tuple[Rigid, float, float]]
) -> list[tuple[int, ...]]:
    """Each window, known by its first frame, accepted at a placement with an overlap and residual.

    Returns the list the stand-in refinement's calls are written to: the frames of each.
    """

    def relocalize(window: Sequence[Sequence[Point]], *_rest: object, **_kwargs: object) -> object:
        bridge, overlap, rmse = found[int(window[0][0][0])]
        return _Accepted(True, bridge, _Evidence(overlap, rmse))

    asked: list[tuple[int, ...]] = []
    monkeypatch.setattr(pieces_module, "relocalize", relocalize)
    monkeypatch.setattr(
        pieces_module, "_landing", lambda registered, *_rest: (list(registered.positions), 1.0)
    )
    return asked


class _Evidence:
    def __init__(self, overlap: float, rmse: float) -> None:
        self.overlap = overlap
        self.rmse = rmse


class _Accepted:
    def __init__(self, accepted: bool, bridge: Rigid, best: object) -> None:
        self.accepted = accepted
        self.bridge = bridge
        self.best = best


def _search_sixteen(
    frames: Sequence[int] | None = None, *, of: int = 16
) -> pieces_module._Placement:
    """Search a piece of sixteen frames (three windows of eight), or ``frames`` of one ``of``."""
    registered = _frames_in_place(of)
    clouds = [((float(position), 0.0, 0.0),) for position in range(of)]
    found, refused = pieces_module._search(
        registered,
        registered.positions if frames is None else frames,
        cast(pieces_module._Assembly, _NoAssembly()),
        clouds,
        backend="scipy",
    )
    assert found is not None and refused is None
    return found


def _fits(
    asked: list[tuple[int, ...]], figures: Callable[[Rigid], tuple[float, float, bool]]
) -> Callable[..., pieces_module._Refined]:
    """A refinement that leaves a placement where it is and reads what ``figures`` says of it."""

    def refine(
        _registered: object, frames: Sequence[int], initial: Rigid, *_rest: object, **_kw: object
    ) -> pieces_module._Refined:
        asked.append(tuple(frames))
        overlap, rmse, cleared = figures(initial)
        record = {"frames": len(frames), "overlap": overlap, "rmse": rmse}
        return pieces_module._Refined(
            initial if cleared else None, record, "" if cleared else "over the gate"
        )

    return refine


def _is_end_for_end(placement: Rigid) -> bool:
    return placement.rotation[0][0] < 0.0


def test_of_two_distinct_placements_the_one_the_frames_together_fit_better_is_taken(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # The best single window is the end-for-end one, as it was on the bed.
    asked = _windows_found_at(
        monkeypatch,
        {
            0: (END_FOR_END, 0.59, 0.50),
            4: (Rigid.identity(), 0.52, 0.45),
            8: (Rigid.of(Rigid.identity().rotation, (0.2, 0.0, 0.0)), 0.50, 0.45),
        },
    )
    monkeypatch.setattr(
        pieces_module,
        "_refine",
        _fits(asked, lambda p: (0.45, 1.84, True) if _is_end_for_end(p) else (0.53, 0.69, True)),
    )

    found = _search_sixteen()

    assert found.transform == Rigid.identity()
    assert found.positions == tuple(range(4, 12))
    # Two distinct placements, each refined once over the frames that land under it.
    assert asked == [tuple(range(16)), tuple(range(16))]
    assert [entry["taken"] for entry in found.candidates] == [False, True]
    assert [entry["window_positions"][0] for entry in found.candidates] == [0, 4]  # type: ignore[index]
    assert found.refined is not None and found.refined.record["rmse"] == 0.69
    # The refinement is handed on for exactly the frames it ran over, and no others.
    assert pieces_module._refined_already(found, range(16)) is found.refined
    assert pieces_module._refined_already(found, range(8)) is None
    words = pieces_module._chosen_words(found)
    assert "2 distinct placements" in words
    assert "taken: residual 0.690, overlap 0.53" in words


def test_with_one_distinct_placement_the_best_window_stands_and_nothing_more_is_fitted(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    nudged = Rigid.of(Rigid.identity().rotation, (0.3, 0.0, 0.0))
    _windows_found_at(
        monkeypatch,
        {
            0: (Rigid.identity(), 0.50, 0.45),
            4: (nudged, 0.52, 0.45),
            8: (Rigid.identity(), 0.52, 0.45),
        },
    )
    monkeypatch.setattr(pieces_module, "_refine", blows_up)

    found = _search_sixteen()

    # Most overlap, then least residual, and of two that tie the earlier: as before the choice.
    assert found.transform == nudged
    assert found.positions == tuple(range(4, 12))
    assert found.candidates == () and found.refined is None


def test_where_no_candidate_clears_its_gates_the_searchs_first_stands(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    asked = _windows_found_at(
        monkeypatch,
        {
            0: (END_FOR_END, 0.59, 0.50),
            4: (Rigid.identity(), 0.52, 0.45),
            8: (Rigid.identity(), 0.50, 0.45),
        },
    )
    monkeypatch.setattr(pieces_module, "_refine", _fits(asked, lambda _p: (0.30, 3.0, False)))

    found = _search_sixteen()

    assert found.transform == END_FOR_END
    assert [entry["cleared"] for entry in found.candidates] == [False, False]
    assert [entry["taken"] for entry in found.candidates] == [True, False]


def test_a_refused_candidate_does_not_win_on_overlap(monkeypatch: pytest.MonkeyPatch) -> None:
    asked = _windows_found_at(
        monkeypatch,
        {
            0: (END_FOR_END, 0.59, 0.50),
            4: (Rigid.identity(), 0.52, 0.45),
            8: (Rigid.identity(), 0.50, 0.45),
        },
    )
    monkeypatch.setattr(
        pieces_module,
        "_refine",
        _fits(asked, lambda p: (0.80, 2.9, False) if _is_end_for_end(p) else (0.40, 0.7, True)),
    )

    assert _search_sixteen().transform == Rigid.identity()


def test_a_half_is_chosen_over_its_own_frames(monkeypatch: pytest.MonkeyPatch) -> None:
    asked = _windows_found_at(
        monkeypatch,
        {
            0: (END_FOR_END, 0.59, 0.50),
            8: (Rigid.identity(), 0.52, 0.45),
            16: (Rigid.identity(), 0.50, 0.45),
        },
    )
    monkeypatch.setattr(
        pieces_module, "_landing", lambda *_args: pytest.fail("a half's frames are its own")
    )
    monkeypatch.setattr(
        pieces_module,
        "_refine",
        _fits(asked, lambda p: (0.45, 1.84, True) if _is_end_for_end(p) else (0.53, 0.69, True)),
    )
    half = list(range(0, 32, 2))  # sixteen frames: windows that begin at frames 0, 8 and 16

    found = _search_sixteen(half, of=32)

    assert found.transform == Rigid.identity()
    assert asked == [tuple(half), tuple(half)]
    assert pieces_module._refined_already(found, half) is found.refined


def test_more_distinct_placements_than_are_weighed_are_still_recorded(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(pieces_module, "MAX_CANDIDATES", 1)
    asked = _windows_found_at(
        monkeypatch,
        {
            0: (END_FOR_END, 0.59, 0.50),
            4: (Rigid.identity(), 0.52, 0.45),
            8: (Rigid.identity(), 0.50, 0.45),
        },
    )
    monkeypatch.setattr(pieces_module, "_refine", _fits(asked, lambda _p: (0.45, 1.84, True)))

    found = _search_sixteen()

    assert found.transform == END_FOR_END and len(asked) == 1
    assert [entry.get("weighed", True) for entry in found.candidates] == [True, False]


# -- the placement from surfaces that face the same way (since 2026-11-12) ------------------------
#
# A tray of sheet a millimetre thick: a floor, and four outer walls that lean
# outward. One piece saw it from above (the floor's top face), the other,
# turned over, from below (its underside); both saw the walls from outside.
# Nearest points pull the underside onto the top face; the walls say where the
# piece is.

SHEET_MM = 1.0
LEAN = math.radians(20.0)
#: The piece's own coordinates are the tray's moved by this; its true placement undoes it.
TRAY_MOVED = rotation_about_axis((0.3, 1.0, 0.2), math.radians(25.0), through=(5.0, -3.0, 2.0))


def _tray_frame(
    side: int, above: bool, rng: np.random.Generator, noise: float = 0.03
) -> tuple[np.ndarray, np.ndarray]:
    """One view of the tray from outside wall ``side``: its points, and where the camera stood."""
    count = 4000
    u, v = rng.uniform(-40.0, 40.0, count), rng.uniform(-30.0, 30.0, count)
    floor = np.column_stack([u, v, np.full(count, 0.0 if above else -SHEET_MM)])
    floor[:, 2] += rng.normal(0.0, noise, count)
    along, up = rng.uniform(-30.0, 30.0, count), rng.uniform(0.0, 25.0, count)
    out = 40.0 + up * math.tan(LEAN) + rng.normal(0.0, noise, count)
    quarter = side * math.pi / 2.0
    spin = np.array(
        [
            [math.cos(quarter), -math.sin(quarter), 0.0],
            [math.sin(quarter), math.cos(quarter), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    wall = np.column_stack([out, along, up - SHEET_MM]) @ spin.T
    camera = np.array([150.0, 0.0, 120.0 if above else -120.0]) @ spin.T
    return np.concatenate([floor, wall]), camera


def _tray(
    start: Rigid,
) -> tuple[pieces_module._Registered, pieces_module._Assembly, list[tuple[Point, ...]], Rigid]:
    """The tray as an assembly (seen from above) and a piece (from below) that starts at ``start``.

    The piece's own coordinates are the tray's moved by a known motion, so the
    true placement is that motion undone; it is returned last.
    """
    rng = np.random.default_rng(20261112)
    own = TRAY_MOVED
    clouds: list[tuple[Point, ...]] = []
    assembly = pieces_module._Assembly()
    poses: list[Rigid] = []
    for side in range(4):
        points, camera = _tray_frame(side, True, rng)
        clouds.append(tuple(map(tuple, points - camera)))
        poses.append(Rigid.of(Rigid.identity().rotation, tuple(camera)))
    assembly.add(1, range(4), poses)
    piece_poses: list[Rigid] = []
    for side in range(4):
        points, camera = _tray_frame(side, False, rng)
        clouds.append(tuple(map(tuple, points - camera)))
        piece_poses.append(own.compose(Rigid.of(Rigid.identity().rotation, tuple(camera))))
    registered = pieces_module._Registered(
        PieceInput(2, None, "turned over", tuple(range(4, 8))),
        list(range(4, 8)),
        piece_poses,
        cast(SweepReconstruction, None),
    )
    return registered, assembly, clouds, start.compose(own.inverse())


#: The underside lifted onto the top face, and a little tilted: where nearest points leave it.
GLUED = rotation_about_axis((1.0, 0.0, 0.0), math.radians(0.2)).compose(
    Rigid.of(Rigid.identity().rotation, (0.0, 0.0, SHEET_MM))
)


def _off_the_truth(
    registered: pieces_module._Registered,
    clouds: Sequence[Sequence[Point]],
    placement: Rigid,
) -> float:
    """How far, RMS, ``placement`` puts the piece's surface from where the truth puts it."""
    surface = pieces_module._surface(registered, clouds)
    return pieces_module._surface_motion(surface, TRAY_MOVED.inverse(), placement)[0]


def test_a_sheet_seen_from_both_sides_is_placed_by_the_walls_both_saw() -> None:
    registered, assembly, clouds, glued = _tray(GLUED)
    assert _off_the_truth(registered, clouds, glued) > 0.9

    placed, record = pieces_module._facing_fit(
        registered, registered.positions, glued, assembly, clouds
    )

    assert record["used"] is True and record["ended"] == "settled"
    assert _off_the_truth(registered, clouds, placed) < 0.1
    assert record["undetermined_directions"] == 0
    # The walls are a share of the piece; the floor's underside has no partner that faces its way.
    assert 0.3 < cast(float, record["paired_share"]) < 0.7
    assert cast(float, record["moved_surface_rms"]) == pytest.approx(
        _off_the_truth(registered, clouds, glued), abs=0.1
    )


def test_without_the_facing_test_the_two_faces_stay_glued(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, glued = _tray(GLUED)
    monkeypatch.setattr(pieces_module, "FACING_COSINE", -2.0)

    placed, record = pieces_module._facing_fit(
        registered, registered.positions, glued, assembly, clouds
    )

    assert _off_the_truth(registered, clouds, placed) > 0.5
    assert cast(float, record["paired_share"]) > 0.9


def test_too_few_pairs_that_face_the_same_way_leave_the_confirmed_placement(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, glued = _tray(GLUED)
    monkeypatch.setattr(pieces_module, "FACING_MIN_PAIRS", 20_000)

    placed, record = pieces_module._facing_fit(
        registered, registered.positions, glued, assembly, clouds
    )

    assert placed is glued
    assert record["used"] is False
    assert "pairs face the same way, under 20000" in str(record["reason"])


def test_a_fit_that_would_move_the_piece_further_than_its_halves_were_held_to_is_not_used(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, glued = _tray(GLUED)
    monkeypatch.setattr(pieces_module, "HALF_SURFACE_RMS_MM", 0.5)

    placed, record = pieces_module._facing_fit(
        registered, registered.positions, glued, assembly, clouds
    )

    assert placed is glued
    assert record["used"] is False and record["ended"] == "settled"
    assert "over the 0.5 mm its halves were held to" in str(record["reason"])
    # What it would have done is still in the record.
    assert cast(float, record["moved_surface_rms"]) > 0.9


# --- the fit with no way round -------------------------------------------------------------

#: The piece a little off its true placement: where the same-facing fit leaves one.
NUDGED = rotation_about_axis((0.2, 1.0, 0.4), math.radians(0.05)).compose(
    Rigid.of(Rigid.identity().rotation, (0.15, -0.1, 0.1))
)


def _two_sides(
    registered: pieces_module._Registered,
    assembly: pieces_module._Assembly,
    clouds: Sequence[Sequence[Point]],
    start: Rigid,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """The piece's surface under ``start`` and the assembly's, each with its normals."""
    points, normals = pieces_module._seen_surface(clouds, registered.positions, registered.poses)
    turn = np.asarray(start.rotation)
    other_points, other_normals = assembly.seen_surface(clouds)
    return (
        points @ turn.T + np.asarray(start.translation),
        normals @ turn.T,
        other_points,
        other_normals,
    )


def test_the_fit_both_ways_recovers_a_small_motion_of_a_sheet_seen_from_both_sides() -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)
    assert 0.1 < _off_the_truth(registered, clouds, nudged) < 0.4
    points, normals, other_points, other_normals = _two_sides(registered, assembly, clouds, nudged)

    rotation, shift, record = pieces_module._both_ways_fit(
        points, normals, other_points, other_normals
    )

    assert record["ended"] == "settled" and record["undetermined_directions"] == 0
    truth = pieces_module._surface(registered, clouds) @ np.asarray(
        TRAY_MOVED.inverse().rotation
    ).T + np.asarray(TRAY_MOVED.inverse().translation)
    under = pieces_module._surface(registered, clouds) @ np.asarray(nudged.rotation).T
    under = (under + np.asarray(nudged.translation)) @ rotation.T + shift
    assert float(np.sqrt(((under - truth) ** 2).sum(axis=1).mean())) < 0.05
    # The walls pair, both ways; the floor's two faces, a millimetre apart, do not.
    assert 0.3 < cast(int, record["pairs"]) / len(points) < 0.7
    assert 0.3 < cast(int, record["pairs_back"]) / len(other_points) < 0.7


def test_the_fit_both_ways_finds_one_placement_whichever_side_is_called_moving() -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)
    points, normals, other_points, other_normals = _two_sides(registered, assembly, clouds, nudged)

    rotation, shift, _ = pieces_module._both_ways_fit(points, normals, other_points, other_normals)
    back_rotation, back_shift, _ = pieces_module._both_ways_fit(
        other_points, other_normals, points, normals
    )

    one_way = points @ rotation.T + shift
    other_way = (points - back_shift) @ back_rotation
    assert float(np.linalg.norm(one_way - other_way, axis=1).max()) < 0.005


def test_the_fit_both_ways_is_one_placement_where_one_side_holds_surface_the_other_lacks() -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)
    # The assembly saw the tray's rim as well; the piece did not. One side holds more.
    rng = np.random.default_rng(5)
    rim = np.column_stack(
        [rng.uniform(49.0, 53.0, 3000), rng.uniform(-30.0, 30.0, 3000), np.full(3000, 24.0)]
    )
    camera = np.array([150.0, 0.0, 120.0])
    clouds = [*clouds, tuple(map(tuple, rim - camera))]
    assembly.add(3, [8], [Rigid.of(Rigid.identity().rotation, tuple(camera))])
    points, normals, other_points, other_normals = _two_sides(registered, assembly, clouds, nudged)

    rotation, shift, record = pieces_module._both_ways_fit(
        points, normals, other_points, other_normals
    )
    back_rotation, back_shift, _ = pieces_module._both_ways_fit(
        other_points, other_normals, points, normals
    )

    assert record["ended"] == "settled"
    apart = (points @ rotation.T + shift) - (points - back_shift) @ back_rotation
    assert float(np.linalg.norm(apart, axis=1).max()) < 0.005


class _CloudsAsImages:
    """Stands in for the depth images' points: the clouds' surface, and what was asked of it."""

    def __init__(self, clouds: Sequence[Sequence[Point]]) -> None:
        self.clouds = clouds
        self.asked: list[tuple[int, ...]] = []

    def placed(
        self, positions: Sequence[int], poses: Sequence[Rigid]
    ) -> tuple[np.ndarray, np.ndarray]:
        self.asked.append(tuple(positions))
        return pieces_module._seen_surface(self.clouds, positions, poses)


def test_a_joined_piece_is_fitted_both_ways_on_the_clouds_where_no_images_were_handed_over() -> (
    None
):
    registered, assembly, clouds, nudged = _tray(NUDGED)
    confirmed = _tray(GLUED)[3]

    placed, record = pieces_module._join_both_ways(
        registered, registered.positions, confirmed, nudged, assembly, clouds
    )

    assert record["used"] is True and record["points_from"] == "the registration clouds"
    assert _off_the_truth(registered, clouds, placed) < 0.05
    assert cast(float, record["moved_surface_rms"]) == pytest.approx(
        _off_the_truth(registered, clouds, nudged), abs=0.05
    )
    assert cast(float, record["from_confirmed_rms"]) > 0.9
    assert placed.as_dict() == record["transform"]


def test_a_joined_piece_is_fitted_both_ways_on_the_depth_images_points_when_handed_them() -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)
    images = _CloudsAsImages(clouds)
    assembly.images = cast(pieces_module._ImagePoints, images)

    placed, record = pieces_module._join_both_ways(
        registered, registered.positions, nudged, nudged, assembly, clouds
    )

    assert record["used"] is True and record["points_from"] == "the depth images"
    assert sorted(images.asked) == [(0, 1, 2, 3), (4, 5, 6, 7)]
    assert _off_the_truth(registered, clouds, placed) < 0.05


def test_a_fit_both_ways_that_does_not_end_leaves_the_same_facing_fits_placement(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)
    monkeypatch.setattr(pieces_module, "BOTH_WAYS_ROUNDS", 1)

    placed, record = pieces_module._join_both_ways(
        registered, registered.positions, nudged, nudged, assembly, clouds
    )

    assert placed is nudged
    assert record["used"] is False and record["ended"] == "cap"
    assert "still moving after 1 rounds" in str(record["reason"])


def test_a_fit_both_ways_that_would_leave_the_piece_too_far_from_where_it_was_confirmed_is_not_used(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)
    confirmed = _tray(GLUED)[3]
    monkeypatch.setattr(pieces_module, "HALF_SURFACE_RMS_MM", 0.5)

    placed, record = pieces_module._join_both_ways(
        registered, registered.positions, confirmed, nudged, assembly, clouds
    )

    assert placed is nudged
    assert record["used"] is False and record["ended"] == "settled"
    assert "over the 0.5 mm its halves were held to" in str(record["reason"])


def test_a_fit_both_ways_that_raises_leaves_the_same_facing_fits_placement(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, nudged = _tray(NUDGED)

    def broken(*_args: object) -> object:
        raise RuntimeError("no such image")

    monkeypatch.setattr(pieces_module, "_join_both_ways", broken)

    placed, record = pieces_module._try_join_both_ways(
        registered, registered.positions, nudged, nudged, assembly, clouds
    )

    assert placed is nudged
    assert record["used"] is False and "no such image" in str(record["reason"])


def test_the_fit_both_ways_runs_after_a_same_facing_fit_that_was_used_and_not_otherwise(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    registered, assembly, clouds, glued = _tray(GLUED)
    ran: list[Rigid] = []
    fit = pieces_module._try_join_both_ways

    def watched(*args: object) -> object:
        ran.append(cast(Rigid, args[3]))
        return fit(*args)  # type: ignore[arg-type]

    monkeypatch.setattr(pieces_module, "_try_join_both_ways", watched)

    placed, record = pieces_module._placed_by_its_surfaces(
        registered, registered.positions, glued, assembly, clouds
    )

    assert record["used"] is True
    both = cast(dict[str, object], record["both_ways"])
    assert both["used"] is True and len(ran) == 1
    # It started where the same-facing fit ended, and ended nearer the truth or as near.
    assert ran[0].as_dict() == record["transform"]
    assert _off_the_truth(registered, clouds, placed) < 0.05
    assert "then fitted both ways on the registration clouds" in pieces_module._facing_words(record)

    monkeypatch.setattr(pieces_module, "FACING_MIN_PAIRS", 10**6)
    placed, record = pieces_module._placed_by_its_surfaces(
        registered, registered.positions, glued, assembly, clouds
    )

    assert placed is glued and record["used"] is False
    assert "both_ways" not in record and len(ran) == 1


def test_a_frames_points_are_read_from_its_depth_image_once_and_face_the_camera() -> None:
    from scanner3d.metric_correction import calibrated_deprojection
    from scanner3d.preparation import DepthBand, ensure_depth_band

    intrinsics, depth_scale, _ = calibrated_deprojection()
    rows, cols = np.mgrid[0:400, 0:640]
    depth = 170.0 + 0.04 * (cols - 320) + 0.02 * (rows - 200)
    raw = np.round(depth / depth_scale).astype("<u2").tobytes()
    images = pieces_module._ImagePoints(
        pieces_module.DepthImages(
            raws=[raw],
            depth_scale=depth_scale,
            intrinsics=intrinsics,
            band=ensure_depth_band(DepthBand(near=60.0, far=250.0)),
        )
    )

    points, normals = images.frame(0)

    assert 0.6 * pieces_module.IMAGE_POINTS < len(points) < 1.5 * pieces_module.IMAGE_POINTS
    assert np.all(np.einsum("ij,ij->i", normals, points) < 0.0)
    assert np.allclose(np.linalg.norm(normals, axis=1), 1.0)
    assert images.frame(0)[0] is points
    carried = Rigid.of(Rigid.identity().rotation, (1.0, 2.0, 3.0))
    placed, facing = images.placed([0], [carried])
    assert np.allclose(placed, points + np.array([1.0, 2.0, 3.0])) and np.allclose(facing, normals)


def _wall_seen_from_both_sides() -> tuple[list[tuple[Point, ...]], list[Rigid], np.ndarray]:
    """Four frames of a wall a millimetre thick, two from each side; each point's true normal."""
    rng = np.random.default_rng(3)
    clouds: list[tuple[Point, ...]] = []
    poses: list[Rigid] = []
    truth: list[np.ndarray] = []
    for frame in range(4):
        side = 1.0 if frame % 2 else -1.0
        y, z = rng.uniform(-15.0, 15.0, 1500), rng.uniform(-15.0, 15.0, 1500)
        x = np.full(1500, SHEET_MM if side > 0 else 0.0) + rng.normal(0.0, 0.05, 1500)
        camera = np.array([side * 150.0, 20.0 * (frame - 1.5), 40.0])
        clouds.append(tuple(map(tuple, np.column_stack([x, y, z]) - camera)))
        poses.append(Rigid.of(Rigid.identity().rotation, tuple(camera)))
        truth.append(np.tile([side, 0.0, 0.0], (1500, 1)))
    return clouds, poses, np.concatenate(truth)


def _degrees_off(normals: np.ndarray, truth: np.ndarray) -> np.ndarray:
    return np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", normals, truth), -1.0, 1.0)))


def test_a_normal_is_taken_from_one_face_of_a_sheet_and_faces_the_camera_that_saw_it(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clouds, poses, truth = _wall_seen_from_both_sides()

    _, normals = pieces_module._seen_surface(clouds, range(4), poses)

    # Against the true OUTWARD normal of the face each point is on: so the sign is tested too.
    assert _degrees_off(normals, truth).max() < 10.0

    # A neighbourhood among all the frames, whichever way they face, holds both faces.
    monkeypatch.setattr(pieces_module, "FACING_COSINE", -2.0)
    _, mixed = pieces_module._seen_surface(clouds, range(4), poses)
    assert (_degrees_off(mixed, truth) > 30.0).mean() > 0.25
