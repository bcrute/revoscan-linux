"""Dropping the stretch that disagrees: scanner3d.disagreement.

Three laps of a rendered turntable sweep, so every frame has two other
frames holding its pose. The poses are the true ones except where a test
bends them, and what is dropped is compared with what was bent.
"""

from __future__ import annotations

import math

import pytest

from scanner3d.cli import DEPTH_SCALE_METRES
from scanner3d.coherence import CoherenceNotAllowed
from scanner3d.disagreement import (
    Disagreement,
    JudgedPair,
    drop_disagreeing,
    every_revisit,
    resolve,
)
from scanner3d.geometry import Rigid, rotation_about_axis
from scanner3d.preparation import DepthBand
from scanner3d.simulate import FACTORY_INTRINSICS, Box, Shape, Sphere, turntable_sweep

AXIS = (0.0, 1.0, 0.0)
THROUGH = (50.0, 0.0, 180.0)
TURN = 16
LAPS = 3
IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
BAND = DepthBand(near=100.0, far=260.0)
DEEPER = Rigid.of(IDENTITY, (0.0, 0.0, 5.0))


@pytest.fixture(scope="module")
def laps() -> tuple[list[bytes], list[Rigid]]:
    """Three turns of one scene, with each frame's camera pose in the model frame."""
    shapes: list[Shape] = [
        Box(half_extents=(20.0, 10.0, 12.0), pose=Rigid.of(IDENTITY, (60.0, 8.0, 175.0))),
        Sphere(centre=(35.0, -6.0, 185.0), radius=12.0),
    ]
    frames, scene_poses = turntable_sweep(shapes, frames=TURN, axis=AXIS, through=THROUGH)
    raws = [frame.raw for frame in frames] * LAPS
    poses = [pose.inverse() for pose in scene_poses] * LAPS
    return raws, poses


def _drop(raws: list[bytes], poses: list[Rigid], **options: object) -> Disagreement:
    return drop_disagreeing(
        raws,
        poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        depth_band=BAND,
        **options,  # type: ignore[arg-type]
    )


def _turn(frames: int, per_lap: int) -> list[Rigid]:
    return [
        rotation_about_axis(AXIS, 2.0 * math.pi * index / per_lap, through=THROUGH)
        for index in range(frames)
    ]


def test_every_frame_is_paired_with_its_next_two_returns() -> None:
    pairs = every_revisit(_turn(3 * TURN, TURN))

    assert (0, TURN) in pairs and (0, 2 * TURN) in pairs
    assert (5, 5 + TURN) in pairs and (5, 5 + 2 * TURN) in pairs
    # The second lap has one return left, the third none.
    assert [later for frame, later in pairs if frame == TURN + 3] == [2 * TURN + 3]
    assert not [pair for pair in pairs if pair[0] >= 2 * TURN]
    # Neighbours have not left, so they are never a pair.
    assert all(later - frame >= TURN - 1 for frame, later in pairs)


def test_one_return_each_is_the_check_s_own_pairing() -> None:
    pairs = every_revisit(_turn(3 * TURN, TURN), returns=1)

    assert pairs == [(frame, frame + TURN) for frame in range(2 * TURN)]


def test_pairs_stay_inside_a_piece() -> None:
    poses = _turn(3 * TURN, TURN)
    pieces = [0] * TURN + [1] * (2 * TURN)

    pairs = every_revisit(poses, pieces=pieces)

    assert pairs == [(frame, frame + TURN) for frame in range(TURN, 2 * TURN)]
    with pytest.raises(CoherenceNotAllowed, match="piece numbers"):
        every_revisit(poses, pieces=[0, 1])


def _pairs(frames: int, per_lap: int, wrong: set[int]) -> list[JudgedPair]:
    """Every frame against the same place one and two laps on; a pair fails if either is wrong."""
    judged = []
    for frame in range(frames):
        for lap in (1, 2):
            later = frame + lap * per_lap
            if later < frames:
                bad = frame in wrong or later in wrong
                judged.append(JudgedPair(frame, later, 0.1 if bad else 0.98))
    return judged


def test_the_frames_shown_wrong_go_and_the_rest_stay() -> None:
    wrong = {40, 41, 42, 43}

    resolution = resolve(120, _pairs(120, 30, wrong))

    assert set(resolution.contradicted) == wrong
    assert resolution.unvouched == ()
    assert resolution.dropped == (40, 41, 42, 43)
    assert len(resolution.vouched) == 116


def test_a_wrong_start_goes_though_good_frames_fail_against_it_twice() -> None:
    wrong = set(range(45))

    resolution = resolve(300, _pairs(300, 30, wrong))

    assert set(resolution.dropped) == wrong


def test_a_failing_pair_with_nothing_else_to_go_on_removes_both() -> None:
    resolution = resolve(40, [JudgedPair(3, 33, 0.2)])

    assert resolution.contradicted == (3, 33)
    # Nothing vouches for any frame here, so the whole of it is the stretch.
    assert len(resolution.dropped) == 40


def test_unvouched_frames_beside_a_removed_one_go_with_it() -> None:
    # Frames 10 to 14 have no pair at all; 12 is shown wrong by two others.
    judged = [
        pair
        for pair in _pairs(90, 30, set())
        if not ({pair.frame, pair.revisit} & {10, 11, 13, 14, 40, 41, 43, 44, 70, 71, 73, 74})
    ]
    judged = [
        JudgedPair(pair.frame, pair.revisit, 0.1 if pair.frame == 12 else pair.within_tolerance)
        for pair in judged
    ]

    resolution = resolve(90, judged)

    assert resolution.contradicted == (12,)
    assert resolution.unvouched == (10, 11, 13, 14)
    assert 9 in resolution.vouched and 15 in resolution.vouched


def test_the_stretch_stops_at_the_end_of_its_piece() -> None:
    judged = [JudgedPair(12, 42, 0.1), JudgedPair(12, 72, 0.1), JudgedPair(42, 72, 0.99)]
    pieces = [0] * 20 + [1] * 70

    resolution = resolve(90, judged, pieces=pieces)

    assert resolution.contradicted == (12,)
    assert set(resolution.unvouched) == set(range(20)) - {12}


def test_a_pair_that_could_not_be_compared_neither_vouches_nor_contradicts() -> None:
    resolution = resolve(40, [JudgedPair(3, 33, None)])

    assert resolution.dropped == ()
    assert resolution.vouched == ()


def test_true_poses_leave_nothing_to_drop(laps) -> None:
    raws, poses = laps

    result = _drop(raws, poses)

    assert result.dropped == ()
    assert result.failing == 0
    assert len(result.pairs) == 3 * TURN
    assert not result.accepted
    assert result.refusal is not None and "no frame was shown wrong" in result.refusal
    assert result.statement().startswith("nothing dropped")


def test_a_bent_stretch_is_dropped_and_the_rest_is_kept(laps) -> None:
    raws, poses = laps
    wrong = {TURN + 4, TURN + 5, TURN + 6}
    bent = [DEEPER.compose(pose) if index in wrong else pose for index, pose in enumerate(poses)]

    seen: list[tuple[int, int]] = []
    result = _drop(raws, bent, on_progress=lambda done, total: seen.append((done, total)))

    assert set(result.dropped) == wrong
    assert result.accepted and result.refusal is None
    assert result.recheck is not None and result.recheck.coherent is not False
    assert len(result.kept) == LAPS * TURN - 3
    assert seen[-1] == (len(result.pairs), len(result.pairs))
    saved = result.as_dict()
    assert saved["dropped"] == sorted(wrong) and saved["accepted"] is True
    assert saved["pairs_failing"] == result.failing > 0
    assert "dropped 3 of 48 frames" in str(saved["statement"])


def test_two_laps_against_one_keeps_the_two(laps) -> None:
    raws, poses = laps
    bent = [DEEPER.compose(pose) if index >= 2 * TURN else pose for index, pose in enumerate(poses)]

    result = _drop(raws, bent)

    assert set(result.dropped) == set(range(2 * TURN, 3 * TURN))
    assert result.accepted


def test_half_against_half_stays_refused(laps) -> None:
    raws, poses = laps
    raws, poses = raws[: 2 * TURN], poses[: 2 * TURN]
    bent = [DEEPER.compose(pose) if index >= TURN else pose for index, pose in enumerate(poses)]

    result = _drop(raws, bent)

    assert not result.accepted
    assert result.refusal is not None and "not more than half" in result.refusal
    assert result.as_dict()["accepted"] is False


def test_frames_and_poses_that_do_not_pair_are_refused(laps) -> None:
    raws, poses = laps
    with pytest.raises(CoherenceNotAllowed, match="nothing was judged"):
        _drop(raws[:-1], poses)
