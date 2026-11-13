"""scanner3d.joint_refinement: drift out, and the held-out pairs decide whether to believe it.

The scene is a plate with a box, a step, a cylinder and a ball on it, seen by a
camera circling it a lap and a quarter, and every frame is a ray-cast depth
view of it with noise on every point - so the truth of every pose is known
exactly. The poses offered to the refinement carry a random-walk drift of
several millimetres and a few degrees; the refinement must bring them back to
the truth and return them. Where the evidence says otherwise - revisits it was
fitted to that lie, a solve cut short, a sweep that never comes back - it must
return the poses it was given and say why. And it must give the same answer
every time, on any number of threads.
"""

from __future__ import annotations

import functools
import json
import math
import subprocess
import sys
from collections.abc import Sequence
from typing import Any, Final

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy.spatial")

import scanner3d.joint_refinement as joint  # noqa: E402
from scanner3d.geometry import Point, Rigid  # noqa: E402
from scanner3d.joint_refinement import (  # noqa: E402
    HELD_OUT_GATE_MM,
    MIN_REVISIT_GAP,
    PASSES,
    JointRefinement,
    exp_se3,
    refine_poses,
)

#: One lap of the orbit, in frames, and the frames the sweep takes: a lap and a
#: quarter, so the first frames are seen again at the end.
PER_LAP: Final = 48
FRAMES: Final = 60

#: The scene, in millimetres, the plate at z = 0: boxes (centre, half extents,
#: yaw in degrees), cylinders (x, y, radius, height), balls (centre, radius).
PLATE: Final = 45.0
BOXES: Final = (
    ((-12.0, 8.0, 11.0), (13.0, 9.0, 11.0), 25.0),
    ((-22.0, -24.0, 4.0), (10.0, 7.0, 4.0), -15.0),
)
CYLINDERS: Final = ((18.0, -14.0, 8.0, 26.0),)
BALLS: Final = (((16.0, 20.0, 9.0), 9.0),)


def _yaw(degrees: float):
    a = math.radians(degrees)
    return np.array(
        [[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]]
    )


def _cast(origin, directions, *, strip: float | None = None):
    """Distance along each ray to the nearest surface of the scene, inf for none."""
    best = np.full(len(directions), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        along = -origin[2] / directions[:, 2]
        hit = origin + along[:, None] * directions
        reach = PLATE if strip is None else strip
        ok = (along > 0) & (np.abs(hit[:, 0]) <= reach) & (np.abs(hit[:, 1]) <= PLATE)
        best = np.where(ok & (along < best), along, best)
        for centre, half, yaw in BOXES if strip is None else ():
            turn = _yaw(yaw)
            local = turn.T @ (origin - np.asarray(centre))
            heading = directions @ turn
            low = (-np.asarray(half) - local) / heading
            high = (np.asarray(half) - local) / heading
            enter = np.nanmax(np.minimum(low, high), axis=1)
            leave = np.nanmin(np.maximum(low, high), axis=1)
            ok = (leave >= enter) & (enter > 0)
            best = np.where(ok & (enter < best), enter, best)
        for cx, cy, radius, height in CYLINDERS if strip is None else ():
            ox, oy = origin[0] - cx, origin[1] - cy
            a = directions[:, 0] ** 2 + directions[:, 1] ** 2
            b = 2 * (ox * directions[:, 0] + oy * directions[:, 1])
            c = ox * ox + oy * oy - radius * radius
            disc = b * b - 4 * a * c
            root = (-b - np.sqrt(disc)) / (2 * a)
            z = origin[2] + root * directions[:, 2]
            ok = (disc >= 0) & (root > 0) & (z >= 0) & (z <= height)
            best = np.where(ok & (root < best), root, best)
            top = (height - origin[2]) / directions[:, 2]
            cap = origin + top[:, None] * directions
            ok = (top > 0) & ((cap[:, 0] - cx) ** 2 + (cap[:, 1] - cy) ** 2 <= radius * radius)
            best = np.where(ok & (top < best), top, best)
        for centre, radius in BALLS if strip is None else ():
            offset = origin - np.asarray(centre)
            b = 2 * directions @ offset
            c = offset @ offset - radius * radius
            a = np.sum(directions * directions, axis=1)
            disc = b * b - 4 * a * c
            root = (-b - np.sqrt(disc)) / (2 * a)
            ok = (disc >= 0) & (root > 0)
            best = np.where(ok & (root < best), root, best)
    return best


def _look_at(position, target):
    """The camera-to-world pose of a camera at ``position`` looking at ``target``."""
    forward = np.asarray(target, float) - np.asarray(position, float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, np.array([0.0, 0.0, 1.0]))
    right /= np.linalg.norm(right)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([right, np.cross(forward, right), forward])
    pose[:3, 3] = position
    return pose


def _orbit(frames: int = FRAMES, *, seed: int = 3) -> list:
    """Hand-held-ish: the radius, the height and the aim wander as it circles."""
    rng = np.random.default_rng(seed)
    poses = []
    for k in range(frames):
        angle = 2 * math.pi * k / PER_LAP
        radius = 190.0 + 10.0 * math.sin(3 * angle)
        height = 120.0 + 8.0 * math.cos(2 * angle)
        aim = np.array([0.0, 0.0, 8.0]) + rng.normal(0.0, 1.5, 3)
        poses.append(_look_at((radius * math.cos(angle), radius * math.sin(angle), height), aim))
    return poses


def _view(pose, rng, *, strip: float | None = None, points: int = 800):
    """One frame: a ray-cast depth view in the camera's coordinates, 0.05 mm noise."""
    width, height, focal = 48, 38, 100.0
    u = np.arange(width)[None, :] + rng.uniform(0, 1, (height, width))
    v = np.arange(height)[:, None] + rng.uniform(0, 1, (height, width))
    rays = np.stack(
        [(u - width / 2) / focal, (v - height / 2) / focal, np.ones((height, width))], -1
    ).reshape(-1, 3)
    distance = _cast(pose[:3, 3], rays @ pose[:3, :3].T, strip=strip)
    hit = np.isfinite(distance) & (distance > 60) & (distance < 450)
    cloud = rays[hit] * distance[hit, None] + rng.normal(0.0, 0.05, (int(hit.sum()), 3))
    if len(cloud) > points:
        cloud = cloud[np.sort(rng.choice(len(cloud), points, replace=False))]
    return cloud


def _drift(frames: int, *, degrees: float = 0.25, millimetres: float = 0.3, seed: int = 11):
    """A random walk in the common frame: each step a small random twist on the last."""
    rng = np.random.default_rng(seed)
    walk = [np.eye(4)]
    for _ in range(1, frames):
        step = np.concatenate(
            [rng.normal(0.0, math.radians(degrees), 3), rng.normal(0.0, millimetres, 3)]
        )
        walk.append(exp_se3(step) @ walk[-1])
    return walk


def _rigid(matrix) -> Rigid:
    return joint._rigid(matrix)


def _error(clouds, poses: Sequence[Rigid], truth) -> Any:
    """Per frame, the RMS distance between its points placed by the pose and by the truth."""
    out = []
    for cloud, pose, true in zip(clouds, poses, truth, strict=True):
        m = joint._matrix(pose)
        d = cloud @ (m[:3, :3] - true[:3, :3]).T + (m[:3, 3] - true[:3, 3])
        out.append(float(np.sqrt(np.mean(np.sum(d * d, axis=1)))))
    return np.asarray(out)


@functools.cache
def _scene() -> tuple[tuple, tuple, tuple]:
    """The sweep: its clouds, the true poses, and the drifted poses offered."""
    truth = _orbit()
    rng = np.random.default_rng(5)
    clouds = tuple(_view(pose, rng) for pose in truth)
    offered = tuple(_rigid(d @ t) for d, t in zip(_drift(len(truth)), truth, strict=True))
    return clouds, tuple(truth), offered


def _as_points(clouds) -> list[list[Point]]:
    return [[tuple(p) for p in cloud.tolist()] for cloud in clouds]


@functools.cache
def _refined(threads: int = 4) -> tuple[tuple[Rigid, ...], JointRefinement]:
    clouds, _truth, offered = _scene()
    return refine_poses(_as_points(clouds), offered, backend="scipy", threads=threads)


# --- drift out ---------------------------------------------------------------------


def test_the_offered_poses_really_carry_drift() -> None:
    """The premise, measured: several millimetres and a few degrees by the end."""
    clouds, truth, offered = _scene()
    error = _error(clouds, offered, truth)
    walk = _drift(len(truth))
    turned = max(
        math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(d[:3, :3]) - 1.0) / 2.0))))
        for d in walk
    )
    assert np.median(error) > 2.0
    assert error.max() > 4.0
    assert turned > 2.0


def test_drift_is_removed_and_the_refined_poses_are_returned() -> None:
    clouds, truth, offered = _scene()
    poses, record = _refined()

    before = _error(clouds, offered, truth)
    after = _error(clouds, poses, truth)
    assert record.adopted, record.statement()
    assert record.ran and record.converged
    assert np.median(after) < 0.1
    assert after.max() < 0.3
    # Closer than it was, frame by frame; frame 0 is held, so it cannot move.
    assert after[0] == pytest.approx(0.0, abs=1e-9)
    assert (after[1:] < before[1:]).all()
    # The withheld pairs said so, and the record carries both numbers.
    assert record.held_out_pairs >= joint.MIN_HELD_OUT
    assert record.held_out_before_mm is not None and record.held_out_after_mm is not None
    assert record.held_out_after_mm < record.held_out_before_mm
    assert record.passes == PASSES
    assert len(record.reselected_revisit_pairs) == PASSES - 1
    assert len(record.pass_changes_mm) == PASSES
    assert record.pass_changes_mm[0] > 1.0 > record.pass_changes_mm[-1]
    assert record.iterations == len(joint.PASS_ONE_GATES_MM) + (PASSES - 1) * len(
        joint.LATER_PASS_GATES_MM
    )
    assert record.change_median_mm == pytest.approx(float(np.median(before)), rel=0.2)
    statement = record.statement()
    assert "The refined poses are returned" in statement
    assert f"{record.held_out_pairs} revisit pairs withheld" in statement
    assert f"inside {HELD_OUT_GATE_MM:g} mm" in statement


def test_the_record_is_json() -> None:
    _poses, record = _refined()
    payload = json.loads(json.dumps(record.as_dict()))
    assert payload["adopted"] is True
    assert payload["passes"] == PASSES
    assert payload["held_out_after_mm"] == pytest.approx(record.held_out_after_mm)
    assert payload["reselected_revisit_pairs"] == list(record.reselected_revisit_pairs)
    # Every frame solved, and all of them in the one piece a single sweep is.
    assert payload["keyframes"] == record.keyframes == FRAMES
    assert payload["pieces_with_keyframes"] == record.pieces_with_keyframes == 1


def test_the_answer_repeats_exactly_on_any_number_of_threads() -> None:
    """Each pair's terms are summed in pair order, whichever thread finished first."""
    poses, record = _refined(threads=4)
    again, record_again = refine_poses(
        _as_points(_scene()[0]), _scene()[2], backend="scipy", threads=1
    )
    assert again == poses
    assert record_again.as_dict() == record.as_dict()


# --- the held-out check ------------------------------------------------------------


def test_revisits_that_lie_are_caught_by_the_ones_withheld(monkeypatch) -> None:
    """Every fitted revisit across the lap claims the later frame sits 3 mm and 1.5
    degrees from where it is; the withheld ones are told the truth.

    The poses offered ARE the truth, so the solve can only make things worse,
    and the withheld pairs are how it finds out: they agree worse under the
    refined poses, and the poses offered come back, untouched, with the reason.
    """
    clouds, truth, _offered = _scene()
    offered = tuple(_rigid(t) for t in truth)
    lie = exp_se3(np.array([0.0, math.radians(1.5), 0.0, 3.0, 0.0, 0.0]))
    frames = [joint._frame(c) for c in clouds]
    withheld = set(
        joint._revisits(frames, [joint._matrix(p) for p in offered])[:: joint.HOLD_OUT_EVERY]
    )
    assert withheld
    honest = joint._pair_terms
    lied: list[tuple[int, int]] = []

    def lying(frames, poses, k, j, gate):
        if j - k >= PER_LAP - 10 and (k, j) not in withheld:
            lied.append((k, j))
            moved = list(poses)
            moved[j] = lie @ poses[j]
            return honest(frames, moved, k, j, gate)
        return honest(frames, poses, k, j, gate)

    monkeypatch.setattr(joint, "_pair_terms", lying)
    poses, record = refine_poses(_as_points(clouds), offered, backend="scipy", threads=2)

    assert lied, "the lie reached no pair: this test would prove nothing"
    assert record.ran and not record.adopted
    assert poses == offered
    assert record.held_out_before_mm is not None and record.held_out_after_mm is not None
    assert record.held_out_after_mm > record.held_out_before_mm
    assert "agreed no better" in record.reason
    assert "NOT adopted" in record.statement()
    assert f"{record.held_out_before_mm:.3f}" in record.reason


def test_a_solve_cut_short_is_not_believed(monkeypatch) -> None:
    """One step per pass: the frames are still moving when it stops, so it is not adopted."""
    monkeypatch.setattr(joint, "PASS_ONE_GATES_MM", (12.0,))
    monkeypatch.setattr(joint, "LATER_PASS_GATES_MM", (3.0,))
    clouds, _truth, offered = _scene()
    poses, record = refine_poses(_as_points(clouds), offered, backend="scipy", threads=2)
    assert record.ran and not record.adopted
    assert not record.converged
    assert record.largest_update_mm is not None
    assert record.largest_update_mm > joint.CONVERGED_UPDATE_MM
    assert "had not settled" in record.reason
    assert poses == offered


def test_a_sweep_that_never_comes_back_is_not_refined_and_says_why() -> None:
    """A straight pass along a plate: no two frames 15 apart see the same thing."""
    rng = np.random.default_rng(8)
    truth = [
        _look_at((-150.0 + 12.0 * k, -60.0, 110.0), (-150.0 + 12.0 * k, 0.0, 0.0))
        for k in range(30)
    ]
    clouds = [_view(pose, rng, strip=400.0) for pose in truth]
    offered = tuple(_rigid(d @ t) for d, t in zip(_drift(len(truth)), truth, strict=True))
    poses, record = refine_poses(_as_points(clouds), offered, backend="scipy")
    assert not record.ran and not record.adopted
    assert poses == offered
    assert f"no two frames at least {MIN_REVISIT_GAP} apart overlap" in record.reason
    assert record.statement().startswith("Joint refinement NOT run")


def test_too_few_withheld_pairs_means_no_solve(monkeypatch) -> None:
    clouds, _truth, offered = _scene()
    monkeypatch.setattr(joint, "_revisits", lambda frames, poses: [(0, 40), (1, 41), (2, 42)])
    poses, record = refine_poses(_as_points(clouds), offered, backend="scipy")
    assert not record.ran
    assert poses == offered
    assert "only 3 revisit pairs were found, so only 1 could be withheld" in record.reason


def test_a_sweep_shorter_than_the_revisit_gap_is_not_refined() -> None:
    clouds, _truth, offered = _scene()
    poses, record = refine_poses(
        _as_points(clouds[:MIN_REVISIT_GAP]), offered[:MIN_REVISIT_GAP], backend="scipy"
    )
    assert not record.ran
    assert poses == offered[:MIN_REVISIT_GAP]
    assert "nothing to correct drift with" in record.reason


def test_clouds_and_poses_must_pair_up() -> None:
    with pytest.raises(ValueError, match="3 clouds and 2 poses"):
        refine_poses([[(0.0, 0.0, 0.0)]] * 3, [Rigid.identity()] * 2)


def test_clouds_and_piece_numbers_must_pair_up() -> None:
    with pytest.raises(ValueError, match="3 clouds and 2 piece numbers"):
        refine_poses([[(0.0, 0.0, 0.0)]] * 3, [Rigid.identity()] * 3, pieces=[1, 1])


# --- long sweeps: keyframes ----------------------------------------------------------


def test_a_long_sweep_is_solved_on_keyframes_and_the_rest_moved_with_them() -> None:
    """Past the frame bound, every n-th frame is solved and the others follow.

    The drift here is smooth - a slowly turning bias, as a tracker's is - so a
    frame between two keyframes is where the offered poses put it relative to
    them, and moving it with their interpolated correction brings it back.
    """
    truth = _orbit()
    rng = np.random.default_rng(6)
    clouds = [_view(pose, rng) for pose in truth]
    offered = []
    for k, true in enumerate(truth):
        share = k / (len(truth) - 1)
        bias = exp_se3(np.array([0.03, -0.04, 0.05, 3.0, -2.5, 1.5]) * share)
        offered.append(_rigid(bias @ true))
    poses, record = refine_poses(
        _as_points(clouds), offered, backend="scipy", max_frames=len(truth) // 2, threads=4
    )
    assert record.adopted, record.statement()
    assert record.stride == 2
    assert record.solved_frames == len(range(0, len(truth), 2))
    assert record.keyframes == record.solved_frames
    assert record.pieces_with_keyframes == 1
    assert "every 2nd of the" in record.statement()
    before = _error(clouds, offered, truth)
    after = _error(clouds, poses, truth)
    assert np.median(before) > 2.0
    assert np.median(after[0::2]) < 0.1
    assert np.median(after[1::2]) < 0.15
    assert after.max() < 0.4


# --- long sweeps in pieces: keyframes of each piece --------------------------------------

#: The 60 frames cut into pieces, with the frame bound that sets each layout's stride: a
#: seam on the stride, a seam off it, a piece shorter than the stride, a piece of one frame.
PIECE_LAYOUTS: Final = (
    pytest.param((30, 30), 30, id="seam-on-the-stride"),
    pytest.param((31, 29), 30, id="seam-off-the-stride"),
    pytest.param((21, 3, 36), 15, id="piece-shorter-than-the-stride"),
    pytest.param((40, 1, 19), 20, id="piece-of-one-frame"),
)


def _pieces_of(layout: Sequence[int]) -> list[int]:
    """The piece of every frame: 1 for the first ``layout[0]`` frames, 2 for the next, and so on."""
    return [number for number, length in enumerate(layout, start=1) for _ in range(length)]


def _taken(layout: Sequence[int], stride: int) -> list[int]:
    """The keyframes the rule asks for: in each piece every ``stride``-th frame, and its last."""
    taken: set[int] = set()
    first = 0
    for length in layout:
        taken.update(range(first, first + length, stride))
        taken.add(first + length - 1)
        first += length
    return sorted(taken)


def _moves(layout: Sequence[int], *twists: Sequence[float]) -> list[Any]:
    """A rigid correction from each twist for every piece but the last, and none for the last."""
    return [*(exp_se3(np.array(twist)) for twist in twists[: len(layout) - 1]), np.eye(4)]


def test_keyframes_are_taken_piece_by_piece_and_each_piece_ends_on_one() -> None:
    """Without pieces, every n-th frame as it always was - the last only if it falls there.
    With them, in each piece: its first frame, every n-th after it, and always its last."""
    assert joint._keyframes(10, 3) == [0, 3, 6, 9]
    assert joint._keyframes(11, 3) == [0, 3, 6, 9]
    pieces = [0] * 7 + [1] * 2 + [2] + [3] * 5
    assert joint._keyframes(15, 3, pieces) == [0, 3, 6, 7, 8, 9, 10, 13, 14]
    assert joint._keyframes(15, 1, pieces) == list(range(15))
    # A stride past every piece: each keeps its first and last frame, a lone frame once.
    assert joint._keyframes(15, 100, pieces) == [0, 6, 7, 8, 9, 10, 14]


@pytest.mark.parametrize(("layout", "max_frames"), PIECE_LAYOUTS)
def test_a_frame_between_keyframes_is_moved_only_by_those_of_its_own_piece(
    layout: tuple[int, ...], max_frames: int
) -> None:
    """Every piece but the last is moved by a correction of its own, the last by none: each
    frame carries exactly its piece's - the ones beside a seam, a short piece and a lone frame
    included. A correction blended across a seam would leave them part-way between two."""
    pieces = _pieces_of(layout)
    stride = math.ceil(len(pieces) / max_frames)
    rng = np.random.default_rng(21)
    given = [
        exp_se3(np.concatenate([rng.normal(0.0, 0.3, 3), rng.normal(0.0, 40.0, 3)])) for _ in pieces
    ]
    moves = _moves(
        layout, [0.02, -0.03, 0.04, 3.0, -2.0, 5.0], [-0.04, 0.01, -0.02, -4.0, 6.0, 1.0]
    )
    keyframes = _taken(layout, stride)
    assert stride > 1 and keyframes[0] == 0
    refined = [moves[pieces[k] - 1] @ given[k] for k in keyframes]

    placed = joint._between(given, keyframes, refined, pieces)

    for frame, pose in enumerate(placed):
        np.testing.assert_allclose(
            pose, moves[pieces[frame] - 1] @ given[frame], atol=1e-9, err_msg=f"frame {frame}"
        )


def test_a_piece_without_keyframes_of_its_own_is_refused_not_moved_by_another() -> None:
    """A frame is moved by the keyframes of its own piece or not at all: never across a seam."""
    given = [np.eye(4)] * 4
    refined = [np.eye(4)] * 2
    with pytest.raises(ValueError, match="no keyframe of its own piece"):
        joint._between(given, [0, 1], refined, [1, 1, 2, 2])  # piece 2 has none
    with pytest.raises(ValueError, match="no keyframe of its own piece"):
        joint._between(given, [0, 3], refined, [1, 2, 2, 2])  # piece 2's only one is after frame 1


def test_without_pieces_the_interpolation_is_what_it_always_was() -> None:
    """Keyframes 0, 3 and 4 of seven frames: the ones between blended by their position
    (rotation along the geodesic, translation linearly), the last keyframe's correction
    whole for itself and the two frames past it. About one axis the geodesic is linear in
    the angle, so every number can be written down."""

    def move(degrees: float, shift: tuple[float, float, float]) -> Any:
        out = np.eye(4)
        out[:3, :3] = _yaw(degrees)
        out[:3, 3] = shift
        return out

    rng = np.random.default_rng(4)
    given = [
        exp_se3(np.concatenate([rng.normal(0.0, 0.2, 3), rng.normal(0.0, 30.0, 3)]))
        for _ in range(7)
    ]
    asked = {
        0: move(0.0, (0.0, 0.0, 0.0)),
        3: move(30.0, (6.0, 0.0, 0.0)),
        4: move(60.0, (6.0, 3.0, 0.0)),
    }
    refined = [asked[k] @ given[k] for k in (0, 3, 4)]

    placed = joint._between(given, [0, 3, 4], refined)

    wanted = {
        0: asked[0],
        1: move(10.0, (2.0, 0.0, 0.0)),  # a third of the way from keyframe 0 to 3
        2: move(20.0, (4.0, 0.0, 0.0)),  # two thirds of the way
        3: asked[3],
        4: asked[4],
        5: asked[4],  # past the last keyframe: its correction whole
        6: asked[4],
    }
    for frame, correction in wanted.items():
        np.testing.assert_allclose(
            placed[frame], correction @ given[frame], atol=1e-12, err_msg=f"frame {frame}"
        )


@pytest.mark.parametrize(("layout", "max_frames"), PIECE_LAYOUTS)
def test_the_solve_on_keyframes_moves_each_piece_by_its_own_correction(
    layout: tuple[int, ...], max_frames: int, monkeypatch
) -> None:
    """The solve, stood in for, moves every piece but the last by a correction of its own
    that brings it to the truth. Every frame of every piece must come out where the truth
    is, the last piece untouched - the frames beside a seam and the short piece included -
    and the record must say what was solved: every piece's keyframes, not the whole list's."""
    clouds, truth, _offered = _scene()
    pieces = _pieces_of(layout)
    stride = math.ceil(len(pieces) / max_frames)
    moves = _moves(
        layout, [0.004, -0.003, 0.005, 1.2, -0.8, 0.6], [-0.005, 0.004, -0.002, -1.0, 0.9, -0.7]
    )
    offered = tuple(
        _rigid(np.linalg.inv(moves[p - 1]) @ t) for p, t in zip(pieces, truth, strict=True)
    )
    frame_of = {joint._matrix(pose).tobytes(): frame for frame, pose in enumerate(offered)}

    def solve(frames, start, pairs, gates, pool, report, label):
        placed = []
        for pose in start:
            frame = frame_of.get(pose.tobytes())  # None once a pass has moved it
            placed.append(pose if frame is None else moves[pieces[frame] - 1] @ pose)
        return placed, [joint._Iteration(0.8, 1, 0.01, 0.0)]

    monkeypatch.setattr(joint, "_solve", solve)
    poses, record = refine_poses(
        _as_points(clouds),
        offered,
        backend="scipy",
        max_frames=max_frames,
        threads=1,
        pieces=pieces,
    )

    assert record.adopted, record.statement()
    for frame, pose in enumerate(poses):
        wanted = joint._matrix(offered[frame]) if pieces[frame] == len(layout) else truth[frame]
        np.testing.assert_allclose(
            joint._matrix(pose),
            wanted,
            atol=1e-8,
            err_msg=f"frame {frame}, piece {pieces[frame]}",
        )
    assert record.stride == stride
    taken = _taken(layout, stride)
    assert record.keyframes == record.solved_frames == len(taken)
    assert record.pieces_with_keyframes == len(layout)
    assert record.as_dict()["keyframes"] == len(taken)
    assert record.as_dict()["pieces_with_keyframes"] == len(layout)
    statement = record.statement()
    assert f"each of its {len(layout)} pieces" in statement
    assert "no correction crossed a seam" in statement


def test_a_sweep_in_two_pieces_is_solved_on_keyframes_of_each_and_the_seam_holds() -> None:
    """The second piece offered a few millimetres out, the first right, and a solve of every
    other frame: the frames either side of the seam, which a correction blended across it
    would leave part-way between the two, come out as right as the rest."""
    clouds, truth, _offered = _scene()
    layout = (31, 29)
    pieces = _pieces_of(layout)
    out = exp_se3(np.array([0.003, -0.012, 0.01, 2.0, -1.5, 1.0]))
    offered = tuple(_rigid(t if p == 1 else out @ t) for p, t in zip(pieces, truth, strict=True))

    poses, record = refine_poses(
        _as_points(clouds), offered, backend="scipy", max_frames=30, threads=4, pieces=pieces
    )

    assert record.adopted, record.statement()
    before = _error(clouds, offered, truth)
    after = _error(clouds, poses, truth)
    assert np.median(before[31:]) > 2.0 and before[:31].max() < 1e-9
    # Blended across the seam, frame 31 - the second piece's first - came out 1.4 mm off.
    assert after.max() < 0.3
    assert after[28:34].max() < 0.2
    assert record.stride == 2
    assert record.keyframes == len(_taken(layout, 2))
    assert record.pieces_with_keyframes == 2


# --- when it cannot run -------------------------------------------------------------


def test_the_pure_python_backend_does_not_refine_and_says_why() -> None:
    clouds, _truth, offered = _scene()
    poses, record = refine_poses(_as_points(clouds), offered, backend="python")
    assert poses == offered
    assert not record.ran and not record.adopted
    assert "pure-python backend" in record.reason
    assert record.backend == "python"


def test_without_scipy_it_does_not_refine_and_says_why(monkeypatch) -> None:
    # None in sys.modules is how Python says a module cannot be imported.
    monkeypatch.setitem(sys.modules, "scipy.sparse.linalg", None)
    clouds, _truth, offered = _scene()
    poses, record = refine_poses(_as_points(clouds), offered, backend="auto")
    assert poses == offered
    assert not record.ran
    assert "scipy.sparse.linalg is not importable here" in record.reason


def test_importing_it_and_the_pipeline_imports_no_numpy_and_skipping_needs_none() -> None:
    """numpy and scipy stay optional: the import, and the pure-python skip, touch neither."""
    script = (
        "import sys\n"
        "import scanner3d.pipeline, scanner3d.joint_refinement as j\n"
        "from scanner3d.geometry import Rigid\n"
        "assert 'numpy' not in sys.modules and 'scipy' not in sys.modules\n"
        "poses, record = j.refine_poses([[(0.0, 0.0, 1.0)]] * 20, [Rigid.identity()] * 20,"
        " backend='python')\n"
        "assert 'numpy' not in sys.modules and 'scipy' not in sys.modules, sorted(sys.modules)\n"
        "print(record.reason)\n"
    )
    done = subprocess.run(
        [sys.executable, "-c", script], capture_output=True, text=True, check=False
    )
    assert done.returncode == 0, done.stderr
    assert "pure-python backend" in done.stdout


# --- the last stage of reconstruct_sweep ----------------------------------------------


class _ScriptedTracker:
    """Places the frames where a script says, as the live tracker's policy would have."""

    script: tuple[Rigid, ...] = ()

    def __init__(self, **_kwargs: object) -> None:
        self._poses: list[Rigid] = []

    @property
    def poses(self) -> tuple[Rigid, ...]:
        return tuple(self._poses)

    def record(self) -> dict[str, object]:
        return {"frames": len(self._poses)}

    def offer(self, cloud: object, *, adjacent_fit: object = None, dense: object = None) -> object:
        from scanner3d.tracking import ADJACENT_ORIGIN, TrackDecision

        pose = self.script[len(self._poses)]
        self._poses.append(pose)
        return TrackDecision(
            frame=len(self._poses) - 1,
            accepted=True,
            pose=pose,
            origin=ADJACENT_ORIGIN,
            agreeing=(ADJACENT_ORIGIN,),
            travel=1.0,
            rescue=False,
            candidates=(),
            keyframes=(),
            keyframe_decisions=(),
            refusals=(),
            failure_type=None,
        )


def _scripted_pipeline(monkeypatch, poses: Sequence[Rigid]) -> None:
    """The pipeline's tracker, pre-fits and revisit verification stood in for."""
    import scanner3d.pipeline as pipeline
    import scanner3d.tracking as tracking

    monkeypatch.setattr(_ScriptedTracker, "script", tuple(poses))
    monkeypatch.setattr(tracking, "IncrementalTracker", _ScriptedTracker)
    monkeypatch.setattr(pipeline, "_fit_pair", lambda job: None)

    class NoRevisits:
        @staticmethod
        def pose_edges() -> tuple[object, ...]:
            return ()

    monkeypatch.setattr(pipeline, "detect_revisits", lambda *args, **kwargs: NoRevisits())


def test_reconstruct_sweep_returns_the_refined_poses_as_its_last_stage(monkeypatch) -> None:
    from scanner3d.pipeline import reconstruct_sweep

    clouds, truth, offered = _scene()
    _scripted_pipeline(monkeypatch, offered)

    result = reconstruct_sweep(_as_points(clouds), backend="scipy", workers=1)

    record = result.joint_refinement
    assert record is not None and record.adopted, record
    assert np.median(_error(clouds, result.poses, truth)) < 0.1
    assert result.limitations[-1] == record.statement()
    assert any("NO held-out closure score" in item for item in result.limitations)
    assert not any("NOT corrected and NOT scored" in item for item in result.limitations)
    payload = json.loads(json.dumps(result.as_dict()))
    assert payload["joint_refinement"]["adopted"] is True


def test_reconstruct_sweep_without_the_stage_returns_the_chain_and_says_so(monkeypatch) -> None:
    from scanner3d.pipeline import reconstruct_sweep

    clouds, _truth, offered = _scene()
    _scripted_pipeline(monkeypatch, offered)

    result = reconstruct_sweep(
        _as_points(clouds), backend="scipy", workers=1, joint_refinement=False
    )

    assert result.poses == offered
    record = result.joint_refinement
    assert record is not None and not record.ran
    assert record.reason == "it was not requested"
    assert "Joint refinement NOT run: it was not requested" in result.limitations[-1]
    assert any("NOT corrected and NOT scored" in item for item in result.limitations)


def test_reconstruct_sweep_on_the_pure_python_backend_skips_the_stage(monkeypatch) -> None:
    from scanner3d.pipeline import reconstruct_sweep

    clouds, _truth, offered = _scene()
    _scripted_pipeline(monkeypatch, offered)

    result = reconstruct_sweep(_as_points(clouds), workers=1)

    assert result.poses == offered
    assert result.joint_refinement is not None
    assert "pure-python backend" in result.joint_refinement.reason


def test_an_exception_from_the_progress_callback_stops_the_solve() -> None:
    """The window's Stop is an exception raised from its progress callback, and it must
    unwind out of the solve rather than be taken for a solve that failed."""

    class Halt(Exception):
        pass

    def stop_early(message: str) -> None:
        if message.startswith("  joint 1 2/"):
            raise Halt(message)

    clouds, _truth, offered = _scene()
    with pytest.raises(Halt):
        refine_poses(
            _as_points(clouds), offered, backend="scipy", threads=2, on_progress=stop_early
        )
