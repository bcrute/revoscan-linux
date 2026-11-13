"""The dense fit behind the tracker's switch: off nothing changes, on it holds a plate's length.

And the closures that go with it: offered by the chain, signed by the fit.
"""

from __future__ import annotations

import functools

import numpy as np

from scanner3d import dense_track
from scanner3d.dense_fit import (
    DenseFrame,
    DenseTarget,
    Motion,
    dense_frame,
    depth_image,
    fit_pair,
)
from scanner3d.dense_track import (
    FAR_MM,
    MARKED_SIGMAS,
    MODEL_POINTS_EACH,
    UNMARKED,
    DenseLocalFit,
    DenseReferences,
    dense_closures,
)
from scanner3d.geometry import Point, Rigid
from scanner3d.pipeline import MIN_CLOSURES_TO_SPLIT, reconstruct_sweep
from scanner3d.posegraph import edge_residuals
from scanner3d.preparation import RECONSTRUCT_POINTS, prepare_frame
from scanner3d.relocalize import judge_local_edge
from scanner3d.simulate import FACTORY_INTRINSICS
from scanner3d.simulate_mesh import render_mesh
from scanner3d.tracking import UNHELD_GATE, IncrementalTracker
from tests.test_dense_fit import BAND, BARE, FIN, SCALE, _frame, _pose, _scene, _truth

#: How far the camera goes along the plate between frames: the part check's step.
STEP = 2.8
FRAMES = 6
#: Along the plate and back again, in steps: frame k and frame 10 - k are the same place.
THERE_AND_BACK = (0, 1, 2, 3, 4, 5, 4, 3, 2, 1, 0)
#: Frames apart a closure's two must be here: the turn at the far end is not one.
GAP = 4


def _sweep() -> tuple[tuple[tuple[Point, ...], ...], tuple[DenseFrame, ...]]:
    """The one-fin plate seen from six places along it: as the tracker's clouds, and whole."""
    return _seen_from(tuple(range(FRAMES)))


@functools.cache
def _seen_from(
    steps: tuple[int, ...],
    ribs: tuple[tuple[float, float, float], ...] = FIN,
) -> tuple[tuple[tuple[Point, ...], ...], tuple[DenseFrame, ...]]:
    """The plate from each of these places in turn, every frame with its own noise."""
    raws = [
        render_mesh(_scene(ribs), _pose(step * STEP), jitter=0.05, seed=20 + at).raw
        for at, step in enumerate(steps)
    ]
    clouds = tuple(
        tuple(
            prepare_frame(
                raw,
                target_points=RECONSTRUCT_POINTS,
                depth_band=BAND,
                intrinsics=FACTORY_INTRINSICS,
                depth_scale=SCALE,
            ).points
        )
        for raw in raws
    )
    frames = tuple(dense_frame(depth_image(raw, SCALE), FACTORY_INTRINSICS, BAND) for raw in raws)
    return clouds, frames


def _off(pose: Rigid, frame: DenseFrame, at: int) -> float:
    """How far a placement puts the frame's centre from where it was."""
    centre = frame.points[frame.even()].mean(axis=0)
    return float(np.linalg.norm(Motion.of(pose).apply(centre) - _truth(at * STEP).apply(centre)))


# --- the references ------------------------------------------------------------


def test_references_hold_what_they_are_given_and_let_go_what_they_are_told_to():
    held = DenseReferences()
    first, second = _frame(FIN, 0.0, 1), _frame(FIN, 40.0, 4)
    held.admit(0, first)
    held.admit(1, second)
    assert len(held) == 2
    assert held.holds((0,)) and held.holds((0, 1))
    assert not held.holds(()) and not held.holds((0, 2))
    one = held.target((0,), None)
    assert one is not None and one.view == first.view
    assert held.target((0,), None) is one
    assert held.target((0, 1), None) is None
    assert held.target((2,), None) is None
    both = held.target((0, 1), [Rigid.identity(), _truth(40.0).rigid()])
    assert both is not None and both.view is None and len(both.views) == 2
    assert len(both.points) <= 2 * MODEL_POINTS_EACH * 1.1
    assert held.target((0, 1), [Rigid.identity(), _truth(40.0).rigid()]) is both
    held.keep([1])
    assert len(held) == 1
    assert held.target((0,), None) is None
    assert held.target((0, 1), [Rigid.identity(), _truth(40.0).rigid()]) is None


def test_a_dense_fit_is_read_by_the_gates_a_thinned_fit_is():
    held = DenseReferences()
    held.admit(0, _frame(FIN, 0.0, 1))
    frame = _frame(FIN, STEP, 2)
    fit = held.fit(frame, (0,), None, Rigid.identity(), backend="scipy")
    assert isinstance(fit, DenseLocalFit)
    assert held.fits == 1
    assert fit.resolved_backend == "scipy"
    assert fit.held_back == 0
    assert fit.matched_fraction > 0.9
    assert _off(fit.transform, frame, 1) < 0.05
    assert judge_local_edge(fit, frame=1).accepted
    assert held.fit(frame, (3,), None, Rigid.identity(), backend="scipy") is None


def test_a_reference_of_several_frames_does_not_count_what_none_of_them_saw():
    first, second = _frame(FIN, 0.0, 1), _frame(FIN, 40.0, 4)
    target = DenseTarget.merged([(first, Motion.identity()), (second, _truth(40.0))])
    between = _frame(FIN, 20.0, 3)
    beyond = _frame(FIN, 120.0, 5)
    inside = target.sees(_truth(20.0).apply(between.points))
    outside = target.sees(_truth(120.0).apply(beyond.points))
    assert inside.mean() > 0.95
    assert outside.mean() < 0.6
    bare = DenseTarget(target.points, target.normals, target.edges)
    assert bare.sees(_truth(120.0).apply(beyond.points)).all()


# --- no reference nearer than the gate ------------------------------------------

#: A step a turntable makes between frames: well inside the fit's gate.
SLOW = 0.4


def _off_mm(pose: Rigid, frame: DenseFrame, mm: float) -> float:
    """How far a placement puts the frame's centre from one ``mm`` along the plate."""
    centre = frame.points[frame.even()].mean(axis=0)
    return float(np.linalg.norm(Motion.of(pose).apply(centre) - _truth(mm).apply(centre)))


def _held_slowly(count: int) -> tuple[DenseReferences, list[DenseFrame]]:
    """Frames ``SLOW`` apart along the plate, each held where it truly is."""
    held = DenseReferences()
    made = [_frame(FIN, at * SLOW, at + 1) for at in range(count)]
    for at, frame in enumerate(made):
        held.admit(at, frame, _truth(at * SLOW).rigid())
    return held, made


def _fitted_against(monkeypatch) -> list[DenseTarget]:
    """Every reference a fit is made against from here on, in order."""
    seen: list[DenseTarget] = []
    inner = fit_pair  # what the tracker's module holds until it is replaced below

    def noted(frame, target, seed=None, **kwargs):
        seen.append(target)
        return inner(frame, target, seed, **kwargs)

    monkeypatch.setattr(dense_track, "fit_pair", noted)
    return seen


def test_a_reference_too_near_is_replaced_and_the_answer_is_in_the_asked_frames_coordinates(
    monkeypatch,
):
    held, made = _held_slowly(6)
    against = _fitted_against(monkeypatch)
    offered = _frame(FIN, 6 * SLOW, 7)
    assert SLOW < FAR_MM < 4 * SLOW
    fit = held.fit(offered, (5,), None, _truth(SLOW).rigid(), backend="scipy")
    assert fit is not None and fit.held_back == 0
    assert held.fits == 1
    # Frames 5, 4 and 3 are 0.4, 0.8 and 1.2 mm of view away; frame 2, at 1.6, stands in.
    assert against[-1].view == made[2].view
    assert _off_mm(fit.transform, offered, SLOW) < 0.05
    # A frame asked for from far enough is the one fitted against.
    far = held.fit(offered, (1,), None, _truth(5 * SLOW).rigid(), backend="scipy")
    assert far is not None and against[-1].view == made[1].view
    assert _off_mm(far.transform, offered, 5 * SLOW) < 0.05


def test_with_nothing_far_enough_held_the_reference_is_the_one_asked_for(monkeypatch):
    held, made = _held_slowly(3)
    against = _fitted_against(monkeypatch)
    offered = _frame(FIN, 3 * SLOW, 4)
    fit = held.fit(offered, (2,), None, _truth(SLOW).rigid(), backend="scipy")
    assert fit is not None and against[-1].view == made[2].view
    poses = [_truth(at * SLOW).rigid() for at in (1, 2)]
    both = held.fit(offered, (1, 2), poses, _truth(3 * SLOW).rigid(), backend="scipy")
    assert both is not None
    assert [view for _, view in against[-1].views] == [made[1].view, made[2].view]
    # Frames held without their poses are never more than the references they are asked to be.
    unplaced = DenseReferences()
    for at in range(6):
        unplaced.admit(at, _frame(FIN, at * SLOW, at + 1))
    fit = unplaced.fit(_frame(FIN, 6 * SLOW, 7), (5,), None, _truth(SLOW).rigid(), backend="scipy")
    assert fit is not None and against[-1].view == _frame(FIN, 5 * SLOW, 6).view


def test_the_near_frames_of_a_reference_of_several_are_replaced_or_left_out(monkeypatch):
    held, made = _held_slowly(6)
    against = _fitted_against(monkeypatch)
    offered = _frame(FIN, 6 * SLOW, 7)
    here = _truth(6 * SLOW).rigid()

    def poses(frames: tuple[int, ...]) -> list[Rigid]:
        return [_truth(at * SLOW).rigid() for at in frames]

    def members() -> list[object]:
        return [view for _, view in against[-1].views]

    # Frame 0 is far and stays; frame 5 is near and frame 2, the most recent far one, replaces it.
    fit = held.fit(offered, (0, 5), poses((0, 5)), here, backend="scipy")
    assert fit is not None and fit.held_back == 0
    assert members() == [made[0].view, made[2].view]
    assert _off_mm(fit.transform, offered, 6 * SLOW) < 0.05
    # All three near: replaced by the three far ones, the most recent first.
    fit = held.fit(offered, (3, 4, 5), poses((3, 4, 5)), here, backend="scipy")
    assert fit is not None
    assert members() == [made[2].view, made[1].view, made[0].view]
    assert _off_mm(fit.transform, offered, 6 * SLOW) < 0.05
    # Every far frame is a member already: the near one is left out.
    fit = held.fit(offered, (0, 1, 2, 5), poses((0, 1, 2, 5)), here, backend="scipy")
    assert fit is not None
    assert members() == [made[0].view, made[1].view, made[2].view]


def test_a_frame_looking_elsewhere_does_not_stand_in(monkeypatch):
    held = DenseReferences()
    back, elsewhere, beside = _frame(FIN, 0.0, 1), _frame(FIN, 120.0, 5), _frame(FIN, 5 * SLOW, 6)
    held.admit(0, back, Rigid.identity())
    held.admit(1, elsewhere, _truth(120.0).rigid())
    held.admit(2, beside, _truth(5 * SLOW).rigid())
    against = _fitted_against(monkeypatch)
    offered = _frame(FIN, 6 * SLOW, 7)
    fit = held.fit(offered, (2,), None, _truth(SLOW).rigid(), backend="scipy")
    assert fit is not None and fit.held_back == 0
    assert against[-1].view == back.view
    assert _off_mm(fit.transform, offered, SLOW) < 0.05


# --- the tracker ---------------------------------------------------------------


def test_switched_off_the_tracker_is_the_tracker_it_was_whatever_it_is_offered():
    clouds, frames = _sweep()
    plain, offered = IncrementalTracker(backend="scipy"), IncrementalTracker(backend="scipy")
    for cloud, frame in zip(clouds, frames, strict=True):
        assert plain.offer(cloud).as_dict() == offered.offer(cloud, dense=frame).as_dict()
    assert plain.record() == offered.record()
    assert "dense" not in plain.record()


def test_switched_on_the_tracker_keeps_its_place_along_a_plate_with_one_fin():
    clouds, frames = _sweep()
    tracker = IncrementalTracker(backend="scipy", dense=True)
    for at, (cloud, frame) in enumerate(zip(clouds, frames, strict=True)):
        decision = tracker.offer(cloud, dense=frame)
        assert decision.accepted and decision.pose is not None, decision.message()
        assert _off(decision.pose, frame, at) < 0.1
        for candidate in decision.candidates:
            assert candidate.held_back == 0
            assert candidate.as_dict()["held_back"] == 0
    record = tracker.record()["dense"]
    assert isinstance(record, dict)
    assert record["fits"] >= FRAMES - 1
    assert record["retained_frames"] == FRAMES


def test_a_frame_offered_without_its_image_is_fitted_as_it_always_was():
    clouds, frames = _sweep()
    tracker = IncrementalTracker(backend="scipy", dense=True)
    assert tracker.offer(clouds[0], dense=frames[0]).accepted
    decision = tracker.offer(clouds[1])
    assert all(candidate.held_back is None for candidate in decision.candidates)
    assert tracker.record()["dense"] == {"fits": 0, "retained_frames": 1}


def _wall(seed: int) -> tuple[tuple[Point, ...], DenseFrame]:
    """A flat wall filling the picture: nothing says where along it a frame is, or how turned."""
    rows, cols = np.mgrid[0:400, 0:640]
    noise = np.random.default_rng(seed).normal(0.0, 0.05, rows.shape)
    depth = 170.0 + 0.05 * (cols - 320) + 0.03 * (rows - 200) + noise
    frame = dense_frame(depth, FACTORY_INTRINSICS, BAND)
    every = len(frame.points) // 4000
    return tuple((float(x), float(y), float(z)) for x, y, z in frame.points[::every]), frame


def test_a_frame_nothing_holds_is_left_out_and_not_placed_on_the_prediction():
    tracker = IncrementalTracker(backend="scipy", dense=True)
    first, second = _wall(1), _wall(2)
    assert tracker.offer(first[0], dense=first[1]).accepted
    decision = tracker.offer(second[0], dense=second[1])
    assert not decision.accepted and tracker.frames == 1
    formed = [candidate for candidate in decision.candidates if candidate.edge.accepted]
    assert formed
    for candidate in formed:
        assert candidate.held_back == 3
        assert candidate.failed_gates == (UNHELD_GATE,)
        assert not candidate.accepted
    # A better start holds nothing more: the coarse search is not spent on it.
    assert decision.recovery is not None and not decision.recovery.attempted
    assert "unheld" in decision.recovery.refusals[0]


def test_the_pipeline_asks_for_each_image_once_and_places_the_sweep_by_it():
    clouds, frames = _sweep()
    asked: list[int] = []

    def image(index: int) -> DenseFrame:
        asked.append(index)
        return frames[index]

    result = reconstruct_sweep(clouds, backend="scipy", joint_refinement=False, dense_frame=image)
    assert asked == list(range(FRAMES))
    assert result.positions == tuple(range(FRAMES))
    assert result.tracking is not None and "dense" in result.tracking
    for at, pose in enumerate(result.poses):
        assert _off(pose, frames[at], at) < 0.1


# --- the closures --------------------------------------------------------------


def test_closures_are_offered_by_the_chain_and_signed_by_the_fit():
    clouds, frames = _seen_from(THERE_AND_BACK)
    truth = [_truth(step * STEP).rigid() for step in THERE_AND_BACK]
    asked: list[int] = []

    def image(index: int) -> DenseFrame:
        asked.append(index)
        return frames[index]

    found = dense_closures(
        truth, clouds, image, min_index_gap=GAP, max_candidates=60, backend="scipy"
    )
    # Each of the first seven frames has a later one within the detector's 20 mm of it:
    # the same place on the way back for five, the nearest far enough on in the sweep for two.
    assert found.offered == found.tried == 7
    assert found.refused == {}
    assert [(closure.i, closure.j) for closure in found.verified] == [
        (0, 10),
        (1, 9),
        (2, 8),
        (3, 7),
        (4, 8),
        (5, 9),
        (6, 10),
    ]
    assert sorted(set(asked)) == list(range(11)) and len(asked) == 14
    for closure in found.verified:
        assert closure.moved_mm < 0.1 and closure.restart_mm == 0.0
        assert closure.matched_fraction > 0.7
        assert closure.marked_sigmas > 2 * MARKED_SIGMAS
    # In the pose graph's own convention: the true poses agree with every one.
    for residual in edge_residuals(truth, found.pose_edges()):
        assert residual.translation_error < 0.1
        assert residual.rotation_error_radians < 2e-3
    assert found.as_dict()["offered"] == 7

    few = dense_closures(
        truth, clouds, frames.__getitem__, min_index_gap=GAP, max_candidates=3, backend="scipy"
    )
    assert few.offered == 7 and few.tried == 3
    assert [(closure.i, closure.j) for closure in few.verified] == [(0, 10), (3, 7), (6, 10)]
    none = dense_closures(
        truth, clouds, frames.__getitem__, min_index_gap=11, max_candidates=60, backend="scipy"
    )
    assert none.offered == 0 and none.verified == ()


def test_a_chain_that_slid_offers_a_closure_that_is_not_signed():
    """The fit keeps its seed where edges run along the plate; that is not the fin agreeing."""
    clouds, frames = _seen_from((0, 14))
    # 39 mm apart along the plate, and a chain that has them in the same place.
    slid = [Rigid.identity(), Rigid.identity()]
    found = dense_closures(
        slid, clouds, frames.__getitem__, min_index_gap=1, max_candidates=60, backend="scipy"
    )
    assert found.offered == found.tried == 1
    assert found.verified == ()
    assert found.refused == {UNMARKED: 1}
    # Placed where they are, the chain does not offer them.
    apart = [Rigid.identity(), _truth(14 * STEP).rigid()]
    assert (
        dense_closures(
            apart, clouds, frames.__getitem__, min_index_gap=1, max_candidates=60, backend="scipy"
        ).offered
        == 0
    )


def test_two_looks_at_a_plate_with_nothing_on_it_are_not_a_closure():
    clouds, frames = _seen_from((0, 0), BARE)
    same = [Rigid.identity(), Rigid.identity()]
    found = dense_closures(
        same, clouds, frames.__getitem__, min_index_gap=1, max_candidates=60, backend="scipy"
    )
    assert found.tried == 1 and found.verified == ()
    assert found.refused == {UNMARKED: 1}


def test_the_pipeline_closes_a_sweep_there_and_back_on_the_closures_the_fit_signs():
    clouds, frames = _seen_from(THERE_AND_BACK)
    asked: list[int] = []

    def image(index: int) -> DenseFrame:
        asked.append(index)
        return frames[index]

    result = reconstruct_sweep(clouds, backend="scipy", min_index_gap=GAP, dense_frame=image)
    assert asked[:11] == list(range(11))  # the tracker, in order; then the closures' frames
    assert result.positions == tuple(range(11))
    assert result.revisits_found >= MIN_CLOSURES_TO_SPLIT
    assert result.chained_score is not None and result.optimised_score is not None
    assert result.tracking is not None
    closures = result.tracking["dense_closures"]
    assert isinstance(closures, dict)
    assert closures["offered"] == 7 and closures["refused"] == {}
    assert len(asked) == 11 + 2 * closures["tried"]
    refinement = result.joint_refinement
    assert refinement is not None and not refinement.ran and not refinement.adopted
    assert "dense fit" in refinement.statement()
    for at, (step, pose) in enumerate(zip(THERE_AND_BACK, result.poses, strict=True)):
        assert _off(pose, frames[at], step) < 0.1
