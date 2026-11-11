"""Whether a registered sweep agrees with itself, judged by the frames alone.

The fixture is a synthetic turntable sweep of one and a bit turns, so the
revisit exists by construction and the camera's true pose in the model frame
is known exactly. Every test here says what a consistent registration reads,
what a bent one reads, and what a sweep with no revisit reads - the third
because a check that could not run must not read as one that passed.
"""

from __future__ import annotations

import math
import struct

import pytest

from scanner3d import coherence
from scanner3d.cli import DEPTH_SCALE_METRES
from scanner3d.coherence import (
    CoherenceNotAllowed,
    camera_orbit,
    check_coherence,
    image_period,
    period_agreement,
)
from scanner3d.errors import DoctorStatus
from scanner3d.geometry import Rigid, rotation_about_axis
from scanner3d.preparation import DepthBand
from scanner3d.simulate import FACTORY_INTRINSICS, Box, Shape, Sphere, turntable_sweep

#: The spindle: vertical in the camera's frame, standing 180 out and to the
#: right of the optical axis, which on this unit's intrinsics is near the left
#: edge of the image - so the scene stays in view all the way round.
AXIS = (0.0, 1.0, 0.0)
THROUGH = (50.0, 0.0, 180.0)
TURN = 16
EXTRA = 6
IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
BAND = DepthBand(near=100.0, far=260.0)


@pytest.fixture(scope="module")
def sweep() -> tuple[list[bytes], list[Rigid]]:
    """One turn plus six frames, with each frame's CAMERA pose in the model frame.

    :func:`turntable_sweep` moves the SCENE by each returned pose, so the
    camera's pose in the frame of the first view is that pose's inverse - the
    direction :func:`scanner3d.pipeline.reconstruct_sweep` returns.
    """
    shapes: list[Shape] = [
        Box(half_extents=(20.0, 10.0, 12.0), pose=Rigid.of(IDENTITY, (60.0, 8.0, 175.0))),
        Sphere(centre=(35.0, -6.0, 185.0), radius=12.0),
    ]
    frames, scene_poses = turntable_sweep(shapes, frames=TURN, axis=AXIS, through=THROUGH)
    raws = [frame.raw for frame in frames] + [frame.raw for frame in frames[:EXTRA]]
    poses = [pose.inverse() for pose in scene_poses] + [
        pose.inverse() for pose in scene_poses[:EXTRA]
    ]
    return raws, poses


def test_a_sweep_that_comes_back_around_has_its_period_read_from_the_images(sweep):
    raws, _ = sweep
    estimate = image_period(raws, depth_scale=DEPTH_SCALE_METRES, min_lag=8)
    assert estimate is not None
    assert estimate.period == TURN
    # A revisit is the same image, so it matches better than the frame's own
    # neighbour; the last sampled frame of this one-and-a-bit-turn sweep has
    # no revisit at all, and is what the credibility rule exists to drop.
    credible = [sample for sample in estimate.samples if sample.credible]
    assert 2 * len(credible) >= len(estimate.samples)
    for sample in credible:
        assert sample.lag == TURN
        assert sample.adjacent is not None
        assert sample.match < sample.adjacent
        assert sample.match < 0.05


#: Distinct views in two turns of the off-step sweep: 16.5 frames a turn.
OFF_STEP = 33


@pytest.fixture(scope="module")
def off_step_views() -> list[bytes]:
    """Thirty-three views round one turn; every second one is a 16.5-frame turn.

    A sweep that steps through them two at a time comes back to within half a
    step of a view after one turn and exactly onto it after two - a real
    turntable's case whenever the turn is not a whole number of frames.
    """
    shapes: list[Shape] = [
        Box(half_extents=(20.0, 10.0, 12.0), pose=Rigid.of(IDENTITY, (60.0, 8.0, 175.0))),
        Sphere(centre=(35.0, -6.0, 185.0), radius=12.0),
    ]
    frames, _ = turntable_sweep(shapes, frames=OFF_STEP, axis=AXIS, through=THROUGH)
    return [frame.raw for frame in frames]


@pytest.mark.parametrize("count", [40, 56], ids=["past two turns", "past three turns"])
def test_the_period_is_the_first_revisit_though_a_later_turn_matches_better(off_step_views, count):
    raws = [off_step_views[(2 * index) % OFF_STEP] for index in range(count)]
    # The two-turn match is the same image, so it is the best match there is
    # for every sampled frame that can reach it ...
    assert raws[0] == raws[OFF_STEP]
    estimate = image_period(raws, depth_scale=DEPTH_SCALE_METRES, min_lag=8)
    assert estimate is not None
    # ... and the period is still one turn, read from every sample.
    assert estimate.period in (16, 17)
    assert len(estimate.samples) == 5
    for sample in estimate.samples:
        assert sample.credible
        assert sample.lag in (16, 17)
        assert sample.best_frame == sample.frame + sample.lag


def test_consistent_poses_agree_across_one_period(sweep):
    raws, poses = sweep
    report = period_agreement(
        raws,
        poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        period=TURN,
        depth_band=BAND,
    )
    assert report.coherent is True
    assert report.agreement is not None and report.agreement > 0.95
    for pair in report.pairs:
        assert pair.revisit - pair.frame == TURN
        assert abs(pair.median_offset) < 0.1
    assert report.statement().startswith("coherent")
    assert report.as_dict()["coherent"] is True


@pytest.mark.parametrize(
    "bend",
    [
        rotation_about_axis(AXIS, math.radians(20.0), through=THROUGH),
        Rigid.of(IDENTITY, (0.0, 0.0, 5.0)),
    ],
    ids=["second lap turned 20 degrees", "second lap pushed 5 deeper"],
)
def test_poses_that_disagree_with_their_own_revisits_are_incoherent(sweep, bend):
    raws, poses = sweep
    bent = list(poses[:TURN]) + [bend.compose(pose) for pose in poses[TURN:]]
    report = period_agreement(
        raws,
        bent,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        period=TURN,
        depth_band=BAND,
    )
    assert report.coherent is False
    assert report.agreement is not None and report.agreement < 0.75
    assert report.statement().startswith("INCOHERENT")


def test_check_coherence_reads_the_period_and_then_judges(sweep):
    raws, poses = sweep
    report = check_coherence(
        raws,
        poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        depth_band=BAND,
    )
    # The default minimum lag is for real sweeps of hundreds of frames; this
    # one is sixteen frames a turn, so the period is found only when asked at
    # a lag the sweep can hold.
    if report.period is None:
        pytest.skip("the default minimum lag exceeds this synthetic sweep's period")
    assert report.period == TURN
    assert report.coherent is True
    assert report.estimate is not None


@pytest.mark.parametrize(
    "translation,expected",
    [((0.0, 0.0, 0.0), True), ((0.0, 0.0, 5.0), False), ((5000.0, 0.0, 0.0), None)],
)
def test_final_check_uses_actual_matches_and_never_passes_unprojectable_pairs(
    monkeypatch, translation, expected
):
    raws = [struct.pack("<H", 30000) * (640 * 400)] * 10
    poses = [Rigid.identity()] * 10
    poses[9] = Rigid.of(IDENTITY, translation)
    estimate = coherence.PeriodEstimate(
        period=4,
        samples=tuple(
            coherence.PeriodSample(frame=a, best_frame=b, lag=b - a, match=0.0, adjacent=1.0)
            for a, b in ((0, 4), (1, 9), (2, 6))
        ),
    )

    def matched(frames, *, depth_scale, samples):
        assert frames == raws and depth_scale == DEPTH_SCALE_METRES
        assert samples == 25
        return estimate

    monkeypatch.setattr(coherence, "image_period", matched)
    # The old fixed-lag sampler never reaches frame 9 and falsely passes.
    legacy = period_agreement(
        raws,
        poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        period=4,
        depth_band=BAND,
    )
    assert legacy.coherent is True
    checked = check_coherence(
        raws, poses, intrinsics=FACTORY_INTRINSICS, depth_scale=DEPTH_SCALE_METRES, depth_band=BAND
    )
    assert checked.coherent is expected
    assert checked.period == 4  # Descriptive, not an invented constant lag.
    assert checked.as_dict()["pair_selection"] == "actual_image_match"
    assert checked.as_dict()["requested_image_samples"] == 25
    if expected is None:
        assert checked.uncheckable_pairs == ((1, 9),)
        assert "not checkable" in checked.statement()
    else:
        assert [(p.frame, p.revisit) for p in checked.pairs] == [(0, 4), (1, 9), (2, 6)]
        assert not checked.uncheckable_pairs


@pytest.mark.parametrize("agreement,expected", [(0.5, False), (0.95, None)])
def test_missing_projection_cannot_hide_failure_or_establish_pass(agreement, expected):
    report = coherence.CoherenceReport(
        period=100,
        tolerance=1.5,
        required_agreement=0.75,
        pairs=(coherence.PeriodPair(0, 100, 200, 0.0, agreement),),
        pair_selection="actual_image_match",
        requested_image_samples=25,
        uncheckable_pairs=((20, 121),),
    )
    assert report.coherent is expected
    saved = report.as_dict()
    assert saved["coherent"] is expected
    assert saved["uncheckable_pairs"] == [[20, 121]]
    assert saved["schema_version"] == 2
    assert report.statement().startswith("INCOHERENT" if expected is False else "not checkable")


def test_a_sweep_under_one_turn_has_no_period_and_is_not_checkable(sweep):
    raws, poses = sweep
    partial = raws[: TURN - 4]
    assert image_period(partial, depth_scale=DEPTH_SCALE_METRES, min_lag=4) is None
    report = check_coherence(
        partial,
        poses[: TURN - 4],
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
    )
    assert report.period is None
    assert report.coherent is None
    assert report.agreement is None
    assert "not checkable" in report.statement()
    assert report.as_dict()["coherent"] is None


def _moved(sweep: tuple[list[bytes], list[Rigid]], by: float) -> list[bytes]:
    """The sweep with the subject lifted and put back ``by`` mm nearer after the first turn."""
    raws, _ = sweep
    shapes: list[Shape] = [
        Box(half_extents=(20.0, 10.0, 12.0), pose=Rigid.of(IDENTITY, (60.0, 8.0, 175.0 - by))),
        Sphere(centre=(35.0, -6.0, 185.0 - by), radius=12.0),
    ]
    frames, _ = turntable_sweep(shapes, frames=TURN, axis=AXIS, through=THROUGH)
    return raws[:TURN] + [frame.raw for frame in frames[:EXTRA]]


def test_poses_that_leave_and_come_back_are_paired_and_neighbours_are_not(sweep):
    _, poses = sweep
    # 22.5 degrees a frame: two frames on the view has left, sixteen on it is back.
    assert coherence.pose_revisits(poses) == [(k, k + TURN) for k in range(EXTRA)]
    # Under one turn nothing comes back, and frames that never left do not count.
    assert coherence.pose_revisits(poses[: TURN - 4]) == []
    assert coherence.pose_revisits([Rigid.identity() for _ in range(30)]) == []


def test_frames_given_the_same_pose_and_holding_the_same_image_agree(sweep):
    raws, poses = sweep
    report = coherence.pose_agreement(
        raws, poses, intrinsics=FACTORY_INTRINSICS, depth_scale=DEPTH_SCALE_METRES, depth_band=BAND
    )
    assert report.pair_selection == "pose_match"
    assert len(report.pairs) == EXTRA
    assert report.agreement is not None and report.agreement > 0.95
    assert report.coherent is True
    assert report.statement().startswith("frames given the same pose hold the same image")


def test_a_subject_moved_part_way_is_incoherent_though_no_image_repeats(sweep):
    _, poses = sweep
    raws = _moved(sweep, 8.0)
    # The image-matched check has nothing to compare: the moved subject never
    # shows the first turn's image again.
    blind = check_coherence(
        raws,
        poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        depth_band=BAND,
        pose_matched=False,
    )
    assert blind.coherent is None
    assert blind.pose_matched is None
    assert blind.as_dict()["pose_matched"] is None

    report = check_coherence(
        raws, poses, intrinsics=FACTORY_INTRINSICS, depth_scale=DEPTH_SCALE_METRES, depth_band=BAND
    )
    assert report.coherent is False
    assert report.pose_matched is not None
    assert report.pose_matched.agreement is not None and report.pose_matched.agreement < 0.5
    assert report.statement().startswith(
        "INCOHERENT: frames given the same pose hold different images"
    )
    text = report.refusal_text()
    assert text.startswith("RECONSTRUCTION REFUSED. Frames that were given the same pose")
    assert coherence.MOVED_ADVICE in text
    assert coherence.INCOHERENT_ADVICE not in text
    saved = report.as_dict()
    assert saved["coherent"] is False
    converse = saved["pose_matched"]
    assert isinstance(converse, dict)
    assert converse["pair_selection"] == "pose_match"
    assert converse["coherent"] is False


def _moved_whole(by: float) -> list[bytes]:
    """The whole sweep again, with the subject ``by`` mm nearer from the first frame."""
    shapes: list[Shape] = [
        Box(half_extents=(20.0, 10.0, 12.0), pose=Rigid.of(IDENTITY, (60.0, 8.0, 175.0 - by))),
        Sphere(centre=(35.0, -6.0, 185.0 - by), radius=12.0),
    ]
    frames, _ = turntable_sweep(shapes, frames=TURN, axis=AXIS, through=THROUGH)
    return [frame.raw for frame in frames] + [frame.raw for frame in frames[:EXTRA]]


def test_one_piece_gets_the_pairs_it_always_got(sweep):
    _, poses = sweep
    assert coherence.pose_revisits(poses, pieces=[1] * len(poses)) == coherence.pose_revisits(poses)
    with pytest.raises(CoherenceNotAllowed):
        coherence.pose_revisits(poses, pieces=[1] * (len(poses) - 1))


def test_pose_matched_pairs_are_taken_inside_a_piece_and_never_across_two(sweep):
    """Two pieces, the subject moved between them, each sound in itself.

    Frames of the two pieces hold the same poses and different images, which
    is what moving the part between pieces does and is no fault. Paired
    across the pieces they read as a moved subject; paired inside them they
    agree.
    """
    raws, poses = sweep
    both = raws + _moved_whole(8.0)
    twice = poses + poses
    pieces = [1] * len(raws) + [2] * len(raws)

    def judged(piece_of: list[int] | None) -> coherence.CoherenceReport:
        return coherence.pose_agreement(
            both,
            twice,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE_METRES,
            depth_band=BAND,
            pieces=piece_of,
        )

    across = judged(None)
    inside = judged(pieces)

    assert across.coherent is False
    assert any(pieces[pair.frame] != pieces[pair.revisit] for pair in across.pairs)
    assert inside.coherent is True
    assert all(pieces[pair.frame] == pieces[pair.revisit] for pair in inside.pairs)
    assert {pieces[pair.frame] for pair in inside.pairs} == {1, 2}


def test_a_subject_moved_inside_one_of_two_pieces_is_refused(sweep):
    raws, poses = sweep
    both = raws + _moved(sweep, 8.0)
    pieces = [1] * len(raws) + [2] * len(raws)

    report = check_coherence(
        both,
        poses + poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
        depth_band=BAND,
        pieces=pieces,
    )

    assert report.pose_matched is not None
    assert report.pose_matched.coherent is False
    disagreeing = [pair for pair in report.pose_matched.pairs if pair.within_tolerance < 0.75]
    assert disagreeing and all(pair.frame >= len(raws) for pair in disagreeing)
    assert report.coherent is False


def test_the_piece_of_each_placed_frame_is_read_from_the_sequence():
    from types import SimpleNamespace
    from typing import cast

    from scanner3d.capture_sequence import CaptureSequence
    from scanner3d.pieces import piece_numbers

    frames = [SimpleNamespace(index=index) for index in (0, 1, 2, 5, 6, 7, 8)]
    sequence = SimpleNamespace(
        frames=tuple(frames),
        as_pieces=lambda: (
            SimpleNamespace(
                number=1, segment=None, started_by="capture", frames=frames[:3], join=None
            ),
            SimpleNamespace(
                number=2, segment="piece_0002", started_by="pause", frames=frames[3:6], join=None
            ),
        ),
    )

    # Positions in the frame list, for the frames a registration placed; the
    # last frame is in no piece.
    assert piece_numbers(cast(CaptureSequence, sequence), [0, 2, 3, 5, 6]) == (1, 1, 2, 2, 0)


def test_pose_matched_pairs_that_agree_do_not_make_an_unchecked_sweep_coherent(sweep):
    raws, poses = sweep
    report = check_coherence(
        raws, poses, intrinsics=FACTORY_INTRINSICS, depth_scale=DEPTH_SCALE_METRES, depth_band=BAND
    )
    if report.period is not None:
        pytest.skip("this synthetic sweep's period was found at the default minimum lag")
    assert report.pose_matched is not None and report.pose_matched.coherent is True
    assert report.coherent is None
    assert "not checkable" in report.statement()
    assert "frames given the same pose hold the same image too" in report.statement()


def test_frames_and_poses_that_do_not_pair_are_refused(sweep):
    raws, poses = sweep
    with pytest.raises(CoherenceNotAllowed):
        check_coherence(
            raws,
            poses[:-1],
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE_METRES,
        )
    with pytest.raises(CoherenceNotAllowed):
        period_agreement(
            raws,
            poses,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE_METRES,
            period=len(raws),
        )


def test_the_camera_orbit_reads_the_turntable_axis_from_consistent_poses(sweep):
    _, poses = sweep
    orbit = camera_orbit(poses[:TURN])
    assert orbit is not None
    # The camera sits at the origin of its own frame, so its orbit radius is the
    # distance from the origin to the spindle.
    assert orbit.radius == pytest.approx(math.hypot(THROUGH[0], THROUGH[2]), abs=0.01)
    assert abs(orbit.axis[1]) == pytest.approx(1.0, abs=1e-6)
    assert orbit.residual_median < 1e-6
    assert orbit.out_of_plane_rms < 1e-6
    assert orbit.centre == pytest.approx(THROUGH, abs=0.01)
    assert orbit.poses == TURN


def test_poses_that_do_not_orbit_give_no_circle():
    assert camera_orbit([Rigid.identity() for _ in range(12)]) is None
    line = [Rigid.of(IDENTITY, (float(index), 0.0, 0.0)) for index in range(12)]
    assert camera_orbit(line) is None
    assert camera_orbit([Rigid.identity() for _ in range(5)]) is None


def test_an_incoherent_report_refuses_with_its_statement_and_the_advice():
    report = coherence.CoherenceReport(
        period=100,
        tolerance=1.5,
        required_agreement=0.75,
        pairs=(coherence.PeriodPair(0, 100, 200, 0.0, 0.4),),
    )
    assert report.coherent is False
    text = report.refusal_text()
    assert text.startswith("RECONSTRUCTION REFUSED.")
    assert report.statement() in text
    assert coherence.INCOHERENT_ADVICE in text

    refusal = coherence.RegistrationIncoherent(report)
    assert str(refusal) == text
    assert refusal.report is report
    assert refusal.status is DoctorStatus.UNSUPPORTED_MODE
