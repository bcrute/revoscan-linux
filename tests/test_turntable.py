"""scanner3d.turntable: one axis and one rate recover a synthetic sweep.

The object is a box with a dome on it, turned about a known axis by a known
rate, with noise on every point. The registration must find the axis to a
few hundredths of a degree, the centre to a fraction of a millimetre and the
rate to the fractional period, and it must do so whether the frames are
evenly spaced or timed unevenly, as the desktop application's held spacing
leaves them. The refinement stage must then measure each frame's angle where
rate x tau has it wrong, take a biased centre back to the axis, say when and
why it did not run, and give the same answer every time.
"""

from __future__ import annotations

import dataclasses
import math
import random
import sys
from collections.abc import Sequence

import pytest

from scanner3d.compute import BackendSelection, select_backend
from scanner3d.geometry import Point, Rigid, add, cross, dot, normalize, scaled, subtract
from scanner3d.pipeline import SweepReconstruction
from scanner3d.turntable import (
    TurntableModel,
    TurntableNotDetected,
    TurntableRegistration,
    TurntableUnusable,
    axis_angle,
    frame_angles,
    register_turntable,
    rotation_about,
)

AXIS: Point = normalize((0.02, 0.91, 0.41))
CENTRE: Point = (50.0, -90.0, 190.0)
RATE = 4.0  # degrees per frame interval: 90 frames per turn


def _object(rng: random.Random) -> list[Point]:
    """A 40 mm box standing on the turntable with a 15 mm dome on its lid, in mm."""
    points: list[Point] = []
    e1 = normalize((1.0, 0.0, -AXIS[0] / AXIS[2])) if abs(AXIS[2]) > 0.1 else (1.0, 0.0, 0.0)
    e2 = normalize(
        (
            AXIS[1] * e1[2] - AXIS[2] * e1[1],
            AXIS[2] * e1[0] - AXIS[0] * e1[2],
            AXIS[0] * e1[1] - AXIS[1] * e1[0],
        )
    )

    def place(u: float, v: float, h: float) -> Point:
        # u, v across the table, h up the axis; the box stands 30 mm off-centre
        return (
            CENTRE[0] + (u + 30.0) * e1[0] + v * e2[0] + h * AXIS[0],
            CENTRE[1] + (u + 30.0) * e1[1] + v * e2[1] + h * AXIS[1],
            CENTRE[2] + (u + 30.0) * e1[2] + v * e2[2] + h * AXIS[2],
        )

    for _ in range(700):
        face = rng.randrange(5)
        a, b = rng.uniform(-20.0, 20.0), rng.uniform(-20.0, 20.0)
        if face == 0:
            points.append(place(a, b, 40.0))
        elif face == 1:
            points.append(place(20.0, a, b + 20.0))
        elif face == 2:
            points.append(place(-20.0, a, b + 20.0))
        elif face == 3:
            points.append(place(a, 20.0, b + 20.0))
        else:
            points.append(place(a, -20.0, b + 20.0))
    for _ in range(300):
        theta = rng.uniform(0.0, math.pi / 2)
        phi = rng.uniform(0.0, 2 * math.pi)
        r = 15.0
        points.append(
            place(
                r * math.sin(theta) * math.cos(phi),
                r * math.sin(theta) * math.sin(phi),
                40.0 + r * math.cos(theta),
            )
        )
    return points


def _sweep(
    taus: Sequence[float], *, noise: float = 0.05, seed: int = 1, rate: float = RATE
) -> list[list[Point]]:
    """Frames of the object turned by rate * tau about AXIS through CENTRE, plus noise."""
    rng = random.Random(seed)
    body = _object(rng)
    frames = []
    for tau in taus:
        rotation = rotation_about(AXIS, rate * tau)
        turned = []
        for p in body:
            d = subtract(p, CENTRE)
            q = (
                CENTRE[0] + rotation[0][0] * d[0] + rotation[0][1] * d[1] + rotation[0][2] * d[2],
                CENTRE[1] + rotation[1][0] * d[0] + rotation[1][1] * d[1] + rotation[1][2] * d[2],
                CENTRE[2] + rotation[2][0] * d[0] + rotation[2][1] * d[1] + rotation[2][2] * d[2],
            )
            turned.append(
                (
                    q[0] + rng.gauss(0.0, noise),
                    q[1] + rng.gauss(0.0, noise),
                    q[2] + rng.gauss(0.0, noise),
                )
            )
        frames.append(turned)
    return frames


def _axis_error(result: TurntableRegistration) -> float:
    return math.degrees(math.acos(min(1.0, abs(dot(result.axis, AXIS)))))


def _off_axis(point: Point) -> float:
    """Distance from ``point`` to the true axis line."""
    d = subtract(point, CENTRE)
    along = dot(d, AXIS)
    return math.sqrt(max(0.0, dot(d, d) - along * along))


def _centre_error(result: TurntableRegistration) -> float:
    return _off_axis(result.centre)


def _rotation_errors(poses: Sequence[Rigid], taus: Sequence[float]) -> list[float]:
    """Degrees between each pose's rotation and the true one, frame 0 the reference."""
    errors = []
    for pose, tau in zip(poses, taus, strict=True):
        truth = Rigid.of(rotation_about(AXIS, -RATE * (tau - taus[0])), (0.0, 0.0, 0.0))
        errors.append(math.degrees(truth.inverse().compose(pose).rotation_angle))
    return errors


def _rms(values: Sequence[float]) -> float:
    return math.sqrt(sum(v * v for v in values) / len(values))


def _landing_error(result: TurntableRegistration, frames: Sequence[Sequence[Point]]) -> float:
    """Median distance between frame 0's points and frame k's, brought back by the poses."""
    errors = []
    origin = list(result.poses[0].apply_all(frames[0]))
    for k in range(10, len(frames), 20):
        back = list(result.poses[k].apply_all(frames[k]))
        for a, b in zip(origin[::40], back[::40], strict=True):
            errors.append(math.dist(a, b))
    errors.sort()
    return errors[len(errors) // 2]


# -- the model ----------------------------------------------------------------


def test_rotation_about_and_axis_angle_round_trip() -> None:
    axis = normalize((0.3, -0.5, 0.8))
    found, angle = axis_angle(rotation_about(axis, 37.5))
    assert angle == pytest.approx(37.5, abs=1e-9)
    assert dot(found, axis) == pytest.approx(1.0, abs=1e-9)


def test_frame_angles_are_the_index_for_even_spacing_and_the_time_otherwise() -> None:
    assert frame_angles(None, 4) == (0.0, 1.0, 2.0, 3.0)
    assert frame_angles([0.0, 0.443, 0.886, 1.329], 4) == (0.0, 1.0, 2.0, 3.0)
    uneven = frame_angles([0.0, 0.5, 1.0, 2.0, 2.5, 3.5], 6)
    assert uneven[0] == 0.0
    assert uneven[3] == pytest.approx(4.0)  # 2.0 s is four median intervals of 0.5 s
    assert uneven != (0.0, 1.0, 2.0, 3.0, 4.0, 5.0)


# -- registration -------------------------------------------------------------


def test_an_even_sweep_is_registered_to_the_axis_the_centre_and_the_fractional_period() -> None:
    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    assert _axis_error(result) < 0.05
    assert _centre_error(result) < 0.3
    assert result.frames_per_turn == pytest.approx(90.0, abs=0.05)
    assert result.times_used is False
    assert result.pairs_used >= 20
    assert _landing_error(result, frames) < 0.15
    assert len(result.poses) == 100
    assert result.poses[0].rotation_angle == pytest.approx(0.0, abs=1e-9)


def test_an_unevenly_timed_sweep_registers_from_its_times() -> None:
    rng = random.Random(7)
    times = [0.0]
    for _ in range(99):
        times.append(times[-1] + rng.choice([0.5, 0.75, 1.0, 1.25, 1.5]))
    spacing = 0.75  # the median interval: the model's unit of tau
    taus = [t / spacing for t in times]
    frames = _sweep(taus)
    result = register_turntable(frames, period=90, times=times)
    assert result.times_used is True
    assert _axis_error(result) < 0.05
    assert _centre_error(result) < 0.3
    assert _landing_error(result, frames) < 0.15


def test_the_other_direction_of_turning_registers_too() -> None:
    frames = _sweep([-float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    assert _axis_error(result) < 0.05
    assert result.rate_degrees < 0.0 or dot(result.axis, AXIS) < 0.0
    assert _landing_error(result, frames) < 0.15


def test_the_registration_can_be_exported_like_a_sweep() -> None:
    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    record = result.as_reconstruction()
    assert isinstance(record, SweepReconstruction)
    assert record.frames == 100
    assert len(record.poses) == 100
    assert any("turntable model" in line for line in record.limitations)
    assert "frames per turn" in result.statement()
    as_dict = result.as_dict()
    assert as_dict["registration"] == "turntable"
    assert isinstance(as_dict["agreement"], list)
    # The refinement travels with it: in the statement, the limitations and the record.
    assert "angles and centre then refined from the frames" in result.statement()
    assert any("refined from the frames" in line for line in record.limitations)
    refinement = as_dict["refinement"]
    assert isinstance(refinement, dict)
    assert refinement["refined"] is True
    assert refinement["reason"] is None
    assert refinement["iterations"] == 8
    assert refinement["unanchored_frames"] == 0
    assert isinstance(refinement["weighted_rms_mm"], float)
    assert as_dict["centre_mm"] == list(result.centre)
    assert record.poses == result.poses


# -- refusals -----------------------------------------------------------------


def test_frames_that_do_not_repeat_are_not_a_turntable() -> None:
    frames = _sweep([float(k) for k in range(30)])
    with pytest.raises(TurntableNotDetected):
        register_turntable(frames)  # no raws, no period: nothing to detect a turn from
    with pytest.raises(TurntableNotDetected):
        register_turntable(frames, raws=[], depth_scale=0.005)


def test_too_few_frames_are_refused() -> None:
    frames = _sweep([float(k) for k in range(8)])
    with pytest.raises(TurntableUnusable):
        register_turntable(frames, period=90)


def test_progress_lines_name_the_stages() -> None:
    frames = _sweep([float(k) for k in range(100)])
    lines: list[str] = []
    register_turntable(frames, period=90, on_progress=lines.append)
    assert lines[0].startswith("turntable: image period 90 frames")
    assert any("seeded from a chain" in line for line in lines)
    assert any(line.strip().startswith("round 1:") for line in lines)
    assert any(line.strip().startswith("angles:") for line in lines)
    assert any(line.strip().startswith("joint 8/8:") for line in lines)
    assert any(line.strip().startswith("refined:") for line in lines)
    assert any("frames 1 apart" in line for line in lines)
    # The report card comes after the refinement: it is the returned poses' own.
    refined_at = next(i for i, line in enumerate(lines) if line.strip().startswith("refined:"))
    agreement_at = next(i for i, line in enumerate(lines) if "frames 1 apart" in line)
    assert refined_at < agreement_at


def _identity_like(pose: Rigid) -> bool:
    return pose.rotation_angle < 1e-9 and pose.translation_magnitude < 1e-9


def test_frame_zero_is_the_reference_frame() -> None:
    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    assert _identity_like(result.poses[0])


def test_a_fit_that_runs_out_of_rounds_says_it_did_not_converge(monkeypatch) -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(100)])
    settled = register_turntable(frames, period=90)
    assert settled.converged is True
    assert settled.rounds >= 1
    assert settled.as_reconstruction().converged is True
    assert "settled in" in settled.statement()
    assert settled.as_dict()["converged"] is True

    # With no round allowed to count as settled, the budget runs out and the
    # model must say so instead of being exported as a converged fit.
    monkeypatch.setattr(turntable_module, "CONVERGED_MM", -1.0)
    monkeypatch.setattr(turntable_module, "MAX_ROUNDS", 2)
    lines: list[str] = []
    capped = register_turntable(frames, period=90, on_progress=lines.append)
    assert capped.converged is False
    assert capped.rounds == 2
    assert capped.as_reconstruction().converged is False
    assert "NOT converged" in capped.statement()
    assert capped.as_dict()["converged"] is False
    assert any("not converged" in line for line in lines)


def test_a_pair_that_loses_its_correspondences_is_skipped_not_fatal(monkeypatch) -> None:
    # A real ball-pair capture raised this from one 60-degree pair and the whole
    # registration died with a traceback instead of doing without that pair.
    import scanner3d.turntable as turntable_module
    from scanner3d.icp_plane import IcpPlaneCorrespondencesInsufficient

    frames = _sweep([float(k) for k in range(100)])
    original = turntable_module.icp_point_to_plane
    seeded = {"calls": 0, "refused": 0}

    def losing_every_seventh(source, target, **kwargs):
        if "initial" in kwargs:
            seeded["calls"] += 1
            if seeded["calls"] % 7 == 0:
                seeded["refused"] += 1
                raise IcpPlaneCorrespondencesInsufficient("no partner inside the gate")
        return original(source, target, **kwargs)

    monkeypatch.setattr(turntable_module, "icp_point_to_plane", losing_every_seventh)
    result = register_turntable(frames, period=90)
    assert seeded["refused"] >= 1
    assert result.converged is True


# -- the refinement -----------------------------------------------------------


def _toward_and_across(centre: Point, axis: Point) -> tuple[Point, Point]:
    """Across the axis: toward the camera at the origin, and axis x toward."""
    away = scaled(centre, -1.0)
    toward = normalize(subtract(away, scaled(axis, dot(away, axis))))
    return toward, cross(axis, toward)


def test_angles_that_delivery_times_have_wrong_are_measured_from_the_frames() -> None:
    # This scanner takes its frames nearly evenly but delivers them in pairs, so
    # rate x tau from delivery times alternates about the truth. Here the frames
    # are taken evenly and their times are wrong by 0.3 of an interval,
    # alternately late and early.
    true_taus = [float(k) for k in range(100)]
    times = [k + 0.3 * (-1) ** k for k in range(100)]
    frames = _sweep(true_taus)
    result = register_turntable(frames, period=90, times=times)
    refinement = result.refinement
    assert result.times_used is True
    assert refinement is not None
    assert refinement.refined is True
    unrefined = TurntableModel(
        result.axis, refinement.model_centre, result.rate_degrees, frame_angles(times, 100)
    )
    before = _rotation_errors([unrefined.pose(k) for k in range(100)], true_taus)
    after = _rotation_errors(result.poses, true_taus)
    # At 90 frames per turn some lags are an odd number of frames, so the pairs
    # join odd frames to even ones and the offset between them is measured.
    assert refinement.unanchored_frames == 0
    # rate x tau is 2.6 degrees out at worst here; the frames' own angles 0.02
    assert max(before) > 2.0
    assert max(after) < 0.1
    assert _rms(after) < _rms(before) / 20
    assert refinement.angle_change_max_degrees > 2.0
    assert _landing_error(result, frames) < 0.15


def test_the_refined_centre_lies_on_the_axis_where_the_model_left_it_off(monkeypatch) -> None:
    # This fixture's frames are the same points every time, so the direct
    # estimators land its centre 0.003 mm off the axis. On a rendered sweep with
    # exact truth they sat 0.24-0.28 mm off; that bias is handed to the
    # refinement here by hand, 0.25 mm toward the camera and 0.15 across, and
    # the refinement must take the centre back to the axis.
    import scanner3d.turntable as turntable_module

    original = turntable_module._refine

    def biased(full, model, report):
        toward, across = _toward_and_across(model.centre, model.axis)
        shifted = add(model.centre, add(scaled(toward, 0.25), scaled(across, 0.15)))
        return original(full, dataclasses.replace(model, centre=shifted), report)

    monkeypatch.setattr(turntable_module, "_refine", biased)
    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    refinement = result.refinement
    assert refinement is not None
    assert refinement.refined is True
    assert _off_axis(refinement.model_centre) > 0.28
    assert _centre_error(result) < 0.01  # 0.002 mm on this fixture
    assert refinement.centre_change_mm == pytest.approx(math.hypot(0.25, 0.15), abs=0.01)
    assert refinement.centre_toward_camera_mm == pytest.approx(-0.25, abs=0.01)
    assert refinement.centre_across_mm == pytest.approx(-0.15, abs=0.01)
    assert _landing_error(result, frames) < 0.15


def test_without_scipy_the_refinement_is_skipped_and_says_so(monkeypatch) -> None:
    # numpy but no scipy: the numpy backend fits the model, and the refinement,
    # which needs scipy's KD-tree and sparse solver, does not run.
    monkeypatch.setitem(sys.modules, "scipy.spatial", None)
    frames = _sweep([float(k) for k in range(100)])
    lines: list[str] = []
    result = register_turntable(frames, period=90, on_progress=lines.append)
    refinement = result.refinement
    assert result.backend == "numpy"
    assert refinement is not None
    assert refinement.refined is False
    assert refinement.reason is not None
    assert "scipy.spatial is not importable here" in refinement.reason
    assert "angles and centre NOT refined because scipy.spatial is not importable" in (
        result.statement()
    )
    assert any("NOT refined" in line for line in result.as_reconstruction().limitations)
    assert result.as_dict()["refinement"] == refinement.as_dict()
    assert any(line.strip().startswith("angles and centre not refined:") for line in lines)
    # The poses are the model's own: rate x tau about its own centre.
    assert result.centre == refinement.model_centre
    model = TurntableModel(result.axis, result.centre, result.rate_degrees, frame_angles(None, 100))
    assert result.poses == tuple(model.pose(k) for k in range(100))


def test_the_pure_python_backend_skips_the_refinement_and_says_so(monkeypatch) -> None:
    # The pure-python backend's own alignments would take minutes here, and the
    # decision is taken on the backend's name, so the selection is stood in:
    # called "python", computing as "auto" would.
    import scanner3d.turntable as turntable_module

    real = select_backend("auto")
    monkeypatch.setattr(
        turntable_module,
        "select_backend",
        lambda requested: BackendSelection(requested, "python", "stood in", real.backend),
    )
    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    refinement = result.refinement
    assert result.backend == "python"
    assert refinement is not None
    assert refinement.refined is False
    assert "angles and centre NOT refined because the pure-python backend was selected" in (
        result.statement()
    )
    assert result.as_dict()["refinement"] == refinement.as_dict()
    model = TurntableModel(result.axis, result.centre, result.rate_degrees, frame_angles(None, 100))
    assert result.poses == tuple(model.pose(k) for k in range(100))


def test_the_refinement_can_be_declined() -> None:
    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90, refine=False)
    refinement = result.refinement
    assert refinement is not None
    assert refinement.refined is False
    assert refinement.reason == "it was not requested"
    assert "NOT refined because it was not requested" in result.statement()
    assert result.centre == refinement.model_centre


def test_the_refinement_gives_the_same_answer_every_time() -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(100)])
    result = register_turntable(frames, period=90)
    refinement = result.refinement
    assert refinement is not None
    assert refinement.refined is True
    # The model the stage was handed, rebuilt from the record, refined again.
    model = TurntableModel(
        result.axis, refinement.model_centre, result.rate_degrees, frame_angles(None, 100)
    )
    again, record = turntable_module._refine(frames, model, lambda _line: None)
    assert record == refinement
    assert again.centre == result.centre
    assert tuple(again.pose(k) for k in range(100)) == result.poses


def test_odd_frames_are_tied_in_even_where_every_angle_lag_is_even() -> None:
    # About 254 frames per turn, as this scanner turns: the angle lags round
    # to 2, 6, 14, 32 and 42 frames, all even, which on their own join odd
    # frames to odd ones only. The neighbour lag the stage always adds ties
    # every odd frame to an even one, so an offset common to all odd frames -
    # what delivery times give this scanner, which delivers frames in pairs -
    # is measured and removed rather than kept.
    import numpy as np

    import scanner3d.turntable as turntable_module

    rate = 360.0 / 253.5
    per_turn = 405 * 253.5 / 404  # what the stage takes from a 405-frame sweep at 253.5 per turn
    assert 1 in turntable_module._index_lags(turntable_module.ANGLE_LAGS_DEGREES, per_turn)
    assert all(
        lag % 2 == 0
        for lag in turntable_module._index_lags(turntable_module.ANGLE_LAGS_DEGREES, per_turn)
        if lag != 1
    )
    frames = _sweep([float(k) for k in range(60)], rate=rate)
    surfaces = [turntable_module._surface(frame) for frame in frames]
    # Odd frames a third of an interval late, as paired delivery times put them.
    start = np.radians([rate * (k + (0.3 if k % 2 else 0.0)) for k in range(60)])
    axis, centre = np.asarray(AXIS), np.asarray(CENTRE)
    lines: list[str] = []
    angles, pairs, unanchored = turntable_module._angle_graph(
        surfaces, axis, centre, start, per_turn, lines.append
    )
    assert pairs > 0
    assert unanchored == 0
    truth = np.radians([rate * k for k in range(60)])
    odd_error = np.degrees(np.abs(np.asarray(angles)[1::2] - truth[1::2]))
    assert float(np.max(odd_error)) < 0.05  # started 0.43 degrees out


def test_frames_joined_to_frame_zero_by_no_pair_are_counted_not_claimed() -> None:
    import scanner3d.turntable as turntable_module

    record = turntable_module.TurntableRefinement(
        refined=True, reason=None, model_centre=CENTRE, weighted_rms_mm=0.05, unanchored_frames=30
    )
    assert "30 frames are joined to frame 0 by no chain of measured pairs" in record.clause(
        "delivery times"
    )
    assert record.as_dict()["unanchored_frames"] == 30
