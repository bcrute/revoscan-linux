"""scanner3d.turntable: one axis and one rate recover a synthetic sweep.

The object is a box with a dome on it, turned about a known axis by a known
rate, with noise on every point. The registration must find the axis to a
few hundredths of a degree, the centre to a fraction of a millimetre and the
rate to the fractional period, and it must do so whether the frames are
evenly spaced or timed unevenly, as the desktop application's held spacing
leaves them. The refinement stage must then measure each frame's angle where
rate x tau has it wrong, take a biased centre back to the axis, say when and
why it did not run, and give the same answer every time. Its joint solve must
say how it ended (converged, out of steps, or diverged with the best iterate
kept), name what the frames cannot tell it - a subject the turn leaves
unchanged, a frame in no pair, a direction no pair determines - and hold that
at its prior instead of fitting noise.
"""

from __future__ import annotations

import dataclasses
import math
import random
import re
import sys
from collections.abc import Callable, Sequence
from itertools import pairwise
from typing import Any

import pytest

from scanner3d.compute import BackendSelection, select_backend
from scanner3d.geometry import Point, Rigid, add, cross, dot, normalize, scaled, subtract
from scanner3d.pipeline import SweepReconstruction
from scanner3d.turntable import (
    LagAgreement,
    TurntableModel,
    TurntableNotDetected,
    TurntableRegistration,
    TurntableUnusable,
    axis_angle,
    frame_angles,
    paired_delivery,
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
    taus: Sequence[float],
    *,
    noise: float = 0.05,
    seed: int = 1,
    rate: float = RATE,
    subject: Callable[[random.Random], list[Point]] = _object,
) -> list[list[Point]]:
    """Frames of ``subject`` (the box with a dome) turned by rate * tau about AXIS, plus noise."""
    rng = random.Random(seed)
    body = subject(rng)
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


def _paired_times(frames: int, *, short: float = 0.058, long: float = 0.376) -> list[float]:
    """Delivery times of frames taken evenly and handed over in pairs, as the MINI does."""
    pair = short + long
    return [pair * (k // 2) + (short if k % 2 else 0.0) for k in range(frames)]


def test_paired_delivery_is_told_from_even_jitter_and_from_a_dropped_frame() -> None:
    def gaps(times: Sequence[float]) -> list[float]:
        return [b - a for a, b in pairwise(times)]

    assert paired_delivery(gaps(_paired_times(40)))
    assert paired_delivery(gaps(_paired_times(41)))
    rng = random.Random(3)
    jittered = [0.217 * k + rng.uniform(-0.01, 0.01) for k in range(200)]
    assert not paired_delivery(gaps(jittered))
    assert not paired_delivery(gaps([0.217 * k for k in range(50)]))
    one_drop = [0.217 * k for k in range(50) if k != 20]
    assert not paired_delivery(gaps(one_drop))
    assert not paired_delivery([0.4, 1.6])


def test_frames_taken_evenly_and_delivered_in_pairs_are_read_as_frame_order() -> None:
    # On 2026-11-09 these times put the seed's rate 31% low and the
    # registration incoherent; moved back to when the frames were taken, the
    # same capture registered with 99.6% agreement at the image period.
    for frames in (40, 41):
        assert frame_angles(_paired_times(frames), frames) == tuple(float(k) for k in range(frames))


def test_a_frame_dropped_from_a_paired_sweep_keeps_its_gap() -> None:
    times = _paired_times(60)
    kept = [k for k in range(60) if k != 31]
    tau = frame_angles([times[k] for k in kept], len(kept))
    # The frame before the gap is pulled toward it; every other frame sits at
    # the index it was taken at, so the gap is still there for the model.
    for position, original in enumerate(kept):
        if original not in (30, 32):
            assert tau[position] == pytest.approx(original, abs=0.1), original
    assert tau[-1] == pytest.approx(59.0, abs=0.1)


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
    # One turn is 90 tau units, and the frames average 1/0.75 of a unit apart,
    # so the images repeat about every 68 frames: the period an image match
    # would measure, and the one the seed's rate is taken from.
    result = register_turntable(frames, period=68, times=times)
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
    # 360 degrees per image period of 90 frames, not the chain's own reading.
    assert any("4.000 degrees per frame interval from the image period" in line for line in lines)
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


def test_a_card_whose_sixty_degree_frames_land_apart_refuses_the_fit() -> None:
    import scanner3d.turntable as turntable_module

    def card(pair_mm: float | None) -> list[LagAgreement]:
        # 4 degrees a frame: the pair lag is 15 frames, the quarter 22, the turn 90.
        return [
            LagAgreement(lag=1, overlap=1.0, median_mm=0.04),
            LagAgreement(lag=15, overlap=0.5, median_mm=pair_mm),
            LagAgreement(lag=22, overlap=0.3, median_mm=2.4),
            LagAgreement(lag=90, overlap=1.0, median_mm=0.05),
        ]

    fault = turntable_module.pair_lag_fault(card(2.49), 4.0)
    assert fault is not None
    assert "60 degrees apart (15 frames) land 2.49 mm apart" in fault
    # The turn the other way round has the same lag.
    assert turntable_module.pair_lag_fault(card(2.49), -4.0) is not None
    # A sound fit's worst, the limit itself, and a lag with nothing to measure.
    assert turntable_module.pair_lag_fault(card(0.23), 4.0) is None
    assert (
        turntable_module.pair_lag_fault(card(turntable_module.PAIR_AGREEMENT_LIMIT_MM), 4.0) is None
    )
    assert turntable_module.pair_lag_fault(card(None), 4.0) is None
    # Only the pair lag is judged: the quarter turn above reads 2.4 throughout.
    assert turntable_module.pair_lag_fault(card(0.1)[2:], 4.0) is None


def test_a_fit_its_own_card_refuses_is_not_returned(monkeypatch) -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(100)])
    sound = register_turntable(frames, period=90)
    assert turntable_module.pair_lag_fault(sound.agreement, sound.rate_degrees) is None

    measured = turntable_module._agreement

    def apart(*args: Any, **options: Any) -> tuple[LagAgreement, ...]:
        return tuple(
            dataclasses.replace(entry, median_mm=2.5) if entry.lag not in (1, 90) else entry
            for entry in measured(*args, **options)
        )

    monkeypatch.setattr(turntable_module, "_agreement", apart)
    lines: list[str] = []
    with pytest.raises(TurntableUnusable, match="60 degrees apart"):
        register_turntable(frames, period=90, on_progress=lines.append)
    assert any("refused as a turntable fit" in line for line in lines)


def test_a_pair_that_loses_its_correspondences_is_skipped_not_fatal(monkeypatch) -> None:
    # A real ball-pair capture raised this from one 60-degree pair and the whole
    # registration died with a traceback instead of doing without that pair.
    import scanner3d.turntable as turntable_module
    from scanner3d.icp_plane import IcpPlaneCorrespondencesInsufficient, icp_point_to_plane

    frames = _sweep([float(k) for k in range(100)])
    # What turntable imported by name: the patch below replaces that name.
    original = icp_point_to_plane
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
    # Times can put frames where they were not taken. Strict pairing is moved
    # back before the model sees it (see the paired-delivery tests below), so
    # here every third frame is stamped 0.65 of an interval late - a pattern
    # that is not a pairing and reaches the model as it is.
    true_taus = [float(k) for k in range(100)]
    times = [k + (0.65 if k % 3 == 1 else 0.0) for k in range(100)]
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
    # rate x tau is about 2.6 degrees out at worst here; the frames' own angles 0.02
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


# -- the joint solve: how it ends, what it cannot measure, whom it pairs -------


def _across_axis() -> tuple[Point, Point]:
    """Two unit vectors square to AXIS and to each other."""
    first = normalize(cross(AXIS, (1.0, 0.0, 0.0)))
    return first, cross(AXIS, first)


def _on_axis(height: float, radius: float, angle: float) -> Point:
    """The point ``height`` up the axis from CENTRE and ``radius`` away from it, at ``angle``."""
    first, second = _across_axis()
    around = add(scaled(first, radius * math.cos(angle)), scaled(second, radius * math.sin(angle)))
    return add(add(CENTRE, scaled(AXIS, height)), around)


def _ball(offset: float = 0.0) -> Callable[[random.Random], list[Point]]:
    """A 25 mm ball 30 mm up the axis, ``offset`` mm to one side of it: 1000 points on its skin."""

    def body(rng: random.Random) -> list[Point]:
        middle = _on_axis(30.0, offset, 0.0)
        points = []
        for _ in range(1000):
            x, y, z = rng.gauss(0.0, 1.0), rng.gauss(0.0, 1.0), rng.gauss(0.0, 1.0)
            points.append(add(middle, scaled(normalize((x, y, z)), 25.0)))
        return points

    return body


def _cylinder(rng: random.Random) -> list[Point]:
    """A 20 mm radius, 60 mm tall cylinder standing on the axis: three parts wall, one lid."""
    points = []
    for _ in range(1000):
        angle = rng.uniform(0.0, 2 * math.pi)
        if rng.random() < 0.75:
            points.append(_on_axis(rng.uniform(0.0, 60.0), 20.0, angle))
        else:
            points.append(_on_axis(60.0, 20.0 * math.sqrt(rng.random()), angle))
    return points


def _plate(rng: random.Random) -> list[Point]:
    """What an empty turntable shows: a flat disc 70 mm in radius, square to the axis."""
    points = []
    for _ in range(1000):
        radius = 70.0 * math.sqrt(rng.random())
        points.append(_on_axis(0.0, radius, rng.uniform(0.0, 2 * math.pi)))
    return points


def _off_centre(first: float, second: float):
    """CENTRE moved by (first, second) mm across the axis, in the directions the solve moves it."""
    import numpy as np

    import scanner3d.turntable as turntable_module

    e1, e2 = (np.asarray(v) for v in turntable_module._basis(AXIS))
    return np.asarray(CENTRE) + first * e1 + second * e2


def _array_off_axis(centre) -> float:
    return _off_axis((float(centre[0]), float(centre[1]), float(centre[2])))


def _worst_angle_error(angles, truth, *, without=()) -> float:
    """The largest difference from the truth, in degrees, over every frame but ``without``."""
    import numpy as np

    error = np.degrees(np.abs(np.asarray(angles) - truth))
    return float(np.max(np.delete(error, list(without))))


def _joint_scene(
    frames: Sequence[Sequence[Point]],
    rate: float,
    *,
    per_turn: float | None = None,
    angle_noise: float = 0.02,
    centre_offset: tuple[float, float] = (0.25, 0.15),
) -> tuple[list[Any], Any, Any, Any, float]:
    """What the refinement hands its joint solve for these frames, turned ``rate`` per index.

    Their surfaces; a centre ``centre_offset`` mm off the axis; the true angles with
    ``angle_noise`` degrees of noise on every frame but 0; the true angles; and the frames per
    turn that _refine takes from a sweep of this length unless ``per_turn`` says otherwise.
    """
    import numpy as np

    import scanner3d.turntable as turntable_module

    count = len(frames)
    rng = random.Random(3)
    truth = np.radians([rate * k for k in range(count)])
    start = truth + np.radians([0.0] + [rng.gauss(0.0, angle_noise) for _ in range(count - 1)])
    if per_turn is None:
        per_turn = count * 360.0 / (rate * (count - 1))
    surfaces = [turntable_module._surface(frame) for frame in frames]
    return surfaces, _off_centre(*centre_offset), start, truth, per_turn


@pytest.fixture(scope="module")
def standard_scene():
    """The 100-frame sweep the joint solve is tried on: built once, and never altered."""
    return _joint_scene(_sweep([float(k) for k in range(100)]), RATE)


def _step_lines(lines: Sequence[str]) -> list[str]:
    """The progress lines of the solve's steps, not its closing summary."""
    return [line.strip() for line in lines if re.match(r"\s*joint \d+/\d+:", line)]


def _residual(line: str) -> float:
    found = re.search(r"weighted residual ([0-9.]+) mm", line)
    assert found is not None, line
    return float(found.group(1))


def _break_after(monkeypatch, honest: int, breaker):
    """Make the joint solve's Newton steps ``breaker(step)`` after the first ``honest`` ones.

    Returns the honest step function, so that a test can put it back.
    """
    import scanner3d.turntable as turntable_module

    genuine = turntable_module._newton_step
    calls = {"made": 0}

    def broken(matrix, gradient):
        calls["made"] += 1
        step = genuine(matrix, gradient)
        return step if calls["made"] <= honest else breaker(step)

    monkeypatch.setattr(turntable_module, "_newton_step", broken)
    return genuine


def _after_two_steps(monkeypatch, genuine, scene):
    """The joint solve with honest steps and only the first two gates of its schedule."""
    import scanner3d.turntable as turntable_module

    surfaces, centre, start, _truth, per_turn = scene
    monkeypatch.setattr(turntable_module, "_newton_step", genuine)
    monkeypatch.setattr(turntable_module, "JOINT_GATES_MM", turntable_module.JOINT_GATES_MM[:2])
    reference = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lambda _line: None)
    assert reference.steps == 2
    return reference


def test_the_joint_solve_ends_when_its_steps_stop_mattering(standard_scene) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    surfaces, centre, start, truth, per_turn = standard_scene
    cap = len(turntable_module.JOINT_GATES_MM)
    lines: list[str] = []
    stopped = turntable_module._joint(
        surfaces, AXIS, centre, start, per_turn, lines.append, early_stop=True
    )
    # It ends at the first step at the last gate that moves the angles under
    # JOINT_STOP_DEGREES and the centre under JOINT_STOP_MM, well inside its cap.
    assert stopped.outcome == "converged"
    assert stopped.steps < cap
    assert stopped.converged_at_step == stopped.steps
    assert stopped.kept_step == stopped.steps
    assert stopped.final_angle_update_degrees is not None
    assert stopped.final_angle_update_degrees <= turntable_module.JOINT_STOP_DEGREES
    assert stopped.final_centre_update_mm is not None
    assert stopped.final_centre_update_mm <= turntable_module.JOINT_STOP_MM
    assert len(_step_lines(lines)) == stopped.steps
    assert any(
        line.strip().startswith(f"joint: converged after {stopped.steps} of {cap} steps")
        for line in lines
    )
    # What it came through: a start 0.02 degrees and 0.29 mm out, a residual that fell by
    # four tenths (0.112 to 0.066). It halved, from 0.147, while pairs were kept whichever
    # way they faced: the pairs the facing test leaves out of this scene, whose frames hold
    # faces no camera could see, are the ones the start misplaced most. The end is the same.
    assert stopped.observable is True
    assert stopped.observability is None
    assert stopped.held_frames == ()
    assert stopped.unpaired_frames == ()
    assert stopped.final_rms < 0.65 * stopped.initial_rms
    assert _array_off_axis(centre) > 0.28
    assert _array_off_axis(stopped.centre) < 0.01
    assert _worst_angle_error(stopped.angles, truth) < _worst_angle_error(start, truth)
    # Run to its cap, as it is by default, the same step crosses the limits and the steps
    # that follow move the answer by less than the limits.
    quiet: list[str] = []
    full = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, quiet.append)
    assert full.steps == cap
    assert full.kept_step == cap
    assert full.outcome == "converged"
    assert full.converged_at_step == stopped.steps
    assert np.degrees(np.max(np.abs(full.angles - stopped.angles))) <= (
        turntable_module.JOINT_STOP_DEGREES
    )
    assert np.linalg.norm(full.centre - stopped.centre) <= turntable_module.JOINT_STOP_MM
    assert len(_step_lines(quiet)) == cap


def test_the_early_stop_is_one_switch_and_off_by_default(standard_scene, monkeypatch) -> None:
    import scanner3d.turntable as turntable_module

    surfaces, centre, start, _truth, per_turn = standard_scene
    # Every step of the schedule is taken today, so that the iteration count and the
    # progress lines of a registration stay what they were; this pins that choice.
    assert turntable_module.JOINT_EARLY_STOP is False
    monkeypatch.setattr(turntable_module, "JOINT_EARLY_STOP", True)
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lambda _line: None)
    assert solve.outcome == "converged"
    assert solve.steps < len(turntable_module.JOINT_GATES_MM)


def test_a_start_too_far_out_to_settle_in_the_steps_is_called_a_cap(standard_scene) -> None:
    import scanner3d.turntable as turntable_module

    surfaces, _centre, start, _truth, per_turn = standard_scene
    cap = len(turntable_module.JOINT_GATES_MM)
    lines: list[str] = []
    far = _off_centre(25.0, 0.0)
    solve = turntable_module._joint(surfaces, AXIS, far, start, per_turn, lines.append)
    # Twenty-five millimetres out, the eighth step still moves the angles by far more
    # than the limit (about 3 degrees against 0.01): all the steps were taken and it says
    # it had not settled. Ten millimetres out it ends at 0.002 degrees, which settles.
    assert solve.outcome == "cap"
    assert solve.steps == cap
    assert solve.kept_step == cap
    assert solve.converged_at_step is None
    assert solve.final_angle_update_degrees is not None
    assert solve.final_centre_update_mm is not None
    assert (
        solve.final_angle_update_degrees > turntable_module.JOINT_STOP_DEGREES
        or solve.final_centre_update_mm > turntable_module.JOINT_STOP_MM
    )
    assert any(line.strip().startswith(f"joint: cap after {cap} of {cap} steps") for line in lines)
    assert solve.final_rms < solve.initial_rms
    assert _array_off_axis(solve.centre) < 0.05


def test_rising_residuals_end_the_solve_at_the_best_iterate_not_the_last(
    standard_scene, monkeypatch
) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    surfaces, centre, start, truth, per_turn = standard_scene
    cap = len(turntable_module.JOINT_GATES_MM)
    # Two honest steps, then steps that go twenty times the wrong way.
    genuine = _break_after(monkeypatch, 2, lambda step: -20.0 * step)
    lines: list[str] = []
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lines.append)
    assert solve.outcome == "diverged"
    assert 2 < solve.steps < cap
    assert solve.kept_step == 2
    # The residual of the kept iterate is the lowest the solve saw: the third step line's
    # (the residual of the iterate after two steps), and the wrecked steps made it worse.
    residuals = [_residual(line) for line in _step_lines(lines)]
    assert len(residuals) == solve.steps
    assert min(residuals) == residuals[2]
    assert residuals[-1] > residuals[2]
    assert solve.final_rms == pytest.approx(residuals[2], abs=1e-4)
    assert solve.initial_rms == pytest.approx(residuals[0], abs=1e-4)
    assert solve.final_rms < 0.65 * solve.initial_rms  # 0.112 to 0.066, as above
    assert any(
        line.strip().startswith("joint: diverged after") and "kept step 2" in line for line in lines
    )
    # What it returns is the iterate after its second step, exactly what a solve of two
    # steps gives, and it is closer to the truth than the start was.
    reference = _after_two_steps(monkeypatch, genuine, standard_scene)
    assert np.array_equal(solve.angles, reference.angles)
    assert np.array_equal(solve.centre, reference.centre)
    assert _worst_angle_error(solve.angles, truth) < _worst_angle_error(start, truth)


def test_an_update_that_is_not_finite_ends_the_solve_at_the_iterate_before_it(
    standard_scene, monkeypatch
) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    surfaces, centre, start, _truth, per_turn = standard_scene
    genuine = _break_after(monkeypatch, 2, lambda step: step * math.nan)
    lines: list[str] = []
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lines.append)
    assert solve.outcome == "diverged"
    assert solve.steps == 2
    assert solve.kept_step == 2
    assert np.all(np.isfinite(solve.angles))
    assert np.all(np.isfinite(solve.centre))
    assert any("diverged after 2 of" in line for line in lines)
    reference = _after_two_steps(monkeypatch, genuine, standard_scene)
    assert np.array_equal(solve.angles, reference.angles)
    assert np.array_equal(solve.centre, reference.centre)


def test_a_solve_that_never_improves_on_its_start_leaves_the_model_unrefined(monkeypatch) -> None:
    import scanner3d.turntable as turntable_module

    monkeypatch.setattr(
        turntable_module, "_newton_step", lambda matrix, gradient: gradient * math.nan
    )
    frames = _sweep([float(k) for k in range(60)])
    model = TurntableModel(AXIS, CENTRE, RATE, frame_angles(None, 60))
    lines: list[str] = []
    again, record = turntable_module._refine(frames, model, lines.append)
    assert again is model
    assert record.refined is False
    assert record.reason is not None
    assert "the joint solve diverged" in record.reason
    assert record.joint_outcome is None
    assert "angles and centre NOT refined" in record.clause("frame order")
    assert any(line.strip().startswith("angles and centre not refined:") for line in lines)


@pytest.mark.parametrize("subject", [_ball(), _cylinder], ids=["ball", "cylinder"])
def test_a_subject_the_turn_cannot_change_holds_every_angle_at_its_prior(subject) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(60)], subject=subject)
    surfaces, centre, start, _truth, per_turn = _joint_scene(frames, RATE)
    lines: list[str] = []
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lines.append)
    # A ball or a cylinder standing on the axis looks the same at every angle: no frame's
    # angle can be measured, and the solve says so instead of moving them on noise.
    assert solve.observable is False
    assert solve.observability is not None
    assert "surface of revolution" in solve.observability
    assert solve.mostly_held is True
    assert solve.held_frames == tuple(range(1, 60))
    assert np.array_equal(solve.angles, start)
    assert any("held at their prior values" in line for line in lines)
    # The centre, which such a subject still fixes, is solved.
    assert _array_off_axis(centre) > 0.28
    assert _array_off_axis(solve.centre) < 0.05


def test_a_ball_on_the_axis_keeps_the_models_angles_and_refines_the_centre_alone() -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(60)], subject=_ball())
    biased = add(CENTRE, scaled(_across_axis()[0], 0.3))
    assert _off_axis(biased) == pytest.approx(0.3, abs=1e-9)
    model = TurntableModel(AXIS, biased, RATE, frame_angles(None, 60))
    lines: list[str] = []
    refined, record = turntable_module._refine(frames, model, lines.append)
    assert record.refined is True
    assert record.angles_refined is False
    assert record.observable is False
    assert record.observability_reason is not None
    assert "surface of revolution" in record.observability_reason
    assert record.held_frames == 59
    assert record.angle_change_max_degrees == 0.0
    assert refined.angles is not None
    assert refined.angles == pytest.approx([model.angle(k) for k in range(60)], abs=1e-9)
    assert any("the centre is refined alone" in line for line in lines)
    assert _off_axis(refined.centre) < 0.05
    clause = record.clause("frame order")
    assert "the angles were NOT refined" in clause
    assert "are the model's rate and frame order" in clause


def test_an_empty_turntable_leaves_the_model_alone_and_says_nothing_can_be_measured() -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(60)], subject=_plate)
    surfaces, centre, start, _truth, per_turn = _joint_scene(frames, RATE)
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lambda _line: None)
    # A flat disc square to the axis turns onto itself: neither an angle nor the centre.
    assert solve.outcome == "unobservable"
    assert solve.observable is False
    assert solve.steps == 0
    assert np.array_equal(solve.angles, start)
    assert np.array_equal(solve.centre, centre)
    assert solve.observability is not None
    assert "the centre cannot be measured" in solve.observability
    # Through the stage the model comes back as it went in, and the record says why.
    biased = add(CENTRE, scaled(_across_axis()[0], 0.3))
    model = TurntableModel(AXIS, biased, RATE, frame_angles(None, 60))
    lines: list[str] = []
    again, record = turntable_module._refine(frames, model, lines.append)
    assert again is model
    assert record.refined is False
    assert record.observable is False
    assert record.reason is not None
    assert "could not be carried through" in record.reason
    assert record.observability_reason is not None
    assert "the centre cannot be measured" in record.observability_reason
    assert "angles and centre NOT refined" in record.clause("frame order")
    assert any(line.strip().startswith("angles and centre not refined:") for line in lines)


def test_a_ball_off_the_axis_is_not_mistaken_for_one_on_it() -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(60)], subject=_ball(45.0))
    surfaces, centre, start, truth, per_turn = _joint_scene(frames, RATE)
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lambda _line: None)
    # It orbits, so every angle shows in where the ball is.
    assert solve.observable is True
    assert solve.mostly_held is False
    assert solve.held_frames == ()
    assert solve.outcome == "converged"
    assert _array_off_axis(solve.centre) < 0.05
    assert _worst_angle_error(solve.angles, truth) < _worst_angle_error(start, truth)


@pytest.mark.parametrize("per_turn", [254.0, 253.5, 90.9])
@pytest.mark.parametrize("count", [11, 12, 13, 100, 254, 255, 405])
def test_every_frame_is_in_a_joint_pair_and_no_pair_is_listed_twice(count, per_turn) -> None:
    import scanner3d.turntable as turntable_module

    pairs = turntable_module._joint_pairs(count, per_turn)
    # A pair listed twice would count twice in the normal equations.
    assert len(pairs) == len(set(pairs))
    assert all(0 <= k < j < count for k, j in pairs)
    # An even count ends on an odd frame and an odd count on an even one, and the last
    # frame is reached whichever it is.
    assert {frame for pair in pairs for frame in pair} == set(range(count))


def test_at_254_frames_per_turn_every_odd_frame_rests_on_one_pair() -> None:
    import scanner3d.turntable as turntable_module

    lags = turntable_module._index_lags(turntable_module.JOINT_LAGS_DEGREES, 254.0)
    assert lags == [1, 2, 6, 14, 32, 42, 64]
    pairs = turntable_module._joint_pairs(405, 254.0)
    members = [0] * 405
    for k, j in pairs:
        members[k] += 1
        members[j] += 1
    # Pairs start at even frames and every lag but 1 is even, so an odd frame is the
    # later member of its lag-1 pair and of no other: one pair, which is the stage's way
    # of tying odd frames to even ones, and what the solve counts as single_pair_frames.
    assert all(members[frame] == 1 for frame in range(1, 405, 2))
    assert all(members[frame] >= 2 for frame in range(0, 405, 2))
    assert (1, 2) not in pairs
    assert (0, 1) in pairs
    assert (402, 403) in pairs


def test_eleven_frames_are_all_paired_and_the_last_one_is_reached_by_even_lags() -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(11)])
    surfaces, centre, start, truth, per_turn = _joint_scene(frames, RATE)
    assert per_turn == pytest.approx(99.0)
    pairs = turntable_module._joint_pairs(11, per_turn)
    assert len(pairs) == 13
    # Frame 10 is the last, and even: no lag-1 pair (it would start at frame 9, which is
    # odd), but the lag-2 and lag-6 pairs reach it.
    assert [k for k, j in pairs if j == 10] == [8, 4]
    lines: list[str] = []
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lines.append)
    assert solve.pairs == 13
    assert solve.unpaired_frames == ()
    assert solve.held_frames == ()
    assert solve.single_pair_frames == 5  # the odd frames, 1 to 9
    assert solve.observable is True
    assert solve.outcome == "converged"
    assert _array_off_axis(solve.centre) < 0.05
    # From 0.04 out. 0.025 with the facing test, which keeps about six tenths of a pair's
    # points here (the frames hold every face, seen or not, and a face that turns through
    # edge-on between two frames is no pair); under 0.02 without it.
    assert _worst_angle_error(solve.angles, truth) < 0.03


def test_a_frame_whose_only_pair_fails_is_recorded_and_held_not_lost_silently() -> None:
    import scanner3d.turntable as turntable_module

    rate = 360.0 / 254.0
    frames = _sweep([float(k) for k in range(40)], rate=rate)
    surfaces, centre, start, truth, _ = _joint_scene(frames, rate, per_turn=254.0, angle_noise=0.1)
    intact = turntable_module._joint(surfaces, AXIS, centre, start, 254.0, lambda _line: None)
    assert intact.unpaired_frames == ()
    assert intact.single_pair_frames == 20  # the odd frames
    assert intact.observable is True
    assert _worst_angle_error(intact.angles, truth) < 0.03  # from 0.22 out
    # Frame 11 is odd, so its one pair is (10, 11). With frame 11 far away that pair finds
    # no points inside any gate; the frame is in no pair at all. It used to keep its angle
    # without a word, its row of the normal equations nothing but the ridge; now it is
    # held at its prior on purpose, and named.
    lost = [list(frame) for frame in frames]
    lost[11] = [(x + 500.0, y, z) for x, y, z in lost[11]]
    surfaces, centre, start, truth, _ = _joint_scene(lost, rate, per_turn=254.0, angle_noise=0.1)
    lines: list[str] = []
    solve = turntable_module._joint(surfaces, AXIS, centre, start, 254.0, lines.append)
    assert solve.unpaired_frames == (11,)
    assert solve.held_frames == (11,)
    assert solve.single_pair_frames == 19
    assert solve.observable is False
    assert solve.observability is not None
    assert "frame 11 in no pair that kept points inside the gate" in solve.observability
    assert solve.angles[11] == start[11]
    assert _worst_angle_error(solve.angles, truth, without=[11]) < 0.03
    assert any("held at their prior values" in line and "frame 11" in line for line in lines)


def test_frames_no_pair_joins_to_the_rest_turn_together_and_the_record_says_so(
    standard_scene, monkeypatch
) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    surfaces, centre, start, truth, per_turn = standard_scene
    original = turntable_module._joint_pairs

    def halves(count, turns):
        # No pair between frames 0-49 and frames 50-99.
        return [(k, j) for k, j in original(count, turns) if (k < 50) == (j < 50)]

    monkeypatch.setattr(turntable_module, "_joint_pairs", halves)
    solve = turntable_module._joint(surfaces, AXIS, centre, start, per_turn, lambda _line: None)
    # The second half is measured against itself but not against the first: how far it
    # stands from frame 0 is a direction of the normal matrix with no eigenvalue to speak
    # of. It used to be left to the ridge; it is now named, and takes no step.
    assert solve.observable is False
    assert solve.observability is not None
    assert "direction(s) of the normal matrix are under" in solve.observability
    assert "50 frames from 50 to 99" in solve.observability
    assert solve.held_frames == ()
    assert abs(float(np.mean(solve.angles[50:] - start[50:]))) < 1e-9
    assert _worst_angle_error(solve.angles[:50], truth[:50]) < 0.03
    assert _array_off_axis(solve.centre) < 0.01


def test_the_record_names_how_the_joint_solve_ended_and_keeps_its_old_fields() -> None:
    import scanner3d.turntable as turntable_module

    def record(**fields):
        return turntable_module.TurntableRefinement(
            refined=True,
            reason=None,
            model_centre=CENTRE,
            weighted_rms_mm=0.066,
            iterations=8,
            joint_pairs=279,
            **fields,
        )

    old = {
        "refined",
        "reason",
        "model_centre_mm",
        "centre_change_mm",
        "centre_change_toward_camera_mm",
        "centre_change_across_mm",
        "angle_change_rms_degrees",
        "angle_change_max_degrees",
        "weighted_rms_mm",
        "iterations",
        "angle_pairs",
        "joint_pairs",
        "unanchored_frames",
    }
    converged = record(
        joint_outcome="converged",
        joint_kept_step=8,
        joint_converged_at_step=5,
        joint_final_angle_update_degrees=2e-6,
        joint_final_centre_update_mm=1e-6,
        joint_initial_rms_mm=0.147,
        joint_final_rms_mm=0.066,
        observable=True,
    )
    fields = converged.as_dict()
    assert old <= fields.keys()
    assert fields["iterations"] == 8
    assert fields["joint_outcome"] == "converged"
    assert fields["joint_step_cap"] == len(turntable_module.JOINT_GATES_MM)
    assert fields["joint_converged_at_step"] == 5
    assert fields["joint_stop_degrees"] == turntable_module.JOINT_STOP_DEGREES
    assert fields["joint_stop_mm"] == turntable_module.JOINT_STOP_MM
    assert fields["joint_initial_rms_mm"] == 0.147
    assert fields["observable"] is True
    assert fields["unpaired_frame_indices"] == []
    assert "the solve converged" in converged.clause("frame order")
    # A record made before these fields existed reads as it always did.
    before = turntable_module.TurntableRefinement(
        refined=True, reason=None, model_centre=CENTRE, weighted_rms_mm=0.066, iterations=8
    )
    assert "after 8 iterations" in before.clause("frame order")
    assert "converge" not in before.clause("frame order")
    capped = record(
        joint_outcome="cap",
        joint_kept_step=8,
        joint_final_angle_update_degrees=0.002,
        joint_final_centre_update_mm=0.0001,
    )
    assert "the solve did NOT converge: it took all 8 steps" in capped.clause("frame order")
    diverged = record(
        joint_outcome="diverged", joint_kept_step=2, joint_final_rms_mm=0.0663, observable=True
    )
    assert "the solve DIVERGED after 8 steps" in diverged.clause("frame order")
    assert "iterate of step 2" in diverged.clause("frame order")
    held = record(
        joint_outcome="converged",
        joint_kept_step=8,
        observable=False,
        observability_reason="frame 11 in no pair that kept points inside the gate",
        held_frames=1,
        unpaired_frames=1,
        unpaired_frame_indices=(11,),
    )
    assert "held at their prior values: frame 11 in no pair" in held.clause("frame order")
    assert held.as_dict()["unpaired_frame_indices"] == [11]


@pytest.mark.parametrize(
    ("outcome", "settled"),
    [
        (None, True),
        ("converged", True),
        ("unobservable", True),
        ("cap", False),
        ("diverged", False),
    ],
)
def test_a_joint_solve_that_did_not_settle_is_not_exported_as_converged(
    outcome: str | None, settled: bool
) -> None:
    import scanner3d.turntable as turntable_module

    frames = _sweep([float(k) for k in range(100)])
    model = register_turntable(frames, period=90)
    assert model.converged is True
    refinement = turntable_module.TurntableRefinement(
        refined=True,
        reason=None,
        model_centre=CENTRE,
        weighted_rms_mm=0.066,
        iterations=8,
        joint_outcome=outcome,
    )
    ended = dataclasses.replace(model, refinement=refinement)
    assert ended.settled is settled
    assert ended.as_reconstruction().converged is settled
    # The model's own field still says only whether its rounds settled.
    assert ended.as_dict()["converged"] is True


def test_the_registration_records_how_its_joint_solve_ended(monkeypatch) -> None:
    import scanner3d.turntable as turntable_module

    monkeypatch.setattr(turntable_module, "JOINT_EARLY_STOP", False)
    frames = _sweep([float(k) for k in range(100)])
    lines: list[str] = []
    result = register_turntable(frames, period=90, on_progress=lines.append)
    record = result.refinement
    assert record is not None
    assert record.refined is True
    assert record.iterations == len(turntable_module.JOINT_GATES_MM)  # 8, as it has always been
    assert record.joint_outcome == "converged"
    assert record.joint_kept_step == record.iterations
    assert record.joint_converged_at_step is not None
    assert 5 <= record.joint_converged_at_step < record.iterations
    assert record.joint_final_angle_update_degrees is not None
    assert record.joint_final_angle_update_degrees <= turntable_module.JOINT_STOP_DEGREES
    assert record.joint_final_centre_update_mm is not None
    assert record.joint_final_centre_update_mm <= turntable_module.JOINT_STOP_MM
    assert record.joint_initial_rms_mm is not None
    assert record.joint_final_rms_mm is not None
    # The angle graph has the angles to within noise before the joint solve starts, so
    # little is left for it to remove; it must not leave more.
    assert record.joint_final_rms_mm <= record.joint_initial_rms_mm
    assert record.observable is True
    assert record.observability_reason is None
    assert record.angles_refined is True
    assert (record.held_frames, record.unpaired_frames, record.unpaired_frame_indices) == (0, 0, ())
    assert "the solve converged" in result.statement()
    fields = result.as_dict()["refinement"]
    assert isinstance(fields, dict)
    assert fields["joint_outcome"] == "converged"
    assert fields["iterations"] == 8
    assert any(
        line.strip().startswith("joint: converged after 8 of 8 steps (converged at step")
        for line in lines
    )
    assert any(line.strip().startswith("joint 8/8:") for line in lines)


# -- surfaces that face the same way -------------------------------------------------


def _sheet_sweep(count: int = 100, *, thickness: float = 1.0, noise: float = 0.03):
    """Two thin walls and a block on the turntable, each frame holding what faces the camera.

    The walls stand either side of the axis, ``thickness`` mm through. A frame holds a face's
    points only while the face looks at the camera (the origin), so the near wall shows its
    outside and the far wall, across the turntable, its inside: the two faces of one sheet
    are never in one frame, and are a sheet's thickness apart in frames some way round.
    """
    import numpy as np

    import scanner3d.turntable as turntable_module

    rng = np.random.default_rng(5)
    axis, centre = np.asarray(AXIS), np.asarray(CENTRE)
    e1, e2 = (np.asarray(v) for v in turntable_module._basis(AXIS))

    def face(origin, first, second, normal, points):
        """``points`` on origin + s first + t second, in (h, u, v), facing ``normal``."""
        s, t = rng.random(points), rng.random(points)
        where = np.asarray(origin) + np.outer(s, first) + np.outer(t, second)
        return where, np.tile(np.asarray(normal, dtype=float), (points, 1))

    half = thickness / 2
    faces = []
    for side in (1.0, -1.0):
        for skin in (1.0, -1.0):  # the outside of the wall, then its inside
            faces.append(
                face(
                    (0.0, side * (35.0 + skin * half), -30.0),
                    (30.0, 0.0, 0.0),
                    (0.0, 0.0, 60.0),
                    (0.0, side * skin, 0.0),
                    700,
                )
            )
    # A block off the axis, so that every frame has something a turn changes.
    low, high = (0.0, -12.0, 5.0), (25.0, 6.0, 22.0)
    for along in range(1, 3):
        for end, sign in ((low, -1.0), (high, 1.0)):
            origin = [low[0], low[1], low[2]]
            origin[along] = end[along]
            spans = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
            others = [i for i in range(3) if i != along]
            for span, other in zip(spans, others, strict=True):
                span[other] = high[other] - low[other]
            normal = [0.0, 0.0, 0.0]
            normal[along] = sign
            faces.append(face(origin, spans[0], spans[1], normal, 250))
    local = np.vstack([points for points, _ in faces])
    local_normals = np.vstack([normals for _, normals in faces])
    frame_basis = np.vstack([axis, e1, e2])  # rows: (h, u, v) to x, y, z
    body = centre + local @ frame_basis
    body_normals = local_normals @ frame_basis
    frames = []
    for k in range(count):
        rotation = np.asarray(rotation_about(AXIS, RATE * k))
        placed = (body - centre) @ rotation.T + centre
        facing = body_normals @ rotation.T
        toward = -placed / np.linalg.norm(placed, axis=1, keepdims=True)
        seen = np.einsum("ij,ij->i", facing, toward) > 0.15
        shown = placed[seen] + rng.normal(0.0, noise, (int(seen.sum()), 3))
        frames.append([(float(x), float(y), float(z)) for x, y, z in shown])
    return frames


def _toward_the_camera(distance: float):
    """CENTRE moved ``distance`` mm toward the camera, across the axis."""
    import numpy as np

    axis, centre = np.asarray(AXIS), np.asarray(CENTRE)
    across = -centre + float(centre @ axis) * axis
    return centre + distance * across / np.linalg.norm(across)


def test_a_frames_normals_face_the_camera() -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    surface = turntable_module._surface(_sweep([0.0])[0])
    flat = surface.flat
    assert int(flat.sum()) > 100
    assert np.all(np.einsum("ij,ij->i", surface.normals[flat], surface.points[flat]) <= 0.0)


def test_the_two_faces_of_a_sheet_are_not_a_pair(monkeypatch) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    rng = np.random.default_rng(2)
    # One flat patch square to the camera, 200 mm off. Turned half round an axis a fifth of
    # a millimetre behind it, it lies 0.4 mm behind itself and faces away: the back of a
    # 0.4 mm sheet whose front is the patch, inside every gate of the fit.
    patch = np.column_stack(
        [rng.uniform(-20, 20, 600), rng.uniform(-20, 20, 600), np.full(600, 200.0)]
    )
    surface = turntable_module._surface([(float(x), float(y), float(z)) for x, y, z in patch])
    axis = np.array([0.0, 1.0, 0.0])
    centre = np.array([0.0, 0.0, 200.2])
    assert turntable_module._turn_between(surface, surface, axis, centre, math.pi) is None
    monkeypatch.setattr(turntable_module, "SAME_FACING", -2.0)
    paired = turntable_module._turn_between(surface, surface, axis, centre, math.pi)
    assert paired is not None  # without the test the two faces are one surface


def test_a_sheet_seen_from_both_sides_does_not_hold_the_centre(monkeypatch) -> None:
    import numpy as np

    import scanner3d.turntable as turntable_module

    frames = _sheet_sweep()
    surfaces = [turntable_module._surface(frame) for frame in frames]
    truth = np.radians([RATE * k for k in range(len(frames))])
    per_turn = 360.0 / RATE
    # Half the sheet's thickness toward the camera: where the two faces of each wall,
    # seen from either side of the turntable, land on each other.
    start = _toward_the_camera(0.5)
    solved = turntable_module._joint(surfaces, AXIS, start, truth, per_turn, lambda _line: None)
    assert _array_off_axis(start) > 0.49
    assert solved.outcome == "converged"
    assert _array_off_axis(solved.centre) < 0.01
    # With every pair kept, the faces pull at each other: the solve neither comes to rest
    # nor ends on the axis (0.055 mm off and still stepping 0.09 mm when this was written).
    monkeypatch.setattr(turntable_module, "SAME_FACING", -2.0)
    glued = turntable_module._joint(surfaces, AXIS, start, truth, per_turn, lambda _line: None)
    assert glued.outcome == "cap"
    assert _array_off_axis(glued.centre) > 0.02
    assert _array_off_axis(glued.centre) > 2 * _array_off_axis(solved.centre)
    assert glued.final_rms > 1.5 * solved.final_rms
