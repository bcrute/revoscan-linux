"""tools/drift_against_truth.py: pose error against a known shape, on data with a known answer."""

from __future__ import annotations

import functools
import importlib
import json
import math
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from scanner3d.geometry import Rigid
from scanner3d.simulate import Sphere, turntable_sweep

CUE = 57.265
#: The factory record puts the optical axis 42 pixels from the image's left
#: edge, so a ball on the axis is half out of view: this one, and the axis it
#: is carried round, sit in the middle of the image.
BALL = Sphere(centre=(60.0, 4.0, 175.0), radius=CUE / 2)
BAND = (100.0, 260.0)
RING = 36


def _drift() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("drift_against_truth")


@functools.cache
def _truth():
    return _drift().load_truth(spacing=0.5)


def _camera(azimuth: float, elevation: float = 35.0, distance: float = 170.0):
    """A camera looking at the middle of the target: camera coordinates to the truth's."""
    drift = _drift()
    a, e = math.radians(azimuth), math.radians(elevation)
    aim = np.array([0.0, 0.0, 15.0])
    outward = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    at = aim + distance * outward
    forward = (aim - at) / distance
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return drift.Pose(np.column_stack([right, down, forward]), at)


def _view(camera, *, points: int = 3000, noise: float = 0.03, seed: int = 0) -> np.ndarray:
    """What that camera sees of the truth, in its own coordinates."""
    truth = _truth()
    to_camera = camera.translation - truth.points
    to_camera /= np.linalg.norm(to_camera, axis=1)[:, None]
    seen = np.flatnonzero(np.einsum("ij,ij->i", truth.normals, to_camera) > 0.2)
    rng = np.random.default_rng(seed)
    chosen = rng.choice(seen, points, replace=False)
    rough = noise * rng.standard_normal((points, 1))
    surface = truth.points[chosen] + rough * truth.normals[chosen]
    return camera.inverse().apply(surface)


def _nudge(mm: float, degrees: float, pivot: tuple[float, float, float]):
    """A small error: a turn about ``pivot`` and a shift."""
    drift = _drift()
    rotation = drift.rotation_about(np.array([0.6, 0.0, 0.8]), math.radians(degrees))
    centre = np.array(pivot)
    return drift.Pose(rotation, centre - rotation @ centre + np.array([mm, -mm / 2, mm / 3]))


#: The middle of the view in camera coordinates, and of the target in the truth's.
AHEAD = (0.0, 0.0, 170.0)
MIDDLE = (0.0, 0.0, 15.0)


@functools.cache
def _ring():
    """A ring of cameras, what each sees, and the capture's own frame (not the truth's)."""
    drift = _drift()
    cameras = [_camera(360.0 * i / RING, 35.0 + 10.0 * math.sin(i)) for i in range(RING)]
    views = [_view(camera, seed=i) for i, camera in enumerate(cameras)]
    to_truth = drift.Pose(
        drift.rotation_about(np.array([0.0, 0.6, 0.8]), 0.7), np.array([40.0, -25.0, 180.0])
    )
    recorded = [
        drift.Recorded(index, Path(f"frame_{index:04d}.raw"), camera.then(to_truth.inverse()))
        for index, camera in enumerate(cameras)
    ]
    return cameras, views, to_truth, recorded


def test_the_truth_is_the_print_without_its_underside() -> None:
    truth = _truth()
    assert np.linalg.norm(truth.normals, axis=1) == pytest.approx(1.0, abs=1e-9)
    # 92 x 82 x 56 nominal, under the print's axis scales.
    assert np.ptp(truth.points[:, 0]) == pytest.approx(92.0 * 0.99891, abs=0.2)
    assert np.ptp(truth.points[:, 1]) == pytest.approx(82.0 * 0.99817, abs=0.2)
    assert truth.points[:, 2].max() == pytest.approx(56.0 * 0.99732, abs=0.2)
    on_base_plane = truth.points[:, 2] < 1e-6
    assert not (on_base_plane & (truth.normals[:, 2] < -0.99)).any()
    # About 19,700 square millimetres of surface at two samples a millimetre.
    assert len(truth.points) == pytest.approx(19_700 * 4, rel=0.05)


def test_a_frame_is_put_back_where_it_was_seen_from() -> None:
    drift = _drift()
    camera = _camera(40.0)
    points = _view(camera)

    fit = drift.fit_frame(points, _nudge(3.0, 2.0, AHEAD).then(camera), _truth())

    assert fit is not None and fit.measurable
    centre = points.mean(0)
    assert np.linalg.norm(fit.pose.apply(centre) - camera.apply(centre)) < 0.05
    assert fit.pose.then(camera.inverse()).angle_degrees() < 0.05
    assert fit.rms < 0.1


def test_the_table_under_the_target_does_not_move_the_fit() -> None:
    drift = _drift()
    camera = _camera(200.0)
    points = _view(camera)
    rng = np.random.default_rng(3)
    table = np.column_stack(
        [rng.uniform(-90, 90, 4000), rng.uniform(-90, 90, 4000), rng.normal(0.0, 0.05, 4000)]
    )
    with_table = np.vstack([points, camera.inverse().apply(table)])

    alone = drift.fit_frame(points, _nudge(2.0, 1.0, AHEAD).then(camera), _truth())
    standing = drift.fit_frame(with_table, _nudge(2.0, 1.0, AHEAD).then(camera), _truth())

    assert alone is not None and standing is not None and standing.measurable
    centre = points.mean(0)
    assert np.linalg.norm(standing.pose.apply(centre) - alone.pose.apply(centre)) < 0.05


def test_a_view_of_one_flat_face_is_placed_but_not_measurable() -> None:
    """Nothing in a flat face says where along it the frame is."""
    drift = _drift()
    grid = np.arange(-30.0, 30.0, 0.5)
    x, y = np.meshgrid(grid, grid)
    flat = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 5.0)])
    truth = drift.Truth.of(flat, np.tile([0.0, 0.0, 1.0], (len(flat), 1)))
    camera = _camera(10.0, elevation=60.0)
    rng = np.random.default_rng(1)
    seen = flat[rng.choice(len(flat), 2000, replace=False)] + np.array([0.2, 0.1, 0.0])

    fit = drift.fit_frame(camera.inverse().apply(seen), camera, truth)

    assert fit is not None and fit.placed
    assert fit.eigenvalue < drift.MIN_EIGENVALUE
    assert not fit.measurable


def test_a_frame_that_sees_nothing_of_the_truth_is_not_placed() -> None:
    drift = _drift()
    camera = _camera(0.0)
    elsewhere = _view(camera) + np.array([0.0, 0.0, 400.0])

    assert drift.fit_frame(elsewhere, camera, _truth()) is None


def test_true_poses_read_no_drift() -> None:
    drift = _drift()
    _, views, to_truth, recorded = _ring()

    fits = drift.fit_frames(
        recorded, views.__getitem__, _truth(), to_truth.then(_nudge(2.0, 1.0, MIDDLE))
    )
    report = drift.measure_poses(recorded, fits)

    # One view of the ring holds its weakest direction too loosely to score.
    assert RING - 2 <= report["measurable"] <= RING
    assert report["placed"] == RING
    assert fits[0][1] == "placement" and fits[1][1] == "frame before"
    assert report["overall"]["p95_mm"] < 0.05
    assert report["from_start"]["p95_mm"] < 0.1
    assert report["overall"]["rotation_p95_degrees"] < 0.05


def test_a_displaced_stretch_reads_what_was_put_in() -> None:
    drift = _drift()
    _, views, to_truth, recorded = _ring()
    put_in = drift.displacement(2.0, 1.0)
    moved = drift.displace(recorded, 10, 17, put_in)

    fits = drift.fit_frames(moved, views.__getitem__, _truth(), to_truth)
    report = drift.measure_poses(moved, fits)

    expected = np.median(
        [
            np.linalg.norm(put_in.apply(fit.centre) - fit.centre)
            for frame, (fit, _) in zip(moved, fits, strict=True)
            if frame.displaced
        ]
    )
    assert report["displaced"]["frames"] == 8
    assert report["displaced"]["median_mm"] == pytest.approx(expected, abs=0.05)
    assert report["displaced"]["rotation_median_degrees"] == pytest.approx(1.0, abs=0.03)
    assert report["not_displaced"]["p95_mm"] < 0.05
    # The frames that disagree were left out of the alignment, not averaged into it.
    assert report["overall"]["alignment_frames"] == report["not_displaced"]["frames"]
    rows = {row["frame"]: row for row in report["frame_rows"]}
    assert rows[12]["displaced"] is True and rows[12]["error_mm"] > 1.5
    assert "displaced" not in rows[20]


def test_poses_that_wander_read_further_from_the_start_than_overall() -> None:
    drift = _drift()
    _, views, to_truth, recorded = _ring()
    wandering = [
        drift.Recorded(
            frame.index,
            frame.path,
            frame.pose.then(drift.Pose(np.eye(3), np.array([0.15 * frame.index, 0.0, 0.0]))),
        )
        for frame in recorded
    ]

    fits = drift.fit_frames(wandering, views.__getitem__, _truth(), to_truth)
    report = drift.measure_poses(wandering, fits)

    assert report["measurable"] >= RING - 2
    assert report["from_start"]["max_mm"] > 2.0
    assert report["overall"]["max_mm"] < report["from_start"]["max_mm"]


def test_a_frame_the_gate_leaves_out_is_read_beside_the_others_and_scores_nothing() -> None:
    drift = _drift()
    rng = np.random.default_rng(3)
    recorded, fits = [], []
    for index in range(12):
        pose = drift.Pose(
            drift.rotation_about(np.array([0.0, 1.0, 0.0]), 0.3 * index), rng.uniform(-20, 20, 3)
        )
        weak = index == 5
        # The recorded pose of the weak frame is 0.4 mm from where the fit puts it.
        shift = np.array([0.4, 0.0, 0.0]) if weak else np.zeros(3)
        told = drift.Pose(pose.rotation, pose.translation + shift)
        recorded.append(drift.Recorded(index, Path(f"frame_{index:04d}.raw"), told))
        fit = drift.FrameFit(
            pose=pose,
            matched=5000,
            rms=0.07,
            eigenvalue=0.01 if weak else 0.05,
            stderr=0.01,
            centre=np.array([3.0, -2.0, 170.0]),
        )
        fits.append((fit, "frame before"))

    report = drift.measure_poses(recorded, fits)

    rows = {row["frame"]: row for row in report["frame_rows"]}
    assert report["placed"] == 12 and report["measurable"] == 11
    assert report["overall"]["frames"] == 11 and report["overall"]["max_mm"] < 1e-9
    assert "error_mm" not in rows[5]
    assert rows[5]["left_out_error_mm"] == pytest.approx(0.4, abs=1e-9)
    assert rows[5]["left_out_rotation_degrees"] == pytest.approx(0.0, abs=1e-4)
    assert report["left_out"]["frames"] == 1
    assert "left_out_error_mm" not in rows[4]
    assert report["longest_unread"] == {"frames": 1, "first_frame": 5, "last_frame": 5}


def test_the_longest_stretch_not_read_is_named_by_its_frames() -> None:
    drift = _drift()
    frames = [10, 12, 14, 16, 18, 20, 22]

    assert drift.longest_unread([True] * 7, frames) == {"frames": 0}
    assert drift.longest_unread([True, False, True, False, False, False, True], frames) == {
        "frames": 3,
        "first_frame": 16,
        "last_frame": 20,
    }
    # A stretch that runs to the end of the capture counts, and the first of two equals is kept.
    assert drift.longest_unread([False, False, True, True, True, False, False], frames) == {
        "frames": 2,
        "first_frame": 10,
        "last_frame": 12,
    }


def test_the_ball_centre_stays_put_under_true_poses_and_moves_with_a_displaced_one() -> None:
    drift = _drift()
    rng = np.random.default_rng(7)
    centre = np.array([5.0, -3.0, 170.0])
    recorded, seen = [], []
    for index in range(30):
        pose = drift.Pose(
            drift.rotation_about(np.array([0.0, 1.0, 0.0]), 0.1 * index),
            rng.uniform(-20, 20, 3),
        )
        recorded.append(drift.Recorded(index, Path(f"frame_{index:04d}.raw"), pose))
        seen.append(pose.inverse().apply(centre[None, :])[0])
    seen[4] = None
    put_in = drift.displacement(2.0, 0.0)

    still = drift.measure_centres(recorded, seen)
    moved = drift.measure_centres(drift.displace(recorded, 20, 24, put_in), seen)

    assert still["measurable"] == 29
    assert still["longest_unread"] == {"frames": 1, "first_frame": 4, "last_frame": 4}
    assert still["overall"]["max_mm"] < 1e-9
    assert still["centre_mm"] == pytest.approx(list(centre), abs=1e-9)
    assert moved["displaced"]["frames"] == 5
    assert moved["displaced"]["median_mm"] == pytest.approx(2.0, abs=1e-6)
    assert moved["not_displaced"]["max_mm"] < 1e-9


def _write_ball_capture(folder: Path) -> Path:
    frames, poses = turntable_sweep(
        [BALL], frames=8, axis=(0.0, 1.0, 0.0), through=(54.0, 0.0, 175.0)
    )
    folder.mkdir()
    entries = []
    for index, (frame, pose) in enumerate(zip(frames, poses, strict=True)):
        (folder / f"frame_{index:04d}.raw").write_bytes(frame.raw)
        registered: Rigid = pose.inverse()
        # Another machine's path: frames are matched by name.
        entries.append(
            {"frame": index, "path": f"/elsewhere/frame_{index:04d}.raw", **registered.as_dict()}
        )
    poses_path = folder.parent / "poses.json"
    poses_path.write_text(json.dumps(entries), encoding="utf-8")
    return poses_path


def test_a_ball_capture_under_its_true_poses_reads_no_wander(tmp_path: Path) -> None:
    drift = _drift()
    poses = _write_ball_capture(tmp_path / "ball")

    report = drift.measure_ball(tmp_path / "ball", poses, band=BAND, factory=True)

    assert report["kind"] == "drift-ball"
    assert report["measurable"] == 8
    assert report["overall"]["max_mm"] < 0.1
    assert report["centre_mm"] == pytest.approx(list(BALL.centre), abs=0.1)


def test_the_command_line_reports_a_displaced_ball(tmp_path: Path, capsys) -> None:
    drift = _drift()
    poses = _write_ball_capture(tmp_path / "ball")
    out = tmp_path / "report.json"

    code = drift.main(
        [
            "ball",
            str(tmp_path / "ball"),
            str(poses),
            str(out),
            "--band",
            "100",
            "260",
            "--no-metric-correction",
            "--displace",
            "5",
            "7",
            "2.0",
            "0",
        ]
    )

    report = json.loads(out.read_text(encoding="utf-8"))
    assert code == 0
    assert report["displaced"]["frames"] == 3
    assert report["displaced"]["median_mm"] == pytest.approx(2.0, abs=0.1)
    assert report["displaced"]["put_in_median_mm"] == pytest.approx(2.0, abs=1e-6)
    assert "displaced frames" in capsys.readouterr().out


def test_poses_naming_a_frame_the_capture_lacks_are_refused(tmp_path: Path) -> None:
    drift = _drift()
    poses = _write_ball_capture(tmp_path / "ball")
    (tmp_path / "ball" / "frame_0007.raw").unlink()

    with pytest.raises(drift.DriftError, match="not a frame of"):
        drift.read_poses(tmp_path / "ball", poses)
    assert len(drift.read_poses(tmp_path / "ball", poses, stride=8)) == 1


def test_frames_of_a_later_piece_are_found_in_its_segment_folder(tmp_path: Path) -> None:
    drift = _drift()
    poses = _write_ball_capture(tmp_path / "ball")
    segment = tmp_path / "ball" / "segment-0001"
    segment.mkdir()
    for index in (6, 7):
        (tmp_path / "ball" / f"frame_{index:04d}.raw").rename(segment / f"frame_{index:04d}.raw")

    recorded = drift.read_poses(tmp_path / "ball", poses)

    assert [frame.index for frame in recorded] == list(range(8))
    assert recorded[7].path == segment / "frame_0007.raw"
    (tmp_path / "ball" / "frame_0007.raw").write_bytes(b"")
    with pytest.raises(drift.DriftError, match="two frames of one name"):
        drift.read_poses(tmp_path / "ball", poses)


def test_a_frame_is_thinned_evenly_to_the_point_limit(tmp_path: Path) -> None:
    drift = _drift()
    _write_ball_capture(tmp_path / "ball")
    from scanner3d.metric_correction import calibrated_deprojection

    intrinsics, scale, _ = calibrated_deprojection(None)

    points = drift.frame_points(
        tmp_path / "ball" / "frame_0000.raw", BAND, intrinsics, scale, limit=500
    )

    assert 250 < len(points) <= 500
    assert ((points[:, 2] > BAND[0]) & (points[:, 2] < BAND[1])).all()
