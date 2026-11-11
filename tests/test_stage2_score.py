"""tools/stage2_score.py: the Stage 2 scorers, on synthetic data with a known answer."""

from __future__ import annotations

import functools
import importlib
import json
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from scanner3d.geometry import Rigid
from scanner3d.simulate import Sphere, turntable_sweep

CUE = 57.265
#: Few frames keep the render cheap; a sphere needs no turn to be measured,
#: only poses that put every frame's returns in one place.
FRAMES = 8
AXIS = (0.0, 1.0, 0.0)
THROUGH = (0.0, 0.0, 175.0)
BALL = Sphere(centre=(12.0, 4.0, 175.0), radius=CUE / 2)
BAND = (100.0, 260.0)


def _score() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("stage2_score")


@functools.cache
def _ball_sweep() -> tuple[tuple[bytes, ...], tuple[Rigid, ...]]:
    frames, poses = turntable_sweep([BALL], frames=FRAMES, axis=AXIS, through=THROUGH)
    # The sweep's poses carry the object; a registration's carry each frame's
    # camera into the world of frame 0, which is the inverse.
    return tuple(frame.raw for frame in frames), tuple(pose.inverse() for pose in poses)


def _write_capture(folder: Path, raws: tuple[bytes, ...], poses: tuple[Rigid, ...]) -> Path:
    folder.mkdir()
    entries = []
    for index, (raw, pose) in enumerate(zip(raws, poses, strict=True)):
        path = folder / f"frame_{index:04d}.raw"
        path.write_bytes(raw)
        entries.append({"frame": index, "path": str(path), **pose.as_dict()})
    poses_path = folder.parent / f"{folder.name}-poses.json"
    poses_path.write_text(json.dumps(entries), encoding="utf-8")
    return poses_path


def test_the_tolerance_is_the_owners() -> None:
    score = _score()
    assert score.tolerance(CUE) == pytest.approx(0.3718, abs=1e-4)
    assert score.tolerance(91.77) == pytest.approx(0.4753, abs=1e-4)


def test_a_ball_under_its_true_poses_scores_its_own_diameter(tmp_path: Path) -> None:
    score = _score()
    raws, poses = _ball_sweep()
    poses_path = _write_capture(tmp_path / "ball", raws, poses)

    report = score.score_ball(tmp_path / "ball", poses_path, band=BAND, factory=True)

    assert report["frames_scored"] == FRAMES
    assert abs(report["error_mm"]) < 0.1
    assert report["in_tolerance"] is True
    assert abs(report["single_frame"]["error_mm"]) < 0.1
    assert report["fused"]["within_rim_points"] <= report["fused"]["points"]
    assert report["fused"]["inlier_fraction"] > 0.95
    # The fused centre is where the ball sits in frame 0's camera.
    assert report["fused"]["centre_world_mm"] == pytest.approx(BALL.centre, abs=0.1)


def test_a_smeared_ball_shows_in_the_inlier_fraction_not_the_diameter(tmp_path: Path) -> None:
    """Every frame left where it was seen: the orbit is smeared into the fit.

    The robust fit still finds the ball from the frames near the seed, so the
    diameter does not give the smear away (2026-11-09). The share of fused
    returns the sphere explains does. Registration is judged by coherence;
    the ball score is not a registration check, and the report says so.
    """
    score = _score()
    raws, poses = _ball_sweep()
    identity = Rigid.of(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0))
    poses_path = _write_capture(tmp_path / "ball", raws, (identity,) * len(poses))

    report = score.score_ball(tmp_path / "ball", poses_path, band=BAND, factory=True)

    assert abs(report["error_mm"]) < 0.1
    assert report["fused"]["inlier_fraction"] < 0.5


def test_poses_naming_another_captures_frames_are_refused(tmp_path: Path) -> None:
    score = _score()
    raws, poses = _ball_sweep()
    poses_path = _write_capture(tmp_path / "ball", raws[:2], poses[:2])
    other = tmp_path / "other"
    other.mkdir()
    (other / "frame_0000.raw").write_bytes(raws[0])

    with pytest.raises(score.ScoreError, match="not a frame of"):
        score.read_poses(other, poses_path)


def test_poses_of_a_capture_in_pieces_find_the_frames_in_its_segment_folders(
    tmp_path: Path,
) -> None:
    score = _score()
    raws, poses = _ball_sweep()
    _write_capture(tmp_path / "ball", raws, poses)
    segment = tmp_path / "ball" / "segment-0001"
    segment.mkdir()
    entries = []
    for index, pose in enumerate(poses):
        path = tmp_path / "ball" / f"frame_{index:04d}.raw"
        if index >= FRAMES - 3:
            path = path.rename(segment / path.name)
        entries.append({"frame": index, "path": str(path), **pose.as_dict()})
    pieces = tmp_path / "pieces.json"
    pieces.write_text(json.dumps(entries), encoding="utf-8")

    posed = score.read_poses(tmp_path / "ball", pieces)

    assert [frame.index for frame in posed] == list(range(FRAMES))
    assert posed[-1].path.parent == segment.resolve()


def test_poses_are_matched_by_file_not_by_position(tmp_path: Path) -> None:
    """A reconstruct run with --stride numbers its frames after the stride."""
    score = _score()
    raws, poses = _ball_sweep()
    _write_capture(tmp_path / "ball", raws, poses)
    entries = [
        {
            "frame": position,
            "path": str(tmp_path / "ball" / f"frame_{index:04d}.raw"),
            **poses[index].as_dict(),
        }
        for position, index in enumerate(range(0, FRAMES, 3))
    ]
    strided = tmp_path / "strided.json"
    strided.write_text(json.dumps(entries), encoding="utf-8")

    posed = score.read_poses(tmp_path / "ball", strided)

    assert [frame.index for frame in posed] == list(range(0, FRAMES, 3))


def test_the_fused_cloud_for_the_width_placement_is_capped(tmp_path: Path) -> None:
    score = _score()
    raws, poses = _ball_sweep()
    poses_path = _write_capture(tmp_path / "ball", raws, poses)
    posed = score.read_poses(tmp_path / "ball", poses_path)
    intrinsics, scale, _ = score.deprojection(True)

    whole = score.fuse_for_gate(
        posed, band=BAND, intrinsics=intrinsics, scale=scale, max_points=10**9
    )
    capped = score.fuse_for_gate(
        posed, band=BAND, intrinsics=intrinsics, scale=scale, max_points=len(whole) // 3
    )

    assert len(capped) == len(whole) // 3
    # A thinning, not a different cloud: every kept point is one of the fused ones.
    assert {tuple(p) for p in capped.round(6)} <= {tuple(p) for p in whole.round(6)}


def _box_faces(width_x: float, width_y: float, height: float) -> np.ndarray:
    """Points on the four side faces of a box centred on the origin, base at z = 0."""
    rng = np.random.default_rng(3)
    faces = []
    for axis, width, other in ((0, width_x, width_y), (1, width_y, width_x)):
        for sign in (-1.0, 1.0):
            face = np.empty((4000, 3))
            face[:, axis] = sign * width / 2 + rng.normal(0.0, 0.02, 4000)
            face[:, 1 - axis] = rng.uniform(-other / 2, other / 2, 4000)
            face[:, 2] = rng.uniform(0.0, height, 4000)
            faces.append(face)
    return np.concatenate(faces)


def test_the_width_scorer_reads_opposing_faces_at_mid_height() -> None:
    score = _score()
    points = _box_faces(91.9, 81.6, 12.0)

    widths = [
        score.base_width(points, axis, score.TARGET_CALIPERS_MM[name], (1.0, 1.0, 1.0))
        for axis, name in enumerate("XY")
    ]

    assert [width["status"] for width in widths] == ["measured", "measured"]
    assert widths[0]["scan_mm"] == pytest.approx(91.9, abs=0.01)
    assert widths[1]["scan_mm"] == pytest.approx(81.6, abs=0.01)
    assert widths[0]["in_tolerance"] is True
    assert widths[1]["error_mm"] == pytest.approx(81.6 - 81.74, abs=0.01)


def test_a_face_seen_only_in_a_small_patch_is_not_measured() -> None:
    score = _score()
    points = _box_faces(91.9, 81.6, 12.0)
    # Keep only a narrow strip of the +X face.
    plus_x = points[:, 0] > 40.0
    points = points[~plus_x | (np.abs(points[:, 1]) < 5.0)]

    width = score.base_width(points, 0, 91.77, (1.0, 1.0, 1.0))

    assert width["status"] == "not_measurable"
    assert width["faces_negative_positive"][1]["status"] == "insufficient_spatial_support"


def test_the_placement_is_recovered_only_when_it_is_rigid() -> None:
    score = _score()
    rng = np.random.default_rng(1)
    cad = rng.uniform(-40.0, 40.0, (200, 3))
    angle = 0.7
    rotation = np.array(
        [[np.cos(angle), -np.sin(angle), 0.0], [np.sin(angle), np.cos(angle), 0.0], [0, 0, 1.0]]
    )
    translation = np.array([3.0, -2.0, 160.0])

    found_rotation, found_translation = score.rigid_map(cad, cad @ rotation.T + translation)

    assert found_rotation == pytest.approx(rotation)
    assert found_translation == pytest.approx(translation)
    with pytest.raises(score.ScoreError, match="not one rigid transform"):
        score.rigid_map(cad, 1.01 * cad)
