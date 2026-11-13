"""A frame the tracker cannot place is left out; the sweep is refused only when nothing is left.

The owner's rule, 2026-09-24: "We shouldn't try to integrate frames that we
can't identify - if we can't place it, then just throw it out." Before it, one
frame of a hand-carried capture whose references put it 5.9 mm apart refused
the whole sweep (20260828-105933, frame 34).

What is proved here, over real geometry and the real tracker: a frame of
unrelated geometry and an empty frame inserted into a sweep are DROPPED - with
the tracker's own refusal and its full evidence - and every other frame is
placed exactly where it is placed without them, so nothing was estimated,
interpolated or copied for the dropped ones and nothing downstream saw them.
The following frame is fitted against the last PLACED frame, never handed the
pre-fit across the dropped one. A sweep with fewer than three placeable frames
is still refused, naming every refusal; the first usable frame anchors a sweep
whose first frame is empty; and a relocalization bridge whose predecessor was
dropped places nothing, because its recorded transform relates two frames and
one of them has no pose.
"""

from __future__ import annotations

import functools
import json
import math
import random
from collections.abc import Sequence

import pytest

import scanner3d.pipeline as pipeline_module
import scanner3d.tracking as tracking_module
from scanner3d.capture_sequence import BridgeBoundary
from scanner3d.compute import _probe_scipy
from scanner3d.geometry import IDENTITY_MATRIX, Point, Rigid, dot, rotation_about_axis
from scanner3d.pipeline import (
    BRIDGE_PREDECESSOR_DROPPED_TYPE,
    DroppedFrame,
    SweepFrameUnplaceable,
    SweepReconstruction,
    reconstruct_sweep,
)
from scanner3d.reconstruction_export import RegistrationMismatch, _ensure_registration_describes
from scanner3d.registration import cloud_extent, voxel_downsample
from scanner3d.simulate import Box, points_of, render
from scanner3d.tracking import (
    ADJACENT_ORIGIN,
    TRACK_FRAME_EMPTY_TYPE,
    TRACK_NO_CANDIDATE_TYPE,
    TrackDecision,
)

SCIPY_AVAILABLE, _SCIPY_REASON = _probe_scipy()
needs_scipy = pytest.mark.skipif(not SCIPY_AVAILABLE, reason=f"scipy: {_SCIPY_REASON}")

# --- the scene: tests/test_pipeline.py's walk round a slab with a lobe --------------
#
# Duplicated rather than imported, per this repository's rule of copying a small
# fixture instead of coupling two test files. Measured there: every frame of it
# places, at 22.5 degrees a step.

_STANDOFF = 150.0
_SLAB = Box(half_extents=(30.0, 12.0, 6.0))
_LOBE = Box(half_extents=(6.0, 6.0, 6.0), pose=Rigid.of(IDENTITY_MATRIX, (24.0, 10.0, 0.0)))
_STEP_DEGREES = 22.5
_FRAMES = 12


@functools.cache
def _object_points() -> tuple[Point, ...]:
    merged: list[Point] = []
    for axis, angle in (
        ((0.0, 1.0, 0.0), 0.0),
        ((0.0, 1.0, 0.0), math.pi / 2),
        ((0.0, 1.0, 0.0), math.pi),
        ((0.0, 1.0, 0.0), -math.pi / 2),
        ((1.0, 0.0, 0.0), math.pi / 2),
        ((1.0, 0.0, 0.0), -math.pi / 2),
    ):
        rotation = rotation_about_axis(axis, angle) if angle else Rigid.identity()
        pose = Rigid.of(rotation.rotation, (0.0, 0.0, _STANDOFF))
        for shape in (_SLAB, _LOBE):
            merged.extend(pose.inverse().apply_all(tuple(points_of(render([shape], pose=pose)))))
    return voxel_downsample(tuple(merged), 1.2)


def _frame_cloud(index: int) -> tuple[Point, ...]:
    orbit = rotation_about_axis((0.0, 1.0, 0.0), math.radians(_STEP_DEGREES * index))
    pose = Rigid.of(orbit.rotation, (0.0, 0.0, _STANDOFF))
    eye = pose.inverse().apply((0.0, 0.0, 0.0))
    points = tuple(pose.apply_all([p for p in _object_points() if dot(p, eye) > 0.0]))
    return voxel_downsample(points, cloud_extent(points) / 32.0)


@functools.cache
def _clouds() -> tuple[tuple[Point, ...], ...]:
    return tuple(_frame_cloud(k) for k in range(_FRAMES))


@functools.cache
def _unrelated() -> tuple[Point, ...]:
    """A frame of nothing the sweep has seen: a box of scattered points."""
    rng = random.Random(4)
    return tuple(
        (rng.uniform(-30.0, 30.0), rng.uniform(-30.0, 30.0), rng.uniform(120.0, 180.0))
        for _ in range(600)
    )


#: Where the two bad frames go in the OFFERED sweep, and the offered sweep.
_UNRELATED_AT = 5
_EMPTY_AT = 9


def _offered() -> tuple[tuple[Point, ...], ...]:
    clouds = list(_clouds())
    return (*clouds[:5], _unrelated(), *clouds[5:8], (), *clouds[8:])


_SETTINGS: dict[str, object] = {
    "workers": 1,
    "backend": "scipy",
    "min_index_gap": 8,
    "max_candidates": 8,
    "iterations": 60,
    "robust": False,
}


@functools.cache
def _clean() -> SweepReconstruction:
    return reconstruct_sweep(_clouds(), **_SETTINGS)  # type: ignore[arg-type]


# --- dropped, and nothing else changed ----------------------------------------------


@needs_scipy
def test_frames_the_tracker_refuses_are_left_out_and_the_rest_placed_exactly_as_without_them(
    monkeypatch,
) -> None:
    # The sweep without the two bad frames, run first and unobserved.
    clean = _clean()
    offers: list[tuple[int, bool]] = []
    real_offer = tracking_module.IncrementalTracker.offer

    def recording_offer(self, cloud, *, adjacent_fit=None, dense=None):
        offers.append((len(cloud), adjacent_fit is not None))
        return real_offer(self, cloud, adjacent_fit=adjacent_fit, dense=dense)

    refined_with: list[tuple[list[Sequence[Point]], int]] = []
    import scanner3d.joint_refinement as joint

    real_refine = joint.refine_poses

    def recording_refine(clouds, poses, **kwargs):
        refined_with.append((list(clouds), len(poses)))
        return real_refine(clouds, poses, **kwargs)

    monkeypatch.setattr(tracking_module.IncrementalTracker, "offer", recording_offer)
    monkeypatch.setattr(joint, "refine_poses", recording_refine)
    progress: list[str] = []
    offered = _offered()

    result = reconstruct_sweep(offered, on_progress=progress.append, **_SETTINGS)  # type: ignore[arg-type]

    # Which were left out, and why - in the tracker's own words and types.
    assert [item.frame for item in result.dropped] == [_UNRELATED_AT, _EMPTY_AT]
    unrelated, empty = result.dropped
    assert unrelated.failure_type == TRACK_NO_CANDIDATE_TYPE
    assert empty.failure_type == TRACK_FRAME_EMPTY_TYPE
    for item in result.dropped:
        assert item.decision is not None
        assert item.decision["accepted"] is False
        assert item.decision["failure_type"] == item.failure_type
        assert item.message.startswith("tracking refused this frame")
    assert "0 usable points" in empty.message
    placed = tuple(i for i in range(len(offered)) if i not in (_UNRELATED_AT, _EMPTY_AT))
    assert result.positions == placed
    assert result.frames == len(offered)
    assert result.placed_frames == len(placed) == len(result.poses)

    # Every other frame exactly where the sweep without them puts it.
    assert len(clean.poses) == len(result.poses)
    for mine, theirs in zip(result.poses, clean.poses, strict=True):
        assert mine.rotation == theirs.rotation
        assert mine.translation == theirs.translation

    # The frame after a dropped one is fitted against the last PLACED frame, not
    # handed the pre-fit across the dropped one; every other frame is.
    handed = [given for _points, given in offers]
    assert len(handed) == len(offered)
    assert handed[0] is False  # the anchor
    assert handed[_UNRELATED_AT + 1] is False
    assert handed[_EMPTY_AT + 1] is False
    others = [k for k in range(1, len(offered)) if k not in (_UNRELATED_AT + 1, _EMPTY_AT + 1)]
    assert all(handed[k] for k in others if k not in (_UNRELATED_AT, _EMPTY_AT))

    # The joint refinement saw the placed frames only, in sweep order.
    ((clouds_refined, poses_refined),) = refined_with
    assert clouds_refined == [offered[i] for i in placed]
    assert poses_refined == len(placed)

    # And the record, the limitations and the progress say so.
    assert result.placement_statement() == (
        f"placed {len(placed)} of {len(offered)} frames; 2 could not be placed and were left "
        f"out: {_UNRELATED_AT}, {_EMPTY_AT}"
    )
    assert result.limitations[0].startswith(f"LEFT OUT 2 of {len(offered)} frames")
    assert f"{_UNRELATED_AT} ({TRACK_NO_CANDIDATE_TYPE})" in result.limitations[0]
    record = json.loads(json.dumps(result.as_dict()))
    assert record["placed_frames"] == list(placed)
    assert [item["frame"] for item in record["dropped_frames"]] == [_UNRELATED_AT, _EMPTY_AT]
    assert record["dropped_frames"][1]["decision"]["failure_type"] == TRACK_FRAME_EMPTY_TYPE
    assert record["tracking"]["dropped"] == [_UNRELATED_AT, _EMPTY_AT]
    assert [p["frame"] for p in record["tracking"]["placements"]] == list(placed)
    assert any(f"frame {_UNRELATED_AT} could not be placed" in line for line in progress)
    assert "placed_frames" not in clean.as_dict()
    assert "dropped_frames" not in clean.as_dict()


def test_fewer_than_three_placeable_frames_is_still_a_refusal_naming_every_one() -> None:
    clouds = _clouds()
    with pytest.raises(SweepFrameUnplaceable) as caught:
        reconstruct_sweep((clouds[0], clouds[1], (), ()), workers=1)
    refusal = caught.value
    assert refusal.placed == (0, 1)
    assert [item.frame for item in refusal.dropped] == [2, 3]
    assert refusal.frame == 2
    assert refusal.decision is not None
    assert refusal.decision["failure_type"] == TRACK_FRAME_EMPTY_TYPE
    assert "only 2 of the 4 frames could be placed" in str(refusal)
    assert "0 usable points" in str(refusal)


def test_a_sweep_with_nothing_to_anchor_it_is_refused() -> None:
    with pytest.raises(SweepFrameUnplaceable, match="only 0 of the 3 frames"):
        reconstruct_sweep(((), (), ()), workers=1)


def test_the_first_usable_frame_anchors_a_sweep_whose_first_frame_is_empty() -> None:
    clouds = _clouds()
    result = reconstruct_sweep(((), clouds[0], clouds[1], clouds[2]), workers=1)
    assert [item.frame for item in result.dropped] == [0]
    assert result.dropped[0].failure_type == TRACK_FRAME_EMPTY_TYPE
    assert result.positions == (1, 2, 3)
    assert result.poses[0] == Rigid.identity()
    record = result.as_dict()["tracking"]
    assert isinstance(record, dict)
    assert record["placements"][0] == {**record["placements"][0], "frame": 1, "origin": "anchor"}


# --- a bridge whose predecessor was left out ----------------------------------------


def _decision(accepted: bool) -> TrackDecision:
    return TrackDecision(
        frame=0,
        accepted=accepted,
        pose=Rigid.identity() if accepted else None,
        origin=ADJACENT_ORIGIN if accepted else None,
        agreeing=(ADJACENT_ORIGIN,) if accepted else (),
        travel=0.0 if accepted else math.inf,
        rescue=False,
        candidates=(),
        keyframes=(),
        keyframe_decisions=(),
        refusals=() if accepted else ("a synthetic refusal: this frame was marked unplaceable",),
        failure_type=None if accepted else TRACK_NO_CANDIDATE_TYPE,
    )


#: Every stand-in tracker made, so a test can read what the pipeline asked of it.
_TRACKERS: list[_MarkedTracker] = []


class _MarkedTracker:
    """Places every frame at the identity except the ones marked, by their first point."""

    refused_marker = (99.0, 99.0, 99.0)

    def __init__(self, **_kwargs: object) -> None:
        self.calls: list[tuple[str, int]] = []
        self._poses: list[Rigid] = []
        _TRACKERS.append(self)

    @property
    def poses(self) -> tuple[Rigid, ...]:
        return tuple(self._poses)

    def record(self) -> dict[str, object]:
        return {"frames": len(self._poses)}

    def offer(self, cloud, *, adjacent_fit=None, dense=None) -> TrackDecision:
        self.calls.append(("offer", len(self._poses)))
        if cloud and cloud[0] == self.refused_marker:
            return _decision(False)
        self._poses.append(Rigid.identity())
        return _decision(True)

    def seed(self, cloud, pose, *, dense=None) -> TrackDecision:
        self.calls.append(("seed", len(self._poses)))
        self._poses.append(pose)
        return _decision(True)


def _square(z: float, *, marked: bool = False) -> tuple[Point, ...]:
    corners = ((0.0, 0.0, z), (1.0, 0.0, z), (0.0, 1.0, z), (1.0, 1.0, z))
    return (_MarkedTracker.refused_marker, *corners) if marked else corners


def test_a_bridge_whose_predecessor_was_left_out_places_nothing_and_is_not_used(
    monkeypatch,
) -> None:
    monkeypatch.setattr(tracking_module, "IncrementalTracker", _MarkedTracker)
    monkeypatch.setattr(pipeline_module, "_fit_pair", lambda job: None)
    clouds = [_square(float(k), marked=(k == 2)) for k in range(6)]
    bridge = BridgeBoundary(
        position=3,
        transform=rotation_about_axis((0.0, 0.0, 1.0), 0.4),
        source="segment-0001",
        limitations=("a synthetic bridge",),
    )

    result = reconstruct_sweep(clouds, workers=1, min_index_gap=1, robust=False, bridges=[bridge])

    assert [item.frame for item in result.dropped] == [2, 3]
    assert result.dropped[0].failure_type == TRACK_NO_CANDIDATE_TYPE
    assert result.dropped[1].failure_type == BRIDGE_PREDECESSOR_DROPPED_TYPE
    assert result.dropped[1].decision is None
    assert "segment-0001" in result.dropped[1].message
    # No seed was ever made: the recorded transform relates frame 3 to frame 2,
    # which has no pose. Frames 4 and 5 are offered as ordinary frames.
    assert all(kind == "offer" for kind, _ in _TRACKERS[-1].calls)
    assert result.positions == (0, 1, 4, 5)
    # The bridge was not used, so it is not named as used and its limitations
    # are not claimed.
    assert result.bridges == ()
    assert not any("REPOSITIONED" in item for item in result.limitations)
    assert "relocalization_bridges" not in result.as_dict()


def test_a_bridge_after_a_placed_frame_is_still_seeded(monkeypatch) -> None:
    monkeypatch.setattr(tracking_module, "IncrementalTracker", _MarkedTracker)
    monkeypatch.setattr(pipeline_module, "_fit_pair", lambda job: None)
    clouds = [_square(float(k), marked=(k == 4)) for k in range(6)]
    bridge = BridgeBoundary(
        position=3, transform=Rigid.identity(), source="segment-0001", limitations=()
    )

    result = reconstruct_sweep(clouds, workers=1, min_index_gap=1, robust=False, bridges=[bridge])

    assert ("seed", 3) in _TRACKERS[-1].calls
    assert result.bridges == ("segment-0001",)
    assert [item.frame for item in result.dropped] == [4]
    assert result.positions == (0, 1, 2, 3, 5)


# --- the export takes the placed frames ---------------------------------------------


def test_the_export_accepts_the_placed_poses_of_a_sweep_that_left_frames_out() -> None:
    poses = tuple(rotation_about_axis((0.0, 1.0, 0.0), 0.3 * k) for k in range(4))
    registration = SweepReconstruction(
        poses=poses,
        frames=5,
        revisits_found=0,
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=False,
        limitations=(),
        placed=(0, 1, 3, 4),
        dropped=(DroppedFrame(2, TRACK_NO_CANDIDATE_TYPE, "refused"),),
    )
    _ensure_registration_describes(list(poses), registration)
    with pytest.raises(RegistrationMismatch, match=r"says 4 frames \(5 offered, 1 left out\)"):
        _ensure_registration_describes([*poses, Rigid.identity()], registration)
