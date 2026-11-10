"""tools/target_gate.py fuse(): the placed frames only, and the joint refinement's switch.

The gate fuses the frame-by-frame registration's poses with the capture's
clouds and checks coherence on its raw frames. A frame the registration left
out has no pose, so what comes back - the fused points, the raw frames, the
poses and their positions - must be the placed frames and nothing else; and
``--no-joint-refinement`` must reach the registration as the product's switch.
"""

from __future__ import annotations

import importlib
import sys
from collections.abc import Sequence
from pathlib import Path
from types import ModuleType

import pytest

pytest.importorskip("scipy.spatial")

from scanner3d import pipeline
from scanner3d.cli import DEPTH_SCALE_METRES
from scanner3d.geometry import Point, rotation_about_axis
from scanner3d.pipeline import DroppedFrame, SweepReconstruction
from scanner3d.preparation import RECONSTRUCT_POINTS, prepare_frame
from scanner3d.simulate import FACTORY_INTRINSICS, Sphere, render
from scanner3d.tracking import TRACK_NO_CANDIDATE_TYPE


@pytest.fixture(scope="module")
def gate() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("target_gate")


def _capture(tmp_path: Path, frames: int) -> tuple[Path, list[bytes]]:
    directory = tmp_path / "capture"
    directory.mkdir()
    raws = []
    for index in range(frames):
        raw = render(
            [Sphere(centre=(2.0 * index, 0.0, 120.0), radius=20.0)],
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE_METRES,
        ).raw
        (directory / f"frame_{index:04d}.raw").write_bytes(raw)
        raws.append(raw)
    return directory, raws


def test_fuse_returns_the_placed_frames_only(gate: ModuleType, tmp_path: Path, monkeypatch) -> None:
    capture, raws = _capture(tmp_path, 4)
    calls: list[dict[str, object]] = []

    def run(clouds: Sequence[Sequence[Point]], **kwargs: object) -> SweepReconstruction:
        calls.append(dict(kwargs))
        return SweepReconstruction(
            poses=tuple(rotation_about_axis((0.0, 1.0, 0.0), 0.2 * k) for k in (0, 2, 3)),
            frames=len(clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=(),
            placed=(0, 2, 3),
            dropped=(DroppedFrame(1, TRACK_NO_CANDIDATE_TYPE, "refused"),),
        )

    monkeypatch.setattr(pipeline, "reconstruct_sweep", run)

    scan, fused_raws, poses, positions = gate.fuse(
        capture,
        1,
        None,
        deprojection=(FACTORY_INTRINSICS, DEPTH_SCALE_METRES),
        no_turntable=True,
        no_joint_refinement=True,
    )

    assert calls[0]["joint_refinement"] is False
    assert positions == [0, 2, 3]
    assert fused_raws == [raws[0], raws[2], raws[3]]
    assert len(poses) == 3
    clouds = [
        prepare_frame(
            raw,
            target_points=RECONSTRUCT_POINTS,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE_METRES,
        ).points
        for raw in (raws[0], raws[2], raws[3])
    ]
    assert len(scan) == sum(len(cloud) for cloud in clouds)


def test_normals_asked_for_in_blocks_are_the_normals_asked_for_at_once(
    gate: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The block size bounds memory (2026-11-10, 15 GiB on the fleet) and nothing else."""
    import numpy as np

    rng = np.random.default_rng(1)
    points = np.column_stack(
        [rng.uniform(0, 30, 6000), rng.uniform(0, 30, 6000), rng.normal(0, 0.05, 6000)]
    )
    points[3000:, 2] += np.abs(points[3000:, 0] - 15.0) * 0.5
    monkeypatch.setattr(gate, "NORMALS_CHUNK", 10**9)
    at_once = gate.local_normals(points)
    monkeypatch.setattr(gate, "NORMALS_CHUNK", 777)

    in_blocks = gate.local_normals(points)

    assert np.array_equal(at_once, in_blocks)
    assert np.count_nonzero(np.abs(at_once).sum(axis=1)) > 5000
