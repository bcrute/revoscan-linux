"""The export's tiled field: when it is used, what it records, and how it stops.

A part whose one dense field would need a voxel coarser than the caller's
``tiled_above_voxel`` is fused in blocks at :data:`TILED_VOXEL` instead
(:mod:`scanner3d.tiled_tsdf`). These tests use the synthetic sphere of
:mod:`tests.test_reconstruction_export`, whose dense voxel at that module's
budget is already about 1 mm, past :data:`TILED_ABOVE_VOXEL`, so the switch is
forced by the threshold rather than by a large scene. The pass lines are the
ones pre-registered in docs/roadmap.md before the code was written.
"""

from __future__ import annotations

import multiprocessing
from pathlib import Path

import pytest

from scanner3d.reconstruction_export import (
    TILED_ABOVE_VOXEL,
    TILED_VOXEL,
    TiledResolution,
    TsdfResolution,
)
from scanner3d.reconstruction_readiness import ReconstructionReadiness
from scanner3d.tiled_tsdf import TiledExtraction, TiledIntegration
from scanner3d.tsdf import MAX_VOXELS
from tests.test_reconstruction_export import (
    BUDGET,
    SPHERE_RADIUS,
    Capture,
    leftovers,
    optical,
    radial_error,
    run,
    section,
    sphere_capture,
)


@pytest.fixture(scope="module")
def capture() -> Capture:
    return sphere_capture()


def frames_dir_in(tmp_path: Path) -> Path:
    frames_dir = tmp_path / "capture"
    frames_dir.mkdir(parents=True)
    return frames_dir


def test_the_fixture_is_past_the_threshold_and_the_default_stays_dense(
    tmp_path: Path, capture: Capture
) -> None:
    """Without ``tiled_above_voxel`` nothing changes path, however coarse the voxel."""
    export = run(frames_dir_in(tmp_path), capture)

    assert isinstance(export.resolution, TsdfResolution)
    assert export.resolution.voxel_size > TILED_ABOVE_VOXEL, (
        "the fixture no longer exercises the tiled path; the tests below would prove nothing"
    )
    assert "field" not in section(export.record, "mesh", "resolution")


@pytest.mark.parametrize("workers", [1, 2])
def test_a_part_past_the_threshold_is_fused_in_blocks_and_says_so(
    tmp_path: Path, capture: Capture, workers: int
) -> None:
    """Pre-registered line (2): tiled path, surface gate passed, and the record says so."""
    lines: list[str] = []
    export = run(
        frames_dir_in(tmp_path),
        capture,
        tiled_above_voxel=TILED_ABOVE_VOXEL,
        tiled_workers=workers,
        on_progress=lines.append,
    )

    assert isinstance(export.resolution, TiledResolution)
    assert isinstance(export.integration, TiledIntegration)
    assert isinstance(export.extraction, TiledExtraction)
    assert export.resolution.voxel_size == TILED_VOXEL
    assert export.resolution.workers == workers
    assert export.resolution.dense.voxel_size > TILED_ABOVE_VOXEL
    assert export.integration.frames_offered == capture.frames
    assert export.integration.frames_integrated == capture.frames

    resolution = section(export.record, "mesh", "resolution")
    assert resolution["field"] == "tiled"
    assert resolution["voxel_size"] == TILED_VOXEL
    assert resolution["tiled_above_voxel"] == TILED_ABOVE_VOXEL
    assert resolution["judged_at_voxel_budget"] == BUDGET
    assert resolution["dense_field_declined"]["voxel_size"] > TILED_ABOVE_VOXEL
    assert section(export.record, "mesh", "tsdf", "integration")["field"] == "tiled"

    readiness = ReconstructionReadiness.from_dict(section(export.record, "readiness"))
    assert readiness.ready is True
    assert readiness.surface is not None
    assert readiness.surface.measured is True
    assert readiness.surface.voxel_size == pytest.approx(TILED_VOXEL)

    # The finer voxel is the point of tiling: the surface sits on the sphere.
    median, _ = radial_error([optical(vertex) for vertex in export.surface.vertices])
    assert median < 0.2 * TILED_VOXEL, (median, SPHERE_RADIUS)

    fused = [line.strip() for line in lines if line.strip().startswith("fused frame ")]
    assert [line.split(",")[0] for line in fused] == [
        f"fused frame {index}/{capture.frames}" for index in range(1, capture.frames + 1)
    ]
    assert any("fusing in blocks" in line for line in lines)


def test_the_mesh_does_not_depend_on_the_worker_count(tmp_path: Path, capture: Capture) -> None:
    """One and two workers write the same surface, vertex for vertex."""
    one = run(
        frames_dir_in(tmp_path / "one"),
        capture,
        tiled_above_voxel=TILED_ABOVE_VOXEL,
        tiled_workers=1,
    )
    two = run(
        frames_dir_in(tmp_path / "two"),
        capture,
        tiled_above_voxel=TILED_ABOVE_VOXEL,
        tiled_workers=2,
    )

    assert one.surface.vertices == two.surface.vertices
    assert one.surface.faces == two.surface.faces


def test_a_stop_during_tiled_fusion_leaves_no_folder_and_no_worker(
    tmp_path: Path, capture: Capture
) -> None:
    """Pre-registered line (3): a raising progress callback stops every worker."""
    frames_dir = frames_dir_in(tmp_path)
    seen: list[str] = []

    def stop_after_the_first_frame(message: str) -> None:
        seen.append(message)
        if "fused frame" in message:
            raise KeyboardInterrupt("stop")

    with pytest.raises(KeyboardInterrupt):
        run(
            frames_dir,
            capture,
            tiled_above_voxel=TILED_ABOVE_VOXEL,
            tiled_workers=2,
            on_progress=stop_after_the_first_frame,
        )

    assert leftovers(frames_dir) == []
    assert any("fusing in blocks" in message for message in seen)
    assert seen[-1].strip().startswith(f"fused frame 1/{capture.frames}")
    assert multiprocessing.active_children() == []


def test_a_small_part_judged_at_a_larger_budget_stays_dense(
    tmp_path: Path, capture: Capture
) -> None:
    """The window's case: a lowered budget is not a large part.

    Judged at the module ceiling the sphere's dense voxel is far below the
    threshold, so it fuses densely at the budget in effect, exactly as a call
    without ``tiled_above_voxel`` does.
    """
    judged = run(
        frames_dir_in(tmp_path / "judged"),
        capture,
        tiled_above_voxel=TILED_ABOVE_VOXEL,
        tiled_reference_budget=MAX_VOXELS,
    )
    plain = run(frames_dir_in(tmp_path / "plain"), capture)

    assert isinstance(judged.resolution, TsdfResolution)
    assert judged.resolution == plain.resolution
    assert judged.surface.vertices == plain.surface.vertices


def test_a_threshold_that_is_not_positive_is_refused(tmp_path: Path, capture: Capture) -> None:
    from scanner3d.reconstruction_export import GeometryNotExportable

    frames_dir = frames_dir_in(tmp_path)
    with pytest.raises(GeometryNotExportable, match="not positive"):
        run(frames_dir, capture, tiled_above_voxel=0.0)
    assert leftovers(frames_dir) == []
