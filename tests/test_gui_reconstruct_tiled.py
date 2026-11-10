"""The window fuses a large part in blocks, judged at its production budget.

Pre-registered line (4) of the tiled field's second attempt (docs/roadmap.md,
2026-11-09): a window test whose scene is larger than 0.84 mm at the window's
128^3 production budget exports through the tiled field. The scene is one real
sphere frame placed four times, 300 mm apart, by a stubbed registration, so the
placed part spans about 340 mm in each axis while the fusion stays small. The
window's budget is left at its production value; the judgement is made at
:data:`scanner3d.gui.TILING_REFERENCE_BUDGET` either way.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

pytest.importorskip("PySide6")

from scanner3d import gui, pipeline
from scanner3d.geometry import IDENTITY_MATRIX, Rigid
from scanner3d.gui import ReconstructionOutcome
from scanner3d.pipeline import SweepReconstruction
from scanner3d.reconstruction_export import (
    OUTPUT_PREFIX,
    RECORD_NAME,
    TILED_ABOVE_VOXEL,
    TILED_VOXEL,
    TiledResolution,
)
from tests.gui_harness import CaptureWindow, sphere_raw_frame, start_reconstruct, stub_readiness

FRAMES = 4
SPREAD = 300.0
OFFSETS = ((0.0, 0.0, 0.0), (SPREAD, 0.0, 0.0), (0.0, SPREAD, 0.0), (0.0, 0.0, SPREAD))


def spread_registration(monkeypatch: pytest.MonkeyPatch) -> None:
    """Each frame's camera moved 300 mm along a different axis, fitted to nothing."""

    def run(clouds: object, **_kwargs: object) -> SweepReconstruction:
        poses = tuple(Rigid(rotation=IDENTITY_MATRIX, translation=offset) for offset in OFFSETS)
        return SweepReconstruction(
            poses=poses,
            frames=len(poses),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=("a synthetic registration, fitted to nothing",),
        )

    monkeypatch.setattr(pipeline, "reconstruct_sweep", run)


def test_a_part_too_large_for_the_production_budget_is_fused_in_blocks(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    frames_dir = tmp_path / "capture"
    frames_dir.mkdir()
    raw = sphere_raw_frame()
    for index in range(FRAMES):
        (frames_dir / f"frame_{index:04d}.raw").write_bytes(raw)
    spread_registration(monkeypatch)
    # Four copies of one view, placed by poses fitted to nothing: the readiness
    # gates are right to refuse that, and it is not what this test asks.
    stub_readiness(monkeypatch)
    window = CaptureWindow(frames=1)

    start_reconstruct(window, frames_dir, monkeypatch)

    outcome = window.result
    assert isinstance(outcome, ReconstructionOutcome), window.report
    export = outcome.export
    assert isinstance(export.resolution, TiledResolution)
    assert export.resolution.voxel_size == TILED_VOXEL
    assert export.resolution.dense.voxel_budget == gui.TILING_REFERENCE_BUDGET == 128**3
    assert export.resolution.dense.voxel_size > TILED_ABOVE_VOXEL
    assert export.face_count > 0

    (directory,) = sorted(p for p in frames_dir.iterdir() if p.name.startswith(OUTPUT_PREFIX))
    record = json.loads((directory / RECORD_NAME).read_text(encoding="ascii"))
    assert record["mesh"]["resolution"]["field"] == "tiled"
    assert record["mesh"]["resolution"]["judged_at_voxel_budget"] == 128**3
    assert record["readiness"]["ready"] is True
    assert "blocks of" in window.report
