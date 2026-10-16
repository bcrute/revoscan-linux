"""The window's Reconstruct with a registration that left a frame out, and the refinement's lines.

A frame the frame-by-frame registration could not place has no pose, so the
window must fuse, check and export the PLACED frames only - never pair five
poses with six frames - and must say which frame it left out and why, in the
report and in the project file, next to what the joint refinement did. The
refinement's own progress lines move the job bar.

Offline, through :mod:`tests.gui_harness`: real sphere frames on disk, the
deprojection and the registration stood in for, the real
:meth:`~scanner3d.gui.ScannerWindow._start_reconstruct` and export.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path
from typing import cast

import pytest

pytest.importorskip("PySide6")

from scanner3d import gui, pipeline
from scanner3d.geometry import Point, Rigid, rotation_about_axis
from scanner3d.gui import JobProgress, ReconstructionOutcome, reconstruction_progress
from scanner3d.joint_refinement import skipped
from scanner3d.pipeline import DroppedFrame, SweepReconstruction
from scanner3d.project import PROJECT_NAME, read_project
from scanner3d.reconstruction_export import export_reconstruction
from scanner3d.tracking import TRACK_DISAGREEMENT_TYPE
from tests.gui_harness import (
    REGISTRATION_STEP_RADIANS,
    CaptureWindow,
    mesh_budget,
    meshable_clouds,
    sphere_raw_frame,
    start_reconstruct,
    stub_readiness,
)

__all__ = ["mesh_budget", "meshable_clouds"]

_DROPPED = 2


def _capture(tmp_path: Path, frames: int) -> Path:
    frames_dir = tmp_path / "capture"
    frames_dir.mkdir()
    raw = sphere_raw_frame()
    for index in range(frames):
        (frames_dir / f"frame_{index:04d}.raw").write_bytes(raw)
    return frames_dir


def _registration_leaving_out(monkeypatch, dropped: int) -> list[int]:
    offered: list[int] = []

    def run(frame_clouds: Sequence[Sequence[Point]], **_kwargs: object) -> SweepReconstruction:
        offered.append(len(frame_clouds))
        placed = tuple(k for k in range(len(frame_clouds)) if k != dropped)
        return SweepReconstruction(
            poses=tuple(
                rotation_about_axis(
                    (0.0, 1.0, 0.0), REGISTRATION_STEP_RADIANS * k, through=(0.0, 0.0, 120.0)
                )
                for k in placed
            ),
            frames=len(frame_clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=("a synthetic registration, fitted to nothing",),
            placed=placed,
            dropped=(
                DroppedFrame(
                    dropped,
                    TRACK_DISAGREEMENT_TYPE,
                    "tracking refused this frame: its references put it 5.9 mm apart",
                    {"accepted": False},
                ),
            ),
            joint_refinement=skipped("a synthetic reason", len(placed)),
        )

    monkeypatch.setattr(pipeline, "reconstruct_sweep", run)
    return offered


def test_a_frame_left_out_is_neither_fused_nor_exported_and_is_named(
    tmp_path: Path, monkeypatch, meshable_clouds: list[int], mesh_budget: int
) -> None:
    frames = 5
    frames_dir = _capture(tmp_path, frames)
    offered = _registration_leaving_out(monkeypatch, _DROPPED)
    stub_readiness(monkeypatch)
    exported: list[tuple[int, int, int]] = []

    def spy(*args: object, **kwargs: object):
        clouds_given = cast(Sequence[object], args[1])
        poses_given = cast(Sequence[Rigid], args[2])
        raws_given = cast(Sequence[bytes], kwargs["raw_frames"])
        exported.append((len(clouds_given), len(poses_given), len(raws_given)))
        return export_reconstruction(*args, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(gui, "export_reconstruction", spy)
    window = CaptureWindow(frames=1)

    start_reconstruct(window, frames_dir, monkeypatch)

    outcome = window.result
    assert isinstance(outcome, ReconstructionOutcome), window.report
    assert offered == [frames]
    # Four placed frames: four clouds, four poses, four raw frames fused.
    assert exported == [(frames - 1, frames - 1, frames - 1)]
    assert outcome.export.integration.frames_offered == frames - 1
    statement = f"placed {frames - 1} of {frames} frames; 1 could not be placed and were left out"
    assert statement in window.report
    assert f"from all {frames - 1} full-resolution frames that were placed" in window.report
    # And the scan's own record names it, beside what the refinement did.
    project = read_project(frames_dir / PROJECT_NAME)
    (entry,) = project.reconstructions
    registration = cast(dict[str, object], entry["registration"])
    assert registration["registration"] == "frame-by-frame"
    assert registration["placed_frames"] == frames - 1
    (named,) = cast(list[dict[str, object]], registration["dropped_frames"])
    assert named["frame"] == _DROPPED
    assert Path(str(named["path"])).name == f"frame_{_DROPPED:04d}.raw"
    assert named["failure_type"] == TRACK_DISAGREEMENT_TYPE
    refinement = cast(dict[str, object], registration["joint_refinement"])
    assert refinement["ran"] is False
    assert refinement["reason"] == "a synthetic reason"


def test_the_joint_refinement_lines_move_the_bar() -> None:
    assert reconstruction_progress("joint refinement: 240 of 240 frames, 8 thread(s)") == (
        JobProgress("refining poses")
    )
    assert reconstruction_progress(
        "  joint 2 5/12: gate 0.8 mm, 812 pairs, weighted residual 0.0773 mm, largest update "
        "0.307 mm"
    ) == JobProgress("refining poses", 5, 12)
    assert reconstruction_progress("joint refinement not run: it was not requested") is None
