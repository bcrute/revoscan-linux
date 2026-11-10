"""tools/r2_single_frame.py: the scorer's single-frame measure, without poses."""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest

from scanner3d.simulate import Sphere, turntable_sweep

CUE = 57.265
FRAMES = 8
BALL = Sphere(centre=(12.0, 4.0, 175.0), radius=CUE / 2)
BAND = (100.0, 260.0)


def _tool(name: str) -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module(name)


@pytest.fixture(scope="module")
def sweep(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, Path]:
    """A ball turned about an axis beside it: the frames, and their true poses."""
    folder = tmp_path_factory.mktemp("r2") / "ball"
    folder.mkdir()
    frames, poses = turntable_sweep(
        [BALL], frames=FRAMES, axis=(0.0, 1.0, 0.0), through=(0.0, 0.0, 175.0)
    )
    entries = []
    for index, (frame, pose) in enumerate(zip(frames, poses, strict=True)):
        path = folder / f"frame_{index:04d}.raw"
        path.write_bytes(frame.raw)
        entries.append({"frame": index, "path": str(path), **pose.inverse().as_dict()})
    poses_path = folder.parent / "poses.json"
    poses_path.write_text(json.dumps(entries), encoding="utf-8")
    return folder, poses_path


def test_the_single_frame_diameter_is_the_balls(sweep: tuple[Path, Path]) -> None:
    folder, _ = sweep

    report = _tool("r2_single_frame").single_frames(folder, BAND, factory=True)

    # Not every view of the turned ball gives a fit; the scorer has the same ones.
    assert 3 <= report["fits"] <= FRAMES
    assert abs(report["error_mm"]) < 0.1
    assert report["error_percent"] == pytest.approx(100.0 * report["error_mm"] / CUE)


def test_it_is_the_number_the_scorer_reports_under_poses(sweep: tuple[Path, Path]) -> None:
    """R2 was written for the scorer's measure; this must be that measure."""
    folder, poses_path = sweep

    alone = _tool("r2_single_frame").single_frames(folder, BAND, factory=True)
    scored = _tool("stage2_score").score_ball(folder, poses_path, band=BAND, factory=True)

    assert alone["fits"] == scored["single_frame"]["fits"]
    assert alone["median_mm"] == pytest.approx(scored["single_frame"]["median_mm"], abs=1e-9)
    assert alone["spread_mm"] == pytest.approx(scored["single_frame"]["spread_mm"], abs=1e-9)


def test_the_command_writes_corrected_and_factory_side_by_side(
    sweep: tuple[Path, Path], tmp_path: Path
) -> None:
    folder, _ = sweep
    out = tmp_path / "r2.json"

    code = _tool("r2_single_frame").main([str(folder), str(out), "--band", "100", "260"])

    assert code == 0
    report = json.loads(out.read_text())
    assert report["reference_mm"] == CUE
    # The frames are rendered under the factory record, so the factory reading
    # is the true one and the corrected reading is the correction's size away.
    assert abs(report["factory"]["error_mm"]) < 0.1
    assert report["corrected"]["median_mm"] != report["factory"]["median_mm"]


def test_a_folder_without_frames_is_refused(tmp_path: Path) -> None:
    tool = _tool("r2_single_frame")
    with pytest.raises(_tool("stage2_score").ScoreError, match="holds no frames"):
        tool.single_frames(tmp_path, BAND, factory=True)
