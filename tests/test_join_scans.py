"""tools/join_scans.py: two scans, each registered on its own, joined by one rigid motion.

The join is stood in for - ``tests/test_pieces.py`` covers it - so what is tested
is the tool's wiring: that each scan goes in as a piece with the poses it came
with, that the motion written is the one the join moved the second scan by, and
what is written when there is no join or nothing to join.
"""

from __future__ import annotations

import importlib
import json
import math
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from scanner3d.geometry import Rigid, rotation_about_axis
from scanner3d.simulate import FACTORY_INTRINSICS, Sphere, render

CENTRE = (0.0, 0.0, 90.0)
MOTION = rotation_about_axis((0.0, 0.0, 1.0), math.pi, through=(3.0, -2.0, 90.0))


def _tool() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("join_scans")


@pytest.fixture(scope="module")
def sphere_raw() -> bytes:
    scene = Sphere(centre=CENTRE, radius=20.0)
    return render([scene], intrinsics=FACTORY_INTRINSICS, depth_scale=0.004999999888241291).raw


def _scan(folder: Path, raw: bytes, frames: int) -> tuple[Path, Path, list[Rigid]]:
    """A capture of ``frames`` frames and its poses file: the sphere turned about its centre."""
    capture = folder / "capture"
    capture.mkdir(parents=True)
    poses = [
        rotation_about_axis((0.0, 1.0, 0.0), 2.0 * math.pi * index / frames, through=CENTRE)
        for index in range(frames)
    ]
    records = []
    for index, pose in enumerate(poses):
        path = capture / f"frame-{index:04d}.raw"
        path.write_bytes(raw)
        records.append({"frame": index, "path": str(path), **pose.as_dict()})
    poses_path = folder / "poses.json"
    poses_path.write_text(json.dumps(records), encoding="utf-8")
    return capture, poses_path, poses


def _joins(moved_by: Rigid | None, seen: dict[str, object]) -> Callable[..., SimpleNamespace]:
    """A join that keeps the first piece where it is and moves the second, or leaves it out."""

    def assemble(
        pieces: Sequence[object],
        clouds: Sequence[object],
        _indices: object,
        *,
        register: Callable[[object, object], object],
        **options: object,
    ) -> SimpleNamespace:
        placed: dict[int, Rigid] = {}
        for number, piece in enumerate(pieces):
            positions = piece.positions  # type: ignore[attr-defined]
            own = register([clouds[p] for p in positions], None)
            if number and moved_by is None:
                continue
            for position, pose in zip(positions, own.poses, strict=True):  # type: ignore[attr-defined]
                placed[position] = moved_by.compose(pose) if number and moved_by else pose
        seen["options"] = options
        seen["pieces"] = [len(piece.positions) for piece in pieces]  # type: ignore[attr-defined]
        return SimpleNamespace(
            pieces=({"number": 1}, {"number": 2}),
            positions=tuple(sorted(placed)),
            poses=tuple(placed[p] for p in sorted(placed)),
        )

    return assemble


def _run(tool: ModuleType, tmp_path: Path, raw: bytes, *more: str) -> tuple[int, dict[str, object]]:
    anchor, anchor_poses, _ = _scan(tmp_path / "a", raw, 8)
    other, other_poses, _ = _scan(tmp_path / "b", raw, 6)
    out = tmp_path / "join.json"
    code = tool.main(
        [str(anchor), str(anchor_poses), str(other), str(other_poses), str(out), *more]
    )
    return code, json.loads(out.read_text(encoding="utf-8"))


def test_the_motion_written_is_the_one_the_join_moved_the_second_scan_by(
    tmp_path: Path, sphere_raw: bytes, monkeypatch: pytest.MonkeyPatch
) -> None:
    tool = _tool()
    seen: dict[str, object] = {}
    monkeypatch.setattr(tool, "assemble", _joins(MOTION, seen))

    code, record = _run(tool, tmp_path, sphere_raw, "--anchor-stride", "1", "--other-stride", "2")

    assert code == 0 and record["joined"] is True
    # Each scan went in as one piece, thinned by its stride, with the poses it came with.
    assert seen["pieces"] == [8, 3]
    assert record["anchor_frames_used"] == 8 and record["other_frames_used"] == 3
    options = seen["options"]
    assert isinstance(options, dict)
    assert options["joint_refinement"] is False and options["use_live_joins"] is False
    # The frames it thinned to go with their clouds as depth images, each with its support.
    images = options["images"]
    assert len(images.raws) == 11 and len(images.supports) == 11
    motion = record["motion"]
    assert isinstance(motion, dict)
    for row, expected in zip(motion["rotation"], MOTION.rotation, strict=True):
        assert row == pytest.approx(expected, abs=1e-12)
    assert motion["translation"] == pytest.approx(MOTION.translation, abs=1e-9)
    assert record["rigid_to_mm"] == pytest.approx(0.0, abs=1e-9)
    assert record["anchor_moved_mm"] == 0.0


def test_a_scan_the_join_leaves_out_is_said_not_to_be_joined(
    tmp_path: Path, sphere_raw: bytes, monkeypatch: pytest.MonkeyPatch
) -> None:
    tool = _tool()
    monkeypatch.setattr(tool, "assemble", _joins(None, {}))

    code, record = _run(tool, tmp_path, sphere_raw, "--anchor-stride", "1", "--other-stride", "1")

    assert code == 1 and record["joined"] is False
    assert "motion" not in record
    assert record["pieces"] == [{"number": 1}, {"number": 2}]


def test_frames_are_taken_from_the_range_asked_for(
    tmp_path: Path, sphere_raw: bytes, monkeypatch: pytest.MonkeyPatch
) -> None:
    tool = _tool()
    seen: dict[str, object] = {}
    monkeypatch.setattr(tool, "assemble", _joins(MOTION, seen))

    code, record = _run(
        tool,
        tmp_path,
        sphere_raw,
        "--anchor-stride",
        "1",
        "--other-stride",
        "2",
        "--other-frames",
        "1",
        "5",
    )

    assert code == 0
    assert seen["pieces"] == [8, 3]  # frames 1, 3 and 5 of the second scan
    assert record["other_frames"] == [1, 5]


def test_an_anchor_no_larger_than_the_other_scan_is_refused_before_anything_is_joined(
    tmp_path: Path, sphere_raw: bytes, monkeypatch: pytest.MonkeyPatch
) -> None:
    tool = _tool()
    monkeypatch.setattr(tool, "assemble", lambda *_a, **_k: pytest.fail("nothing to join"))

    code, record = _run(tool, tmp_path, sphere_raw, "--anchor-stride", "2", "--other-stride", "1")

    assert code == 2
    assert "thin the other further" in str(record["unusable"])


def test_poses_that_cannot_be_read_are_unusable_input(tmp_path: Path, sphere_raw: bytes) -> None:
    tool = _tool()
    anchor, _, _ = _scan(tmp_path / "a", sphere_raw, 4)
    out = tmp_path / "join.json"

    code = tool.main([str(anchor), str(tmp_path / "none.json"), str(anchor), "x.json", str(out)])

    assert code == 2
    assert "FileNotFoundError" in json.loads(out.read_text(encoding="utf-8"))["unusable"]
