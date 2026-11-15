"""tools/headless_export.py: the window's reconstruct and export, without the window.

The registration is stood in for - its own tests cover it - so what is tested is
the tool's wiring: what it hands the export, what it writes, and that a refusal
leaves nothing behind.
"""

from __future__ import annotations

import importlib
import json
import math
import sys
from pathlib import Path
from types import ModuleType

import pytest

from scanner3d.capture_sequence import FRAME_TEMPLATE, publish_piece
from scanner3d.geometry import Rigid, rotation_about_axis
from scanner3d.pipeline import SweepReconstruction
from scanner3d.simulate import FACTORY_INTRINSICS, Sphere, render
from scanner3d.turntable import TurntableNotDetected

CENTRE = (0.0, 0.0, 90.0)
VIEWS = 8


def _tool() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("headless_export")


def _orbit() -> tuple[Rigid, ...]:
    return tuple(
        rotation_about_axis((0.0, 1.0, 0.0), 2.0 * math.pi * index / VIEWS, through=CENTRE)
        for index in range(VIEWS)
    )


@pytest.fixture(scope="module")
def sphere_raw() -> bytes:
    """A sphere seen from one place; turned about its own centre it renders the same."""
    scene = Sphere(centre=CENTRE, radius=20.0)
    return render([scene], intrinsics=FACTORY_INTRINSICS, depth_scale=0.004999999888241291).raw


class _Coherence:
    def __init__(self, coherent: bool | None) -> None:
        self.coherent = coherent

    def statement(self) -> str:
        return "stood in for"

    def refusal_text(self) -> str:
        return "REGISTRATION INCOHERENT (stood in for)"

    def as_dict(self) -> dict[str, object]:
        return {"coherent": self.coherent}


def _stand_in(
    tool: ModuleType, monkeypatch: pytest.MonkeyPatch, *, coherent: bool | None = None
) -> None:
    def no_turntable(*_args: object, **_options: object) -> object:
        raise TurntableNotDetected("stood in for: the frames do not repeat")

    def chain(clouds: list[object], **_options: object) -> SweepReconstruction:
        poses = _orbit()[: len(clouds)]
        return SweepReconstruction(
            poses=poses,
            frames=len(clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=True,
            limitations=("synthetic poses; nothing here was registered",),
        )

    monkeypatch.setattr(tool, "register_turntable", no_turntable)
    monkeypatch.setattr(tool, "reconstruct_sweep", chain)
    monkeypatch.setattr(tool, "check_coherence", lambda *_a, **_o: _Coherence(coherent))
    # A small field keeps the export quick; the arithmetic is the window's.
    monkeypatch.setattr(tool, "WINDOW_BUDGET", 120_000)


def _capture(folder: Path, raw: bytes, frames: int = VIEWS) -> Path:
    folder.mkdir()
    for index in range(frames):
        (folder / f"frame_{index:04d}.raw").write_bytes(raw)
    return folder


def test_a_registered_capture_is_exported_into_a_new_folder_inside_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, sphere_raw: bytes
) -> None:
    tool = _tool()
    _stand_in(tool, monkeypatch)
    capture = _capture(tmp_path / "capture", sphere_raw)
    summary_path = tmp_path / "summary.json"
    poses_path = tmp_path / "poses.json"

    code = tool.main(
        [
            str(capture),
            str(summary_path),
            "--depth-band",
            "60",
            "250",
            "--poses-out",
            str(poses_path),
        ]
    )

    summary = json.loads(summary_path.read_text())
    assert code == 0, summary
    exported = Path(summary["export"]["directory"])
    assert exported.parent == capture
    names = summary["export"]["files"]
    assert any(name.endswith(".obj") for name in names)
    assert sum(name.endswith(".ply") for name in names) == 2
    assert summary["export"]["vertices"] > 0
    assert summary["export"]["presume_behind"] is True
    assert summary["frames"] == {"read": VIEWS, "placed": VIEWS}
    assert summary["registration"]["registration"] == "frame-by-frame"
    assert "not detected" in summary["turntable"]
    poses = json.loads(poses_path.read_text())
    assert [entry["frame"] for entry in poses] == list(range(VIEWS))
    assert [Path(entry["path"]).name for entry in poses] == [
        f"frame_{index:04d}.raw" for index in range(VIEWS)
    ]


def test_the_control_switches_the_rule_off_and_never_gains_a_face(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, sphere_raw: bytes
) -> None:
    tool = _tool()
    _stand_in(tool, monkeypatch)
    faces = {}
    for name, flags in (("with", []), ("without", ["--no-presume-behind"])):
        capture = _capture(tmp_path / name, sphere_raw)
        summary_path = tmp_path / f"{name}.json"
        code = tool.main([str(capture), str(summary_path), "--depth-band", "60", "250", *flags])
        summary = json.loads(summary_path.read_text())
        assert code == 0, summary
        assert summary["export"]["presume_behind"] is (name == "with")
        faces[name] = summary["export"]["faces"]
        presumed = summary["export"]["cubes_with_a_corner_presumed_behind"]
        assert presumed >= 0 if name == "with" else presumed == 0
    assert faces["without"] <= faces["with"]


def test_clouds_past_the_writers_ceiling_are_thinned_by_the_export_and_the_summary_says_so(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, sphere_raw: bytes
) -> None:
    import functools

    tool = _tool()
    _stand_in(tool, monkeypatch)
    capture = _capture(tmp_path / "capture", sphere_raw)
    summary_path = tmp_path / "summary.json"
    assert tool.main([str(capture), str(summary_path)]) == 0
    whole = json.loads(summary_path.read_text())
    assert "cloud_thinned" not in whole
    placed = whole["export"]["points"]
    ceiling = placed // 2
    # The writer's ceiling is the export's own; lowering it there is the same
    # arithmetic a capture past the real one meets.
    monkeypatch.setattr(
        tool,
        "export_reconstruction",
        functools.partial(tool.export_reconstruction, max_points=ceiling),
    )

    code = tool.main([str(capture), str(summary_path)])

    summary = json.loads(summary_path.read_text())
    assert code == 0, summary
    assert summary["cloud_thinned"]["points_before"] == placed
    assert ceiling - VIEWS <= summary["cloud_thinned"]["points_after"] <= ceiling
    assert summary["export"]["points"] == summary["cloud_thinned"]["points_after"]
    assert summary["export"]["vertices"] == whole["export"]["vertices"]
    assert summary["export"]["faces"] == whole["export"]["faces"]


def test_an_incoherent_registration_exports_nothing_and_says_what_refused_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, sphere_raw: bytes
) -> None:
    tool = _tool()
    _stand_in(tool, monkeypatch, coherent=False)
    capture = _capture(tmp_path / "capture", sphere_raw)
    summary_path = tmp_path / "summary.json"

    code = tool.main([str(capture), str(summary_path)])

    summary = json.loads(summary_path.read_text())
    assert code == 1
    assert summary["refused_by"] == "coherence"
    assert "export" not in summary
    assert sorted(path.name for path in capture.iterdir()) == [
        f"frame_{index:04d}.raw" for index in range(VIEWS)
    ]


def test_one_view_repeated_is_refused_by_readiness_and_exports_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, sphere_raw: bytes
) -> None:
    """The export's own gate, reached through the tool: frames that never moved."""
    tool = _tool()
    _stand_in(tool, monkeypatch)
    still = SweepReconstruction(
        poses=tuple(_orbit()[0] for _ in range(VIEWS)),
        frames=VIEWS,
        revisits_found=0,
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=True,
        limitations=("synthetic poses; nothing here was registered",),
    )
    monkeypatch.setattr(tool, "reconstruct_sweep", lambda *_a, **_o: still)
    capture = _capture(tmp_path / "capture", sphere_raw)
    summary_path = tmp_path / "summary.json"

    code = tool.main([str(capture), str(summary_path)])

    summary = json.loads(summary_path.read_text())
    assert code == 1
    assert summary["refused_by"] == "readiness"
    assert [path for path in capture.iterdir() if path.is_dir()] == []


def test_a_capture_in_pieces_is_joined_as_the_window_joins_it_and_exported(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, sphere_raw: bytes
) -> None:
    """Each piece offered to the turntable model inside the join; coherence read piece by piece."""
    import scanner3d.pieces as pieces_module

    tool = _tool()
    _stand_in(tool, monkeypatch)
    never = "a capture in pieces was registered as one"

    def not_as_one(*_args: object, **_options: object) -> object:
        raise AssertionError(never)

    monkeypatch.setattr(tool, "register_turntable", not_as_one)
    monkeypatch.setattr(tool, "reconstruct_sweep", not_as_one)
    seen: list[dict[str, object]] = []

    def joined(sequence: object, clouds: list[object], **options: object) -> SweepReconstruction:
        seen.append({"clouds": len(clouds), **options})
        return SweepReconstruction(
            poses=_orbit(),
            frames=len(clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=("This capture was scanned in 2 pieces.",),
            placed=tuple(range(VIEWS)),
            pieces=(
                {"piece": 1, "status": "anchor", "statement": "piece 1: the anchor"},
                {"piece": 2, "status": "joined offline", "statement": "piece 2: joined offline"},
            ),
        )

    monkeypatch.setattr(pieces_module, "assemble_capture", joined)
    checked: list[object] = []

    def coherence(*_args: object, **options: object) -> _Coherence:
        checked.append(options.get("pieces"))
        return _Coherence(None)

    monkeypatch.setattr(tool, "check_coherence", coherence)
    capture = _capture(tmp_path / "capture", sphere_raw, frames=VIEWS // 2)
    piece = publish_piece(capture, number=2, start_index=VIEWS // 2, started_by="resume")
    for index in range(VIEWS // 2, VIEWS):
        (piece.directory / FRAME_TEMPLATE.format(index=index)).write_bytes(sphere_raw)
    summary_path = tmp_path / "summary.json"

    code = tool.main([str(capture), str(summary_path)])

    summary = json.loads(summary_path.read_text())
    assert code == 0, summary
    (call,) = seen
    assert call["clouds"] == VIEWS
    frames = call["turntable"]
    assert isinstance(frames, pieces_module.TurntableFrames)
    assert len(frames.raws) == VIEWS and frames.depth_scale > 0.0
    assert frames.times is None or len(frames.times) == VIEWS
    images = call["images"]
    assert isinstance(images, pieces_module.DepthImages)
    assert len(images.raws) == VIEWS and images.supports is None
    # Pose-matched pairs are taken inside a piece: the check is told which frame is whose.
    assert checked == [(1,) * (VIEWS // 2) + (2,) * (VIEWS // 2)]
    assert summary["registration"]["registration"] == "pieces"
    assert [piece["status"] for piece in summary["registration"]["pieces"]] == [
        "anchor",
        "joined offline",
    ]
    assert summary["frames"] == {"read": VIEWS, "placed": VIEWS}
    assert summary["export"]["vertices"] > 0
    assert Path(summary["export"]["directory"]).parent == capture


def test_a_folder_that_is_not_a_capture_is_unusable(tmp_path: Path) -> None:
    tool = _tool()
    empty = tmp_path / "empty"
    empty.mkdir()
    summary_path = tmp_path / "summary.json"

    code = tool.main([str(empty), str(summary_path)])

    assert code == 2
    assert "unusable" in json.loads(summary_path.read_text())
