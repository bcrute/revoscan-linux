"""tools/turntable_sitting.py: the owner's sitting, with the scanner faked."""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path
from types import ModuleType

import numpy as np


def _sitting() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("turntable_sitting")


def _frame(depth_mm: float, top_row: int = 100) -> bytes:
    """Half the picture at one depth, its first row ``top_row`` below the top edge."""
    codes = np.zeros((400, 640), dtype="<u2")
    codes[top_row : top_row + 200] = round(depth_mm / 0.005)
    return codes.tobytes()


def _fake_sweep(depth_mm: float, *, exit_code: int = 0, dropped: int = 0, top_row: int = 100):
    """A stand-in for ``scanner3d sweep`` that writes three frames and its record."""
    commands: list[list[str]] = []

    def execute(command: list[str]) -> int:
        commands.append(command)
        out = Path(command[command.index("sweep") + 1])
        out.mkdir()
        for index in range(3):
            (out / f"frame_{index:04d}.raw").write_bytes(_frame(depth_mm, top_row))
        record = Path(command[command.index("--json-out") + 1])
        record.write_text(json.dumps({"kept": 3, "dropped_by_sequence": dropped}))
        return exit_code

    return execute, commands


def test_a_sitting_runs_one_recipe_sweep_per_acquisition_after_each_prompt(tmp_path: Path) -> None:
    sitting = _sitting()
    execute, commands = _fake_sweep(163.0)
    prompts: list[str] = []

    code = sitting.run("ball", tmp_path, 3, 1, ask=prompts.append, execute=execute, busy=lambda: [])

    assert code == 0
    assert len(prompts) == 3
    assert [Path(c[c.index("sweep") + 1]).name for c in commands] == [
        "ball-01",
        "ball-02",
        "ball-03",
    ]
    for command in commands:
        assert command[command.index("--frame-time-ms") + 1] == "10"
        assert command[command.index("--exposure-ms") + 1] == "10"
    log = json.loads((tmp_path / "ball" / "sitting.json").read_text())
    assert [entry["notes"] for entry in log] == [[], [], []]
    assert log[0]["median_depth_mm"] == 163.0


def test_nothing_is_captured_while_another_program_holds_the_scanner(tmp_path: Path) -> None:
    sitting = _sitting()
    execute, commands = _fake_sweep(163.0)

    code = sitting.run(
        "target", tmp_path, 2, 1, ask=lambda _: "", execute=execute, busy=lambda: ["4242"]
    )

    assert code == 3
    assert commands == []


def test_a_failed_sweep_stops_the_sitting(tmp_path: Path) -> None:
    sitting = _sitting()
    execute, commands = _fake_sweep(163.0, exit_code=9)

    code = sitting.run("ball", tmp_path, 3, 1, ask=lambda _: "", execute=execute, busy=lambda: [])

    assert code == 9
    assert len(commands) == 1


def test_dropped_frames_and_a_depth_outside_the_recipe_are_noted(tmp_path: Path) -> None:
    sitting = _sitting()
    execute, _ = _fake_sweep(215.0, dropped=4)

    sitting.run("ball", tmp_path, 1, 1, ask=lambda _: "", execute=execute, busy=lambda: [])

    (entry,) = json.loads((tmp_path / "ball" / "sitting.json").read_text())
    assert any("dropped" in note for note in entry["notes"])
    assert any("215 mm, outside" in note for note in entry["notes"])


def test_a_subject_cropped_at_the_top_edge_is_noted(tmp_path: Path) -> None:
    """2026-11-10: ``ball-01`` was cropped at the top and nothing said so."""
    sitting = _sitting()
    cropped, _ = _fake_sweep(172.0, top_row=0)
    sitting.run("ball", tmp_path, 1, 1, ask=lambda _: "", execute=cropped, busy=lambda: [])
    clear, _ = _fake_sweep(172.0, top_row=5)

    sitting.run("ball", tmp_path, 1, 2, ask=lambda _: "", execute=clear, busy=lambda: [])

    log = json.loads((tmp_path / "ball" / "sitting.json").read_text())
    assert log[0]["top_margin_rows"] == 0
    assert any("top edge" in note for note in log[0]["notes"])
    assert any("take this one again" in note for note in log[0]["notes"])
    assert log[1]["top_margin_rows"] == 5
    assert log[1]["notes"] == []


def test_a_target_at_the_top_edge_is_noted_without_a_retake(tmp_path: Path) -> None:
    sitting = _sitting()
    cropped, _ = _fake_sweep(172.0, top_row=0)

    sitting.run("target", tmp_path, 1, 1, ask=lambda _: "", execute=cropped, busy=lambda: [])

    (entry,) = json.loads((tmp_path / "target" / "sitting.json").read_text())
    assert entry["notes"] == [
        "the target reaches the top edge of the picture (0 clear row(s)) and is cropped "
        "there for part of the turn"
    ]


def test_a_scanner_moved_since_the_first_acquisition_is_noted(tmp_path: Path) -> None:
    """Inside the recipe's span, but not where the sitting started."""
    sitting = _sitting()
    first, _ = _fake_sweep(172.0)
    sitting.run("ball", tmp_path, 1, 1, ask=lambda _: "", execute=first, busy=lambda: [])
    moved, _ = _fake_sweep(181.0)

    sitting.run("ball", tmp_path, 1, 2, ask=lambda _: "", execute=moved, busy=lambda: [])

    log = json.loads((tmp_path / "ball" / "sitting.json").read_text())
    assert log[0]["notes"] == []
    assert log[1]["notes"] == [
        "median depth 181 mm against 172 on the first acquisition: has the scanner moved?"
    ]


def test_an_existing_acquisition_is_never_overwritten(tmp_path: Path) -> None:
    sitting = _sitting()
    (tmp_path / "ball" / "ball-02").mkdir(parents=True)
    execute, commands = _fake_sweep(163.0)

    code = sitting.run("ball", tmp_path, 3, 2, ask=lambda _: "", execute=execute, busy=lambda: [])

    assert code == 2
    assert commands == []
