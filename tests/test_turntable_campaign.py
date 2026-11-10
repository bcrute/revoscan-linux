"""tools/turntable_campaign.py: one long sweep cut into acquisitions at each lift."""

from __future__ import annotations

import importlib
import json
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from scanner3d.geometry import Rigid
from scanner3d.project import read_project, write_project
from scanner3d.simulate import Box, Shape, Sphere, turntable_sweep

IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
TURN = 24


def _campaign() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("turntable_campaign")


def test_quiet_neighbours_make_no_event_and_a_burst_makes_one() -> None:
    campaign = _campaign()
    quiet = np.full(200, 0.15)
    assert campaign.disruptions(quiet) == []
    lifted = quiet.copy()
    lifted[[80, 84, 90, 101]] = [3.0, 5.0, np.inf, 2.0]  # the hand in, out and back
    assert campaign.disruptions(lifted) == [(80, 102)]
    # Two lifts far apart stay two events.
    lifted[170] = 4.0
    assert campaign.disruptions(lifted) == [(80, 102), (170, 171)]


def test_a_quiet_sweep_is_never_cut_on_noise() -> None:
    campaign = _campaign()
    # Neighbour differences at four times a very small median are still under
    # the floor, so they are not lifts.
    differences = np.full(100, 0.05)
    differences[50] = 0.5
    assert campaign.disruptions(differences) == []


def test_stretches_drop_a_margin_beside_each_event_only() -> None:
    campaign = _campaign()
    assert campaign.stretches(1000, [], margin=15) == [(0, 999)]
    assert campaign.stretches(1000, [(400, 420)], margin=15) == [(0, 384), (436, 999)]
    # An event at the very start leaves nothing before it.
    assert campaign.stretches(100, [(0, 5)], margin=15) == [(21, 99)]


def _write_sweep(folder: Path, raws: list[bytes]) -> None:
    folder.mkdir()
    for index, raw in enumerate(raws):
        (folder / f"frame_{index:04d}.raw").write_bytes(raw)


@pytest.fixture(scope="module")
def turning() -> list[bytes]:
    shapes: list[Shape] = [
        Box(half_extents=(20.0, 10.0, 12.0), pose=Rigid.of(IDENTITY, (60.0, 8.0, 175.0))),
        Sphere(centre=(35.0, -6.0, 185.0), radius=12.0),
    ]
    frames, _ = turntable_sweep(
        shapes, frames=TURN, axis=(0.0, 1.0, 0.0), through=(50.0, 0.0, 180.0)
    )
    return [frame.raw for frame in frames]


def test_a_sweep_with_a_lift_splits_into_two_acquisitions_with_their_records(
    tmp_path: Path, turning: list[bytes]
) -> None:
    campaign = _campaign()
    # Three turns, a lift (an empty view: nothing in the band), three more.
    empty = np.zeros(400 * 640, dtype="<u2").tobytes()
    raws = turning * 3 + [empty] * 4 + turning * 3
    capture = tmp_path / "long"
    _write_sweep(capture, raws)
    times = [0.217 * k for k in range(len(raws))]
    write_project(
        capture,
        source="sweep",
        capture={"frame_times_s": times, "depth_band": {"near": 100.0, "far": 260.0}},
    )

    pieces = campaign.split(
        capture, tmp_path / "out", band=(100.0, 260.0), min_laps=2.0, min_lag=8, margin=2
    )

    used = [piece for piece in pieces if piece.used]
    assert len(used) == 2
    assert all(piece.period == TURN for piece in used)
    first, second = used
    assert first.first == 0 and first.last < 3 * TURN
    assert second.first > 3 * TURN + 4 and second.last == len(raws) - 1
    folder = tmp_path / "out" / str(second.folder)
    linked = sorted(folder.glob("frame_*.raw"))
    assert len(linked) == second.last - second.first + 1
    assert linked[0].read_bytes() == raws[second.first]
    record = read_project(folder / "scan.scanner3d").capture
    assert record["frames"] == [second.first, second.last]
    assert record["frame_times_s"] == pytest.approx(times[second.first : second.last + 1])
    assert record["depth_band"] == {"near": 100.0, "far": 260.0}
    report = json.loads((tmp_path / "out" / "campaign.json").read_text())
    assert len(report["events"]) == 1
    assert [piece["used"] for piece in report["pieces"]] == [True, True]


def test_a_piece_under_the_laps_asked_for_is_reported_and_not_used(
    tmp_path: Path, turning: list[bytes]
) -> None:
    campaign = _campaign()
    empty = np.zeros(400 * 640, dtype="<u2").tobytes()
    # Two turns after the lift, less the margin: a period, but under two laps.
    raws = turning * 3 + [empty] * 4 + turning * 2
    capture = tmp_path / "long"
    _write_sweep(capture, raws)

    pieces = campaign.split(
        capture, tmp_path / "out", band=(100.0, 260.0), min_laps=2.0, min_lag=8, margin=2
    )

    assert [piece.used for piece in pieces] == [True, False]
    assert "laps" in pieces[1].reason
    assert not (tmp_path / "out" / "acquisition-01").exists()


def test_the_summary_carries_each_pieces_scores_corrected_and_factory(tmp_path: Path) -> None:
    campaign = _campaign()
    folder = tmp_path / "piece-1"
    folder.mkdir()
    (folder / "score-ball.json").write_text(
        json.dumps({"error_mm": 0.12, "fused": {"inlier_fraction": 0.97}, "in_tolerance": True})
    )
    (folder / "score-ball-factory.json").write_text(
        json.dumps({"error_mm": -0.25, "fused": {"inlier_fraction": 0.96}, "in_tolerance": True})
    )

    columns = campaign._score_columns(folder)

    assert columns == {
        "ball_error_mm": 0.12,
        "ball_inliers": 0.97,
        "in_tolerance": True,
        "ball_error_mm_factory": -0.25,
        "ball_inliers_factory": 0.96,
        "in_tolerance_factory": True,
    }


def test_adopt_takes_separate_acquisitions_and_leaves_out_a_disturbed_or_short_one(
    tmp_path: Path, turning: list[bytes]
) -> None:
    campaign = _campaign()
    empty = np.zeros(400 * 640, dtype="<u2").tobytes()
    _write_sweep(tmp_path / "ball-01", turning * 3)
    _write_sweep(tmp_path / "ball-02", turning * 2 + [empty] * 2 + turning)
    _write_sweep(tmp_path / "ball-03", turning + turning[: TURN // 2])
    (tmp_path / "sitting.json").write_text("[]")

    pieces = campaign.adopt(tmp_path, band=(100.0, 260.0), min_laps=2.0, min_lag=8)

    assert [piece.folder for piece in pieces] == ["ball-01", "ball-02", "ball-03"]
    assert [piece.used for piece in pieces] == [True, False, False]
    assert pieces[0].period == TURN and pieces[0].last == 3 * TURN - 1
    assert pieces[1].reason.startswith("disturbed at frames")
    report = json.loads((tmp_path / "campaign.json").read_text())
    assert [piece["used"] for piece in report["pieces"]] == [True, False, False]
