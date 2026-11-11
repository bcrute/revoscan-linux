"""tools/stage4_score.py: the detailed part's dimensions read off points with a known answer."""

from __future__ import annotations

import functools
import importlib
import json
import struct
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

#: The pre-registered line on the scorer: the design reads as itself this closely.
EXACT = 0.02


def _score() -> ModuleType:
    tools = str(Path(__file__).resolve().parents[1] / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("stage4_score")


@functools.cache
def _part() -> ModuleType:
    return _score().part_module()


@functools.cache
def _design() -> np.ndarray:
    """Points on everything a camera above the part could see, 0.2 mm apart."""
    drift = importlib.import_module("drift_against_truth")
    triangles = np.array(_part().assembled(), dtype=np.float64)
    seen = triangles[triangles[:, :, 2].max(axis=1) > 1e-6]
    points, _normals = drift.sample_mesh(seen, 0.2, seed=1)
    points.setflags(write=False)
    return points


@functools.cache
def _table() -> np.ndarray:
    """A table wider than the part and not centred on it, seen wherever the part does not cover."""
    part = _part()
    a, b, _ = part.pieces()
    xs, ys = np.meshgrid(np.arange(-190.0, 310.0, 0.5), np.arange(-110.0, 190.0, 0.5))
    grid = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    under = (np.abs(grid[:, 0]) < part.HALF_LENGTH) & (np.abs(grid[:, 1]) < part.HALF_WIDTH)
    through = [
        (x, y, 0.0)
        for x, y, _z in grid[under]
        if not (part._height_at(a, x, y) or part._height_at(b, x, y))
    ]
    return np.concatenate([grid[~under], np.array(through)])


def _rows(points: np.ndarray, reference: dict[str, float] | None = None):
    score = _score()
    rows = score.score(points, _part())
    return rows, score.judge(rows, reference or {})


def _without(points: np.ndarray, x, y, z) -> np.ndarray:
    inside = np.ones(len(points), dtype=bool)
    for axis, (low, high) in enumerate((x, y, z)):
        inside &= (points[:, axis] >= low) & (points[:, axis] <= high)
    return points[~inside]


def test_the_scorer_reads_what_the_part_asks_to_be_measured():
    rows, _ = _rows(_design())
    asked = {row["id"]: (row["kind"], row["design"]) for row in _part().checks() if row["scored"]}
    assert {row["id"]: (row["kind"], row["design"]) for row in rows} == asked
    assert len(rows) == 76


def test_the_design_reads_as_itself():
    rows, summary = _rows(_design())
    assert summary["not_resolved"] == []
    assert summary["in_tolerance"] == summary["readings"] == len(rows)
    worst = max(rows, key=lambda row: abs(row["error"]))
    assert abs(worst["error"]) <= EXACT, worst


def test_a_scan_as_sparse_as_a_mesh_still_resolves_every_reading():
    """A fused mesh has a vertex every 0.45 mm, a fifth of these points: none may go unread."""
    rng = np.random.default_rng(3)
    sparse = _design()[rng.choice(len(_design()), len(_design()) // 5, replace=False)]
    rows, summary = _rows(sparse)
    assert summary["not_resolved"] == []
    assert summary["in_tolerance"] == len(rows)
    worst = max(rows, key=lambda row: abs(row["error"]))
    assert abs(worst["error"]) <= 0.05, worst


def test_a_scan_lying_anywhere_on_a_table_is_placed_and_reads_the_same(tmp_path, capsys):
    score = _score()
    drift = importlib.import_module("drift_against_truth")
    axis = np.array([0.3, -0.5, 0.8])
    turn = drift.rotation_about(axis / np.linalg.norm(axis), 2.1)
    scan = np.concatenate([_design(), _table()]) @ turn.T + np.array([40.0, -300.0, 120.0])
    np.save(tmp_path / "scan.npy", scan)
    assert score.main([str(tmp_path / "scan.npy"), str(tmp_path / "out.json")]) == 0
    report = json.loads((tmp_path / "out.json").read_text())
    assert report["points"] == len(scan)
    # The design is sampled 0.3 mm apart: a scan lying on it is about 0.14 mm from a sample.
    assert report["placement"]["mean_distance_to_design"] < 0.2
    assert report["summary"]["not_resolved"] == []
    worst = max(report["rows"], key=lambda row: abs(row["error"]))
    assert abs(worst["error"]) <= EXACT, worst
    printed = capsys.readouterr().out
    assert "length" in printed and "OUT" not in printed and "not resolved" not in printed


def test_a_stretched_scan_reads_stretched():
    """0.4% along the length: the long readings fail and say by how much; the local ones hold."""
    stretched = _design() * np.array([1.004, 1.0, 1.0])
    rows, summary = _rows(stretched)
    by_id = {row["id"]: row for row in rows}
    assert by_id["length"]["error"] == pytest.approx(1.2, abs=0.03)
    assert by_id["a-hole-3.0-to-b-hole-3.0b"]["error"] == pytest.approx(1.096, abs=0.03)
    assert {"length", "a-hole-3.0-to-b-hole-3.0b"} <= set(summary["out_of_tolerance"])
    assert by_id["width-a"]["error"] == pytest.approx(0.0, abs=EXACT)
    for row in rows:
        if row["kind"] in ("thickness", "bore", "height", "opening", "depth", "diameter"):
            assert row["in_tolerance"], row


def test_a_wall_with_one_face_missing_is_not_resolved():
    """What the scan did not see is reported, never read from the face that is there."""
    rib = next(r for r in _part().pieces()[0].rects if r.name == "a-rib-2")
    one_face = _without(_design(), (rib.x[0] - 0.3, rib.x[0] + 0.3), rib.y, (3.2, rib.height - 0.2))
    rows, summary = _rows(one_face)
    by_id = {row["id"]: row for row in rows}
    assert not by_id["a-rib-2-thickness"]["resolved"]
    assert by_id["a-rib-2-thickness"]["measured"] is None
    assert not by_id["a-rib-2-thickness"]["in_tolerance"]
    assert summary["not_resolved"] == ["a-rib-2-thickness"]


def test_a_hole_whose_wall_is_gone_takes_its_spacings_with_it():
    hole = next(s for s in _part().pieces()[0].rounds if s.name == "a-hole-3.0")
    (x, y), reach = hole.centre, hole.rings[-1][0] / 2 + 0.5
    skinned = _without(_design(), (x - reach, x + reach), (y - reach, y + reach), (0.1, 2.9))
    _, summary = _rows(skinned)
    assert summary["not_resolved"] == [
        "a-hole-3.0-bore",
        "a-hole-3.0-to-a-hole-3.0b",
        "a-hole-3.0-to-b-hole-3.0b",
    ]
    assert summary["by_kind"]["bore"] == {"readings": 19, "resolved": 18, "in_tolerance": 18}


def test_a_measured_print_replaces_the_design_one_reading_at_a_time():
    rows, summary = _rows(_design(), {"length": 300.9, "a-fin-thickness": 1.3})
    by_id = {row["id"]: row for row in rows}
    assert by_id["length"]["reference_from"] == "print"
    assert by_id["length"]["error"] == pytest.approx(-0.9, abs=EXACT)
    assert by_id["length"]["in_tolerance"]  # 0.2 mm + 0.3% of 300.9
    assert by_id["a-fin-thickness"]["error"] == pytest.approx(-0.5, abs=EXACT)
    assert summary["out_of_tolerance"] == ["a-fin-thickness"]
    assert by_id["width-a"]["reference_from"] == "design"
    assert _score().tolerance(300.0) == pytest.approx(1.1)


def test_scans_are_read_from_points_meshes_and_plys(tmp_path):
    score = _score()
    corners = np.array([[0.0, 0.0, 0.0], [1.5, 0.0, 0.25], [0.0, 2.5, -3.0], [4.0, 4.0, 4.0]])
    np.save(tmp_path / "points.npy", corners)
    np.testing.assert_array_equal(score.read_points(tmp_path / "points.npy"), corners)

    faces = ((0, 1, 2), (1, 2, 3))
    stl = bytearray(b"test".ljust(80, b"\0") + struct.pack("<I", len(faces)))
    for face in faces:
        stl += struct.pack("<12fH", 0.0, 0.0, 0.0, *corners[list(face)].ravel(), 0)
    (tmp_path / "mesh.stl").write_bytes(bytes(stl))
    read = score.read_points(tmp_path / "mesh.stl")
    np.testing.assert_array_equal(read, np.unique(corners, axis=0))

    header = (
        "ply\nformat {}\nelement vertex 4\nproperty float x\nproperty float y\n"
        "property float z\nproperty uchar red\nelement face 0\n"
        "property list uchar int vertex_indices\nend_header\n"
    )
    record = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("red", "u1")])
    packed = np.zeros(4, dtype=record)
    packed["x"], packed["y"], packed["z"] = corners.T
    binary = header.format("binary_little_endian 1.0").encode("ascii") + packed.tobytes()
    (tmp_path / "binary.ply").write_bytes(binary)
    np.testing.assert_array_equal(score.read_points(tmp_path / "binary.ply"), corners)
    text = header.format("ascii 1.0") + "".join(f"{x} {y} {z} 7\n" for x, y, z in corners)
    (tmp_path / "ascii.ply").write_text(text)
    np.testing.assert_array_equal(score.read_points(tmp_path / "ascii.ply"), corners)

    (tmp_path / "scan.obj").write_text("")
    with pytest.raises(SystemExit, match="expected"):
        score.read_points(tmp_path / "scan.obj")
