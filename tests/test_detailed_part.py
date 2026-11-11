"""Stage 4's detailed part is the object its manifest says, and every piece is printable."""

from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from scanner3d.simulate_mesh import TriangleMesh, depth_image, look_at

ROOT = Path(__file__).resolve().parents[1]
PART = ROOT / "reference" / "targets" / "detailed_part_v1"


@pytest.fixture(scope="module")
def generator() -> ModuleType:
    spec = importlib.util.spec_from_file_location("detailed_part_v1", PART / "generate.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses look their module up by name
    spec.loader.exec_module(module)
    return module


def _mesh(triangles) -> TriangleMesh:
    vertices = np.array(triangles, dtype=np.float64).reshape(-1, 3)
    return TriangleMesh(
        vertices=vertices, faces=np.arange(len(vertices), dtype=np.int64).reshape(-1, 3)
    )


def _depth_below(mesh: TriangleMesh, x: float, y: float, z: float = 0.0) -> float:
    """What a camera sees down the vertical ray through (x, y), 170 mm from height ``z``."""
    down = look_at((x, y, z), azimuth_degrees=0.0, elevation_degrees=90.0, depth=170.0)
    return float(depth_image(mesh, down)[200, 320])


def test_the_committed_files_are_what_the_generator_writes(generator, tmp_path):
    written = generator.generate(tmp_path)
    assert [path.name for path in written] == [
        "detailed-part-v1-a.stl",
        "detailed-part-v1-b.stl",
        "detailed-part-v1-splice.stl",
        "detailed-part-v1.json",
    ]
    for path in written:
        assert path.read_bytes() == (PART / path.name).read_bytes()
    recorded = json.loads(written[-1].read_text())
    for piece, path in zip(recorded["pieces"], written, strict=False):
        assert piece["stl"]["sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()


def test_every_piece_is_closed_and_holds_the_volume_of_its_plan(generator):
    for piece in generator.pieces():
        triangles = np.array(generator.build_mesh(piece))  # validates as it builds
        volume = np.einsum("ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2]))
        assert volume.sum() / 6.0 == pytest.approx(generator.nominal_volume(piece), rel=1e-6)


def test_the_plan_tiles_each_piece_once(generator):
    for piece in generator.pieces():
        area = 0.0
        for (a, b, c), height in generator.plan(piece):
            signed = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2
            assert signed > 0.0 and height > 0.0
            area += signed
        polygon = 0.5 * generator.SEGMENTS * math.sin(2.0 * math.pi / generator.SEGMENTS)
        expected = sum(
            (r.x[1] - r.x[0]) * (r.y[1] - r.y[0]) * (1 if r.height else -1)
            for r in piece.rects
            if r.kind in ("plate", "tongue", "notch", "slot")
        ) - sum(polygon * (s.rings[-1][0] / 2) ** 2 for s in piece.rounds)
        assert area == pytest.approx(expected, rel=1e-9)


def test_a_ring_is_filled_whatever_points_its_cell_carries(generator):
    loop = [(-3.0, -3.0), (-2.9, -3.0), (2.0, -3.0), (3.0, -3.0), (3.0, 3.0), (-3.0, 3.0)]
    ring = generator._polygon((0.0, 0.0), 4.0)
    triangles = generator._zipper(loop, ring, (0.0, 0.0))
    areas = [
        ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2 for a, b, c in triangles
    ]
    assert min(areas) > 0.0
    polygon = 0.5 * generator.SEGMENTS * 4.0 * math.sin(2.0 * math.pi / generator.SEGMENTS)
    assert sum(areas) == pytest.approx(36.0 - polygon, rel=1e-12)
    assert len(triangles) == len(loop) + generator.SEGMENTS


def test_plans_that_cannot_be_printed_as_drawn_are_refused(generator):
    rect, piece = generator.Rect, generator.Piece
    plate = rect("plate", "plate", (0.0, 20.0), (0.0, 20.0), 3.0)
    pinch = piece(
        "pinch",
        (
            plate,
            rect("one", "block", (0.0, 10.0), (0.0, 10.0), 6.0),
            rect("two", "block", (10.0, 20.0), (10.0, 20.0), 6.0),
        ),
        (),
    )
    with pytest.raises(RuntimeError, match="closed surface"):
        generator.build_mesh(pinch)
    straddle = piece(
        "straddle",
        (plate, rect("step", "step", (0.0, 10.0), (0.0, 20.0), 6.0)),
        (generator.Round("hole", "hole", (10.0, 10.0), ((3.0, 0.0),)),),
    )
    with pytest.raises(RuntimeError, match="does not stand on one height"):
        generator.build_mesh(straddle)
    crowded = piece(
        "crowded",
        (plate,),
        (
            generator.Round("one", "hole", (8.0, 10.0), ((3.0, 0.0),)),
            generator.Round("two", "hole", (12.0, 10.0), ((3.0, 0.0),)),
        ),
    )
    with pytest.raises(RuntimeError, match="share a cell"):
        generator.build_mesh(crowded)
    sliver = piece("sliver", (plate, rect("rib", "rib", (5.0, 5.01), (0.0, 20.0), 6.0)), ())
    with pytest.raises(RuntimeError, match="sliver"):
        generator.build_mesh(sliver)


def test_holes_are_open_and_tops_stand_at_their_heights(generator):
    for piece in generator.pieces():
        mesh = _mesh(generator.build_mesh(piece))
        for shape in piece.rounds:
            x, y = shape.centre
            assert not math.isfinite(_depth_below(mesh, x, y)), shape.name
            if shape.kind == "boss":
                rim = (shape.rings[0][0] + shape.rings[1][0]) / 4
                top = shape.rings[0][1]
                assert _depth_below(mesh, x + rim, y, top) == pytest.approx(170.0, abs=0.01)
        for rect in piece.rects:
            if rect.kind in ("pocket", "step", "block", "land", "rail", "rib", "fin", "wall"):
                x = rect.x[0] + 0.3 * (rect.x[1] - rect.x[0])
                y = rect.y[0] + 0.3 * (rect.y[1] - rect.y[0])
                if generator._height_at(piece, x, y) != rect.height:
                    continue  # painted over there by a later rectangle
                assert _depth_below(mesh, x, y, rect.height) == pytest.approx(170.0, abs=0.01)
            if rect.kind in ("notch", "slot"):
                assert not math.isfinite(_depth_below(mesh, sum(rect.x) / 2, sum(rect.y) / 2))


def test_the_pieces_fit_each_other(generator):
    a, b, plate = generator.pieces()
    assert generator.bounds(a)[1][0] == generator.TONGUE_LENGTH
    assert generator.bounds(b)[0][0] == 0.0
    for x, y in ((4.0, 0.0), (7.9, 7.9), (0.1, -7.9)):
        assert generator._height_at(a, x, y) == generator.LAND
        assert generator._height_at(b, x, y) == 0.0
    assert generator._height_at(b, 4.0, 8.3) == generator.LAND
    pilots = sorted(s.centre for piece in (a, b) for s in piece.rounds if "pilot" in s.name)
    assert pilots == sorted(s.centre for s in plate.rounds)
    assert all(
        s.rings[0][0] == generator.PILOT_DIAMETER
        for p in (a, b)
        for s in p.rounds
        if "pilot" in s.name
    )
    assembled = _mesh(generator.assembled())
    low, high = assembled.bounds
    assert (low[0], high[0]) == (-150.0, 150.0)
    assert (low[1], high[1]) == (-32.0, 32.0)
    top = generator.LAND + generator.SPLICE_THICKNESS
    assert _depth_below(assembled, 0.0, 20.0, top) == pytest.approx(170.0, abs=0.01)


def test_nothing_repeats_along_the_length(generator):
    """Slid along itself by 15 mm or more, the part's height map matches nothing."""
    a, b, _ = generator.pieces()

    def height(x: float, y: float) -> float:
        piece = a if generator._height_at(a, x, y) else b
        value = generator._height_at(piece, x, y)
        for shape in piece.rounds:
            radius = math.hypot(x - shape.centre[0], y - shape.centre[1])
            for diameter, inside in shape.rings:
                if radius < diameter / 2:
                    value = inside
        return float(value)

    heights = np.array(
        [[height(x, y) for y in np.arange(-31.5, 32.0)] for x in np.arange(-149.5, 150.0)]
    )
    for shift in range(15, 200):
        apart = heights[shift:] - heights[:-shift]
        assert math.sqrt(float(np.mean(apart**2))) > 3.0, shift


def test_every_check_has_one_name_and_a_design_size(generator):
    rows = generator.checks()
    names = [row["id"] for row in rows]
    assert len(names) == len(set(names))
    assert {"length", "width-a", "width-b", "a-length", "b-length"} <= set(names)
    assert [row["id"] for row in rows if not row["scored"]] == ["a-length", "b-length"]
    for row in rows:
        assert row["design"] > 0.0, row["id"]
        assert row["what"] and row["tool"], row["id"]
    sizes = {row["id"]: row["design"] for row in rows}
    assert sizes["length"] == 300.0
    assert sizes["a-rail-height"] == generator.RAIL - generator.PLATE
    assert sizes["a-fin-thickness"] == 0.8


def test_spacings_join_rounds_with_equal_bores(generator):
    """An edge to the same edge is the centre distance only between equal circles."""
    rounds = {s.name: s for piece in generator.pieces()[:2] for s in piece.rounds}
    for one, two in generator.SPACINGS:
        assert rounds[one].rings == rounds[two].rings or (
            rounds[one].rings[-1][0] == rounds[two].rings[-1][0]
        )


def test_the_stations_are_clear_of_what_joins_the_rail_and_the_lips(generator):
    a, b, _ = generator.pieces()
    for piece, (low, high) in ((a, generator.STATION_A), (b, generator.STATION_B)):
        lip = next(r for r in piece.rects if r.name.endswith("-lip"))
        assert lip.x[0] <= low and high <= lip.x[1]
        for rect in piece.rects:
            if rect.kind in ("rib", "wall", "block", "step", "fin") and rect is not lip:
                assert rect.x[1] <= low - 1.5 or rect.x[0] >= high + 1.5, rect.name
