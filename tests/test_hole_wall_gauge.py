"""The hole and wall gauge is the object its manifest says, and R10's tool reads it right."""

from __future__ import annotations

import hashlib
import importlib
import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from scanner3d.simulate_mesh import depth_image, look_at

ROOT = Path(__file__).resolve().parents[1]
GAUGE = ROOT / "reference" / "targets" / "hole_wall_gauge_v1"


@pytest.fixture(scope="module")
def generator() -> ModuleType:
    spec = importlib.util.spec_from_file_location("hole_wall_gauge_v1", GAUGE / "generate.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def tool() -> ModuleType:
    tools = str(ROOT / "tools")
    if tools not in sys.path:
        sys.path.insert(0, tools)
    return importlib.import_module("r10_gauge")


def test_the_committed_stl_and_manifest_are_what_the_generator_writes(generator, tmp_path):
    stl, manifest = generator.generate(tmp_path)
    assert stl.read_bytes() == (GAUGE / stl.name).read_bytes()
    assert manifest.read_bytes() == (GAUGE / manifest.name).read_bytes()
    recorded = json.loads(manifest.read_text())
    assert recorded["stl"]["sha256"] == hashlib.sha256(stl.read_bytes()).hexdigest()
    assert [hole["diameter"] for hole in recorded["holes"]] == list(generator.HOLE_DIAMETERS)
    assert [wall["thickness"] for wall in recorded["walls"]] == list(generator.WALL_THICKNESSES)


def test_the_mesh_is_closed_and_holds_the_volume_of_the_design(generator):
    triangles = generator.build_mesh()  # validates: closed, oriented, bounds, volume
    volume = sum(
        np.dot(np.array(a), np.cross(np.array(b), np.array(c))) / 6.0 for a, b, c in triangles
    )
    assert volume == pytest.approx(generator.nominal_volume(), rel=1e-6)


def test_an_open_mesh_is_refused(generator):
    triangles = generator.build_mesh()
    with pytest.raises(RuntimeError, match="closed surface"):
        generator.validate_mesh(triangles[:-1])


def test_every_hole_is_open_and_every_rim_is_at_its_radius(generator, tool):
    mesh = tool.gauge_mesh(generator)
    top = generator.THICKNESS
    for centre, diameter in zip(generator.hole_centres(), generator.HOLE_DIAMETERS, strict=True):
        radial = np.hypot(mesh.vertices[:, 0] - centre[0], mesh.vertices[:, 1] - centre[1])
        rim = radial[(np.abs(mesh.vertices[:, 2] - top) < 1e-9) & (radial < diameter / 2 + 0.01)]
        assert len(rim) and np.allclose(rim, diameter / 2, atol=1e-6)
        down = look_at(
            (centre[0], centre[1], top), azimuth_degrees=0.0, elevation_degrees=90.0, depth=170.0
        )
        assert not math.isfinite(depth_image(mesh, down)[200, 320])
    between = look_at((0.0, 0.0, top), azimuth_degrees=0.0, elevation_degrees=90.0, depth=170.0)
    assert depth_image(mesh, between)[200, 320] == pytest.approx(170.0, abs=0.01)


def test_a_thinner_plate_keeps_the_walls_their_height(generator, tool):
    mesh = tool.gauge_mesh(generator, 2.0)
    assert mesh.vertices[:, 2].min() == 0.0
    assert mesh.vertices[:, 2].max() == pytest.approx(2.0 + generator.WALL_HEIGHT)
    assert np.isin(np.round(mesh.vertices[:, 2], 9), [0.0, 2.0, 2.0 + generator.WALL_HEIGHT]).all()


def _cylinder(centre, diameter, top, shrink=0.0):
    angles = np.linspace(0.0, 2.0 * np.pi, 180, endpoint=False)
    depths = np.linspace(0.3, 4.5, 30)
    a, d = np.meshgrid(angles, depths)
    radius = diameter / 2 - shrink
    return np.column_stack(
        [
            centre[0] + radius * np.cos(a.ravel()),
            centre[1] + radius * np.sin(a.ravel()),
            top - d.ravel(),
        ]
    )


def test_a_hole_is_read_at_its_diameter_and_centre(tool):
    row = tool.measure_hole(_cylinder((6.0, -18.0), 4.0, 5.0), (6.0, -18.0), 4.0, 5.0)
    assert row["resolved"] and row["measured"]
    assert row["measured_diameter"] == pytest.approx(4.0, abs=1e-3)
    assert row["centre_error"] == pytest.approx(0.0, abs=1e-3)


def test_a_hole_read_too_small_is_resolved_and_not_measured(tool):
    row = tool.measure_hole(_cylinder((6.0, -18.0), 4.0, 5.0, 0.2), (6.0, -18.0), 4.0, 5.0)
    assert row["resolved"] and not row["measured"]
    assert row["diameter_error"] == pytest.approx(-0.4, abs=1e-3)


def test_a_hole_with_no_wall_is_not_resolved(tool):
    skin = np.column_stack([np.linspace(4.0, 8.0, 50), np.full(50, -18.0), np.full(50, 5.0)])
    row = tool.measure_hole(skin, (6.0, -18.0), 4.0, 5.0)
    assert not row["resolved"] and not row["measured"]


def test_the_whole_wall_reading_names_its_worst_slice(tool):
    wall = _cylinder((6.0, -18.0), 4.0, 5.0)
    lip = wall[:, 2] > 5.0 - 1.3
    centre = np.array([6.0, -18.0])
    wall[lip, :2] = centre + (wall[lip, :2] - centre) * (1.8 / 2.0)
    row = tool.whole_wall(wall, (6.0, -18.0), 4.0, 5.0)
    assert row["resolved"]
    assert row["worst_slice_error"] == pytest.approx(-0.4, abs=0.01)
    assert row["best_slice_error"] == pytest.approx(0.0, abs=0.01)


def test_a_wall_is_read_between_its_faces(tool):
    rng = np.random.default_rng(0)
    faces = (20.0, 22.0)
    y = rng.uniform(2.0, 14.0, 400)
    z = rng.uniform(5.0 + 3.0, 5.0 + 6.0, 400)
    x = np.where(np.arange(400) % 2 == 0, faces[0] - 0.1, faces[1] + 0.1)
    row = tool.measure_wall(np.column_stack([x, y, z]), faces, (-2.0, 18.0), 2.0, 5.0)
    assert row["resolved"] and row["measured"]
    assert row["thickness_error"] == pytest.approx(0.2, abs=1e-6)
    thin = tool.measure_wall(np.column_stack([x, y, z])[:30], faces, (-2.0, 18.0), 2.0, 5.0)
    assert not thin["resolved"]


def test_the_floor_is_the_smallest_size_measured_with_every_larger_one(tool):
    rows = [
        {"diameter": 2.0, "measured": True},
        {"diameter": 3.0, "measured": False},
        {"diameter": 4.0, "measured": True},
        {"diameter": 5.0, "measured": True},
    ]
    assert tool.floor_of(rows, "diameter") == 4.0
    assert tool.floor_of([{"diameter": 5.0, "measured": False}], "diameter") is None
