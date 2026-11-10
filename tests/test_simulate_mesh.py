"""The mesh renderer agrees with the analytic one, and sees what a camera sees."""

from __future__ import annotations

import struct
from pathlib import Path

import numpy as np
import pytest

from scanner3d.geometry import Rigid, rotation_about_axis
from scanner3d.simulate import FACTORY_INTRINSICS, Box, ShapeUnusable, render
from scanner3d.simulate_mesh import TriangleMesh, depth_image, look_at, observed, render_mesh
from scanner3d.v4l2_capture import EXPECTED_FRAME_BYTES, FRAME_HEIGHT, FRAME_WIDTH

TARGET_STL = (
    Path(__file__).resolve().parents[1]
    / "reference"
    / "targets"
    / "reconstruction_v1"
    / "reconstruction-target-v1.stl"
)


def box_mesh(half: tuple[float, float, float], centre: tuple[float, float, float]) -> TriangleMesh:
    """An axis-aligned box as twelve triangles."""
    hx, hy, hz = half
    cx, cy, cz = centre
    corners = np.array(
        [
            [cx + sx * hx, cy + sy * hy, cz + sz * hz]
            for sx in (-1, 1)
            for sy in (-1, 1)
            for sz in (-1, 1)
        ]
    )
    # Corner index = 4 * (sx > 0) + 2 * (sy > 0) + (sz > 0).
    quads = [
        (0, 1, 3, 2),  # -x
        (4, 6, 7, 5),  # +x
        (0, 4, 5, 1),  # -y
        (2, 3, 7, 6),  # +y
        (0, 2, 6, 4),  # -z
        (1, 5, 7, 3),  # +z
    ]
    faces = []
    for a, b, c, d in quads:
        faces += [(a, b, c), (a, c, d)]
    return TriangleMesh(vertices=corners, faces=np.array(faces, dtype=np.int64))


def codes(raw: bytes) -> np.ndarray:
    return np.frombuffer(raw, dtype="<u2").reshape(FRAME_HEIGHT, FRAME_WIDTH).astype(np.int64)


def test_a_box_renders_as_the_analytic_renderer_draws_it() -> None:
    """Same pinhole, same box, same pose: the same depth codes where both return."""
    half, centre = (12.0, 9.0, 7.0), (0.0, 0.0, 0.0)
    # Turned, and placed near the image centre (this unit's cx is about 42).
    turned = rotation_about_axis((0.3, 1.0, 0.2), 0.7)
    placed = Rigid.of(turned.rotation, (46.0, 1.0, 150.0))
    analytic = render([Box(half_extents=half, pose=placed)], intrinsics=FACTORY_INTRINSICS)
    meshed = render_mesh(box_mesh(half, centre), placed, intrinsics=FACTORY_INTRINSICS)

    assert len(meshed.raw) == EXPECTED_FRAME_BYTES
    a, m = codes(analytic.raw), codes(meshed.raw)
    both = (a > 0) & (m > 0)
    assert both.sum() > 1000
    assert np.abs(a[both] - m[both]).max() <= 1
    # Coverage differs only on silhouette pixels whose centre sits on an edge.
    assert ((a > 0) != (m > 0)).sum() < 0.01 * both.sum()


def test_the_near_face_is_seen_and_the_far_and_hidden_ones_are_not() -> None:
    near = box_mesh((10.0, 10.0, 10.0), (0.0, 0.0, 150.0))
    # A second box behind the first, on the same line of sight.
    hidden = box_mesh((5.0, 5.0, 5.0), (0.0, 0.0, 190.0))
    scene = TriangleMesh(
        vertices=np.vstack([near.vertices, hidden.vertices]),
        faces=np.vstack([near.faces, hidden.faces + len(near.vertices)]),
    )
    camera = Rigid.identity()
    points = np.array([[0.0, 0.0, 140.0], [0.0, 0.0, 160.0], [0.0, 0.0, 185.0]])
    normals = np.array([[0.0, 0.0, -1.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]])

    result = observed(
        scene,
        points,
        normals,
        camera,
        min_depth=60.0,
        max_depth=250.0,
        max_incidence_degrees=70.0,
    )

    assert result.seen.tolist() == [True, False, False]
    assert result.incidence_degrees[0] == pytest.approx(0.0, abs=1.0)
    assert np.isnan(result.incidence_degrees[1:]).all()


def test_the_depth_band_and_the_incidence_limit_apply() -> None:
    plane = box_mesh((200.0, 200.0, 1.0), (0.0, 0.0, 300.0))
    camera = Rigid.of(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0))
    points = np.array([[0.0, 0.0, 299.0]])
    normals = np.array([[0.0, 0.0, -1.0]])
    far = observed(
        plane, points, normals, camera, min_depth=60, max_depth=250, max_incidence_degrees=70
    )
    assert far.seen.tolist() == [False]
    tilted = np.array([[0.0, -np.sin(np.radians(75)), -np.cos(np.radians(75))]])
    steep = observed(
        plane, points, tilted, camera, min_depth=60, max_depth=400, max_incidence_degrees=70
    )
    assert steep.seen.tolist() == [False]


@pytest.mark.parametrize(("azimuth", "elevation"), [(0.0, 30.0), (135.0, 60.0), (270.0, 85.0)])
def test_look_at_puts_the_target_at_the_image_centre_at_the_asked_depth(
    azimuth: float, elevation: float
) -> None:
    target = (10.0, -4.0, 28.0)
    pose = look_at(target, azimuth_degrees=azimuth, elevation_degrees=elevation, depth=170.0)
    x, y, z = pose.apply(target)
    fx, fy = FACTORY_INTRINSICS.values["fx"], FACTORY_INTRINSICS.values["fy"]
    cx, cy = FACTORY_INTRINSICS.values["cx"], FACTORY_INTRINSICS.values["cy"]
    assert z == pytest.approx(170.0)
    assert fx * x / z + cx == pytest.approx(FRAME_WIDTH / 2)
    assert fy * y / z + cy == pytest.approx(FRAME_HEIGHT / 2)
    camera = pose.inverse().apply((0.0, 0.0, 0.0))
    rise = camera[2] - target[2]
    reach = float(np.hypot(camera[0] - target[0], camera[1] - target[1]))
    assert np.degrees(np.arctan2(rise, reach)) == pytest.approx(elevation, abs=1e-6)


def test_the_printed_target_loads_at_its_printed_size() -> None:
    mesh = TriangleMesh.from_stl(TARGET_STL)
    (count,) = struct.unpack_from("<I", TARGET_STL.read_bytes(), 80)
    assert len(mesh.faces) == count
    low, high = mesh.bounds
    size = [round(h - lo, 3) for lo, h in zip(low, high, strict=True)]
    assert size == [92.0, 82.0, 56.0]
    pose = look_at(
        tuple((lo + h) / 2 for lo, h in zip(low, high, strict=True)),  # type: ignore[arg-type]
        azimuth_degrees=30.0,
        elevation_degrees=45.0,
        depth=170.0,
    )
    depth = depth_image(mesh, pose)
    assert np.isfinite(depth).sum() > 10_000


def test_a_mesh_that_names_a_missing_vertex_is_refused(tmp_path: Path) -> None:
    with pytest.raises(ShapeUnusable, match="does not exist"):
        TriangleMesh(vertices=np.zeros((3, 3)), faces=np.array([[0, 1, 3]]))
    short = tmp_path / "short.stl"
    short.write_bytes(b"\0" * 84 + b"\0" * 10)
    with pytest.raises(ShapeUnusable, match="declares"):
        TriangleMesh.from_stl(short)


def test_jitter_is_seeded_and_of_the_asked_size() -> None:
    plane = box_mesh((200.0, 200.0, 1.0), (0.0, 0.0, 150.0))
    clean = codes(render_mesh(plane, Rigid.identity()).raw)
    noisy = render_mesh(plane, Rigid.identity(), jitter=0.05, seed=3)
    again = render_mesh(plane, Rigid.identity(), jitter=0.05, seed=3)
    assert noisy.raw == again.raw
    hit = clean > 0
    difference = (codes(noisy.raw)[hit] - clean[hit]) * noisy.depth_scale
    assert np.std(difference) == pytest.approx(0.05, rel=0.05)
