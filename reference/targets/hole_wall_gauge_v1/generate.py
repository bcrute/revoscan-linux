"""Generate the hole and wall gauge: how small a feature a scan hands back measured.

A plate 96 x 60 x 5 mm with eight through holes in a row and six standing
walls, for research question R10 (docs/roadmap.md): the simulation scans this
mesh, and the printed part is the real check. Every size is a named constant
here, and the STL and the manifest are generated from them, so the object a
slicer receives is the object the simulation measured.

    .venv/bin/python reference/targets/hole_wall_gauge_v1/generate.py

The mesh is one closed, consistently oriented surface. The plate's top is
triangulated as a row of equal square cells, each a ring between its hole and
its square, with strips above and below; the walls rise from gaps left in the
upper strip, so no triangle is hidden inside the solid.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
from collections import Counter
from collections.abc import Sequence
from itertools import pairwise
from pathlib import Path

GAUGE_ID = "hole-wall-gauge-v1"
UNITS = "millimetres"

#: The plate: x along the hole row, z up from the print bed.
MIN_X, MAX_X = -48.0, 48.0
MIN_Y, MAX_Y = -30.0, 30.0
THICKNESS = 5.0

#: Through holes, left to right, each at the centre of a square cell.
HOLE_DIAMETERS = (1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0)
HOLE_PITCH = 12.0
HOLE_ROW_Y = -18.0
#: Sides of the polygon that stands for each circle. A multiple of eight, so a
#: cell's corners are polygon rays; at 96 the 8 mm hole's polygon is 0.002 mm
#: inside its circle at worst.
HOLE_SEGMENTS = 96

#: Standing walls, left to right: thickness along x, length along y.
WALL_THICKNESSES = (0.6, 0.8, 1.0, 1.5, 2.0, 3.0)
WALL_PITCH = 14.0
WALL_Y = (-2.0, 18.0)
WALL_HEIGHT = 8.0

STL_NAME = f"{GAUGE_ID}.stl"
MANIFEST_NAME = f"{GAUGE_ID}.json"

Point2 = tuple[float, float]
Point3 = tuple[float, float, float]
Triangle3 = tuple[Point3, Point3, Point3]


def hole_centres() -> list[Point2]:
    first = -HOLE_PITCH * (len(HOLE_DIAMETERS) - 1) / 2
    return [(first + HOLE_PITCH * index, HOLE_ROW_Y) for index in range(len(HOLE_DIAMETERS))]


def wall_centres() -> list[float]:
    first = -WALL_PITCH * (len(WALL_THICKNESSES) - 1) / 2
    return [first + WALL_PITCH * index for index in range(len(WALL_THICKNESSES))]


def wall_faces() -> list[tuple[float, float]]:
    """Each wall's two faces, as x of the low face and x of the high face."""
    return [
        (centre - thickness / 2, centre + thickness / 2)
        for centre, thickness in zip(wall_centres(), WALL_THICKNESSES, strict=True)
    ]


def _edge_offsets() -> list[float]:
    """Where a cell's polygon rays meet one side of its square, low to high.

    Exactly symmetric, and exactly the half side at the two corners, so the
    cells either side of a shared edge name the same points.
    """
    eighth = HOLE_SEGMENTS // 8
    half = HOLE_PITCH / 2
    offsets = []
    for step in range(-eighth, eighth + 1):
        if abs(step) == eighth:
            offsets.append(math.copysign(half, step))
        else:
            magnitude = half * math.tan(2.0 * math.pi * abs(step) / HOLE_SEGMENTS)
            offsets.append(math.copysign(magnitude, step) if step else 0.0)
    return offsets


def _square_ring(centre: Point2) -> list[Point2]:
    """The square's points in polygon-ray order, counter-clockwise from +x."""
    cx, cy = centre
    half = HOLE_PITCH / 2
    offsets = _edge_offsets()
    ring: list[Point2] = []
    ring += [(cx + half, cy + o) for o in offsets[len(offsets) // 2 : -1]]  # +x side, upper half
    ring += [(cx - o, cy + half) for o in offsets[:-1]]  # top, right to left
    ring += [(cx - half, cy - o) for o in offsets[:-1]]  # -x side, downwards
    ring += [(cx + o, cy - half) for o in offsets[:-1]]  # bottom, left to right
    ring += [(cx + half, cy + o) for o in offsets[: len(offsets) // 2]]  # +x side, lower half
    return ring


def _circle_ring(centre: Point2, diameter: float) -> list[Point2]:
    cx, cy = centre
    radius = diameter / 2
    return [
        (
            cx + radius * math.cos(2.0 * math.pi * k / HOLE_SEGMENTS),
            cy + radius * math.sin(2.0 * math.pi * k / HOLE_SEGMENTS),
        )
        for k in range(HOLE_SEGMENTS)
    ]


def _row_edge_xs() -> list[float]:
    """Every x at which a cell names a point on the row's top or bottom edge."""
    xs: list[float] = []
    for cx, _cy in hole_centres():
        for offset in _edge_offsets():
            x = cx + offset
            if not xs or x > xs[-1]:
                xs.append(x)
    return xs


def _wall_breaks() -> list[float]:
    breaks = [MIN_X]
    for low, high in wall_faces():
        breaks += [low, high]
    return [*breaks, MAX_X]


def plan() -> tuple[list[tuple[Point2, Point2, Point2]], list[tuple[Point2, Point2, Point2]]]:
    """The plate seen from above, counter-clockwise: (open top, under the walls)."""
    top: list[tuple[Point2, Point2, Point2]] = []
    under: list[tuple[Point2, Point2, Point2]] = []

    def quad(
        out: list[tuple[Point2, Point2, Point2]], a: Point2, b: Point2, c: Point2, d: Point2
    ) -> None:
        out.append((a, b, c))
        out.append((a, c, d))

    row_low, row_high = HOLE_ROW_Y - HOLE_PITCH / 2, HOLE_ROW_Y + HOLE_PITCH / 2
    xs = _row_edge_xs()
    # Below the row.
    for left, right in pairwise(xs):
        quad(top, (left, MIN_Y), (right, MIN_Y), (right, row_low), (left, row_low))
    # The row: a ring between each hole and its square.
    for centre, diameter in zip(hole_centres(), HOLE_DIAMETERS, strict=True):
        inner, outer = _circle_ring(centre, diameter), _square_ring(centre)
        for k in range(HOLE_SEGMENTS):
            after = (k + 1) % HOLE_SEGMENTS
            quad(top, inner[k], outer[k], outer[after], inner[after])
    # From the row's edge points up to the walls' breaks.
    breaks = _wall_breaks()
    lower = [(x, row_high) for x in xs]
    upper = [(x, WALL_Y[0]) for x in breaks]
    i = j = 0
    while i < len(lower) - 1 or j < len(upper) - 1:
        if j == len(upper) - 1 or (i < len(lower) - 1 and lower[i + 1][0] <= upper[j + 1][0]):
            top.append((lower[i], lower[i + 1], upper[j]))
            i += 1
        else:
            top.append((lower[i], upper[j + 1], upper[j]))
            j += 1
    # Between and under the walls, then beyond them.
    for column, (left, right) in enumerate(pairwise(breaks)):
        quad(
            under if column % 2 else top,
            (left, WALL_Y[0]),
            (right, WALL_Y[0]),
            (right, WALL_Y[1]),
            (left, WALL_Y[1]),
        )
        quad(top, (left, WALL_Y[1]), (right, WALL_Y[1]), (right, MAX_Y), (left, MAX_Y))
    return top, under


def build_mesh() -> list[Triangle3]:
    """The gauge as triangles with outward normals by the right-hand rule."""
    top, under = plan()
    triangles: list[Triangle3] = []

    def lift(point: Point2, z: float) -> Point3:
        return (point[0], point[1], z)

    for a, b, c in top:
        triangles.append((lift(a, THICKNESS), lift(b, THICKNESS), lift(c, THICKNESS)))
    for a, b, c in (*top, *under):
        triangles.append((lift(a, 0.0), lift(c, 0.0), lift(b, 0.0)))

    def rise(start: Point2, end: Point2, low: float, high: float) -> None:
        triangles.append((lift(start, low), lift(end, low), lift(end, high)))
        triangles.append((lift(start, low), lift(end, high), lift(start, high)))

    # The plate's sides and the holes' walls: every edge of the plan that only
    # one triangle uses, taken in that triangle's direction.
    uses: Counter[tuple[Point2, Point2]] = Counter()
    directed: list[tuple[Point2, Point2]] = []
    for a, b, c in (*top, *under):
        for start, end in ((a, b), (b, c), (c, a)):
            uses[(min(start, end), max(start, end))] += 1
            directed.append((start, end))
    for start, end in directed:
        if uses[(min(start, end), max(start, end))] == 1:
            rise(start, end, 0.0, THICKNESS)

    crown = THICKNESS + WALL_HEIGHT
    for low, high in wall_faces():
        corners = [(low, WALL_Y[0]), (high, WALL_Y[0]), (high, WALL_Y[1]), (low, WALL_Y[1])]
        for index, start in enumerate(corners):
            rise(start, corners[(index + 1) % 4], THICKNESS, crown)
        a, b, c, d = (lift(corner, crown) for corner in corners)
        triangles += [(a, b, c), (a, c, d)]
    validate_mesh(triangles)
    return triangles


def _float_point(point: Point3) -> Point3:
    packed = struct.unpack("<3f", struct.pack("<3f", *point))
    return (packed[0], packed[1], packed[2])


def _cross(a: Point3, b: Point3) -> Point3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _normal(triangle: Triangle3) -> Point3:
    a, b, c = triangle
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    cross = _cross(ab, ac)
    length = math.sqrt(sum(value * value for value in cross))
    return (cross[0] / length, cross[1] / length, cross[2] / length)


def validate_mesh(triangles: Sequence[Triangle3]) -> None:
    """Refuse a degenerate, open, mis-oriented or wrongly sized mesh.

    Judged on the coordinates as an STL stores them (32-bit), which is the
    object a slicer reads.
    """
    if not triangles:
        raise RuntimeError("gauge mesh has no triangles")
    edges: Counter[tuple[Point3, Point3]] = Counter()
    directions: Counter[tuple[Point3, Point3]] = Counter()
    lows = [math.inf] * 3
    highs = [-math.inf] * 3
    volume = 0.0
    for triangle in triangles:
        a, b, c = (_float_point(point) for point in triangle)
        cross = _cross(
            (b[0] - a[0], b[1] - a[1], b[2] - a[2]), (c[0] - a[0], c[1] - a[1], c[2] - a[2])
        )
        if math.sqrt(sum(value * value for value in cross)) / 2 <= 1e-8:
            raise RuntimeError("gauge mesh contains a degenerate triangle")
        for point in (a, b, c):
            for axis in range(3):
                lows[axis] = min(lows[axis], point[axis])
                highs[axis] = max(highs[axis], point[axis])
        for start, end in ((a, b), (b, c), (c, a)):
            key = (min(start, end), max(start, end))
            edges[key] += 1
            directions[key] += 1 if (start, end) == key else -1
        volume += sum(a[i] * _cross(b, c)[i] for i in range(3)) / 6.0
    bad_counts = sum(1 for count in edges.values() if count != 2)
    bad_directions = sum(1 for direction in directions.values() if direction != 0)
    if bad_counts or bad_directions:
        raise RuntimeError(
            "gauge surface is not a consistently oriented closed surface: "
            f"{bad_counts} edges not shared by two triangles, {bad_directions} not opposed"
        )
    expected = ([MIN_X, MIN_Y, 0.0], [MAX_X, MAX_Y, THICKNESS + WALL_HEIGHT])
    if (lows, highs) != expected:
        raise RuntimeError(f"gauge bounds are {(lows, highs)!r}, expected {expected!r}")
    if not math.isclose(volume, nominal_volume(), rel_tol=2e-4):
        raise RuntimeError(f"gauge volume is {volume!r}, expected about {nominal_volume()!r}")


def nominal_volume() -> float:
    """Plate less its holes (as polygons) plus the walls, in cubic millimetres."""
    plate = (MAX_X - MIN_X) * (MAX_Y - MIN_Y) * THICKNESS
    holes = sum(
        0.5 * HOLE_SEGMENTS * (d / 2) ** 2 * math.sin(2.0 * math.pi / HOLE_SEGMENTS) * THICKNESS
        for d in HOLE_DIAMETERS
    )
    walls = sum(t * (WALL_Y[1] - WALL_Y[0]) * WALL_HEIGHT for t in WALL_THICKNESSES)
    return plate - holes + walls


def stl_bytes(triangles: Sequence[Triangle3]) -> bytes:
    title = f"{GAUGE_ID}; units=mm; reference/targets/hole_wall_gauge_v1/generate.py"
    records = bytearray(title.encode("ascii")[:80].ljust(80, b"\0"))
    records.extend(struct.pack("<I", len(triangles)))
    for triangle in triangles:
        records.extend(
            struct.pack("<12fH", *_normal(triangle), *(v for p in triangle for v in p), 0)
        )
    return bytes(records)


def manifest(stl: bytes, triangles: int) -> dict[str, object]:
    return {
        "gauge_id": GAUGE_ID,
        "units": UNITS,
        "purpose": "docs/roadmap.md research question R10: the smallest hole and the "
        "thinnest wall a scan hands back measured rather than inferred",
        "frame": "x along the hole row, y across the plate, z up from the print bed",
        "plate": {"x": [MIN_X, MAX_X], "y": [MIN_Y, MAX_Y], "z": [0.0, THICKNESS]},
        "holes": [
            {"diameter": diameter, "centre": list(centre), "through": True}
            for centre, diameter in zip(hole_centres(), HOLE_DIAMETERS, strict=True)
        ],
        "hole_polygon_sides": HOLE_SEGMENTS,
        "walls": [
            {
                "thickness": thickness,
                "x": [low, high],
                "y": list(WALL_Y),
                "z": [THICKNESS, THICKNESS + WALL_HEIGHT],
            }
            for (low, high), thickness in zip(wall_faces(), WALL_THICKNESSES, strict=True)
        ],
        "stl": {
            "name": STL_NAME,
            "triangles": triangles,
            "sha256": hashlib.sha256(stl).hexdigest(),
        },
        "printing": "flat on the bed, plate down, no supports; the sizes above are the "
        "design, and the printed part is measured before it is used as a reference",
    }


def generate(output_dir: Path) -> tuple[Path, Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    triangles = build_mesh()
    stl = stl_bytes(triangles)
    paths = (output_dir / STL_NAME, output_dir / MANIFEST_NAME)
    paths[0].write_bytes(stl)
    paths[1].write_text(json.dumps(manifest(stl, len(triangles)), indent=2) + "\n")
    return paths


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    for path in generate(parser.parse_args(argv).output_dir):
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
