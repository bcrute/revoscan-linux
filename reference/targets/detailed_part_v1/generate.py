"""Generate the detailed part for Stage 4: 300 mm of ribs, pockets, holes and bosses.

Stage 4 of docs/roadmap.md asks for a part bigger than one view, about half
the chassis long, whose dimensions can be checked without the scanner. This
is that part where the owner has no printed one to offer: two pieces of
150 x 64 mm that butt at x = 0, located by a tongue, and are held by a splice
plate and four M3 screws driven into pilot holes. Nothing repeats along its
length, so a registration has one answer.

    .venv/bin/python reference/targets/detailed_part_v1/generate.py

Every piece prints flat on the bed with no supports, because every piece is a
plan with a height: rectangles painted one over another, and round features
(a hole, or a boss with its hole) each in a square cell of their own. Every
size is a named value below, and the STLs and the manifest are generated from
them. Each mesh is one closed, consistently oriented surface: walls stand
only where two heights meet, and are split wherever a third height meets
them, so no triangle is hidden inside the solid and no edge is left open.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

PART_ID = "detailed-part-v1"
UNITS = "millimetres"

#: The assembly: x along its length, y across it, z up from the print bed.
HALF_LENGTH = 150.0
HALF_WIDTH = 32.0
PLATE = 3.0
RAIL = 16.0
LAND = 8.0
#: The tongue on piece A and the notch in piece B that locates it.
TONGUE_LENGTH = 8.0
TONGUE_HALF_WIDTH = 8.0
NOTCH_CLEARANCE = 0.2
#: The splice plate and its screws: M3 x 10, self-tapping into the pilots.
SPLICE_HALF_LENGTH = 22.0
SPLICE_HALF_WIDTH = 26.0
SPLICE_THICKNESS = 3.0
SCREW_X = 14.0
SCREW_Y = 18.0
PILOT_DIAMETER = 2.7
CLEARANCE_DIAMETER = 3.4

#: Sides of the polygon that stands for each circle: at 64 a 14 mm boss's
#: polygon is 0.008 mm inside its circle at worst.
SEGMENTS = 64
#: A round feature's square cell reaches this far beyond its largest circle.
CELL_MARGIN = 1.5
#: Two plan lines nearer than this would leave a sliver; the plan is refused.
SMALLEST_GAP = 0.05
#: Stations along the part where the rail, the lips and the width are measured:
#: clear of every rib and wall that joins them.
STATION_A = (-145.0, -125.0)
STATION_B = (65.0, 98.0)
#: Centre-to-centre distances to measure, short and long; each pair has equal bores.
SPACINGS = (
    ("a-hole-3.0", "a-hole-3.0b"),
    ("b-hole-3.0", "b-hole-3.0b"),
    ("a-hole-3.0b", "b-hole-3.0"),
    ("a-boss-1", "b-boss-4"),
    ("a-hole-3.0", "b-hole-3.0b"),
)

MANIFEST_NAME = f"{PART_ID}.json"

Point2 = tuple[float, float]
Point3 = tuple[float, float, float]
Triangle2 = tuple[Point2, Point2, Point2]
Triangle3 = tuple[Point3, Point3, Point3]


@dataclass(frozen=True)
class Rect:
    """A rectangle of the plan and the height the part has over it (0 is open)."""

    name: str
    kind: str
    x: tuple[float, float]
    y: tuple[float, float]
    height: float


@dataclass(frozen=True)
class Round:
    """Concentric circles, outermost first: each diameter and the height inside it."""

    name: str
    kind: str
    centre: Point2
    rings: tuple[tuple[float, float], ...]

    def cell(self) -> tuple[float, float, float, float]:
        half = self.rings[0][0] / 2 + CELL_MARGIN
        return (
            self.centre[0] - half,
            self.centre[0] + half,
            self.centre[1] - half,
            self.centre[1] + half,
        )


@dataclass(frozen=True)
class Piece:
    """One print: rectangles painted in order, later over earlier, then the rounds."""

    name: str
    rects: tuple[Rect, ...]
    rounds: tuple[Round, ...]

    @property
    def stl_name(self) -> str:
        return f"{PART_ID}-{self.name}.stl"


def _hole(name: str, x: float, y: float, diameter: float) -> Round:
    return Round(name, "hole", (x, y), ((diameter, 0.0),))


def _boss(name: str, x: float, y: float, diameter: float, height: float, hole: float) -> Round:
    return Round(name, "boss", (x, y), ((diameter, height), (hole, 0.0)))


def piece_a() -> Piece:
    """The half from x = -150 to the joint, with the tongue."""
    w, length = HALF_WIDTH, HALF_LENGTH
    rects = (
        Rect("a-plate", "plate", (-length, 0.0), (-w, w), PLATE),
        Rect("a-end-wall", "wall", (-length, -length + 3.0), (-w, w), 10.0),
        Rect("a-lip", "wall", (-length, -90.0), (-w, -w + 2.0), 6.0),
        Rect("a-rib-1", "rib", (-121.2, -120.0), (-w + 2.0, w - 3.0), 8.0),
        Rect("a-rib-2", "rib", (-86.0, -84.0), (-10.0, w - 3.0), 12.0),
        Rect("a-rib-3", "rib", (-53.0, -50.0), (-w, w - 3.0), 6.0),
        Rect("a-block", "block", (-78.0, -58.0), (-4.0, 22.0), 12.0),
        Rect("a-pocket", "pocket", (-74.0, -62.0), (0.0, 18.0), 5.0),
        Rect("a-fin", "fin", (-46.0, -28.0), (-27.0, -26.2), 9.0),
        Rect("a-land", "land", (-SPLICE_HALF_LENGTH, 0.0), (-w, w - 3.0), LAND),
        Rect(
            "a-tongue",
            "tongue",
            (0.0, TONGUE_LENGTH),
            (-TONGUE_HALF_WIDTH, TONGUE_HALF_WIDTH),
            LAND,
        ),
        Rect("a-rail", "rail", (-length, 0.0), (w - 3.0, w), RAIL),
    )
    rounds = (
        _boss("a-boss-1", -136.0, -12.0, 10.0, 9.0, 3.2),
        _hole("a-hole-3.0", -136.0, 14.0, 3.0),
        _boss("a-boss-2", -103.0, 8.0, 12.0, 14.0, 4.0),
        _hole("a-hole-4.0", -110.0, -20.0, 4.0),
        _hole("a-hole-5.0", -95.0, -20.0, 5.0),
        _hole("a-hole-6.0", -79.0, -23.0, 6.0),
        _boss("a-boss-3", -68.0, -18.0, 8.0, 6.0, 2.5),
        _hole("a-hole-2.0", -40.0, -18.0, 2.0),
        _hole("a-hole-2.5", -40.0, 0.0, 2.5),
        _hole("a-hole-3.0b", -34.0, 16.0, 3.0),
        _hole("a-pilot-front", -SCREW_X, -SCREW_Y, PILOT_DIAMETER),
        _hole("a-pilot-back", -SCREW_X, SCREW_Y, PILOT_DIAMETER),
    )
    return Piece("a", rects, rounds)


def piece_b() -> Piece:
    """The half from the joint to x = 150, with the notch."""
    w, length = HALF_WIDTH, HALF_LENGTH
    rects = (
        Rect("b-plate", "plate", (0.0, length), (-w, w), PLATE),
        Rect("b-end-wall", "wall", (length - 3.0, length), (-w, w), 12.0),
        Rect("b-lip", "wall", (60.0, length), (-w, -w + 3.0), 10.0),
        Rect("b-land", "land", (0.0, SPLICE_HALF_LENGTH), (-w, w - 3.0), LAND),
        Rect(
            "b-notch",
            "notch",
            (0.0, TONGUE_LENGTH + NOTCH_CLEARANCE),
            (-TONGUE_HALF_WIDTH - NOTCH_CLEARANCE, TONGUE_HALF_WIDTH + NOTCH_CLEARANCE),
            0.0,
        ),
        Rect("b-slot", "slot", (30.0, 50.0), (-22.0, -16.0), 0.0),
        Rect("b-block", "block", (28.0, 52.0), (-6.0, 24.0), 10.0),
        Rect("b-pocket", "pocket", (32.0, 48.0), (-2.0, 10.0), 6.0),
        Rect("b-rib-4", "rib", (60.0, 61.5), (-w + 3.0, w - 3.0), 10.0),
        Rect("b-rib-5", "rib", (100.0, 102.0), (0.0, w - 3.0), RAIL),
        Rect("b-step-1", "step", (108.0, 118.0), (-24.0, -8.0), 6.0),
        Rect("b-step-2", "step", (118.0, 128.0), (-24.0, -8.0), 9.0),
        Rect("b-step-3", "step", (128.0, 138.0), (-24.0, -8.0), 12.0),
        Rect("b-rail", "rail", (0.0, length), (w - 3.0, w), RAIL),
    )
    rounds = (
        _hole("b-pilot-front", SCREW_X, -SCREW_Y, PILOT_DIAMETER),
        _hole("b-pilot-back", SCREW_X, SCREW_Y, PILOT_DIAMETER),
        _hole("b-block-hole-4.0", 40.0, 17.0, 4.0),
        _boss("b-boss-4", 76.0, -12.0, 10.0, 12.0, 3.2),
        _boss("b-boss-5", 90.0, 12.0, 14.0, 5.0, 6.0),
        _hole("b-hole-3.0", 72.0, 16.0, 3.0),
        _hole("b-hole-4.0", 96.0, -18.0, 4.0),
        _hole("b-hole-5.0", 112.0, 14.0, 5.0),
        _hole("b-hole-2.5", 126.0, 18.0, 2.5),
        _hole("b-hole-2.0", 126.0, 6.0, 2.0),
        _hole("b-hole-3.0b", 138.0, 12.0, 3.0),
    )
    return Piece("b", rects, rounds)


def splice() -> Piece:
    """The plate screwed across the joint, in its own frame: it prints at z = 0."""
    rects = (
        Rect(
            "splice-plate",
            "plate",
            (-SPLICE_HALF_LENGTH, SPLICE_HALF_LENGTH),
            (-SPLICE_HALF_WIDTH, SPLICE_HALF_WIDTH),
            SPLICE_THICKNESS,
        ),
    )
    rounds = tuple(
        _hole(f"splice-clearance-{i}", x, y, CLEARANCE_DIAMETER)
        for i, (x, y) in enumerate(
            (
                (-SCREW_X, -SCREW_Y),
                (-SCREW_X, SCREW_Y),
                (SCREW_X, -SCREW_Y),
                (SCREW_X, SCREW_Y),
            ),
            start=1,
        )
    )
    return Piece("splice", rects, rounds)


def pieces() -> tuple[Piece, Piece, Piece]:
    return (piece_a(), piece_b(), splice())


def _height_at(piece: Piece, x: float, y: float) -> float:
    height = 0.0
    for rect in piece.rects:
        if rect.x[0] < x < rect.x[1] and rect.y[0] < y < rect.y[1]:
            height = rect.height
    return height


def _breaks(values: Sequence[float]) -> list[float]:
    ordered = sorted(set(values))
    for low, high in pairwise(ordered):
        if high - low < SMALLEST_GAP:
            raise RuntimeError(f"plan lines at {low!r} and {high!r} leave a sliver")
    return ordered


def _polygon(centre: Point2, diameter: float) -> list[Point2]:
    return [
        (
            centre[0] + diameter / 2 * math.cos(2.0 * math.pi * k / SEGMENTS),
            centre[1] + diameter / 2 * math.sin(2.0 * math.pi * k / SEGMENTS),
        )
        for k in range(SEGMENTS)
    ]


def _zipper(outer: Sequence[Point2], inner: Sequence[Point2], centre: Point2) -> list[Triangle2]:
    """Triangles filling the ring between two loops that both wind round ``centre``.

    Each outer point takes the inner points nearest it in angle, so every edge
    drawn across the ring joins points that see each other.
    """

    def angle(point: Point2) -> float:
        return math.atan2(point[1] - centre[1], point[0] - centre[0]) % (2.0 * math.pi)

    out = sorted(outer, key=angle)
    start = angle(out[0])
    turn = [(angle(p) - start) % (2.0 * math.pi) for p in out] + [2.0 * math.pi]
    out.append(out[0])

    def offset(point: Point2) -> float:
        return (angle(point) - start + math.pi) % (2.0 * math.pi) - math.pi

    first = min(range(len(inner)), key=lambda k: abs(offset(inner[k])))
    ordered = sorted(inner, key=lambda p: (angle(p) - angle(inner[first])) % (2.0 * math.pi))
    base = offset(ordered[0])
    inner_turn = [base + (angle(p) - angle(ordered[0])) % (2.0 * math.pi) for p in ordered]
    inner_turn.append(base + 2.0 * math.pi)
    ordered.append(ordered[0])

    triangles: list[Triangle2] = []
    i = j = 0
    last_outer, last_inner = len(out) - 1, len(ordered) - 1
    while i < last_outer or j < last_inner:
        if i == last_outer:
            inward = True
        elif j == last_inner:
            inward = False
        else:
            inward = inner_turn[j + 1] <= (turn[i] + turn[i + 1]) / 2
        if inward:
            triangles.append((out[i], ordered[j + 1], ordered[j]))
            j += 1
        else:
            triangles.append((out[i], out[i + 1], ordered[j]))
            i += 1
    return triangles


def plan(piece: Piece) -> list[tuple[Triangle2, float]]:
    """The piece seen from above: triangles that tile it, each with its height."""
    cells = [(shape, shape.cell()) for shape in piece.rounds]
    xs = _breaks(
        [v for r in piece.rects for v in r.x] + [v for _, c in cells for v in c[:2]],
    )
    ys = _breaks(
        [v for r in piece.rects for v in r.y] + [v for _, c in cells for v in c[2:]],
    )
    for index, (shape, cell) in enumerate(cells):
        for other, taken in cells[:index]:
            if (
                cell[0] < taken[1]
                and taken[0] < cell[1]
                and cell[2] < taken[3]
                and taken[2] < cell[3]
            ):
                raise RuntimeError(f"{shape.name} and {other.name} share a cell")

    def in_cell(x: float, y: float) -> bool:
        return any(c[0] < x < c[1] and c[2] < y < c[3] for _, c in cells)

    tiles: list[tuple[Triangle2, float]] = []
    for x0, x1 in pairwise(xs):
        for y0, y1 in pairwise(ys):
            mid = ((x0 + x1) / 2, (y0 + y1) / 2)
            height = _height_at(piece, *mid)
            if in_cell(*mid) or height == 0.0:
                continue
            tiles.append((((x0, y0), (x1, y0), (x1, y1)), height))
            tiles.append((((x0, y0), (x1, y1), (x0, y1)), height))
    for shape, (x0, x1, y0, y1) in cells:
        inside_x = [x for x in xs if x0 <= x <= x1]
        inside_y = [y for y in ys if y0 <= y <= y1]
        around = {
            _height_at(piece, (a + b) / 2, (c + d) / 2)
            for a, b in pairwise(inside_x)
            for c, d in pairwise(inside_y)
        }
        if len(around) != 1 or 0.0 in around:
            raise RuntimeError(f"{shape.name} does not stand on one height: {sorted(around)!r}")
        loop: list[Point2] = [(x, y0) for x in inside_x]
        loop += [(x1, y) for y in inside_y[1:]]
        loop += [(x, y1) for x in reversed(inside_x[:-1])]
        loop += [(x0, y) for y in reversed(inside_y[1:-1])]
        height = around.pop()
        for diameter, inside in shape.rings:
            ring = _polygon(shape.centre, diameter)
            if height > 0.0:
                tiles.extend((t, height) for t in _zipper(loop, ring, shape.centre))
            loop, height = ring, inside
        if height > 0.0:
            closed = [*loop, loop[0]]
            tiles.extend(((shape.centre, a, b), height) for a, b in pairwise(closed))
    return tiles


def _wall(
    a: Point2, b: Point2, low: float, high: float, levels: dict[Point2, set[float]]
) -> list[Triangle3]:
    """The wall over plan edge a to b between two heights, the solid on its left."""
    at_a = sorted(z for z in levels[a] if low <= z <= high)
    at_b = sorted(z for z in levels[b] if low <= z <= high)
    triangles: list[Triangle3] = []
    i = j = 0
    while i < len(at_a) - 1 or j < len(at_b) - 1:
        up_a = j == len(at_b) - 1 or (i < len(at_a) - 1 and at_a[i + 1] <= at_b[j + 1])
        here_a, here_b = (*a, at_a[i]), (*b, at_b[j])
        if up_a:
            triangles.append((here_a, here_b, (*a, at_a[i + 1])))
            i += 1
        else:
            triangles.append((here_a, here_b, (*b, at_b[j + 1])))
            j += 1
    return triangles


def build_mesh(piece: Piece) -> list[Triangle3]:
    """The closed surface of one piece, validated before it is returned."""
    tiles = plan(piece)
    levels: dict[Point2, set[float]] = {}
    beside: dict[tuple[Point2, Point2], float] = {}
    for triangle, height in tiles:
        for start, end in zip(triangle, (*triangle[1:], triangle[0]), strict=True):
            levels.setdefault(start, {0.0}).add(height)
            if (start, end) in beside:
                raise RuntimeError(f"{piece.name}: two plan triangles lie on one side of an edge")
            beside[(start, end)] = height
    triangles: list[Triangle3] = []
    for (p, q, r), height in tiles:
        triangles.append(((*p, height), (*q, height), (*r, height)))
        triangles.append(((*p, 0.0), (*r, 0.0), (*q, 0.0)))
    for (start, end), height in beside.items():
        other = beside.get((end, start), 0.0)
        if height > other:
            triangles.extend(_wall(start, end, other, height, levels))
    validate_mesh(piece, triangles)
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


def bounds(piece: Piece) -> tuple[list[float], list[float]]:
    """The box the piece's solid rectangles fill."""
    solid = [r for r in piece.rects if r.height > 0.0]
    tallest = max(
        [r.height for r in solid] + [h for shape in piece.rounds for _, h in shape.rings],
    )
    return (
        [min(r.x[0] for r in solid), min(r.y[0] for r in solid), 0.0],
        [max(r.x[1] for r in solid), max(r.y[1] for r in solid), tallest],
    )


def nominal_volume(piece: Piece) -> float:
    """The plan's heights over its area, the circles as their polygons: cubic millimetres."""
    xs = _breaks([v for r in piece.rects for v in r.x])
    ys = _breaks([v for r in piece.rects for v in r.y])
    volume = sum(
        (x1 - x0) * (y1 - y0) * _height_at(piece, (x0 + x1) / 2, (y0 + y1) / 2)
        for x0, x1 in pairwise(xs)
        for y0, y1 in pairwise(ys)
    )
    for shape in piece.rounds:
        outside = _height_at(piece, *shape.centre)
        for diameter, inside in shape.rings:
            area = 0.5 * SEGMENTS * (diameter / 2) ** 2 * math.sin(2.0 * math.pi / SEGMENTS)
            volume += area * (inside - outside)
            outside = inside
    return volume


def validate_mesh(piece: Piece, triangles: Sequence[Triangle3]) -> None:
    """Refuse a degenerate, open, mis-oriented or wrongly sized mesh.

    Judged on the coordinates as an STL stores them (32-bit), which is the
    object a slicer reads.
    """
    if not triangles:
        raise RuntimeError(f"{piece.name}: the mesh has no triangles")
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
            raise RuntimeError(f"{piece.name}: the mesh contains a degenerate triangle")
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
            f"{piece.name}: the surface is not a consistently oriented closed surface: "
            f"{bad_counts} edges not shared by two triangles, {bad_directions} not opposed"
        )
    expected = tuple([_float_point((v[0], v[1], v[2]))[i] for i in range(3)] for v in bounds(piece))
    if (lows, highs) != expected:
        raise RuntimeError(f"{piece.name}: bounds are {(lows, highs)!r}, expected {expected!r}")
    if not math.isclose(volume, nominal_volume(piece), rel_tol=2e-4):
        raise RuntimeError(
            f"{piece.name}: volume is {volume!r}, expected about {nominal_volume(piece)!r}"
        )


def assembled() -> list[Triangle3]:
    """The three pieces where they sit once screwed together, for the simulation."""
    a, b, plate = (build_mesh(piece) for piece in pieces())
    lifted: list[Triangle3] = [
        ((p[0], p[1], p[2] + LAND), (q[0], q[1], q[2] + LAND), (r[0], r[1], r[2] + LAND))
        for p, q, r in plate
    ]
    return [*a, *b, *lifted]


def stl_bytes(piece: Piece, triangles: Sequence[Triangle3]) -> bytes:
    title = f"{PART_ID}-{piece.name}; units=mm; reference/targets/detailed_part_v1/generate.py"
    records = bytearray(title.encode("ascii")[:80].ljust(80, b"\0"))
    records.extend(struct.pack("<I", len(triangles)))
    for triangle in triangles:
        records.extend(
            struct.pack("<12fH", *_normal(triangle), *(v for p in triangle for v in p), 0)
        )
    return bytes(records)


def checks() -> list[dict[str, object]]:
    """The dimensions to measure on the print without the scanner, each with its tool.

    Every row but the two marked ``scored: false`` is a reading ``tools/stage4_score.py``
    takes from a scan under the same id, so a measured print stands in for the design
    one row at a time.
    """
    a, b, _ = pieces()
    rects = {rect.name: rect for piece in (a, b) for rect in piece.rects}
    rounds = {shape.name: shape for piece in (a, b) for shape in piece.rounds}
    rows: list[dict[str, object]] = []

    def add(name: str, kind: str, design: float, what: str, tool: str, scored: bool = True) -> None:
        rows.append(
            {
                "id": name,
                "kind": kind,
                "what": what,
                "design": round(design, 4),
                "tool": tool,
                "scored": scored,
            }
        )

    def height(name: str, top: float, where: str) -> None:
        add(
            f"{name}-height",
            "height",
            top - PLATE,
            f"top of {name} above the plate's top {where}",
            "calipers, depth rod",
        )

    add(
        "length",
        "span",
        2 * HALF_LENGTH,
        "outer face of a-end-wall to outer face of b-end-wall, assembled",
        "steel rule",
    )
    for name in ("a-length", "b-length"):
        add(
            name,
            "span",
            HALF_LENGTH,
            f"piece {name[0].upper()} alone, end wall to the joint face beside the tongue or notch",
            "calipers if they open to 150 mm, else the steel rule",
            scored=False,
        )
    add(
        "rib-1-to-rib-3",
        "span",
        rects["a-rib-3"].x[1] - rects["a-rib-1"].x[0],
        "piece A, the face of a-rib-1 nearer the end wall to the far face of a-rib-3",
        "calipers",
    )
    add(
        "rib-4-to-end",
        "span",
        rects["b-end-wall"].x[1] - rects["b-rib-4"].x[0],
        "piece B, the face of b-rib-4 nearer the joint to the outer face of b-end-wall",
        "calipers",
    )
    for rect in rects.values():
        if rect.kind in ("rib", "fin"):
            across = rect.x if rect.kind == "rib" else rect.y
            add(
                f"{rect.name}-thickness",
                "thickness",
                across[1] - across[0],
                f"thickness of {rect.name}, between the plate and its top",
                "calipers",
            )
    for piece, station in (("a", STATION_A), ("b", STATION_B)):
        where = f"between x = {station[0]:g} and {station[1]:g}"
        rail, lip, end = rects[f"{piece}-rail"], rects[f"{piece}-lip"], rects[f"{piece}-end-wall"]
        add(
            f"{end.name}-thickness",
            "thickness",
            end.x[1] - end.x[0],
            f"thickness of {end.name}, above the plate",
            "calipers",
        )
        for wall in (rail, lip):
            add(
                f"{wall.name}-thickness",
                "thickness",
                wall.y[1] - wall.y[0],
                f"thickness of {wall.name}, above the plate, {where}",
                "calipers",
            )
        add(
            f"width-{piece}",
            "span",
            2 * HALF_WIDTH,
            f"outer face of {rail.name} to outer face of {lip.name}, above the plate, {where}",
            "calipers",
        )
        height(rail.name, rail.height, f"beside it, {where}")
        height(lip.name, lip.height, f"beside the rail, {where}")
        height(end.name, end.height, "beside it, at the middle of the width")
        block, pocket = rects[f"{piece}-block"], rects[f"{piece}-pocket"]
        for axis, side in (("x", block.x), ("y", block.y)):
            add(
                f"{block.name}-size-{axis}",
                "size",
                side[1] - side[0],
                f"{block.name} along {axis}, between its outer faces",
                "calipers",
            )
        for axis, side in (("x", pocket.x), ("y", pocket.y)):
            add(
                f"{pocket.name}-opening-{axis}",
                "opening",
                side[1] - side[0],
                f"{pocket.name} along {axis}, between its walls",
                "calipers, inside jaws",
            )
        add(
            f"{pocket.name}-depth",
            "depth",
            block.height - pocket.height,
            f"floor of {pocket.name} below the top of {block.name}",
            "calipers, depth rod",
        )
        height(block.name, block.height, "beside the face nearer x = -150")
    slot = rects["b-slot"]
    for axis, side in (("x", slot.x), ("y", slot.y)):
        add(
            f"b-slot-opening-{axis}",
            "opening",
            side[1] - side[0],
            f"b-slot along {axis}, between its walls",
            "calipers, inside jaws",
        )
    steps = [rects[f"b-step-{i}"] for i in (1, 2, 3)]
    for step in steps:
        height(step.name, step.height, "beside b-step-1's free face")
    add(
        "b-steps-length",
        "size",
        steps[2].x[1] - steps[0].x[0],
        "the free face of b-step-1 to the free face of b-step-3",
        "calipers",
    )
    height("splice", LAND + SPLICE_THICKNESS, "beside a-land, on piece A, assembled")
    for shape in rounds.values():
        if "pilot" in shape.name:
            continue  # under the splice plate, a screw in each
        if shape.kind == "boss":
            add(
                f"{shape.name}-diameter",
                "diameter",
                shape.rings[0][0],
                f"outside diameter of {shape.name}",
                "calipers",
            )
            height(shape.name, shape.rings[0][1], "beside it")
        add(
            f"{shape.name}-bore",
            "bore",
            shape.rings[-1][0],
            f"bore of {shape.name}",
            "calipers, inside jaws, or drill shanks as pin gauges under 3 mm",
        )
    for one, two in SPACINGS:
        add(
            f"{one}-to-{two}",
            "spacing",
            math.dist(rounds[one].centre, rounds[two].centre),
            f"centre of {one} to centre of {two}: their bores are equal, so the edge of one "
            "to the same edge of the other",
            "calipers if they open that far, else the steel rule",
        )
    return rows


def manifest(stls: dict[str, tuple[bytes, int]]) -> dict[str, object]:
    return {
        "part_id": PART_ID,
        "units": UNITS,
        "purpose": "docs/roadmap.md Stage 4: a detailed part bigger than one view, about "
        "half the chassis long, whose dimensions can be checked without the scanner",
        "frame": "the assembly: x along its length with the joint at 0, y across it with "
        "the rail at +y, z up from the print bed",
        "assembly": {
            "joint": "pieces a and b butt at x = 0; a's tongue sits in b's notch",
            "splice": "the splice plate lies on the two lands, its underside at z = "
            f"{LAND}, held by four M3 x 10 screws driven into the pilot holes",
            "notch_clearance_each_side": NOTCH_CLEARANCE,
            "screws": [[sx * SCREW_X, sy * SCREW_Y] for sx in (-1, 1) for sy in (-1, 1)],
        },
        "pieces": [
            {
                "name": piece.name,
                "stl": {
                    "name": piece.stl_name,
                    "triangles": stls[piece.name][1],
                    "sha256": hashlib.sha256(stls[piece.name][0]).hexdigest(),
                },
                "bounds": {"minimum": bounds(piece)[0], "maximum": bounds(piece)[1]},
                "volume_mm3": round(nominal_volume(piece), 3),
                "rectangles": [
                    {
                        "name": r.name,
                        "kind": r.kind,
                        "x": list(r.x),
                        "y": list(r.y),
                        "height": r.height,
                    }
                    for r in piece.rects
                ],
                "rounds": [
                    {
                        "name": shape.name,
                        "kind": shape.kind,
                        "centre": list(shape.centre),
                        "rings": [
                            {"diameter": diameter, "height_inside": inside}
                            for diameter, inside in shape.rings
                        ],
                    }
                    for shape in piece.rounds
                ],
            }
            for piece in pieces()
        ],
        "circle_polygon_sides": SEGMENTS,
        "checks": checks(),
        "printing": "each piece flat on the bed as generated, no supports, white or matte "
        "filament; the sizes above are the design, and the printed part is measured "
        "before it is used as a reference",
    }


def generate(output_dir: Path) -> list[Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    stls: dict[str, tuple[bytes, int]] = {}
    paths: list[Path] = []
    for piece in pieces():
        triangles = build_mesh(piece)
        stl = stl_bytes(piece, triangles)
        stls[piece.name] = (stl, len(triangles))
        paths.append(output_dir / piece.stl_name)
        paths[-1].write_bytes(stl)
    paths.append(output_dir / MANIFEST_NAME)
    paths[-1].write_text(json.dumps(manifest(stls), indent=2) + "\n")
    return paths


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    for path in generate(parser.parse_args(argv).output_dir):
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
