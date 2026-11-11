"""Stage 4's scorer: the detailed part's dimensions read off a scan as calipers would.

The scan (mesh vertices or points, in millimetres) is placed on the design of
``reference/targets/detailed_part_v1`` only to find each feature; every
dimension is then read locally, between the scan's own faces or from a circle
fitted to the scan's own wall, so a scan that is stretched or bent reads
stretched or bent. Each reading is held against the print's measured value
where a print record gives one, otherwise against the design, under the
owner's tolerance of 0.2 mm + 0.3%.

    .venv/bin/python tools/stage4_score.py SCAN OUT.json [--reference PRINT.json] [--placed]

SCAN is an ``.npy`` of points, a binary STL or a PLY. ``--placed`` says the
scan is already in the part's frame (a simulation under true poses).
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import drift_against_truth as drift  # noqa: E402

PART = ROOT / "reference" / "targets" / "detailed_part_v1"
TRUTH_SPACING = 0.3
#: Placement: nearest-point gates, widest first, and rounds at each.
FIT_GATES = (8.0, 5.0, 3.0, 2.0, 1.5, 1.0)
FIT_ROUNDS = 3
FIT_POINTS = 60_000
#: Placement leaves out what lies lower than this above the part's underside.
SUPPORT_CLEARANCE = 1.5
#: Design points a placement is asked to cover.
COVER_POINTS = 20_000
#: The widest flat is looked for among this many planes through three points
#: of the scan, each counted by the points within the gate of it.
FLAT_TRIES = 400
FLAT_GATE = 0.5
#: Twice the area of the smallest triangle that is let stand for a plane.
FLAT_TRIANGLE = 400.0
#: A face is read from at least this many points.
FACE_POINTS = 20
#: How far from where the design puts a face its points are looked for.
REACH = 1.5
#: A circle is read when its wall is seen in this many of twelve sectors.
SECTORS = 12
SECTORS_NEEDED = 9
#: How far beyond a boss the plate round it is read as the boss's datum:
#: inside the clear margin the part keeps round every boss.
RING_DATUM = 1.4
#: A bore is read from this band below its rim (R10 step 2's whole wall of a 3 mm plate).
BORE_BAND = (0.25, 2.75)

Window = tuple[float, float]
Span = Window | None


def tolerance(size: float) -> float:
    return 0.2 + 0.003 * abs(size)


def part_module() -> ModuleType:
    spec = importlib.util.spec_from_file_location("detailed_part_v1", PART / "generate.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def read_points(path: Path) -> np.ndarray:
    """The scan's points: an ``.npy``, a binary STL's corners, or a PLY's vertices."""
    if path.suffix == ".npy":
        return np.asarray(np.load(path), dtype=np.float64).reshape(-1, 3)
    if path.suffix == ".stl":
        return np.unique(drift.read_stl(path).reshape(-1, 3), axis=0)
    if path.suffix == ".ply":
        return read_ply(path)
    raise SystemExit(f"{path}: expected .npy, .stl or .ply")


def read_ply(path: Path) -> np.ndarray:
    data = path.read_bytes()
    marker = b"end_header\n"
    end = data.index(marker) + len(marker)
    header = data[:end].decode("ascii").splitlines()
    layout = next(line.split()[1] for line in header if line.startswith("format"))
    count = 0
    names: list[tuple[str, str]] = []
    element = ""
    for line in header:
        words = line.split()
        if words[:1] == ["element"]:
            element = words[1]
            if element == "vertex":
                count = int(words[2])
        elif words[:1] == ["property"] and element == "vertex":
            names.append((words[2], words[1]))
    if layout == "ascii":
        rows = np.loadtxt(data[end:].decode("ascii").splitlines()[:count], ndmin=2)
        columns = [index for index, (name, _) in enumerate(names) if name in ("x", "y", "z")]
        return np.asarray(rows[:, columns], dtype=np.float64)
    kinds = {"float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8"}
    kinds |= {"uchar": "u1", "uint8": "u1", "ushort": "<u2", "uint16": "<u2", "int": "<i4"}
    record = np.dtype([(name, kinds[kind]) for name, kind in names])
    rows = np.frombuffer(data, dtype=record, count=count, offset=end)
    return np.column_stack([rows["x"], rows["y"], rows["z"]]).astype(np.float64)


def design_truth(part: ModuleType) -> drift.Truth:
    """The assembled design, its underside left out: nothing sees it."""
    triangles = np.array(part.assembled(), dtype=np.float64)
    underside = triangles[:, :, 2].max(axis=1) < 1e-6
    points, normals = drift.sample_mesh(triangles[~underside], TRUTH_SPACING)
    return drift.Truth.of(points, normals)


def _fit(
    points: np.ndarray,
    pose: drift.Pose,
    truth: drift.Truth,
    gates: tuple[float, ...] = FIT_GATES,
) -> tuple[drift.Pose, float]:
    """Point-to-plane rounds under narrowing gates; the pose and how well it then lies."""
    if len(points) < 100:
        return pose, math.inf
    for gate in gates:
        for _ in range(FIT_ROUNDS):
            placed = pose.apply(points)
            distance, index = truth.tree.query(placed, distance_upper_bound=gate)
            found = np.isfinite(distance)
            if found.sum() < 100:
                return pose, math.inf
            placed, normal = placed[found], truth.normals[index[found]]
            residual = np.einsum("ij,ij->i", placed - truth.points[index[found]], normal)
            middle = float(np.median(residual))
            spread = 1.4826 * float(np.median(np.abs(residual - middle)))
            keep = np.abs(residual - middle) <= 3.0 * max(spread, 0.05)
            placed, normal, residual = placed[keep], normal[keep], residual[keep]
            design = np.hstack([np.cross(placed, normal), normal])
            step, *_rest = np.linalg.lstsq(design, -residual, rcond=None)
            angle = float(np.linalg.norm(step[:3]))
            turn = drift.rotation_about(step[:3] / angle, angle) if angle > 0.0 else np.eye(3)
            pose = pose.then(drift.Pose(turn, step[3:]))
    distance, _ = truth.tree.query(pose.apply(points), distance_upper_bound=FIT_GATES[0])
    return pose, float(np.mean(np.minimum(distance, FIT_GATES[0])))


def _unmatched(placed: np.ndarray, truth: drift.Truth) -> float:
    """How far the design lies from the scan: what a wrong placement leaves uncovered."""
    design = truth.points[:: max(1, len(truth.points) // COVER_POINTS)]
    distance, _ = cKDTree(placed).query(design, distance_upper_bound=FIT_GATES[0])
    return float(np.mean(np.minimum(distance, FIT_GATES[0])))


def _flat(sample: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """The unit normal of the scan's widest flat: the plate's top, or what the part lies on.

    The two are parallel, so either says which way is up to within a sign. The
    scan's own principal axes do not: the rail tilts them by a few degrees,
    which over a table's length is more than the part's height.
    """
    found: tuple[int, np.ndarray, np.ndarray] | None = None
    for _ in range(FLAT_TRIES):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        size = float(np.linalg.norm(normal))
        if size < FLAT_TRIANGLE:
            continue  # three points close together say little about a plane
        normal = normal / size
        count = int((np.abs((sample - a) @ normal) <= FLAT_GATE).sum())
        if found is None or count > found[0]:
            found = (count, a, normal)
    if found is None:
        raise SystemExit("the scan has no flat to stand the part on: is it the detailed part?")
    _count, at, normal = found
    for _ in range(3):
        on = sample[np.abs((sample - at) @ normal) <= FLAT_GATE]
        at = on.mean(axis=0)
        normal = np.linalg.svd(on - at, full_matrices=False)[2][2]
    return np.asarray(normal)


def _highest(heights: np.ndarray) -> float:
    """The top of the highest half-millimetre that holds more than a few stray points."""
    needed = max(20, len(heights) // 2000)
    edges = np.arange(heights.min(), heights.max() + 0.5, 0.5)
    counts, edges = np.histogram(heights, bins=edges)
    full = np.flatnonzero(counts >= needed)
    return float(edges[full[-1] + 1]) if len(full) else float(heights.max())


def place(points: np.ndarray, truth: drift.Truth, part: ModuleType) -> tuple[drift.Pose, float]:
    """The scan's frame to the part's: up found, each way round tried, then fitted.

    Returns the pose and the mean distance from the part's own points to the design.
    """
    rng = np.random.default_rng(0)
    sample = points[rng.choice(len(points), min(len(points), FIT_POINTS), replace=False)]
    normal = _flat(sample, rng)
    best: tuple[float, drift.Pose, float] | None = None
    for up in (normal, -normal):
        # What is the part: whatever stands within its own height of the highest
        # points. What it lies on is left out.
        heights = sample @ up
        top = _highest(heights)
        own = sample[heights > top - (part.RAIL - SUPPORT_CLEARANCE)]
        if len(own) < 100:
            continue
        flat = own - np.outer(own @ up, up)
        along = np.linalg.svd(flat - flat.mean(axis=0), full_matrices=False)[2][0]
        for way in (along, -along):
            rotation = np.array([way, np.cross(up, way), up])
            turned = own @ rotation.T
            low, high = np.percentile(turned, [0.5, 99.5], axis=0)
            shift = np.array([-(low[0] + high[0]) / 2, -(low[1] + high[1]) / 2, part.RAIL - top])
            pose, _ = _fit(own, drift.Pose(rotation, shift), truth)
            # Once fitted, the support is what lies under the part's clearance,
            # and the fit is finished on everything else.
            stands = sample[pose.apply(sample)[:, 2] > SUPPORT_CLEARANCE]
            pose, lies = _fit(stands, pose, truth, FIT_GATES[-3:])
            if not math.isfinite(lies):
                continue
            stands = pose.apply(sample)
            stands = stands[stands[:, 2] > SUPPORT_CLEARANCE]
            # Judged both ways: the scan on the design, and the design covered by
            # the scan, so that a support laid on the plate cannot pass for the part.
            both = lies + _unmatched(stands, truth)
            if best is None or both < best[0]:
                best = (both, pose, lies)
    if best is None:
        raise SystemExit("the scan could not be placed on the design: too few points near it")
    return best[1], best[2]


def band(base: float, top: float) -> Window:
    """The stretch of a wall between ``base`` and ``top`` that is read, clear of both ends."""
    margin = min(1.0, 0.3 * (top - base))
    return (base + margin, top - margin)


def inner(span: Window, share: float = 0.6) -> Window:
    """The middle ``share`` of a span."""
    middle, half = (span[0] + span[1]) / 2, share * (span[1] - span[0]) / 2
    return (middle - half, middle + half)


class Scan:
    """The placed points, and the readings calipers would take on them."""

    def __init__(self, points: np.ndarray) -> None:
        self.points = points

    def within(self, x: Span, y: Span, z: Span) -> np.ndarray:
        keep = np.ones(len(self.points), dtype=bool)
        for axis, window in enumerate((x, y, z)):
            if window is not None:
                keep &= (self.points[:, axis] >= window[0]) & (self.points[:, axis] <= window[1])
        return np.asarray(self.points[keep])

    def face(self, axis: int, at: float, x: Span, y: Span, z: Span) -> tuple[float, int] | None:
        """One face: the median of the points within reach of where the design puts it."""
        windows: list[Span] = [x, y, z]
        windows[axis] = (at - REACH, at + REACH)
        found = self.within(*windows)[:, axis]
        return (float(np.median(found)), len(found)) if len(found) >= FACE_POINTS else None

    def faces(
        self, axis: int, pair: Window, x: Span, y: Span, z: Span
    ) -> tuple[float, float, int, int] | None:
        """Two faces of one wall or one opening: where each lies, and its points."""
        windows: list[Span] = [x, y, z]
        windows[axis] = (pair[0] - REACH, pair[1] + REACH)
        found = self.within(*windows)[:, axis]
        if len(found) < 2 * FACE_POINTS:
            return None
        split = float(np.percentile(found, 2) + np.percentile(found, 98)) / 2
        low, high = found[found < split], found[found >= split]
        if min(len(low), len(high)) < FACE_POINTS:
            return None
        ends = (float(np.median(low)), float(np.median(high)))
        if ends[1] - ends[0] < 0.4 * (pair[1] - pair[0]):
            return None  # one face only: its own scatter split in two
        return (*ends, len(low), len(high))

    def level(self, x: Window, y: Window, about: float) -> tuple[float, int] | None:
        """The height of a flat top: the median z of the points over it near ``about``."""
        found = self.within(x, y, (about - REACH, about + REACH))[:, 2]
        return (float(np.median(found)), len(found)) if len(found) >= FACE_POINTS else None

    def ring(
        self, centre: tuple[float, float], radii: Window, about: float
    ) -> tuple[float, int] | None:
        """The height of a flat ring round ``centre``: a boss's top, or the plate round it."""
        reach = radii[1]
        near = self.within(
            (centre[0] - reach, centre[0] + reach),
            (centre[1] - reach, centre[1] + reach),
            (about - REACH, about + REACH),
        )
        radial = np.hypot(near[:, 0] - centre[0], near[:, 1] - centre[1])
        found = near[(radial >= radii[0]) & (radial <= radii[1])][:, 2]
        return (float(np.median(found)), len(found)) if len(found) >= FACE_POINTS else None

    def circle(
        self, centre: tuple[float, float], diameter: float, z: Window, hole: bool
    ) -> tuple[float, float, float, int, int] | None:
        """A circle fitted to a round wall: (diameter, centre x, centre y, points, sectors)."""
        radius = diameter / 2
        at = centre
        fitted = None
        for _ in range(2):
            near = self.within((at[0] - radius - 2, at[0] + radius + 2), None, z)
            dx, dy = near[:, 0] - at[0], near[:, 1] - at[1]
            radial = np.hypot(dx, dy)
            keep = radial <= radius + 1.0 if hole else np.abs(radial - radius) <= 1.0
            angles = np.degrees(np.arctan2(dy[keep], dx[keep])) % 360.0
            sectors = len(np.unique(np.floor(angles / (360.0 / SECTORS))))
            if sectors < SECTORS_NEEDED:
                return None
            x, y = near[keep, 0], near[keep, 1]
            design = np.column_stack([x, y, np.ones_like(x)])
            (a, b, c), *_rest = np.linalg.lstsq(design, x * x + y * y, rcond=None)
            at = (float(a / 2), float(b / 2))
            if math.hypot(at[0] - centre[0], at[1] - centre[1]) > REACH:
                return None
            fitted = (
                2.0 * math.sqrt(max(float(c) + at[0] ** 2 + at[1] ** 2, 0.0)),
                at[0],
                at[1],
                int(keep.sum()),
                sectors,
            )
        return fitted


def score(points: np.ndarray, part: ModuleType) -> list[dict[str, Any]]:
    """Every reading the part offers, from points already in the part's frame."""
    scan = Scan(points)
    a, b, _ = part.pieces()
    rects = {r.name: r for piece in (a, b) for r in piece.rects}
    rounds = {s.name: s for piece in (a, b) for s in piece.rounds}
    plate = float(part.PLATE)
    rows: list[dict[str, Any]] = []

    def add(name: str, kind: str, design: float, measured: float | None, count: int = 0) -> None:
        rows.append(
            {
                "id": name,
                "kind": kind,
                "design": round(design, 4),
                "resolved": measured is not None,
                "measured": None if measured is None else round(measured, 4),
                "points": count,
            }
        )

    def wall(
        name: str, axis: int, pair: Window, x: Span, y: Span, z: Span
    ) -> tuple[float, float] | None:
        """A wall's thickness as a row; its two faces for the spans that use them."""
        read = scan.faces(axis, pair, x, y, z)
        add(
            f"{name}-thickness",
            "thickness",
            pair[1] - pair[0],
            None if read is None else read[1] - read[0],
            0 if read is None else min(read[2], read[3]),
        )
        return None if read is None else (read[0], read[1])

    def span(name: str, kind: str, design: float, low: float | None, high: float | None) -> None:
        add(name, kind, design, None if low is None or high is None else high - low)

    def beside(x: Window, y: Window) -> float | None:
        """The plate's top beside a feature: the datum its height is read from."""
        read = scan.level(x, y, plate)
        return None if read is None else read[0]

    def height(name: str, top: float, x: Window, y: Window, datum: float | None) -> None:
        read = scan.level(x, y, top)
        measured = None if read is None or datum is None else read[0] - datum
        add(f"{name}-height", "height", top - plate, measured, 0 if read is None else read[1])

    # Ribs and the fin: thickness between a wall's own two faces.
    faces: dict[str, tuple[float, float] | None] = {}
    for rect in rects.values():
        if rect.kind == "rib":
            faces[rect.name] = wall(
                rect.name, 0, rect.x, None, inner(rect.y), band(plate, rect.height)
            )
        if rect.kind == "fin":
            wall(rect.name, 1, rect.y, inner(rect.x), None, band(plate, rect.height))

    # The end walls, and the length between their outer faces.
    ends = {}
    for name in ("a-end-wall", "b-end-wall"):
        rect = rects[name]
        ends[name] = wall(name, 0, rect.x, None, (-26.0, 26.0), band(plate, rect.height))
    first, last = ends["a-end-wall"], ends["b-end-wall"]
    span(
        "length",
        "span",
        2 * part.HALF_LENGTH,
        None if first is None else first[0],
        None if last is None else last[1],
    )
    rib_1, rib_3, rib_4 = faces["a-rib-1"], faces["a-rib-3"], faces["b-rib-4"]
    span(
        "rib-1-to-rib-3",
        "span",
        rects["a-rib-3"].x[1] - rects["a-rib-1"].x[0],
        None if rib_1 is None else rib_1[0],
        None if rib_3 is None else rib_3[1],
    )
    span(
        "rib-4-to-end",
        "span",
        rects["b-end-wall"].x[1] - rects["b-rib-4"].x[0],
        None if rib_4 is None else rib_4[0],
        None if last is None else last[1],
    )

    # The rail and the lips at two stations, and the width between their outer faces.
    for piece, station, lip_name in (
        ("a", part.STATION_A, "a-lip"),
        ("b", part.STATION_B, "b-lip"),
    ):
        rail, lip = rects[f"{piece}-rail"], rects[lip_name]
        rail_faces = wall(f"{piece}-rail", 1, rail.y, station, None, band(plate, rail.height))
        lip_faces = wall(lip_name, 1, lip.y, station, None, band(plate, lip.height))
        span(
            f"width-{piece}",
            "span",
            2 * part.HALF_WIDTH,
            None if lip_faces is None else lip_faces[0],
            None if rail_faces is None else rail_faces[1],
        )
        datum = beside(station, (rail.y[0] - 9.0, rail.y[0] - 2.0))
        height(f"{piece}-rail", rail.height, station, (rail.y[0] + 0.75, rail.y[1] - 0.75), datum)
        height(lip_name, lip.height, station, (lip.y[0] + 0.5, lip.y[1] - 0.5), datum)
        end = rects[f"{piece}-end-wall"]
        height(
            end.name,
            end.height,
            (end.x[0] + 0.75, end.x[1] - 0.75),
            (-20.0, 20.0),
            beside(
                (end.x[1] + 2.0, end.x[1] + 9.0)
                if piece == "a"
                else (end.x[0] - 9.0, end.x[0] - 2.0),
                (-4.0, 4.0),
            ),
        )

    # Blocks and their pockets.
    for piece in ("a", "b"):
        block, pocket = rects[f"{piece}-block"], rects[f"{piece}-pocket"]
        side = band(plate, block.height)
        low = scan.face(0, block.x[0], None, inner(block.y), side)
        high = scan.face(0, block.x[1], None, inner(block.y), side)
        span(
            f"{block.name}-size-x",
            "size",
            block.x[1] - block.x[0],
            None if low is None else low[0],
            None if high is None else high[0],
        )
        low = scan.face(1, block.y[0], inner(block.x), None, side)
        high = scan.face(1, block.y[1], inner(block.x), None, side)
        span(
            f"{block.name}-size-y",
            "size",
            block.y[1] - block.y[0],
            None if low is None else low[0],
            None if high is None else high[0],
        )
        depth = band(pocket.height, block.height)
        across = scan.faces(0, pocket.x, None, inner(pocket.y), depth)
        along = scan.faces(1, pocket.y, inner(pocket.x), None, depth)
        add(
            f"{pocket.name}-opening-x",
            "opening",
            pocket.x[1] - pocket.x[0],
            None if across is None else across[1] - across[0],
        )
        add(
            f"{pocket.name}-opening-y",
            "opening",
            pocket.y[1] - pocket.y[0],
            None if along is None else along[1] - along[0],
        )
        rim = scan.level((block.x[0] + 0.75, pocket.x[0] - 0.75), inner(block.y), block.height)
        floor = scan.level(
            (pocket.x[0] + 1.5, pocket.x[1] - 1.5),
            (pocket.y[0] + 1.5, pocket.y[1] - 1.5),
            pocket.height,
        )
        add(
            f"{pocket.name}-depth",
            "depth",
            block.height - pocket.height,
            None if rim is None or floor is None else rim[0] - floor[0],
        )
        datum = beside((block.x[0] - 5.0, block.x[0] - 1.5), inner(block.y))
        height(
            block.name,
            block.height,
            (block.x[0] + 0.75, pocket.x[0] - 0.75),
            inner(block.y),
            datum,
        )

    # The slot through the plate.
    slot = rects["b-slot"]
    through = (0.5, plate - 0.5)
    across = scan.faces(0, slot.x, None, inner(slot.y), through)
    along = scan.faces(1, slot.y, inner(slot.x), None, through)
    add(
        "b-slot-opening-x",
        "opening",
        slot.x[1] - slot.x[0],
        None if across is None else across[1] - across[0],
    )
    add(
        "b-slot-opening-y",
        "opening",
        slot.y[1] - slot.y[0],
        None if along is None else along[1] - along[0],
    )

    # The steps: each top above the plate, and the run of all three.
    steps = [rects[f"b-step-{i}"] for i in (1, 2, 3)]
    datum = beside((steps[0].x[0] - 5.0, steps[0].x[0] - 1.5), inner(steps[0].y))
    for step in steps:
        height(
            step.name,
            step.height,
            (step.x[0] + 1.0, step.x[1] - 1.0),
            (step.y[0] + 1.0, step.y[1] - 1.0),
            datum,
        )
    low = scan.face(0, steps[0].x[0], None, inner(steps[0].y), band(plate, steps[0].height))
    high = scan.face(0, steps[2].x[1], None, inner(steps[2].y), band(plate, steps[2].height))
    span(
        "b-steps-length",
        "size",
        steps[2].x[1] - steps[0].x[0],
        None if low is None else low[0],
        None if high is None else high[0],
    )

    # The splice plate's top above the plate.
    land = rects["a-land"]
    height(
        "splice",
        part.LAND + part.SPLICE_THICKNESS,
        (-part.SPLICE_HALF_LENGTH + 2.0, part.SPLICE_HALF_LENGTH - 2.0),
        (-8.0, 8.0),
        beside((land.x[0] - 6.0, land.x[0] - 1.5), (-8.0, 8.0)),
    )

    # Bosses, their bores, and the holes; then the distances between centres.
    centres: dict[str, tuple[float, float] | None] = {}
    for shape in rounds.values():
        if "pilot" in shape.name:
            continue  # under the splice plate, a screw in each
        base = float(part._height_at(a if shape.name.startswith("a-") else b, *_off(shape)))
        if shape.kind == "boss":
            outer, top = shape.rings[0]
            read = scan.circle(shape.centre, outer, band(base, top), hole=False)
            add(
                f"{shape.name}-diameter",
                "diameter",
                outer,
                None if read is None else read[0],
                0 if read is None else read[3],
            )
            # The top is read all round the bore and the plate all round the boss,
            # each clear of its edges: a strip to one side holds too few vertices.
            crown = scan.ring(shape.centre, (shape.rings[1][0] / 2 + 0.6, outer / 2 - 0.6), top)
            foot = scan.ring(shape.centre, (outer / 2 + 0.5, outer / 2 + RING_DATUM), base)
            add(
                f"{shape.name}-height",
                "height",
                top - base,
                None if crown is None or foot is None else crown[0] - foot[0],
                0 if crown is None else crown[1],
            )
            rim = top
        else:
            rim = base
        bore = shape.rings[-1][0]
        read = scan.circle(shape.centre, bore, (rim - BORE_BAND[1], rim - BORE_BAND[0]), hole=True)
        add(
            f"{shape.name}-bore",
            "bore",
            bore,
            None if read is None else read[0],
            0 if read is None else read[3],
        )
        centres[shape.name] = None if read is None else (read[1], read[2])
    for one, two in part.SPACINGS:
        design = math.dist(rounds[one].centre, rounds[two].centre)
        p, q = centres.get(one), centres.get(two)
        add(
            f"{one}-to-{two}",
            "spacing",
            design,
            None if p is None or q is None else math.dist(p, q),
        )
    return rows


def _off(shape: Any) -> tuple[float, float]:
    """A point just outside a round's largest circle: what it stands on is read there."""
    return (shape.centre[0] + shape.rings[0][0] / 2 + 0.5, shape.centre[1])


def judge(rows: list[dict[str, Any]], reference: dict[str, float]) -> dict[str, Any]:
    """Each reading against the print's measured value, or the design where none is given."""
    for row in rows:
        row["reference"] = reference.get(row["id"], row["design"])
        row["reference_from"] = "print" if row["id"] in reference else "design"
        row["tolerance"] = round(tolerance(row["reference"]), 4)
        if row["resolved"]:
            row["error"] = round(row["measured"] - row["reference"], 4)
            row["in_tolerance"] = abs(row["error"]) <= row["tolerance"]
        else:
            row["error"], row["in_tolerance"] = None, False
    kinds = sorted({row["kind"] for row in rows})
    return {
        "readings": len(rows),
        "resolved": sum(row["resolved"] for row in rows),
        "in_tolerance": sum(row["in_tolerance"] for row in rows),
        "by_kind": {
            kind: {
                "readings": sum(row["kind"] == kind for row in rows),
                "resolved": sum(row["kind"] == kind and row["resolved"] for row in rows),
                "in_tolerance": sum(row["kind"] == kind and row["in_tolerance"] for row in rows),
            }
            for kind in kinds
        },
        "not_resolved": [row["id"] for row in rows if not row["resolved"]],
        "out_of_tolerance": [
            row["id"] for row in rows if row["resolved"] and not row["in_tolerance"]
        ],
    }


def table(rows: list[dict[str, Any]]) -> str:
    lines = [f"{'reading':34} {'reference':>9} {'measured':>9} {'error':>8} {'tol':>6}"]
    for row in rows:
        measured = "-" if row["measured"] is None else f"{row['measured']:.3f}"
        error = "-" if row["error"] is None else f"{row['error']:+.3f}"
        flag = "" if row["in_tolerance"] else ("  not resolved" if not row["resolved"] else "  OUT")
        lines.append(
            f"{row['id']:34} {row['reference']:9.3f} {measured:>9} {error:>8} "
            f"{row['tolerance']:6.3f}{flag}"
        )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference", type=Path, help="a print record: {'checks': {id: mm}}")
    parser.add_argument("--placed", action="store_true")
    args = parser.parse_args(argv)
    part = part_module()
    points = read_points(args.scan)
    report: dict[str, Any] = {"kind": "stage4-score", "scan": str(args.scan), "points": len(points)}
    if not args.placed:
        pose, lies = place(points, design_truth(part), part)
        points = pose.apply(points)
        report["placement"] = {
            "rotation": pose.rotation.tolist(),
            "translation": pose.translation.tolist(),
            "mean_distance_to_design": round(lies, 4),
        }
    reference = {}
    if args.reference:
        reference = json.loads(args.reference.read_text())["checks"]
    rows = score(points, part)
    report["summary"] = judge(rows, reference)
    report["rows"] = rows
    args.output.write_text(json.dumps(report, indent=1) + "\n")
    print(table(rows))
    print(json.dumps(report["summary"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
