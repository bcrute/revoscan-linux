"""The array paths of :mod:`scanner3d.multiview` against its tuple loops (2026-09-29).

:mod:`scanner3d.relocalize` scores placements and measures overlap on numpy
arrays, dozens of times a search. These hold those array paths to the tuple
loops EXACTLY - the same float, not a close one - on ordinary clouds and on
points placed where a cell boundary, a tolerance boundary or a tie makes the
answer most fragile. A decision sitting on a gate must not move.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import pytest

np = pytest.importorskip("numpy")

from scanner3d import multiview  # noqa: E402
from scanner3d.geometry import Point, Rigid, centroid, rotation_about_axis  # noqa: E402
from scanner3d.multiview import (  # noqa: E402
    CloudDegenerate,
    OverlapGrid,
    coarse_align,
    overlap_fraction,
    principal_frame,
    score_placements,
)


def _random_cloud(count: int, *, seed: int, spread: float = 60.0) -> tuple[Point, ...]:
    generator = np.random.default_rng(seed)
    rows = generator.normal(scale=spread, size=(count, 3)) + np.array([0.0, 0.0, 250.0])
    return tuple((float(x), float(y), float(z)) for x, y, z in rows)


def _edge_probes(target: Sequence[Point], step: float) -> tuple[Point, ...]:
    """Points exactly one step from targets along an axis, and a hair either side of it."""
    probes: list[Point] = []
    for q in target[:12]:
        for d in (step, math.nextafter(step, 0.0), math.nextafter(step, math.inf), step / 2.0):
            for axis in range(3):
                for sign in (1.0, -1.0):
                    p = list(q)
                    p[axis] += sign * d
                    probes.append((p[0], p[1], p[2]))
            s = d / math.sqrt(3.0)
            probes.append((q[0] + s, q[1] + s, q[2] + s))
    return tuple(probes)


def test_numpy_floor_division_is_pythons_floor_division() -> None:
    """The cell of a point is ``int(x // cell)``; numpy's float ``//`` is the same algorithm."""
    generator = np.random.default_rng(1)
    for cell in (1.95, 0.25, 7.0, 1e-6):
        values = np.concatenate(
            [
                generator.uniform(-500.0, 500.0, 20_000),
                np.arange(-300, 300) * cell,
                np.nextafter(np.arange(-300, 300) * cell, np.inf),
                np.nextafter(np.arange(-300, 300) * cell, -np.inf),
                np.array([0.0, -0.0, 5e-324, -5e-324]),
            ]
        )
        expected = [int(v // cell) for v in values.tolist()]
        assert np.floor_divide(values, cell).astype(np.int64).tolist() == expected


def test_the_array_scorer_scores_exactly_as_the_tuple_loop() -> None:
    """``score_placements`` and ``coarse_align``: the same scores, counts, ranking and margin."""
    target = _random_cloud(900, seed=3)
    source = _random_cloud(600, seed=4)
    transforms = [
        rotation_about_axis(axis, angle, through=(0.0, 0.0, 250.0))
        for axis, angle in (
            ((0.0, 0.0, 1.0), 0.0),
            ((0.3, 0.8, 0.1), 0.2),
            ((1.0, 0.0, 0.0), math.pi / 2.0),
            ((0.2, -0.5, 0.9), 2.5),
        )
    ]
    assert score_placements(source, target, transforms, arrays=True) == score_placements(
        source, target, transforms
    )
    tuple_path = coarse_align(source, target)
    array_path = coarse_align(source, target, arrays=True)
    assert array_path == tuple_path


def test_the_array_scorer_is_exact_on_cell_edges_and_ties() -> None:
    """Probes one cell from a target point, a hair either side: the fragile places."""
    target = tuple((float(i) * 0.7, 0.3, 0.1 * (i % 3)) for i in range(40))
    probes = _edge_probes(target, 0.7)
    cell = 0.7
    grid: dict[tuple[int, int, int], list[Point]] = {}
    for q in target:
        grid.setdefault((int(q[0] // cell), int(q[1] // cell), int(q[2] // cell)), []).append(q)
    scorer = multiview._Scorer(probes, target, cell)
    for transform in (
        Rigid.identity(),
        rotation_about_axis((0.0, 0.0, 1.0), 1e-9),
        rotation_about_axis((1.0, 1.0, 0.0), 0.3),
    ):
        assert scorer.score(transform) == multiview._score(
            tuple(transform.apply_all(probes)), grid, cell
        )


def test_the_overlap_grid_measures_exactly_what_overlap_fraction_does() -> None:
    """One grid, many sources and placements: ``overlap_fraction``'s own fraction, every time."""
    tolerance = 1.95
    target = _random_cloud(1500, seed=5, spread=40.0)
    grid = OverlapGrid(target, tolerance=tolerance)
    for seed, transform in enumerate(
        (
            Rigid.identity(),
            rotation_about_axis((0.1, 0.2, 0.97), 0.01, through=(0.0, 0.0, 250.0)),
            rotation_about_axis((0.9, 0.1, 0.0), 0.4, through=(10.0, 0.0, 250.0)),
        )
    ):
        source = _random_cloud(700, seed=10 + seed, spread=40.0)
        assert grid.fraction(source, transform) == overlap_fraction(
            source, target, transform, tolerance=tolerance
        )
    # On the tolerance sphere, and a hair either side of it.
    probes = _edge_probes(target, tolerance)
    for point in probes:
        assert grid.fraction([point], Rigid.identity()) == overlap_fraction(
            [point], target, Rigid.identity(), tolerance=tolerance
        )


def test_the_array_principal_frame_is_the_tuple_principal_frame() -> None:
    """Centroid, frame, degeneracy and extent: the same numbers from the rows."""
    for seed in (1, 2, 3):
        cloud = _random_cloud(800, seed=seed)
        centre, frame, degenerate, extent = multiview._principal_frame_rows(cloud)
        assert centre == centroid(cloud)
        assert (frame, degenerate) == principal_frame(cloud)
        assert extent == multiview._extent(cloud)
    flat = tuple((float(i), float(j), 5.0) for i in range(10) for j in range(10))
    with pytest.raises(CloudDegenerate):
        multiview._principal_frame_rows(flat)
