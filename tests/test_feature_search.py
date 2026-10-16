"""Tests for :mod:`scanner3d.feature_search` - placements from local shape.

The module exists because a relocalization used to take every placement it
considered from the two clouds' principal frames and centroids, which assumes
the held frames show roughly the whole object; a hand-held scanner brought
round to a new side shows part of it, and on 2026-09-28 every search of two
Resumes was refused for that reason alone. These tests pin the pieces the
replacement is built from - the descriptor, the normals it depends on, the
free-space evidence, the misfit it ranks by, and the search's repeatability -
on geometry whose answer is known. Whether a placement is then ACCEPTED is
:mod:`scanner3d.relocalize`'s decision and is tested there
(``tests/test_relocalize_partial_overlap.py``).

numpy and scipy are required here, as they are by the module under test.
"""

from __future__ import annotations

import functools
import json
import math

import numpy as np
import pytest
from scipy.spatial import cKDTree

from scanner3d import feature_search
from scanner3d.feature_search import (
    CONTRADICTION_WEIGHT,
    COVERAGE_TOLERANCE_MULTIPLE,
    FEATURE_ORIGIN,
    FPFH_BINS,
    FeatureCloud,
    free_space,
    parameters,
    search,
    unavailable_reason,
    view_cloud,
)
from scanner3d.geometry import Rigid, normalize, rotation_about_axis
from scanner3d.pipeline import NOISE_FLOOR
from tests.partial_overlap_scene import ASYMMETRIC, hand_held_arc, true_bridge, turned

# --------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------


def _grid(size: float, step: float, *, z: float = 0.0) -> np.ndarray:
    """A square patch of a plane at height ``z``, on an even lattice."""
    ticks = np.arange(-size, size + 1e-9, step)
    xs, ys = np.meshgrid(ticks, ticks)
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])


def _corner(count: int = 900) -> tuple[np.ndarray, np.ndarray]:
    """Two faces of a block meeting at a convex edge along y, with outward normals.

    Sampled at seeded random positions rather than on a lattice. On a lattice
    many pairs across the edge sit exactly symmetric about it, and the
    published construction decides which end anchors the pair by comparing two
    equal numbers - a tie that rounding breaks one way before a rotation and
    the other way after it. A scan never samples a surface that exactly.
    """
    rng = np.random.default_rng(5)
    a = rng.uniform(0.0, 20.0, count)
    b = rng.uniform(-10.0, 10.0, count)
    top = np.column_stack([a, b, np.full(count, 20.0)])
    c = rng.uniform(0.0, 20.0, count)
    d = rng.uniform(-10.0, 10.0, count)
    side = np.column_stack([np.full(count, 20.0), d, c])
    points = np.concatenate([top, side])
    normals = np.concatenate(
        [np.tile([0.0, 0.0, 1.0], (len(top), 1)), np.tile([1.0, 0.0, 0.0], (len(side), 1))]
    )
    return points, normals


def _matrix(rigid: Rigid) -> np.ndarray:
    return np.asarray(rigid.rotation, dtype=np.float64)


#: A generic rigid motion for invariance tests: an oblique axis, a real angle
#: and a real translation.
_MOTION = Rigid.of(
    rotation_about_axis(normalize((0.4, -0.3, 0.87)), math.radians(117.0)).rotation,
    (31.0, -12.0, 250.0),
)


# --------------------------------------------------------------------------
# 1. The descriptor
# --------------------------------------------------------------------------


def test_fpfh_is_unchanged_by_a_rigid_motion() -> None:
    """The whole point of the descriptor: the same corner reads the same from anywhere.

    Computed on the SAME points and normals, before and after one rigid motion.
    No voxel grid in between, because a grid is axis-aligned and would sample
    the moved surface differently - that is the grid's property, not the
    descriptor's.
    """
    points, normals = _corner()
    rotation = _matrix(_MOTION)
    moved = points @ rotation.T + np.asarray(_MOTION.translation)
    turned_normals = normals @ rotation.T
    radius = feature_search.FEATURE_RADIUS_VOXELS * feature_search.VOXEL_SIZE
    before, _ = feature_search._fpfh(points, normals, cKDTree(points), radius)
    after, _ = feature_search._fpfh(moved, turned_normals, cKDTree(moved), radius)
    assert before.shape == (len(points), 3 * FPFH_BINS)
    np.testing.assert_allclose(after, before, atol=1e-9)


def test_each_descriptor_block_sums_to_its_published_total() -> None:
    """Each of the three 11-bin histograms: 100 from the point, 100 from its neighbours.

    Both halves are normalised to 100 as PCL and Open3D normalise them, so a
    described point's three blocks each sum to 200. A block that summed to
    anything else would mean a bin was dropped or double counted.
    """
    points, normals = _corner()
    radius = feature_search.FEATURE_RADIUS_VOXELS * feature_search.VOXEL_SIZE
    descriptors, describable = feature_search._fpfh(points, normals, cKDTree(points), radius)
    assert describable.all()
    blocks = descriptors.reshape(len(points), 3, FPFH_BINS).sum(axis=2)
    np.testing.assert_allclose(blocks, 200.0, rtol=1e-9)


def test_a_flat_point_and_an_edge_point_are_told_apart() -> None:
    """Two points on the flat face read alike; a point on the edge reads differently."""
    points, normals = _corner()
    radius = feature_search.FEATURE_RADIUS_VOXELS * feature_search.VOXEL_SIZE
    descriptors, _ = feature_search._fpfh(points, normals, cKDTree(points), radius)

    def nearest(target: tuple[float, float, float]) -> int:
        return int(np.argmin(np.linalg.norm(points - np.asarray(target), axis=1)))

    flat_a = descriptors[nearest((3.0, -2.0, 20.0))]
    flat_b = descriptors[nearest((4.0, 2.0, 20.0))]
    edge = descriptors[nearest((20.0, 0.0, 20.0))]
    assert np.linalg.norm(flat_a - edge) > 10.0 * np.linalg.norm(flat_a - flat_b)


# --------------------------------------------------------------------------
# 2. Normals, the grid, and placing frames
# --------------------------------------------------------------------------


def test_normals_point_at_the_camera_that_saw_them() -> None:
    """A surface has an outside: the side its camera stood on."""
    plane = _grid(12.0, 1.0)
    from_above = feature_search.feature_cloud(plane, np.tile([0.0, 0.0, 200.0], (len(plane), 1)))
    from_below = feature_search.feature_cloud(plane, np.tile([0.0, 0.0, -200.0], (len(plane), 1)))
    assert from_above.size > 0 and from_below.size > 0
    assert (from_above.normals[:, 2] > 0.99).all()
    assert (from_below.normals[:, 2] < -0.99).all()


def test_the_grid_keeps_one_mean_point_per_cell_in_a_repeatable_order() -> None:
    points = np.array([[0.1, 0.1, 0.1], [0.3, 0.2, 0.1], [2.6, 0.1, 0.1], [-0.2, 0.1, 0.1]])
    views = np.zeros_like(points)
    centres, seen_from = feature_search._voxel_grid(points, views, 2.5)
    # Cells (0,0,0), (1,0,0) and (-1,0,0): three, the first holding two points.
    assert len(centres) == 3
    np.testing.assert_allclose(sorted(centres[:, 0]), [-0.2, 0.2, 2.6])
    again, _ = feature_search._voxel_grid(points[::-1].copy(), views, 2.5)
    np.testing.assert_allclose(again, centres)
    assert seen_from.shape == centres.shape


def test_view_cloud_places_each_frame_by_its_pose_and_sees_it_from_there() -> None:
    """Camera coordinates into the common frame; each point seen from its camera."""
    plane = _points(_grid(12.0, 1.0, z=100.0))
    pose = Rigid.of(rotation_about_axis((1.0, 0.0, 0.0), math.pi).rotation, (5.0, 0.0, 0.0))
    cloud = view_cloud([plane], [pose])
    # The plane sat at z=100 in front of the camera; turned half round about x
    # and moved 5 along it, it sits at z=-100 and faces back up to the camera.
    assert cloud.size > 0
    np.testing.assert_allclose(cloud.points[:, 2], -100.0, atol=1e-9)
    assert (cloud.normals[:, 2] > 0.99).all()
    assert cloud.points_in == len(plane)


# --------------------------------------------------------------------------
# 3. Free space
# --------------------------------------------------------------------------


def _points(array: np.ndarray) -> tuple[tuple[float, float, float], ...]:
    return tuple((float(p[0]), float(p[1]), float(p[2])) for p in array)


def _wall(depth: float, *, half: float = 30.0) -> tuple[tuple[float, float, float], ...]:
    return _points(_grid(half, 1.5, z=depth))


def test_a_point_every_view_saw_through_is_contradicted() -> None:
    """Three cameras saw a wall at 100: a point at 50 on their rays cannot be there."""
    space = free_space([_wall(100.0)] * 3, [Rigid.identity()] * 3)
    assert space is not None
    verdict = space.contradicted(np.array([[0.0, 0.0, 50.0], [0.0, 0.0, 150.0], [0.0, 0.0, 98.0]]))
    # In front: contradicted. Behind the wall: hidden, not contradicted. Within
    # the margin in front of it: that is the wall itself, not free space.
    assert verdict.tolist() == [True, False, False]


def test_one_view_seeing_through_a_point_is_not_enough() -> None:
    """A thinned frame steps over thin detail; one view's gap is not evidence.

    Two of three cameras saw a near surface at 40 along the ray and one saw the
    wall at 100 behind it: a point at 50 sits BEHIND what two of them saw, so
    only one view looked through it - under the two views and the majority the
    verdict needs.
    """
    near = _wall(40.0)
    space = free_space([_wall(100.0), near, near], [Rigid.identity()] * 3)
    assert space is not None
    assert space.contradicted(np.array([[0.0, 0.0, 50.0]])).tolist() == [False]


def test_a_direction_no_view_saw_anything_in_is_not_free_space() -> None:
    """An empty cell is the removed table, the clipped band or thinning - not a view."""
    space = free_space([_wall(100.0, half=10.0)] * 3, [Rigid.identity()] * 3)
    assert space is not None
    # Far off to the side of the small wall, in front of where it would be.
    assert space.contradicted(np.array([[40.0, 0.0, 50.0]])).tolist() == [False]


# --------------------------------------------------------------------------
# 4. The misfit
# --------------------------------------------------------------------------


def test_the_misfit_charges_a_contradiction_more_than_a_miss() -> None:
    """On the surface: its squared distance. Off it: the tolerance squared. Contradicted: 10x.

    The model is a wall at 100 seen by three cameras at the origin; the
    segment is a patch of the same wall, a patch floating in front of it where
    the cameras saw through, and a patch off to the side where nothing was seen.
    """
    wall = _wall(100.0)
    model = view_cloud([wall] * 3, [Rigid.identity()] * 3, with_free_space=True)
    on = _grid(8.0, 1.0, z=100.0)
    floating = _grid(3.0, 1.0, z=60.0)
    aside = _grid(3.0, 1.0, z=100.0) + np.array([120.0, 0.0, 0.0])
    points = np.concatenate([on, floating, aside])
    segment = feature_search.feature_cloud(points, np.zeros_like(points))
    misfit, coverage, residual, contradicted = feature_search._measure(
        segment, model, np.eye(3), np.zeros(3), feature_search.VOXEL_SIZE
    )
    tolerance = COVERAGE_TOLERANCE_MULTIPLE * NOISE_FLOOR
    covered = coverage * segment.size
    against = contradicted * segment.size
    missed = segment.size - covered - against
    assert covered > 0 and against > 0 and missed > 0
    expected = (
        covered * residual**2
        + missed * tolerance**2
        + against * CONTRADICTION_WEIGHT * tolerance**2
    ) / segment.size
    assert misfit == pytest.approx(expected, rel=1e-9)
    assert residual < 0.1


# --------------------------------------------------------------------------
# 5. The search, on a scan in pieces with known truth
# --------------------------------------------------------------------------


@functools.cache
def _pieces() -> tuple[FeatureCloud, FeatureCloud, Rigid]:
    """One side of the asymmetric object scanned, turned 90 degrees, seen across a corner."""
    first = hand_held_arc(
        ASYMMETRIC, azimuths=np.linspace(-100, -80, 24), elevation=30.0, seed=1, wobble=2.0
    )
    second = hand_held_arc(
        ASYMMETRIC,
        azimuths=np.linspace(55, 65, 5),
        elevation=5.0,
        placement=turned(90.0, shift=(4.0, -3.0, 0.0)),
        seed=7,
        wobble=2.0,
    )
    model = view_cloud(first.clouds, first.cameras, with_free_space=True)
    segment = view_cloud(second.clouds, second.chained())
    return model, segment, true_bridge(second)


def _off(placement: Rigid, truth: Rigid, segment: FeatureCloud) -> tuple[float, float]:
    """Degrees between two placements, and how far apart they put the segment's centre."""
    centre = tuple(float(v) for v in segment.points.mean(axis=0))
    degrees = math.degrees(placement.inverse().compose(truth).rotation_angle)
    return degrees, math.dist(placement.apply(centre), truth.apply(centre))  # type: ignore[arg-type]


def test_the_search_ranks_the_true_placement_of_a_new_side_first() -> None:
    """Features, not principal frames: the best settled placement is the true one.

    Its basin, to within a degree and a half and two cells: settling on a
    2.5 mm grid measures a placement to about half a degree on this geometry
    (0.3 to 0.7 degrees, settled from the exact truth), and the last half
    degree is the refinement's job - held to the confirmation tolerance by the
    relocalization tests. What this pins is that the search puts the right
    placement FIRST, ahead of every other the shape suggests.
    """
    model, segment, truth = _pieces()
    found = search(segment, model)
    assert found.correspondences > 0 and found.solved > 0
    best = found.placements[0]
    assert best.origin == FEATURE_ORIGIN
    degrees, distance = _off(best.transform, truth, segment)
    assert degrees < 1.5 and distance < 2.0 * feature_search.VOXEL_SIZE, (degrees, distance)
    assert best.contradicted == 0.0
    # Ranked by misfit, lowest first.
    misfits = [placement.misfit for placement in found.placements]
    assert misfits == sorted(misfits)


def test_the_search_is_repeatable() -> None:
    """A fixed seed and stable sorts: the same frames give the same placements."""
    model, segment, _ = _pieces()
    first = search(segment, model)
    second = search(segment, model)
    assert [p.transform for p in first.placements] == [p.transform for p in second.placements]
    assert [p.misfit for p in first.placements] == [p.misfit for p in second.placements]


def test_a_prior_is_settled_and_scored_beside_the_features() -> None:
    """A placement the caller offers competes on the same misfit and keeps its origin."""
    model, segment, truth = _pieces()
    nudged = rotation_about_axis((0.0, 0.0, 1.0), math.radians(2.0)).compose(truth)
    found = search(segment, model, priors=[(nudged, "prior")])
    offered = [placement for placement in found.placements if placement.origin == "prior"]
    assert len(offered) == 1
    assert offered[0].support is None
    degrees, distance = _off(offered[0].transform, truth, _pieces()[1])
    assert degrees < 1.5 and distance < 2.0 * feature_search.VOXEL_SIZE, "settling left it off"
    assert offered[0].misfit == pytest.approx(found.placements[0].misfit, rel=0.05)


def test_the_search_never_raises_on_clouds_with_nothing_to_describe() -> None:
    """Empty or tiny clouds contribute no hypotheses; a prior is still scored."""
    model, _, truth = _pieces()
    empty = feature_search.feature_cloud(np.zeros((0, 3)), np.zeros((0, 3)))
    tiny = feature_search.feature_cloud(
        np.array([[0.0, 0.0, 100.0], [1.0, 0.0, 100.0]]), np.zeros((2, 3))
    )
    for segment in (empty, tiny):
        found = search(segment, model, priors=[(truth, "prior")])
        assert found.correspondences == 0
        assert [placement.origin for placement in found.placements] == ["prior"]
    assert search(model, empty).placements == ()


# --------------------------------------------------------------------------
# 6. Where it runs, and what it records
# --------------------------------------------------------------------------


def test_only_the_scipy_backend_runs_the_search_and_the_others_say_why() -> None:
    assert unavailable_reason("scipy") is None
    assert unavailable_reason("auto") is None  # scipy is installed where these tests run
    assert "pure-python" in (unavailable_reason("python") or "")
    assert "numpy" in (unavailable_reason("numpy") or "")
    assert "cannot be used" in (unavailable_reason("abacus") or "")


def test_parameters_and_a_search_round_trip_through_json() -> None:
    model, segment, _ = _pieces()
    json.dumps(parameters(), allow_nan=False)
    record = json.loads(json.dumps(search(segment, model).as_dict(), allow_nan=False))
    assert record["placements"]
    assert record["model"]["free_space"]["views"] > 0
    assert set(record["placements"][0]) >= {"misfit", "coverage", "contradicted", "transform"}


# --------------------------------------------------------------------------
# The speed-up of 2026-09-29: the same numbers, sooner
# --------------------------------------------------------------------------


def _placement_fields(found: feature_search.FeatureSearch) -> list[tuple[object, ...]]:
    return [
        (
            p.transform,
            p.origin,
            p.misfit,
            p.coverage,
            p.residual,
            p.contradicted,
            p.settled,
            p.constrained,
            p.iterations,
            p.support,
        )
        for p in found.placements
    ]


def test_the_threads_change_nothing_but_the_time(monkeypatch) -> None:
    """Settling, RANSAC and refitting on threads: every placement exactly as on one thread.

    The loop that decides which starts are settled runs in order on the calling
    thread and only collects answers the threads computed ahead; this runs the
    same search both ways and compares every field of every placement, and the
    counters beside them.
    """
    model, segment, truth = _pieces()
    priors = [
        (rotation_about_axis((0.0, 0.0, 1.0), math.radians(angle)).compose(truth), "prior")
        for angle in (2.0, 90.0, 180.0)
    ]
    threaded = search(segment, model, priors=priors)
    monkeypatch.setattr(feature_search, "_settle_pool", lambda: None)
    monkeypatch.setattr(feature_search, "batch_pool", lambda: None)
    alone = search(segment, model, priors=priors)
    assert _placement_fields(threaded) == _placement_fields(alone)
    assert (
        threaded.correspondences,
        threaded.samples,
        threaded.solved,
        threaded.hypotheses,
        threaded.clusters,
    ) == (alone.correspondences, alone.samples, alone.solved, alone.hypotheses, alone.clusters)


def _settle_as_it_was(points, model, rotation, translation, voxel):
    """:func:`feature_search._settle` as written before 2026-09-29, numpy's wrappers and all."""
    iterations = 0
    settled = False
    for gate_cells, ceiling in feature_search.SETTLE_STAGES:
        gate = gate_cells * voxel
        settled = False
        for _ in range(ceiling):
            iterations += 1
            moved = points @ rotation.T + translation
            distance, index = model.tree.query(moved, k=1, distance_upper_bound=gate)
            matched = np.isfinite(distance)
            if int(matched.sum()) < feature_search.SETTLE_MIN_MATCHES:
                return rotation, translation, iterations, False, True
            here = moved[matched]
            normal = model.normals[index[matched]]
            residual = np.einsum("ni,ni->n", here - model.points[index[matched]], normal)
            spread = max(NOISE_FLOOR, 1.4826 * float(np.median(np.abs(residual))))
            weight = 1.0 / np.maximum(1.0, np.abs(residual) / (1.5 * spread))
            pivot = here.mean(axis=0)
            arm = here - pivot
            length = max(float(np.sqrt(np.mean(np.einsum("ni,ni->n", arm, arm)))), voxel)
            jacobian = np.hstack([np.cross(arm, normal) / length, normal])
            system = jacobian.T @ (jacobian * weight[:, None])
            values = np.linalg.eigvalsh(system)
            if values[0] <= feature_search.SETTLE_CONDITION * max(float(values[-1]), 1e-300):
                return rotation, translation, iterations, False, False
            step = np.linalg.solve(system, -(jacobian.T @ (residual * weight)))
            spin, shift = step[:3] / length, step[3:]
            angle = float(np.linalg.norm(spin))
            if angle > 0.0:
                axis = spin / angle
                cross = np.array(
                    [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]]
                )
                turn = (
                    np.eye(3) + math.sin(angle) * cross + (1.0 - math.cos(angle)) * (cross @ cross)
                )
            else:
                turn = np.eye(3)
            u, _, vt = np.linalg.svd(turn @ rotation)
            rotation = u @ vt
            if np.linalg.det(rotation) < 0.0:
                u[:, 2] *= -1.0
                rotation = u @ vt
            translation = turn @ (translation - pivot) + pivot + shift
            if (
                angle < feature_search.SETTLE_STEP_RADIANS
                and float(np.linalg.norm(shift)) < feature_search.SETTLE_STEP_DISTANCE
            ):
                settled = True
                break
    return rotation, translation, iterations, settled, True


def test_settling_computes_what_it_computed_before_its_wrappers_came_out() -> None:
    """numpy's median, mean, cross, hstack, norm and det, replaced by their own steps.

    From starts all round the object - some settle, some run out of iterations,
    some leave too little surface - every rotation and translation bit for bit.
    """
    model, segment, truth = _pieces()
    points = feature_search._even_subset(segment.points, feature_search.SETTLE_POINTS)
    starts = [truth] + [
        rotation_about_axis(axis, math.radians(angle), through=(0.0, 0.0, 120.0)).compose(truth)
        for axis, angle in (
            ((0.0, 0.0, 1.0), 4.0),
            ((1.0, 0.0, 0.0), 15.0),
            ((0.3, 0.9, 0.1), 60.0),
            ((0.0, 0.0, 1.0), 180.0),
            ((0.5, -0.5, 0.7), 120.0),
        )
    ]
    for start in starts:
        rotation = _matrix(start)
        translation = np.asarray(start.translation, dtype=np.float64)
        new = feature_search._settle(
            points, model, rotation, translation, feature_search.VOXEL_SIZE
        )
        old = _settle_as_it_was(points, model, rotation, translation, feature_search.VOXEL_SIZE)
        assert np.array_equal(new[0], old[0]) and np.array_equal(new[1], old[1])
        assert new[2:] == old[2:]


def test_the_median_is_numpys_median() -> None:
    generator = np.random.default_rng(5)
    for size in range(1, 40):
        for values in (generator.random(size), np.round(generator.random(size) * 3.0)):
            assert feature_search._median(values) == float(np.median(values))
    assert math.isnan(feature_search._median(np.array([1.0, math.nan, 2.0])))


def test_refitting_in_chunks_is_refitting_them_all_at_once() -> None:
    """Each hypothesis refitted by its own arithmetic, whatever it is batched with."""
    model, segment, _ = _pieces()
    left, right = feature_search._correspondences(segment, model)
    source, target = segment.points[left], model.points[right]
    rotation, translation, _, _, _ = feature_search._ransac(
        source, target, feature_search.VOXEL_SIZE
    )
    whole = feature_search._refit(source, target, rotation, translation, feature_search.VOXEL_SIZE)
    for size in (1, 7, 64):
        parts = [
            feature_search._refit(
                source,
                target,
                rotation[start : start + size],
                translation[start : start + size],
                feature_search.VOXEL_SIZE,
            )
            for start in range(0, len(rotation), size)
        ]
        for column in range(3):
            assert np.array_equal(np.concatenate([part[column] for part in parts]), whole[column])
    chunked = feature_search._refit_all(
        source, target, rotation, translation, feature_search.VOXEL_SIZE
    )
    for column in range(3):
        assert np.array_equal(chunked[column], whole[column])


def test_fitness_asked_in_one_query_is_fitness_asked_per_hypothesis() -> None:
    model, segment, _ = _pieces()
    left, right = feature_search._correspondences(segment, model)
    rotation, translation, _, _, _ = feature_search._ransac(
        segment.points[left], model.points[right], feature_search.VOXEL_SIZE
    )
    points = feature_search._even_subset(segment.points, feature_search.FITNESS_POINTS)
    reach = feature_search.RANSAC_INLIER_VOXELS * feature_search.VOXEL_SIZE
    expected = []
    for index in range(len(rotation)):
        moved = points @ rotation[index].T + translation[index]
        distance, _ = model.tree.query(moved, k=1, distance_upper_bound=reach)
        expected.append(float(np.isfinite(distance).mean()))
    fitness = feature_search._fitness(
        points, model, rotation, translation, feature_search.VOXEL_SIZE
    )
    assert fitness.tolist() == expected
