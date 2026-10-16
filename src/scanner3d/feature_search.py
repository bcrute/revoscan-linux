"""Where a partial view sits on a model already scanned: placements from local shape.

Why this exists
---------------
:mod:`~scanner3d.relocalize` used to take every placement it considered from
:func:`~scanner3d.multiview.coarse_align`, which builds candidates from the two
clouds' PRINCIPAL FRAMES and CENTROIDS - plus the 24 octahedral turns of them -
and ranks them on decimated clouds. That assumes the held segment is roughly the
same shape as the whole model: true when the object is picked up and put down
whole, and false in exactly the workflow the owner asked for on 2026-09-24,
scanning in pieces. A hand-held scanner brought round to a new side sees that
side plus some of the old one, so the segment's centroid and axes have nothing to
do with the model's. Every candidate then starts tens of millimetres from any
placement, they all score alike, and the ambiguity gate - correctly - refuses.

Measured on 2026-09-28 (capture ``20260928-150210``): 109 frames tracked, Pause,
the printed target turned about 90 degrees, Resume. Every one of twelve searches
over two Resumes was refused, eleven of them because the best principal-frame
orientation led a genuinely different one by only 1.00x to 1.13x against the
1.15 margin. Replayed offline through this module, the second Resume's first
search puts the held frames on the model at 0.95 coverage, twelve times better
fitted than anything else, and the next search confirms it to 0.24 degrees.

The method
----------
Candidates the established way for partial overlap (Rusu et al., "Fast Point
Feature Histograms", 2009; the RANSAC-over-feature-correspondences scheme Open3D
and PCL ship), then every candidate settled and scored the same way, in numpy
and scipy:

1. **A voxel grid** of :data:`VOXEL_SIZE`: one point per occupied cell, the mean
   of the points in it, carrying the mean position of the cameras that saw them.
2. **Normals** from the covariance of each point's neighbours within
   :data:`NORMAL_RADIUS_VOXELS` cells, oriented towards the camera that saw the
   point - so a surface has an outside, and the far side of a thin plate is not
   mistaken for its near side.
3. **FPFH descriptors** at :data:`FEATURE_RADIUS_VOXELS` cells: how the normals
   around a point turn relative to each other, binned into 33 numbers. Rigid
   motion does not change them, which is the whole point: a corner looks like the
   same corner wherever the scanner stood.
4. **Correspondences**: each segment point's nearest model point in descriptor
   space, kept only when that model point's nearest segment point is it (mutual).
5. **RANSAC**: :data:`RANSAC_SAMPLES` draws of three correspondences from a fixed
   seed, each rejected unless its three edges have the same lengths on both sides
   (within :data:`EDGE_LENGTH_RATIO`) and span a triangle; the survivors are
   solved in closed form (Kabsch) in batches and scored by how many
   correspondences they carry within :data:`RANSAC_INLIER_VOXELS` cells.
6. The kept hypotheses are refitted on their own inliers, ranked by FITNESS -
   the share of the whole segment near the model - and **settled** in that
   order: a short, tightly gated point-to-plane alignment on the voxel clouds,
   so each lands in its own basin. One whose start, or whose settled
   placement, falls inside :data:`CLUSTER_DEGREES` and
   :data:`CLUSTER_DISTANCE_VOXELS` of one already settled is that placement
   spelled again and is skipped, until :data:`FEATURE_CANDIDATES` distinct ones
   are settled. Placements the caller offers - the principal-frame candidates,
   for an object picked up whole - are settled beside them.
7. Every settled placement is scored by its **misfit** (:func:`_measure`):
   each segment point's squared distance to the model's surface, capped at the
   relocalization's own overlap tolerance squared - the MSAC score of Torr and
   Zisserman (2000) - and charged :data:`CONTRADICTION_WEIGHT` times that cap
   where the model's own cameras saw straight through where the point would
   be (:class:`FreeSpace`).

Why not coverage - the share of points that land on the surface - which is what
this was first built on: it counts points, and a view that is mostly large flat
faces lands most of its points whichever way round it is placed (on the
synthetic target seen with 95% overlap, 0.933 against 0.874 for the object
turned half round, 1.07x). The squared distance keeps how WELL the covered
points fit (0.28 against 0.80) and separated the two 3.1x. A placement that
covers less at a tighter fit - the 2026-08-28 failure, a bridge accepted on a
residual margin while a rival covered 0.598 of the model to its 0.483 - still
pays the full cap for every point it leaves off.

Why the free space: on a real scan in pieces the TRUE placement leaves the new
side uncovered - the model never saw it - and on an object nearly the same
turned half round, the wrong placement lays the new side onto the old one and
fits better by every surface measure there is. Measured on the synthetic target
turned 90 degrees and seen from a side the first pass never saw: misfit 1.19
against the truth's 1.48, refined residual 0.29 against 0.54, and two
consecutive searches accepting and agreeing on the half turn. What separates
them is what the first pass looked through: the half turn puts 1.1-4.7% of the
segment in front of surfaces a majority of the model's views saw behind it,
the truth 0.0%; placements confirmed on the real captures, at most 0.9%.

Deterministic: the RANSAC draws come from :data:`RANSAC_SEED`, every sort is
stable, and the same inputs give the same placements on every run.

What this does NOT do
---------------------
Decide. This ranks placements and says how each lands; whether the best is
clearly better than a genuinely different one, and whether it clears every
other gate, is :mod:`~scanner3d.relocalize`'s decision, and it refuses rather
than guesses. A shape that sits several ways on itself - a plain box, a single
flat face, a repeated pattern - produces several settled placements with the
same misfit, and that is what the decision then sees.

It does not guarantee the true placement is among the candidates. Where the
shared surface is featureless and the new side matches the old one feature for
feature - the near-symmetric target above, where 3 to 6 of about 400
correspondences were true - RANSAC never proposes the truth, and the best
candidate is a contradicted wrong one: the decision refuses that on the
contradiction itself (``scanner3d.relocalize.MAX_CONTRADICTED``).

It measures a placement to about half a degree (a settled start on a 2.5 mm
grid, measured from the exact truth: 0.1-0.7 degrees). The last of the
precision is the refinement's, which the decision runs unchanged.

It needs numpy and scipy (the KD-trees). On this host a whole relocalization
with it took about one second on the scipy backend, and takes 0.3-0.4 s since
2026-09-29 (settling, RANSAC and refitting on threads - see
:data:`SETTLE_THREADS` - and the refinement on arrays: the same numbers,
sooner); on the pure-python backend one already takes about five - past the
age at which a capture trusts an answer - so it is not run there, and the
record says so (:func:`unavailable_reason`).

No physical unit is implied beyond the depth scale's own: the sizes below are in
the prepared clouds' units, which this repository's preparation produces in
millimetres.
"""

from __future__ import annotations

import importlib
import math
import os
import threading
import time
from collections.abc import Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Any, Final

from scanner3d.compute import PYTHON_BACKEND, select_backend
from scanner3d.errors import ScannerError
from scanner3d.geometry import Point, Rigid
from scanner3d.pipeline import NOISE_FLOOR

if TYPE_CHECKING:
    # Annotations only: numpy and scipy are optional at run time and are
    # imported inside the functions that need them, so importing this module -
    # and :mod:`scanner3d.relocalize`, which imports it - stays free of them.
    import numpy as np
    from numpy.typing import NDArray

    # A function that binds ``np = _np()`` has a local ``np`` that is an ``Any``,
    # which hides the module above from the annotations in its own body; these
    # two spell the types such a function's variables need without that name.
    type BoolArray = NDArray[np.bool_]
    type FloatArray = NDArray[np.float64]

SCHEMA_VERSION: Final = 1

#: The compute backend the search runs on. Only this one: see
#: :func:`unavailable_reason`.
FEATURE_BACKEND: Final = "scipy"

#: Side of the voxel grid every cloud is reduced to before anything else, in
#: the clouds' own units. Two and a half millimetres: four times the
#: :data:`~scanner3d.pipeline.NOISE_FLOOR`, so one cell is not a measurement of
#: noise; small enough that the printed target's steps and a chassis part's
#: standoffs still span several cells; and large enough that the 900-point
#: frames a capture prepares fill the grid once several of them overlap.
VOXEL_SIZE: Final = 2.5

#: Neighbourhood a normal is fitted over, in cells.
NORMAL_RADIUS_VOXELS: Final = 2.0

#: Most neighbours a normal is fitted from, and the fewest - itself included -
#: below which a point has no normal and is left out of the search.
NORMAL_NEIGHBOURS: Final = 24
MIN_NORMAL_NEIGHBOURS: Final = 5

#: Neighbourhood a descriptor summarises, in cells. Five, the conventional
#: ratio for FPFH to its sampling: large enough that a descriptor sees the
#: shape around a point rather than its noise, small enough that a partial view
#: still has whole neighbourhoods inside it.
FEATURE_RADIUS_VOXELS: Final = 5.0

#: Neighbours inside :data:`FEATURE_RADIUS_VOXELS` a point needs before its
#: descriptor is used. A point on the ragged edge of a view summarises the
#: edge, not the object, and matches nothing reliably.
MIN_FEATURE_NEIGHBOURS: Final = 10

#: Bins per angle in the descriptor: 3 x 11 = 33 numbers, as published.
FPFH_BINS: Final = 11

#: Fewest usable points on either side for a search to be worth running.
MIN_FEATURE_POINTS: Final = 30

#: Points the model's feature cloud is built from, at most - spread across
#: every accepted frame as :func:`~scanner3d.relocalize.bounded_reference`
#: spreads its sample, so a long capture costs the same as a short one.
MODEL_POINT_BUDGET: Final = 120_000

#: Three-correspondence samples drawn. Most fail the edge test and cost almost
#: nothing; the rest are solved and scored in batches of :data:`RANSAC_BATCH`.
RANSAC_SAMPLES: Final = 200_000
RANSAC_BATCH: Final = 16_384

#: The seed every search draws from. Fixed, so a search is repeatable: the same
#: held frames against the same model give the same placements.
RANSAC_SEED: Final = 20260928

#: Distance, in cells, within which a correspondence supports a hypothesis.
RANSAC_INLIER_VOXELS: Final = 2.0

#: A sample's three edges must have the same length on both sides to this
#: ratio - a rigid motion preserves them exactly, so a sample that does not is
#: at least one wrong correspondence and is dropped before it is solved.
EDGE_LENGTH_RATIO: Final = 0.9

#: Shortest edge a sample may have, in cells. Three points bunched inside one
#: descriptor neighbourhood determine a rotation poorly.
MIN_EDGE_VOXELS: Final = 3.0

#: Correspondences a hypothesis's support is counted over, at most, and how
#: many solved hypotheses are counted at once - together they bound the memory
#: one batch of RANSAC can take.
SUPPORT_POINTS: Final = 2000
SUPPORT_CHUNK: Final = 1024

#: Hypotheses kept from the draws, best supported first, and the rounds each is
#: refitted on its own inliers.
HYPOTHESES_KEPT: Final = 256
REFIT_ROUNDS: Final = 3

#: A hypothesis closer than both of these - in rotation, and in where it puts
#: the segment's centroid - to one already settled, or to where that one
#: settled, is the same placement spelled again and is not settled itself.
#: Only for choosing what to settle; the decision's own same-placement test is
#: applied afterwards, to the settled placements. Ten degrees and fifteen
#: millimetres because that is how far apart RANSAC spells one placement: a
#: fit from a handful of correspondences slides along the faces it matched.
#: Measured on the synthetic target seen from a new side, the half-turned
#: placement came as the top forty hypotheses by fitness, within four degrees
#: of each other and more than five millimetres apart; clustered at five and
#: five they took every slot, and the true placement was never settled.
CLUSTER_DEGREES: Final = 10.0
CLUSTER_DISTANCE_VOXELS: Final = 6.0

#: Distinct feature hypotheses settled and scored, best FITNESS first: the
#: share of the whole segment within :data:`RANSAC_INLIER_VOXELS` cells of the
#: model once the hypothesis is refitted. Not by correspondence support, which
#: is a handful of pairs out of hundreds for every hypothesis on a real partial
#: view - on 2026-09-28's first held frames the placement that covers 0.69 of
#: them had 10 supporting pairs to the best wrong one's 15, and ranked ninth.
FEATURE_CANDIDATES: Final = 8

#: The settling schedule: (correspondence gate in cells, iteration ceiling).
#: Wide first so a start several millimetres off still finds its surface, then
#: tighter so the settled placement is measured on the surface it lands on.
SETTLE_STAGES: Final = ((4.0, 10), (2.0, 10), (1.5, 15))

#: Segment points a settling solve uses, at most (an even stride through them),
#: and the fewer that a hypothesis's fitness - only a pre-ranking of what to
#: settle - is measured over.
SETTLE_POINTS: Final = 1200
FITNESS_POINTS: Final = 400

#: A stage has settled once a step moves less than this much rotation
#: (radians) and translation (units): 0.06 degrees and a hundredth of a unit,
#: fifty times inside the tolerance two placements are called the same
#: answer by. Tighter never ends: a gated, reweighted fit at its minimum
#: steps back and forth between two correspondence sets by about 0.03 degrees
#: and 0.008 units, measured on 2026-09-28's frames, and that is not motion.
SETTLE_STEP_RADIANS: Final = 1e-3
SETTLE_STEP_DISTANCE: Final = 1e-2

#: Fewest gated correspondences a settling step is solved from.
SETTLE_MIN_MATCHES: Final = 30

#: Smallest-to-largest eigenvalue ratio of a settling step's normal equations
#: below which the overlap does not constrain every direction - a flat face
#: slides - and the placement is kept where it is, marked unconstrained.
SETTLE_CONDITION: Final = 1e-6

#: Coverage's own gates: the nearest model point within this many cells, the
#: point within :data:`COVERAGE_TOLERANCE_MULTIPLE` noise floors of that point's
#: tangent plane, and the two surfaces facing the same way to within
#: :data:`NORMAL_AGREEMENT` (the cosine of 60 degrees).
COVERAGE_POINT_VOXELS: Final = 1.5
COVERAGE_TOLERANCE_MULTIPLE: Final = 3.0
NORMAL_AGREEMENT: Final = 0.5

#: Frames of the accepted model whose views FREE SPACE is read from, at most,
#: spread evenly across the capture. See :class:`FreeSpace`.
FREE_SPACE_VIEWS: Final = 48

#: Side of one cell of a view's range grid, in radians of ``x/z`` and ``y/z``
#: (about 4 mm at the 250 mm a capture works at). Each cell keeps the NEAREST
#: depth its frame saw, and a point is judged against the nearest over the
#: 3 x 3 cells around it, so it has to be in front of everything seen there.
FREE_SPACE_CELL: Final = 0.015

#: How far in front of what a view saw a point has to be, in cells of
#: :data:`VOXEL_SIZE`, before that view saw through where the point would be.
FREE_SPACE_MARGIN_VOXELS: Final = 2.0

#: A point is CONTRADICTED when at least :data:`FREE_SPACE_MIN_VIEWS` views saw
#: through it and they are more than :data:`FREE_SPACE_MAJORITY` of the views
#: that saw anything in its direction at all. One view seeing through a point
#: is weak evidence on this scanner: a 900-point frame routinely steps over thin
#: detail and "sees" the surface behind it. Measured with one view deciding,
#: every frame of 20260924-144314's model contradicted the others on 15-24% of
#: its points; with the majority, median 0.0% and at most 3.9%.
FREE_SPACE_MIN_VIEWS: Final = 2
FREE_SPACE_MAJORITY: Final = 0.5

#: What a contradicted point costs in the misfit, in multiples of what a point
#: that merely missed the surface costs. A miss can be surface the model never
#: saw - it IS, on every new side a scan in pieces shows it - but a
#: contradiction says the model's own cameras looked through where the point
#: would be. See :func:`_measure` for the measurements behind it.
CONTRADICTION_WEIGHT: Final = 10.0

#: The origin a placement carries when it came from the feature correspondences.
FEATURE_ORIGIN: Final = "features"

#: Threads the settling runs on (since 2026-09-29). A settle is a sequence of
#: KD-tree queries, each of which scipy runs without the interpreter lock, so
#: several settles overlap; four measured fastest on this host (327 ms of
#: settling in one thread, 156 ms in four, 178 ms in six). Each settle is the
#: same computation whichever thread runs it, and the loop that decides which
#: starts are settled - and records them - runs in order on the calling thread
#: exactly as before (see :func:`_settle_all`), so nothing about the result
#: depends on this number. One is the original, single-threaded loop.
SETTLE_THREADS: Final = 4

#: Feature starts settled ahead of the loop at most: guesses at which starts
#: the loop will reach, never more than it can still use.
SETTLE_AHEAD: Final = 4


class FeatureSearchNotAllowed(ScannerError):
    """A search was asked of inputs this module refuses to search."""


#: numpy, once imported: see :func:`_np`.
_NUMPY: list[Any] = []


def _np() -> Any:
    """numpy, imported on first use, for helpers called thousands of times a search.

    This module still imports without numpy. A function-level ``import`` of a
    module already imported is cheap on its own, but the desktop window's
    Qt bindings wrap the import machinery, and there it costs microseconds.
    """
    if not _NUMPY:
        import numpy

        _NUMPY.append(numpy)
    return _NUMPY[0]


_POOL_LOCK = threading.Lock()
_POOL: list[ThreadPoolExecutor] = []
_BATCH_POOL: list[ThreadPoolExecutor] = []


def _forget_pools() -> None:
    """In a forked child: the pools' threads were not forked with it, so start fresh ones."""
    _POOL.clear()
    _BATCH_POOL.clear()


if hasattr(os, "register_at_fork"):
    os.register_at_fork(after_in_child=_forget_pools)


def batch_pool() -> ThreadPoolExecutor | None:
    """Threads for independent pieces of a search's array work, apart from settling.

    RANSAC's batches here, and :mod:`scanner3d.relocalize`'s refinements of
    the starts it keeps. Each piece is computed the same way whichever thread
    runs it and collected in order; ``None`` on a single-core host.
    """
    workers = min(SETTLE_THREADS, os.cpu_count() or 1)
    if workers <= 1:
        return None
    with _POOL_LOCK:
        if not _BATCH_POOL:
            _BATCH_POOL.append(ThreadPoolExecutor(workers, thread_name_prefix="scanner3d-batch"))
        return _BATCH_POOL[0]


def _query_workers(count: int) -> int:
    """Threads scipy may use for one KD-tree query of ``count`` points.

    Each point is answered on its own, so the answer does not depend on this;
    a small query is not worth starting threads for.
    """
    return min(SETTLE_THREADS, os.cpu_count() or 1) if count >= 8192 else 1


def _settle_pool() -> ThreadPoolExecutor | None:
    """The settling threads, started once per process; ``None`` for one thread."""
    workers = min(SETTLE_THREADS, os.cpu_count() or 1)
    if workers <= 1:
        return None
    with _POOL_LOCK:
        if not _POOL:
            _POOL.append(ThreadPoolExecutor(workers, thread_name_prefix="scanner3d-settle"))
        return _POOL[0]


def parameters() -> dict[str, object]:
    """Every constant a search ran under, as data, for the record it is written into."""
    return {
        "schema_version": SCHEMA_VERSION,
        "backend": FEATURE_BACKEND,
        "voxel_size": VOXEL_SIZE,
        "normal_radius": NORMAL_RADIUS_VOXELS * VOXEL_SIZE,
        "normal_neighbours": NORMAL_NEIGHBOURS,
        "min_normal_neighbours": MIN_NORMAL_NEIGHBOURS,
        "feature_radius": FEATURE_RADIUS_VOXELS * VOXEL_SIZE,
        "min_feature_neighbours": MIN_FEATURE_NEIGHBOURS,
        "descriptor": f"FPFH, {3 * FPFH_BINS} bins",
        "correspondences": "mutual nearest neighbours in descriptor space",
        "min_feature_points": MIN_FEATURE_POINTS,
        "model_point_budget": MODEL_POINT_BUDGET,
        "ransac_samples": RANSAC_SAMPLES,
        "ransac_seed": RANSAC_SEED,
        "ransac_inlier_distance": RANSAC_INLIER_VOXELS * VOXEL_SIZE,
        "edge_length_ratio": EDGE_LENGTH_RATIO,
        "min_edge": MIN_EDGE_VOXELS * VOXEL_SIZE,
        "hypotheses_kept": HYPOTHESES_KEPT,
        "refit_rounds": REFIT_ROUNDS,
        "cluster_degrees": CLUSTER_DEGREES,
        "cluster_distance": CLUSTER_DISTANCE_VOXELS * VOXEL_SIZE,
        "feature_candidates": FEATURE_CANDIDATES,
        "settle_stages": [
            {"gate": gate * VOXEL_SIZE, "iterations": ceiling} for gate, ceiling in SETTLE_STAGES
        ],
        "settle_points": SETTLE_POINTS,
        "fitness_points": FITNESS_POINTS,
        "support_points": SUPPORT_POINTS,
        "settle_step_radians": SETTLE_STEP_RADIANS,
        "settle_step_distance": SETTLE_STEP_DISTANCE,
        "settle_min_matches": SETTLE_MIN_MATCHES,
        "settle_condition": SETTLE_CONDITION,
        "coverage_point_gate": COVERAGE_POINT_VOXELS * VOXEL_SIZE,
        "coverage_tolerance": COVERAGE_TOLERANCE_MULTIPLE * NOISE_FLOOR,
        "normal_agreement_cosine": NORMAL_AGREEMENT,
        "misfit": "MSAC: squared distance to the surface, capped at the coverage tolerance squared",
        "free_space_views": FREE_SPACE_VIEWS,
        "free_space_cell_radians": FREE_SPACE_CELL,
        "free_space_margin": FREE_SPACE_MARGIN_VOXELS * VOXEL_SIZE,
        "free_space_min_views": FREE_SPACE_MIN_VIEWS,
        "free_space_majority": FREE_SPACE_MAJORITY,
        "contradiction_weight": CONTRADICTION_WEIGHT,
    }


def unavailable_reason(backend: str) -> str | None:
    """Why a search cannot run on ``backend`` here, or ``None`` when it can.

    Only on the scipy backend, and for a measured reason rather than a
    preference. The search needs KD-trees over the voxel clouds and in the
    33-dimensional descriptor space; on the pure-python backend a whole
    relocalization already takes about 5.1 s on this host, past the 5 s age at
    which a capture drops an answer unlooked-at, so a search there could never
    confirm and adding this to it would only make that worse. An explicitly
    chosen numpy backend is honoured exactly, as :mod:`scanner3d.compute`
    honours every explicit choice, rather than quietly running scipy underneath
    it.
    """
    try:
        resolved = select_backend(backend).resolved
    except ScannerError as exc:
        return f"the {backend!r} compute backend cannot be used here: {exc}"
    if resolved == PYTHON_BACKEND:
        return (
            "the pure-python compute backend was selected; a relocalization there already takes "
            "about five seconds, past the age at which an answer is trusted, so the feature "
            "search is not added to it"
        )
    if resolved != FEATURE_BACKEND:
        return (
            f"the {resolved!r} compute backend was selected, and the feature search runs on the "
            f"{FEATURE_BACKEND!r} backend's KD-trees"
        )
    for module in ("numpy", "scipy.spatial", "scipy.sparse"):
        try:
            importlib.import_module(module)
        except ImportError as exc:  # pragma: no cover - scipy resolved, so these import
            return f"{module} is not importable here ({exc})"
    return None


@dataclass(frozen=True, eq=False)
class FreeSpace:
    """What the model's cameras saw along their rays: where nothing can be.

    One coarse range grid per view - the nearest depth the frame saw in each
    cell of ``x/z`` and ``y/z`` - with the pose that places it. A point a
    placement puts IN FRONT of what a view saw, along that view's ray, is a
    point the view would have seen instead, and did not. That is how a
    placement is told apart from its mirror on an object that is nearly the
    same turned half round: on the side the scan never saw, the mirror lays
    surfaces where the scanner looked straight through to the base behind.

    Only cells a view saw something in count. An empty cell is no evidence of
    empty space on this scanner: the preparation removes the support plane,
    clips the depth band and keeps 900 points, so a ray with no point on it
    may have seen the table, nothing in range, or a surface the thinning
    stepped over.
    """

    grids: NDArray[np.float64]
    rotations: NDArray[np.float64]
    translations: NDArray[np.float64]
    low: tuple[float, float]
    cell: float
    margin: float

    @property
    def views(self) -> int:
        return len(self.grids)

    def contradicted(self, points: NDArray[np.float64]) -> NDArray[np.bool_]:
        """Which of ``points`` (model frame) a majority of the views saw through.

        Every view at once (since 2026-09-29): each view's product is the
        same ``(points - t) @ R`` on the same-shaped operands, which numpy's
        stacked product computes one view at a time, and everything after it
        is elementwise; the counts are integers. :meth:`_contradicted_by_view`
        is the loop it replaces, kept to test it against.
        """
        np = _np()
        views = len(self.grids)
        if not views or not len(points):
            return self._contradicted_by_view(points)
        rows, columns = self.grids.shape[1] - 2, self.grids.shape[2] - 2
        local = np.matmul(points[None, :, :] - self.translations[:, None, :], self.rotations)
        depth = local[:, :, 2]
        ahead = depth > 1.0
        safe = np.where(ahead, depth, 1.0)
        column = np.floor((local[:, :, 0] / safe - self.low[0]) / self.cell).astype(np.int64) + 1
        row = np.floor((local[:, :, 1] / safe - self.low[1]) / self.cell).astype(np.int64) + 1
        inside = ahead & (column >= 1) & (column <= columns) & (row >= 1) & (row <= rows)
        seen = np.full(depth.shape, np.inf)
        view = np.broadcast_to(np.arange(views)[:, None], depth.shape)
        seen[inside] = self.grids[view[inside], row[inside], column[inside]]
        saw = np.isfinite(seen)
        observed = saw.sum(axis=0, dtype=np.int64)
        behind = (saw & (depth < seen - self.margin)).sum(axis=0, dtype=np.int64)
        verdict: BoolArray = (behind >= FREE_SPACE_MIN_VIEWS) & (
            behind > FREE_SPACE_MAJORITY * observed
        )
        return verdict

    def _contradicted_by_view(self, points: NDArray[np.float64]) -> NDArray[np.bool_]:
        """:meth:`contradicted` one view at a time: how it was computed until 2026-09-29."""
        np = _np()
        observed = np.zeros(len(points), dtype=np.int64)
        behind = np.zeros(len(points), dtype=np.int64)
        rows, columns = self.grids.shape[1] - 2, self.grids.shape[2] - 2
        for view in range(len(self.grids)):
            local = (points - self.translations[view]) @ self.rotations[view]
            depth = local[:, 2]
            ahead = depth > 1.0
            safe = np.where(ahead, depth, 1.0)
            column = np.floor((local[:, 0] / safe - self.low[0]) / self.cell).astype(np.int64) + 1
            row = np.floor((local[:, 1] / safe - self.low[1]) / self.cell).astype(np.int64) + 1
            inside = ahead & (column >= 1) & (column <= columns) & (row >= 1) & (row <= rows)
            seen = np.full(len(points), np.inf)
            seen[inside] = self.grids[view][row[inside], column[inside]]
            saw = np.isfinite(seen)
            observed += saw
            behind += saw & (depth < seen - self.margin)
        verdict: BoolArray = (behind >= FREE_SPACE_MIN_VIEWS) & (
            behind > FREE_SPACE_MAJORITY * observed
        )
        return verdict

    def as_dict(self) -> dict[str, object]:
        return {
            "views": self.views,
            "cell_radians": self.cell,
            "margin": self.margin,
            "grid": list(self.grids.shape[1:]),
        }


def free_space(
    clouds: Sequence[Sequence[Point]],
    poses: Sequence[Rigid],
    *,
    views: int = FREE_SPACE_VIEWS,
    voxel: float = VOXEL_SIZE,
) -> FreeSpace | None:
    """The range grids of up to ``views`` frames, spread evenly; ``None`` with no points."""
    import numpy as np

    if len(clouds) != len(poses):
        raise FeatureSearchNotAllowed(
            f"{len(clouds)} clouds and {len(poses)} poses do not pair up; nothing can be placed"
        )
    count = len(clouds)
    if count == 0:
        return None
    if count <= views:
        picks = list(range(count))
    else:
        picks = sorted({round(index * (count - 1) / (views - 1)) for index in range(views)})
    local: list[NDArray[np.float64]] = []
    kept: list[int] = []
    for index in picks:
        cloud = np.asarray(tuple(clouds[index]), dtype=np.float64).reshape(-1, 3)
        cloud = cloud[np.isfinite(cloud).all(axis=1) & (cloud[:, 2] > 1.0)]
        if len(cloud):
            local.append(cloud)
            kept.append(index)
    if not local:
        return None
    angles = np.concatenate([cloud[:, :2] / cloud[:, 2:3] for cloud in local])
    low = angles.min(axis=0) - 2.0 * FREE_SPACE_CELL
    high = angles.max(axis=0) + 2.0 * FREE_SPACE_CELL
    columns = math.ceil(float(high[0] - low[0]) / FREE_SPACE_CELL)
    rows = math.ceil(float(high[1] - low[1]) / FREE_SPACE_CELL)
    grids = np.full((len(local), rows + 2, columns + 2), np.inf)
    for slot, cloud in enumerate(local):
        column = np.floor((cloud[:, 0] / cloud[:, 2] - low[0]) / FREE_SPACE_CELL).astype(np.int64)
        row = np.floor((cloud[:, 1] / cloud[:, 2] - low[1]) / FREE_SPACE_CELL).astype(np.int64)
        nearest = np.full((rows + 2, columns + 2), np.inf)
        np.minimum.at(nearest, (row + 1, column + 1), cloud[:, 2])
        # Each cell judged against the nearest depth over the 3 x 3 around it:
        # a point has to be in front of EVERYTHING seen near its ray.
        spread = nearest.copy()
        for down in (-1, 0, 1):
            for across in (-1, 0, 1):
                spread[1:-1, 1:-1] = np.minimum(
                    spread[1:-1, 1:-1],
                    nearest[1 + down : rows + 1 + down, 1 + across : columns + 1 + across],
                )
        grids[slot] = spread
    return FreeSpace(
        grids=grids,
        rotations=np.stack([_rotation_to_matrix(poses[index].rotation) for index in kept]),
        translations=np.stack(
            [np.asarray(poses[index].translation, dtype=np.float64) for index in kept]
        ),
        low=(float(low[0]), float(low[1])),
        cell=FREE_SPACE_CELL,
        margin=FREE_SPACE_MARGIN_VOXELS * voxel,
    )


@dataclass(frozen=True, eq=False)
class FeatureCloud:
    """A cloud as the search reads it: voxel points, oriented normals, descriptors.

    ``eq=False``: two of these are compared by identity. They hold arrays, and a
    field-by-field comparison of arrays is not a truth value.
    """

    points: NDArray[np.float64]
    normals: NDArray[np.float64]
    descriptors: NDArray[np.float64]
    #: Whether each point's descriptor summarises enough of a neighbourhood to
    #: be matched (:data:`MIN_FEATURE_NEIGHBOURS`).
    describable: NDArray[np.bool_]
    tree: Any  # scipy.spatial.cKDTree over ``points``, built where this is
    #: Points offered before the grid, and occupied cells before normals.
    points_in: int
    cells: int
    seconds: float
    #: What the cameras saw through, for a model; ``None`` for a held segment.
    free_space: FreeSpace | None = None

    @property
    def size(self) -> int:
        return len(self.points)

    def as_dict(self) -> dict[str, object]:
        return {
            "points_in": self.points_in,
            "cells": self.cells,
            "points_with_normal": self.size,
            "describable": int(self.describable.sum()),
            "seconds": round(self.seconds, 4),
            "free_space": self.free_space.as_dict() if self.free_space is not None else None,
        }


def _rotation_to_matrix(rotation: Sequence[Sequence[float]]) -> NDArray[np.float64]:
    import numpy as np

    matrix: NDArray[np.float64] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    return matrix


def _placed_views(
    clouds: Sequence[Sequence[Point]], poses: Sequence[Rigid], budget: int
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Every cloud placed by its pose, with the camera centre that saw each point.

    A pose carries camera coordinates into the common frame, so the camera sits
    at the pose's translation. Bounded by ``budget`` points spread evenly over
    every cloud - the whole capture rather than its last few frames, for the
    reason :func:`~scanner3d.relocalize.bounded_reference` gives.
    """
    import numpy as np

    if len(clouds) != len(poses):
        raise FeatureSearchNotAllowed(
            f"{len(clouds)} clouds and {len(poses)} poses do not pair up; nothing can be placed"
        )
    per_frame = max(1, budget // max(1, len(clouds)))
    points: list[NDArray[np.float64]] = []
    views: list[NDArray[np.float64]] = []
    for cloud, pose in zip(clouds, poses, strict=True):
        if not cloud:
            continue
        step = max(1, len(cloud) // per_frame)
        sample = np.asarray(tuple(cloud)[::step][:per_frame], dtype=np.float64).reshape(-1, 3)
        sample = sample[np.isfinite(sample).all(axis=1)]
        if not len(sample):
            continue
        rotation = _rotation_to_matrix(pose.rotation)
        centre = np.asarray(pose.translation, dtype=np.float64)
        points.append(sample @ rotation.T + centre)
        views.append(np.broadcast_to(centre, sample.shape))
    if not points:
        empty = np.zeros((0, 3))
        return empty, empty
    return np.concatenate(points), np.concatenate(views)


def _voxel_grid(
    points: NDArray[np.float64], views: NDArray[np.float64], voxel: float
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """One point per occupied cell - the mean of its points - and the mean viewpoint.

    Cells are keyed by their integer coordinates folded into one integer, so the
    grouping is one sort; the order that comes out is the sorted key order,
    which is what makes the result the same on every run.
    """
    import numpy as np

    cells = np.floor(points / voxel).astype(np.int64)
    low = cells.min(axis=0)
    cells -= low
    span = cells.max(axis=0) + 1
    if float(span[0]) * float(span[1]) * float(span[2]) < 2.0**62:
        keys = (cells[:, 0] * span[1] + cells[:, 1]) * span[2] + cells[:, 2]
        _, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
    else:  # pragma: no cover - a cloud kilometres across
        _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    size = len(counts)
    centre = np.empty((size, 3))
    seen_from = np.empty((size, 3))
    for axis in range(3):
        centre[:, axis] = np.bincount(inverse, weights=points[:, axis], minlength=size)
        seen_from[:, axis] = np.bincount(inverse, weights=views[:, axis], minlength=size)
    centre /= counts[:, None]
    seen_from /= counts[:, None]
    return centre, seen_from


def _normals(
    points: NDArray[np.float64], views: NDArray[np.float64], tree: Any, radius: float
) -> tuple[NDArray[np.float64], NDArray[np.bool_]]:
    """Each point's surface normal, pointing at the camera that saw it, and which have one."""
    import numpy as np

    # Each point's neighbours are its own answer, so scipy's threads may share
    # the points out (since 2026-09-29): the same neighbours, sooner.
    distance, index = tree.query(
        points,
        k=min(NORMAL_NEIGHBOURS, len(points)),
        workers=min(SETTLE_THREADS, os.cpu_count() or 1) if len(points) >= 512 else 1,
    )
    distance = distance.reshape(len(points), -1)
    index = index.reshape(len(points), -1)
    inside = np.isfinite(distance) & (distance <= radius)
    index = np.where(inside, index, 0)
    weight = inside.astype(np.float64)
    count = weight.sum(axis=1)
    around = points[index]
    mean = (around * weight[..., None]).sum(axis=1) / np.maximum(count, 1.0)[:, None]
    centred = (around - mean[:, None, :]) * weight[..., None]
    covariance = np.einsum("nki,nkj->nij", centred, centred) / np.maximum(count, 1.0)[:, None, None]
    _, vectors = np.linalg.eigh(covariance)
    normal = np.ascontiguousarray(vectors[:, :, 0])
    facing = np.einsum("ni,ni->n", normal, views - points) < 0.0
    normal[facing] *= -1.0
    usable = (count >= MIN_NORMAL_NEIGHBOURS) & np.isfinite(normal).all(axis=1)
    return normal, usable


def _fpfh(
    points: NDArray[np.float64], normals: NDArray[np.float64], tree: Any, radius: float
) -> tuple[NDArray[np.float64], NDArray[np.bool_]]:
    """Fast Point Feature Histograms (Rusu et al. 2009), vectorised over point pairs.

    The pair feature follows the published construction exactly as PCL and
    Open3D implement it - the Darboux frame is anchored at whichever end's
    normal is more nearly perpendicular to the line between them - which makes
    it a function of the UNORDERED pair, so each pair is computed once and
    counted at both ends. Weights are the inverse squared distance, as in both
    of those implementations.
    """
    import numpy as np
    from scipy.sparse import coo_matrix

    size = len(points)
    pairs = tree.query_pairs(radius, output_type="ndarray")
    first = pairs[:, 0].astype(np.int64)
    second = pairs[:, 1].astype(np.int64)
    offset = points[second] - points[first]
    length = np.linalg.norm(offset, axis=1)
    keep = length > 0.0
    first, second, offset, length = first[keep], second[keep], offset[keep], length[keep]
    direction = offset / length[:, None]
    n1, n2 = normals[first], normals[second]
    angle1 = np.einsum("ni,ni->n", n1, direction)
    angle2 = np.einsum("ni,ni->n", n2, direction)
    swap = np.abs(angle1) < np.abs(angle2)
    source = np.where(swap[:, None], n2, n1)
    target = np.where(swap[:, None], n1, n2)
    along = np.where(swap[:, None], -direction, direction)
    f3 = np.where(swap, -angle2, angle1)
    v = np.cross(along, source)
    v_norm = np.linalg.norm(v, axis=1)
    defined = v_norm > 1e-12
    v = v / np.maximum(v_norm, 1e-12)[:, None]
    w = np.cross(source, v)
    f2 = np.einsum("ni,ni->n", v, target)
    f1 = np.arctan2(np.einsum("ni,ni->n", w, target), np.einsum("ni,ni->n", source, target))
    first, second, length = first[defined], second[defined], length[defined]
    bins = FPFH_BINS
    b1 = np.clip(np.floor(bins * (f1[defined] + math.pi) / (2.0 * math.pi)), 0, bins - 1)
    b2 = np.clip(np.floor(bins * (f2[defined] + 1.0) * 0.5), 0, bins - 1) + bins
    b3 = np.clip(np.floor(bins * (f3[defined] + 1.0) * 0.5), 0, bins - 1) + 2 * bins
    ends = np.concatenate([first, second])
    neighbours = np.bincount(ends, minlength=size).astype(np.float64)
    spfh = np.zeros(size * 3 * bins)
    for column in (b1, b2, b3):
        flat = ends * (3 * bins) + np.concatenate([column, column]).astype(np.int64)
        spfh += np.bincount(flat, minlength=size * 3 * bins)
    simple = spfh.reshape(size, 3 * bins) * (100.0 / np.maximum(neighbours, 1.0))[:, None]
    weight = 1.0 / (length * length)
    spread = coo_matrix(
        (np.concatenate([weight, weight]), (ends, np.concatenate([second, first]))),
        shape=(size, size),
    ).tocsr()
    summed = np.asarray(spread @ simple)
    for block in range(3):
        part = summed[:, block * bins : (block + 1) * bins]
        total = part.sum(axis=1)
        scale = np.where(total > 0.0, 100.0 / np.where(total > 0.0, total, 1.0), 0.0)
        summed[:, block * bins : (block + 1) * bins] = part * scale[:, None]
    descriptors: NDArray[np.float64] = summed + simple
    return descriptors, neighbours >= MIN_FEATURE_NEIGHBOURS


def feature_cloud(
    points: NDArray[np.float64], views: NDArray[np.float64], *, voxel: float = VOXEL_SIZE
) -> FeatureCloud:
    """Grid, normals and descriptors for ``points``, seen from ``views`` (one per point)."""
    import numpy as np
    from scipy.spatial import cKDTree

    started = time.perf_counter()
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    views = np.asarray(views, dtype=np.float64).reshape(-1, 3)
    if len(points) != len(views):
        raise FeatureSearchNotAllowed(
            f"{len(points)} points and {len(views)} viewpoints do not pair up"
        )
    points_in = len(points)
    if points_in == 0:
        empty = np.zeros((0, 3))
        return FeatureCloud(
            empty,
            empty,
            np.zeros((0, 3 * FPFH_BINS)),
            np.zeros(0, dtype=bool),
            cKDTree(np.zeros((1, 3))),
            0,
            0,
            time.perf_counter() - started,
        )
    centres, seen_from = _voxel_grid(points, views, voxel)
    cells = len(centres)
    normals, usable = _normals(centres, seen_from, cKDTree(centres), NORMAL_RADIUS_VOXELS * voxel)
    centres, normals = centres[usable], normals[usable]
    tree = cKDTree(centres if len(centres) else np.zeros((1, 3)))
    if len(centres):
        descriptors, describable = _fpfh(centres, normals, tree, FEATURE_RADIUS_VOXELS * voxel)
    else:
        descriptors, describable = np.zeros((0, 3 * FPFH_BINS)), np.zeros(0, dtype=bool)
    return FeatureCloud(
        points=centres,
        normals=normals,
        descriptors=descriptors,
        describable=describable,
        tree=tree,
        points_in=points_in,
        cells=cells,
        seconds=time.perf_counter() - started,
    )


def view_cloud(
    clouds: Sequence[Sequence[Point]],
    poses: Sequence[Rigid],
    *,
    budget: int = MODEL_POINT_BUDGET,
    voxel: float = VOXEL_SIZE,
    with_free_space: bool = False,
) -> FeatureCloud:
    """:func:`feature_cloud` of frames placed by their poses, seen from their cameras.

    For the accepted model (world poses) and for a held segment (its own chained
    poses, anchor at the identity) alike. ``with_free_space`` also keeps what
    the cameras saw through (:func:`free_space`), which only the model needs.
    """
    started = time.perf_counter()
    points, views = _placed_views(clouds, poses, budget)
    cloud = feature_cloud(points, views, voxel=voxel)
    if not with_free_space:
        return cloud
    return replace(
        cloud,
        free_space=free_space(clouds, poses, voxel=voxel),
        seconds=time.perf_counter() - started,
    )


@dataclass(frozen=True, slots=True)
class Placement:
    """One settled placement of the segment on the model, and how well it lands there."""

    #: Segment-local coordinates into the model's frame.
    transform: Rigid
    origin: str
    #: The score placements are ranked by, lower better: the mean over every
    #: segment voxel point of its squared distance to the model's surface,
    #: capped at the coverage tolerance squared - which is also what a point
    #: off the surface, too far from it or facing the wrong way costs. The
    #: truncated quadratic (MSAC) loss; see :func:`_measure`.
    misfit: float
    #: Fraction of the segment's voxel points on the model's surface here.
    coverage: float
    #: Root mean square point-to-plane distance over those points.
    residual: float
    #: Fraction of the segment's voxel points the model's own cameras saw
    #: through (:meth:`FreeSpace.contradicted`); zero without free space.
    contradicted: float
    #: Whether the last settling stage stopped because its step fell below
    #: :data:`SETTLE_STEP_RADIANS` / :data:`SETTLE_STEP_DISTANCE`.
    settled: bool
    #: Whether every settling step constrained all six directions of motion.
    constrained: bool
    iterations: int
    #: Correspondences supporting the hypothesis this came from, after refitting;
    #: ``None`` for a placement the caller offered.
    support: int | None

    def as_dict(self) -> dict[str, object]:
        return {
            "origin": self.origin,
            "misfit": self.misfit,
            "coverage": self.coverage,
            "residual": self.residual if math.isfinite(self.residual) else None,
            "contradicted": self.contradicted,
            "settled": self.settled,
            "constrained": self.constrained,
            "iterations": self.iterations,
            "support": self.support,
            "transform": self.transform.as_dict(),
        }


@dataclass(frozen=True, slots=True)
class FeatureSearch:
    """What one search found: settled placements, best first, and what it cost."""

    placements: tuple[Placement, ...]
    correspondences: int
    samples: int
    solved: int
    hypotheses: int
    clusters: int
    segment: dict[str, object]
    model: dict[str, object]
    seconds: dict[str, float] = field(default_factory=dict)

    def as_dict(self, *, placements: int = 8) -> dict[str, object]:
        return {
            "schema_version": SCHEMA_VERSION,
            "correspondences": self.correspondences,
            "samples_drawn": self.samples,
            "samples_solved": self.solved,
            "hypotheses_kept": self.hypotheses,
            "hypotheses_settled": self.clusters,
            "segment": self.segment,
            "model": self.model,
            "placements": [placement.as_dict() for placement in self.placements[:placements]],
            "placements_scored": len(self.placements),
            "seconds": {name: round(value, 4) for name, value in self.seconds.items()},
        }


def _kabsch(
    source: NDArray[np.float64],
    target: NDArray[np.float64],
    weights: NDArray[np.float64] | None = None,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Batched least-squares rigid fits: ``(m, k, 3)`` pairs -> rotations and translations."""
    import numpy as np

    if weights is None:
        weights = np.ones(source.shape[:2])
    total = np.maximum(weights.sum(axis=1, keepdims=True), 1e-12)
    share = weights / total
    source_mean = np.einsum("mk,mki->mi", share, source)
    target_mean = np.einsum("mk,mki->mi", share, target)
    covariance = np.einsum(
        "mk,mki,mkj->mij",
        share,
        source - source_mean[:, None, :],
        target - target_mean[:, None, :],
    )
    u, _, vt = np.linalg.svd(covariance)
    v = np.swapaxes(vt, 1, 2)
    sign = np.sign(np.linalg.det(v @ np.swapaxes(u, 1, 2)))
    sign = np.where(sign == 0.0, 1.0, sign)
    correction = np.ones((len(source), 3))
    correction[:, 2] = sign
    rotation = (v * correction[:, None, :]) @ np.swapaxes(u, 1, 2)
    translation = target_mean - np.einsum("mij,mj->mi", rotation, source_mean)
    return rotation, translation


def _correspondences(
    segment: FeatureCloud, model: FeatureCloud
) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
    """Mutual nearest neighbours in descriptor space, over describable points only."""
    import numpy as np
    from scipy.spatial import cKDTree

    left = np.flatnonzero(segment.describable)
    right = np.flatnonzero(model.describable)
    if len(left) < 3 or len(right) < 3:
        return np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64)
    # A query in 33 dimensions costs about 15 microseconds a point; scipy's own
    # threads share them out, and each point's answer is its own.
    threads = min(SETTLE_THREADS, os.cpu_count() or 1)
    _, found = cKDTree(model.descriptors[right]).query(
        segment.descriptors[left], k=1, workers=threads
    )
    _, returned = cKDTree(segment.descriptors[left]).query(
        model.descriptors[right], k=1, workers=threads
    )
    forward: NDArray[np.int64] = np.asarray(found, dtype=np.int64)
    backward: NDArray[np.int64] = np.asarray(returned, dtype=np.int64)
    mutual = backward[forward] == np.arange(len(left))
    return left[mutual], right[forward[mutual]]


_RansacBatch = tuple[
    "NDArray[np.float64]", "NDArray[np.float64]", "NDArray[np.int64]", "NDArray[np.int64]", int
]


def _ransac_batch(
    source: NDArray[np.float64],
    target: NDArray[np.float64],
    judge_source: NDArray[np.float64],
    judge_target: NDArray[np.float64],
    picks: NDArray[np.int64],
    order: NDArray[np.int64],
    shortest: float,
    inlier: float,
) -> _RansacBatch | None:
    """One batch of draws: the edge test, the fits, their support, the best kept.

    ``None`` when no draw in it passes the edge test.
    """
    import numpy as np

    ok = (picks[:, 0] != picks[:, 1]) & (picks[:, 0] != picks[:, 2]) & (picks[:, 1] != picks[:, 2])
    a = source[picks]
    b = target[picks]
    for i, j in ((0, 1), (0, 2), (1, 2)):
        left = np.linalg.norm(a[:, i] - a[:, j], axis=1)
        right = np.linalg.norm(b[:, i] - b[:, j], axis=1)
        ok &= left >= shortest
        ok &= np.minimum(left, right) >= EDGE_LENGTH_RATIO * np.maximum(left, right)
    area = np.linalg.norm(np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0]), axis=1)
    ok &= area >= 0.25 * shortest * shortest
    if not ok.any():
        return None
    a, b, order = a[ok], b[ok], order[ok]
    rotation, translation = _kabsch(a, b)
    support = np.concatenate(
        [
            _support(
                rotation[start : start + SUPPORT_CHUNK],
                translation[start : start + SUPPORT_CHUNK],
                judge_source,
                judge_target,
                inlier,
            )
            for start in range(0, len(rotation), SUPPORT_CHUNK)
        ]
    )
    best = np.lexsort((order, -support))[:HYPOTHESES_KEPT]
    return (
        rotation[best],
        translation[best],
        support[best].astype(np.int64),
        order[best],
        len(a),
    )


def _ransac(
    source: NDArray[np.float64],
    target: NDArray[np.float64],
    voxel: float,
    samples: int = RANSAC_SAMPLES,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.int64], int, int]:
    """Rigid hypotheses from three-correspondence samples, best supported first.

    Returns rotations, translations, support counts, samples drawn and samples
    solved. Deterministic: :data:`RANSAC_SEED`, and a stable order by support
    then by when the sample was drawn. ``samples`` is :data:`RANSAC_SAMPLES`
    live; an offline join (:mod:`scanner3d.pieces`) draws more.
    """
    import numpy as np

    count = len(source)
    empty = (np.zeros((0, 3, 3)), np.zeros((0, 3)), np.zeros(0, dtype=np.int64), 0, 0)
    if count < 3:
        return empty
    rng = np.random.default_rng(RANSAC_SEED)
    inlier = RANSAC_INLIER_VOXELS * voxel
    # Support is counted over at most SUPPORT_POINTS correspondences, an even
    # stride through them, so a large correspondence set costs a bounded amount.
    if count > SUPPORT_POINTS:
        judged = (np.arange(SUPPORT_POINTS) * (count / SUPPORT_POINTS)).astype(np.int64)
        judge_source, judge_target = source[judged], target[judged]
    else:
        judge_source, judge_target = source, target
    shortest = MIN_EDGE_VOXELS * voxel
    # Every batch's draws first, in order, from the one generator - the same
    # calls in the same order as drawing each just before it is used - then
    # the batches themselves, which share nothing, on the batch threads when
    # there are some (since 2026-09-29), collected back in order.
    batches: list[tuple[NDArray[np.int64], NDArray[np.int64]]] = []
    drawn = 0
    while drawn < samples:
        size = min(RANSAC_BATCH, samples - drawn)
        batches.append((rng.integers(0, count, size=(size, 3)), np.arange(drawn, drawn + size)))
        drawn += size
    pool = batch_pool()

    def run(picks: NDArray[np.int64], order: NDArray[np.int64]) -> _RansacBatch | None:
        return _ransac_batch(
            source, target, judge_source, judge_target, picks, order, shortest, inlier
        )

    results = (
        [future.result() for future in [pool.submit(run, *batch) for batch in batches]]
        if pool is not None
        else [run(*batch) for batch in batches]
    )
    kept_rotation: list[NDArray[np.float64]] = []
    kept_translation: list[NDArray[np.float64]] = []
    kept_support: list[NDArray[np.int64]] = []
    kept_order: list[NDArray[np.int64]] = []
    solved = 0
    for result in results:
        if result is None:
            continue
        batch_rotation, batch_translation, batch_support, batch_order, batch_solved = result
        solved += batch_solved
        kept_rotation.append(batch_rotation)
        kept_translation.append(batch_translation)
        kept_support.append(batch_support)
        kept_order.append(batch_order)
    if not kept_rotation:
        return (empty[0], empty[1], empty[2], drawn, solved)
    rotation = np.concatenate(kept_rotation)
    translation = np.concatenate(kept_translation)
    support = np.concatenate(kept_support)
    order = np.concatenate(kept_order)
    best = np.lexsort((order, -support))[:HYPOTHESES_KEPT]
    return rotation[best], translation[best], support[best], drawn, solved


def _support(
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    source: NDArray[np.float64],
    target: NDArray[np.float64],
    inlier: float,
) -> NDArray[np.int64]:
    """How many correspondences each hypothesis carries within ``inlier``."""
    import numpy as np

    moved = np.einsum("mij,kj->mki", rotation, source) + translation[:, None, :]
    counts: NDArray[np.int64] = (
        (np.linalg.norm(moved - target[None], axis=2) <= inlier).sum(axis=1).astype(np.int64)
    )
    return counts


def _refit(
    source: NDArray[np.float64],
    target: NDArray[np.float64],
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    voxel: float,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.int64]]:
    """Every hypothesis refitted on the correspondences it supports, together."""
    import numpy as np

    inlier = RANSAC_INLIER_VOXELS * voxel
    for _ in range(REFIT_ROUNDS):
        moved = np.einsum("mij,kj->mki", rotation, source) + translation[:, None, :]
        within = np.linalg.norm(moved - target[None], axis=2) <= inlier
        enough = within.sum(axis=1) >= 3
        if not enough.any():
            break
        stack = len(rotation)
        fitted_rotation, fitted_translation = _kabsch(
            np.broadcast_to(source, (stack, *source.shape)),
            np.broadcast_to(target, (stack, *target.shape)),
            within.astype(np.float64),
        )
        rotation = np.where(enough[:, None, None], fitted_rotation, rotation)
        translation = np.where(enough[:, None], fitted_translation, translation)
    moved = np.einsum("mij,kj->mki", rotation, source) + translation[:, None, :]
    support = (np.linalg.norm(moved - target[None], axis=2) <= inlier).sum(axis=1)
    return rotation, translation, support.astype(np.int64)


#: Hypotheses refitted together on one thread; see :func:`_refit_all`.
REFIT_CHUNK: Final = 64


def _refit_all(
    source: NDArray[np.float64],
    target: NDArray[np.float64],
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    voxel: float,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.int64]]:
    """:func:`_refit`, in chunks of :data:`REFIT_CHUNK` hypotheses on the batch threads.

    Every hypothesis is refitted on its own inliers by its own arithmetic -
    nothing in :func:`_refit` mixes one with another - and a chunk that stops
    early because none of ITS hypotheses has three inliers stops where the
    whole set would have left those hypotheses anyway, since a hypothesis
    without them is never moved. So the chunks, put back together in order,
    are what one call returns: measured so on the replays' own searches at
    chunks of 1, 7, 64 and 100 (since 2026-09-29).
    """
    import numpy as np

    pool = batch_pool()
    if pool is None or len(rotation) <= REFIT_CHUNK:
        return _refit(source, target, rotation, translation, voxel)
    parts = [
        pool.submit(
            _refit,
            source,
            target,
            rotation[start : start + REFIT_CHUNK],
            translation[start : start + REFIT_CHUNK],
            voxel,
        )
        for start in range(0, len(rotation), REFIT_CHUNK)
    ]
    done = [part.result() for part in parts]
    return (
        np.concatenate([part[0] for part in done]),
        np.concatenate([part[1] for part in done]),
        np.concatenate([part[2] for part in done]),
    )


def _angle(rotation: NDArray[np.float64]) -> float:
    """Rotation magnitude in radians, the same atan2 form :class:`Rigid` uses."""
    np = _np()

    skew = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    return math.atan2(float(np.linalg.norm(skew)) / 2.0, (float(np.trace(rotation)) - 1.0) / 2.0)


def _fitness(
    points: NDArray[np.float64],
    model: FeatureCloud,
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    voxel: float,
) -> NDArray[np.float64]:
    """Per hypothesis, the share of ``points`` within :data:`RANSAC_INLIER_VOXELS` cells."""
    import numpy as np

    reach = RANSAC_INLIER_VOXELS * voxel
    shares = np.empty(len(rotation))
    if not len(rotation):
        return shares
    if not len(points):
        shares[:] = 0.0
        return shares
    # Every hypothesis's points moved exactly as before, one product each, then
    # asked about in one query: a KD-tree answers each point on its own, so the
    # distances are the ones the per-hypothesis queries returned - and one large
    # query is what scipy's own threads can share (since 2026-09-29).
    moved = np.concatenate(
        [points @ rotation[index].T + translation[index] for index in range(len(rotation))]
    )
    distance, _ = model.tree.query(
        moved, k=1, distance_upper_bound=reach, workers=_query_workers(len(moved))
    )
    found = np.isfinite(distance).reshape(len(rotation), len(points))
    for index in range(len(rotation)):
        shares[index] = float(found[index].mean())
    return shares


def _near(
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    other_rotation: NDArray[np.float64],
    other_translation: NDArray[np.float64],
    centre: NDArray[np.float64],
    voxel: float,
) -> bool:
    """Whether two placements are one cluster (:data:`CLUSTER_DEGREES`, ...)."""
    np = _np()

    if _angle(rotation @ other_rotation.T) > math.radians(CLUSTER_DEGREES):
        return False
    shift = (rotation @ centre + translation) - (other_rotation @ centre + other_translation)
    return float(np.linalg.norm(shift)) <= CLUSTER_DISTANCE_VOXELS * voxel


def _even_subset(points: NDArray[np.float64], limit: int) -> NDArray[np.float64]:
    """At most ``limit`` of ``points``, an even stride through them."""
    np = _np()

    if len(points) <= limit:
        return points
    subset: FloatArray = points[(np.arange(limit) * (len(points) / limit)).astype(np.int64)]
    return subset


def _median(values: NDArray[np.float64]) -> float:
    """``float(np.median(values))`` for a 1-D array, by numpy's own steps.

    The same partition (numpy also partitions the last element, to find a NaN),
    and the mean of the one or two middle values - ``(a + b) / 2``, which is
    what numpy's mean of two numbers is - without the wrappers around them.
    """
    np = _np()

    size = len(values)
    half = size // 2
    if size % 2:
        part = np.partition(values, [half, -1])
        middle = float(part[half])
    else:
        part = np.partition(values, [half - 1, half, -1])
        middle = float((part[half - 1] + part[half]) / 2)
    return math.nan if size and math.isnan(float(part[-1])) else middle


def _nearest_rotation(matrix: NDArray[np.float64]) -> NDArray[np.float64]:
    """The rotation nearest ``matrix`` (polar decomposition), so round-off never accumulates."""
    np = _np()

    u, _, vt = np.linalg.svd(matrix)
    rotation: FloatArray = u @ vt
    # Only the sign of the determinant is read, and ``u`` and ``vt`` are
    # orthogonal, so it is +1 or -1 to within 1e-15 whichever way it is
    # computed: the cofactor expansion reads the same sign as LAPACK's LU.
    r = rotation
    determinant = (
        r[0, 0] * (r[1, 1] * r[2, 2] - r[1, 2] * r[2, 1])
        - r[0, 1] * (r[1, 0] * r[2, 2] - r[1, 2] * r[2, 0])
        + r[0, 2] * (r[1, 0] * r[2, 1] - r[1, 1] * r[2, 0])
    )
    if determinant < 0.0:
        u[:, 2] *= -1.0
        rotation = u @ vt
    return rotation


def _settle(
    points: NDArray[np.float64],
    model: FeatureCloud,
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    voxel: float,
) -> tuple[NDArray[np.float64], NDArray[np.float64], int, bool, bool]:
    """Point-to-plane on the voxel clouds from one start: where that start's basin is.

    Huber-weighted, over :data:`SETTLE_STAGES`. Each step is linearised about
    the centroid of the points it matched, with the rotation measured in
    lengths of their own spread, so the six unknowns are in comparable units
    and the conditioning test means what it says: a segment's own frame sits
    at the camera, a quarter of a metre from the object, and a rotation about
    THAT point is mostly translation. Returns the placement, the iterations
    spent, whether the last stage settled, and whether every step constrained
    all six directions. A start with too little surface under it to solve from
    is returned where it was, unsettled.
    """
    import numpy as np

    iterations = 0
    settled = False
    for gate_cells, ceiling in SETTLE_STAGES:
        gate = gate_cells * voxel
        settled = False
        for _ in range(ceiling):
            iterations += 1
            moved = points @ rotation.T + translation
            distance, index = model.tree.query(moved, k=1, distance_upper_bound=gate)
            matched = np.isfinite(distance)
            if int(matched.sum()) < SETTLE_MIN_MATCHES:
                return rotation, translation, iterations, False, True
            here = moved[matched]
            near = index[matched]
            normal = model.normals[near]
            residual = np.einsum("ni,ni->n", here - model.points[near], normal)
            magnitude = np.abs(residual)
            spread = max(NOISE_FLOOR, 1.4826 * _median(magnitude))
            weight = 1.0 / np.maximum(1.0, magnitude / (1.5 * spread))
            count = len(here)
            # here.mean(axis=0), and np.mean below: numpy's own sum, then the
            # division by the count - without the wrapper around them.
            pivot = np.add.reduce(here, axis=0) / count
            arm = here - pivot
            length = max(
                float(np.sqrt(np.add.reduce(np.einsum("ni,ni->n", arm, arm)) / count)), voxel
            )
            # np.hstack([np.cross(arm, normal) / length, normal]), filled in
            # place: numpy's cross is these products and differences, one
            # rounding each, and the array is the same C-ordered (n, 6).
            jacobian = np.empty((count, 6))
            jacobian[:, 0] = (arm[:, 1] * normal[:, 2] - arm[:, 2] * normal[:, 1]) / length
            jacobian[:, 1] = (arm[:, 2] * normal[:, 0] - arm[:, 0] * normal[:, 2]) / length
            jacobian[:, 2] = (arm[:, 0] * normal[:, 1] - arm[:, 1] * normal[:, 0]) / length
            jacobian[:, 3:] = normal
            system = jacobian.T @ (jacobian * weight[:, None])
            values = np.linalg.eigvalsh(system)
            if values[0] <= SETTLE_CONDITION * max(float(values[-1]), 1e-300):
                return rotation, translation, iterations, False, False
            step = np.linalg.solve(system, -(jacobian.T @ (residual * weight)))
            spin, shift = step[:3] / length, step[3:]
            # np.linalg.norm of a vector is sqrt(x.dot(x)); the same two calls.
            angle = float(np.sqrt(spin.dot(spin)))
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
            # p' = turn (p - pivot) + pivot + shift, for p = rotation x + translation.
            rotation = _nearest_rotation(turn @ rotation)
            translation = turn @ (translation - pivot) + pivot + shift
            if angle < SETTLE_STEP_RADIANS and float(np.sqrt(shift.dot(shift))) < (
                SETTLE_STEP_DISTANCE
            ):
                settled = True
                break
    return rotation, translation, iterations, settled, True


def _measure(
    segment: FeatureCloud,
    model: FeatureCloud,
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    voxel: float,
) -> tuple[float, float, float, float]:
    """How well the segment lands on the model here: misfit, coverage, rms, contradicted.

    A segment point is ON the surface when its nearest model point is within
    :data:`COVERAGE_POINT_VOXELS` cells, it lies within the coverage tolerance
    of that point's tangent plane, and the two surfaces face the same way.
    Coverage is the share of points on it. A point OFF it is CONTRADICTED when
    the model's own cameras saw through where it would be
    (:meth:`FreeSpace.contradicted`). The misfit averages, over the WHOLE
    segment, each point's squared distance to the tangent plane when it is on
    the surface, the tolerance squared when it is off it - the truncated
    quadratic (MSAC) score of Torr and Zisserman (2000) - and
    :data:`CONTRADICTION_WEIGHT` times that when the model contradicts it.

    Why not coverage alone: coverage counts points, and on a view that is
    mostly large flat faces most points land on the model whichever way round
    it is. Measured on the synthetic 92 x 82 base with three blocks, seen with
    95% overlap, the right placement covered 0.933 of the segment and the
    object turned half round 0.874 - 1.07x - while the points it covered sat
    0.80 from the surface against the right placement's 0.28; the squared
    distance keeps both facts and separated them 3.1x. A placement that covers
    less at a tighter fit - the 2026-08-28 failure - still pays the full
    tolerance for every point it leaves off.

    Why the free-space term: on a genuine scan in pieces the right placement
    leaves the NEW side uncovered, because the model never saw it, and on an
    object nearly the same turned half round the wrong placement lays that
    side onto the old one and covers MORE. Measured on the synthetic object
    turned 90 degrees and seen from a new side (30-55% true overlap), every
    surface measure preferred the half turn - misfit 1.19 against 1.48,
    refined residual 0.29 against 0.54 - and without this term two searches
    in a row accepted it. The half turn puts 1.1-3.6% of the segment where
    the model's cameras saw through to the base behind; the truth 0.0%.
    """
    import numpy as np

    tolerance = COVERAGE_TOLERANCE_MULTIPLE * NOISE_FLOOR
    ceiling = tolerance * tolerance
    if segment.size == 0 or model.size == 0:
        return ceiling, 0.0, math.inf, 0.0
    moved = segment.points @ rotation.T + translation
    distance, index = model.tree.query(
        moved, k=1, distance_upper_bound=COVERAGE_POINT_VOXELS * voxel
    )
    matched = np.isfinite(distance)
    on = np.zeros(segment.size, dtype=bool)
    gap = np.zeros(segment.size)
    if matched.any():
        near = index[matched]
        normal = model.normals[near]
        gap[matched] = np.abs(np.einsum("ni,ni->n", moved[matched] - model.points[near], normal))
        facing = (
            np.einsum("ni,ni->n", segment.normals[matched] @ rotation.T, normal) >= NORMAL_AGREEMENT
        )
        on[matched] = (gap[matched] <= tolerance) & facing
    covered = int(on.sum())
    contradicted = 0
    if model.free_space is not None and covered < segment.size:
        contradicted = int(model.free_space.contradicted(moved[~on]).sum())
    squared = float(np.sum(gap[on] ** 2))
    missed = segment.size - covered - contradicted
    misfit = (
        squared + missed * ceiling + contradicted * CONTRADICTION_WEIGHT * ceiling
    ) / segment.size
    residual = math.sqrt(squared / covered) if covered else math.inf
    return misfit, covered / segment.size, residual, contradicted / segment.size


def misfit(
    segment: FeatureCloud, model: FeatureCloud, transform: Rigid, *, voxel: float = VOXEL_SIZE
) -> float:
    """The search's misfit (:attr:`Placement.misfit`) of a placement exactly where it stands.

    Unsettled, so a placement found some other way - the tracker's own, say -
    can be compared with :func:`search`'s on one measure without the comparison
    moving it first.
    """
    import numpy as np

    rotation = _rotation_to_matrix(transform.rotation)
    translation = np.asarray(transform.translation, dtype=np.float64)
    return _measure(segment, model, rotation, translation, voxel)[0]


def _rigid(rotation: NDArray[np.float64], translation: NDArray[np.float64]) -> Rigid:
    matrix = _nearest_rotation(rotation)
    return Rigid.of(
        (
            (float(matrix[0, 0]), float(matrix[0, 1]), float(matrix[0, 2])),
            (float(matrix[1, 0]), float(matrix[1, 1]), float(matrix[1, 2])),
            (float(matrix[2, 0]), float(matrix[2, 1]), float(matrix[2, 2])),
        ),
        (float(translation[0]), float(translation[1]), float(translation[2])),
    )


_Start = tuple["NDArray[np.float64]", "NDArray[np.float64]", str, int | None]
_Settled = tuple[
    tuple["NDArray[np.float64]", "NDArray[np.float64]", int, bool, bool],
    tuple[float, float, float, float],
]


def _settled(
    points: NDArray[np.float64],
    segment: FeatureCloud,
    model: FeatureCloud,
    rotation: NDArray[np.float64],
    translation: NDArray[np.float64],
    voxel: float,
) -> _Settled:
    """One start settled and measured: everything the loop records for it but the order."""
    if model.size and len(points):
        end = _settle(points, model, rotation, translation, voxel)
    else:
        end = (rotation, translation, 0, False, False)
    return end, _measure(segment, model, end[0], end[1], voxel)


def _settle_all(
    segment: FeatureCloud,
    model: FeatureCloud,
    starts: Sequence[_Start],
    feature_starts: int,
    voxel: float,
    settle_points: NDArray[np.float64],
    pool: ThreadPoolExecutor | None,
    early: Sequence[Future[_Settled]] = (),
) -> tuple[list[Placement], int]:
    """Settle the starts :func:`search` keeps, in its order: the placements and the clusters.

    The first ``feature_starts`` are feature hypotheses, best fitness first:
    each is skipped when it is near a start already settled or near where one
    settled (:func:`_near`), until :data:`FEATURE_CANDIDATES` have been; the
    rest are the caller's priors, every one settled. That loop runs here in
    order on the calling thread, deciding and recording exactly as it always
    has. Since 2026-09-29 the SETTLING it asks for may already have been done:
    on :data:`SETTLE_THREADS` threads, every prior, and the next feature starts
    the loop is likely to reach - those not near anything settled or already
    being settled, never more than it can still use. A start is settled the
    same way whichever thread does it, so the loop only ever collects the
    answer it would have computed; a guess the loop does not reach is thrown
    away unread, and a start it reaches that was not guessed is settled there
    and then. Nothing but the time taken depends on the threads.
    """
    import numpy as np

    centre = segment.points.mean(axis=0) if segment.size else np.zeros(3)
    placements: list[Placement] = []
    visited: list[tuple[NDArray[np.float64], NDArray[np.float64]]] = []
    clusters = 0
    ahead: dict[int, Future[_Settled]] = {}
    scanned = 0

    def work(position: int) -> _Settled:
        rotation, translation = starts[position][0], starts[position][1]
        if position in ahead:
            return ahead.pop(position).result()
        if position in priors:
            return priors.pop(position).result()
        return _settled(settle_points, segment, model, rotation, translation, voxel)

    def near_any(
        position: int, others: Sequence[tuple[NDArray[np.float64], NDArray[np.float64]]]
    ) -> bool:
        rotation, translation = starts[position][0], starts[position][1]
        return any(
            _near(rotation, translation, seen_r, seen_t, centre, voxel) for seen_r, seen_t in others
        )

    def guess(after: int) -> None:
        """Start settling the feature starts the loop will probably reach next."""
        nonlocal scanned
        if pool is None:
            return
        scanned = max(scanned, after)
        while (
            scanned < feature_starts
            and len(ahead) < SETTLE_AHEAD
            and clusters + len(ahead) < FEATURE_CANDIDATES
        ):
            position = scanned
            scanned += 1
            pending = [(starts[q][0], starts[q][1]) for q in ahead]
            if near_any(position, visited) or near_any(position, pending):
                continue
            ahead[position] = pool.submit(
                _settled,
                settle_points,
                segment,
                model,
                starts[position][0],
                starts[position][1],
                voxel,
            )

    # The priors' settling, started by the caller before the features were
    # found; the starts after the feature hypotheses, in order.
    priors: dict[int, Future[_Settled]] = {
        feature_starts + offset: future for offset, future in enumerate(early)
    }
    guess(0)
    for position, (rotation_start, translation_start, origin, support_count) in enumerate(starts):
        if position < feature_starts:
            if clusters >= FEATURE_CANDIDATES or near_any(position, visited):
                continue
            clusters += 1
        (rotation_end, translation_end, iterations, settled, constrained), measured = work(position)
        visited.append((rotation_start, translation_start))
        visited.append((rotation_end, translation_end))
        if position < feature_starts:
            guess(position + 1)
        misfit, covered, residual, contradicted = measured
        try:
            transform = _rigid(rotation_end, translation_end)
        except ScannerError:
            continue
        placements.append(
            Placement(
                transform=transform,
                origin=origin,
                misfit=misfit,
                coverage=covered,
                residual=residual,
                contradicted=contradicted,
                settled=settled,
                constrained=constrained,
                iterations=iterations,
                support=support_count,
            )
        )
    for unread in (*ahead.values(), *priors.values()):
        unread.cancel()
    return placements, clusters


def search(
    segment: FeatureCloud,
    model: FeatureCloud,
    *,
    priors: Sequence[tuple[Rigid, str]] = (),
    voxel: float = VOXEL_SIZE,
    ransac_samples: int = RANSAC_SAMPLES,
) -> FeatureSearch:
    """Every distinct placement the local shape suggests, settled and scored.

    ``priors`` are complete placements the caller already has - the
    principal-frame candidates, for a segment that is the whole object picked
    up - settled and scored exactly as the feature hypotheses are, so the
    ranking is over everything on one measurement. Never raises for ordinary
    data: a segment or model with too little describable surface simply
    contributes no feature hypotheses, and the priors are still scored.
    """
    import numpy as np

    started = time.perf_counter()
    seconds: dict[str, float] = {}
    starts: list[tuple[NDArray[np.float64], NDArray[np.float64], str, int | None]] = []
    correspondences = samples = solved = hypotheses = clusters = 0
    # The priors are settled whatever the features find, so their settling
    # starts now, on the settling threads, while the correspondences, RANSAC
    # and the ranking below run here (see _settle_all).
    prior_starts: list[_Start] = [
        (
            _rotation_to_matrix(prior.rotation),
            np.asarray(prior.translation, dtype=np.float64),
            origin,
            None,
        )
        for prior, origin in priors
    ]
    settle_points = _even_subset(segment.points, SETTLE_POINTS)
    pool = _settle_pool()
    early: list[Future[_Settled]] = (
        [
            pool.submit(_settled, settle_points, segment, model, rotation, translation, voxel)
            for rotation, translation, _, _ in prior_starts
        ]
        if pool is not None
        else []
    )
    if (
        segment.size >= MIN_FEATURE_POINTS
        and model.size >= MIN_FEATURE_POINTS
        and int(segment.describable.sum()) >= 3
        and int(model.describable.sum()) >= 3
    ):
        left, right = _correspondences(segment, model)
        correspondences = len(left)
        seconds["correspondences"] = time.perf_counter() - started
        if correspondences >= 3:
            mark = time.perf_counter()
            source = segment.points[left]
            target = model.points[right]
            rotation, translation, support, samples, solved = _ransac(
                source, target, voxel, ransac_samples
            )
            seconds["ransac"] = time.perf_counter() - mark
            hypotheses = len(support)
            if hypotheses:
                mark = time.perf_counter()
                rotation, translation, support = _refit_all(
                    source, target, rotation, translation, voxel
                )
                fitness = _fitness(
                    _even_subset(segment.points, FITNESS_POINTS),
                    model,
                    rotation,
                    translation,
                    voxel,
                )
                order = np.lexsort((np.arange(len(fitness)), -fitness))
                starts.extend(
                    (rotation[index], translation[index], FEATURE_ORIGIN, int(support[index]))
                    for index in order
                )
                seconds["refit_and_rank"] = time.perf_counter() - mark
    feature_starts = len(starts)
    starts.extend(prior_starts)

    # Feature hypotheses best fitness first, skipping any that is a spelling of
    # one already settled - near its start or near where it settled - until
    # FEATURE_CANDIDATES have been; then every prior, whatever it is near.
    mark = time.perf_counter()
    placements, clusters = _settle_all(
        segment, model, starts, feature_starts, voxel, settle_points, pool, early
    )
    seconds["settle_and_score"] = time.perf_counter() - mark
    # Smallest misfit first; more coverage breaks a tie, and then the order the
    # starts were offered in - a stable sort, so the ranking is repeatable.
    placements.sort(key=lambda placement: (placement.misfit, -placement.coverage))
    seconds["total"] = time.perf_counter() - started
    return FeatureSearch(
        placements=tuple(placements),
        correspondences=correspondences,
        samples=samples,
        solved=solved,
        hypotheses=hypotheses,
        clusters=clusters,
        segment=segment.as_dict(),
        model=model.as_dict(),
        seconds=seconds,
    )
