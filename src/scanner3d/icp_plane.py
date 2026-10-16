"""Point-to-plane ICP: align onto the target's surface, not its samples.

Why this exists
----------------
:func:`scanner3d.registration.icp` is POINT-TO-POINT, and its own inherent
limitations say so plainly: "point-to-point matching has no notion of
surface: it minimises distance between nearest samples." That is not a minor
caveat on this scanner's object. A 1/18 truck bed is mostly large flat
panels, and sliding two overlapping flat patches TANGENTIALLY - along the
panel, not off it - barely moves any point's nearest neighbour, so the
point-to-point residual barely notices. A rotation moves distant points
tangentially. The result is a fit that systematically UNDER-rotates, because
the residual it minimises is nearly blind to the one motion a rotation
mostly is.

Measured on the user's real two-lap capture, chained point-to-point ICP:

    step size 7.8 deg/frame -> 65 deg of drift per lap
    step size 3.9 deg/frame -> 23 deg of drift per lap

- each pairwise fit recovering only about 82% of the true rotation. That
under-rotation, compounded around a loop, is exactly the 124-degree error
:mod:`scanner3d.posegraph` exists to repair after the fact. This module is
the other half: fix the bias at its source instead of only redistributing it
once it has already accumulated.

The fix, and why it works
--------------------------
Point-to-plane ICP minimises distance along the TARGET SURFACE's normal
instead of to the nearest sample: for a matched pair ``(p, q)`` with target
normal ``n``, the residual is ``n . (p - q)`` rather than ``|p - q|``.
Sliding a point along its own tangent plane changes this residual by (to
first order) nothing, because the displacement is perpendicular to ``n`` -
so a candidate transform that under-rotates a flat panel is no longer
mistaken for a good fit. Genuinely constrained directions - motion that
actually pushes a point off the surface it is supposed to lie on - are
weighted properly instead of drowned out by the tangential blind spot. This
is the standard remedy for exactly this geometry (Chen & Medioni 1992, Low
2004) and it typically needs far fewer iterations to settle, for the same
reason: the objective it climbs down is shaped like the actual constraint
instead of a proxy for it.

What this does NOT do
----------------------
It is not a full generalised-ICP or a surfel matcher; it uses one normal per
target point from a single PCA pass over a fixed-size local neighbourhood,
computed once per call, not adapted per iteration or per correspondence
quality.

It solves a LINEARISED system every iteration - the rotation update is a
small-angle approximation (Rodrigues about a rotation VECTOR, not a search
over SO(3)) composed onto the current estimate - unlike point-to-point's
closed-form Horn solve, which refits from scratch every iteration and can
therefore take a large first step. Point-to-plane needs a reasonably close
``initial`` guess for the same reason any Gauss-Newton method does: a step
that is not small breaks the linearisation it is built on. It is not a
substitute for a coarse starting point - see
:mod:`scanner3d.multiview` for that - only a better refinement once one is
available.

Normals from local PCA are UNORIENTED: the eigenvector of the smallest
covariance eigenvalue names a LINE, not a direction, and its sign is an
arbitrary accident of the eigensolver, unrelated to which side of the
surface anything is on. This module never tries to make the signs
consistent, because point-to-plane's objective is ``(n . (p - q))**2`` -
already squared - and squaring a quantity is exactly invariant to negating
one of its factors: flipping every ``n`` in a pair flips that pair's row and
right-hand side in the linear system together, leaving the least-squares
minimiser unchanged. An orientation pass would spend work correcting
something the objective was already indifferent to.

A scene that does not constrain all six degrees of freedom - a single flat
panel is the textbook case, where sliding within the plane or turning about
its own normal moves no point-to-plane distance at all - is DETECTED and
REFUSED, not silently solved into a transform that is free to wander in the
unconstrained directions. See :func:`_solve_6x6` and
:exc:`IcpPlaneGeometryUnusable`.

No physical unit is implied anywhere, matching
:mod:`scanner3d.registration`: every distance-shaped parameter here is a
fraction of the target cloud's own extent unless the caller overrides it
with an absolute value, and :attr:`IcpPlaneResult.rmse` is in the input
cloud's own units. That RMSE is a POINT-TO-PLANE residual, not the
point-to-point Euclidean residual :attr:`~scanner3d.registration.IcpResult.rmse`
reports - it is usually smaller for the identical data, because a
point-to-plane fit is never penalised for the tangential slop
point-to-point measures. The two numbers are not directly comparable, and
comparing this module against point-to-point honestly means comparing
RECOVERED POSE ERROR against known truth, not comparing the two RMSEs
against each other.

Selectable compute backend
----------------------------
:func:`icp_point_to_plane` and :func:`estimate_normals` take an optional
``backend`` - see :mod:`scanner3d.compute` for the full protocol and the
measured reason a KD-tree backend can be substantially faster. It routes
exactly the two costs :mod:`scanner3d.compute`'s own profiling identified as
this module's dominant ones - the correspondence search
(:func:`_correspond_via_backend`) and the k-nearest-neighbour search inside
:func:`estimate_normals` - through the selected backend. NumPy/SciPy also batch
the 6x6 normal-equation products, retaining sequential addition order. The GUI
may scope a validated FP64 GPU normal estimator to its capture worker. The gate
arithmetic, trim and convergence test remain unchanged. The default, ``"python"``, does
not merely produce equivalent output to the code that existed before this
parameter did - it IS that code, unmodified, on the unmodified
:class:`_NearestIndex` path; the backend-driven path is only ever reached by
an explicit request for a live :class:`~scanner3d.compute.ComputeBackend` or
a non-``"python"`` backend name, never by a caller who did not ask for it.
"""

from __future__ import annotations

import heapq
import itertools
import math
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
from functools import lru_cache
from typing import Any, Final

from scanner3d.compute import PYTHON_BACKEND, ComputeBackend
from scanner3d.compute import select_backend as _select_compute_backend
from scanner3d.errors import DoctorStatus, ScannerError
from scanner3d.geometry import (
    IDENTITY_MATRIX,
    MIN_VECTOR_NORM,
    Matrix3,
    Point,
    Rigid,
    cross,
    dot,
    norm,
    normalize,
    rotation_about_axis,
    subtract,
)
from scanner3d.registration import (
    DEFAULT_CORRESPONDENCE_FRACTION,
    DEFAULT_KEEP_FRACTION,
    DEFAULT_MAX_ITERATIONS,
    DEFAULT_TOLERANCE,
    DEFAULT_VOXEL_FRACTION,
    DOWNSAMPLE_THRESHOLD,
    IDENTITY_POSE,
    MAX_CLOUD_POINTS,
    MAX_ICP_ITERATIONS,
    MIN_CLOUD_POINTS,
    Cloud,
    cloud_extent,
    kept_count,
    voxel_downsample,
)

SCHEMA_VERSION: Final = 1

#: Points gathered around a query (including the query itself) for its local
#: PCA normal, by default. Small enough that a normal describes a genuinely
#: LOCAL patch rather than blurring across an edge or a corner; large enough
#: that three noisy samples do not masquerade as a plane. Chosen for the
#: point counts ICP already works at post-downsample - a few hundred - not
#: for a raw depth frame.
DEFAULT_NORMAL_NEIGHBOURS: Final = 10

#: Fewest neighbours a normal may be estimated from. Below this the local
#: covariance is barely more than three points, which fit a plane to
#: whatever noise they carry as readily as a real surface.
MIN_NORMAL_NEIGHBOURS: Final = 4

#: How close the smallest and middle local-covariance eigenvalues may be,
#: as a ratio to the largest, before a neighbourhood is treated as having no
#: dominant flat direction at all - an isotropic blob (noise, a corner where
#: several surfaces meet) where "the normal" is not a meaningful question.
#: Comfortably above float noise, comfortably below the ratio a genuinely
#: flat patch with real sensor noise produces.
NORMAL_ISOTROPY_RATIO: Final = 0.35

#: How small a pivot may be, relative to the largest entry in the 6x6
#: linearised system, before that direction is treated as unconstrained by
#: the data rather than solved for. See :func:`_solve_6x6`.
SINGULAR_PIVOT_RATIO: Final = 1e-9

#: Repeated keyframe fits use the identical sampled target and neighbourhood.
#: Bound both entry count and cloud size so large offline fits cannot fill
#: memory with cached targets. No normal arithmetic changes on a cache miss.
NORMAL_CACHE_ENTRIES: Final = 32
NORMAL_CACHE_MAX_POINTS: Final = 2048


class IcpPlaneNotAllowed(ScannerError):
    """An input was offered that this module refuses to fit."""

    status = DoctorStatus.UNSUPPORTED_MODE


class IcpPlaneCloudUnusable(IcpPlaneNotAllowed):
    """A point cloud cannot take part in a point-to-plane match."""


class IcpPlaneParametersUnusable(IcpPlaneNotAllowed):
    """An iteration bound, tolerance, gate or neighbour count is out of range."""


class IcpPlaneCorrespondencesInsufficient(IcpPlaneNotAllowed):
    """Too few point-normal pairs survived to solve anything.

    Either the clouds do not overlap where the current estimate puts them,
    or too few target points carry a usable normal at all - see
    :func:`estimate_normals`.
    """


class IcpPlaneGeometryUnusable(IcpPlaneNotAllowed):
    """The linearised 6-DOF system is singular: some motion is unconstrained.

    Raised by :func:`_solve_6x6` rather than returning a transform that is
    free to drift in whichever direction the data does not constrain - a
    single flat panel is the textbook example, see the module docstring.
    """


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


# --- cloud validation -----------------------------------------------------------


def _ensure_cloud(points: Cloud, *, what: str) -> tuple[Point, ...]:
    """Normalise one cloud to validated ``(x, y, z)`` tuples, or refuse it.

    The same checks as :mod:`scanner3d.registration`'s own (private) cloud
    validation, duplicated rather than reached into: see the module
    docstring's note on why small private helpers are copied here instead of
    coupling two modules through a leading-underscore name.
    """
    collected: list[Point] = []
    for index, point in enumerate(points):
        if len(collected) >= MAX_CLOUD_POINTS:
            raise IcpPlaneCloudUnusable(
                f"{what}: refusing more than {MAX_CLOUD_POINTS} points; the producer offered "
                f"at least {index + 1}"
            )
        values = tuple(point)
        if len(values) != 3:
            raise IcpPlaneCloudUnusable(
                f"{what}: point {index} carries {len(values)} coordinates, not the 3 an "
                "(x, y, z) triple has"
            )
        x, y, z = values
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            raise IcpPlaneCloudUnusable(
                f"{what}: point {index} is {values!r}; NaN and infinities are refused here "
                "rather than allowed to poison a centroid, a normal, and every pose through it"
            )
        collected.append((float(x), float(y), float(z)))
    if len(collected) < MIN_CLOUD_POINTS:
        raise IcpPlaneCloudUnusable(
            f"{what}: {len(collected)} points cannot constrain a rigid transform; at least "
            f"{MIN_CLOUD_POINTS} are needed"
        )
    return tuple(collected)


def _ensure_parameters(
    *,
    max_iterations: int,
    tolerance: float,
    voxel_size: float | None,
    max_correspondence_distance: float | None,
    keep_fraction: float,
    normal_neighbours: int,
) -> None:
    if not 1 <= max_iterations <= MAX_ICP_ITERATIONS:
        raise IcpPlaneParametersUnusable(
            f"max_iterations {max_iterations} is outside [1, {MAX_ICP_ITERATIONS}]"
        )
    if not math.isfinite(tolerance) or tolerance < 0.0:
        raise IcpPlaneParametersUnusable(
            f"tolerance {tolerance!r} is not a finite non-negative fraction of the target "
            "cloud's extent"
        )
    if not math.isfinite(keep_fraction) or not 0.0 < keep_fraction <= 1.0:
        raise IcpPlaneParametersUnusable(f"keep_fraction {keep_fraction!r} is outside (0, 1]")
    if normal_neighbours < MIN_NORMAL_NEIGHBOURS:
        raise IcpPlaneParametersUnusable(
            f"normal_neighbours {normal_neighbours} is below the {MIN_NORMAL_NEIGHBOURS} a "
            "local covariance needs before it fits noise as readily as a real surface"
        )
    for value, name in (
        (voxel_size, "voxel_size"),
        (max_correspondence_distance, "max_correspondence_distance"),
    ):
        if value is not None and (not math.isfinite(value) or value <= 0.0):
            raise IcpPlaneParametersUnusable(f"{name} {value!r} must be a finite positive size")


# --- compute backend resolution --------------------------------------------------


def _resolve_backend(backend: str | ComputeBackend) -> tuple[str, ComputeBackend | None]:
    """``(resolved name, live backend or None)``. ``None`` means "run the
    original, unaccelerated code path exactly as written before ``backend``
    existed as a parameter" - see the module docstring's "Selectable compute
    backend" section.

    ``None`` is returned for the string ``"python"`` (the default) and for
    ``"auto"`` when it resolves to python, so "python" means the SAME thing
    - the untouched reference implementation - regardless of how it was
    reached, rather than a second, merely-equivalent code path through
    :mod:`scanner3d.compute`. A caller who hands a live
    :class:`~scanner3d.compute.ComputeBackend` INSTANCE is opting into the
    backend-driven path deliberately, even if that instance's own name is
    ``"python"``; only the bare string is treated as "use the legacy path".

    Any other string is resolved through :func:`scanner3d.compute.select_backend`,
    so an unknown name or an explicitly unavailable backend raises exactly
    the exception that function raises - no wrapping, since
    :class:`~scanner3d.compute.ComputeBackendUnknown` and
    :class:`~scanner3d.compute.ComputeBackendUnavailable` are already
    ``ScannerError`` subclasses with their own :class:`~scanner3d.errors.DoctorStatus`.
    """
    if isinstance(backend, str):
        if backend == PYTHON_BACKEND:
            return PYTHON_BACKEND, None
        selection = _select_compute_backend(backend)
        if selection.resolved == PYTHON_BACKEND:
            return PYTHON_BACKEND, None
        return selection.resolved, selection.backend
    return backend.name, backend


# --- a small, general symmetric eigensolver ---------------------------------------


def _jacobi(matrix: list[list[float]], sweeps: int = 64) -> tuple[list[float], list[list[float]]]:
    """Symmetric eigen-decomposition by cyclic Jacobi rotations.

    The same method, for the same reason, as
    :func:`scanner3d.multiview._jacobi`, :func:`scanner3d.geometry._jacobi_eigen`
    and :func:`scanner3d.posegraph._jacobi`: unconditionally stable on
    symmetric matrices, no starting guess needed, no numerical library in
    this repository to reach for instead. Duplicated rather than imported
    because every one of those is private to its own module - by now an
    established policy, not a one-off.
    """
    size = len(matrix)
    a = [row[:] for row in matrix]
    v = [[1.0 if i == j else 0.0 for j in range(size)] for i in range(size)]
    for _ in range(sweeps):
        off = math.fsum(a[i][j] ** 2 for i in range(size) for j in range(i + 1, size))
        if off < 1e-30:
            break
        for p in range(size - 1):
            for q in range(p + 1, size):
                if abs(a[p][q]) < 1e-30:
                    continue
                theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
                sign = 1.0 if theta >= 0.0 else -1.0
                t = sign / (abs(theta) + math.sqrt(theta * theta + 1.0))
                c = 1.0 / math.sqrt(t * t + 1.0)
                s = t * c
                for k in range(size):
                    akp, akq = a[k][p], a[k][q]
                    a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
                for k in range(size):
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
                for k in range(size):
                    vkp, vkq = v[k][p], v[k][q]
                    v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    return [a[i][i] for i in range(size)], v


# --- surface normals ---------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class NormalEstimate:
    """One point's estimated surface normal, or the honest absence of one.

    ``normal`` is UNORIENTED - see the module docstring - and ``None`` when
    the local neighbourhood could not support one: too few neighbours, every
    neighbour coincident, or no dominant flat direction (an isotropic patch,
    typically noise or a corner where several surfaces meet).
    """

    point: Point
    normal: Point | None
    neighbours: int

    def as_dict(self) -> dict[str, object]:
        return {
            "point": list(self.point),
            "normal": list(self.normal) if self.normal is not None else None,
            "neighbours": self.neighbours,
        }


@dataclass(frozen=True, slots=True)
class NormalField:
    """Per-point normals for one cloud, and how many could not be estimated."""

    estimates: tuple[NormalEstimate, ...]
    requested_neighbours: int
    limitations: tuple[str, ...]

    @property
    def usable(self) -> tuple[NormalEstimate, ...]:
        return tuple(e for e in self.estimates if e.normal is not None)

    def as_dict(self) -> dict[str, object]:
        return {
            "schema_version": SCHEMA_VERSION,
            "points": len(self.estimates),
            "usable": len(self.usable),
            "requested_neighbours": self.requested_neighbours,
            "limitations": list(self.limitations),
        }


def _covariance(points: Sequence[Point], centre: Point) -> list[list[float]]:
    xx = xy = xz = yy = yz = zz = 0.0
    for p in points:
        a, b, c = p[0] - centre[0], p[1] - centre[1], p[2] - centre[2]
        xx += a * a
        xy += a * b
        xz += a * c
        yy += b * b
        yz += b * c
        zz += c * c
    return [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]


def estimate_normals(
    points: Sequence[Point],
    *,
    neighbours: int = DEFAULT_NORMAL_NEIGHBOURS,
    backend: str | ComputeBackend = PYTHON_BACKEND,
) -> NormalField:
    """One unoriented surface normal per point, from a local PCA neighbourhood.

    For each point, the ``neighbours`` nearest OTHER points are gathered
    together with the point itself, and the eigenvector of the SMALLEST
    eigenvalue of their centred covariance is returned as the normal: the
    direction the local patch varies LEAST along, which is "off the surface"
    for anything that resembles one. :data:`NORMAL_ISOTROPY_RATIO` guards the
    case where no direction is clearly least - an isotropic neighbourhood
    carries no surface information at all - and a point with fewer than
    :data:`MIN_NORMAL_NEIGHBOURS` neighbours in the whole cloud is refused
    for the same reason a covariance of three points is refused: not enough
    to distinguish a surface from noise.

    By default (``backend="python"``) the ``neighbours`` nearest OTHER points
    are found by plain Euclidean distance, by brute-force scan - see the note
    below on why that is the right tradeoff here. ``backend`` selects a
    different neighbour search - see :mod:`scanner3d.compute` and the module
    docstring's "Selectable compute backend" section; nothing else about how
    a normal is fitted from a neighbourhood changes.

    Brute-force neighbour search is quadratic in the cloud size, and that is
    a deliberate, stated tradeoff rather than an oversight: this is called
    once per :func:`icp_point_to_plane` call, on a cloud already reduced to
    ICP's own working size (a few hundred points post-downsample - see
    :mod:`scanner3d.registration`'s own numbers), where it is negligible
    next to the correspondence search ICP repeats every iteration. A voxel
    grid tuned for k-nearest queries would only earn its complexity back on
    clouds this module is never actually asked to normal-estimate.

    Normals are UNORIENTED - see the module docstring for why that is fine
    for point-to-plane and is not corrected here.
    """
    if neighbours < MIN_NORMAL_NEIGHBOURS:
        raise IcpPlaneParametersUnusable(
            f"neighbours {neighbours} is below the {MIN_NORMAL_NEIGHBOURS} a local covariance "
            "needs before it fits noise as readily as a real surface"
        )
    n = len(points)
    _, compute_backend = _resolve_backend(backend)
    estimates: list[NormalEstimate] = []
    sparse = coincident = isotropic = 0
    k_request = min(neighbours, n - 1)
    # Found once, up front, when a backend is selected - not per point, since
    # every point asks for the same neighbour COUNT (though not the same
    # neighbours). The legacy path below is untouched and still searches
    # per point, exactly as before this parameter existed.
    precomputed_neighbours: list[tuple[int, ...]] | None = None
    if compute_backend is not None and k_request >= MIN_NORMAL_NEIGHBOURS:
        precomputed_neighbours = compute_backend.k_nearest_neighbors(points, neighbours)
    for i, p in enumerate(points):
        if k_request < MIN_NORMAL_NEIGHBOURS:
            estimates.append(NormalEstimate(p, None, max(k_request, 0)))
            sparse += 1
            continue

        if precomputed_neighbours is not None:
            neighbour_idx = list(precomputed_neighbours[i])
        else:

            def _squared_distance_from_p(j: int, p: Point = p) -> float:
                return (
                    (points[j][0] - p[0]) ** 2
                    + (points[j][1] - p[1]) ** 2
                    + (points[j][2] - p[2]) ** 2
                )

            nearest_idx = heapq.nsmallest(k_request + 1, range(n), key=_squared_distance_from_p)
            neighbour_idx = [j for j in nearest_idx if j != i][:k_request]
        patch = [p, *(points[j] for j in neighbour_idx)]
        centre = (
            math.fsum(q[0] for q in patch) / len(patch),
            math.fsum(q[1] for q in patch) / len(patch),
            math.fsum(q[2] for q in patch) / len(patch),
        )
        values, vectors = _jacobi(_covariance(patch, centre))
        order = sorted(range(3), key=lambda idx: values[idx])
        smallest, largest = values[order[0]], values[order[2]]
        if largest <= 0.0:
            estimates.append(NormalEstimate(p, None, len(neighbour_idx)))
            coincident += 1
            continue
        if smallest / largest > NORMAL_ISOTROPY_RATIO:
            estimates.append(NormalEstimate(p, None, len(neighbour_idx)))
            isotropic += 1
            continue
        normal = normalize((vectors[0][order[0]], vectors[1][order[0]], vectors[2][order[0]]))
        estimates.append(NormalEstimate(p, normal, len(neighbour_idx)))
    limitations = [
        "Normals are unoriented: the sign of each is an arbitrary accident of the "
        "eigensolver and carries no meaning. Point-to-plane's squared objective is exactly "
        "invariant to it, so no orientation pass is attempted.",
        "A normal describes a LOCAL patch of the requested neighbourhood size. It says "
        "nothing about the surface's shape beyond that patch, and a patch straddling an "
        "edge or a corner produces a normal for neither surface.",
    ]
    if sparse:
        limitations.append(
            f"{sparse} of {n} points had fewer than {MIN_NORMAL_NEIGHBOURS} neighbours in the "
            "whole cloud and were left without a normal."
        )
    if coincident:
        limitations.append(f"{coincident} of {n} points had an entirely coincident neighbourhood.")
    if isotropic:
        limitations.append(
            f"{isotropic} of {n} points had no dominant flat direction (ratio above "
            f"{NORMAL_ISOTROPY_RATIO}) - likely noise or a corner where surfaces meet - and "
            "were left without a normal."
        )
    return NormalField(
        estimates=tuple(estimates), requested_neighbours=neighbours, limitations=tuple(limitations)
    )


@lru_cache(maxsize=NORMAL_CACHE_ENTRIES)
def _cached_normals(points: tuple[Point, ...], neighbours: int, backend_name: str) -> NormalField:
    """Reuse the original arithmetic; even tiny pose changes can alter a chain."""
    return estimate_normals(points, neighbours=neighbours, backend=backend_name)


_NormalAccelerator = Callable[[tuple[Point, ...], int], NormalField]
_NORMAL_ACCELERATOR: ContextVar[_NormalAccelerator | None] = ContextVar(
    "scanner3d_normal_accelerator", default=None
)


@contextmanager
def normal_acceleration(estimator: _NormalAccelerator) -> Iterator[None]:
    """Worker-local acceleration with its own bounded cache, never global state.

    A relocalization thread retains its CPU context. Leaving the scope restores
    the previous provider, including after cancellation or a failed capture.
    """
    cached = lru_cache(maxsize=NORMAL_CACHE_ENTRIES)(estimator)
    token = _NORMAL_ACCELERATOR.set(cached)
    try:
        yield
    finally:
        _NORMAL_ACCELERATOR.reset(token)
        cached.cache_clear()


# --- nearest-neighbour correspondence, with the matched normal riding along ----------


_NEIGHBOUR_CELLS: Final = tuple(itertools.product((-1, 0, 1), repeat=3))


def _cell_key(point: Point, cell: float) -> tuple[int, int, int]:
    return (math.floor(point[0] / cell), math.floor(point[1] / cell), math.floor(point[2] / cell))


class _NearestIndex:
    """Nearest-neighbour lookup over target points that carry a usable normal.

    The same 27-cell voxel-hash bound as
    :class:`scanner3d.registration._VoxelIndex`, and the same correctness
    argument: the cell side IS the gate, so any point within one gate of a
    query cannot be outside the 3x3x3 block around the query's own cell.
    Duplicated rather than imported - see the module docstring's note on
    :func:`_jacobi` for why - and extended to carry each point's normal
    alongside it, which the point-to-point index was never asked to do.
    """

    __slots__ = ("_cells", "_gate")

    def __init__(self, points_with_normals: Sequence[tuple[Point, Point]], *, gate: float) -> None:
        self._gate = gate
        cells: dict[tuple[int, int, int], list[tuple[Point, Point]]] = {}
        for point, normal in points_with_normals:
            cells.setdefault(_cell_key(point, gate), []).append((point, normal))
        self._cells = cells

    @property
    def gate(self) -> float:
        return self._gate

    def nearest(self, query: Point) -> tuple[Point, Point] | None:
        base = _cell_key(query, self._gate)
        qx, qy, qz = query
        best: tuple[Point, Point] | None = None
        best_squared = self._gate * self._gate
        for dx, dy, dz in _NEIGHBOUR_CELLS:
            bucket = self._cells.get((base[0] + dx, base[1] + dy, base[2] + dz))
            if bucket is None:
                continue
            for point, normal in bucket:
                ex, ey, ez = point[0] - qx, point[1] - qy, point[2] - qz
                squared = ex * ex + ey * ey + ez * ez
                if squared < best_squared:
                    best_squared = squared
                    best = (point, normal)
        return best


# --- the 6x6 linearised solve, with its singularity guard -----------------------------


def _solve_6x6(matrix: list[list[float]], rhs: list[float]) -> list[float]:
    """Gauss-Jordan elimination with partial pivoting on a symmetric 6x6 system.

    A 6x6 dense solve is entirely reasonable in pure Python - this is not the
    hundreds-of-poses linear system :mod:`scanner3d.posegraph` avoided; it is
    six unknowns, rebuilt and solved once per ICP iteration.

    The singularity guard is the actual point of this function existing as
    its own piece rather than being inlined. A pivot small relative to the
    system's own scale means that column's direction of motion - one of the
    three rotation-vector components or one of the three translations - is
    left almost unconstrained by every paired normal: nothing in the data
    resists moving that way. A single flat panel is the textbook example -
    sliding within it, or turning about its own normal, changes no
    point-to-plane distance at all - and this raises rather than returning
    whatever the arithmetic produces for a direction nothing constrained.
    """
    n = 6
    scale = max((abs(v) for row in matrix for v in row), default=0.0)
    if scale <= 0.0:
        raise IcpPlaneGeometryUnusable(
            "the linearised system is entirely zero: no paired normal contributed any "
            "constraint at all"
        )
    augmented = [[*matrix[i], rhs[i]] for i in range(n)]
    axis_names = (
        "rotation x",
        "rotation y",
        "rotation z",
        "translation x",
        "translation y",
        "translation z",
    )
    for col in range(n):
        pivot_row = max(range(col, n), key=lambda r: abs(augmented[r][col]))
        if abs(augmented[pivot_row][col]) < SINGULAR_PIVOT_RATIO * scale:
            raise IcpPlaneGeometryUnusable(
                f"the linearised system is singular in {axis_names[col]}: these correspondences "
                "and their normals leave that direction of motion unconstrained (a single flat "
                "panel is the textbook cause), so no transform is fitted rather than one that is "
                "free to wander there"
            )
        augmented[col], augmented[pivot_row] = augmented[pivot_row], augmented[col]
        pivot = augmented[col][col]
        for k in range(col, n + 1):
            augmented[col][k] /= pivot
        for r in range(n):
            if r == col:
                continue
            factor = augmented[r][col]
            if factor != 0.0:
                for k in range(col, n + 1):
                    augmented[r][k] -= factor * augmented[col][k]
    return [augmented[i][n] for i in range(n)]


def _solve_point_to_plane(
    matched: Sequence[tuple[Point, Point, Point]], current: Rigid, *, accelerated: bool = False
) -> Rigid:
    """One Gauss-Newton step around ``current``, composed onto it.

    ``matched`` is ``(original_source_point, target_point, target_normal)``
    triples. For small ``e`` (a rotation VECTOR: axis times angle) and
    translation ``t``, the point-to-plane residual after applying the
    correction to the CURRENTLY-transformed source point ``p`` linearises to

        n . (p + e x p + t - q)  ~=  n . (p - q)  +  e . (p x n)  +  n . t

    using the scalar triple product identity ``n . (e x p) = e . (p x n)``.
    Each pair therefore contributes one row ``(p x n, n)`` of a 6x6 normal-
    equations system whose solution is the correction that best cancels
    every pair's current residual at once - unlike point-to-point's
    :func:`~scanner3d.geometry.rigid_from_correspondences`, which refits an
    ABSOLUTE transform from scratch each iteration, this refits a
    RELATIVE correction to the estimate it was handed, which is why it is
    composed onto ``current`` rather than replacing it.
    """
    matrix = [[0.0] * 6 for _ in range(6)]
    rhs = [0.0] * 6
    rows: list[tuple[float, ...]] = []
    residuals: list[float] = []
    for original, target_point, target_normal in matched:
        p = current.apply(original)
        pxn = cross(p, target_normal)
        row = (pxn[0], pxn[1], pxn[2], target_normal[0], target_normal[1], target_normal[2])
        residual = dot(target_normal, subtract(p, target_point))
        if accelerated:
            rows.append(row)
            residuals.append(residual)
            continue
        for a in range(6):
            row_a = row[a]
            if row_a != 0.0:
                for b in range(6):
                    matrix[a][b] += row_a * row[b]
            rhs[a] += -row_a * residual
    if accelerated and rows:
        import numpy as np

        matrix, rhs = _accumulate_system(
            np.asarray(rows, dtype=np.float64), np.asarray(residuals, dtype=np.float64)
        )
    return _step(matrix, rhs, current)


def _accumulate_system(values: Any, residuals: Any) -> tuple[list[list[float]], list[float]]:
    """The accelerated backends' normal equations from ``(K, 6)`` rows and ``(K,)`` residuals.

    Sequential accumulation, NOT BLAS or np.sum's pairwise reduction: preserve
    the reference's addition order and therefore its poses. Shared by
    :func:`_solve_point_to_plane` and :func:`_iterate_arrays`, so the two can
    never accumulate differently.
    """
    np = _np()

    products = values[:, :, None] * values[:, None, :]
    matrix = np.add.accumulate(products, axis=0)[-1].tolist()
    rhs = np.add.accumulate(-values * residuals[:, None], axis=0)[-1].tolist()
    return matrix, rhs


def _step(matrix: list[list[float]], rhs: list[float], current: Rigid) -> Rigid:
    """Solve the 6x6 system and compose the correction onto ``current``."""
    solution = _solve_6x6(matrix, rhs)
    e = (solution[0], solution[1], solution[2])
    t = (solution[3], solution[4], solution[5])
    angle = norm(e)
    rotation: Matrix3 = (
        IDENTITY_MATRIX if angle < MIN_VECTOR_NORM else rotation_about_axis(e, angle).rotation
    )
    increment = Rigid.of(rotation, t)
    return increment.compose(current)


def _point_to_plane_rmse(moved: Sequence[tuple[Point, Point, Point]]) -> float:
    """``sqrt(mean((n . (p - q))**2))`` over ``(moved_point, target, normal)`` triples.

    Squared, which is what makes it exactly independent of each normal's
    arbitrary sign - see the module docstring. This is the objective
    :func:`_solve_point_to_plane` actually minimises, so it is the honest
    residual to report; it is not the point-to-point Euclidean RMSE
    :attr:`~scanner3d.registration.IcpResult.rmse` reports, and the two are
    not directly comparable on the same data.
    """
    if not moved:
        return math.inf
    total = math.fsum(dot(normal, subtract(p, q)) ** 2 for p, q, normal in moved)
    return math.sqrt(total / len(moved))


# --- iteration ------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class _FitPlane:
    transform: Rigid
    rmse: float
    iterations: int
    converged: bool
    correspondences: int
    trimmed: int
    rejected: int
    trim_distance: float


def _correspond(
    source: Sequence[Point], transform: Rigid, index: _NearestIndex
) -> tuple[list[tuple[float, Point, Point, Point]], int]:
    """Pair each ORIGINAL source point with its nearest normal-bearing target point.

    Returns ``(distance, original_source_point, target_point, target_normal)``
    tuples and how many source points found nothing inside the gate. The
    ORIGINAL point rides along, not the transformed one - see
    :func:`scanner3d.registration._correspond`'s identical choice and reason
    - so every solve fits (or corrects) an absolute transform from the input
    frame. ``distance`` is the plain Euclidean nearest-neighbour distance,
    the SAME quantity point-to-point gates and trims on, so the two methods'
    correspondence search and trim behave identically and only the SOLVE
    step differs - which is what keeps a comparison between them honest.
    """
    pairs: list[tuple[float, Point, Point, Point]] = []
    rejected = 0
    for original, moved in zip(source, transform.apply_all(source), strict=True):
        found = index.nearest(moved)
        if found is None:
            rejected += 1
            continue
        target_point, target_normal = found
        pairs.append((math.dist(moved, target_point), original, target_point, target_normal))
    return pairs, rejected


#: What :func:`_correspond` and :func:`_correspond_via_backend` both are:
#: given the current source cloud and transform estimate, the matched
#: ``(distance, original_source_point, target_point, target_normal)`` triples
#: and the reject count. :func:`_iterate` calls one of the two through this
#: shape without knowing or caring which - see :func:`icp_point_to_plane`.
_Correspond = Callable[
    [Sequence[Point], Rigid], tuple[list[tuple[float, Point, Point, Point]], int]
]


def _correspond_via_backend(
    source: Sequence[Point],
    transform: Rigid,
    backend: ComputeBackend,
    target_points: Sequence[Point],
    normal_by_point: dict[Point, Point],
    *,
    gate: float,
) -> tuple[list[tuple[float, Point, Point, Point]], int]:
    """The backend-driven equivalent of :func:`_correspond`: same inputs,
    same outputs, same gate semantics -
    :meth:`~scanner3d.compute.ComputeBackend.nearest_neighbors` uses the
    identical strict "closer than the gate" rule as
    :meth:`_NearestIndex.nearest`, verified in :mod:`scanner3d.compute`'s own
    test suite.

    A :class:`~scanner3d.compute.ComputeBackend` only knows about plain point
    clouds, not points-with-normals, so the normal is recovered by a point-
    VALUE lookup after the nearest-neighbour search rather than riding along
    with it the way :class:`_NearestIndex` carries it. This is safe even
    though two target points could, in principle, share identical
    coordinates: identical coordinates imply an identical local neighbourhood
    in :func:`estimate_normals`, and therefore an identical normal - so which
    of two coincident points the search happens to return cannot change the
    answer.
    """
    pairs: list[tuple[float, Point, Point, Point]] = []
    rejected = 0
    moved = backend.apply_transform(transform, source)
    hits = backend.nearest_neighbors(moved, target_points, gate=gate)
    for original, hit in zip(source, hits, strict=True):
        if hit is None:
            rejected += 1
            continue
        distance, target_point = hit
        pairs.append((distance, original, target_point, normal_by_point[target_point]))
    return pairs, rejected


def _iterate(
    source: Sequence[Point],
    correspond: _Correspond,
    *,
    initial: Rigid,
    max_iterations: int,
    threshold: float,
    keep_fraction: float,
    gate: float,
    accelerated: bool = False,
) -> _FitPlane:
    """Match, trim, solve, repeat - the same shape as
    :func:`scanner3d.registration._iterate`, with a point-to-plane solve in
    place of the closed-form Horn fit and a point-to-plane RMSE for the
    convergence check.

    ``correspond`` is either :func:`_correspond` (bound to a
    :class:`_NearestIndex`) or :func:`_correspond_via_backend` (bound to a
    :class:`~scanner3d.compute.ComputeBackend`) - chosen once by
    :func:`icp_point_to_plane`, before this function ever runs. Nothing
    below this line changed to add that seam: the trim, the solve, and the
    convergence test are the same code that ran before ``backend`` existed
    as a parameter.
    """
    transform = initial
    rmse = math.inf
    previous: float | None = None
    correspondences = trimmed = rejected = 0
    trim_distance = gate
    converged = False
    iterations = 0
    for iterations in range(1, max_iterations + 1):
        pairs, rejected = correspond(source, transform)
        if len(pairs) < 6:
            raise IcpPlaneCorrespondencesInsufficient(
                f"only {len(pairs)} of {len(pairs) + rejected} source points found a "
                f"normal-bearing partner inside the correspondence gate at iteration "
                f"{iterations}; six pairs are the floor a 6-DOF linearised solve needs even "
                "before the singularity guard has a say"
            )
        pairs.sort(key=lambda pair: pair[0])
        keep = min(len(pairs), kept_count(len(pairs), keep_fraction))
        correspondences = keep
        trimmed = len(pairs) - keep
        trim_distance = pairs[keep - 1][0]
        matched = [(pair[1], pair[2], pair[3]) for pair in pairs[:keep]]
        transform = _solve_point_to_plane(matched, transform, accelerated=accelerated)
        moved = [(transform.apply(o), q, n) for o, q, n in matched]
        rmse = _point_to_plane_rmse(moved)
        if previous is not None and abs(previous - rmse) <= threshold:
            converged = True
            break
        previous = rmse
    return _FitPlane(
        transform=transform,
        rmse=rmse,
        iterations=iterations,
        converged=converged,
        correspondences=correspondences,
        trimmed=trimmed,
        rejected=rejected,
        trim_distance=trim_distance,
    )


def _row_sums(first: Any, second: Any, third: Any) -> list[float]:
    """``math.fsum((first[i], second[i], third[i]))`` for every row ``i``.

    :func:`scanner3d.geometry.dot`'s own sum, over the same three products it
    sums: the one reduction here that is not plain IEEE arithmetic, done by the
    same function on the same values, so it is the same number.
    """
    return list(map(math.fsum, zip(first.tolist(), second.tolist(), third.tolist(), strict=True)))


def _apply_rows(transform: Rigid, source: Any) -> tuple[Any, Any, Any]:
    """:meth:`~scanner3d.geometry.Rigid.apply` over ``(K, 3)`` rows, column by column.

    The same expression as the tuple version, ``r00*x + r01*y + r02*z + t0``
    evaluated left to right, one IEEE operation at a time: numpy's elementwise
    multiply and add round exactly as Python's float operators do, and nothing
    here is fused or reassociated.
    """
    r, t = transform.rotation, transform.translation
    x, y, z = source[:, 0], source[:, 1], source[:, 2]
    return (
        r[0][0] * x + r[0][1] * y + r[0][2] * z + t[0],
        r[1][0] * x + r[1][1] * y + r[1][2] * z + t[1],
        r[2][0] * x + r[2][1] * y + r[2][2] * z + t[2],
    )


def _rows_and_residuals(source: Any, target: Any, normals: Any, current: Rigid) -> tuple[Any, Any]:
    """:func:`_solve_point_to_plane`'s rows ``(p x n, n)`` and residuals ``n . (p - q)``."""
    np = _np()

    p0, p1, p2 = _apply_rows(current, source)
    n0, n1, n2 = normals[:, 0], normals[:, 1], normals[:, 2]
    values = np.empty((len(source), 6), dtype=np.float64)
    # geometry.cross(p, n), component by component.
    values[:, 0] = p1 * n2 - p2 * n1
    values[:, 1] = p2 * n0 - p0 * n2
    values[:, 2] = p0 * n1 - p1 * n0
    values[:, 3:] = normals
    residuals = _row_sums(
        n0 * (p0 - target[:, 0]), n1 * (p1 - target[:, 1]), n2 * (p2 - target[:, 2])
    )
    return values, np.asarray(residuals, dtype=np.float64)


def _rmse_rows(source: Any, target: Any, normals: Any, transform: Rigid) -> float:
    """:func:`_point_to_plane_rmse` over rows: each residual squared by ``**``, then fsum."""
    p0, p1, p2 = _apply_rows(transform, source)
    residuals = _row_sums(
        normals[:, 0] * (p0 - target[:, 0]),
        normals[:, 1] * (p1 - target[:, 1]),
        normals[:, 2] * (p2 - target[:, 2]),
    )
    if not residuals:
        return math.inf
    # ``pow(r, 2)`` is ``r ** 2``: the same float power, not a multiplication,
    # because that is what the tuple version computes.
    total = math.fsum(map(pow, residuals, itertools.repeat(2)))
    return math.sqrt(total / len(residuals))


def _iterate_arrays(prepared: PreparedPointToPlane, initial: Rigid) -> _FitPlane:
    """:func:`_iterate` with :func:`_correspond_via_backend` on the scipy backend, over arrays.

    Every number is the one the tuple version computes, by the same operation
    on the same values - which is what lets :mod:`scanner3d.relocalize` use it
    without a single decision moving:

    - the source is moved by the numpy backend's own ``points @ R.T + t``, on
      an array of the same shape and values, and queried against a KD-tree
      built from the same points in the same order with the same bound;
    - pairs are the hits in source order, sorted by distance with a STABLE
      sort, as ``list.sort`` sorts them, and trimmed by :func:`kept_count`;
    - each pair's row and residual are computed by :func:`_rows_and_residuals`
      (the tuple arithmetic, column by column, and :func:`math.fsum` for each
      dot product), accumulated by the same :func:`_accumulate_system` and
      solved by the same :func:`_step`;
    - the residual is :func:`_point_to_plane_rmse`'s: fsum of each residual
      squared by the float power ``**``.

    ``tests/test_icp_plane.py`` holds it to that, bit for bit, against
    :func:`icp_point_to_plane`.
    """
    import numpy as np

    from scanner3d.compute import _PARALLEL_QUERY_MIN_POINTS

    source, points, normals, tree, miss = prepared.arrays()
    count = len(source)
    workers = 1 if count < _PARALLEL_QUERY_MIN_POINTS else -1
    gate = prepared.gate
    threshold = prepared.tolerance * prepared.extent
    transform = initial
    rmse = math.inf
    previous: float | None = None
    correspondences = trimmed = rejected = 0
    trim_distance = gate
    converged = False
    iterations = 0
    for iterations in range(1, prepared.max_iterations + 1):
        rotation = np.asarray(transform.rotation, dtype=np.float64)
        translation = np.asarray(transform.translation, dtype=np.float64)
        moved = source @ rotation.T + translation
        distances, indices = tree.query(moved, k=1, distance_upper_bound=gate, workers=workers)
        found = np.flatnonzero((indices != miss) & np.isfinite(distances))
        rejected = count - len(found)
        if len(found) < 6:
            raise IcpPlaneCorrespondencesInsufficient(
                f"only {len(found)} of {len(found) + rejected} source points found a "
                f"normal-bearing partner inside the correspondence gate at iteration "
                f"{iterations}; six pairs are the floor a 6-DOF linearised solve needs even "
                "before the singularity guard has a say"
            )
        distance = distances[found]
        order = np.argsort(distance, kind="stable")
        keep = min(len(found), kept_count(len(found), prepared.keep_fraction))
        correspondences = keep
        trimmed = len(found) - keep
        trim_distance = float(distance[order[keep - 1]])
        chosen = found[order[:keep]]
        paired = indices[chosen]
        matched_source = source[chosen]
        matched_target = points[paired]
        matched_normals = normals[paired]
        values, residuals = _rows_and_residuals(
            matched_source, matched_target, matched_normals, transform
        )
        transform = _step(*_accumulate_system(values, residuals), transform)
        rmse = _rmse_rows(matched_source, matched_target, matched_normals, transform)
        if previous is not None and abs(previous - rmse) <= threshold:
            converged = True
            break
        previous = rmse
    return _FitPlane(
        transform=transform,
        rmse=rmse,
        iterations=iterations,
        converged=converged,
        correspondences=correspondences,
        trimmed=trimmed,
        rejected=rejected,
        trim_distance=trim_distance,
    )


# --- the public result and entry point --------------------------------------------


@dataclass(frozen=True, slots=True)
class IcpPlaneResult:
    """What one point-to-plane alignment did, mirroring
    :class:`~scanner3d.registration.IcpResult` field for field where the two
    are honestly the same thing, and adding what point-to-plane alone needs.

    :attr:`rmse` is a POINT-TO-PLANE residual - see the module docstring for
    why it is not comparable to :attr:`~scanner3d.registration.IcpResult.rmse`
    on the same data. :attr:`target_points_with_normal` is new: point-to-plane
    can only match against target points a usable normal was found for, and
    this says how many of :attr:`target_points` that was.

    :attr:`resolved_backend` names which :mod:`scanner3d.compute` backend
    actually ran the correspondence search and the normal estimation -
    ``"python"``, ``"numpy"`` or ``"scipy"`` - never the bare request
    (``"auto"``), for the same reason
    :attr:`scanner3d.compute.BackendSelection.resolved` never is: a result
    that only reports what was ASKED for, not what RAN, cannot be used to
    interpret its own timing.
    """

    transform: Rigid
    rmse: float
    iterations: int
    converged: bool
    correspondences: int
    trimmed: int
    rejected: int
    source_points: int
    target_points: int
    target_points_with_normal: int
    voxel_size: float | None
    max_correspondence_distance: float
    keep_fraction: float
    trim_distance: float
    convergence_threshold: float
    normal_neighbours: int
    resolved_backend: str

    @property
    def offered(self) -> int:
        return self.correspondences + self.trimmed + self.rejected

    @property
    def matched_fraction(self) -> float:
        return (self.correspondences + self.trimmed) / self.offered if self.offered else 0.0

    @property
    def used_fraction(self) -> float:
        return self.correspondences / self.offered if self.offered else 0.0

    def as_dict(self) -> dict[str, object]:
        return {
            "schema_version": SCHEMA_VERSION,
            "transform": self.transform.as_dict(),
            "rmse": self.rmse,
            "rmse_kind": "point-to-plane: not comparable to registration.IcpResult.rmse",
            "iterations": self.iterations,
            "converged": self.converged,
            "correspondences": self.correspondences,
            "trimmed": self.trimmed,
            "rejected": self.rejected,
            "matched_fraction": self.matched_fraction,
            "used_fraction": self.used_fraction,
            "source_points": self.source_points,
            "target_points": self.target_points,
            "target_points_with_normal": self.target_points_with_normal,
            "voxel_size": self.voxel_size,
            "max_correspondence_distance": self.max_correspondence_distance,
            "keep_fraction": self.keep_fraction,
            "trim_distance": self.trim_distance,
            "convergence_threshold": self.convergence_threshold,
            "normal_neighbours": self.normal_neighbours,
            "resolved_backend": self.resolved_backend,
        }


class PreparedPointToPlane:
    """Everything :func:`icp_point_to_plane` settles before its first iteration.

    The validation, the target's extent and correspondence gate, the
    downsampling, the target normals and the correspondence search - built by
    :func:`prepare_point_to_plane`, so a caller fitting ONE pair of clouds from
    several starting transforms pays for them once. :meth:`fit` then runs, per
    start, exactly the iterations :func:`icp_point_to_plane` runs.

    Since 2026-09-29 :meth:`fit` also has an ARRAY path
    (``arrays=True``, scipy backend only) that computes the same iterations
    over numpy arrays instead of point tuples: the same arithmetic in the same
    order, and every sum :func:`math.fsum` sums still summed by
    :func:`math.fsum` over the same values, so it returns the identical result
    - see :func:`_iterate_arrays` for why each step is the same number, not a
    close one. :mod:`scanner3d.relocalize` uses it; :func:`icp_point_to_plane`,
    and so live tracking, runs the original path exactly as before.
    """

    __slots__ = (
        "_arrays",
        "_correspond",
        "_usable_normals",
        "_usable_points",
        "accelerated",
        "backend_object",
        "extent",
        "gate",
        "keep_fraction",
        "max_iterations",
        "normal_neighbours",
        "resolved_backend",
        "resolved_voxel",
        "sampled_source",
        "sampled_target",
        "tolerance",
        "usable_count",
    )

    def __init__(
        self,
        *,
        sampled_source: tuple[Point, ...],
        sampled_target: tuple[Point, ...],
        extent: float,
        gate: float,
        resolved_voxel: float | None,
        usable: Sequence[NormalEstimate],
        resolved_backend: str,
        backend_object: ComputeBackend | None,
        max_iterations: int,
        tolerance: float,
        keep_fraction: float,
        normal_neighbours: int,
    ) -> None:
        self.sampled_source = sampled_source
        self.sampled_target = sampled_target
        self.extent = extent
        self.gate = gate
        self.resolved_voxel = resolved_voxel
        self.usable_count = len(usable)
        self.resolved_backend = resolved_backend
        self.backend_object = backend_object
        self.max_iterations = max_iterations
        self.tolerance = tolerance
        self.keep_fraction = keep_fraction
        self.normal_neighbours = normal_neighbours
        self.accelerated = resolved_backend in ("numpy", "scipy")
        self._arrays: tuple[Any, ...] | None = None
        correspond: _Correspond
        if backend_object is None:
            index = _NearestIndex(
                [(e.point, e.normal) for e in usable if e.normal is not None], gate=gate
            )
            self._usable_points: list[Point] = []
            self._usable_normals: dict[Point, Point] = {}

            def correspond(
                src: Sequence[Point], tr: Rigid
            ) -> tuple[list[tuple[float, Point, Point, Point]], int]:
                return _correspond(src, tr, index)
        else:
            usable_points = [e.point for e in usable if e.normal is not None]
            normal_by_point = {e.point: e.normal for e in usable if e.normal is not None}
            self._usable_points = usable_points
            self._usable_normals = normal_by_point
            backend_live = backend_object

            def correspond(
                src: Sequence[Point], tr: Rigid
            ) -> tuple[list[tuple[float, Point, Point, Point]], int]:
                return _correspond_via_backend(
                    src, tr, backend_live, usable_points, normal_by_point, gate=gate
                )

        self._correspond = correspond

    @property
    def arrays_available(self) -> bool:
        """Whether :meth:`fit` can take its array path: the scipy backend, chosen by name."""
        return self.resolved_backend == "scipy" and type(self.backend_object).__name__ == (
            "_ScipyBackend"
        )

    def fit(self, initial: Rigid = IDENTITY_POSE, *, arrays: bool = False) -> IcpPlaneResult:
        """The fit from ``initial``: exactly what :func:`icp_point_to_plane` returns.

        ``arrays`` asks for the array path (see the class docstring); it is
        taken only where :attr:`arrays_available`, and returns the identical
        result either way.
        """
        if arrays and self.arrays_available:
            fit = _iterate_arrays(self, initial)
        else:
            fit = _iterate(
                self.sampled_source,
                self._correspond,
                initial=initial,
                max_iterations=self.max_iterations,
                threshold=self.tolerance * self.extent,
                keep_fraction=self.keep_fraction,
                gate=self.gate,
                accelerated=self.accelerated,
            )
        return IcpPlaneResult(
            transform=fit.transform,
            rmse=fit.rmse,
            iterations=fit.iterations,
            converged=fit.converged,
            correspondences=fit.correspondences,
            trimmed=fit.trimmed,
            rejected=fit.rejected,
            source_points=len(self.sampled_source),
            target_points=len(self.sampled_target),
            target_points_with_normal=self.usable_count,
            voxel_size=self.resolved_voxel,
            max_correspondence_distance=self.gate,
            keep_fraction=self.keep_fraction,
            trim_distance=fit.trim_distance,
            convergence_threshold=self.tolerance * self.extent,
            normal_neighbours=self.normal_neighbours,
            resolved_backend=self.resolved_backend,
        )

    def arrays(self) -> tuple[Any, ...]:
        """The array path's inputs, built once: source, target points, normals, KD-tree.

        The tree is built from the same list of points, in the same order, as
        :meth:`scanner3d.compute._ScipyBackend.nearest_neighbors` builds its
        own, so every query returns the same neighbour at the same distance,
        ties included; each point's normal is looked up by value exactly as
        :func:`_correspond_via_backend` looks it up.
        """
        if self._arrays is None:
            import numpy as np
            from scipy.spatial import cKDTree

            points = list(self._usable_points)
            self._arrays = (
                np.asarray(self.sampled_source, dtype=np.float64),
                np.asarray(points, dtype=np.float64).reshape(-1, 3),
                np.asarray(
                    [self._usable_normals[point] for point in points], dtype=np.float64
                ).reshape(-1, 3),
                cKDTree(points),
                len(points),
            )
        return self._arrays


def prepare_point_to_plane(
    source: Cloud,
    target: Cloud,
    *,
    max_iterations: int = DEFAULT_MAX_ITERATIONS,
    tolerance: float = DEFAULT_TOLERANCE,
    voxel_size: float | None = None,
    max_correspondence_distance: float | None = None,
    keep_fraction: float = DEFAULT_KEEP_FRACTION,
    normal_neighbours: int = DEFAULT_NORMAL_NEIGHBOURS,
    backend: str | ComputeBackend = PYTHON_BACKEND,
) -> PreparedPointToPlane:
    """Validate, sample and index two clouds for :meth:`PreparedPointToPlane.fit`.

    Everything :func:`icp_point_to_plane` does before its first iteration, in
    the same order and refusing with the same exceptions; see that function
    for the arguments. It is that function's own first half.
    """
    source_points = _ensure_cloud(source, what="ICP source")
    target_points = _ensure_cloud(target, what="ICP target")
    _ensure_parameters(
        max_iterations=max_iterations,
        tolerance=tolerance,
        voxel_size=voxel_size,
        max_correspondence_distance=max_correspondence_distance,
        keep_fraction=keep_fraction,
        normal_neighbours=normal_neighbours,
    )

    extent = cloud_extent(target_points)
    gate = (
        max_correspondence_distance
        if max_correspondence_distance is not None
        else extent * DEFAULT_CORRESPONDENCE_FRACTION
    )
    resolved_voxel = voxel_size
    if (
        resolved_voxel is None
        and max(len(source_points), len(target_points)) > DOWNSAMPLE_THRESHOLD
    ):
        resolved_voxel = extent * DEFAULT_VOXEL_FRACTION
    sampled_source = (
        source_points if resolved_voxel is None else voxel_downsample(source_points, resolved_voxel)
    )
    sampled_target = (
        target_points if resolved_voxel is None else voxel_downsample(target_points, resolved_voxel)
    )
    if len(sampled_source) < MIN_CLOUD_POINTS or len(sampled_target) < MIN_CLOUD_POINTS:
        raise IcpPlaneCloudUnusable(
            f"downsampling at a voxel side of {resolved_voxel!r} left "
            f"{len(sampled_source)} source and {len(sampled_target)} target points, fewer "
            f"than the {MIN_CLOUD_POINTS} a rigid transform needs"
        )

    # Resolve auto before selecting a cache entry, so normal and correspondence
    # searches use the same backend implementation. Custom backend objects are
    # passed through unchanged and never cached by their display name.
    resolved_backend_name, compute_backend = _resolve_backend(backend)
    accelerator = _NORMAL_ACCELERATOR.get()
    if accelerator is not None and isinstance(backend, str) and resolved_backend_name == "scipy":
        if len(sampled_target) <= NORMAL_CACHE_MAX_POINTS:
            normals = accelerator(tuple(sampled_target), normal_neighbours)
        else:
            normals = estimate_normals(
                sampled_target, neighbours=normal_neighbours, backend=backend
            )
    elif (
        isinstance(backend, str)
        and resolved_backend_name != PYTHON_BACKEND
        and len(sampled_target) <= NORMAL_CACHE_MAX_POINTS
    ):
        normals = _cached_normals(tuple(sampled_target), normal_neighbours, resolved_backend_name)
    else:
        # Custom backend objects must run their own normal search each time;
        # they may carry state and are not identified by their display name.
        normals = estimate_normals(
            sampled_target,
            neighbours=normal_neighbours,
            backend=compute_backend if compute_backend is not None else PYTHON_BACKEND,
        )
    usable = normals.usable
    if len(usable) < 6:
        raise IcpPlaneCorrespondencesInsufficient(
            f"only {len(usable)} of {len(sampled_target)} target points carry a usable "
            "surface normal - too few for a 6-DOF point-to-plane solve regardless of overlap"
        )
    return PreparedPointToPlane(
        sampled_source=tuple(sampled_source),
        sampled_target=tuple(sampled_target),
        extent=extent,
        gate=gate,
        resolved_voxel=resolved_voxel,
        usable=usable,
        resolved_backend=resolved_backend_name,
        backend_object=compute_backend,
        max_iterations=max_iterations,
        tolerance=tolerance,
        keep_fraction=keep_fraction,
        normal_neighbours=normal_neighbours,
    )


def icp_point_to_plane(
    source: Cloud,
    target: Cloud,
    *,
    initial: Rigid = IDENTITY_POSE,
    max_iterations: int = DEFAULT_MAX_ITERATIONS,
    tolerance: float = DEFAULT_TOLERANCE,
    voxel_size: float | None = None,
    max_correspondence_distance: float | None = None,
    keep_fraction: float = DEFAULT_KEEP_FRACTION,
    normal_neighbours: int = DEFAULT_NORMAL_NEIGHBOURS,
    backend: str | ComputeBackend = PYTHON_BACKEND,
) -> IcpPlaneResult:
    """Point-to-plane ICP: the transform carrying ``source`` onto ``target``.

    Same argument order, same transform convention, and the same defaults
    where the two methods share a concern as
    :func:`scanner3d.registration.icp`, deliberately: a caller should be able
    to swap one for the other. ``tolerance``, ``voxel_size`` and
    ``max_correspondence_distance`` are fractions of the target cloud's own
    extent when left to their defaults, exactly as in point-to-point.

    Target normals are estimated ONCE, up front, over the (possibly
    downsampled) target cloud - see :func:`estimate_normals` - and every
    iteration matches against whichever target points carried a usable one.
    Everything else - correspondence search, the distance gate, the trim -
    is identical in mechanism to point-to-point; only the SOLVE step, per
    iteration, differs. See the module docstring for what that step does not
    do and when it refuses rather than guesses.

    ``backend`` selects what runs the correspondence search and the normal
    estimation's neighbour search - see :mod:`scanner3d.compute` and the
    module docstring's "Selectable compute backend" section. The default,
    ``"python"``, is the unmodified code path this function has always run;
    :attr:`IcpPlaneResult.resolved_backend` names what actually ran, which
    matters most for ``"auto"``.

    :func:`prepare_point_to_plane` then :meth:`PreparedPointToPlane.fit`, on
    the original path: a caller fitting one pair of clouds from several
    starts can call those two itself and prepare once.
    """
    prepared = prepare_point_to_plane(
        source,
        target,
        max_iterations=max_iterations,
        tolerance=tolerance,
        voxel_size=voxel_size,
        max_correspondence_distance=max_correspondence_distance,
        keep_fraction=keep_fraction,
        normal_neighbours=normal_neighbours,
        backend=backend,
    )
    return prepared.fit(initial)
