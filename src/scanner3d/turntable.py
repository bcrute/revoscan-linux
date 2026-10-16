"""Registration of a turntable sweep as one axis and one rate.

Every frame of a turntable sweep is the same rigid object turned about ONE
fixed axis, by an angle that grows with time. That is five unknowns for the
whole sweep - the axis direction (two), where it stands (two) and the rate -
where the frame-by-frame pipeline in :mod:`scanner3d.pipeline` has six per
frame and nothing but the frames' overlap to tie them together. On a subject
with one large plane and little else, that chain wanders off the circle by
millimetres and closure cannot pull it back (``docs/target-gate.md``, the
2026-09-04 evening entry); here it cannot wander, because there is no chain.

Each unknown is taken from the measurement that determines it best, and taken
DIRECTLY, because a residual minimisation cannot see two of them:

* **the axis direction** from the rotation axes of direct alignments between
  frames about a sixth of a turn apart. A 2.8-degree step carries its whole
  rotation error into the axis direction; a 60-degree rotation divides it by
  twenty, and frames 60 degrees apart still overlap by two thirds. Wider pairs
  get worse again as the overlap shrinks.
* **the centre** from the same alignments, linearly: a rotation R about a point
  c carries the translation t = (I - R) c, which is well conditioned at 60
  degrees and hopeless at 2.8.
* **the rate** from frames one revolution apart. They see the same image, so
  whatever rotation is left between them after the model's own prediction is
  the model's rate error over a whole turn, and the true period is fractional
  (126.7 frames, not 127).

Two rounds, each seeded from the previous model, converge to a hundredth of a
degree. Seeding comes from a short chain of adjacent alignments over about a
quarter turn: its camera positions lie on an arc whose circle gives the axis
to half a degree and the centre to a few millimetres, which is all the direct
estimators need to find their correspondences.

Angles come from the frame index when a capture's frames are evenly spaced,
and from the frames' delivery times when they are not - the desktop
application's held spacing changes the frame interval mid-capture, and a
frame index is then no measure of angle at all.

The model is then the seed of a last stage (:func:`_refine`) that keeps its
axis and measures the rest from the frames: every frame's own angle, and the
centre. On a synthetic sweep with exact truth the direct estimators had the
axis to 0.026 degrees and the rate to 0.006%, but the centre 0.24-0.28 mm off
the axis, and the fused base plate came out 0.35-0.38 mm narrow; and a
delivery time is not when a frame was taken - this scanner delivers frames in
pairs though it takes them nearly evenly - so rate x tau is wrong by up to
about a degree. The stage needs numpy and scipy; without them, or on the
pure-python backend, the poses stay the model's and the result says so.

The result is judged against the CAD target through ``tools/target_gate.py``,
not by the image-period coherence check: frames one period apart agree by
construction here, so that check only confirms the rate. On the 2026-09-04
CAD capture this registration scored 0.51 mm RMS, 23 of 24 surfaces and
orthogonality within 0.73 degrees, against the pipeline's 0.63 mm and 1.45
degrees; the white model the pipeline smeared by 13-22 mm registers to 0.10 mm
between neighbours.
"""

from __future__ import annotations

import importlib
import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Final

from scanner3d.capture_sequence import frame_times
from scanner3d.coherence import PeriodEstimate, camera_orbit, image_period
from scanner3d.compute import AUTO_BACKEND, PYTHON_BACKEND, ComputeBackend, select_backend
from scanner3d.errors import ScannerError
from scanner3d.geometry import (
    Matrix3,
    Point,
    Rigid,
    add,
    cross,
    dot,
    norm,
    normalize,
    scaled,
    subtract,
)
from scanner3d.icp_plane import (
    IcpPlaneCorrespondencesInsufficient,
    IcpPlaneGeometryUnusable,
    icp_point_to_plane,
)
from scanner3d.pipeline import SweepReconstruction

if TYPE_CHECKING:
    # Annotations only: numpy and scipy are optional at run time, and the
    # refinement stage imports them inside the functions that need them.
    import numpy as np
    from numpy.typing import NDArray

#: Points per frame for the seed chain and the agreement report. Enough to
#: align neighbouring frames well; the direct estimators use the full clouds.
SEED_POINTS: Final = 700

#: The pairs the axis and centre are taken from are this many degrees apart.
PAIR_DEGREES: Final = 60.0

#: Every this-many-th frame starts a pair. Two gives ~85 pairs on a
#: 190-frame sweep, which averages the pair axes' half-degree scatter down
#: to well under a tenth.
PAIR_STRIDE: Final = 2

#: Correspondence reach, in millimetres, for the seed chain, the pairs and the
#: period pairs. The seed and the pairs start from a model good to a few
#: millimetres; the period pairs from one good to a fraction of one.
CHAIN_REACH_MM: Final = 8.0
PAIR_REACH_MM: Final = 8.0
PERIOD_REACH_MM: Final = 6.0

#: The share of pairs, farthest in axis direction from the mean, left out of
#: the axis and centre averages.
TRIM_FRACTION: Final = 0.2

#: Rounds of direct estimation: as many as it takes for the centre to settle
#: within CONVERGED_MM, up to this many. A seed 13 mm off settles in three.
MAX_ROUNDS: Final = 8
CONVERGED_MM: Final = 0.5

#: Neighbours used for the normals of the agreement report.
NORMAL_NEIGHBOURS: Final = 10

#: Period pairs sampled for the rate, spread over the sweep.
PERIOD_SAMPLES: Final = 12

#: How close, in frame intervals, the nearest frame must be to exactly one
#: revolution after another for the two to count as a period pair.
PERIOD_TOLERANCE: Final = 1.0

#: Fewest usable pairs a round may rest on.
MIN_PAIRS: Final = 8

#: Gate, in millimetres, for the agreement report's nearest-neighbour search.
AGREEMENT_GATE_MM: Final = 6.0

#: Frames a seed chain aligns: about a quarter turn, never fewer than this.
MIN_CHAIN: Final = 12

# The refinement stage (see _refine). Its numbers are the ones validated on
# 2026-09-24 against a synthetic sweep with exact truth and the 2026-09-10
# platform capture; they are not tuned here.

#: Normals for the refinement: the principal axes of this many nearest points,
#: used only where the neighbourhood is flat (smallest over middle eigenvalue
#: below REFINE_PLANARITY); an edge's normal points nowhere useful.
REFINE_NEIGHBOURS: Final = 12
REFINE_PLANARITY: Final = 0.3

#: Fewest points a pair must keep inside the gate, on flat target points.
REFINE_MIN_POINTS: Final = 40

#: The angle graph: pairs this many degrees apart, every frame starting one,
#: plus frames one turn apart, each measured by a one-parameter alignment
#: about the fixed axis, one Gauss-Newton step per gate.
ANGLE_LAGS_DEGREES: Final = (3.0, 8.0, 20.0, 45.0, 60.0)
ANGLE_GATES_MM: Final = (3.0, 2.0, 1.5, 1.0, 1.0, 0.8, 0.8, 0.8)

#: Pairs whose angle carries less than this share of the median pair's
#: information are left out of the graph: a disc or a sphere seen alone can
#: turn without changing.
MIN_INFO_FRACTION: Final = 0.05

#: Solves of the angle graph, each reweighted by the last one's residuals.
GRAPH_PASSES: Final = 4

#: The joint solve of every angle and the centre: pairs this many degrees
#: apart from every JOINT_STRIDE-th frame, plus frames one turn apart; one
#: Gauss-Newton step per gate.
JOINT_LAGS_DEGREES: Final = (3.0, 8.0, 20.0, 45.0, 60.0, 90.0)
JOINT_STRIDE: Final = 2
JOINT_GATES_MM: Final = (2.0, 1.5, 1.0, 1.0, 0.8, 0.8, 0.8, 0.8)

#: Huber weights: a residual beyond this many robust scales (1.4826 times the
#: median absolute residual, never below the floor) counts for less.
HUBER_POINTS: Final = 1.5
HUBER_GRAPH: Final = 2.5
ANGLE_SCALE_FLOOR_MM: Final = 0.03
JOINT_SCALE_FLOOR_MM: Final = 0.02
GRAPH_SCALE_FLOOR_DEGREES: Final = 0.02

Progress = Callable[[str], None] | None

__all__ = [
    "TurntableNotDetected",
    "TurntableRefinement",
    "TurntableRegistration",
    "TurntableUnusable",
    "frame_angles",
    "frame_times",
    "register_turntable",
]


class TurntableNotDetected(ScannerError):
    """The frames do not repeat: this is not a full turn of a turntable."""


class TurntableUnusable(ScannerError):
    """The frames repeat but the model could not be fitted to them."""


# --- small dense linear algebra, on tuples -----------------------------------------


def rotation_about(axis: Point, degrees: float) -> Matrix3:
    """The rotation matrix turning by ``degrees`` about the unit vector ``axis``."""
    x, y, z = normalize(axis)
    angle = math.radians(degrees)
    c = math.cos(angle)
    s = math.sin(angle)
    k = 1.0 - c
    return (
        (c + x * x * k, x * y * k - z * s, x * z * k + y * s),
        (y * x * k + z * s, c + y * y * k, y * z * k - x * s),
        (z * x * k - y * s, z * y * k + x * s, c + z * z * k),
    )


def axis_angle(matrix: Matrix3) -> tuple[Point, float]:
    """The unit axis and the angle, in degrees within [0, 180], of a rotation matrix.

    The axis of a rotation by (almost) nothing is not defined; it is returned
    as +z with the angle it has, and callers weight by the angle.
    """
    v = (
        matrix[2][1] - matrix[1][2],
        matrix[0][2] - matrix[2][0],
        matrix[1][0] - matrix[0][1],
    )
    sine = norm(v) / 2.0
    cosine = (matrix[0][0] + matrix[1][1] + matrix[2][2] - 1.0) / 2.0
    angle = math.degrees(math.atan2(sine, cosine))
    if sine < 1e-12:
        return (0.0, 0.0, 1.0), angle
    return scaled(v, 1.0 / (2.0 * sine)), angle


def _apply(matrix: Matrix3, point: Point) -> Point:
    return (
        matrix[0][0] * point[0] + matrix[0][1] * point[1] + matrix[0][2] * point[2],
        matrix[1][0] * point[0] + matrix[1][1] * point[1] + matrix[1][2] * point[2],
        matrix[2][0] * point[0] + matrix[2][1] * point[1] + matrix[2][2] * point[2],
    )


def _basis(axis: Point) -> tuple[Point, Point]:
    """Two unit vectors perpendicular to ``axis`` and to each other."""
    helper: Point = (1.0, 0.0, 0.0) if abs(axis[0]) < 0.9 else (0.0, 1.0, 0.0)
    e1 = normalize(cross(axis, helper))
    return e1, cross(axis, e1)


def _median(values: Sequence[float]) -> float:
    ordered = sorted(values)
    n = len(ordered)
    if n == 0:
        raise ValueError("median of nothing")
    mid = n // 2
    return ordered[mid] if n % 2 else (ordered[mid - 1] + ordered[mid]) / 2.0


def _unwrap(angles: Sequence[float]) -> list[float]:
    """Angles in degrees made continuous, so consecutive differences are steps."""
    out = [angles[0]] if angles else []
    for angle in angles[1:]:
        step = angle - out[-1]
        while step > 180.0:
            step -= 360.0
        while step < -180.0:
            step += 360.0
        out.append(out[-1] + step)
    return out


# --- the model ------------------------------------------------------------------------


@dataclass(frozen=True)
class TurntableModel:
    """One axis, one rate: every frame's pose follows from its angle.

    ``rate`` is the OBJECT's turn in degrees per unit of ``tau``, and ``tau``
    is each frame's position in frame intervals - the frame index for an
    evenly spaced capture, the delivery time divided by the median interval
    otherwise. Frame k's points p map into frame 0's coordinates as R p + t
    with R the rotation by ``-rate * tau[k]`` about the axis through
    ``centre``: what the object did is undone, so every frame lands on the
    same object.

    ``angles``, when present, are each frame's own angle in degrees, in the
    same sense and from the same zero as ``rate * tau``, and the poses use them
    instead: the refinement stage measures them from the frames, because a
    delivery time is not when a frame was taken and the platter does not turn
    at one rate (see :func:`_refine`).
    """

    axis: Point
    centre: Point
    rate: float
    tau: tuple[float, ...]
    angles: tuple[float, ...] | None = None

    def angle(self, k: int) -> float:
        """Frame k's angle in degrees: its measured one when there is one, else rate x tau."""
        if self.angles is not None:
            return self.angles[k]
        return self.rate * self.tau[k]

    def pose(self, k: int) -> Rigid:
        rotation = rotation_about(self.axis, -self.angle(k))
        translation = subtract(self.centre, _apply(rotation, self.centre))
        return Rigid.of(rotation, translation)

    def relative(self, k: int, j: int) -> Rigid:
        """Frame j's points into frame k's coordinates."""
        return self.pose(k).inverse().compose(self.pose(j))


# --- the result -------------------------------------------------------------------


@dataclass(frozen=True)
class LagAgreement:
    """How well frames ``lag`` intervals apart land on each other under the model."""

    lag: int
    overlap: float
    median_mm: float | None

    def as_dict(self) -> dict[str, object]:
        return {"lag": self.lag, "overlap": self.overlap, "median_mm": self.median_mm}


@dataclass(frozen=True)
class TurntableRefinement:
    """What the last stage did to the model's angles and centre, or why it did nothing.

    Changes are the refined values minus the model's: the centre's in the plane
    across the axis, resolved toward frame 0's camera and across its line of
    sight; the angles' against the model's rate x tau. ``weighted_rms_mm`` is
    the joint solve's Huber-weighted point-to-plane residual in its last
    iteration, over ``joint_pairs`` pairs of frames.
    """

    refined: bool
    #: Why the poses are the model's own, when they are; None when refined.
    reason: str | None
    #: The direct estimators' centre, which the stage started from.
    model_centre: Point
    centre_change_mm: float = 0.0
    centre_toward_camera_mm: float = 0.0
    centre_across_mm: float = 0.0
    angle_change_rms_degrees: float = 0.0
    angle_change_max_degrees: float = 0.0
    weighted_rms_mm: float | None = None
    iterations: int = 0
    angle_pairs: int = 0
    joint_pairs: int = 0
    #: Frames the angle graph joined to frame 0 by no chain of pairs: their
    #: angles were measured against each other only (see _angle_graph).
    unanchored_frames: int = 0

    def clause(self, source: str) -> str:
        """The statement's last clause; ``source`` names where rate x tau took tau from."""
        if not self.refined:
            return (
                f"angles and centre NOT refined because {self.reason}: the poses are the "
                f"model's rate and {source} about its own centre"
            )
        return (
            f"angles and centre then refined from the frames ({self.joint_pairs} pairs, "
            f"weighted residual {self.weighted_rms_mm or 0.0:.3f} mm after {self.iterations} "
            f"iterations): the centre moved {self.centre_change_mm:.2f} mm "
            f"({self.centre_toward_camera_mm:+.2f} toward the camera, "
            f"{self.centre_across_mm:+.2f} across), the angles "
            f"{self.angle_change_rms_degrees:.2f} degrees RMS and "
            f"{self.angle_change_max_degrees:.2f} at most from the rate and {source}"
            + (
                f"; {self.unanchored_frames} frames are joined to frame 0 by no chain of "
                "measured pairs, so their angles were measured against each other only and "
                f"keep the mean offset that the rate and {source} gave them"
                if self.unanchored_frames
                else ""
            )
        )

    def as_dict(self) -> dict[str, object]:
        return {
            "refined": self.refined,
            "reason": self.reason,
            "model_centre_mm": list(self.model_centre),
            "centre_change_mm": self.centre_change_mm,
            "centre_change_toward_camera_mm": self.centre_toward_camera_mm,
            "centre_change_across_mm": self.centre_across_mm,
            "angle_change_rms_degrees": self.angle_change_rms_degrees,
            "angle_change_max_degrees": self.angle_change_max_degrees,
            "weighted_rms_mm": self.weighted_rms_mm,
            "iterations": self.iterations,
            "angle_pairs": self.angle_pairs,
            "joint_pairs": self.joint_pairs,
            "unanchored_frames": self.unanchored_frames,
        }


@dataclass(frozen=True)
class TurntableRegistration:
    """A registered turntable sweep and the evidence it rests on.

    ``poses`` and ``centre`` are the final ones: refined when ``refinement``
    says so, the model's own otherwise. ``rate_degrees`` is always the model's.
    """

    poses: tuple[Rigid, ...]
    axis: Point
    centre: Point
    rate_degrees: float
    period_frames: int
    times_used: bool
    pairs_used: int
    axis_scatter_degrees: float
    centre_shift_mm: float
    period_leftover_degrees: float | None
    agreement: tuple[LagAgreement, ...]
    backend: str
    #: Whether the last round moved the centre by less than CONVERGED_MM. A
    #: model returned because the round budget ran out is still a model, and
    #: is still exported; it is not called settled, because it was measured
    #: not to be, and a capped fit once read as a 3 mm undersize.
    converged: bool = True
    rounds: int = 0
    #: The refinement stage's record; None only for a registration made
    #: without one.
    refinement: TurntableRefinement | None = None

    @property
    def frames(self) -> int:
        return len(self.poses)

    @property
    def frames_per_turn(self) -> float:
        return 360.0 / abs(self.rate_degrees)

    def statement(self) -> str:
        """One sentence a report can carry: what was fitted, and how well it holds."""
        by_lag = {a.lag: a for a in self.agreement}
        first = by_lag.get(1)
        neighbours = (
            f"neighbouring frames land {first.median_mm:.2f} mm apart"
            if first is not None and first.median_mm is not None
            else "neighbouring frames were not compared"
        )
        leftover = (
            f"{self.period_leftover_degrees:+.2f} degrees of rotation left over one revolution"
            if self.period_leftover_degrees is not None
            else "no frames one revolution apart"
        )
        source = "delivery times" if self.times_used else "frame order"
        settled = (
            f"settled in {self.rounds} round(s)"
            if self.converged
            else (
                f"NOT converged: the centre was still moving {self.centre_shift_mm:.2f} mm "
                f"when the {self.rounds}-round budget ran out"
            )
        )
        refined = "" if self.refinement is None else "; " + self.refinement.clause(source)
        return (
            f"turntable model: one axis, {self.frames_per_turn:.2f} frames per turn from "
            f"{source}, from {self.pairs_used} pairs {PAIR_DEGREES:.0f} degrees apart "
            f"(axis scatter {self.axis_scatter_degrees:.2f} degrees, centre moved "
            f"{self.centre_shift_mm:.2f} mm in the last round, {settled}); {neighbours}, "
            f"{leftover}{refined}"
        )

    def as_dict(self) -> dict[str, object]:
        return {
            "registration": "turntable",
            "frames": self.frames,
            "axis": list(self.axis),
            "centre_mm": list(self.centre),
            "rate_degrees_per_interval": self.rate_degrees,
            "frames_per_turn": self.frames_per_turn,
            "period_frames": self.period_frames,
            "angles_from": "delivery times" if self.times_used else "frame order",
            "pairs_used": self.pairs_used,
            "axis_scatter_degrees": self.axis_scatter_degrees,
            "centre_shift_mm": self.centre_shift_mm,
            "converged": self.converged,
            "rounds": self.rounds,
            "period_leftover_degrees": self.period_leftover_degrees,
            "refinement": None if self.refinement is None else self.refinement.as_dict(),
            "agreement": [a.as_dict() for a in self.agreement],
            "backend": self.backend,
        }

    def as_reconstruction(self) -> SweepReconstruction:
        """The shape the export and its record take: the poses, and what is NOT claimed.

        No closure score, because there is no chain to close; the model's own
        evidence, and what the refinement changed or why it did not run, go
        into the limitations, where the record's reader will find them beside
        the frame count.
        """
        return SweepReconstruction(
            poses=self.poses,
            frames=self.frames,
            revisits_found=self.pairs_used,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=self.converged,
            limitations=(self.statement(),),
        )


# --- timing ---------------------------------------------------------------------------


def frame_angles(times: Sequence[float] | None, frames: int) -> tuple[float, ...]:
    """Each frame's position in frame intervals: the index, or the time in median intervals.

    Times whose spacing never varies by more than a tenth of an interval are
    treated as the index they amount to, so that an evenly spaced capture
    registers identically whether or not its times are known.
    """
    if frames <= 0:
        return ()
    if times is None or len(times) != frames or frames < 3:
        return tuple(float(k) for k in range(frames))
    gaps = [times[k + 1] - times[k] for k in range(frames - 1)]
    spacing = _median(gaps)
    if spacing <= 0.0:
        return tuple(float(k) for k in range(frames))
    tau = tuple((t - times[0]) / spacing for t in times)
    if all(abs(tau[k] - k) < 0.1 for k in range(frames)):
        return tuple(float(k) for k in range(frames))
    return tau


def detect_period(raws: Sequence[bytes], *, depth_scale: float) -> PeriodEstimate | None:
    """The image period of a capture, or None when its frames never repeat."""
    return image_period(raws, depth_scale=depth_scale)


# --- the fit ----------------------------------------------------------------------


def _thin(cloud: Sequence[Point], count: int) -> list[Point]:
    """Every n-th point, so that two runs on one capture see the same points."""
    if len(cloud) <= count:
        return list(cloud)
    stride = len(cloud) / count
    return [cloud[int(i * stride)] for i in range(count)]


def _align(
    source: Sequence[Point],
    target: Sequence[Point],
    *,
    initial: Rigid | None,
    reach: float,
    backend: str | ComputeBackend,
) -> Rigid | None:
    """Source onto target by point-to-plane ICP, or None when the pair cannot be fitted.

    A pair that leaves some motion unconstrained, or whose points lose their
    partners inside the gate part-way through, is a pair the model does without;
    the callers count what is left and refuse the capture when too little is.
    """
    try:
        if initial is None:
            fit = icp_point_to_plane(
                source, target, max_correspondence_distance=reach, backend=backend
            )
        else:
            fit = icp_point_to_plane(
                source, target, initial=initial, max_correspondence_distance=reach, backend=backend
            )
    except (IcpPlaneGeometryUnusable, IcpPlaneCorrespondencesInsufficient):
        return None
    return fit.transform


def _seed(
    sub: Sequence[Sequence[Point]],
    tau: Sequence[float],
    period: int,
    backend: str | ComputeBackend,
    report: Callable[[str], None],
) -> TurntableModel:
    """A first model from a chain of adjacent alignments over about a quarter turn."""
    frames = len(sub)
    length = min(frames - 1, max(MIN_CHAIN, period // 4 + 2))
    chain = [Rigid.identity()]
    for k in range(length):
        step = _align(sub[k + 1], sub[k], initial=None, reach=CHAIN_REACH_MM, backend=backend)
        if step is None:
            raise TurntableUnusable(
                f"frames {k} and {k + 1} could not be aligned to seed the model; a turntable "
                "sweep needs neighbouring frames that overlap on more than one flat panel"
            )
        chain.append(chain[-1].compose(step))
    orbit = camera_orbit(chain)
    if orbit is None:
        raise TurntableUnusable(
            f"the camera positions of the first {length + 1} frames do not lie on a circle; "
            "the seed chain could not find the turntable's axis"
        )
    axis = normalize(orbit.axis)
    centre = orbit.centre
    e1, e2 = _basis(axis)
    angles = []
    for pose in chain:
        offset = subtract(pose.translation, centre)
        angles.append(math.degrees(math.atan2(dot(offset, e2), dot(offset, e1))))
    unwrapped = _unwrap(angles)
    steps = [
        (unwrapped[k + 1] - unwrapped[k]) / max(tau[k + 1] - tau[k], 1e-9) for k in range(length)
    ]
    camera_step = _median(steps)
    if abs(camera_step) < 0.05:
        raise TurntableUnusable("the seed chain shows no rotation between frames")
    # The camera moves about the axis opposite to the object; the model's rate
    # is the object's.
    rate = -camera_step
    report(
        f"  seeded from a chain of {length} adjacent alignments: orbit radius "
        f"{orbit.radius:.0f} mm, {abs(rate):.3f} degrees per frame interval"
    )
    return TurntableModel(axis=axis, centre=centre, rate=rate, tau=tuple(tau))


@dataclass(frozen=True)
class _Round:
    model: TurntableModel
    pairs: int
    scatter: float
    centre_shift: float
    leftover: float | None


def _pairs_round(
    full: Sequence[Sequence[Point]],
    model: TurntableModel,
    backend: str | ComputeBackend,
    *,
    first: bool,
) -> tuple[TurntableModel, int, float, float]:
    """Axis and centre from pairs about PAIR_DEGREES apart; in the first round the rate too.

    The pairs' own rotation angles give the rate to a few tenths of a percent,
    which is what the first round needs to get the period pairs within reach
    of their prediction; after that the period pairs know it far better, and
    the model keeps theirs.
    """
    frames = len(full)
    tau = model.tau
    lag = max(2, round(PAIR_DEGREES / abs(model.rate)))
    rows: list[tuple[int, Rigid, Point, float]] = []
    for k in range(0, frames - lag, PAIR_STRIDE):
        fit = _align(
            full[k + lag],
            full[k],
            initial=model.relative(k, k + lag),
            reach=PAIR_REACH_MM,
            backend=backend,
        )
        if fit is None:
            continue
        axis, angle = axis_angle(fit.rotation)
        if angle < 1.0:
            continue
        if dot(axis, model.axis) < 0.0:
            axis = scaled(axis, -1.0)
        rows.append((k, fit, axis, angle))
    if len(rows) < MIN_PAIRS:
        raise TurntableUnusable(
            f"only {len(rows)} pairs of frames {lag} intervals apart could be aligned; "
            f"the model needs at least {MIN_PAIRS}"
        )

    def weighted_mean(selected: Sequence[tuple[int, Rigid, Point, float]]) -> Point:
        total: Point = (0.0, 0.0, 0.0)
        for _, _, axis, angle in selected:
            total = add(total, scaled(axis, angle))
        return normalize(total)

    mean = weighted_mean(rows)
    deviations = [
        math.degrees(math.acos(max(-1.0, min(1.0, dot(axis, mean))))) for _, _, axis, _ in rows
    ]
    cut = sorted(deviations)[max(0, math.ceil(len(rows) * (1.0 - TRIM_FRACTION)) - 1)]
    kept = [row for row, dev in zip(rows, deviations, strict=True) if dev <= cut]
    axis = weighted_mean(kept)
    scatter = _median(
        [math.degrees(math.acos(max(-1.0, min(1.0, dot(a, axis))))) for _, _, a, _ in kept]
    )
    # The centre: (I - R) c = t for every kept pair, solved for the two
    # components of c across the axis. Normal equations, 2 by 2.
    e1, e2 = _basis(axis)
    ata = [[0.0, 0.0], [0.0, 0.0]]
    atb = [0.0, 0.0]
    for _, fit, _, _ in kept:
        rotation = fit.rotation
        columns = []
        for basis_vector in (e1, e2):
            turned = _apply(rotation, basis_vector)
            columns.append(subtract(basis_vector, turned))  # (I - R) e
        old_turned = _apply(rotation, model.centre)
        residual = subtract(
            fit.translation, subtract(model.centre, old_turned)
        )  # t - (I - R) c_old
        for i in range(2):
            for j in range(2):
                ata[i][j] += dot(columns[i], columns[j])
            atb[i] += dot(columns[i], residual)
    det = ata[0][0] * ata[1][1] - ata[0][1] * ata[1][0]
    if abs(det) < 1e-9:
        raise TurntableUnusable("the pairs leave the axis position undetermined")
    u = (atb[0] * ata[1][1] - ata[0][1] * atb[1]) / det
    v = (ata[0][0] * atb[1] - ata[1][0] * atb[0]) / det
    centre = add(model.centre, add(scaled(e1, u), scaled(e2, v)))
    rate = model.rate
    if first:
        per_interval = [angle / max(tau[k + lag] - tau[k], 1e-9) for k, _, _, angle in kept]
        rate = math.copysign(_median(per_interval), model.rate)
    return (
        TurntableModel(axis=axis, centre=centre, rate=rate, tau=tau),
        len(kept),
        scatter,
        math.hypot(u, v),
    )


def _period_pairs(tau: Sequence[float], rate: float) -> list[tuple[int, int]]:
    """Frames one revolution apart by angle, from the frame times, spread over the sweep."""
    frames = len(tau)
    turn = 360.0 / abs(rate)
    pairs = []
    candidates = [k for k in range(frames) if tau[k] + turn <= tau[-1] + PERIOD_TOLERANCE]
    if not candidates:
        return []
    stride = max(1, len(candidates) // PERIOD_SAMPLES)
    for k in candidates[::stride]:
        wanted = tau[k] + turn
        j = min(range(k + 1, frames), key=lambda i: abs(tau[i] - wanted), default=None)
        if j is not None and abs(tau[j] - wanted) <= PERIOD_TOLERANCE:
            pairs.append((k, j))
    return pairs


def _rate_round(
    full: Sequence[Sequence[Point]],
    model: TurntableModel,
    backend: str | ComputeBackend,
) -> tuple[TurntableModel, float | None]:
    """The rate from frames one revolution apart: the rotation the model leaves between them.

    The model brings frame j back onto frame k by turning it through
    ``-rate * span``; aligning the two directly from that prediction finds the
    discrepancy D = T_fit T_pred^-1, a small rotation about the axis. With the
    signed angle of D taken about the axis, D = R(axis, (rate - true) * span),
    so the true rate is ``rate - leftover / span``. The sign follows from the
    model's own conventions and was checked on the CAD capture, where the
    corrected rate lands frames one revolution apart on each other to a
    tenth of a millimetre and the other sign doubles their disagreement.
    """
    pairs = _period_pairs(model.tau, model.rate)
    leftovers: list[tuple[float, float]] = []
    for k, j in pairs:
        predicted = model.relative(k, j)
        fit = _align(full[j], full[k], initial=predicted, reach=PERIOD_REACH_MM, backend=backend)
        if fit is None:
            continue
        discrepancy = fit.compose(predicted.inverse())
        axis, angle = axis_angle(discrepancy.rotation)
        leftovers.append((math.copysign(angle, dot(axis, model.axis)), model.tau[j] - model.tau[k]))
    if not leftovers:
        return model, None
    leftover = _median([left for left, _ in leftovers])
    span = _median([s for _, s in leftovers])
    rate = model.rate - leftover / span
    return TurntableModel(model.axis, model.centre, rate, model.tau), leftover


# --- the refinement: every frame's angle, and the centre, from the frames ------------


class _RefinementFailed(Exception):
    """The refinement could not be carried through; the model's own poses stand."""


def _refinement_unavailable(resolved: str) -> str | None:
    """Why the refinement cannot run here, or None when it can.

    It is numpy and scipy throughout - a KD-tree per frame, a sparse
    least-squares solve - and the pure-python backend is what a caller
    chooses where they are not wanted or not there.
    """
    if resolved == PYTHON_BACKEND:
        return "the pure-python backend was selected and the refinement runs on numpy and scipy"
    for module in ("numpy", "scipy.sparse.csgraph", "scipy.sparse.linalg", "scipy.spatial"):
        try:
            importlib.import_module(module)
        except ImportError as exc:
            return (
                f"{module} is not importable here ({exc}) and the refinement runs on "
                "numpy and scipy"
            )
    return None


@dataclass(frozen=True)
class _Surface:
    """One frame as the refinement reads it: points, their KD-tree, normals, which are flat."""

    points: NDArray[np.float64]
    tree: Any  # scipy.spatial.cKDTree, imported where it is built
    normals: NDArray[np.float64]
    flat: NDArray[np.bool_]


def _surface(cloud: Sequence[Point]) -> _Surface:
    import numpy as np
    from scipy.spatial import cKDTree

    points = np.asarray(cloud, dtype=np.float64).reshape(-1, 3)
    tree = cKDTree(points)
    if len(points) < REFINE_NEIGHBOURS:
        # Too few points for one normal: nothing in this frame can be a target.
        return _Surface(points, tree, np.zeros_like(points), np.zeros(len(points), dtype=bool))
    _, index = tree.query(points, k=REFINE_NEIGHBOURS)
    around = points[index]
    centred = around - around.mean(axis=1, keepdims=True)
    covariance = np.einsum("nki,nkj->nij", centred, centred) / REFINE_NEIGHBOURS
    values, vectors = np.linalg.eigh(covariance)
    flatness = values[:, 0] / np.maximum(values[:, 1], 1e-12)
    return _Surface(points, tree, vectors[:, :, 0], flatness < REFINE_PLANARITY)


def _turn(axis: NDArray[np.float64], radians: float) -> NDArray[np.float64]:
    """The rotation by ``radians`` about the unit ``axis``: :func:`rotation_about`, in numpy."""
    import numpy as np

    x, y, z = (float(v) for v in axis)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    rotation: NDArray[np.float64] = (
        np.eye(3) + math.sin(radians) * k + (1.0 - math.cos(radians)) * (k @ k)
    )
    return rotation


def _index_lags(degrees: Sequence[float], per_turn: float) -> list[int]:
    """The lags, in frames, for these angles - always including neighbouring frames.

    Lag 1 is always there because pairs start at every JOINT_STRIDE-th frame:
    with nothing but even lags (every lag above rounds to an even number at
    about 254 frames per turn) the odd frames would form a graph of their own,
    joined to frame 0 by no chain of pairs, and a capture whose odd frames are
    all off by the same amount - this scanner delivers frames in pairs, so
    delivery times put alternate frames about a third of an interval out -
    would keep that error. Neighbouring frames always overlap.
    """
    return sorted({1} | {max(1, round(d / 360.0 * per_turn)) for d in degrees})


def _turn_between(
    source: _Surface,
    target: _Surface,
    axis: NDArray[np.float64],
    centre: NDArray[np.float64],
    start: float,
) -> tuple[float, float] | None:
    """The turn about the fixed axis laying ``source`` on ``target``, and its information.

    Radians, from ``start``: one unknown, so each gate's Gauss-Newton step is
    a ratio of two sums. The information - the weighted sum of squared slopes
    over the squared robust scale - is how sharply the pair fixes the angle.
    None when too few points keep a flat partner inside a gate.
    """
    import numpy as np

    alpha = start
    offsets = source.points - centre
    information = 0.0
    for gate in ANGLE_GATES_MM:
        moved = offsets @ _turn(axis, alpha).T + centre
        distance, index = target.tree.query(moved, distance_upper_bound=gate)
        hit = np.isfinite(distance)
        if int(hit.sum()) < REFINE_MIN_POINTS:
            return None
        partner = index[hit]
        keep = target.flat[partner]
        if int(keep.sum()) < REFINE_MIN_POINTS:
            return None
        placed = moved[hit][keep]
        normals = target.normals[partner[keep]]
        residual = np.einsum("ij,ij->i", normals, placed - target.points[partner[keep]])
        slope = np.einsum("ij,ij->i", normals, np.cross(axis, placed - centre))
        scale = max(1.4826 * float(np.median(np.abs(residual))), ANGLE_SCALE_FLOOR_MM)
        weight = 1.0 / np.maximum(1.0, np.abs(residual) / (HUBER_POINTS * scale))
        denominator = float(np.sum(weight * slope * slope))
        if denominator <= 0.0:
            return None
        alpha -= float(np.sum(weight * slope * residual)) / denominator
        information = denominator / scale**2
    return alpha, information


def _angle_graph(
    surfaces: Sequence[_Surface],
    axis: NDArray[np.float64],
    centre: NDArray[np.float64],
    start: NDArray[np.float64],
    per_turn: float,
    report: Callable[[str], None],
) -> tuple[NDArray[np.float64], int, int]:
    """Every frame's angle, in radians, from pairwise turns about the fixed axis.

    Each aligned pair (k, j) says phi_k - phi_j is its turn. Short lags tie
    neighbours to each other, wide lags and one-turn pairs keep the sum from
    drifting, and the graph is solved in least squares with frame 0's angle
    held: weighted by each pair's information, then reweighted by the graph's
    own residuals.

    A frame the pairs join to frame 0 by no chain is measured against the
    frames it is joined to only; least squares then keeps its group's mean
    where rate x tau put it. When every lag is an even number of frames - as
    at about 254 frames per turn - that group is every odd frame, and an
    offset between odd and even frames, which delivery times in pairs make,
    is not measured. Returns the angles, the pairs used and the count of
    frames not joined to frame 0.
    """
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.sparse.linalg import lsqr

    count = len(surfaces)
    lags = _index_lags(ANGLE_LAGS_DEGREES, per_turn)
    turn = round(per_turn)
    rows: list[tuple[int, int, float, float]] = []
    for lag in [*lags, turn]:
        for k in range(count - lag):
            j = k + lag
            fit = _turn_between(surfaces[j], surfaces[k], axis, centre, float(start[k] - start[j]))
            if fit is not None:
                rows.append((k, j, fit[0], fit[1]))
    if not rows:
        raise _RefinementFailed("no pair of frames could be aligned about the fixed axis")
    typical = float(np.median([row[3] for row in rows]))
    if not typical > 0.0:
        raise _RefinementFailed("the aligned pairs carry no information about the angle")
    rows = [row for row in rows if row[3] >= MIN_INFO_FRACTION * typical]
    if len(rows) < MIN_PAIRS:
        raise _RefinementFailed(
            f"only {len(rows)} pairs of frames fix the angle; the graph needs at least {MIN_PAIRS}"
        )
    first = np.array([row[0] for row in rows])
    second = np.array([row[1] for row in rows])
    measured = np.array([row[2] for row in rows], dtype=np.float64)
    base = np.array([row[3] for row in rows], dtype=np.float64)
    base = base / float(np.median(base))
    edges = np.arange(len(rows))
    moving = first > 0  # frame 0's angle is held, so it is no unknown
    guess = start[1:]
    _, group = connected_components(
        coo_matrix((np.ones(len(rows)), (first, second)), shape=(count, count)), directed=False
    )
    unanchored = int(np.sum(group != group[0]))

    def solve(weights: NDArray[np.float64]) -> NDArray[np.float64]:
        root = np.sqrt(weights)
        rhs = measured * root - np.where(moving, 0.0, start[0] * root)
        matrix = coo_matrix(
            (
                np.concatenate([root[moving], -root]),
                (
                    np.concatenate([edges[moving], edges]),
                    np.concatenate([first[moving], second]) - 1,
                ),
            ),
            shape=(len(rows), count - 1),
        ).tocsr()
        found = lsqr(matrix, rhs - matrix @ guess, atol=1e-14, btol=1e-14, iter_lim=20000)[0]
        solution: NDArray[np.float64] = np.concatenate([start[:1], found + guess])
        return solution

    weights = base.copy()
    angles = start.copy()
    floor = math.radians(GRAPH_SCALE_FLOOR_DEGREES)
    for _ in range(GRAPH_PASSES):
        angles = solve(weights)
        residual = angles[first] - angles[second] - measured
        scale = max(1.4826 * float(np.median(np.abs(residual))), floor)
        weights = base / np.maximum(1.0, np.abs(residual) / (HUBER_GRAPH * scale))
    residual = angles[first] - angles[second] - measured
    note = ""
    if unanchored:
        note = f"; {unanchored} frames joined to frame 0 by no chain of pairs"
        if all(lag % 2 == 0 for lag in [*lags, turn]):
            note += " (every lag an even number of frames)"
    report(
        f"  angles: {len(rows)} pairs about the fixed axis, {lags} and {turn} frames apart; "
        f"graph residual {math.degrees(float(np.sqrt(np.mean(residual**2)))):.3f} degrees "
        f"RMS{note}"
    )
    return angles, len(rows), unanchored


def _joint(
    surfaces: Sequence[_Surface],
    axis_point: Point,
    centre: NDArray[np.float64],
    start: NDArray[np.float64],
    per_turn: float,
    report: Callable[[str], None],
) -> tuple[NDArray[np.float64], NDArray[np.float64], float, int]:
    """Every angle and the centre across the axis from one point-to-plane solve.

    Every pair (k, j) is held to a pure turn by phi_k - phi_j about the one
    axis through the one centre; the residuals n . (R (p - c) + c - q) over
    all pairs and lags are minimised by Gauss-Newton with Huber weights, one
    step per gate, frame 0's angle held. The axis is held too: the direct
    estimators have it to a few hundredths of a degree, and the residuals
    cannot see one of its tilts (see the module docstring). Pairs start at
    every JOINT_STRIDE-th frame from frame 0; the one-frame lag that
    :func:`_index_lags` always adds puts every odd frame in a pair with its
    even neighbour. Returns the angles, the centre, the last iteration's
    weighted RMS and its pair count.
    """
    import numpy as np

    count = len(surfaces)
    axis = np.asarray(axis_point, dtype=np.float64)
    e1, e2 = (np.asarray(v, dtype=np.float64) for v in _basis(axis_point))
    across = np.column_stack([e1, e2])
    lags = _index_lags(JOINT_LAGS_DEGREES, per_turn)
    turn = round(per_turn)
    pairs = [(k, k + lag) for lag in lags for k in range(0, count - lag, JOINT_STRIDE)]
    pairs += [(k, k + turn) for k in range(0, count - turn, JOINT_STRIDE)]
    angles = start.copy()
    c = centre.copy()
    size = count + 2  # the angles, then the centre's two components across the axis
    rms = math.nan
    used = 0
    for iteration, gate in enumerate(JOINT_GATES_MM, start=1):
        hessian = np.zeros((size, size))
        gradient = np.zeros(size)
        weight_total = 0.0
        weighted_squares = 0.0
        used = 0
        for k, j in pairs:
            rotation = _turn(axis, float(angles[k] - angles[j]))
            moved = (surfaces[j].points - c) @ rotation.T + c
            distance, index = surfaces[k].tree.query(moved, distance_upper_bound=gate)
            hit = np.isfinite(distance)
            if int(hit.sum()) < REFINE_MIN_POINTS:
                continue
            partner = index[hit]
            keep = surfaces[k].flat[partner]
            if int(keep.sum()) < REFINE_MIN_POINTS:
                continue
            placed = moved[hit][keep]
            normals = surfaces[k].normals[partner[keep]]
            residual = np.einsum("ij,ij->i", normals, placed - surfaces[k].points[partner[keep]])
            slope = np.einsum("ij,ij->i", normals, np.cross(axis, placed - c))
            jacobian = np.column_stack([slope, -slope, normals @ ((np.eye(3) - rotation) @ across)])
            scale = max(1.4826 * float(np.median(np.abs(residual))), JOINT_SCALE_FLOOR_MM)
            weight = 1.0 / np.maximum(1.0, np.abs(residual) / (HUBER_POINTS * scale))
            weighted = jacobian * weight[:, None]
            unknowns = np.array([k, j, count, count + 1])
            hessian[np.ix_(unknowns, unknowns)] += weighted.T @ jacobian
            gradient[unknowns] += weighted.T @ residual
            weight_total += float(weight.sum())
            weighted_squares += float(np.sum(weight * residual * residual))
            used += 1
        if used < MIN_PAIRS:
            raise _RefinementFailed(
                f"only {used} pairs of frames kept points inside the {gate} mm gate of the "
                f"joint solve; it needs at least {MIN_PAIRS}"
            )
        free = np.arange(1, size)
        reduced = hessian[np.ix_(free, free)]
        reduced[np.diag_indices_from(reduced)] += 1e-9 * max(1.0, float(np.max(np.diag(reduced))))
        step = np.zeros(size)
        step[free] = -np.linalg.solve(reduced, gradient[free])
        angles[1:] += step[1:count]
        shift = step[count] * e1 + step[count + 1] * e2
        c = c + shift
        rms = math.sqrt(weighted_squares / max(weight_total, 1e-12))
        report(
            f"  joint {iteration}/{len(JOINT_GATES_MM)}: gate {gate} mm, {used} pairs, weighted "
            f"residual {rms:.4f} mm; centre moved {float(np.linalg.norm(shift)):.4f} mm, angles "
            f"up to {math.degrees(float(np.max(np.abs(step[1:count])))):.4f} degrees"
        )
    return angles, c, rms, used


def _refine(
    full: Sequence[Sequence[Point]],
    model: TurntableModel,
    report: Callable[[str], None],
) -> tuple[TurntableModel, TurntableRefinement]:
    """Every frame's angle and the centre, measured from the frames about the model's axis.

    The model leaves two things wrong. Its centre, from 60-degree alignments
    by (I - R) c = t, sat 0.24-0.28 mm off the true axis on a synthetic sweep
    with exact truth, even forced to converge, and the fused base plate came
    out 0.35-0.38 mm narrow. And its angles are rate x tau, where a delivery
    time is not when the frame was taken - this scanner delivers frames in
    pairs, about 53 and 386 ms apart, though it takes them nearly evenly - and
    the platter's speed wobbles by about 0.43 degrees once a turn.

    So, with the axis held and frame 0's angle held, the angles are measured
    first, by one-parameter alignments about the axis solved as a graph
    (:func:`_angle_graph`), and then every angle and the centre together by one
    point-to-plane solve (:func:`_joint`). On the synthetic sweep that put the
    base widths within 0.006 mm of the truth.

    Returns the model unchanged, and says why, when the stage cannot be
    carried through.
    """
    import numpy as np

    frames = len(full)
    start = np.radians(np.array([model.angle(k) for k in range(frames)], dtype=np.float64))
    total = abs(math.degrees(float(start[-1] - start[0])))
    # Frames per turn in frame INDEX units, which the pairs are chosen in (tau
    # may be in delivery-time units): frames x 360 / the total angle, as
    # validated. The lags' parities follow from it; see _joint.
    per_turn = frames * 360.0 / total if total > 0.0 else math.inf
    axis = np.asarray(model.axis, dtype=np.float64)
    centre = np.asarray(model.centre, dtype=np.float64)
    try:
        if not math.isfinite(per_turn):
            raise _RefinementFailed("the model's angles do not change over the sweep")
        surfaces = [_surface(cloud) for cloud in full]
        graph, graph_pairs, unanchored = _angle_graph(
            surfaces, axis, centre, start, per_turn, report
        )
        angles, refined, rms, joint_pairs = _joint(
            surfaces, model.axis, centre, graph, per_turn, report
        )
        if not (np.all(np.isfinite(angles)) and np.all(np.isfinite(refined))):
            raise _RefinementFailed("the joint solve did not return finite values")
    except (_RefinementFailed, np.linalg.LinAlgError) as exc:
        reason = f"the refinement could not be carried through ({exc})"
        report(f"  angles and centre not refined: {reason}")
        return model, TurntableRefinement(refined=False, reason=reason, model_centre=model.centre)
    change = refined - centre
    change = change - float(change @ axis) * axis
    # Resolved toward frame 0's camera, at the origin, and across its line of sight.
    toward = -centre - float(-centre @ axis) * axis
    length = float(np.linalg.norm(toward))
    toward = toward / length if length > 1e-9 else np.zeros(3)
    moved = np.degrees(angles - start)
    measured = [model.angle(0)] + [math.degrees(float(v)) for v in angles[1:]]
    record = TurntableRefinement(
        refined=True,
        reason=None,
        model_centre=model.centre,
        centre_change_mm=float(np.linalg.norm(change)),
        centre_toward_camera_mm=float(change @ toward),
        centre_across_mm=float(change @ np.cross(axis, toward)),
        angle_change_rms_degrees=float(np.sqrt(np.mean(moved**2))),
        angle_change_max_degrees=float(np.max(np.abs(moved))),
        weighted_rms_mm=rms,
        iterations=len(JOINT_GATES_MM),
        angle_pairs=graph_pairs,
        joint_pairs=joint_pairs,
        unanchored_frames=unanchored,
    )
    report(
        f"  refined: centre moved {record.centre_change_mm:.3f} mm "
        f"({record.centre_toward_camera_mm:+.3f} toward the camera, "
        f"{record.centre_across_mm:+.3f} across), angles {record.angle_change_rms_degrees:.3f} "
        f"degrees RMS and {record.angle_change_max_degrees:.3f} at most from rate x tau"
    )
    return (
        TurntableModel(
            axis=model.axis,
            centre=(float(refined[0]), float(refined[1]), float(refined[2])),
            rate=model.rate,
            tau=model.tau,
            angles=tuple(measured),
        ),
        record,
    )


def _normals(compute: ComputeBackend, cloud: Sequence[Point]) -> list[Point]:
    """A unit normal per point from the plane through its nearest neighbours.

    The smallest-eigenvector of each neighbourhood's covariance, by Jacobi
    rotations on a 3 by 3 symmetric matrix: a dozen sweeps for a dozen digits,
    and no library. Orientation is not resolved; the agreement report takes
    absolute distances.
    """
    if len(cloud) <= NORMAL_NEIGHBOURS:
        return [(0.0, 0.0, 1.0) for _ in cloud]
    neighbours = compute.k_nearest_neighbors(cloud, NORMAL_NEIGHBOURS)
    out: list[Point] = []
    for index, around in enumerate(neighbours):
        points = [cloud[index]] + [cloud[i] for i in around]
        n = len(points)
        cx = sum(p[0] for p in points) / n
        cy = sum(p[1] for p in points) / n
        cz = sum(p[2] for p in points) / n
        m = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        for p in points:
            d = (p[0] - cx, p[1] - cy, p[2] - cz)
            for r in range(3):
                for c in range(3):
                    m[r][c] += d[r] * d[c]
        out.append(_smallest_eigenvector(m))
    return out


def _smallest_eigenvector(m: list[list[float]]) -> Point:
    """The unit eigenvector of a symmetric 3x3 matrix with the smallest eigenvalue."""
    v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    a = [row[:] for row in m]
    for _ in range(12):
        off = abs(a[0][1]) + abs(a[0][2]) + abs(a[1][2])
        if off < 1e-15:
            break
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if abs(a[p][q]) < 1e-18:
                continue
            theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
            sign = 1.0 if theta >= 0.0 else -1.0
            tan = sign / (abs(theta) + math.sqrt(theta * theta + 1.0))
            cos = 1.0 / math.sqrt(tan * tan + 1.0)
            sin = tan * cos
            for k in range(3):
                akp, akq = a[k][p], a[k][q]
                a[k][p] = cos * akp - sin * akq
                a[k][q] = sin * akp + cos * akq
            for k in range(3):
                apk, aqk = a[p][k], a[q][k]
                a[p][k] = cos * apk - sin * aqk
                a[q][k] = sin * apk + cos * aqk
            for k in range(3):
                vkp, vkq = v[k][p], v[k][q]
                v[k][p] = cos * vkp - sin * vkq
                v[k][q] = sin * vkp + cos * vkq
    smallest = min(range(3), key=lambda i: a[i][i])
    return normalize((v[0][smallest], v[1][smallest], v[2][smallest]))


def _plane_agreement(
    compute: ComputeBackend,
    queries: Sequence[Point],
    target: Sequence[Point],
    target_normals: Sequence[Point],
) -> tuple[float, float | None]:
    """Share of queries with a neighbour inside the gate, and their median plane distance."""
    if not queries:
        return 0.0, None
    hits = compute.nearest_neighbors(queries, target, gate=AGREEMENT_GATE_MM)
    # the backend hands back the neighbour's coordinates; its normal is looked
    # up by position, so the target must be the list the normals were made on
    where = {point: i for i, point in enumerate(target)}
    distances = []
    for query, hit in zip(queries, hits, strict=True):
        if hit is None:
            continue
        i = where.get(hit[1])
        if i is None:
            continue
        distances.append(abs(dot(subtract(query, hit[1]), target_normals[i])))
    overlap = len(distances) / len(queries)
    return overlap, (_median(distances) if distances else None)


def _agreement(
    full: Sequence[Sequence[Point]],
    sub: Sequence[Sequence[Point]],
    model: TurntableModel,
    compute: ComputeBackend,
) -> tuple[LagAgreement, ...]:
    """Point-to-plane agreement at a few lags: the model's own report card.

    Point-to-plane rather than point-to-point, because at the clouds' sampling
    density the nearest POINT on a perfectly registered surface is a
    millimetre away, and the distance to the surface itself is what the
    registration answers for.
    """
    frames = len(full)
    quarter = max(2, round(90.0 / abs(model.rate)))
    pair = max(2, round(PAIR_DEGREES / abs(model.rate)))
    lag_pairs: list[tuple[int, list[tuple[int, int]]]] = []
    for lag in sorted({1, pair, quarter}):
        if lag < frames:
            step = max(1, (frames - lag) // 12)
            lag_pairs.append((lag, [(k, k + lag) for k in range(0, frames - lag, step)]))
    period = _period_pairs(model.tau, model.rate)
    if period:
        lag_pairs.append((round(360.0 / abs(model.rate)), period))
    normals: dict[int, list[Point]] = {}
    worlds: dict[int, list[Point]] = {}

    def world(j: int) -> tuple[list[Point], list[Point]]:
        if j not in worlds:
            worlds[j] = list(model.pose(j).apply_all(full[j]))
            normals[j] = _normals(compute, worlds[j])
        return worlds[j], normals[j]

    out = []
    for lag, pairs in lag_pairs:
        overlaps = []
        medians = []
        for k, j in pairs:
            queries = list(model.pose(k).apply_all(sub[k]))
            target, target_normals = world(j)
            overlap, median = _plane_agreement(compute, queries, target, target_normals)
            overlaps.append(overlap)
            if median is not None:
                medians.append(median)
        out.append(
            LagAgreement(
                lag=lag,
                overlap=sum(overlaps) / len(overlaps) if overlaps else 0.0,
                median_mm=_median(medians) if medians else None,
            )
        )
    return tuple(out)


def register_turntable(
    clouds: Sequence[Sequence[Point]],
    *,
    raws: Sequence[bytes] | None = None,
    depth_scale: float | None = None,
    period: int | None = None,
    times: Sequence[float] | None = None,
    backend: str | ComputeBackend = AUTO_BACKEND,
    on_progress: Progress = None,
    refine: bool = True,
) -> TurntableRegistration:
    """Register a turntable sweep: one axis, one rate, every frame's pose from its angle.

    ``clouds`` are the prepared registration clouds, one per frame, in the
    camera's frame. The image period is measured from ``raws`` (with
    ``depth_scale``) unless ``period`` is given; a capture whose frames never
    repeat raises :class:`TurntableNotDetected`, and a caller that cannot
    prove a turntable falls back to :func:`scanner3d.pipeline.reconstruct_sweep`.
    ``times`` are the frames' delivery times in seconds (see
    :func:`frame_times`); without them the frames are taken as evenly spaced.

    Once the model's rounds are done, every frame's angle and the centre are
    refined from the frames about the model's axis (:func:`_refine`), and the
    poses are the refined ones. The stage is skipped, and the result says so
    and why, when ``refine`` is False, when the pure-python backend is the
    one selected, or when numpy or scipy is not importable; the poses are then
    the model's rate x tau about its own centre.

    Raises :class:`TurntableUnusable` when the frames repeat but too few pairs
    align, or the seed chain finds no circle: the frames are then not a rigid
    object on a turntable, or overlap on one flat panel only.
    """

    def report(message: str) -> None:
        if on_progress is not None:
            on_progress(message)

    frames = len(clouds)
    if period is None:
        if raws is None or depth_scale is None:
            raise TurntableNotDetected("no frames to measure the image period on")
        estimate = detect_period(raws, depth_scale=depth_scale)
        if estimate is None:
            raise TurntableNotDetected(
                f"the {frames} frames do not repeat: less than one turn of a turntable, or "
                "not a turntable at all"
            )
        period = estimate.period
    if frames < MIN_CHAIN + 2:
        raise TurntableUnusable(f"a turntable sweep needs more than {MIN_CHAIN + 1} frames")
    selection = select_backend(backend if isinstance(backend, str) else backend.name)
    compute = backend if not isinstance(backend, str) else selection.backend
    tau = frame_angles(times, frames)
    times_used = any(abs(tau[k] - k) >= 0.1 for k in range(frames))
    report(
        f"turntable: image period {period} frames, angles from "
        f"{'delivery times' if times_used else 'frame order'}, {selection.resolved} backend"
    )
    full = [list(cloud) for cloud in clouds]
    sub = [_thin(cloud, SEED_POINTS) for cloud in full]
    model = _seed(sub, tau, period, backend, report)
    pairs = 0
    scatter = 0.0
    shift = 0.0
    leftover: float | None = None
    converged = False
    rounds = 0
    for round_number in range(1, MAX_ROUNDS + 1):
        rounds = round_number
        model, pairs, scatter, shift = _pairs_round(full, model, backend, first=round_number == 1)
        model, leftover = _rate_round(full, model, backend)
        report(
            f"  round {round_number}: {pairs} pairs {PAIR_DEGREES:.0f} degrees apart, axis "
            f"scatter {scatter:.2f} degrees, centre moved {shift:.2f} mm, "
            + (
                f"{leftover:+.3f} degrees left over one revolution, "
                if leftover is not None
                else "no frames one revolution apart, "
            )
            + f"{360.0 / abs(model.rate):.2f} frames per turn"
        )
        if shift < CONVERGED_MM:
            converged = True
            break
    if not converged:
        report(
            f"  not converged: the centre still moved {shift:.2f} mm in round {rounds} "
            f"(limit {CONVERGED_MM} mm); the model is returned and says so"
        )
    unavailable = (
        "it was not requested" if not refine else _refinement_unavailable(selection.resolved)
    )
    if unavailable is None:
        model, refinement = _refine(full, model, report)
    else:
        refinement = TurntableRefinement(
            refined=False, reason=unavailable, model_centre=model.centre
        )
        report(f"  angles and centre not refined: {unavailable}")
    # The report card is on the poses returned, refined or not.
    agreement = _agreement(full, sub, model, compute)
    for entry in agreement:
        report(
            f"  frames {entry.lag} apart: overlap {entry.overlap:.2f}, median "
            + (f"{entry.median_mm:.2f} mm" if entry.median_mm is not None else "n/a")
        )
    return TurntableRegistration(
        poses=tuple(model.pose(k) for k in range(frames)),
        axis=model.axis,
        centre=model.centre,
        rate_degrees=model.rate,
        period_frames=period,
        times_used=times_used,
        pairs_used=pairs,
        axis_scatter_degrees=scatter,
        centre_shift_mm=shift,
        period_leftover_degrees=leftover,
        agreement=agreement,
        backend=selection.resolved,
        converged=converged,
        rounds=rounds,
        refinement=refinement,
    )
