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

That stage's joint solve judges itself and says so in the record
(:class:`TurntableRefinement`). It takes at most one Gauss-Newton step per
gate of JOINT_GATES_MM and reports how it ended: converged (a step at the
last gate moved the angles under JOINT_STOP_DEGREES and the centre under
JOINT_STOP_MM), out of steps, or diverged - its residual rose twice running,
or an update was not finite - in which case the best iterate seen is kept,
not the last. It also reports what the frames could not tell it. A subject
the turn leaves unchanged (a ball or a cylinder standing on the axis, an
empty turntable), a frame in no pair, and a direction of the normal matrix
that no pair determines keep their prior values, with the reason, where they
used to be left to a ridge of 1e-9.

Both of the refinement's fits pair points of two frames only where their
surfaces face the same way (SAME_FACING): a sheet's two faces, seen in
different frames, are not one surface.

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
from itertools import pairwise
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

#: Share of neighbouring delivery gaps that must alternate short and long, and
#: the least gap between the two sides as a share of the mean gap, before a
#: sweep's delivery times are read as paired (:func:`paired_delivery`).
PAIRED_DELIVERY_SHARE: Final = 0.8
PAIRED_DELIVERY_SEPARATION: Final = 0.25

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

#: Frames PAIR_DEGREES apart may land this far apart (median point-to-plane
#: distance, the report card's measure) before the fit is refused. Every
#: turntable fit logged up to 2026-11-10 was read: the sound ones land 0.06 to
#: 0.23 mm apart there and the ones known to be wrong 2.43 to 2.58 (a period
#: taken as two turns, a depth band cutting the subject in half, 6 degrees a
#: frame, a second ball half out of view). This is the geometric mean of 0.23
#: and 2.43. The lag one turn apart cannot stand in for it: a one-axis model
#: gives those frames the same pose whatever its axis, so they agree on a
#: wrong fit too (2026-11-10: 0.06 mm, and 96% on the coherence check, under
#: an axis fitted along the line of sight).
PAIR_AGREEMENT_LIMIT_MM: Final = 0.75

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
#: Two frames' points are a pair only where their surfaces face the same way:
#: each normal is turned toward the camera that saw it, and the cosine between
#: the turned frame's normal and its partner's must exceed this (60 degrees).
#: A sheet shows a camera its two faces a sheet's thickness apart, inside every
#: gate here, and the nearest point to one face is often on the other; paired,
#: they pull the faces together and hold the centre where that costs least
#: (the flipped truck bed of 2026-11-12: a 1.1 mm skin seen from outside and,
#: from below, from inside, left the centre 0.7 mm out). Not tuned: it is the
#: angle the dense fit's edges use.
SAME_FACING: Final = 0.5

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

#: When the joint solve has converged: a step taken at the last gate of the
#: schedule moves no angle by more than JOINT_STOP_DEGREES and the centre by no
#: more than JOINT_STOP_MM. Angles and centre are judged apart, each in its own
#: unit; one number would let either hide behind the other. On the synthetic
#: sweeps every step is six to eight times smaller than the one before (the
#: largest angle step 0.013, 0.0016, 0.0002, 0.00003 degrees and the centre
#: 0.0038, 0.00045, 0.00005, 0.000006 mm, from a start 0.02 degrees and 0.25 mm
#: out), so what is left to move after a step this small is about a seventh of
#: it, far under the 0.005 degrees and 0.001 mm those sweeps can resolve. The
#: residual is not the test: it is flat from the third step, while the angles
#: and the centre - the weakly determined directions this stage exists to
#: measure - are still moving.
#:
#: The angle limit was 1e-4 degrees, from those synthetic sweeps, until
#: 2026-11-10. Real captures only halve their steps: the eleven sound fits on
#: record ended at 0.0003 to 0.0024 degrees (the centre at 0.0000 to 0.0002 mm)
#: and every one was called out of steps, exactly as the three wrong fits on
#: record were (0.41 to 3.96 degrees, 0.019 to 1.19 mm), so the label said
#: nothing. 0.01 degrees is set by what it moves: a point 60 mm from the axis
#: by 0.010 mm, a twentieth of the 0.2 mm tolerance, with about as much again
#: left at halving steps. It is 4 times the worst sound fit and a fortieth of
#: the best wrong one. A label only, while JOINT_EARLY_STOP is off: every step
#: is taken either way.
JOINT_STOP_DEGREES: Final = 1e-2
JOINT_STOP_MM: Final = 1e-3

#: Whether the solve ends at its first converged step. Off, as it has always
#: been: it takes every step of JOINT_GATES_MM, which is its cap, and the steps
#: after convergence move less than the limits above. Convergence is judged and
#: recorded either way; on, the solve ends there, and its progress lines and the
#: record's iteration count are shorter.
JOINT_EARLY_STOP: Final = False

#: Divergence: the weighted residual left by a step is more than this fraction
#: above the one before it, JOINT_RISES times running. Once converged the
#: residual changes in the ninth digit, so a tenth of a percent is not float
#: noise, and two rises in a row are not one bad step. The solve then ends and
#: returns the best iterate it has seen, not the last.
JOINT_RISE_FRACTION: Final = 1e-3
JOINT_RISES: Final = 2

#: Whether a frame's angle, or the centre, can be measured at all. A turn about
#: the axis changes a surface only where its normal has a component along the
#: direction the surface moves in, and the sensitivity is the root mean square
#: of that cosine over the frame's matched points. It is 0 for any surface of
#: revolution about the axis - a ball or a cylinder standing on it, a flat
#: platform - and 0.58 (1 / sqrt 3) for normals pointing anywhere. Measured on
#: 2026-10-15: 0.54-0.56 on the synthetic box with a dome at noise 0.05-0.5 mm
#: (no frame under 0.52) and 0.54 on a ball 45 mm off the axis; 0.54-0.57 on the
#: real 24-frame truck-bed capture in tests/fixtures/turntable (lowest single
#: frame 0.33); 0.03-0.09 for a ball or a cylinder on the axis at the same noise
#: and 0.02-0.03 for a ball on a platform. Noise in the normals keeps a
#: symmetric subject above 0, so this is a floor and not a test for zero: 0.15
#: sits a little under the geometric middle of the highest symmetric figure and
#: the lowest real frame, leaning toward measuring a frame that has information.
#: A frame under it, or in no pair, is held at its prior angle. The centre is
#: held on the same floor, judged on its normals against the displacement a
#: centre step gives.
JOINT_MIN_SENSITIVITY: Final = 0.15

#: More than this share of the frames held means the frames do not measure the
#: angles (a ball on the axis): what the angle graph found is noise, so
#: :func:`_refine` keeps the model's own angles and refines the centre alone.
JOINT_MAX_HELD_FRACTION: Final = 0.5

#: Directions of the normal matrix whose eigenvalue is under this share of the
#: largest, the angles taken in millimetres of lever arm so that every unknown
#: has one unit, are not determined by the pairs - frames joined to the anchor
#: by no chain of pairs turn together freely - and keep their prior. The solve
#: used to leave them to a ridge of 1e-9 of the largest diagonal; this is ten
#: times that. The ratio falls about as the square of the frame count (2e-4 at
#: 100 frames, 4e-6 at 800) and is 1e-16 where a frame or a group of frames is
#: in no pair with the rest.
JOINT_MIN_CONDITION: Final = 1e-8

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
    #: Gauss-Newton steps the joint solve took: JOINT_GATES_MM's length, its cap,
    #: unless it ended sooner (JOINT_EARLY_STOP, or it diverged).
    iterations: int = 0
    angle_pairs: int = 0
    joint_pairs: int = 0
    #: Frames the angle graph joined to frame 0 by no chain of pairs: their
    #: angles were measured against each other only (see _angle_graph).
    unanchored_frames: int = 0
    #: How the joint solve ended: "converged" (the last step at the last gate moved
    #: the angles under JOINT_STOP_DEGREES and the centre under JOINT_STOP_MM),
    #: "cap" (every step taken and the last still above them), "diverged" (the
    #: residual rose twice running or an update was not finite: the best iterate
    #: seen is kept) or "unobservable"; None when the solve did not run.
    joint_outcome: str | None = None
    #: The step whose iterate is kept: ``iterations`` unless it diverged.
    joint_kept_step: int = 0
    #: The first step at the last gate that met both limits, if one did.
    joint_converged_at_step: int | None = None
    #: The kept iterate's last step: the largest angle change, degrees, and the
    #: centre's, mm.
    joint_final_angle_update_degrees: float | None = None
    joint_final_centre_update_mm: float | None = None
    #: The weighted residual at the start, and at the iterate kept, mm.
    joint_initial_rms_mm: float | None = None
    joint_final_rms_mm: float | None = None
    #: False when the frames could not determine every unknown and some were held at
    #: their prior values, and why; None when the solve did not run.
    observable: bool | None = None
    observability_reason: str | None = None
    #: False when the frames carry too little information to measure the angles at
    #: all (a surface of revolution about the axis): they are then the model's own
    #: and only the centre was refined.
    angles_refined: bool = True
    #: Frames whose angle was held at its prior, and of those the frames that were
    #: in no pair keeping enough points inside the gate (their indices follow).
    held_frames: int = 0
    unpaired_frames: int = 0
    unpaired_frame_indices: tuple[int, ...] = ()
    #: Frames resting on exactly one pair: at about 254 frames per turn that is
    #: every odd frame (see _joint_pairs).
    single_pair_frames: int = 0

    def clause(self, source: str) -> str:
        """The statement's last clause; ``source`` names where rate x tau took tau from."""
        if not self.refined:
            return (
                f"angles and centre NOT refined because {self.reason}: the poses are the "
                f"model's rate and {source} about its own centre"
            )
        moved = (
            f"the centre moved {self.centre_change_mm:.2f} mm "
            f"({self.centre_toward_camera_mm:+.2f} toward the camera, "
            f"{self.centre_across_mm:+.2f} across)"
        )
        if self.angles_refined:
            text = (
                f"angles and centre then refined from the frames ({self.joint_pairs} pairs, "
                f"weighted residual {self.weighted_rms_mm or 0.0:.3f} mm after "
                f"{self.iterations} iterations): {moved}, the angles "
                f"{self.angle_change_rms_degrees:.2f} degrees RMS and "
                f"{self.angle_change_max_degrees:.2f} at most from the rate and {source}"
            )
        else:
            text = (
                f"centre then refined from the frames ({self.joint_pairs} pairs, weighted "
                f"residual {self.weighted_rms_mm or 0.0:.3f} mm after {self.iterations} "
                f"iterations): {moved}; the angles were NOT refined, because "
                f"{self.observability_reason}, and are the model's rate and {source}"
            )
        if self.unanchored_frames:
            text += (
                f"; {self.unanchored_frames} frames are joined to frame 0 by no chain of "
                "measured pairs, so their angles were measured against each other only and "
                f"keep the mean offset that the rate and {source} gave them"
            )
        last = (
            f"the last step moved the centre {self.joint_final_centre_update_mm or 0.0:.4f} mm "
            f"and the angles {self.joint_final_angle_update_degrees or 0.0:.4f} degrees"
        )
        if self.joint_outcome == "converged":
            text += f"; the solve converged ({last})"
        elif self.joint_outcome == "cap":
            text += (
                f"; the solve did NOT converge: it took all {self.iterations} steps and {last}, "
                f"more than the {JOINT_STOP_MM:g} mm and {JOINT_STOP_DEGREES:g} degrees it allows"
            )
        elif self.joint_outcome == "diverged":
            text += (
                f"; the solve DIVERGED after {self.iterations} steps: its residual rose, so the "
                f"iterate of step {self.joint_kept_step} (weighted residual "
                f"{self.joint_final_rms_mm or 0.0:.3f} mm), the best seen, is kept"
            )
        if self.angles_refined and self.observable is False:
            text += f"; held at their prior values: {self.observability_reason}"
        return text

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
            "joint_outcome": self.joint_outcome,
            "joint_step_cap": len(JOINT_GATES_MM),
            "joint_kept_step": self.joint_kept_step,
            "joint_converged_at_step": self.joint_converged_at_step,
            "joint_stop_degrees": JOINT_STOP_DEGREES,
            "joint_stop_mm": JOINT_STOP_MM,
            "joint_final_angle_update_degrees": self.joint_final_angle_update_degrees,
            "joint_final_centre_update_mm": self.joint_final_centre_update_mm,
            "joint_initial_rms_mm": self.joint_initial_rms_mm,
            "joint_final_rms_mm": self.joint_final_rms_mm,
            "observable": self.observable,
            "observability_reason": self.observability_reason,
            "joint_min_sensitivity": JOINT_MIN_SENSITIVITY,
            "angles_refined": self.angles_refined,
            "held_frames": self.held_frames,
            "unpaired_frames": self.unpaired_frames,
            "unpaired_frame_indices": list(self.unpaired_frame_indices),
            "single_pair_frames": self.single_pair_frames,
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

    @property
    def settled(self) -> bool:
        """Whether the whole fit settled: the model's rounds, and the joint solve.

        A joint solve that took every step without meeting its limits ("cap"),
        or whose residual rose ("diverged", best iterate kept), returned poses
        that were measured not to be settled, as a capped round budget does;
        the poses are still exported, and are not called converged. A solve
        that held the angles because they were unobservable ("unobservable",
        the cue ball's centre-only case) is not a failure and does not count
        against it.
        """
        refinement = self.refinement
        unsettled = refinement is not None and refinement.joint_outcome in ("cap", "diverged")
        return self.converged and not unsettled

    def as_reconstruction(self) -> SweepReconstruction:
        """The shape the export and its record take: the poses, and what is NOT claimed.

        No closure score, because there is no chain to close; the model's own
        evidence, and what the refinement changed or why it did not run, go
        into the limitations, where the record's reader will find them beside
        the frame count. ``converged`` is :attr:`settled`, the rounds and the
        joint solve together.
        """
        return SweepReconstruction(
            poses=self.poses,
            frames=self.frames,
            revisits_found=self.pairs_used,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=self.settled,
            limitations=(self.statement(),),
        )


# --- timing ---------------------------------------------------------------------------


def paired_delivery(gaps: Sequence[float]) -> bool:
    """Whether delivery gaps alternate short and long, as this scanner delivers its frames.

    The MINI hands its frames over in pairs: on 2026-11-09 every gap of a
    641-frame sweep alternated 0.058 and 0.376 s, while the object turned 0.96
    degrees after a short gap and 0.56 after a long one - frames taken about
    1.26 and 0.74 intervals apart, where the delivery gaps say 0.27 and 1.73.
    Even spacing is the nearer reading, and the refinement measures the odd
    frames' remaining common offset from the frames. Gaps are split at their mean; at least
    :data:`PAIRED_DELIVERY_SHARE` of neighbouring gaps must fall on opposite
    sides, and the two sides' medians must differ by
    :data:`PAIRED_DELIVERY_SEPARATION` of the mean gap, so that jitter on an
    even capture is not read as pairing.
    """
    if len(gaps) < 3:
        return False
    mean = sum(gaps) / len(gaps)
    if mean <= 0.0:
        return False
    longer = [gap > mean for gap in gaps]
    if all(longer) or not any(longer):
        return False
    flips = sum(a != b for a, b in pairwise(longer))
    if flips / (len(gaps) - 1) < PAIRED_DELIVERY_SHARE:
        return False
    long_side = _median([gap for gap, is_long in zip(gaps, longer, strict=True) if is_long])
    short_side = _median([gap for gap, is_long in zip(gaps, longer, strict=True) if not is_long])
    return long_side - short_side >= PAIRED_DELIVERY_SEPARATION * mean


def _unpaired(times: Sequence[float]) -> list[float]:
    """Paired delivery times moved to when the frames were taken, as near as the pairs say.

    Each time moves by a quarter of the difference between the gap after it and
    the gap before it - the 1-2-1 average of it and its neighbours - which puts
    a pair-delivered sequence on even spacing and leaves a steady drift alone.
    The ends borrow the gap one pair further in. A dropped frame's gap stays,
    with the frame before it pulled about half an interval toward it.
    """
    gaps = [times[k + 1] - times[k] for k in range(len(times) - 1)]
    last = len(times) - 1
    moved = [times[0] + (gaps[0] - gaps[1]) / 4.0]
    moved += [times[k] + (gaps[k] - gaps[k - 1]) / 4.0 for k in range(1, last)]
    moved.append(times[last] + (gaps[last - 2] - gaps[last - 1]) / 4.0)
    return moved


def frame_angles(times: Sequence[float] | None, frames: int) -> tuple[float, ...]:
    """Each frame's position in frame intervals: the index, or the time in median intervals.

    Times delivered in pairs (:func:`paired_delivery`) are first moved to when
    the frames were taken (:func:`_unpaired`): read as they arrive, they put
    every other frame about three quarters of an interval out, and on
    2026-11-09 that left a turntable registration incoherent. Times whose
    spacing never varies by more than a tenth of an interval are then treated as
    the index they amount to, so that an evenly spaced capture registers
    identically whether or not its times are known.
    """
    if frames <= 0:
        return ()
    if times is None or len(times) != frames or frames < 3:
        return tuple(float(k) for k in range(frames))
    gaps = [times[k + 1] - times[k] for k in range(frames - 1)]
    if frames >= 4 and paired_delivery(gaps):
        times = _unpaired(times)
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


def pair_lag_fault(agreement: Sequence[LagAgreement], rate: float) -> str | None:
    """Why a fit's own card refuses it, or None: frames PAIR_DEGREES apart must land together.

    Read off the card of the poses about to be returned. A card without that
    lag, or with no overlap there to measure, is not judged.
    """
    lag = max(2, round(PAIR_DEGREES / abs(rate)))
    for entry in agreement:
        if entry.lag != lag or entry.median_mm is None:
            continue
        if entry.median_mm > PAIR_AGREEMENT_LIMIT_MM:
            return (
                f"frames {PAIR_DEGREES:.0f} degrees apart ({lag} frames) land "
                f"{entry.median_mm:.2f} mm apart under the fitted model, past the "
                f"{PAIR_AGREEMENT_LIMIT_MM} mm a sound fit stays inside (0.06 to 0.23 measured); "
                "the axis, the centre or the rate is wrong, whatever frames one turn apart say"
            )
    return None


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
    except IcpPlaneGeometryUnusable, IcpPlaneCorrespondencesInsufficient:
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
    # is the object's. Its size comes from the image period when there is one:
    # a quarter turn of small steps, read as angles about an orbit centre the
    # same chain fitted, put it 10 to 31% out on 2026-11-09, where one turn per
    # image period is the images' own measurement.
    chain_rate = -camera_step
    period_rate = _period_rate(tau, period)
    rate = chain_rate if period_rate is None else math.copysign(period_rate, chain_rate)
    source = (
        "the chain"
        if period_rate is None
        else f"the image period (the chain read {abs(chain_rate):.3f})"
    )
    report(
        f"  seeded from a chain of {length} adjacent alignments: orbit radius "
        f"{orbit.radius:.0f} mm, {abs(rate):.3f} degrees per frame interval from {source}"
    )
    return TurntableModel(axis=axis, centre=centre, rate=rate, tau=tuple(tau))


def _period_rate(tau: Sequence[float], period: int) -> float | None:
    """Degrees per tau unit for one turn per image period, or None without a full period."""
    if period <= 0 or len(tau) <= period:
        return None
    span = _median([tau[k + period] - tau[k] for k in range(len(tau) - period)])
    if span <= 0.0:
        return None
    return 360.0 / span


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


class _Unobservable(_RefinementFailed):
    """The frames determine nothing the joint solve would solve for: no angle and no centre."""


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
    """One frame as the refinement reads it: points, their KD-tree, normals, which are flat.

    The normals point toward the camera.
    """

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
    normals = vectors[:, :, 0]
    # Toward the camera, the origin of a frame's own cloud: which side was seen.
    away = np.einsum("ij,ij->i", normals, points) > 0.0
    normals = np.where(away[:, None], -normals, normals)
    return _Surface(points, tree, normals, flatness < REFINE_PLANARITY)


def _same_facing(
    source: _Surface,
    hit: NDArray[np.bool_],
    rotation: NDArray[np.float64],
    target: _Surface,
    partner: NDArray[np.intp],
) -> NDArray[np.bool_]:
    """Which of the turned source's points face the way their partners do (SAME_FACING)."""
    import numpy as np

    turned = source.normals[hit] @ rotation.T
    facing: NDArray[np.bool_] = np.einsum("ij,ij->i", turned, target.normals[partner]) > SAME_FACING
    return facing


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
        rotation = _turn(axis, alpha)
        moved = offsets @ rotation.T + centre
        distance, index = target.tree.query(moved, distance_upper_bound=gate)
        hit = np.isfinite(distance)
        if int(hit.sum()) < REFINE_MIN_POINTS:
            return None
        partner = index[hit]
        keep = target.flat[partner] & _same_facing(source, hit, rotation, target, partner)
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


@dataclass(frozen=True)
class _Visit:
    """One iterate the joint solve evaluated: where it stood, its weighted RMS and pair count."""

    angles: NDArray[np.float64]
    centre: NDArray[np.float64]
    rms: float
    pairs: int


@dataclass(frozen=True)
class _Equations:
    """The normal equations of one pass over the pairs, and what they say about the unknowns."""

    hessian: NDArray[np.float64]
    gradient: NDArray[np.float64]
    weight_total: float
    weighted_squares: float
    #: Pairs that kept enough points inside the gate.
    pairs: int
    #: Per frame, over the pairs it is in: the weighted squared slope n . (axis x r)
    #: of a turn, the weighted squared lever arm |axis x r|, and how many pairs.
    slope_squares: NDArray[np.float64]
    lever_squares: NDArray[np.float64]
    joined: NDArray[np.int64]
    #: The lever arm summed over every pair's points, and the squared displacement a
    #: unit step of the centre gives them (the mean of its two components), weighted.
    lever_total: float
    centre_displacement: float

    @property
    def rms(self) -> float:
        return math.sqrt(self.weighted_squares / max(self.weight_total, 1e-12))


@dataclass(frozen=True)
class _JointSolve:
    """What the joint solve returns: the answer, and the evidence that it can be trusted."""

    angles: NDArray[np.float64]
    centre: NDArray[np.float64]
    #: The weighted RMS and pair count of the last pass, which is what this stage has
    #: always returned: the residual of the iterate one step before the answer.
    rms: float
    pairs: int
    #: "converged", "cap", "diverged" (the best iterate seen is returned) or
    #: "unobservable" (every unknown was held; nothing was solved).
    outcome: str
    #: Steps taken, and the step whose iterate is returned (fewer when diverged).
    steps: int
    kept_step: int
    #: The first step at the schedule's last gate that met both limits, if one did.
    converged_at_step: int | None
    #: The returned iterate's last step: largest angle change in degrees, centre in mm.
    final_angle_update_degrees: float | None
    final_centre_update_mm: float | None
    #: The weighted residual at the start and at the returned iterate, mm.
    initial_rms: float
    final_rms: float
    #: False, with the reason, when an unknown was held at its prior.
    observable: bool
    observability: str | None
    #: Frames (indices) whose angle was held, those of them in no pair, and how many
    #: frames rest on exactly one pair.
    held_frames: tuple[int, ...]
    unpaired_frames: tuple[int, ...]
    single_pair_frames: int
    #: More than JOINT_MAX_HELD_FRACTION of the frames are held: the frames do not
    #: measure the angles.
    mostly_held: bool


def _joint_pairs(count: int, per_turn: float) -> list[tuple[int, int]]:
    """The pairs (k, j) of the joint solve, each once, in the order they are visited.

    From every JOINT_STRIDE-th frame k, the frame j = k + lag for every lag of
    :func:`_index_lags` for JOINT_LAGS_DEGREES, and the frame one turn on. Pairs
    start at even frames, so an odd frame is only ever the later member of a
    pair; where every lag but 1 is an even number of frames - about 254 frames
    per turn, as this scanner turns - the neighbour lag is the one pair an odd
    frame is in. That is how the stage has always paired them. It is kept,
    because a second pair per odd frame would change what the stage computes,
    and made visible instead: the solve counts the frames resting on one pair,
    and a frame whose pairs all fail the point filter is recorded as unpaired and
    held at its prior, not left to a Hessian row of ridge and a zero gradient.
    No frame is missing from this list but in degenerate sweeps (a handful of
    frames per turn), and a pair is never in it twice, which would double its weight.
    """
    lags = _index_lags(JOINT_LAGS_DEGREES, per_turn)
    turn = round(per_turn)
    found = [(k, k + lag) for lag in lags for k in range(0, count - lag, JOINT_STRIDE)]
    found += [(k, k + turn) for k in range(0, count - turn, JOINT_STRIDE)]
    return list(dict.fromkeys(found))


def _joint_equations(
    pairs: Sequence[tuple[int, int]],
    surfaces: Sequence[_Surface],
    axis: NDArray[np.float64],
    across: NDArray[np.float64],
    angles: NDArray[np.float64],
    centre: NDArray[np.float64],
    gate: float,
) -> _Equations:
    """One pass over the pairs at these angles and this centre: the Gauss-Newton equations."""
    import numpy as np

    count = len(surfaces)
    size = count + 2
    hessian = np.zeros((size, size))
    gradient = np.zeros(size)
    weight_total = 0.0
    weighted_squares = 0.0
    used = 0
    slope_squares = np.zeros(count)
    lever_squares = np.zeros(count)
    joined = np.zeros(count, dtype=np.int64)
    lever_total = 0.0
    centre_displacement = 0.0
    for k, j in pairs:
        rotation = _turn(axis, float(angles[k] - angles[j]))
        moved = (surfaces[j].points - centre) @ rotation.T + centre
        distance, index = surfaces[k].tree.query(moved, distance_upper_bound=gate)
        hit = np.isfinite(distance)
        if int(hit.sum()) < REFINE_MIN_POINTS:
            continue
        partner = index[hit]
        keep = surfaces[k].flat[partner] & _same_facing(
            surfaces[j], hit, rotation, surfaces[k], partner
        )
        if int(keep.sum()) < REFINE_MIN_POINTS:
            continue
        placed = moved[hit][keep]
        normals = surfaces[k].normals[partner[keep]]
        residual = np.einsum("ij,ij->i", normals, placed - surfaces[k].points[partner[keep]])
        velocity = np.cross(axis, placed - centre)
        slope = np.einsum("ij,ij->i", normals, velocity)
        displacement = (np.eye(3) - rotation) @ across
        jacobian = np.column_stack([slope, -slope, normals @ displacement])
        scale = max(1.4826 * float(np.median(np.abs(residual))), JOINT_SCALE_FLOOR_MM)
        weight = 1.0 / np.maximum(1.0, np.abs(residual) / (HUBER_POINTS * scale))
        weighted = jacobian * weight[:, None]
        unknowns = np.array([k, j, count, count + 1])
        hessian[np.ix_(unknowns, unknowns)] += weighted.T @ jacobian
        gradient[unknowns] += weighted.T @ residual
        weight_total += float(weight.sum())
        weighted_squares += float(np.sum(weight * residual * residual))
        pair_slope = float(np.sum(weight * slope * slope))
        pair_lever = float(np.sum(weight * np.einsum("ij,ij->i", velocity, velocity)))
        for frame in (k, j):
            slope_squares[frame] += pair_slope
            lever_squares[frame] += pair_lever
            joined[frame] += 1
        lever_total += pair_lever
        centre_displacement += float(weight.sum()) * float(np.sum(displacement * displacement)) / 2
        used += 1
    return _Equations(
        hessian,
        gradient,
        weight_total,
        weighted_squares,
        used,
        slope_squares,
        lever_squares,
        joined,
        lever_total,
        centre_displacement,
    )


def _newton_step(matrix: NDArray[np.float64], gradient: NDArray[np.float64]) -> NDArray[np.float64]:
    """The Gauss-Newton step that minimises the quadratic model: -matrix^-1 gradient."""
    import numpy as np

    step: NDArray[np.float64] = -np.linalg.solve(matrix, gradient)
    return step


def _frame_list(indices: Sequence[int]) -> str:
    """'frame 7', 'frames 3, 7 and 9', or 'N frames from 3 to 91'."""
    if len(indices) == 1:
        return f"frame {indices[0]}"
    if len(indices) <= 4:
        return f"frames {', '.join(str(i) for i in indices[:-1])} and {indices[-1]}"
    return f"{len(indices)} frames from {min(indices)} to {max(indices)}"


def _joint(
    surfaces: Sequence[_Surface],
    axis_point: Point,
    centre: NDArray[np.float64],
    start: NDArray[np.float64],
    per_turn: float,
    report: Callable[[str], None],
    *,
    early_stop: bool | None = None,
) -> _JointSolve:
    """Every angle and the centre across the axis from one point-to-plane solve.

    Every pair (k, j) is held to a pure turn by phi_k - phi_j about the one
    axis through the one centre; the residuals n . (R (p - c) + c - q) over
    all pairs and lags are minimised by Gauss-Newton with Huber weights, one
    step per gate, frame 0's angle held. The axis is held too: the direct
    estimators have it to a few hundredths of a degree, and the residuals
    cannot see one of its tilts (see the module docstring). The pairs are
    those of :func:`_joint_pairs`.

    Each pass also asks what the frames can tell. A frame whose pairs are
    insensitive to a turn about the axis (JOINT_MIN_SENSITIVITY), or that is in
    no pair, keeps its prior angle, and so does the centre if it is as
    insensitive; directions the matrix leaves undetermined (JOINT_MIN_CONDITION)
    take no step. All of it is recorded in the result, never silent, and when
    nothing is held the arithmetic is exactly what the solve always did.

    The schedule's length is the cap. Convergence is judged on the step sizes
    at the last gate (JOINT_STOP_DEGREES, JOINT_STOP_MM) and ends the solve only
    with ``early_stop`` (JOINT_EARLY_STOP by default). Two rises of the residual
    in a row, or an update that is not finite, end it as diverged, returning the
    best iterate seen. One extra pass evaluates the iterate returned, so the
    result states the residual of what it hands back.
    """
    import numpy as np

    def met(update: tuple[float, float]) -> bool:
        return update[0] <= JOINT_STOP_DEGREES and update[1] <= JOINT_STOP_MM

    count = len(surfaces)
    axis = np.asarray(axis_point, dtype=np.float64)
    e1, e2 = (np.asarray(v, dtype=np.float64) for v in _basis(axis_point))
    across = np.column_stack([e1, e2])
    pairs = _joint_pairs(count, per_turn)
    stop_early = JOINT_EARLY_STOP if early_stop is None else early_stop
    gates = JOINT_GATES_MM
    final_gate_from = gates.index(gates[-1])  # the first step taken at the last gate
    angles = start.copy()
    c = centre.copy()
    size = count + 2  # the angles, then the centre's two components across the axis
    visits: list[_Visit] = []  # visits[q] is the iterate after q steps
    updates: list[tuple[float, float]] = []  # per step: largest angle (degrees), centre (mm)
    rises = 0
    steps = 0
    converged_at: int | None = None
    outcome = "cap"
    finishing = False  # stopped on convergence: one more pass judges the iterate it made
    held = np.zeros(count, dtype=bool)
    centre_held = False
    joined = np.zeros(count, dtype=np.int64)
    reasons: list[str] = []
    undetermined: str | None = None
    for iteration in range(1, len(gates) + 2):
        gate = gates[min(iteration, len(gates)) - 1]
        eq = _joint_equations(pairs, surfaces, axis, across, angles, c, gate)
        judging = finishing or iteration > len(gates)  # this pass only evaluates
        if eq.pairs < MIN_PAIRS:
            if judging:
                break
            raise _RefinementFailed(
                f"only {eq.pairs} pairs of frames kept points inside the {gate} mm gate of the "
                f"joint solve; it needs at least {MIN_PAIRS}"
            )
        rms = eq.rms
        visits.append(_Visit(angles.copy(), c.copy(), rms, eq.pairs))
        if len(visits) > 1 and rms > visits[-2].rms * (1.0 + JOINT_RISE_FRACTION):
            rises += 1
        else:
            rises = 0
        # What the frames can tell, from this pass's pairs.
        joined = eq.joined
        sensitivity = np.sqrt(eq.slope_squares / np.maximum(eq.lever_squares, 1e-300))
        held = (joined == 0) | (sensitivity < JOINT_MIN_SENSITIVITY)
        held[0] = False  # frame 0 is the anchor and no unknown
        smallest = float(np.linalg.eigvalsh(eq.hessian[count:, count:])[0])
        centre_sensitivity = (
            math.sqrt(max(smallest, 0.0) / eq.centre_displacement)
            if eq.centre_displacement > 0.0
            else 0.0
        )
        centre_held = centre_sensitivity < JOINT_MIN_SENSITIVITY
        reasons = []
        unpaired = [int(i) for i in np.flatnonzero(joined == 0)]
        if unpaired:
            reasons.append(f"{_frame_list(unpaired)} in no pair that kept points inside the gate")
        silent = [int(i) for i in np.flatnonzero(held & (joined > 0))]
        if silent:
            reasons.append(
                f"a turn about the axis changes the surfaces of {_frame_list(silent)} too little "
                f"to measure their angles (sensitivity {float(np.mean(sensitivity[silent])):.3f}, "
                f"under {JOINT_MIN_SENSITIVITY:g}; 0 for a surface of revolution about the axis)"
            )
        if centre_held:
            reasons.append(
                f"the centre cannot be measured (sensitivity {centre_sensitivity:.3f}, under "
                f"{JOINT_MIN_SENSITIVITY:g})"
            )
        if rises >= JOINT_RISES:
            outcome = "diverged"
            break
        if judging:
            break
        free = np.flatnonzero(
            np.concatenate([[False], ~held[1:], [not centre_held, not centre_held]])
        )
        if free.size == 0:
            outcome = "unobservable"
            break
        # Angles in millimetres of lever arm, so that every unknown has one unit.
        lever = math.sqrt(eq.lever_total / max(eq.weight_total, 1e-12))
        unit = np.where(free < count, lever, 1.0)
        reduced = eq.hessian[np.ix_(free, free)]
        scaled = reduced / np.outer(unit, unit)
        values = np.linalg.eigvalsh(scaled)
        if not values[-1] > 0.0:
            outcome = "unobservable"
            break
        ratio = float(values[0] / values[-1])
        step = np.zeros(size)
        if ratio >= JOINT_MIN_CONDITION:
            undetermined = None  # what the last step's matrix left open, not an earlier one's
            ridge = 1e-9 * max(1.0, float(np.max(np.diag(reduced))))
            reduced[np.diag_indices_from(reduced)] += ridge
            try:
                step[free] = _newton_step(reduced, eq.gradient[free])
            except np.linalg.LinAlgError:
                step[free] = math.nan
        else:
            values, vectors = np.linalg.eigh(scaled)
            kept = values >= JOINT_MIN_CONDITION * values[-1]
            along = vectors.T @ (eq.gradient[free] / unit)
            step[free] = -(vectors[:, kept] @ (along[kept] / values[kept])) / unit
            weight_in = np.max(np.abs(vectors[:, ~kept]), axis=1)
            involved = free[weight_in >= 0.2 * float(weight_in.max())]
            among = []
            if np.any(involved < count):
                among.append(_frame_list([int(i) for i in involved if i < count]))
            if np.any(involved >= count):
                among.append("the centre")
            undetermined = (
                f"{int((~kept).sum())} direction(s) of the normal matrix are under "
                f"{JOINT_MIN_CONDITION:g} of its largest eigenvalue (ratio {max(ratio, 0.0):.1e})"
                + (f", {' and '.join(among)} among them" if among else "")
                + ": the pairs do not determine them"
            )
        if not np.all(np.isfinite(step)):
            outcome = "diverged"
            break
        angles[1:] += step[1:count]
        shift = step[count] * e1 + step[count + 1] * e2
        c = c + shift
        angle_update = math.degrees(float(np.max(np.abs(step[1:count]))))
        centre_update = float(np.linalg.norm(shift))
        updates.append((angle_update, centre_update))
        steps = iteration
        report(
            f"  joint {iteration}/{len(gates)}: gate {gate} mm, {eq.pairs} pairs, weighted "
            f"residual {rms:.4f} mm; centre moved {centre_update:.4f} mm, angles "
            f"up to {angle_update:.4f} degrees"
        )
        if iteration - 1 >= final_gate_from and met(updates[-1]):
            if converged_at is None:
                converged_at = iteration
            finishing = stop_early
    if outcome == "diverged":
        best = min(range(len(visits)), key=lambda q: (visits[q].rms, -q))
        if best == 0:
            raise _RefinementFailed(
                "the joint solve diverged: its residual rose, or an update was not finite, "
                "from the first step and no iterate improved on the start"
            )
        angles, c = visits[best].angles, visits[best].centre
        kept_step = best
        last = final = visits[best]
    else:
        kept_step = steps
        last = visits[max(steps - 1, 0)]
        final = visits[steps] if len(visits) > steps else visits[-1]
        if outcome != "unobservable":
            converged = steps - 1 >= final_gate_from and met(updates[-1])
            outcome = "converged" if converged else "cap"
    final_update = updates[kept_step - 1] if kept_step >= 1 else None
    held_frames = tuple(int(i) for i in np.flatnonzero(held))
    if undetermined is not None:
        reasons.append(undetermined)
    why = "; ".join(reasons) if reasons else None
    report(
        f"  joint: {outcome} after {steps} of {len(gates)} steps"
        + (f" (kept step {kept_step})" if kept_step != steps else "")
        + (
            f" (converged at step {converged_at})"
            if converged_at is not None and converged_at != steps
            else ""
        )
        + f", weighted residual {visits[0].rms:.4f} mm at the start and {final.rms:.4f} mm at "
        + "the iterate kept"
        + (f"; held at their prior values: {why}" if why else "")
    )
    return _JointSolve(
        angles=angles,
        centre=c,
        rms=last.rms,
        pairs=last.pairs,
        outcome=outcome,
        steps=steps,
        kept_step=kept_step,
        converged_at_step=converged_at,
        final_angle_update_degrees=None if final_update is None else final_update[0],
        final_centre_update_mm=None if final_update is None else final_update[1],
        initial_rms=visits[0].rms,
        final_rms=final.rms,
        observable=why is None,
        observability=why,
        held_frames=held_frames,
        unpaired_frames=tuple(int(i) for i in np.flatnonzero(joined == 0)),
        single_pair_frames=int(np.sum(joined == 1)),
        mostly_held=len(held_frames) > JOINT_MAX_HELD_FRACTION * (count - 1),
    )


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

    The joint solve records how it ended and what the frames could not tell it.
    A subject the turn leaves unchanged (a ball or a cylinder on the axis) has no
    angles to measure: the model's own stand and the centre is refined alone.
    Where not even the centre can be measured, or the solve diverges from its
    first step, the model comes back unchanged.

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
        solve = _joint(surfaces, model.axis, centre, graph, per_turn, report)
        if solve.mostly_held:
            # The frames cannot tell one angle from another - the subject is a surface of
            # revolution about the axis, a ball or a cylinder standing on it - so what the
            # graph measured is noise. The model's own angles stand and the centre, which
            # such a subject still determines, is refined alone.
            report(
                "  joint: the frames carry too little information to measure the angles; they "
                "stay the model's and the centre is refined alone"
            )
            solve = _joint(surfaces, model.axis, centre, start, per_turn, report)
        if solve.outcome == "unobservable":
            raise _Unobservable(solve.observability or "nothing in the frames can be measured")
        angles, refined = solve.angles, solve.centre
        if not (np.all(np.isfinite(angles)) and np.all(np.isfinite(refined))):
            raise _RefinementFailed("the joint solve did not return finite values")
    except (_RefinementFailed, np.linalg.LinAlgError) as exc:
        reason = f"the refinement could not be carried through ({exc})"
        report(f"  angles and centre not refined: {reason}")
        unobservable = isinstance(exc, _Unobservable)
        return model, TurntableRefinement(
            refined=False,
            reason=reason,
            model_centre=model.centre,
            observable=False if unobservable else None,
            observability_reason=str(exc) if unobservable else None,
        )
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
        weighted_rms_mm=solve.rms,
        iterations=solve.steps,
        angle_pairs=graph_pairs,
        joint_pairs=solve.pairs,
        unanchored_frames=unanchored,
        joint_outcome=solve.outcome,
        joint_kept_step=solve.kept_step,
        joint_converged_at_step=solve.converged_at_step,
        joint_final_angle_update_degrees=solve.final_angle_update_degrees,
        joint_final_centre_update_mm=solve.final_centre_update_mm,
        joint_initial_rms_mm=solve.initial_rms,
        joint_final_rms_mm=solve.final_rms,
        observable=solve.observable,
        observability_reason=solve.observability,
        angles_refined=not solve.mostly_held,
        held_frames=len(solve.held_frames),
        unpaired_frames=len(solve.unpaired_frames),
        unpaired_frame_indices=solve.unpaired_frames,
        single_pair_frames=solve.single_pair_frames,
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
    object on a turntable, or overlap on one flat panel only. It is raised as
    well when the finished fit's own card refuses it (:func:`pair_lag_fault`).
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
    fault = pair_lag_fault(agreement, model.rate)
    if fault is not None:
        report(f"  refused as a turntable fit: {fault}")
        raise TurntableUnusable(fault)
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
