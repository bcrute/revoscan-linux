"""Capture to model, in one call, with an honest quality number attached.

Why this exists
---------------
Every piece of the reconstruction was built and tested separately: point-to-plane
alignment, revisit detection, pose-graph optimisation, fusion, meshing. Wiring
them together was left to whoever knew the order. That means the person holding
the scanner cannot run their own scan, which makes the whole thing useless to
them.

The quality number is the point
-------------------------------
This module always reports HELD-OUT CLOSURE ERROR, and that choice is the most
important thing in it.

Measured on a real two-lap capture of a model truck bed: per-pair alignment rmse
0.65, frame overlap 100%, self-agreement residuals around 2-3. Every internal
metric said the scan was healthy. The trajectory was wrong by 65 degrees after
one revolution and 139 after two.

Self-consistency cannot detect that. Registration optimises agreement between
frames, so measuring agreement afterwards is training error, and a drifted
trajectory is perfectly self-consistent. What exposes it is evidence the
optimiser never got to fit: revisited viewpoints, detected geometrically, half
of them withheld from the optimisation and used only to score it.

So a number printed by this module is a number the pipeline could not have
cheated. That is worth more than a smaller number that could.

What this does NOT do
---------------------
It cannot tell you the model is dimensionally correct. Held-out closure error
measures whether the trajectory is self-consistent WITH EVIDENCE IT DID NOT FIT,
which is a much stronger claim than self-consistency alone - but a systematic
depth-scale error produces a model that closes on itself perfectly and is
uniformly the wrong size. Only a caliper catches that.

It cannot register a sweep with no revisits. If the scanner never returns to a
viewpoint it already occupied, there is nothing to correct the chain against and
this reports that plainly rather than pretending. Coming back around to where
you started is a capture decision, not something software can supply.

Frames that cannot be placed are left out
-----------------------------------------
A frame the tracker refuses - its references disagree, none could be formed,
it carries no usable geometry - is DROPPED, as the live capture drops it: no
pose is estimated, interpolated or copied for it, and nothing downstream sees
it. The following frames are still offered, and each is placed only if the
tracker's own gates accept it against the adjacent placed frame, a keyframe or
the accepted model. The result names every dropped frame with the tracker's
refusal and its full evidence (:class:`DroppedFrame`), carries the positions of
the frames its poses belong to (:attr:`SweepReconstruction.placed`), and a
sweep is refused only when fewer than :data:`MIN_PLACED_FRAMES` frames could be
placed at all. On the hand-carried capture that prompted this (2026-08-28
10:59), frame 34, whose references put it 5.9 mm apart, used to refuse the whole
sweep; the sweep now places 129 of its 176 frames and leaves out 47 - 17
scattered through it, and the last 30, after the scanner lost the scene.

No physical unit is implied. Distances are in whatever the depth scale produced.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Final

from scanner3d.capture_sequence import BridgeBoundary
from scanner3d.errors import DoctorStatus, ScannerError
from scanner3d.geometry import Point, Rigid
from scanner3d.icp_plane import icp_point_to_plane
from scanner3d.posegraph import PoseEdge, edge_residuals, optimise_poses
from scanner3d.registration import icp
from scanner3d.revisit import detect_revisits

if TYPE_CHECKING:  # pragma: no cover - imported for types only
    # :mod:`scanner3d.tracking` and :mod:`scanner3d.relocalize` both express
    # their thresholds as multiples of this module's :data:`NOISE_FLOOR`, so
    # they import it and this module cannot import them back at module scope.
    # The one runtime use is a local import inside :func:`reconstruct_sweep`;
    # everything else here is a type.
    from scanner3d.dense_fit import DenseFrame
    from scanner3d.joint_refinement import JointRefinement
    from scanner3d.relocalize import LocalFit

SCHEMA_VERSION: Final = 1

#: Fraction of correspondences ICP keeps. Measured on real frames: the library
#: default of 0.6 recovers only 85% of the true rotation, because points far
#: from the axis move furthest between frames and are therefore the ones most
#: likely to be discarded as "too far" - and they are also the ones carrying the
#: rotation. 0.8 recovers 94%. Going to 1.0 is worse again, at 86%, because then
#: genuine outliers are kept.
DEFAULT_KEEP_FRACTION: Final = 0.8

#: Fewest verified revisits before the closure set is worth splitting. Below
#: this, holding half back leaves too few to score against and the reported
#: error would be noise wearing a decimal point.
MIN_CLOSURES_TO_SPLIT: Final = 4

#: Per-point measurement noise, measured on this scanner: repeated frames of a
#: stationary surface disagree by about this much. Every threshold below is
#: expressed as a multiple of it, because that is the quantity that makes them
#: portable to another scanner rather than to this one alone.
NOISE_FLOOR: Final = 0.65

#: Fewest placed frames a sweep is reconstructed from. Frames the tracker
#: refuses are left out; below this, nothing usable is left and the sweep is
#: refused (:class:`SweepFrameUnplaceable`).
MIN_PLACED_FRAMES: Final = 3

#: Dropped frames named individually in a sentence; the record lists them all.
DROPPED_NAMED: Final = 20

#: The failure type of a frame at a relocalization bridge whose predecessor was
#: itself dropped. The bridge's recorded transform relates the two frames, so
#: with no pose for the first it places nothing, and the pair is never fitted
#: across a reposition.
BRIDGE_PREDECESSOR_DROPPED_TYPE: Final = "bridge_predecessor_not_placed"

#: How often the pairwise alignment reports its count: every this many pairs
#: and at the last one, on both the serial and the parallel path, so that a
#: caller drawing a bar from the lines sees it move rather than sit at zero
#: for the whole of the longest stage.
PROGRESS_EVERY: Final = 10

#: How far the surface should travel between kept frames, as a multiple of the
#: noise floor.
#:
#: These bounds are CALIBRATED AGAINST OUTCOMES, not derived. An earlier version
#: of this constant was estimated from the object's radius and an assumed
#: geometry, and it was wrong in the worst way: it called the two best-measured
#: settings "too slow" and the worst one "good". What follows is the measured
#: relationship instead, where travel is the median measured by
#: :func:`frame_travel` and drift is held-out closure error per revolution:
#:
#:     travel   multiple   drift per lap
#:     1.7        2.6x        31.2 deg
#:     2.5        3.8x         0.5 deg
#:     3.8        5.8x        23.4 deg
#:     7.8       12.0x        65.2 deg
#:
#: Below about 2 the frames are so alike that each alignment measures noise more
#: than motion, and those errors accumulate over many more steps. Above about 6
#: alignment begins to fail outright, and by 12 it is badly wrong.
#:
#: HOW FAR TO TRUST THIS: four points, two captures, and the 2.5 row is from a
#: capture of the object in a different orientation, so it is not a clean
#: comparison with the rest. The band is deliberately drawn wider than the
#: points justify narrowing it to. It is guidance for turning a knob, not a
#: calibration.
TRAVEL_MIN_MULTIPLE: Final = 3.0
TRAVEL_MAX_MULTIPLE: Final = 9.0


def frame_travel(cloud: Sequence[Point], transform: Rigid) -> float:
    """Median distance the surface moved between two frames, in depth units.

    This is the quantity that decides whether a rotation speed is sensible, and
    it is deliberately NOT an angle. What matters to alignment is how far the
    surface moved relative to the sensor's noise, and a small object turning
    fast moves its surface less than a large one turning slowly at the same
    angular rate. Degrees are a property of the turntable; millimetres are a
    property of the problem.

    The median is used rather than the mean because points near the rotation
    axis barely move however fast it turns, and averaging them in would report
    a speed lower than what the geometry that carries the alignment actually
    experiences.
    """
    if not cloud:
        return 0.0
    moved = sorted(math.dist(point, transform.apply(point)) for point in cloud)
    return moved[len(moved) // 2]


def travel_verdict(travel: float) -> tuple[str, str]:
    """Turn a measured travel into a verdict and an instruction.

    Returns ``(verdict, advice)``. The advice names the physical action - turn
    the knob one way or the other - because that is what the person holding the
    scanner can actually do about it.
    """
    low = TRAVEL_MIN_MULTIPLE * NOISE_FLOOR
    high = TRAVEL_MAX_MULTIPLE * NOISE_FLOOR
    if travel <= 0.0:
        return ("no motion", "Nothing is moving. Is the turntable running?")
    if travel < low:
        return (
            "too slow",
            f"Frames are only {travel:.1f} apart, under the {low:.1f} that alignment "
            "needs to see motion rather than noise. Speed the rotation up.",
        )
    if travel > high:
        return (
            "too fast",
            f"Frames are {travel:.1f} apart, over the {high:.1f} where alignment starts "
            "to fail. Slow the rotation down.",
        )
    return ("good", f"{travel:.1f} between frames is in the band that registers well.")


class PipelineNotAllowed(ScannerError):
    """A reconstruction was requested that this module refuses to attempt."""

    status = DoctorStatus.UNSUPPORTED_MODE


@dataclass(frozen=True, slots=True)
class DroppedFrame:
    """A frame the tracker could not place, and why. It is left out, never estimated.

    A missing pose must not be manufactured - the previous pose repeated, an
    interpolation between neighbours - because that produces a chain that looks
    complete and is wrong exactly where the evidence ran out. So the frame is
    dropped, and this is the record of it: its position in the sweep as
    offered, the tracker's failure type and one-line refusal, and ``decision``,
    the full :meth:`~scanner3d.tracking.TrackDecision.as_dict` record - every
    candidate tried, every gate and every measurement, the evidence the old
    whole-sweep refusal carried. ``decision`` is None only for a frame at a
    relocalization bridge whose predecessor was dropped: no placement was
    attempted for it (see :data:`BRIDGE_PREDECESSOR_DROPPED_TYPE`).
    """

    frame: int
    failure_type: str
    message: str
    decision: Mapping[str, object] | None = None

    def as_dict(self) -> dict[str, object]:
        return {
            "frame": self.frame,
            "failure_type": self.failure_type,
            "message": self.message,
            "decision": None if self.decision is None else dict(self.decision),
        }


class SweepFrameUnplaceable(PipelineNotAllowed):
    """Too few of the sweep's frames could be placed to reconstruct anything.

    Frames the tracker refuses are dropped (:class:`DroppedFrame`) and the rest
    are reconstructed; this is raised only when fewer than
    :data:`MIN_PLACED_FRAMES` frames are left, which includes a sweep where no
    frame could even anchor it. :attr:`dropped` carries every refusal with its
    evidence; :attr:`frame` and :attr:`decision` are the first one's.
    """

    def __init__(
        self, dropped: Sequence[DroppedFrame], placed: Sequence[int], message: str
    ) -> None:
        super().__init__(message)
        #: Every frame that could not be placed, in sweep order.
        self.dropped = tuple(dropped)
        #: Positions in the sweep of the frames that were placed.
        self.placed = tuple(placed)
        #: Position of the first frame that could not be placed, and its
        #: tracker record: every candidate tried, every gate and measurement.
        self.frame = self.dropped[0].frame if self.dropped else None
        self.decision = self.dropped[0].decision if self.dropped else None


@dataclass(frozen=True, slots=True)
class ClosureScore:
    """How well a trajectory agrees with revisits it was never given.

    ``held_out`` is the count of constraints withheld from the optimisation.
    When it is zero, the errors below are training error and say very little;
    the flag exists so a caller cannot mistake one for the other.
    """

    median_error_radians: float
    worst_error_radians: float
    held_out: int
    used_for_fitting: int

    @property
    def is_held_out(self) -> bool:
        return self.held_out > 0

    def as_dict(self) -> dict[str, object]:
        return {
            "median_error_degrees": math.degrees(self.median_error_radians),
            "worst_error_degrees": math.degrees(self.worst_error_radians),
            "held_out": self.held_out,
            "used_for_fitting": self.used_for_fitting,
            "is_held_out": self.is_held_out,
        }


@dataclass(frozen=True, slots=True)
class SweepReconstruction:
    """Poses for one sweep, and what the evidence says about them.

    ``poses`` are for the PLACED frames only, one each, in sweep order;
    :attr:`positions` says which frame of the sweep each belongs to, and
    ``frames`` counts every frame offered. A consumer pairing poses with
    clouds or raw frames takes the placed subset through :attr:`positions`,
    never by assuming one pose per frame.
    """

    poses: tuple[Rigid, ...]
    frames: int
    revisits_found: int
    chained_score: ClosureScore | None
    optimised_score: ClosureScore | None
    optimised: bool
    converged: bool
    limitations: tuple[str, ...]
    #: Which recorded relocalization bridges were used INSTEAD of fitting an
    #: adjacent pair, named by the segment each came from. Empty for every
    #: ordinary capture, and absent from :meth:`as_dict` when it is empty, so a
    #: sweep with no reposition produces byte-for-byte the record it always did.
    bridges: tuple[str, ...] = ()
    #: What :mod:`scanner3d.tracking` decided while building the sequential
    #: chain: the schema-versioned policy it ran under, the keyframes it ended
    #: with, how many frames each kind of reference placed, and how many of
    #: those were model-only rescues. Present on every reconstruction, because
    #: the live capture and this path share that policy and a reader comparing
    #: the two has to be able to see it rather than assume it.
    tracking: Mapping[str, object] | None = None
    #: Positions in the sweep of the frames ``poses`` place, ascending, one per
    #: pose. None means every frame, in order - what a registration that places
    #: every frame, like the turntable model, need not spell out.
    placed: tuple[int, ...] | None = None
    #: The frames the tracker could not place, which nothing here uses.
    dropped: tuple[DroppedFrame, ...] = ()
    #: What the last stage (:mod:`scanner3d.joint_refinement`) did, or why not.
    #: None for a registration made without it.
    joint_refinement: JointRefinement | None = None
    #: For a capture scanned in pieces (:mod:`scanner3d.pieces`), what became
    #: of each piece: the anchor, joined live, joined offline, or left out, with
    #: its evidence. Empty for a sweep, and then absent from :meth:`as_dict`.
    pieces: tuple[Mapping[str, object], ...] = ()

    @property
    def positions(self) -> tuple[int, ...]:
        """The position in the sweep of each pose's frame, one per pose."""
        return self.placed if self.placed is not None else tuple(range(len(self.poses)))

    @property
    def placed_frames(self) -> int:
        return len(self.poses)

    def placement_statement(self) -> str:
        """How many frames were placed, and which were left out."""
        if not self.dropped:
            return f"placed all {self.frames} frames"
        named = ", ".join(str(item.frame) for item in self.dropped[:DROPPED_NAMED])
        more = (
            f" and {len(self.dropped) - DROPPED_NAMED} more"
            if len(self.dropped) > DROPPED_NAMED
            else ""
        )
        return (
            f"placed {self.placed_frames} of {self.frames} frames; {len(self.dropped)} could not "
            f"be placed and were left out: {named}{more}"
        )

    @property
    def improvement_factor(self) -> float | None:
        """How much optimisation reduced held-out error. None if unmeasurable."""
        before, after = self.chained_score, self.optimised_score
        if before is None or after is None or not after.is_held_out:
            return None
        if after.median_error_radians <= 0.0:
            return math.inf
        return before.median_error_radians / after.median_error_radians

    def as_dict(self) -> dict[str, object]:
        payload: dict[str, object] = {
            "schema_version": SCHEMA_VERSION,
            "frames": self.frames,
            "revisits_found": self.revisits_found,
            "optimised": self.optimised,
            "converged": self.converged,
            "chained": self.chained_score.as_dict() if self.chained_score else None,
            "optimised_score": self.optimised_score.as_dict() if self.optimised_score else None,
            "improvement_factor": self.improvement_factor,
            "limitations": list(self.limitations),
        }
        if self.bridges:
            payload["relocalization_bridges"] = list(self.bridges)
        if self.tracking is not None:
            payload["tracking"] = dict(self.tracking)
        if self.dropped:
            # Only when a frame was left out, so a sweep that placed every
            # frame produces the record it always did.
            payload["placed_frames"] = list(self.positions)
            payload["dropped_frames"] = [item.as_dict() for item in self.dropped]
        if self.joint_refinement is not None:
            payload["joint_refinement"] = self.joint_refinement.as_dict()
        if self.pieces:
            payload["pieces"] = [dict(piece) for piece in self.pieces]
        return payload


@dataclass(frozen=True, slots=True)
class _PairSettings:
    """Everything a worker needs to align one pair, and nothing it does not.

    Kept separate from the clouds so the settings are one small picklable object
    rather than something reconstructed per pair.
    """

    point_to_plane: bool
    backend: str
    max_correspondence_distance: float
    voxel_size: float
    keep_fraction: float
    #: The fraction of the noise floor the residual must stop moving by before
    #: the fit counts as settled - :data:`scanner3d.tracking.CONVERGENCE_NOISE_FRACTION`,
    #: carried here so a pair pre-fitted in a worker process is solved under the
    #: identical convergence setting the tracker would have solved it under.
    #: Without it the offline path and the live path would judge the same pair's
    #: ``converged`` flag differently, which is now a hard gate.
    convergence_noise_fraction: float


def _fit_pair(job: tuple[_PairSettings, Sequence[Point], Sequence[Point]]) -> LocalFit | None:
    """Align one pair. Module-level and taking a single argument so it pickles.

    ``multiprocessing.Pool.map`` needs a top-level function and one argument;
    a closure over the settings would not survive being sent to a subprocess.

    Returns the WHOLE fit rather than its transform, because the tracker that
    consumes it judges a fit on its residual, convergence and matched and used
    fractions, and a transform alone throws all of that away. ``None`` when ICP
    refused the pair outright - a singular flat panel is the ordinary cause -
    which is information about the pair and is handled by the tracker like any
    other candidate that could not be formed.

    ``source`` and ``target`` must already be the bounded clouds the tracker
    itself would have used - :func:`scanner3d.tracking.bounded_source` and
    :func:`scanner3d.tracking.retained_cloud` - and the convergence setting is
    the tracker's own. A pre-fit solved on different points, or settled against
    a different threshold, is a fit of a different problem, and the whole reason
    to hand it in is that it is the same one.
    """
    from scanner3d.tracking import convergence_tolerance

    settings, source, target = job
    if not source or not target:
        # A frame with no usable points - the object out of view, an empty
        # depth frame - has no pair to fit, and the tracker refuses it anyway.
        return None
    tolerance = convergence_tolerance(target, fraction=settings.convergence_noise_fraction)
    try:
        if settings.point_to_plane:
            return icp_point_to_plane(
                source,
                target,
                tolerance=tolerance,
                max_correspondence_distance=settings.max_correspondence_distance,
                voxel_size=settings.voxel_size,
                keep_fraction=settings.keep_fraction,
                backend=settings.backend,
            )
        return icp(
            source,
            target,
            tolerance=tolerance,
            max_correspondence_distance=settings.max_correspondence_distance,
            voxel_size=settings.voxel_size,
            keep_fraction=settings.keep_fraction,
            backend=settings.backend,
        )
    except ScannerError:
        return None
    except ValueError, ArithmeticError:
        return None


def _validated_bridges(
    bridges: Sequence[BridgeBoundary] | None, frames: int
) -> dict[int, BridgeBoundary]:
    """The bridges as a position lookup, or a refusal naming what was wrong.

    Validated here rather than trusted, because a bridge REPLACES a measurement:
    a position outside the sweep, a duplicate, or one at the very first frame
    would either be silently ignored or silently displace a pair that should
    have been fitted, and both are the kind of quiet wrongness this pipeline
    exists to refuse.
    """
    if not bridges:
        return {}
    placed: dict[int, BridgeBoundary] = {}
    for bridge in bridges:
        if not 1 <= bridge.position < frames:
            raise PipelineNotAllowed(
                f"{bridge.source} bridges position {bridge.position} of a {frames}-frame sweep; "
                "a boundary sits between two frames that are both in it"
            )
        if bridge.position in placed:
            raise PipelineNotAllowed(
                f"{bridge.source} and {placed[bridge.position].source} both bridge position "
                f"{bridge.position}; a pair has one relationship"
            )
        placed[bridge.position] = bridge
    return placed


def _bridge_names(boundaries: dict[int, BridgeBoundary]) -> tuple[str, ...]:
    return tuple(boundaries[position].source for position in sorted(boundaries))


def _bridge_limitations(boundaries: dict[int, BridgeBoundary]) -> tuple[str, ...]:
    """What a reader has to be told about a sweep that was repositioned.

    First in the list, ahead of every other limitation, because it changes what
    the score below it means: the sequential chain is no longer entirely
    measured from this data, and the parts of it that are not came from a
    decision made live, under thresholds recorded elsewhere.
    """
    if not boundaries:
        return ()
    named = ", ".join(f"{boundaries[p].source} at frame {p}" for p in sorted(boundaries))
    limitations = [
        f"This sweep was REPOSITIONED {len(boundaries)} time(s) mid-capture ({named}). At each "
        "of those positions the relative transform came from a recorded relocalization decided "
        "during the capture, and the pair was NOT fitted here. The chain is therefore only as "
        "good as those decisions, whose own evidence and thresholds are in each segment's "
        "bridge record.",
    ]
    for position in sorted(boundaries):
        limitations.extend(boundaries[position].limitations)
    return tuple(limitations)


def _dropped_limitations(dropped: Sequence[DroppedFrame], frames: int) -> tuple[str, ...]:
    """What a reader has to be told about frames that were left out.

    First in the list, with the bridges, because it changes what every number
    after it describes: fewer frames than were captured.
    """
    if not dropped:
        return ()
    named = "; ".join(f"{item.frame} ({item.failure_type})" for item in dropped[:DROPPED_NAMED]) + (
        f"; and {len(dropped) - DROPPED_NAMED} more" if len(dropped) > DROPPED_NAMED else ""
    )
    return (
        f"LEFT OUT {len(dropped)} of {frames} frames, which the tracker could not place: "
        f"{named}. No pose was estimated, interpolated or copied for them, and everything "
        f"here - revisits, the pose graph, the joint refinement, and whatever fuses or "
        f"exports these poses - uses the {frames - len(dropped)} placed frames only. Frame "
        "numbers are positions in the sweep as offered; each refusal and its evidence is "
        "in the record.",
    )


def _refine_jointly(
    clouds: Sequence[Sequence[Point]],
    poses: Sequence[Rigid],
    *,
    enabled: bool,
    backend: str,
    report: Callable[[str], None],
    dense: bool = False,
) -> tuple[tuple[Rigid, ...], JointRefinement]:
    """The last stage: every pose refined together, adopted only on held-out evidence."""
    from scanner3d.joint_refinement import refine_poses, skipped

    reason = None
    if not enabled:
        reason = "it was not requested"
    elif dense:
        reason = (
            "the frames were placed by the dense fit, and this refinement fits thinned clouds "
            "pair by pair with the fit the dense one replaces"
        )
    if reason is not None:
        report(f"joint refinement not run: {reason}")
        return tuple(poses), skipped(reason, len(clouds))
    return refine_poses(clouds, poses, backend=backend, on_progress=report)


def _score(poses: Sequence[Rigid], held: Sequence[PoseEdge], used: int) -> ClosureScore:
    errors = sorted(r.rotation_error_radians for r in edge_residuals(poses, held))
    return ClosureScore(
        median_error_radians=errors[len(errors) // 2] if errors else 0.0,
        worst_error_radians=errors[-1] if errors else 0.0,
        held_out=len(held),
        used_for_fitting=used,
    )


def reconstruct_sweep(
    clouds: Sequence[Sequence[Point]],
    *,
    keep_fraction: float = DEFAULT_KEEP_FRACTION,
    max_correspondence_distance: float = 12.0,
    voxel_size: float = 1.5,
    point_to_plane: bool = True,
    backend: str = "python",
    workers: int = 1,
    robust: bool = True,
    min_index_gap: int | None = None,
    max_candidates: int = 60,
    iterations: int = 400,
    bridges: Sequence[BridgeBoundary] | None = None,
    joint_refinement: bool = True,
    on_progress: object = None,
    dense_frame: Callable[[int], DenseFrame] | None = None,
) -> SweepReconstruction:
    """Register one sweep, and score it against evidence it was not given.

    ``dense_frame`` turns the tracker's dense fit on: given a position in
    ``clouds`` it returns that frame as its depth image holds it
    (:func:`scanner3d.dense_fit.dense_frame`), and every frame is then placed
    by :mod:`scanner3d.dense_fit` against the images of its references
    instead of by the thinned-cloud fit. It is asked for each frame once, in
    order, as the frame is offered, and again afterwards for the two frames of
    each closure tried, so a caller need not hold a sweep's images at once.
    Adjacent pairs are then not fitted up front (see
    :meth:`scanner3d.tracking.IncrementalTracker.offer`). The stages after
    the tracker change with it. Revisits are the pairs the chain itself has
    looking at the same place, each believed only when the dense fit holds
    it (:func:`scanner3d.dense_track.dense_closures`), and not the pairs
    whose depth images look alike: along a part that does not change along
    its length all of them do, and the thinned fit verifies them. The joint
    refinement is not run: it fits thinned clouds pair by pair with the fit
    the dense one replaces, and measured 2026-11-11 from frames placed at
    the truth its passes moved them 0.2 to 0.7 mm. ``None``, the default, is
    the pipeline as it was.

    ``point_to_plane`` selects the matcher. Measured on a real capture, the
    point-to-point default drifts 14.4 degrees per lap where point-to-plane
    drifts 2.6, because point-to-point is insensitive to motion along a surface
    and a rotation moves distant points along the surface. It is left switchable
    because that finding is one object on one scanner, not a law.

    Revisits are detected geometrically, so nothing here assumes a turntable, an
    angular step, or any particular capture path. A sweep taken by walking
    around an object and one taken by turning it are the same problem.

    ``bridges`` names the positions where this sweep was REPOSITIONED mid-capture
    and supplies the relative transform recorded for each, from
    :func:`scanner3d.capture_sequence.read_capture_sequence`. At such a position
    the pair is not fitted: the two frames are not a small step apart, and ICP
    handed them returns a confident, small residual for a transform that is
    nonsense. The recorded transform is used instead and enters the graph as a
    protected sequential edge, exactly like a fitted one. With no bridges - every
    ordinary capture, and every capture taken before pausing existed - this
    fits precisely the pairs it always did, in the same order.

    ``backend`` selects the compute path and defaults to the pure-Python one, so
    the answer is the reference answer unless a caller asks otherwise. ``workers``
    spreads the pairwise alignments over processes: frame *i* against *i-1*
    depends on no other pair's result, so they are independent even though the
    poses they compose into are not. Neither changes the answer, and both are
    reported rather than assumed - a run whose speed cannot be attributed to a
    setting is a run whose timing means nothing.

    A frame the tracker refuses is left out and recorded (:class:`DroppedFrame`),
    and the frames after it are still offered; everything after placement -
    revisits, the pose graph, the joint refinement - works on the placed frames
    only, in sweep order. A frame at a bridge whose predecessor was dropped is
    dropped too: the recorded transform relates it to a frame with no pose, and
    the pair is never fitted across a reposition. Raises
    :class:`SweepFrameUnplaceable` only when fewer than
    :data:`MIN_PLACED_FRAMES` frames could be placed. ``min_index_gap`` counts
    placed frames; its default is a function of how many were placed. So do the
    joint refinement's neighbour lags and revisit gap: two frames either side of
    a dropped one are neighbours there, one apart.

    The last stage refines every pose together from point-to-plane residuals
    over neighbouring and revisiting pairs (:mod:`scanner3d.joint_refinement`),
    and returns the refined poses only when revisit pairs it withheld agree
    with them better. ``joint_refinement=False`` skips it; so does the
    pure-python backend, which it cannot run on. What it did, or why it did not,
    is in :attr:`SweepReconstruction.joint_refinement` and the limitations.
    """
    if len(clouds) < 3:
        raise PipelineNotAllowed(f"a sweep needs at least three frames, got {len(clouds)}")
    if not 0.0 < keep_fraction <= 1.0:
        raise PipelineNotAllowed(f"keep_fraction must be in (0, 1], got {keep_fraction}")
    boundaries = _validated_bridges(bridges, len(clouds))

    def report(message: str) -> None:
        if callable(on_progress):
            on_progress(message)

    matcher = "point-to-plane" if point_to_plane else "point-to-point"
    report(f"aligning {len(clouds)} frames ({matcher}, backend={backend}, workers={workers})")
    from scanner3d.tracking import DEFAULT_POLICY, bounded_source, retained_cloud

    settings = _PairSettings(
        point_to_plane=point_to_plane,
        backend=backend,
        max_correspondence_distance=max_correspondence_distance,
        voxel_size=voxel_size,
        keep_fraction=keep_fraction,
        convergence_noise_fraction=DEFAULT_POLICY.convergence_noise_fraction,
    )
    # The positions this run FITS, which is every adjacent pair except the ones
    # a recorded bridge already answers. With no bridges this is the whole range
    # and ``pairs`` is the identical list, in the identical order, that this
    # function has always built.
    fitted = (
        [i for i in range(1, len(clouds)) if i not in boundaries] if dense_frame is None else []
    )
    # The IDENTICAL two clouds the tracker's own adjacent candidate would be
    # built from: the offered frame thinned to the candidate source budget, and
    # the previous frame thinned exactly as the tracker retains it. An offline
    # cloud is denser than a live preview frame, so without this the pre-fit
    # would be a different solve from the one being handed in.
    pairs = [
        (bounded_source(clouds[i], DEFAULT_POLICY), retained_cloud(clouds[i - 1], DEFAULT_POLICY))
        for i in fitted
    ]
    if boundaries:
        report(f"  {len(boundaries)} recorded relocalization bridge(s); those pairs are NOT fitted")

    fits: list[LocalFit | None] = []
    if workers > 1:
        # Each pair is independent, so they parallelise even though the poses
        # they compose into are strictly sequential. Composition happens after,
        # in order, so the result cannot depend on completion order.
        import multiprocessing

        try:
            with multiprocessing.Pool(processes=workers) as pool:
                # imap rather than map: the same order, but each fit is handed
                # back as it completes, so the count below can be reported.
                jobs = [(settings, s, t) for s, t in pairs]
                for position, fit in enumerate(pool.imap(_fit_pair, jobs), start=1):
                    fits.append(fit)
                    if position % PROGRESS_EVERY == 0 or position == len(pairs):
                        report(f"  aligned {position}/{len(pairs)}")
            report(f"  aligned {len(fits)} pairs across {workers} workers")
        except RuntimeError as exc:
            # Python 3.14 defaults to forkserver on Linux, which re-imports the
            # caller's __main__. A caller without an `if __name__ == "__main__"`
            # guard therefore cannot spawn workers at all. Falling back keeps
            # their scan alive - but SILENTLY falling back would make their next
            # timing meaningless, so this says so as loudly as it can.
            report(
                f"  WORKERS UNAVAILABLE, running single-process instead: {exc.__class__.__name__}. "
                'Wrap the call in `if __name__ == "__main__":` to use multiple processes.'
            )
            fits = []
    if not fits and pairs:
        for position, (source, target) in enumerate(pairs, start=1):
            fits.append(_fit_pair((settings, source, target)))
            if position % PROGRESS_EVERY == 0 or position == len(pairs):
                report(f"  aligned {position}/{len(pairs)}")

    # Back into position order. The adjacent fits above are only ONE of the
    # candidates each frame is placed from - see :mod:`scanner3d.tracking` - and
    # they are computed here, up front and across processes, because an adjacent
    # pair depends on no other pair even though the poses they compose into are
    # strictly sequential. Everything after this point is sequential, so a run
    # with workers and a run without reach the identical chain.
    fitted_at = dict(zip(fitted, fits, strict=True))
    from scanner3d.tracking import IncrementalTracker

    tracker = IncrementalTracker(
        backend=backend,
        point_to_plane=point_to_plane,
        max_correspondence_distance=max_correspondence_distance,
        voxel_size=voxel_size,
        keep_fraction=keep_fraction,
        dense=dense_frame is not None,
    )
    from scanner3d.tracking import TRACK_NO_CANDIDATE_TYPE, TrackDecision

    report(f"placing {len(clouds)} frames against keyframes and the accepted model")
    decisions: list[TrackDecision] = []
    # Positions in the sweep of the frames placed, and of those left out. Every
    # index below this loop counts PLACED frames; ``placed`` maps it back.
    placed: list[int] = []
    dropped: list[DroppedFrame] = []
    used_bridges: dict[int, BridgeBoundary] = {}
    # What each adjacent check concluded, and the frames it changed the
    # candidates of; see :meth:`scanner3d.tracking.IncrementalTracker._check_adjacent`.
    checks: Counter[str] = Counter()
    checks_acted: list[dict[str, object]] = []
    for index in range(len(clouds)):
        # Whether the frame before this one was placed: the pre-fit is of this
        # frame onto that one, which is the tracker's previous accepted frame
        # only then. After a dropped frame the tracker fits against its own last
        # placed frame instead, exactly as the live capture does.
        follows = bool(placed) and placed[-1] == index - 1
        if index in boundaries and placed:
            if not follows:
                # The recorded transform relates this frame to one that has no
                # pose, so it places nothing; and the pair across a reposition
                # is never fitted, so there is nothing else to place it by.
                dropped.append(
                    DroppedFrame(
                        index,
                        BRIDGE_PREDECESSOR_DROPPED_TYPE,
                        f"the relocalization bridge {boundaries[index].source} places this "
                        f"frame relative to frame {index - 1}, which was not placed, so the "
                        "recorded transform places nothing and the pair across the "
                        "reposition is not fitted",
                    )
                )
                report(
                    f"  frame {index} could not be placed and is left out: {dropped[-1].message}"
                )
                continue
            # The pair is NOT fitted. The two frames are not a small step apart,
            # and the transform recorded live is what places this one; the
            # tracker continues from there against the same accepted model.
            decision = tracker.seed(
                clouds[index],
                tracker.poses[-1].compose(boundaries[index].transform),
                dense=None if dense_frame is None else dense_frame(index),
            )
        else:
            decision = tracker.offer(
                clouds[index],
                adjacent_fit=fitted_at.get(index) if follows else None,
                dense=None if dense_frame is None else dense_frame(index),
            )
            check = decision.adjacent_check
            if check is not None:
                checks[check.verdict] += 1
                if check.acted:
                    checks_acted.append({"frame": index, "verdict": check.verdict})
        if not decision.accepted or decision.pose is None:
            # Left out, as the live capture leaves it out: a refusal mutates
            # nothing in the tracker, so the next frame is offered against the
            # same accepted model, keyframes and last placed frame.
            dropped.append(
                DroppedFrame(
                    index,
                    decision.failure_type or TRACK_NO_CANDIDATE_TYPE,
                    decision.message(),
                    decision.as_dict(),
                )
            )
            report(f"  frame {index} could not be placed and is left out: {decision.message()}")
            continue
        if index in boundaries and placed:
            used_bridges[index] = boundaries[index]
        decisions.append(decision)
        placed.append(index)
        if index and index % 25 == 0:
            report(f"  placed {index}/{len(clouds) - 1}")

    if len(placed) < MIN_PLACED_FRAMES:
        first = (
            f" The first refusal, frame {dropped[0].frame}: {dropped[0].message}" if dropped else ""
        )
        raise SweepFrameUnplaceable(
            dropped,
            placed,
            f"only {len(placed)} of the {len(clouds)} frames could be placed, fewer than the "
            f"{MIN_PLACED_FRAMES} a sweep is reconstructed from; the other {len(dropped)} were "
            f"refused by the tracker.{first}",
        )
    if dropped:
        report(
            f"  placed {len(placed)} of {len(clouds)} frames; {len(dropped)} could not be placed "
            "and are left out"
        )

    poses: list[Rigid] = [decision.pose for decision in decisions if decision.pose is not None]
    # Everything from here on sees the placed frames only, in sweep order.
    kept: list[Sequence[Point]] = [clouds[index] for index in placed]
    # An edge's transform carries frame i's coordinates into frame j's
    # (:class:`~scanner3d.posegraph.PoseEdge`), so the chain's own step from
    # one placed frame to the next is the later pose inverted after the
    # earlier one. Until 2026-11-11 this was the other way round (the later
    # frame carried into the earlier), which the pose graph reads as every
    # step taken backwards: handed a true orbit and true revisits it moved
    # the frames 242 mm. The held-out check threw most such results away,
    # which is why it was not seen; it compares rotations only, and on a
    # straight pass it kept them.
    edges: list[PoseEdge] = [
        PoseEdge(index - 1, index, poses[index].inverse().compose(poses[index - 1]), 1.0)
        for index in range(1, len(poses))
    ]
    origins = Counter(decision.origin for decision in decisions)
    report("  placed by " + ", ".join(f"{count} {origin}" for origin, count in origins.items()))
    tracking = {
        **tracker.record(),
        "origins": dict(origins),
        "rescues": sum(1 for decision in decisions if decision.rescue),
        # Counted apart from ``rescues``. A model-only rescue and a bounded
        # coarse recovery are different events - one is the model placing a
        # frame the previous one could not, the other is a coarse search
        # placing a frame no ordinary reference agreed on - and a reader
        # comparing a reconstruction with the capture that produced it needs to
        # see which of the two carried the sweep.
        "coarse_recoveries": sum(
            1
            for decision in decisions
            if decision.recovery is not None and decision.recovery.accepted
        ),
        # PER FRAME, not only the totals. Two runs that placed the same number
        # of frames against the same number of models did not necessarily make
        # the same decisions, and an aggregate count cannot tell the difference
        # - which is exactly what the backend-equivalence test needs to assert
        # and what round 1 could only assert around.
        #
        # ``frame`` is the position in the sweep; the dropped frames are listed
        # apart, with their refusals, in :attr:`SweepReconstruction.dropped`.
        "placements": [
            {
                "frame": position,
                "origin": decision.origin,
                "rescue": decision.rescue,
                "recovered": decision.recovery is not None and decision.recovery.accepted,
                "keyframes": list(decision.keyframes),
            }
            for position, decision in zip(placed, decisions, strict=True)
        ],
    }
    if dropped:
        tracking["dropped"] = [item.frame for item in dropped]
    # Only where a check ran, so a sweep that never reached one produces the
    # record it always did.
    if checks:
        tracking["adjacent_checks"] = dict(checks)
        tracking["adjacent_checks_acted"] = checks_acted

    gap = min_index_gap if min_index_gap is not None else max(8, len(kept) // 8)
    report("looking for revisited viewpoints")
    if gap >= len(kept):
        # No two of the placed frames are ``gap`` apart, so no pair could be a
        # revisit; asking would be refused, and so would the whole sweep.
        closures = []
    elif dense_frame is None:
        revisits = detect_revisits(kept, min_index_gap=gap, max_candidates=max_candidates)
        closures = list(revisits.pose_edges())
    else:
        from scanner3d.dense_track import dense_closures

        found = dense_closures(
            poses,
            kept,
            lambda at: dense_frame(placed[at]),
            min_index_gap=gap,
            max_candidates=max_candidates,
            backend=backend,
        )
        closures = list(found.pose_edges())
        tracking["dense_closures"] = found.as_dict()
        report(
            f"  the chain offered {found.offered} pairs, {found.tried} were fitted"
            + "".join(f", {count} refused ({why})" for why, count in found.refused.items())
        )
    report(f"  {len(closures)} verified revisits")

    limitations: list[str] = [
        *_dropped_limitations(dropped, len(clouds)),
        *_bridge_limitations(used_bridges),
    ]
    if len(closures) < MIN_CLOSURES_TO_SPLIT:
        final, refinement = _refine_jointly(
            kept,
            poses,
            enabled=joint_refinement,
            backend=backend,
            report=report,
            dense=dense_frame is not None,
        )
        limitations.append(
            f"Only {len(closures)} revisits were found, fewer than the {MIN_CLOSURES_TO_SPLIT} "
            "needed to withhold any. The chain was NOT corrected and NOT scored: with no "
            "revisited viewpoint there is nothing a drifting trajectory can be caught against. "
            "Capture a path that returns to where it started."
            if not refinement.adopted
            else f"Only {len(closures)} revisits were verified, fewer than the "
            f"{MIN_CLOSURES_TO_SPLIT} needed to withhold any, so the pose graph did not run and "
            "there is NO held-out closure score. The joint refinement below corrected the chain "
            "against revisits it found by overlap, and judged itself on ones it withheld."
        )
        limitations.append(refinement.statement())
        return SweepReconstruction(
            poses=final,
            revisits_found=len(closures),
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=tuple(limitations),
            joint_refinement=refinement,
            frames=len(clouds),
            bridges=_bridge_names(used_bridges),
            tracking=tracking,
            placed=tuple(placed),
            dropped=tuple(dropped),
        )

    # Half the closures are withheld. Scoring against constraints the optimiser
    # was given would be training error - the exact mistake that let a
    # 65-degree drift look healthy on every other metric.
    train = closures[0::2]
    held = closures[1::2]
    before = _score(poses, held, len(train))

    report(f"optimising against {len(train)} revisits, holding {len(held)} back")
    # Sequential edges are protected because they carry a systematic bias, not
    # random disagreement, and robust rejection can misfire on them. Closures
    # are left exposed deliberately: a false revisit looks perfect locally - on
    # real data, five of them had BETTER rmse than the true ones - so the only
    # place the lie is visible is in disagreement with the consensus.
    protected = [PoseEdge(e.i, e.j, e.transform, e.weight, protected=True) for e in edges]
    result = optimise_poses(
        poses, protected + train, anchor=0, iterations=iterations, robust=robust
    )
    after = _score(list(result.poses), held, len(train))

    rejected = getattr(result, "rejected_edges", ())
    if rejected:
        report(f"  robust fitting rejected {len(rejected)} closure(s) as inconsistent")
        limitations.append(
            f"Robust fitting rejected {len(rejected)} closure constraint(s) as inconsistent "
            "with the consensus. A rejected closure is usually a false revisit - two views "
            "that a failed alignment claimed were the same. Inspect them before trusting a "
            "scan where many were dropped."
        )
    limitations.extend(
        [
            "Held-out closure error is the strongest number here, but it is not accuracy. "
            "A systematic depth-scale error produces a model that closes on itself perfectly "
            "and is uniformly the wrong size; only a caliper catches that.",
            "Revisits are verified by aligning raw frames, so a genuinely repeated viewpoint "
            "is required. An object that changed between passes - shifted, relit, or handled - "
            "breaks that assumption silently.",
            *result.limitations[:2],
        ]
    )
    # The held-out set exists to judge the answer, so use it. If optimisation
    # made agreement with constraints it never saw WORSE, the chain was better
    # and handing back the optimised poses would be knowingly returning the
    # worse of two measured options. Measured on a real sweep: chained 2.7
    # degrees, optimised 22.8, because false revisits survived rejection.
    #
    # This is only defensible because the comparison is held-out. Judged on
    # training error the optimised poses always win, by construction, and this
    # branch would never fire on the case it exists for.
    optimisation_helped = after.median_error_radians <= before.median_error_radians
    if not optimisation_helped:
        limitations.insert(
            0,
            f"OPTIMISATION REJECTED: it made held-out agreement WORSE "
            f"({math.degrees(before.median_error_radians):.3f} -> "
            f"{math.degrees(after.median_error_radians):.3f} degrees), so the CHAINED poses "
            "were returned instead. The usual cause is a false revisit that survived "
            "rejection - two views a failed alignment claimed were the same. The chain is "
            "not thereby good; it is only the better of two measured options.",
        )
    final, refinement = _refine_jointly(
        kept,
        list(result.poses) if optimisation_helped else poses,
        enabled=joint_refinement,
        backend=backend,
        report=report,
        dense=dense_frame is not None,
    )
    limitations.append(refinement.statement())
    return SweepReconstruction(
        poses=final,
        revisits_found=len(closures),
        chained_score=before,
        optimised_score=after,
        optimised=optimisation_helped,
        converged=result.converged,
        limitations=tuple(limitations),
        joint_refinement=refinement,
        frames=len(clouds),
        bridges=_bridge_names(used_bridges),
        tracking=tracking,
        placed=tuple(placed),
        dropped=tuple(dropped),
    )
