"""A capture scanned in pieces, registered piece by piece and joined by evidence, offline.

Why this exists
---------------
The owner's workflow for a part that cannot be seen whole: scan side A, Pause,
turn the part, Resume and keep scanning, Stop, and let Reconstruct join the
pieces. Since 2026-09-30 the capture never waits for a live search before it
writes a frame: a Resume and a tracking loss each start a new PIECE at once
(:mod:`scanner3d.capture_sequence`), tracked on its own, and a live search
records a join beside it only if it happens to place it. A hand-held partial
view places to about a degree and 2-4 mm, the live confirmation needs two
searches within 1.95 mm, and loosening that tolerance lets wrong joins in
(20260928-150210, replayed: 36 mm off, confirmed). So joining is done here,
offline, with no clock to beat - and it is not done on faith.

The method
----------
1. Every piece is registered on its own by
   :func:`scanner3d.pipeline.reconstruct_sweep` - the live tracker's policy,
   frames it cannot place left out, revisits, the joint refinement - in its own
   coordinates. Where the caller hands over the frames and their times
   (:class:`TurntableFrames`, since 2026-11-13) a piece is tried first as a
   turn of the turntable (:func:`scanner3d.turntable.register_turntable`),
   exactly as a capture in one piece is, and registered frame by frame only
   when it is not one or its model is refused - see "A part scanned on the
   turntable in more than one pose" below. A piece with fewer than
   :data:`~scanner3d.capture_sequence.MIN_PIECE_FRAMES` placed frames cannot be
   confirmed (step 3) and is left out, with that reason.
2. The largest piece is the ANCHOR. Every other piece is placed against the
   assembly so far by the same placement search a live Resume uses
   (:func:`scanner3d.relocalize.relocalize`: the feature search, the refinement
   and EVERY gate, including the ambiguity margin and the free-space
   contradiction), over windows of the piece's frames, with offline budgets:
   more of the segment's points (:data:`OFFLINE_SEGMENT_POINTS`), a denser
   reference (:data:`OFFLINE_REFERENCE_POINTS`) and more RANSAC samples
   (:data:`OFFLINE_RANSAC_SAMPLES`). The accepted window with the most overlap
   says where the piece goes - unless the windows were accepted at several
   distinct placements, as they are on a part whose ends look alike: then the
   best few are each refined over the frames together and the one that fits
   best is taken (:func:`_choose`, since 2026-11-12; a half is chosen the
   same way). The WHOLE-PIECE placement is that placement
   refined by the same point-to-plane fit over every point of every frame of
   the piece that lands on the assembly, against every point of the assembly,
   and held to the search's convergence, residual, matched, used and overlap
   gates (:func:`_refine`); where the refinement does not converge or clear
   them, the search's own placement - which cleared every gate over its
   window - stands, and the record says which.
3. SELF-CONFIRMATION replaces the live rule of two agreeing searches. The
   piece's frames that land on the assembly under that placement are split in
   two disjoint halves - alternate frames, so each half covers what the piece
   showed the assembly - and each half is placed again, independently: searched
   for from nothing, then refined over its own frames the same way. Both must
   be accepted, and both must put the piece's own surface where the whole
   piece does: every point of the piece, moved by the half's placement rather
   than the whole's, within :data:`HALF_SURFACE_RMS_MM` RMS (since 2026-10-01;
   until then the camera poses were held to the relocalization's 3 degrees
   and 1.95 mm, which half a degree about the object spends). The RMS and the
   largest move are reported either way. A placement that holds only for the
   frames that found it, and moves when the search is handed different ones,
   is what this catches.
4. A join recorded live (``join.json``, or the bridge of a segment written
   before pieces existed) is re-checked the same way: its placement stands in
   for the search's in step 2, the refinement must leave it where it was
   (within the relocalization's same-placement tolerance, 3 degrees and 1.95
   mm at the camera), and step 3 decides. A live join that does not
   confirm is not used; the piece is searched offline instead.
5. Greedy: of the pieces that confirm, the one with the most frames on the
   assembly joins first, and the rest are tried again against the grown
   assembly. A piece that cannot be joined safely is LEFT OUT and reported
   with its reason - "if we can't place it, then just throw it out" - and the
   largest joined assembly is what is exported.
6. The joint refinement (:mod:`scanner3d.joint_refinement`) runs once more over
   every placed frame of every joined piece: neighbour pairs inside a piece,
   revisit pairs across pieces, so the seams are tightened by the frames that
   overlap across them, adopted only if withheld revisits agree.
7. A stage that raises is a piece that cannot be placed (the owner's rule of
   2026-09-24: what cannot be placed is thrown out and never a reason to refuse
   the whole scan). Registration, the search, the confirmation (each half, and
   the surface motion between the halves and the whole), the join and the final
   joint refinement are each guarded per piece: whatever one of them raises for
   one piece leaves that piece out, with the reason "<stage> failed:
   <ExceptionType>: <message>", and the others are joined without it. The anchor
   is the largest piece that registered, so a piece that cannot be registered is
   never the anchor. A final refinement that raises is skipped with that reason
   and the joined poses stand. Only when not one piece registers is the capture
   refused. What is not an ``Exception`` (an interrupt) is no piece's failure,
   and neither is anything the progress callback raises - the window's Stop
   does - which stops the run as it always has.

A part scanned on the turntable in more than one pose
-----------------------------------------------------
The owner's way of scanning a part whole (2026-11-12): once on the turntable,
Pause, turn it over, Resume, once more. Each pose is a piece, and each piece
is a turn of the turntable: one axis and one rate place its frames far better
than a chain of them does (:mod:`scanner3d.turntable`). Three things follow
for such a piece, and nothing changes for one registered frame by frame.

* It is RIGID under its model, so the one motion a join finds places every
  frame of it. The join is therefore made on a thinned copy - at most
  :data:`JOIN_ANCHOR_FRAMES` of its frames when it is the anchor,
  :data:`JOIN_PIECE_FRAMES` otherwise, by uniform stride - with the search,
  the choice, the refinement, the halves and the same-facing fit as they are;
  the frames outside the copy are then placed by that motion and by nothing
  else. Two turns of 2300 frames are joined on 384 and 192 in a minute or two
  rather than on 4600.
* Nothing is refined across a join that holds such a piece (step 6): moving
  its frames one by one against another piece's would undo the one axis they
  were given. The record says the refinement was skipped, and why.
* A join the live search recorded for it names two frames, and the thinned
  copies need not hold them; it is then not consulted, the piece is searched
  for, and the record says so.

A join has no way round
-----------------------
The fit a confirmed piece is placed by (:func:`_facing_fit`) pairs the piece's
points with the assembly's and measures along the assembly's normals: it
treats one side as the surface and the other as points. On the truck bed in
two poses (2026-11-13) that fit, and every other one made one way round, came
to rest 0.08 to 0.18 mm elsewhere when the two sides changed roles, and
another 0.10 mm apart by whether it was given the registration clouds, which
keep points beside edges, or points of the depth images that have a clean
neighbourhood. On other frames of the same two turns each fit moved 0.02 to
0.05 mm. So the last fit of a join (:func:`_both_ways_fit`) pairs each side's
points with the other and measures along the other's normals, both sets of
pairs in one solve, and has no way round; and where the caller hands over the
capture's frames (:class:`DepthImages`) its points are the depth images' own.
It starts where the same-facing fit ended and runs only where that fit was
used.

What this does not do
---------------------
It does not estimate a pose for anything the evidence does not place, relax a
gate, or merge two assemblies of several pieces each (a single piece joins an
assembly, one at a time). A piece left out stays on disk exactly as captured.
"""

from __future__ import annotations

import functools
import math
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Final, cast

from scanner3d.capture_sequence import MIN_PIECE_FRAMES, CaptureSequence, PieceJoin
from scanner3d.errors import ScannerError
from scanner3d.geometry import Point, Rigid
from scanner3d.pipeline import (
    NOISE_FLOOR,
    DroppedFrame,
    PipelineNotAllowed,
    SweepReconstruction,
    reconstruct_sweep,
)
from scanner3d.relocalize import (
    MAX_TENTATIVE_FRAMES,
    MIN_FRAME_OVERLAP,
    MIN_MATCHED_FRACTION,
    MIN_OVERLAP,
    MIN_TENTATIVE_FRAMES,
    MIN_USED_FRACTION,
    OVERLAP_TOLERANCE_MULTIPLE,
    RESIDUAL_MULTIPLE,
    Relocalization,
    bounded_reference,
    evidence_summary,
    placement_agreement,
    relocalize,
)

if TYPE_CHECKING:
    import numpy as np
    from numpy.typing import NDArray

    from scanner3d.feature_search import FeatureCloud
    from scanner3d.intrinsics import IntrinsicsRecord
    from scanner3d.joint_refinement import JointRefinement
    from scanner3d.preparation import DepthBand
    from scanner3d.support_plane import SupportPlaneResult

SCHEMA_VERSION: Final = 1
#: The segment points an offline search aligns: three times the live budget.
OFFLINE_SEGMENT_POINTS: Final = 4500
#: The reference an offline search aligns against: three times the live one.
OFFLINE_REFERENCE_POINTS: Final = 12_000
#: RANSAC samples an offline search draws: twice the live search's.
OFFLINE_RANSAC_SAMPLES: Final = 400_000
#: Iterations the offline refinement may take to converge: four times the live
#: cap. It still has to converge; it is given longer to, with no clock to beat.
OFFLINE_REFINE_ITERATIONS: Final = 200
#: Frames one search is made over, and how far the next window starts along.
#: Eight, overlapping by half: measured on the synthetic quarter turn across a
#: corner (tests/partial_overlap_scene.py, 68% overlap, in the anchor's own
#: frame), windows of eight were accepted within 0.23 degrees and 1.3 mm of the
#: truth where every window of twelve - the live search's most - and of five
#: was refused, twelve as ambiguous (1.05-1.10x) and five for too little
#: overlap. A window is never more than the live search's twelve.
WINDOW_FRAMES: Final = min(8, MAX_TENTATIVE_FRAMES)
WINDOW_STEP: Final = 4
#: Frames one half of a piece has to hold to be placed at all.
MIN_HALF_FRAMES: Final = MIN_TENTATIVE_FRAMES
#: How far the piece's own surface may move, RMS over its points, between where
#: a half puts it and where the whole piece does (the owner's decision,
#: 2026-10-01). Judged on the part and not at the camera: about 22 cm away,
#: the relocalization's same-placement tolerance (1.95 mm at the camera) is
#: spent by half a degree about the object, and a hand-held partial view
#: places to about a degree. A join has to be RIGHT here; the joint refinement
#: across the pieces makes it precise. Every wrong placement measured so far
#: was far off - 8.7 degrees and 36 mm, 15 degrees and 64 mm, half turns.
HALF_SURFACE_RMS_MM: Final = 2.0
#: How many distinct placements of one set of frames are weighed against each
#: other (:func:`_choose`): the best few by the search's own order.
MAX_CANDIDATES: Final = 3

#: Two points are a pair only where their normals, each turned toward the camera
#: that saw it, lie within 60 degrees of each other: :data:`scanner3d.turntable.SAME_FACING`,
#: for the same reason. A sheet has two faces a millimetre apart.
FACING_COSINE: Final = 0.5
#: The correspondence gates of the facing fit, in mm; the last is kept to the end.
FACING_GATES_MM: Final = (2.0, 1.5, 1.0)
FACING_ROUNDS: Final = 30
#: A step that moves no point of the piece's surface further than this ended the fit.
FACING_SETTLED_MM: Final = 1e-3
#: How many of a point's nearest assembly points are looked through for one facing its way.
FACING_NEIGHBOURS: Final = 8
#: A normal's neighbours: in the point's own frame first, then among every frame of the
#: scan, of which only those facing its way are counted, and at least so many of them.
FACING_NORMAL_NEIGHBOURS: Final = 12
FACING_SURFACE_NEIGHBOURS: Final = 24
FACING_MIN_NEIGHBOURS: Final = 8
#: Under this many pairs six motions are not fitted: the confirmed placement stands.
FACING_MIN_PAIRS: Final = 2000
FACING_HUBER: Final = 1.5
#: Directions of the normal matrix under this share of its largest eigenvalue take no step.
FACING_UNDETERMINED: Final = 1e-8
#: The fit with no way round (:func:`_both_ways_fit`), as it was probed 2026-11-13: a pair
#: is the first same-facing one of so many neighbours within so many mm, and each of the
#: two sets of pairs keeps this share of itself, the nearest by residual.
BOTH_WAYS_GATE_MM: Final = 1.5
BOTH_WAYS_NEIGHBOURS: Final = 16
BOTH_WAYS_KEPT: Final = 0.9
BOTH_WAYS_ROUNDS: Final = 30
#: How many points of a depth image that fit is given, spread evenly over the image.
IMAGE_POINTS: Final = 3000
#: Why a frame of a left-out piece has no pose, in the dropped-frame record.
PIECE_LEFT_OUT_TYPE: Final = "piece_not_joined"

ANCHOR: Final = "anchor"
JOINED_LIVE: Final = "joined live"
JOINED_OFFLINE: Final = "joined offline"
LEFT_OUT: Final = "left out"

Progress = Callable[[str], None] | None
#: How one piece is registered on its own: its clouds in, a registration out.
#: :func:`scanner3d.pipeline.reconstruct_sweep` unless a caller - a test that
#: has to be quick, say - hands in another.
Register = Callable[[Sequence[Sequence[Point]], Callable[[str], None]], SweepReconstruction]

#: How a piece was registered on its own: by the chain every piece was until
#: 2026-11-13, or as a turn of the turntable.
BY_FRAMES: Final = "frame by frame"
BY_TURNTABLE: Final = "turntable"
#: The most frames of a piece registered as a turn that a join is made on: the
#: anchor's, which the others are searched against, and any other piece's. The
#: tool that first joined two turns (tools/join_scans.py) took every 6th frame
#: of the anchor and every 12th of the other, of 1950 and 2300; these are those
#: strides as counts, and the only configuration the join has been shown on.
JOIN_ANCHOR_FRAMES: Final = 384
JOIN_PIECE_FRAMES: Final = 192
#: How far a frame of a thinned piece may sit from where its piece's one motion
#: puts it before the join is called inconsistent. The motion is read off one
#: frame and must reproduce the others to roundoff.
ONE_MOTION_MM: Final = 1e-6


@dataclass(frozen=True, slots=True)
class TurntableFrames:
    """What the turntable model needs beside the clouds, for every frame of a capture.

    In sequence order, as the clouds are: the frames' bytes as they are fused
    (the image period is measured on them), the depth scale they are read
    with, and their delivery times in seconds, or None where the capture
    carries none and the frames are taken as evenly spaced.
    """

    raws: Sequence[bytes]
    depth_scale: float
    times: Sequence[float] | None = None


@dataclass(frozen=True, slots=True)
class DepthImages:
    """The capture's frames as depth images, for the last fit of a join.

    In sequence order, as the clouds are: the frames' bytes, the depth scale
    and intrinsics they are deprojected with, and the band the clouds were
    cut to. :func:`_both_ways_fit` then takes its points from the images
    themselves (:func:`scanner3d.dense_fit.dense_frame`): a pixel is kept only
    where its whole window is in the band and steps nowhere in depth, and its
    normal is its own image's.

    ``supports`` are the support planes the clouds were prepared with, one per
    frame, where ``raws`` are the frames as captured: what a cloud does not
    hold - the table the part stands on, which lies elsewhere against the part
    in every pose - an image must not hold either, so each frame read is
    masked by its own (:func:`scanner3d.preparation.mask_support_band`). None
    where ``raws`` are already the frames as they are fused.
    """

    raws: Sequence[bytes]
    depth_scale: float
    intrinsics: IntrinsicsRecord
    band: DepthBand
    supports: Sequence[SupportPlaneResult | None] | None = None


class _ImagePoints:
    """Each frame's points and normals from its depth image, read once, in the camera's frame."""

    def __init__(self, images: DepthImages) -> None:
        self.images = images
        self._frames: dict[int, tuple[NDArray[np.float64], NDArray[np.float64]]] = {}

    def frame(self, position: int) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        held = self._frames.get(position)
        if held is None:
            import numpy as np

            from scanner3d import dense_fit

            images = self.images
            raw = images.raws[position]
            if images.supports is not None:
                from scanner3d.preparation import mask_support_band

                raw = mask_support_band(
                    raw,
                    images.supports[position],
                    intrinsics=images.intrinsics,
                    depth_scale=images.depth_scale,
                ).raw
            dense = dense_fit.dense_frame(
                dense_fit.depth_image(raw, images.depth_scale),
                images.intrinsics,
                images.band,
            )
            pick = dense.even(IMAGE_POINTS)
            held = (
                np.ascontiguousarray(dense.points[pick], dtype=np.float64),
                np.ascontiguousarray(dense.normals[pick], dtype=np.float64),
            )
            self._frames[position] = held
        return held

    def placed(
        self, positions: Sequence[int], poses: Sequence[Rigid]
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """These frames' points and normals, each carried by its pose."""
        import numpy as np

        points: list[NDArray[np.float64]] = []
        normals: list[NDArray[np.float64]] = []
        for position, pose in zip(positions, poses, strict=True):
            own, facing = self.frame(position)
            rotation = np.asarray(pose.rotation, dtype=np.float64)
            points.append(own @ rotation.T + np.asarray(pose.translation, dtype=np.float64))
            normals.append(facing @ rotation.T)
        if not points:
            return np.zeros((0, 3)), np.zeros((0, 3))
        return np.concatenate(points), np.concatenate(normals)


class _ProgressRaised(BaseException):
    """What the caller's progress callback raised, carried past every per-piece guard.

    The window's Stop raises from its callback, and that is the operator ending
    the run and not a piece failing. A ``BaseException`` on purpose, like
    :class:`~scanner3d.ownership.SignalReceived`: it unwinds through the guards
    below, which catch ``Exception``, and :func:`assemble` hands back the original.
    """

    def __init__(self, error: Exception) -> None:
        super().__init__(error)
        self.error = error


def _failure(stage: str, exc: Exception) -> str:
    """A stage that raised, as a reason: ``<stage> failed: <ExceptionType>: <message>``."""
    message = " ".join(str(exc).split())
    return f"{stage} failed: {type(exc).__name__}" + (f": {message}" if message else "")


@dataclass(frozen=True, slots=True)
class HalfCheck:
    """One half of a piece, placed on its own and compared with the whole-piece placement.

    Compared on the piece's own surface (since 2026-10-01): how far every point
    of the piece moves between where this half puts it and where the whole
    piece does - RMS, which decides, and the largest. ``rotation_degrees`` is
    the angle between the two placements, reported and not judged.
    """

    positions: tuple[int, ...]
    accepted: bool
    reason: str
    surface_rms: float | None
    surface_max: float | None
    rotation_degrees: float | None
    agree: bool

    def as_dict(self) -> dict[str, object]:
        return {
            "frames": len(self.positions),
            "first_position": self.positions[0] if self.positions else None,
            "last_position": self.positions[-1] if self.positions else None,
            "accepted": self.accepted,
            "reason": self.reason,
            "surface_rms": self.surface_rms,
            "surface_max": self.surface_max,
            "rotation_degrees": self.rotation_degrees,
            "agrees_with_the_whole_piece": self.agree,
        }

    def words(self) -> str:
        if not self.accepted:
            return f"not placed ({self.reason})"
        return (
            f"{'agrees' if self.agree else 'DISAGREES'}: the piece's surface "
            f"{self.surface_rms:.2f} mm RMS ({self.surface_max:.2f} mm at most) and "
            f"{self.rotation_degrees:.2f} deg from the whole"
        )


@dataclass(frozen=True, slots=True)
class PieceOutcome:
    """What became of one piece: the anchor, joined live, joined offline, or left out."""

    number: int
    segment: str | None
    started_by: str
    frames: int
    placed: int
    status: str
    reason: str
    live: str | None = None
    overlap: float | None = None
    frames_on_assembly: int | None = None
    halves: tuple[HalfCheck, ...] = ()
    placement: Mapping[str, object] | None = None
    live_comparison: Mapping[str, object] | None = None
    #: The whole-piece placement's refinement over every frame of the piece
    #: that lands on the assembly: its fit, and how far it moved the placement.
    refinement: Mapping[str, object] | None = None
    #: How the piece was registered on its own: :data:`BY_FRAMES` or
    #: :data:`BY_TURNTABLE`.
    registration: str = BY_FRAMES
    #: For a piece joined on a thinned copy of itself, how many of its placed
    #: frames the copy held; None where the join was made on all of them.
    joined_on: int | None = None

    @property
    def joined(self) -> bool:
        return self.status in (ANCHOR, JOINED_LIVE, JOINED_OFFLINE)

    @property
    def name(self) -> str:
        return "the capture root" if self.segment is None else self.segment

    def statement(self) -> str:
        how = ", as a turn of the turntable" if self.registration == BY_TURNTABLE else ""
        thinned = "" if self.joined_on is None else f"; joined on {self.joined_on} of them"
        head = (
            f"piece {self.number} ({self.name}, {self.placed} of {self.frames} frames "
            f"placed{how}{thinned})"
        )
        if self.status == ANCHOR:
            return f"{head}: the anchor every other piece is joined to"
        halves = "; ".join(
            f"{which} half {half.words()}"
            for which, half in zip(("first", "second"), self.halves, strict=False)
        )
        detail = f" - {halves}" if halves else ""
        live = f" {self.live}." if self.live else ""
        if self.status == LEFT_OUT:
            return f"{head}: LEFT OUT - {self.reason}{detail}.{live}"
        overlap = (
            f", {self.frames_on_assembly} frames on the assembly at {self.overlap:.2f} overlap"
            if self.overlap is not None
            else ""
        )
        return f"{head}: {self.status}{overlap}{detail}.{live}"

    def as_dict(self) -> dict[str, object]:
        return {
            "piece": self.number,
            "directory": self.segment,
            "started_by": self.started_by,
            "frames": self.frames,
            "placed": self.placed,
            "status": self.status,
            "reason": self.reason,
            "live_join": self.live,
            "overlap": self.overlap,
            "frames_on_assembly": self.frames_on_assembly,
            "halves": [half.as_dict() for half in self.halves],
            "placement": None if self.placement is None else dict(self.placement),
            "live_comparison": None if self.live_comparison is None else dict(self.live_comparison),
            "refinement": None if self.refinement is None else dict(self.refinement),
            "registration": self.registration,
            "joined_on_frames": self.joined_on,
            "statement": self.statement(),
        }


@dataclass(frozen=True, slots=True)
class PieceInput:
    """One piece as registration needs it: which clouds are its frames, and its recorded join."""

    number: int
    segment: str | None
    started_by: str
    positions: tuple[int, ...]
    join: PieceJoin | None = None


def pieces_of(sequence: CaptureSequence) -> tuple[PieceInput, ...]:
    """Each piece of a read-back capture, as positions in ``sequence.frames``."""
    at = {frame.index: position for position, frame in enumerate(sequence.frames)}
    return tuple(
        PieceInput(
            number=piece.number,
            segment=piece.segment,
            started_by=piece.started_by,
            positions=tuple(at[frame.index] for frame in piece.frames if frame.index in at),
            join=piece.join,
        )
        for piece in sequence.as_pieces()
    )


def piece_numbers(sequence: CaptureSequence, positions: Sequence[int]) -> tuple[int, ...]:
    """The piece each of ``positions`` in ``sequence.frames`` was scanned in.

    What :func:`scanner3d.coherence.check_coherence` takes to keep its
    pose-matched pairs inside a piece, for the frames a registration placed.
    A frame no piece holds gets 0, a piece of its own kind: it is paired with
    nothing a piece holds.
    """
    number = {
        position: piece.number for piece in pieces_of(sequence) for position in piece.positions
    }
    return tuple(number.get(position, 0) for position in positions)


@dataclass(slots=True)
class _Registered:
    """One piece registered on its own: its placed frames and their poses in its own coordinates."""

    piece: PieceInput
    positions: list[int]
    poses: list[Rigid]
    result: SweepReconstruction
    how: str = BY_FRAMES
    #: True for the thinned copy of a piece a join is made on.
    thinned: bool = False

    def pose_at(self, position: int) -> Rigid | None:
        try:
            return self.poses[self.positions.index(position)]
        except ValueError:
            return None


def _every_point(clouds: Sequence[Sequence[Point]], poses: Sequence[Rigid]) -> tuple[Point, ...]:
    """Every point of ``clouds``, each carried by its pose: no sample, so no sampling choice."""
    points: list[Point] = []
    for cloud, pose in zip(clouds, poses, strict=True):
        points.extend(pose.apply_all(cloud))
    return tuple(points)


@dataclass(slots=True)
class _Assembly:
    """Placed frames in the anchor's coordinates, and what it takes to search against them."""

    poses: dict[int, Rigid] = field(default_factory=dict)
    members: list[int] = field(default_factory=list)
    version: int = 0
    #: True once a member is the thinned copy of a piece: the assembly then
    #: does not hold every placed frame of its members.
    thinned: bool = False
    #: The capture's depth images, where the caller handed them over.
    images: _ImagePoints | None = None
    _reference: tuple[Point, ...] | None = None
    _every: tuple[Point, ...] | None = None
    _model: object = None
    _grid: object = None
    _seen: object = None
    _imaged: object = None

    def add(
        self,
        number: int,
        positions: Sequence[int],
        poses: Sequence[Rigid],
        *,
        thinned: bool = False,
    ) -> None:
        # Checked whole before any is kept: a mismatch leaves the assembly as it was.
        added = dict(zip(positions, poses, strict=True))
        self.poses.update(added)
        self.members.append(number)
        self.thinned = self.thinned or thinned
        self.version += 1
        self._reference = self._every = self._model = self._grid = self._seen = None
        self._imaged = None

    def every_point(self, clouds: Sequence[Sequence[Point]]) -> tuple[Point, ...]:
        """Every point of every placed frame, in assembly coordinates: what a refinement fits."""
        if self._every is None:
            order = sorted(self.poses)
            self._every = _every_point([clouds[p] for p in order], [self.poses[p] for p in order])
        return self._every

    def reference(self, clouds: Sequence[Sequence[Point]]) -> tuple[Point, ...]:
        if self._reference is None:
            order = sorted(self.poses)
            self._reference = bounded_reference(
                [clouds[p] for p in order],
                [self.poses[p] for p in order],
                limit=OFFLINE_REFERENCE_POINTS,
            )
        return self._reference

    def model(self, clouds: Sequence[Sequence[Point]], backend: str) -> FeatureCloud | None:
        if self._model is None:
            from scanner3d.feature_search import unavailable_reason, view_cloud

            order = sorted(self.poses)
            self._model = (
                view_cloud(
                    [clouds[p] for p in order],
                    [self.poses[p] for p in order],
                    with_free_space=True,
                )
                if unavailable_reason(backend) is None
                else False
            )
        return None if self._model is False else self._model  # type: ignore[return-value]

    def seen_surface(
        self, clouds: Sequence[Sequence[Point]]
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Every placed point, and its normal toward the camera that saw it."""
        if self._seen is None:
            order = sorted(self.poses)
            self._seen = _seen_surface(clouds, order, [self.poses[p] for p in order])
        return self._seen  # type: ignore[return-value]

    def image_surface(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Every placed frame's points from its depth image, and their normals."""
        if self.images is None:
            raise ValueError("the join was not handed the capture's depth images")
        if self._imaged is None:
            order = sorted(self.poses)
            self._imaged = self.images.placed(order, [self.poses[p] for p in order])
        return self._imaged  # type: ignore[return-value]

    def overlap(
        self, clouds: Sequence[Sequence[Point]], cloud: Sequence[Point], pose: Rigid
    ) -> float:
        tolerance = OVERLAP_TOLERANCE_MULTIPLE * NOISE_FLOOR
        if self._grid is None:
            try:
                from scanner3d.multiview import OverlapGrid

                self._grid = OverlapGrid(self.reference(clouds), tolerance=tolerance)
            except ImportError:  # pragma: no cover - numpy is a dependency
                self._grid = False
        if self._grid:
            return float(self._grid.fraction(cloud, pose))  # type: ignore[attr-defined]
        from scanner3d.multiview import overlap_fraction

        return overlap_fraction(cloud, self.reference(clouds), pose, tolerance=tolerance)


@dataclass(frozen=True, slots=True)
class _Placement:
    """A piece's placement in the assembly: piece coordinates into the assembly's."""

    transform: Rigid
    result: Relocalization | None
    positions: tuple[int, ...]
    #: Where several distinct placements were weighed (:func:`_choose`): this
    #: one's refinement and the frames it ran over, so that it is not run twice.
    refined: _Refined | None = None
    refined_over: tuple[int, ...] = ()
    #: Every distinct placement that was weighed, this one among them.
    candidates: tuple[Mapping[str, object], ...] = ()


def _windows(frames: Sequence[int]) -> list[list[int]]:
    """Runs of :data:`WINDOW_FRAMES` every :data:`WINDOW_STEP`, and one ending at the last."""
    if len(frames) <= WINDOW_FRAMES:
        return [list(frames)]
    windows = [
        list(frames[start : start + WINDOW_FRAMES])
        for start in range(0, len(frames) - WINDOW_FRAMES + 1, WINDOW_STEP)
    ]
    tail = list(frames[-WINDOW_FRAMES:])
    if windows[-1] != tail:
        windows.append(tail)
    return windows


def _search(
    registered: _Registered,
    frames: Sequence[int],
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
    *,
    backend: str,
) -> tuple[_Placement | None, Relocalization | None]:
    """The best accepted placement of these frames of a piece, and the best refusal otherwise.

    Each window is searched from nothing: its frames' own poses, re-anchored on
    its first, against the assembly. Best is most overlap, then least residual
    - of one window, where every accepted window found the same placement, and
    of the frames together where they found several (:func:`_choose`).
    """
    reference = assembly.reference(clouds)
    model = assembly.model(clouds, backend)
    accepted: list[tuple[float, float, _Placement]] = []
    closest: Relocalization | None = None
    for window in _windows(frames):
        poses = [registered.pose_at(position) for position in window]
        if any(pose is None for pose in poses):  # pragma: no cover - placed frames only
            continue
        base = poses[0].inverse()  # type: ignore[union-attr]
        result = relocalize(
            [clouds[position] for position in window],
            [base.compose(pose) for pose in poses],  # type: ignore[arg-type]
            reference,
            backend=backend,
            model=model,
            segment_points=OFFLINE_SEGMENT_POINTS,
            ransac_samples=OFFLINE_RANSAC_SAMPLES,
            refine_iterations=OFFLINE_REFINE_ITERATIONS,
        )
        if not result.accepted or result.bridge is None or result.best is None:
            if closest is None or (
                result.best is not None
                and (closest.best is None or result.best.overlap > closest.best.overlap)
            ):
                closest = result
            continue
        placement = _Placement(result.bridge.compose(base), result, tuple(window))
        accepted.append((result.best.overlap, -result.best.rmse, placement))
    if not accepted:
        return None, closest
    distinct = _distinct(registered, frames, accepted)
    if len(distinct) == 1:
        return distinct[0], None
    return _choose(registered, frames, distinct, assembly, clouds, backend=backend), None


def _distinct(
    registered: _Registered,
    frames: Sequence[int],
    accepted: Sequence[tuple[float, float, _Placement]],
) -> list[_Placement]:
    """The distinct placements among the accepted windows', best first, each by its best window.

    Two windows found one placement when every one of ``frames`` lands in the
    same place under both (:func:`~scanner3d.relocalize.placement_agreement`).
    The order is the search's: most overlap, then least residual, and of two
    windows that tie the earlier. The first is therefore the window a search
    that took the single best would have taken.
    """
    ranked = sorted(accepted, key=lambda entry: entry[:2], reverse=True)
    poses = {position: registered.pose_at(position) for position in frames}

    def placed(placement: _Placement) -> dict[int, Rigid]:
        return {
            position: placement.transform.compose(pose)
            for position, pose in poses.items()
            if pose is not None
        }

    groups: list[tuple[_Placement, dict[int, Rigid]]] = []
    for _overlap, _residual, placement in ranked:
        here = placed(placement)
        if not any(placement_agreement(there, here).agree for _, there in groups):
            groups.append((placement, here))
    return [placement for placement, _ in groups]


def _choose(
    registered: _Registered,
    frames: Sequence[int],
    distinct: Sequence[_Placement],
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
    *,
    backend: str,
) -> _Placement:
    """Of several distinct placements the windows were accepted at, the one the frames fit best.

    A window is eight frames, and eight frames of a part whose ends look alike
    are accepted at either end: the flipped truck bed's best single window put
    it end for end on the upright one (0.59 of that window overlapping), where
    the whole scan fitted at 1.84 mm and 0.45 overlap against 0.69 mm and 0.53
    the right way round (2026-11-12). So the choice between placements the
    search itself accepted is given to all the frames: each of the best
    :data:`MAX_CANDIDATES` is refined (:func:`_refine`) over the frames it is
    being chosen for - the whole piece's frames that land on the assembly under
    it, or the half's own frames - and the one whose refinement clears its
    gates with the most overlap, then the least residual, is taken. Where none
    clears, the search's first stands, as it did before there was a choice. No
    gate is moved by any of this, and every candidate is kept in the record.
    """
    whole = len(frames) == len(registered.positions)
    weighed: list[tuple[_Placement, _Refined, tuple[int, ...]]] = []
    for candidate in distinct[:MAX_CANDIDATES]:
        over = (
            tuple(_landing(registered, candidate.transform, assembly, clouds)[0])
            if whole
            else tuple(frames)
        )
        if over:
            refined = _refine(
                registered, over, candidate.transform, assembly, clouds, backend=backend
            )
        else:
            refined = _Refined(None, {"frames": 0}, "none of its frames land on the assembly")
        weighed.append((candidate, refined, over))
    cleared = [
        (
            float(cast(float, refined.record["overlap"])),
            -float(cast(float, refined.record["rmse"])),
            -order,
        )
        for order, (_, refined, _) in enumerate(weighed)
        if refined.transform is not None
    ]
    taken = -max(cleared)[2] if cleared else 0
    candidates = tuple(
        {
            "window_positions": list(candidate.positions),
            "window_transform": candidate.transform.as_dict(),
            "window_overlap": None
            if candidate.result is None or candidate.result.best is None
            else candidate.result.best.overlap,
            "window_rmse": None
            if candidate.result is None or candidate.result.best is None
            else candidate.result.best.rmse,
            "refined_over": len(over),
            "refinement": dict(refined.record),
            "cleared": refined.transform is not None,
            "refusal": refined.refusal or None,
            "taken": order == taken,
        }
        for order, (candidate, refined, over) in enumerate(weighed)
    )
    candidate, refined, over = weighed[taken]
    return _Placement(
        candidate.transform,
        candidate.result,
        candidate.positions,
        refined,
        over,
        candidates
        + tuple(
            {
                "window_positions": list(extra.positions),
                "window_transform": extra.transform.as_dict(),
                "weighed": False,
            }
            for extra in distinct[MAX_CANDIDATES:]
        ),
    )


@dataclass(frozen=True, slots=True)
class _Refined:
    """A placement refined over many of a piece's frames at once, or why it could not be."""

    transform: Rigid | None
    record: Mapping[str, object]
    refusal: str


def _refine(
    registered: _Registered,
    frames: Sequence[int],
    initial: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
    *,
    backend: str,
) -> _Refined:
    """``initial`` refined over every one of ``frames`` at once, under the search's own gates.

    A window places a piece from eight of its frames, and eight frames of a
    hand-held partial view place it to about half a degree - 2 to 6 mm at the
    camera between neighbouring windows of one piece (20260928-150210's second
    Resume and 20260930-160546's pieces, 2026-09-30). So the placement a piece
    is joined at, and the placement of each half it is confirmed by, is the
    point-to-plane fit the search refines with, started where the search put
    the frames and run over ALL of them, their own registered poses holding
    them together, against EVERY point of the assembly. Every point, because a
    sample is a choice: fitted to samples of 4,500 and 12,000 points, as the
    search's own refinement is, the same frames of those pieces moved by
    0.3-1.0 degrees with the sample, and a half and its whole disagreed by up
    to 4.4 mm for that reason alone. The fit has to converge, and clear the
    residual, matched, used and overlap gates a search's winner clears. A
    refinement only finds the nearest fit: where the frames go is the search's
    decision, and each half is searched for from nothing.
    """
    source = _every_point(
        [clouds[position] for position in frames],
        [registered.pose_at(position) for position in frames],  # type: ignore[misc]
    )
    reference = assembly.every_point(clouds)
    record: dict[str, object] = {
        "frames": len(frames),
        "points": len(source),
        "assembly_points": len(reference),
    }
    try:
        from scanner3d.icp_plane import icp_point_to_plane

        fit = icp_point_to_plane(
            source,
            reference,
            initial=initial,
            backend=backend,
            max_iterations=OFFLINE_REFINE_ITERATIONS,
        )
    except (ScannerError, ValueError, ZeroDivisionError, OverflowError) as exc:
        return _Refined(
            None,
            record,
            f"refined over its {len(frames)} frames, the fit failed ({type(exc).__name__}: {exc})",
        )
    overlap = assembly.overlap(clouds, source, fit.transform)
    moved = placement_agreement(
        {p: initial.compose(registered.pose_at(p)) for p in frames},  # type: ignore[arg-type]
        {p: fit.transform.compose(registered.pose_at(p)) for p in frames},  # type: ignore[arg-type]
    )
    record.update(
        rmse=fit.rmse,
        converged=fit.converged,
        iterations=fit.iterations,
        matched_fraction=fit.matched_fraction,
        used_fraction=fit.used_fraction,
        overlap=overlap,
        moved_rotation_degrees=moved.worst_degrees,
        moved_translation=moved.worst_distance,
        moved_within_same_placement=moved.agree,
    )
    refusals: list[str] = []
    if not fit.converged:
        refusals.append(f"it used all {fit.iterations} iterations and was still moving")
    if fit.rmse > RESIDUAL_MULTIPLE * NOISE_FLOOR:
        refusals.append(
            f"residual {fit.rmse:.3f} is over the {RESIDUAL_MULTIPLE * NOISE_FLOOR:.3f} gate"
        )
    if fit.matched_fraction < MIN_MATCHED_FRACTION:
        refusals.append(
            f"only {fit.matched_fraction:.2f} found a partner, under {MIN_MATCHED_FRACTION}"
        )
    if fit.used_fraction < MIN_USED_FRACTION:
        refusals.append(
            f"only {fit.used_fraction:.2f} survived the trim, under {MIN_USED_FRACTION}"
        )
    if overlap < MIN_OVERLAP:
        refusals.append(f"it overlaps the assembly by {overlap:.2f}, under {MIN_OVERLAP}")
    if refusals:
        return _Refined(
            None, record, f"refined over its {len(frames)} frames, " + "; ".join(refusals)
        )
    return _Refined(fit.transform, record, "")


@dataclass(frozen=True, slots=True)
class _Confirmation:
    """What self-confirmation found: the whole-piece placement, and the two halves against it."""

    confirmed: bool
    reason: str
    halves: tuple[HalfCheck, ...]
    #: None, with ``overlap``, where nothing could be measured: a stage raised.
    landing: int | None
    overlap: float | None
    #: The placement to join the piece at: the whole-piece placement, if confirmed.
    placement: Rigid | None
    refinement: Mapping[str, object] | None
    #: The whole-piece placement whether or not it was confirmed, if there was one.
    whole: Rigid | None = None
    #: What the same-facing fit made of a confirmed placement (:func:`_facing_fit`).
    facing: Mapping[str, object] | None = None


def _landing(
    registered: _Registered,
    placement: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
) -> tuple[list[int], float]:
    """The piece's frames that land on the assembly under ``placement``, and their mean overlap."""
    overlaps = {
        position: assembly.overlap(clouds, clouds[position], placement.compose(pose))
        for position, pose in zip(registered.positions, registered.poses, strict=True)
    }
    landing = [
        position for position in registered.positions if overlaps[position] >= MIN_FRAME_OVERLAP
    ]
    mean = sum(overlaps[p] for p in landing) / len(landing) if landing else 0.0
    return landing, mean


def _surface(registered: _Registered, clouds: Sequence[Sequence[Point]]) -> NDArray[np.float64]:
    """Every point of the piece's placed frames, in the piece's own coordinates."""
    import numpy as np

    parts = []
    for position, pose in zip(registered.positions, registered.poses, strict=True):
        cloud = np.asarray(clouds[position], dtype=np.float64).reshape(-1, 3)
        if len(cloud):
            parts.append(
                cloud @ np.asarray(pose.rotation, dtype=np.float64).T
                + np.asarray(pose.translation, dtype=np.float64)
            )
    return np.concatenate(parts) if parts else np.zeros((0, 3))


def _surface_motion(
    points: NDArray[np.float64], first: Rigid, second: Rigid
) -> tuple[float, float]:
    """How far ``points`` move between two placements of them: RMS and largest, in mm."""
    import numpy as np

    if not len(points):
        return 0.0, 0.0
    rotation = np.asarray(second.rotation, dtype=np.float64) - np.asarray(
        first.rotation, dtype=np.float64
    )
    shift = np.asarray(second.translation, dtype=np.float64) - np.asarray(
        first.translation, dtype=np.float64
    )
    distances = np.linalg.norm(points @ rotation.T + shift, axis=1)
    return float(np.sqrt(np.mean(distances * distances))), float(distances.max())


def _seen_surface(
    clouds: Sequence[Sequence[Point]], positions: Sequence[int], poses: Sequence[Rigid]
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Every point of these placed frames and its normal, turned toward the camera that saw it.

    A normal is taken twice. First from a point's
    :data:`FACING_NORMAL_NEIGHBOURS` nearest in its own frame, and turned
    toward that frame's camera: one frame sees one face of a sheet. Then from
    those of its :data:`FACING_SURFACE_NEIGHBOURS` nearest among all the
    frames whose first normal lies within :data:`FACING_COSINE` of its own,
    where there are :data:`FACING_MIN_NEIGHBOURS` of them; otherwise the first
    stands. A neighbourhood taken among all the frames without that test holds
    both faces of a wall the scan went round: on the upright truck bed one
    normal in seven came out more than 30 degrees wrong, on the very walls the
    two scans shared, and the fit ended 0.95 mm from where it ends with these
    (2026-11-12). A neighbourhood has to be of one face, as a pair has.
    """
    import numpy as np
    from scipy.spatial import cKDTree

    parts: list[NDArray[np.float64]] = []
    firsts: list[NDArray[np.float64]] = []
    for position, pose in zip(positions, poses, strict=True):
        cloud = np.asarray(clouds[position], dtype=np.float64).reshape(-1, 3)
        if not len(cloud):
            continue
        rotation = np.asarray(pose.rotation, dtype=np.float64)
        parts.append(cloud @ rotation.T + np.asarray(pose.translation, dtype=np.float64))
        neighbours = min(FACING_NORMAL_NEIGHBOURS, len(cloud))
        if neighbours < 3:
            firsts.append(np.zeros_like(cloud))
            continue
        _, index = cKDTree(cloud).query(cloud, k=neighbours)
        normal = _least_spread(cloud[index])
        # The camera is the origin of a frame's own cloud.
        normal[np.einsum("ij,ij->i", normal, cloud) > 0.0] *= -1.0
        firsts.append(normal @ rotation.T)
    if not parts:
        return np.zeros((0, 3)), np.zeros((0, 3))
    points = np.concatenate(parts)
    first = np.concatenate(firsts)
    neighbours = min(FACING_SURFACE_NEIGHBOURS, len(points))
    if neighbours < FACING_MIN_NEIGHBOURS:
        return points, first
    tree = cKDTree(points)
    normals = first.copy()
    for start in range(0, len(points), 50_000):
        block = slice(start, start + 50_000)
        _, index = tree.query(points[block], k=neighbours, workers=-1)
        same = np.einsum("nkj,nj->nk", first[index], first[block]) > FACING_COSINE
        enough = same.sum(axis=1) >= FACING_MIN_NEIGHBOURS
        if not enough.any():
            continue
        again = _least_spread(points[index[enough]], same[enough])
        again[np.einsum("ij,ij->i", again, first[block][enough]) < 0.0] *= -1.0
        normals[np.arange(len(points))[block][enough]] = again
    return points, normals


def _least_spread(
    neighbourhoods: NDArray[np.float64], counted: NDArray[np.bool_] | None = None
) -> NDArray[np.float64]:
    """The direction each neighbourhood (n, k, 3) spreads least in, over the points counted."""
    import numpy as np

    if counted is None:
        local = neighbourhoods - neighbourhoods.mean(axis=1, keepdims=True)
    else:
        weight = counted.astype(np.float64)[:, :, None]
        mean = (neighbourhoods * weight).sum(axis=1, keepdims=True) / weight.sum(
            axis=1, keepdims=True
        )
        local = (neighbourhoods - mean) * weight
    _, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", local, local))
    return np.ascontiguousarray(vectors[:, :, 0])


def _facing_fit(
    registered: _Registered,
    frames: Sequence[int],
    confirmed: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
) -> tuple[Rigid, dict[str, object]]:
    """``confirmed`` fitted once more on the surfaces both sides saw from the same side.

    The refinement a piece is confirmed by pairs each point with the nearest
    point of the assembly whichever way that one faces. Where the piece shows
    the other face of a sheet the assembly holds - a floor seen from above and
    then, turned over, from below - those pairs pull the two faces together
    through the sheet: on the truck bed scanned upright and again turned over
    (2026-11-12) the confirmed placement lay 1.66 mm RMS and 0.52 degrees
    from the one that leaves the surfaces both scans saw from the same side
    0.057 mm apart, and the floor a millimetre thinner than it is.

    So the placement the piece is joined at is fitted from the confirmed one
    on pairs that face the same way (:data:`FACING_COSINE`) and on no others:
    point-to-plane to the assembly's normals, the gates narrowing over
    :data:`FACING_GATES_MM`. It decides nothing about whether the piece joins
    - that is confirmed before this runs, by gates this does not touch - and
    it is used only where it ended on its own, on at least
    :data:`FACING_MIN_PAIRS` pairs, and left the piece's own surface within
    :data:`HALF_SURFACE_RMS_MM` of where it was confirmed, the tolerance its
    halves were held to. Otherwise the confirmed placement stands, and the
    record says which and why.
    """
    import numpy as np
    from scipy.spatial import cKDTree

    record: dict[str, object] = {"used": False, "frames": len(frames)}
    try:
        target_points, target_normals = assembly.seen_surface(clouds)
        points, normals = _seen_surface(
            clouds,
            frames,
            [registered.pose_at(position) for position in frames],  # type: ignore[misc]
        )
    except ImportError:  # pragma: no cover - scipy is what the offline join runs on
        record["reason"] = "scipy is not installed"
        return confirmed, record
    record.update(points=len(points), assembly_points=len(target_points))
    if len(points) < FACING_MIN_PAIRS or len(target_points) < FACING_MIN_PAIRS:
        record["reason"] = f"fewer than {FACING_MIN_PAIRS} points to pair"
        return confirmed, record
    tree = cKDTree(target_points)
    neighbours = min(FACING_NEIGHBOURS, len(target_points))
    rotation = np.asarray(confirmed.rotation, dtype=np.float64)
    shift = np.asarray(confirmed.translation, dtype=np.float64)
    middle = points.mean(axis=0)
    reach = float(np.sqrt(((points - middle) ** 2).sum(axis=1).max()))
    ended = "cap"
    pairs = 0
    rms = math.nan
    step_mm = math.nan
    held = 0
    rounds = 0
    for rounds in range(1, FACING_ROUNDS + 1):
        gate = FACING_GATES_MM[min(rounds - 1, len(FACING_GATES_MM) - 1)]
        moved = points @ rotation.T + shift
        turned = normals @ rotation.T
        distance, index = tree.query(moved, k=neighbours, distance_upper_bound=gate, workers=-1)
        distance = distance.reshape(len(moved), -1)
        index = index.reshape(len(moved), -1)
        found = np.isfinite(distance)
        safe = np.where(found, index, 0)
        facing = found & (np.einsum("ij,ikj->ik", turned, target_normals[safe]) > FACING_COSINE)
        has = facing.any(axis=1)
        first = facing.argmax(axis=1)
        partner = safe[has, first[has]]
        pairs = int(has.sum())
        if pairs < FACING_MIN_PAIRS:
            ended = "too few pairs"
            break
        here = moved[has]
        normal = target_normals[partner]
        residual = np.einsum("ij,ij->i", here - target_points[partner], normal)
        scale = max(1.4826 * float(np.median(np.abs(residual))), 1e-6)
        weight = 1.0 / np.maximum(1.0, np.abs(residual) / (FACING_HUBER * scale))
        rms = float(np.sqrt((weight * residual * residual).sum() / weight.sum()))
        # A small motion about the piece's middle: x -> x + w x (x - m') + v, lengths in mm
        # for both (the turn is scaled by the piece's reach) so that the eigenvalues compare.
        centre = middle @ rotation.T + shift
        jacobian = np.concatenate([np.cross(here - centre, normal) / reach, normal], axis=1)
        weighted = jacobian * weight[:, None]
        matrix = weighted.T @ jacobian
        values, vectors = np.linalg.eigh(matrix)
        keep = values > FACING_UNDETERMINED * values.max()
        held = int((~keep).sum())
        projected = vectors[:, keep].T @ (-(weighted.T @ residual))
        update = vectors[:, keep] @ (projected / values[keep])
        if not np.all(np.isfinite(update)):
            ended = "not finite"
            break
        change, carried = _small_motion(update[:3] / reach, update[3:], centre)
        shift = change @ shift + carried
        rotation = change @ rotation
        step_mm = float(np.linalg.norm(update[:3]) + np.linalg.norm(update[3:]))
        if gate == FACING_GATES_MM[-1] and step_mm < FACING_SETTLED_MM:
            ended = "settled"
            break
    fitted = Rigid.of(
        tuple(tuple(float(v) for v in row) for row in rotation),  # type: ignore[arg-type]
        tuple(float(v) for v in shift),  # type: ignore[arg-type]
        repair_roundoff=True,
    )
    surface_rms, surface_largest = _surface_motion(points, confirmed, fitted)
    between = confirmed.inverse().compose(fitted)
    record.update(
        ended=ended,
        rounds=rounds,
        pairs=pairs,
        paired_share=pairs / len(points),
        weighted_rms=rms,
        last_step_mm=step_mm,
        undetermined_directions=held,
        moved_surface_rms=surface_rms,
        moved_surface_largest=surface_largest,
        moved_rotation_degrees=math.degrees(between.rotation_angle),
        transform=fitted.as_dict(),
    )
    if ended != "settled":
        record["reason"] = {
            "cap": f"it was still moving after {FACING_ROUNDS} rounds",
            "too few pairs": f"only {pairs} pairs face the same way, under {FACING_MIN_PAIRS}",
            "not finite": "a step was not finite",
        }[ended]
        return confirmed, record
    if surface_rms > HALF_SURFACE_RMS_MM:
        record["reason"] = (
            f"it would move the piece's surface {surface_rms:.2f} mm RMS from where it was "
            f"confirmed, over the {HALF_SURFACE_RMS_MM:g} mm its halves were held to"
        )
        return confirmed, record
    record["used"] = True
    return fitted, record


def _small_motion(
    turn: NDArray[np.float64], shift: NDArray[np.float64], about: NDArray[np.float64]
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """The rigid motion that turns by the vector ``turn`` (radians) about ``about`` and shifts."""
    import numpy as np

    angle = float(np.linalg.norm(turn))
    if angle < 1e-15:
        rotation = np.eye(3)
    else:
        axis = turn / angle
        cross = np.array(
            [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]]
        )
        rotation = np.eye(3) + math.sin(angle) * cross + (1.0 - math.cos(angle)) * cross @ cross
    return rotation, about - rotation @ about + shift


def _try_facing_fit(
    registered: _Registered,
    frames: Sequence[int],
    confirmed: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
) -> tuple[Rigid, Mapping[str, object]]:
    """:func:`_facing_fit`, where a fit that raises leaves the confirmed placement."""
    try:
        return _facing_fit(registered, frames, confirmed, assembly, clouds)
    except Exception as exc:
        return confirmed, {"used": False, "reason": _failure("facing fit", exc)}


def _same_facing_partners(
    tree: object,
    surface_normals: NDArray[np.float64],
    points: NDArray[np.float64],
    normals: NDArray[np.float64],
) -> tuple[NDArray[np.bool_], NDArray[np.intp]]:
    """Which points have a same-facing partner within the gate, and which partner each has."""
    import numpy as np

    has = np.zeros(len(points), dtype=bool)
    partner = np.zeros(len(points), dtype=np.intp)
    neighbours = min(BOTH_WAYS_NEIGHBOURS, len(surface_normals))
    for start in range(0, len(points), 200_000):
        block = slice(start, start + 200_000)
        distance, index = tree.query(  # type: ignore[attr-defined]
            points[block], k=neighbours, distance_upper_bound=BOTH_WAYS_GATE_MM, workers=-1
        )
        distance = distance.reshape(len(points[block]), -1)
        index = index.reshape(len(points[block]), -1)
        found = np.isfinite(distance)
        safe = np.where(found, index, 0)
        facing = found & (
            np.einsum("nkj,nj->nk", surface_normals[safe], normals[block]) > FACING_COSINE
        )
        has[block] = facing.any(axis=1)
        partner[block] = safe[np.arange(len(safe)), facing.argmax(axis=1)]
    return has, partner


def _both_ways_fit(
    points: NDArray[np.float64],
    normals: NDArray[np.float64],
    other_points: NDArray[np.float64],
    other_normals: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64], dict[str, object]]:
    """The small motion of ``points`` that fits two surfaces to each other, neither one fixed.

    Each round the moving side's points are paired with the other side and
    their distance taken along the other side's normals, and the other side's
    points are paired with the moving side and theirs taken along the moving
    side's normals: same-facing pairs only (:data:`FACING_COSINE`), the first
    such of :data:`BOTH_WAYS_NEIGHBOURS` neighbours within
    :data:`BOTH_WAYS_GATE_MM`. Each set of pairs keeps the
    :data:`BOTH_WAYS_KEPT` of itself with the smallest distances and weighs
    as much as the other, and one motion is solved on both. Which side is
    called moving then changes the arithmetic and not the answer: the two
    sets of pairs change places and the motion is the inverse.

    A fit made one way round leans (the module docstring, "A join has no way
    round"). Returns the rotation and the shift, which carry ``points`` and
    ``normals`` from where they were given, and what happened: ``ended`` is
    "settled" where a round moved no point more than
    :data:`FACING_SETTLED_MM`.
    """
    import numpy as np
    from scipy.spatial import cKDTree

    other_tree = cKDTree(other_points)
    own_tree = cKDTree(points)
    rotation = np.eye(3)
    shift = np.zeros(3)
    middle = points.mean(axis=0)
    reach = max(float(np.sqrt(((points - middle) ** 2).sum(axis=1).max())), 1e-9)
    record: dict[str, object] = {"points": len(points), "other_points": len(other_points)}
    ended = "cap"
    rounds = 0
    step_mm = math.nan
    held = 0
    counts = (0, 0)
    spread = (math.nan, math.nan)
    while rounds < BOTH_WAYS_ROUNDS:
        rounds += 1
        moved = points @ rotation.T + shift
        turned = normals @ rotation.T
        centre = middle @ rotation.T + shift
        # The moving side's points on the other side, along the other side's normals.
        has, partner = _same_facing_partners(other_tree, other_normals, moved, turned)
        here = moved[has]
        along = other_normals[partner[has]]
        first = np.einsum("ij,ij->i", here - other_points[partner[has]], along)
        first_rows = np.concatenate([np.cross(here - centre, along) / reach, along], axis=1)
        # The other side's points on the moving side, along its normals: the pairs are
        # found where the moving side was given, the distances taken where it is now.
        has, partner = _same_facing_partners(
            own_tree, normals, (other_points - shift) @ rotation, other_normals @ rotation
        )
        there = other_points[has]
        along = turned[partner[has]]
        second = np.einsum("ij,ij->i", moved[partner[has]] - there, along)
        second_rows = np.concatenate([np.cross(there - centre, along) / reach, along], axis=1)
        counts = (len(first), len(second))
        if min(counts) < FACING_MIN_PAIRS:
            ended = "too few pairs"
            break
        matrix = np.zeros((6, 6))
        vector = np.zeros(6)
        spreads: list[float] = []
        for residual, jacobian in ((first, first_rows), (second, second_rows)):
            size = np.abs(residual)
            keep = size <= np.quantile(size, BOTH_WAYS_KEPT)
            kept = jacobian[keep]
            matrix += kept.T @ kept / len(kept)
            vector += kept.T @ residual[keep] / len(kept)
            spreads.append(float(np.sqrt(np.mean(residual[keep] ** 2))))
        spread = (spreads[0], spreads[1])
        values, vectors = np.linalg.eigh(matrix)
        determined = values > FACING_UNDETERMINED * values.max()
        held = int((~determined).sum())
        update = vectors[:, determined] @ (
            (vectors[:, determined].T @ -vector) / values[determined]
        )
        if not np.all(np.isfinite(update)):
            ended = "not finite"
            break
        change, carried = _small_motion(update[:3] / reach, update[3:], centre)
        shift = change @ shift + carried
        rotation = change @ rotation
        step_mm = float(np.linalg.norm(update[:3]) + np.linalg.norm(update[3:]))
        if step_mm < FACING_SETTLED_MM:
            ended = "settled"
            break
    record.update(
        ended=ended,
        rounds=rounds,
        pairs=counts[0],
        pairs_back=counts[1],
        kept_rms=spread[0],
        kept_rms_back=spread[1],
        last_step_mm=step_mm,
        undetermined_directions=held,
    )
    return rotation, shift, record


def _join_both_ways(
    registered: _Registered,
    frames: Sequence[int],
    confirmed: Rigid,
    fitted: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
) -> tuple[Rigid, dict[str, object]]:
    """``fitted``, the same-facing fit's placement, fitted once more with no way round.

    :func:`_both_ways_fit` between the piece's frames that land and the
    assembly, on the depth images' own points where the join was handed them
    (:class:`DepthImages`) and on the registration clouds where it was not.
    Used on the terms the same-facing fit is: it ended on its own and left the
    piece's surface within :data:`HALF_SURFACE_RMS_MM` of where it was
    confirmed. Otherwise ``fitted`` stands and the record says why.
    """
    import numpy as np

    record: dict[str, object] = {"used": False, "frames": len(frames)}
    poses = [registered.pose_at(position) for position in frames]
    if assembly.images is not None:
        record["points_from"] = "the depth images"
        other_points, other_normals = assembly.image_surface()
        points, normals = assembly.images.placed(frames, poses)  # type: ignore[arg-type]
    else:
        record["points_from"] = "the registration clouds"
        other_points, other_normals = assembly.seen_surface(clouds)
        points, normals = _seen_surface(clouds, frames, poses)  # type: ignore[arg-type]
    if len(points) < FACING_MIN_PAIRS or len(other_points) < FACING_MIN_PAIRS:
        record.update(points=len(points), other_points=len(other_points))
        record["reason"] = f"fewer than {FACING_MIN_PAIRS} points to pair"
        return fitted, record
    began = np.asarray(fitted.rotation, dtype=np.float64)
    rotation, shift, fit = _both_ways_fit(
        points @ began.T + np.asarray(fitted.translation, dtype=np.float64),
        normals @ began.T,
        other_points,
        other_normals,
    )
    record.update(fit)
    if fit["ended"] != "settled":
        record["reason"] = {
            "cap": f"it was still moving after {BOTH_WAYS_ROUNDS} rounds",
            "too few pairs": (
                f"only {fit['pairs']} and {fit['pairs_back']} pairs face the same way, "
                f"under {FACING_MIN_PAIRS} one way or the other"
            ),
            "not finite": "a step was not finite",
        }[cast(str, fit["ended"])]
        return fitted, record
    both = Rigid.of(
        tuple(tuple(float(v) for v in row) for row in rotation),  # type: ignore[arg-type]
        tuple(float(v) for v in shift),  # type: ignore[arg-type]
        repair_roundoff=True,
    ).compose(fitted)
    from_confirmed, _ = _surface_motion(points, confirmed, both)
    moved, largest = _surface_motion(points, fitted, both)
    record.update(
        moved_surface_rms=moved,
        moved_surface_largest=largest,
        moved_rotation_degrees=math.degrees(fitted.inverse().compose(both).rotation_angle),
        from_confirmed_rms=from_confirmed,
        transform=both.as_dict(),
    )
    if from_confirmed > HALF_SURFACE_RMS_MM:
        record["reason"] = (
            f"it would leave the piece's surface {from_confirmed:.2f} mm RMS from where it was "
            f"confirmed, over the {HALF_SURFACE_RMS_MM:g} mm its halves were held to"
        )
        return fitted, record
    record["used"] = True
    return both, record


def _try_join_both_ways(
    registered: _Registered,
    frames: Sequence[int],
    confirmed: Rigid,
    fitted: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
) -> tuple[Rigid, Mapping[str, object]]:
    """:func:`_join_both_ways`, where a fit that raises leaves the same-facing fit's placement."""
    try:
        return _join_both_ways(registered, frames, confirmed, fitted, assembly, clouds)
    except Exception as exc:
        return fitted, {"used": False, "reason": _failure("fit both ways", exc)}


def _placed_by_its_surfaces(
    registered: _Registered,
    frames: Sequence[int],
    confirmed: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
) -> tuple[Rigid, Mapping[str, object]]:
    """Where a confirmed piece is joined: the two fits on same-facing surfaces, in their order.

    The same-facing fit brings the piece from where nearest points left it,
    a millimetre and more away on a sheet seen from both sides, to within a
    few tenths; the fit with no way round was probed from there and starts
    there. Where the first was not used the second is not run, and the piece
    stays where it was confirmed.
    """
    placed, facing = _try_facing_fit(registered, frames, confirmed, assembly, clouds)
    if not facing.get("used"):
        return placed, facing
    placed, both = _try_join_both_ways(registered, frames, confirmed, placed, assembly, clouds)
    return placed, {**facing, "both_ways": both}


def _both_ways_words(both: Mapping[str, object]) -> str:
    """What the fit with no way round did to the same-facing fit's placement, in a clause."""
    if not both.get("used"):
        return f"the fit both ways was not used ({both.get('reason')})"
    return (
        f"then fitted both ways on {both.get('points_from')}: "
        f"{int(cast(int, both['pairs']))} and {int(cast(int, both['pairs_back']))} pairs, "
        f"which moved its surface {float(cast(float, both['moved_surface_rms'])):.2f} mm RMS"
    )


def _facing_words(facing: Mapping[str, object]) -> str:
    """What the same-facing fit did to a confirmed placement, in a line."""
    if not facing.get("used"):
        return f"placed as confirmed; the same-facing fit was not used ({facing.get('reason')})"
    both = facing.get("both_ways")
    return _same_facing_words(facing) + (
        f"; {_both_ways_words(cast('Mapping[str, object]', both))}" if both else ""
    )


def _same_facing_words(facing: Mapping[str, object]) -> str:
    return (
        f"placed by the surfaces both saw from the same side: "
        f"{int(cast(int, facing['pairs']))} pairs, "
        f"{float(cast(float, facing['weighted_rms'])):.3f} mm weighted RMS; its surface moved "
        f"{float(cast(float, facing['moved_surface_rms'])):.2f} mm RMS and "
        f"{float(cast(float, facing['moved_rotation_degrees'])):.2f} deg from where it was "
        "confirmed"
    )


def _confirm(
    registered: _Registered,
    initial: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
    *,
    backend: str,
    searched: bool = True,
    chosen: _Placement | None = None,
) -> _Confirmation:
    """Place the whole piece from ``initial``, then two disjoint halves of it from nothing.

    The whole-piece placement is ``initial`` refined over every frame of the
    piece that lands on the assembly (:func:`_refine`). Each half is searched
    for independently and refined over its own frames the same way, and both
    must put the piece's own surface within :data:`HALF_SURFACE_RMS_MM` RMS of
    where the whole piece puts it (:func:`_surface_motion`).

    A refinement is used only where it converges and clears its gates. Where
    it does not, a placement the search accepted stands as the search left it
    - it cleared every gate over its own window - and the record says so;
    ``searched=False`` marks ``initial`` as a recorded live join, which the
    search never accepted here, and then nothing stands in for it. ``chosen``
    is the search's placement where it weighed several (:func:`_choose`): its
    refinement over the same frames is the one that would be run here.

    A piece that is confirmed is then placed by the surfaces it and the
    assembly saw from the same side (:func:`_facing_fit`), or left where it was
    confirmed; and where that fit was used, once more by a fit that takes
    neither side as the fixed one (:func:`_join_both_ways`). The record says
    which of them placed it.
    """
    first, _ = _landing(registered, initial, assembly, clouds)
    needed = 2 * MIN_HALF_FRAMES
    if len(first) < needed:
        return _Confirmation(
            False,
            f"only {len(first)} of its frames land on the assembly under this placement, and "
            f"confirming it takes two disjoint halves of at least {MIN_HALF_FRAMES}",
            (),
            len(first),
            0.0,
            None,
            None,
        )
    whole = _refined_already(chosen, first) or _refine(
        registered, first, initial, assembly, clouds, backend=backend
    )
    record = {**whole.record, "used": whole.transform is not None, "refusal": whole.refusal or None}
    if whole.transform is not None:
        placement = whole.transform
    elif searched:
        placement = initial
    else:
        return _Confirmation(
            False,
            f"the whole piece could not be placed from it: {whole.refusal}",
            (),
            len(first),
            0.0,
            None,
            record,
        )
    landing, mean = _landing(registered, placement, assembly, clouds)
    if len(landing) < needed:
        return _Confirmation(
            False,
            f"only {len(landing)} of its frames land on the assembly under the whole-piece "
            f"placement, and confirming it takes two disjoint halves of at least "
            f"{MIN_HALF_FRAMES}",
            (),
            len(landing),
            mean,
            None,
            record,
            placement,
        )
    # Alternate frames: each half covers everything the piece showed the
    # assembly, from frames the other half does not hold. A split into the
    # earlier and the later frames was measured first and refused a piece
    # the search placed within 0.23 degrees of the truth (the synthetic
    # quarter turn across a corner): its later frames, placed alone, were
    # ambiguous - which is the view, not the placement, failing a test.
    halves: list[HalfCheck] = []
    failures: list[str] = []
    surface: NDArray[np.float64] | None = None
    for half in (landing[0::2], landing[1::2]):
        stage = "half-split check"
        try:
            found, refused = _search(registered, half, assembly, clouds, backend=backend)
            if found is None:
                halves.append(
                    HalfCheck(
                        tuple(half),
                        False,
                        evidence_summary(refused) if refused is not None else "nothing to place",
                        None,
                        None,
                        None,
                        False,
                    )
                )
                continue
            alone = _refined_already(found, half) or _refine(
                registered, half, found.transform, assembly, clouds, backend=backend
            )
            words = evidence_summary(found.result) if found.result is not None else ""
            if found.candidates:
                words += f"; {_chosen_words(found)}"
            if alone.transform is None:
                words += (
                    f"; its refinement was not used ({alone.refusal}), the search's placement was"
                )
            if surface is None:
                surface = _surface(registered, clouds)
            stage = "surface motion"
            rms, largest = _surface_motion(surface, placement, alone.transform or found.transform)
            turned = placement.inverse().compose(alone.transform or found.transform)
            halves.append(
                HalfCheck(
                    tuple(half),
                    True,
                    words,
                    rms,
                    largest,
                    math.degrees(turned.rotation_angle),
                    rms <= HALF_SURFACE_RMS_MM,
                )
            )
        except Exception as exc:
            # A half that cannot be placed or compared is a half that is not placed.
            failures.append(_failure(stage, exc))
            halves.append(HalfCheck(tuple(half), False, failures[-1], None, None, None, False))
    confirmed = all(half.accepted and half.agree for half in halves)
    if confirmed:
        reason = ""
    elif failures:
        reason = "; ".join(dict.fromkeys(failures))
    else:
        reason = (
            "its two halves, placed independently, did not both put the piece's own surface "
            f"where the whole piece did (within {HALF_SURFACE_RMS_MM:g} mm RMS over its points)"
        )
    used: Rigid | None = None
    facing: Mapping[str, object] | None = None
    if confirmed:
        used, facing = _placed_by_its_surfaces(registered, landing, placement, assembly, clouds)
    return _Confirmation(
        confirmed,
        reason,
        tuple(halves),
        len(landing),
        mean,
        used,
        record,
        placement,
        facing,
    )


def _refined_already(placement: _Placement | None, frames: Sequence[int]) -> _Refined | None:
    """The refinement :func:`_choose` ran for ``placement``, if it ran over exactly ``frames``."""
    if placement is None or placement.refined is None:
        return None
    return placement.refined if placement.refined_over == tuple(frames) else None


def _chosen_words(placement: _Placement) -> str:
    """How a placement was chosen among the distinct ones its windows were accepted at."""
    weighed = [entry for entry in placement.candidates if entry.get("weighed", True)]
    figures = []
    for entry in weighed:
        fit = cast(Mapping[str, object], entry["refinement"])
        if "rmse" in fit:
            figures.append(
                f"{'taken: ' if entry['taken'] else ''}residual "
                f"{float(cast(float, fit['rmse'])):.3f}, overlap "
                f"{float(cast(float, fit['overlap'])):.2f}"
                f"{'' if entry['cleared'] else ', refused'}"
            )
        else:
            figures.append(f"{'taken: ' if entry['taken'] else ''}not fitted")
    return (
        f"its windows were accepted at {len(placement.candidates)} distinct placements, "
        f"{len(weighed)} weighed over {'/'.join(str(entry['refined_over']) for entry in weighed)} "
        f"frames ({'; '.join(figures)})"
    )


def _try_confirm(
    registered: _Registered,
    initial: Rigid,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
    *,
    backend: str,
    searched: bool = True,
    chosen: _Placement | None = None,
) -> _Confirmation:
    """:func:`_confirm`, where a stage that raises is a confirmation that did not hold."""
    # ``chosen`` is passed on only where there is one, so that a search with one
    # distinct placement asks for exactly what it asked for before there was a choice.
    more = {} if chosen is None or chosen.refined is None else {"chosen": chosen}
    try:
        return _confirm(
            registered, initial, assembly, clouds, backend=backend, searched=searched, **more
        )
    except Exception as exc:
        return _Confirmation(False, _failure("confirmation", exc), (), None, None, None, None)


def _live_placement(
    registered: _Registered, join: PieceJoin, assembly: _Assembly, positions_of: Mapping[int, int]
) -> Rigid | None:
    """What a recorded live join says the piece's placement is, if the assembly can express it."""
    reference = positions_of.get(join.reference_index)
    anchor = positions_of.get(join.anchor_index)
    if reference is None or anchor is None or reference not in assembly.poses:
        return None
    anchor_pose = registered.pose_at(anchor)
    if anchor_pose is None:
        return None
    return assembly.poses[reference].compose(join.transform).compose(anchor_pose.inverse())


def _compare(registered: _Registered, first: Rigid, second: Rigid) -> dict[str, object]:
    agreement = placement_agreement(
        {
            p: first.compose(pose)
            for p, pose in zip(registered.positions, registered.poses, strict=True)
        },
        {
            p: second.compose(pose)
            for p, pose in zip(registered.positions, registered.poses, strict=True)
        },
    )
    return agreement.as_dict()


def _join(
    registered: _Registered,
    assembly: _Assembly,
    clouds: Sequence[Sequence[Point]],
    positions_of: Mapping[int, int],
    *,
    backend: str,
    use_live_joins: bool,
    report: Callable[[str], None],
) -> tuple[PieceOutcome, Rigid | None]:
    """Join one registered piece to the assembly by evidence, or say why it cannot be."""
    piece = registered.piece
    base = {
        "number": piece.number,
        "segment": piece.segment,
        "started_by": piece.started_by,
        "frames": len(piece.positions),
        "placed": len(registered.positions),
    }
    live = (
        _live_placement(registered, piece.join, assembly, positions_of)
        if piece.join is not None
        else None
    )
    live_note: str | None = None
    if piece.join is not None and live is None:
        live_note = (
            f"its {piece.join.kind} ({piece.join.source}) relates it to frame "
            f"{piece.join.reference_index}, which is not placed in the assembly yet"
        )
        if registered.thinned or assembly.thinned:
            live_note = (
                f"its {piece.join.kind} ({piece.join.source}) relates frame "
                f"{piece.join.anchor_index} to frame {piece.join.reference_index}; this join is "
                "made on thinned copies of pieces registered as turns of the turntable, which "
                "need not hold those frames, so it is not consulted"
            )
    if live is not None and piece.join is not None and use_live_joins:
        checked = _try_confirm(registered, live, assembly, clouds, backend=backend, searched=False)
        moved = checked.refinement or {}
        held = bool(moved.get("moved_within_same_placement"))
        if checked.confirmed and checked.placement is not None and held:
            return (
                PieceOutcome(
                    **base,  # type: ignore[arg-type]
                    status=JOINED_LIVE,
                    reason="",
                    live=f"its {piece.join.kind} was confirmed offline",
                    overlap=checked.overlap,
                    frames_on_assembly=checked.landing,
                    halves=checked.halves,
                    placement={
                        "transform": checked.placement.as_dict(),
                        "source": piece.join.source,
                        "recorded": live.as_dict(),
                        "confirmed_transform": None
                        if checked.whole is None
                        else checked.whole.as_dict(),
                        "facing_fit": checked.facing,
                    },
                    refinement=checked.refinement,
                ),
                checked.placement,
            )
        why = (
            checked.reason
            if not checked.confirmed
            else (
                f"refined over its {moved.get('frames')} frames on the assembly, the evidence "
                f"moves it {float(cast(float, moved.get('moved_rotation_degrees', 0.0))):.2f} deg "
                f"and {float(cast(float, moved.get('moved_translation', 0.0))):.2f} mm, outside "
                "the same-placement tolerance - the frame it was recorded against may be placed "
                "differently here than it was live"
            )
        )
        live_note = f"its {piece.join.kind} was NOT confirmed offline: {why}"
        report(f"  piece {piece.number}: {live_note}; searching for it offline")
    try:
        found, refused = _search(
            registered, registered.positions, assembly, clouds, backend=backend
        )
    except Exception as exc:
        return (
            PieceOutcome(
                **base,  # type: ignore[arg-type]
                status=LEFT_OUT,
                reason=_failure("search", exc),
                live=live_note,
            ),
            None,
        )
    if found is None:
        why = evidence_summary(refused) if refused is not None else "nothing to place"
        return (
            PieceOutcome(
                **base,  # type: ignore[arg-type]
                status=LEFT_OUT,
                reason=f"no window of it could be placed against the assembly ({why})",
                live=live_note,
                placement=None if refused is None else refused.as_dict(),
            ),
            None,
        )
    if found.candidates:
        report(f"  piece {piece.number}: {_chosen_words(found)}")
    checked = _try_confirm(
        registered, found.transform, assembly, clouds, backend=backend, chosen=found
    )
    final = checked.whole if checked.whole is not None else found.transform
    comparison = _compare(registered, final, live) if live is not None else None
    if comparison is not None and not use_live_joins and piece.join is not None:
        same = "the same placement" if comparison["agree"] else "NOT the same placement"
        live_note = (
            f"its {piece.join.kind} was set aside for this run; offline placement vs live: "
            f"{comparison['worst_rotation_degrees']:.2f} deg, "
            f"{comparison['worst_translation']:.2f} mm at worst over its frames ({same})"
        )
    record: dict[str, object] = {
        "transform": final.as_dict(),
        "window_positions": list(found.positions),
        "window_transform": found.transform.as_dict(),
        "relocalization": found.result.as_dict() if found.result is not None else None,
    }
    if found.candidates:
        record["candidates"] = [dict(entry) for entry in found.candidates]
    if checked.confirmed and checked.placement is not None:
        # The placement the piece is joined at; where it was confirmed is kept beside it.
        record["transform"] = checked.placement.as_dict()
        record["confirmed_transform"] = final.as_dict()
        record["facing_fit"] = checked.facing
        if checked.facing is not None:
            report(f"  piece {piece.number}: {_facing_words(checked.facing)}")
    if not checked.confirmed or checked.placement is None:
        return (
            PieceOutcome(
                **base,  # type: ignore[arg-type]
                status=LEFT_OUT,
                reason=checked.reason,
                live=live_note,
                overlap=checked.overlap,
                frames_on_assembly=checked.landing,
                halves=checked.halves,
                placement=record,
                live_comparison=comparison,
                refinement=checked.refinement,
            ),
            None,
        )
    return (
        PieceOutcome(
            **base,  # type: ignore[arg-type]
            status=JOINED_OFFLINE,
            reason="",
            live=live_note,
            overlap=checked.overlap,
            frames_on_assembly=checked.landing,
            halves=checked.halves,
            placement=record,
            live_comparison=comparison,
            refinement=checked.refinement,
        ),
        checked.placement,
    )


def _unplaced(registered: _Registered, reason: str) -> PieceOutcome:
    """A registered piece that was left out for ``reason``, with nothing else known of it."""
    piece = registered.piece
    return PieceOutcome(
        number=piece.number,
        segment=piece.segment,
        started_by=piece.started_by,
        frames=len(piece.positions),
        placed=len(registered.positions),
        status=LEFT_OUT,
        reason=reason,
    )


def _register(
    piece: PieceInput,
    clouds: Sequence[Sequence[Point]],
    *,
    backend: str,
    workers: int,
    point_to_plane: bool,
    robust: bool,
    joint_refinement: bool,
    report: Callable[[str], None],
    register: Register | None = None,
    turntable: TurntableFrames | None = None,
) -> _Registered | PieceOutcome:
    base = {
        "number": piece.number,
        "segment": piece.segment,
        "started_by": piece.started_by,
        "frames": len(piece.positions),
    }
    if len(piece.positions) < MIN_PIECE_FRAMES:
        return PieceOutcome(
            **base,  # type: ignore[arg-type]
            placed=0,
            status=LEFT_OUT,
            reason=(
                f"it holds {len(piece.positions)} frame(s), under the {MIN_PIECE_FRAMES} a piece "
                "is joined from - two disjoint halves of at least three"
            ),
        )
    report(f"registering piece {piece.number} ({len(piece.positions)} frames) on its own")

    def progress(line: str) -> None:
        report(f"  piece {piece.number}: {line.strip()}")

    try:
        own = [clouds[position] for position in piece.positions]
        how = BY_FRAMES
        result: SweepReconstruction | None = None
        if register is not None:
            result = register(own, progress)
        elif turntable is not None:
            result = _as_a_turn(piece, own, turntable, backend=backend, progress=progress)
            if result is not None:
                how = BY_TURNTABLE
        if result is None:
            result = reconstruct_sweep(
                own,
                backend=backend,
                workers=workers,
                point_to_plane=point_to_plane,
                robust=robust,
                joint_refinement=joint_refinement,
                on_progress=progress,
            )
        positions = [piece.positions[index] for index in result.positions]
        poses = list(result.poses)
        if len(poses) != len(positions):
            raise ValueError(f"{len(poses)} poses for {len(positions)} placed frames")
    except PipelineNotAllowed as exc:
        return PieceOutcome(
            **base,  # type: ignore[arg-type]
            placed=0,
            status=LEFT_OUT,
            reason=f"it could not be registered on its own: {exc}",
        )
    except Exception as exc:
        return PieceOutcome(
            **base,  # type: ignore[arg-type]
            placed=0,
            status=LEFT_OUT,
            reason=_failure("registration", exc),
        )
    if len(positions) < MIN_PIECE_FRAMES:
        return PieceOutcome(
            **base,  # type: ignore[arg-type]
            placed=len(positions),
            status=LEFT_OUT,
            reason=(
                f"only {len(positions)} of its frames could be placed, under the "
                f"{MIN_PIECE_FRAMES} a piece is joined from"
            ),
        )
    return _Registered(piece, positions, poses, result, how)


def _as_a_turn(
    piece: PieceInput,
    own: Sequence[Sequence[Point]],
    frames: TurntableFrames,
    *,
    backend: str,
    progress: Callable[[str], None],
) -> SweepReconstruction | None:
    """The piece registered as a turn of the turntable, or None where it is not one.

    What a capture in one piece is offered first, offered to a piece: the
    model's own detection and its own card decide, and a piece it does not
    take is registered frame by frame as every piece was. So is a piece the
    attempt fails on in any other way: the attempt is an offer, and a piece is
    never lost to it.
    """
    from scanner3d.turntable import TurntableNotDetected, TurntableUnusable, register_turntable

    times: list[float] | None = None
    if frames.times is not None:
        began = frames.times[piece.positions[0]]
        times = [frames.times[position] - began for position in piece.positions]
    try:
        model = register_turntable(
            own,
            raws=[frames.raws[position] for position in piece.positions],
            depth_scale=frames.depth_scale,
            times=times,
            backend=backend,
            on_progress=progress,
        )
    except TurntableNotDetected as exc:
        progress(f"registering frame by frame: {exc}")
        return None
    except TurntableUnusable as exc:
        progress(f"registering frame by frame; the turntable model was refused: {exc}")
        return None
    except Exception as exc:
        progress(f"registering frame by frame; {_failure('the turntable attempt', exc)}")
        return None
    progress(model.statement())
    return model.as_reconstruction()


def _join_view(registered: _Registered, limit: int) -> _Registered:
    """What a join is made on: the piece, or a thinned copy of a turn of the turntable."""
    if registered.how != BY_TURNTABLE or len(registered.positions) <= limit:
        return registered
    stride = -(-len(registered.positions) // limit)
    return _Registered(
        registered.piece,
        registered.positions[::stride],
        registered.poses[::stride],
        registered.result,
        registered.how,
        thinned=True,
    )


def _one_motion(whole: _Registered, assembly: _Assembly) -> Rigid:
    """The one motion that carried a thinned piece into the assembly, checked on its last frame."""
    held = [position for position in whole.positions if position in assembly.poses]
    first, last = held[0], held[-1]
    own_first, own_last = whole.pose_at(first), whole.pose_at(last)
    if own_first is None or own_last is None:  # pragma: no cover - they were just found
        raise ValueError(f"piece {whole.piece.number} has no pose for a frame it placed")
    motion = assembly.poses[first].compose(own_first.inverse())
    off = math.dist(motion.compose(own_last).translation, assembly.poses[last].translation)
    if off > ONE_MOTION_MM:
        raise ValueError(
            f"piece {whole.piece.number} was joined on a thinned copy, and its frame {last} "
            f"sits {off:.6f} from where the motion of its frame {first} puts it; one piece "
            "moved as one cannot"
        )
    return motion


def _grow(
    seed: _Registered,
    candidates: Sequence[_Registered],
    clouds: Sequence[Sequence[Point]],
    positions_of: Mapping[int, int],
    *,
    backend: str,
    use_live_joins: bool,
    report: Callable[[str], None],
    images: _ImagePoints | None = None,
) -> tuple[_Assembly, dict[int, PieceOutcome]]:
    """Join pieces to the assembly grown from ``seed``, best first, until none will."""
    assembly = _Assembly(images=images)
    assembly.add(seed.piece.number, seed.positions, seed.poses, thinned=seed.thinned)
    outcomes: dict[int, PieceOutcome] = {
        seed.piece.number: PieceOutcome(
            number=seed.piece.number,
            segment=seed.piece.segment,
            started_by=seed.piece.started_by,
            frames=len(seed.piece.positions),
            placed=len(seed.positions),
            status=ANCHOR,
            reason="",
        )
    }
    remaining = {registered.piece.number: registered for registered in candidates}
    confirmed: dict[int, tuple[PieceOutcome, Rigid]] = {}
    tried_at: dict[int, int] = {}
    while remaining:
        for number, registered in remaining.items():
            if number in confirmed or tried_at.get(number) == assembly.version:
                continue
            report(
                f"joining piece {number} ({len(registered.positions)} placed frames) to the "
                f"assembly of piece(s) {', '.join(str(m) for m in assembly.members)}"
            )
            try:
                outcome, placement = _join(
                    registered,
                    assembly,
                    clouds,
                    positions_of,
                    backend=backend,
                    use_live_joins=use_live_joins,
                    report=report,
                )
            except Exception as exc:
                outcome, placement = _unplaced(registered, _failure("join", exc)), None
            tried_at[number] = assembly.version
            if placement is not None:
                confirmed[number] = (outcome, placement)
            else:
                outcomes[number] = outcome
            report(f"  {outcome.statement()}")
        if not confirmed:
            break
        number = max(
            confirmed,
            key=lambda n: (confirmed[n][0].frames_on_assembly or 0, confirmed[n][0].overlap or 0.0),
        )
        outcome, placement = confirmed.pop(number)
        registered = remaining.pop(number)
        try:
            moved = [placement.compose(p) for p in registered.poses]
            assembly.add(number, registered.positions, moved, thinned=registered.thinned)
        except Exception as exc:
            outcomes[number] = _left_out(outcome, _failure("join", exc))
            continue
        outcomes[number] = outcome
    return assembly, outcomes


def _progress_errors_stop_the_run[**P](
    function: Callable[P, SweepReconstruction],
) -> Callable[P, SweepReconstruction]:
    """Give back what the progress callback raised, as it raised it, once the guards are past."""

    @functools.wraps(function)
    def run(*args: P.args, **kwargs: P.kwargs) -> SweepReconstruction:
        try:
            return function(*args, **kwargs)
        except _ProgressRaised as raised:
            error = raised.error
        # Raised outside the handler, so that the original carries no context of this one.
        raise error

    return run


@_progress_errors_stop_the_run
def assemble(
    pieces: Sequence[PieceInput],
    clouds: Sequence[Sequence[Point]],
    frame_indices: Sequence[int],
    *,
    backend: str = "python",
    workers: int = 1,
    point_to_plane: bool = True,
    robust: bool = True,
    joint_refinement: bool = True,
    use_live_joins: bool = True,
    on_progress: Progress = None,
    register: Register | None = None,
    turntable: TurntableFrames | None = None,
    images: DepthImages | None = None,
) -> SweepReconstruction:
    """Register each piece on its own, join them by evidence, and refine the whole together.

    ``turntable`` hands over what the turntable model needs for every frame;
    with it each piece is tried as a turn of the turntable first (the module
    docstring, "A part scanned on the turntable in more than one pose").
    ``images`` hands over the frames as depth images; with them the last fit
    of a join takes its points from the images ("A join has no way round").

    ``clouds`` are every frame of the capture in sequence order and
    ``frame_indices`` their global indices, which is what recorded joins name.
    ``use_live_joins=False`` sets every recorded join aside, so that what the
    evidence alone does can be compared with what was recorded live.

    Returns a :class:`~scanner3d.pipeline.SweepReconstruction` of the largest
    joined assembly: its poses for the placed frames of the joined pieces, in
    sequence order, every other frame among the dropped ones with the reason
    its piece was left out, and :attr:`~scanner3d.pipeline.SweepReconstruction.pieces`
    saying what became of each piece. Raises
    :class:`~scanner3d.pipeline.PipelineNotAllowed` when not one piece could be
    registered. A stage that raises for one piece leaves that piece out, with
    the reason, and never refuses the others (the module docstring, 7);
    ``on_progress`` raising is the caller ending the run and is raised as it was.
    """

    def report(message: str) -> None:
        if callable(on_progress):
            try:
                on_progress(message)
            except Exception as exc:
                raise _ProgressRaised(exc) from None

    began = time.monotonic()
    if len(frame_indices) != len(clouds):
        raise PipelineNotAllowed(f"{len(clouds)} clouds and {len(frame_indices)} frame indices")
    positions_of = {index: position for position, index in enumerate(frame_indices)}
    report(f"this capture was scanned in {len(pieces)} pieces; registering each on its own")
    registered: list[_Registered] = []
    outcomes: dict[int, PieceOutcome] = {}
    for piece in pieces:
        found = _register(
            piece,
            clouds,
            backend=backend,
            workers=workers,
            point_to_plane=point_to_plane,
            robust=robust,
            joint_refinement=joint_refinement,
            report=report,
            register=register,
            turntable=turntable,
        )
        if isinstance(found, PieceOutcome):
            outcomes[piece.number] = found
            report(f"  {found.statement()}")
        else:
            registered.append(found)
    if not registered:
        raise PipelineNotAllowed(
            "not one piece of this capture could be registered on its own: "
            + "; ".join(outcome.statement() for outcome in outcomes.values())
        )
    registered.sort(key=lambda r: (-len(r.positions), r.piece.number))
    whole = {r.piece.number: r for r in registered}
    joined_on: dict[int, int] = {}

    def views(anchor: _Registered, others: Sequence[_Registered]) -> list[_Registered]:
        """What a join is made on: a turn of the turntable thinned, any other piece as it is."""
        made = [_join_view(anchor, JOIN_ANCHOR_FRAMES)]
        made.extend(_join_view(other, JOIN_PIECE_FRAMES) for other in others)
        for view in made:
            joined_on.pop(view.piece.number, None)
            if view.thinned:
                joined_on[view.piece.number] = len(view.positions)
                report(
                    f"piece {view.piece.number} was registered as a turn of the turntable and "
                    f"is rigid under it: it is joined on {len(view.positions)} of its "
                    f"{len(whole[view.piece.number].positions)} placed frames, and every frame "
                    "of it is placed by the one motion found"
                )
        return made

    def frames_in(grown: _Assembly) -> int:
        """Every placed frame of the assembly's pieces, whatever copy they were joined on."""
        return sum(len(whole[number].positions) for number in grown.members)

    image_points = None if images is None else _ImagePoints(images)
    seed, *candidates = views(registered[0], registered[1:])
    assembly, joined = _grow(
        seed,
        candidates,
        clouds,
        positions_of,
        backend=backend,
        use_live_joins=use_live_joins,
        report=report,
        images=image_points,
    )
    left = [r for r in registered[1:] if joined[r.piece.number].status == LEFT_OUT]
    # The largest joined assembly is the one exported. The pieces left out of
    # this one could only make a larger one between them if they hold more
    # frames than it does, so they are only tried against each other then.
    if len(left) >= 2 and sum(len(r.positions) for r in left) > frames_in(assembly):
        report("the pieces left out hold more frames than the assembly; joining them to each other")
        seed, *candidates = views(left[0], left[1:])
        other, among = _grow(
            seed,
            candidates,
            clouds,
            positions_of,
            backend=backend,
            use_live_joins=use_live_joins,
            report=report,
            images=image_points,
        )
        if frames_in(other) > frames_in(assembly):
            for number in assembly.members:
                joined[number] = _left_out(
                    joined[number],
                    f"its assembly of {frames_in(assembly)} frames is smaller than the "
                    f"{frames_in(other)} joined from piece(s) "
                    f"{', '.join(str(m) for m in other.members)}",
                )
            assembly = other
            joined.update(among)
        else:
            for number in other.members:
                if number in among and among[number].joined and number in joined:
                    joined[number] = _left_out(
                        joined[number],
                        f"{joined[number].reason}; it joins piece(s) "
                        f"{', '.join(str(m) for m in other.members if m != number)} but that "
                        "assembly is smaller than the one exported",
                    )
    outcomes.update(joined)
    # What each registered piece's outcome says of the piece itself, not of the
    # copy it was joined on: every placed frame, how it was registered, and how
    # many of its frames the join was made on where that was not all of them.
    for r in registered:
        outcomes[r.piece.number] = replace(
            outcomes[r.piece.number],
            placed=len(r.positions),
            registration=r.how,
            joined_on=joined_on.get(r.piece.number),
        )
    # A piece joined on a thinned copy is placed whole by the one motion that
    # carried the copy: it is rigid under its model, and nothing else moved it.
    placed_at = dict(assembly.poses)
    for number in assembly.members:
        if number not in joined_on:
            continue
        motion = _one_motion(whole[number], assembly)
        for position, pose in zip(whole[number].positions, whole[number].poses, strict=True):
            placed_at[position] = motion.compose(pose)
    order = sorted(placed_at)
    piece_of = {position: r.piece.number for r in registered for position in r.positions}
    poses = [placed_at[position] for position in order]
    from scanner3d.joint_refinement import refine_poses, skipped

    turns = [number for number in assembly.members if whole[number].how == BY_TURNTABLE]
    refinement: JointRefinement
    if joint_refinement and len(assembly.members) > 1 and turns:
        why = (
            f"piece(s) {', '.join(str(number) for number in sorted(turns))} of this join were "
            "registered as turns of the turntable, each rigid about its one axis, and refining "
            "frames one by one across the join would undo that"
        )
        report(f"no joint refinement across the pieces: {why}")
        final, refinement = tuple(poses), skipped(why, len(order))
    elif joint_refinement and len(assembly.members) > 1:
        report(f"joint refinement across the {len(assembly.members)} joined pieces")
        try:
            final, refinement = refine_poses(
                [clouds[position] for position in order],
                poses,
                backend=backend,
                on_progress=report,
                pieces=[piece_of[position] for position in order],
            )
        except Exception as exc:
            # The joins stand as they are, and the record says the refinement did not run.
            why = _failure("joint refinement", exc)
            report(f"  {why}; the poses are the ones the joins gave")
            final, refinement = tuple(poses), skipped(why, len(order))
    elif len(assembly.members) == 1:
        # One piece: its own registration's refinement is the refinement.
        anchor = next(r for r in registered if r.piece.number == assembly.members[0])
        final = tuple(poses)
        refinement = anchor.result.joint_refinement or skipped("it was not requested", len(order))
    else:
        final, refinement = tuple(poses), skipped("it was not requested", len(order))
    ordered = [outcomes[piece.number] for piece in pieces if piece.number in outcomes]
    dropped: list[DroppedFrame] = []
    placed_set = set(order)
    for r in registered:
        for item in r.result.dropped:
            position = r.piece.positions[item.frame]
            dropped.append(DroppedFrame(position, item.failure_type, item.message, item.decision))
    for piece in pieces:
        outcome = outcomes[piece.number]
        for position in piece.positions:
            if position in placed_set or any(item.frame == position for item in dropped):
                continue
            dropped.append(
                DroppedFrame(
                    position,
                    PIECE_LEFT_OUT_TYPE,
                    f"piece {piece.number} is not in the exported assembly: {outcome.reason}",
                )
            )
    dropped.sort(key=lambda item: item.frame)
    limitations = [
        f"This capture was scanned in {len(pieces)} pieces. Each was registered on its own and "
        f"joined to the others by evidence: {len(assembly.members)} of them are in this "
        "reconstruction, joined by placing each against the assembly with the relocalization's "
        "search and every one of its gates, and confirmed by placing two disjoint halves of it "
        "independently. What became of each piece, and the evidence, is under pieces.",
        refinement.statement(),
    ]
    for number in sorted(turns):
        thinned = (
            f", joined on {joined_on[number]} of its {len(whole[number].positions)} placed frames "
            "and placed whole by the one motion found"
            if number in joined_on
            else ""
        )
        limitations.append(
            f"Piece {number} was registered as a turn of the turntable{thinned}: "
            + " ".join(whole[number].result.limitations)
        )
    report(f"pieces joined in {time.monotonic() - began:.1f} s")
    return SweepReconstruction(
        poses=tuple(final),
        frames=len(clouds),
        revisits_found=sum(
            r.result.revisits_found for r in registered if r.piece.number in assembly.members
        ),
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=False,
        limitations=tuple(limitations),
        tracking={
            "pieces": {str(r.piece.number): dict(r.result.tracking or {}) for r in registered}
        },
        placed=tuple(order),
        dropped=tuple(dropped),
        joint_refinement=refinement,
        pieces=tuple(outcome.as_dict() for outcome in ordered),
    )


def _left_out(outcome: PieceOutcome, reason: str) -> PieceOutcome:
    return replace(outcome, status=LEFT_OUT, reason=reason)


def assemble_capture(
    sequence: CaptureSequence,
    clouds: Sequence[Sequence[Point]],
    **kwargs: object,
) -> SweepReconstruction:
    """:func:`assemble` for a capture read back by the capture reader."""
    return assemble(
        pieces_of(sequence),
        clouds,
        [frame.index for frame in sequence.frames],
        **kwargs,  # type: ignore[arg-type]
    )


def piece_lines(result: SweepReconstruction) -> list[str]:
    """One line per piece, for a report: joined live, joined offline, or left out, and why."""
    return [str(piece.get("statement", "")) for piece in result.pieces]
