"""Dropping the stretch that disagrees, so the rest of a refused pass can be kept.

Why this exists
---------------
:func:`scanner3d.coherence.check_coherence` refuses a registration whose
revisits do not land on each other, and it refuses the whole of it. Read
against a known shape on 2026-11-10, the fault in the refused captures was a
stretch: four frames of 359 in one, the first ninety of 975 in another, and
every other frame right to a tenth of a millimetre. The owner's rule for
that is to drop the stretch that disagrees and keep the rest.

What it does
------------
1. :func:`every_revisit` pairs every frame, not a sample of them, with the
   frame nearest its pose at each of the next :data:`RETURNS` times the view
   comes back, by the rule :func:`scanner3d.coherence.pose_revisits` uses.
2. Each pair is judged exactly as the check judges it.
3. :func:`resolve` removes frames until no failing pair is left: the frame
   with most failing pairs first, then the one with the larger share of its
   pairs failing, and frames still tied all go, because a pair that fails
   says one of the two is wrong and not which.
4. A frame is vouched for when it has a passing pair with a frame that is
   kept. The stretch is each removed frame and the unvouched frames beside
   it, out to the nearest vouched frame on each side: a frame nothing
   vouches for, next to one shown wrong, is not kept on trust.
5. The rest is accepted only if it is more than half the frames and the
   ordinary check on it does not refuse.

It cannot see a fault no revisit reaches (a pass that never comes back, a
step between two halves that never share a view), and it says so by keeping
such a capture as the check left it.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Final

from scanner3d.coherence import (
    DEFAULT_REQUIRED_AGREEMENT,
    DEFAULT_TOLERANCE,
    POSE_DEPARTURE_DEGREES,
    POSE_RETURN_DEGREES,
    CoherenceNotAllowed,
    CoherenceReport,
    check_coherence,
    period_agreement,
)
from scanner3d.geometry import Rigid
from scanner3d.intrinsics import IntrinsicsRecord
from scanner3d.preparation import DepthBand

#: Serialised shape version for the record this module emits.
SCHEMA_VERSION: Final = 1

#: How many later returns of the view each frame is paired with.
RETURNS: Final = 2

#: The rest must be more than this share of the frames to be kept.
MIN_KEPT_SHARE: Final = 0.5


@dataclass(frozen=True, slots=True)
class JudgedPair:
    """A frame, a later frame holding nearly its pose, and how the two agree."""

    frame: int
    revisit: int
    #: Share of the revisit's points within tolerance of what ``frame``
    #: recorded, or None where too few points could be compared.
    within_tolerance: float | None


@dataclass(frozen=True, slots=True)
class Resolution:
    """Which frames go so that no failing pair is left, and why each went."""

    #: Frames removed because their pairs failed.
    contradicted: tuple[int, ...]
    #: Frames beside a removed one that nothing vouches for.
    unvouched: tuple[int, ...]
    #: Kept frames with a passing pair to another kept frame.
    vouched: tuple[int, ...]

    @property
    def dropped(self) -> tuple[int, ...]:
        return tuple(sorted({*self.contradicted, *self.unvouched}))


@dataclass(frozen=True, slots=True)
class Disagreement:
    """What dropping the stretch that disagrees comes to on one registration."""

    frames: int
    pairs: tuple[JudgedPair, ...]
    required_agreement: float
    resolution: Resolution
    #: The ordinary check on the frames that are kept, or None where nothing
    #: was dropped or too few were left to ask.
    recheck: CoherenceReport | None

    @property
    def dropped(self) -> tuple[int, ...]:
        return self.resolution.dropped

    @property
    def kept(self) -> tuple[int, ...]:
        gone = set(self.dropped)
        return tuple(frame for frame in range(self.frames) if frame not in gone)

    @property
    def failing(self) -> int:
        return sum(
            1
            for pair in self.pairs
            if pair.within_tolerance is not None and pair.within_tolerance < self.required_agreement
        )

    @property
    def accepted(self) -> bool:
        """Whether the rest may stand in for the capture."""
        return self.refusal is None

    @property
    def refusal(self) -> str | None:
        """Why the rest may not be kept, or None when it may."""
        if not self.dropped:
            return "no frame was shown wrong by another, so there is no stretch to drop"
        if len(self.kept) <= MIN_KEPT_SHARE * self.frames:
            return (
                f"dropping the frames that disagree would leave {len(self.kept)} of "
                f"{self.frames}, not more than half"
            )
        if self.recheck is not None and self.recheck.coherent is False:
            return "the frames that would be kept still disagree with each other"
        return None

    def statement(self) -> str:
        if self.refusal is not None:
            return f"nothing dropped: {self.refusal}"
        return (
            f"dropped {len(self.dropped)} of {self.frames} frames that disagree with the rest "
            f"({len(self.resolution.contradicted)} shown wrong by another frame, "
            f"{len(self.resolution.unvouched)} beside them that nothing vouches for)"
        )

    def as_dict(self) -> dict[str, object]:
        return {
            "schema_version": SCHEMA_VERSION,
            "frames": self.frames,
            "pairs_judged": len(self.pairs),
            "pairs_failing": self.failing,
            "pairs_uncheckable": sum(1 for pair in self.pairs if pair.within_tolerance is None),
            "contradicted": list(self.resolution.contradicted),
            "unvouched": list(self.resolution.unvouched),
            "dropped": list(self.dropped),
            "kept": len(self.kept),
            "vouched": len(self.resolution.vouched),
            "accepted": self.accepted,
            "refusal": self.refusal,
            "statement": self.statement(),
            "recheck": None if self.recheck is None else self.recheck.as_dict(),
        }


def every_revisit(
    poses: Sequence[Rigid],
    *,
    returns: int = RETURNS,
    departure_degrees: float = POSE_DEPARTURE_DEGREES,
    return_degrees: float = POSE_RETURN_DEGREES,
    pieces: Sequence[int] | None = None,
) -> list[tuple[int, int]]:
    """Each frame with the frame nearest its pose at each of its next ``returns`` returns.

    The view has left once a later frame is more than ``departure_degrees``
    of rotation away, and has come back while later frames are within
    ``return_degrees``; the nearest frame of each such return is the partner,
    and the view must leave again before another return counts. ``pieces``
    keeps every pair inside one piece, as in the check.
    """
    if pieces is not None and len(pieces) != len(poses):
        raise CoherenceNotAllowed(
            f"{len(pieces)} piece numbers were offered with {len(poses)} poses; nothing was judged"
        )
    if returns < 1:
        raise CoherenceNotAllowed(f"a frame needs at least one return to be paired, got {returns}")
    departure = math.radians(departure_degrees)
    near = math.radians(return_degrees)
    pairs: list[tuple[int, int]] = []
    for frame in range(len(poses) - 1):
        from_frame = poses[frame].inverse()
        left = False
        found = 0
        best: tuple[float, int] | None = None
        for later in range(frame + 1, len(poses)):
            if pieces is not None and pieces[later] != pieces[frame]:
                continue
            angle = from_frame.compose(poses[later]).rotation_angle
            if angle > departure:
                left = True
                if best is not None:
                    pairs.append((frame, best[1]))
                    best = None
                    found += 1
                    if found == returns:
                        break
                continue
            if left and angle <= near and (best is None or angle < best[0]):
                best = (angle, later)
        if best is not None:
            pairs.append((frame, best[1]))
    return pairs


def resolve(
    frames: int,
    pairs: Sequence[JudgedPair],
    *,
    required_agreement: float = DEFAULT_REQUIRED_AGREEMENT,
    pieces: Sequence[int] | None = None,
) -> Resolution:
    """The frames to remove so that no failing pair is left, and the stretch about each."""
    failing: dict[int, set[int]] = {}
    judged: dict[int, set[int]] = {}
    passing: dict[int, set[int]] = {}
    for pair in pairs:
        if pair.within_tolerance is None:
            continue
        for one, other in ((pair.frame, pair.revisit), (pair.revisit, pair.frame)):
            judged.setdefault(one, set()).add(other)
            book = failing if pair.within_tolerance < required_agreement else passing
            book.setdefault(one, set()).add(other)

    removed: set[int] = set()
    while True:
        counts = {
            frame: len(partners - removed)
            for frame, partners in failing.items()
            if frame not in removed
        }
        counts = {frame: count for frame, count in counts.items() if count}
        if not counts:
            break
        most = max(counts.values())
        tied = [frame for frame, count in counts.items() if count == most]
        shares = {frame: most / len(judged[frame] - removed) for frame in tied}
        largest = max(shares.values())
        removed.update(frame for frame in tied if shares[frame] >= largest - 1e-12)

    # Out from every frame that goes, through the frames nothing kept vouches
    # for, to the nearest vouched frame on each side; again until it settles,
    # because a frame vouched for only by one that has since gone is not.
    gone = set(removed)
    while True:
        beside: set[int] = set()
        for frame in gone:
            for step in (-1, 1):
                at = frame + step
                while 0 <= at < frames and at not in gone and not (passing.get(at, set()) - gone):
                    if pieces is not None and pieces[at] != pieces[frame]:
                        break
                    beside.add(at)
                    at += step
        if not beside:
            break
        gone |= beside
    return Resolution(
        contradicted=tuple(sorted(removed)),
        unvouched=tuple(sorted(gone - removed)),
        vouched=tuple(
            frame
            for frame in range(frames)
            if frame not in gone and bool(passing.get(frame, set()) - gone)
        ),
    )


def drop_disagreeing(
    frames: Sequence[bytes],
    poses: Sequence[Rigid],
    *,
    intrinsics: IntrinsicsRecord,
    depth_scale: float,
    depth_band: DepthBand | None = None,
    tolerance: float = DEFAULT_TOLERANCE,
    required_agreement: float = DEFAULT_REQUIRED_AGREEMENT,
    pieces: Sequence[int] | None = None,
    returns: int = RETURNS,
    on_progress: Callable[[int, int], None] | None = None,
) -> Disagreement:
    """Find the stretch of a registration that disagrees with the rest.

    Meant for a registration :func:`scanner3d.coherence.check_coherence` has
    refused. ``Disagreement.accepted`` says whether the kept frames may stand
    in for the capture; where it is False the capture stays refused.
    """
    if len(frames) != len(poses):
        raise CoherenceNotAllowed(
            f"{len(frames)} frames were offered with {len(poses)} poses; nothing was judged"
        )
    revisits = every_revisit(poses, returns=returns, pieces=pieces)
    judged: list[JudgedPair] = []
    for done, (first, later) in enumerate(revisits):
        checked = period_agreement(
            (frames[first], frames[later]),
            (poses[first], poses[later]),
            intrinsics=intrinsics,
            depth_scale=depth_scale,
            period=1,
            depth_band=depth_band,
            samples=1,
            tolerance=tolerance,
            required_agreement=required_agreement,
        )
        within = checked.pairs[0].within_tolerance if checked.pairs else None
        judged.append(JudgedPair(first, later, within))
        if on_progress is not None:
            on_progress(done + 1, len(revisits))
    resolution = resolve(len(frames), judged, required_agreement=required_agreement, pieces=pieces)
    kept = [frame for frame in range(len(frames)) if frame not in set(resolution.dropped)]
    recheck: CoherenceReport | None = None
    if resolution.dropped and len(kept) > MIN_KEPT_SHARE * len(frames):
        recheck = check_coherence(
            [frames[frame] for frame in kept],
            [poses[frame] for frame in kept],
            intrinsics=intrinsics,
            depth_scale=depth_scale,
            depth_band=depth_band,
            tolerance=tolerance,
            required_agreement=required_agreement,
            pieces=None if pieces is None else [pieces[frame] for frame in kept],
        )
    return Disagreement(
        frames=len(frames),
        pairs=tuple(judged),
        required_agreement=required_agreement,
        resolution=resolution,
        recheck=recheck,
    )
