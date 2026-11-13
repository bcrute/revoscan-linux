"""The dense fit as a tracker's fit: the depth images it holds, and a fit against them.

:mod:`scanner3d.tracking` places frames from thinned clouds, and its pair fit
on those slides along a part that does not change along its length (see
:mod:`scanner3d.dense_fit` for why). This module is what lets the tracker ask
the dense fit the same question instead, without the tracker learning what a
depth image is: it holds the :class:`~scanner3d.dense_fit.DenseFrame` of every
accepted frame the tracker still holds a cloud for, builds a target from the
frames a candidate names, and answers in the six numbers and a transform the
tracker's gates already read (:class:`scanner3d.relocalize.LocalFit`).

It decides nothing. Which frames are a reference, which seed a fit starts
from and whether a fit is believed stay the tracker's; the one thing added to
what the tracker hears is how many directions the fit could not hold
(:attr:`DenseLocalFit.held_back`), because a fit that held one back is its
seed in that direction and only the caller knows what its seed was worth.

It also finds a placed sweep's closures (:func:`dense_closures`), because the
detector the pipeline otherwise uses cannot be given this shape. That
detector ranks pairs by how alike their depth images look and verifies a
pair by fitting one thinned cloud to the other from no motion; along a part
that does not change along its length every frame looks like every other and
that fit finds them in the same place. Measured 2026-11-11 on the Stage 4
part's first 110 frames, a straight pass: 48 of the 60 pairs it tried were
verified, and their frames are 103 to 130 mm apart. Here a pair is offered
only when the chain itself has the two frames looking at the same place, and
is believed only when the dense fit, started from where the chain has them,
holds every direction.

No reference is nearer than the fit's gate. The fit looks for an edge point's
partner within a millimetre, and a depth image holds points that are not
places on the object: scatter at a part's foot, the line where the scanner's
returns give out. Such a point sits in the same part of the image whatever
the object did, so in a reference the view has moved from by less than that
millimetre it is its own nearest partner and says nothing moved. Measured
2026-11-12 on Stage 2's targets where only edges hold the place across the
image: fitted on the frame one step (0.32 mm) before it a frame loses 7 to
16% of the step, on the frame four before it under 1.3%, and a chain across
such a stretch ends 1.0 to 2.0 mm out on the frame before and 0.08 to 0.19
on frames at least :data:`FAR_MM` away. A reference frame nearer than that
is therefore replaced by the most recent held frame that is not
(:meth:`DenseReferences.fit`). A scanner moved a few millimetres a frame is
outside the gate already; a turntable, or a slow hand, is inside it.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Callable, Iterable, Iterator, Sequence
from dataclasses import dataclass, replace
from typing import Final

import numpy as np

from scanner3d.dense_fit import (
    FINE_GATE_MM,
    MAX_ROUNDS,
    SEARCH_SIGMAS,
    DenseFit,
    DenseFrame,
    DenseTarget,
    Motion,
    fit_pair,
    marked_by,
)
from scanner3d.geometry import Point, Rigid
from scanner3d.posegraph import PoseEdge
from scanner3d.relocalize import judge_local_edge
from scanner3d.revisit import DEFAULT_MAX_ROTATION, DEFAULT_MAX_TRANSLATION

#: Surface points taken from each frame of a reference made of several, spread
#: evenly over its image. A frame holds about 88 000; a reference of eight at
#: this many is as dense as two whole frames, a point every 0.4 mm at 170 mm.
MODEL_POINTS_EACH: Final = 22000

#: A held frame is near the offered one when the view has moved from it by
#: less than this, in millimetres: the median, over a sample of the offered
#: frame's surface points, of how far each lies from where that frame had it,
#: under the fit's seed. The gate inside which an edge point takes a partner
#: (:data:`scanner3d.dense_fit.FINE_GATE_MM`) and a quarter, because half the
#: points have moved less than the median. Chosen before the chains that
#: tested it were run, and no other value was tried.
FAR_MM: Final = 1.25 * FINE_GATE_MM
#: How many of the offered frame's surface points that median is taken over.
FAR_SAMPLE: Final = 400
#: A frame stands in for a near one only when it could have seen more than
#: this share of that sample (:meth:`scanner3d.dense_fit.View.sees`). In one
#: pass over a part the most recent frame that is not near saw nearly all of
#: it; in a scan made in pieces it may be looking at another part altogether.
FAR_SEEN: Final = 0.5

#: The share of a fit's matched points its solve keeps
#: (:data:`scanner3d.dense_fit.KEEP_FRACTION`), reported as the used fraction.
_USED: Final = 0.9

#: Why a pair the chain offered as a closure was not believed.
NO_FIT: Final = "no_fit"
HELD_BACK: Final = "held_back"
GATES: Final = "gates"
UNMARKED: Final = "unmarked"
#: A closure's place is marked when a shift along the direction its fit holds
#: least puts the frame's points further off by this many standard errors:
#: what the fit's own search asks of a restart before it believes one.
#: Measured 2026-11-11, before this was set to anything else, and again the
#: same day with edges partnered from the same side only (these figures):
#: rendered pairs at their true places 10.9 to 24.0, real pairs of Stage 2's
#: targets and the ball with its block (260 pairs eight frames apart, three
#: captures) 7.4 at the least and 30 to 51 in the middle; a plate with
#: nothing on it 0.0, and frames 14 to 56 mm apart along a plate with one
#: fin or one wall, placed together, -3.9 to 0.5.
MARKED_SIGMAS: Final = SEARCH_SIGMAS


@dataclass(frozen=True, slots=True)
class DenseLocalFit:
    """One dense fit, as the tracker's gates read a fit.

    ``matched_fraction`` is the share of ALL the frame's sampled surface
    points with a partner within a millimetre, so a frame half outside its
    reference is at most half matched and the matched gate refuses it as it
    would a frame that found half its partners. ``converged`` is always true:
    the dense solve runs to a fixed step or a fixed number of rounds, and
    what it could not settle it reports as ``held_back`` and not as a fit
    still moving.
    """

    transform: Rigid
    rmse: float
    converged: bool
    iterations: int
    matched_fraction: float
    used_fraction: float
    resolved_backend: str
    held_back: int
    restart_mm: float
    cost: float
    facing: float
    edges_heard: float


class DenseReferences:
    """The dense frames of the accepted frames a tracker still holds.

    Keyed by the tracker's own index of an accepted frame. A frame is given
    when it is accepted (:meth:`admit`) and let go when the tracker lets its
    cloud go (:meth:`keep`), so what this holds is bounded exactly as the
    tracker's clouds are.

    A frame admitted with its pose can stand in for a reference frame that is
    too near the offered one (:meth:`fit`); one admitted without is only ever
    the reference it is asked to be.
    """

    def __init__(self, *, model_points_each: int = MODEL_POINTS_EACH) -> None:
        self._model_points_each = model_points_each
        self._frames: dict[int, DenseFrame] = {}
        #: Where the tracker placed each frame it said so for.
        self._poses: dict[int, Motion] = {}
        self._single: dict[int, DenseTarget] = {}
        #: The last reference built from several frames, and the frames it was
        #: built from: consecutive offers mostly name the same ones. Accepted
        #: poses do not change inside a tracker, so the frames identify it.
        self._merged: tuple[tuple[int, ...], DenseTarget] | None = None
        self.fits = 0

    def __len__(self) -> int:
        return len(self._frames)

    def admit(self, index: int, frame: DenseFrame, pose: Rigid | None = None) -> None:
        """Hold ``frame`` as accepted frame ``index``, placed at ``pose`` when one is given."""
        self._frames[index] = frame
        self._single.pop(index, None)
        if self._merged is not None and index in self._merged[0]:
            self._merged = None
        if pose is None:
            self._poses.pop(index, None)
        else:
            self._poses[index] = Motion.of(pose)

    def keep(self, indices: Iterable[int]) -> None:
        """Let go of every frame not among ``indices``."""
        kept = set(indices)
        for index in [index for index in self._frames if index not in kept]:
            del self._frames[index]
            self._poses.pop(index, None)
            self._single.pop(index, None)
        if self._merged is not None and not kept.issuperset(self._merged[0]):
            self._merged = None

    def holds(self, frames: Sequence[int]) -> bool:
        return bool(frames) and all(index in self._frames for index in frames)

    def target(self, frames: Sequence[int], poses: Sequence[Rigid] | None) -> DenseTarget | None:
        """The reference these frames make, or ``None`` when one is not held.

        ``poses`` is ``None`` for one frame in its own coordinates, which is
        what an adjacent or a keyframe reference is, and one pose a frame for
        a reference in the coordinates those poses carry the frames into.
        """
        if not self.holds(frames):
            return None
        if poses is None:
            if len(frames) != 1:
                return None
            index = frames[0]
            if index not in self._single:
                self._single[index] = DenseTarget.of(self._frames[index])
            return self._single[index]
        if len(poses) != len(frames):
            return None
        key = tuple(frames)
        if self._merged is None or self._merged[0] != key:
            placed = [
                (self._frames[index], Motion.of(pose))
                for index, pose in zip(frames, poses, strict=True)
            ]
            self._merged = (key, DenseTarget.merged(placed, points_each=self._model_points_each))
        return self._merged[1]

    def fit(
        self,
        frame: DenseFrame,
        frames: Sequence[int],
        poses: Sequence[Rigid] | None,
        initial: Rigid,
        *,
        backend: str,
    ) -> DenseLocalFit | None:
        """``frame`` onto the reference ``frames`` make, started from ``initial``.

        ``None`` when the reference is not held or the fit found too little
        of the frame on it to be one. ``backend`` is the caller's own, handed
        back as the fit's: the tracker measures overlap on the backend a fit
        names, and the dense fit has none of its own to name.

        A reference frame the view has moved from by less than
        :data:`FAR_MM` is not fitted against. One frame asked for alone is
        replaced by the most recent held frame that is far enough and could
        have seen the offered one, and the answer comes back in the
        coordinates of the frame asked for, through the two frames' poses.
        Among several, each near frame is replaced by such a frame not among
        them already, or left out when there is none and others remain. When
        nothing held is far enough the reference is the one asked for: the
        first frames of a scan, and a scanner held still.
        """
        if not self.holds(frames):
            return None
        seed = Motion.of(initial)
        if poses is None:
            return self._fit_one(frame, frames, seed, backend)
        if len(poses) != len(frames):
            return None
        members, placed = self._far_members(frame, frames, poses, seed)
        target = self.target(members, placed)
        if target is None:
            return None
        self.fits += 1
        return _as_local(fit_pair(frame, target, seed), backend)

    def _fit_one(
        self, frame: DenseFrame, frames: Sequence[int], seed: Motion, backend: str
    ) -> DenseLocalFit | None:
        """``frame`` onto the one frame asked for, or onto the frame standing in for it."""
        if len(frames) != 1:
            return None
        asked = frames[0]
        stand_in: int | None = None
        if asked in self._poses:
            sample = _sample(frame)
            here = self._poses[asked].compose(seed)
            if self._shift(sample, asked, here) < FAR_MM:
                stand_in = next(iter(self._stand_ins(sample, here, (asked,))), None)
        if stand_in is None:
            target = self.target(frames, None)
            if target is None:
                return None
            self.fits += 1
            return _as_local(fit_pair(frame, target, seed), backend)
        target = self.target((stand_in,), None)
        assert target is not None
        # The asked frame's coordinates into the stand-in's, and back.
        across = self._poses[stand_in].inverse().compose(self._poses[asked])
        self.fits += 1
        local = _as_local(fit_pair(frame, target, across.compose(seed).squared()), backend)
        if local is None:
            return None
        back = across.inverse().compose(Motion.of(local.transform)).squared()
        return replace(local, transform=back.rigid())

    def _far_members(
        self, frame: DenseFrame, frames: Sequence[int], poses: Sequence[Rigid], seed: Motion
    ) -> tuple[tuple[int, ...], tuple[Rigid, ...]]:
        """The frames of a reference of several with its near ones replaced or left out."""
        sample = _sample(frame)
        given = {index: Motion.of(pose) for index, pose in zip(frames, poses, strict=True)}
        near = [
            index
            for index in frames
            if _moved(sample, given[index].inverse().compose(seed)) < FAR_MM
        ]
        if not near:
            return tuple(frames), tuple(poses)
        stand_ins = self._stand_ins(sample, seed, frames)
        members: list[int] = []
        placed: list[Rigid] = []
        for index, pose in zip(frames, poses, strict=True):
            if index not in near:
                members.append(index)
                placed.append(pose)
                continue
            other = next(stand_ins, None)
            if other is not None:
                members.append(other)
                placed.append(self._poses[other].rigid())
        if not members:
            return tuple(frames), tuple(poses)
        return tuple(members), tuple(placed)

    def _shift(self, sample: np.ndarray, index: int, here: Motion) -> float:
        """How far the view has moved from held frame ``index`` to a frame placed ``here``."""
        return _moved(sample, self._poses[index].inverse().compose(here))

    def _stand_ins(self, sample: np.ndarray, here: Motion, members: Sequence[int]) -> Iterator[int]:
        """Held frames that can stand in for a near one, the most recent first.

        Those placed, not among ``members``, that the view of a frame placed
        ``here`` has moved from by :data:`FAR_MM` and that could have seen
        more than :data:`FAR_SEEN` of its ``sample``.
        """
        for index in sorted(self._poses, reverse=True):
            if index in members or index not in self._frames:
                continue
            into = self._poses[index].inverse().compose(here)
            if _moved(sample, into) < FAR_MM:
                continue
            if float(self._frames[index].view.sees(into.apply(sample)).mean()) <= FAR_SEEN:
                continue
            yield index


def _sample(frame: DenseFrame) -> np.ndarray:
    """The surface points a frame's distance from another's view is read on."""
    points: np.ndarray = frame.points[frame.even(FAR_SAMPLE)]
    return points


def _moved(sample: np.ndarray, into: Motion) -> float:
    """The median distance ``into`` carries ``sample`` from where it is."""
    if not len(sample):
        return 0.0
    return float(np.median(np.linalg.norm(into.apply(sample) - sample, axis=1)))


def _as_local(fit: DenseFit | None, backend: str) -> DenseLocalFit | None:
    if fit is None or not math.isfinite(fit.rms):
        return None
    return DenseLocalFit(
        transform=fit.motion.rigid(),
        rmse=fit.rms,
        converged=True,
        iterations=MAX_ROUNDS,
        matched_fraction=fit.matched,
        used_fraction=_USED,
        resolved_backend=backend,
        held_back=fit.held_back,
        restart_mm=fit.restart_mm,
        cost=fit.cost,
        facing=fit.facing,
        edges_heard=fit.edges_heard,
    )


# --- closures ------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class DenseClosure:
    """Two placed frames the dense fit holds together, and what it changed.

    ``transform`` carries frame ``i``'s coordinates into frame ``j``'s, as a
    :class:`~scanner3d.posegraph.PoseEdge`'s does. ``moved_mm`` is how far the
    fit carried the later frame's centre from where the chain had it against
    the earlier one: what this closure asks the chain to give.
    ``marked_sigmas`` is by how much the place is marked along the direction
    the fit holds least (:func:`scanner3d.dense_fit.marked_by`).
    """

    i: int
    j: int
    transform: Rigid
    rmse: float
    matched_fraction: float
    restart_mm: float
    moved_mm: float
    marked_sigmas: float

    def as_pose_edge(self, *, weight: float = 1.0) -> PoseEdge:
        return PoseEdge(self.i, self.j, self.transform, weight)

    def as_dict(self) -> dict[str, object]:
        return {
            "i": self.i,
            "j": self.j,
            "transform": self.transform.as_dict(),
            "rmse": self.rmse,
            "matched_fraction": self.matched_fraction,
            "restart_mm": self.restart_mm,
            "moved_mm": self.moved_mm,
            "marked_sigmas": self.marked_sigmas,
        }


@dataclass(frozen=True, slots=True)
class DenseClosures:
    """What :func:`dense_closures` found: the pairs believed, and the count of those not.

    ``offered`` is how many frames the chain has looking where an earlier or
    later one looked, ``tried`` how many of those pairs were fitted, and
    ``refused`` why the rest of the tried were not believed (:data:`NO_FIT`,
    :data:`HELD_BACK`, :data:`GATES`, :data:`UNMARKED`).
    """

    offered: int
    tried: int
    verified: tuple[DenseClosure, ...]
    refused: dict[str, int]

    def pose_edges(self) -> tuple[PoseEdge, ...]:
        return tuple(closure.as_pose_edge() for closure in self.verified)

    def as_dict(self) -> dict[str, object]:
        return {
            "offered": self.offered,
            "tried": self.tried,
            "verified": [closure.as_dict() for closure in self.verified],
            "refused": dict(self.refused),
        }


def _offered(poses: Sequence[Rigid], centres: np.ndarray, gap: int) -> list[tuple[float, int, int]]:
    """For each frame, the later frame the chain has looking most nearly where it looks.

    ``(shift, i, j)`` with ``j - i >= gap``: the two turned by less than the
    revisit detector's limit between them, and the later frame's centre,
    carried into the earlier frame's coordinates, less than its limit from
    where it sits in its own. One pair a frame, the least shifted.
    """
    turns = np.array([pose.rotation for pose in poses], dtype=np.float64)
    shifts = np.array([pose.translation for pose in poses], dtype=np.float64)
    world = np.einsum("nij,nj->ni", turns, centres) + shifts
    least = math.cos(DEFAULT_MAX_ROTATION)
    pairs: list[tuple[float, int, int]] = []
    for i in range(len(poses) - gap):
        later = slice(i + gap, len(poses))
        carried = (world[later] - shifts[i]) @ turns[i]
        apart = np.linalg.norm(carried - centres[later], axis=1)
        cosine = (np.einsum("ij,nij->n", turns[i], turns[later]) - 1.0) / 2.0
        apart[cosine <= least] = np.inf
        nearest = int(np.argmin(apart))
        if apart[nearest] < DEFAULT_MAX_TRANSLATION:
            pairs.append((float(apart[nearest]), i, i + gap + nearest))
    return pairs


def dense_closures(
    poses: Sequence[Rigid],
    clouds: Sequence[Sequence[Point]],
    frame: Callable[[int], DenseFrame],
    *,
    min_index_gap: int,
    max_candidates: int,
    backend: str,
) -> DenseClosures:
    """The closures of a placed sweep, each offered by the chain and held by the dense fit.

    ``poses[k]`` places frame ``k``, ``clouds[k]`` is its points in its own
    coordinates (only their centre is used) and ``frame(k)`` its depth image
    as a :class:`~scanner3d.dense_fit.DenseFrame`, asked for only the frames
    of the pairs tried. A pair is offered when the chain has the two frames,
    at least ``min_index_gap`` apart in the sweep, looking at the same place
    (:func:`_offered`); when more than ``max_candidates`` are, that many are
    tried, spread evenly along the sweep. The later frame is fitted onto the
    earlier from where the chain has it, and the pair is believed when the
    fit holds every direction, passes the gates an adjacent fit passes
    (:func:`scanner3d.relocalize.judge_local_edge`) and the place is marked
    (:func:`scanner3d.dense_fit.marked_by`, by :data:`MARKED_SIGMAS`). A fit
    that held a direction back is the chain in that direction, and so is one
    along a shape nothing marks, whose edges run with it and are satisfied
    anywhere: a closure that is the chain corrects nothing while looking
    like agreement, and holds the chain where it is against the closures
    that would correct it.

    What this cannot find is a revisit the chain has drifted away from by
    more than the fit reaches (3 mm, and 6 along the direction least held):
    it is then offered from the wrong place and refused, and the chain is
    returned uncorrected and says so. And a pattern that repeats marks every
    one of its places alike: a chain out by a whole number of its periods is
    signed there.
    """
    if len(poses) != len(clouds):
        raise ValueError(f"{len(poses)} poses for {len(clouds)} clouds")
    if min_index_gap < 1:
        raise ValueError(f"min_index_gap is at least 1, not {min_index_gap}")
    refused: Counter[str] = Counter()
    if len(poses) <= min_index_gap or max_candidates < 1:
        return DenseClosures(0, 0, (), dict(refused))
    centres = np.array(
        [np.asarray(cloud, dtype=np.float64).reshape(-1, 3).mean(axis=0) for cloud in clouds]
    )
    offered = _offered(poses, centres, min_index_gap)
    tried = offered
    if len(offered) > max_candidates:
        chosen = np.unique(np.linspace(0, len(offered) - 1, max_candidates).round().astype(int))
        tried = [offered[at] for at in chosen]
    verified: list[DenseClosure] = []
    for _shift, i, j in tried:
        later = frame(j)
        chained = Motion.of(poses[i].inverse().compose(poses[j]))
        target = DenseTarget.of(frame(i))
        fit = fit_pair(later, target, chained)
        local = _as_local(fit, backend)
        if fit is None or local is None:
            refused[NO_FIT] += 1
            continue
        if fit.held_back:
            refused[HELD_BACK] += 1
            continue
        if not judge_local_edge(local, frame=j).accepted:
            refused[GATES] += 1
            continue
        marked = marked_by(later, target, fit)
        if marked < MARKED_SIGMAS:
            refused[UNMARKED] += 1
            continue
        centre = later.points[later.even()].mean(axis=0)[None, :]
        moved = float(np.linalg.norm(fit.motion.apply(centre) - chained.squared().apply(centre)))
        verified.append(
            DenseClosure(
                i=i,
                j=j,
                transform=local.transform.inverse(),
                rmse=fit.rms,
                matched_fraction=fit.matched,
                restart_mm=fit.restart_mm,
                moved_mm=moved,
                marked_sigmas=marked,
            )
        )
    return DenseClosures(len(offered), len(tried), tuple(verified), dict(refused))
