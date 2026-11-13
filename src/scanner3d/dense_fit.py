"""One frame fitted onto another from what the depth image holds, without sliding.

Why this exists
---------------
The tracker fits a frame to its reference on 900 points thinned from the
frame, with a normal for each taken from its ten neighbours in that thinned
cloud. Read against a known shape on 2026-11-11 (the Stage 4 part, a plate
with a rail and lips that do not change along 300 mm), that fit slid along
the part from the first frames and reported every one of them placed. Three
things were measured behind it and each is answered here:

1. Points 3 mm apart put a handful of points on a rib face a few millimetres
   wide, and a normal from ten such neighbours belongs to neither of the
   faces it straddles. The minimum of that fit is not at the truth (0.58 mm
   of a 2.8 mm step lost from the truth as the seed). Here every pixel of the
   reference is a target point and its normal comes from its neighbours in
   the image, a fifth of a millimetre apart; from the truth this fit stays
   at the truth.
2. The right minimum is narrow: a rib 2 mm thick is not found from 2.8 mm
   away, and with nothing else facing along the part the fit settles where it
   started. :func:`fit_pair` therefore restarts from offsets along the
   direction the matched normals constrain least and keeps a restart only
   when its points lie clearly closer to the surface.
3. A slide scores well by every measure the tracker had. The cost returned
   here (mean distance from the surface, capped, unmatched points at the
   cap) is the measure that told slid from true by four to one.
4. Normals are not enough. A plate with a thin fin across it, or a rail
   with holes, has nothing facing along its length: the fin's faces are seen
   edge-on and a hole's wall is not seen at all. What marks the place is the
   EDGE, where the depth steps from the fin's top to the plate behind it.
   Measured on such a scene the same day, the fit on normals alone slid the
   whole step from any seed and its cost could not tell (0.034 slid, 0.048
   true). Each frame therefore also carries its edge points, matched edge to
   edge and point to point, in the solve and in the cost.
6. An edge is a place on the object only where the object has an edge. The
   outline of a ball is where the ball turns out of sight, and stays where
   it is while the ball turns under it. On a real ball turning 3 degrees
   between two frames (2026-11-11), 830 of 1415 edge points lay more than
   half a millimetre from the reference's at the accepted motion; matched
   outline to outline they said the ball had not turned, outvoted the small
   block beside it that said it had, and carried the fit 1.2 mm away from
   the accepted motion it was seeded with. How steeply the surface falls
   away at an edge pixel does not tell an outline from an edge (the sensor
   loses a ball well before its limb, and a wall seen aslant is as steep).
   So an edge point is asked only what the surface cannot answer: its
   distance from the reference's edge counts along a direction in
   proportion as less than :data:`EDGE_SILENCE` of the surface faces that
   direction, and not at all along one the surface holds. Along a plate
   with a fin that is the plate's length; on a ball it is nothing.
5. A point the reference could not have seen says nothing. A source point
   that lands outside the reference's image has no partner at the true
   placement and a full set at no motion, so counting it favours not having
   moved; an edge that runs out of the reference's image is pulled back to
   where that image ends. Both are left out, of the solve and of the cost.
7. Nor could the reference see what lay behind something else. A rib seen
   from one side hides its other face, and a frame taken from the other side
   shows that face and little of the first. Measured 2026-11-11 on the Stage
   4 part lying on a table, 22 mm along from its reference: 640 of a frame's
   edge points lay on a wall the reference had 8 to 15 mm behind what it
   saw, and within :data:`COARSE_GATE_MM` they found the edges of the rib's
   near face and carried the fit a rib's thickness (2.4 mm) from a seed 0.07
   mm from the truth. A source point more than :data:`HIDDEN_MM` behind
   what the reference's camera saw at its pixel is therefore left out as one
   outside the image is (:meth:`View.sees`).
8. And an edge is the same edge only from the same side. A rail 4 mm wide
   seen from one side shows the edge along one side of its top, where the
   surface drops away from the camera; seen from the other side it shows
   the other. Measured 2026-11-11 on the Stage 4 part alone, a frame onto a
   reference taken from 86 to 128 degrees round its end: at the true
   placement 180 to 270 of the frame's edge points had their nearest
   reference edge more than 1 mm off, 2.1 mm on average and all one way
   (the rail's width and the ribs' thickness), and from the true seed the
   fit ended 2.1 to 2.8 mm away, 0.02 to 0.05 without the edges. Each edge
   point therefore carries which way the surface drops away from it across
   the image (:attr:`DenseFrame.drops`), and its partner is the nearest
   reference edge that drops within 60 degrees of the same way
   (:data:`DROP_AGREES`). At the true placement the right partners agree
   by 0.78 and more (0.46 at the worst twentieth, on the pairs furthest
   round) and the wrong ones sit at -0.5 to 0.3; with the rule those three
   fits end 0.02, 0.09 and 0.10 mm from the truth. Any drop on the same
   side (cosine above zero) was tried first and left one of them 0.34 mm
   out.
9. And the far side of a gap is not an edge at all. Where a near thing
   stands in front of a far one a rendered image has the two side by side,
   and only the near pixel is an edge point. The scanner leaves a band of
   no return between them (its projector's shadow, and the pixels it drops
   at a jump in depth), so the far pixel borders a patch of no return, and
   where that border falls is where the near thing's outline happens to be
   cast, not a place on the far surface. Measured 2026-11-11 on Stage 2's
   printed target, frame by frame: about 15% of a real frame's edge points
   were of this kind; where the target is square-on to the scanner and
   only outlines hold the place across it, consecutive fits leaned 0.009
   to 0.016 mm a frame one way with them and 0.001 to 0.003 without, on
   three stretches of two captures (on a fourth stretch, of another
   capture, the lean was the other way and grew). A pixel beside a patch
   of no return is therefore not an edge on that account when the first
   return across the patch, within :data:`GAP_REACH_PIXELS` along that row
   or column, is nearer than the pixel by more than the step.

What it is not
--------------
It is not wired into the tracker. It fits one frame to one target and says
how well; what to do with a poor fit is the caller's decision. It does not
search over rotation: a ball leaves rotation free and nothing in a depth
image settles it. Edges hold a shift the surface cannot feel and never a
turn it cannot feel: a flat plate with holes, seen square on, is held along
its two directions and not about its normal. An edge is weighted below the
surface for its coarser position (a pixel, against a twentieth of a
millimetre in depth).

Conventions
-----------
A :class:`Motion` carries SOURCE coordinates into TARGET coordinates, as
:func:`scanner3d.icp_plane.icp_point_to_plane` returns it. Arrays are
``(N, 3)`` float64, millimetres, camera axes.
"""

from __future__ import annotations

import math
import os
from collections.abc import Callable, Iterable, Iterator, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from typing import Any, Final, NamedTuple

import numpy as np

from scanner3d.geometry import Rigid
from scanner3d.intrinsics import IntrinsicsRecord
from scanner3d.preparation import DepthBand
from scanner3d.v4l2_capture import FRAME_HEIGHT, FRAME_WIDTH

#: Pixels across the window a normal is taken over. Measured 2026-11-11 on a
#: real capture, no smoothing and 5 pixels agree with the accepted poses
#: equally (0.014 and 0.012 mm) and 9 is worse; every pixel within a window of
#: a depth step loses its normal, so the smallest window that smooths at all
#: keeps the most of a thin feature.
NORMAL_WINDOW: Final = 3
#: A change in depth between neighbouring pixels above this is an edge, and
#: no pixel within a window of one carries a normal.
STEP_MM: Final = 1.0
#: Source points, spread evenly over the image.
SOURCE_POINTS: Final = 2200
#: Edge points kept from a frame.
EDGE_POINTS: Final = 1500
#: The weight of an edge point's squared distance against a surface point's.
#: An edge is placed to about a pixel (0.2 mm) and the surface to 0.05 mm in
#: depth, and inverse variance would say a sixteenth; a quarter, because the
#: edge is the only thing that speaks along an unchanging shape and the
#: surface outnumbers it.
EDGE_WEIGHT: Final = 0.25
#: An edge point's distance from the reference's edge counts along a direction
#: by 1 - (share of the surface facing that direction) / this, and not at
#: all once the share reaches it. The share is the mean squared cosine of the
#: matched normals with the direction: a third when the surface faces every
#: way equally, 0.12 or more on a ball with a block beside it, 0.002 along a
#: plate whose only mark is a thin fin.
EDGE_SILENCE: Final = 0.05
#: A direction of motion is kept from the fit only when the rows speak for it
#: by at least this much where the fit ended: the sum of their squared
#: response to a millimetre along it (a turn counted as a millimetre at the
#: cloud's radius about its centre), over the number of surface points.
#: Below it the fit is put back where the seed had it in that direction and
#: the direction is counted in ``held_back``. Measured 2026-11-11 on a real
#: ball with a small block beside it, 38 pairs: with the block out of view
#: the three turns are held by 0.0005 to 0.0012 and a fit that follows them
#: ends 0.25 to 0.53 mm from the true seed it was given; from 0.006 up every
#: pair ends within 0.035 mm, and Stage 2's targets are never below 0.038.
#: It is asked where the fit ended and not on the way: a direction can look
#: unheld from a poor start (the block not yet on the block) and be held
#: once the rest has settled.
MIN_HOLD: Final = 0.003
#: A patch of no return smaller than this many pixels is a dropout, not the
#: background, and makes no edge.
MIN_VOID_PIXELS: Final = 50
#: How many pixels of no return the gap at a depth step may be wide for the
#: pixel on its far side to be known as that (the module's ninth point).
#: Measured 2026-11-11 on 36 real frames at about 170 mm: the gap is 6 pixels
#: at the median below a pixel and 20 to 24 beside it; a nearer return
#: further across than this is something else in the picture.
GAP_REACH_PIXELS: Final = 60
#: How far a source point may be from its target point, first and last.
COARSE_GATE_MM: Final = 3.0
FINE_GATE_MM: Final = 1.0
#: The share of matched points a solve keeps, nearest the surface first.
KEEP_FRACTION: Final = 0.9
MAX_ROUNDS: Final = 25
SEARCH_ROUNDS: Final = 8
#: A solve has converged when its step is below this (radians and millimetres together).
CONVERGED: Final = 1e-6
#: Restarts along the least constrained direction: how far, and how far apart.
SEARCH_REACH_MM: Final = 6.0
SEARCH_STEP_MM: Final = 0.5
#: A restart replaces the seeded fit only when the same points lie closer
#: under it by more than this many standard errors of their mean difference.
#: Point by point, because along an unchanging shape nearly every point costs
#: the same under both and the few on a fin or round a hole decide it: their
#: share of the total is a few percent, their difference from chance is not
#: in doubt. Two placements a repeated pattern makes equally good differ by
#: chance alone, and there the one the caller's seed led to stays.
SEARCH_SIGMAS: Final = 5.0
#: In that comparison a point nearer the target than this is counted as this
#: far. An edge point is where its pixel is, not where the edge is: on a
#: surface seen at a slant that is up to 0.5 mm from the edge, and two frames
#: taken from the same place show the same staircase along it. Along a shape
#: with nothing on it that reads, on every edge point at once, as evidence
#: for not having moved (0.07 mm apart there, 0.27 mm apart 3 mm away). The
#: solve finds what lies within half a millimetre; what a restart can show
#: is a point that had no partner and has one, and some tens of those are
#: what :data:`SEARCH_SIGMAS` asks for.
SEARCH_FLOOR_MM: Final = 0.5
#: How far along its least constrained direction a placement is shifted to ask
#: whether the place is marked (:func:`marked_by`): beyond the floor above, so
#: that a point on a face across that direction costs more for the shift, and
#: within :data:`COARSE_GATE_MM`, so that it still has its partner.
MARK_SHIFT_MM: Final = 2.0
#: An edge point's partner drops the same way it does: the cosine between
#: the two drops is above this (60 degrees). See the module's eighth point
#: for what was measured; an edge whose neighbours fall away on opposite
#: sides has no drop and no partner.
DROP_AGREES: Final = 0.5
#: How many of the reference's nearest edge points are looked through for one
#: that does.
EDGE_NEIGHBOURS: Final = 16
#: Pixels inside the reference's image border a point must project to be counted.
VIEW_MARGIN_PX: Final = 2.0
#: A point this far beyond what the reference's camera saw at its pixel was
#: hidden from it. :data:`COARSE_GATE_MM`, the furthest a partner is ever
#: looked for, and the same in every solve and in the cost: a wall seen
#: aslant lies many millimetres behind itself along the ray when the frame is
#: a fraction of one out of place across it, and those are the points that
#: bring the fit home. Measured 2026-11-11 on a plate with one fin, a 2.8 mm
#: step from no seed: hiding at the gate of each solve (1 mm in the fine ones)
#: left the fit 0.56 mm short, hiding at this in all of them 0.013 mm.
HIDDEN_MM: Final = COARSE_GATE_MM
#: Distance along the normal is counted up to this, and a point with no target
#: within :data:`COARSE_GATE_MM` counts as this.
COST_CAP_MM: Final = 1.0
#: Fewer matched source points than this and there is no fit.
MIN_MATCHED: Final = 200
#: Direction bins a side for the normal-balanced sample the search uses.
NORMAL_BINS: Final = 6
#: Threads a fit's restarts are spread over unless :func:`restart_threads`
#: says otherwise, and no more than the machine has cores. Measured on the
#: slice of a real capture: 0.81 s a fit on one, 0.40 on four, and no less
#: on eight, twelve or twenty-three (what is left does not run side by side).
RESTART_THREADS: Final = max(1, min(4, os.cpu_count() or 1))

_threads = RESTART_THREADS
#: The pool, with the process and the count it was made for.
_pool: tuple[int, int, ThreadPoolExecutor] | None = None


def restart_threads(count: int | None = None) -> int:
    """How many threads a fit's restarts run on; ``count`` sets it first.

    The restarts do not depend on one another and the choice among them is
    made afterwards in their order, so a fit is the same to the last bit at
    any count. One runs them in a loop on the calling thread.
    """
    global _threads
    if count is not None:
        if count < 1:
            raise ValueError(f"a fit's restarts need at least one thread, not {count}")
        _threads = count
    return _threads


def _each[Asked, Answer](asked: Callable[[Asked], Answer], of: Iterable[Asked]) -> Iterator[Answer]:
    """``asked`` of each item, answers in the items' order, on the restart threads."""
    global _pool
    if _threads == 1:
        return map(asked, of)
    made = (os.getpid(), _threads)
    if _pool is None or _pool[:2] != made:
        # A pool made before a fork has no threads in the child, and one of
        # another size is not the one asked for.
        if _pool is not None and _pool[0] == made[0]:
            _pool[2].shutdown(wait=False)
        _pool = (*made, ThreadPoolExecutor(_threads, thread_name_prefix="dense-fit-restart"))
    return _pool[2].map(asked, of)


#: The GPU :func:`fit_pair` does its rounds on, with the process that made it;
#: None while the fits are the reference's, on the CPU.
_gpu: tuple[int, Any] | None = None


def fit_on(where: str | None = None) -> str:
    """Where :func:`fit_pair` searches, ``"cpu"`` or ``"gpu"``; ``where`` sets it first.

    On the CPU a fit is the reference. On the GPU
    (:class:`scanner3d.dense_gpu.GpuFit`: this machine's OpenGL 4.3 driver,
    in double precision) the search of restarts, which is most of a fit, is
    done for every restart at once and its sums are taken in another order;
    the solves from one start stay here, where a round costs less than a
    trip to the card. A fit that keeps no restart is then the reference's
    to the bit, and one that keeps a restart is the reference's to
    rounding. Asking for a GPU where there is
    none to use (no driver, no hardware renderer, shaders it will not take)
    raises ``RuntimeError`` and leaves the fits on the CPU. The GPU is used
    from the thread that asked for it.
    """
    global _gpu
    if where == "cpu":
        _gpu = None
    elif where == "gpu":
        if _gpu is None or _gpu[0] != os.getpid():
            from scanner3d.dense_gpu import GpuFit

            try:
                _gpu = (os.getpid(), GpuFit())
            except Exception as exc:  # whatever the driver says, the answer is the CPU
                _gpu = None
                raise RuntimeError(f"no GPU to fit on: {exc}") from exc
    elif where is not None:
        raise ValueError(f"fits are done on the cpu or the gpu, not on {where!r}")
    return "cpu" if _gpu is None else "gpu"


def _fitting_on() -> Any:
    """The GPU to search on, or None for the CPU (as in a forked child)."""
    return None if _gpu is None or _gpu[0] != os.getpid() else _gpu[1]


@dataclass(frozen=True)
class Motion:
    """A rigid motion on arrays: ``rotation @ point + translation``."""

    rotation: np.ndarray
    translation: np.ndarray

    @classmethod
    def identity(cls) -> Motion:
        return cls(np.eye(3), np.zeros(3))

    @classmethod
    def of(cls, rigid: Rigid) -> Motion:
        return cls(
            np.array(rigid.rotation, dtype=np.float64),
            np.array(rigid.translation, dtype=np.float64),
        )

    def rigid(self) -> Rigid:
        return Rigid.of(
            tuple(tuple(float(v) for v in row) for row in self.rotation),  # type: ignore[arg-type]
            tuple(float(v) for v in self.translation),  # type: ignore[arg-type]
            repair_roundoff=True,
        )

    def apply(self, points: np.ndarray) -> np.ndarray:
        moved: np.ndarray = points @ self.rotation.T + self.translation
        return moved

    def compose(self, inner: Motion) -> Motion:
        """``inner`` first, then this one: the same order as :meth:`Rigid.compose`."""
        return Motion(
            self.rotation @ inner.rotation, self.rotation @ inner.translation + self.translation
        )

    def inverse(self) -> Motion:
        return Motion(self.rotation.T, -self.rotation.T @ self.translation)

    def squared(self) -> Motion:
        """The same motion with its rotation made exactly a rotation again.

        A seed is a product of fits and of their inverses, and an inverse
        taken as the transpose of a rotation a hair off square is a hair
        further off; fed back through a prediction that grows without limit
        (seen 2026-11-11: a chain's seeds went from 1e-6 off to overflow in
        twenty frames). Every seed is squared before it is used.
        """
        left, _, right = np.linalg.svd(self.rotation)
        rotation = left @ right
        if np.linalg.det(rotation) < 0.0:
            rotation = left @ np.diag([1.0, 1.0, -1.0]) @ right
        return Motion(rotation, self.translation)

    def angle_degrees(self) -> float:
        cosine = (float(np.trace(self.rotation)) - 1.0) / 2.0
        return math.degrees(math.acos(min(1.0, max(-1.0, cosine))))


def _turn(vector: np.ndarray) -> np.ndarray:
    """The rotation whose axis times angle is ``vector``."""
    angle = float(np.linalg.norm(vector))
    if angle < 1e-15:
        return np.eye(3)
    x, y, z = vector / angle
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    turned: np.ndarray = (
        np.eye(3) + math.sin(angle) * cross + (1.0 - math.cos(angle)) * cross @ cross
    )
    return turned


@dataclass(frozen=True)
class View:
    """What a camera could see: a pinhole, its image, and how far it saw at each pixel.

    ``far`` is the camera's depth image in millimetres with each pixel given
    the furthest return among it and its eight neighbours, and infinity where
    none of the nine returned: the depth beyond which a point at that pixel
    was hidden from this camera. Taken over the neighbours so that a point
    beside the outline of what hides it is not called hidden for the pixel it
    rounds to. Two views with the same pinhole and image compare equal
    whatever they saw; without ``far`` nothing is hidden.
    """

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    far: np.ndarray | None = field(default=None, compare=False, repr=False)

    def sees(self, points: np.ndarray) -> np.ndarray:
        """Which points, in this camera's coordinates, it could have seen.

        Those that project inside its image and are not more than
        :data:`HIDDEN_MM` beyond what it saw there: a point nearer the seen
        surface than that is misplaced or mismeasured and is to be counted,
        one further was hidden.
        """
        depth = points[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            col = points[:, 0] * self.fx / depth + self.cx
            row = points[:, 1] * self.fy / depth + self.cy
        margin = VIEW_MARGIN_PX
        inside: np.ndarray = (
            (depth > 0.0)
            & (col >= margin)
            & (col <= self.width - 1 - margin)
            & (row >= margin)
            & (row <= self.height - 1 - margin)
        )
        if self.far is None or not inside.any():
            return inside
        at_row = np.rint(row[inside]).astype(np.int64)
        at_col = np.rint(col[inside]).astype(np.int64)
        inside[inside] = depth[inside] <= self.far[at_row, at_col] + HIDDEN_MM
        return inside


@dataclass(frozen=True)
class DenseFrame:
    """Every pixel of a depth image that has a clean neighbourhood, with its normal.

    ``normals`` point towards the camera. ``rows`` and ``cols`` say which
    pixel each point came from, which is what lets a sample be spread over
    the image and not over the order the pixels were read in. ``edges`` are
    the points on the near side of a depth step or of the background, in
    raster order; they carry no normal and most are not among ``points``.
    ``drops`` says of each which way, across the image, the surface falls
    away from it: a unit vector in the camera's coordinates, towards the
    neighbours that are further off or are the background (zero when they
    lie on opposite sides of it).
    """

    points: np.ndarray
    normals: np.ndarray
    rows: np.ndarray
    cols: np.ndarray
    edges: np.ndarray
    view: View
    drops: np.ndarray | None = field(default=None, compare=False, repr=False)

    def edge_sample(self, count: int = EDGE_POINTS) -> np.ndarray:
        """About ``count`` of the edge points, every so many along the raster.

        Six columns when the frame knows which way each drops (the point,
        then its drop), three when it does not.
        """
        every = max(1, math.ceil(len(self.edges) / count))
        if self.drops is None:
            return self.edges[::every]
        return np.hstack([self.edges[::every], self.drops[::every]])

    def __len__(self) -> int:
        return len(self.points)

    def even(self, count: int = SOURCE_POINTS) -> np.ndarray:
        """Indexes of about ``count`` points, one from each cell of a square grid on the image."""
        if len(self) <= count:
            return np.arange(len(self))
        return _even(self.rows, self.cols, count)

    def balanced(self, count: int = SOURCE_POINTS) -> np.ndarray:
        """Indexes of about ``count`` points sharing them equally between directions faced.

        Each occupied bin of normal direction is given the same number, spread
        evenly over the image within the bin, and a bin with fewer gives what
        it has. A rib face that is a hundredth of the surface is then a
        sizeable part of the sample, which is what makes a slide along the
        ribs cost something. It is the sample for telling placements apart,
        not for the last fit: measured 2026-11-11, it triples the fit's
        rotation scatter against :meth:`even`.
        """
        if len(self) <= count:
            return np.arange(len(self))
        side = NORMAL_BINS
        first = np.clip(np.floor((self.normals[:, 0] + 1.0) * side / 2.0), 0, side - 1)
        second = np.clip(np.floor((self.normals[:, 1] + 1.0) * side / 2.0), 0, side - 1)
        key = (first * side + second).astype(np.int64)
        groups = sorted((np.flatnonzero(key == k) for k in np.unique(key)), key=len)
        chosen: list[np.ndarray] = []
        left = count
        for at, group in enumerate(groups):
            share = left // (len(groups) - at)
            if len(group) > share:
                group = group[_even(self.rows[group], self.cols[group], share)][:share]
            chosen.append(group)
            left -= len(group)
        return np.sort(np.concatenate(chosen))


def _even(rows: np.ndarray, cols: np.ndarray, count: int) -> np.ndarray:
    side = math.sqrt(len(rows) / max(1, count))
    cell = (rows // side).astype(np.int64) * (FRAME_WIDTH + 1) + (cols // side).astype(np.int64)
    first: np.ndarray = np.unique(cell, return_index=True)[1]
    return first


def depth_image(raw: bytes, depth_scale: float) -> np.ndarray:
    """A raw Z16 frame as millimetres, NaN where there was no return."""
    codes = np.frombuffer(raw, dtype="<u2")
    if codes.size != FRAME_WIDTH * FRAME_HEIGHT:
        raise ValueError(
            f"a frame is {FRAME_WIDTH}x{FRAME_HEIGHT} 16-bit samples, not {codes.size} of them"
        )
    image = codes.reshape(FRAME_HEIGHT, FRAME_WIDTH).astype(np.float64) * depth_scale
    image[codes.reshape(FRAME_HEIGHT, FRAME_WIDTH) == 0] = np.nan
    return image


def dense_frame(
    depth: np.ndarray,
    intrinsics: IntrinsicsRecord,
    band: DepthBand,
    *,
    window: int = NORMAL_WINDOW,
    step: float = STEP_MM,
) -> DenseFrame:
    """The points of a depth image (millimetres, NaN for no return) and their normals.

    A pixel is kept when it and every pixel within a window of it are inside
    the band and no two neighbours among them differ in depth by more than
    ``step``: beside an edge the window holds two surfaces and its normal
    belongs to neither. The normal is the cross product of the differences
    across the window, in the image's two directions, of the depth averaged
    over the window. The point itself is the pixel's own, not averaged.

    An edge point is a pixel inside the band with a neighbour more than
    ``step`` further away, or a neighbour that returned nothing and belongs
    to a patch of at least :data:`MIN_VOID_PIXELS` such pixels with nothing
    nearer than the pixel just across it (:data:`GAP_REACH_PIXELS`): the far
    side of a gap is not an edge. A surface that leaves the band is not an
    edge, and neither is the image's border.
    """
    from scipy import ndimage

    if window < 1 or window % 2 == 0:
        raise ValueError(f"the normal window is an odd number of pixels, not {window}")
    with np.errstate(invalid="ignore"):
        inside = np.isfinite(depth) & (depth > band.near) & (depth < band.far)
    filled = np.where(inside, depth, 0.0)
    broken = ~inside
    across = np.abs(np.diff(filled, axis=1)) > step
    down = np.abs(np.diff(filled, axis=0)) > step
    broken[:, 1:] |= across
    broken[:, :-1] |= across
    broken[1:, :] |= down
    broken[:-1, :] |= down
    clean = ~ndimage.maximum_filter(broken, size=max(3, window))
    smooth = ndimage.uniform_filter(filled, size=window) if window > 1 else filled

    fx, fy = intrinsics.values["fx"], intrinsics.values["fy"]
    cx, cy = intrinsics.values["cx"], intrinsics.values["cy"]
    rows, cols = np.mgrid[0 : depth.shape[0], 0 : depth.shape[1]].astype(np.float64)

    def placed(image: np.ndarray) -> np.ndarray:
        return np.dstack([(cols - cx) * image / fx, (rows - cy) * image / fy, image])

    surface = placed(smooth)
    half = max(1, window // 2)
    along = np.zeros_like(surface)
    downward = np.zeros_like(surface)
    along[:, half:-half] = surface[:, 2 * half :] - surface[:, : -2 * half]
    downward[half:-half, :] = surface[2 * half :, :] - surface[: -2 * half, :]
    normal = np.cross(along, downward)
    size = np.linalg.norm(normal, axis=2)
    keep = clean & (size > 0.0)
    keep[:half] = keep[-half:] = False
    keep[:, :half] = keep[:, -half:] = False
    normal = normal / np.where(size > 0.0, size, 1.0)[:, :, None]
    normal[normal[:, :, 2] > 0.0] *= -1.0
    at_rows, at_cols = np.nonzero(keep)
    own = placed(filled)
    edge, drop = _edges(depth, inside, step)
    edge_rows, edge_cols = np.nonzero(edge)
    far = ndimage.maximum_filter(np.where(np.isfinite(depth), depth, -np.inf), size=3)
    far[np.isneginf(far)] = np.inf
    return DenseFrame(
        points=own[keep],
        normals=normal[keep],
        rows=at_rows,
        cols=at_cols,
        edges=own[edge_rows, edge_cols],
        view=View(fx, fy, cx, cy, depth.shape[1], depth.shape[0], far),
        drops=drop[edge_rows, edge_cols],
    )


def _first_return(depth: np.ndarray, shift: int, axis: int) -> np.ndarray:
    """Each pixel's depth, or the first return met going on from it, or NaN.

    "Going on" is the way a pixel's neighbour lies when the image is rolled
    by ``shift`` along ``axis``: towards lower indices for a shift of one,
    higher for minus one. A pixel that returned is its own answer; one that
    did not takes the nearest return that way within
    :data:`GAP_REACH_PIXELS`, and NaN when there is none. The image's border
    ends the search: nothing is met round the other side.
    """
    line = np.moveaxis(depth, axis, -1)
    if shift < 0:
        line = line[..., ::-1]
    at = np.arange(line.shape[-1])
    last = np.maximum.accumulate(np.where(np.isfinite(line), at, -1), axis=-1)
    found = np.take_along_axis(line, np.maximum(last, 0), axis=-1)
    found = np.where((last >= 0) & (at - last <= GAP_REACH_PIXELS), found, np.nan)
    if shift < 0:
        found = found[..., ::-1]
    return np.moveaxis(found, -1, axis)


def _edges(depth: np.ndarray, inside: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray]:
    """Which pixels are on the near side of a depth step or of the background, and which way.

    The second is each pixel's drop: the unit vector, x across the image and
    y down it as the camera's are, towards the neighbours that made it an
    edge.
    """
    from scipy import ndimage

    returned = np.isfinite(depth)
    patches, _ = ndimage.label(~returned)
    sizes = np.bincount(patches.ravel())
    background = ~returned & (sizes[patches] >= MIN_VOID_PIXELS)
    far = np.where(returned, depth, -np.inf)
    here = np.where(inside, depth, np.inf)
    edge = np.zeros(depth.shape, dtype=bool)
    drop = np.zeros((*depth.shape, 3))
    for axis in (0, 1):
        for shift in (1, -1):
            # Rolled by ``shift``, a pixel holds its neighbour ``shift`` back along the axis.
            across = np.roll(_first_return(depth, shift, axis), shift, axis=axis)
            with np.errstate(invalid="ignore"):
                far_side = across < here - step
            falls = (np.roll(far, shift, axis=axis) - here > step) | (
                np.roll(background, shift, axis=axis) & ~far_side
            )
            edge |= falls
            drop[:, :, 1 - axis] -= shift * falls
    edge &= inside
    edge[0] = edge[-1] = False
    edge[:, 0] = edge[:, -1] = False
    size = np.linalg.norm(drop, axis=2)
    drop = drop / np.where(size > 0.0, size, 1.0)[:, :, None]
    return edge, drop


class DenseTarget:
    """Points with normals, and edge points, each indexed for nearest-neighbour search."""

    def __init__(
        self,
        points: np.ndarray,
        normals: np.ndarray,
        edges: np.ndarray,
        view: View | None = None,
        views: Sequence[tuple[Motion, View]] = (),
        edge_drops: np.ndarray | None = None,
    ) -> None:
        from scipy.spatial import cKDTree

        self.points = points
        self.normals = normals
        self.tree: Any = cKDTree(points)
        self.edges = edges
        self.edge_tree: Any = cKDTree(edges) if len(edges) else None
        #: Which way each edge point drops (:attr:`DenseFrame.drops`), in this
        #: target's coordinates; None when it was not told, and then an edge
        #: point's partner is the nearest whichever way it drops.
        self.edge_drops = edge_drops
        #: The one camera that saw all of it, when there is one.
        self.view = view
        #: The cameras that saw it between them, when it is made of several
        #: frames: each with the motion carrying this target's coordinates
        #: into that camera's.
        self.views = tuple(views)

    @classmethod
    def of(cls, frame: DenseFrame) -> DenseTarget:
        return cls(frame.points, frame.normals, frame.edges, frame.view, edge_drops=frame.drops)

    def sees(self, points: np.ndarray) -> np.ndarray:
        """Which points this target could hold a partner for.

        Those its camera could have seen (:meth:`View.sees`); those any of
        its cameras could when it is made of several frames; all of them when
        it was given no camera.
        """
        if self.view is not None:
            return self.view.sees(points)
        if not self.views:
            return np.ones(len(points), dtype=bool)
        seen = np.zeros(len(points), dtype=bool)
        for into, view in self.views:
            seen |= view.sees(into.apply(points))
        return seen

    @classmethod
    def merged(
        cls, placed: Sequence[tuple[DenseFrame, Motion]], *, points_each: int | None = None
    ) -> DenseTarget:
        """Several frames in one coordinate system, each carried there by its motion.

        What it could have seen is what any of its frames could: a source
        point outside every one of their images is left out as it is for one
        frame, and for the same reason (a frame placed beyond the end of what
        has been scanned must not be drawn back onto it for overlapping more).
        """
        points: list[np.ndarray] = []
        normals: list[np.ndarray] = []
        edges: list[np.ndarray] = []
        drops: list[np.ndarray] = []
        views: list[tuple[Motion, View]] = []
        for frame, motion in placed:
            chosen = np.arange(len(frame)) if points_each is None else frame.even(points_each)
            points.append(motion.apply(frame.points[chosen]))
            normals.append(frame.normals[chosen] @ motion.rotation.T)
            edges.append(motion.apply(frame.edges))
            if frame.drops is not None:
                drops.append(frame.drops @ motion.rotation.T)
            views.append((motion.inverse(), frame.view))
        return cls(
            np.concatenate(points),
            np.concatenate(normals),
            np.concatenate(edges),
            views=views,
            edge_drops=np.concatenate(drops) if len(drops) == len(edges) else None,
        )


@dataclass(frozen=True)
class DenseFit:
    """A fit and how well it lies.

    ``cost`` is the mean distance of the source from the target in
    millimetres over the points the target could have seen: a surface point's
    distance along the target's normal, an edge point's distance from the
    nearest target edge along what the surface leaves free, each counted up
    to :data:`COST_CAP_MM` and a point with nothing within
    :data:`COARSE_GATE_MM` counted as the cap. Edge points are in it only
    when ``edges_heard`` is above zero.
    ``matched`` is the share of the frame's surface points with a target
    point within :data:`FINE_GATE_MM` (of all of them: a frame half outside
    the target's view is at most half matched, which is what tells a caller
    the target is running out), ``rms`` their distance along the normal and
    ``seen`` the share of the frame's surface points the target could have
    seen at all. ``least_constrained`` is the direction, in the target's
    coordinates, the matched normals face least, and ``facing`` the mean
    squared cosine of the normals with it: a third when the surface faces
    every way equally, zero when nothing faces along it and only edges can
    hold the fit there. ``edges_heard`` is how much the edges counted along
    that direction, from 0 to 1. ``held_back`` is how many of the six
    directions of motion the last solve left where its start put them
    (:data:`MIN_HOLD`): above zero the fit is the seed in those directions
    and a caller without a seed worth keeping has no fit. ``restart_mm`` is
    how far along the least constrained direction the kept fit was started
    from the seeded one (zero when the seeded fit was kept),
    ``restart_sigmas`` by how many standard errors its points lie closer,
    and ``seeded_cost`` what the seeded fit cost. ``edges`` is how many edge
    points the source offered.
    """

    motion: Motion
    cost: float
    matched: float
    rms: float
    seen: float
    least_constrained: np.ndarray
    facing: float
    edges_heard: float
    held_back: int
    restart_mm: float
    restart_sigmas: float
    seeded_cost: float
    edges: int

    def as_dict(self) -> dict[str, object]:
        return {
            "rotation": [[float(v) for v in row] for row in self.motion.rotation],
            "translation": [float(v) for v in self.motion.translation],
            "cost": self.cost,
            "matched": self.matched,
            "rms": self.rms,
            "seen": self.seen,
            "least_constrained": [float(v) for v in self.least_constrained],
            "facing": self.facing,
            "edges_heard": self.edges_heard,
            "held_back": self.held_back,
            "restart_mm": self.restart_mm,
            "restart_sigmas": self.restart_sigmas,
            "seeded_cost": self.seeded_cost,
            "edges": self.edges,
        }


def _faced(normals: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """How much a set of normals faces each of its three principal directions, least first.

    Returns the shares (mean squared cosine, summing to one) and the
    directions as columns.
    """
    if len(normals) == 0:
        return np.zeros(3), np.eye(3)
    values, vectors = np.linalg.eigh(normals.T @ normals / len(normals))
    return np.clip(values, 0.0, None), vectors


def _free(normals: np.ndarray) -> np.ndarray:
    """What the surface leaves free: the matrix taking a displacement to the part edges are asked.

    Symmetric, with a direction the normals do not face passed whole, one
    faced by :data:`EDGE_SILENCE` of them or more removed, and between the
    two scaled so that its SQUARE falls off in a straight line.
    """
    values, vectors = _faced(normals)
    heard = np.clip(1.0 - values / EDGE_SILENCE, 0.0, 1.0)
    free: np.ndarray = (vectors * np.sqrt(heard)) @ vectors.T
    return free


def _matched_normals(source: np.ndarray, target: DenseTarget, motion: Motion) -> np.ndarray:
    moved = motion.apply(source)
    moved = moved[target.sees(moved)]
    if len(moved) == 0:
        return np.zeros((0, 3))
    distance, index = target.tree.query(moved, distance_upper_bound=COARSE_GATE_MM)
    found: np.ndarray = target.normals[index[np.isfinite(distance)]]
    return found


def _placed_edges(edges: np.ndarray, motion: Motion) -> tuple[np.ndarray, np.ndarray | None]:
    """Edge points carried by a motion, and their drops turned by it when they have them."""
    placed = motion.apply(edges[:, :3])
    if edges.shape[1] < 6:
        return placed, None
    drops: np.ndarray = edges[:, 3:] @ motion.rotation.T
    return placed, drops


def _edge_partners(
    target: DenseTarget, placed: np.ndarray, drops: np.ndarray | None, gate: float
) -> tuple[np.ndarray, np.ndarray]:
    """Each placed edge point's partner among the target's edge points, and whether it has one.

    The partner is the nearest within ``gate`` that drops the same way
    (:data:`DROP_AGREES`), looked for among the :data:`EDGE_NEIGHBOURS`
    nearest; the nearest of all when either side does not say which way its
    edges drop.
    """
    if drops is None or target.edge_drops is None:
        distance, index = target.edge_tree.query(placed, distance_upper_bound=gate)
        return index, np.isfinite(distance)
    count = min(EDGE_NEIGHBOURS, len(target.edges))
    distance, index = target.edge_tree.query(placed, k=count, distance_upper_bound=gate)
    distance, index = distance.reshape(len(placed), -1), index.reshape(len(placed), -1)
    within = np.isfinite(distance)
    theirs = target.edge_drops[np.where(within, index, 0)]
    fits = within & (np.einsum("ij,ikj->ik", drops, theirs) > DROP_AGREES)
    first = fits.argmax(axis=1)
    partner: np.ndarray = index[np.arange(len(placed)), first]
    found: np.ndarray = fits.any(axis=1)
    return partner, found


def _edge_rows(
    edges: np.ndarray,
    target: DenseTarget,
    motion: Motion,
    gate: float,
    keep: float,
    free: np.ndarray,
    centre: np.ndarray,
    radius: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    """The edge points' part of a solve: three rows a point, already weighted.

    Columns as in :func:`_solve`: a turn about ``centre`` in millimetres at
    ``radius``, then a shift.
    """
    if target.edge_tree is None or len(edges) == 0 or not free.any():
        return None
    moved, drops = _placed_edges(edges, motion)
    seen = target.sees(moved)
    moved, drops = moved[seen], None if drops is None else drops[seen]
    if len(moved) == 0:
        return None
    index, found = _edge_partners(target, moved, drops, gate)
    if not found.any():
        return None
    moved, apart = moved[found], moved[found] - target.edges[index[found]]
    if keep < 1.0:
        size = np.linalg.norm(apart, axis=1)
        near = size <= np.quantile(size, keep)
        moved, apart = moved[near], apart[near]
    # A point turned by w about the centre and shifted by t goes to p + w x (p - c) + t.
    arm = (moved - centre) / radius
    jacobian = np.zeros((len(moved), 3, 6))
    jacobian[:, 0, 1], jacobian[:, 0, 2] = arm[:, 2], -arm[:, 1]
    jacobian[:, 1, 0], jacobian[:, 1, 2] = -arm[:, 2], arm[:, 0]
    jacobian[:, 2, 0], jacobian[:, 2, 1] = arm[:, 1], -arm[:, 0]
    jacobian[:, :, 3:] = np.eye(3)
    weight = math.sqrt(EDGE_WEIGHT)
    return weight * (free @ jacobian).reshape(-1, 6), weight * (apart @ free).reshape(-1)


class _Solved(NamedTuple):
    motion: Motion
    #: How much the last round's rows spoke for each of its six directions, least first.
    spoken: np.ndarray
    #: Those directions as columns: a turn about ``centre`` in millimetres at ``radius``, a shift.
    directions: np.ndarray
    centre: np.ndarray
    radius: float


def _twist(before: Motion, after: Motion, centre: np.ndarray, radius: float) -> np.ndarray:
    """What carries ``before`` to ``after``: a turn about ``centre`` (mm at ``radius``), a shift."""
    between = after.compose(before.inverse())
    skew = np.array(
        [
            between.rotation[2, 1] - between.rotation[1, 2],
            between.rotation[0, 2] - between.rotation[2, 0],
            between.rotation[1, 0] - between.rotation[0, 1],
        ]
    )
    sine = float(np.linalg.norm(skew)) / 2.0
    angle = math.atan2(sine, (float(np.trace(between.rotation)) - 1.0) / 2.0)
    turn = skew / 2.0 if sine < 1e-9 else skew / (2.0 * sine) * angle
    return np.concatenate([turn * radius, between.apply(centre[None, :])[0] - centre])


def _carried(twist: np.ndarray, centre: np.ndarray, radius: float) -> Motion:
    """The motion a twist of :func:`_twist` stands for."""
    turn = _turn(twist[:3] / radius)
    return Motion(turn, centre - turn @ centre + twist[3:])


def _solve(
    source: np.ndarray,
    edges: np.ndarray,
    target: DenseTarget,
    start: Motion,
    *,
    gate: float,
    rounds: int,
    keep: float = KEEP_FRACTION,
    free: np.ndarray | None = None,
    about: tuple[np.ndarray, float] | None = None,
    frozen: np.ndarray | None = None,
) -> _Solved | None:
    """Surface points to planes and edge points to edges, from ``start``.

    Each round solves for a turn about the matched points' centre, counted
    in millimetres at their radius, and a shift. ``free`` is what the edges
    are asked (:func:`_free`); left out, it is taken afresh each round from
    the normals then matched. ``frozen`` is directions (columns, about the
    centre and radius given as ``about``) no round may move in. None when
    fewer than :data:`MIN_MATCHED` surface points find the target.
    """
    motion = start
    solved: _Solved | None = None
    for _ in range(rounds):
        moved = motion.apply(source)
        moved = moved[target.sees(moved)]
        if len(moved) < MIN_MATCHED:
            return None
        distance, index = target.tree.query(moved, distance_upper_bound=gate)
        found = np.isfinite(distance)
        if int(found.sum()) < MIN_MATCHED:
            return None
        normals = target.normals[index[found]]
        moved = moved[found]
        residual = np.einsum("ij,ij->i", moved - target.points[index[found]], normals)
        asked = _free(normals) if free is None else free
        if keep < 1.0:
            near = np.abs(residual) <= np.quantile(np.abs(residual), keep)
            moved, normals, residual = moved[near], normals[near], residual[near]
        if about is None:
            centre = moved.mean(axis=0)
            radius = max(1.0, float(np.sqrt(((moved - centre) ** 2).sum(axis=1).mean())))
        else:
            centre, radius = about
        jacobian = np.hstack([np.cross(moved - centre, normals) / radius, normals])
        surface_rows = len(jacobian)
        along_edges = _edge_rows(edges, target, motion, gate, keep, asked, centre, radius)
        if along_edges is not None:
            jacobian = np.vstack([jacobian, along_edges[0]])
            residual = np.concatenate([residual, along_edges[1]])
        if frozen is not None:
            jacobian = jacobian - (jacobian @ frozen) @ frozen.T
        spoken, directions = np.linalg.eigh(jacobian.T @ jacobian)
        usable = spoken > 1e-9 * max(float(spoken[-1]), 1e-300)
        pull = directions.T @ (jacobian.T @ residual)
        step = -directions[:, usable] @ (pull[usable] / spoken[usable])
        if not np.all(np.isfinite(step)):
            return None
        motion = _carried(step, centre, radius).compose(motion)
        solved = _Solved(motion, spoken / surface_rows, directions, centre, radius)
        if float(np.linalg.norm(step)) < CONVERGED:
            break
    return solved


def point_costs(
    source: np.ndarray,
    edges: np.ndarray,
    target: DenseTarget,
    motion: Motion,
    free: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Each source point's capped distance from the target, and which of them count.

    Surface points first, then edge points; see :class:`DenseFit` for what
    the distance is. A point counts when the target could have seen it, and
    an edge point only when ``free`` (:func:`_free`; taken from this
    placement's matched normals when left out) asks the edges anything.
    """
    moved = motion.apply(source)
    distance, index = target.tree.query(moved, distance_upper_bound=COARSE_GATE_MM)
    found = np.isfinite(distance)
    cost = np.full(len(source), COST_CAP_MM)
    along = np.einsum(
        "ij,ij->i", moved[found] - target.points[index[found]], target.normals[index[found]]
    )
    cost[found] = np.minimum(np.abs(along), COST_CAP_MM)
    counted = target.sees(moved)
    if target.edge_tree is None or len(edges) == 0:
        return cost, counted
    if free is None:
        free = _free(target.normals[index[found & counted]])
    placed, drops = _placed_edges(edges, motion)
    at, partnered = _edge_partners(target, placed, drops, COARSE_GATE_MM)
    edge_cost = np.full(len(edges), COST_CAP_MM)
    asked = (placed[partnered] - target.edges[at[partnered]]) @ free
    edge_cost[partnered] = np.minimum(np.linalg.norm(asked, axis=1), COST_CAP_MM)
    heard = target.sees(placed) if free.any() else np.zeros(len(edges), dtype=bool)
    return np.concatenate([cost, edge_cost]), np.concatenate([counted, heard])


def placement_cost(
    source: np.ndarray,
    edges: np.ndarray,
    target: DenseTarget,
    motion: Motion,
    free: np.ndarray | None = None,
) -> float:
    """Mean of :func:`point_costs` over the points that count; the cap when none does."""
    cost, counted = point_costs(source, edges, target, motion, free)
    return float(cost[counted].mean()) if counted.any() else COST_CAP_MM


def _closer_by(
    tried: tuple[np.ndarray, np.ndarray], seeded: tuple[np.ndarray, np.ndarray]
) -> tuple[float, float]:
    """Mean of (tried - seeded) over the points both count, and that mean in standard errors.

    Each cost is counted as at least :data:`SEARCH_FLOOR_MM`.
    """
    both = tried[1] & seeded[1]
    count = int(both.sum())
    if count < MIN_MATCHED:
        return 0.0, 0.0
    floor = SEARCH_FLOOR_MM
    difference = np.maximum(tried[0][both], floor) - np.maximum(seeded[0][both], floor)
    mean = float(difference.mean())
    spread = float(difference.std())
    if spread <= 0.0:
        return mean, 0.0
    return mean, mean / (spread / math.sqrt(count))


def _restarted_on(
    gpu: Any,
    source: np.ndarray,
    edges: np.ndarray,
    target: DenseTarget,
    starts: Sequence[Motion],
    free: np.ndarray,
) -> list[tuple[Motion, tuple[np.ndarray, np.ndarray]] | None]:
    """Every restart of a search solved together on the GPU, and the costs where each ended."""
    ended = gpu.solve(
        source, edges, target, starts, gate=FINE_GATE_MM, rounds=SEARCH_ROUNDS, free=free
    )
    alive = [solved.motion for solved in ended if solved is not None]
    costs = iter(gpu.costs(source, edges, target, alive, free) if alive else [])
    return [None if solved is None else (solved.motion, next(costs)) for solved in ended]


def fit_pair(
    frame: DenseFrame,
    target: DenseTarget,
    seed: Motion | None = None,
    *,
    search: bool = True,
    points: int = SOURCE_POINTS,
) -> DenseFit | None:
    """``frame`` fitted onto ``target`` from ``seed`` (no motion when None); None when it cannot be.

    1. A solve from the seed within :data:`COARSE_GATE_MM` on the balanced
       sample and the edges, then within :data:`FINE_GATE_MM`.
    2. With ``search``, that fit is restarted from each offset along the
       least constrained direction and solved again (each restart by itself,
       on :func:`restart_threads` threads). The restart under which
       the points lie closest replaces the seeded fit only when they lie
       closer by :data:`SEARCH_SIGMAS` standard errors. What the edges are
       asked is settled once, at the seeded fit, for all of these.
    3. A last solve within :data:`FINE_GATE_MM` on the even sample and the
       edges, which is the one whose rotation is trusted.
    4. Where that ended, a direction the rows speak for by less than
       :data:`MIN_HOLD` is put back where the seed had it (the seed shifted
       by the restart, when one was kept), and the rest is solved again with
       it fixed.
    """
    if len(frame) < MIN_MATCHED:
        return None
    telling = frame.points[frame.balanced(points)]
    even = frame.points[frame.even(points)]
    edges = frame.edge_sample()
    start = Motion.identity() if seed is None else seed.squared()
    gpu = _fitting_on()
    first = _solve(telling, edges, target, start, gate=COARSE_GATE_MM, rounds=MAX_ROUNDS)
    seeded = None if first is None else first.motion
    if seeded is not None:
        again = _solve(telling, edges, target, seeded, gate=FINE_GATE_MM, rounds=SEARCH_ROUNDS)
        seeded = seeded if again is None else again.motion
    base = seeded if seeded is not None else start
    # The even sample says what the surface faces; the balanced one would overstate a rib.
    matched_normals = _matched_normals(even, target, base)
    direction = _faced(matched_normals)[1][:, 0]
    free = _free(matched_normals)
    seeded_costs = None if seeded is None else point_costs(telling, edges, target, seeded, free)
    seeded_cost = (
        COST_CAP_MM
        if seeded_costs is None or not seeded_costs[1].any()
        else float(seeded_costs[0][seeded_costs[1]].mean())
    )
    best, restart, sigmas = seeded, 0.0, 0.0
    if search:
        closest = 0.0 if seeded_costs is not None else math.inf
        steps = round(SEARCH_REACH_MM / SEARCH_STEP_MM)
        offsets = [step * SEARCH_STEP_MM for step in range(-steps, steps + 1) if step != 0]

        def restarted(offset: float) -> tuple[Motion, tuple[np.ndarray, np.ndarray]] | None:
            begun = Motion(base.rotation, base.translation + offset * direction)
            solved = _solve(
                telling, edges, target, begun, gate=FINE_GATE_MM, rounds=SEARCH_ROUNDS, free=free
            )
            if solved is None:
                return None
            return solved.motion, point_costs(telling, edges, target, solved.motion, free)

        # Each restart alone, on the restart threads (or all of them together
        # on the GPU); the choice among them is made here, in their order, as
        # a loop over them would make it.
        answers = (
            _each(restarted, offsets)
            if gpu is None
            else _restarted_on(
                gpu,
                telling,
                edges,
                target,
                [
                    Motion(base.rotation, base.translation + offset * direction)
                    for offset in offsets
                ],
                free,
            )
        )
        for offset, answer in zip(offsets, answers, strict=True):
            if answer is None:
                continue
            tried, costs = answer
            if seeded_costs is None:
                # Nothing to be closer than: the cheapest restart is the fit.
                mean = float(costs[0][costs[1]].mean()) if costs[1].any() else COST_CAP_MM
                if mean < closest:
                    best, restart, closest = tried, offset, mean
                continue
            mean, by = _closer_by(costs, seeded_costs)
            if mean < closest and by <= -SEARCH_SIGMAS:
                best, restart, sigmas, closest = tried, offset, -by, mean
    if best is None:
        return None
    finished = _solve(even, edges, target, best, gate=FINE_GATE_MM, rounds=MAX_ROUNDS)
    if finished is None:
        return None
    last = finished.motion
    unheld = finished.spoken < MIN_HOLD
    if unheld.any():
        hold = finished.directions[:, unheld]
        about = (finished.centre, finished.radius)
        reference = Motion(start.rotation, start.translation + restart * direction)
        twist = _twist(reference, last, *about)
        last = _carried(twist - hold @ (hold.T @ twist), *about).compose(reference)
        settled = _solve(
            even,
            edges,
            target,
            last,
            gate=FINE_GATE_MM,
            rounds=MAX_ROUNDS,
            about=about,
            frozen=hold,
        )
        last = last if settled is None else settled.motion
    moved = last.apply(even)
    seen = target.sees(moved)
    moved = moved[seen]
    distance, index = target.tree.query(moved, distance_upper_bound=FINE_GATE_MM)
    found = np.isfinite(distance)
    along = np.einsum(
        "ij,ij->i", moved[found] - target.points[index[found]], target.normals[index[found]]
    )
    shares, directions = _faced(_matched_normals(even, target, last))
    return DenseFit(
        motion=last,
        cost=placement_cost(even, edges, target, last),
        matched=float(found.sum()) / len(even),
        rms=float(np.sqrt(np.mean(along**2))) if len(along) else math.inf,
        seen=float(seen.mean()),
        least_constrained=directions[:, 0],
        facing=float(shares[0]),
        edges_heard=float(np.clip(1.0 - shares[0] / EDGE_SILENCE, 0.0, 1.0)),
        held_back=int(unheld.sum()),
        restart_mm=restart,
        restart_sigmas=sigmas,
        seeded_cost=seeded_cost,
        edges=len(edges),
    )


def marked_by(
    frame: DenseFrame,
    target: DenseTarget,
    fit: DenseFit,
    *,
    points: int = SOURCE_POINTS,
) -> float:
    """By how many standard errors ``frame`` lies closer where ``fit`` put it than a shift away.

    The shift is :data:`MARK_SHIFT_MM` along the direction the fit holds
    least, each way, and the answer is the lesser of the two: the points are
    the search's, compared as the search compares a restart
    (:data:`SEARCH_FLOOR_MM`).

    A fit says where a frame is only where something marks the place. An
    edge that runs along the least constrained direction has a partner at
    every point of its length, so its rows speak for that direction
    (:data:`MIN_HOLD` is passed, ``held_back`` is zero) wherever the frame is
    put: on a plate with nothing on it, and on two frames 39 mm apart along a
    plate with one fin, placed together (measured 2026-11-11: both answer
    with the seed, 0.96 and more matched, nothing held back). From a seed
    worth keeping that is the right answer. As evidence that the seed was
    right it is none, and this is what tells the two apart: where a fin, a
    hole or a face across the direction holds the frame, the shift costs
    those points their partners; where nothing does, it costs nothing.
    """
    telling = frame.points[frame.balanced(points)]
    edges = frame.edge_sample()
    free = _free(_matched_normals(frame.points[frame.even(points)], target, fit.motion))
    here = point_costs(telling, edges, target, fit.motion, free)
    least = math.inf
    for way in (-1.0, 1.0):
        shift = way * MARK_SHIFT_MM * fit.least_constrained
        there = Motion(fit.motion.rotation, fit.motion.translation + shift)
        least = min(least, _closer_by(point_costs(telling, edges, target, there, free), here)[1])
    return least
