"""Every frame's pose refined together, from point-to-plane residuals over overlapping pairs.

Why this exists
---------------
A capture that is not a full turn of a turntable is registered frame by frame
(:func:`scanner3d.pipeline.reconstruct_sweep`): the live tracker's policy places
each frame against its neighbours, its keyframes and the accepted model, and a
robust pose graph then pulls the chain toward revisits verified between raw
frames. Both halves accumulate drift, and the pose graph can only correct it as
far as a handful of pairwise transforms allow.

Measured on 2026-09-24 on /home/ben/scans/scan/20260907-001402 - five minutes,
2703 frames, every third one used, a fixed scanner and a turning object, so the
turntable registration of :mod:`scanner3d.turntable` is ground truth: the live
tracker accepted every frame, yet its poses sat 12.9 mm (median), 30.1 (p90) and
41.5 (worst) from the truth, measured as the RMS displacement of each frame's
own points. Solving every pose together, as below, brought that to 0.31, 0.45
and 4.2 mm in the validation; this module, with two more passes and a fifth of
the revisits withheld to judge the result, to 0.22, 0.33 and 1.3.

The method
----------
Six unknowns per frame - a left-perturbation twist of the 4x4 pose that maps the
frame's points into the common frame - with frame 0 held. For every pair (k, j)
of frames, each point p of frame j is carried into frame k and matched to its
nearest point q of frame k inside a gate; where q's neighbourhood is flat, the
residual is n . (T_k^-1 T_j p - q) along q's normal n. Its Jacobian in world
coordinates is [w x n_w, n_w] for frame j and the negative for frame k (w the
point and n_w the normal in the common frame). Huber weights (scale 1.4826 x the
median absolute residual, never below 0.03 mm; threshold 1.5 scales), one
Gauss-Newton step per gate on the block-sparse normal equations, the pose
updated as T <- exp(xi) T.

The pairs are neighbours one, two and three frames apart, plus REVISITS: frames
at least 15 apart whose occupied 6 mm voxels, from about 300 of each frame's
points placed by the current poses, overlap by at least 0.35 of the smaller
set, the best six per frame. Drift that a sequential chain accumulates cannot
survive revisit pairs pulling on the same unknowns.

Four passes. The first takes its pairs from the input poses and narrows the
gate from 12 mm to 0.8; before each later pass the pairs are chosen again from
the previous pass's poses, and the gate narrows from 3 mm to 0.8. The validation
took two: without the second choice, whole blocks of frames stayed 2-4 mm off
on the capture above, because revisits chosen under drifted poses are partly
wrong. One pass of 10 iterations reached 0.67 / 4.2 / 10.3 mm (median / p90 /
worst) from the truth, one of 18 reached 0.32 / 2.3 / 8.5, and two passes 0.31
/ 0.45 / 4.2, with a final weighted residual of about 0.08 mm.

The third and fourth passes are this module's addition, measured rather than
assumed. Two passes turned out sensitive to WHICH revisits the held-out check
below withholds: with every fifth withheld, starting from the first or the
third, they ended 0.84 and 0.26 mm (median) from the truth - every frame from
about the 600th on offset together by up to 0.5 mm, held there by pairs chosen
under the first pass's poses, while the residual was the same 0.077 mm either
way. Choosing the pairs again removes the offset: after three passes 0.23 /
0.34 / 2.1 and 0.24 / 0.34 / 4.4 mm under those two hold-outs (0.23 / 0.34 /
2.3 with nothing withheld), after four 0.22 / 0.33 / 1.3, 0.22 / 0.33 / 3.3 and
0.22 / 0.34 / 1.4. The fourth is there for a sparser solve: with every sixth
source frame solved (below), three passes left the offset at 1.15 mm (median)
and four brought it to 0.27 / 0.58 / 2.4. Successive choices share only 15-35%
of their revisits - the six best of many near-equal overlaps reshuffle whenever
the poses move - so the number of passes is fixed rather than run until the
choice repeats; the record gives how far each pass moved the frames.

The held-out check
------------------
The refined poses replace the input only when evidence the solve never saw
agrees with them better. Every fifth revisit pair chosen from the input poses is
withheld from every pass. Before and after, each withheld pair is scored by the
median distance, along the target's normal, from frame j's points to their
nearest flat partner in frame k inside a tight 1 mm gate; a pair with fewer than
30 such points is counted at the gate. The refinement is adopted only when the
median of those scores falls and the solve has settled - no frame moving more
than 1 mm (rotation counted at a 100 mm lever) in any of its last three
iterations. Otherwise the input poses are returned, and the record says which
test failed and by how much.

What the check can and cannot see: it catches a solve that diverged, one that
bent the chain to satisfy a few wrong revisits, and one that did not settle. The
withheld pairs are chosen by the same overlap test as the fitted ones, so a set
of false revisits that agree with each other - the same object shifted between
passes, two identical parts - pulls both halves the same way and is not caught.
Nor is an error every pair agrees with: on the capture above the check read
0.119 mm before and 0.048 after for the two-pass runs 0.26 and 0.84 mm from the
truth alike, and 0.124 before and 0.049 after for a trial revisit gap of 8
frames that left a block of frames 3.5 mm off. Agreement between frames is not
accuracy, and a depth-scale error closes perfectly and is uniformly the wrong
size.

Large sweeps
------------
One pass over 901 frames and about 7500 pairs took about 110 s single-threaded;
the pairs are spread over :data:`THREADS` threads and summed in pair order, so
the answer is the same on any number of them. Past :data:`MAX_FRAMES` the solve
takes every n-th frame, the smallest n that keeps it within the bound, and
every frame between two of those keyframes is moved by the correction of the
keyframes either side of it, interpolated by its position between them
(rotation along the geodesic, translation linearly); a frame after the last
keyframe takes the last keyframe's correction. That keeps each frame where the
input put it relative to its nearest keyframes, which is what a sequential
chain gets right. The neighbour lags and the revisit gap then count keyframes.
The bound keeps the capture above at every third frame, as validated. Solving
every sixth instead (451 keyframes of the same 901), the frames placed between
keyframes came out 0.33 mm (median) from the truth against the keyframes' 0.23:
the interpolation costs about 0.1 mm there, and a sparser solve is otherwise
what limits it.

A capture in pieces (``pieces=``) takes its keyframes piece by piece: within
each piece, in frame order, every n-th frame from the piece's first and always
its last, so a piece shorter than n keeps its first and last frame (or its only
frame) and the solve may take up to two frames per piece beyond the bound. A
frame between keyframes is moved only by the nearest keyframes OF ITS OWN PIECE,
one at or before it and one after, and never by a correction from another piece:
every piece's last frame is a keyframe, so none is left to take a correction
whole. The solve is what moves one piece against another. A frame beside a seam
that took part of the neighbouring piece's correction was moved by part of the
very motion the solve had made between them, and a piece with no keyframe of its
own was moved entirely by other pieces' corrections, while the record still said
"adopted" (docs/code-review-20261015.md, item 3). Without pieces the keyframes
are every n-th frame from the first, exactly as before.

numpy and scipy do the work, imported inside the functions that need them, so
importing this module - and :mod:`scanner3d.pipeline` - stays free of them. On
the pure-python backend, or without them, nothing is refined and the record says
why.
"""

from __future__ import annotations

import importlib
import math
import os
import time
from collections.abc import Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Final

from scanner3d.compute import AUTO_BACKEND, PYTHON_BACKEND, select_backend
from scanner3d.errors import ScannerError
from scanner3d.geometry import Point, Rigid

if TYPE_CHECKING:
    # Annotations only: numpy and scipy are optional at run time and are
    # imported inside the functions that need them.
    import numpy as np
    from numpy.typing import NDArray

SCHEMA_VERSION: Final = 1

# The numbers below are the ones validated on 2026-09-24 against the turntable
# ground truth of 20260907-001402 (see the module docstring); they are not
# tuned here.

#: Neighbouring frames paired with each frame, in frames.
NEIGHBOUR_LAGS: Final = (1, 2, 3)

#: Revisits: frames at least this many apart whose occupied voxels overlap.
MIN_REVISIT_GAP: Final = 15

#: Voxel edge, in millimetres, of the overlap test that chooses revisits.
REVISIT_VOXEL_MM: Final = 6.0

#: Points per frame the overlap test places, about.
REVISIT_SAMPLE_POINTS: Final = 300

#: Shared voxels, as a share of the smaller frame's, for a pair to be a revisit.
REVISIT_MIN_OVERLAP: Final = 0.35

#: Revisits kept per frame: the best-overlapping ones.
REVISITS_PER_FRAME: Final = 6

#: Gates, in millimetres, of the first pass's iterations: one Gauss-Newton step each.
PASS_ONE_GATES_MM: Final = (12.0, 8.0, 5.0, 3.0, 2.0, 1.5, 1.0, 1.0, 0.8, 0.8)

#: Every later pass, after the pairs are chosen again from the last pass's poses.
LATER_PASS_GATES_MM: Final = (3.0, 2.0, 1.5, 1.0) + (0.8,) * 8

#: Passes in all: the validated two, and two more (see the module docstring).
PASSES: Final = 4

#: Normals: the principal axes of this many nearest points, used only where the
#: neighbourhood is flat (smallest over middle eigenvalue below PLANARITY); an
#: edge's normal points nowhere useful.
NORMAL_NEIGHBOURS: Final = 12
PLANARITY: Final = 0.3

#: Fewest points a pair must keep inside the gate, on flat targets, to count.
MIN_POINTS: Final = 30

#: Huber weights: a residual beyond this many robust scales (1.4826 x the median
#: absolute residual, never below the floor) counts for less.
HUBER_SCALES: Final = 1.5
SCALE_FLOOR_MM: Final = 0.03

#: Relative diagonal damping of the normal equations: enough to keep a frame
#: that lost every pair solvable, too little to hold anything back.
DAMPING: Final = 1e-6

#: A frame's update is its translation plus its rotation at this lever, in mm.
ROTATION_LEVER_MM: Final = 100.0

#: Every this-many-th revisit chosen from the input poses is withheld from every
#: pass and used only to judge the result.
HOLD_OUT_EVERY: Final = 5

#: Fewest withheld pairs the result may be judged on; with fewer the solve does
#: not run, because nothing could say whether to believe it.
MIN_HELD_OUT: Final = 4

#: Gate, in millimetres, of the held-out score: tight, a little wider than the
#: solve's last one.
HELD_OUT_GATE_MM: Final = 1.0

#: The solve has settled when no frame moved more than this, in mm (rotation at
#: ROTATION_LEVER_MM), in any of its last CONVERGENCE_WINDOW iterations.
CONVERGED_UPDATE_MM: Final = 1.0
CONVERGENCE_WINDOW: Final = 3

#: Most frames one solve takes; past this, keyframes (see the module docstring).
#: 1000 keeps a 2703-frame capture at every third frame, the validated case.
#: A capture in pieces takes up to two frames more per piece: the last frame of
#: each piece is always a keyframe.
MAX_FRAMES: Final = 1000

#: Threads the pairs are spread over. Each pair's terms are computed alone and
#: summed in pair order, so the answer does not depend on this.
THREADS: Final = max(1, min(8, os.cpu_count() or 1))

Progress = Callable[[str], None] | None

__all__ = [
    "JointRefinement",
    "refine_poses",
    "refinement_unavailable",
    "skipped",
]


# --- the record ----------------------------------------------------------------------


@dataclass(frozen=True)
class JointRefinement:
    """What the joint refinement did to a sweep's poses, or why it did nothing.

    ``adopted`` is whether the poses returned are the refined ones. ``ran`` is
    whether a solve happened at all; a solve that ran and was not adopted says
    why in ``reason``, and so does one that never ran. The held-out scores are
    the median over the withheld pairs of each pair's median point-to-plane
    distance, in mm, inside :data:`HELD_OUT_GATE_MM` (a pair with too few points
    there counted at the gate), under the input poses (``held_out_before_mm``)
    and the refined ones (``held_out_after_mm``).
    """

    adopted: bool
    ran: bool
    reason: str
    frames: int
    #: Frames the solve took: all of them, or every ``stride``-th.
    solved_frames: int = 0
    stride: int = 1
    #: Keyframes the solve took, in all (the same frames as ``solved_frames``), and
    #: how many pieces have one: a capture that is one sweep is one piece, and in a
    #: capture in pieces every piece does, its first and last frames always being
    #: keyframes.
    keyframes: int = 0
    pieces_with_keyframes: int = 0
    neighbour_pairs: int = 0
    #: Revisit pairs fitted in the first pass, and in each later one, chosen again.
    revisit_pairs: int = 0
    reselected_revisit_pairs: tuple[int, ...] = ()
    passes: int = 0
    #: How far each pass moved the frames: the median over frames of the RMS
    #: displacement of a frame's own points from the pass's start to its end, mm.
    pass_changes_mm: tuple[float, ...] = ()
    held_out_pairs: int = 0
    held_out_before_mm: float | None = None
    held_out_after_mm: float | None = None
    #: Withheld pairs with enough points inside the held-out gate.
    held_out_matched_before: int = 0
    held_out_matched_after: int = 0
    #: The Huber-weighted point-to-plane residual of the last iteration, mm.
    weighted_rms_mm: float | None = None
    iterations: int = 0
    #: The largest frame update over the last CONVERGENCE_WINDOW iterations, mm.
    largest_update_mm: float | None = None
    converged: bool = False
    #: Median and largest change the refinement made to a frame's pose, as the
    #: RMS displacement of the frame's own points, mm; None unless it ran.
    change_median_mm: float | None = None
    change_max_mm: float | None = None
    backend: str | None = None

    def statement(self) -> str:
        """One paragraph a report can carry: what was done, and what the evidence says."""
        if not self.ran:
            return f"Joint refinement NOT run: {self.reason}. The poses are the ones it was given."
        if self.stride == 1:
            solved = f"all {self.frames} frames"
        elif self.pieces_with_keyframes > 1:
            solved = (
                f"every {_ordinal(self.stride)} frame of each of its {self.pieces_with_keyframes} "
                f"pieces and the last frame of each ({self.keyframes} of the {self.frames} "
                "frames; the frames between them were moved by the correction of the keyframes "
                "either side of them in their own piece, interpolated, so no correction crossed "
                "a seam)"
            )
        else:
            solved = (
                f"every {_ordinal(self.stride)} of the {self.frames} frames "
                f"({self.solved_frames}; the frames between them were moved by the correction of "
                "the keyframes either side, interpolated)"
            )
        held = (
            f"{self.held_out_pairs} revisit pairs withheld from every pass agree to "
            f"{_mm(self.held_out_before_mm)} under the poses it was given and "
            f"{_mm(self.held_out_after_mm)} under the refined ones (median point-to-plane "
            f"distance inside {HELD_OUT_GATE_MM:g} mm; {self.held_out_matched_before} and "
            f"{self.held_out_matched_after} of them matched there)"
        )
        again = " and ".join(str(count) for count in self.reselected_revisit_pairs)
        did = (
            f"Joint refinement of {solved}: every pose solved together from point-to-plane "
            f"residuals over {self.neighbour_pairs} neighbour pairs and {self.revisit_pairs} "
            f"revisit pairs, in {self.passes} passes"
            + (f" with the revisits chosen again before each later one ({again})" if again else "")
            + f"; weighted residual {_mm(self.weighted_rms_mm, 3)} after {self.iterations} "
            f"iterations, largest frame update in the last {CONVERGENCE_WINDOW} "
            f"{_mm(self.largest_update_mm, 3)}"
            + (
                "; the passes moved the frames by "
                + ", ".join(f"{change:.3f}" for change in self.pass_changes_mm)
                + " mm (median)"
                if self.pass_changes_mm
                else ""
            )
            + f". {held}."
        )
        if self.adopted:
            return (
                f"{did} The refined poses are returned: they moved the frames by "
                f"{_mm(self.change_median_mm)} (median) and {_mm(self.change_max_mm)} at most. "
                "Any closure score above describes the poses before this stage. Agreement "
                "between frames is not accuracy, and withheld revisits chosen by the same "
                "overlap test cannot catch false revisits that agree with each other."
            )
        return f"{did} NOT adopted: {self.reason}. The poses it was given are returned."

    def as_dict(self) -> dict[str, object]:
        return {
            "schema_version": SCHEMA_VERSION,
            "adopted": self.adopted,
            "ran": self.ran,
            "reason": self.reason,
            "frames": self.frames,
            "solved_frames": self.solved_frames,
            "stride": self.stride,
            "keyframes": self.keyframes,
            "pieces_with_keyframes": self.pieces_with_keyframes,
            "neighbour_pairs": self.neighbour_pairs,
            "revisit_pairs": self.revisit_pairs,
            "reselected_revisit_pairs": list(self.reselected_revisit_pairs),
            "passes": self.passes,
            "pass_changes_mm": list(self.pass_changes_mm),
            "held_out_pairs": self.held_out_pairs,
            "held_out_gate_mm": HELD_OUT_GATE_MM,
            "held_out_before_mm": self.held_out_before_mm,
            "held_out_after_mm": self.held_out_after_mm,
            "held_out_matched_before": self.held_out_matched_before,
            "held_out_matched_after": self.held_out_matched_after,
            "weighted_rms_mm": self.weighted_rms_mm,
            "iterations": self.iterations,
            "largest_update_mm": self.largest_update_mm,
            "converged_update_mm": CONVERGED_UPDATE_MM,
            "converged": self.converged,
            "change_median_mm": self.change_median_mm,
            "change_max_mm": self.change_max_mm,
            "backend": self.backend,
        }


def _mm(value: float | None, places: int = 2) -> str:
    return "n/a" if value is None else f"{value:.{places}f} mm"


def _ordinal(n: int) -> str:
    """2nd, 3rd, 11th: the stride as a sentence says it."""
    if 10 <= n % 100 <= 20:
        return f"{n}th"
    return f"{n}{ {1: 'st', 2: 'nd', 3: 'rd'}.get(n % 10, 'th') }"


def skipped(reason: str, frames: int, *, backend: str | None = None) -> JointRefinement:
    """The record of a refinement that did not run, and why."""
    return JointRefinement(adopted=False, ran=False, reason=reason, frames=frames, backend=backend)


def refinement_unavailable(backend: str = AUTO_BACKEND) -> tuple[str | None, str | None]:
    """``(reason, resolved backend)``: why the refinement cannot run here, or None when it can.

    It is numpy and scipy throughout - a KD-tree per frame, a sparse solve -
    and the pure-python backend is what a caller chooses where they are not
    wanted or not there. Named outright, it is answered before any backend is
    probed, so a caller who asked for pure python imports neither.
    """
    python = "the pure-python backend was selected and the refinement runs on numpy and scipy"
    if backend == PYTHON_BACKEND:
        return python, PYTHON_BACKEND
    try:
        resolved = select_backend(backend).resolved
    except ScannerError as exc:
        return f"the {backend!r} backend is not usable here ({exc})", None
    if resolved == PYTHON_BACKEND:
        return python, resolved
    for module in ("numpy", "scipy.sparse", "scipy.sparse.linalg", "scipy.spatial"):
        try:
            importlib.import_module(module)
        except ImportError as exc:
            return (
                f"{module} is not importable here ({exc}) and the refinement runs on numpy "
                "and scipy",
                resolved,
            )
    return None, resolved


# --- frames and pairs --------------------------------------------------------------


@dataclass(frozen=True)
class _Frame:
    """One frame as the solve reads it: points, their KD-tree, normals, which are flat."""

    points: NDArray[np.float64]
    tree: Any  # scipy.spatial.cKDTree, imported where it is built
    normals: NDArray[np.float64]
    flat: NDArray[np.bool_]


def _frame(cloud: Sequence[Point]) -> _Frame:
    import numpy as np
    from scipy.spatial import cKDTree

    points = np.asarray(cloud, dtype=np.float64).reshape(-1, 3)
    tree = cKDTree(points)
    if len(points) < 3:
        # Too few points for a plane: nothing in this frame can be a target.
        return _Frame(points, tree, np.zeros_like(points), np.zeros(len(points), dtype=bool))
    neighbours = min(NORMAL_NEIGHBOURS, len(points))
    _, index = tree.query(points, k=neighbours)
    around = points[index]
    centred = around - around.mean(axis=1, keepdims=True)
    covariance = np.einsum("nki,nkj->nij", centred, centred) / neighbours
    values, vectors = np.linalg.eigh(covariance)
    flatness = values[:, 0] / np.maximum(values[:, 1], 1e-12)
    return _Frame(points, tree, vectors[:, :, 0], flatness < PLANARITY)


def _neighbour_pairs(count: int, groups: Sequence[int] | None = None) -> list[tuple[int, int]]:
    """Frames one, two and three apart - within one piece, when ``groups`` names the pieces.

    Two frames either side of the seam between two pieces are next to each
    other in the list and nowhere near each other in the scan: a piece starts
    wherever the operator resumed. Only a revisit, chosen by overlap, may pair
    frames of two pieces.
    """
    return [
        (k, k + lag)
        for lag in NEIGHBOUR_LAGS
        for k in range(count - lag)
        if groups is None or groups[k] == groups[k + lag]
    ]


def _revisits(
    frames: Sequence[_Frame],
    poses: Sequence[NDArray[np.float64]],
    groups: Sequence[int] | None = None,
) -> list[tuple[int, int]]:
    """Frames at least MIN_REVISIT_GAP apart whose occupied voxels overlap, best first per frame.

    The shared-voxel counts for every pair at once, as the product of a
    frame-by-voxel incidence matrix with itself: the same integers as
    intersecting each pair's voxel sets, in one sparse product.

    With ``groups`` - the piece each frame belongs to, for a capture joined
    from pieces (:mod:`scanner3d.pieces`) - two frames of DIFFERENT pieces are
    a revisit however close they sit in the list: they were captured apart,
    and the pairs across a seam are what tighten it.
    """
    import numpy as np
    from scipy.sparse import coo_matrix

    count = len(frames)
    if count <= MIN_REVISIT_GAP and (groups is None or len(set(groups)) < 2):
        return []
    cells = []
    owners = []
    for index, (frame, pose) in enumerate(zip(frames, poses, strict=True)):
        sample = frame.points[:: max(1, len(frame.points) // REVISIT_SAMPLE_POINTS)]
        world = sample @ pose[:3, :3].T + pose[:3, 3]
        cells.append(np.floor(world / REVISIT_VOXEL_MM).astype(np.int64))
        owners.append(np.full(len(sample), index, dtype=np.int64))
    stacked = np.concatenate(cells)
    if not len(stacked):
        return []
    _, column = np.unique(stacked, axis=0, return_inverse=True)
    occupied = np.unique(np.column_stack([np.concatenate(owners), column.ravel()]), axis=0)
    incidence = coo_matrix(
        (np.ones(len(occupied)), (occupied[:, 0], occupied[:, 1])),
        shape=(count, int(occupied[:, 1].max()) + 1),
    ).tocsr()
    sizes = np.asarray(incidence.sum(axis=1)).ravel()
    shared = (incidence @ incidence.T).toarray()
    chosen: list[tuple[int, int]] = []
    group_of = None if groups is None else np.asarray(groups)
    for k in range(count - (MIN_REVISIT_GAP if group_of is None else 1)):
        if group_of is None:
            later = np.arange(k + MIN_REVISIT_GAP, count)
        else:
            later = np.arange(k + 1, count)
            later = later[(later - k >= MIN_REVISIT_GAP) | (group_of[later] != group_of[k])]
            if not len(later):
                continue
        smaller = np.minimum(sizes[k], sizes[later])
        with np.errstate(divide="ignore", invalid="ignore"):
            overlap = np.where(smaller > 0, shared[k, later] / smaller, 0.0)
        keep = overlap >= REVISIT_MIN_OVERLAP
        if not keep.any():
            continue
        candidates, scores = later[keep], overlap[keep]
        # Best overlap first; between equal overlaps the later frame first.
        order = np.lexsort((-candidates, -scores))[:REVISITS_PER_FRAME]
        chosen.extend((k, int(j)) for j in candidates[order])
    return chosen


# --- the solve -----------------------------------------------------------------------


def _skew(v: NDArray[np.float64]) -> NDArray[np.float64]:
    import numpy as np

    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def exp_se3(xi: NDArray[np.float64]) -> NDArray[np.float64]:
    """The 4x4 rigid transform of the twist ``(omega, v)``: Rodrigues and the V matrix."""
    import numpy as np

    w, v = xi[:3], xi[3:]
    theta = float(np.linalg.norm(w))
    k = _skew(w)
    if theta < 1e-12:
        rotation = np.eye(3) + k
        vm = np.eye(3) + 0.5 * k
    else:
        rotation = (
            np.eye(3) + math.sin(theta) / theta * k + (1.0 - math.cos(theta)) / theta**2 * (k @ k)
        )
        vm = (
            np.eye(3)
            + (1.0 - math.cos(theta)) / theta**2 * k
            + (theta - math.sin(theta)) / theta**3 * (k @ k)
        )
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = vm @ v
    return out


_Terms = tuple["NDArray[np.float64]", "NDArray[np.float64]", float, float]


def _pair_terms(
    frames: Sequence[_Frame],
    poses: Sequence[NDArray[np.float64]],
    k: int,
    j: int,
    gate: float,
) -> _Terms | None:
    """One pair's share of the normal equations: J^T W J, J^T W r, and its weighted squares.

    Frame j's points are carried into frame k's coordinates, matched to their
    nearest points there inside ``gate``, and kept where the target is flat.
    The Jacobian is for a left perturbation of frame j's pose; frame k's is its
    negative. None when fewer than MIN_POINTS points survive.
    """
    import numpy as np

    tk, tj = poses[k], poses[j]
    relative = np.linalg.inv(tk) @ tj
    moved = frames[j].points @ relative[:3, :3].T + relative[:3, 3]
    distance, index = frames[k].tree.query(moved, distance_upper_bound=gate)
    hit = np.isfinite(distance)
    if int(hit.sum()) < MIN_POINTS:
        return None
    partner = index[hit]
    flat = frames[k].flat[partner]
    if int(flat.sum()) < MIN_POINTS:
        return None
    placed = moved[hit][flat]
    target = frames[k].points[partner[flat]]
    normals = frames[k].normals[partner[flat]]
    residual = np.einsum("ij,ij->i", normals, placed - target)
    world = placed @ tk[:3, :3].T + tk[:3, 3]
    world_normals = normals @ tk[:3, :3].T
    jacobian = np.column_stack([np.cross(world, world_normals), world_normals])
    scale = max(1.4826 * float(np.median(np.abs(residual))), SCALE_FLOOR_MM)
    weight = 1.0 / np.maximum(1.0, np.abs(residual) / (HUBER_SCALES * scale))
    weighted = jacobian * weight[:, None]
    return (
        weighted.T @ jacobian,
        weighted.T @ residual,
        float(np.sum(weight * residual * residual)),
        float(np.sum(weight)),
    )


@dataclass(frozen=True)
class _Iteration:
    gate_mm: float
    pairs_used: int
    weighted_rms_mm: float
    largest_update_mm: float


class _SolveFailed(Exception):
    """The solve could not be carried through; the input poses stand."""


def _solve(
    frames: Sequence[_Frame],
    start: Sequence[NDArray[np.float64]],
    pairs: Sequence[tuple[int, int]],
    gates: Sequence[float],
    pool: ThreadPoolExecutor | None,
    report: Callable[[str], None],
    label: str,
) -> tuple[list[NDArray[np.float64]], list[_Iteration]]:
    """Gauss-Newton over every pose at once, frame 0 held, one step per gate."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import spsolve

    count = len(frames)
    poses = [np.asarray(p, dtype=np.float64).copy() for p in start]
    history: list[_Iteration] = []
    offsets = np.arange(6)
    for iteration, gate in enumerate(gates, start=1):

        def terms(pair: tuple[int, int], gate: float = gate) -> _Terms | None:
            return _pair_terms(frames, poses, pair[0], pair[1], gate)

        found = list(pool.map(terms, pairs)) if pool is not None else [terms(p) for p in pairs]
        gradient = np.zeros(6 * count)
        blocks: dict[tuple[int, int], NDArray[np.float64]] = {}
        squares = total = 0.0
        used = 0
        # Summed in pair order whatever order the threads finished in, so the
        # answer is the same with one thread or many.
        for (k, j), term in zip(pairs, found, strict=True):
            if term is None:
                continue
            h, g, sq, weights = term
            gradient[6 * j : 6 * j + 6] += g
            gradient[6 * k : 6 * k + 6] -= g
            for key, sign in (((j, j), 1.0), ((j, k), -1.0), ((k, j), -1.0), ((k, k), 1.0)):
                blocks[key] = blocks[key] + sign * h if key in blocks else sign * h
            squares += sq
            total += weights
            used += 1
        if not used:
            raise _SolveFailed(f"no pair kept {MIN_POINTS} points inside the {gate:g} mm gate")
        keys = list(blocks)
        first = np.array([key[0] for key in keys])
        second = np.array([key[1] for key in keys])
        values = np.stack([blocks[key] for key in keys])
        rows = np.broadcast_to((6 * first)[:, None, None] + offsets[None, :, None], values.shape)
        cols = np.broadcast_to((6 * second)[:, None, None] + offsets[None, None, :], values.shape)
        hessian = coo_matrix(
            (values.ravel(), (rows.ravel(), cols.ravel())), shape=(6 * count, 6 * count)
        ).tocsr()
        free = np.arange(6, 6 * count)  # frame 0 held
        reduced = hessian[free][:, free]
        diagonal = reduced.diagonal()
        reduced = (
            reduced
            + coo_matrix(
                (
                    DAMPING * np.maximum(diagonal, 1e-9) + 1e-9,
                    (np.arange(len(free)), np.arange(len(free))),
                ),
                shape=reduced.shape,
            ).tocsr()
        )
        step = np.zeros(6 * count)
        step[free] = -spsolve(reduced.tocsc(), gradient[free])
        if not np.all(np.isfinite(step)):
            raise _SolveFailed(
                f"the normal equations at the {gate:g} mm gate had no finite solution"
            )
        largest = 0.0
        for a in range(1, count):
            xi = step[6 * a : 6 * a + 6]
            poses[a] = exp_se3(xi) @ poses[a]
            largest = max(
                largest,
                float(np.linalg.norm(xi[3:])) + ROTATION_LEVER_MM * float(np.linalg.norm(xi[:3])),
            )
        rms = math.sqrt(squares / max(total, 1e-12))
        history.append(_Iteration(gate, used, rms, largest))
        report(
            f"  joint {label} {iteration}/{len(gates)}: gate {gate:g} mm, {used} pairs, "
            f"weighted residual {rms:.4f} mm, largest update {largest:.3f} mm"
        )
    return poses, history


def _held_out(
    frames: Sequence[_Frame],
    poses: Sequence[NDArray[np.float64]],
    pairs: Sequence[tuple[int, int]],
) -> tuple[float | None, int]:
    """The held-out score: median over pairs of each one's median point-to-plane distance.

    Inside HELD_OUT_GATE_MM, on flat targets; a pair with fewer than
    MIN_POINTS points there counts at the gate. Returns the score and the
    number of pairs that were matched.
    """
    import numpy as np

    scores = []
    matched = 0
    for k, j in pairs:
        relative = np.linalg.inv(poses[k]) @ poses[j]
        moved = frames[j].points @ relative[:3, :3].T + relative[:3, 3]
        distance, index = frames[k].tree.query(moved, distance_upper_bound=HELD_OUT_GATE_MM)
        hit = np.isfinite(distance)
        partner = index[hit]
        flat = frames[k].flat[partner]
        if int(flat.sum()) < MIN_POINTS:
            scores.append(HELD_OUT_GATE_MM)
            continue
        residual = np.einsum(
            "ij,ij->i",
            frames[k].normals[partner[flat]],
            moved[hit][flat] - frames[k].points[partner[flat]],
        )
        scores.append(float(np.median(np.abs(residual))))
        matched += 1
    return (float(np.median(scores)) if scores else None), matched


def _displacement(
    cloud: NDArray[np.float64], a: NDArray[np.float64], b: NDArray[np.float64]
) -> float:
    """RMS distance between a frame's points placed by two poses, in mm."""
    import numpy as np

    sample = cloud[:: max(1, len(cloud) // 200)]
    if not len(sample):
        return 0.0
    difference = sample @ (a[:3, :3] - b[:3, :3]).T + (a[:3, 3] - b[:3, 3])
    return float(np.sqrt(np.mean(np.sum(difference**2, axis=1))))


# --- keyframes ---------------------------------------------------------------------


def _keyframes(count: int, stride: int, pieces: Sequence[int] | None = None) -> list[int]:
    """The frames one solve takes, in frame order.

    Without ``pieces``, every ``stride``-th frame from the first - the last one
    only if it falls there. With them, piece by piece: each piece's first frame,
    every ``stride``-th frame after it, and always its last, so a piece shorter
    than ``stride`` keeps its first and last frames (or its only frame) and every
    piece has keyframes of its own to be moved by. Frame 0, which the solve
    holds, is always the first.
    """
    if pieces is None:
        return list(range(0, count, stride))
    members: dict[int, list[int]] = {}
    for frame, piece in enumerate(pieces):
        members.setdefault(piece, []).append(frame)
    chosen: set[int] = set()
    for frames in members.values():
        chosen.update(frames[::stride])
        chosen.add(frames[-1])
    return sorted(chosen)


def _between(
    given: Sequence[NDArray[np.float64]],
    keyframes: Sequence[int],
    refined: Sequence[NDArray[np.float64]],
    pieces: Sequence[int] | None = None,
) -> list[NDArray[np.float64]]:
    """Every frame moved by its keyframes' corrections, interpolated by position.

    A keyframe's correction C = T_refined T_given^-1 is what the solve did to
    it in the common frame; a frame between keyframes a and b is moved by C_a
    turned toward C_b along the geodesic and shifted linearly, in proportion to
    how far it sits from a. A frame after the last keyframe takes its
    correction whole.

    With ``pieces`` - the piece each frame belongs to - a and b are the nearest
    keyframes of the frame's OWN piece, a at or before it and b after it: the
    solve is what moved one piece against another, and a correction that came
    across a seam would undo part of that. Every piece's last frame being a
    keyframe (:func:`_keyframes`), each frame has such a pair, or is a keyframe
    itself; a piece with no keyframe at or before one of its frames is refused
    rather than moved by another piece's.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    corrections = [
        refined[position] @ np.linalg.inv(given[frame]) for position, frame in enumerate(keyframes)
    ]
    # Each piece's keyframes and their corrections, in frame order; without
    # pieces, every keyframe is in one.
    own: dict[int, tuple[list[int], list[NDArray[np.float64]]]] = {}
    for key, move in zip(keyframes, corrections, strict=True):
        at, moves = own.setdefault(0 if pieces is None else pieces[key], ([], []))
        at.append(key)
        moves.append(move)
    out: list[NDArray[np.float64]] = []
    for frame, pose in enumerate(given):
        piece = 0 if pieces is None else pieces[frame]
        if piece not in own or own[piece][0][0] > frame:
            raise ValueError(
                f"frame {frame} has no keyframe of its own piece at or before it, and a "
                "correction from another piece would cross a seam"
            )
        at, moves = own[piece]
        position = int(np.searchsorted(at, frame, side="right")) - 1
        a = at[position]
        if frame == a or position == len(at) - 1:
            correction = moves[position]
        else:
            b = at[position + 1]
            share = (frame - a) / (b - a)
            ca, cb = moves[position], moves[position + 1]
            turn = Rotation.from_matrix(ca[:3, :3].T @ cb[:3, :3]).as_rotvec()
            correction = np.eye(4)
            correction[:3, :3] = ca[:3, :3] @ Rotation.from_rotvec(share * turn).as_matrix()
            correction[:3, 3] = (1.0 - share) * ca[:3, 3] + share * cb[:3, 3]
        out.append(correction @ pose)
    return out


# --- the stage -----------------------------------------------------------------------


def _matrix(pose: Rigid) -> NDArray[np.float64]:
    import numpy as np

    out = np.eye(4)
    out[:3, :3] = np.asarray(pose.rotation, dtype=np.float64)
    out[:3, 3] = np.asarray(pose.translation, dtype=np.float64)
    return out


def _rigid(matrix: NDArray[np.float64]) -> Rigid:
    import numpy as np

    # Products of many small exact rotations drift from orthonormal by
    # rounding only; the nearest rotation removes it before validation.
    u, _, vt = np.linalg.svd(matrix[:3, :3])
    rotation = u @ vt
    if np.linalg.det(rotation) < 0.0:
        u[:, -1] = -u[:, -1]
        rotation = u @ vt
    return Rigid.of(
        tuple(tuple(float(v) for v in row) for row in rotation),  # type: ignore[arg-type]
        (float(matrix[0, 3]), float(matrix[1, 3]), float(matrix[2, 3])),
    )


def refine_poses(
    clouds: Sequence[Sequence[Point]],
    poses: Sequence[Rigid],
    *,
    backend: str = AUTO_BACKEND,
    max_frames: int = MAX_FRAMES,
    threads: int = THREADS,
    on_progress: Progress = None,
    pieces: Sequence[int] | None = None,
) -> tuple[tuple[Rigid, ...], JointRefinement]:
    """Refine every pose together, and return the refined poses only if held-out pairs agree.

    ``clouds`` are the registration clouds, one per frame, in each frame's own
    coordinates; ``poses`` carry them into the common frame, frame 0's held.
    ``pieces``, for a capture joined from pieces, names the piece each frame
    belongs to: neighbour pairs stay inside a piece, and frames of two pieces
    that overlap are revisits wherever they sit in the list, so the seams are
    what the revisits tighten. Past ``max_frames`` the solve takes keyframes
    (see the module docstring): chosen within each piece, each piece's last frame
    among them, and a frame between two is moved only by its own piece's, so no
    correction crosses a seam. ``None`` - every capture that is one sweep - is
    exactly the refinement it always was.
    Returns the poses - refined, or the ones given - and the record of what
    was done. Nothing is refined, and the record says why, on the pure-python
    backend, without numpy and scipy, when no two frames at least
    MIN_REVISIT_GAP apart overlap, or when fewer than MIN_HELD_OUT revisit
    pairs could be withheld to judge the result.
    """

    def report(message: str) -> None:
        if on_progress is not None:
            on_progress(message)

    count = len(clouds)
    given = tuple(poses)
    if len(given) != count:
        raise ValueError(f"{count} clouds and {len(given)} poses")
    if pieces is not None and len(pieces) != count:
        raise ValueError(f"{count} clouds and {len(pieces)} piece numbers")
    unavailable, resolved = refinement_unavailable(backend)
    if unavailable is not None:
        report(f"joint refinement not run: {unavailable}")
        return given, skipped(unavailable, count, backend=resolved)
    if count <= MIN_REVISIT_GAP and (pieces is None or len(set(pieces)) < 2):
        reason = (
            f"the sweep has {count} frames and a revisit pairs frames at least "
            f"{MIN_REVISIT_GAP} apart, so there is nothing to correct drift with"
        )
        report(f"joint refinement not run: {reason}")
        return given, skipped(reason, count, backend=resolved)

    import numpy as np

    began = time.monotonic()
    stride = max(1, math.ceil(count / max(1, max_frames)))
    keyframes = _keyframes(count, stride, pieces)
    matrices = [_matrix(pose) for pose in given]
    every = f"every {_ordinal(stride)}" + (
        " of each piece and the last of each" if pieces is not None else ""
    )
    report(
        f"joint refinement: {len(keyframes)} of {count} frames"
        + (f" ({every})" if stride > 1 else "")
        + f", {threads} thread(s)"
    )
    frames = [_frame(clouds[index]) for index in keyframes]
    start = [matrices[index] for index in keyframes]
    groups = None if pieces is None else [pieces[index] for index in keyframes]
    # A capture that is one sweep is one piece, whole.
    solved_pieces = 1 if groups is None else len(set(groups))

    def revisits_under(placed: list[Any]) -> list[tuple[int, int]]:
        # One sweep asks exactly what it always asked; pieces add their groups.
        return _revisits(frames, placed) if groups is None else _revisits(frames, placed, groups)

    neighbours = _neighbour_pairs(len(frames), groups)
    revisits = revisits_under(start)
    held = revisits[::HOLD_OUT_EVERY]
    withheld = set(held)
    fitted = [pair for pair in revisits if pair not in withheld]

    def partial(reason: str, **extra: Any) -> tuple[tuple[Rigid, ...], JointRefinement]:
        report(f"joint refinement not adopted: {reason}")
        return given, JointRefinement(
            adopted=False,
            ran=bool(extra.pop("ran", False)),
            reason=reason,
            frames=count,
            solved_frames=len(keyframes),
            stride=stride,
            keyframes=len(keyframes),
            pieces_with_keyframes=solved_pieces,
            neighbour_pairs=len(neighbours),
            revisit_pairs=len(fitted),
            held_out_pairs=len(held),
            backend=resolved,
            **extra,
        )

    if not revisits:
        reason = (
            f"no two frames at least {MIN_REVISIT_GAP} apart overlap under the poses it was "
            "given, so there is no revisit to correct drift with and none to judge a "
            "correction by"
        )
        report(f"joint refinement not run: {reason}")
        return given, skipped(reason, count, backend=resolved)
    if len(held) < MIN_HELD_OUT:
        reason = (
            f"only {len(revisits)} revisit pairs were found, so only {len(held)} could be "
            f"withheld to judge the result and at least {MIN_HELD_OUT} are needed"
        )
        report(f"joint refinement not run: {reason}")
        return given, skipped(reason, count, backend=resolved)

    report(
        f"  {len(neighbours)} neighbour pairs, {len(revisits)} revisit pairs, "
        f"{len(held)} of them withheld to judge the result"
    )
    before, matched_before = _held_out(frames, start, held)
    workers = max(1, int(threads))
    pool = ThreadPoolExecutor(max_workers=workers) if workers > 1 else None
    refined = start
    history: list[_Iteration] = []
    again: list[int] = []
    moved: list[float] = []
    chosen = fitted
    try:
        for number in range(1, PASSES + 1):
            if number > 1:
                # Chosen again from where the last pass left the frames, and
                # never a withheld pair: those judge the result and nothing else.
                chosen = [pair for pair in revisits_under(refined) if pair not in withheld]
                again.append(len(chosen))
                report(f"  revisits chosen again from pass {number - 1}: {len(chosen)}")
            before_pass = refined
            refined, steps = _solve(
                frames,
                refined,
                neighbours + chosen,
                PASS_ONE_GATES_MM if number == 1 else LATER_PASS_GATES_MM,
                pool,
                report,
                str(number),
            )
            history += steps
            moved.append(
                float(
                    np.median(
                        [
                            _displacement(frame.points, now, then)
                            for frame, now, then in zip(frames, refined, before_pass, strict=True)
                        ]
                    )
                )
            )
            report(f"  pass {number} moved the frames by {moved[-1]:.3f} mm (median)")
    except (_SolveFailed, np.linalg.LinAlgError, RuntimeError, ValueError) as exc:
        return partial(
            f"the joint solve could not be carried through ({exc})",
            ran=True,
            held_out_before_mm=before,
            held_out_matched_before=matched_before,
        )
    finally:
        if pool is not None:
            pool.shutdown()
    after, matched_after = _held_out(frames, refined, held)
    window = history[-CONVERGENCE_WINDOW:]
    largest = max(step.largest_update_mm for step in window)
    converged = largest <= CONVERGED_UPDATE_MM
    improved = after is not None and (before is None or after < before)
    outcome: dict[str, Any] = {
        "ran": True,
        "reselected_revisit_pairs": tuple(again),
        "passes": PASSES,
        "pass_changes_mm": tuple(moved),
        "held_out_before_mm": before,
        "held_out_after_mm": after,
        "held_out_matched_before": matched_before,
        "held_out_matched_after": matched_after,
        "weighted_rms_mm": history[-1].weighted_rms_mm,
        "iterations": len(history),
        "largest_update_mm": largest,
        "converged": converged,
    }
    seconds = time.monotonic() - began
    if not converged:
        return partial(
            f"the solve had not settled: a frame still moved {largest:.2f} mm in its last "
            f"{CONVERGENCE_WINDOW} iterations, more than the {CONVERGED_UPDATE_MM:g} mm allowed",
            **outcome,
        )
    if not improved:
        return partial(
            "the withheld revisit pairs agreed no better under the refined poses "
            f"({_mm(before, 3)} -> {_mm(after, 3)})",
            **outcome,
        )
    placed = refined if stride == 1 else _between(matrices, keyframes, refined, pieces)
    changes = np.array(
        [
            _displacement(np.asarray(clouds[i], dtype=np.float64).reshape(-1, 3), placed[i], m)
            for i, m in enumerate(matrices)
        ]
    )
    record = JointRefinement(
        adopted=True,
        reason=(
            f"the withheld revisit pairs agreed better under the refined poses "
            f"({_mm(before, 3)} -> {_mm(after, 3)}) and the solve settled"
        ),
        frames=count,
        solved_frames=len(keyframes),
        stride=stride,
        keyframes=len(keyframes),
        pieces_with_keyframes=solved_pieces,
        neighbour_pairs=len(neighbours),
        revisit_pairs=len(fitted),
        held_out_pairs=len(held),
        change_median_mm=float(np.median(changes)),
        change_max_mm=float(np.max(changes)),
        backend=resolved,
        **outcome,
    )
    report(
        f"joint refinement adopted in {seconds:.0f} s: withheld pairs {_mm(before, 3)} -> "
        f"{_mm(after, 3)}; frames moved {_mm(record.change_median_mm)} (median), "
        f"{_mm(record.change_max_mm)} at most"
    )
    # A pose the solve did not move - frame 0, held - goes back as it came.
    return (
        tuple(
            given[i] if np.array_equal(m, matrices[i]) else _rigid(m) for i, m in enumerate(placed)
        ),
        record,
    )
