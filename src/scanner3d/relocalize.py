"""Where a repositioned scanner is, decided from geometry rather than hope.

Why this exists
---------------
A capture is a chain: every frame is placed by aligning it against the one
before it, and that works precisely because two consecutive frames of a slowly
turning object are nearly the same picture. Picking the object up and putting it
down the other way round breaks that assumption completely. The next frame is
not a small step from the last one, it is a different view of the same surface
from somewhere else entirely, and adjacent ICP handed that pair does not report
a failure - it reports a confident, small residual for a transform that is
nonsense, because it optimised agreement between whatever points happened to
land near each other.

So the reposition has to be treated as what it is: a GLOBAL search for where the
new frames sit relative to the model already accepted, followed by a decision
about whether the answer found is believable. That decision is this module.

What "believable" is allowed to mean
------------------------------------
Not "the best candidate". A best candidate exists for every input, including
inputs with no overlap at all, and turning "best" into "known" is exactly the
mistake that produces a scan with two halves joined at a plausible-looking angle
that is simply wrong.

Every gate here is a named threshold with a recorded measurement beside it, and
every one of them has to pass:

- the tentative frames chained to each other locally, so the segment being
  placed is a small surface rather than one noisy view;
- the COARSE search separated its best orientation from the runner-up, so the
  shape being placed admits one placement rather than several. This one is
  decided before any refinement and cannot be argued out of afterwards: see
  below. (Since 2026-09-28, where the feature search ranks, the rival is judged
  where it ENDS - see "Where the placements come from" - so a refinement can
  show two starts to be one placement, and never two placements to be one);
- ICP converged, rather than merely finishing its iteration budget;
- the residual sits within a multiple of the measured per-point noise floor
  this repository already uses to express every other alignment threshold;
- enough of the segment found a partner (matched) and enough of it survived the
  trim (used), because a tiny residual over three points is not evidence;
- the segment genuinely overlaps the old model, measured as a fraction rather
  than assumed from the residual;
- the runner-up candidate is either the SAME answer or clearly worse, so a
  symmetric object - which offers several equally good placements - refuses
  instead of picking one;
- every individual tentative frame agrees, not just their union, because a
  union score can be carried by one flattering corner while the rest of the
  segment sits nowhere near the model;
- and, where the feature search ranked (since 2026-09-28), the refinement's
  winner is the placement the search ranked first, and that placement puts no
  more than :data:`MAX_CONTRADICTED` of the held frames where the model's own
  cameras saw straight through to something behind.

A refusal is not a failure of this module. It is the answer, and the operator
can act on it: move back into the overlap, pause and reposition again, or stop.

Why an ambiguous coarse search ends the decision
------------------------------------------------
:func:`~scanner3d.multiview.coarse_align` reports ``unambiguous=False`` when its
best orientation is not clearly better than a genuinely different one. That is a
statement about the SHAPE - this segment sits several ways on this model and the
geometry does not say which - and refining is not an answer to it. Refinement
takes one starting point and slides it downhill; handed a shape with several
minima it returns whichever one it started nearest, at a residual that looks
exactly like the residual of a placement that was never in doubt.

This module used to record that as a limitation beside an accepted bridge and
let the refined runner-up margin speak for the decision. It cost a real scan: on
2026-08-28 a bridge was accepted at residual 0.515 with a 1.50x refined margin
whose own record said ``coarse_unambiguous: false``, and the placement it chose
was wrong - a different refined candidate covered MORE of the model (0.598
against 0.483). A margin measured between two candidates that both descend from
an ambiguous ranking cannot distinguish them; it only says the optimiser
stopped in different places.

So an ambiguous coarse search is a refusal, before and regardless of every
number measured after it. The candidates are still refined and still recorded,
because a refusal a reader cannot inspect is not evidence - but no bridge comes
out of one, and the operator is told what would fix it: show the scanner a part
of the object that does not look like the rest of it.

Where the placements come from: a view that shows only part of the model
--------------------------------------------------------------------------
Until 2026-09-28 every placement this module considered came from
:func:`~scanner3d.multiview.coarse_align`: the two clouds' principal frames and
centroids, the 24 octahedral turns of them, ranked by a truncated mean distance
on decimated clouds. That is right when the object was picked up and put down
WHOLE, so the held frames show roughly the shape the model does. It is wrong
for scanning in pieces - the owner's workflow since 2026-09-24: turn the part,
scan the new side "plus some overlap" - because a view of a new side has a
centroid and axes that have nothing to do with the model's. Every candidate
then starts tens of millimetres from any placement, all of them score alike, and
the ambiguity gate refuses - correctly, since none of the candidates it was
offered is the placement.

Capture ``20260928-150210`` is what that cost: 109 frames tracked, Pause, the
printed target turned about 90 degrees, Resume. All twelve searches of two
Resumes were refused, eleven of them for coarse ambiguity at 1.00x to 1.13x
against the 1.15 margin. Replayed offline, the second Resume's first two
searches place the held frames with nothing else within twelve times their
misfit, and agree to 0.24 degrees and 1.2 mm - it would have published three
seconds after the operator pressed Resume.

So on the scipy backend, given the model as
:func:`scanner3d.feature_search.view_cloud` builds it, placements come from
LOCAL SHAPE as well: FPFH descriptors matched between the held frames and the
model, RANSAC over three-correspondence samples, and every hypothesis settled
into its own basin and scored beside the best
:data:`PRINCIPAL_CANDIDATES_SETTLED` principal-frame orientations, which still
cover the object picked up whole. :mod:`scanner3d.feature_search` has the method.
What did not change is everything that DECIDES:

- The ambiguity decision keeps its meaning and its margin: the best placement
  against the best GENUINELY DIFFERENT one - one that ends, once refined where
  it was refined, beyond :func:`same_placement`'s tolerance, the same test two
  searches are held to - by :data:`~scanner3d.multiview.AMBIGUITY_MARGIN`. What
  it is measured on is the search's own score, the MISFIT: each held point's
  squared distance to the scanned surface, capped at the overlap tolerance
  squared (MSAC), lower better, exactly as the coarse score's margin always
  read. A start that settles only part of the way and then refines onto the
  leader is the leader spelled twice, not a rival.
- The refinement is the same ICP from the same kind of start, and every gate
  after it is unchanged: convergence, residual, matched and used fractions,
  overlap, the refined runner-up margin, every held frame agreeing. So is the
  two-search confirmation a capture publishes under.

Two gates were ADDED, both measured into existence:

- **The search's leader has to win the refinement.** The search ranks by how
  the whole segment lands; the refinement's winner is the smallest trimmed
  residual. Where they disagree there is no single answer - and the
  2026-08-28 bridge above was exactly a smaller residual over a placement that
  covered less.
- **Nothing the scan already looked through.** A placement that puts more
  than :data:`MAX_CONTRADICTED` of the held frames where a majority of the
  model's own cameras saw a surface BEHIND them is refused. On a real scan in
  pieces the true placement leaves the new side uncovered - the model never
  saw it - and on an object nearly the same turned half round, the wrong
  placement lays the new side onto the old one and wins every surface measure
  there is: measured on a synthetic target turned 90 degrees, misfit 1.19
  against the truth's 1.48, refined residual 0.29 against 0.54, and without
  this gate two searches in a row accepted and agreed on the half turn - a
  confirmed join, upside down. It put 2.7-4.7% of the held frames in observed
  free space; the truth 0.0%, and every placement the real captures confirmed
  at most 0.9%. The misfit charges such points too, so a contradicted
  placement loses the ranking to an uncontradicted one - but only to one the
  search FOUND, which on that object it did not.

Below about 60% overlap the refinement - unchanged - is what limits how close a
placement lands: on the synthetic tall object at 50% overlap it settles about a
degree from the truth even when started ON it (about a millimetre at the object,
3 mm at the camera, where the same-placement tolerance is measured), and two
searches then confirm that. Not relaxed, not hidden: recorded in
``docs/tracking-loss.md``.

On the pure-python backend a search already takes about five seconds, past the
age at which a capture trusts an answer, so the feature search is not added
there: the principal frames alone are ranked, exactly as before, and the record
says why (``search.feature_search_skipped_because``).

What this does NOT do
---------------------
It does not establish that the reposition is correct, only that the evidence
listed above cleared thresholds chosen conservatively. A repeated, self-similar
surface can satisfy all of them at the wrong placement; that is why the accepted
evidence is written down rather than reduced to a boolean, and why the
reconstruction that later consumes it states the limitation.

It does not RUN the local chaining. The caller owns the tentative segment's own
adjacent alignment - that is ordinary capture work - but it does not get to
decide whether a link is good enough: :func:`judge_local_edge` applies the same
named gates to each adjacent fit before the frame is allowed into the segment,
so a segment that never chained to itself cannot be rescued by a flattering
global match. It cannot tell a FALSE link that cleared those gates from a true
one, except by what follows from it: on 20260928-150210's first Resume a link
accepted at residual 2.57 against the 2.60 gate joined two groups of frames that
each place cleanly on the model 17 degrees apart, and every search holding both
was refused by the per-frame gate - the right answer, and until 2026-09-28 the
end of that Resume, whose eight searches ran out before the held frames slid
past it. Since then a capture that is refused that way cuts the held chain at
its most strained link (:func:`frames_disagree`, :func:`weakest_link`,
:data:`CUT_RULE`) and searches on with the frames after it.

It knows nothing about turntables. A reposition is exactly the case where an
estimated spindle from before the pause stopped describing the object, so no
axis is assumed and no candidate is seeded at the identity.
"""

from __future__ import annotations

import contextvars
import math
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field
from typing import Final, Protocol

from scanner3d.compute import PYTHON_BACKEND, select_backend
from scanner3d.errors import DoctorStatus, ScannerError
from scanner3d.feature_search import (
    FeatureCloud,
    Placement,
    batch_pool,
    unavailable_reason,
    view_cloud,
)
from scanner3d.feature_search import parameters as feature_search_parameters
from scanner3d.feature_search import search as feature_search
from scanner3d.geometry import Point, Rigid
from scanner3d.icp_plane import (
    IcpPlaneResult,
    PreparedPointToPlane,
    icp_point_to_plane,
    prepare_point_to_plane,
)
from scanner3d.multiview import (
    AMBIGUITY_MARGIN,
    CoarseAlignment,
    OverlapGrid,
    coarse_align,
    overlap_fraction,
    score_placements,
)
from scanner3d.pipeline import NOISE_FLOOR

#: 2 since 2026-09-28: a record carries the placement ``search`` that ranked
#: its candidates, and each candidate the misfit it was ranked by. Nothing
#: version 1 recorded changed meaning.
SCHEMA_VERSION: Final = 2

#: Fewest tentative frames a relocalization may be decided from.
#:
#: Three, not one. One frame is a single view whose noise is indistinguishable
#: from its geometry at this scale, and a global search over it will find
#: somewhere plausible to put it on almost any model. Three chained frames are a
#: small local surface patch, and a patch has an orientation a single view does
#: not.
MIN_TENTATIVE_FRAMES: Final = 3

#: Most tentative frames held in memory before the buffer starts sliding.
#:
#: A resume that never relocalizes must not grow without limit, and this is the
#: frame half of that bound. Past it the oldest tentative frame is dropped, so
#: the segment keeps describing where the scanner is NOW rather than where it
#: was when the operator first pressed Resume.
MAX_TENTATIVE_FRAMES: Final = 12

#: Ceiling on the raw bytes held for an unaccepted segment. One frame of this
#: scanner's depth mode is 512000 bytes, so this is roughly twenty-four of them
#: - comfortably above :data:`MAX_TENTATIVE_FRAMES` at that size, and a hard
#: stop for any future mode whose frames are larger than assumed here.
MAX_TENTATIVE_BYTES: Final = 24 * 1024 * 1024

#: How long a resume used to be allowed to keep collecting before it gave up.
#:
#: NOT APPLIED since 2026-09-28. It bounded an operator's Resume, the way it
#: bounded the automatic recovery after a tracking loss until 2026-09-24; the
#: owner asked for the recovery to keep looking until it finds the object or
#: they press Stop, and on 2026-09-28 for a Resume to do the same - ending only
#: when a placement is published, the operator pauses again, or the capture
#: ends. Both now bound their searching by a duty cycle and by each answer's age
#: instead (``scanner3d.gui.RECOVERY_*``, recorded in every segment either
#: publishes, which also names this constant as not applied). Kept, and kept in
#: :func:`thresholds`, so a record written under the old budget can still be
#: read against it. No gate moved.
MAX_TENTATIVE_SECONDS: Final = 180.0

#: Relocalization attempts one resume used to be allowed. NOT APPLIED since
#: 2026-09-28, for the reason above - and with it went the one extra search a
#: Resume was allowed past it, only to confirm an acceptance found on its last
#: attempt, which existed only because of this ceiling. Kept for the same
#: reason as :data:`MAX_TENTATIVE_SECONDS`.
MAX_ATTEMPTS: Final = 8

#: Points in the bounded reference built from the accepted model. Chosen so a
#: coarse ranking and a handful of refinements stay within a second or two on
#: this host; the reference is a ranking and scoring surface, not the model.
REFERENCE_POINTS: Final = 4000

#: Points in the tentative segment's union cloud, for the same reason.
SEGMENT_POINTS: Final = 1500

#: Coarse candidates carried through to ICP refinement. The coarse stage ranks
#: twenty-five orientations; refining all of them buys nothing, because a
#: candidate ranked below this by the coarse score has never won after refining
#: on any synthetic or real case measured here, and refinement is the expensive
#: half.
CANDIDATES_REFINED: Final = 5

#: Residual ceiling, as a multiple of :data:`~scanner3d.pipeline.NOISE_FLOOR`.
#: The same vocabulary the travel guidance and the drift thresholds use, so a
#: number here is comparable with the numbers elsewhere rather than being a new
#: scale invented for this decision.
RESIDUAL_MULTIPLE: Final = 4.0

#: Distance within which a segment point counts as overlapping the reference,
#: as a multiple of the noise floor.
OVERLAP_TOLERANCE_MULTIPLE: Final = 3.0

#: Fraction of the tentative segment that must land on the old model.
#: Deliberately well above zero: the whole point of asking the operator to move
#: back into the overlap is that a bridge with no shared surface has nothing to
#: be decided from.
MIN_OVERLAP: Final = 0.35

#: The same fraction, required of EVERY tentative frame individually.
#: Lower than :data:`MIN_OVERLAP`, because a frame at the leading edge of the
#: segment legitimately sees less of the old surface than the union does - but
#: not zero, which is what "one corner carried the whole score" looks like.
MIN_FRAME_OVERLAP: Final = 0.20

#: Share of segment points that must find a partner inside the ICP gate.
MIN_MATCHED_FRACTION: Final = 0.55

#: Share of segment points the final solve must actually have used.
MIN_USED_FRACTION: Final = 0.40

#: How much worse a genuinely different runner-up must be before the winner
#: counts as clearly best. A ratio of residuals, so it carries no unit.
RUNNER_UP_MARGIN: Final = 1.25

#: Residual ceiling for ONE adjacent link inside the tentative segment, as a
#: multiple of :data:`~scanner3d.pipeline.NOISE_FLOOR`.
#:
#: Separate constants from the global gates above, and the same numbers, on
#: purpose. A tentative link is ordinary adjacent alignment - two frames a small
#: step apart - so it is judged in the same vocabulary as every other alignment
#: threshold in this repository; but it is a DIFFERENT decision from "where does
#: this segment sit in the model", and a future measurement that moves one of
#: them should not silently move the other.
LOCAL_RESIDUAL_MULTIPLE: Final = 4.0

#: Share of a tentative frame that must find a partner in the frame before it.
LOCAL_MIN_MATCHED_FRACTION: Final = 0.55

#: Share of it the final local solve must actually have used.
LOCAL_MIN_USED_FRACTION: Final = 0.40

#: When two refined candidates count as the SAME answer rather than rivals.
#: Two coarse seeds routinely fall into one minimum, and calling that pair
#: "ambiguous" would refuse every well-determined reposition there is.
SAME_POSE_DEGREES: Final = 3.0
SAME_POSE_DISTANCE_MULTIPLE: Final = 3.0

#: Principal-frame orientations, best coarse score first, that the placement
#: search settles and scores beside its own feature hypotheses (since
#: 2026-09-28). They are what finds a placement when the held frames show the
#: whole object picked up and put down again, the case the principal frames
#: were built for; four covers the principal candidate and its nearest flips,
#: which is where every accepted placement of that kind has come from.
PRINCIPAL_CANDIDATES_SETTLED: Final = 4

#: Most of the held frames the accepted placement may put where the model's own
#: cameras saw through to something behind (a majority of the views that looked
#: that way, :meth:`scanner3d.feature_search.FreeSpace.contradicted`), when the
#: feature search ran. Since 2026-09-28.
#:
#: The misfit already charges such points heavily, so a contradicted placement
#: loses the ranking to an uncontradicted one - but only to one the search
#: FOUND. On the synthetic target (nearly the same turned half round) seen from
#: its new side, the true placement had 3-6 supporting correspondences out of
#: about 400 and was never proposed; the half-turned one led, accepted and
#: confirmed on every search, with 3.5% of the segment contradicted. Measured on
#: the real captures, every placement that confirmed or matched a published
#: bridge had at most 0.9% (most 0.0%), and a model's own frames against its
#: other views median 0.0%; wrong placements 1.3-7.7%.
MAX_CONTRADICTED: Final = 0.02

#: The two ways a search can rank placements, as the record names them.
FEATURE_METHOD: Final = "local features and principal frames, settled, ranked by misfit"
PRINCIPAL_METHOD: Final = "principal frames only, ranked by the coarse truncated-mean score"


class RelocalizationNotAllowed(ScannerError):
    """A relocalization was requested this module refuses to attempt."""

    status = DoctorStatus.UNSUPPORTED_MODE


#: Iterations the refinement's point-to-plane ICP may take before a fit that
#: is still moving is reported as not converged: the ICP's own default.
REFINE_MAX_ITERATIONS: Final = 50


def thresholds() -> dict[str, object]:
    """Every named gate, as data, for the record a decision is written into.

    A record that says "accepted" and nothing else cannot be re-judged later
    against a threshold that has since moved. This is what makes the accepted
    evidence interpretable by a reader who was not here.
    """
    return {
        "schema_version": SCHEMA_VERSION,
        "noise_floor": NOISE_FLOOR,
        "min_tentative_frames": MIN_TENTATIVE_FRAMES,
        "max_tentative_frames": MAX_TENTATIVE_FRAMES,
        "max_tentative_bytes": MAX_TENTATIVE_BYTES,
        "max_tentative_seconds": MAX_TENTATIVE_SECONDS,
        "max_attempts": MAX_ATTEMPTS,
        "reference_points": REFERENCE_POINTS,
        "segment_points": SEGMENT_POINTS,
        "candidates_refined": CANDIDATES_REFINED,
        # Owned by :mod:`~scanner3d.multiview` and enforced here, so it is
        # recorded here: a reader re-judging an accepted bridge has to be able
        # to see which coarse margin it was required to clear, and that number
        # lives in another module's constant where this record cannot reach it.
        "coarse_ambiguity_margin": AMBIGUITY_MARGIN,
        "residual_multiple": RESIDUAL_MULTIPLE,
        "max_residual": RESIDUAL_MULTIPLE * NOISE_FLOOR,
        "overlap_tolerance_multiple": OVERLAP_TOLERANCE_MULTIPLE,
        "overlap_tolerance": OVERLAP_TOLERANCE_MULTIPLE * NOISE_FLOOR,
        "min_overlap": MIN_OVERLAP,
        "min_frame_overlap": MIN_FRAME_OVERLAP,
        "min_matched_fraction": MIN_MATCHED_FRACTION,
        "min_used_fraction": MIN_USED_FRACTION,
        "runner_up_margin": RUNNER_UP_MARGIN,
        "same_pose_degrees": SAME_POSE_DEGREES,
        "same_pose_distance": SAME_POSE_DISTANCE_MULTIPLE * NOISE_FLOOR,
        "local_chain": local_chain_gates(),
        # Since 2026-09-28. What the coarse ambiguity margin above is applied
        # to depends on which search ran, and the record's ``search`` block
        # says which: the settled MISFIT when the feature search ran, the
        # coarse truncated-mean score when only the principal frames were
        # ranked - both lower-is-better, the margin the rival's over the best's.
        "principal_candidates_settled": PRINCIPAL_CANDIDATES_SETTLED,
        "search_leader_must_win_refinement": True,
        "max_contradicted": MAX_CONTRADICTED,
        "feature_search": feature_search_parameters(),
    }


def local_chain_gates() -> dict[str, object]:
    """The gates one adjacent link inside the tentative segment has to clear.

    Named separately from :func:`thresholds` as well as embedded in it, because
    the durable record writes an edge's MEASUREMENTS beside the gate it was
    judged against, and a reader comparing the two should not have to know which
    subset of the global thresholds applied to a local link.
    """
    return {
        "schema_version": SCHEMA_VERSION,
        "noise_floor": NOISE_FLOOR,
        "local_residual_multiple": LOCAL_RESIDUAL_MULTIPLE,
        "local_max_residual": LOCAL_RESIDUAL_MULTIPLE * NOISE_FLOOR,
        "local_min_matched_fraction": LOCAL_MIN_MATCHED_FRACTION,
        "local_min_used_fraction": LOCAL_MIN_USED_FRACTION,
    }


def _json_number(value: float) -> float | None:
    """``value``, or ``None`` where JSON has no word for it.

    Every number here ends up inside a durable bridge record written with
    ``allow_nan=False``, because ``Infinity`` is what Python's encoder emits and
    is not JSON - a consumer outside Python refuses it, and the record would be
    unreadable exactly where it mattered most. ``None`` is also the honest word
    rather than a substitution: the one field that genuinely reaches infinity is
    the runner-up margin when there was no runner-up, and "not measurable" is
    what that means. The same convention
    :attr:`~scanner3d.pipeline.SweepReconstruction.improvement_factor` already
    uses.
    """
    return value if math.isfinite(value) else None


def _rigid_finite(transform: Rigid) -> bool:
    """Whether every component of a transform is a real number.

    One expression, used by both the candidate evidence and the local links, so
    "finite" cannot come to mean two different things in one module.
    """
    if not all(math.isfinite(value) for value in transform.translation):
        return False
    return all(math.isfinite(value) for row in transform.rotation for value in row)


#: What a caller is told when a decision refused, and why it is a tuple of
#: strings rather than an enum: each refusal carries the MEASUREMENT that failed
#: its gate, and the measurement is the part an operator can act on.
Refusals = tuple[str, ...]


@dataclass(frozen=True, slots=True)
class CandidateEvidence:
    """One coarse orientation, refined, and every number it was judged on."""

    #: The transform carrying SEGMENT-LOCAL coordinates into the accepted
    #: model's frame, after refinement.
    transform: Rigid
    origin: str
    coarse_score: float
    coarse_matched: int
    rmse: float
    converged: bool
    iterations: int
    matched_fraction: float
    used_fraction: float
    overlap: float
    resolved_backend: str
    #: What the placement search measured of this candidate's settled start,
    #: when the feature search ran (see :mod:`scanner3d.feature_search`): the
    #: misfit it was ranked by, lower better, and the share of the held frames
    #: it put on the scanned surface. ``None`` when only the principal frames
    #: were ranked. ``coarse_score`` is then still the principal-frame
    #: ranking's own score of the same start, so every record carries one
    #: quantity measured the same way.
    search_misfit: float | None = None
    search_coverage: float | None = None

    @property
    def finite(self) -> bool:
        """Whether every number here, and the transform, is a real quantity."""
        if not all(
            math.isfinite(value)
            for value in (self.rmse, self.matched_fraction, self.used_fraction, self.overlap)
        ):
            return False
        return _rigid_finite(self.transform)

    def as_dict(self) -> dict[str, object]:
        return {
            "transform": self.transform.as_dict(),
            "origin": self.origin,
            # ``None`` only for a start the principal-frame score could not
            # place a single point of - which a principal-frame candidate
            # never is, since that ranking only keeps starts that matched.
            "coarse_score": _json_number(self.coarse_score),
            "coarse_matched": self.coarse_matched,
            "search_misfit": (
                None if self.search_misfit is None else _json_number(self.search_misfit)
            ),
            "search_coverage": (
                None if self.search_coverage is None else _json_number(self.search_coverage)
            ),
            "rmse": _json_number(self.rmse),
            "rmse_unit": "input coordinate units, whose physical meaning is not established",
            "converged": self.converged,
            "iterations": self.iterations,
            "matched_fraction": _json_number(self.matched_fraction),
            "used_fraction": _json_number(self.used_fraction),
            "overlap": _json_number(self.overlap),
            "resolved_backend": self.resolved_backend,
        }


@dataclass(frozen=True, slots=True)
class LocalEdge:
    """One adjacent link inside the tentative segment, and how it was judged.

    The segment is chained to ITSELF before anything global is attempted, and
    until this existed a returned ICP fit was taken as a link whatever it said:
    a solve that ran out of iterations still moving, over a handful of surviving
    correspondences, with a residual several times the noise floor, was chained
    in exactly like a good one. A global search then placed that segment, and
    the placement inherited a local chain nothing had ever looked at.

    So each link carries the same four measurements the global decision carries,
    against gates in the same vocabulary, and the accepted ones are written into
    the durable record beside the bridge. ``frame`` is the position IN THE
    SEGMENT of the newer of the two frames, which is 1 for the first link,
    because frame 0 is the anchor and has no link.
    """

    frame: int
    rmse: float
    converged: bool
    iterations: int
    matched_fraction: float
    used_fraction: float
    resolved_backend: str
    accepted: bool
    refusals: Refusals

    def as_dict(self) -> dict[str, object]:
        return {
            "frame": self.frame,
            "rmse": _json_number(self.rmse),
            "rmse_unit": "input coordinate units, whose physical meaning is not established",
            "converged": self.converged,
            "iterations": self.iterations,
            "matched_fraction": _json_number(self.matched_fraction),
            "used_fraction": _json_number(self.used_fraction),
            "resolved_backend": self.resolved_backend,
            "accepted": self.accepted,
            "refusals": list(self.refusals),
        }


class LocalFit(Protocol):
    """What one adjacent tentative alignment has to be able to report.

    A structural type rather than :class:`~scanner3d.icp_plane.IcpPlaneResult`
    itself, because this judgement reads six numbers and a transform and cares
    about nothing else - and because a test that has to construct a whole ICP
    result to ask "is a residual of 99 refused" is testing ICP's ability to fail
    on demand instead of testing the gate. ``IcpPlaneResult`` satisfies it.
    """

    @property
    def transform(self) -> Rigid: ...
    @property
    def rmse(self) -> float: ...
    @property
    def converged(self) -> bool: ...
    @property
    def iterations(self) -> int: ...
    @property
    def matched_fraction(self) -> float: ...
    @property
    def used_fraction(self) -> float: ...
    @property
    def resolved_backend(self) -> str: ...


def judge_local_edge(fit: LocalFit, *, frame: int) -> LocalEdge:
    """Decide whether one adjacent tentative fit is a link worth chaining.

    Never raises: an unusable fit is an ordinary outcome of pointing a scanner
    somewhere while the object is being moved, and the caller is inside a
    capture that must not end over it.

    Finiteness first, and of the TRANSFORM as well as the numbers. A solve that
    produced a NaN rotation reports a NaN residual on some backends and a
    perfectly ordinary-looking one on others; a chain built from it is not
    slightly wrong, it is meaningless, and every gate below would be comparing
    against a quantity that is not one.
    """
    finite = all(
        math.isfinite(value) for value in (fit.rmse, fit.matched_fraction, fit.used_fraction)
    ) and _rigid_finite(fit.transform)
    refusals: list[str] = []
    if not finite:
        refusals.append(
            "the local alignment of this frame against the one before it did not produce "
            "finite numbers, so there is no link here to measure."
        )
    else:
        if not fit.converged:
            refusals.append(
                f"the local alignment used all {fit.iterations} of its iterations and was "
                "still moving, so this frame never settled against the one before it."
            )
        if fit.rmse > LOCAL_RESIDUAL_MULTIPLE * NOISE_FLOOR:
            refusals.append(
                f"the local residual {fit.rmse:.3f} is over the "
                f"{LOCAL_RESIDUAL_MULTIPLE * NOISE_FLOOR:.3f} gate "
                f"({LOCAL_RESIDUAL_MULTIPLE:g}x the {NOISE_FLOOR} noise floor)."
            )
        if fit.matched_fraction < LOCAL_MIN_MATCHED_FRACTION:
            refusals.append(
                f"only {fit.matched_fraction:.2f} of this frame found a partner in the one "
                f"before it, under the {LOCAL_MIN_MATCHED_FRACTION} gate."
            )
        if fit.used_fraction < LOCAL_MIN_USED_FRACTION:
            refusals.append(
                f"only {fit.used_fraction:.2f} of this frame survived the trim into the local "
                f"solve, under the {LOCAL_MIN_USED_FRACTION} gate."
            )
    return LocalEdge(
        frame=frame,
        rmse=fit.rmse,
        converged=fit.converged,
        iterations=fit.iterations,
        matched_fraction=fit.matched_fraction,
        used_fraction=fit.used_fraction,
        resolved_backend=fit.resolved_backend,
        accepted=not refusals,
        refusals=tuple(refusals),
    )


def link_strain(edge: LocalEdge) -> float:
    """How close one judged local link came to failing its own gates: 1.0 is AT a gate.

    The largest of three ratios, each read the way its gate reads: the residual
    over :data:`LOCAL_RESIDUAL_MULTIPLE` noise floors, the matched-fraction
    gate over the matched fraction, and the used-fraction gate over the used
    fraction. Anything held cleared all three, so a held link's strain is at
    most 1.0; a measurement that is not a number is infinite strain.
    """
    values = (edge.rmse, edge.matched_fraction, edge.used_fraction)
    if not all(math.isfinite(value) for value in values) or min(values[1:]) <= 0.0:
        return math.inf
    return max(
        edge.rmse / (LOCAL_RESIDUAL_MULTIPLE * NOISE_FLOOR),
        LOCAL_MIN_MATCHED_FRACTION / edge.matched_fraction,
        LOCAL_MIN_USED_FRACTION / edge.used_fraction,
    )


def weakest_link(edges: Sequence[LocalEdge | None]) -> int | None:
    """Where to cut a held chain whose frames disagree: the most strained link.

    ``edges`` is parallel to the held frames - ``edges[i]`` the link INTO frame
    ``i``, ``None`` for the anchor, which has none. Returns the position of the
    frame that link leads into, so the frames from there on are the ones kept;
    ``None`` when there is no link to cut. Ties go to the NEWEST link: what is
    kept is what comes after the cut, and the scanner is where the newest
    frames are.

    Why the weakest link, and not "the frames that place together under the
    refined candidate". Held frames are related to each other by nothing but
    these links, so frames that disagree about where they belong mean at least
    one link is wrong - and a wrong link that cleared its gates did so at the
    edge of one. Measured on 20260928-150210's two Resumes: every held link
    whose frame then landed where its neighbours did sat at strain 0.55-0.56,
    and the four whose frames did not - into deliveries 145, 169 and 182 in
    the first Resume, 323 in the second - at 0.87-0.99; the false link from
    135 to 145 cleared the 2.60 residual gate at 2.57.
    Asking the refined candidate instead would have kept the wrong frame: under
    the placement that fitted 145 onwards, the misplaced 135 still overlapped
    the model by 0.22, above the per-frame gate, where 133 and 134 did not - so
    the frames that "placed together" were 135 onwards, and the false link
    would have stayed in the chain. And a single frame's own placement is not
    measured precisely enough to hold to the same-answer tolerance at all.
    """
    weakest: int | None = None
    most = -math.inf
    for position, edge in enumerate(edges):
        if edge is None:
            continue
        strain = link_strain(edge)
        if strain >= most:
            weakest, most = position, strain
    return weakest


def frames_disagree(result: Relocalization) -> bool:
    """Whether a refused search's held frames disagree with each other.

    Some held frame lands on the model under the refined placement and some
    other does not (:data:`MIN_FRAME_OVERLAP`): the refusal the every-frame gate
    exists for, read as a statement about the CHAIN, which is what relates the
    frames to each other. When no frame lands, the placement is wrong, not the
    chain, and this is false.
    """
    if result.accepted:
        return False
    overlaps = result.frame_overlaps
    return any(overlap < MIN_FRAME_OVERLAP for overlap in overlaps) and any(
        overlap >= MIN_FRAME_OVERLAP for overlap in overlaps
    )


#: The rule a capture restarts its held frames by when they disagree, in the
#: words written into every segment it publishes (since 2026-09-28).
CUT_RULE: Final = (
    "when a search is refused because some held frames land on the model and some do not, the "
    "held chain is cut at its most strained judged local link and only the frames after it are "
    "kept; any acceptance waiting for confirmation is withdrawn"
)


@dataclass(frozen=True, slots=True)
class Relocalization:
    """Where a tentative segment belongs, or why that was not established.

    ``accepted`` is never inferred from ``bridge`` being present and ``bridge``
    is never present without ``accepted``: the two are set together, once, at
    the end of :func:`relocalize`, so no caller can read one and act on the
    other.
    """

    accepted: bool
    #: SEGMENT-LOCAL coordinates into the accepted model's frame. ``None``
    #: whenever ``accepted`` is false, including when a best candidate existed.
    bridge: Rigid | None
    refusals: Refusals
    candidates: tuple[CandidateEvidence, ...]
    #: Overlap of each tentative frame, placed through ``bridge``, against the
    #: reference. Parallel to the clouds the caller passed in.
    frame_overlaps: tuple[float, ...]
    #: Ratio of the runner-up's residual to the winner's, for a runner-up that
    #: is a genuinely DIFFERENT placement. ``inf`` when there was no rival.
    runner_up_margin: float
    coarse_unambiguous: bool
    segment_points: int
    reference_points: int
    frames: int
    limitations: tuple[str, ...]
    #: How the placements were searched for and ranked, as data: which method
    #: ran (and, when the feature search did not, why), the misfit margin
    #: the ambiguity decision was taken on, and what the search cost. Since
    #: 2026-09-28; see :data:`FEATURE_METHOD`.
    search: Mapping[str, object] = field(default_factory=dict)

    @property
    def best(self) -> CandidateEvidence | None:
        return self.candidates[0] if self.candidates else None

    def as_dict(self) -> dict[str, object]:
        return {
            "schema_version": SCHEMA_VERSION,
            "accepted": self.accepted,
            "bridge": self.bridge.as_dict() if self.bridge is not None else None,
            "refusals": list(self.refusals),
            "candidates": [candidate.as_dict() for candidate in self.candidates],
            "frame_overlaps": [_json_number(overlap) for overlap in self.frame_overlaps],
            # ``None`` when no refined candidate was a genuinely DIFFERENT
            # placement, which is the ordinary shape of a confident acceptance
            # rather than an error. The flag beside it is what stops a reader
            # having to guess which of the two "null" means.
            "runner_up_margin": _json_number(self.runner_up_margin),
            "had_runner_up": math.isfinite(self.runner_up_margin),
            "coarse_unambiguous": self.coarse_unambiguous,
            "segment_points": self.segment_points,
            "reference_points": self.reference_points,
            "frames": self.frames,
            "thresholds": thresholds(),
            "limitations": list(self.limitations),
            "search": dict(self.search),
        }


#: Everything a relocalization cannot establish, stated once here and copied
#: into every result so a record carries it whether it accepted or refused.
LIMITATIONS: Final = (
    "A relocalization places a small segment against an accumulated model whose own poses "
    "came from chained alignment, so it inherits that chain's drift. It establishes where the "
    "segment sits relative to the model as the model stood, not where either sits in truth.",
    "The gates are conservative thresholds on overlap, residual, matched fraction and "
    "candidate margin. A repeated or self-similar surface can satisfy all of them at the "
    "wrong placement; nothing here detects that, which is why the evidence is recorded "
    "rather than reduced to a decision.",
    "The reference is a bounded, evenly spread sample of the accepted clouds, not every "
    "point of them. Overlap and residual are measured against that sample.",
)


def bounded_reference(
    clouds: Sequence[Sequence[Point]],
    poses: Sequence[Rigid],
    *,
    limit: int = REFERENCE_POINTS,
) -> tuple[Point, ...]:
    """A bounded sample of the accepted model, placed by its accepted poses.

    Spread across ALL accepted frames rather than taken from the last few, and
    that is the whole design of it. The operator repositions to reach a part of
    the object the scanner has not seen, so the surface a resumed segment
    overlaps is very often one scanned minutes earlier - and a reference built
    from the final cloud alone would refuse exactly the reposition that was
    worth making.

    Frames are sampled evenly across the sweep first and points evenly within
    the survivors second, so the result is bounded by ``limit`` however long the
    capture has run, and the cost of building it does not grow with it.
    """
    if not clouds or not poses:
        return ()
    if len(clouds) != len(poses):
        raise RelocalizationNotAllowed(
            f"{len(clouds)} accepted clouds and {len(poses)} accepted poses do not pair up; "
            "a reference cannot be placed"
        )
    if limit <= 0:
        raise RelocalizationNotAllowed(f"a reference limit must be positive, got {limit}")
    # At most one frame per handful of points asked for, so a very long capture
    # does not contribute one point per frame and call the scatter a surface.
    frame_budget = max(1, min(len(clouds), limit // 32 or 1))
    if len(clouds) <= frame_budget:
        picks = list(range(len(clouds)))
    elif frame_budget == 1:
        picks = [len(clouds) - 1]
    else:
        span = (len(clouds) - 1) / (frame_budget - 1)
        picks = sorted({round(index * span) for index in range(frame_budget)})
    per_frame = max(1, limit // len(picks))
    points: list[Point] = []
    for index in picks:
        cloud = clouds[index]
        if not cloud:
            continue
        step = max(1, len(cloud) // per_frame)
        points.extend(poses[index].apply_all(tuple(cloud)[::step][:per_frame]))
    return tuple(points[:limit])


def segment_union(
    clouds: Sequence[Sequence[Point]],
    poses: Sequence[Rigid],
    *,
    limit: int = SEGMENT_POINTS,
) -> tuple[Point, ...]:
    """The tentative segment as one cloud in its own local frame, bounded.

    Its own frame, deliberately: the segment is chained against itself and knows
    nothing yet about where it sits. The transform this module looks for is the
    one that answers that.
    """
    if len(clouds) != len(poses):
        raise RelocalizationNotAllowed(
            f"{len(clouds)} tentative clouds and {len(poses)} tentative poses do not pair up"
        )
    if limit <= 0:
        raise RelocalizationNotAllowed(f"a segment limit must be positive, got {limit}")
    per_frame = max(1, limit // max(1, len(clouds)))
    points: list[Point] = []
    for cloud, pose in zip(clouds, poses, strict=True):
        if not cloud:
            continue
        step = max(1, len(cloud) // per_frame)
        points.extend(pose.apply_all(tuple(cloud)[::step][:per_frame]))
    return tuple(points[:limit])


def same_placement(a: Rigid, b: Rigid) -> bool:
    """Whether two placements of one thing are one answer rather than two.

    Within :data:`SAME_POSE_DEGREES` of rotation and
    :data:`SAME_POSE_DISTANCE_MULTIPLE` noise floors of translation of each
    other. The decision below uses it to tell a runner-up that is the same
    minimum from a genuine rival; a capture uses it to ask whether two searches
    put the same held frames in the same place.
    """
    relative = a.inverse().compose(b)
    return (
        relative.rotation_angle <= math.radians(SAME_POSE_DEGREES)
        and relative.translation_magnitude <= SAME_POSE_DISTANCE_MULTIPLE * NOISE_FLOOR
    )


#: The name this module used before :func:`same_placement` was needed outside it.
_same_placement = same_placement


@dataclass(frozen=True, slots=True)
class PlacementAgreement:
    """How two accepted decisions placed the frames both of them held.

    ``agree`` is true only when there was at least one frame in common and
    every one of them landed within the same-placement tolerance of itself.
    The worst rotation and translation are kept beside the verdict, because a
    record that says only "agreed" cannot be re-judged against a tolerance
    that has since moved.
    """

    compared: int
    worst_degrees: float
    worst_distance: float
    agree: bool

    def as_dict(self) -> dict[str, object]:
        return {
            "frames_compared": self.compared,
            "worst_rotation_degrees": _json_number(self.worst_degrees),
            "worst_translation": _json_number(self.worst_distance),
            "translation_unit": "input coordinate units, whose physical meaning is not established",
            "tolerance_degrees": SAME_POSE_DEGREES,
            "tolerance_distance": SAME_POSE_DISTANCE_MULTIPLE * NOISE_FLOOR,
            "agree": self.agree,
        }


def placement_agreement[K](
    first: Mapping[K, Rigid], second: Mapping[K, Rigid]
) -> PlacementAgreement:
    """Whether two decisions put the frames they share in the same place.

    ``first`` and ``second`` map a frame's identity to its placement in the
    accepted model's frame - a tentative segment's bridge composed with that
    frame's own chained pose, which does not depend on which frame the segment
    happened to be anchored at when it was searched. Frames only one of them
    held are not compared; with none in common there is nothing to agree on,
    and the answer is no.

    Why this exists: a relocalization that clears every gate is not thereby
    right. On 2026-09-24 (capture 20260924-144314, replayed) four windows drawn
    from the same ten held deliveries were each ACCEPTED - residual 0.49 to
    1.01, margins 1.5x to 3.5x - and put the same frames 6.8 to 13.2 degrees
    and 4.4 to 29.9 mm apart. At most one of them can be right, and
    a search that is retried until something clears the gates will, sooner or
    later, publish one of the others. Two consecutive acceptances that agree
    are much harder to come by for a chance fit than for the object.
    """
    common = [key for key in first if key in second]
    if not common:
        return PlacementAgreement(0, math.inf, math.inf, False)
    worst_degrees = 0.0
    worst_distance = 0.0
    agree = True
    for key in common:
        relative = first[key].inverse().compose(second[key])
        worst_degrees = max(worst_degrees, math.degrees(relative.rotation_angle))
        worst_distance = max(worst_distance, relative.translation_magnitude)
        agree = agree and same_placement(first[key], second[key])
    return PlacementAgreement(len(common), worst_degrees, worst_distance, agree)


def _array_paths(backend: str) -> bool:
    """Whether a search on ``backend`` takes the array paths (since 2026-09-29).

    On the numpy and scipy backends the scoring grid, the overlap grid and -
    on scipy - the refinement run over numpy arrays: the same numbers, several
    times faster (see :mod:`scanner3d.multiview`'s and
    :meth:`scanner3d.icp_plane.PreparedPointToPlane.fit`'s notes). The
    pure-python backend keeps the original loops, as it keeps every other.
    """
    try:
        resolved = select_backend(backend).resolved
    except ScannerError:
        return False
    return resolved != PYTHON_BACKEND


def _background(
    pool: ThreadPoolExecutor | None, work: Callable[..., object], *args: object, **kwargs: object
) -> Future[object] | None:
    """``work(*args, **kwargs)`` on ``pool`` in a copy of this thread's context, or ``None``.

    The context is copied so that the work sees what it would have seen here
    - the normal estimator a capture worker may scope with
    :func:`~scanner3d.icp_plane.normal_acceleration`, for one.
    """
    if pool is None:
        return None
    # ``Context.run`` is generic over its callable's own parameters (a ParamSpec),
    # which mypy cannot match to ``*args: object``; as the plain callable it is, it can.
    run: Callable[..., object] = contextvars.copy_context().run
    return pool.submit(run, work, *args, **kwargs)


def _prepared(
    source: Sequence[Point],
    target: Sequence[Point],
    backend: str,
    iterations: int = REFINE_MAX_ITERATIONS,
) -> PreparedPointToPlane:
    """:func:`prepare_point_to_plane`, with the array path's inputs built too."""
    prepared = prepare_point_to_plane(source, target, backend=backend, max_iterations=iterations)
    if prepared.arrays_available:
        prepared.arrays()
    return prepared


class _Fitter:
    """ICP for one source and target from several starts, prepared once.

    Exactly :func:`icp_point_to_plane` per start: the preparation is that
    function's own first half and raises what it raises, and a failed
    preparation raises again - the same way - at the next start, as a fresh
    call would.

    Given the search's batch threads (:func:`~scanner3d.feature_search.batch_pool`)
    the preparation starts on one of them at once, since it depends on nothing
    the ranking decides; :meth:`prefetch` then starts every start's fit, and a
    call collects that start's own fit - the same fit, raising what it would
    have raised - in whatever order the caller asks, which is the order of the
    starts.
    """

    __slots__ = (
        "_ahead",
        "_backend",
        "_iterations",
        "_pool",
        "_prepared",
        "_preparing",
        "_source",
        "_target",
    )

    def __init__(
        self,
        source: Sequence[Point],
        target: Sequence[Point],
        backend: str,
        pool: ThreadPoolExecutor | None = None,
        iterations: int = REFINE_MAX_ITERATIONS,
    ) -> None:
        self._source = source
        self._target = target
        self._backend = backend
        self._pool = pool
        self._iterations = iterations
        self._prepared: PreparedPointToPlane | None = None
        self._ahead: dict[int, Future[IcpPlaneResult]] = {}
        self._preparing = _background(pool, _prepared, source, target, backend, iterations)

    def _prepare(self) -> PreparedPointToPlane:
        if self._prepared is None:
            if self._preparing is not None:
                result = self._preparing.result()
                assert isinstance(result, PreparedPointToPlane)
                self._prepared = result
            else:
                self._prepared = _prepared(
                    self._source, self._target, self._backend, self._iterations
                )
        return self._prepared

    def prefetch(self, initials: Sequence[Rigid]) -> None:
        pool = self._pool
        if pool is None or len(initials) < 2:
            return
        try:
            prepared = self._prepare()
        except Exception:
            return  # Raised again, and handled, where the first fit asks for it.
        for initial in initials:
            self._ahead[id(initial)] = pool.submit(prepared.fit, initial, arrays=True)

    def __call__(self, initial: Rigid) -> IcpPlaneResult:
        ahead = self._ahead.pop(id(initial), None)
        if ahead is not None:
            return ahead.result()
        return self._prepare().fit(initial, arrays=True)

    def discard(self) -> None:
        for unread in self._ahead.values():
            unread.cancel()
        self._ahead.clear()


def _refine(
    source: Sequence[Point],
    target: Sequence[Point],
    initial: Rigid,
    origin: str,
    coarse_score: float,
    coarse_matched: int,
    *,
    backend: str,
    tolerance: float,
    search_misfit: float | None = None,
    search_coverage: float | None = None,
    fitter: Callable[[Rigid], IcpPlaneResult] | None = None,
    overlaps: OverlapGrid | None = None,
    iterations: int = REFINE_MAX_ITERATIONS,
) -> CandidateEvidence | None:
    """One ranked candidate, refined and scored. ``None`` if ICP refused it.

    ICP raising is an ordinary outcome for a candidate that put the segment
    somewhere with nothing under it - too few correspondences survive the gate -
    and it is information about that candidate, not a failure of the attempt.

    ``fitter`` and ``overlaps``, when given, are :func:`_Arrays`' prepared
    ICP and overlap grid for this source and target: the same fit and the same
    overlap, computed once per search instead of once per start.
    """
    try:
        fit = (
            fitter(initial)
            if fitter is not None
            else icp_point_to_plane(
                source,
                target,
                initial=initial,
                backend=backend,
                max_iterations=iterations,
            )
        )
    except ScannerError:
        return None
    except ValueError, ZeroDivisionError, OverflowError:
        return None
    return CandidateEvidence(
        transform=fit.transform,
        origin=origin,
        coarse_score=coarse_score,
        coarse_matched=coarse_matched,
        rmse=fit.rmse,
        converged=fit.converged,
        iterations=fit.iterations,
        matched_fraction=fit.matched_fraction,
        used_fraction=fit.used_fraction,
        overlap=(
            overlaps.fraction(source, fit.transform)
            if overlaps is not None
            else overlap_fraction(source, target, fit.transform, tolerance=tolerance)
        ),
        resolved_backend=fit.resolved_backend,
        search_misfit=search_misfit,
        search_coverage=search_coverage,
    )


def _refused(
    refusals: Sequence[str],
    *,
    candidates: Sequence[CandidateEvidence] = (),
    frame_overlaps: Sequence[float] = (),
    margin: float = math.inf,
    unambiguous: bool = False,
    segment_points: int = 0,
    reference_points: int = 0,
    frames: int = 0,
    search: Mapping[str, object] | None = None,
    limitations: Sequence[str] = LIMITATIONS,
) -> Relocalization:
    """A refusal, with whatever evidence was gathered before it was reached."""
    return Relocalization(
        accepted=False,
        bridge=None,
        refusals=tuple(refusals),
        candidates=tuple(candidates),
        frame_overlaps=tuple(frame_overlaps),
        runner_up_margin=margin,
        coarse_unambiguous=unambiguous,
        segment_points=segment_points,
        reference_points=reference_points,
        frames=frames,
        limitations=tuple(limitations),
        search=dict(search or {}),
    )


@dataclass(frozen=True, slots=True)
class _Start:
    """One placement handed to the refinement, and what the search knew of it."""

    transform: Rigid
    origin: str
    coarse_score: float
    coarse_matched: int
    search_misfit: float | None = None
    search_coverage: float | None = None


@dataclass(frozen=True, slots=True)
class _Ranking:
    """What the search ranked, and what it hands the refinement.

    The principal-frame ranking takes its ambiguity verdict here, before any
    refinement, exactly as it always has (``unambiguous`` and ``refusal``). The
    feature ranking's verdict is taken by :func:`_feature_verdict` once the
    refinement has said where each start ENDS, which can only merge two
    spellings of one placement - never split one placement into two.
    """

    starts: tuple[_Start, ...]
    #: The feature search's settled placements, best misfit first, and the
    #: rank in them of each start. Empty for the principal-frame ranking.
    placements: tuple[Placement, ...]
    start_ranks: tuple[int, ...]
    unambiguous: bool
    refusal: str | None
    record: dict[str, object]
    limitations: tuple[str, ...]
    #: How the "nothing refined" refusal names what was ranked.
    ranked_words: str

    @property
    def feature(self) -> bool:
        return bool(self.placements)


@dataclass(frozen=True, slots=True)
class _Verdict:
    """The ambiguity decision: whether the best placement is clearly best, and why not."""

    unambiguous: bool
    refusal: str | None
    record: dict[str, object]


#: What the operator is told to do about an ambiguous search, whichever search
#: it was. One sentence, so the two refusals cannot drift apart in their advice.
_AMBIGUITY_ADVICE: Final = (
    "Refining an ambiguous start chooses one of those placements; it cannot tell them apart. "
    "Move back over a part of the object you have already scanned that does NOT look like "
    "the rest of it - a corner, a handle, a marking - and resume again."
)


def _principal_ranking(coarse: CoarseAlignment, *, reason: str) -> _Ranking:
    """The ranking this module used alone until 2026-09-28: principal frames only.

    Exactly as it was - the same candidates, the same ambiguity verdict, the
    same words - for a search the feature path could not run on (``reason``).
    """
    refusal = None
    if not coarse.unambiguous:
        refusal = (
            f"the coarse search ranked its best orientation only {coarse.margin:.2f}x ahead of "
            f"a genuinely different one, under the {AMBIGUITY_MARGIN} margin, so this shape "
            "sits several ways on the model already scanned and the geometry does not say "
            f"which. {_AMBIGUITY_ADVICE}"
        )
    return _Ranking(
        starts=tuple(
            _Start(candidate.transform, candidate.origin, candidate.score, candidate.matched)
            for candidate in coarse.candidates[:CANDIDATES_REFINED]
        ),
        placements=(),
        start_ranks=(),
        unambiguous=coarse.unambiguous,
        refusal=refusal,
        record={
            "method": PRINCIPAL_METHOD,
            "feature_search_ran": False,
            "feature_search_skipped_because": reason,
            "unambiguous": coarse.unambiguous,
            "margin": _json_number(coarse.margin),
            "orientations_ranked": len(coarse.candidates),
        },
        limitations=(
            "Only the principal-frame orientations were ranked "
            f"({reason}). That ranking assumes the held frames show roughly the whole object; "
            "a view of a new side that overlaps the model only in part is refused rather than "
            "placed.",
        ),
        ranked_words=f"{len(coarse.candidates)} coarse orientation(s) were ranked",
    )


def _feature_ranking(
    segment_clouds: Sequence[Sequence[Point]],
    segment_poses: Sequence[Rigid],
    source: Sequence[Point],
    target: Sequence[Point],
    coarse: CoarseAlignment,
    model: FeatureCloud,
    *,
    arrays: bool = False,
    segment_cloud: Future[object] | None = None,
    ransac_samples: int | None = None,
) -> _Ranking | str:
    """The placement search since 2026-09-28, or why it could not run on these frames.

    Feature hypotheses and the best :data:`PRINCIPAL_CANDIDATES_SETTLED`
    principal-frame orientations are settled and ranked together by misfit
    (:func:`scanner3d.feature_search.search`); the best
    :data:`CANDIDATES_REFINED` DISTINCT ones go on to the refinement, best
    first, so the first start is always the search's own leader.
    """
    collected = segment_cloud.result() if segment_cloud is not None else None
    segment = (
        collected
        if isinstance(collected, FeatureCloud)
        else view_cloud(segment_clouds, segment_poses)
    )
    priors = [
        (candidate.transform, candidate.origin)
        for candidate in coarse.candidates[:PRINCIPAL_CANDIDATES_SETTLED]
    ]
    found = (
        feature_search(segment, model, priors=priors)
        if ransac_samples is None
        else feature_search(segment, model, priors=priors, ransac_samples=ransac_samples)
    )
    ranked = found.placements
    if not ranked:
        return "the search produced no placement at all to rank"
    # Distinct placements only, best first: two spellings of one placement
    # would spend a refinement to learn nothing.
    ranks: list[int] = []
    for rank, placement in enumerate(ranked):
        if all(not same_placement(placement.transform, ranked[k].transform) for k in ranks):
            ranks.append(rank)
        if len(ranks) >= CANDIDATES_REFINED:
            break
    chosen = [ranked[rank] for rank in ranks]
    transforms = [placement.transform for placement in chosen]
    scores = (
        score_placements(source, target, transforms, arrays=True)
        if arrays
        else score_placements(source, target, transforms)
    )
    return _Ranking(
        starts=tuple(
            _Start(
                placement.transform,
                placement.origin,
                score,
                matched,
                placement.misfit,
                placement.coverage,
            )
            for placement, (score, matched) in zip(chosen, scores, strict=True)
        ),
        placements=ranked,
        start_ranks=tuple(ranks),
        unambiguous=False,
        refusal=None,
        record={
            "method": FEATURE_METHOD,
            "feature_search_ran": True,
            "principal_orientations_ranked": len(coarse.candidates),
            "principal_margin": _json_number(coarse.margin),
            "feature_search": found.as_dict(),
        },
        limitations=(
            "Placements were ranked by MISFIT - each held point's squared distance to the "
            "surface already scanned, capped at the overlap tolerance squared, which is also what "
            "a point off that surface costs - once each had settled into its own fit, and the "
            "ambiguity margin was applied to that. It measures surface, not features: a view "
            "whose overlap is mostly one flat face fits alike wherever that face can slide, and "
            "is refused as ambiguous rather than placed.",
        ),
        ranked_words=f"{len(ranked)} settled placement(s) were ranked",
    )


def _feature_verdict(
    ranking: _Ranking, refined_by_start: Sequence[CandidateEvidence | None]
) -> _Verdict:
    """The feature search's ambiguity decision: its best against a GENUINELY different one.

    The best placement is the one the search ranked first; its rival is the
    next in the ranking that ENDS somewhere else - more than
    :func:`same_placement`'s tolerance from where the leader ends, the same
    test two consecutive searches are held to. Where a placement ends is where
    the refinement took it, for the ones refined, and where settling left it
    otherwise: a start that settled only part of the way and then refined
    onto the leader is the leader spelled twice, and calling it a rival would
    refuse a placement for agreeing with itself. The margin is the rival's
    misfit over the leader's, against
    :data:`~scanner3d.multiview.AMBIGUITY_MARGIN` - the same direction the
    coarse score's margin always had.
    """
    placements = ranking.placements
    best = placements[0]

    def end(rank: int) -> Rigid:
        placement = placements[rank]
        for index, start_rank in enumerate(ranking.start_ranks):
            if not same_placement(placement.transform, placements[start_rank].transform):
                continue
            refined = refined_by_start[index] if index < len(refined_by_start) else None
            if refined is not None and refined.finite:
                return refined.transform
            return placement.transform
        return placement.transform

    anchor = end(0)
    rival_rank = next(
        (rank for rank in range(1, len(placements)) if not same_placement(anchor, end(rank))),
        None,
    )
    rival = placements[rival_rank] if rival_rank is not None else None
    refusal: str | None = None
    if best.coverage <= 0.0:
        margin = math.nan
        unambiguous = False
        refusal = (
            "the search found no placement that puts any of the held frames on the surface "
            "already scanned, so there is nothing to choose between. Move back so the scanner "
            "sees part of the object you have already scanned, and resume again."
        )
    else:
        # Infinite when nothing genuinely different was found, and when the
        # leader fits perfectly: a ratio against zero says nothing, as the
        # coarse score's margin never did.
        margin = math.inf if rival is None or best.misfit <= 0.0 else rival.misfit / best.misfit
        unambiguous = margin >= AMBIGUITY_MARGIN
        if not unambiguous and rival is not None:
            refusal = (
                f"the search ranked its best placement only {margin:.2f}x ahead of a genuinely "
                f"different one (misfit {best.misfit:.2f} against {rival.misfit:.2f}; "
                f"{best.coverage:.2f} against {rival.coverage:.2f} of the held frames on the "
                f"surface already scanned), under the {AMBIGUITY_MARGIN} margin, so this shape "
                "sits several ways on the model already scanned and the geometry does not say "
                f"which. {_AMBIGUITY_ADVICE}"
            )
    return _Verdict(
        unambiguous=unambiguous,
        refusal=refusal,
        record={
            "unambiguous": unambiguous,
            "margin": _json_number(margin),
            "had_rival": rival is not None,
            "best_misfit": best.misfit,
            "best_coverage": best.coverage,
            "best_contradicted": best.contradicted,
            "best_origin": best.origin,
            "rival_misfit": rival.misfit if rival is not None else None,
            "rival_coverage": rival.coverage if rival is not None else None,
            "rival_contradicted": rival.contradicted if rival is not None else None,
            "rival_origin": rival.origin if rival is not None else None,
            "rival_rank": rival_rank,
            "rival_refined": rival_rank is not None
            and any(
                same_placement(placements[rival_rank].transform, placements[start].transform)
                for start in ranking.start_ranks
            ),
        },
    )


def relocalize(
    segment_clouds: Sequence[Sequence[Point]],
    segment_poses: Sequence[Rigid],
    reference: Sequence[Point],
    *,
    backend: str = "python",
    model: FeatureCloud | None = None,
    segment_points: int = SEGMENT_POINTS,
    ransac_samples: int | None = None,
    refine_iterations: int = REFINE_MAX_ITERATIONS,
) -> Relocalization:
    """Decide where a chained tentative segment sits in the accepted model.

    ``segment_poses`` are the segment's OWN chained poses, first one the
    identity; ``reference`` is a bounded sample of the accepted model placed by
    its accepted poses, which :func:`bounded_reference` builds. The bridge
    returned carries segment-local coordinates into the model's frame, so the
    world pose of tentative frame *i* is ``bridge.compose(segment_poses[i])``.

    ``model`` is the accepted model as the feature search reads it -
    :func:`scanner3d.feature_search.view_cloud` of the same accepted clouds and
    poses, which knows where each camera stood. With it, on the scipy backend,
    placements come from local shape as well as from the principal frames, so
    a view that shows a new side and only part of the old one can be placed
    (see the module docstring). Without it, or on another backend, only the
    principal frames are ranked, exactly as before 2026-09-28, and the record
    says why.

    Never raises for ordinary data. Every way of not having an answer - too few
    frames, an empty reference, a degenerate cloud, no surviving candidate, a
    gate that did not clear - comes back as a refusal carrying the measurement,
    because a caller running inside a stream callback must not be handed an
    exception and a capture must not end over a reposition that did not work.

    ``segment_points``, ``ransac_samples`` and ``refine_iterations`` are the
    search's budgets - how many of the segment's points it aligns, how many
    RANSAC samples the feature search draws, and how many iterations the
    refinement may take to converge. The live defaults are what every capture
    uses; an offline join, with no clock to beat, asks for more of each
    (:mod:`scanner3d.pieces`). Every gate is the same either way: a refinement
    still has to CONVERGE, it is only given longer to.
    """
    frames = len(segment_clouds)
    tolerance = OVERLAP_TOLERANCE_MULTIPLE * NOISE_FLOOR

    if frames < MIN_TENTATIVE_FRAMES:
        return _refused(
            [
                f"{frames} tentative frame(s) collected, under the {MIN_TENTATIVE_FRAMES} this "
                "decision is allowed to be made from. One view is not a surface."
            ],
            frames=frames,
        )
    if len(segment_poses) != frames:
        return _refused(
            [
                f"{frames} tentative clouds and {len(segment_poses)} chained poses do not pair "
                "up, so the segment did not chain locally."
            ],
            frames=frames,
        )
    try:
        source = segment_union(segment_clouds, segment_poses, limit=segment_points)
    except RelocalizationNotAllowed as exc:
        return _refused([str(exc)], frames=frames)
    target = tuple(reference)
    if len(source) < MIN_TENTATIVE_FRAMES or len(target) < MIN_TENTATIVE_FRAMES:
        return _refused(
            [
                f"the tentative segment carries {len(source)} points and the reference "
                f"{len(target)}; there is not enough geometry on one side to align at all."
            ],
            segment_points=len(source),
            reference_points=len(target),
            frames=frames,
        )

    arrays = _array_paths(backend)
    # Which search ranks the placements. The feature search when it can run;
    # otherwise - and when it fails on these frames - the principal frames
    # alone, as before 2026-09-28, with the reason recorded either way.
    skipped = unavailable_reason(backend)
    if skipped is None and model is None:
        skipped = "no feature cloud of the accepted model was given to search against"
    # What does not depend on the coarse ranking starts now, on the search's
    # threads (since 2026-09-29): the held segment's feature cloud, the
    # refinement's preparation and the overlap grid. Each is collected where
    # it used to be computed, raising there what it would have raised there.
    pool = batch_pool() if arrays else None
    segment_cloud = (
        _background(pool, view_cloud, segment_clouds, segment_poses)
        if skipped is None and model is not None
        else None
    )
    fitter = _Fitter(source, target, backend, pool, refine_iterations) if arrays else None
    overlap_grid = _background(pool, OverlapGrid, target, tolerance=tolerance)
    try:
        # Asked for by keyword only when it applies, so the call is the
        # original call on every other backend.
        coarse = (
            coarse_align(source, target, arrays=True) if arrays else coarse_align(source, target)
        )
    except ScannerError as exc:
        # A cloud with too few points, or one that does not span three
        # dimensions - a flat wall is the ordinary case. Neither determines an
        # orientation, so there is nothing to rank and nothing to accept.
        return _refused(
            [f"no coarse orientation could be ranked: {exc}"],
            segment_points=len(source),
            reference_points=len(target),
            frames=frames,
        )

    ranking: _Ranking | None = None
    if skipped is None and model is not None:
        try:
            found = _feature_ranking(
                segment_clouds,
                segment_poses,
                source,
                target,
                coarse,
                model,
                arrays=arrays,
                segment_cloud=segment_cloud,
                ransac_samples=ransac_samples,
            )
        except (ScannerError, ValueError, ArithmeticError) as exc:
            found = f"the feature search failed on these frames ({type(exc).__name__}: {exc})"
        if isinstance(found, str):
            skipped = found
        else:
            ranking = found
    if ranking is None:
        ranking = _principal_ranking(coarse, reason=skipped or "the feature search did not run")

    if fitter is not None:
        fitter.prefetch([start.transform for start in ranking.starts])
    overlaps: OverlapGrid | None = None
    if arrays:
        built = overlap_grid.result() if overlap_grid is not None else None
        overlaps = (
            built if isinstance(built, OverlapGrid) else OverlapGrid(target, tolerance=tolerance)
        )
    refined_by_start = [
        _refine(
            source,
            target,
            start.transform,
            start.origin,
            start.coarse_score,
            start.coarse_matched,
            backend=backend,
            tolerance=tolerance,
            search_misfit=start.search_misfit,
            search_coverage=start.search_coverage,
            fitter=fitter,
            overlaps=overlaps,
            iterations=refine_iterations,
        )
        for start in ranking.starts
    ]
    if fitter is not None:
        fitter.discard()
    refined = [evidence for evidence in refined_by_start if evidence is not None]
    finite = [evidence for evidence in refined if evidence.finite]
    verdict = (
        _feature_verdict(ranking, refined_by_start)
        if ranking.feature
        else _Verdict(ranking.unambiguous, ranking.refusal, {})
    )
    search = {**ranking.record, **verdict.record}
    if not finite:
        return _refused(
            [
                f"{ranking.ranked_words} and none of them refined to a finite alignment; there is "
                "nothing to judge."
            ],
            candidates=tuple(refined),
            unambiguous=verdict.unambiguous,
            segment_points=len(source),
            reference_points=len(target),
            frames=frames,
            search=search,
            limitations=(*LIMITATIONS, *ranking.limitations),
        )

    # Residual first, overlap as the tie-break. Both directions are stated
    # rather than left to a sort key nobody can read back: a smaller residual is
    # a better fit, and where two fits are indistinguishable the one that
    # explains MORE of the segment is the one meant.
    finite.sort(key=lambda evidence: (evidence.rmse, -evidence.overlap))
    best = finite[0]
    rival = next(
        (
            evidence
            for evidence in finite[1:]
            if not same_placement(best.transform, evidence.transform)
        ),
        None,
    )
    # Infinite when there is no genuinely different rival at all, and when the
    # winner's residual is zero - a ratio against zero says nothing, and a
    # perfect fit is not the case this gate exists to catch.
    margin = math.inf if rival is None or best.rmse <= 0.0 else rival.rmse / best.rmse

    bridge = best.transform
    frame_overlaps = tuple(
        (
            (
                overlaps.fraction(cloud, bridge.compose(pose))
                if overlaps is not None
                else overlap_fraction(cloud, target, bridge.compose(pose), tolerance=tolerance)
            )
            if cloud
            else 0.0
        )
        for cloud, pose in zip(segment_clouds, segment_poses, strict=True)
    )

    refusals: list[str] = []
    # First, and unconditionally. This is a fact about the SEARCH rather than
    # about the winner, so no measurement taken after it can withdraw it: every
    # refined candidate below descends from the same ambiguous ranking, and a
    # margin between two of them says where the optimiser stopped, not which
    # placement is right. Stated first so :func:`evidence_summary` - which reads
    # the first refusal - leads with the one the operator can act on.
    if verdict.refusal is not None:
        refusals.append(verdict.refusal)
    if not best.converged:
        refusals.append(
            f"the winning alignment used all {best.iterations} of its iterations and was still "
            "moving, so it never converged. Finishing is not converging."
        )
    if best.rmse > RESIDUAL_MULTIPLE * NOISE_FLOOR:
        refusals.append(
            f"residual {best.rmse:.3f} is over the {RESIDUAL_MULTIPLE * NOISE_FLOOR:.3f} gate "
            f"({RESIDUAL_MULTIPLE:g}x the {NOISE_FLOOR} noise floor this scanner was measured at)."
        )
    if best.matched_fraction < MIN_MATCHED_FRACTION:
        refusals.append(
            f"only {best.matched_fraction:.2f} of the segment found a partner inside the gate, "
            f"under the {MIN_MATCHED_FRACTION} needed for a residual to describe the object "
            "rather than a corner of it."
        )
    if best.used_fraction < MIN_USED_FRACTION:
        refusals.append(
            f"only {best.used_fraction:.2f} of the segment survived the trim into the final "
            f"solve, under the {MIN_USED_FRACTION} gate."
        )
    if best.overlap < MIN_OVERLAP:
        refusals.append(
            f"the segment overlaps the accepted model by {best.overlap:.2f}, under the "
            f"{MIN_OVERLAP} needed. Move back over surface that has already been scanned."
        )
    if rival is not None and margin < RUNNER_UP_MARGIN:
        refusals.append(
            f"a genuinely different placement fits almost as well ({margin:.2f}x the winner's "
            f"residual, under the {RUNNER_UP_MARGIN} margin). The geometry does not "
            "distinguish them - usual for a symmetric object - and choosing one anyway would "
            "manufacture confidence that is not there."
        )
    thin = [index for index, overlap in enumerate(frame_overlaps) if overlap < MIN_FRAME_OVERLAP]
    if thin:
        worst = min(frame_overlaps) if frame_overlaps else 0.0
        refusals.append(
            f"{len(thin)} of the {frames} tentative frames overlap the accepted model by less "
            f"than {MIN_FRAME_OVERLAP} (worst {worst:.2f}), so the union score is being carried "
            "by part of the segment rather than agreed by all of it."
        )
    if ranking.feature and ranking.placements[0].contradicted > MAX_CONTRADICTED:
        refusals.append(
            f"the search's best placement puts {ranking.placements[0].contradicted:.1%} of the "
            "held frames where the scan already looked straight through to something behind, "
            f"over the {MAX_CONTRADICTED:.0%} allowed: what was scanned says nothing is there, so "
            "that is not where these frames belong. An object that looks nearly the same turned "
            "round does this when the view shows a side that was never scanned; move so the "
            "scanner sees more of the side already scanned, and resume again."
        )
    if ranking.feature:
        # Since 2026-09-28, and only where the feature search ranked: the
        # search's best placement and the refinement's best fit have to be the
        # same placement. They measure different things - how much of the
        # segment lands on the surface, and how tightly the part the trim kept
        # fits - and on 2026-08-28 the smaller residual belonged to the
        # placement that covered LESS. Where the two disagree there is no
        # single answer to publish.
        leader = refined_by_start[0] if refined_by_start else None
        if leader is None or not leader.finite:
            refusals.append(
                "the placement the search ranked first could not be refined, so the best fit "
                "that was refined is not the one the search chose; neither is used."
            )
        elif not same_placement(best.transform, leader.transform):
            refusals.append(
                f"the refinement's best fit (residual {best.rmse:.3f}) is not the placement the "
                f"search ranked first (misfit {leader.search_misfit or 0.0:.2f}, residual "
                f"{leader.rmse:.3f}); the two measurements disagree about where the frames "
                "belong, so neither is used."
            )

    limitations = [*LIMITATIONS, *ranking.limitations]
    # No entry here for an ambiguous coarse ranking. It used to be one - beside
    # an ACCEPTED bridge, saying the refinement had disambiguated the start -
    # and that claim was wrong; it is a refusal now, and a refusal belongs in
    # ``refusals`` where a caller has to act on it rather than in a list a
    # record carries for the reader's information.
    if coarse.source_principal_degenerate or coarse.target_principal_degenerate:
        limitations.append(
            "At least one of the two clouds has near-equal principal extents, so its principal "
            "orientation is not determined by its geometry and the octahedral candidate set is "
            "what did the work."
        )

    if refusals:
        return Relocalization(
            accepted=False,
            bridge=None,
            refusals=tuple(refusals),
            candidates=tuple(finite),
            frame_overlaps=frame_overlaps,
            runner_up_margin=margin,
            coarse_unambiguous=verdict.unambiguous,
            segment_points=len(source),
            reference_points=len(target),
            frames=frames,
            limitations=tuple(limitations),
            search=search,
        )
    return Relocalization(
        accepted=True,
        bridge=bridge,
        refusals=(),
        candidates=tuple(finite),
        frame_overlaps=frame_overlaps,
        runner_up_margin=margin,
        coarse_unambiguous=verdict.unambiguous,
        segment_points=len(source),
        reference_points=len(target),
        frames=frames,
        limitations=tuple(limitations),
        search=search,
    )


def evidence_summary(result: Relocalization) -> str:
    """One line an operator can read, whichever way the decision went."""
    best = result.best
    if result.accepted and best is not None:
        margin = (
            "no rival" if math.isinf(result.runner_up_margin) else f"{result.runner_up_margin:.2f}x"
        )
        return (
            f"relocalized: {best.overlap:.2f} overlap, residual {best.rmse:.3f}, "
            f"matched {best.matched_fraction:.2f}, margin {margin}"
        )
    if result.refusals:
        return f"not yet placed: {result.refusals[0]}"
    return "not yet placed"


def as_record(result: Relocalization) -> Mapping[str, object]:
    """The decision as the mapping a durable bridge record embeds."""
    return result.as_dict()
