"""Relocalization with PARTIAL overlap - the scan-in-pieces workflow - against known truth.

The owner's workflow (2026-09-24): scan one side of a part, turn it 90 degrees,
scan that side "plus some overlap", and the pieces should join. On 2026-09-28
it did not (capture ``20260928-150210``): every search of two Resumes was
refused, because the placements were taken from the principal frames and
centroids of the two clouds, which a view of a new side does not share with
the model. :mod:`scanner3d.feature_search` finds placements from local shape;
:func:`scanner3d.relocalize.relocalize` still decides.

Every scene here is rendered with exact ray-box intersection through the
factory pinhole (``tests/partial_overlap_scene.py``), so the true bridge is
known. Two things are asserted, and the second matters more:

* **A new side seen with partial overlap is placed where it truly is, and the
  next search confirms it** - the rule a capture publishes under.
* **A shape that genuinely sits several ways is refused, not joined**: a plain
  box, a single flat face, and - the case the free-space evidence exists for -
  an object nearly the same turned half round, seen from a side the first pass
  never saw, where every surface measure prefers the half turn.

What these do NOT establish is how precise a placement is below about 60%
overlap: there the product refinement (unchanged since before this search
existed) settles about a degree from the truth even when started ON it, on the
taller test object at 50% overlap - see ``docs/tracking-loss.md``.
"""

from __future__ import annotations

import functools
import json
import math
from collections.abc import Sequence
from dataclasses import replace

import numpy as np
import pytest

from scanner3d import relocalize as relocalize_module
from scanner3d.feature_search import FeatureCloud, Placement, feature_cloud, view_cloud
from scanner3d.geometry import Rigid, rotation_about_axis
from scanner3d.multiview import AMBIGUITY_MARGIN
from scanner3d.relocalize import (
    FEATURE_METHOD,
    MAX_CONTRADICTED,
    PRINCIPAL_METHOD,
    CandidateEvidence,
    Relocalization,
    as_record,
    bounded_reference,
    placement_agreement,
    relocalize,
    same_placement,
)
from tests.partial_overlap_scene import (
    ASYMMETRIC,
    PLAIN_BOX,
    SLAB,
    TARGET,
    TOWERS,
    BoxSpec,
    Sweep,
    hand_held_arc,
    true_bridge,
    turned,
)
from tests.test_relocalize import _Scene

#: How far the object moves as it is turned, beyond the turn itself: a hand
#: does not put a part back down exactly where it was.
_SHIFT = (4.0, -3.0, 0.0)


class _Pieces:
    """One side scanned, the object turned, a second side seen: model, segment, truth."""

    def __init__(
        self,
        boxes: Sequence[BoxSpec],
        *,
        first: tuple[float, float],
        first_elevation: float,
        turn: float,
        azimuth: float,
        elevation: float,
        wobble: float = 2.0,
    ) -> None:
        self.first = hand_held_arc(
            boxes,
            azimuths=np.linspace(first[0], first[1], 24),
            elevation=first_elevation,
            seed=1,
            wobble=wobble,
        )
        self.second: Sweep = hand_held_arc(
            boxes,
            azimuths=np.linspace(azimuth - 5.0, azimuth + 5.0, 8),
            elevation=elevation,
            placement=turned(turn, shift=_SHIFT),
            seed=7,
            wobble=wobble,
        )
        self.reference = bounded_reference(self.first.clouds, self.first.cameras)
        self.model = view_cloud(self.first.clouds, self.first.cameras, with_free_space=True)
        self.chained = self.second.chained()
        self.truth = true_bridge(self.second)

    def search(self, frames: int, **kwargs: object) -> Relocalization:
        return relocalize(
            list(self.second.clouds[:frames]),
            list(self.chained[:frames]),
            self.reference,
            **{"backend": "scipy", "model": self.model, **kwargs},  # type: ignore[arg-type]
        )

    def placements(self, result: Relocalization, frames: int) -> dict[int, Rigid]:
        assert result.bridge is not None
        return {index: result.bridge.compose(self.chained[index]) for index in range(frames)}

    def true_overlap(self) -> float:
        """Share of the second side's points within the overlap tolerance of the first's."""
        from scipy.spatial import cKDTree

        model = np.array(
            [
                p
                for c, cam in zip(self.first.clouds, self.first.cameras, strict=True)
                for p in cam.apply_all(c)
            ]
        )
        seen = np.array(
            [
                p
                for c, cam in zip(self.second.clouds, self.second.cameras, strict=True)
                for p in cam.apply_all(c)
            ]
        )
        return float(np.mean(cKDTree(model).query(seen)[0] <= 1.95))


def _number(value: object) -> float:
    """A recorded measurement, as the number it has to be."""
    assert isinstance(value, float | int) and not isinstance(value, bool), value
    return float(value)


@functools.cache
def _corner_view() -> _Pieces:
    """The asymmetric object across the corner after a quarter turn: 68% overlap."""
    return _Pieces(
        ASYMMETRIC,
        first=(-100.0, -80.0),
        first_elevation=30.0,
        turn=90.0,
        azimuth=60.0,
        elevation=5.0,
    )


@functools.cache
def _towers_view() -> _Pieces:
    """The taller asymmetric object across the corner: 60% overlap, mostly walls."""
    return _Pieces(
        TOWERS,
        first=(-100.0, -80.0),
        first_elevation=30.0,
        turn=90.0,
        azimuth=60.0,
        elevation=10.0,
    )


@functools.cache
def _half_turn_view() -> _Pieces:
    """The near-symmetric target seen from a side the first pass never saw."""
    return _Pieces(
        TARGET,
        first=(-105.0, -75.0),
        first_elevation=35.0,
        turn=90.0,
        azimuth=150.0,
        elevation=18.0,
        wobble=3.0,
    )


# --------------------------------------------------------------------------
# 1. A new side, placed where it is, and confirmed
# --------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("scene", "frames", "overlap"),
    [(_corner_view, 5, 0.68), (_towers_view, 3, 0.60)],
    ids=["asymmetric-68pct", "towers-60pct"],
)
def test_a_new_side_is_placed_at_the_truth_and_the_next_search_confirms_it(
    scene, frames: int, overlap: float
) -> None:
    """Two consecutive searches, each accepted, each at the truth, agreeing with each other.

    Exactly what a capture publishes on: the second search holds one frame the
    first did not, is accepted too, and puts every frame both held within the
    same-placement tolerance (``placement_agreement``). Both are also within
    that tolerance of the TRUE bridge - which no capture can check, and which
    is the reason these scenes exist.
    """
    pieces = scene()
    assert pieces.true_overlap() == pytest.approx(overlap, abs=0.02)
    first = pieces.search(frames)
    second = pieces.search(frames + 1)
    for result in (first, second):
        assert result.accepted, result.refusals
        assert result.bridge is not None
        assert result.coarse_unambiguous is True
        assert result.search["method"] == FEATURE_METHOD
        assert _number(result.search["best_contradicted"]) <= MAX_CONTRADICTED
        assert same_placement(result.bridge, pieces.truth), (
            f"{math.degrees(result.bridge.inverse().compose(pieces.truth).rotation_angle):.2f} "
            "degrees from the truth"
        )
    agreement = placement_agreement(
        pieces.placements(first, frames), pieces.placements(second, frames + 1)
    )
    assert agreement.agree, agreement.as_dict()


def test_the_principal_frames_alone_do_not_place_that_view() -> None:
    """The same held frames, ranked the way every search was before 2026-09-28: refused.

    Without the feature cloud the decision falls back to the principal frames,
    and a view of a new side does not share the model's principal frame - the
    2026-09-28 failure, reproduced on known geometry.
    """
    pieces = _corner_view()
    result = pieces.search(5, model=None)
    assert result.search["method"] == PRINCIPAL_METHOD
    assert result.accepted is False


# --------------------------------------------------------------------------
# 2. Shapes that sit several ways are refused
# --------------------------------------------------------------------------


def test_a_near_symmetric_object_seen_from_a_new_side_is_never_joined() -> None:
    """Every surface measure prefers the half turn; what the scan saw through does not.

    The target is nearly the same turned half round, and from a side the first
    pass never saw, the half-turned placement lays the new side onto the old
    one and covers MORE of it than the truth does. No search here may be
    accepted - and each is refused by the free-space gate among its reasons.
    """
    pieces = _half_turn_view()
    for frames in (3, 4, 6):
        result = pieces.search(frames)
        assert result.accepted is False, f"joined at {frames} frames"
        assert any("looked straight through" in refusal for refusal in result.refusals)
        assert _number(result.search["best_contradicted"]) > MAX_CONTRADICTED


def test_the_free_space_gate_is_what_stops_the_half_turn(monkeypatch) -> None:
    """Load-bearing: without it, the half turn is accepted and CONFIRMED.

    Measured on this scene: with the gate lifted, two consecutive searches are
    both accepted, 180 degrees from the truth, and agree with each other - so a
    capture would publish the object upside down. With it, neither is.
    """
    pieces = _half_turn_view()
    monkeypatch.setattr(relocalize_module, "MAX_CONTRADICTED", 1.0)
    first, second = pieces.search(3), pieces.search(4)
    assert first.accepted and second.accepted
    assert first.bridge is not None
    wrong = first.bridge.inverse().compose(pieces.truth)
    assert math.degrees(wrong.rotation_angle) > 170.0
    assert placement_agreement(pieces.placements(first, 3), pieces.placements(second, 4)).agree


@pytest.mark.parametrize(
    ("boxes", "turn", "azimuth", "elevation", "first_elevation"),
    [
        (PLAIN_BOX, 90.0, 180.0, 18.0, 35.0),
        (PLAIN_BOX, 90.0, 60.0, 10.0, 35.0),
        (SLAB, 90.0, -90.0, 80.0, 60.0),
    ],
    ids=["plain-box-new-side", "plain-box-corner", "single-flat-face"],
)
def test_a_shape_with_nothing_to_say_which_way_round_is_refused(
    boxes, turn: float, azimuth: float, elevation: float, first_elevation: float
) -> None:
    """A plain box, and a view of one flat face: refused at every search, never joined."""
    pieces = _Pieces(
        boxes,
        first=(-105.0, -75.0),
        first_elevation=first_elevation,
        turn=turn,
        azimuth=azimuth,
        elevation=elevation,
    )
    for frames in (3, 5):
        result = pieces.search(frames)
        assert result.accepted is False, f"joined at {frames} frames: {result.search}"
        assert result.bridge is None


# --------------------------------------------------------------------------
# 3. The whole object picked up still places, through the same search
# --------------------------------------------------------------------------


def test_a_whole_object_reposition_still_places_through_the_feature_path() -> None:
    """The principal-frame case, now ranked beside the features: still the truth.

    The object picked up, turned 120 degrees and put down, then scanned from
    where the faces the first pass saw now point - every surface seen again,
    which is the case the principal frames were built for. Placed at the truth,
    and confirmed by the next search.

    Rendered, not :mod:`tests.test_relocalize`'s lobed ellipsoid: that segment
    is the far side of a closed surface "seen" from a point outside it, so half
    its normals face away from its own camera - a view no scanner produces, and
    one the feature search, which orients every normal towards the camera that
    saw it, rightly finds implausible.
    """
    pieces = _Pieces(
        ASYMMETRIC,
        first=(-110.0, -70.0),
        first_elevation=35.0,
        turn=-120.0,
        azimuth=150.0,
        elevation=35.0,
    )
    first, second = pieces.search(4), pieces.search(5)
    for result in (first, second):
        assert result.accepted, result.refusals
        assert result.bridge is not None
        assert result.search["method"] == FEATURE_METHOD
        assert same_placement(result.bridge, pieces.truth)
    assert placement_agreement(pieces.placements(first, 4), pieces.placements(second, 5)).agree


# --------------------------------------------------------------------------
# 4. Where the search runs, and what the record says
# --------------------------------------------------------------------------


def _lobed_model() -> tuple[_Scene, FeatureCloud]:
    """The lobed scene and a feature cloud of its model, normals facing out of it."""
    from tests.test_relocalize import _lobed_object, _scene

    points = np.asarray(_lobed_object(460), dtype=np.float64)
    outward = points + 10.0 * (points - points.mean(axis=0))
    return _scene(), feature_cloud(points, outward)


def test_the_python_backend_ranks_principal_frames_only_and_says_why() -> None:
    """Too slow to confirm in time there anyway (5.1 s against a 5 s answer age)."""
    scene, model = _lobed_model()
    result = relocalize(
        scene.good_clouds, scene.good_poses, scene.reference, backend="python", model=model
    )
    assert result.search["method"] == PRINCIPAL_METHOD
    assert result.search["feature_search_ran"] is False
    assert "pure-python" in str(result.search["feature_search_skipped_because"])
    assert any("principal-frame orientations were ranked" in item for item in result.limitations)


def test_the_existing_python_scenes_rank_principal_frames_only_and_say_why() -> None:
    from tests.test_relocalize import _accepted_result

    result = _accepted_result()
    assert result.search["method"] == PRINCIPAL_METHOD
    assert "pure-python" in str(result.search["feature_search_skipped_because"])


def test_an_accepted_partial_overlap_record_round_trips_and_carries_its_search() -> None:
    pieces = _corner_view()
    result = pieces.search(5)
    assert result.accepted
    record = json.loads(json.dumps(as_record(result), allow_nan=False))
    assert record["schema_version"] == 2
    search = record["search"]
    assert search["method"] == FEATURE_METHOD
    assert _number(search["margin"]) >= AMBIGUITY_MARGIN
    assert search["feature_search"]["placements"]
    assert record["thresholds"]["max_contradicted"] == MAX_CONTRADICTED
    assert record["thresholds"]["feature_search"]["ransac_seed"] == 20260928
    best = record["candidates"][0]
    assert best["search_misfit"] is not None and best["search_coverage"] is not None


def test_the_search_is_repeatable_to_the_bit() -> None:
    """Same frames, same answer: a fixed seed and stable sorts all the way through."""
    pieces = _corner_view()
    first, second = pieces.search(4), pieces.search(4)
    assert first.accepted == second.accepted
    assert first.bridge == second.bridge
    assert [c.transform for c in first.candidates] == [c.transform for c in second.candidates]


# --------------------------------------------------------------------------
# 5. The decision's own pieces
# --------------------------------------------------------------------------


def test_the_refinement_has_to_agree_with_the_search_leader(monkeypatch) -> None:
    """A lower residual somewhere the search did not rank first is not an answer.

    The accepted corner view, with the refinement of every start but the
    search's leader reporting a near-perfect fit where that start was: the
    smallest residual is then elsewhere, and the decision refuses rather than
    publish the placement that covered less - the 2026-08-28 failure's shape.
    """
    pieces = _corner_view()
    real = relocalize_module._refine
    calls: list[int] = []

    def flattering(source, target, initial, origin, *args, **kwargs) -> CandidateEvidence | None:
        evidence = real(source, target, initial, origin, *args, **kwargs)
        calls.append(len(calls))
        if evidence is None or len(calls) == 1:
            return evidence
        return replace(evidence, transform=initial, rmse=0.01, converged=True)

    monkeypatch.setattr(relocalize_module, "_refine", flattering)
    result = pieces.search(5)
    assert result.accepted is False
    assert any("is not the placement the" in refusal for refusal in result.refusals)


def _placement(transform: Rigid, misfit: float, origin: str = "features") -> Placement:
    return Placement(
        transform=transform,
        origin=origin,
        misfit=misfit,
        coverage=0.5,
        residual=0.3,
        contradicted=0.0,
        settled=True,
        constrained=True,
        iterations=10,
        support=12,
    )


def _evidence(transform: Rigid) -> CandidateEvidence:
    return CandidateEvidence(
        transform=transform,
        origin="features",
        coarse_score=1.0,
        coarse_matched=10,
        rmse=0.4,
        converged=True,
        iterations=5,
        matched_fraction=0.9,
        used_fraction=0.6,
        overlap=0.6,
        resolved_backend="scipy",
    )


def _ranking(placements, start_ranks):
    return relocalize_module._Ranking(
        starts=(),
        placements=tuple(placements),
        start_ranks=tuple(start_ranks),
        unambiguous=False,
        refusal=None,
        record={},
        limitations=(),
        ranked_words="",
    )


#: Two settled placements a few degrees apart - different by the same-placement
#: test - and a third that is genuinely elsewhere.
_HERE = Rigid.of(rotation_about_axis((0.0, 0.0, 1.0), 0.0).rotation, (0.0, 0.0, 0.0))
_NEARBY = rotation_about_axis((0.0, 0.0, 1.0), math.radians(5.0), through=(0.0, 0.0, 250.0))
_AWAY = rotation_about_axis((0.0, 1.0, 0.0), math.radians(90.0), through=(0.0, 0.0, 250.0))


def test_a_start_that_refines_onto_the_leader_is_the_leader_spelled_twice() -> None:
    """Settled apart, refined together: one answer, so no rival and no ambiguity."""
    assert not same_placement(_HERE, _NEARBY)
    ranking = _ranking([_placement(_HERE, 1.0), _placement(_NEARBY, 1.02)], [0, 1])
    verdict = relocalize_module._feature_verdict(ranking, [_evidence(_HERE), _evidence(_HERE)])
    assert verdict.unambiguous is True
    assert verdict.record["had_rival"] is False
    assert verdict.refusal is None


def test_a_genuinely_different_placement_that_fits_almost_as_well_is_ambiguous() -> None:
    """Refined apart as well: a rival, 1.02x behind, under the unchanged 1.15 margin."""
    ranking = _ranking([_placement(_HERE, 1.0), _placement(_NEARBY, 1.02)], [0, 1])
    verdict = relocalize_module._feature_verdict(ranking, [_evidence(_HERE), _evidence(_NEARBY)])
    assert verdict.unambiguous is False
    assert verdict.record["margin"] == pytest.approx(1.02)
    assert verdict.refusal is not None and str(AMBIGUITY_MARGIN) in verdict.refusal
    assert "does NOT look like the rest of it" in verdict.refusal


def test_a_rival_nobody_refined_is_judged_where_it_settled() -> None:
    """Beyond the refined starts, a placement ends where settling left it."""
    ranking = _ranking(
        [_placement(_HERE, 1.0), _placement(_HERE, 1.0), _placement(_AWAY, 1.1)], [0]
    )
    verdict = relocalize_module._feature_verdict(ranking, [_evidence(_HERE)])
    assert verdict.record["rival_rank"] == 2
    assert verdict.record["rival_refined"] is False
    assert verdict.unambiguous is False  # 1.10x, under the margin


def test_nothing_landing_on_the_model_is_not_called_ambiguous() -> None:
    """A best placement that puts nothing on the surface refuses for what it is."""
    empty = replace(_placement(_HERE, 3.8), coverage=0.0)
    verdict = relocalize_module._feature_verdict(_ranking([empty], [0]), [_evidence(_HERE)])
    assert verdict.unambiguous is False
    assert verdict.refusal is not None and "no placement that puts any" in verdict.refusal


# --------------------------------------------------------------------------
# 6. The speed-up of 2026-09-29 decides nothing differently
# --------------------------------------------------------------------------


def _exact(value: object) -> object:
    """A record with every float written exactly, and the timings left out."""
    if isinstance(value, float):
        return value.hex() if math.isfinite(value) else repr(value)
    if isinstance(value, dict):
        return {key: _exact(item) for key, item in value.items() if "seconds" not in str(key)}
    if isinstance(value, list | tuple):
        return [_exact(item) for item in value]
    return value


@pytest.mark.parametrize("scene", ["corner", "towers", "half turn"])
def test_the_array_paths_and_threads_decide_exactly_as_the_loops(scene, monkeypatch) -> None:
    """Every field of the record, bit for bit, with and without the speed-up.

    The array paths (scoring, overlap, the refinement) and the threads
    (settling, RANSAC, refitting, the refinements, the work started before the
    coarse ranking) against the original loops on one thread. Accepted and
    refused, the refusals, every gate's measurement, every candidate and the
    bridge: the same record.
    """
    from scanner3d import feature_search as feature_search_module

    pieces = {"corner": _corner_view, "towers": _towers_view, "half turn": _half_turn_view}[scene]()
    fast = [as_record(pieces.search(frames)) for frames in (3, 5)]
    monkeypatch.setattr(relocalize_module, "_array_paths", lambda _backend: False)
    monkeypatch.setattr(relocalize_module, "batch_pool", lambda: None)
    monkeypatch.setattr(feature_search_module, "batch_pool", lambda: None)
    monkeypatch.setattr(feature_search_module, "_settle_pool", lambda: None)
    slow = [as_record(pieces.search(frames)) for frames in (3, 5)]
    assert _exact(fast) == _exact(slow)
