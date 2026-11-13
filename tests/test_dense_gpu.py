"""scanner3d.dense_gpu and the seam :func:`scanner3d.dense_fit.fit_pair` uses it through.

The seam is tested everywhere, with an engine that answers each question the
CPU's way: a fit through it is then the reference's to the bit, so what the
seam asks for, and in what order it chooses, is all that could differ. The
shaders are tested where there is a GPU and the run asks for one
(``SCANNER3D_TEST_GPU=1``, as the other GPU tests do).
"""

from __future__ import annotations

import os
from collections.abc import Iterator, Sequence
from typing import Any

import numpy as np
import pytest

from scanner3d import dense_fit, dense_gpu
from scanner3d.dense_fit import DenseFit, DenseFrame, DenseTarget, Motion, fit_pair
from tests.test_dense_fit import BARE, FIN, _ball_frame, _bits, _frame, _truth


def _pairs() -> tuple[tuple[DenseFrame, DenseTarget, Motion | None], ...]:
    fin, bare = DenseTarget.of(_frame(FIN, 0.0, 1)), DenseTarget.of(_frame(BARE, 0.0, 1))
    block, ball = (DenseTarget.of(_ball_frame(with_block, 0.0, 1)) for with_block in (True, False))
    return (
        (_frame(FIN, 4.0, 2), fin, None),  # a restart is kept
        (_frame(FIN, 2.8, 2), fin, _truth(2.8)),  # none is
        (_frame(BARE, 2.8, 2), bare, None),  # nothing marks the place
        (_ball_frame(True, 3.0, 2), block, None),
        (_ball_frame(False, 3.0, 2), ball, None),  # directions held back
    )


def _fits(
    pairs: Sequence[tuple[DenseFrame, DenseTarget, Motion | None]],
) -> list[DenseFit]:
    """Each pair fitted, wherever the fits are being done; none may be refused."""
    made = [fit_pair(frame, target, seed) for frame, target, seed in pairs]
    fits = [fit for fit in made if fit is not None]
    assert len(fits) == len(pairs)
    return fits


class _TheCpuBehind:
    """An engine that answers what :class:`scanner3d.dense_gpu.GpuFit` is asked, the CPU's way."""

    def __init__(self) -> None:
        self.starts: list[int] = []

    def solve(
        self,
        source: np.ndarray,
        edges: np.ndarray,
        target: DenseTarget,
        starts: Sequence[Motion],
        **how: Any,
    ) -> list[Any]:
        self.starts.append(len(starts))
        return [dense_fit._solve(source, edges, target, start, **how) for start in starts]

    def costs(
        self,
        source: np.ndarray,
        edges: np.ndarray,
        target: DenseTarget,
        motions: Sequence[Motion],
        free: np.ndarray | None = None,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        return [dense_fit.point_costs(source, edges, target, motion, free) for motion in motions]

    def matched(
        self, source: np.ndarray, target: DenseTarget, motion: Motion, gate: float
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        moved = motion.apply(source)
        distance, index = target.tree.query(moved, distance_upper_bound=gate)
        found = np.isfinite(distance)
        along = np.zeros(len(source))
        along[found] = np.einsum(
            "ij,ij->i", moved[found] - target.points[index[found]], target.normals[index[found]]
        )
        return target.sees(moved), np.where(found, index, -1), along


def test_fits_are_on_the_cpu_unless_asked_and_a_place_that_is_neither_is_refused(monkeypatch):
    assert dense_fit.fit_on() == "cpu"
    with pytest.raises(ValueError, match="fpga"):
        dense_fit.fit_on("fpga")

    def no_driver() -> None:
        raise ImportError("No module named 'OpenGL'")

    monkeypatch.setattr(dense_gpu, "GpuFit", no_driver)
    with pytest.raises(RuntimeError, match="no GPU to fit on"):
        dense_fit.fit_on("gpu")
    assert dense_fit.fit_on() == "cpu"


def test_the_seam_asks_an_engine_for_what_the_cpu_does_itself(monkeypatch):
    """Through an engine that answers the CPU's way, every fit is the reference's to the bit."""
    pairs = _pairs()
    reference = _fits(pairs)
    behind = _TheCpuBehind()
    monkeypatch.setattr(dense_fit, "_gpu", (os.getpid(), behind))
    assert dense_fit.fit_on() == "gpu"
    through = _fits(pairs)
    assert [_bits(fit) for fit in through] == [_bits(fit) for fit in reference]
    # The restarts of a search went to the engine together, and nothing else
    # did: a solve from one start is cheaper here than a trip to the card.
    assert set(behind.starts) == {2 * round(dense_fit.SEARCH_REACH_MM / dense_fit.SEARCH_STEP_MM)}


def test_a_forked_child_fits_on_the_cpu_and_leaves_its_parents_gpu_alone(monkeypatch):
    """A context made in another process is not this one's to use."""
    pair = _pairs()[1:2]
    reference = _fits(pair)
    monkeypatch.setattr(dense_fit, "_gpu", (os.getpid() + 1, object()))
    assert dense_fit.fit_on() == "gpu"
    assert _bits(_fits(pair)[0]) == _bits(reference[0])


@pytest.mark.parametrize("count", [1, 2, 5, 200, 1987, 2200])
def test_the_trimming_threshold_is_numpys_quantile_to_the_bit(count):
    values = np.abs(np.random.default_rng(count).normal(size=count))
    for share in (0.5, dense_fit.KEEP_FRACTION, 0.999):
        assert dense_gpu.quantile(values, share) == float(np.quantile(values, share))


@pytest.fixture
def on_the_gpu() -> Iterator[Any]:
    if os.environ.get("SCANNER3D_TEST_GPU") != "1":
        pytest.skip("real GPU opt-in")
    pytest.importorskip("OpenGL")
    pytest.importorskip("PySide6")
    assert dense_fit.fit_on("gpu") == "gpu"
    try:
        yield dense_fit._fitting_on()
    finally:
        dense_fit.fit_on("cpu")


def _apart(frame: DenseFrame, one: DenseFit, other: DenseFit) -> float:
    """The furthest any point of the frame lies under one fit from where the other puts it."""
    moved = one.motion.apply(frame.points) - other.motion.apply(frame.points)
    return float(np.linalg.norm(moved, axis=1).max())


def test_a_fit_on_the_gpu_is_the_references_to_rounding(on_the_gpu):
    """The same restart, the same directions held back, and no point a millionth of a mm off."""
    pairs = _pairs()
    there = _fits(pairs)
    dense_fit.fit_on("cpu")
    here = _fits(pairs)
    assert here[0].restart_mm != 0.0 and here[4].held_back > 0
    for (frame, _, _), gpu, cpu in zip(pairs, there, here, strict=True):
        assert (gpu.restart_mm, gpu.held_back, gpu.edges) == (
            cpu.restart_mm,
            cpu.held_back,
            cpu.edges,
        )
        assert _apart(frame, gpu, cpu) < 1e-6
        for name in ("cost", "matched", "rms", "seen", "facing", "edges_heard", "seeded_cost"):
            assert getattr(gpu, name) == pytest.approx(getattr(cpu, name), abs=1e-9), name
        assert gpu.restart_sigmas == pytest.approx(cpu.restart_sigmas, abs=1e-6)


def test_the_gpus_partners_and_costs_are_the_cpus(on_the_gpu):
    """Each point's partner is the kd-tree's, and the costs are the reference's."""
    frame, target, _ = _pairs()[3]
    source = frame.points[frame.balanced(dense_fit.SOURCE_POINTS)]
    edges = frame.edge_sample()
    motion = Motion.identity()
    for gate in (dense_fit.FINE_GATE_MM, dense_fit.COARSE_GATE_MM):
        seen, index, along = on_the_gpu.matched(source, target, motion, gate)
        want_seen, want_index, want_along = _TheCpuBehind().matched(source, target, motion, gate)
        assert np.array_equal(seen, want_seen) and np.array_equal(index, want_index)
        assert np.abs(along - want_along)[index >= 0].max() < 1e-12
    cost, counted = on_the_gpu.costs(source, edges, target, [motion])[0]
    want_cost, want_counted = dense_fit.point_costs(source, edges, target, motion)
    assert np.array_equal(counted, want_counted)
    assert np.abs(cost - want_cost).max() < 1e-12


def test_a_round_on_the_gpu_keeps_the_edge_point_that_sits_on_the_trimming_threshold(on_the_gpu):
    """One round from many starts, among them ones whose threshold is one of the distances.

    The edge points kept are those no further than the nine-tenths quantile of
    their distances. When one more than a multiple of ten are paired, that
    quantile is one of the distances itself, and its point is kept. Found
    2026-11-12 on real pairs: a shader that took the distance again dropped
    that point, and a fit ended 0.001 mm off.
    """
    frame, target, _ = _pairs()[1]
    source = frame.points[frame.balanced(dense_fit.SOURCE_POINTS)]
    edges = frame.edge_sample()
    truth = _truth(2.8)
    starts = [
        Motion(truth.rotation, truth.translation + np.array([0.02 * k, 0.0, 0.0]))
        for k in range(-30, 31)
    ]
    gate = dense_fit.FINE_GATE_MM
    _, partner, seen, _ = on_the_gpu.place_edges(
        edges,
        target,
        np.stack([start.rotation for start in starts]),
        np.stack([start.translation for start in starts]),
        gate,
    )
    paired = (seen & (partner >= 0)).sum(axis=1)
    assert ((paired - 1) % 10 == 0).any(), "no start puts the threshold on a distance"
    there = on_the_gpu.solve(source, edges, target, starts, gate=gate, rounds=1)
    for start, gpu in zip(starts, there, strict=True):
        cpu = dense_fit._solve(source, edges, target, start, gate=gate, rounds=1)
        assert cpu is not None and gpu is not None
        moved = np.linalg.norm(cpu.motion.apply(source) - gpu.motion.apply(source), axis=1)
        assert moved.max() < 1e-9
