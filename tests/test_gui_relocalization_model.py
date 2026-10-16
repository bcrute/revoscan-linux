"""What a capture hands the relocalization: the model as the feature search reads it.

Since 2026-09-28 a Resume's (and a recovery's) search can place a view that
overlaps the scanned model only in part, from local shape, when it is given the
model as :func:`scanner3d.feature_search.view_cloud` builds it - voxel points,
descriptors, and what the model's cameras saw through. These pin the capture's
side of that: on the scipy backend every search is handed the model's feature
cloud, built once and reused while the model is unchanged (it always is while
frames are held back); on the pure-python backend, where a search already takes
longer than an answer is trusted for, it is handed none.

The decision itself is scripted here, as in the other capture tests; what it
does with the cloud is ``tests/test_relocalize_partial_overlap.py``'s subject.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import pytest

pytest.importorskip("PySide6")

from scanner3d import feature_search, gui
from scanner3d.feature_search import FeatureCloud
from scanner3d.geometry import Point, Rigid
from scanner3d.relocalize import Relocalization
from tests.fake_v4l2 import stream_kernel, stream_node
from tests.gui_harness import (
    CaptureWindow,
    accepting,
    alignments,
    capture_dir,
    clouds,
    live,
    models,
    recovery_clock,
    searches,
    tentative_clouds,
)
from tests.test_gui_pause import HERE, _run

__all__ = [
    "alignments",
    "capture_dir",
    "clouds",
    "live",
    "models",
    "recovery_clock",
    "searches",
    "stream_kernel",
    "stream_node",
    "tentative_clouds",
]

pytestmark = pytest.mark.usefixtures("searches", "recovery_clock")


def _recording(monkeypatch) -> list[object]:
    """Stand in for the decision; record the ``model`` each search was given."""
    handed: list[object] = []

    def decide(
        _segment_clouds: Sequence[Sequence[Point]],
        _segment_poses: Sequence[Rigid],
        _reference: Sequence[Point],
        **kwargs: object,
    ) -> Relocalization:
        handed.append(kwargs.get("model"))
        return accepting(HERE)

    monkeypatch.setattr(gui, "relocalize", decide)
    return handed


def test_a_resume_on_the_scipy_backend_searches_with_the_models_feature_cloud(
    stream_kernel, capture_dir: Path, live, tentative_clouds, monkeypatch
) -> None:
    """Every search gets the model's feature cloud, and it is built once, not per search."""
    live()
    handed = _recording(monkeypatch)
    built: list[int] = []
    real = feature_search.view_cloud

    def counting(*args: object, **kwargs: object) -> FeatureCloud:
        built.append(1)
        return real(*args, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(gui, "view_cloud", counting)
    window = CaptureWindow(frames=20)
    window._backend.setCurrentText("scipy")
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    assert len(handed) >= 2, "a Resume publishes only on a confirming second search"
    assert all(isinstance(model, FeatureCloud) for model in handed)
    assert all(model is handed[0] for model in handed)
    assert built == [1]
    first = handed[0]
    assert isinstance(first, FeatureCloud)
    assert first.free_space is not None


def test_a_resume_on_the_python_backend_is_handed_no_feature_cloud(
    stream_kernel, capture_dir: Path, live, tentative_clouds, monkeypatch
) -> None:
    """The principal frames alone, as before; nothing is built that would not be used."""
    live()
    handed = _recording(monkeypatch)
    window = CaptureWindow(frames=20)
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    assert len(handed) >= 2
    assert all(model is None for model in handed)


def test_the_models_feature_cloud_is_built_as_the_resume_begins(
    stream_kernel, capture_dir: Path, live, tentative_clouds, monkeypatch
) -> None:
    """Built on the search thread when the Resume begins, not by the first search (2026-09-29).

    The first search cannot start before three frames are held; building the
    model's cloud first (about 0.4 s with a hundred frames accepted) is what
    that first search would otherwise spend. It is the same cloud, built once.
    """
    live()
    handed = _recording(monkeypatch)
    held_when_built: list[int] = []
    real = feature_search.view_cloud

    def counting(*args: object, **kwargs: object) -> FeatureCloud:
        held_when_built.append(len(tentative_clouds))
        return real(*args, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(gui, "view_cloud", counting)
    window = CaptureWindow(frames=20)
    window._backend.setCurrentText("scipy")
    _run(window, stream_kernel, 20, {10: "pause", 13: "resume"})

    assert len(held_when_built) == 1
    assert held_when_built[0] < 3, "built by a search, after three frames were held"
    assert handed and all(model is handed[0] for model in handed)
