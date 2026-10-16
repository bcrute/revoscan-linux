"""The threads a capture's global searches run on (code-review item 13, 2026-10-15).

A search the capture has given up on - the operator paused, a piece was joined, a
new piece began - cannot be cancelled once a thread has picked it up. With one
worker thread the new piece's model warm-up and its first search queued behind
that search for as long as it took to finish, and ``shutdown(wait=False)`` at the
capture's end left the thread alive past the window, because the standard
library joins its pool's threads at interpreter exit whatever it was told.

These pin the replacement. Several threads, so an abandoned search and the live
one run side by side and two queued searches never wait for each other. Daemon
threads, so a search still running at the end holds nothing up. A close that
cancels what has not begun and says so in the log. And one locked cache for the
model's feature cloud, which the searches now share.

The first groups drive the production factory itself with real threads; the only
wait that is not a hand-off is the one that proves an absence. The last group
drives a whole capture through the shared harness's held executor, as every other
capture test does.
"""

from __future__ import annotations

import logging
import os
import subprocess
import sys
import textwrap
import threading
from collections.abc import Iterator
from concurrent.futures import CancelledError, Executor
from pathlib import Path
from typing import cast

import pytest

pytest.importorskip("PySide6")

from scanner3d import gui
from scanner3d.feature_search import FeatureCloud
from scanner3d.geometry import Rigid
from tests.fake_v4l2 import stream_kernel, stream_node
from tests.gui_harness import (
    CaptureWindow,
    accepting,
    alignments,
    capture_dir,
    clouds,
    decisions,
    live,
    models,
    recovery_clock,
    refusing,
    searches,
    start_capture,
    tentative_clouds,
)
from tests.test_gui_pause import frames, operating

__all__ = [
    "alignments",
    "capture_dir",
    "clouds",
    "decisions",
    "live",
    "models",
    "recovery_clock",
    "searches",
    "stream_kernel",
    "stream_node",
    "tentative_clouds",
]

THREAD_PREFIX = "scanner3d-relocalize"
#: How the capture's end begins the line it writes about outstanding work.
CLOSED = "relocalization threads closed with work outstanding"


def _search_threads() -> set[threading.Thread]:
    return {thread for thread in threading.enumerate() if thread.name.startswith(THREAD_PREFIX)}


@pytest.fixture
def gate() -> Iterator[threading.Event]:
    """What a held task waits on; opened at the end so no test can leave a thread stuck."""
    event = threading.Event()
    yield event
    event.set()


@pytest.fixture
def pool(gate: threading.Event) -> Iterator[Executor]:
    """The production factory's executor - not the harness's held one - and its clean-up."""
    executor = gui._relocalization_executor()
    yield executor
    gate.set()
    executor.shutdown(wait=True, cancel_futures=True)


# -- several searches, side by side ----------------------------------------


def test_two_queued_searches_do_not_serialise_behind_each_other(pool: Executor) -> None:
    """Each returns only once the other is running too, which one worker cannot do."""
    both_running = threading.Barrier(2, timeout=10)

    def search(name: str) -> str:
        both_running.wait()
        return name

    first = pool.submit(search, "first")
    second = pool.submit(search, "second")

    assert {first.result(timeout=15), second.result(timeout=15)} == {"first", "second"}


def test_a_search_for_a_new_piece_does_not_wait_behind_an_abandoned_one(
    pool: Executor, gate: threading.Event
) -> None:
    """The reported case: the abandoned search is running, cannot be cancelled, and is slow."""
    started = threading.Event()

    def abandoned() -> str:
        started.set()
        assert gate.wait(timeout=30)
        return "stale"

    stale = pool.submit(abandoned)
    assert started.wait(timeout=10)
    assert stale.cancel() is False, "a running search cannot be taken back"

    fresh = pool.submit(lambda: "fresh")

    assert fresh.result(timeout=10) == "fresh"
    assert not stale.done()
    gate.set()
    assert stale.result(timeout=10) == "stale"


def test_searches_run_side_by_side_up_to_the_bound_and_no_further(
    pool: Executor, gate: threading.Event
) -> None:
    bound = gui.RELOCALIZATION_WORKERS
    assert 2 <= bound <= 4
    before = _search_threads()
    lock = threading.Lock()
    running = 0
    all_running = threading.Event()

    def hold() -> str:
        nonlocal running
        with lock:
            running += 1
            if running == bound:
                all_running.set()
        assert gate.wait(timeout=30)
        return "finished"

    submitted = [pool.submit(hold) for _ in range(bound + 3)]

    assert all_running.wait(timeout=10)
    assert len(_search_threads() - before) == bound
    assert [task.running() for task in submitted] == [True] * bound + [False] * 3
    gate.set()
    assert [task.result(timeout=10) for task in submitted] == ["finished"] * (bound + 3)


# -- daemons, and a close that cancels what has not begun ------------------


def test_the_search_threads_are_daemons(pool: Executor, gate: threading.Event) -> None:
    before = _search_threads()
    started = threading.Event()

    def hold() -> None:
        started.set()
        gate.wait(timeout=30)

    pool.submit(hold)
    assert started.wait(timeout=10)

    spawned = _search_threads() - before
    assert spawned
    assert all(thread.daemon for thread in spawned)


def test_a_search_still_running_cannot_hold_the_process_open_at_exit() -> None:
    """The hang itself: a child process exits with a two-minute search still running.

    The standard library's pool joins its threads at interpreter exit whatever
    ``shutdown(wait=False)`` was told, so this child would sit here for the whole
    two minutes - and the timeout below would fail the test.
    """
    program = textwrap.dedent(
        """
        import threading, time
        from scanner3d import gui

        started = threading.Event()
        pool = gui._relocalization_executor()
        pool.submit(lambda: (started.set(), time.sleep(120)))
        assert started.wait(10)
        pool.shutdown(wait=False, cancel_futures=True)
        print("closed")
        """
    )

    completed = subprocess.run(
        [sys.executable, "-c", program],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
        env={**os.environ, "QT_QPA_PLATFORM": "offscreen"},
    )

    assert completed.returncode == 0, completed.stdout + completed.stderr
    assert "closed" in completed.stdout


def test_closing_cancels_what_has_not_begun_and_leaves_what_has_running(
    pool: Executor, gate: threading.Event
) -> None:
    bound = gui.RELOCALIZATION_WORKERS
    before = _search_threads()
    begun = threading.Semaphore(0)

    def hold() -> str:
        begun.release()
        assert gate.wait(timeout=30)
        return "finished"

    held = [pool.submit(hold) for _ in range(bound)]
    for _ in range(bound):
        assert begun.acquire(timeout=10)
    queued = [pool.submit(lambda: "never") for _ in range(2)]
    workers = _search_threads() - before

    pool.shutdown(wait=False, cancel_futures=True)

    assert all(task.cancelled() for task in queued)
    with pytest.raises(CancelledError):
        queued[0].result(timeout=1)
    assert all(task.running() for task in held), "a search already running is left alone"
    gate.set()
    assert [task.result(timeout=10) for task in held] == ["finished"] * bound
    for worker in workers:
        worker.join(timeout=10)
        assert not worker.is_alive(), "the threads wind down by themselves once the work is done"


def test_a_queued_task_its_owner_cancelled_is_skipped(
    pool: Executor, gate: threading.Event
) -> None:
    """What ``abandon_search`` does to a search that has not started."""
    bound = gui.RELOCALIZATION_WORKERS
    begun = threading.Semaphore(0)
    ran: list[str] = []

    def hold() -> None:
        begun.release()
        gate.wait(timeout=30)

    for _ in range(bound):
        pool.submit(hold)
    for _ in range(bound):
        assert begun.acquire(timeout=10)

    def wanted_task() -> str:
        ran.append("wanted")
        return "wanted"

    abandoned = pool.submit(ran.append, "abandoned")
    wanted = pool.submit(wanted_task)

    assert abandoned.cancel() is True
    gate.set()

    assert wanted.result(timeout=10) == "wanted"
    assert ran == ["wanted"]
    assert abandoned.cancelled()


def test_a_task_that_raises_is_its_futures_result_and_its_thread_carries_on(
    pool: Executor,
) -> None:
    def refuse() -> None:
        raise ValueError("no overlap")

    failed = pool.submit(refuse)
    with pytest.raises(ValueError, match="no overlap"):
        failed.result(timeout=10)

    assert pool.submit(lambda: 3).result(timeout=10) == 3


def test_nothing_is_accepted_after_shutdown(pool: Executor) -> None:
    pool.shutdown(wait=False)

    with pytest.raises(RuntimeError, match="after shutdown"):
        pool.submit(lambda: None)


# -- the model's feature cloud, shared by those threads --------------------


def test_the_feature_model_is_built_once_when_two_searches_ask_at_the_same_time() -> None:
    """The second search waits for the first's build and reads it; it does not build its own."""
    cache = gui._FeatureModelCache()
    key = (4, None)
    cloud = cast(FeatureCloud, object())
    inside = threading.Event()
    release = threading.Event()
    built: list[str] = []
    answers: dict[str, FeatureCloud | None] = {}

    def slow_build() -> FeatureCloud:
        built.append("first")
        inside.set()
        assert release.wait(timeout=30)
        return cloud

    def second_build() -> FeatureCloud:
        built.append("second")
        return cast(FeatureCloud, object())

    def ask(name: str, build) -> None:
        answers[name] = cache.get(key, build)

    first = threading.Thread(target=ask, args=("first", slow_build))
    second = threading.Thread(target=ask, args=("second", second_build))
    first.start()
    try:
        assert inside.wait(timeout=10), "the first search is inside its build"
        second.start()
        second.join(timeout=0.3)
        assert second.is_alive(), "the second search must wait for that build, not make its own"
    finally:
        release.set()
        first.join(timeout=10)
        second.join(timeout=10)

    assert built == ["first"]
    assert answers == {"first": cloud, "second": cloud}


def test_the_feature_model_cache_keeps_one_entry_and_remembers_a_failed_build() -> None:
    cache = gui._FeatureModelCache()
    calls: list[tuple[int, Rigid | None]] = []

    def builder(key: tuple[int, Rigid | None], result: FeatureCloud | None):
        def build() -> FeatureCloud | None:
            calls.append(key)
            return result

        return build

    unchanged = (3, None)
    assert cache.get(unchanged, builder(unchanged, None)) is None
    assert cache.get(unchanged, builder(unchanged, cast(FeatureCloud, object()))) is None
    assert calls == [unchanged], "a failed build is told to every search, not retried by each"

    grown = (4, Rigid.identity())
    cloud = cast(FeatureCloud, object())
    assert cache.get(grown, builder(grown, cloud)) is cloud
    assert cache.get(grown, builder(grown, None)) is cloud
    assert cache.get(unchanged, builder(unchanged, None)) is None
    assert calls == [unchanged, grown, unchanged], "one entry: the changed model replaced the last"


# -- the capture says what its close cancelled -----------------------------


def _paused_and_resumed(window: CaptureWindow, kernel_factory, delivered: int) -> None:
    kernel_factory(frames(delivered))
    operating(window, {10: "pause", 13: "resume"})
    start_capture(window)


def _closing_lines(caplog: pytest.LogCaptureFixture) -> list[str]:
    return [record.getMessage() for record in caplog.records if CLOSED in record.getMessage()]


def test_closing_the_capture_says_which_searches_it_cancelled(
    stream_kernel, capture_dir: Path, live, decisions, searches, recovery_clock, caplog
) -> None:
    """A search still waiting for a thread when the capture ends is cancelled, and said so."""
    live()
    decisions([accepting(Rigid.identity())])
    recovery_clock.step = gui.RECOVERY_SEARCH_MIN_GAP_S
    searches.immediate = False
    window = CaptureWindow(frames=30)

    with caplog.at_level(logging.INFO, logger=gui.LOG.name):
        _paused_and_resumed(window, stream_kernel, 30)

    assert searches.submitted == 1
    assert searches.shutdowns == [{"wait": False, "cancel_futures": True}]
    (line,) = _closing_lines(caplog)
    assert "cancelled before they began: 1 search;" in line
    assert line.endswith("their answers reaching nobody: none")


def test_closing_the_capture_says_which_searches_it_left_running(
    stream_kernel, capture_dir: Path, live, decisions, searches, recovery_clock, caplog
) -> None:
    """A search a thread has picked up cannot be cancelled; it finishes on its own, unheard."""
    live()
    decisions([accepting(Rigid.identity())])
    recovery_clock.step = gui.RECOVERY_SEARCH_MIN_GAP_S
    searches.immediate = False
    window = CaptureWindow(frames=30)
    seen = [0]
    begun: list[int] = []

    def pick_up(_raw: object) -> None:
        seen[0] += 1
        if seen[0] == 25 and searches.in_flight:
            begun.append(searches.begin())

    window.worker.preview.connect(pick_up)
    with caplog.at_level(logging.INFO, logger=gui.LOG.name):
        _paused_and_resumed(window, stream_kernel, 30)

    assert begun == [1]
    (line,) = _closing_lines(caplog)
    assert "cancelled before they began: none;" in line
    assert line.endswith("their answers reaching nobody: 1 search")


def test_closing_the_capture_counts_the_model_warm_up_apart_from_the_search(
    stream_kernel,
    capture_dir: Path,
    live,
    tentative_clouds,
    decisions,
    searches,
    recovery_clock,
    caplog,
) -> None:
    live()
    decisions([accepting(Rigid.identity())])
    recovery_clock.step = gui.RECOVERY_SEARCH_MIN_GAP_S
    searches.immediate = False
    window = CaptureWindow(frames=30)
    window._backend.setCurrentText("scipy")

    with caplog.at_level(logging.INFO, logger=gui.LOG.name):
        _paused_and_resumed(window, stream_kernel, 30)

    (line,) = _closing_lines(caplog)
    assert "cancelled before they began: 1 model warm-up, 1 search;" in line


def test_a_capture_with_nothing_outstanding_says_nothing_about_its_search_threads(
    stream_kernel, capture_dir: Path, live, decisions, searches, recovery_clock, caplog
) -> None:
    """Searches that all ran to the end leave nothing to report."""
    live()
    decisions([refusing("no overlap")])
    recovery_clock.step = gui.RECOVERY_SEARCH_MIN_GAP_S
    window = CaptureWindow(frames=30)

    with caplog.at_level(logging.INFO, logger=gui.LOG.name):
        _paused_and_resumed(window, stream_kernel, 30)

    assert searches.submitted >= 1
    assert searches.shutdowns == [{"wait": False, "cancel_futures": True}]
    assert _closing_lines(caplog) == []
