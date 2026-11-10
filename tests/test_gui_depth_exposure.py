"""The desktop application's depth-exposure choice, from the control to the wire.

A 20 ms capture - the scanner's power-on value, and the default - must be the
capture this window always ran: no session, no wait, no control, the same
stream call. A shorter one must send exactly the sequence ``scanner3d sweep
--exposure-ms`` was proven with, on the capture's own streaming descriptor, and
only after the preview it replaced has closed every stream and the quiet window
has passed. Whatever ends the capture - its frame count, Stop, an error - the
20 ms restore goes out before STREAMOFF and is read back once the scanner has
settled; one that cannot be verified raises a banner and holds every further
capture until the operator says the scanner has been power-cycled.

Nothing here opens a device. The capture is the real
:meth:`~scanner3d.gui.ScannerWindow._start_capture` on the shared stand-in
window, its stream the real :func:`~scanner3d.v4l2_stream.stream_frames` over
the scripted fake driver, and the scanner's side of the extension-unit mailbox
the :class:`~tests.test_depth_exposure.FakeMini` the command-line tests use -
through the same :class:`~tests.test_depth_exposure.Rig`, so the two front ends
are held to one timeline.
"""

from __future__ import annotations

import dataclasses
import errno
import json
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

import pytest

pytest.importorskip("PySide6")

from scanner3d import config as config_module
from scanner3d import depth_exposure, gui, v4l2_stream
from scanner3d.config import (
    DEFAULT_DEPTH_EXPOSURE_MS,
    config_path,
    configured_depth_exposure_ms,
)
from scanner3d.depth_exposure import BASELINE, DepthExposureRefused, UsbIdentityUnavailable
from scanner3d.geometry import Rigid
from scanner3d.gui import (
    COLOUR_OFF_FOR_EXPOSURE,
    COLOUR_THREAD_NAME,
    EXPOSURE_ACKNOWLEDGE_TITLE,
    EXPOSURE_CLOSE_WAIT_MS,
    CaptureFrameNotWritten,
    DepthExposureNotVerified,
    ScannerWindow,
)
from scanner3d.project import read_project
from scanner3d.v4l2_capture import EXPECTED_FRAME_BYTES, VIDIOC_STREAMOFF, VIDIOC_STREAMON
from tests.conftest import REAL_SERIAL
from tests.fake_v4l2 import stream_kernel, stream_node, whole_frame
from tests.gui_harness import (
    CaptureWindow,
    FakeAction,
    FakeExposureChoice,
    FakeLabel,
    FakeStatusBar,
    FakeWorker,
    accepting,
    alignments,
    capture_dir,
    clouds,
    decisions,
    live,
    models,
    recovery_clock,
    searches,
    start_capture,
    tentative_clouds,
)
from tests.qt_offscreen import qt_app
from tests.test_depth_exposure import (
    POWER_CYCLE,
    Rig,
    _before_stream,
    _in_stream_restore,
    _post_quiet,
    _requested_buffers,
)

__all__ = [
    "alignments",
    "capture_dir",
    "clouds",
    "decisions",
    "live",
    "models",
    "qt_app",
    "recovery_clock",
    "searches",
    "stream_kernel",
    "stream_node",
    "tentative_clouds",
]

#: What the capture tells the window about the exposure, in order, on a
#: capture that verified and restored: preparing, settling, settled (the status
#: withdrawn), restoring, and withdrawn again once the scanner has read back.
HAPPY_STATES = [
    "PREPARING THE 10 ms EXPOSURE",
    "SETTLING THE 10 ms EXPOSURE",
    None,
    "RESTORING THE 20 ms EXPOSURE",
    None,
]


@pytest.fixture
def rig(monkeypatch, stream_kernel, tmp_path: Path) -> Rig:
    """The fake scanner behind both doors, and ``live_seams`` pointed at it."""
    return Rig(monkeypatch, stream_kernel, tmp_path)


@pytest.fixture
def dialogs(monkeypatch) -> dict[str, list[str]]:
    """Every message box the window raises, recorded instead of shown."""
    shown: dict[str, list[str]] = {"warning": [], "critical": []}

    class FakeMessageBox:
        @staticmethod
        def warning(_parent: object, _title: str, text: str) -> None:
            shown["warning"].append(text)

        @staticmethod
        def critical(_parent: object, _title: str, text: str) -> None:
            shown["critical"].append(text)

    monkeypatch.setattr(gui, "QMessageBox", FakeMessageBox)
    return shown


@pytest.fixture
def no_colour(monkeypatch) -> None:
    """Fail the test if a shorter-exposure capture builds a colour pump at all."""

    def forbidden(*_args: object, **_kwargs: object) -> object:
        raise AssertionError("a shorter-exposure capture must not pump the colour camera")

    monkeypatch.setattr(gui, "ColourPump", forbidden)


class Bus:
    """The USB bus as the window lists it: the rig's one scanner, until a test moves it."""

    def __init__(self) -> None:
        self.devices: list[SimpleNamespace] = [self.scanner(26)]

    @staticmethod
    def scanner(
        devnum: int, *, serial: str = REAL_SERIAL, usb_path: str = "1-1"
    ) -> SimpleNamespace:
        return SimpleNamespace(
            serial=serial,
            bus_number=1,
            device_number=devnum,
            usb_path=usb_path,
            vendor_id=0x2207,
            product_id=0x110C,
            usb_speed_label="480 Mb/s",
        )

    def replug(self) -> None:
        """Unplugged and plugged back in: the same port, the next device number."""
        self.devices = [
            self.scanner(device.device_number + 1, serial=device.serial, usb_path=device.usb_path)
            for device in self.devices
        ]

    def unplug(self) -> None:
        self.devices = []


@pytest.fixture(autouse=True)
def bus(monkeypatch) -> Bus:
    """What the window sees on the USB bus, for every test here: the real bus is this machine's."""
    state = Bus()
    monkeypatch.setattr(gui, "find_scanners", lambda *_args, **_kwargs: tuple(state.devices))
    return state


def window_at(exposure_ms: int, frames: int = 20) -> CaptureWindow:
    """A capture stand-in aimed at the rig's scanner, at ``exposure_ms``."""
    return CaptureWindow(frames=frames, serial=REAL_SERIAL, exposure_ms=exposure_ms)


def states(window: CaptureWindow) -> list[str | None]:
    """The exposure states the capture published, by title; ``None`` is a withdrawal."""
    return [
        None if status is None else cast(gui.ScanStatus, status).title
        for (status,) in window.worker.exposure_state.emitted
    ]


def record_of(window: CaptureWindow) -> dict:
    """The detailed record written beside the frames."""
    assert window._capture_dir is not None
    return json.loads((window._capture_dir / depth_exposure.RECORD_NAME).read_text())


def project_record(window: CaptureWindow) -> dict:
    """The record the project file carries, as ``scanner3d sweep`` writes it."""
    assert window._capture_dir is not None
    return cast(dict, read_project(window._capture_dir).capture["depth_exposure"])


def fail(window: CaptureWindow, error: BaseException) -> None:
    """What the worker thread does with an exception: hand its text to ``_fail``.

    The harness lets a job's exception escape on purpose, so a test that wants
    the window's answer to it makes the call :class:`~scanner3d.gui.Worker`
    would have made.
    """
    window._fail(f"Traceback (most recent call last):\n{type(error).__name__}: {error}")


def scan_folders(root: Path) -> list[Path]:
    namespace = root / gui.CAPTURE_PREFIX
    return sorted(namespace.iterdir()) if namespace.is_dir() else []


def held(window: CaptureWindow) -> str | None:
    """What holds further captures, read fresh: every call can change it."""
    return window._exposure_unrestored


def held_in(window: ScannerWindow) -> str | None:
    """The same, for a real window."""
    return window._exposure_unrestored


def banner_shown(window: CaptureWindow) -> bool:
    return window._exposure_alert.visible


def replaced_stream(window: CaptureWindow) -> object:
    return window._previous_stream


# -- the control ---------------------------------------------------------------


def test_the_control_offers_every_accepted_exposure_with_the_power_on_one_first(
    qt_app,
) -> None:
    del qt_app
    choice = gui.depth_exposure_choice()

    offered = [choice.itemData(index) for index in range(choice.count())]
    assert offered == sorted(depth_exposure.TIMINGS_US, reverse=True)
    assert offered[0] == depth_exposure.POWER_ON_EXPOSURE_US
    assert choice.itemText(0) == "20 ms (power-on)"
    assert "10 ms" in [choice.itemText(index) for index in range(choice.count())]
    for value in offered:
        assert depth_exposure.requested_exposure_us(value / 1000) == value
    assert "preview always runs at 20 ms" in choice.toolTip()
    assert "colour camera is off" in choice.toolTip()


def test_the_window_opens_on_the_stated_exposure_or_the_default_and_falls_back_to_20_ms(
    qt_app,
) -> None:
    del qt_app
    window = CaptureWindow(frames=30)
    window._exposure_choice = gui.depth_exposure_choice()  # type: ignore[assignment]
    load = ScannerWindow._load_depth_exposure
    chosen = ScannerWindow._depth_exposure_us

    # Nothing stated: the default, the same one `scanner3d sweep` uses.
    load(cast(ScannerWindow, window))
    assert chosen(cast(ScannerWindow, window)) == DEFAULT_DEPTH_EXPOSURE_MS * 1000 == 10000

    path = config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("[captures]\ndepth_exposure_ms = 14\n", encoding="utf-8")
    load(cast(ScannerWindow, window))
    assert chosen(cast(ScannerWindow, window)) == 14000

    # A stated 20 is honoured as 20: the one way to keep the power-on exposure
    # now that the default is shorter.
    path.write_text("[captures]\ndepth_exposure_ms = 20\n", encoding="utf-8")
    load(cast(ScannerWindow, window))
    assert chosen(cast(ScannerWindow, window)) == 20000

    # A value the control would refuse opens the window at the value that
    # sends nothing - not at the default - rather than stopping it opening.
    path.write_text("[captures]\ndepth_exposure_ms = 25\n", encoding="utf-8")
    load(cast(ScannerWindow, window))
    assert chosen(cast(ScannerWindow, window)) == 20000


def test_remember_records_the_exposure_in_the_config_file_and_says_so(dialogs) -> None:
    window = CaptureWindow(frames=30, exposure_ms=10)

    ScannerWindow._remember_depth_exposure(cast(ScannerWindow, window))

    assert configured_depth_exposure_ms() == 10
    assert "[captures]\ndepth_exposure_ms = 10\n" in config_path().read_text(encoding="utf-8")
    assert any("capture depth exposure 10 ms recorded in" in line for line in window.logged)
    assert any("recorded in" in message for message in window._status.messages)
    ScannerWindow._remember_depth_exposure(cast(ScannerWindow, window))
    assert any("already recorded in" in line for line in window.logged)
    assert dialogs == {"warning": [], "critical": []}


def test_the_control_is_fixed_while_a_job_runs() -> None:
    """``_busy`` is the one place every job's start and end pass through."""
    choice = FakeExposureChoice(10000)
    remember = FakeAction()
    window = SimpleNamespace(
        _capture_action=FakeAction(),
        _recon_action=FakeAction(),
        _preview_action=FakeAction(),
        _stop_action=FakeAction(),
        _exposure_choice=choice,
        _remember_exposure=remember,
        _end_job_progress=lambda: None,
        _end_pause=lambda: None,
    )

    ScannerWindow._busy(cast(ScannerWindow, window), True)
    assert (choice.enabled, remember.enabled) == (False, False)
    ScannerWindow._busy(cast(ScannerWindow, window), False)
    assert (choice.enabled, remember.enabled) == (True, True)


# -- 20 ms: the capture this window always ran ----------------------------------


def test_a_20_ms_capture_builds_no_session_sends_nothing_and_streams_as_before(
    monkeypatch, stream_kernel, capture_dir: Path, live
) -> None:
    """No session, no XU request, no wait, and the same stream call key for key."""
    live()

    def forbidden(*_args: object, **_kwargs: object) -> object:
        raise AssertionError("a 20 ms capture must never reach for the exposure control")

    monkeypatch.setattr(depth_exposure, "live_seams", forbidden)
    monkeypatch.setattr(gui, "DepthExposureSession", forbidden)
    monkeypatch.setattr(ScannerWindow, "_await_previous_stream_closed", forbidden)
    kernel = stream_kernel(tuple(whole_frame(0x40 + n, buffer_index=n % 4) for n in range(6)))
    calls: list[dict[str, object]] = []
    real = v4l2_stream.stream_frames

    def spy(**kwargs: object) -> v4l2_stream.StreamResult:
        calls.append(kwargs)
        return real(**kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(v4l2_stream, "stream_frames", spy)
    window = CaptureWindow(frames=6)

    start_capture(window)

    (call,) = calls
    assert set(call) == {
        "frames",
        "decimate",
        "duration_s",
        "on_frame",
        "after_frame",
        "on_delivery",
        "should_stop",
    }
    assert _requested_buffers(kernel) == [4, 0]
    assert len(window.frames_on_disk()) == 6
    assert window.worker.exposure_state.emitted == []
    assert "depth_exposure" not in read_project(cast(Path, window._capture_dir)).capture
    assert not (cast(Path, window._capture_dir) / depth_exposure.RECORD_NAME).exists()
    assert held(window) is None
    assert window._colour_view.text == ""
    assert "Depth exposure" not in window.report


# -- 10 ms: the planned controls, on the streaming descriptor --------------------


def test_a_10_ms_capture_sends_the_planned_controls_in_order_on_the_streaming_fd(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """Baseline read; write and readback at the first delivery; restore before STREAMOFF."""
    live()
    kernel = rig.stream(20)
    window = window_at(10)

    start_capture(window)

    # The reference driver's queue depth, which its settle rule was sized for.
    assert _requested_buffers(kernel) == [8, 0]
    stream_fd = rig.stream_fd
    assert stream_fd is not None and stream_fd not in (900, 901)
    assert rig.sequence() == [
        *_before_stream(),
        ("open", 900),
        ("read", 900),
        ("v4l2", "STREAMON", stream_fd),
        ("set", stream_fd, "frame_time", 20000),
        ("set", stream_fd, "exposure_time", 10000),
        ("read", stream_fd),
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    # Every setting went on the descriptor that was streaming at the time.
    assert {event[1] for event in rig.writes()} == {stream_fd}
    timeline = rig.timeline
    first_write = timeline.index(("set", stream_fd, "exposure_time", 10000))
    restore = timeline.index(("set", stream_fd, "exposure_time", 20000))
    assert timeline.index(("dq", 1)) < first_write < timeline.index(("dq", 2))
    assert timeline.index(("dq", 20)) < restore < timeline.index(("v4l2", "STREAMOFF", stream_fd))
    assert rig.mini.settings == dict(BASELINE)

    # Deliveries 0-12 were discarded; 13-19 are the scan, byte for byte.
    written = [path.read_bytes() for path in window.frames_on_disk()]
    assert written == [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in range(13, 20)]
    assert window.completed and window.stopped == 0

    for record in (project_record(window), record_of(window)):
        assert record["requested_exposure_us"] == 10000
        assert record["baseline_readback"] == dict(BASELINE)
        assert record["applied"]["readback"] == {**BASELINE, "exposure_time": 10000}
        assert record["applied"]["readback_verified"] is True
        assert record["applied"]["at_delivery"] == 0
        assert record["settle"]["discarded_deliveries"] == list(range(13))
        assert record["settle"]["first_keepable_delivery"] == 13
        assert record["restoration"]["outcome"] == "in_stream_verified"
        assert record["restoration"]["post_quiet"]["restore_written"] is False
    assert record_of(window)["usb_stop_boundary"] is not None
    assert "usb_stop_boundary" not in project_record(window)

    assert states(window) == HAPPY_STATES
    assert window._colour_view.text == COLOUR_OFF_FOR_EXPOSURE
    assert window.awaited_serials == [REAL_SERIAL]
    # The diagnostic journal names the settle discards as such, never as
    # ordinary running frames, and says where the readbacks are.
    journal = [
        json.loads(line)
        for line in (cast(Path, window._capture_dir) / "diagnostics" / "capture-evidence.jsonl")
        .read_text()
        .splitlines()
    ]
    modes = [event["mode"] for event in journal if event["event"] == "delivery"]
    assert modes == ["exposure_settle"] * 13 + ["running"] * 7
    assert journal[0]["metadata"]["depth_exposure"]["requested_us"] == 10000
    assert journal[0]["metadata"]["depth_exposure"]["readbacks_in"] == depth_exposure.RECORD_NAME
    report = window.report
    assert "Depth exposure 10 ms for this capture's own stream only" in report
    assert "written on the capture's own stream at delivery 0 and read back" in report
    assert "settle: 13 deliveries discarded (0-12); frames kept from delivery 13" in report
    assert "restoration: in_stream_verified" in report
    assert window._exposure_session is None
    assert held(window) is None
    assert banner_shown(window) is False
    assert dialogs == {"warning": [], "critical": []}


def test_the_exposure_is_read_once_and_a_control_moved_mid_capture_changes_nothing(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    live()
    rig.stream(20)
    window = window_at(10)
    window.worker.saved.connect(lambda _saved: window._exposure_choice.setCurrentIndex(0))

    start_capture(window)

    assert rig.writes()[1][2:] == ("exposure_time", 10000)
    assert rig.writes()[-1][2:] == ("exposure_time", 20000)
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"


def test_the_preview_closes_its_streams_and_the_quiet_window_passes_before_any_control(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """Preview stream closed, colour grab ended, THEN the quiet window, THEN the first read.

    The preview is a separate stream that the capture has only just asked to
    stop, and its colour grabber opens and closes RGB streams of its own. A
    control sent shortly after any stream closes is what hung the scanner, so
    both must be gone before the quiet window that precedes the first control
    even starts.
    """
    live()
    rig.stream(20)
    closed = threading.Event()

    class Preview:
        def wait(self, msec: int) -> bool:  # Qt's name
            rig.timeline.append(("preview stream closed", msec))
            closed.set()
            return True

    def last_colour_grab() -> None:
        # Still grabbing after the preview's depth stream has closed, as a
        # grab waiting out its own deadline is.
        closed.wait(5.0)
        time.sleep(0.2)
        rig.timeline.append(("colour grab ended",))

    grabber = threading.Thread(target=last_colour_grab, name=COLOUR_THREAD_NAME, daemon=True)
    grabber.start()
    window = window_at(10)
    window._previous_stream = Preview()

    start_capture(window)
    grabber.join()

    sequence = rig.sequence()
    assert sequence[:6] == [
        # Asked a slice at a time, so a Stop would be heard; this one ends in the first.
        ("preview stream closed", round(gui.STOP_POLL_S * 1000)),
        ("colour grab ended",),
        *_before_stream(),
        ("open", 900),
    ]
    assert sequence[6] == ("read", 900)
    # The first request of any kind on the extension unit is the baseline
    # read's, on the control descriptor, after the quiet window.
    assert rig.mini.wire[0][0] == 900
    assert replaced_stream(window) is None
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"


@pytest.mark.parametrize("still_running", ["preview stream", "colour grabber", "firmware read"])
def test_a_stream_that_has_not_closed_refuses_the_capture_before_anything_is_sent(
    monkeypatch, rig: Rig, capture_dir: Path, live, no_colour, dialogs, still_running: str
) -> None:
    live()
    kernel = rig.stream(20)
    monkeypatch.setattr(gui, "PREVIOUS_STREAM_CLOSE_S", 0.3)
    window = window_at(10)
    release = threading.Event()
    grabber: threading.Thread | None = None

    class StillRunning:
        def wait(self, msec: int) -> bool:  # Qt's name
            rig.timeline.append((f"{still_running} still running", msec))
            return False

    if still_running == "preview stream":
        window._previous_stream = StillRunning()
    elif still_running == "firmware read":
        window._firmware_worker = StillRunning()  # type: ignore[attr-defined]
    else:
        grabber = threading.Thread(target=release.wait, name=COLOUR_THREAD_NAME, daemon=True)
        grabber.start()

    try:
        with pytest.raises(DepthExposureRefused, match="nothing was sent to the scanner") as caught:
            start_capture(window)
    finally:
        release.set()
        if grabber is not None:
            grabber.join()

    # A wait is taken in slices, so a thread that never finishes is asked once
    # per slice of the budget (two, at 0.3 s) and not once for all of it. The
    # colour grabber is polled, not asked.
    slices = math.ceil(gui.PREVIOUS_STREAM_CLOSE_S / gui.STOP_POLL_S)
    asked = [event for event in rig.timeline if event[0] == f"{still_running} still running"]
    assert rig.timeline == asked
    assert len(asked) == (0 if still_running == "colour grabber" else slices)
    assert all(event[1] == round(gui.STOP_POLL_S * 1000) for event in asked)
    assert rig.mini.wire == [] and kernel.calls == []
    fail(window, caught.value)
    # No write was made, so there is nothing to restore and nothing is held.
    assert held(window) is None
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert project_record(window)["restoration"]["outcome"] == "no_write_issued"
    assert len(dialogs["critical"]) == 1 and POWER_CYCLE not in dialogs["critical"][0]


def test_a_scanner_still_reenumerating_after_the_preview_is_waited_out_once_more(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """The preview's close re-enumerates the scanner; a capture that started inside
    that moment has sent nothing, and waits the whole quiet window again."""
    live()
    rig.stream(20)
    rig.quiet_errors[1] = UsbIdentityUnavailable("synthetic: the identity changed in the window")
    window = window_at(10)

    start_capture(window)

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.sequence()[:7] == [
        ("witness", 1),
        ("quiet",),
        ("witness", 2),
        ("quiet",),
        ("witness", 3),
        ("open", 900),
        ("read", 900),
    ]
    assert "still re-enumerating" in window.report
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"
    assert window.completed


def test_a_baseline_that_is_not_the_power_on_one_is_refused_without_a_write_or_a_stream(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """A scanner left at 10 ms by an earlier run is found, not written to, and not retried."""
    live()
    kernel = rig.stream(20)
    rig.mini.settings["exposure_time"] = 10000
    window = window_at(10)

    with pytest.raises(DepthExposureRefused, match="No setting was written") as caught:
        start_capture(window)

    assert rig.sequence() == [*_before_stream(), ("open", 900), ("read", 900), ("close", 900)]
    assert rig.writes() == [] and kernel.count(VIDIOC_STREAMON) == 0
    fail(window, caught.value)
    assert "power-cycle the scanner" in dialogs["critical"][0]
    # Nothing was written by THIS capture, so it holds nothing; the refusal
    # itself is what tells the operator to power-cycle.
    assert held(window) is None
    assert record_of(window)["baseline_readback"]["exposure_time"] == 10000


def test_a_shorter_exposure_needs_one_identified_scanner_and_enough_frames(
    rig: Rig, capture_dir: Path, dialogs
) -> None:
    """Refused before a folder exists or the preview is touched."""
    kernel = rig.stream(20)

    unidentified = CaptureWindow(frames=20, serial=None, exposure_ms=10)
    start_capture(unidentified)
    too_short = CaptureWindow(frames=13, serial=REAL_SERIAL, exposure_ms=10)
    start_capture(too_short)

    assert "needs one identified scanner" in dialogs["warning"][0]
    assert "at least 14 are needed" in dialogs["warning"][1]
    assert scan_folders(capture_dir) == []
    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert unidentified._preview_action.checks == [] and too_short._preview_action.checks == []


# -- restoration, whatever ends the capture ---------------------------------------


def test_stop_restores_in_the_stream_and_ends_as_a_stop(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    live()
    rig.stream(20)
    window = window_at(10)
    window.worker.saved.connect(lambda saved: window._stop() if saved == 3 else None)

    start_capture(window)

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    assert ("dq", 17) not in rig.timeline
    assert window.stopped == 1 and window.completed == []
    assert "Stopped. 3 frames were already written" in window.report
    assert rig.mini.settings == dict(BASELINE)
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"
    assert states(window)[-2:] == ["RESTORING THE 20 ms EXPOSURE", None]
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


def test_stop_while_the_preview_closes_sends_nothing_at_all(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """Stop lands before the quiet window has begun: not even a read is made."""
    live()
    kernel = rig.stream(20)
    window = window_at(10)

    def stop_while_preparing(status: object) -> None:
        if isinstance(status, gui.ScanStatus) and status.title.startswith("PREPARING"):
            window._stop()

    window.worker.exposure_state.connect(stop_while_preparing)

    start_capture(window)

    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert window.stopped == 1
    assert record_of(window)["baseline_readback"] is None
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


def test_stop_during_the_quiet_window_writes_nothing_and_opens_no_stream(
    monkeypatch, rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """Stop lands while the capture waits for the scanner to settle.

    The window is sysfs only - nothing is sent in it - so Stop ends it: no
    control descriptor is opened for the baseline read, nothing is written and
    no stream is opened for a capture the operator has abandoned. (The window
    used to run on to the end of the read, because nothing could interrupt it;
    code review 2026-10-15, item 14.)
    """
    live()
    kernel = rig.stream(20)
    window = window_at(10)

    def stop_then_wait(witness: object) -> None:
        window._stop()
        rig.seams.quiet_stop(witness)

    stopping = dataclasses.replace(rig.seams, quiet_stop=stop_then_wait)
    monkeypatch.setattr(depth_exposure, "live_seams", lambda: stopping)

    start_capture(window)

    # The first witness and the window itself; not the boundary witness, not a
    # descriptor, not a read.
    assert rig.sequence() == [("witness", 1), ("quiet",)]
    assert rig.writes() == [] and rig.mini.wire == [] and kernel.calls == []
    assert window.stopped == 1 and window.completed == []
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert "no setting was written" in window.report
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


def test_the_quiet_window_is_observed_a_slice_at_a_time_and_stop_ends_it_at_the_next(
    monkeypatch, rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """The real six-second window, over a witness that presses Stop in its third request.

    Asked three times for one slice each, and not once for six seconds: a Stop
    pressed in the window is heard within a quarter of a second of it. Nothing
    at all reaches the scanner.
    """
    live()
    kernel = rig.stream(20)
    window = window_at(10)
    asked: list[tuple[str, float]] = []

    class StoppingWitness:
        def __init__(self) -> None:
            self.report: dict[str, Any] = {"observations": []}

        def observe(self, phase: str, seconds: float) -> None:
            asked.append((phase, seconds))
            if len(asked) == 3:
                window._stop()

    seams = dataclasses.replace(
        rig.seams,
        witness=lambda _serial: StoppingWitness(),
        quiet_stop=depth_exposure.quiet_stop_observation,
    )
    monkeypatch.setattr(depth_exposure, "live_seams", lambda: seams)

    start_capture(window)

    assert len(asked) == 3
    assert {phase for phase, _ in asked} == {"quiet_stop_boundary"}
    assert all(0 < seconds <= gui.STOP_POLL_S for _, seconds in asked)
    assert window.stopped == 1 and window.completed == []
    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


def test_stop_between_the_two_attempts_to_prepare_is_heard_before_the_second(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """The retry waits the whole window again; a Stop pressed before it spares the operator that."""
    live()
    kernel = rig.stream(20)
    rig.quiet_errors[1] = UsbIdentityUnavailable("synthetic: the identity changed in the window")
    window = window_at(10)
    window.worker.progress.connect(
        lambda text: window._stop() if "still re-enumerating" in str(text) else None
    )

    start_capture(window)

    assert rig.sequence() == [("witness", 1), ("quiet",)]
    assert rig.mini.wire == [] and kernel.calls == []
    assert window.stopped == 1 and window.completed == []
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


@pytest.mark.parametrize("still_running", ["preview stream", "firmware read"])
def test_stop_while_a_thread_is_still_closing_is_heard_within_a_slice(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs, still_running: str
) -> None:
    """The waits for the preview and the startup firmware read are sliced, not 20 s unbroken.

    Stop is pressed during the third slice of a wait that would otherwise run
    for the whole of ``PREVIOUS_STREAM_CLOSE_S``: the thread is asked three
    times, and the capture then stops having sent and opened nothing.
    """
    live()
    kernel = rig.stream(20)
    window = window_at(10)
    asked: list[int] = []

    class StillClosing:
        def wait(self, msec: int) -> bool:  # Qt's name
            asked.append(msec)
            if len(asked) == 3:
                window._stop()
            return False

    if still_running == "preview stream":
        window._previous_stream = StillClosing()
    else:
        window._firmware_worker = StillClosing()  # type: ignore[attr-defined]

    start_capture(window)

    assert asked == [round(gui.STOP_POLL_S * 1000)] * 3
    assert window.stopped == 1 and window.completed == []
    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


def test_stop_while_a_colour_grab_is_still_ending_is_heard_at_the_next_look(
    monkeypatch, rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    live()
    kernel = rig.stream(20)
    window = window_at(10)
    looks: list[int] = []

    def grabbing() -> bool:
        looks.append(len(looks) + 1)
        if len(looks) == 3:
            window._stop()
        return True

    monkeypatch.setattr(gui, "_colour_grabber_running", grabbing)

    start_capture(window)

    assert looks == [1, 2, 3]
    assert window.stopped == 1 and window.completed == []
    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert record_of(window)["restoration"]["outcome"] == "no_write_issued"
    assert held(window) is None
    assert dialogs == {"warning": [], "critical": []}


def test_the_stop_aware_seams_act_only_while_a_check_is_armed(rig: Rig) -> None:
    """The restore after a Stop runs the same witnesses, and must run them whole."""
    seams = gui._stop_aware_seams(rig.seams)
    witness = seams.witness(REAL_SERIAL)
    seen = len(witness.report["observations"])

    def pressed() -> None:
        raise gui.Stopped

    # Disarmed: passed straight through, in one piece.
    witness.observe("after_final_control_close", 2.0)
    seams.quiet_stop(witness)
    assert [event for event in rig.timeline if event[0] == "observe"] == [
        ("observe", "after_final_control_close", 2.0)
    ]
    assert ("quiet",) in rig.timeline
    assert len(witness.report["observations"]) == seen + 1

    # Armed with a check that says Stop: neither goes ahead.
    rig.timeline.clear()
    armed = gui._STOP_CHECK.set(pressed)
    try:
        with pytest.raises(gui.Stopped):
            witness.observe("quiet_stop_boundary", 6.0)
        with pytest.raises(gui.Stopped):
            seams.quiet_stop(witness)
    finally:
        gui._STOP_CHECK.reset(armed)
    assert rig.timeline == []

    # Armed with a check that never fires: the same time, in equal slices.
    armed = gui._STOP_CHECK.set(lambda: None)
    try:
        witness.observe("quiet_stop_boundary", 6.0)
    finally:
        gui._STOP_CHECK.reset(armed)
    slices = [event for event in rig.timeline if event[0] == "observe"]
    assert len(slices) == math.ceil(depth_exposure.QUIET_STOP_S / gui.STOP_POLL_S)
    assert sum(event[2] for event in slices) == pytest.approx(depth_exposure.QUIET_STOP_S)
    assert max(event[2] for event in slices) <= gui.STOP_POLL_S


def test_slicing_the_quiet_window_does_not_change_what_it_judges() -> None:
    """The real boundary over a witness that reads the identity every 50 ms, sliced.

    The window passes on rows of one present, unchanged identity for its last
    two seconds; a few extra readings at the slice boundaries must not stand in
    the way of that, nor a change inside the last two seconds go unseen.
    """
    clock = {"now": 0.0}

    class ReadingWitness:
        def __init__(self, devnum_changes_at: float | None = None) -> None:
            self.serial = REAL_SERIAL
            self.change_at = devnum_changes_at
            self.report: dict[str, Any] = {"observations": []}

        def observe(self, phase: str, seconds: float) -> None:
            deadline = clock["now"] + seconds
            while True:
                changed = self.change_at is not None and clock["now"] >= self.change_at
                self.report["observations"].append(
                    {
                        "monotonic_s": clock["now"],
                        "snapshot": {
                            "present": True,
                            "idVendor": depth_exposure.MINI_USB_ID[0],
                            "idProduct": depth_exposure.MINI_USB_ID[1],
                            "serial": REAL_SERIAL,
                            "busnum": "1",
                            "devnum": "27" if changed else "26",
                            "dev": "189,25",
                        },
                    }
                )
                remaining = deadline - clock["now"]
                if remaining <= 0:
                    return
                clock["now"] += min(depth_exposure.IDENTITY_POLL_S, remaining)

    def seams_for(witness: ReadingWitness) -> depth_exposure.DeviceSeams:
        live = depth_exposure.live_seams()
        return dataclasses.replace(
            live,
            witness=lambda _serial: witness,
            quiet_stop=depth_exposure.quiet_stop_observation,
        )

    armed = gui._STOP_CHECK.set(lambda: None)
    try:
        steady = ReadingWitness()
        sliced = gui._stop_aware_seams(seams_for(steady))
        sliced.quiet_stop(sliced.witness(REAL_SERIAL))
        assert steady.report["settled_for_readback"] is True
        assert len(steady.report["observations"]) > 100

        # Re-enumerating a second before the end of the window is not stable.
        clock["now"] = 0.0
        moving = ReadingWitness(devnum_changes_at=5.0)
        sliced = gui._stop_aware_seams(seams_for(moving))
        with pytest.raises(UsbIdentityUnavailable):
            sliced.quiet_stop(sliced.witness(REAL_SERIAL))
        assert moving.report["settled_for_readback"] is False
    finally:
        gui._STOP_CHECK.reset(armed)


def test_a_sliced_wait_returns_as_soon_as_what_it_waits_for_has_happened() -> None:
    worker = FakeWorker()
    asked: list[int] = []

    def finished(msec: int) -> bool:
        asked.append(msec)
        return len(asked) == 4

    assert gui._wait_unless_stopped(cast(gui.Worker, worker), finished, 20.0) is True
    assert asked == [round(gui.STOP_POLL_S * 1000)] * 4


def test_a_sliced_wait_gives_up_after_its_budget_of_slices() -> None:
    worker = FakeWorker()
    asked: list[int] = []

    def never(msec: int) -> bool:
        asked.append(msec)
        return False

    assert gui._wait_unless_stopped(cast(gui.Worker, worker), never, 1.0) is False
    assert len(asked) == 4
    # A budget shorter than one slice still asks once.
    asked.clear()
    assert gui._wait_unless_stopped(cast(gui.Worker, worker), never, 0.01) is False
    assert len(asked) == 1


def test_a_sliced_wait_does_not_begin_once_stop_has_been_pressed() -> None:
    worker = FakeWorker()
    worker.cancel()
    asked: list[int] = []

    def never(msec: int) -> bool:
        asked.append(msec)
        return False

    assert gui._wait_unless_stopped(cast(gui.Worker, worker), never, 20.0) is False
    assert asked == []


def test_an_error_mid_capture_still_restores_before_streamoff(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    live()
    rig.stream(20, inject_at=16, inject=RuntimeError("synthetic failure inside the stream"))
    window = window_at(10)

    with pytest.raises(RuntimeError, match="synthetic failure") as caught:
        start_capture(window)

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    assert rig.mini.settings == dict(BASELINE)
    record = record_of(window)
    assert record["restoration"]["outcome"] == "in_stream_verified"
    assert record["restoration"]["in_stream"]["ended_by"].startswith("RuntimeError")
    fail(window, caught.value)
    assert held(window) is None
    assert dialogs["critical"] == ["RuntimeError: synthetic failure inside the stream"]


def test_a_disk_that_refuses_a_frame_with_eio_is_not_mistaken_for_a_usb_fault(
    monkeypatch, rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """EIO from a disk is spelt like EIO from the wire; the restore must still go out."""
    live()
    rig.stream(20)
    real_write = Path.write_bytes

    def write_bytes(self: Path, data: bytes) -> int:
        if self.name.startswith("frame_"):
            raise OSError(errno.EIO, "synthetic disk error")
        return real_write(self, data)

    monkeypatch.setattr(Path, "write_bytes", write_bytes)
    window = window_at(10)

    with pytest.raises(CaptureFrameNotWritten, match="could not be written"):
        start_capture(window)

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.sequence()[-len(_post_quiet(restore=False)) - 4 :] == [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert record_of(window)["first_transport_fault"] is None
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"


def test_an_exposure_the_scanner_does_not_take_fails_the_capture_and_is_restored(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    live()
    rig.stream(20)
    rig.mini.apply = lambda fd, name, value, nth: not (name == "exposure_time" and nth == 1)
    window = window_at(10)

    with pytest.raises(DepthExposureNotVerified, match="no frame was kept") as caught:
        start_capture(window)

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.dequeued == 1
    assert rig.sequence() == [
        *_before_stream(),
        ("open", 900),
        ("read", 900),
        ("v4l2", "STREAMON", stream_fd),
        ("set", stream_fd, "frame_time", 20000),
        ("set", stream_fd, "exposure_time", 10000),
        ("read", stream_fd),
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert window.raw_frames_on_disk() == []
    assert "NOT accepted" in window.report
    fail(window, caught.value)
    assert held(window) is None
    assert record_of(window)["applied"]["readback_verified"] is False
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"


def test_pause_and_resume_send_no_control_and_never_close_the_stream(
    rig: Rig,
    capture_dir: Path,
    live,
    tentative_clouds,
    decisions,
    searches,
    recovery_clock,
    no_colour,
    dialogs,
) -> None:
    """A pause is a state of the capture's callbacks, not of its stream.

    So the exposure written at the first delivery holds across it, no control
    is sent at either boundary, and the one restore is the one before the
    stream's own STREAMOFF.

    On the recovery clock, which moves a quarter of a second per delivery: a
    Resume's searches are spaced by their own cost since 2026-09-28, and on
    the machine's clock every scripted delivery arrives within a millisecond
    of the last, so the search that confirms would never be due.
    """
    live()
    decisions([accepting(Rigid.identity())])
    kernel = rig.stream(35)
    window = window_at(10, frames=35)
    presses = {23: window.pause, 26: window.resume}
    delivered = [0]

    def press(_raw: object) -> None:
        action = presses.get(delivered[0])
        delivered[0] += 1
        if action is not None:
            action()

    window.worker.preview.connect(press)

    start_capture(window)

    assert [state.state for state in window.pause_states].count("paused") >= 1
    assert kernel.count(VIDIOC_STREAMON) == 1 and kernel.count(VIDIOC_STREAMOFF) == 1
    stream_fd = rig.stream_fd
    assert stream_fd is not None
    controls = [event for event in rig.sequence() if event[0] in ("set", "read")]
    assert controls == [
        ("read", 900),
        ("set", stream_fd, "frame_time", 20000),
        ("set", stream_fd, "exposure_time", 10000),
        ("read", stream_fd),
        *_in_stream_restore(stream_fd),
        ("read", 901),
    ]
    # The whole pause happened between the write and the restore.
    timeline = rig.timeline
    assert (
        timeline.index(("set", stream_fd, "exposure_time", 10000))
        < timeline.index(("dq", 24))
        < timeline.index(("dq", 35))
        < timeline.index(("set", stream_fd, "exposure_time", 20000))
    )
    capture = cast(Path, window._capture_dir)
    assert [path.name for path in capture.glob("segment-*")] == ["segment-0001"]
    assert record_of(window)["restoration"]["outcome"] == "in_stream_verified"


# -- a restoration that cannot be verified ------------------------------------------


def test_a_failed_restoration_raises_the_banner_and_holds_captures_until_acknowledged(
    rig: Rig, stream_kernel, capture_dir: Path, live, no_colour, dialogs, bus: Bus
) -> None:
    """A transport fault ends control of the scanner, so nothing can put 20 ms back.

    The operator is told in the window - a banner above the views, the status
    card and the failure dialog, all saying to unplug and replug - and no
    capture starts again, not even at 20 ms, until they say they have and the
    bus shows the scanner enumerated again.
    """
    live()
    rig.stream(20, inject_at=16, inject=OSError(errno.EPROTO, "synthetic protocol error"))
    window = window_at(10)

    with pytest.raises(OSError, match="synthetic protocol error") as caught:
        start_capture(window)
    fail(window, caught.value)

    # Nothing was sent after the fault: no in-stream restore, no reopen.
    assert ("set", rig.stream_fd, "exposure_time", 20000) not in rig.timeline
    assert ("open", 901) not in rig.timeline
    assert record_of(window)["restoration"]["outcome"] == "failed"
    assert project_record(window)["restoration"]["outcome"] == "failed"
    message = held(window)
    assert message is not None
    assert "DEPTH EXPOSURE NOT RESTORED" in message
    assert POWER_CYCLE in message
    assert banner_shown(window) is True
    assert window._exposure_alert_text.text == message
    assert window._scan_status_title.text == "DEPTH EXPOSURE NOT RESTORED"
    assert EXPOSURE_ACKNOWLEDGE_TITLE in window._scan_status_action.text
    (dialog,) = dialogs["critical"]
    assert dialog.startswith("OSError:") and "unplug it and plug it back in" in dialog

    # Held: at 20 ms too, and before a folder is made or the preview is touched.
    window._exposure_choice.setCurrentIndex(0)
    folders = scan_folders(capture_dir)
    timeline = list(rig.timeline)
    start_capture(window)
    assert "No capture was started" in dialogs["warning"][-1]
    assert EXPOSURE_ACKNOWLEDGE_TITLE in dialogs["warning"][-1]
    assert scan_folders(capture_dir) == folders
    assert rig.timeline == timeline
    assert window.busy == [True, False]

    # Pressed with nothing done to the scanner: the bus still shows it where it
    # was, so the hold stands - in the window and on disk.
    window._acknowledge_exposure_failure()
    assert held(window) == message
    assert banner_shown(window) is True
    assert gui.exposure_latch_path().exists()
    assert "has not been unplugged" in dialogs["warning"][-1]

    bus.replug()
    window._acknowledge_exposure_failure()
    assert held(window) is None
    assert banner_shown(window) is False
    assert "Acknowledged" in window.report
    assert not gui.exposure_latch_path().exists()

    stream_kernel(tuple(whole_frame(0x60 + n, buffer_index=n % 4) for n in range(4)))
    window._frames_spin.setValue(4)
    window.serial = None  # a 20 ms capture with a serial would pump colour
    start_capture(window)
    assert window.busy == [True, False, True, False]
    assert len(scan_folders(capture_dir)) == len(folders) + 1


def test_a_completed_capture_whose_restore_never_reads_back_raises_the_banner(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """The scanner ignores the restore everywhere: the capture completed, the scanner did not."""
    live()
    rig.stream(20)
    rig.mini.apply = lambda fd, name, value, nth: not (name == "exposure_time" and nth >= 2)
    window = window_at(10)

    start_capture(window)

    assert window.completed
    assert rig.mini.settings["exposure_time"] == 10000
    assert record_of(window)["restoration"]["outcome"] == "failed"
    assert record_of(window)["restoration"]["post_quiet"]["restore_written"] is True
    (dialog,) = dialogs["critical"]
    assert POWER_CYCLE in dialog and dialog.rstrip().endswith("before the next capture.")
    assert banner_shown(window) is True
    assert window._scan_status_title.text == "DEPTH EXPOSURE NOT RESTORED"
    assert "Captured 7 frames" in window.report


def test_closing_the_window_waits_long_enough_for_the_restore() -> None:
    """Only the capture that owes a restore gets the long wait; the rest keep four seconds."""

    class Running:
        def __init__(self) -> None:
            self.waits: list[int] = []
            self.cancelled = 0

        def isRunning(self) -> bool:  # Qt's name
            return True

        def cancel(self) -> None:
            self.cancelled += 1

        def wait(self, msec: int) -> bool:  # Qt's name
            self.waits.append(msec)
            return True

    capture, preview = Running(), Running()
    window = SimpleNamespace(
        _preview_worker=preview,
        _worker=capture,
        _previous_stream=None,
        _exposure_session=object(),
    )

    ScannerWindow._stop_workers(cast(ScannerWindow, window))

    assert capture.waits == [EXPOSURE_CLOSE_WAIT_MS] and preview.waits == [4000]
    assert capture.cancelled == preview.cancelled == 1
    # The capture was still running after the long wait, so nothing will raise
    # the banner: the hold is left for the next window instead.
    assert "closed before the capture could read" in latch_on_disk()["message"]
    gui.exposure_latch_path().unlink()
    window._exposure_session = None
    ScannerWindow._stop_workers(cast(ScannerWindow, window))
    assert capture.waits == [EXPOSURE_CLOSE_WAIT_MS, 4000]
    assert not gui.exposure_latch_path().exists()


def test_the_banner_and_its_acknowledgement_are_window_state_not_log_lines(bus: Bus) -> None:
    """Acknowledging with nothing to acknowledge changes nothing and says nothing."""
    window = CaptureWindow(frames=30)
    window._exposure_alert = FakeLabel()
    window._status = FakeStatusBar()

    window._acknowledge_exposure_failure()

    assert window.logged == [] and window._status.messages == []
    ScannerWindow._hold_captures_for_replug(cast(ScannerWindow, window), "DEPTH EXPOSURE NOT X")
    assert banner_shown(window) is True
    assert held(window) == "DEPTH EXPOSURE NOT X"
    bus.replug()
    window._acknowledge_exposure_failure()
    assert banner_shown(window) is False
    assert window._scan_status_title.text != "DEPTH EXPOSURE NOT RESTORED"


# -- the hold outlives the window -------------------------------------------------


def latch_on_disk() -> dict:
    return json.loads(gui.exposure_latch_path().read_text(encoding="utf-8"))


def held_after_a_fault(rig: Rig, live) -> CaptureWindow:
    """A 10 ms capture whose stream dies of EPROTO: nothing can restore, so the window holds."""
    live()
    rig.stream(20, inject_at=16, inject=OSError(errno.EPROTO, "synthetic protocol error"))
    window = window_at(10)
    with pytest.raises(OSError, match="synthetic protocol error") as caught:
        start_capture(window)
    fail(window, caught.value)
    assert held(window) is not None
    return window


def test_a_failed_restoration_is_kept_on_disk_with_where_the_scanner_sat(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """Beside the config file, with enough to tell later whether the scanner has moved."""
    window = held_after_a_fault(rig, live)

    saved = latch_on_disk()
    assert saved["schema_version"] == gui.EXPOSURE_LATCH_SCHEMA
    assert saved["message"] == held(window)
    assert saved["serial"] == REAL_SERIAL and saved["exposure_us"] == 10000
    assert saved["capture"] == str(window._capture_dir)
    assert saved["latched_at"].endswith("Z")
    assert saved["place"] == {"bus": 1, "devnum": 26, "usb_path": "1-1"}
    assert gui.exposure_latch_path() == config_path().parent / gui.EXPOSURE_LATCH_NAME


def test_a_restoration_that_read_back_leaves_no_hold_on_disk(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    live()
    rig.stream(20)
    window = window_at(10)

    start_capture(window)

    assert window.completed
    assert held(window) is None and not gui.exposure_latch_path().exists()


def test_the_hold_survives_closing_the_window(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs, bus: Bus
) -> None:
    """The review's case: close and reopen after a failed restore, then capture at 20 ms.

    A 20 ms capture reads nothing from the scanner, so nothing but the hold
    stands between it and a scanner that may still be at 10 ms.
    """
    first = held_after_a_fault(rig, live)
    message = held(first)

    # A new window, as after closing the old one and starting the application again.
    second = window_at(20)
    assert ScannerWindow._restore_exposure_latch(cast(ScannerWindow, second)) is True

    assert held(second) == message
    assert banner_shown(second) is True
    assert second._exposure_alert_text.text == message
    assert second._scan_status_title.text == "DEPTH EXPOSURE NOT RESTORED"
    assert "left the scanner's exposure unverified" in second.report
    folders = scan_folders(capture_dir)
    start_capture(second)
    assert "No capture was started" in dialogs["warning"][-1]
    assert scan_folders(capture_dir) == folders and second.busy == []

    # Replugged: released, on disk as well, so a third window opens free.
    bus.replug()
    second._acknowledge_exposure_failure()
    assert held(second) is None and not gui.exposure_latch_path().exists()
    third = window_at(20)
    assert ScannerWindow._restore_exposure_latch(cast(ScannerWindow, third)) is False
    assert held(third) is None and banner_shown(third) is False


def test_the_acknowledgement_is_refused_until_the_scanner_has_been_seen_to_move(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs, bus: Bus
) -> None:
    window = held_after_a_fault(rig, live)
    message = held(window)

    # Nothing done: still bus 1, device 26, port 1-1.
    window._acknowledge_exposure_failure()
    assert held(window) == message and banner_shown(window) is True
    assert gui.exposure_latch_path().exists()
    assert "bus 1 as device 26 at port 1-1" in dialogs["warning"][-1]
    assert str(gui.exposure_latch_path()) in dialogs["warning"][-1]
    assert "Not acknowledged" in window.report
    assert window._status.messages[-1] == "captures are still held"

    # Unplugged and not yet back: not on the bus at all.
    bus.unplug()
    window._acknowledge_exposure_failure()
    assert held(window) == message
    assert "cannot be seen on the USB bus" in dialogs["warning"][-1]

    # Some other scanner is not this one.
    bus.devices = [Bus.scanner(30, serial="SOMEOTHERSERIAL")]
    window._acknowledge_exposure_failure()
    assert held(window) == message
    assert f"no attached scanner has serial {REAL_SERIAL}" in dialogs["warning"][-1]

    # Back, and enumerated again: accepted.
    bus.devices = [Bus.scanner(27)]
    window._acknowledge_exposure_failure()
    assert held(window) is None and banner_shown(window) is False
    assert not gui.exposure_latch_path().exists()
    assert len(dialogs["warning"]) == 3


def test_a_hold_raised_while_the_scanner_was_gone_is_released_by_its_return(
    bus: Bus, dialogs
) -> None:
    """Nothing was recorded to compare with, so its being there is all that can be asked."""
    window = CaptureWindow(frames=30)
    bus.unplug()
    ScannerWindow._hold_captures_for_replug(cast(ScannerWindow, window), "DEPTH EXPOSURE NOT X")
    assert latch_on_disk()["place"] is None

    window._acknowledge_exposure_failure()
    assert held(window) == "DEPTH EXPOSURE NOT X"
    assert "no scanner is attached" in dialogs["warning"][-1]

    bus.devices = [Bus.scanner(26)]
    window._acknowledge_exposure_failure()
    assert held(window) is None and not gui.exposure_latch_path().exists()


@pytest.mark.parametrize(
    "contents",
    [
        b"",
        b"{not json",
        b"[]",
        b"\xff\xfe\x00",
        json.dumps({"schema_version": 99, "message": "x"}).encode(),
        json.dumps({"schema_version": gui.EXPOSURE_LATCH_SCHEMA}).encode(),
    ],
)
def test_a_hold_file_that_cannot_be_understood_still_holds(contents: bytes, bus: Bus) -> None:
    """A guess that holds costs a button press; a guess that releases costs a scan."""
    path = gui.exposure_latch_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(contents)
    window = CaptureWindow(frames=30)

    assert ScannerWindow._restore_exposure_latch(cast(ScannerWindow, window)) is True

    message = held(window)
    assert message is not None and str(path) in message
    assert "DEPTH EXPOSURE NOT RESTORED" in message and banner_shown(window) is True
    # Where the scanner was is unknown, so its being there is all that is asked.
    window._acknowledge_exposure_failure()
    assert held(window) is None and not path.exists()


def test_a_hold_that_cannot_be_written_is_said_and_still_stands(monkeypatch, bus: Bus) -> None:
    def refuse(_latch: object) -> object:
        raise OSError(errno.EROFS, "read-only file system")

    monkeypatch.setattr(gui, "save_exposure_latch", refuse)
    window = CaptureWindow(frames=30)

    ScannerWindow._hold_captures_for_replug(cast(ScannerWindow, window), "DEPTH EXPOSURE NOT X")

    assert held(window) == "DEPTH EXPOSURE NOT X" and banner_shown(window) is True
    assert "could not be saved" in window.report and "this window only" in window.report


def test_a_hold_that_cannot_be_removed_is_not_released(monkeypatch, bus: Bus, dialogs) -> None:
    """Released in memory only, it would come back at the next start: better to say so now."""
    window = CaptureWindow(frames=30)
    ScannerWindow._hold_captures_for_replug(cast(ScannerWindow, window), "DEPTH EXPOSURE NOT X")
    bus.replug()

    def refuse() -> None:
        raise OSError(errno.EACCES, "permission denied")

    monkeypatch.setattr(gui, "remove_exposure_latch", refuse)
    window._acknowledge_exposure_failure()

    assert held(window) == "DEPTH EXPOSURE NOT X" and banner_shown(window) is True
    assert "could not be removed" in dialogs["warning"][-1]
    assert gui.exposure_latch_path().exists()


@pytest.mark.parametrize(
    "outcome",
    [depth_exposure.Restoration.FAILED, None, depth_exposure.Restoration.IN_STREAM_VERIFIED],
)
def test_a_restore_that_failed_while_the_window_was_closing_is_remembered(
    rig: Rig, outcome: depth_exposure.Restoration | None
) -> None:
    """The capture finished inside the wait, but its ending is queued to a GUI thread that is going.

    Nothing would raise the banner, so the close itself leaves the hold - unless
    the scanner's exposure was read back.
    """

    class Finishing:
        def __init__(self) -> None:
            self.running = True

        def isRunning(self) -> bool:  # Qt's name
            return self.running

        def cancel(self) -> None:
            pass

        def wait(self, _msec: int) -> bool:  # Qt's name
            self.running = False
            return True

    session = depth_exposure.DepthExposureSession(10000, REAL_SERIAL, seams=rig.seams)
    session.written = True
    session.outcome = outcome
    session.failure = "synthetic"
    window = SimpleNamespace(
        _preview_worker=None,
        _worker=Finishing(),
        _previous_stream=None,
        _exposure_session=session,
    )

    ScannerWindow._stop_workers(cast(ScannerWindow, window))

    if outcome is depth_exposure.Restoration.IN_STREAM_VERIFIED:
        assert not gui.exposure_latch_path().exists()
        return
    saved = latch_on_disk()
    assert saved["serial"] == REAL_SERIAL and saved["exposure_us"] == 10000
    assert saved["place"] == {"bus": 1, "devnum": 26, "usb_path": "1-1"}
    if outcome is None:
        assert "capture ended before the scanner's exposure could be read back" in saved["message"]
    else:
        assert saved["message"] == session.failure_message()


# -- the real window ------------------------------------------------------------


def test_a_real_window_opens_holding_what_the_last_run_left(
    monkeypatch, qt_app, dialogs, bus: Bus
) -> None:
    """Startup raises the hold before anything touches the scanner, and keeps Preview off it.

    No firmware read - it borrows interface 0 - and so no preview after it; and
    a Preview asked for by hand is refused, because the stream it opens and
    closes would enumerate the scanner again and make a replug unprovable.
    """
    del qt_app
    monkeypatch.setenv("SCANNER3D_VIEWER", "software")

    def forbidden(*_args: object, **_kwargs: object) -> str:
        raise AssertionError("a held window must not read the scanner's firmware")

    monkeypatch.setattr(gui, "read_firmware_version", forbidden)
    message = "DEPTH EXPOSURE NOT RESTORED: left by the last run. Unplug the scanner."
    gui.save_exposure_latch(
        gui.ExposureLatch(
            message=message,
            serial=REAL_SERIAL,
            exposure_us=10000,
            latched_at="2026-10-15T20:41:07Z",
            place=gui.UsbPlace(1, 26, "1-1"),
        )
    )

    window = ScannerWindow()
    try:
        assert held_in(window) == message
        assert not window._exposure_alert.isHidden()
        assert window._exposure_alert_text.text() == message
        assert window._scan_status_title.text() == "DEPTH EXPOSURE NOT RESTORED"
        assert getattr(window, "_firmware_worker", None) is None
        assert window._firmware.startswith("not read")
        assert not window._preview_action.isChecked()

        window._preview_action.setChecked(True)
        assert not window._preview_action.isChecked()
        assert window._preview_worker is None
        assert message in dialogs["warning"][-1]
        assert "preview was not started" in dialogs["warning"][-1]
        assert window._scan_status_title.text() == "DEPTH EXPOSURE NOT RESTORED"

        window._acknowledge_exposure_failure()
        assert held_in(window) == message and gui.exposure_latch_path().exists()
        bus.replug()
        window._acknowledge_exposure_failure()
        assert held_in(window) is None and window._exposure_alert.isHidden()
        assert not gui.exposure_latch_path().exists()
    finally:
        window.close()


def test_the_real_window_builds_the_control_and_the_banner_without_a_scanner(
    monkeypatch, qt_app, dialogs, bus: Bus
) -> None:
    """The one construction of the real window here, with nothing for it to find.

    Discovery answers "no scanner", so neither the device refresh nor the
    startup firmware read - which borrows interface 0 - has anything to act on,
    and the firmware read fails the test if it is reached at all. The software
    renderer keeps the model panel off the graphics driver.
    """
    del qt_app
    monkeypatch.setenv("SCANNER3D_VIEWER", "software")
    monkeypatch.setattr(gui, "find_scanners", lambda *_args, **_kwargs: [])

    def forbidden(*_args: object, **_kwargs: object) -> str:
        raise AssertionError("a test must never read the scanner's firmware")

    monkeypatch.setattr(gui, "read_firmware_version", forbidden)
    path = config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("[captures]\ndepth_exposure_ms = 10\n", encoding="utf-8")

    window = ScannerWindow()
    try:
        choice = window._exposure_choice
        assert choice.count() == len(depth_exposure.TIMINGS_US)
        assert choice.currentData() == 10000
        assert ScannerWindow._depth_exposure_us(window) == 10000
        # Hidden until a restoration fails, and not behind technical details.
        assert window._exposure_alert.isHidden()
        assert window._exposure_alert not in window._technical_widgets

        window._busy(True)
        assert not choice.isEnabled() and not window._remember_exposure.isEnabled()
        window._busy(False)
        assert choice.isEnabled() and window._remember_exposure.isEnabled()

        ScannerWindow._hold_captures_for_replug(window, "DEPTH EXPOSURE NOT RESTORED: synthetic")
        assert not window._exposure_alert.isHidden()
        assert window._exposure_alert_text.text() == "DEPTH EXPOSURE NOT RESTORED: synthetic"
        assert window._scan_status_title.text() == "DEPTH EXPOSURE NOT RESTORED"
        # Raised with no scanner on the bus, so there is nothing to compare with;
        # it is released once one is there.
        monkeypatch.setattr(gui, "find_scanners", lambda *_args, **_kwargs: tuple(bus.devices))
        window._acknowledge_exposure_failure()
        assert window._exposure_alert.isHidden()
        assert window._exposure_unrestored is None
    finally:
        window.close()
    assert dialogs == {"warning": [], "critical": []}


def test_a_configured_10_ms_frame_time_shortens_the_exposure_first_and_restores_frame_time_first(
    rig: Rig, capture_dir: Path, live, no_colour, dialogs
) -> None:
    """The window reads ``depth_frame_time_ms``; a 20 ms exposure choice is cut to it."""
    assert config_module.set_depth_frame_time_ms(10) is True
    live()
    rig.stream(20)
    window = window_at(20)

    start_capture(window)

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.sequence() == [
        *_before_stream(),
        ("open", 900),
        ("read", 900),
        ("v4l2", "STREAMON", stream_fd),
        ("set", stream_fd, "exposure_time", 10000),
        ("set", stream_fd, "frame_time", 10000),
        ("read", stream_fd),
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.mini.settings == dict(BASELINE)
    for record in (project_record(window), record_of(window)):
        assert record["frame_time_us"] == 10000
        assert record["applied"]["readback"] == {
            **BASELINE,
            "frame_time": 10000,
            "exposure_time": 10000,
        }
        assert record["restoration"]["outcome"] == "in_stream_verified"
    assert window.completed
    assert dialogs == {"warning": [], "critical": []}


def test_a_frame_time_the_config_cannot_state_keeps_the_power_on_one() -> None:
    path = config_module.config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("[captures]\ndepth_frame_time_ms = 5\n", encoding="utf-8")

    assert gui._depth_frame_time_us() == 20000
