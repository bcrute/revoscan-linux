"""The depth exposure control, from the wire up to the sweep's exit status.

No device is opened and no control reaches hardware. The scanner's side of the
extension-unit mailbox is :class:`FakeMini`: it parses the same DSP text
commands, answers getters into a kernel log with timestamps, and serves that
log back through the recovered file-read protocol, so a readback here is taken
exactly the way the real one is - including the "fresh reply" cutoff. The
stream is the real :func:`~scanner3d.v4l2_stream.stream_frames` driven by the
shared :class:`~tests.fake_v4l2.StreamKernel`, so where the hooks run relative
to QBUF and STREAMOFF is the real code's answer, not a stand-in's.

Everything the session does to the device goes through one
:class:`~scanner3d.depth_exposure.DeviceSeams`, replaced whole here. The
ordinary sweep's tests replace it with one that fails the test if it is ever
built.
"""

from __future__ import annotations

import argparse
import ctypes
import dataclasses
import errno
import importlib
import itertools
import json
import re
import shutil
import signal
import struct
import threading
from collections.abc import Callable, Iterable
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

import pytest

from scanner3d import cli, depth_exposure, v4l2_stream
from scanner3d import config as config_module
from scanner3d.cli import main
from scanner3d.depth_exposure import (
    BASELINE,
    DELIVERY_ALLOWANCE,
    FRAMES_REACHED_REASON,
    GETTERS,
    SETTERS,
    SETTLE_DELIVERIES,
    TRANSPORT_ERRNOS,
    DepthExposureNotAllowed,
    DepthExposureRefused,
    DepthExposureSession,
    DeviceSeams,
    ReadbackUnavailable,
    UsbIdentityUnavailable,
    UsbIdentityWitness,
    XuChannel,
    delivery_ceiling,
    quiet_stop_observation,
    requested_exposure_us,
    requested_frame_time_us,
)
from scanner3d.errors import EXIT_CODES, DoctorStatus
from scanner3d.ownership import SignalReceived
from scanner3d.project import project_path_for, read_project
from scanner3d.v4l2_capture import (
    EXPECTED_FRAME_BYTES,
    VIDIOC_DQBUF,
    VIDIOC_REQBUFS,
    VIDIOC_STREAMOFF,
    VIDIOC_STREAMON,
)
from tests.conftest import REAL_SERIAL
from tests.fake_v4l2 import (
    Delivery,
    StreamKernel,
    short_frame,
    stream_kernel,
    stream_node,
    whole_frame,
)

__all__ = ["stream_kernel", "stream_node"]

REPO = Path(__file__).resolve().parents[1]
GET_IDS = {command_id: name for name, command_id in GETTERS.items()}
SET_IDS = {command_id: name for name, command_id in SETTERS.items()}
#: A node path no real open could ever reach; the fake seams never open anything.
FAKE_NODE = "/nonexistent/fake-depth-node"
POWER_CYCLE = "may still be at the 10 ms exposure until it is power-cycled"


class FakeMini:
    """The MINI's side of the XU mailbox, as the tools speak to it. Nothing real."""

    def __init__(self, timeline: list[tuple] | None = None, **settings: int) -> None:
        self.settings = {**BASELINE, **settings}
        self.timeline: list[tuple] = [] if timeline is None else timeline
        #: Every request, in order: (fd, selector, query, 60-byte payload).
        self.wire: list[tuple[int, int, int, bytes]] = []
        self.log_lines: list[str] = []
        self.stamp = 5000.0
        self.files: dict[str, bytes] = {}
        self.selection: list | None = None
        self.answer_getters = True
        #: Decides whether a setter write takes effect: (fd, name, value, nth) -> bool.
        self.apply: Callable[[int, str, int, int], bool] = lambda fd, name, value, nth: True
        #: Called before each DSP command is handled; may raise to model a fault.
        self.before: Callable[[int, str], None] | None = None
        #: Settings after any write that left the exposure above the frame time.
        self.violations: list[dict[str, int]] = []
        self._writes: dict[str, int] = {}

    def ioctl(self, fd: int, request: int, packed: bytearray, mutate: bool) -> int:
        assert request == depth_exposure.UVCIOC_CTRL_QUERY
        assert mutate is True
        unit, selector, query, size, address = struct.unpack(
            depth_exposure.XU_QUERY_FORMAT, bytes(packed)
        )
        assert (unit, size) == (4, 60)
        payload = ctypes.string_at(address, 60)
        self.wire.append((fd, selector, query, payload))
        if (selector, query) == (7, 0x01):
            self._command(fd, payload.rstrip(b"\x00").decode("ascii"))
        elif (selector, query) == (1, 0x01):
            self._select(payload)
        elif (selector, query) == (2, 0x81):
            ctypes.memmove(address, self._chunk(), 60)
        else:  # pragma: no cover - the assertion is the point
            raise AssertionError(f"unexpected XU shape {(selector, query)}")
        return 0

    def _line(self, text: str) -> None:
        self.stamp += 0.001
        self.log_lines.append(f"[{self.stamp:12.6f}] rk1608 spi0.0: DSP(0): {text}")

    def _command(self, fd: int, text: str) -> None:
        if self.before is not None:
            self.before(fd, text)
        match = re.fullmatch(r"echo s 0x([0-9a-f]+) (\d+) >/dev/rk_preisp", text)
        if match:
            command_id, value = int(match[1], 16), int(match[2])
            if command_id in GET_IDS:
                name = GET_IDS[command_id]
                self.timeline.append(("get", fd, name))
                if self.answer_getters:
                    self._line(f"id_msg_cam_get_{name}\t[{self.settings[name]}]")
                return
            name = SET_IDS[command_id]
            nth = self._writes[name] = self._writes.get(name, 0) + 1
            self.timeline.append(("set", fd, name, value))
            if self.apply(fd, name, value, nth):
                self.settings[name] = value
            if self.settings["exposure_time"] > self.settings["frame_time"]:
                # The DSP's own rule (hardware.md section 4): never true for a moment.
                self.violations.append(dict(self.settings))
            self._line(f"id_msg_cam_set_{name} [{value}]")
            return
        match = re.fullmatch(r"dmesg\|tail -c 16000 >(/tmp/f[0-9a-f]+)", text)
        assert match, f"unexpected DSP command {text!r}"
        self.timeline.append(("dmesg", fd))
        self.files[match[1]] = "\n".join(self.log_lines).encode()[-16000:]

    def _select(self, payload: bytes) -> None:
        if payload == bytes(60):
            self.selection = None
            return
        assert payload[0] == 1
        self.selection = [payload[1 : payload.index(b"\x00", 1)].decode("ascii"), 0]

    def _chunk(self) -> bytes:
        assert self.selection is not None, "a chunk was read with no file selected"
        path, offset = self.selection
        data = self.files[path][offset : offset + 56]
        self.selection[1] = offset + len(data)
        return struct.pack("<I", len(data)) + data.ljust(56, b"\x00")


def collapse(timeline: list[tuple]) -> list[tuple]:
    """Fold each dmesg / three getters / dmesg run on one descriptor into ("read", fd)."""
    folded: list[tuple] = []
    index = 0
    while index < len(timeline):
        window = timeline[index : index + 5]
        if (
            [event[0] for event in window] == ["dmesg", "get", "get", "get", "dmesg"]
            and len({event[1] for event in window}) == 1
            and [event[2] for event in window[1:4]] == list(GETTERS)
        ):
            folded.append(("read", window[0][1]))
            index += 5
            continue
        folded.append(timeline[index])
        index += 1
    return folded


class FakeClock:
    """A monotonic clock that moves only when a test moves it."""

    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakeWitness:
    """A USB identity witness that reads nothing and reports what the test says."""

    def __init__(self, timeline: list[tuple], *, stable: bool = True) -> None:
        self.timeline = timeline
        self.stable = stable
        self.report: dict[str, object] = {"observations": [{"same_device": True}]}

    def observe(self, phase: str, seconds: float) -> None:
        self.timeline.append(("observe", phase, seconds))
        observations = self.report["observations"]
        assert isinstance(observations, list)
        observations.append({"same_device": self.stable})


# --- the requested value ------------------------------------------------------


@pytest.mark.parametrize("milliseconds", [*range(7, 21), 7.0, 10.0, 20.0])
def test_whole_milliseconds_from_7_to_20_are_accepted(milliseconds: float) -> None:
    assert requested_exposure_us(milliseconds) == round(milliseconds * 1000)


@pytest.mark.parametrize(
    "milliseconds", [6, 21, 0, -1, -10, 10.5, 7.0001, 19.9999, 25, float("nan"), float("inf"), True]
)
def test_anything_else_is_refused(milliseconds: float) -> None:
    with pytest.raises(DepthExposureNotAllowed):
        requested_exposure_us(milliseconds)


@pytest.mark.parametrize("exposure_us", [20000, 6000, 21000, 10500, 0])
def test_a_session_exists_only_to_shorten_the_exposure(monkeypatch, exposure_us: int) -> None:
    """20 ms needs no control, so it never becomes a session; nor does anything out of range."""

    def untouchable() -> DeviceSeams:
        raise AssertionError("a refused session must not reach for the device")

    monkeypatch.setattr(depth_exposure, "live_seams", untouchable)
    with pytest.raises(DepthExposureNotAllowed):
        DepthExposureSession(exposure_us, REAL_SERIAL)


# --- the wire: identical to the tools it was ported from ----------------------


@pytest.fixture
def timing_tool(monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "tools"))
    tool = importlib.import_module("scanner_timing_probe")
    internal = importlib.import_module("scanner_internal_probe")
    scratch_names = itertools.count(0x18D3C0C65FA1DBD8)
    monkeypatch.setattr(
        internal,
        "time",
        SimpleNamespace(time_ns=scratch_names.__next__, monotonic=lambda: 0.0),
    )
    return tool


def _channel(mini: FakeMini) -> XuChannel:
    return XuChannel(
        mini.ioctl,
        time_ns=itertools.count(0x18D3C0C65FA1DBD8).__next__,
        monotonic=lambda: 0.0,
    )


def test_a_readback_is_byte_identical_to_the_timing_probes(timing_tool, monkeypatch) -> None:
    """Every request of a state read - log snapshots, file reads, getters - byte for byte."""
    tool_side, port_side = FakeMini(), FakeMini()
    monkeypatch.setattr(timing_tool, "fcntl", SimpleNamespace(ioctl=tool_side.ioctl))

    tool_state, _log = timing_tool.state(17)
    port_state = _channel(port_side).read_settings(17)

    assert tool_state == port_state == dict(BASELINE)
    assert len(port_side.wire) > 10
    assert port_side.wire == tool_side.wire


def test_a_full_16000_byte_log_tail_reads_whole_and_identically(timing_tool, monkeypatch) -> None:
    """The real tail is always full: 285 chunks of 56, one of 40, then EOF - the loop's cap."""
    tool_side, port_side = FakeMini(), FakeMini()
    for side in (tool_side, port_side):
        for number in range(400):
            side._line(f"synthetic filler line {number:04d} " + "x" * 40)
    monkeypatch.setattr(timing_tool, "fcntl", SimpleNamespace(ioctl=tool_side.ioctl))

    tool_state, tool_log = timing_tool.state(17)
    port_state = _channel(port_side).read_settings(17)

    assert tool_state == port_state == dict(BASELINE)
    assert len(tool_log.encode()) == 16000
    chunk_reads = [request for request in port_side.wire if request[1:3] == (2, 0x81)]
    assert len(chunk_reads) == 2 * (16000 // 56 + 2)
    assert port_side.wire == tool_side.wire


def test_an_exposure_write_is_byte_identical_to_set_timing(timing_tool, monkeypatch) -> None:
    """The unchanged 20000 us frame time first, then the exposure: what ran on 2026-09-09."""
    tool_side, port_side = FakeMini(), FakeMini()
    monkeypatch.setattr(timing_tool, "fcntl", SimpleNamespace(ioctl=tool_side.ioctl))

    timing_tool.set_timing(17, 20000, 10000)
    _channel(port_side).write_exposure(17, 10000)

    assert port_side.wire == tool_side.wire
    assert [payload.rstrip(b"\x00") for _fd, _sel, _query, payload in port_side.wire] == [
        b"echo s 0x910 20000 >/dev/rk_preisp",
        b"echo s 0x911 10000 >/dev/rk_preisp",
    ]


@pytest.mark.parametrize(
    "call",
    [
        lambda channel: channel.query(17, (3, 0x01), bytes(60)),
        lambda channel: channel.query(17, (1, 0x81), bytes(60)),
        lambda channel: channel.query(17, (7, 0x01), bytes(4)),
        lambda channel: channel.dsp_command(17, "frame_time", 21000),
        lambda channel: channel.dsp_command(17, "exposure_time", 6000),
        lambda channel: channel.write_exposure(17, 10500),
    ],
)
def test_nothing_outside_the_closed_set_reaches_the_ioctl(call) -> None:
    def ioctl(*_args: object) -> int:
        raise AssertionError("an out-of-set request escaped its guard")

    with pytest.raises(DepthExposureNotAllowed):
        call(XuChannel(ioctl))


def test_nothing_is_sent_after_the_first_transport_fault() -> None:
    """Not the retry, not the file-selector cleanup: the next request never happens."""
    requests: list[bytes] = []

    def ioctl(_fd: int, _request: int, packed: bytearray, _mutate: bool) -> int:
        *_head, address = struct.unpack(depth_exposure.XU_QUERY_FORMAT, bytes(packed))
        requests.append(ctypes.string_at(address, 60))
        if len(requests) == 2:  # the file selection after the dmesg command
            raise OSError(errno.EPROTO, "synthetic protocol error")
        return 0

    channel = XuChannel(ioctl)
    with pytest.raises(OSError):
        channel.read_settings(17)
    with pytest.raises(depth_exposure.ControlChannelFaulted):
        channel.write_exposure(17, 20000)

    assert len(requests) == 2
    assert channel.first_fault is not None
    assert channel.first_fault["errno_name"] == "EPROTO"


def test_a_getter_reply_that_is_not_fresh_is_not_a_readback() -> None:
    """A reply from before this read - an earlier run's, still in the ring - never counts."""
    mini = FakeMini()
    _channel(mini).read_settings(17)
    mini.answer_getters = False

    with pytest.raises(ReadbackUnavailable, match="no fresh device-side reply"):
        _channel(mini).read_settings(17)


# --- the USB boundary --------------------------------------------------------


def _usb(root: Path, name: str = "1-1", *, serial: str = REAL_SERIAL, devnum: str = "26") -> Path:
    base = root / "bus" / "usb" / "devices" / name
    (base / "power").mkdir(parents=True, exist_ok=True)
    fields = {
        "idVendor": "2207",
        "idProduct": "110c",
        "serial": serial,
        "busnum": "1",
        "devnum": devnum,
        "dev": f"189:{int(devnum) - 1}",
        "speed": "480",
    }
    for key, value in fields.items():
        (base / key).write_text(value + "\n")
    (base / "power" / "runtime_status").write_text("active\n")
    return base


class Scripted:
    """A clock and a sleep that replay sysfs changes at the times a test names."""

    def __init__(self, changes: list[tuple[float, Callable[[], object]]]) -> None:
        self.now = 0.0
        self.changes = sorted(changes, key=lambda change: change[0])

    def clock(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds
        while self.changes and self.changes[0][0] <= self.now:
            self.changes.pop(0)[1]()


def _witness(root: Path, script: Scripted) -> UsbIdentityWitness:
    return UsbIdentityWitness(REAL_SERIAL, sysfs_root=root, clock=script.clock, sleep=script.sleep)


def test_the_boundary_accepts_a_reenumeration_that_settles(tmp_path: Path) -> None:
    """The device number climbs after a stream close; that is the boundary, not a fault."""
    base = _usb(tmp_path)
    script = Scripted(
        [(1.4, lambda: shutil.rmtree(base)), (1.8, lambda: _usb(tmp_path, devnum="27"))]
    )
    witness = _witness(tmp_path, script)

    quiet_stop_observation(witness)

    assert witness.report["settled_for_readback"] is True
    assert witness.report["first_topology_change"]["snapshot"]["present"] is False
    assert witness.report["observations"][-1]["snapshot"]["devnum"] == "27"
    assert script.now >= depth_exposure.QUIET_STOP_S


@pytest.mark.parametrize(
    "changes",
    [
        "gone for good",
        "re-enumerates inside the last two seconds",
    ],
)
def test_the_boundary_refuses_a_scanner_that_has_not_settled(tmp_path: Path, changes: str) -> None:
    base = _usb(tmp_path)
    if changes == "gone for good":
        script = Scripted([(1.4, lambda: shutil.rmtree(base))])
    else:
        script = Scripted(
            [(4.5, lambda: shutil.rmtree(base)), (4.7, lambda: _usb(tmp_path, devnum="27"))]
        )
    witness = _witness(tmp_path, script)

    with pytest.raises(UsbIdentityUnavailable, match="not present and unchanged"):
        quiet_stop_observation(witness)
    assert witness.report["settled_for_readback"] is False


@pytest.mark.parametrize("attached", [0, 2])
def test_the_witness_requires_exactly_one_mini_with_the_serial(tmp_path: Path, attached: int):
    (tmp_path / "bus" / "usb" / "devices").mkdir(parents=True)
    for number in range(attached):
        _usb(tmp_path, f"1-{number + 1}", devnum=str(20 + number))
    _usb(tmp_path, "2-1", serial="SOMEONE-ELSE")

    with pytest.raises(UsbIdentityUnavailable, match="exactly one is required"):
        _witness(tmp_path, Scripted([]))


# --- the sweep ----------------------------------------------------------------


class Rig:
    """A fake scanner behind both doors: the XU mailbox and the depth stream."""

    def __init__(self, monkeypatch, wire_stream, tmp_path: Path) -> None:
        self.monkeypatch = monkeypatch
        self.wire_stream = wire_stream
        self.out = tmp_path / "sweep"
        self.timeline: list[tuple] = []
        self.clock = FakeClock()
        self.mini = FakeMini(self.timeline)
        self.kernel: StreamKernel | None = None
        self.dequeued = 0
        self.stream_fd: int | None = None
        self.ready = True
        #: Quiet windows that fail, by call: 1 is before the stream, 2 after it.
        self.quiet_errors: dict[int, BaseException] = {}
        self._quiets = 0
        self.post_close_stable = True
        self._fds = itertools.count(900)
        self._witnesses = 0
        self.seams = DeviceSeams(
            ioctl=self.mini.ioctl,
            open_node=self._open,
            close_fd=lambda fd: self.timeline.append(("close", fd)),
            node_path=self._node,
            wait_ready=self._wait,
            witness=self._witness,
            quiet_stop=self._quiet,
            monotonic=self.clock,
            time_ns=itertools.count(1).__next__,
        )
        monkeypatch.setattr(depth_exposure, "live_seams", lambda: self.seams)

    def _open(self, path: str) -> int:
        assert path == FAKE_NODE
        fd = next(self._fds)
        self.timeline.append(("open", fd))
        return fd

    def _node(self, serial: str) -> str:
        assert serial == REAL_SERIAL
        return FAKE_NODE

    def _wait(self, serial: str, timeout_s: float) -> bool:
        assert serial == REAL_SERIAL
        self.timeline.append(("wait", timeout_s))
        return self.ready

    def _witness(self, serial: str) -> FakeWitness:
        assert serial == REAL_SERIAL
        self._witnesses += 1
        self.timeline.append(("witness", self._witnesses))
        return FakeWitness(self.timeline, stable=self.post_close_stable)

    def _quiet(self, _witness: object) -> None:
        self._quiets += 1
        self.timeline.append(("quiet",))
        if self._quiets in self.quiet_errors:
            raise self.quiet_errors[self._quiets]

    def stream(
        self,
        count: int,
        *,
        step: float = 0.25,
        inject_at: int | None = None,
        inject: BaseException | Callable[[], None] | None = None,
        short_at: tuple[int, ...] = (),
        stall_s: float = 0.25,
    ) -> StreamKernel:
        """Script ``count`` deliveries, each advancing the session clock by ``step``.

        Whole frames, except at the indices in ``short_at``, which arrive short.
        ``inject`` is raised at the dequeue that would take delivery ``inject_at``,
        or called there when it is a function. A stream that runs out of
        deliveries is a stall after ``stall_s`` of real time, not the ten seconds
        a real one waits: the stream times it on the real clock, which the fake
        session clock does not touch, so a script too short for its sweep fails
        in a quarter of a second instead of hanging a test.
        """

        def delivery(index: int) -> Delivery:
            if index in short_at:
                return short_frame(buffer_index=index % 4)
            return whole_frame(0x10 + index, buffer_index=index % 4)

        deliveries = tuple(delivery(index) for index in range(count))
        kernel = self.wire_stream(deliveries)
        self.kernel = kernel
        self.monkeypatch.setattr(v4l2_stream, "FIRST_FRAME_TIMEOUT_S", stall_s)
        self.monkeypatch.setattr(v4l2_stream, "FRAME_TIMEOUT_S", stall_s)

        def ioctl(fd: int, request: int, packed: bytearray, mutate: bool) -> int:
            if request == VIDIOC_STREAMON:
                self.stream_fd = fd
                self.timeline.append(("v4l2", "STREAMON", fd))
            elif request == VIDIOC_STREAMOFF:
                self.timeline.append(("v4l2", "STREAMOFF", fd))
            elif request == VIDIOC_DQBUF and inject is not None and self.dequeued == inject_at:
                if isinstance(inject, BaseException):
                    raise inject
                inject()
            result = kernel.ioctl(fd, request, packed, mutate)
            if request == VIDIOC_DQBUF:
                self.dequeued += 1
                self.clock.advance(step)
                self.timeline.append(("dq", self.dequeued))
            return result

        self.monkeypatch.setattr(v4l2_stream, "fcntl", SimpleNamespace(ioctl=ioctl))
        return kernel

    def sweep(
        self, *extra: str, frames: int = 7, exposure: str | None = "10", as_json: bool = True
    ) -> int:
        """Run the sweep. Seven frames after the settle's 13 deliveries is ``stream(20)``."""
        argv = ["sweep", str(self.out), "--frames", str(frames), "--decimate", "1"]
        argv += ["--serial", REAL_SERIAL, *(["--json"] if as_json else [])]
        if exposure is not None:
            argv += ["--exposure-ms", exposure]
        return main([*argv, *extra])

    def sequence(self) -> list[tuple]:
        """The timeline without deliveries, with each readback folded into one event."""
        return [event for event in collapse(self.timeline) if event[0] != "dq"]

    def writes(self) -> list[tuple]:
        return [event for event in self.timeline if event[0] == "set"]

    def frames(self) -> list[bytes]:
        return [path.read_bytes() for path in sorted(self.out.glob("frame_*.raw"))]

    def record(self) -> dict:
        return json.loads((self.out / depth_exposure.RECORD_NAME).read_text())


@pytest.fixture
def rig(monkeypatch, stream_kernel, tmp_path: Path) -> Rig:
    return Rig(monkeypatch, stream_kernel, tmp_path)


def _project_capture(rig: Rig) -> dict[str, Any]:
    """The ``capture`` block of the project file the sweep left beside its frames."""
    return cast(dict[str, Any], read_project(rig.out).capture)


def _requested_buffers(kernel: StreamKernel) -> list[int]:
    """Every VIDIOC_REQBUFS count the stream asked for: the allocation, then the release."""
    return [
        struct.unpack_from("=I", packed, 0)[0]
        for request, packed in kernel.calls
        if request == VIDIOC_REQBUFS
    ]


def _in_stream_restore(fd: int) -> list[tuple]:
    return [
        ("set", fd, "frame_time", 20000),
        ("set", fd, "exposure_time", 20000),
        ("read", fd),
    ]


def _before_stream() -> list[tuple]:
    """The sysfs-only quiet window, then the stream's own boundary witness."""
    return [("witness", 1), ("quiet",), ("witness", 2)]


def _post_quiet(*, restore: bool) -> list[tuple]:
    written = [("set", 901, "frame_time", 20000), ("set", 901, "exposure_time", 20000)]
    return [
        ("close", 900),
        ("quiet",),
        ("wait", 10.0),
        ("witness", 3),
        ("open", 901),
        *(written if restore else []),
        ("read", 901),
        ("close", 901),
        ("observe", "after_final_control_close", 2.0),
    ]


@pytest.mark.parametrize("how", ["--exposure-ms 20", "--exposure-ms 20.0", "config states 20"])
def test_the_ordinary_sweep_sends_no_control_and_streams_exactly_as_before(
    monkeypatch, stream_kernel, tmp_path: Path, capsys, how: str
) -> None:
    """The power-on 20 ms, named or stated: no session, no XU request, the same stream call.

    The call is compared key for key with what the sweep passed before the
    control existed, and the record it writes with the fields it wrote then.
    Leaving the exposure out is no longer this sweep: since 2026-10-15 it runs
    at the default 10 ms, and 20 has to be asked for.
    """

    def forbidden() -> DeviceSeams:
        raise AssertionError("the ordinary sweep must never build an exposure session")

    monkeypatch.setattr(depth_exposure, "live_seams", forbidden)
    kernel = stream_kernel(tuple(whole_frame(0x40 + n, buffer_index=n % 4) for n in range(6)))
    calls: list[dict[str, object]] = []
    real = v4l2_stream.stream_frames

    def spy(**kwargs: object) -> v4l2_stream.StreamResult:
        calls.append(kwargs)
        return real(**kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(v4l2_stream, "stream_frames", spy)
    out = tmp_path / "sweep"
    argv = ["sweep", str(out), "--frames", "6", "--decimate", "2", "--json"]
    if how == "config states 20":
        assert config_module.set_depth_exposure_ms(20) is True
    else:
        argv += how.split()

    assert main(argv) == 0

    (call,) = calls
    assert set(call) == {"frames", "decimate", "duration_s", "on_frame"}
    assert (call["frames"], call["decimate"], call["duration_s"]) == (6, 2, 400.0)
    payload = json.loads(capsys.readouterr().out)
    assert set(payload) == {
        "command",
        "project_file",
        "kept",
        "colour_frames",
        "delivered",
        "dropped_by_sequence",
        "short_frames",
        "first_frame_ms",
        "stopped_early",
        "stop_reason",
    }
    assert payload["kept"] == 3
    # The words an ordinary run ends in are the words a budgeted one borrows.
    assert payload["stopped_early"] is False
    assert payload["stop_reason"] == FRAMES_REACHED_REASON
    assert set(read_project(out).capture) == {
        "source",
        "frames_requested",
        "decimate",
        "duration_s",
        "frames_written",
        "frame_times_s",
        "delivered",
        "dropped_by_sequence",
        "short_frames",
        "stopped_early",
        "stop_reason",
        "colour_frames",
        # The band this setup is configured for, read back by reconstruct;
        # recording it touches no device.
        "depth_band",
    }
    assert not (out / depth_exposure.RECORD_NAME).exists()
    assert _requested_buffers(kernel) == [4, 0]


@pytest.mark.parametrize("exposure", ["10", None])
def test_a_10_ms_sweep_sends_exactly_the_planned_controls_in_order(
    rig: Rig, capsys, exposure: str | None
) -> None:
    """Baseline read; in-stream write and readback; settle; in-stream restore; quiet readback.

    ``--exposure-ms 10``, or no exposure named at all: the default is 10 ms, and
    it goes through the same session, controls, record and project file.
    """
    kernel = rig.stream(20)

    assert rig.sweep(exposure=exposure) == 0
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
    # The write rides on the first delivery, after it was dequeued and before
    # the second; the restore comes after the last delivery.
    timeline = rig.timeline
    first_write = timeline.index(("set", stream_fd, "exposure_time", 10000))
    restore = timeline.index(("set", stream_fd, "exposure_time", 20000))
    assert timeline.index(("dq", 1)) < first_write < timeline.index(("dq", 2))
    assert timeline.index(("dq", 20)) < restore
    assert rig.mini.settings == dict(BASELINE)

    # Deliveries 0-12 were discarded; 13-19 were kept, byte for byte.
    assert rig.frames() == [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in range(13, 20)]
    payload = json.loads(capsys.readouterr().out)
    assert payload["kept"] == 7
    capture = read_project(rig.out).capture
    # Seven asked for after the settle, twenty delivered: the run ended because
    # the seven were in, which is how any run whose frame count is up ends.
    assert capture["frames_requested"] == 7
    assert capture["frames_written"] == 7
    assert capture["delivered"] == 20
    assert capture["stopped_early"] is False
    assert capture["stop_reason"] == FRAMES_REACHED_REASON
    project = cast(dict[str, Any], capture["depth_exposure"])
    for record in (payload["depth_exposure"], project):
        assert record["frames"]["requested"] == 7
        assert record["frames"]["discarded_during_settle"] == 13
        assert record["frames"]["delivered_after_settle"] == 7
        assert record["frames"]["kept"] == 7
        assert record["frames"]["requested_met"] is True
        assert record["requested_exposure_us"] == 10000
        assert record["baseline_readback"] == dict(BASELINE)
        assert record["applied"]["readback"] == {**BASELINE, "exposure_time": 10000}
        assert record["applied"]["readback_verified"] is True
        assert record["applied"]["at_delivery"] == 0
        assert record["settle"]["discarded_deliveries"] == list(range(13))
        assert record["settle"]["first_keepable_delivery"] == 13
        assert record["restoration"]["outcome"] == "in_stream_verified"
        assert record["restoration"]["in_stream"]["readback"] == dict(BASELINE)
        assert record["restoration"]["post_quiet"]["readback"] == dict(BASELINE)
        assert record["restoration"]["post_quiet"]["restore_written"] is False
    assert rig.record()["usb_stop_boundary"] is not None


def _sweep_args(**overrides: object) -> argparse.Namespace:
    """The fields the sweep's exposure decision reads, as the parser leaves them."""
    fields: dict[str, object] = {
        "exposure_ms": None,
        "frame_time_ms": None,
        "rgb": False,
        "frames": 7,
        "json": True,
    }
    return argparse.Namespace(**{**fields, **overrides})


def test_the_exposure_a_sweep_asks_for_is_the_flag_then_the_file_then_the_default(capsys) -> None:
    request = cli._sweep_exposure_request

    # Nothing named, nothing stated: the documented default.
    assert config_module.DEFAULT_DEPTH_EXPOSURE_MS == 10
    assert request(_sweep_args()) == ((20_000, 10_000), None)
    # The file states one.
    config_module.set_depth_exposure_ms(14)
    assert request(_sweep_args()) == ((20_000, 14_000), None)
    # The flag beats the file.
    assert request(_sweep_args(exposure_ms=9.0)) == ((20_000, 9_000), None)
    # 20 is the power-on value, whoever says it: no session, no control.
    assert request(_sweep_args(exposure_ms=20.0)) == (None, None)
    config_module.set_depth_exposure_ms(20)
    assert request(_sweep_args()) == (None, None)
    assert capsys.readouterr().err == ""


def test_a_config_file_the_control_would_refuse_stops_a_sweep_that_names_no_exposure(
    capsys,
) -> None:
    path = config_module.config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("[captures]\ndepth_exposure_ms = 25\n", encoding="utf-8")

    exposure, refused = cli._sweep_exposure_request(_sweep_args())

    assert exposure is None
    assert refused == EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
    err = capsys.readouterr().err
    assert "no sweep was started" in err and "depth_exposure_ms" in err
    # Naming the exposure on the command line does not consult the file.
    assert cli._sweep_exposure_request(_sweep_args(exposure_ms=10.0)) == ((20_000, 10_000), None)


def test_a_defaulted_exposure_is_announced_on_stderr_in_text_mode_only(capsys) -> None:
    request = cli._sweep_exposure_request

    assert request(_sweep_args(json=False)) == ((20_000, 10_000), None)
    assert "depth exposure 10 ms (the default); --exposure-ms 20 keeps" in capsys.readouterr().err

    # A named exposure needs no announcement, and JSON mode keeps stderr for errors.
    assert request(_sweep_args(json=False, exposure_ms=10.0)) == ((20_000, 10_000), None)
    assert request(_sweep_args(json=True)) == ((20_000, 10_000), None)
    assert capsys.readouterr().err == ""


@pytest.mark.parametrize(
    "overrides,why",
    [
        ({"rgb": True}, "--rgb cannot be combined"),
        ({"frames": 0}, "asks for no frames to keep"),
        ({"frames": 5990}, "leaves no room for the settle"),
    ],
)
@pytest.mark.parametrize("stated", [None, 12])
def test_an_exposure_nobody_named_never_breaks_a_sweep_that_used_to_work(
    capsys, overrides: dict[str, object], why: str, stated: int | None
) -> None:
    """A default must not turn a command that worked into a refusal.

    Named on the command line these combinations are refused, above. Left to the
    default or to the file, the sweep keeps the power-on exposure it always ran
    at, sends no control, and says on stderr what it did not apply and why.
    """
    if stated is not None:
        config_module.set_depth_exposure_ms(stated)

    assert cli._sweep_exposure_request(_sweep_args(**overrides)) == (None, None)

    err = capsys.readouterr().err
    expected = f"{stated or config_module.DEFAULT_DEPTH_EXPOSURE_MS} ms"
    assert f"depth exposure {expected} (" in err and "was not applied" in err
    assert why in err and "--exposure-ms 20" in err


def test_the_text_report_names_the_readback_the_settle_and_the_restoration(
    rig: Rig, capsys
) -> None:
    rig.stream(20)

    assert rig.sweep(as_json=False) == 0

    captured = capsys.readouterr()
    assert "kept 7 of 20 delivered frames" in captured.out
    assert (
        "depth exposure 10 ms: readback verified at delivery 0 "
        "(frame_time 20000, exposure_time 10000, auto_expo_mode 0)" in captured.out
    )
    assert "settle: 13 deliveries discarded (0-12); frames kept from delivery 13" in captured.out
    assert (
        "frames: 7 asked for after the settle; 13 deliveries discarded in it, "
        "7 delivered after it, 7 kept\n" in captured.out
    )
    assert "restoration: in_stream_verified" in captured.out
    assert "waiting 6 s for a stable USB identity" in captured.err
    assert "waiting 6 s for the scanner to re-enumerate" in captured.err
    assert "NOT RESTORED" not in captured.err


def test_the_settle_rule_also_waits_out_a_second_after_the_readback(rig: Rig, capsys) -> None:
    """Twelve discards at 1/16 s apart is 0.75 s: three more go before a frame is kept.

    The seven frames asked for follow all sixteen discards, so the sweep takes
    twenty-three deliveries; the extra three are not subtracted from the seven.
    """
    rig.stream(23, step=0.0625)

    assert rig.sweep() == 0

    record = json.loads(capsys.readouterr().out)["depth_exposure"]
    assert record["settle"]["discarded_deliveries"] == list(range(16))
    assert record["settle"]["first_keepable_delivery"] == 16
    assert record["frames"]["discarded_during_settle"] == 16
    assert rig.frames() == [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in range(16, 23)]


def test_decimation_still_chooses_which_settled_frames_are_kept(rig: Rig, capsys) -> None:
    rig.stream(20)

    assert rig.sweep("--decimate", "3") == 0

    # Slots 0, 3, ... 18; the settle withholds every slot before delivery 13.
    assert rig.frames() == [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in (15, 18)]
    assert json.loads(capsys.readouterr().out)["kept"] == 2


def test_an_unexpected_baseline_is_refused_without_a_write_or_a_stream(rig: Rig, capsys) -> None:
    """A scanner left at 10 ms by an earlier run is found, and nothing is written to it."""
    rig.mini.settings["exposure_time"] = 10000
    kernel = rig.stream(20)

    assert rig.sweep() == 5

    assert rig.sequence() == [*_before_stream(), ("open", 900), ("read", 900), ("close", 900)]
    assert rig.writes() == []
    assert kernel.count(VIDIOC_STREAMON) == 0
    err = capsys.readouterr().err
    assert "no sweep was started" in err and "No setting was written" in err
    assert "power-cycle" in err
    assert rig.record()["baseline_readback"]["exposure_time"] == 10000
    assert rig.record()["restoration"]["outcome"] == "no_write_issued"
    # No sweep was started, so there is no scan for a project file to describe.
    assert not project_path_for(rig.out).exists()


@pytest.mark.parametrize("exposure", ["6", "21", "0", "-5", "10.5", "nan", "inf"])
def test_an_out_of_range_exposure_is_refused_before_anything_is_opened(
    rig: Rig, capsys, exposure: str
) -> None:
    kernel = rig.stream(20)

    assert rig.sweep(exposure=exposure) == 5

    assert rig.timeline == []
    assert rig.mini.wire == []
    assert kernel.calls == []
    assert not rig.out.exists()
    assert "whole milliseconds from 7 to 20" in capsys.readouterr().err


@pytest.mark.parametrize(
    "extra,frames,why",
    [
        (("--rgb",), 20, "--rgb cannot be combined"),
        ((), 0, "asks for no frames to keep"),
        ((), -3, "asks for no frames to keep"),
        ((), 5990, "leaves no room for the settle"),
    ],
)
def test_combinations_that_cannot_work_are_refused_before_anything_is_opened(
    rig: Rig, capsys, extra: tuple[str, ...], frames: int, why: str
) -> None:
    kernel = rig.stream(20)

    assert rig.sweep(*extra, frames=frames) == 5

    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert why in capsys.readouterr().err


@pytest.mark.parametrize(
    "failure,code",
    [
        (RuntimeError("synthetic failure inside the stream"), 7),
        (KeyboardInterrupt(), 13),
        (SignalReceived(signal.SIGINT, "a synthetic test"), 13),
    ],
)
def test_the_restore_runs_in_the_stream_when_recording_is_cut_short(
    rig: Rig, capsys, failure: BaseException, code: int
) -> None:
    """Mid-recording, after frames were kept: restore before STREAMOFF, then read back only."""
    rig.stream(20, inject_at=16, inject=failure)

    assert rig.sweep() == code

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    restore = rig.timeline.index(("set", stream_fd, "exposure_time", 20000))
    assert rig.timeline.index(("dq", 16)) < restore
    assert ("dq", 17) not in rig.timeline
    assert rig.frames() == [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in (13, 14, 15)]
    assert rig.mini.settings == dict(BASELINE)
    record = rig.record()
    assert record["restoration"]["outcome"] == "in_stream_verified"
    assert record["restoration"]["in_stream"]["ended_by"].startswith(type(failure).__name__)
    # The capture's own record is written on this path too: three frames were kept.
    capture = _project_capture(rig)
    assert capture["source"] == "sweep"
    assert capture["frames_written"] == 3
    assert len(capture["frame_times_s"]) == 3
    assert capture["stopped_early"] is True
    assert capture["error"].startswith(type(failure).__name__)
    assert capture["depth_exposure"]["restoration"]["outcome"] == "in_stream_verified"
    assert capture["depth_exposure"]["frames"]["delivered_after_settle"] == 3
    assert capture["depth_exposure"]["frames"]["requested_met"] is False
    captured = capsys.readouterr()
    assert "restoration: in_stream_verified" in captured.err
    assert json.loads(captured.out)["project_file"] == str(project_path_for(rig.out))
    assert POWER_CYCLE not in captured.err


def test_a_frame_the_disk_refuses_with_eio_is_not_mistaken_for_a_usb_fault(
    rig: Rig, monkeypatch, capsys
) -> None:
    """EIO is a transport errno on the wire, and an ordinary one from a disk."""
    rig.stream(20)
    real_write = Path.write_bytes

    def write_bytes(self: Path, data: bytes) -> int:
        if self.name.startswith("frame_"):
            raise OSError(errno.EIO, "synthetic disk error")
        return real_write(self, data)

    monkeypatch.setattr(Path, "write_bytes", write_bytes)

    assert rig.sweep() == 7

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    assert rig.frames() == []
    assert rig.record()["restoration"]["outcome"] == "in_stream_verified"
    assert rig.record()["first_transport_fault"] is None
    assert "could not be written" in capsys.readouterr().err
    capture = _project_capture(rig)
    assert capture["frames_written"] == 0
    assert capture["stopped_early"] is True
    assert capture["error"].startswith("SweepFrameNotWritten")


@pytest.mark.parametrize("how", ["ignored", "raised"])
def test_a_failed_in_stream_restore_falls_back_to_the_post_quiet_restore(
    rig: Rig, capsys, how: str
) -> None:
    """The fallback write comes only after the quiet boundary, on a fresh descriptor."""
    rig.stream(20)
    if how == "ignored":
        rig.mini.apply = lambda fd, name, value, nth: not (name == "exposure_time" and nth == 2)
    else:

        def before(fd: int, text: str) -> None:
            if text.startswith("echo s 0x911 20000") and fd == rig.stream_fd:
                raise OSError(errno.EINVAL, "synthetic refusal")

        rig.mini.before = before

    assert rig.sweep() == 0

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    # A refused exposure write never reaches the log: only the frame time went.
    in_stream = (
        _in_stream_restore(stream_fd) if how == "ignored" else _in_stream_restore(stream_fd)[:1]
    )
    tail = [*in_stream, ("v4l2", "STREAMOFF", stream_fd), *_post_quiet(restore=True)]
    assert rig.sequence()[-len(tail) :] == tail
    assert rig.mini.settings == dict(BASELINE)
    record = json.loads(capsys.readouterr().out)["depth_exposure"]
    assert record["restoration"]["outcome"] == "post_quiet_restored"
    assert record["restoration"]["in_stream"]["verified"] is False
    assert record["restoration"]["post_quiet"]["restore_written"] is True


@pytest.mark.parametrize(
    "failure",
    [
        "restore ignored everywhere",
        "transport fault on the restore",
        "transport fault on the stream",
        "no quiet boundary",
        "scanner never came back",
    ],
)
def test_an_unverified_restoration_exits_nonzero_and_says_to_power_cycle(
    rig: Rig, capsys, failure: str
) -> None:
    inject: BaseException | None = None
    if failure == "restore ignored everywhere":
        rig.mini.apply = lambda fd, name, value, nth: not (name == "exposure_time" and nth >= 2)
    elif failure == "transport fault on the restore":

        def before(fd: int, text: str) -> None:
            if text.startswith("echo s 0x911 20000"):
                raise OSError(errno.EPROTO, "synthetic protocol error")

        rig.mini.before = before
    elif failure == "transport fault on the stream":
        inject = OSError(errno.EPROTO, "synthetic protocol error on DQBUF")
    elif failure == "no quiet boundary":
        rig.quiet_errors[2] = UsbIdentityUnavailable("synthetic: did not settle")
    else:
        rig.ready = False
    rig.stream(20, inject_at=16 if inject is not None else None, inject=inject)

    assert rig.sweep() == depth_exposure.RESTORATION_FAILED_EXIT

    err = capsys.readouterr().err
    assert "DEPTH EXPOSURE NOT RESTORED" in err
    assert POWER_CYCLE in err
    assert err.rstrip().endswith("before the next capture.")
    assert rig.record()["restoration"]["outcome"] == "failed"
    if failure == "restore ignored everywhere":
        assert rig.mini.settings["exposure_time"] == 10000
        assert rig.record()["restoration"]["post_quiet"]["restore_written"] is True
    else:
        # Nothing was sent after the stream closed: no reopen, no write, no read.
        assert ("open", 901) not in rig.timeline
    if failure == "transport fault on the restore":
        assert rig.record()["first_transport_fault"]["errno_name"] == "EPROTO"
        # The faulted write was the last request of all; not even the
        # file-selector cleanup followed it.
        assert rig.mini.wire[-1][3].rstrip(b"\x00") == b"echo s 0x911 20000 >/dev/rk_preisp"
    if failure == "transport fault on the stream":
        assert rig.record()["first_transport_fault"]["where"] == "depth stream"
        # No in-stream restore either: the last request is the one that
        # cleared the file selection after the 10 ms readback, at delivery 0.
        assert rig.mini.wire[-1][1:] == (1, 0x01, bytes(60))
        assert ("set", rig.stream_fd, "exposure_time", 20000) not in rig.timeline


def test_an_exposure_the_scanner_does_not_take_stops_the_capture_and_restores(
    rig: Rig, capsys
) -> None:
    """A readback that disagrees ends the stream at once; nothing is kept; 20 ms goes back."""
    rig.stream(20)
    rig.mini.apply = lambda fd, name, value, nth: not (name == "exposure_time" and nth == 1)

    assert rig.sweep() == 5

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.dequeued == 1
    assert rig.frames() == []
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
    captured = capsys.readouterr()
    record = json.loads(captured.out)["depth_exposure"]
    assert record["applied"]["readback_verified"] is False
    assert record["restoration"]["outcome"] == "in_stream_verified"
    assert "did not verify" in captured.err
    capture = _project_capture(rig)
    assert capture["stop_reason"] == v4l2_stream.CALLER_STOP_REASON
    assert capture["stopped_early"] is True
    assert capture["depth_exposure"]["frames"]["requested_met"] is False


def test_a_scanner_that_reenumerates_after_the_final_close_is_reported(rig: Rig, capsys) -> None:
    rig.stream(20)
    rig.post_close_stable = False

    assert rig.sweep() == 7

    err = capsys.readouterr().err
    assert "USB identity changed within 2 s" in err
    assert POWER_CYCLE not in err
    assert rig.record()["restoration"]["outcome"] == "in_stream_verified"


def test_the_session_refuses_without_opening_when_the_identity_is_not_exact(
    rig: Rig, capsys
) -> None:
    def no_identity(_serial: str) -> FakeWitness:
        raise UsbIdentityUnavailable("0 USB devices report 2207:110c; exactly one is required")

    rig.monkeypatch.setattr(
        depth_exposure, "live_seams", lambda: dataclasses.replace(rig.seams, witness=no_identity)
    )
    kernel = rig.stream(20)

    assert rig.sweep() == 2

    assert rig.timeline == [] and rig.mini.wire == [] and kernel.calls == []
    assert "nothing was opened" in capsys.readouterr().err


def test_a_scanner_still_reenumerating_before_the_sweep_is_refused_unopened(
    rig: Rig, capsys
) -> None:
    """A stream closed moments before must finish re-enumerating before any control."""
    rig.quiet_errors[1] = UsbIdentityUnavailable("synthetic: identity changed in the window")
    kernel = rig.stream(20)

    assert rig.sweep() == 2

    assert rig.timeline == [("witness", 1), ("quiet",)]
    assert rig.mini.wire == [] and kernel.calls == []
    err = capsys.readouterr().err
    assert "may still have been re-enumerating" in err and "nothing was opened" in err


def test_a_refusal_is_a_scanner_error_with_a_status() -> None:
    refusal = DepthExposureRefused("synthetic", status=DoctorStatus.DEVICE_ABSENT)
    assert refusal.status == DoctorStatus.DEVICE_ABSENT
    assert DepthExposureRefused("synthetic").status == DoctorStatus.UNSUPPORTED_MODE


# --- the frame budget ---------------------------------------------------------


def _frames_of(slots: Iterable[int]) -> list[bytes]:
    """The bytes of the frames kept from these delivery slots, as ``Rig.stream`` scripts them."""
    return [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in slots]


@pytest.mark.parametrize(
    "decimate,slots", [(1, range(13, 73)), (3, range(15, 73, 3))], ids=["every-frame", "one-in-3"]
)
def test_the_frames_asked_for_are_counted_after_the_settle(
    rig: Rig, capsys, decimate: int, slots: range
) -> None:
    """--frames 60 is sixty deliveries after the thirteen the settle discards, not sixty in all.

    Counting the discards among them kept 46 of 60 and said nothing. At every
    frame it is sixty kept; at one in three it is the twenty the ordinary sweep
    keeps of sixty deliveries.
    """
    rig.stream(73)

    assert rig.sweep("--decimate", str(decimate), frames=60) == 0

    assert rig.dequeued == 73
    assert rig.frames() == _frames_of(slots)
    payload = json.loads(capsys.readouterr().out)
    assert payload["kept"] == len(slots)
    assert payload["delivered"] == 73
    assert payload["stopped_early"] is False
    assert payload["stop_reason"] == FRAMES_REACHED_REASON
    frames = payload["depth_exposure"]["frames"]
    assert frames["requested"] == 60
    assert frames["discarded_during_settle"] == 13
    assert frames["delivered_after_settle"] == 60
    assert frames["kept"] == len(slots)
    assert frames["requested_met"] is True
    capture = _project_capture(rig)
    assert capture["frames_requested"] == 60
    assert capture["frames_written"] == len(slots)
    assert capture["depth_exposure"]["frames"] == frames


def test_one_frame_after_the_settle_is_the_smallest_sweep(rig: Rig, capsys) -> None:
    """Fourteen deliveries - the write's, the twelve, and one - used to be the refusal floor."""
    rig.stream(14)

    assert rig.sweep(frames=1) == 0

    assert rig.dequeued == 14
    assert rig.frames() == _frames_of([13])
    assert json.loads(capsys.readouterr().out)["kept"] == 1


def test_a_settle_that_outruns_the_ceiling_is_reported_not_passed_off_as_the_frames(
    rig: Rig, capsys
) -> None:
    """Deliveries so fast that the 1.0 s rule still holds at the ceiling: nothing kept, said so."""
    ceiling = delivery_ceiling(2)
    rig.stream(ceiling + 5, step=0.001)

    assert rig.sweep(frames=2, as_json=False) == 0

    assert rig.dequeued == ceiling == 2 + 1 + SETTLE_DELIVERIES + DELIVERY_ALLOWANCE
    assert rig.frames() == []
    captured = capsys.readouterr()
    assert f"kept 0 of {ceiling} delivered frames" in captured.out
    assert "frames: 2 asked for after the settle;" in captured.out
    assert (
        "0 delivered after it, 0 kept - the run ended before all of them followed it"
        in captured.out
    )
    assert rig.record()["frames"]["requested_met"] is False


def test_a_short_delivery_is_not_a_frame_a_discard_or_part_of_the_budget(rig: Rig, capsys) -> None:
    """Three torn deliveries (358402 of 512000 bytes) among the first twenty-one.

    The first cannot carry the write, because it is not a frame, so the write
    waits for delivery 1. The others fall inside the settle and inside the
    budget and are neither discarded nor counted: they are not there.
    """
    rig.stream(22, short_at=(0, 5, 16))

    assert rig.sweep(frames=5) == 0

    assert rig.dequeued == 21
    stream_fd = rig.stream_fd
    assert stream_fd is not None
    first_write = rig.timeline.index(("set", stream_fd, "exposure_time", 10000))
    assert rig.timeline.index(("dq", 2)) < first_write < rig.timeline.index(("dq", 3))
    record = rig.record()
    assert record["applied"]["at_delivery"] == 1
    assert record["settle"]["discarded_deliveries"] == [1, 2, 3, 4, *range(6, 15)]
    assert record["settle"]["first_keepable_delivery"] == 15
    assert rig.frames() == _frames_of([15, 17, 18, 19, 20])
    assert record["frames"]["delivered_after_settle"] == 5
    payload = json.loads(capsys.readouterr().out)
    assert payload["delivered"] == 21
    assert payload["short_frames"] == 3
    assert payload["kept"] == 5


# --- a stream that ends in an error -------------------------------------------


@pytest.mark.parametrize("number", sorted(TRANSPORT_ERRNOS), ids=errno.errorcode.get)
def test_a_transport_errno_from_the_stream_stops_all_control_and_says_to_power_cycle(
    rig: Rig, capsys, number: int
) -> None:
    """ENODEV, EPROTO, ETIMEDOUT, EIO or EPIPE out of the stream: the USB stack may be gone.

    Nothing more is sent - no in-stream restore, no reopen after the close - the
    exit status is the restoration's, and the frames kept before the fault have
    their project file all the same.
    """
    failure = OSError(number, "synthetic transport fault on DQBUF")
    rig.stream(20, inject_at=16, inject=failure)

    assert rig.sweep() == depth_exposure.RESTORATION_FAILED_EXIT

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    record = rig.record()
    fault = record["first_transport_fault"]
    assert (fault["where"], fault["errno_name"]) == ("depth stream", errno.errorcode[number])
    assert record["restoration"]["in_stream"]["attempted"] is False
    assert record["restoration"]["outcome"] == "failed"
    assert ("set", stream_fd, "exposure_time", 20000) not in rig.timeline
    assert ("open", 901) not in rig.timeline
    assert rig.sequence()[-3:] == [("v4l2", "STREAMOFF", stream_fd), ("close", 900), ("quiet",)]
    captured = capsys.readouterr()
    assert "DEPTH EXPOSURE NOT RESTORED" in captured.err
    assert POWER_CYCLE in captured.err
    assert json.loads(captured.out)["project_file"] == str(project_path_for(rig.out))
    capture = _project_capture(rig)
    assert capture["frames_written"] == 3
    assert capture["stopped_early"] is True
    assert capture["error"].startswith(type(failure).__name__)
    assert capture["depth_exposure"]["restoration"]["outcome"] == "failed"


def test_an_errno_that_is_not_a_transport_fault_still_restores_in_the_stream(
    rig: Rig, capsys
) -> None:
    rig.stream(20, inject_at=16, inject=OSError(errno.EINVAL, "synthetic refusal on DQBUF"))

    assert rig.sweep() == EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    record = rig.record()
    assert record["first_transport_fault"] is None
    assert record["restoration"]["outcome"] == "in_stream_verified"
    assert "capture failed" in capsys.readouterr().err
    assert _project_capture(rig)["frames_written"] == 3


def test_a_stalled_stream_still_restores_the_exposure_and_keeps_what_it_got(
    rig: Rig, capsys
) -> None:
    """The device stops after delivery 15; a stall is no USB fault, so 20 ms goes back."""
    rig.stream(16, stall_s=0.05)

    assert rig.sweep(as_json=False) == EXIT_CODES[DoctorStatus.NO_FRAMES]

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    assert rig.frames() == _frames_of([13, 14, 15])
    record = rig.record()
    assert record["first_transport_fault"] is None
    assert record["restoration"]["outcome"] == "in_stream_verified"
    assert record["restoration"]["in_stream"]["ended_by"].startswith("StreamStalled")
    err = capsys.readouterr().err
    assert "capture refused: no frame within 0.05 s at index 16" in err
    assert f"project file: {project_path_for(rig.out)}" in err
    capture = _project_capture(rig)
    assert capture["frames_written"] == 3
    assert capture["error"].startswith("StreamStalled")


def test_a_stream_that_never_delivers_writes_nothing_and_leaves_no_project_file(
    rig: Rig, capsys
) -> None:
    rig.stream(0, stall_s=0.05)

    assert rig.sweep() == EXIT_CODES[DoctorStatus.NO_FRAMES]

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.sequence() == [
        *_before_stream(),
        ("open", 900),
        ("read", 900),
        ("v4l2", "STREAMON", stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        ("close", 900),
    ]
    assert rig.writes() == []
    assert rig.record()["restoration"]["outcome"] == "no_write_issued"
    assert not project_path_for(rig.out).exists()
    assert "capture refused: no frame within 0.05 s at index 0" in capsys.readouterr().err


# --- signals, delivered for real ----------------------------------------------


def _owns_signal(signum: int) -> None:
    """Fail, rather than let the signal take the test process down, unless a guard owns it."""
    handler = signal.getsignal(signum)
    assert callable(handler)
    assert handler is not signal.default_int_handler


def _need_the_main_thread() -> None:
    if threading.current_thread() is not threading.main_thread():
        pytest.skip("signal handlers can only be installed from the main thread")


@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM], ids=["SIGINT", "SIGTERM"])
def test_a_real_signal_during_the_recording_restores_the_exposure_and_exits_13(
    rig: Rig, capsys, signum: signal.Signals
) -> None:
    """The first signal unwinds the stream through the real handler, and the restore still runs."""
    _need_the_main_thread()

    def deliver() -> None:
        _owns_signal(signum)
        signal.raise_signal(signum)

    rig.stream(20, inject_at=16, inject=deliver)

    assert rig.sweep() == depth_exposure.INTERRUPTED_EXIT

    stream_fd = rig.stream_fd
    assert stream_fd is not None
    tail = [
        *_in_stream_restore(stream_fd),
        ("v4l2", "STREAMOFF", stream_fd),
        *_post_quiet(restore=False),
    ]
    assert rig.sequence()[-len(tail) :] == tail
    assert rig.frames() == _frames_of([13, 14, 15])
    assert rig.mini.settings == dict(BASELINE)
    assert (
        f"sweep interrupted: {signum.name} received while a sweep at a shorter depth "
        "exposure was running" in capsys.readouterr().err
    )
    assert rig.record()["restoration"]["in_stream"]["ended_by"].startswith("SignalReceived")
    assert _project_capture(rig)["frames_written"] == 3


def test_a_signal_during_the_in_stream_restore_is_recorded_and_does_not_abandon_it(
    rig: Rig,
) -> None:
    """A signal must not cut the restore short: it is absorbed, listed, and the restore ends."""
    _need_the_main_thread()
    rig.stream(20)
    sent: list[int | None] = []

    def before(fd: int, text: str) -> None:
        if text.startswith("echo s 0x911 20000") and fd == rig.stream_fd:
            sent.append(fd)
            _owns_signal(signal.SIGINT)
            signal.raise_signal(signal.SIGINT)

    rig.mini.before = before

    assert rig.sweep() == 0

    assert sent == [rig.stream_fd]
    record = rig.record()
    assert record["deferred_signals"] == [signal.SIGINT]
    assert record["restoration"]["outcome"] == "in_stream_verified"
    assert record["restoration"]["in_stream"]["verified"] is True
    assert rig.mini.settings == dict(BASELINE)


# --- the session's own counting -----------------------------------------------


def _record(index: int, *, complete: bool = True) -> v4l2_stream.FrameRecord:
    return v4l2_stream.FrameRecord(
        index=index,
        sequence=index,
        buffer_index=index % 4,
        bytes_used=EXPECTED_FRAME_BYTES if complete else 358402,
        monotonic=float(index),
        gap_ms=None,
        complete=complete,
    )


def test_a_session_given_its_frames_asks_the_stream_to_stop_when_they_have_followed_the_settle(
    rig: Rig,
) -> None:
    session = DepthExposureSession(10000, REAL_SERIAL, frames=5)

    for index in range(25):
        session.stream_control(17, _record(index))
        if session.should_stop():
            break
        rig.clock.advance(0.25)

    # Delivery 13 is the first one kept, and the first of the five.
    assert session.first_keepable == 13
    assert index == 17
    assert session.after_settle == 5 and session.budget_met
    assert session.abort_reason is None


def test_a_session_given_no_frames_counts_nothing_and_never_ends_the_stream(rig: Rig) -> None:
    """The window decides for itself when to stop; its session must not decide for it."""
    session = DepthExposureSession(10000, REAL_SERIAL)

    for index in range(40):
        session.stream_control(17, _record(index))
        rig.clock.advance(0.25)
        assert session.should_stop() is False

    assert session.first_keepable == 13
    assert not session.budget_met
    assert "frames" not in session.record()
    lines = session.summary_lines()
    assert "  settle: 13 deliveries discarded (0-12); frames kept from delivery 13" in lines
    assert not any(line.lstrip().startswith("frames:") for line in lines)


@pytest.mark.parametrize("frames", [0, -1])
def test_a_session_asked_for_no_frames_is_refused_before_it_reaches_the_device(
    monkeypatch, frames: int
) -> None:
    def untouchable() -> DeviceSeams:
        raise AssertionError("a refused session must not reach for the device")

    monkeypatch.setattr(depth_exposure, "live_seams", untouchable)
    with pytest.raises(DepthExposureNotAllowed, match="at least one"):
        DepthExposureSession(10000, REAL_SERIAL, frames=frames)


@pytest.mark.parametrize("frames", [1, 60, 1250])
def test_the_stream_is_allowed_the_whole_settle_and_the_spare_beyond_the_frames(
    frames: int,
) -> None:
    assert delivery_ceiling(frames) == frames + 1 + SETTLE_DELIVERIES + DELIVERY_ALLOWANCE
    assert delivery_ceiling(frames) >= frames + depth_exposure.MIN_DELIVERIES - 1


def test_the_most_frames_the_stream_can_carry_after_a_settle_is_accepted(capsys) -> None:
    from scanner3d import cli

    most = v4l2_stream.MAX_FRAMES - delivery_ceiling(0)

    def ask(frames: int) -> tuple[tuple[int, int] | None, int | None]:
        args = SimpleNamespace(exposure_ms=10, rgb=False, frames=frames)
        return cli._sweep_exposure_request(cast(Any, args))

    assert ask(most) == ((20000, 10000), None)
    assert ask(most + 1) == (None, EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE])
    assert f"at most {most} frames" in capsys.readouterr().err


# --- the frame time ------------------------------------------------------------


@pytest.mark.parametrize("milliseconds", [7, 10, 10.0, 14, 20])
def test_a_whole_millisecond_frame_time_from_7_to_20_is_accepted(milliseconds: float) -> None:
    assert requested_frame_time_us(milliseconds) == round(milliseconds * 1000)


@pytest.mark.parametrize("milliseconds", [6, 21, 10.5, True, float("nan"), "10"])
def test_any_other_frame_time_is_refused_before_anything_is_opened(milliseconds: object) -> None:
    with pytest.raises(DepthExposureNotAllowed, match="frame time"):
        requested_frame_time_us(milliseconds)  # type: ignore[arg-type]


def test_a_shorter_frame_time_is_written_after_the_exposure_as_set_timing_does(
    timing_tool, monkeypatch
) -> None:
    """Shortening: exposure first, then the frame time; the same two commands the probe sent."""
    tool_side, port_side = FakeMini(), FakeMini()
    monkeypatch.setattr(timing_tool, "fcntl", SimpleNamespace(ioctl=tool_side.ioctl))

    timing_tool.set_timing(17, 10000, 9000)
    _channel(port_side).write_timing(17, 10000, 9000, from_frame_time_us=20000)

    def sets(mini: FakeMini) -> list[bytes]:
        texts = [payload.rstrip(b"\x00") for _fd, _sel, _query, payload in mini.wire]
        return [text for text in texts if text.startswith(b"echo s 0x91")]

    assert (
        sets(port_side)
        == sets(tool_side)
        == [
            b"echo s 0x911 9000 >/dev/rk_preisp",
            b"echo s 0x910 10000 >/dev/rk_preisp",
        ]
    )
    assert port_side.settings["frame_time"] == 10000
    assert port_side.violations == tool_side.violations == []


def test_restoring_from_a_shorter_frame_time_writes_the_frame_time_first() -> None:
    mini = FakeMini(frame_time=7000, exposure_time=7000)

    _channel(mini).write_timing(17, 20000, 20000, from_frame_time_us=7000)

    assert [event[2:] for event in mini.timeline if event[0] == "set"] == [
        ("frame_time", 20000),
        ("exposure_time", 20000),
    ]
    assert mini.settings == dict(BASELINE)
    assert mini.violations == []


@pytest.mark.parametrize(
    "pair",
    [(10000, 11000), (6000, 6000), (21000, 10000), (10000, 10500)],
)
def test_a_timing_pair_outside_the_rule_never_reaches_the_ioctl(pair: tuple[int, int]) -> None:
    def ioctl(*_args: object) -> int:
        raise AssertionError("an out-of-set request escaped its guard")

    with pytest.raises(DepthExposureNotAllowed):
        XuChannel(ioctl).write_timing(17, *pair, from_frame_time_us=20000)


@pytest.mark.parametrize(
    "exposure_us,frame_time_us",
    [(11000, 10000), (20000, 10000), (20000, 20000), (10000, 21000), (10000, 6000)],
)
def test_a_session_whose_exposure_exceeds_its_frame_time_is_refused(
    exposure_us: int, frame_time_us: int
) -> None:
    with pytest.raises(DepthExposureNotAllowed):
        DepthExposureSession(exposure_us, REAL_SERIAL, frame_time_us=frame_time_us)


def test_a_10_ms_frame_time_sweep_shortens_the_exposure_first_and_restores_the_frame_time_first(
    rig: Rig, capsys
) -> None:
    rig.stream(20)

    assert rig.sweep("--frame-time-ms", "10", exposure="10") == 0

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
    assert rig.mini.violations == []
    assert rig.mini.settings == dict(BASELINE)
    assert rig.frames() == [bytes([0x10 + n]) * EXPECTED_FRAME_BYTES for n in range(13, 20)]
    payload = json.loads(capsys.readouterr().out)
    for record in (payload["depth_exposure"], _project_capture(rig)["depth_exposure"]):
        assert record["frame_time_us"] == 10000
        assert record["requested_exposure_us"] == 10000
        assert record["applied"]["readback"] == {
            **BASELINE,
            "frame_time": 10000,
            "exposure_time": 10000,
        }
        assert record["applied"]["readback_verified"] is True
        assert record["restoration"]["outcome"] == "in_stream_verified"


def test_a_failed_in_stream_restore_from_a_short_frame_time_restores_after_the_quiet(
    rig: Rig, capsys
) -> None:
    """Neither restore write takes in the stream; the post-quiet one, frame time first, does."""
    rig.stream(20)
    rig.mini.apply = lambda fd, name, value, nth: not (fd == rig.stream_fd and nth == 2)

    status = rig.sweep("--frame-time-ms", "10", exposure="10")

    assert status == 0
    stream_fd = rig.stream_fd
    assert stream_fd is not None
    assert rig.sequence()[-len(_post_quiet(restore=True)) :] == _post_quiet(restore=True)
    assert rig.mini.violations == []
    assert rig.mini.settings == dict(BASELINE)
    record = rig.record()
    assert record["restoration"]["in_stream"]["verified"] is False
    assert record["restoration"]["outcome"] == "post_quiet_restored"
    capsys.readouterr()


def test_the_frame_time_a_sweep_asks_for_sets_the_ceiling_on_the_exposure(capsys) -> None:
    request = cli._sweep_exposure_request

    # Named frame time, default exposure (10 ms) inside it.
    assert request(_sweep_args(frame_time_ms=10.0)) == ((10_000, 10_000), None)
    # Both named.
    assert request(_sweep_args(frame_time_ms=10.0, exposure_ms=8.0)) == ((10_000, 8_000), None)
    # A frame time alone at the power-on 20 ms with the power-on exposure: no control.
    assert request(_sweep_args(frame_time_ms=20.0, exposure_ms=20.0)) == (None, None)
    assert capsys.readouterr().err == ""

    # A default or configured exposure above the frame time is cut to it, out loud.
    assert request(_sweep_args(frame_time_ms=7.0)) == ((7_000, 7_000), None)
    assert "longer than the 7 ms frame time; using 7 ms" in capsys.readouterr().err
    config_module.set_depth_exposure_ms(20)
    assert request(_sweep_args(frame_time_ms=10.0)) == ((10_000, 10_000), None)
    capsys.readouterr()

    # A named exposure above it is refused.
    refused = request(_sweep_args(frame_time_ms=10.0, exposure_ms=12.0))
    assert refused == (None, EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE])
    assert "longer than the 10 ms frame time" in capsys.readouterr().err
    # So is a frame time outside the range.
    assert request(_sweep_args(frame_time_ms=5.0))[0] is None
    assert "frame time" in capsys.readouterr().err


def test_a_named_frame_time_refuses_what_a_default_exposure_would_only_skip(capsys) -> None:
    """--rgb with a named frame time is refused, as with a named exposure."""
    refused = cli._sweep_exposure_request(_sweep_args(frame_time_ms=10.0, rgb=True))

    assert refused == (None, EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE])
    assert "--rgb cannot be combined" in capsys.readouterr().err


def test_a_configured_frame_time_is_used_when_none_is_named(capsys) -> None:
    request = cli._sweep_exposure_request
    config_module.set_depth_frame_time_ms(10)

    assert request(_sweep_args(json=False)) == ((10_000, 10_000), None)
    assert "depth frame time 10 ms (depth_frame_time_ms in" in capsys.readouterr().err
    # The flag wins over the file.
    assert request(_sweep_args(frame_time_ms=20.0, exposure_ms=20.0)) == (None, None)
    # Left to the file, an --rgb sweep falls back to the power-on timing, as for the exposure.
    assert request(_sweep_args(rgb=True)) == (None, None)
    assert "was not applied" in capsys.readouterr().err


def test_a_frame_time_the_config_cannot_state_stops_the_sweep(capsys) -> None:
    path = config_module.config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("[captures]\ndepth_frame_time_ms = 5\n", encoding="utf-8")

    assert cli._sweep_exposure_request(_sweep_args()) == (
        None,
        EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE],
    )
    assert "depth_frame_time_ms" in capsys.readouterr().err
