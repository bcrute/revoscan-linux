"""Shorten the MINI's depth exposure for one stream, and put it back.

Why this exists
---------------
Every product capture ran at the 20 ms exposure the MINI powers on with. On
white PLA that saturates: the sealed 2026-09-10 staircase bracket (stationary
scene, 20/10/20 ms, 40 frames per stage, the same pixels) shows a
fringe-periodic bias of about +/-0.5 mm in every 20 ms frame, and plane RMS on
the CAD-planar ramp of 0.41 mm at 20 ms against 0.039 mm at 10 ms. Until this
module, only diagnostics under ``tools/`` could change the exposure at all.

What is sent, and in what order
-------------------------------
The sequence is the one the 2026-09-09 ``exposure-repeat`` run used - the
quiet single-stream driver kept in that run's evidence root, whose wire trace
shows every command used here, in this order, among the gain and temperature
reads that run also made - reduced to one exposure and back:

1. **Before the stream**: six seconds of sysfs-only watching that must end in
   two seconds of one stable USB identity, so that a stream some other capture
   closed moments earlier has finished re-enumerating (this window is an
   addition to the reference sequence; it sends nothing). Then, on a control
   descriptor opened on the depth node, one READ of frame time, exposure and
   auto-exposure mode. Anything other than 20000 / 20000 / 0 is refused and no
   setting is written. That descriptor is held, unused, until the stream has
   closed, as the reference driver held its own.
2. **In the stream**, on the STREAMING descriptor, after the first complete
   delivery has been handed back to the driver: frame time 20000 (the value it
   already has, re-asserted exactly as ``set_timing(20000, E)`` sent it), then
   the requested exposure, then a fresh READ that must report the requested
   values.
3. **Settle.** The delivery the write was made on, the next 12 complete
   deliveries, and any delivery handled less than 1.0 s after the verified
   readback are discarded, never kept. A caller that names the frames it wants
   (``frames``) has them counted after these discards, never among them: the
   settle is extra, and :meth:`DepthExposureSession.should_stop` ends the run
   once they have all followed it.
4. **When the recording ends, by any route** - frame count, duration, a stop,
   an exception, Ctrl-C - still in the stream and before ``STREAMOFF``: 20000
   and 20000 are written back on the streaming descriptor and READ back.
5. **After the stream closes** the device re-enumerates about a second later.
   Six seconds pass with no device I/O at all, then two seconds of stable USB
   identity are required, then a descriptor freshly resolved by serial READS
   the settings. Only if step 4 did not verify is 20000/20000 written there
   instead, and read back - the reference driver's post-quiet fallback.

Hard-won constraints behind that shape
--------------------------------------
* A control write shortly after a stream close hung this unit's USB stack
  (2026-09-11: EPROTO, failed re-enumeration, a physical replug). So settings
  are written only on the streaming descriptor while the stream is on - the
  step 5 fallback excepted, and it waits out the boundary first - and nothing
  at all is sent inside a quiet window.
* After the first transport fault (ENODEV, EPROTO, ETIMEDOUT, EIO, EPIPE) on
  any request - the stream's or this module's - nothing more is sent. The
  outcome is then FAILED, and says so.
* A power cycle returns the volatile timing to 20/20 ms. That is the recovery
  every failure message names.

What this does NOT do
---------------------
It measures no light. "Readback verified" means the DSP's own getter replies,
read from the device's kernel log after the write, reported the values. It
reads no temperature, and neither reads nor writes gain. It does not choose an
exposure for a scene. A sweep at 20 ms - named, stated in the config file, or
fallen back to because ``--rgb`` or the frame budget rules a shortened exposure
out of a sweep that named none - creates no session and issues no control at
all, not even a read. A sweep that names no exposure otherwise runs at
:data:`~scanner3d.config.DEFAULT_DEPTH_EXPOSURE_MS` under a session.
"""

from __future__ import annotations

import contextlib
import ctypes
import enum
import errno as errno_mod
import fcntl
import math
import os
import re
import struct
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from types import MappingProxyType
from typing import TYPE_CHECKING, Any, Final, Protocol

from scanner3d.discovery import DEFAULT_SYSFS_ROOT
from scanner3d.errors import DoctorStatus, ScannerError
from scanner3d.ownership import defer_termination

if TYPE_CHECKING:
    from scanner3d.v4l2_stream import FrameRecord

SCHEMA_VERSION: Final = 1

# --- the extension-unit transport -------------------------------------------

#: ``_IOWR('u', 0x21, struct uvc_xu_control_query)``: uvcvideo's extension-unit
#: query. The struct is ``unit, selector, query, size, data`` - 16 bytes on this
#: 64-bit host, hence the ``0x10`` in the size field.
UVCIOC_CTRL_QUERY: Final = 0xC0107521
XU_QUERY_FORMAT: Final = "@BBBHP"
XU_UNIT: Final = 4
XU_PAYLOAD_BYTES: Final = 60
UVC_SET_CUR: Final = 0x01
UVC_GET_CUR: Final = 0x81

#: The only three (selector, query) shapes this module can encode, and the only
#: three the tools ever used on unit 4: select a device file (or clear the
#: selection), read one chunk of it, and hand one text command to the DSP.
FILE_SELECT: Final = (1, UVC_SET_CUR)
FILE_CHUNK: Final = (2, UVC_GET_CUR)
DSP_COMMAND: Final = (7, UVC_SET_CUR)
XU_SHAPES: Final = frozenset({FILE_SELECT, FILE_CHUNK, DSP_COMMAND})

#: DSP getters, whose replies land in the device's kernel log by name.
GETTERS: Final[Mapping[str, int]] = MappingProxyType(
    {"frame_time": 0x9B0, "exposure_time": 0x9B1, "auto_expo_mode": 0x9B2}
)
#: DSP setters. Frame time is either re-asserted at 20000 or, when a session
#: asks for a shorter one, written in the order hardware.md section 4 gives.
SETTERS: Final[Mapping[str, int]] = MappingProxyType({"frame_time": 0x910, "exposure_time": 0x911})

#: The recovered 7-20 ms operating range in 1 ms steps, as the timing probe
#: defines it. Candidates each run verifies by readback, not firmware presets.
TIMINGS_US: Final = tuple(range(7000, 20001, 1000))
FRAME_TIME_US: Final = 20000
POWER_ON_EXPOSURE_US: Final = 20000
#: What this unit read back before every proven run, and after every
#: verified restoration. Anything else is refused before a write.
BASELINE: Final[Mapping[str, int]] = MappingProxyType(
    {"frame_time": FRAME_TIME_US, "exposure_time": POWER_ON_EXPOSURE_US, "auto_expo_mode": 0}
)

#: The reference driver's settle rule, counted from the verified readback.
SETTLE_DELIVERIES: Final = 12
SETTLE_SECONDS: Final = 1.0
#: The delivery the write is made on, the settle discards, and one to keep.
MIN_DELIVERIES: Final = 1 + SETTLE_DELIVERIES + 1
#: Deliveries beyond the fewest a run can take - the write's, the twelve and the
#: frames - that its ceiling allows before it would cut the frames asked for
#: short. At the fastest rate measured for this unit (about 13 a second at 7 ms)
#: the 1.0 s rule holds back a delivery or two more than the twelve, and a short
#: delivery, anywhere in the run, is neither discarded nor counted. Generous on
#: purpose: it bounds the stream, which a session given ``frames`` ends itself.
DELIVERY_ALLOWANCE: Final = 12
#: What an ordinary stream records when its frame count is up. A run that ends
#: because the frames it asked for have all followed the settle did the same
#: thing, and is recorded in the same words, not as a caller's early stop; the
#: stream spells it as a literal, so a test holds the two together.
FRAMES_REACHED_REASON: Final = "requested frame count reached"
#: V4L2 buffers for a stream that carries these controls. The reference driver
#: streamed with eight while its controls ran, and its settle rule was sized
#: against that queue: frames already queued when the write lands are older
#: than it, and twelve discards outlast all eight.
STREAM_BUFFERS: Final = 8

#: The quiet-stop boundary: no device I/O for this long after the stream...
QUIET_STOP_S: Final = 6.0
#: ...of which the last this long must show one unchanged, present identity.
STABLE_IDENTITY_S: Final = 2.0
#: The stable window is judged over rows this far back from the last one.
STABLE_WINDOW_S: Final = 2.1
#: Identity is watched this long after the final control descriptor closes.
POST_CLOSE_OBSERVATION_S: Final = 2.0
#: How long the depth node may take to come back usable after the boundary.
REOPEN_TIMEOUT_S: Final = 10.0
IDENTITY_POLL_S: Final = 0.05

#: Errors after which nothing more is sent to the device.
TRANSPORT_ERRNOS: Final = frozenset(
    {errno_mod.ENODEV, errno_mod.EPROTO, errno_mod.ETIMEDOUT, errno_mod.EIO, errno_mod.EPIPE}
)

KERNEL_LOG_TAIL_BYTES: Final = 16000
FILE_CHUNK_BYTES: Final = 56
FILE_READ_TIMEOUT_S: Final = 45.0

MINI_USB_ID: Final = ("2207", "110c")
IDENTITY_KEYS: Final = ("idVendor", "idProduct", "serial", "busnum", "devnum", "dev")

#: Where a sweep writes the full record, beside its frames.
RECORD_NAME: Final = "depth-exposure.json"

#: Exit status when restoration could not be verified. Matches the paired
#: capture's "cleanup failed" code, which means the same thing: the device may
#: not be in the state it was found in.
RESTORATION_FAILED_EXIT: Final = 9
#: Exit status for a run ended by SIGINT/SIGTERM, as the other lifecycles use.
INTERRUPTED_EXIT: Final = 13

LIMITATIONS: Final = (
    "'readback verified' means the DSP's own getter replies (0x9b0, 0x9b1, 0x9b2), read from "
    "the device's kernel log after the write, reported these values. Nothing here measures "
    "light, and no claim is made about how long any frame was actually exposed.",
    "At the 20000 us frame time, each write re-asserts that unchanged frame time before the "
    "exposure value, the pair the 2026-09-09 exposure-repeat run sent. A shorter frame time "
    "is written after the exposure, and restored before it, the order the 2026-09-06/07 "
    "timing probes used; delivery rate follows the frame time, not the exposure.",
    "The settle discard (12 complete deliveries and 1.0 s after the verified readback) is "
    "that run's rule, not a settling time measured for this scene or this exposure.",
    "No temperature is read, and gain is neither read nor written.",
    "Every readback leaves a small dmesg excerpt file in the device's RAM /tmp, as every "
    "readback by the tools always has.",
)


class DepthExposureRefused(ScannerError):
    """Refused before any exposure setting was written.

    Raised for a value outside the proven range, a baseline that is not the
    power-on 20000/20000/0, or a USB identity that is not exactly one MINI.
    The status travels per instance, as in
    :class:`~scanner3d.v4l2_stream.StreamDeviceNotReady`, because "no such
    scanner" and "not a value this accepts" need different exit codes.
    """

    status = DoctorStatus.UNSUPPORTED_MODE

    def __init__(self, message: str, *, status: DoctorStatus | None = None) -> None:
        super().__init__(message)
        if status is not None:
            self.status = status


class DepthExposureNotAllowed(DepthExposureRefused):
    """A value or request shape outside the closed set, refused before any ioctl is packed."""


class ControlChannelFaulted(ScannerError):
    """A request was withheld because an earlier one met a transport fault."""


class ReadbackUnavailable(ScannerError):
    """The device's log held no fresh getter reply, or a file read broke its protocol."""


class UsbIdentityUnavailable(ScannerError):
    """Not exactly one MINI with this serial, or it did not settle after a stream close."""

    status = DoctorStatus.DEVICE_ABSENT


def requested_exposure_us(milliseconds: float) -> int:
    """The exposure in microseconds for ``milliseconds``, or a refusal naming the range.

    Whole milliseconds from 7 to 20 only: the operating range recovered for this
    unit, at the fixed 20 ms frame time an exposure may not exceed. 20 is
    returned as 20000 and means "the power-on value"; a caller issues no control
    for it. Refused before anything is opened.
    """
    refusal = DepthExposureNotAllowed(
        f"depth exposure {milliseconds!r} ms is outside the accepted values, whole "
        f"milliseconds from {TIMINGS_US[0] // 1000} to {FRAME_TIME_US // 1000} at the fixed "
        f"{FRAME_TIME_US // 1000} ms frame time; nothing was opened"
    )
    if (
        isinstance(milliseconds, bool)
        or not isinstance(milliseconds, (int, float))
        or not math.isfinite(milliseconds)
    ):
        raise refusal
    microseconds = round(milliseconds * 1000)
    if (
        abs(milliseconds * 1000 - microseconds) > 1e-6
        or microseconds not in TIMINGS_US
        or microseconds > FRAME_TIME_US
    ):
        raise refusal
    return microseconds


def requested_frame_time_us(milliseconds: float) -> int:
    """The frame time in microseconds for ``milliseconds``, or a refusal naming the range.

    Whole milliseconds from 7 to 20, the range the September timing probes
    wrote and read back on this unit (hardware.md section 5). 20 is the
    power-on value. Refused before anything is opened.
    """
    refusal = DepthExposureNotAllowed(
        f"depth frame time {milliseconds!r} ms is outside the accepted values, whole "
        f"milliseconds from {TIMINGS_US[0] // 1000} to {FRAME_TIME_US // 1000}; nothing was "
        "opened"
    )
    if (
        isinstance(milliseconds, bool)
        or not isinstance(milliseconds, (int, float))
        or not math.isfinite(milliseconds)
    ):
        raise refusal
    microseconds = round(milliseconds * 1000)
    if abs(milliseconds * 1000 - microseconds) > 1e-6 or microseconds not in TIMINGS_US:
        raise refusal
    return microseconds


def delivery_ceiling(frames: int) -> int:
    """How many deliveries to ask the stream for so that ``frames`` can follow the settle.

    A run that names the frames it wants counts them AFTER the settle, so the
    settle's discards are extra: the stream has to be allowed the delivery the
    write is made on, the twelve that follow it, :data:`DELIVERY_ALLOWANCE` more
    for the rule that can hold the settle open and for short deliveries, and
    then the frames. It is a ceiling, not a length: a
    :class:`DepthExposureSession` given ``frames`` ends the run itself the moment
    they have followed the settle. Only a run whose settle and short deliveries
    outrun the allowance reaches the ceiling first, and that run has taken fewer
    frames than it was asked for, which its record says.
    """
    return frames + 1 + SETTLE_DELIVERIES + DELIVERY_ALLOWANCE


def _describe(error: BaseException) -> str:
    return f"{type(error).__name__}: {error}"


def _is_transport_fault(error: BaseException | None) -> bool:
    return isinstance(error, OSError) and error.errno in TRANSPORT_ERRNOS


# --- the one control path ----------------------------------------------------

IoctlFn = Callable[[int, int, bytearray, bool], Any]


class XuChannel:
    """Every extension-unit request this module sends, through one guarded path.

    A port of the tools' ``xu``/``command``/``state``/``set_timing`` and the
    kernel-log observation they read replies from (``tools/scanner_timing_probe.py``,
    ``tools/scanner_internal_probe.py``). The bytes on the wire are the same;
    ``tests/test_depth_exposure.py`` compares them request by request.

    The first transport fault is remembered - including one the caller reports
    from the stream through :meth:`note_fault` - and every later request is
    refused before it is packed. That is the reference driver's first-fault
    guard, kept here because one more control after a fault is how a hung USB
    stack became a replug.
    """

    def __init__(
        self,
        ioctl_fn: IoctlFn,
        *,
        time_ns: Callable[[], int] = time.time_ns,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self._ioctl = ioctl_fn
        self._time_ns = time_ns
        self._monotonic = monotonic
        self._clear_owed = False
        #: Requests handed to the ioctl, successful or not.
        self.requests = 0
        self.first_fault: dict[str, object] | None = None

    @property
    def faulted(self) -> bool:
        return self.first_fault is not None

    def note_fault(self, where: str, error: BaseException) -> None:
        """Remember ``error`` if it is the first transport fault seen."""
        if self.first_fault is None and _is_transport_fault(error):
            assert isinstance(error, OSError)
            number = error.errno
            self.first_fault = {
                "where": where,
                "errno": number,
                "errno_name": errno_mod.errorcode.get(number or 0, str(number)),
                "error": str(error),
            }

    def query(self, fd: int, shape: tuple[int, int], payload: bytes) -> bytes:
        """One extension-unit request; returns the 60 bytes the buffer holds after it."""
        if shape not in XU_SHAPES or len(payload) != XU_PAYLOAD_BYTES:
            raise DepthExposureNotAllowed("request outside the three fixed 60-byte XU shapes")
        if self.first_fault is not None:
            raise ControlChannelFaulted(
                "withheld: no control is sent after the first transport fault "
                f"({self.first_fault['errno_name']} at {self.first_fault['where']})"
            )
        selector, query = shape
        buffer = ctypes.create_string_buffer(XU_PAYLOAD_BYTES)
        buffer.raw = payload
        packed = bytearray(
            struct.pack(
                XU_QUERY_FORMAT,
                XU_UNIT,
                selector,
                query,
                XU_PAYLOAD_BYTES,
                ctypes.addressof(buffer),
            )
        )
        self.requests += 1
        try:
            self._ioctl(fd, UVCIOC_CTRL_QUERY, packed, True)
        except OSError as exc:
            self.note_fault(f"XU selector {selector} query 0x{query:02x}", exc)
            raise
        return buffer.raw

    def dsp_command(self, fd: int, name: str, value: int | None = None) -> None:
        """``echo s 0xNNN <value> >/dev/rk_preisp``: a getter when ``value`` is None."""
        if value is None:
            command_id = GETTERS[name]
            value = 0
        else:
            command_id = SETTERS[name]
            if value not in TIMINGS_US:
                raise DepthExposureNotAllowed(
                    f"{name} {value} is outside the bounded timing candidates; nothing was sent"
                )
        text = f"echo s 0x{command_id:x} {value} >/dev/rk_preisp"
        self.query(fd, DSP_COMMAND, text.encode("ascii").ljust(XU_PAYLOAD_BYTES, b"\x00"))

    def read_file(self, fd: int, path: str, cap: int) -> bytes:
        """The recovered file-read protocol: select, read 56-byte chunks to EOF, clear."""
        encoded = b"\x01" + path.encode("ascii") + b"\x00"
        if len(encoded) > XU_PAYLOAD_BYTES:
            raise DepthExposureNotAllowed("device path too long for one selection")
        self._clear_owed = True
        self.query(fd, FILE_SELECT, encoded.ljust(XU_PAYLOAD_BYTES, b"\x00"))
        started = self._monotonic()
        chunks = bytearray()
        for _ in range(cap // FILE_CHUNK_BYTES + 2):
            if self._monotonic() - started > FILE_READ_TIMEOUT_S:
                raise TimeoutError(
                    f"bounded device file read exceeded {FILE_READ_TIMEOUT_S:.0f} seconds"
                )
            reply = self.query(fd, FILE_CHUNK, bytes(XU_PAYLOAD_BYTES))
            count: int = struct.unpack_from("<I", reply)[0]
            if count > FILE_CHUNK_BYTES or len(chunks) + count > cap:
                raise ReadbackUnavailable("malformed or over-capacity device file reply")
            if count == 0:
                self.query(fd, FILE_SELECT, bytes(XU_PAYLOAD_BYTES))
                self._clear_owed = False
                return bytes(chunks)
            chunks.extend(reply[4 : 4 + count])
        raise ReadbackUnavailable("device file read reached its transfer cap without EOF")

    def kernel_log(self, fd: int) -> str:
        """The device's own kernel log tail, via a RAM scratch file named for this read."""
        scratch = f"/tmp/f{self._time_ns():x}"
        command = f"dmesg|tail -c {KERNEL_LOG_TAIL_BYTES} >{scratch}"
        if len(command.encode()) >= XU_PAYLOAD_BYTES:
            raise DepthExposureNotAllowed("kernel log command exceeds one payload")
        try:
            self.query(fd, DSP_COMMAND, command.encode().ljust(XU_PAYLOAD_BYTES, b"\x00"))
            blob = self.read_file(fd, scratch, KERNEL_LOG_TAIL_BYTES)
            return blob.decode("utf-8", errors="replace")
        finally:
            with defer_termination():
                self._protocol_cleanup(fd)

    def _protocol_cleanup(self, fd: int) -> None:
        """Clear a file selection a failed read left set - unless the channel has faulted."""
        if not self._clear_owed or self.faulted:
            return
        self.query(fd, FILE_SELECT, bytes(XU_PAYLOAD_BYTES))
        self._clear_owed = False

    def read_settings(self, fd: int) -> dict[str, int]:
        """Frame time, exposure and auto-exposure mode, from FRESH getter replies only.

        A log snapshot before the getters sets a cutoff; a reply counts only if
        it is stamped after it. A stale line - an earlier run's reply still in
        the ring - can therefore never pass for a readback of this one.
        """
        before = self.kernel_log(fd)
        stamps = re.findall(r"\[\s*(\d+\.\d+)\]", before)
        cutoff = max(map(float, stamps), default=-1.0)
        for name in GETTERS:
            self.dsp_command(fd, name)
        after = self.kernel_log(fd)
        values: dict[str, int] = {}
        for name in GETTERS:
            matches = re.findall(
                rf"\[\s*(\d+\.\d+)\][^\n]*id_msg_cam_get_{name}\s+\[(\d+)\]", after
            )
            fresh = [int(value) for stamp, value in matches if float(stamp) > cutoff]
            if not fresh:
                raise ReadbackUnavailable(f"no fresh device-side reply for {name}")
            values[name] = fresh[-1]
        return values

    def write_exposure(self, fd: int, exposure_us: int) -> None:
        """Frame time 20000 (unchanged, re-asserted), then ``exposure_us``.

        Exactly what ``set_timing(fd, 20000, exposure_us)`` sent: with the frame
        window unchanged it writes the window first and the exposure second.
        """
        self.write_timing(fd, FRAME_TIME_US, exposure_us, from_frame_time_us=FRAME_TIME_US)

    def write_timing(
        self, fd: int, frame_time_us: int, exposure_us: int, *, from_frame_time_us: int
    ) -> None:
        """Frame time and exposure, in the order that never leaves exposure above frame time.

        ``set_timing``'s rule: a frame time no shorter than ``from_frame_time_us``
        (the one the scanner is at) is written first, then the exposure; a
        shorter one is written after the exposure. Restoring 20000 / 20000 is
        therefore always frame time first, whatever the scanner was left at.
        Both values are checked before anything is sent.
        """
        if (
            frame_time_us not in TIMINGS_US
            or exposure_us not in TIMINGS_US
            or exposure_us > frame_time_us
            or from_frame_time_us not in TIMINGS_US
        ):
            raise DepthExposureNotAllowed(
                f"frame time {frame_time_us} us / exposure {exposure_us} us is not a pair "
                f"within {TIMINGS_US[0]}-{FRAME_TIME_US} us with the exposure no longer than "
                "the frame time; nothing was sent"
            )
        if frame_time_us >= from_frame_time_us:
            self.dsp_command(fd, "frame_time", frame_time_us)
            self.dsp_command(fd, "exposure_time", exposure_us)
        else:
            self.dsp_command(fd, "exposure_time", exposure_us)
            self.dsp_command(fd, "frame_time", frame_time_us)


# --- the USB boundary --------------------------------------------------------


class IdentityWitness(Protocol):
    """What the session needs from a USB identity observer."""

    report: dict[str, Any]

    def observe(self, phase: str, seconds: float) -> None: ...


class UsbIdentityWitness:
    """Cached sysfs observations of one MINI's USB identity. sysfs reads only.

    A port of the lifecycle probe's ``UsbIdleWitness`` without its optional
    usbfs lease (the reference driver never took one), bound to a serial the
    caller names rather than to one hard-coded unit. It binds by serial and USB
    IDs, and remembers the bus and device numbers it first saw, so a
    re-enumeration - the device number climbs by one after every stream close
    - is recorded as exactly that rather than mistaken for a different device.
    """

    def __init__(
        self,
        serial: str,
        *,
        sysfs_root: Path = DEFAULT_SYSFS_ROOT,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.serial = serial
        self._clock = clock
        self._sleep = sleep
        matches = []
        devices = sysfs_root / "bus" / "usb" / "devices"
        try:
            entries = sorted(devices.iterdir())
        except OSError as exc:
            raise UsbIdentityUnavailable(f"cannot list {devices}: {exc}") from exc
        for path in entries:
            try:
                identity = tuple(
                    (path / name).read_text().strip()
                    for name in ("idVendor", "idProduct", "serial")
                )
            except OSError:
                continue
            if identity == (*MINI_USB_ID, serial):
                matches.append(path)
        if len(matches) != 1:
            raise UsbIdentityUnavailable(
                f"{len(matches)} USB devices report 2207:110c with serial {serial!r}; exactly "
                "one is required"
            )
        self.path = matches[0]
        self.report: dict[str, Any] = {"observations": []}
        self.initial = self.snapshot()
        if not self.initial["present"]:
            raise UsbIdentityUnavailable(
                f"the USB identity at {self.path} disappeared before it could be observed"
            )
        self.record("initial")

    def snapshot(self) -> dict[str, Any]:
        result: dict[str, Any] = {"sysfs_path": str(self.path), "present": False}
        try:
            for name in ("idVendor", "idProduct", "serial", "busnum", "devnum", "dev", "speed"):
                result[name] = (self.path / name).read_text().strip()
            result["present"] = True
            power = {}
            for name in (
                "control",
                "autosuspend_delay_ms",
                "runtime_status",
                "runtime_usage",
                "runtime_active_time",
                "runtime_suspended_time",
            ):
                with contextlib.suppress(OSError):
                    power[name] = (self.path / "power" / name).read_text().strip()
            result["power"] = power
        except OSError as exc:
            result.update(present=False, error=str(exc))
        return result

    def same_device(self, snapshot: Mapping[str, Any]) -> bool:
        return bool(snapshot["present"]) and all(
            snapshot.get(key) == self.initial.get(key) for key in IDENTITY_KEYS
        )

    def record(self, phase: str) -> dict[str, Any]:
        snapshot = self.snapshot()
        observation: dict[str, Any] = {
            "utc": datetime.now(UTC).isoformat(),
            "monotonic_s": self._clock(),
            "phase": phase,
            "snapshot": snapshot,
            "same_device": self.same_device(snapshot),
        }
        self.report["observations"].append(observation)
        if not observation["same_device"]:
            self.report.setdefault("first_topology_change", observation)
        return observation

    def observe(self, phase: str, seconds: float) -> None:
        """Record the identity every 50 ms for ``seconds``. No device I/O."""
        deadline = self._clock() + seconds
        while True:
            self.record(phase)
            remaining = deadline - self._clock()
            if remaining <= 0:
                return
            self._sleep(min(IDENTITY_POLL_S, remaining))


def quiet_stop_observation(witness: UsbIdentityWitness) -> None:
    """No device I/O for six seconds, then require two seconds of stable identity.

    A declared stop and re-enumeration boundary, not a retry of anything. The
    identity may change inside it - that is the re-enumeration - but the last
    two seconds must show the same present MINI throughout. The caller must
    resolve a fresh descriptor by serial afterwards.

    The same window also runs BEFORE a session's first control: a stream some
    other capture closed moments earlier re-enumerates about 1.5 s after its
    close, and a control sent into that is the hazard this window exists for.
    """
    witness.observe("quiet_stop_boundary", QUIET_STOP_S)
    rows = witness.report["observations"]
    last = rows[-1]
    recent = [row for row in rows if row["monotonic_s"] >= last["monotonic_s"] - STABLE_WINDOW_S]
    snapshot = last["snapshot"]
    stable = (
        len(recent) >= 2
        and last["monotonic_s"] - recent[0]["monotonic_s"] >= STABLE_IDENTITY_S
        and (snapshot.get("idVendor"), snapshot.get("idProduct"), snapshot.get("serial"))
        == (*MINI_USB_ID, witness.serial)
        and all(
            row["snapshot"]["present"]
            and all(row["snapshot"].get(key) == snapshot.get(key) for key in IDENTITY_KEYS)
            for row in recent
        )
    )
    witness.report["settled_for_readback"] = stable
    if not stable:
        raise UsbIdentityUnavailable(
            f"the scanner's USB identity was not present and unchanged for the last "
            f"{STABLE_IDENTITY_S:.0f} s of a {QUIET_STOP_S:.0f} s quiet window"
        )


# --- everything device-facing, in one replaceable place -----------------------


@dataclass(frozen=True, slots=True)
class DeviceSeams:
    """Every device-facing callable a session uses.

    One object so a test can replace all of them at once and be sure nothing
    real is left behind: :func:`live_seams` is the only place the real ones are
    named.
    """

    ioctl: IoctlFn
    open_node: Callable[[str], int]
    close_fd: Callable[[int], None]
    node_path: Callable[[str], str]
    wait_ready: Callable[[str, float], bool]
    witness: Callable[[str], IdentityWitness]
    quiet_stop: Callable[[Any], None]
    monotonic: Callable[[], float]
    time_ns: Callable[[], int]


def _live_ioctl(fd: int, request: int, packed: bytearray, mutate: bool) -> Any:
    return fcntl.ioctl(fd, request, packed, mutate)


def _live_open(path: str) -> int:
    return os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)


def _live_node_path(serial: str) -> str:
    from scanner3d.v4l2_capture import resolve_capture_node

    snapshot, _device = resolve_capture_node(serial)
    return snapshot.node_path


def _live_wait_ready(serial: str, timeout_s: float) -> bool:
    from scanner3d.v4l2_stream import wait_for_capture_access

    return wait_for_capture_access(serial=serial, timeout_s=timeout_s).ready


def live_seams() -> DeviceSeams:
    """The real device path: the ioctls, the node and sysfs of the attached MINI."""
    return DeviceSeams(
        ioctl=_live_ioctl,
        open_node=_live_open,
        close_fd=os.close,
        node_path=_live_node_path,
        wait_ready=_live_wait_ready,
        witness=UsbIdentityWitness,
        quiet_stop=quiet_stop_observation,
        monotonic=time.monotonic,
        time_ns=time.time_ns,
    )


# --- one stream's exposure ---------------------------------------------------


class Restoration(enum.StrEnum):
    """How a session ended, as far as the device's exposure is concerned."""

    #: No setting was ever written, so there was nothing to restore.
    NO_WRITE_ISSUED = "no_write_issued"
    #: 20000/20000 written back in the stream and read back, and read back
    #: again after the quiet boundary.
    IN_STREAM_VERIFIED = "in_stream_verified"
    #: The in-stream restore did not verify; it was written after the quiet
    #: boundary instead and read back there.
    POST_QUIET_RESTORED = "post_quiet_restored"
    #: Not verified. The scanner may still be at the shorter exposure.
    FAILED = "failed"


class DepthExposureSession:
    """The shorter exposure for one depth stream, from baseline read to final readback.

    Use: :meth:`prepare` before the stream (refuses, having written nothing,
    unless the baseline is the power-on one); pass :meth:`stream_control`,
    :meth:`before_streamoff` and :meth:`should_stop` to
    :func:`~scanner3d.v4l2_stream.stream_frames`, and consult :meth:`may_keep`
    before keeping any frame; call :meth:`finish` after the stream has
    returned or raised, whatever happened. :meth:`record` says what was done.

    Given ``frames``, the session also counts the complete deliveries that
    follow the settle, and :meth:`should_stop` ends the stream when that many
    have: the settle's own discards are extra, never part of the count. Left
    out, it counts nothing and ends nothing, which is how a caller that
    decides for itself (the window) uses it.

    Nothing raises out of the stream hooks except an interrupt. A failed write
    or readback is recorded and ends the stream through :meth:`should_stop`; a
    failed in-stream restore is recorded and left to the post-quiet fallback.
    Either way the stream is closed by its own cleanup and the record says why.
    """

    def __init__(
        self,
        exposure_us: int,
        serial: str,
        *,
        seams: DeviceSeams | None = None,
        frames: int | None = None,
        frame_time_us: int = FRAME_TIME_US,
    ) -> None:
        if (
            exposure_us not in TIMINGS_US
            or frame_time_us not in TIMINGS_US
            or exposure_us > frame_time_us
            or exposure_us >= POWER_ON_EXPOSURE_US
        ):
            raise DepthExposureNotAllowed(
                f"exposure {exposure_us} us at frame time {frame_time_us} us: a session exists "
                f"only to shorten the {POWER_ON_EXPOSURE_US} us power-on exposure within "
                f"{TIMINGS_US[0]}-{FRAME_TIME_US} us, and the frame time with it if asked, "
                "never below the exposure; the power-on value needs no control at all"
            )
        if frames is not None and frames < 1:
            raise DepthExposureNotAllowed(
                f"{frames} frames asked for after the settle: a run that names its frames "
                "needs at least one; nothing was opened"
            )
        self.exposure_us = exposure_us
        #: The frame time the stream runs at: 20000 unless a shorter one was asked
        #: for, which is what raises the delivery rate.
        self.frame_time_us = frame_time_us
        self.serial = serial
        #: Complete deliveries wanted AFTER the settle, or None when the caller
        #: decides for itself and nothing here ends the run by count.
        self.frames = frames
        self._seams = seams if seams is not None else live_seams()
        self._channel = XuChannel(
            self._seams.ioctl, time_ns=self._seams.time_ns, monotonic=self._seams.monotonic
        )
        self._control_fd = -1
        self._before_stream: IdentityWitness | None = None
        self._boundary: IdentityWitness | None = None
        self._post_close: IdentityWitness | None = None
        self.baseline: dict[str, int] | None = None
        #: Set before the first write is handed to the ioctl: from then on a
        #: restore is owed whether or not the write was applied.
        self.written = False
        self.applied_at_delivery: int | None = None
        self.applied_readback: dict[str, int] | None = None
        self.applied_verified = False
        self.apply_error: str | None = None
        self.abort_reason: str | None = None
        self._settle_left = SETTLE_DELIVERIES
        self._settle_started: float | None = None
        self.discarded: list[int] = []
        self.first_keepable: int | None = None
        #: Complete deliveries since the settle was met, the first keepable one
        #: included: what ``frames`` is counted against.
        self.after_settle = 0
        #: Frames the caller reported keeping (:meth:`note_kept`).
        self.kept = 0
        self.in_stream: dict[str, object] = {"attempted": False}
        self.post_quiet: dict[str, object] = {"attempted": False}
        self.outcome: Restoration | None = None
        self.failure: str | None = None
        self.deferred_signals: list[int] = []
        self._finished = False

    @property
    def expected(self) -> dict[str, int]:
        """What a verified readback of the requested timing must say."""
        return {**BASELINE, "frame_time": self.frame_time_us, "exposure_time": self.exposure_us}

    # -- before the stream ---------------------------------------------------

    def prepare(self) -> None:
        """Wait out any recent re-enumeration, then read the baseline. Writes nothing.

        First the quiet window, sysfs only: a capture that closed its stream
        just before this one started would otherwise have its re-enumeration
        land under the baseline read. Then a control descriptor reads the
        baseline.

        Raises :class:`DepthExposureRefused` - having closed everything it
        opened - when the USB identity is not exactly one MINI or has not been
        stable, the baseline cannot be read, or it is not 20000/20000/0. The
        descriptor is otherwise held open until :meth:`finish`.
        """
        try:
            settled = self._seams.witness(self.serial)
            self._before_stream = settled
            self._seams.quiet_stop(settled)
            self._boundary = self._seams.witness(self.serial)
        except UsbIdentityUnavailable as exc:
            raise DepthExposureRefused(
                f"no depth exposure change: {exc}. If a capture has just ended, the scanner "
                "may still have been re-enumerating; nothing was opened",
                status=exc.status,
            ) from exc
        fd = self._seams.open_node(self._seams.node_path(self.serial))
        try:
            baseline = self._channel.read_settings(fd)
        except Exception as exc:
            self._seams.close_fd(fd)
            raise DepthExposureRefused(
                f"the scanner's timing baseline could not be read ({_describe(exc)}); no "
                "setting was written"
            ) from exc
        except BaseException:
            self._seams.close_fd(fd)
            raise
        self.baseline = baseline
        if baseline != dict(BASELINE):
            self._seams.close_fd(fd)
            raise DepthExposureRefused(
                "the scanner read back "
                + ", ".join(f"{key} {value}" for key, value in baseline.items())
                + ", not the power-on 20000 / 20000 / 0 this control is proven from. No "
                "setting was written. If an earlier run could not restore its exposure, "
                "power-cycle the scanner (unplug it and plug it back in) and try again."
            )
        self._control_fd = fd

    # -- inside the stream -----------------------------------------------------

    def stream_control(self, fd: int, record: FrameRecord) -> None:
        """The streaming descriptor, once per delivery, after its buffer was re-queued.

        The first complete delivery carries the write and its readback; the
        following ones are counted against the settle rule, and the complete
        ones after it against ``frames``. Short deliveries are not frames, and
        neither trigger the write nor count as a discard or toward ``frames``.
        """
        if self.abort_reason is not None or not record.complete:
            return
        if not self.written:
            self._apply(fd, record)
            return
        if self._settle_started is None:
            return
        if self.first_keepable is not None:
            self.after_settle += 1
            return
        now = self._seams.monotonic()
        if self._settle_left > 0:
            self._settle_left -= 1
            self.discarded.append(record.index)
            return
        if now - self._settle_started < SETTLE_SECONDS:
            self.discarded.append(record.index)
            return
        self.first_keepable = record.index
        self.after_settle = 1

    def _apply(self, fd: int, record: FrameRecord) -> None:
        self.applied_at_delivery = record.index
        # This delivery was exposed before the write, so it is never kept.
        self.discarded.append(record.index)
        self.written = True
        try:
            # prepare() read the baseline: the scanner is at the 20000 us frame time.
            self._channel.write_timing(
                fd, self.frame_time_us, self.exposure_us, from_frame_time_us=FRAME_TIME_US
            )
            readback = self._channel.read_settings(fd)
        except Exception as exc:
            self.apply_error = _describe(exc)
            self.abort_reason = f"the exposure write or its readback failed: {self.apply_error}"
            return
        self.applied_readback = readback
        if readback != self.expected:
            self.abort_reason = (
                f"the scanner read back {readback} after the write, not {self.expected}"
            )
            return
        self.applied_verified = True
        self._settle_started = self._seams.monotonic()

    def may_keep(self, record: FrameRecord) -> bool:
        """Whether this delivery may be kept: only once the settle rule is met."""
        return (
            self.abort_reason is None
            and self.first_keepable is not None
            and record.index >= self.first_keepable
        )

    @property
    def budget_met(self) -> bool:
        """True once ``frames`` complete deliveries have followed the settle."""
        return self.frames is not None and self.after_settle >= self.frames

    def should_stop(self) -> bool:
        """True once the write failed to verify, or every frame asked for has followed the settle.

        The first is the stream's own safety stop: nothing more is worth keeping.
        The second is the end of a run that named its frames, polled after the
        delivery's callbacks, so the last of them is kept before the stream ends.
        """
        return self.abort_reason is not None or self.budget_met

    def note_kept(self) -> None:
        """Count one frame the caller wrote; the record reports it beside the budget."""
        self.kept += 1

    def before_streamoff(self, fd: int, error: BaseException | None) -> None:
        """Write 20000/20000 back on the streaming descriptor and read it back.

        Called once, before ``STREAMOFF``, whatever ended the recording. Signals
        arriving meanwhile are recorded rather than allowed to abandon it. After
        a transport fault - the stream's or this session's own - nothing is
        sent. Never raises for a failed restore: that is recorded, and
        :meth:`finish` falls back to the post-quiet restore.
        """
        with defer_termination() as deferred:
            try:
                self._restore_in_stream(fd, error)
            finally:
                self.deferred_signals.extend(deferred)

    def _restore_in_stream(self, fd: int, error: BaseException | None) -> None:
        if error is not None:
            self.in_stream["ended_by"] = _describe(error)
            self._channel.note_fault("depth stream", error)
        if not self.written:
            return
        if self._channel.faulted:
            self.in_stream.update(
                attempted=False,
                verified=False,
                skipped="no control is sent after the first transport fault",
            )
            return
        self.in_stream["attempted"] = True
        try:
            self._channel.write_exposure(fd, POWER_ON_EXPOSURE_US)
            readback = self._channel.read_settings(fd)
        except Exception as exc:
            self.in_stream.update(verified=False, error=_describe(exc))
            return
        self.in_stream.update(readback=readback, verified=readback == dict(BASELINE))

    # -- after the stream ------------------------------------------------------

    def finish(self) -> Restoration:
        """Close, wait out the re-enumeration, and read the settings back.

        Always safe to call, once or more, after the stream has returned or
        raised - or after :meth:`prepare` refused. Signals are deferred for its
        whole length: roughly nine seconds when a write was made - the
        six-second boundary, the readback, and two seconds of identity watching.
        """
        if self._finished and self.outcome is not None:
            return self.outcome
        with defer_termination() as deferred:
            try:
                self.outcome = self._finish()
            finally:
                self._finished = True
                self.deferred_signals.extend(deferred)
        return self.outcome

    def _fail(self, reason: str) -> Restoration:
        self.failure = reason
        return Restoration.FAILED

    def _finish(self) -> Restoration:
        if self._control_fd >= 0:
            fd, self._control_fd = self._control_fd, -1
            with contextlib.suppress(OSError):
                self._seams.close_fd(fd)
        if not self.written:
            return Restoration.NO_WRITE_ISSUED
        post = self.post_quiet
        try:
            assert self._boundary is not None
            self._seams.quiet_stop(self._boundary)
        except Exception as exc:
            post["quiet_boundary_verified"] = False
            return self._fail(
                f"the scanner did not settle after the stream closed ({_describe(exc)}), so no "
                "control was sent to read or restore its exposure"
            )
        post["quiet_boundary_verified"] = True
        if self._channel.faulted:
            fault = self._channel.first_fault or {}
            return self._fail(
                f"a transport fault ({fault.get('errno_name')} at {fault.get('where')}) ended "
                "control of the scanner, and no control is sent after one"
            )
        try:
            ready = self._seams.wait_ready(self.serial, REOPEN_TIMEOUT_S)
        except Exception as exc:
            return self._fail(f"waiting for the depth node failed: {_describe(exc)}")
        if not ready:
            return self._fail(
                f"the depth node was not usable within {REOPEN_TIMEOUT_S:.0f} s of the quiet "
                "boundary, so the exposure could not be read back"
            )
        try:
            self._post_close = witness = self._seams.witness(self.serial)
        except Exception as exc:
            return self._fail(f"the scanner's USB identity was not exact after the boundary: {exc}")
        restore = self.in_stream.get("verified") is not True
        readback: dict[str, int] | None = None
        fd = -1
        try:
            fd = self._seams.open_node(self._seams.node_path(self.serial))
            post["attempted"] = True
            post["restore_written"] = restore
            if restore:
                self._channel.write_exposure(fd, POWER_ON_EXPOSURE_US)
            readback = self._channel.read_settings(fd)
        except Exception as exc:
            post["error"] = _describe(exc)
        finally:
            if fd >= 0:
                with contextlib.suppress(OSError):
                    self._seams.close_fd(fd)
            try:
                witness.observe("after_final_control_close", POST_CLOSE_OBSERVATION_S)
                post["post_close_identity_stable"] = all(
                    row.get("same_device") for row in witness.report.get("observations", [])
                )
            except Exception as exc:
                post["post_close_identity_stable"] = False
                post["post_close_identity_error"] = _describe(exc)
        post["readback"] = readback
        verified = readback == dict(BASELINE)
        post["verified"] = verified
        if not verified:
            said = "could not be taken" if readback is None else f"was {readback}"
            return self._fail(
                f"the post-quiet readback {said}"
                + (
                    ", after the in-stream restore had read back 20000 / 20000 / 0"
                    if not restore
                    else " after 20000 / 20000 was written there"
                )
            )
        return Restoration.POST_QUIET_RESTORED if restore else Restoration.IN_STREAM_VERIFIED

    # -- reporting -------------------------------------------------------------

    @property
    def restoration_failed(self) -> bool:
        return self.outcome is Restoration.FAILED

    @property
    def identity_unstable_after_close(self) -> bool:
        return self.post_quiet.get("post_close_identity_stable") is False

    def failure_message(self) -> str:
        """The operator-facing sentence for a failed restoration."""
        return (
            f"DEPTH EXPOSURE NOT RESTORED: {self.failure}. The scanner may still be at the "
            f"{self.exposure_us / 1000:g} ms exposure"
            + (
                f" and {self.frame_time_us / 1000:g} ms frame time"
                if self.frame_time_us != FRAME_TIME_US
                else ""
            )
            + " until it is power-cycled: unplug it and plug it back in before the next capture."
        )

    def summary_lines(self) -> list[str]:
        """What happened, in a few lines, for a terminal."""
        requested = f"{self.exposure_us / 1000:g} ms" + (
            f" at a {self.frame_time_us / 1000:g} ms frame time"
            if self.frame_time_us != FRAME_TIME_US
            else ""
        )
        lines = []
        if not self.written:
            lines.append(f"depth exposure {requested} requested: no setting was written")
        elif self.applied_verified and self.applied_readback is not None:
            lines.append(
                f"depth exposure {requested}: readback verified at delivery "
                f"{self.applied_at_delivery} ("
                + ", ".join(f"{key} {value}" for key, value in self.applied_readback.items())
                + ")"
            )
        else:
            lines.append(
                f"depth exposure {requested}: NOT verified - {self.abort_reason}; no frame was kept"
            )
        if self.written:
            span = f"{self.discarded[0]}-{self.discarded[-1]}" if self.discarded else "none"
            kept = (
                f"frames kept from delivery {self.first_keepable}"
                if self.first_keepable is not None
                else "the settle rule was never met, so no frame was kept"
            )
            lines.append(f"  settle: {len(self.discarded)} deliveries discarded ({span}); {kept}")
        if self.written and self.frames is not None:
            lines.append(
                f"  frames: {self.frames} asked for after the settle; "
                f"{len(self.discarded)} deliveries discarded in it, "
                f"{self.after_settle} delivered after it, {self.kept} kept"
                + ("" if self.budget_met else " - the run ended before all of them followed it")
            )
        outcome = self.outcome.value if self.outcome is not None else "not finished"
        lines.append(f"  restoration: {outcome}")
        return lines

    def _frames_record(self) -> dict[str, object]:
        """The frame budget, for a run that named one: asked for, discarded, delivered, kept."""
        if self.frames is None:
            return {}
        return {
            "frames": {
                "requested": self.frames,
                "requested_counts": (
                    "complete deliveries after the settle; the settle's discards are extra, "
                    "and the decimation picks which of the deliveries are kept"
                ),
                "discarded_during_settle": len(self.discarded),
                "delivered_after_settle": self.after_settle,
                "kept": self.kept,
                "requested_met": self.budget_met,
            }
        }

    def record(self, *, detail: bool = False) -> dict[str, object]:
        """What was requested, read, written, discarded and restored. JSON-safe.

        ``detail`` adds the USB identity observations of all three windows -
        before the stream, after it, and after the final close - which run to a
        few hundred rows and belong beside the frames, not in the project file.
        """
        result: dict[str, object] = {
            "schema_version": SCHEMA_VERSION,
            "requested_exposure_us": self.exposure_us,
            "frame_time_us": self.frame_time_us,
            "baseline_readback": self.baseline,
            "applied": {
                "written": self.written,
                "at_delivery": self.applied_at_delivery,
                "readback": self.applied_readback,
                "readback_verified": self.applied_verified,
                "error": self.apply_error,
                "stopped_capture": self.abort_reason,
            },
            "settle": {
                "rule": {
                    "complete_deliveries": SETTLE_DELIVERIES,
                    "seconds": SETTLE_SECONDS,
                    "counted_from": "the verified readback",
                },
                "discarded_deliveries": list(self.discarded),
                "first_keepable_delivery": self.first_keepable,
            },
            **self._frames_record(),
            "restoration": {
                "outcome": self.outcome.value if self.outcome is not None else None,
                "failure": self.failure,
                "in_stream": dict(self.in_stream),
                "post_quiet": dict(self.post_quiet),
            },
            "first_transport_fault": self._channel.first_fault,
            "xu_requests": self._channel.requests,
            "deferred_signals": list(self.deferred_signals),
            "limitations": list(LIMITATIONS),
        }
        if detail:
            result["usb_before_stream"] = (
                self._before_stream.report if self._before_stream is not None else None
            )
            result["usb_stop_boundary"] = self._boundary.report if self._boundary else None
            result["usb_after_final_close"] = (
                self._post_close.report if self._post_close is not None else None
            )
        return result
