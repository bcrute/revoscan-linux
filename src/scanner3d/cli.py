"""Command-line entry point for ``scanner3d``."""

from __future__ import annotations

import argparse
import errno
import hashlib
import json
import math
import struct
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TYPE_CHECKING, Any, Final, TextIO, cast

from scanner3d import __version__, paired_capture
from scanner3d.cloud_export import CloudExport, export_depth_frame
from scanner3d.config import (
    CAPTURES_DIR_ENV_VAR,
    CAPTURES_KEY,
    CAPTURES_TABLE,
    DEFAULT_DEPTH_EXPOSURE_MS,
    DEFAULT_DEPTH_FRAME_TIME_MS,
    DEPTH_BAND_KEY,
    DEPTH_EXPOSURE_KEY,
    DEPTH_FRAME_TIME_KEY,
    GUI_CAPTURE_COMMAND,
    REGISTRATION_TABLE,
    CaptureDirUnavailable,
    ConfigFileUnreadable,
    ConfigWriteRefused,
    allocate_capture_dir,
    captures_dir_for,
    captures_dir_source,
    clear_captures_dir,
    clear_depth_band,
    clear_depth_exposure_ms,
    clear_depth_frame_time_ms,
    config_path,
    configured_captures_dir,
    configured_depth_band,
    configured_depth_exposure_ms,
    configured_depth_frame_time_ms,
    configured_serial,
    depth_band_source,
    depth_exposure_source,
    depth_frame_time_source,
    effective_depth_exposure_ms,
    effective_depth_frame_time_ms,
    serial_source,
    set_captures_dir,
    set_depth_band,
    set_depth_exposure_ms,
    set_depth_frame_time_ms,
)
from scanner3d.control import (
    FIRMWARE_ALGORITHM_VERSION_READ,
    ControlOutcome,
    ControlRequest,
    TargetSnapshot,
    UsbfsControlBackend,
    VersionPayload,
)
from scanner3d.depth_metric import (
    DEPROJECTION_EXPRESSION,
    UNVALIDATED_UNIT,
    DepthIntrinsicsUnusable,
    DepthUnitAssumption,
)
from scanner3d.depth_scale import AUTHORIZED_SERIAL as DEPTH_SCALE_AUTHORIZED_SERIAL
from scanner3d.depth_scale import (
    DEPTH_SCALE_PROPERTY_ID,
    PROPERTY_PAYLOAD,
    PROPERTY_SELECTOR,
    RESULT_LENGTH,
    UNIT_DISCLAIMER,
    DepthScaleOutcome,
    UsbfsDepthScaleBackend,
)
from scanner3d.depth_scale import MAX_CONTROL_TRANSFERS as DEPTH_SCALE_MAX_TRANSFERS
from scanner3d.depth_scale import WHITELIST as DEPTH_SCALE_WHITELIST
from scanner3d.discovery import (
    DEFAULT_DEV_ROOT,
    DEFAULT_SYSFS_ROOT,
    EXPECTED_PRODUCT_ID,
    EXPECTED_VENDOR_ID,
    find_scanners,
)
from scanner3d.doctor import Check, DoctorReport, run_doctor
from scanner3d.errors import (
    EXIT_CODES,
    ControlRequestNotAllowed,
    DepthScaleReadNotAllowed,
    DoctorStatus,
    InitSequenceNotAllowed,
    InterfaceOwnershipNotAllowed,
    IntrinsicsReadNotAllowed,
    ReferenceProbeError,
    RgbExposureExtensionNotAllowed,
    RgbExposureInfoNotAllowed,
    RgbExposureLengthNotAllowed,
    ScannerError,
    TraceFormatError,
    V4l2CaptureNotAllowed,
)

if TYPE_CHECKING:  # pragma: no cover - typing only
    from scanner3d.depth_exposure import DepthExposureSession
    from scanner3d.preparation import DepthBand
    from scanner3d.v4l2_stream import FrameRecord, StreamResult
from scanner3d.illumination_shutdown import (
    EMITTER_STATE_LINE,
    IlluminationShutdownOutcome,
    UsbfsIlluminationShutdownBackend,
)
from scanner3d.init_sequence import (
    ENTITY_ID,
    INITED_PATH,
    INITED_SEQUENCE,
    InitSequenceOutcome,
    UsbfsInitSequenceBackend,
)
from scanner3d.intrinsics import (
    AUTHORIZED_SERIAL,
    INTRINSICS_FORMAT,
    INTRINSICS_KEY,
    INTRINSICS_LENGTH,
    MAX_CHUNK_LENGTH,
    MAX_CONTROL_TRANSFERS,
    MAX_GET_TRANSFERS,
    OUTPUT_CAPACITY,
    WHITELIST,
    IntrinsicsOutcome,
    IntrinsicsRecord,
    UsbfsIntrinsicsBackend,
    parse_intrinsics,
)
from scanner3d.ownership import (
    EXPECTED_INTERFACE_DRIVER,
    OWNED_INTERFACE,
    OWNERSHIP_EXIT_CODES,
    OwnershipOutcome,
    OwnershipStatus,
    UsbfsOwnershipBackend,
    defer_termination,
)
from scanner3d.pointcloud import PlyFormat, PointCloudWriteIncomplete
from scanner3d.reference import (
    DEFAULT_MANIFEST,
    DEFAULT_PROBE_TIMEOUT_S,
    MAX_PROBE_TIMEOUT_S,
    ProbeResult,
    run_probe,
)
from scanner3d.rgb_exposure_extension import (
    AUTHORIZED_SERIAL as RGB_EXPOSURE_EXTENSION_AUTHORIZED_SERIAL,
)
from scanner3d.rgb_exposure_extension import (
    MAX_CONTROL_TRANSFERS as RGB_EXPOSURE_EXTENSION_MAX_TRANSFERS,
)
from scanner3d.rgb_exposure_extension import (
    READ_TRANSFER as RGB_EXPOSURE_EXTENSION_READ_TRANSFER,
)
from scanner3d.rgb_exposure_extension import (
    RgbExposureExtensionOutcome,
    UsbfsRgbExposureExtensionBackend,
)
from scanner3d.rgb_exposure_extension import (
    dry_run as rgb_exposure_extension_dry_run,
)
from scanner3d.rgb_exposure_info import (
    AUTHORIZED_SERIAL as RGB_EXPOSURE_INFO_AUTHORIZED_SERIAL,
)
from scanner3d.rgb_exposure_info import (
    MAX_CONTROL_TRANSFERS as RGB_EXPOSURE_INFO_MAX_TRANSFERS,
)
from scanner3d.rgb_exposure_info import (
    READ_TRANSFER as RGB_EXPOSURE_INFO_READ_TRANSFER,
)
from scanner3d.rgb_exposure_info import (
    RgbExposureInfoOutcome,
    UsbfsRgbExposureInfoBackend,
)
from scanner3d.rgb_exposure_info import (
    dry_run as rgb_exposure_info_dry_run,
)
from scanner3d.rgb_exposure_length import (
    AUTHORIZED_SERIAL as RGB_EXPOSURE_LENGTH_AUTHORIZED_SERIAL,
)
from scanner3d.rgb_exposure_length import (
    MAX_CONTROL_TRANSFERS as RGB_EXPOSURE_LENGTH_MAX_TRANSFERS,
)
from scanner3d.rgb_exposure_length import (
    READ_TRANSFER as RGB_EXPOSURE_LENGTH_READ_TRANSFER,
)
from scanner3d.rgb_exposure_length import (
    RgbExposureLengthOutcome,
    UsbfsRgbExposureLengthBackend,
)
from scanner3d.rgb_exposure_length import (
    dry_run as rgb_exposure_length_dry_run,
)
from scanner3d.rgb_frame import (
    RGB_ARTIFACT_NAME,
    RGB_CAPTURE_DEADLINE_S,
    RGB_DEFAULT_OUTPUT_DIR,
    RGB_DESCRIPTOR_FRAME_BUFFER_BYTES,
    RGB_EXECUTE_FLAG,
    RGB_FOURCC,
    RGB_FRAME_HEIGHT,
    RGB_FRAME_WIDTH,
    RGB_MAX_TOTAL_MAPPED_BYTES,
    RGB_MEASURED_DRIVER_SIZEIMAGE_BYTES,
    RGB_PROFILE,
    RGB_REQUESTED_BUFFERS,
    RGB_ROLE,
    V4l2RgbFrameBackend,
)
from scanner3d.session import (
    MANIFEST_NAME,
    DeviceIdentity,
    SessionError,
    SessionState,
    SessionStore,
    StageState,
    read_manifest,
)
from scanner3d.usbfs_trace import load_trace, render_human
from scanner3d.v4l2_capture import (
    ALLOWED_IOCTLS,
    CAPTURE_DEADLINE_S,
    CAPTURE_ROLE,
    DEFAULT_OUTPUT_DIR,
    DEPTH_PROFILE,
    EXPECTED_FRAME_BYTES,
    FOURCC,
    FRAME_HEIGHT,
    FRAME_WIDTH,
    REQUESTED_BUFFERS,
    CaptureOutcome,
    CaptureProfile,
    NodeSnapshot,
    V4l2DepthFrameBackend,
    V4l2FrameBackend,
)
from scanner3d.v4l2_capture import AUTHORIZED_SERIAL as DEPTH_FRAME_AUTHORIZED_SERIAL
from scanner3d.v4l2_controls import (
    AUTHORIZED_SERIAL as RGB_CONTROLS_AUTHORIZED_SERIAL,
)
from scanner3d.v4l2_controls import (
    RGB_CONTROLS_EXECUTE_OPT_IN,
    V4l2RgbControlBackend,
)
from scanner3d.v4l2_controls import (
    render_human as render_rgb_controls_human,
)


def _symbol(check: Check) -> str:
    if not check.ran:
        return "SKIP"
    return "PASS" if check.status is DoctorStatus.OK else "FAIL"


def _render_human(report: DoctorReport, stream: TextIO) -> None:
    env = report.environment
    print(f"scanner3d doctor {__version__}", file=stream)
    print(f"  python {env['python_version']} on {env['kernel']} as uid {env['uid']}", file=stream)
    print(file=stream)

    for device in report.devices:
        print(
            f"Device {device.vendor_id:04x}:{device.product_id:04x} "
            f"serial {device.serial} at {device.usb_path}",
            file=stream,
        )
        print(f"  link      {device.usb_speed_label}", file=stream)
        print(f"  usbfs     {device.usbfs.path}", file=stream)
        for fn in device.functions:
            nodes = ", ".join(f"{n.name}[{n.kind}]" for n in fn.video_nodes) or "none"
            print(
                f"  {fn.role:<9} interface {fn.interface_number} "
                f"({fn.interface_string}) -> {nodes}",
                file=stream,
            )
            for fmt in fn.formats:
                modes = ", ".join(
                    f"{m.width}x{m.height}@{m.default_frame_rate_hz}" for m in fmt.modes
                )
                print(f"    {fmt.fourcc:<6} {modes}", file=stream)
        print(file=stream)

    print("Checks", file=stream)
    for check in report.checks:
        print(f"  [{_symbol(check):<4}] {check.name:<22} {check.detail}", file=stream)
    print(file=stream)
    print(f"Status: {report.status}", file=stream)


def _maybe_run_probe(
    args: argparse.Namespace, stream: TextIO
) -> tuple[ProbeResult | None, str | None]:
    """Run the reference probe if opted in; return (result, skip reason)."""
    if not args.reference_probe:
        return None, "not requested (pass --reference-probe to opt in)"
    serial = args.serial
    if serial is None:
        devices = find_scanners(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
        if not devices or not devices[0].serial:
            return None, "no attached device serial to target"
        serial = devices[0].serial
    try:
        return (
            run_probe(
                serial,
                sdk_root=args.sdk_root,
                probe_binary=args.probe_binary,
                timeout_s=args.probe_timeout,
                manifest_path=args.sdk_manifest,
                require_verified_sdk=not args.allow_unverified_sdk,
                json_out=args.probe_json_out,
            ),
            None,
        )
    except ReferenceProbeError as exc:
        print(f"reference probe unavailable: {exc}", file=stream)
        return None, str(exc)


#: The subdirectory each capture command claims under a configured captures
#: directory. Named once, here, because these strings are both what a command
#: writes to and what ``scanner3d config`` promises it will write to, and a
#: report that disagrees with the behaviour it describes is worse than none.
PAIRED_CAPTURE_SUBDIR: Final = "paired-capture"
PAIRED_SERIES_SUBDIR: Final = "paired-rgb-series"

#: Sweeps get a namespace of their own rather than the root: one sweep's
#: ``frame_0000.raw`` would otherwise overwrite the last one's.
SWEEP_SUBDIR_PREFIX: Final = "sweep"

#: What a per-execution directory is called in help and reports. A literal
#: stand-in rather than today's date, because a report that printed one real
#: name would be claiming a directory this command has not allocated and might
#: never get - two runs in one second do not share a name.
DATED_PLACEHOLDER: Final = "<date>-<time>"

#: What the desktop application's namespace reports instead. It is the one
#: caller that asks for a name, so a leaf there is whatever the person starting
#: the scan called it, and only a blank answer produces DATED_PLACEHOLDER.
NAMED_OR_DATED_PLACEHOLDER: Final = "<name-or-date>"

#: What the paired commands report as their default when no captures directory
#: is recorded: they have never had one, and still refuse rather than choose.
NO_DEFAULT_OUTPUT_DIR: Final = "none - required for execution"


def _captures_root_for_help() -> Path | None:
    """The configured captures root, or None if the config file cannot be read.

    Help text is cosmetic, and a file too broken to parse must still leave
    every command runnable - above all ``config`` itself, which is how the file
    gets fixed. The commands that would actually WRITE there do not use this:
    they read the setting properly and refuse with the parse error.
    """
    try:
        return configured_captures_dir()
    except ConfigFileUnreadable:
        return None


def _capture_commands() -> tuple[str, ...]:
    """Every command that captures, in the order ``scanner3d config`` lists them.

    The desktop application is here too: it takes a directory under the same
    root, and a report that quietly omitted it would understate what the
    setting does. A function rather than a constant only because
    ``SWEEP_COMMAND`` is defined further down this module.
    """
    return (
        DEPTH_PROFILE.name,
        RGB_PROFILE.name,
        PAIRED_CAPTURE_SUBDIR,
        PAIRED_SERIES_SUBDIR,
        SWEEP_COMMAND,
        GUI_CAPTURE_COMMAND,
    )


def _captures_plan(root: Path | None) -> list[tuple[str, str]]:
    """What each capture command would use as its output directory, right now.

    With a root recorded, every entry carries a placeholder rather than a name,
    because that is the truth: each execution allocates its own directory under
    the command's namespace and no two executions share one. The desktop
    application's is :data:`NAMED_OR_DATED_PLACEHOLDER` rather than
    :data:`DATED_PLACEHOLDER`, because it asks what to call the scan and only a
    blank answer is dated.
    """
    if root is None:
        return [
            (DEPTH_PROFILE.name, str(DEPTH_PROFILE.default_output_dir)),
            (RGB_PROFILE.name, str(RGB_PROFILE.default_output_dir)),
            (PAIRED_CAPTURE_SUBDIR, "no default - --output-dir is required"),
            (PAIRED_SERIES_SUBDIR, "no default - --output-dir is required"),
            (SWEEP_COMMAND, "no default - the output argument is required"),
            (GUI_CAPTURE_COMMAND, "no default - the application asks every time"),
        ]
    return [
        (
            name,
            str(
                root
                / name
                / (NAMED_OR_DATED_PLACEHOLDER if name == GUI_CAPTURE_COMMAND else DATED_PLACEHOLDER)
            ),
        )
        for name in _capture_commands()
    ]


def _cmd_config(args: argparse.Namespace) -> int:
    """Show the persistent settings, and set or clear the captures directory.

    Entirely local: it opens no device and runs no discovery. Setting a value
    is the only thing in this program that writes to the user's home directory,
    and it happens only because this command was typed.

    A mutation is reported against the EFFECTIVE captures root read back
    afterwards, never against the value that was written. The two differ
    whenever ``SCANNER3D_CAPTURES_DIR`` is set, and telling someone their
    captures will go where they just pointed the file - when the environment
    will send them somewhere else entirely - is the one thing this command must
    not do.
    """
    action: str | None = None
    file_value: str | None = None
    file_changed = False
    band_change: str | None = None
    exposure_change: str | None = None
    frame_time_change: str | None = None
    try:
        if args.set_depth_exposure is not None:
            wrote = set_depth_exposure_ms(args.set_depth_exposure)
            exposure_change = (
                "capture depth exposure "
                f"{'recorded as' if wrote else 'already recorded as'} "
                f"{args.set_depth_exposure:g} ms in {config_path()}"
            )
        elif args.unset_depth_exposure:
            exposure_change = (
                "capture depth exposure cleared; the desktop application and sweep are back to "
                f"the default {DEFAULT_DEPTH_EXPOSURE_MS} ms"
                if clear_depth_exposure_ms()
                else "no capture depth exposure was recorded, so nothing changed"
            )
        elif getattr(args, "set_depth_frame_time", None) is not None:
            wrote = set_depth_frame_time_ms(args.set_depth_frame_time)
            frame_time_change = (
                "capture depth frame time "
                f"{'recorded as' if wrote else 'already recorded as'} "
                f"{args.set_depth_frame_time:g} ms in {config_path()}"
            )
        elif getattr(args, "unset_depth_frame_time", False):
            frame_time_change = (
                "capture depth frame time cleared; the desktop application and sweep are back "
                f"to the power-on {DEFAULT_DEPTH_FRAME_TIME_MS} ms"
                if clear_depth_frame_time_ms()
                else "no capture depth frame time was recorded, so nothing changed"
            )
        if args.set_depth_band is not None:
            near, far = args.set_depth_band
            wrote = set_depth_band(near, far)
            band_change = (
                f"registration depth band {'recorded as' if wrote else 'already recorded as'} "
                f"{near:g}-{far:g} in {config_path()}"
            )
        elif args.unset_depth_band:
            band_change = (
                "registration depth band cleared; registration is back to the sensor's own "
                "60-300 interval"
                if clear_depth_band()
                else "no registration depth band was recorded, so nothing changed"
            )
        if args.set_captures_dir is not None:
            action = "set"
            recorded = set_captures_dir(args.set_captures_dir)
            file_value = str(recorded.path)
            # The writer's own answer, not an assumption: setting the value the
            # file already states changes nothing, and saying it did sends
            # someone looking for a rewrite that never happened.
            file_changed = recorded.changed
        elif args.unset_captures_dir:
            action = "unset"
            file_changed = clear_captures_dir()
    except (ConfigFileUnreadable, ConfigWriteRefused) as exc:
        print(f"configuration not changed: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]

    try:
        serial = configured_serial()
        serial_from = serial_source()
        captures = configured_captures_dir()
        source = captures_dir_source()
        plan = _captures_plan(captures)
        band = configured_depth_band()
        band_source = depth_band_source()
        exposure_ms = configured_depth_exposure_ms()
        exposure_source = depth_exposure_source()
        effective_exposure_ms = effective_depth_exposure_ms()
        frame_time_ms = configured_depth_frame_time_ms()
        frame_time_source = depth_frame_time_source()
        effective_frame_time_ms = effective_depth_frame_time_ms()
    except ConfigFileUnreadable as exc:
        print(f"cannot read configuration: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]

    overridden = source == CAPTURES_DIR_ENV_VAR
    changed = (
        None
        if action is None
        else _describe_change(action, file_value, file_changed, captures, overridden)
    )

    path = config_path()
    payload: dict[str, object] = {
        "config_file": str(path),
        "config_file_exists": path.is_file(),
        "serial": {"value": serial, "source": serial_from},
        "captures_directory": {
            "value": None if captures is None else str(captures),
            "source": source,
            "exists": captures is not None and captures.is_dir(),
        },
        "capture_output_directories": dict(plan),
        "registration_depth_band": {
            "value": None if band is None else [band[0], band[1]],
            "source": band_source,
        },
        # Read by the desktop application and by ``sweep`` (whose --exposure-ms
        # wins). ``value_ms`` is what the file states, None when it says nothing;
        # ``effective_ms`` is what a capture then uses.
        "capture_depth_exposure": {
            "value_ms": exposure_ms,
            "source": exposure_source,
            "effective_ms": effective_exposure_ms,
            "default_ms": DEFAULT_DEPTH_EXPOSURE_MS,
        },
        # The same for the frame time, which sets the delivery rate (sweep's
        # --frame-time-ms wins).
        "capture_depth_frame_time": {
            "value_ms": frame_time_ms,
            "source": frame_time_source,
            "effective_ms": effective_frame_time_ms,
            "default_ms": DEFAULT_DEPTH_FRAME_TIME_MS,
        },
    }
    if band_change is not None:
        payload["depth_band_change"] = band_change
    if exposure_change is not None:
        payload["depth_exposure_change"] = exposure_change
    if frame_time_change is not None:
        payload["depth_frame_time_change"] = frame_time_change
    if action is not None:
        payload["changed"] = changed
        # The same facts as the sentence above, taken apart, so a script does
        # not have to read English to find out that the file it just wrote is
        # not the value that will be used.
        payload["change"] = {
            "action": action,
            "file_value": file_value,
            "file_changed": file_changed,
            "effective_value": None if captures is None else str(captures),
            "effective_source": source,
            "overridden_by_environment": overridden,
        }

    if not args.json:
        if band_change is not None:
            print(band_change)
        if exposure_change is not None:
            print(exposure_change)
        if frame_time_change is not None:
            print(frame_time_change)
        if changed is not None:
            print(changed)
        print("scanner3d configuration")
        print(f"  file: {path}{'' if path.is_file() else ' (not written yet)'}")
        if serial is None:
            print("  serial: not set - a single attached scanner is used, two are refused")
        else:
            print(f"  serial: {serial} (from {serial_from})")
        if captures is None:
            print("  captures directory: not set - each command keeps its own default")
        else:
            missing = "" if captures.is_dir() else "  (does not exist yet)"
            print(f"  captures directory: {captures} (from {source}){missing}")
        if band is None:
            print("  registration depth band: not set - the sensor's own 60-300 interval is used")
        else:
            print(f"  registration depth band: {band[0]:g}-{band[1]:g} (from {band_source})")
        if exposure_ms is None:
            print(
                f"  capture depth exposure: not set - the default {DEFAULT_DEPTH_EXPOSURE_MS} ms "
                "is used by the desktop application and sweep (20 is the scanner's power-on "
                "value and sends no control)"
            )
        else:
            power_on = " - the power-on value, no control is sent" if exposure_ms == 20 else ""
            print(f"  capture depth exposure: {exposure_ms} ms (from {exposure_source}){power_on}")
        if frame_time_ms is None:
            print(
                f"  capture depth frame time: not set - the power-on {DEFAULT_DEPTH_FRAME_TIME_MS} "
                "ms (about 4.6 frames a second) is used"
            )
        else:
            print(f"  capture depth frame time: {frame_time_ms} ms (from {frame_time_source})")
        print("  capture output directories:")
        width = max(len(name) for name, _ in plan)
        for name, where in plan:
            print(f"    {name:<{width}}  {where}")
        if action is not None and overridden:
            print(
                f"  note: {CAPTURES_DIR_ENV_VAR} is set in this shell and still wins over "
                "the file that was just written. Unset it there to see the change.",
                file=sys.stderr,
            )
    _emit(payload, args)
    return 0


def _describe_change(
    action: str,
    file_value: str | None,
    file_changed: bool,
    effective: Path | None,
    overridden: bool,
) -> str:
    """One sentence about a mutation that is true of the effective setting.

    Split out so the text and the JSON in :func:`_cmd_config` cannot drift: both
    are built from the same five facts, and neither is allowed to describe a
    write as though it decided where captures go.
    """
    if action == "unset":
        if not file_changed:
            if overridden:
                return (
                    "no captures directory was recorded, so nothing changed; "
                    f"{CAPTURES_DIR_ENV_VAR} is set in this shell and captures go under "
                    f"{effective}"
                )
            return "no captures directory was recorded, so nothing changed"
        if overridden:
            return (
                f"captures directory cleared from {config_path()}, but "
                f"{CAPTURES_DIR_ENV_VAR} is still set in this shell, so captures go under "
                f"{effective} rather than each command's own default"
            )
        return "captures directory cleared; commands are back to their own defaults"

    # "already" rather than a fresh claim when the file already said this: the
    # ordinary result of running the same command twice is that nothing was
    # rewritten, and reporting a write that did not happen is how someone ends
    # up hunting for it in an mtime or a diff.
    recorded = "recorded as" if file_changed else "already recorded as"
    if overridden:
        return (
            f"captures directory {recorded} {file_value} in {config_path()}, but "
            f"{CAPTURES_DIR_ENV_VAR} is set in this shell and wins: captures go under "
            f"{effective}"
        )
    if not file_changed:
        return f"captures directory was already set to {file_value}; nothing changed"
    return f"captures directory set to {file_value}"


def _cmd_doctor(args: argparse.Namespace) -> int:
    probe, skip_reason = _maybe_run_probe(args, sys.stderr)
    report = run_doctor(
        sysfs_root=args.sysfs_root,
        dev_root=args.dev_root,
        probe=probe,
        probe_skipped_reason=skip_reason,
    )
    if args.json:
        json.dump(report.as_dict(), sys.stdout, indent=2, sort_keys=False)
        sys.stdout.write("\n")
    else:
        _render_human(report, sys.stdout)
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(report.as_dict(), indent=2) + "\n", encoding="utf-8")
    return EXIT_CODES[report.status]


def _cmd_list(args: argparse.Namespace) -> int:
    devices = find_scanners(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    if args.json:
        json.dump([d.as_dict() for d in devices], sys.stdout, indent=2)
        sys.stdout.write("\n")
    else:
        if not devices:
            print("no matching scanner found", file=sys.stdout)
        for device in devices:
            print(
                f"{device.usb_path}  {device.vendor_id:04x}:{device.product_id:04x}  "
                f"{device.serial}  {device.usb_speed_label}",
                file=sys.stdout,
            )
    return 0 if devices else EXIT_CODES[DoctorStatus.DEVICE_ABSENT]


def _cmd_trace(args: argparse.Namespace) -> int:
    """Decode a usbfs trace offline. Never touches hardware or the SDK."""
    try:
        trace = load_trace(args.path)
    except TraceFormatError as exc:
        print(f"not a usable trace: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    except OSError as exc:
        print(f"cannot read trace: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = trace.as_dict()
    if args.json:
        json.dump(payload, sys.stdout, indent=2, sort_keys=False)
        sys.stdout.write("\n")
    else:
        sys.stdout.write(render_human(trace))
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return 0


def _render_request(request: ControlRequest, stream: TextIO) -> None:
    """The setup packet block, shared by both firmware-version modes."""
    print("Request (the only one this command can send)", file=stream)
    print(
        f"  bmRequestType=0x{request.request_type:02x} bRequest=0x{request.request:02x} "
        f"wValue=0x{request.value:04x} wIndex=0x{request.index:04x} "
        f"wLength={request.length} timeout={request.timeout_ms} ms",
        file=stream,
    )
    print(
        f"  direction  {'device -> host (read-only)' if request.is_read else 'host -> device'}",
        file=stream,
    )
    print(
        f"  addresses  interface {request.interface_number}, entity "
        f"{request.entity_id}, control selector 0x{request.control_selector:02x}",
        file=stream,
    )
    print(file=stream)


def _render_target(target: TargetSnapshot, stream: TextIO) -> None:
    """The resolved usbfs node block, shared by both firmware-version modes."""
    print(f"Target {target.serial} at {target.usb_path}", file=stream)
    print(f"  node       {target.node_path}", file=stream)
    print(
        f"  rdev       {target.rdev_major}:{target.rdev_minor} "
        f"(inode {target.inode}, mode {target.mode})",
        file=stream,
    )
    print(
        f"  interface  {target.interface_number} kernel driver {target.interface_driver or 'none'}",
        file=stream,
    )


def _render_payload(payload: VersionPayload, stream: TextIO) -> None:
    """The decoded response block, shared by both firmware-version modes."""
    print("Response", file=stream)
    print(f"  bytes      {payload.raw_length}", file=stream)
    print(f"  sha256     {payload.sha256}", file=stream)
    print(f"  text       {payload.text!r}", file=stream)
    print(
        f"  firmware   {payload.firmware_version} "
        f"(expected {payload.as_dict()['expected_firmware_version']})",
        file=stream,
    )
    print(
        f"  algorithm  {payload.algorithm_version} "
        f"(expected {payload.as_dict()['expected_algorithm_version']})",
        file=stream,
    )
    print(f"  nul padded {payload.nul_padded}", file=stream)
    print(f"  validated  {payload.matches_expected}", file=stream)
    print(file=stream)


def _render_control(outcome: ControlOutcome, stream: TextIO) -> None:
    """Human rendering of the one owned control read."""
    print(f"scanner3d firmware-version {__version__}", file=stream)
    print(file=stream)
    _render_request(outcome.request, stream)

    target = outcome.target
    if target is None:
        print("Target: none resolved", file=stream)
    else:
        _render_target(target, stream)
    entity = outcome.addressed_entity
    if entity is None:
        print(f"  entity     unresolved - {outcome.entity_lookup_note}", file=stream)
    else:
        sources = ",".join(str(s) for s in entity.source_ids) or "none"
        print(
            f"  entity     id {entity.entity_id} subtype {entity.subtype_name} "
            f"(guid {entity.guid or 'n/a'}, sources {sources})",
            file=stream,
        )
    print(file=stream)

    if outcome.payload is not None:
        _render_payload(outcome.payload, stream)
    if outcome.duration_s is not None:
        print(f"Duration: {outcome.duration_s * 1000:.3f} ms", file=stream)
    if outcome.errno is not None:
        print(f"Errno: {outcome.errno} ({outcome.errno_name})", file=stream)
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)


def _render_ownership(outcome: OwnershipOutcome, stream: TextIO) -> None:
    """Human rendering of the temporary interface-ownership lifecycle."""
    print(f"scanner3d firmware-version {__version__} (temporary interface ownership)", file=stream)
    print(file=stream)
    print(
        f"Lifecycle (fixed): confirm {EXPECTED_INTERFACE_DRIVER} -> disconnect -> claim -> "
        f"one read -> release -> reconnect, all on interface {OWNED_INTERFACE}",
        file=stream,
    )
    print(file=stream)
    _render_request(outcome.request, stream)

    if outcome.target is None:
        print("Target: none resolved", file=stream)
    else:
        _render_target(outcome.target, stream)
    print(file=stream)

    print("Phases", file=stream)
    if not outcome.phases:
        print("  none attempted", file=stream)
    for phase in outcome.phases:
        mark = "ok  " if phase.ok else "FAIL"
        timing = "" if phase.duration_s is None else f" [{phase.duration_s * 1000:.3f} ms]"
        errno = "" if phase.errno is None else f" ({phase.errno_name})"
        print(f"  [{mark}] {phase.phase!s:<14} {phase.detail}{errno}{timing}", file=stream)
    print(file=stream)

    if outcome.payload is not None:
        _render_payload(outcome.payload, stream)

    cleanup = outcome.cleanup
    print("Cleanup", file=stream)
    print(f"  attempted  {cleanup.attempted}", file=stream)
    print(f"  restored   {cleanup.ok}", file=stream)
    print(f"  note       {cleanup.note}", file=stream)
    if cleanup.guidance is not None:
        print(f"  RECOVERY   {cleanup.guidance}", file=stream)
    print(file=stream)

    if outcome.transfer_duration_s is not None:
        print(f"Transfer duration: {outcome.transfer_duration_s * 1000:.3f} ms", file=stream)
    if outcome.total_duration_s is not None:
        print(f"Total duration: {outcome.total_duration_s * 1000:.3f} ms", file=stream)
    if outcome.errno is not None:
        print(f"Errno: {outcome.errno} ({outcome.errno_name})", file=stream)
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)


def _render_init_sequence(outcome: InitSequenceOutcome, stream: TextIO) -> None:
    """Human rendering of the four-transfer /tmp/inited sequence."""
    print(f"scanner3d inited-sequence {__version__}", file=stream)
    print(file=stream)
    print(
        f"Sequence (fixed): the four transfers the vendor SDK was observed making to "
        f"entity {ENTITY_ID} on interface {OWNED_INTERFACE} for {INITED_PATH!r}",
        file=stream,
    )
    for index, transfer in enumerate(INITED_SEQUENCE, start=1):
        request = transfer.request
        direction = "device -> host" if request.is_read else "host -> device"
        print(
            f"  {index}. {transfer.step!s:<12} bmRequestType=0x{request.request_type:02x} "
            f"bRequest=0x{request.request:02x} wValue=0x{request.value:04x} "
            f"wIndex=0x{request.index:04x} wLength={request.length} "
            f"timeout={request.timeout_ms} ms",
            file=stream,
        )
        payload = "none (read)" if transfer.payload is None else transfer.payload[:16].hex()
        print(f"     {direction:<14} payload {payload}  {transfer.note}", file=stream)
    print(file=stream)

    if outcome.target is None:
        print("Target: none resolved", file=stream)
    else:
        _render_target(outcome.target, stream)
    print(file=stream)

    print("Phases", file=stream)
    if not outcome.phases:
        print("  none attempted", file=stream)
    for phase in outcome.phases:
        mark = "ok  " if phase.ok else "FAIL"
        timing = "" if phase.duration_s is None else f" [{phase.duration_s * 1000:.3f} ms]"
        errno = "" if phase.errno is None else f" ({phase.errno_name})"
        print(f"  [{mark}] {phase.phase!s:<18} {phase.detail}{errno}{timing}", file=stream)
    print(file=stream)

    print("Transfers", file=stream)
    if not outcome.transfers:
        print("  none attempted", file=stream)
    for result in outcome.transfers:
        mark = "ok  " if result.ok else "FAIL"
        timing = "" if result.duration_s is None else f" [{result.duration_s * 1000:.3f} ms]"
        print(f"  [{mark}] {result.step!s:<12} {result.detail}{timing}", file=stream)
        print(f"       matched observed  {result.matched}", file=stream)
        if result.sent_sha256 is not None:
            print(f"       sent sha256       {result.sent_sha256}", file=stream)
        if result.errno is not None:
            print(f"       errno             {result.errno} ({result.errno_name})", file=stream)
        response = result.response
        if response is not None:
            print(f"       bytes             {response.raw_length}", file=stream)
            print(f"       sha256            {response.sha256}", file=stream)
            print(f"       leading hex       {response.hex_prefix}", file=stream)
            print(f"       all zero          {response.all_zero}", file=stream)
            print(f"       declared length   {response.declared_length}", file=stream)
            print(f"       text              {response.text!r}", file=stream)
            print(f"       nul padded        {response.nul_padded}", file=stream)
            if response.decode_error is not None:
                print(f"       decode note       {response.decode_error}", file=stream)
    print(file=stream)

    protocol = outcome.protocol_cleanup
    print("Protocol cleanup (the clearing SET_CUR)", file=stream)
    print(f"  attempted  {protocol.attempted}", file=stream)
    print(f"  cleared    {protocol.ok}", file=stream)
    print(f"  note       {protocol.note}", file=stream)
    if protocol.guidance is not None:
        print(f"  RECOVERY   {protocol.guidance}", file=stream)
    print(file=stream)

    cleanup = outcome.cleanup
    print("Driver cleanup (release and reconnect)", file=stream)
    print(f"  attempted  {cleanup.attempted}", file=stream)
    print(f"  restored   {cleanup.ok}", file=stream)
    print(f"  note       {cleanup.note}", file=stream)
    if cleanup.guidance is not None:
        print(f"  RECOVERY   {cleanup.guidance}", file=stream)
    print(file=stream)

    if outcome.sequence_duration_s is not None:
        print(f"Sequence duration: {outcome.sequence_duration_s * 1000:.3f} ms", file=stream)
    if outcome.total_duration_s is not None:
        print(f"Total duration: {outcome.total_duration_s * 1000:.3f} ms", file=stream)
    if outcome.errno is not None:
        print(f"Errno: {outcome.errno} ({outcome.errno_name})", file=stream)
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)


def _render_intrinsics(outcome: IntrinsicsOutcome, stream: TextIO) -> None:
    """Human rendering of the bounded depth-intrinsics key read."""
    print(f"scanner3d depth-intrinsics {__version__}", file=stream)
    print(file=stream)
    print(
        "Whitelist (fixed): the three transfers of the recovered libuvcReadFile "
        f"protocol, for {INTRINSICS_KEY!r} and no other key",
        file=stream,
    )
    for index, transfer in enumerate(WHITELIST, start=1):
        request = transfer.request
        direction = "device -> host" if request.is_read else "host -> device"
        print(
            f"  {index}. {transfer.step!s:<11} bmRequestType=0x{request.request_type:02x} "
            f"bRequest=0x{request.request:02x} wValue=0x{request.value:04x} "
            f"wIndex=0x{request.index:04x} wLength={request.length} "
            f"timeout={request.timeout_ms} ms",
            file=stream,
        )
        payload = "none (read)" if transfer.payload is None else transfer.payload[:16].hex()
        print(f"     {direction:<14} payload {payload}  {transfer.note}", file=stream)
    print(file=stream)

    print("Bounds (fixed at import; never widened at runtime)", file=stream)
    print(f"  output capacity   {OUTPUT_CAPACITY} bytes", file=stream)
    print(f"  result reads      at most {MAX_GET_TRANSFERS}", file=stream)
    print(f"  control transfers at most {MAX_CONTROL_TRANSFERS}", file=stream)
    print(f"  declared chunk    at most {MAX_CHUNK_LENGTH} bytes", file=stream)
    print("  retries           none; every transfer is attempted at most once", file=stream)
    print(file=stream)

    if outcome.target is None:
        print("Target: none resolved", file=stream)
    else:
        _render_target(outcome.target, stream)
    print(file=stream)

    print("Phases", file=stream)
    if not outcome.phases:
        print("  none attempted", file=stream)
    for phase in outcome.phases:
        mark = "ok  " if phase.ok else "FAIL"
        timing = "" if phase.duration_s is None else f" [{phase.duration_s * 1000:.3f} ms]"
        errno = "" if phase.errno is None else f" ({phase.errno_name})"
        print(f"  [{mark}] {phase.phase!s:<18} {phase.detail}{errno}{timing}", file=stream)
    print(file=stream)

    print(
        f"Transfers ({outcome.get_transfers} of at most {MAX_GET_TRANSFERS} result reads)",
        file=stream,
    )
    if not outcome.transfers:
        print("  none attempted", file=stream)
    for result in outcome.transfers:
        mark = "ok  " if result.ok else "FAIL"
        timing = "" if result.duration_s is None else f" [{result.duration_s * 1000:.3f} ms]"
        print(f"  [{mark}] {result.step!s:<11} {result.detail}{timing}", file=stream)
        if result.sent_sha256 is not None:
            print(f"       sent sha256       {result.sent_sha256}", file=stream)
        if result.transferred is not None:
            print(f"       transferred       {result.transferred} bytes", file=stream)
        if result.response_sha256 is not None:
            print(f"       reply sha256      {result.response_sha256}", file=stream)
            print(f"       reply hex         {result.response_hex}", file=stream)
        if result.declared_length is not None:
            print(f"       declared length   {result.declared_length}", file=stream)
        if result.chunk_sha256 is not None:
            print(f"       chunk sha256      {result.chunk_sha256}", file=stream)
        if result.copied_bytes is not None:
            print(f"       copied            {result.copied_bytes} bytes", file=stream)
        if result.errno is not None:
            print(f"       errno             {result.errno} ({result.errno_name})", file=stream)
    print(file=stream)

    blob = outcome.blob
    print("Raw blob (the primary evidence, whatever the parse says)", file=stream)
    print(f"  length     {blob.length} bytes", file=stream)
    print(f"  sha256     {blob.sha256}", file=stream)
    print(f"  hex        {blob.hex or '(empty)'}", file=stream)
    print(f"  terminated {blob.terminated}", file=stream)
    print(f"  complete   {blob.complete_answer}", file=stream)
    print(f"  note       {blob.note}", file=stream)
    print(file=stream)

    print("Advertised depth modes (from this device's own descriptors)", file=stream)
    if not outcome.depth_modes:
        print("  none read", file=stream)
    for width, height in outcome.depth_modes:
        print(f"  {width}x{height}", file=stream)
    print(file=stream)

    record = outcome.record
    print(f"Record (vendor Types.hpp Intrinsics, {INTRINSICS_LENGTH} bytes)", file=stream)
    if record is None:
        print("  not parsed: no complete 40-byte blob was read", file=stream)
    else:
        values = record.values
        print(f"  frame      {record.width}x{record.height}", file=stream)
        print(
            f"  fx {values['fx']!r}  fy {values['fy']!r}  cx {values['cx']!r}  cy {values['cy']!r}",
            file=stream,
        )
        print("  units      fx, fy, cx and cy are in pixels of the frame above", file=stream)
        print("  matrix", file=stream)
        for row in record.matrix:
            print("    [" + "  ".join(f"{value!r}" for value in row) + "]", file=stream)
        print("  structure", file=stream)
        for check in record.structure:
            print(
                f"    [{'ok  ' if check.ok else 'FAIL'}] {check.name}: {check.detail}", file=stream
            )
        print("  plausibility (shape only; claims no metric accuracy)", file=stream)
        for check in record.plausibility:
            print(
                f"    [{'ok  ' if check.ok else 'note'}] {check.name}: {check.detail}", file=stream
            )
    print(f"  accepted calibration  {outcome.accepted_calibration is not None}", file=stream)
    print(file=stream)

    protocol = outcome.protocol_cleanup
    print("Protocol cleanup (the clearing SET_CUR)", file=stream)
    print(f"  attempted  {protocol.attempted}", file=stream)
    print(f"  cleared    {protocol.ok}", file=stream)
    print(f"  note       {protocol.note}", file=stream)
    if protocol.guidance is not None:
        print(f"  RECOVERY   {protocol.guidance}", file=stream)
    print(file=stream)

    cleanup = outcome.cleanup
    print("Driver cleanup (release and reconnect)", file=stream)
    print(f"  attempted  {cleanup.attempted}", file=stream)
    print(f"  restored   {cleanup.ok}", file=stream)
    print(f"  note       {cleanup.note}", file=stream)
    if cleanup.guidance is not None:
        print(f"  RECOVERY   {cleanup.guidance}", file=stream)
    print(file=stream)

    if outcome.read_duration_s is not None:
        print(f"Read duration: {outcome.read_duration_s * 1000:.3f} ms", file=stream)
    if outcome.total_duration_s is not None:
        print(f"Total duration: {outcome.total_duration_s * 1000:.3f} ms", file=stream)
    if outcome.errno is not None:
        print(f"Errno: {outcome.errno} ({outcome.errno_name})", file=stream)
    print(f"Read outcome: {outcome.read_outcome}", file=stream)
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)


def _render_depth_scale(outcome: DepthScaleOutcome, stream: TextIO) -> None:
    """Human rendering of the bounded vendor depth-scale property read."""
    print(f"scanner3d depth-scale {__version__}", file=stream)
    print(file=stream)
    print(
        "Whitelist (fixed): the two transfers of the recovered libuvcReadValueExtension "
        f"pair, for property 0x{DEPTH_SCALE_PROPERTY_ID:03x} and no other",
        file=stream,
    )
    for index, transfer in enumerate(DEPTH_SCALE_WHITELIST, start=1):
        request = transfer.request
        direction = "device -> host" if request.is_read else "host -> device"
        print(
            f"  {index}. {transfer.step!s:<14} bmRequestType=0x{request.request_type:02x} "
            f"bRequest=0x{request.request:02x} wValue=0x{request.value:04x} "
            f"wIndex=0x{request.index:04x} wLength={request.length} "
            f"timeout={request.timeout_ms} ms",
            file=stream,
        )
        payload = "none (read)" if transfer.payload is None else transfer.payload.hex()
        print(f"     {direction:<14} payload {payload}  {transfer.note}", file=stream)
    print(file=stream)

    print("Bounds (fixed at import; never widened at runtime)", file=stream)
    print(f"  control transfers exactly {DEPTH_SCALE_MAX_TRANSFERS}", file=stream)
    print(f"  property payload  {len(PROPERTY_PAYLOAD)} bytes", file=stream)
    print(f"  reply             exactly {RESULT_LENGTH} bytes", file=stream)
    print("  retries           none; every transfer is attempted at most once", file=stream)
    print(file=stream)

    if outcome.target is None:
        print("Target: none resolved", file=stream)
    else:
        _render_target(outcome.target, stream)
    print(file=stream)

    print("Phases", file=stream)
    if not outcome.phases:
        print("  none attempted", file=stream)
    for phase in outcome.phases:
        mark = "ok  " if phase.ok else "FAIL"
        timing = "" if phase.duration_s is None else f" [{phase.duration_s * 1000:.3f} ms]"
        errno = "" if phase.errno is None else f" ({phase.errno_name})"
        print(f"  [{mark}] {phase.phase!s:<18} {phase.detail}{errno}{timing}", file=stream)
    print(file=stream)

    print(
        f"Transfers ({len(outcome.transfers)} of at most {DEPTH_SCALE_MAX_TRANSFERS})", file=stream
    )
    if not outcome.transfers:
        print("  none attempted", file=stream)
    for result in outcome.transfers:
        mark = "ok  " if result.ok else "FAIL"
        timing = "" if result.duration_s is None else f" [{result.duration_s * 1000:.3f} ms]"
        print(f"  [{mark}] {result.step!s:<14} {result.detail}{timing}", file=stream)
        if result.sent_hex is not None:
            print(f"       sent hex          {result.sent_hex}", file=stream)
            print(f"       sent sha256       {result.sent_sha256}", file=stream)
        if result.transferred is not None:
            print(f"       transferred       {result.transferred} bytes", file=stream)
        if result.response_sha256 is not None:
            print(f"       reply sha256      {result.response_sha256}", file=stream)
            print(f"       reply hex         {result.response_hex}", file=stream)
        if result.errno is not None:
            print(f"       errno             {result.errno} ({result.errno_name})", file=stream)
    print(file=stream)

    reply = outcome.reply
    print("Raw reply (the primary evidence, whatever the decode says)", file=stream)
    print(
        f"  length     {reply.length} bytes (exact {RESULT_LENGTH} required: {reply.exact_length})",
        file=stream,
    )
    print(f"  sha256     {reply.sha256}", file=stream)
    print(f"  hex        {reply.hex or '(empty)'}", file=stream)
    print(f"  complete   {reply.complete_answer}", file=stream)
    print(f"  note       {reply.note}", file=stream)
    print(file=stream)

    reading = outcome.reading
    print("Decode", file=stream)
    if reading is None:
        print(f"  not decoded: no exact {RESULT_LENGTH}-byte reply was read", file=stream)
    else:
        marker_mark = "ok  " if reading.marker_uint8 == 4 else "FAIL"
        print(
            f"  [{marker_mark}] marker byte 59    uint8 {reading.marker_uint8}, "
            f"int8 {reading.marker_int8} (accepted only when 4)",
            file=stream,
        )
        print(
            f"       denominator       {reading.denominator} "
            "(bytes 0:4, signed little-endian int32, the cvtsi2ss operand)",
            file=stream,
        )
        if reading.scale is None:
            print("       vendor scale      none: this reply yields no scale", file=stream)
        else:
            print(f"       vendor scale      {reading.scale!r}", file=stream)
            print(
                f"       float32 bits      0x{reading.scale_bits:08x}  "
                "= float32(1.0f / float32(denominator))",
                file=stream,
            )
        print(f"       outcome           {reading.outcome}", file=stream)
        print(f"       detail            {reading.detail}", file=stream)
        reference = reading.reference
        if reference is not None:
            print(
                f"       SDK fallback      {reference.fallback!r} "
                f"(0x{reference.fallback_bits:08x}); matches exactly: {reference.matches}",
                file=stream,
            )
            if reference.ratio is not None:
                print(f"       read / fallback   {reference.ratio!r}", file=stream)
            print(f"       reference note    {reference.note}", file=stream)
    print(f"  UNIT       {UNIT_DISCLAIMER}", file=stream)
    print(f"  accepted scale        {outcome.accepted_scale!r}", file=stream)
    print(file=stream)

    protocol = outcome.protocol_cleanup
    print("Protocol cleanup", file=stream)
    print(f"  attempted  {protocol.attempted}", file=stream)
    print(f"  ok         {protocol.ok}", file=stream)
    print(f"  note       {protocol.note}", file=stream)
    print(file=stream)

    cleanup = outcome.cleanup
    print("Driver cleanup (release and reconnect)", file=stream)
    print(f"  attempted  {cleanup.attempted}", file=stream)
    print(f"  restored   {cleanup.ok}", file=stream)
    print(f"  note       {cleanup.note}", file=stream)
    if cleanup.guidance is not None:
        print(f"  RECOVERY   {cleanup.guidance}", file=stream)
    print(file=stream)

    if outcome.read_duration_s is not None:
        print(f"Read duration: {outcome.read_duration_s * 1000:.3f} ms", file=stream)
    if outcome.total_duration_s is not None:
        print(f"Total duration: {outcome.total_duration_s * 1000:.3f} ms", file=stream)
    if outcome.errno is not None:
        print(f"Errno: {outcome.errno} ({outcome.errno_name})", file=stream)
    print(f"Scale outcome: {outcome.scale_outcome}", file=stream)
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)


def _render_rgb_exposure_extension(outcome: RgbExposureExtensionOutcome, stream: TextIO) -> None:
    """Human rendering of the fixed, read-only RGB extension plan/result."""
    print(f"scanner3d rgb-exposure-extension {__version__}", file=stream)
    print("Fixed transfer (the only expressible operation)", file=stream)
    request = RGB_EXPOSURE_EXTENSION_READ_TRANSFER.request
    print(
        f"  bmRequestType=0x{request.request_type:02x} bRequest=0x{request.request:02x} "
        f"wValue=0x{request.value:04x} wIndex=0x{request.index:04x} "
        f"wLength={request.length} timeout={request.timeout_ms} ms",
        file=stream,
    )
    print(
        f"  transfers at most {RGB_EXPOSURE_EXTENSION_MAX_TRANSFERS}; retries none; "
        "GET_CUR only (no SET or caller-controlled fields)",
        file=stream,
    )
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)
    print(f"Extension outcome: {outcome.extension_outcome}", file=stream)
    print(f"Exit: {outcome.exit_code}", file=stream)
    if outcome.reply.actual_length is not None or outcome.reply.raw_length:
        print(
            f"Reply: requested={outcome.reply.requested_length} actual="
            f"{outcome.reply.actual_length} retained={outcome.reply.raw_length} "
            f"sha256={outcome.reply.sha256}",
            file=stream,
        )
        print(f"  raw hex: {outcome.reply.raw_hex}", file=stream)
    if outcome.reading is None:
        print("Decode: not available until an exact 60-byte reply is received", file=stream)
    else:
        reading = outcome.reading
        print(f"Raw words (LE u32 at offsets 0,4,8,12): {list(reading.words)}", file=stream)
        mapping = reading.mapping
        print(
            f"SDK mapping: current={mapping.current} minimum={mapping.minimum} "
            f"maximum={mapping.maximum} step={mapping.step} (unit unknown)",
            file=stream,
        )
        print("word3: logged by SDK; not returned as step", file=stream)
        for warning in reading.warnings:
            print(f"WARNING {warning.code}: {warning.detail}", file=stream)
    print(f"Transfers recorded: {len(outcome.transfers)}", file=stream)
    for transfer in outcome.transfers:
        print(
            f"  {transfer.step}: {'ok' if transfer.ok else 'FAIL'} "
            f"transferred={transfer.transferred} {transfer.detail}",
            file=stream,
        )
    print(f"Cleanup: {outcome.cleanup.note} (ok={outcome.cleanup.ok})", file=stream)


def _cmd_rgb_exposure_extension(args: argparse.Namespace) -> int:
    """Read the fixed RGB extension state once, offline unless explicitly opted in."""
    if args.execute_rgb_exposure_extension_read and not args.serial:
        print(
            "--execute-rgb-exposure-extension-read requires an explicit --serial: "
            "this mode temporarily owns interface 0 and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]

    if not args.execute_rgb_exposure_extension_read:
        outcome = rgb_exposure_extension_dry_run(args.serial)
    else:
        backend = rgb_exposure_extension_backend_factory(args.sysfs_root, args.dev_root)
        try:
            outcome = backend.run(args.serial)
        except (RgbExposureExtensionNotAllowed, InterfaceOwnershipNotAllowed) as exc:
            print(f"refusing that transfer: {exc}", file=sys.stderr)
            return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_rgb_exposure_extension(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}",
            file=sys.stderr,
        )
    return outcome.exit_code


def _default_rgb_exposure_extension_backend(
    sysfs_root: Path, dev_root: Path
) -> UsbfsRgbExposureExtensionBackend:
    return UsbfsRgbExposureExtensionBackend(sysfs_root=sysfs_root, dev_root=dev_root)


rgb_exposure_extension_backend_factory: Callable[[Path, Path], UsbfsRgbExposureExtensionBackend] = (
    _default_rgb_exposure_extension_backend
)


def _render_rgb_exposure_length(outcome: RgbExposureLengthOutcome, stream: TextIO) -> None:
    """Render the fixed GET_LEN plan/result without assigning semantics."""
    print(f"scanner3d rgb-exposure-length {__version__}", file=stream)
    print("Fixed transfer (the only expressible operation)", file=stream)
    request = RGB_EXPOSURE_LENGTH_READ_TRANSFER.request
    print(
        f"  bmRequestType=0x{request.request_type:02x} bRequest=0x{request.request:02x} "
        f"wValue=0x{request.value:04x} wIndex=0x{request.index:04x} "
        f"wLength={request.length} timeout={request.timeout_ms} ms",
        file=stream,
    )
    print(
        f"  transfers at most {RGB_EXPOSURE_LENGTH_MAX_TRANSFERS}; retries none; "
        "GET_LEN only (no exposure or other setting change)",
        file=stream,
    )
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)
    print(f"Length outcome: {outcome.length_outcome}", file=stream)
    print(f"Exit: {outcome.exit_code}", file=stream)
    reply = outcome.reply
    print(
        f"Reply: requested={reply.requested_length} actual={reply.actual_length} "
        f"retained={reply.raw_length} sha256={reply.sha256}",
        file=stream,
    )
    print(
        f"  raw hex: {reply.raw_hex or '(empty)'}, decoded raw value: {reply.decoded_raw_value}",
        file=stream,
    )
    if outcome.reading is None:
        print("Decode: unavailable until an exact two-byte reply is received", file=stream)
    else:
        print(
            f"Decoded GET_LEN value: {outcome.reading.reported_control_length} "
            "(raw only; not support, exposure, units, success or failure)",
            file=stream,
        )
    print(
        "Limitation: GET_LEN reports only a raw control length; it is not exposure evidence",
        file=stream,
    )
    print(f"Transfers recorded: {len(outcome.transfers)}", file=stream)
    for transfer in outcome.transfers:
        print(
            f"  {transfer.step}: {'ok' if transfer.ok else 'FAIL'} "
            f"transferred={transfer.transferred} {transfer.detail}",
            file=stream,
        )
    print(f"Cleanup: {outcome.cleanup.note} (ok={outcome.cleanup.ok})", file=stream)
    if outcome.cleanup.guidance is not None:
        print(f"RECOVERY: {outcome.cleanup.guidance}", file=stream)


def _cmd_rgb_exposure_length(args: argparse.Namespace) -> int:
    """Read the fixed GET_LEN once, offline unless explicitly opted in."""
    if args.execute_rgb_exposure_length_read and not args.serial:
        print(
            "--execute-rgb-exposure-length-read requires an explicit --serial: "
            "this mode temporarily owns interface 0 and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]
    if (
        args.execute_rgb_exposure_length_read
        and args.serial != RGB_EXPOSURE_LENGTH_AUTHORIZED_SERIAL
    ):
        print(
            "refusing that transfer: this read is authorized for serial "
            f"{RGB_EXPOSURE_LENGTH_AUTHORIZED_SERIAL!r} only; refusing {args.serial!r}",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]
    if not args.execute_rgb_exposure_length_read:
        outcome = rgb_exposure_length_dry_run(args.serial)
    else:
        backend = rgb_exposure_length_backend_factory(args.sysfs_root, args.dev_root)
        try:
            outcome = backend.run(args.serial)
        except (RgbExposureLengthNotAllowed, InterfaceOwnershipNotAllowed) as exc:
            print(f"refusing that transfer: {exc}", file=sys.stderr)
            return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    payload = outcome.as_dict()
    if not args.json:
        _render_rgb_exposure_length(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}",
            file=sys.stderr,
        )
    return outcome.exit_code


def _default_rgb_exposure_length_backend(
    sysfs_root: Path, dev_root: Path
) -> UsbfsRgbExposureLengthBackend:
    return UsbfsRgbExposureLengthBackend(sysfs_root=sysfs_root, dev_root=dev_root)


rgb_exposure_length_backend_factory: Callable[[Path, Path], UsbfsRgbExposureLengthBackend] = (
    _default_rgb_exposure_length_backend
)


def _render_rgb_exposure_info(outcome: RgbExposureInfoOutcome, stream: TextIO) -> None:
    """Render the fixed GET_INFO plan/result with its syntactic bit view."""
    print(f"scanner3d rgb-exposure-info {__version__}", file=stream)
    print("Fixed transfer (the only expressible operation)", file=stream)
    request = RGB_EXPOSURE_INFO_READ_TRANSFER.request
    print(
        f"  bmRequestType=0x{request.request_type:02x} bRequest=0x{request.request:02x} "
        f"wValue=0x{request.value:04x} wIndex=0x{request.index:04x} "
        f"wLength={request.length} timeout={request.timeout_ms} ms",
        file=stream,
    )
    print(
        f"  transfers at most {RGB_EXPOSURE_INFO_MAX_TRANSFERS}; retries none; "
        "GET_INFO only (no setting or other request)",
        file=stream,
    )
    print(f"Status: {outcome.status} - {outcome.detail}", file=stream)
    print(f"Info outcome: {outcome.info_outcome}", file=stream)
    print(f"Exit: {outcome.exit_code}", file=stream)
    reply = outcome.reply
    print(
        f"Reply: requested={reply.requested_length} actual={reply.actual_length} "
        f"retained={reply.raw_length} sha256={reply.sha256}",
        file=stream,
    )
    print(f"  raw hex: {reply.raw_hex or '(empty)'}, raw_info: {reply.raw_info}", file=stream)
    if outcome.reading is None:
        print("Decode: unavailable until an exact one-byte reply is received", file=stream)
    else:
        print("Bit view (syntactic Linux-UAPI interpretation only):", file=stream)
        for name, value in outcome.reading.bit_view.items():
            print(f"  {name}: {value}", file=stream)
    print(
        "Limitation: these bits do not prove selector advertisement, exposure semantics, "
        "SET acceptance, units or frame behavior",
        file=stream,
    )
    print(f"Transfers recorded: {len(outcome.transfers)}", file=stream)
    for transfer in outcome.transfers:
        print(
            f"  {transfer.step}: {'ok' if transfer.ok else 'FAIL'} "
            f"transferred={transfer.transferred} {transfer.detail}",
            file=stream,
        )
    print(f"Cleanup: {outcome.cleanup.note} (ok={outcome.cleanup.ok})", file=stream)
    if outcome.cleanup.guidance is not None:
        print(f"RECOVERY: {outcome.cleanup.guidance}", file=stream)


def _cmd_rgb_exposure_info(args: argparse.Namespace) -> int:
    """Read the fixed GET_INFO once, offline unless explicitly opted in."""
    if args.execute_rgb_exposure_info_read and not args.serial:
        print(
            "--execute-rgb-exposure-info-read requires an explicit --serial: "
            "this mode temporarily owns interface 0 and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]
    if args.execute_rgb_exposure_info_read and args.serial != RGB_EXPOSURE_INFO_AUTHORIZED_SERIAL:
        print(
            "refusing that transfer: this read is authorized for serial "
            f"{RGB_EXPOSURE_INFO_AUTHORIZED_SERIAL!r} only; refusing {args.serial!r}",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]
    if not args.execute_rgb_exposure_info_read:
        outcome = rgb_exposure_info_dry_run(args.serial)
    else:
        backend = rgb_exposure_info_backend_factory(args.sysfs_root, args.dev_root)
        try:
            outcome = backend.run(args.serial)
        except (RgbExposureInfoNotAllowed, InterfaceOwnershipNotAllowed) as exc:
            print(f"refusing that transfer: {exc}", file=sys.stderr)
            return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    payload = outcome.as_dict()
    if not args.json:
        _render_rgb_exposure_info(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}",
            file=sys.stderr,
        )
    return outcome.exit_code


def _default_rgb_exposure_info_backend(
    sysfs_root: Path, dev_root: Path
) -> UsbfsRgbExposureInfoBackend:
    return UsbfsRgbExposureInfoBackend(sysfs_root=sysfs_root, dev_root=dev_root)


rgb_exposure_info_backend_factory: Callable[[Path, Path], UsbfsRgbExposureInfoBackend] = (
    _default_rgb_exposure_info_backend
)


def _render_capture_node(target: NodeSnapshot, stream: TextIO) -> None:
    """The resolved capture node, and how it was resolved rather than guessed."""
    print(f"Target {target.serial} at {target.usb_path}", file=stream)
    print(f"  node       {target.node_path} ({target.node_name})", file=stream)
    print(
        f"  resolved   role {target.role!r} on interface {target.interface_number} "
        f"({target.interface_string!r}), V4L2 index {target.v4l_index}",
        file=stream,
    )
    print(f"  v4l name   {target.v4l_name!r}", file=stream)
    print(
        f"  rdev       {target.rdev_major}:{target.rdev_minor} "
        f"(inode {target.inode}, mode {target.mode})",
        file=stream,
    )
    print(f"  driver     {target.interface_driver or 'none'} (kept bound throughout)", file=stream)


def _render_illumination(illumination: IlluminationShutdownOutcome, stream: TextIO) -> None:
    """The off-command block, worded so it cannot be read as a safety outcome.

    Three deliberate choices, all of them corrections of output that shipped
    reading ``Blue-light shutdown ... status=complete``: the header names a
    *command* and a *write*, never a shutdown; the flags are labelled for what
    they measure (``command_accepted`` is about bytes, ``device_restored`` is
    about the kernel driver); and the emitter line sits immediately under the
    status, because that pair is what a hurried reader takes away.
    """
    print("Blue-light off command (one fixed write; NOT an optical result)", file=stream)
    print(
        f"  required={illumination.required} attempted={illumination.attempted} "
        f"command_accepted={illumination.accepted} "
        f"device_restored={illumination.device_restored} "
        f"finalizer_ok={illumination.succeeded}",
        file=stream,
    )
    print(f"  status={illumination.status} - {illumination.detail}", file=stream)
    print(f"  {EMITTER_STATE_LINE}", file=stream)
    if illumination.guidance is not None:
        # A discharged finalizer still carries the standing warning, so the
        # label has to distinguish "there is nothing to repair, and you still
        # may not conclude darkness" from "something needs repairing".
        label = "WARNING" if illumination.succeeded else "RECOVERY"
        print(f"  {label:<10} {illumination.guidance}", file=stream)


def _print_illumination_summary(illumination: IlluminationShutdownOutcome) -> None:
    """The same content, unindented, for the paired and series renderers."""
    print(
        "Blue-light off command (transfer only, NOT an optical result): "
        f"required={illumination.required} attempted={illumination.attempted} "
        f"command_accepted={illumination.accepted} "
        f"device_restored={illumination.device_restored} "
        f"finalizer_ok={illumination.succeeded} status={illumination.status}"
    )
    print(f"Emitter: {EMITTER_STATE_LINE}")
    if illumination.guidance is not None:
        label = "Blue-light warning" if illumination.succeeded else "Blue-light recovery"
        print(f"{label}: {illumination.guidance}")


def _warn_illumination(illumination: IlluminationShutdownOutcome) -> None:
    """The stderr side: warn on every run that streamed depth, success included.

    An accepted transfer is not a reason to stop warning, because this command
    does not darken this unit's emitter; the notice is therefore unconditional
    once depth actually streamed and only gains recovery wording when the
    finalizer did not discharge or the device was left unrestored.
    """
    if not illumination.required:
        return
    if not illumination.succeeded:
        print(
            "blue-light off command was not carried through, or the USB interface was "
            "not fully restored; do not claim the light is off",
            file=sys.stderr,
        )
    elif not illumination.accepted:
        print(
            "blue-light off command was not accepted by the device; do not claim the light is off",
            file=sys.stderr,
        )
    if illumination.guidance:
        print(illumination.guidance, file=sys.stderr)


def _render_frame(outcome: CaptureOutcome, stream: TextIO) -> None:
    """Human rendering of one bounded V4L2/MMAP capture attempt.

    One renderer for every profile, for the same reason there is one engine:
    the plan, the bounds and the disclaimer all come off
    :attr:`CaptureOutcome.profile`, so a second capture command cannot quietly
    print a different set of promises about the same lifecycle.
    """
    profile = outcome.profile
    print(f"scanner3d {profile.name} {__version__}", file=stream)
    print(file=stream)

    print("Plan (fixed at import; no flag widens any of it)", file=stream)
    print(
        f"  role/kind         {profile.role} {profile.node_kind} node, resolved from sysfs",
        file=stream,
    )
    print(f"  mode              {profile.mode_text}", file=stream)
    print(
        f"  descriptor rate   {profile.descriptor_frame_rate_hz} fps default "
        "(descriptor value; no S_PARM was issued and no interval was timed)",
        file=stream,
    )
    print(f"  complete frame    {profile.completeness_text}", file=stream)
    print(
        f"  buffers           request {profile.requested_buffers} MMAP, accept "
        f"{profile.min_accepted_buffers}-{profile.requested_buffers}",
        file=stream,
    )
    print(
        f"  mapping ceilings  {profile.max_buffer_bytes} B per buffer, "
        f"{profile.max_total_mapped_bytes} B total",
        file=stream,
    )
    print(
        f"  wait              one poll of at most {profile.capture_deadline_s}s; no restart, "
        "no retry, at most one DQBUF",
        file=stream,
    )
    print(f"  artifact ceiling  {profile.max_raw_artifact_bytes} B", file=stream)
    print(
        f"  driver            {EXPECTED_INTERFACE_DRIVER} stays bound; no usbfs, no HID",
        file=stream,
    )
    print("  ioctls            " + ", ".join(ALLOWED_IOCTLS), file=stream)
    print(file=stream)

    if outcome.target is None:
        print("Target: none resolved", file=stream)
    else:
        _render_capture_node(outcome.target, stream)
    print(file=stream)

    if outcome.capability is not None:
        cap = outcome.capability
        print("Capability (VIDIOC_QUERYCAP)", file=stream)
        print(f"  driver     {cap.driver!r} version {cap.version_text}", file=stream)
        print(f"  card       {cap.card!r}", file=stream)
        print(f"  bus        {cap.bus_info!r}", file=stream)
        print(f"  effective  0x{cap.effective_capabilities:08x}", file=stream)
        print(
            f"  named      {', '.join(cap.device_capability_names or cap.capability_names)}",
            file=stream,
        )
        print(file=stream)

    for label, fmt in (
        ("Initial format (VIDIOC_G_FMT)", outcome.initial_format),
        ("Negotiated format (VIDIOC_S_FMT)", outcome.negotiated_format),
    ):
        if fmt is None:
            continue
        print(label, file=stream)
        print(
            f"  {fmt.fourcc!r} {fmt.width}x{fmt.height} field {fmt.field_name}",
            file=stream,
        )
        if profile.compressed:
            layout = "(a compressed bitstream; bytesperline carries no row stride)"
        else:
            layout = "(rows padded)" if fmt.padded else "(rows tightly packed)"
        print(
            f"  bytesperline {fmt.bytesperline} sizeimage {fmt.sizeimage} " + layout,
            file=stream,
        )
        print(file=stream)

    if outcome.buffers is not None:
        print(
            f"Buffers: {outcome.buffers.count} MMAP allocated of "
            f"{profile.requested_buffers} requested",
            file=stream,
        )
        for mapping in outcome.mappings:
            print(
                f"  index {mapping['index']} offset {mapping['offset']} "
                f"mapped {mapping['mapped_length']} B",
                file=stream,
            )
        print(file=stream)

    if outcome.poll is not None:
        poll = outcome.poll
        verdict = "timed out" if poll.timed_out else ", ".join(poll.event_names)
        print(
            f"Poll: waited {poll.waited_s:.3f}s of a {poll.deadline_s}s deadline "
            f"in {poll.as_dict()['calls']} call -> {verdict}",
            file=stream,
        )
        print(file=stream)

    if outcome.dequeued is not None:
        buf = outcome.dequeued
        print("Dequeued buffer (VIDIOC_DQBUF, once)", file=stream)
        print(
            f"  index      {buf.index} sequence {buf.sequence} field {buf.field_name}", file=stream
        )
        print(f"  bytesused  {buf.bytesused} of {buf.length} B mapped", file=stream)
        print(f"  flags      0x{buf.flags:08x} {', '.join(buf.flag_names)}", file=stream)
        print(
            f"  timestamp  {buf.timestamp_sec}.{buf.timestamp_usec:06d} "
            f"(type {buf.timestamp_type}, source {buf.timestamp_source})",
            file=stream,
        )
        print(file=stream)

    _render_frame_evidence(outcome, stream)

    print("Steps", file=stream)
    if not outcome.steps:
        print("  none attempted", file=stream)
    for step in outcome.steps:
        mark = "ok  " if step.ok else "FAIL"
        timing = "" if step.duration_s is None else f" [{step.duration_s * 1000:.3f} ms]"
        errno = "" if step.errno is None else f" ({step.errno_name})"
        print(f"  [{mark}] {step.step!s:<16} {step.detail}{errno}{timing}", file=stream)
    print(file=stream)

    artifacts = outcome.artifacts
    print(f"Artifacts (directory {artifacts.directory})", file=stream)
    if not artifacts.files:
        print(f"  {artifacts.note}", file=stream)
    for artifact in artifacts.files:
        mark = "ok  " if artifact.ok else "FAIL"
        where = artifact.path or "(no separate file)"
        print(f"  [{mark}] {artifact.kind:<7} {where}", file=stream)
        print(f"          {artifact.byte_count} B sha256 {artifact.sha256 or 'n/a'}", file=stream)
        print(f"          {artifact.detail}", file=stream)
    print(file=stream)

    cleanup = outcome.cleanup
    print(f"Cleanup: {'ok' if cleanup.ok else 'INCOMPLETE'} - {cleanup.note}", file=stream)
    for step in cleanup.steps:
        mark = "ok  " if step.ok else "FAIL"
        print(f"  [{mark}] {step.step!s:<16} {step.detail}", file=stream)
    if cleanup.guidance is not None:
        print(f"  recovery: {cleanup.guidance}", file=stream)
    print(file=stream)

    _render_illumination(outcome.illumination_shutdown, stream)
    print(file=stream)

    print(f"Result: {outcome.status} - {outcome.detail}", file=stream)
    if outcome.total_duration_s is not None:
        print(f"  total {outcome.total_duration_s * 1000:.3f} ms", file=stream)
    print(f"  {profile.disclaimer}", file=stream)


def _render_frame_evidence(outcome: CaptureOutcome, stream: TextIO) -> None:
    """Whatever the profile learned about the payload beyond the shared bounds.

    For the MJPEG profile that is the structural JPEG report: markers found,
    the frame header's own declared size, and the counts that show the scan was
    walked rather than guessed at. Nothing here decoded a pixel.
    """
    evidence = outcome.frame_evidence
    if evidence is None:
        return
    jpeg = evidence.get("jpeg")
    if not isinstance(jpeg, dict):  # pragma: no cover - only the MJPEG profile sets this
        return
    print("JPEG structure (markers only; no pixel was decoded)", file=stream)
    print(f"  status     {jpeg.get('status')} - {jpeg.get('detail')}", file=stream)
    print(
        f"  bounds     SOI {jpeg.get('has_soi')}, EOI {jpeg.get('has_eoi')}, "
        f"terminal EOI {jpeg.get('eoi_terminal')}, {jpeg.get('trailing_bytes')} trailing B",
        file=stream,
    )
    frame = jpeg.get("frame")
    if isinstance(frame, dict):
        print(
            f"  frame      {frame.get('marker_name')} {frame.get('width')}x"
            f"{frame.get('height')}, {frame.get('components')} component(s), "
            f"{frame.get('precision')}-bit, progressive {frame.get('progressive')}",
            file=stream,
        )
    else:
        print("  frame      no supported SOF marker was found", file=stream)
    print(
        f"  expected   {evidence.get('expected_width')}x{evidence.get('expected_height')} "
        f"-> dimensions match: {evidence.get('dimensions_match')}",
        file=stream,
    )
    print(
        f"  scan       {jpeg.get('scan_count')} SOS, "
        f"{jpeg.get('restart_marker_count')} restart marker(s), "
        f"{jpeg.get('stuffed_byte_count')} stuffed ff00 byte(s)",
        file=stream,
    )
    segments = jpeg.get("segments")
    if isinstance(segments, list):
        names = ", ".join(str(seg.get("name")) for seg in segments if isinstance(seg, dict))
        print(f"  segments   {names}", file=stream)
    print(file=stream)


def _emit(payload: dict[str, object], args: argparse.Namespace) -> None:
    """Write the result as JSON to stdout and/or --json-out."""
    if args.json:
        json.dump(payload, sys.stdout, indent=2, sort_keys=False)
        sys.stdout.write("\n")
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


def _cmd_firmware_version(args: argparse.Namespace) -> int:
    """Read the firmware/algorithm version string. Offline unless --execute."""
    if args.detach_uvcvideo_from_interface_0:
        return _run_ownership(args)
    backend = UsbfsControlBackend(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    try:
        outcome = backend.read(args.serial) if args.execute else backend.preflight(args.serial)
    except ControlRequestNotAllowed as exc:
        print(f"refusing to send that request: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_control(outcome, sys.stdout)
    _emit(payload, args)
    return outcome.exit_code


def _run_ownership(args: argparse.Namespace) -> int:
    """The opt-in path: temporarily take interface 0 from ``uvcvideo``.

    Refuses without an explicit ``--serial``: this mutates kernel driver
    binding, so the target may not be inferred from "whatever is plugged in".
    """
    if not args.serial:
        print(
            "--detach-uvcvideo-from-interface-0 requires an explicit --serial: "
            "this mode detaches a kernel driver and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]

    backend = UsbfsOwnershipBackend(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    try:
        outcome = backend.run(args.serial) if args.execute else backend.preflight(args.serial)
    except (ControlRequestNotAllowed, InterfaceOwnershipNotAllowed) as exc:
        print(f"refusing that usbfs operation: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_ownership(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}", file=sys.stderr
        )
    return outcome.exit_code


def _cmd_inited_sequence(args: argparse.Namespace) -> int:
    """Reproduce the observed /tmp/inited exchange. Offline unless opted in.

    Refuses to write without an explicit ``--serial``: this is the only command
    that sends bytes *to* the scanner, so the target may not be inferred from
    "whatever is plugged in".
    """
    if args.execute_write_sequence and not args.serial:
        print(
            "--execute-write-sequence requires an explicit --serial: this mode writes to "
            "the scanner and detaches a kernel driver, and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]

    backend = UsbfsInitSequenceBackend(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    try:
        outcome = (
            backend.run(args.serial)
            if args.execute_write_sequence
            else backend.preflight(args.serial)
        )
    except (InitSequenceNotAllowed, InterfaceOwnershipNotAllowed) as exc:
        print(f"refusing that transfer: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_init_sequence(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.protocol_cleanup.ok and outcome.protocol_cleanup.guidance is not None:
        print(
            f"the clearing write did not complete: {outcome.protocol_cleanup.guidance}",
            file=sys.stderr,
        )
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}", file=sys.stderr
        )
    return outcome.exit_code


def _cmd_depth_intrinsics(args: argparse.Namespace) -> int:
    """Read the factory depth intrinsics key once. Offline unless opted in.

    Refuses to act without an explicit ``--serial``, and the operation itself
    refuses any serial but the one the owner authorized: this mode writes a key
    to the scanner, and the target may not be inferred from "whatever is
    plugged in".
    """
    if args.execute_calibration_read and not args.serial:
        print(
            "--execute-calibration-read requires an explicit --serial: this mode writes to "
            "the scanner and detaches a kernel driver, and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]

    backend = UsbfsIntrinsicsBackend(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    try:
        outcome = (
            backend.run(args.serial)
            if args.execute_calibration_read
            else backend.preflight(args.serial)
        )
    except (IntrinsicsReadNotAllowed, InterfaceOwnershipNotAllowed) as exc:
        print(f"refusing that transfer: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_intrinsics(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.protocol_cleanup.ok and outcome.protocol_cleanup.guidance is not None:
        print(
            f"the clearing write did not complete: {outcome.protocol_cleanup.guidance}",
            file=sys.stderr,
        )
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}", file=sys.stderr
        )
    return outcome.exit_code


def _cmd_depth_scale(args: argparse.Namespace) -> int:
    """Read the vendor depth-scale property once. Offline unless opted in.

    Refuses to act without an explicit ``--serial``, and the operation itself
    refuses any serial but the one the owner authorized: this mode writes a
    property id to the scanner, and the target may not be inferred from
    "whatever is plugged in".
    """
    if args.execute_depth_scale_read and not args.serial:
        print(
            "--execute-depth-scale-read requires an explicit --serial: this mode writes to "
            "the scanner and detaches a kernel driver, and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]

    backend = UsbfsDepthScaleBackend(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    try:
        outcome = (
            backend.run(args.serial)
            if args.execute_depth_scale_read
            else backend.preflight(args.serial)
        )
    except (DepthScaleReadNotAllowed, InterfaceOwnershipNotAllowed) as exc:
        print(f"refusing that transfer: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_depth_scale(outcome, sys.stdout)
    _emit(payload, args)
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully restore the device: {outcome.cleanup.guidance}", file=sys.stderr
        )
    return outcome.exit_code


def _run_frame_capture(
    args: argparse.Namespace,
    profile: CaptureProfile,
    backend_factory: Callable[..., V4l2FrameBackend],
    execute: bool,
) -> int:
    """Run one fixed capture, dry unless the command's own execute flag is set.

    Shared by every capture command for the same reason the engine is: the
    refusal to guess a target, the ordering of stdout and JSON, and the two
    stderr warnings that outrank a frame are policy, and having one copy of
    them means a new profile cannot arrive with a weaker version.
    """
    if execute and not args.serial:
        print(
            f"{profile.execute_flag} requires an explicit --serial: this mode starts "
            "a capture stream on the scanner and will not guess its target",
            file=sys.stderr,
        )
        return OWNERSHIP_EXIT_CODES[OwnershipStatus.REFUSED]

    # A configured captures directory replaces the profile's own fallback, and
    # is itself replaced by an explicit --output-dir: the more specific answer
    # always wins, and neither ever reaches the hardware.
    #
    # An execution allocates a fresh directory FIRST, before the device is
    # opened. These profiles write fixed artifact names exclusively, so a
    # second capture into the same directory would reach preservation and fail
    # on a name that already exists - having already spent the capture. A
    # refusal here costs nothing; a refusal there costs the frame.
    if args.output_dir is not None:
        output_dir = args.output_dir
    elif execute:
        try:
            allocated = allocate_capture_dir(profile.name)
        except CaptureDirUnavailable as exc:
            print(f"no capture was started: {exc}", file=sys.stderr)
            return EXIT_CODES[exc.status]
        if allocated is not None and not args.json:
            # Said out loud only when nobody typed it: evidence that landed
            # somewhere the caller never named must not be findable only by
            # guessing at the naming scheme.
            print(f"writing this capture to {allocated}", file=sys.stderr, flush=True)
        output_dir = allocated if allocated is not None else profile.default_output_dir
    else:
        # A dry run writes nothing, so it allocates nothing and reports the
        # namespace the real capture would allocate inside.
        output_dir = captures_dir_for(profile.name, profile.default_output_dir)

    backend = backend_factory(sysfs_root=args.sysfs_root, dev_root=args.dev_root)
    try:
        outcome = (
            backend.run(args.serial, output_dir)
            if execute
            else backend.preflight(args.serial or DEPTH_FRAME_AUTHORIZED_SERIAL, output_dir)
        )
    except V4l2CaptureNotAllowed as exc:
        print(f"refusing that capture: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload = outcome.as_dict()
    if not args.json:
        _render_frame(outcome, sys.stdout)
        # Keep the final-state result prominent even if a profile-specific
        # renderer is substituted by an injected CLI test seam.
        _print_illumination_summary(outcome.illumination_shutdown)
    _emit(payload, args)
    if not outcome.cleanup.ok and outcome.cleanup.guidance is not None:
        print(
            f"cleanup did not fully release the device: {outcome.cleanup.guidance}",
            file=sys.stderr,
        )
    if not outcome.artifacts.ok:
        print(
            f"the frame was not fully preserved: {outcome.artifacts.note}",
            file=sys.stderr,
        )
    _warn_illumination(outcome.illumination_shutdown)
    exit_code = outcome.exit_code
    session_dir = getattr(args, "session_dir", None)
    if execute and session_dir is not None:
        problem = _record_capture_in_session(session_dir, profile, outcome)
        if problem is not None:
            print(f"session recording did not complete: {problem}", file=sys.stderr)
            if exit_code == 0:
                exit_code = EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    return exit_code


def _open_or_create_session(
    session_dir: Path, *, software_version: str, device: DeviceIdentity | None
) -> SessionStore:
    """Create the session at ``session_dir`` if it is new, else continue it.

    A directory that already holds a manifest is the same session resuming -
    :meth:`SessionStore.open` honestly relabels one an earlier process left
    ``running`` rather than silently promoting it. A directory with no
    manifest is a brand new session, created exclusively so this can never
    adopt a directory some unrelated writer already populated.
    """
    if (session_dir / MANIFEST_NAME).is_file():
        return SessionStore.open(session_dir)
    return SessionStore.create(
        session_dir.parent,
        session_dir.name,
        software_version=software_version,
        device=device,
    )


def _record_capture_stage(
    store: SessionStore, stage: str, outcome: CaptureOutcome, *, parameters: dict[str, object]
) -> str | None:
    """Record one capture attempt as a session stage.

    Returns ``None`` once the stage is recorded as a verified success, or a
    problem description otherwise. Nothing here is inferred from
    ``outcome.succeeded`` alone: the stage is only marked complete after its
    raw bytes have been written through the atomic artifact store and
    re-hashed back off disk, so a stage this function marks complete is
    complete because the store proved it, not because no exception was
    raised.
    """
    store.start()
    store.begin_stage(stage, parameters=parameters)
    # Every profile's preserver appends the verbatim dequeued bytes as the
    # first file - "raw" for depth, the only file ("mjpeg") for RGB - so the
    # first entry is always that one, regardless of a profile-specific kind
    # name or of a second, derived file (depth's tightly packed copy) after it.
    raw_file = outcome.artifacts.files[0] if outcome.artifacts.files else None
    if not outcome.succeeded:
        # A capture that did not succeed is not a session-recording problem -
        # it is faithfully recorded as a failed stage, and the caller already
        # surfaces the capture failure itself through the outcome's own exit
        # code and rendering. Surfacing it a second time here as a "problem"
        # would misreport working recording machinery as broken.
        store.finish_stage(
            stage, StageState.FAILED, error=outcome.detail or "the capture did not succeed"
        )
        return None
    if raw_file is None or not raw_file.ok or raw_file.path is None:
        # This is the one truly unexpected case: the capture reported success
        # yet left no verified raw artifact to record. That is an internal
        # inconsistency worth surfacing, not an ordinary capture failure.
        error = "the capture reported success but left no verified raw artifact to record"
        store.finish_stage(stage, StageState.FAILED, error=error)
        return error
    try:
        payload = Path(raw_file.path).read_bytes()
    except OSError as exc:
        error = f"cannot read back the raw artifact at {raw_file.path}: {exc}"
        store.finish_stage(stage, StageState.FAILED, error=error)
        return error
    if (
        len(payload) != raw_file.byte_count
        or hashlib.sha256(payload).hexdigest() != raw_file.sha256
    ):
        error = f"the raw artifact at {raw_file.path} no longer matches what was captured"
        store.finish_stage(stage, StageState.FAILED, error=error)
        return error
    artifact_name = f"{stage}-{raw_file.sha256[:16]}{Path(raw_file.path).suffix}"
    try:
        artifact = store.write_artifact(stage, f"raw/{artifact_name}", payload, kind=f"raw_{stage}")
    except (SessionError, OSError) as exc:
        error = f"cannot record the artifact into the session: {exc}"
        store.finish_stage(stage, StageState.FAILED, error=error)
        return error
    problems = store.verify_artifacts()
    if artifact.path in problems:
        error = f"artifact verification failed right after recording: {problems[artifact.path]}"
        store.finish_stage(stage, StageState.FAILED, error=error)
        return error
    store.finish_stage(
        stage, StageState.COMPLETE, counters={"delivered": 1, "bytes": artifact.bytes}
    )
    return None


def _record_capture_in_session(
    session_dir: Path, profile: CaptureProfile, outcome: CaptureOutcome
) -> str | None:
    """Create-or-open the session at ``session_dir`` and record this capture.

    Returns ``None`` on a verified success, or a problem description the
    caller should surface. Failure here - a terminal session, a filesystem
    error, a corrupt manifest - never raises past this function: it is
    additional evidence-keeping around a capture that has already happened,
    and a broken session must be reported, not let crash the command that
    just captured a real frame.
    """
    target = outcome.target
    device = (
        DeviceIdentity(
            vendor_id=EXPECTED_VENDOR_ID,
            product_id=EXPECTED_PRODUCT_ID,
            serial=target.serial,
            usb_path=target.usb_path,
            bus_number=target.bus_number,
            device_number=target.device_number,
        )
        if target is not None
        else None
    )
    try:
        store = _open_or_create_session(
            session_dir, software_version=f"scanner3d-{__version__}", device=device
        )
        stage = profile.name.replace("-", "_")
        return _record_capture_stage(
            store,
            stage,
            outcome,
            parameters={
                "mode": profile.mode_label,
                "width": profile.width,
                "height": profile.height,
            },
        )
    except (SessionError, OSError) as exc:
        return f"cannot use session at {session_dir}: {exc}"


def _default_illumination_backend(
    sysfs_root: Path, dev_root: Path
) -> UsbfsIlluminationShutdownBackend:
    return UsbfsIlluminationShutdownBackend(sysfs_root=sysfs_root, dev_root=dev_root)


illumination_backend_factory: Callable[[Path, Path], UsbfsIlluminationShutdownBackend] = (
    _default_illumination_backend
)


def _depth_frame_backend_factory(**kwargs: Path) -> V4l2FrameBackend:
    """Construct depth with the mandatory post-STREAMON finalizer seam."""
    return V4l2DepthFrameBackend(
        **cast(Any, kwargs),
        illumination_backend_factory=illumination_backend_factory,
    )


def _cmd_depth_frame(args: argparse.Namespace) -> int:
    """Attempt one bounded V4L2 depth frame. Offline unless opted in.

    Refuses to act without an explicit ``--serial``, and the backend itself
    refuses any serial but the one the owner authorized: this mode starts a
    stream on the scanner, and the target may not be inferred from "whatever is
    plugged in".
    """
    # ``V4l2DepthFrameBackend`` is resolved from this module's globals at call
    # time, which is what lets a test substitute an injected-syscall factory.
    return _run_frame_capture(
        args,
        DEPTH_PROFILE,
        _depth_frame_backend_factory,
        args.execute_depth_frame_capture,
    )


def _cmd_rgb_frame(args: argparse.Namespace) -> int:
    """Attempt one bounded V4L2 RGB frame. Offline unless opted in.

    The same refusals as the depth command, for the same reasons, through the
    same engine - only the profile differs.
    """
    return _run_frame_capture(
        args, RGB_PROFILE, V4l2RgbFrameBackend, args.execute_rgb_frame_capture
    )


def _cmd_rgb_controls(args: argparse.Namespace) -> int:
    """Inventory fixed standard RGB controls, offline unless explicitly opted in."""
    backend = rgb_controls_backend_factory(args.sysfs_root, args.dev_root)
    outcome = (
        backend.run(args.serial or "") if args.read_rgb_controls else backend.dry_run(args.serial)
    )
    payload = outcome.as_dict()
    if args.json:
        json.dump(payload, sys.stdout, indent=2)
        sys.stdout.write("\n")
    else:
        sys.stdout.write(render_rgb_controls_human(outcome))
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return outcome.exit_code


def _default_rgb_controls_backend(sysfs_root: Path, dev_root: Path) -> V4l2RgbControlBackend:
    return V4l2RgbControlBackend(sysfs_root=sysfs_root, dev_root=dev_root)


rgb_controls_backend_factory: Callable[[Path, Path], V4l2RgbControlBackend] = (
    _default_rgb_controls_backend
)


def _default_paired_backend(output_dir: Path) -> paired_capture.StreamBackend:
    return paired_capture.PairedV4l2Backend(output_dir=output_dir)


# A narrow factory seam lets offline CLI tests inject the already-synthetic
# backend without constructing or reaching the host default backend.
paired_backend_factory: Callable[[Path], paired_capture.StreamBackend] = _default_paired_backend
paired_termination_shield = defer_termination


def _paired_output_dir(args: argparse.Namespace, command: str) -> Path | None:
    """Where an opted-in paired run will write, or None if it must refuse.

    A configured captures directory stands in for ``--output-dir`` here, and
    nowhere else does it soften a refusal: a directory that was deliberately
    recorded is as explicit as one typed, and with neither this still refuses
    to run with nowhere to put what it captures.

    Called only on the path that is about to construct a real backend, so a dry
    run and a run refused for its serial allocate nothing. Raises
    :class:`CaptureDirUnavailable` - before the backend exists and long before
    anything is opened - rather than capture into a directory it cannot own.
    """
    if args.output_dir is not None:
        return cast(Path, args.output_dir)
    allocated = allocate_capture_dir(command)
    if allocated is not None and not args.json:
        print(f"writing this capture to {allocated}", file=sys.stderr, flush=True)
    return allocated


def _cmd_paired_capture(args: argparse.Namespace) -> int:
    """Run the fixed paired backend only after the exact opt-in."""
    if args.start_depth_first_rgb_second:
        output_dir = (
            _paired_output_dir(args, PAIRED_CAPTURE_SUBDIR)
            if args.serial == paired_capture.AUTHORIZED_SERIAL
            else None
        )
        if args.serial != paired_capture.AUTHORIZED_SERIAL:
            runner = paired_capture.PairedCapture(
                None, termination_shield=paired_termination_shield
            )
            outcome = runner.run(args.serial or "", opt_in=paired_capture.EXECUTE_OPT_IN)
        elif output_dir is None:
            outcome = paired_capture.PairedOutcome(
                paired_capture.PairedStatus.REFUSED,
                "required local --output-dir is missing",
                plan=paired_capture.PairedPlan(),
            )
        else:
            backend = paired_backend_factory(output_dir)
            runner = paired_capture.PairedCapture(
                backend, termination_shield=paired_termination_shield
            )
            outcome = runner.run(args.serial, opt_in=paired_capture.EXECUTE_OPT_IN)
    else:
        runner = paired_capture.PairedCapture(None, termination_shield=paired_termination_shield)
        outcome = runner.dry_run()
    payload = outcome.as_dict()
    if args.json:
        json.dump(payload, sys.stdout, indent=2)
        sys.stdout.write("\n")
    else:
        print("scanner3d paired-capture (depth first, RGB second)")
        print(f"Status: {outcome.status} - {outcome.detail}")
        print(f"Exit: {outcome.exit_code}")
        print("Roles: depth Y16 640x400; rgb MJPG 1280x800")
        print("Ordering: resolve both -> depth STREAMON -> 1.0 s -> RGB STREAMON -> one wait each")
        print("Cleanup: RGB reverse teardown, then depth reverse teardown")
        print(
            f"Execution requires serial {paired_capture.AUTHORIZED_SERIAL} and "
            f"{paired_capture.EXECUTE_OPT_IN}"
        )
        for role, result in (("depth", outcome.depth_result), ("rgb", outcome.rgb_result)):
            if result is None:
                print(f"{role}: not attempted")
                continue
            print(
                f"{role}: {result.status} bytes={result.frame_bytes} "
                f"stream_duration={result.stream_duration_s} "
                f"total_duration={result.total_duration_s}"
            )
            if result.dequeued is not None:
                print(
                    f"  sequence={result.dequeued.sequence} "
                    f"timestamp_ns={result.dequeued.timestamp_ns}"
                )
            print(f"  artifact: {result.artifacts.note}")
            print(f"  cleanup: {result.cleanup.note}")
            if result.cleanup.guidance:
                print(f"  recovery: {result.cleanup.guidance}")
        timing = cast(dict[str, object], outcome.as_dict()["timing"])
        print(
            f"Timing: depth={timing['depth_timestamp_ns']} "
            f"rgb={timing['rgb_timestamp_ns']} "
            f"sequences={timing['depth_sequence']}/{timing['rgb_sequence']} "
            f"skew={timing['observed_skew_ns']} ns; "
            "hardware synchronization not established"
        )
        if outcome.cleanup.deferred_signals:
            print(f"Cleanup deferred signals: {list(outcome.cleanup.deferred_signals)}")
        if outcome.cleanup.actions:
            print(f"Cleanup actions: {list(outcome.cleanup.actions)}")
        if outcome.cleanup.errors:
            print(f"Cleanup errors: {list(outcome.cleanup.errors)}")
        if outcome.cleanup.guidance:
            print(f"Cleanup recovery: {outcome.cleanup.guidance}")
        illumination = outcome.illumination_shutdown
        _print_illumination_summary(illumination)
        if not outcome.succeeded:
            # Name the actual reason. The old wording blamed blue-light
            # finalization for every failed run in which the finalizer was
            # merely required, including runs it had nothing to do with.
            print(
                "Overall result: FAILED "
                + (
                    "(blue-light off command was not discharged or the device was not restored)"
                    if illumination.required and not illumination.succeeded
                    else "(see the status above)"
                )
            )
    _warn_illumination(outcome.illumination_shutdown)
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return outcome.exit_code


def _cmd_paired_rgb_series(args: argparse.Namespace) -> int:
    """Run the fixed depth-first paired RGB-series diagnostic."""
    telemetry_requested = bool(args.read_rgb_controls_during_series)
    if args.start_depth_first_rgb_series:
        output_dir = (
            _paired_output_dir(args, PAIRED_SERIES_SUBDIR)
            if args.serial == paired_capture.AUTHORIZED_SERIAL
            else None
        )
        if args.serial != paired_capture.AUTHORIZED_SERIAL:
            runner = paired_capture.RgbSeriesCapture(
                None, termination_shield=paired_termination_shield
            )
            outcome = runner.run(
                args.serial or "",
                opt_in=paired_capture.RGB_SERIES_EXECUTE_OPT_IN,
                read_rgb_controls_during_series=telemetry_requested,
            )
        elif output_dir is None:
            outcome = paired_capture.PairedOutcome(
                paired_capture.PairedStatus.REFUSED,
                "required local --output-dir is missing",
                plan=paired_capture.PairedPlan(),
                series_mode=True,
                rgb_control_telemetry_requested=telemetry_requested,
            )
        else:
            backend = paired_backend_factory(output_dir)
            runner = paired_capture.RgbSeriesCapture(
                backend, termination_shield=paired_termination_shield
            )
            outcome = runner.run(
                args.serial,
                opt_in=paired_capture.RGB_SERIES_EXECUTE_OPT_IN,
                read_rgb_controls_during_series=telemetry_requested,
            )
    else:
        outcome = paired_capture.RgbSeriesCapture(
            None, termination_shield=paired_termination_shield
        ).dry_run(read_rgb_controls_during_series=telemetry_requested)
    payload = outcome.as_dict()
    if args.json:
        json.dump(payload, sys.stdout, indent=2)
        sys.stdout.write("\n")
    else:
        print("scanner3d paired-rgb-series (depth first, RGB series)")
        print(f"Status: {outcome.status} - {outcome.detail}")
        print(f"Exit: {outcome.exit_code}")
        print(
            f"Series: {paired_capture.RGB_SERIES_COUNT} RGB observations, "
            f"one {paired_capture.RGB_SERIES_DEADLINE_S}s absolute deadline"
        )
        print("Ordering: depth STREAMON -> 1.0 s -> RGB STREAMON -> one depth wait -> RGB series")
        print(
            "Strict JPEG validity is unchanged; EOI prefixes and opaque trailers are evidence only"
        )
        print(
            f"Execution requires serial {paired_capture.AUTHORIZED_SERIAL} and "
            f"{paired_capture.RGB_SERIES_EXECUTE_OPT_IN}"
        )
        print(
            "RGB control telemetry: "
            + (
                "requested (only active with the exact series opt-in)"
                if telemetry_requested
                else "disabled"
            )
        )
        series = outcome.rgb_series
        if series is None:
            print("RGB series: not attempted")
        else:
            print(
                f"RGB series: {series.status} delivered={series.delivered_count}/"
                f"{paired_capture.RGB_SERIES_COUNT} strict_success={series.strict_success}"
            )
            print(
                f"  retained={series.retained_bytes}/{series.max_total_bytes} B "
                f"polls={series.poll_count} dequeues={series.dequeue_count} "
                f"requeues={series.requeue_count}"
            )
            print(
                f"  telemetry: {'enabled' if series.telemetry_enabled else 'disabled'} "
                f"points={len(series.telemetry_samples)}/{paired_capture.RGB_SERIES_CONTROL_POINT_LIMIT}"
            )
            for sample in series.telemetry_samples:
                values = ", ".join(
                    f"{record.control.name}="
                    f"{record.value if record.value is not None else record.status}"
                    for record in sample.records
                )
                print(f"    point {sample.point}: {values}")
            for observation in series.observations:
                print(
                    f"  [{observation.index}] {observation.status} "
                    f"sequence={observation.buffer.sequence} "
                    f"timestamp_ns={observation.buffer.timestamp_ns} "
                    f"bytes={observation.artifact.byte_count} "
                    f"sha256={observation.artifact.sha256}"
                )
                print(
                    f"      EOI-prefix={observation.eoi_prefix_bytes} "
                    f"trailer={observation.trailer_bytes} bytes {observation.trailer_hex}"
                )
                print(f"      artifact={observation.artifact.path}")
            if series.terminal_verdict is not None:
                verdict = series.terminal_verdict
                errno = "" if verdict.errno is None else f" ({verdict.errno_name})"
                print(f"  terminal: {verdict.status}{errno} - {verdict.detail}")
            print(f"  sequence gaps: {list(series.sequence_gaps)}")
            print(f"  intervals_ns: {list(series.intervals_ns)}")
        if outcome.cleanup.actions:
            print(f"Cleanup actions: {list(outcome.cleanup.actions)}")
        if outcome.cleanup.errors:
            print(f"Cleanup errors: {list(outcome.cleanup.errors)}")
        if outcome.cleanup.deferred_signals:
            print(f"Cleanup deferred signals: {list(outcome.cleanup.deferred_signals)}")
        if outcome.cleanup.guidance:
            print(f"Cleanup recovery: {outcome.cleanup.guidance}")
        illumination = outcome.illumination_shutdown
        _print_illumination_summary(illumination)
        if not outcome.succeeded:
            # Name the actual reason. The old wording blamed blue-light
            # finalization for every failed run in which the finalizer was
            # merely required, including runs it had nothing to do with.
            print(
                "Overall result: FAILED "
                + (
                    "(blue-light off command was not discharged or the device was not restored)"
                    if illumination.required and not illumination.succeeded
                    else "(see the status above)"
                )
            )
    _warn_illumination(outcome.illumination_shutdown)
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return outcome.exit_code


SWEEP_COMMAND = "sweep"
RECONSTRUCT_COMMAND = "reconstruct"

#: Metres per depth code, as the factory record decodes it. Validated against a
#: caliper: a 58.0 mm can measured 57.705 mm, an error of -0.51%. The unit is
#: millimetres; the ACCURACY across the working range is not established, and
#: ranges from -0.49% to -2.26% with no correction model.
DEPTH_SCALE_METRES: Final = 0.004999999888241291


def _cmd_sweep(args: argparse.Namespace) -> int:
    """Stream frames to disk, writing each as it arrives rather than buffering."""
    import tempfile
    import threading

    from scanner3d.config import resolve_serial
    from scanner3d.v4l2_stream import stream_frames

    # Checked before a directory is allocated or anything is opened. None - the
    # 20 ms the scanner powers on with, asked for, stated or fallen back to - is
    # the sweep that sends no control of any kind. Anything shorter, which is
    # what a sweep that names no exposure now gets, runs under a session.
    timing, refused = _sweep_exposure_request(args)
    if refused is not None:
        return refused

    output = args.output
    if output is None:
        # A freshly created dated directory of its own, never the captures root
        # itself and never one that already exists: this command writes
        # frame_0000.raw upward, so a second sweep sharing a directory would
        # overwrite the first frame by frame. Allocated before the device is
        # opened, so a collision costs nothing but the message.
        try:
            output = allocate_capture_dir(SWEEP_SUBDIR_PREFIX)
        except CaptureDirUnavailable as exc:
            print(f"no sweep was started: {exc}", file=sys.stderr)
            return EXIT_CODES[exc.status]
        if output is None:
            print(
                "nowhere to write this sweep: name a directory, or record a default with "
                "'scanner3d config --set-captures-dir DIR' and sweeps land in a dated "
                "directory under it",
                file=sys.stderr,
            )
            return EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
        # Said out loud only when nobody typed it: a capture whose frames went
        # somewhere the caller never named must not be findable only by
        # guessing at the naming scheme.
        if not args.json:
            print(f"writing frames to {output}", file=sys.stderr, flush=True)
        args.output = output

    args.output.mkdir(parents=True, exist_ok=True)
    written = 0
    colour_written = 0
    colour_index: list[dict[str, object]] = []
    stop_colour = threading.Event()

    session: DepthExposureSession | None = None
    if timing is not None:
        from scanner3d.depth_exposure import DepthExposureSession

        frame_time_us, exposure_us = timing
        try:
            session = DepthExposureSession(
                exposure_us,
                resolve_serial(args.serial),
                frames=args.frames,
                frame_time_us=frame_time_us,
            )
        except ScannerError as exc:
            print(f"no sweep was started: {exc}", file=sys.stderr)
            return EXIT_CODES[exc.status]

    def grab_colour(serial: str) -> None:
        """Save colour frames beside the depth ones, noting which they follow.

        The RGB camera returns nothing unless a depth stream is already running
        - a lone capture times out - so this runs only while the sweep is live,
        and is started after the first depth frame rather than before it.

        Colour arrives at roughly 2 frames a second against depth's 4.6, so
        there is NOT one per depth frame. Each is recorded against the depth
        index current when it was taken, which is what lets a later step pair
        them without guessing.
        """
        nonlocal colour_written
        from scanner3d.rgb_frame import V4l2RgbFrameBackend

        with tempfile.TemporaryDirectory() as directory:
            scratch = Path(directory)
            backend = V4l2RgbFrameBackend()
            while not stop_colour.is_set():
                try:
                    backend.run(serial, scratch)
                except Exception:
                    return
                produced = scratch / "rgb-frame.jpg"
                if not produced.exists():
                    continue
                name = f"colour_{colour_written:04d}.jpg"
                (args.output / name).write_bytes(produced.read_bytes())
                colour_index.append({"file": name, "after_depth_frame": written - 1})
                colour_written += 1
                produced.unlink(missing_ok=True)

    def on_frame(buf: bytes, record: FrameRecord) -> None:
        nonlocal written
        if session is not None and not session.may_keep(record):
            # A settle discard, or anything after an exposure write that did
            # not verify: never written as a kept frame.
            return
        target = args.output / f"frame_{written:04d}.raw"
        try:
            target.write_bytes(buf)
        except OSError as exc:
            if session is None:
                raise
            raise SweepFrameNotWritten(f"{target} could not be written: {exc}") from exc
        written += 1
        if session is not None:
            session.note_kept()
        if args.rgb and written == 1:
            threading.Thread(
                target=grab_colour, args=(resolve_serial(args.serial),), daemon=True
            ).start()
        if written % 25 == 0 and not args.json:
            print(f"  {written} frames kept", file=sys.stderr, flush=True)

    def write_project_file(result: StreamResult | None, error: BaseException | None) -> str | None:
        """The scan's own record, beside its frames: how they were taken."""
        return _write_sweep_project(
            args,
            written=written,
            colour_written=colour_written,
            result=result,
            session=session,
            error=error,
        )

    def record_failure(error: BaseException) -> str | None:
        """The project file for a sweep whose stream ended in ``error``."""
        return write_project_file(None, error)

    kwargs: dict[str, object] = {
        "frames": args.frames,
        "decimate": args.decimate,
        "duration_s": args.duration,
        "on_frame": on_frame,
    }
    if args.serial:
        kwargs["serial"] = args.serial
    if session is None:
        try:
            result = stream_frames(**kwargs)  # type: ignore[arg-type]
        except ScannerError as exc:
            print(f"capture refused: {exc}", file=sys.stderr)
            return EXIT_CODES[getattr(exc, "status", DoctorStatus.INTERNAL_ERROR)]
        except OSError as exc:
            print(f"capture failed: {exc}", file=sys.stderr)
            return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    else:
        streamed = _stream_at_depth_exposure(session, kwargs, args, record_failure)
        if isinstance(streamed, int):
            return streamed
        result = streamed

    stop_colour.set()
    if args.rgb:
        (args.output / "colour-index.json").write_text(
            json.dumps({"frames": colour_index}, indent=2) + "\n", encoding="utf-8"
        )
    # So that the window and the reconstruct command can be pointed at one file.
    project_file = write_project_file(result, None)

    payload: dict[str, object] = {
        "command": {"name": SWEEP_COMMAND, "output": str(args.output)},
        "project_file": project_file,
        "kept": written,
        "colour_frames": colour_written,
        "delivered": result.delivered,
        "dropped_by_sequence": result.dropped_by_sequence,
        "short_frames": result.short_frames,
        "first_frame_ms": result.first_frame_ms,
        "stopped_early": result.stopped_early,
        "stop_reason": result.stop_reason,
    }
    if session is not None:
        payload["depth_exposure"] = session.record()
    if not args.json:
        print(f"kept {written} of {result.delivered} delivered frames to {args.output}")
        if project_file is not None:
            print(f"  project file: {project_file}")
        print(f"  dropped_by_sequence {result.dropped_by_sequence}  short {result.short_frames}")
        print(f"  stopped_early {result.stopped_early}: {result.stop_reason}")
        if result.dropped_by_sequence:
            print(
                "  NOTE: dropped frames leave gaps in the sweep. Registration tolerates "
                "some, but a path with many gaps may not revisit its own viewpoints.",
            )
        if session is not None:
            for line in session.summary_lines():
                print(line)
    _emit(payload, args)
    return 0 if session is None else _depth_exposure_status(session)


def _sweep_capture_record(
    args: argparse.Namespace,
    *,
    written: int,
    colour_written: int,
    result: StreamResult | None,
    session: DepthExposureSession | None,
    error: BaseException | None = None,
) -> dict[str, object]:
    """How a sweep's frames were taken: the ``capture`` block of its project file.

    ``result`` is None when the stream raised instead of returning, which leaves
    no delivery counts to report. The block then says the sweep stopped early
    and ``error`` says why; the frames on disk are still told by
    ``frames_written`` and their times, and what the scanner was left at by the
    exposure record.
    """
    from scanner3d.capture_sequence import FRAME_GLOB, frame_times
    from scanner3d.preparation import DepthBandUnusable
    from scanner3d.project import DEPTH_BAND_KEY, FRAME_TIMES_KEY

    capture: dict[str, object] = {
        "frames_requested": args.frames,
        "decimate": args.decimate,
        "duration_s": args.duration,
        "frames_written": written,
        FRAME_TIMES_KEY: list(frame_times(sorted(args.output.glob(FRAME_GLOB)))),
    }
    if result is not None:
        capture["delivered"] = result.delivered
        capture["dropped_by_sequence"] = result.dropped_by_sequence
        capture["short_frames"] = result.short_frames
        capture["stopped_early"] = result.stopped_early
        capture["stop_reason"] = result.stop_reason
    else:
        capture["stopped_early"] = True
        capture["stop_reason"] = "the stream ended in an error"
        if error is not None:
            detail = f": {error}" if str(error) else ""
            capture["error"] = f"{type(error).__name__}{detail}"
    capture["colour_frames"] = colour_written
    if session is not None:
        capture["depth_exposure"] = session.record()
    # The band this setup is configured for, so a reconstruction of these
    # frames months later clips them as intended rather than to whatever the
    # config says by then. A band the config cannot state is said, not guessed.
    try:
        band, band_source = resolve_depth_band(None)
    except (ConfigFileUnreadable, DepthBandUnusable) as exc:
        capture["depth_band_unrecorded"] = str(exc)
    else:
        capture[DEPTH_BAND_KEY] = {**band.as_dict(), "source": band_source}
    return capture


def _write_sweep_project(
    args: argparse.Namespace,
    *,
    written: int,
    colour_written: int,
    result: StreamResult | None,
    session: DepthExposureSession | None,
    error: BaseException | None = None,
) -> str | None:
    """Write the sweep's project file beside its frames; None, and why, if it cannot be.

    The frames are captured whether or not this succeeds, so a failure here is
    reported and never changes the sweep's exit status.
    """
    from scanner3d.project import ProjectError, write_project

    try:
        capture = _sweep_capture_record(
            args,
            written=written,
            colour_written=colour_written,
            result=result,
            session=session,
            error=error,
        )
        return str(write_project(args.output, source=SWEEP_COMMAND, capture=capture))
    except (ProjectError, OSError) as exc:
        print(f"project file not written: {exc}; the frames are still captured", file=sys.stderr)
        return None


class SweepFrameNotWritten(ScannerError):
    """A kept frame could not be written during a sweep that changed the exposure.

    Raised in place of the ``OSError`` so the exposure session, which sends
    nothing after a USB transport fault, never mistakes a disk error - ``EIO``
    included - for one and skips the restore it owes.
    """


def _sweep_exposure_request(
    args: argparse.Namespace,
) -> tuple[tuple[int, int] | None, int | None]:
    """The (frame time, exposure) a sweep will set, in us, or the exit status of a refusal.

    Which exposure is asked for, in order: ``--exposure-ms``; the config file's
    ``[captures] depth_exposure_ms``; the default,
    :data:`~scanner3d.config.DEFAULT_DEPTH_EXPOSURE_MS`. The frame time is
    ``--frame-time-ms`` or the power-on 20 ms. An exposure longer than the frame
    time is refused when it was named, and cut to the frame time when it was
    not. ``(None, None)`` is the sweep that sends no control: 20 ms frame time
    and 20 ms exposure, whether named, stated in the file, or fallen back to.
    Everything refused here is refused before a directory is allocated or a
    node is opened.

    A default must not turn a command that worked into one that does not, so the
    three things that cannot be combined with an exposure change - ``--rgb``, no
    frames to keep, a frame budget the settle leaves no room in - are refused
    only when the exposure was NAMED on the command line. When it was not, the
    sweep runs at the power-on exposure as it always did, and says on stderr
    that the exposure it would have used was not applied and why.
    """
    from scanner3d.depth_exposure import (
        DELIVERY_ALLOWANCE,
        FRAME_TIME_US,
        POWER_ON_EXPOSURE_US,
        SETTLE_DELIVERIES,
        DepthExposureRefused,
        delivery_ceiling,
        requested_exposure_us,
        requested_frame_time_us,
    )
    from scanner3d.v4l2_stream import MAX_FRAMES

    frame_time_named = getattr(args, "frame_time_ms", None) is not None
    try:
        frame_time_ms = args.frame_time_ms if frame_time_named else effective_depth_frame_time_ms()
        frame_time_us = requested_frame_time_us(frame_time_ms)
    except (DepthExposureRefused, ConfigFileUnreadable) as exc:
        print(f"no sweep was started: {exc}", file=sys.stderr)
        return None, EXIT_CODES[exc.status]
    if not frame_time_named and frame_time_us != FRAME_TIME_US and not args.json:
        print(
            f"depth frame time {frame_time_us // 1000} ms ({DEPTH_FRAME_TIME_KEY} in "
            f"{depth_frame_time_source()}); --frame-time-ms 20 keeps the power-on frame time",
            file=sys.stderr,
            flush=True,
        )
    named = args.exposure_ms is not None
    wanted: float
    if named:
        wanted = args.exposure_ms
        origin = "--exposure-ms"
    else:
        try:
            wanted = effective_depth_exposure_ms()
            stated_in = depth_exposure_source()
        except ConfigFileUnreadable as exc:
            print(f"no sweep was started: {exc}", file=sys.stderr)
            return None, EXIT_CODES[exc.status]
        origin = "the default" if stated_in is None else f"{DEPTH_EXPOSURE_KEY} in {stated_in}"
    try:
        exposure_us = requested_exposure_us(wanted)
    except DepthExposureRefused as exc:
        print(f"no sweep was started: {exc}", file=sys.stderr)
        return None, EXIT_CODES[exc.status]
    if exposure_us > frame_time_us:
        if named:
            print(
                f"no sweep was started: --exposure-ms {wanted:g} is longer than the "
                f"{frame_time_us // 1000} ms frame time, and the exposure cannot exceed it; "
                "nothing was opened",
                file=sys.stderr,
            )
            return None, EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
        print(
            f"depth exposure {wanted:g} ms ({origin}) is longer than the "
            f"{frame_time_us // 1000} ms frame time; using {frame_time_us // 1000} ms",
            file=sys.stderr,
            flush=True,
        )
        exposure_us = frame_time_us
        wanted = frame_time_us / 1000
    if exposure_us == POWER_ON_EXPOSURE_US and frame_time_us == FRAME_TIME_US:
        return None, None
    # A named frame time is as deliberate as a named exposure.
    deliberate = named or frame_time_named
    reason: str | None = None
    if args.rgb:
        reason = (
            "--rgb cannot be combined with a depth timing change: the colour grabber opens "
            "and closes streams of its own while the exposure controls run and during the "
            "quiet boundary after the depth stream, and the two have never been exercised "
            "together on the scanner"
        )
    elif args.frames < 1:
        reason = f"--frames {args.frames} asks for no frames to keep"
    elif delivery_ceiling(args.frames) > MAX_FRAMES:
        # The settle is extra to --frames, and the stream is capped.
        reason = (
            f"--frames {args.frames} leaves no room for the settle: the stream is capped at "
            f"{MAX_FRAMES} deliveries, and the delivery the exposure is written on, "
            f"{SETTLE_DELIVERIES} settle discards and {DELIVERY_ALLOWANCE} spare come first, so "
            f"at most {MAX_FRAMES - delivery_ceiling(0)} frames can follow them"
        )
    if reason is not None and deliberate:
        print(f"no sweep was started: {reason}; nothing was opened", file=sys.stderr)
        return None, EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
    if reason is not None:
        print(
            f"depth exposure {wanted:g} ms ({origin}) was not applied: {reason}. Sweeping at "
            "the scanner's power-on 20 ms with no control sent; --exposure-ms 20 asks for that "
            "on purpose",
            file=sys.stderr,
        )
        return None, None
    if not named and not args.json:
        print(
            f"depth exposure {wanted:g} ms ({origin}); --exposure-ms 20 keeps the scanner's "
            "power-on exposure and sends no control",
            file=sys.stderr,
            flush=True,
        )
    return (frame_time_us, exposure_us), None


def _stream_at_depth_exposure(
    session: DepthExposureSession,
    kwargs: dict[str, object],
    args: argparse.Namespace,
    record_failure: Callable[[BaseException], str | None],
) -> StreamResult | int:
    """Run the sweep's stream under the session, and restore whatever happens.

    Returns the stream's result when it ended normally, leaving the caller to
    write the project file as for any sweep. Otherwise it reports the failure
    and the restoration and returns the exit status - always
    :data:`~scanner3d.depth_exposure.RESTORATION_FAILED_EXIT` when the
    restoration could not be verified, whatever else went wrong. The full
    record is written beside the frames either way, and so is the project file
    once the exposure had been written: ``record_failure`` writes it for a
    stream that ended in an error, and a sweep that never got that far has no
    scan to describe.

    The stream is allowed :func:`~scanner3d.depth_exposure.delivery_ceiling`
    deliveries, not ``--frames``: the settle's discards come first and are
    extra, and the session ends the run itself once the frames asked for have
    all followed them.
    """
    from dataclasses import replace

    from scanner3d.depth_exposure import (
        FRAMES_REACHED_REASON,
        INTERRUPTED_EXIT,
        POST_CLOSE_OBSERVATION_S,
        QUIET_STOP_S,
        RESTORATION_FAILED_EXIT,
        STREAM_BUFFERS,
        DepthExposureRefused,
        delivery_ceiling,
    )
    from scanner3d.ownership import SignalReceived, cleanup_on_termination
    from scanner3d.v4l2_stream import CALLER_STOP_REASON, stream_frames

    hooked: dict[str, object] = {
        **kwargs,
        "frames": delivery_ceiling(args.frames),
        "serial": session.serial,
        "buffers": STREAM_BUFFERS,
        "stream_control": session.stream_control,
        "before_streamoff": session.before_streamoff,
        "should_stop": session.should_stop,
    }
    result: StreamResult | None = None
    error: BaseException | None = None
    # The first SIGINT/SIGTERM becomes an exception, so the restore in the
    # stream still runs; any later one is dropped - which is why the post-quiet
    # readback runs inside this guard too, in a finally.
    with cleanup_on_termination("a sweep at a shorter depth exposure was running"):
        try:
            if not args.json:
                print(
                    f"waiting {QUIET_STOP_S:.0f} s for a stable USB identity, then reading the "
                    "scanner's timing baseline",
                    file=sys.stderr,
                    flush=True,
                )
            session.prepare()
            result = stream_frames(**hooked)  # type: ignore[arg-type]
        except BaseException as exc:
            error = exc
        finally:
            if session.written and not args.json:
                print(
                    f"stream closed; waiting {QUIET_STOP_S:.0f} s for the scanner to "
                    "re-enumerate, then reading its exposure back and watching its USB "
                    f"identity for {POST_CLOSE_OBSERVATION_S:.0f} s",
                    file=sys.stderr,
                    flush=True,
                )
            session.finish()
            _write_exposure_record(args.output, session)
    if error is None:
        assert result is not None
        if session.budget_met and result.stopped_early and result.stop_reason == CALLER_STOP_REASON:
            # The session stopped the stream because every frame asked for had
            # followed the settle: what an ordinary run's frame count does, and
            # recorded in the same words rather than as a stop anyone requested.
            result = replace(result, stopped_early=False, stop_reason=FRAMES_REACHED_REASON)
        return result

    if isinstance(error, DepthExposureRefused):
        print(f"no sweep was started: {error}", file=sys.stderr)
        code = EXIT_CODES[error.status]
    elif isinstance(error, (SignalReceived, KeyboardInterrupt)):
        print(f"sweep interrupted: {str(error) or type(error).__name__}", file=sys.stderr)
        code = INTERRUPTED_EXIT
    elif isinstance(error, (SweepFrameNotWritten, OSError)):
        print(f"capture failed: {error}", file=sys.stderr)
        code = EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    elif isinstance(error, ScannerError):
        print(f"capture refused: {error}", file=sys.stderr)
        code = EXIT_CODES[error.status]
    else:
        print(f"capture failed: {type(error).__name__}: {error}", file=sys.stderr)
        code = EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    for line in session.summary_lines():
        print(line, file=sys.stderr)
    # The scan's own record goes beside the frames on this path too, from the
    # moment the exposure was written: a folder with a depth-exposure.json and
    # no scan.scanner3d is a capture the window cannot be pointed at.
    project_file = record_failure(error) if session.written else None
    if project_file is not None and not args.json:
        print(f"  project file: {project_file}", file=sys.stderr)
    _emit(
        {
            "command": {"name": SWEEP_COMMAND, "output": str(args.output)},
            "project_file": project_file,
            "error": f"{type(error).__name__}: {error}",
            "depth_exposure": session.record(),
        },
        args,
    )
    if session.restoration_failed:
        print(session.failure_message(), file=sys.stderr)
        return RESTORATION_FAILED_EXIT
    return code


def _write_exposure_record(directory: Path, session: DepthExposureSession) -> None:
    """The full record, USB observations included, beside the frames."""
    from scanner3d.depth_exposure import RECORD_NAME

    try:
        (directory / RECORD_NAME).write_text(
            json.dumps(session.record(detail=True), indent=2) + "\n", encoding="utf-8"
        )
    except OSError as exc:
        print(f"{RECORD_NAME} was not written: {exc}", file=sys.stderr)


def _depth_exposure_status(session: DepthExposureSession) -> int:
    """The exit status of a sweep whose stream ended normally, and why, on stderr."""
    from scanner3d.depth_exposure import RESTORATION_FAILED_EXIT

    if session.restoration_failed:
        print(session.failure_message(), file=sys.stderr)
        return RESTORATION_FAILED_EXIT
    if session.written and not session.applied_verified:
        print(
            f"the requested depth exposure did not verify ({session.abort_reason}), so no "
            "frame was kept; the scanner's exposure was restored and verified",
            file=sys.stderr,
        )
        return EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
    if session.identity_unstable_after_close:
        print(
            "WARNING: the scanner's USB identity changed within 2 s of the final readback's "
            "descriptor closing, which the proven sequence never showed. Its exposure had read "
            "back 20000 us before that close.",
            file=sys.stderr,
        )
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    return 0


def resolve_depth_band(
    explicit: Sequence[float] | None,
    *,
    recorded: tuple[float, float] | None = None,
    recorded_source: str = "capture record",
) -> tuple[DepthBand, str]:
    """The depth band a registration clips to, and where it came from.

    The command line wins over the band the capture recorded, which wins over
    the config file, which wins over the sensor's own interval. The capture's
    record comes before the file because it is the band the setup was
    configured for when those frames were taken; the file says only what it is
    configured for today. The source travels with the value because a band recorded
    in the file for one setup and forgotten looks, a month later, exactly
    like a scanner that has moved: the clip silently keeps the wrong part of
    the scene and the registration reports plausible numbers about it.

    Raises :class:`ConfigFileUnreadable` for a stated band the file cannot
    honour and :class:`~scanner3d.preparation.DepthBandUnusable` for one the
    clip cannot apply.
    """
    from scanner3d.preparation import DepthBand, ensure_depth_band

    if explicit is not None:
        near, far = explicit
        return ensure_depth_band(DepthBand(near=float(near), far=float(far))), "--depth-band"
    if recorded is not None:
        return ensure_depth_band(DepthBand(near=recorded[0], far=recorded[1])), recorded_source
    stated = configured_depth_band()
    if stated is not None:
        return ensure_depth_band(DepthBand(near=stated[0], far=stated[1])), (
            depth_band_source() or str(config_path())
        )
    return DepthBand.default(), "default"


def _cmd_reconstruct(args: argparse.Namespace) -> int:
    """Register a captured sweep offline and report what the evidence says."""
    from scanner3d.capture_sequence import CaptureSequenceUnreadable, read_capture_sequence
    from scanner3d.coherence import RegistrationIncoherent, check_coherence
    from scanner3d.metric_correction import calibrated_deprojection
    from scanner3d.pipeline import reconstruct_sweep
    from scanner3d.preparation import (
        PREPARATION_ORDER,
        RECONSTRUCT_POINTS,
        DepthBandUnusable,
        PreparationSummary,
        PreparedCloud,
        filter_statement,
        prepare_frame,
    )
    from scanner3d.project import (
        ProjectError,
        capture_depth_band,
        capture_frame_times,
        resolve_capture_input,
    )
    from scanner3d.reconstruction_readiness import ReconstructionRefused, evaluate_readiness
    from scanner3d.turntable import (
        TurntableNotDetected,
        TurntableRegistration,
        TurntableUnusable,
        register_turntable,
    )

    # A capture folder, its project file, or any frame inside it: the frames
    # directory is what the reader below is given either way.
    try:
        frames_dir, project_path = resolve_capture_input(args.frames)
    except ProjectError as exc:
        print(f"{args.frames} cannot be reconstructed: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]

    # One reader, shared with the window. A capture that was repositioned
    # mid-sweep keeps its later frames in the boundary directories and carries a
    # recorded transform for each seam; a glob of the root would silently
    # register only the first half of such a capture, and striding it uniformly
    # would silently drop a boundary and align across the reposition instead.
    try:
        sequence = read_capture_sequence(frames_dir).strided(max(1, args.stride))
    except CaptureSequenceUnreadable as exc:
        print(f"{frames_dir} cannot be read as a capture: {exc}", file=sys.stderr)
        return EXIT_CODES[getattr(exc, "status", DoctorStatus.INTERNAL_ERROR)]
    paths = sequence.paths
    # A capture scanned in pieces (since 2026-09-30) - any segment, a legacy
    # pause or recovery boundary included - is registered piece by piece and
    # joined by evidence (scanner3d.pieces); a recorded join is re-checked
    # rather than handed to the chain. One piece is the sweep it always was.
    pieces = sequence.as_pieces()
    in_pieces = len(pieces) > 1
    boundaries = () if in_pieces else sequence.boundaries()
    # The bridges a capture recorded before pieces existed are still named in
    # the payload, as they always were - each is re-checked as a live join now
    # (``pieces`` says what became of it) rather than registered through.
    recorded = () if sequence.in_pieces else sequence.boundaries()
    if len(paths) < 3:
        print(
            f"{frames_dir} holds {len(paths)} usable frames at stride {args.stride}; "
            "a sweep needs at least three",
            file=sys.stderr,
        )
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    try:
        recorded_band = None if args.depth_band is not None else capture_depth_band(project_path)
        band, band_source = resolve_depth_band(
            args.depth_band,
            recorded=recorded_band,
            recorded_source=f"capture record ({project_path})",
        )
    except (ConfigFileUnreadable, DepthBandUnusable, ProjectError) as exc:
        print(f"reconstruction refused: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]

    # The same function the window calls, at the same target, so the same
    # capture reconstructs into the same clouds from either entry point. The
    # order the steps run in, and why, is stated once in
    # scanner3d.preparation rather than restated here. The raw bytes are kept
    # because the coherence check below judges the images themselves.
    raws = [path.read_bytes() for path in paths]
    # This unit's measured metric correction rides on the factory record here,
    # at the one place every point of this command is made (scanner3d.metric_correction).
    intrinsics, depth_scale, correction = (
        calibrated_deprojection(None) if args.no_metric_correction else calibrated_deprojection()
    )
    prepared: list[PreparedCloud] = []
    for raw in raws:
        prepared.append(
            prepare_frame(
                raw,
                target_points=RECONSTRUCT_POINTS,
                depth_band=band,
                intrinsics=intrinsics,
                depth_scale=depth_scale,
            )
        )
    clouds: list[tuple[tuple[float, float, float], ...]] = [frame.points for frame in prepared]
    summary = PreparationSummary.of(prepared)

    if not args.json:
        print(f"{len(clouds)} frames, about {len(clouds[0])} points each", flush=True)
        print(
            f"preparation: {' -> '.join(PREPARATION_ORDER)}",
            flush=True,
        )
        print(f"registration depth band: {band.describe()} (from {band_source})", flush=True)
        print(
            f"{summary.speckle_removed_points} isolated points rejected across the sweep by "
            "scanner3d.denoise.strip_speckle; some of them were sparsely sampled surface and "
            "this cannot say which",
            flush=True,
        )
        print(summary.summary_line(), flush=True)
        if boundaries:
            print(
                f"{len(boundaries)} recorded relocalization bridge(s): "
                f"{', '.join(b.source for b in boundaries)}. Those pairs are placed from the "
                "evidence saved during the capture rather than aligned here.",
                flush=True,
            )
        if in_pieces:
            joined = sum(1 for piece in pieces if piece.join is not None)
            print(
                f"scanned in {len(pieces)} pieces ({joined} with a join recorded during the "
                "capture): each is registered on its own and joined offline by evidence"
                + (", the recorded joins set aside" if args.ignore_live_joins else "")
                + ".",
                flush=True,
            )
        # What the capture reader itself says about a folder that lost
        # tracking - frames on disk that are not in the sequence, a loss the
        # capture ended in. Nothing at all for a capture that never lost it,
        # which prints exactly what it always did.
        if sequence.excluded:
            for limitation in sequence.limitations:
                print(f"capture: {limitation}", flush=True)

    def progress(message: str) -> None:
        if not args.json:
            print(message, file=sys.stderr, flush=True)

    progress(
        correction.statement()
        if correction is not None
        else "metric correction off: the factory intrinsics and depth scale, unmodified"
    )

    # A full turn of a turntable is one axis and one rate, and registers far
    # better as that than as a chain of frames (scanner3d.turntable). Tried
    # first: a capture whose frames never repeat is not one, and says so.
    #
    # Not for a capture with recorded bridges. A bridge is the evidence for a
    # seam - a pause and reposition, or a recovered tracking loss - and the
    # turntable model takes no bridges: it would place the frames either side
    # of a reposition about one axis as though nothing had moved. A capture
    # scanned in pieces is registered piece by piece, and each piece is tried
    # as a turn of the turntable on its own (scanner3d.pieces, 2026-11-13): a
    # part scanned on the turntable, turned over and scanned again is two turns.
    turntable: TurntableRegistration | None = None
    if in_pieces and not args.no_turntable:
        progress(
            f"registering piece by piece: this capture was scanned in {len(pieces)} pieces - "
            "paused and repositioned, or tracking was lost - and one turntable axis cannot "
            "describe a reposition; each piece is tried as a turn of the turntable on its own"
        )
    elif boundaries and not args.no_turntable:
        progress(
            f"registering frame by frame: this capture has {len(boundaries)} recorded "
            "relocalization bridge(s) - it was paused and repositioned, or recovered from a "
            "tracking loss - and one turntable axis cannot describe a reposition, so the "
            "recorded bridges are used instead"
        )
    elif not args.no_turntable:
        try:
            turntable = register_turntable(
                clouds,
                raws=raws,
                depth_scale=depth_scale,
                times=capture_frame_times(paths, project_path),
                backend=args.backend,
                on_progress=progress,
            )
        except TurntableNotDetected as exc:
            progress(f"registering frame by frame: {exc}")
        except TurntableUnusable as exc:
            progress(f"registering frame by frame; the turntable model was refused: {exc}")
    registration_record: dict[str, object] = (
        turntable.as_dict() if turntable is not None else {"registration": "frame-by-frame"}
    )
    registration_record["deprojection"] = {
        "fx": intrinsics.values["fx"],
        "fy": intrinsics.values["fy"],
        "depth_scale": depth_scale,
        "metric_correction": None if correction is None else correction.as_dict(),
    }
    if args.dense_fit and (turntable is not None or in_pieces):
        progress(
            "--dense-fit is not used: it places frames one by one, and this capture is "
            + ("registered as a turn of the turntable" if turntable is not None else "in pieces")
            + (" (--no-turntable registers it frame by frame)" if turntable is not None else "")
        )
    try:
        if turntable is not None:
            result = turntable.as_reconstruction()
            progress(turntable.statement())
        elif in_pieces:
            from scanner3d.pieces import DepthImages, TurntableFrames, assemble_capture

            registration_record["registration"] = "pieces"
            result = assemble_capture(
                sequence,
                clouds,
                backend=args.backend,
                workers=args.workers,
                point_to_plane=not args.point_to_point,
                robust=not args.no_robust,
                joint_refinement=not args.no_joint_refinement,
                use_live_joins=not args.ignore_live_joins,
                on_progress=progress,
                turntable=None
                if args.no_turntable
                else TurntableFrames(
                    raws=raws,
                    depth_scale=depth_scale,
                    times=capture_frame_times(paths, project_path),
                ),
                # The last fit of a join reads its points from the images themselves.
                images=DepthImages(
                    raws=raws,
                    depth_scale=depth_scale,
                    intrinsics=intrinsics,
                    band=band,
                    supports=[frame.support for frame in prepared],
                ),
            )
        else:
            image = None
            if args.dense_fit:
                # numpy and scipy are an extra, and only this switch needs them here.
                from scanner3d import dense_fit

                def image_of(index: int) -> dense_fit.DenseFrame:
                    return dense_fit.dense_frame(
                        dense_fit.depth_image(raws[index], depth_scale), intrinsics, band
                    )

                image = image_of
                registration_record["dense_fit"] = True
                if args.dense_fit_on == "gpu":
                    try:
                        dense_fit.fit_on("gpu")
                    except RuntimeError as exc:
                        progress(f"--dense-fit-on gpu is not used, the fits stay on the CPU: {exc}")
                registration_record["dense_fit_on"] = dense_fit.fit_on()
            try:
                result = reconstruct_sweep(
                    clouds,
                    backend=args.backend,
                    workers=args.workers,
                    point_to_plane=not args.point_to_point,
                    robust=not args.no_robust,
                    bridges=boundaries,
                    joint_refinement=not args.no_joint_refinement,
                    on_progress=progress,
                    dense_frame=image,
                )
            finally:
                if image is not None:
                    dense_fit.fit_on("cpu")
            if args.dense_fit and result.tracking is not None:
                for key in ("dense", "dense_closures"):
                    if key in result.tracking:
                        registration_record[key] = result.tracking[key]
            if result.joint_refinement is not None:
                registration_record["joint_refinement"] = result.joint_refinement.as_dict()
            if result.dropped:
                registration_record["placed_frames"] = len(result.poses)
                registration_record["dropped_frames"] = [
                    {
                        "frame": item.frame,
                        "path": str(paths[item.frame]),
                        "failure_type": item.failure_type,
                        "message": item.message,
                    }
                    for item in result.dropped
                ]
                progress(result.placement_statement())
    except ScannerError as exc:
        print(f"reconstruction refused: {exc}", file=sys.stderr)
        return EXIT_CODES[getattr(exc, "status", DoctorStatus.INTERNAL_ERROR)]

    # The frames the poses belong to. A frame the registration could not place
    # has no pose and is used by nothing below: every check, the readiness
    # gates and --poses-out take the placed frames, by their positions.
    positions = result.positions
    placed_raws = [raws[index] for index in positions]
    placed_clouds = [clouds[index] for index in positions]

    # Judged by the images themselves, before the readiness gates and whether
    # or not they refuse. Closure is scored on the constraints the optimiser
    # was given, so a trajectory bent between them reads as healthy there;
    # frames one turntable revolution apart have the same image, and their
    # poses either agree or they do not. See scanner3d.coherence.
    piece_of: tuple[int, ...] | None = None
    if in_pieces:
        from scanner3d.pieces import piece_numbers

        piece_of = piece_numbers(sequence, positions)
    coherence = check_coherence(
        placed_raws,
        result.poses,
        intrinsics=intrinsics,
        depth_scale=depth_scale,
        depth_band=band,
        # Pieces share the object and not the table under it, so frames of two
        # pieces can rightly hold one pose and different images: the
        # pose-matched pairs are taken inside a piece.
        pieces=piece_of,
    )
    if not args.json:
        print(f"coherence: {coherence.statement()}", flush=True)

    # The same gates, the same policy and the same words the window and the
    # export boundary use. This command writes no cloud and no mesh, so nothing
    # here can leave a plausible artifact behind - but it does print numbers an
    # operator reads as "the scan worked", and a held-out closure error is
    # perfectly happy about a sequence of forty identical poses.
    #
    # Ahead of --poses-out deliberately: a refused reconstruction produces no
    # file of any kind, so there is nothing on disk afterwards that a later
    # reader could mistake for an accepted trajectory.
    readiness = evaluate_readiness(frames_dir, placed_clouds, result.poses)
    if not readiness.ready:
        print(readiness.refusal_text(), file=sys.stderr)
        _emit(
            {
                "readiness": readiness.as_dict(),
                "coherence": coherence.as_dict(),
                "registration": registration_record,
                "command": {
                    "name": RECONSTRUCT_COMMAND,
                    "frames_directory": str(frames_dir),
                    "project_file": None if project_path is None else str(project_path),
                    "depth_band": {**band.as_dict(), "source": band_source},
                    "exported": False,
                    "refused": True,
                },
            },
            args,
        )
        return EXIT_CODES[ReconstructionRefused.status]

    # Readiness judges the poses against themselves and has passed a smear of
    # misplaced frames; the images are the independent witness. Only a definite
    # disagreement refuses: a sweep with no revisit cannot be checked here.
    if coherence.coherent is False:
        print(coherence.refusal_text(), file=sys.stderr)
        _emit(
            {
                "readiness": readiness.as_dict(),
                "coherence": coherence.as_dict(),
                "registration": registration_record,
                "command": {
                    "name": RECONSTRUCT_COMMAND,
                    "frames_directory": str(frames_dir),
                    "project_file": None if project_path is None else str(project_path),
                    "depth_band": {**band.as_dict(), "source": band_source},
                    "exported": False,
                    "refused": True,
                    "refused_by": "coherence",
                },
            },
            args,
        )
        return EXIT_CODES[RegistrationIncoherent.status]

    if args.poses_out is not None:
        # Each pose names its frame - the position in the sweep as read, after
        # --stride, and the file - so a frame that was left out cannot shift
        # every pose after it onto the wrong frame.
        args.poses_out.write_text(
            json.dumps(
                [
                    {"frame": index, "path": str(paths[index]), **pose.as_dict()}
                    for index, pose in zip(positions, result.poses, strict=True)
                ],
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )

    payload: dict[str, object] = {
        **result.as_dict(),
        # Beside the scores rather than instead of them. A ready result is the
        # evidence that these numbers describe a scan and not forty views of
        # one place, and it states the policy it was judged under.
        "readiness": readiness.as_dict(),
        "coherence": coherence.as_dict(),
        "registration": registration_record,
        "command": {
            "name": RECONSTRUCT_COMMAND,
            "frames_directory": str(frames_dir),
            "project_file": None if project_path is None else str(project_path),
            "stride": args.stride,
            "backend": args.backend,
            "workers": args.workers,
            "depth_band": {**band.as_dict(), "source": band_source},
            "per_frame_filter": {
                "module": "scanner3d.denoise",
                "function": "strip_speckle",
                "settings": "defaults",
                "points_rejected": summary.speckle_removed_points,
                "means": (
                    "points dropped for having too few others of their own frame nearby, after "
                    f"the decimation to about {RECONSTRUCT_POINTS} points per frame and before "
                    "registration. Some proportion of them was sparsely sampled surface and "
                    "this cannot say which; see scanner3d.denoise for the measured exchange "
                    "rate"
                ),
            },
            # The whole preparation path, not just its second filter. Written by
            # the same function the window's exported record carries, so a
            # capture reconstructed from either entry point reports the same
            # policy versions and the same per-frame evidence.
            #
            # With no fusion summary, because this command does not fuse one:
            # it registers and reports, and writes no mesh. The record then
            # says so explicitly rather than omitting the block, which a reader
            # would take for "the masking ran and found nothing".
            "preparation": summary.as_dict(),
            "preparation_statement": filter_statement(summary),
            "offline": (
                "this command resolved no scanner and opened no device node; every "
                "input came from files on disk"
            ),
            "dimensional_accuracy_claimed": False,
        },
    }
    if sequence.excluded:
        # The reader's own account of a folder that lost tracking - the frames
        # excluded, a loss the capture ended in - only when there is one, so
        # every other capture emits byte for byte the payload it always did.
        command = payload["command"]
        assert isinstance(command, dict)
        command["capture_limitations"] = list(sequence.limitations)
        command["excluded_frames"] = [str(frame.path) for frame in sequence.excluded]
    if recorded:
        # Only when there were any, so an ordinary capture emits byte for byte
        # the payload it always did.
        command = payload["command"]
        assert isinstance(command, dict)
        command["relocalization_bridges"] = [
            {
                "segment": boundary.source,
                "position": boundary.position,
                "transform": boundary.transform.as_dict(),
                "limitations": list(boundary.limitations),
            }
            for boundary in recorded
        ]
    if not args.json:
        _render_reconstruction(result, sys.stdout)
    _emit(payload, args)
    return 0


def _render_reconstruction(result: object, stream: TextIO) -> None:
    """Print the scores, leading with the one that cannot be gamed."""
    chained = getattr(result, "chained_score", None)
    optimised = getattr(result, "optimised_score", None)
    joint = getattr(result, "joint_refinement", None)
    refined = bool(getattr(joint, "adopted", False))
    print(f"\nframes {getattr(result, 'frames', '?')}", file=stream)
    pieces = getattr(result, "pieces", ())
    if pieces:
        print(f"\nPIECES ({len(pieces)}):", file=stream)
        for piece in pieces:
            print(f"  {piece.get('statement', '')}", file=stream)
    if getattr(result, "dropped", ()):
        print(result.placement_statement(), file=stream)  # type: ignore[attr-defined]
    print(f"revisited viewpoints found: {getattr(result, 'revisits_found', 0)}", file=stream)

    if optimised is None or chained is None:
        print(
            "\nNOT SCORED by held-out closure; corrected by the joint refinement only."
            if refined
            else "\nNOT SCORED, and not corrected.",
            file=stream,
        )
        print(
            "Too few revisited viewpoints to withhold any. Without a viewpoint the "
            "scanner returned to, there is nothing a drifting trajectory can be "
            "caught against, so no number here would mean anything.",
            file=stream,
        )
    else:
        print("\nHELD-OUT CLOSURE ERROR (measured against constraints never fitted):", file=stream)
        print(
            f"  before optimisation  median {math.degrees(chained.median_error_radians):7.3f} deg"
            f"   worst {math.degrees(chained.worst_error_radians):7.3f}",
            file=stream,
        )
        print(
            f"  after  optimisation  median {math.degrees(optimised.median_error_radians):7.3f} deg"
            f"   worst {math.degrees(optimised.worst_error_radians):7.3f}",
            file=stream,
        )
        print(
            f"  {optimised.used_for_fitting} constraints used for fitting, "
            f"{optimised.held_out} withheld and used only to score",
            file=stream,
        )
        factor = getattr(result, "improvement_factor", None)
        if factor is not None and factor < 1.0:
            print(
                f"\n  WARNING: optimisation made this WORSE ({1.0 / factor:.1f}x). That usually "
                "means a false revisit - two views a failed alignment claimed were the "
                "same. Re-run with --no-robust to compare, and inspect the sweep.",
                file=stream,
            )

    for limitation in getattr(result, "limitations", ()):
        print(f"\n  - {limitation}", file=stream)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="scanner3d",
        description="Linux diagnostics for the Revopoint MINI structured-light scanner.",
    )
    parser.add_argument("--version", action="version", version=f"scanner3d {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    # Read once, for help text only: every default below states where a capture
    # would actually land, so a recorded captures directory is visible in
    # --help rather than only in the behaviour.
    captures_root = _captures_root_for_help()

    def default_dir(command: str, without: object) -> str:
        """Where ``command`` writes when nobody types a directory.

        With a captures root recorded that is a fresh directory per execution,
        and the help says so: the alternative - printing one dated name - would
        promise a directory this parser has not allocated and that a second run
        in the same second would not get.
        """
        if captures_root is None:
            return str(without)
        return f"{captures_root / command / DATED_PLACEHOLDER}, a fresh one for every run"

    def add_roots(p: argparse.ArgumentParser) -> None:
        p.add_argument(
            "--sysfs-root",
            type=Path,
            default=DEFAULT_SYSFS_ROOT,
            help="sysfs mount point to inspect (override for fixture replay)",
        )
        p.add_argument(
            "--dev-root",
            type=Path,
            default=DEFAULT_DEV_ROOT,
            help="device-node root to inspect (override for fixture replay)",
        )
        p.add_argument("--json", action="store_true", help="emit JSON instead of text")

    configure = sub.add_parser(
        "config",
        allow_abbrev=False,
        help="show the persistent settings, or set the default captures directory",
        description=(
            "Report what this installation has been told - which scanner it may touch, and "
            "where captures go - and where each answer comes from. With "
            "--set-captures-dir, record a captures directory so every capture command "
            "writes under it from then on. Each command claims a subdirectory named after "
            "itself, and every execution gets a freshly created directory inside that "
            "one - dated, or named by you when the desktop application asks - so no "
            "capture can ever land on top of an earlier one's evidence. "
            "Nothing here opens a device, and the root is not created or "
            "checked: the command that writes there reports on it in its own terms. "
            f"{CAPTURES_DIR_ENV_VAR} overrides the recorded value for one shell without "
            "changing the file."
        ),
    )
    # Exclusive because "set it to this, and also unset it" has no answer worth
    # guessing at, and picking one silently would write the opposite of what
    # half the command asked for.
    captures_setting = configure.add_mutually_exclusive_group()
    captures_setting.add_argument(
        "--set-captures-dir",
        type=Path,
        metavar="DIR",
        help=(
            f"record DIR as the default captures directory, written as {CAPTURES_KEY} under "
            f"[{CAPTURES_TABLE}] in {config_path()}. Stored expanded and absolute; every "
            "other line of the file, comments included, is preserved"
        ),
    )
    captures_setting.add_argument(
        "--unset-captures-dir",
        action="store_true",
        help="remove the recorded captures directory; commands return to their own defaults",
    )
    captures_setting.add_argument(
        "--set-depth-band",
        nargs=2,
        type=float,
        metavar=("NEAR", "FAR"),
        help=(
            f"record the registration depth band, written as {DEPTH_BAND_KEY} under "
            f"[{REGISTRATION_TABLE}] in {config_path()}: the interval the SUBJECT occupies, "
            "in the deprojection's scale (millimetres on this unit). reconstruct, "
            "tools/target_gate.py and the desktop application all read it"
        ),
    )
    captures_setting.add_argument(
        "--unset-depth-band",
        action="store_true",
        help="remove the recorded depth band; registration returns to the sensor's own 60-300",
    )
    captures_setting.add_argument(
        "--set-depth-exposure",
        type=float,
        metavar="MS",
        help=(
            f"record the capture depth exposure, written as {DEPTH_EXPOSURE_KEY} under "
            f"[{CAPTURES_TABLE}] in {config_path()}: whole milliseconds from 7 to 20, where 20 "
            "is the scanner's power-on value and sends no control. The desktop application and "
            f"sweep read it (sweep's --exposure-ms wins); with none recorded they use "
            f"{DEFAULT_DEPTH_EXPOSURE_MS} ms"
        ),
    )
    captures_setting.add_argument(
        "--unset-depth-exposure",
        action="store_true",
        help=(
            "remove the recorded depth exposure; the desktop application and sweep return to "
            f"the default {DEFAULT_DEPTH_EXPOSURE_MS} ms"
        ),
    )
    captures_setting.add_argument(
        "--set-depth-frame-time",
        type=float,
        metavar="MS",
        help=(
            f"record the capture depth frame time, written as {DEPTH_FRAME_TIME_KEY} under "
            f"[{CAPTURES_TABLE}]: whole milliseconds from 7 to 20. It sets the delivery rate "
            "(about 4.6 frames a second at 20, 9 at 10); an exposure longer than it is cut to "
            "it. The desktop application and sweep read it (sweep's --frame-time-ms wins); "
            f"with none recorded they use the power-on {DEFAULT_DEPTH_FRAME_TIME_MS} ms"
        ),
    )
    captures_setting.add_argument(
        "--unset-depth-frame-time",
        action="store_true",
        help=(
            "remove the recorded depth frame time; the desktop application and sweep return "
            f"to the power-on {DEFAULT_DEPTH_FRAME_TIME_MS} ms"
        ),
    )
    configure.add_argument("--json", action="store_true", help="emit JSON instead of text")
    configure.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    configure.set_defaults(func=_cmd_config)

    doctor = sub.add_parser("doctor", help="diagnose the attached scanner")
    add_roots(doctor)
    doctor.add_argument("--json-out", type=Path, help="also write the JSON report to this path")
    doctor.add_argument(
        "--reference-probe",
        action="store_true",
        help="opt in to running the external vendor-SDK reference probe (touches hardware)",
    )
    doctor.add_argument("--serial", help="target this USB serial (default: first device found)")
    doctor.add_argument("--sdk-root", type=Path, help="path to the external SDK's 3DCamera dir")
    doctor.add_argument("--probe-binary", type=Path, help="path to the built reference probe")
    doctor.add_argument(
        "--probe-timeout",
        type=float,
        default=DEFAULT_PROBE_TIMEOUT_S,
        help=f"hard wall-clock budget for the probe, max {MAX_PROBE_TIMEOUT_S}s",
    )
    doctor.add_argument("--probe-json-out", type=Path, help="write raw probe JSON here")
    doctor.add_argument("--sdk-manifest", type=Path, default=DEFAULT_MANIFEST)
    doctor.add_argument(
        "--allow-unverified-sdk",
        action="store_true",
        help="run the probe even if the SDK hashes do not match the pinned manifest",
    )
    doctor.set_defaults(func=_cmd_doctor)

    listing = sub.add_parser("list", help="list attached matching devices")
    add_roots(listing)
    listing.set_defaults(func=_cmd_list)

    trace = sub.add_parser(
        "trace",
        help="decode a recorded usbfs trace (offline; no device or SDK needed)",
        description=(
            "Validate and summarize a trace written by reference/tracer. This is a "
            "pure file read: it never opens a device, never runs the vendor SDK, and "
            "never sends anything to the scanner."
        ),
    )
    trace.add_argument("path", type=Path, help="path to the recorded trace file")
    trace.add_argument("--json", action="store_true", help="emit JSON instead of text")
    trace.add_argument("--json-out", type=Path, help="also write the JSON report to this path")
    trace.set_defaults(func=_cmd_trace)

    firmware = sub.add_parser(
        "firmware-version",
        help="read the scanner's firmware/algorithm version over usbfs (opt-in)",
        description=(
            "Issue the single owned, read-only USB control request "
            f"(bmRequestType=0x{FIRMWARE_ALGORITHM_VERSION_READ.request_type:02x}, "
            f"bRequest=0x{FIRMWARE_ALGORITHM_VERSION_READ.request:02x}, "
            f"wValue=0x{FIRMWARE_ALGORITHM_VERSION_READ.value:04x}, "
            f"wIndex=0x{FIRMWARE_ALGORITHM_VERSION_READ.index:04x}, "
            f"wLength={FIRMWARE_ALGORITHM_VERSION_READ.length}) and validate the reply "
            "against the versions the vendor SDK already reported for this unit. "
            "This is the only request the command can send: there is no way to vary "
            "the setup packet, no write, no interface claim or detach, and no reset. "
            "Without --execute nothing is opened and the command only describes what "
            "it would do."
        ),
    )
    add_roots(firmware)
    firmware.add_argument(
        "--serial",
        help="target this exact USB serial (default: the sole attached scanner)",
    )
    firmware.add_argument(
        "--execute",
        action="store_true",
        help="opt in to actually opening the usbfs node and performing the one read",
    )
    firmware.add_argument(
        "--detach-uvcvideo-from-interface-0",
        action="store_true",
        help=(
            "TEMPORARILY DETACH the uvcvideo kernel driver from interface 0, claim it, "
            "perform the same one read, then release and reconnect the driver. Requires "
            "an explicit --serial. This is the only mode that mutates kernel driver "
            "binding; without --execute it only checks the preconditions."
        ),
    )
    firmware.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    firmware.set_defaults(func=_cmd_firmware_version)

    inited = sub.add_parser(
        "inited-sequence",
        help=(
            f"reproduce the SDK-observed {INITED_PATH} exchange on entity {ENTITY_ID} "
            "(opt-in; WRITES to the scanner)"
        ),
        description=(
            "Issue, exactly once and in order, the four 60-byte transfers the vendor SDK "
            f"was observed performing for {INITED_PATH}: a SET_CUR carrying opcode 0x01 and "
            f"that path, two GET_CUR reads, and a clearing SET_CUR of 60 zero bytes - all to "
            f"entity {ENTITY_ID} on interface {OWNED_INTERFACE}, inside the same fixed "
            "detach/claim/release/reconnect lifecycle as firmware-version. This is the only "
            "command in this project that writes to the scanner, and these four transfers are "
            "the only thing it can write: there is no flag for a path, a selector, an entity, "
            "an interface, a length, a timeout or a repetition. The clearing write is protocol "
            "cleanup and is attempted once even if a read fails or the process is interrupted. "
            "Without --execute-write-sequence nothing is opened and nothing is sent."
        ),
    )
    add_roots(inited)
    inited.add_argument(
        "--serial",
        help="target this exact USB serial (required by --execute-write-sequence)",
    )
    inited.add_argument(
        "--execute-write-sequence",
        action="store_true",
        help=(
            "opt in to actually WRITING to the scanner: detach uvcvideo from interface 0, "
            f"claim it, send the {INITED_PATH} SET_CUR, perform the two reads, send the "
            "clearing SET_CUR, then release and reconnect the driver. Requires --serial."
        ),
    )
    inited.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    inited.set_defaults(func=_cmd_inited_sequence)

    intrinsics = sub.add_parser(
        "depth-intrinsics",
        help=(
            f"read the factory depth intrinsics key {INTRINSICS_KEY} once "
            "(opt-in; WRITES the key to the scanner)"
        ),
        description=(
            "Perform, exactly once, the bounded three-transfer libuvcReadFile exchange the "
            f"vendor firmware serves for {INTRINSICS_KEY}: a SET_CUR carrying opcode 0x01 and "
            f"that key, at most {MAX_GET_TRANSFERS} length-prefixed GET_CUR result reads, and a "
            f"clearing SET_CUR of 60 zero bytes - all to entity {ENTITY_ID} on interface "
            f"{OWNED_INTERFACE}, inside the same fixed detach/claim/release/reconnect lifecycle "
            "as inited-sequence. This is not a file reader: the key is a compile-time constant, "
            "and there is no flag for a path, a selector, an entity, an interface, a length, a "
            "timeout, a cap, a capacity or a repetition. The assembled bytes are reported in "
            "full as the primary evidence; only a complete 40-byte blob is additionally parsed "
            "as the vendor Intrinsics record, and only a run whose clearing write and driver "
            "handback both succeeded offers it as calibration. Without "
            "--execute-calibration-read nothing is opened and nothing is sent."
        ),
    )
    add_roots(intrinsics)
    intrinsics.add_argument(
        "--serial",
        help="target this exact USB serial (required by --execute-calibration-read)",
    )
    intrinsics.add_argument(
        "--execute-calibration-read",
        action="store_true",
        help=(
            "opt in to actually WRITING to the scanner: detach uvcvideo from interface 0, "
            f"claim it, send the {INTRINSICS_KEY} SET_CUR, perform the bounded result reads, "
            f"send the clearing SET_CUR, then release and reconnect the driver. Requires "
            f"--serial, and refuses any serial but {AUTHORIZED_SERIAL}."
        ),
    )
    intrinsics.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    intrinsics.set_defaults(func=_cmd_depth_intrinsics)

    rgb_exposure_extension = sub.add_parser(
        "rgb-exposure-extension",
        allow_abbrev=False,
        help="describe or read the fixed RGB exposure extension state (read-only opt-in)",
        description=(
            "Describe the MINI SDK's separate RGB exposure extension state. The default is "
            "a completely inert offline plan: no backend is constructed, no device is "
            "resolved or opened, and no ioctl is sent. The exact opt-in performs one and "
            "only one fixed UVC GET_CUR: bmRequestType=0xa1, bRequest=0x81, wValue=0x1200, "
            "wIndex=0x0400, wLength=60, timeout 1000 ms, through the shared interface-0 "
            "detach/claim/release/reconnect lifecycle. There is no SET, retry, second read, "
            "V4L2 path or caller-controlled setup field. Physical execution is separately "
            "authorized only for the exact serial and is not claimed by this offline task."
        ),
    )
    add_roots(rgb_exposure_extension)
    rgb_exposure_extension.add_argument(
        "--serial",
        help=("target this exact USB serial (required by --execute-rgb-exposure-extension-read)"),
    )
    rgb_exposure_extension.add_argument(
        "--execute-rgb-exposure-extension-read",
        action="store_true",
        help=(
            "opt in to one fixed read for serial "
            f"{RGB_EXPOSURE_EXTENSION_AUTHORIZED_SERIAL}; no SET or retry"
        ),
    )
    rgb_exposure_extension.add_argument(
        "--json-out", type=Path, help="also write the JSON result to this path"
    )
    rgb_exposure_extension.set_defaults(func=_cmd_rgb_exposure_extension)

    rgb_exposure_length = sub.add_parser(
        "rgb-exposure-length",
        allow_abbrev=False,
        help="describe or read the fixed RGB extension GET_LEN (read-only opt-in)",
        description=(
            "Describe the MINI's fixed UVC GET_LEN boundary. The default is completely "
            "inert: no backend is constructed, no device is resolved or opened, and no "
            "ioctl is sent. The exact opt-in performs one and only one fixed request: "
            "bmRequestType=0xa1, bRequest=0x85, wValue=0x1200, wIndex=0x0400, "
            "wLength=2, timeout 1000 ms, through the shared interface-0 lifecycle. "
            "There is no exposure or other setting change, retry, second transfer, "
            "V4L2 path or caller-controlled setup field. Scanner-030 already ran "
            "this boundary once and completed its separate immutable blue-light-off "
            "finalizer; every new physical invocation must perform its own finalizer "
            "and clean restoration."
        ),
    )
    add_roots(rgb_exposure_length)
    rgb_exposure_length.add_argument(
        "--serial",
        help=("target this exact USB serial (required by --execute-rgb-exposure-length-read)"),
    )
    rgb_exposure_length.add_argument(
        "--execute-rgb-exposure-length-read",
        action="store_true",
        help=(
            "opt in to one fixed GET_LEN for serial "
            f"{RGB_EXPOSURE_LENGTH_AUTHORIZED_SERIAL}; no exposure/other setting or retry"
        ),
    )
    rgb_exposure_length.add_argument(
        "--json-out", type=Path, help="also write the JSON result to this path"
    )
    rgb_exposure_length.set_defaults(func=_cmd_rgb_exposure_length)

    rgb_exposure_info = sub.add_parser(
        "rgb-exposure-info",
        allow_abbrev=False,
        help="describe or read the fixed RGB extension GET_INFO (read-only opt-in)",
        description=(
            "Describe the MINI's fixed UVC GET_INFO boundary. The default is completely "
            "inert: no backend is constructed, no device is resolved or opened, and no "
            "ioctl is sent. The exact opt-in performs one and only one fixed request: "
            "bmRequestType=0xa1, bRequest=0x86, wValue=0x1200, wIndex=0x0400, "
            "wLength=1, timeout 1000 ms, through the shared interface-0 lifecycle. "
            "There is no setting change, retry, second transfer, V4L2 path or "
            "caller-controlled setup field. A later physical task must perform its "
            "separate immutable blue-light-off finalizer."
        ),
    )
    add_roots(rgb_exposure_info)
    rgb_exposure_info.add_argument(
        "--serial",
        help=("target this exact USB serial (required by --execute-rgb-exposure-info-read)"),
    )
    rgb_exposure_info.add_argument(
        "--execute-rgb-exposure-info-read",
        action="store_true",
        help=(
            "opt in to one fixed GET_INFO for serial "
            f"{RGB_EXPOSURE_INFO_AUTHORIZED_SERIAL}; no setting or retry"
        ),
    )
    rgb_exposure_info.add_argument(
        "--json-out", type=Path, help="also write the JSON result to this path"
    )
    rgb_exposure_info.set_defaults(func=_cmd_rgb_exposure_info)

    scale = sub.add_parser(
        "depth-scale",
        # No prefix matching: the execute flag must be typed in full. argparse
        # would otherwise accept a bare "--execute" as an abbreviation of
        # --execute-depth-scale-read, and a flag that arms a write to the
        # scanner should not be reachable by a prefix that means something else
        # on a sibling command.
        allow_abbrev=False,
        help=(
            f"read the vendor depth-scale property 0x{DEPTH_SCALE_PROPERTY_ID:03x} once "
            "(opt-in; WRITES the property id to the scanner)"
        ),
        description=(
            "Perform, exactly once, the bounded two-transfer libuvcReadValueExtension exchange "
            f"the vendor firmware serves for property 0x{DEPTH_SCALE_PROPERTY_ID:03x}: a 4-byte "
            f"SET_CUR carrying {PROPERTY_PAYLOAD.hex()} and one {RESULT_LENGTH}-byte GET_CUR "
            f"reply, both to entity {ENTITY_ID} selector 0x{PROPERTY_SELECTOR:02x} on interface "
            f"{OWNED_INTERFACE}, inside the same fixed detach/claim/release/reconnect lifecycle "
            "as depth-intrinsics. This is not a property reader: the id is a compile-time "
            "constant, and there is no flag for an id, a selector, an entity, an interface, a "
            "length, a timeout or a repetition. There is no protocol-clear transfer, because "
            "the vendor primitive has none. The reply is reported in full as the primary "
            f"evidence; only an exact {RESULT_LENGTH}-byte reply carrying marker 4 and a "
            "positive int32 denominator yields a scale, and only a run whose driver handback "
            "succeeded offers it. The scalar's physical unit is unknown from this evidence. "
            "Without --execute-depth-scale-read nothing is opened and nothing is sent."
        ),
    )
    add_roots(scale)
    scale.add_argument(
        "--serial",
        help="target this exact USB serial (required by --execute-depth-scale-read)",
    )
    scale.add_argument(
        "--execute-depth-scale-read",
        action="store_true",
        help=(
            "opt in to actually WRITING to the scanner: detach uvcvideo from interface 0, "
            f"claim it, send the 4-byte 0x{DEPTH_SCALE_PROPERTY_ID:03x} SET_CUR, read the one "
            f"{RESULT_LENGTH}-byte reply, then release and reconnect the driver. Requires "
            f"--serial, and refuses any serial but {DEPTH_SCALE_AUTHORIZED_SERIAL}."
        ),
    )
    scale.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    scale.set_defaults(func=_cmd_depth_scale)

    frame = sub.add_parser(
        "depth-frame",
        # No prefix matching: the execute flag must be typed in full, for the
        # same reason depth-scale disables it - a bare "--execute" means
        # something else on a sibling command and must not arm this one.
        allow_abbrev=False,
        help=(
            f"capture one raw {FOURCC!r} {FRAME_WIDTH}x{FRAME_HEIGHT} depth frame through "
            "uvcvideo (opt-in; STARTS a stream on the scanner)"
        ),
        description=(
            "Attempt, exactly once, one bounded V4L2/MMAP capture of a single raw depth "
            f"frame from the {CAPTURE_ROLE} capture node, which is resolved from the USB "
            "interface string descriptor and the V4L2 node index - never from a /dev/videoN "
            f"number and never from a caller-supplied path. The mode is fixed at {FOURCC!r} "
            f"{FRAME_WIDTH}x{FRAME_HEIGHT}; there is no flag for a format, a size, a frame "
            "rate, a buffer count, a timeout, a retry or a control. The lifecycle is "
            "QUERYCAP, G_FMT, one S_FMT, one REQBUFS for "
            f"{REQUESTED_BUFFERS} MMAP buffers, QUERYBUF/mmap/QBUF for each, one STREAMON, "
            f"one poll of at most {CAPTURE_DEADLINE_S}s and at most one DQBUF - then "
            "STREAMOFF, unmap, REQBUFS(0) and close, each exactly once, under a shield "
            f"neither SIGINT nor SIGTERM can abort. {EXPECTED_INTERFACE_DRIVER} stays bound "
            "throughout: no usbfs claim, no interface detach, no vendor or HID transfer. A "
            "dequeued frame is written to a local directory with its SHA-256; a zero-frame "
            "timeout is reported in full as a bounded result rather than retried. No "
            "calibration, scale or metric unit is applied to the bytes. Without "
            "--execute-depth-frame-capture nothing is opened."
        ),
    )
    add_roots(frame)
    frame.add_argument(
        "--serial",
        help="target this exact USB serial (required by --execute-depth-frame-capture)",
    )
    frame.add_argument(
        "--execute-depth-frame-capture",
        action="store_true",
        help=(
            "opt in to actually STREAMING from the scanner: open the resolved depth capture "
            f"node, negotiate {FOURCC!r} {FRAME_WIDTH}x{FRAME_HEIGHT}, map and queue "
            f"{REQUESTED_BUFFERS} buffers, start the stream and wait once for at most "
            f"{CAPTURE_DEADLINE_S}s for one frame. Requires --serial, and refuses any "
            f"serial but {DEPTH_FRAME_AUTHORIZED_SERIAL}."
        ),
    )
    frame.add_argument(
        "--output-dir",
        type=Path,
        help=(
            "where to write the raw frame and its tightly packed copy. Shapes only local "
            "evidence, never the hardware. Default: "
            f"{default_dir(DEPTH_PROFILE.name, DEFAULT_OUTPUT_DIR)}"
        ),
    )
    frame.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    frame.add_argument(
        "--session-dir",
        type=Path,
        help=(
            "record this capture into a scan session manifest at this directory "
            "(created if absent, continued if present). Only takes effect with "
            "--execute-depth-frame-capture, and only once a whole frame has been "
            "preserved and re-hashed off disk; a failed or short capture is still "
            "recorded, as a failed stage."
        ),
    )
    frame.set_defaults(func=_cmd_depth_frame)

    rgb = sub.add_parser(
        "rgb-frame",
        # No prefix matching, for the same reason depth-frame disables it: the
        # execute flag must be typed in full, and no abbreviation of one
        # command's opt-in may ever arm another's.
        allow_abbrev=False,
        help=(
            f"capture one {RGB_FOURCC!r} {RGB_FRAME_WIDTH}x{RGB_FRAME_HEIGHT} RGB frame "
            "through uvcvideo (opt-in; STARTS a stream on the scanner)"
        ),
        description=(
            "Attempt, exactly once, one bounded V4L2/MMAP capture of a single compressed "
            f"frame from the {RGB_ROLE} capture node, which is resolved from the USB "
            "interface string descriptor and the V4L2 node index - never from a /dev/videoN "
            "number and never from a caller-supplied path. This is the same engine, the "
            "same nine ioctls and the same shielded cleanup the depth-frame command uses; "
            f"only the fixed profile differs. The mode is {RGB_FOURCC!r} "
            f"{RGB_FRAME_WIDTH}x{RGB_FRAME_HEIGHT}, the only mode this camera advertises, "
            "at the descriptor's own default interval - no VIDIOC_S_PARM is issued, so the "
            "frame rate is quoted from the descriptor and never claimed as measured. There "
            "is no flag for a format, a size, a frame rate, a buffer count, a timeout, a "
            "retry, a JPEG quality or a control. The dequeued payload is inspected "
            "structurally - SOI, marker segments, byte stuffing, restart markers, the SOF's "
            "own declared size, a terminal EOI - without decoding a single pixel, and is "
            f"written verbatim to {RGB_ARTIFACT_NAME} with its SHA-256 whether or not it "
            "turns out to be well-formed. Nothing is decoded, resized or colour-corrected, "
            "and no colour accuracy, white balance or synchronisation with the depth camera "
            f"is claimed. Without {RGB_EXECUTE_FLAG} nothing is opened."
        ),
    )
    add_roots(rgb)
    rgb.add_argument(
        "--serial",
        help=f"target this exact USB serial (required by {RGB_EXECUTE_FLAG})",
    )
    rgb.add_argument(
        RGB_EXECUTE_FLAG,
        action="store_true",
        help=(
            "opt in to actually STREAMING from the scanner: open the resolved RGB capture "
            f"node, negotiate {RGB_FOURCC!r} {RGB_FRAME_WIDTH}x{RGB_FRAME_HEIGHT}, map and "
            f"queue {RGB_REQUESTED_BUFFERS} buffers (the descriptor asks for "
            f"{RGB_DESCRIPTOR_FRAME_BUFFER_BYTES} B each; uvcvideo was measured allocating "
            f"{RGB_MEASURED_DRIVER_SIZEIMAGE_BYTES} B each, which is the fixed per-buffer "
            f"ceiling and at most {RGB_MAX_TOTAL_MAPPED_BYTES} B mapped in total), start "
            "the stream and wait once "
            f"for at most {RGB_CAPTURE_DEADLINE_S}s for one frame. Requires --serial, and "
            f"refuses any serial but {DEPTH_FRAME_AUTHORIZED_SERIAL}."
        ),
    )
    rgb.add_argument(
        "--output-dir",
        type=Path,
        help=(
            f"where to write {RGB_ARTIFACT_NAME}. Shapes only local evidence, never the "
            f"hardware. Default: {default_dir(RGB_PROFILE.name, RGB_DEFAULT_OUTPUT_DIR)}"
        ),
    )
    rgb.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    rgb.add_argument(
        "--session-dir",
        type=Path,
        help=(
            "record this capture into a scan session manifest at this directory "
            f"(created if absent, continued if present). Only takes effect with "
            f"{RGB_EXECUTE_FLAG}, and only once a whole frame has been preserved and "
            "re-hashed off disk; a failed or short capture is still recorded, as a "
            "failed stage."
        ),
    )
    rgb.set_defaults(func=_cmd_rgb_frame)

    rgb_controls = sub.add_parser(
        "rgb-controls",
        allow_abbrev=False,
        help="describe or read the fixed standard RGB V4L2 controls (read-only opt-in)",
        description=(
            "Inventory the fixed standard exposure, gain and white-balance controls exposed "
            "by the RGB uvcvideo node. The default is inert and performs no discovery, open "
            "or ioctl. With the exact opt-in and authorized serial, it resolves the RGB node "
            "by stable identity, opens it read-only, issues one QUERYCTRL per fixed control "
            "and at most one G_CTRL for each readable scalar/menu control, then closes once. "
            "It never changes a control, enumerates menus, negotiates a format or starts a "
            "stream; the vendor RGB exposure extension is outside this command."
        ),
    )
    add_roots(rgb_controls)
    rgb_controls.add_argument(
        "--serial",
        help=f"target this exact USB serial (required by {RGB_CONTROLS_EXECUTE_OPT_IN})",
    )
    rgb_controls.add_argument(
        RGB_CONTROLS_EXECUTE_OPT_IN,
        dest="read_rgb_controls",
        action="store_true",
        help=(
            "opt in to one read-only RGB control inventory; requires --serial "
            f"{RGB_CONTROLS_AUTHORIZED_SERIAL}"
        ),
    )
    rgb_controls.add_argument(
        "--json-out", type=Path, help="also write the JSON result to this path"
    )
    rgb_controls.set_defaults(func=_cmd_rgb_controls)

    paired = sub.add_parser(
        "paired-capture",
        allow_abbrev=False,
        help="dry-run the bounded depth-first/RGB-second paired capture plan",
        description=(
            "Run the exact bounded experiment derived from the pinned 3DViewer ordering. "
            "The default is offline and opens nothing; execution requires the exact opt-in "
            "and authorized serial."
        ),
    )
    paired.add_argument("--json", action="store_true", help="emit JSON instead of text")
    paired.add_argument("--json-out", type=Path, help="also write the plan to this path")
    paired.add_argument(
        "--output-dir",
        type=Path,
        help=(
            "local evidence directory for an opted-in paired run. Default: "
            f"{default_dir(PAIRED_CAPTURE_SUBDIR, NO_DEFAULT_OUTPUT_DIR)}"
        ),
    )
    paired.add_argument("--serial", help="required exact scanner serial for execution")
    paired.add_argument(
        paired_capture.EXECUTE_OPT_IN,
        dest="start_depth_first_rgb_second",
        action="store_true",
        help=(
            "explicitly opt in to starting both streams; requires --serial "
            f"{paired_capture.AUTHORIZED_SERIAL}"
        ),
    )
    paired.set_defaults(func=_cmd_paired_capture)

    series = sub.add_parser(
        "paired-rgb-series",
        allow_abbrev=False,
        help="dry-run the bounded multi-frame depth-first/RGB-series diagnostic",
        description=(
            "Run the fixed depth-first paired RGB-series diagnostic. The default is offline "
            "and opens nothing; execution requires the exact opt-in, authorized serial and "
            "an output directory - either --output-dir or a recorded captures directory "
            "(scanner3d config --set-captures-dir DIR), never a guess."
        ),
    )
    series.add_argument("--json", action="store_true", help="emit JSON instead of text")
    series.add_argument("--json-out", type=Path, help="also write the result to this path")
    series.add_argument(
        "--output-dir",
        type=Path,
        help=(
            "local evidence directory for execution. Default: "
            f"{default_dir(PAIRED_SERIES_SUBDIR, NO_DEFAULT_OUTPUT_DIR)}"
        ),
    )
    series.add_argument("--serial", help="required exact scanner serial for execution")
    series.add_argument(
        "--read-rgb-controls-during-series",
        action="store_true",
        dest="read_rgb_controls_during_series",
        help=(
            "read gain, exposure-auto and exposure-absolute once at each bounded series point; "
            "requires the exact series opt-in"
        ),
    )
    series.add_argument(
        paired_capture.RGB_SERIES_EXECUTE_OPT_IN,
        dest="start_depth_first_rgb_series",
        action="store_true",
        help=(
            "opt in to one depth-first stream and the fixed finite RGB series; requires --serial "
            f"{paired_capture.AUTHORIZED_SERIAL}"
        ),
    )
    series.set_defaults(func=_cmd_paired_rgb_series)
    session = sub.add_parser(
        "session",
        allow_abbrev=False,
        help="inspect a scan session manifest offline",
        description=(
            "Read a scan session's versioned manifest and report its state, stages, "
            "counters, artifacts and limitations. Entirely offline: it opens no device, "
            "runs no SDK probe and writes nothing. --verify re-hashes every recorded "
            "artifact, so a session that lost or gained bytes cannot read as intact."
        ),
    )
    session.add_argument("path", type=Path, help="a session directory, or a manifest.json path")
    session.add_argument("--json", action="store_true", help="emit the manifest as JSON")
    session.add_argument("--verify", action="store_true", help="re-hash every recorded artifact")
    session.add_argument(
        "--redact",
        action="store_true",
        help="replace identifying values, for a shareable support report",
    )
    session.set_defaults(func=_cmd_session)

    to_ply = sub.add_parser(
        DEPTH_FRAME_TO_PLY_COMMAND,
        allow_abbrev=False,
        help="convert a captured raw depth frame on disk into a PLY point cloud (offline)",
        description=(
            f"Deproject one previously captured {EXPECTED_FRAME_BYTES}-byte {FOURCC!r} "
            f"{FRAME_WIDTH}x{FRAME_HEIGHT} depth frame into camera-frame points and write "
            "them as a PLY. This is a file-to-file transform and nothing else: it resolves "
            "no scanner, opens no device node and runs no vendor-SDK probe, so it can be "
            "run with the hardware unplugged and on a frame captured months ago. Every "
            "calibration input is required on the command line, because this command "
            "carries no unit's fx, fy, cx, cy or depth scale as a default: applying numbers "
            "the caller never stated is exactly how an unvalidated cloud comes to look "
            "calibrated. NOTHING it writes is metrically validated. No physical measurement "
            "in this repository has related a converted distance to a millimetre, a metre "
            "or any other length, and the factory depth scalar's own physical unit is "
            "unproven, so the coordinates are unitless numbers. That refusal to claim a "
            "unit, and every other limitation of the conversion, is written into the PLY "
            "header, which is the only place a consumer of the file will ever find it."
        ),
    )
    to_ply.add_argument(
        "path", type=Path, help="the captured raw depth frame to convert (read, never written)"
    )
    to_ply.add_argument(
        "output", type=Path, help="the PLY to create; an existing name is refused, never replaced"
    )
    to_ply.add_argument(
        "--fx",
        type=float,
        required=True,
        help=(
            "focal length in x, in pixels of the intrinsics record's own frame. Required: "
            "this command has no default for it and will not read one from a device"
        ),
    )
    to_ply.add_argument(
        "--fy", type=float, required=True, help="focal length in y, in the same pixels (required)"
    )
    to_ply.add_argument(
        "--cx",
        type=float,
        required=True,
        help="principal point column, in the same pixels; x = 0 lands on it (required)",
    )
    to_ply.add_argument(
        "--cy",
        type=float,
        required=True,
        help="principal point row, in the same pixels; y = 0 lands on it (required)",
    )
    to_ply.add_argument(
        "--depth-scale",
        type=float,
        required=True,
        help=(
            "the scalar each raw uint16 sample is multiplied by. Required, and its physical "
            f"unit is not established by anything here: {UNIT_DISCLAIMER}"
        ),
    )
    to_ply.add_argument(
        "--calibration-source",
        required=True,
        help=(
            "where the numbers above came from, in your own words (a device read, a stored "
            "blob, a guess). Required: the PLY header records it, and a blank source would "
            "read as 'no calibration was applied' rather than as 'nobody said'"
        ),
    )
    to_ply.add_argument(
        "--intrinsics-width",
        type=int,
        default=FRAME_WIDTH,
        help=(
            "the raster fx, fy, cx and cy are in pixels of; defaults to the frame's own "
            f"{FRAME_WIDTH}. A record for another raster is converted as asked and the "
            "mismatch is reported, never rescaled"
        ),
    )
    to_ply.add_argument(
        "--intrinsics-height",
        type=int,
        default=FRAME_HEIGHT,
        help=f"the rows those values are in pixels of; defaults to the frame's own {FRAME_HEIGHT}",
    )
    to_ply.add_argument(
        "--intrinsics-sha256",
        help=(
            "a SHA-256 hex digest of the calibration blob these values were read from, for "
            "the header. Omitted means 'none recorded'; a string that is not a digest is refused"
        ),
    )
    to_ply.add_argument(
        "--assume-unit",
        help=(
            "state what raw * depth-scale is ASSUMED to measure. Omitted, the file says a "
            "unit is declined rather than naming one, which is the only honest default: "
            "nothing here has validated any distance, whatever you pass"
        ),
    )
    to_ply.add_argument(
        "--ply-format",
        type=PlyFormat,
        choices=list(PlyFormat),
        default=PlyFormat.BINARY_LITTLE_ENDIAN,
        help="PLY encoding to write (default: binary_little_endian)",
    )
    to_ply.add_argument("--json", action="store_true", help="emit JSON instead of text")
    to_ply.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    to_ply.set_defaults(func=_cmd_depth_frame_to_ply)

    sweep = sub.add_parser(
        SWEEP_COMMAND,
        help="capture a continuous sweep of depth frames to a directory "
        "(opt-in; STARTS a stream on the scanner)",
        description=(
            "Stream depth frames while the object or the scanner moves. Continuous "
            "capture is what makes registration work: measured on this hardware, "
            "large angular steps make alignment fail silently, while a streamed "
            "sweep at about 2 degrees per frame does not. Come back around to "
            "where you started - a path that revisits its own viewpoints is the "
            "only thing that lets drift be detected and corrected afterwards."
        ),
    )
    sweep.add_argument(
        "output",
        type=Path,
        nargs="?",
        help=(
            "directory to write raw frames into. Default: "
            f"{default_dir(SWEEP_SUBDIR_PREFIX, '')}, created fresh so one sweep "
            "cannot overwrite another"
            if captures_root is not None
            else "directory to write raw frames into. Required until a captures directory "
            "is recorded with 'scanner3d config --set-captures-dir DIR', after which "
            "each sweep gets a dated directory of its own under it"
        ),
    )
    sweep.add_argument(
        "--frames", type=int, default=1250, help="frames to DELIVER before stopping (default 1250)"
    )
    sweep.add_argument(
        "--decimate",
        type=int,
        default=3,
        help="keep one frame in N (default 3, giving about 2 degrees per kept frame "
        "on a turntable running one revolution in two minutes)",
    )
    sweep.add_argument("--serial", help="scanner serial to target")
    sweep.add_argument(
        "--rgb",
        action="store_true",
        help="also save colour frames, for texturing. They arrive at about half "
        "the depth rate, so there is not one per depth frame; colour-index.json "
        "records which depth frame each followed",
    )
    sweep.add_argument(
        "--duration", type=float, default=400.0, help="hard stop after this many seconds"
    )
    sweep.add_argument(
        "--exposure-ms",
        type=float,
        metavar="MS",
        help=(
            "depth exposure in whole milliseconds, 7 to 20, no longer than the frame time. "
            "Leaving this out uses depth_exposure_ms from the config file, or "
            f"{DEFAULT_DEPTH_EXPOSURE_MS} ms when that states nothing (with --rgb, or a --frames "
            "too large to leave room for the settle, the sweep then keeps the power-on exposure "
            "and says so). 20 (the power-on value) sends no control at all, not even a "
            "read. A shorter value waits 6 s for a stable USB identity and is refused unless "
            "the scanner then reads back 20/20 ms; it "
            "is then written on the streaming descriptor at the first frame and read back, the "
            "next 12 frames and at least 1 s are discarded (extra to --frames, which counts the "
            "frames delivered after them), and 20 ms is written back and read "
            "back in the same stream before it stops, then read again once the scanner has "
            "re-enumerated. The outcome goes in the project file and depth-exposure.json; a "
            "restoration that cannot be verified exits 9. Named here, not combinable with --rgb"
        ),
    )
    sweep.add_argument(
        "--frame-time-ms",
        type=float,
        metavar="MS",
        help=(
            "depth frame time in whole milliseconds, 7 to 20 (default 20, the power-on value). "
            "Delivery rate follows the frame time, not the exposure: about 4.6 frames a second "
            "at 20 ms, 9 at 10 ms, 13 at 7 ms. A shorter frame time is written with the "
            "exposure, after it, under the same settle, readback and restoration as "
            "--exposure-ms; 20 ms is restored frame time first. The exposure may not exceed it: "
            "a configured or default exposure that would is cut to the frame time and said so, "
            "a named one is refused. Not combinable with --rgb"
        ),
    )
    sweep.add_argument("--json", action="store_true", help="emit JSON instead of text")
    sweep.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    sweep.set_defaults(func=_cmd_sweep)

    recon = sub.add_parser(
        RECONSTRUCT_COMMAND,
        help="register a captured sweep and report held-out closure error (offline)",
        description=(
            "Register a directory of captured frames and score the result against "
            "evidence the optimiser was never given. Half the revisited viewpoints "
            "are withheld and used only to measure the answer, because a pipeline "
            "scored on constraints it was fitted to will report success on a scan "
            "that is badly wrong - measured on real data, a trajectory 65 degrees "
            "out reported healthy alignment rmse, full frame overlap and good "
            "self-consistency. This command resolves no scanner and opens no "
            "device node."
        ),
    )
    recon.add_argument(
        "frames",
        type=Path,
        help="the capture: its folder of raw depth frames, its scan.scanner3d project file, "
        "or any frame inside it",
    )
    recon.add_argument(
        "--stride",
        type=int,
        default=1,
        help="use one frame in N (default 1). On a capture that was paused and repositioned, "
        "the stride is applied within each segment separately and every frame a recorded "
        "relocalization bridge relates is kept, so a boundary can never be strided away",
    )
    recon.add_argument(
        "--backend",
        default="auto",
        help="compute backend: auto, python, numpy or scipy (default auto)",
    )
    recon.add_argument(
        "--workers", type=int, default=1, help="processes for pairwise alignment (default 1)"
    )
    recon.add_argument(
        "--point-to-point",
        action="store_true",
        help="use point-to-point matching instead of point-to-plane. Measured on a "
        "real capture, point-to-point drifted 14.4 degrees per lap where "
        "point-to-plane drifted 2.6",
    )
    recon.add_argument(
        "--no-robust",
        action="store_true",
        help="do not reject closure constraints that disagree with the consensus",
    )
    recon.add_argument(
        "--no-turntable",
        action="store_true",
        help="register frame by frame even when the frames repeat as a full turn of a "
        "turntable. By default a capture that proves a turn is registered as one axis and "
        "one rate (scanner3d.turntable), which holds where the frame-by-frame chain wanders",
    )
    recon.add_argument(
        "--dense-fit",
        action="store_true",
        help="place each frame by the dense fit on the depth images (scanner3d.dense_fit) "
        "instead of the fit on thinned clouds, with revisits offered by the chain and "
        "verified by the same fit. Off by default: it is under test, takes seconds a frame, "
        "and applies only where frames are registered one by one (not to a turntable turn "
        "or a capture in pieces)",
    )
    recon.add_argument(
        "--dense-fit-on",
        choices=("cpu", "gpu"),
        default="cpu",
        help="where --dense-fit does its arithmetic. cpu is the reference. gpu does the same "
        "rounds in OpenGL 4.3 compute shaders in double precision (scanner3d.dense_gpu; needs "
        "the gpu extra and a hardware renderer), several times faster, with poses that are "
        "the reference's to rounding and not to the last bit; where there is no GPU to use "
        "it says so and the fits stay on the CPU",
    )
    recon.add_argument(
        "--no-joint-refinement",
        action="store_true",
        help="leave the frame-by-frame poses as the pose graph returns them. By default every "
        "pose is then refined together from point-to-plane residuals over neighbouring and "
        "revisiting frames (scanner3d.joint_refinement), and the refined poses are used only "
        "when revisit pairs withheld from that solve agree with them better; the report says "
        "what it did either way, under joint_refinement. Not used for a turntable registration",
    )
    recon.add_argument(
        "--ignore-live-joins",
        action="store_true",
        help="for a capture scanned in pieces, set aside every join recorded during the capture "
        "(a live join, or a pause or recovery boundary) and join the pieces from the evidence "
        "alone; the report then compares each offline placement with the recorded one. By "
        "default a recorded join is re-checked offline and used only if it confirms",
    )
    recon.add_argument(
        "--no-metric-correction",
        action="store_true",
        help="deproject with the factory intrinsics and depth scale unmodified, without this "
        "unit's measured metric correction (scanner3d.metric_correction). The default applies "
        "it; the report says which was used either way, under registration.deprojection",
    )
    recon.add_argument(
        "--depth-band",
        nargs=2,
        type=float,
        metavar=("NEAR", "FAR"),
        help="keep only depths inside this interval for registration, in the deprojection's "
        "scale (millimetres on this unit). Overrides depth_band under [registration] in the "
        "config file; the default is the sensor's own 60-300. State the interval the SUBJECT "
        "occupies: anything static in the room inside it registers as a second rigid body "
        "and bends the trajectory without any closure score noticing (docs/target-gate.md)",
    )
    recon.add_argument("--poses-out", type=Path, help="write the registered poses here as JSON")
    recon.add_argument("--json", action="store_true", help="emit JSON instead of text")
    recon.add_argument("--json-out", type=Path, help="also write the JSON result to this path")
    recon.set_defaults(func=_cmd_reconstruct)

    return parser


def _cmd_session(args: argparse.Namespace) -> int:
    """Inspect a scan session offline. Never opens a device or the SDK.

    Reports what the manifest actually says rather than what the directory
    looks like, and re-hashes every recorded artifact so a session that has
    lost or gained bytes since it was written cannot read as intact.
    """
    manifest_path = args.path if args.path.is_file() else args.path / MANIFEST_NAME
    try:
        manifest = read_manifest(manifest_path)
    except SessionError as exc:
        print(f"cannot read session: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    problems: dict[str, str] = {}
    if args.verify:
        root = manifest_path.parent
        for artifact in manifest.artifacts:
            target = root / artifact.path
            if not target.is_file():
                problems[artifact.path] = "missing"
                continue
            payload = target.read_bytes()
            if len(payload) != artifact.bytes:
                problems[artifact.path] = f"expected {artifact.bytes} bytes, found {len(payload)}"
            elif hashlib.sha256(payload).hexdigest() != artifact.sha256:
                problems[artifact.path] = "checksum mismatch"

    payload = manifest.redacted() if args.redact else manifest.as_dict()
    if args.verify:
        payload = {**payload, "artifact_verification": problems or "all recorded artifacts match"}

    if args.json:
        json.dump(payload, sys.stdout, indent=2, sort_keys=True)
        sys.stdout.write("\n")
    else:
        print(f"session      {manifest.session_id}")
        print(f"state        {manifest.state}")
        print(f"complete     {manifest.is_complete}")
        print(f"schema       {manifest.schema_version}")
        print(f"software     {manifest.software_version}")
        if manifest.device is not None:
            serial = "[redacted]" if args.redact else manifest.device.serial
            print(
                f"device       {manifest.device.vendor_id:04x}:"
                f"{manifest.device.product_id:04x}  {serial}"
            )
        for stage in manifest.stages:
            counters = " ".join(f"{k}={v}" for k, v in sorted(stage.counters.items()))
            print(f"  stage      {stage.name}: {stage.state}{'  ' + counters if counters else ''}")
            if stage.error:
                print(f"    error    {stage.error}")
            for artifact in stage.artifacts:
                print(f"    artifact {artifact.path}  {artifact.bytes} B  {artifact.kind}")
        if manifest.state is SessionState.RUNNING:
            # Reading a manifest cannot tell whether a process still owns the
            # session, so say so rather than implying it is live.
            print(
                "note         recorded as running; if no process still owns this "
                "session it was interrupted, and opening it will relabel it incomplete"
            )
        for limitation in manifest.limitations:
            print(f"  limitation {limitation}")
        if manifest.error:
            print(f"error        {manifest.error}")
        if args.verify:
            if problems:
                for path, detail in sorted(problems.items()):
                    print(f"  MISMATCH   {path}: {detail}")
            else:
                print("verification all recorded artifacts match")

    if problems:
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    # An unfinished session is not an error to inspect; it reports its own state.
    return 0


#: The subcommand name, written once so the parser, the report and the strings
#: that name the caller of this command cannot drift apart.
DEPTH_FRAME_TO_PLY_COMMAND = "depth-frame-to-ply"

#: The first thing the human rendering prints and the last thing it repeats.
#: It is stated before any number appears on screen, because a reader who stops
#: after the point count must already have been told the count is not evidence
#: of a measured shape.
NOT_VALIDATED_BANNER = (
    "THESE COORDINATES ARE NOT METRICALLY VALIDATED. Nothing in this repository has "
    "compared a distance it produces against a ruler, a reference target or the vendor "
    "SDK's own output, and the depth scalar's physical unit is unproven, so every "
    "coordinate here is a unitless quantity and not a length. The LIMITATIONS block is "
    "part of this result, not a disclaimer to skip."
)


def _injected_intrinsics(args: argparse.Namespace) -> IntrinsicsRecord:
    """The caller's fx, fy, cx and cy as a record, through the real parser.

    Packed into the vendor's own 40-byte layout and decoded by
    :func:`~scanner3d.intrinsics.parse_intrinsics` rather than assembled field
    by field, so a record built from the command line is checked by exactly the
    code that checks one read off the device, and carries the same structural
    and plausibility observations into the report.
    """
    try:
        blob = struct.pack(
            INTRINSICS_FORMAT,
            args.intrinsics_width,
            args.intrinsics_height,
            args.fx,
            0.0,
            args.cx,
            0.0,
            args.fy,
            args.cy,
            0.0,
            0.0,
            1.0,
        )
    except (struct.error, OverflowError) as exc:
        raise DepthIntrinsicsUnusable(
            f"the stated calibration does not fit the vendor {INTRINSICS_FORMAT!r} record this "
            f"project decodes ({INTRINSICS_LENGTH} bytes): {exc}. Nothing was converted"
        ) from exc
    record = parse_intrinsics(blob)
    if record is None:  # pragma: no cover - struct.pack always yields INTRINSICS_LENGTH bytes
        raise DepthIntrinsicsUnusable(
            f"the stated calibration did not decode as a {INTRINSICS_LENGTH}-byte vendor record"
        )
    return record


def _stated_unit(args: argparse.Namespace) -> DepthUnitAssumption:
    """The caller's unit assertion, or the standing refusal to name one.

    ``--assume-unit`` is carried with the caller named as its author and with a
    basis that says out loud that this command measured nothing: a label a user
    typed is an assumption reaching the header, never evidence. Omitting the
    flag yields :data:`~scanner3d.depth_metric.UNVALIDATED_UNIT`, which declines
    the question in the report instead of skipping it.
    """
    if args.assume_unit is None:
        return UNVALIDATED_UNIT
    return DepthUnitAssumption(
        label=args.assume_unit,
        stated_by=f"the caller of 'scanner3d {DEPTH_FRAME_TO_PLY_COMMAND}', via --assume-unit",
        basis=(
            "asserted on the command line and nowhere else. This command performed no "
            "measurement that could support it, and no physical measurement in this "
            "repository has related a converted distance to any length"
        ),
    )


def _render_cloud_export(export: CloudExport, source_path: Path, stream: TextIO) -> None:
    """Human rendering of one offline frame-to-PLY conversion.

    Ordered so the caveats cannot be missed: the unvalidated unit is stated
    before the first number, the assumed unit is labelled as an assumption where
    it appears, and the complete limitation block - the same one written into
    the PLY header - is the last thing on screen, because everything above it is
    unvalidated by everything in this repository.
    """
    conversion = export.conversion
    cloud = export.cloud
    provenance = cloud.provenance
    calibration = provenance.calibration
    samples = conversion.width * conversion.height

    print(f"scanner3d {DEPTH_FRAME_TO_PLY_COMMAND} {__version__}", file=stream)
    print(NOT_VALIDATED_BANNER, file=stream)
    print(file=stream)

    print("Source frame (read from disk; no device was opened, no SDK probe was run)", file=stream)
    print(f"  path       {source_path}", file=stream)
    print(
        f"  bytes      {conversion.frame_bytes} (a {FOURCC!r} {conversion.width}x"
        f"{conversion.height} frame is exactly {EXPECTED_FRAME_BYTES})",
        file=stream,
    )
    print(f"  sha256     {conversion.frame_sha256}", file=stream)
    print(file=stream)

    values = conversion.intrinsics.values
    print("Calibration (yours: this command reads none from any device)", file=stream)
    print(
        f"  fx {values['fx']!r}  fy {values['fy']!r}  cx {values['cx']!r}  cy {values['cy']!r}",
        file=stream,
    )
    print(
        f"  pixels of  the {conversion.intrinsics.width}x{conversion.intrinsics.height} frame "
        "the stated record describes",
        file=stream,
    )
    print(f"  scale      {conversion.depth_scale!r}", file=stream)
    print(f"  applied as {DEPROJECTION_EXPRESSION}", file=stream)
    print(f"  SCALE UNIT {calibration.depth_scale_unit}", file=stream)
    print(f"  source     {calibration.source}", file=stream)
    print(f"  intrinsics sha256 {calibration.intrinsics_sha256 or 'none recorded'}", file=stream)
    print(file=stream)

    unit = conversion.unit
    print("Assumed unit (an assertion, never a measurement)", file=stream)
    print(f"  label      {unit.label}", file=stream)
    print(f"  stated by  {unit.stated_by}", file=stream)
    print(f"  basis      {unit.basis}", file=stream)
    print(file=stream)

    counts = ", ".join(f"{reason}={count}" for reason, count in conversion.counts_by_reason.items())
    print("Conversion", file=stream)
    print(f"  points     {conversion.included} of {samples} samples became points", file=stream)
    print(f"  excluded   {conversion.excluded} produced none ({counts})", file=stream)
    print(
        f"  accounted  {conversion.accounted} of {samples} "
        f"(every sample accounted for: {conversion.accounting_holds})",
        file=stream,
    )
    print(f"  truncated  {conversion.truncated}", file=stream)
    extent = conversion.extent
    if extent is None:
        print("  extent     none: no sample in this frame produced a point", file=stream)
    else:
        print(
            f"  extent     x [{extent.min_x!r}, {extent.max_x!r}]  "
            f"y [{extent.min_y!r}, {extent.max_y!r}]  z [{extent.min_z!r}, {extent.max_z!r}]",
            file=stream,
        )
        print(
            f"             raw codes [{extent.min_raw}, {extent.max_raw}]; the x, y and z spans "
            "are in the assumed unit above and are not measured lengths",
            file=stream,
        )
    print("  observations (made and deliberately not acted on)", file=stream)
    for check in conversion.checks:
        print(f"    [{'ok  ' if check.ok else 'note'}] {check.name}: {check.detail}", file=stream)
    print(file=stream)

    print("Point cloud", file=stream)
    print(f"  path       {cloud.path}", file=stream)
    print(f"  format     {cloud.ply_format}", file=stream)
    print(
        f"  vertices   {cloud.point_count} "
        f"(every converted point written: {export.every_point_written})",
        file=stream,
    )
    print(f"  bytes      {cloud.byte_count}", file=stream)
    print(f"  sha256     {cloud.sha256}", file=stream)
    print(f"  convention {provenance.convention.summary}", file=stream)
    print(f"  units      {provenance.units}", file=stream)
    if cloud.point_count == 0:
        print(
            "  EMPTY      this file has zero vertices: the conversion ran and found no "
            "sample with depth. That is a record of a run, not of an empty space",
            file=stream,
        )
    print(file=stream)

    print("LIMITATIONS (every one of these is also written into the PLY header)", file=stream)
    for limitation in export.limitations:
        print(f"  - {limitation}", file=stream)
    print(file=stream)
    print(NOT_VALIDATED_BANNER, file=stream)
    print(f"Status: wrote {cloud.point_count} vertices to {cloud.path}", file=stream)


def _cmd_depth_frame_to_ply(args: argparse.Namespace) -> int:
    """Convert a captured raw depth frame on disk into a PLY. Entirely offline.

    A file-to-file transform and nothing else: it resolves no scanner, opens no
    device node and runs no SDK probe, so every calibration input is the
    caller's and is required rather than defaulted to this unit's numbers.

    The conversion and the writing are :mod:`scanner3d.cloud_export`'s, so the
    caveats that reach the header are the ones that module carries across and
    not a set this command restates. What is decided here is only what a command
    line has to decide: which refusal a user sees, and with which exit code.
    """
    if not args.path.is_file():
        print(
            f"cannot read depth frame: {args.path} is not a readable regular file",
            file=sys.stderr,
        )
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    try:
        size = args.path.stat().st_size
    except OSError as exc:
        print(f"cannot read depth frame: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]
    if size != EXPECTED_FRAME_BYTES:
        # Checked before the read, so a file of any other size is never loaded,
        # reshaped or padded into something that looks like a frame.
        print(
            f"not one {FOURCC!r} {FRAME_WIDTH}x{FRAME_HEIGHT} frame: {args.path} holds {size} "
            f"bytes and a frame of this mode is exactly {EXPECTED_FRAME_BYTES}. Nothing was "
            "read: padding or truncating a buffer of another length would invent pixels the "
            "device never sent",
            file=sys.stderr,
        )
        return EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
    if args.output.exists() or args.output.is_symlink():
        # Ahead of the conversion rather than at the open, so a run that cannot
        # produce a file does not spend 256000 samples finding that out. The
        # writer refuses an existing name again underneath, which is what makes
        # the race safe rather than this check.
        print(
            f"refusing to overwrite {args.output}: this command never replaces an existing "
            "file. A cloud is derived evidence, and the run that wrote the one already there "
            "is not this run. Choose another name, or remove that file yourself",
            file=sys.stderr,
        )
        return EXIT_CODES[DoctorStatus.PERMISSION_DENIED]
    try:
        raw = args.path.read_bytes()
    except OSError as exc:
        print(f"cannot read depth frame: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    try:
        export = export_depth_frame(
            args.output,
            raw,
            intrinsics=_injected_intrinsics(args),
            depth_scale=args.depth_scale,
            unit=_stated_unit(args),
            calibration_source=args.calibration_source,
            intrinsics_sha256=args.intrinsics_sha256,
            ply_format=args.ply_format,
        )
    except ScannerError as exc:
        # Every refusal of the three modules involved arrives here, before a
        # path was opened, and each carries the status that earns its exit code.
        print(f"refusing that conversion: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]
    except PointCloudWriteIncomplete as exc:
        print(f"the point cloud was not written: {exc}", file=sys.stderr)
        status = (
            DoctorStatus.PERMISSION_DENIED
            if exc.errno == errno.EEXIST
            else DoctorStatus.INTERNAL_ERROR
        )
        return EXIT_CODES[status]
    except OSError as exc:
        print(f"cannot write point cloud: {exc}", file=sys.stderr)
        return EXIT_CODES[DoctorStatus.INTERNAL_ERROR]

    payload: dict[str, object] = {
        **export.as_dict(),
        "command": {
            "name": DEPTH_FRAME_TO_PLY_COMMAND,
            "source_frame_path": str(args.path),
            "output_path": str(args.output),
            "offline": (
                "this command resolved no scanner, opened no device node and ran no vendor-SDK "
                "probe; every calibration input was supplied on the command line"
            ),
            "dimensional_accuracy_claimed": False,
        },
    }
    if not args.json:
        _render_cloud_export(export, args.path, sys.stdout)
    _emit(payload, args)
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        result: int = args.func(args)
    except ConfigFileUnreadable as exc:
        # Every command can now consult the config file for where its output
        # goes, so every command can meet a broken one. A traceback would be a
        # worse answer than the sentence the exception already carries, and
        # 'config' can still be run to fix it.
        print(f"cannot read configuration: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]
    except CaptureDirUnavailable as exc:
        # Raised before any device is opened, so this is a refusal rather than
        # a lost capture - and it says so.
        print(f"no capture was started: {exc}", file=sys.stderr)
        return EXIT_CODES[exc.status]
    return result


if __name__ == "__main__":
    raise SystemExit(main())
