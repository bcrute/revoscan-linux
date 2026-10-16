# Revopoint MINI protocol reference

This document consolidates the wire-level reference material from architecture.md (the 2026-08 USB protocol work) and dsp-protocol.md (the 2026-08-24 register door survey), with the controller-disassembly facts from the 2026-09 validation records. The originals, including the task-by-task run narrative, are kept under `docs/archive/`.
It is a reference, not a history: each table states what was sent, what came back and when. Device behaviour, timing numbers and operating rules are in [hardware.md](hardware.md).

## 1. Sources

| Source | Identity | Used for |
| --- | --- | --- |
| Vendor Linux SDK `lib3DCamera.so` 3.2.23 | SHA256 `49e0865c7f9e130ddfde5948e658190143ffb8b21e9583877d14e3e17cdae3c4`, from 3DViewer commit `516ee9b64ed9a36f7db2b1303d4c9364e39ac8d7`, analysed offline only | request shapes, selector and id vocabulary, model gates |
| Windows RevoScan5-5.5.5.2012 (`3DCamera.dll`) | analysed offline, 2026-09-09 | model-specific version gates, OTA strings |
| usbmon captures of the SDK oracle attempting to connect (2026-08-21/22) | `tests/fixtures/scanner-014-usbmon-target.{json,txt}` | observed request bytes |
| usbfs traces of owned transfers (`reference/tracer/usbfs_trace.c`, decoded by `usbfs_trace.py`) | 2026-08-21/22 | before/after device state, timing |
| Device files read through the file-read primitive | `/tmp/zxmain`, `/userdata/firmware/preisp.rkl`, `/data/camparam/*`, logs (2026-08-24, 2026-09-09) | the ARM application's own command construction, DSP replies |
| `tools/scanner_controller_disasm.py` | ARM disassembly of `zxmain` | which register ids the vendor application itself issues |

The vendor SDK never produced a frame or a calibration on this unit (licence gate, section 7), so every "confirmed" entry below rests on this project's own transfers.

## 2. Transport

All vendor control is UVC class control traffic on endpoint 0 directed at the depth VideoControl interface. The request fields:

| Field | Value | Meaning |
| --- | --- | --- |
| bmRequestType | `0x21` (SET), `0xA1` (GET) | class request, interface recipient |
| bRequest | `0x01` SET_CUR, `0x81` GET_CUR, `0x85` GET_LEN, `0x86` GET_INFO | UVC control requests |
| wValue | selector << 8 | which extension-unit control |
| wIndex | (entity << 8) \| interface: `0x0400` entity 4 on interface 0 | the extension unit; `0x0300` (output terminal 3) also answers the version read |
| wLength | 60 for command and reply buffers; 4 for the read-by-id select; 1 and 2 for standard AE and GET_LEN | |

Pre-UVC camera types (SDK `CameraType` 9 and below) use vendor requests `0x41/0xFF` and `0xC1/0xFF` with wIndex `0x0300`; this unit is type 12 and uses the extension-unit path (the SDK's MINI branch is `CameraType > 9`).

Two host routes reach the same control:

| Route | When usable | Side effects |
| --- | --- | --- |
| `UVCIOC_CTRL_QUERY` on the open depth V4L2 node (`uvc_xu_control_query`: unit 4, selector, query, size, data pointer; struct `@BBBHP`, 16 bytes; ioctl `0xC0107521`) | while the node is open, including while streaming | none; the kernel driver keeps ownership. The production mechanism |
| usbfs on the device file: `USBDEVFS_GETDRIVER`, `DISCONNECT` (interface 0), `CLAIMINTERFACE`, `CONTROL`, `RELEASEINTERFACE`, `CONNECT` | only when nothing streams and outside the post-close window | each detach destroys and recreates `/dev/video0` and `/dev/video1` (25 to 123 ms); a `CONTROL` without the claim returns `EBUSY` |

Packed usbfs request prefixes seen on the wire (setup packet followed by the usbfs timeout 1000 ms):

| Purpose | Bytes |
| --- | --- |
| SET_CUR selector 1, 60 bytes | `21 01 00 01 00 04 3c 00 e8 03 00 00` |
| GET_CUR selector 2, 60 bytes | `a1 81 00 02 00 04 3c 00 e8 03 00 00` |
| SET_CUR selector 14, 4 bytes (read-by-id select) | `21 01 00 0e 00 04 04 00 e8 03 00 00` |
| GET_CUR selector 14, 60 bytes (read-by-id reply) | `a1 81 00 0e 00 04 3c 00 e8 03 00 00` |
| GET_CUR selector 6 on entity 3 (version) | `a1 81 00 06 00 03 3c 00` |

## 3. Extension-unit primitives

Each primitive is named after the SDK function that implements it, with its address in the pinned `lib3DCamera.so`.

| Primitive | SDK address | Selector (wValue) | Shape |
| --- | --- | --- | --- |
| `libuvcSetExtension` | `0x262eae` | sel << 8 | SET_CUR, 60 bytes |
| `libuvcGetExtension` | `0x262ff7` | sel << 8 | GET_CUR, 60 bytes |
| `libuvcExcuteCmd` | `0x262c25` | fixed `0x0700` (selector 7) | SET_CUR, 60-byte NUL-padded ASCII `echo s 0x<id> <args> >/dev/rk_preisp` |
| `libuvcReadValueExtension` | `0x262d92` | fixed `0x0E00` (selector 14) | SET_CUR 4 bytes, little-endian property id; then GET_CUR 60 bytes; no clear afterwards |
| `libuvcReadFile` | `0x262861` | `0x0100` to select, `0x0200` to read | SET_CUR 60 bytes `01` + path + NUL; then repeated GET_CUR of 60 bytes, each `uint32_le length` + up to 56 bytes of data; a zero length terminates; then SET_CUR of 60 zero bytes as cleanup |
| version read | | `0x0600` on wIndex `0x0300` | GET_CUR 60 bytes, returns `v2.8.7.20220610|v7.5.7.0426` |

The RGB side has one extra control, selector `0x12` on the same unit (undeclared in `bmControls`):

| Request | Result | Run |
| --- | --- | --- |
| GET_CUR selector 0x12, 2 then 60 bytes | `00 00` | scanner-027, 2026-08-23 |
| GET_LEN (`0xA1`/`0x85`, wLength 2) | `02 00` | scanner-030 |
| GET_INFO (`0xA1`/`0x86`) | built (`rgb-exposure-info`), never run against the device | |

The SDK's property ids 0x15 and 0x16 (RGB exposure, gain) map to this selector, with words in units of 1000 us. Standard RGB auto-exposure is read with `A1 81`, wValue `0x0200`, wIndex `0x0102`, 1 byte; values `0x02` and `0x08` mean enabled; the SDK's `exposure_auto_mapping` is `[2, 1, 4, 8]`.

A HID path exists in the SDK (`writeReadHid`, magic `0x5A5A5A5A`, opcode `0x103`, SET_REPORT fallback `0x21/0x09` with wValue `(0x02 << 8) | reportID`). The one HID URB the SDK issued carried zero bytes. No owned code uses it.

Streaming is plain UVC: the SDK's `startStream` is a vendored libuvc probe/commit (wValue `0x0100` and `0x0200` on the VideoStreaming interface, 26-byte blocks) followed by `ossSleep(1000)`, with two transfers in flight; no extension-unit command sits in that chain. The host streams with ordinary V4L2 on `/dev/video0`.

## 4. The register door and its reply channel

`echo s 0xNNN <value> >/dev/rk_preisp` is a shell command executed on the device. `/dev/rk_preisp` is the RK1608 mailbox driver. It has two doors:

| Door | Mechanism | Filtering |
| --- | --- | --- |
| Text | the `echo` line above, as issued by the extension-unit command primitive or by `zx_cmd.cgi` over HTTP | the text parser drops ids it does not know silently; a silent write is not evidence of anything |
| ioctl | `ioctl(fd, 0x4004700b)` which is `_IOW('p', 11, 4)`, argument `u32[3] = {word_count, command_id, parameter}` | unfiltered; this is what `zxmain` uses |

A third door, `/dev/v4l-subdev3` with `_IOW('V', 196..204)`, is handled by the kernel's `rk1608_ioctl` but the DSP answers `unknown msg(0x1074)`; the negative control `_IOW('V', 210, 4)` = `0x400456d2` is rejected outright.

The reply comes back only in the device kernel log (`dmesg`, read through the file primitive):

| Log line | Meaning |
| --- | --- |
| a named reply, for example `get_frame_time: 20000` | the id is implemented and the value is current |
| `cam(0) unknown msg(0xNNN)` | the DSP rejected the id |
| nothing | the text door filtered it; proves nothing |

## 5. DSP register ids

Classification as of the 2026-08-24 survey and the 2026-09-07 disassembly, all on firmware 2.8.7 / preisp.rkl `rkceva4k2022042615193025`.

### 5.1 Confirmed implemented

| Id | Firmware name | Direction | Observed |
| --- | --- | --- | --- |
| 0x483 | `id_msg_proj_stop_trigger_t` | set | accepted, idempotent; boot log shows it followed 0.44 s later by `zhi_proj_light_off light off`, yet the idle glow persists |
| 0x484 | `id_msg_proj_create_one_trigger_t` | set | the only register literal inside `zxmain` (`echo s 0x484 1`) |
| 0x485 | `id_msg_proj_catchframe_t` | set | writes `/tmp/webroot/data/ImageL0.bmp`; the export logs failure |
| 0x486 | `id_msg_proj_debug_t` | set | accepted |
| 0x700 | `id_msg_algo_depth_t` | set | accepted |
| 0x701 | `id_msg_algo_calibration_t` | set | accepted |
| 0x903 | `id_msg_cam_set_gain_reg` | set | `zxmain` `0x21c18` builds `{3, 0x903, value}`; tested 16/24/32 with readback (2026-09-07) |
| 0x910 | set frame time (us) | set | `zxmain` `0x21c3c` builds `{3, 0x910, v}`; readback via 0x9b0 |
| 0x911 | set exposure time (us) | set | `zxmain` `0x21bf4` builds `{3, 0x911, v}`; readback via 0x9b1 |
| 0x9a3 | `id_msg_cam_get_gain_reg` | get | 24 at power on (`zxmain` `0x21c70`) |
| 0x9b0 | `id_msg_cam_get_frame_time` | get | 20000 at power on (`zxmain` `0x21c80`) |
| 0x9b1 | `id_msg_cam_get_exposure_time` | get | 20000 at power on (`zxmain` `0x21c60`) |
| 0x9b2 | `id_msg_cam_get_auto_expo_mode` | get | 0 at power on (`zxmain` `0x21c8c`) |
| 0x9c0 | `id_msg_cam_get_value_by_id` | get | returns a buffer |

Frame-time requests are rounded by the sensor driver and set the projector rate: 20000 to 19865 us / `0x1f`, 15000 to 14738 / `0x17`, 10000 to 9612 / `0x0f`, 7000 to 6408 / `0x0a`. `zxmain`'s `process_set_depth_fps_val` at `0x25384` holds presets 15000 and 7000 us (the 7000 literal is loaded at `0x255b0`); its depth gain handler at `0x19844` takes a UI gain 1..16, shifts left four bits, clips to 255 and calls the 0x903 setter; the standard exposure handler is at `0x190fc`.

### 5.2 Confirmed rejected (`unknown msg`)

| Ids | SDK meaning |
| --- | --- |
| 0x921, 0x922 | 0x922 is the SDK's laser on/off |
| 0x9a0, 0x9a1, 0x9a2, 0x9a4 | `set_gain_reg`, `set_exposure_reg`, `set_vts_reg`, `set_hts_reg` family |
| 0x9b3, 0x9b4, 0x9b5 | camera getters beyond auto-exposure mode |
| 0x9c1, 0x9c2, 0x9c3, 0x9c4 | `get_value_by_id` neighbours |
| 0xb00, 0xb01, 0xb02, 0xb03, 0xb04 | LED and emitter bits (section 6) |
| 0x487 | projector verb after `proj_debug` |

Each rejected id was written 60 times out of 60 without a USB-level error; acceptance on the wire means nothing.

### 5.3 Unclassified

0x401; 0x480, 0x481, 0x482; 0x488, 0x489; 0x48d, 0x48e, 0x48f; 0x702 to 0x708; 0x7a2; 0x900 to 0x904 (except 0x903). The batch sweep that touched them was withdrawn before its log ring could be read cleanly. The range 0x910 to 0x9ff has not been swept with a cleared ring. The sweep was bounded to 0x4xx, 0x7xx, 0x9xx, 0xaxx and 0xbxx to stay clear of flash and update verbs.

Cost of the one sweep that ran: it wrote 0 to 0x910 through 0x91f, depth delivery timed out, and only a power cycle restored it. All DSP state is volatile and `preisp.rkl` reloads at boot, so a power cycle is always a full reset of this layer.

### 5.4 Name vocabulary found in `preisp.rkl` and `zxmain`

| Family | Names |
| --- | --- |
| Algorithm | `id_msg_algo_calibration_t`, `id_msg_algo_depth_t`, `id_msg_algo_get_resolution_t`, `id_msg_algo_set_image_num_t`, `id_msg_algo_set_z_range`, `id_msg_algo_set_resolution_t`, `id_msg_algo_set_output_infrared`, `id_msg_algo_set_save_tmp`, `id_msg_algo_set_background_threshold`, `id_msg_algo_set_gradient_threshold` |
| Camera | `id_msg_cam_get_gain_reg`, `id_msg_cam_get_frame_time`, `id_msg_cam_get_exposure_time`, `id_msg_cam_get_auto_expo_mode`, `id_msg_cam_get_value_by_id`, `id_msg_cam_set_gain_reg`, `id_msg_cam_set_exposure_reg`, `id_msg_cam_set_vts_reg`, `id_msg_cam_set_hts_reg`, `id_msg_cam_set_fake_mode` |
| Projector | `zhi_proj_one_trigger`, `id_msg_proj_stop_trigger_t`, `id_msg_proj_create_one_trigger_t`, `id_msg_proj_catchframe_t`, `id_msg_proj_debug_t`, `zhi_proj_set_type` (type 6 = `ZX840`), `zhi_proj_light_off` |
| `zxmain` helpers | `preisp_set_led_on_off(int)` (ioctl `0x400456cc` on `/dev/v4l-subdev3`), `preisp_set_pro_current`, `preisp_set_pro_time`, `psensor_monitor_thread` (polls `iio:device1/in_proximity_raw` every 50 ms) |

Only the names are known for the algorithm setters (z range, thresholds, image number, infrared output); none has been issued.

## 6. SDK command vocabulary over the ASCII door

What the SDK would send through `libuvcExcuteCmd`, from its strings. Device implementation on this firmware is as classified in section 5; where the id is not listed there, it is untested.

| Id | SDK meaning | Argument form |
| --- | --- | --- |
| 0x481 / 0x483 | `start_stream` / `stop_stream` (`Types.hpp:490`) | |
| 0x484 / 0x487 | adjacent stream verbs | |
| 0x702 | `setStreamResolution` | `%d %d` |
| 0x705 | contrast minimum / background threshold | |
| 0x910 | frame time | us |
| 0x911 | exposure time | us |
| 0x912 | auto-exposure mode / fringe type | |
| 0x913 | depth ROI | four integers |
| 0x914 | HDR enable | `%d 0 0` |
| 0x915 to 0x917 | HDR parameters | |
| 0x922 | laser on/off | 0 or 1 |
| 0xa04 | multi-frame fusion | |
| 0xa05 | fringe pattern | 0..6; pattern 6 is the 18-frame high-fps mode, needs stream stop and restart; constants 6600 us (firmware below 2.9.45) and 6200 us (at or above) |
| 0xb00 to 0xb04 | LED control | see dispatch below |

LED dispatch (`ledCtrl`): LED 0 (IR) parameter 0 writes `0xb01 1` then `0xb00 1`; 1 writes `0xb01 1` then `0xb00 0`; 2 writes `0xb01 1`; 3 writes `0xb01 0`. LED 1 (RGB) uses 0xb03 and 0xb02 identically. LED 2 (laser) writes `0xb04 1` for parameter 2 and `0xb04 0` for 3. Parameter meanings: 0 bright, 1 twinkle, 2 enable, 3 disable. All are rejected by this firmware.

Read-by-id (selector 14) property ids the SDK uses: 0x910 (`getProperty`), 0x913 (ROI), 0x916 (HDR), 0x918 (depth scale). Only 0x918 has a decoded reply: bytes 0..3 are an int32 denominator (200 on this unit) and byte 59 is a marker equal to 4. The reply layouts for the others are unknown.

## 7. Owned transfers and what they returned

Every transfer below was traced with before and after device state (descriptor, driver binding, node list) and found to leave the device unchanged.

| Command (`scanner3d ...`) | Transfers | Result | Date |
| --- | --- | --- | --- |
| `firmware-version` | GET_CUR selector 6 on entity 3 | `EBUSY` without the interface detach; with it, 60 bytes in 1.3 ms: `v2.8.7.20220610|v7.5.7.0426` | 2026-08-21 |
| `inited-sequence` | 4 (file read of `/tmp/inited`) | `0c 00 00 00` followed by `v7.5.7.0426`, then zeros; why the file begins with 12 is unknown | 2026-08-21 |
| `depth-intrinsics` | 3 (file read of `/data/camparam/Pl.bin`) | 40 bytes in 5.4 ms: 640x400, fx = fy = 898.6829833984375, cx = 42.43747329711914, cy = 192.8326873779297 | 2026-08-21, identical 2026-09-09 |
| `depth-scale` | 2 (read-by-id 0x918) | 17.7 ms GET; int 200, so 0.005 mm per code | 2026-08-22 |
| file reads in the 2026-09-09 review | many | `Prgb.bin` 40 B, `LC_RT.bin` 48 B, `Distort.bin` 20 B, `camparam.yaml`, `/tmp/zxmain`, `/userdata/firmware/preisp.rkl`, `/data/firmware_version` and `/userdata/firmware_version` (both `v2.8.7.20220610`), MTD layout, thermal zones, `dmesg` | 2026-09-09 |
| licence paths `/persist/sdk-license`, `/data/sdk-license` | file read | zero length. The SDK's `cs::LicenseAuthorizer` then reports `authorize failed` and `connect()` returns `ERROR_NOT_SUPPORT` (8); the gate is host-side | 2026-08-22 |

Known model and configuration paths that returned zero bytes are not distinguishable from absent files through this primitive; neither case is recorded as data.

The emitter-off attempts of 2026-08-24 (0x922 0, 0xb00 0, 0xb01 0, 0xb04 0 through the ASCII door, 60 writes each; 0x483 through both doors; `preisp_set_led_on_off(0)` via the subdev ioctl) all completed without a transport error and without any visible change; see hardware.md section 6.

## 8. Hazards specific to this channel

| Hazard | Evidence | Rule |
| --- | --- | --- |
| Control traffic inside the post-close window (the device recreates its gadget 1.4 to 1.9 s after STREAMOFF) | 2026-09-11 timing probe, 2026-09-07 sweeps, 2026-09-08 exposure wrapper: `EPROTO`, enumeration failures, replug needed | 6 s of silence after every close; see hardware.md section 7 |
| Unbounded commands executed on the device | scanner-073 (2026-08-24): `grep -rl` over the device filesystem exceeded the 1,000 ms usbfs timeout and wedged the UVC control handler (`-71`); `USBDEVFS_RESET` did not recover it | every ASCII command must complete on the device well inside the usbfs timeout |
| Writes to timing registers with bad values | the 0x910 to 0x91f zero sweep stopped depth until a power cycle | only write 0x910/0x911 with values in the tested 7000 to 20000 us range, and only in-stream |
| Register sweeps near flash and update verbs | not attempted | keep sweeps out of unexplored ranges; the SDK's flash path uploads `/tmp/webroot/Firmware.img` through `zx_upload.cgi` and then issues a flash command |
| Interface detach while streaming | each detach recreates `/dev/video0` and `/dev/video1` | never use the usbfs route while a stream is open |

## 9. Where the code lives

| Module | Covers |
| --- | --- |
| `scanner3d.control` | usbfs control transfers, interface claim and release |
| `scanner3d.ownership` | the detach, claim, operate, release, reconnect lifecycle |
| `scanner3d.depth_exposure` | the in-stream `UVCIOC_CTRL_QUERY` path, settle and quiet-close constants, readback |
| `scanner3d.intrinsics`, `scanner3d.depth_scale`, `scanner3d.init_sequence` | the three file and property reads |
| `scanner3d.illumination_shutdown` | the durable `0x922 0` attempt after a capture |
| `scanner3d.rgb_exposure_extension`, `rgb_exposure_length`, `rgb_exposure_info`, `v4l2_controls` | selector 0x12 and the RGB standard controls |
| `scanner3d.usbfs_trace`, `scanner3d.usbmon_evidence` | offline decoders for the traces cited above |
| `scanner3d.reference`, `scanner3d.doctor` | the vendor-SDK oracle adapter and the host preflight |
| `tools/scanner_controller_disasm.py`, `tools/scanner_firmware_inventory.py` | the `zxmain` disassembly and the bounded device inventory |
| `reference/analysis/xu_trace.py`, `uvc_stream_state.py`, `uvc_module_params.py`; `reference/probe/`; `reference/tracer/` | trace analysis scripts, the C++ probe and the usbfs tracer |
