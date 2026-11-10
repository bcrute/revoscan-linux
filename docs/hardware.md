# Revopoint MINI hardware reference

This document consolidates the hardware and device facts from architecture.md, dsp-protocol.md, scanner-fps-investigation.md, illumination-actuators.md, the three firmware reviews of 2026-09-09, wireless-stack.md, return-health.md and the validation records. The originals are kept under `docs/archive/`.
Every number below is a measurement on the owner's one unit; the date and the evidence root are given with each. Wire-level command tables live in [protocol-archaeology.md](protocol-archaeology.md); the software layout is in [architecture.md](architecture.md).

## 1. Identity and USB

The scanner is a Revopoint MINI (the original, not the MINI 2). It presents on USB as an OEM Chishine3D device:

| Field | Value |
| --- | --- |
| Vendor:product | `2207:110c` |
| Manufacturer string | `Chishine3d` |
| Product string | `ZXProduct` |
| bcdDevice | `0419`, bcdUSB `2.00` |
| Serial | `A22704522A6F00A64` (older documents sanitise it as `EXAMPLESERIAL0001`) |
| Camera type | 12, `CAMERA_MINI_NORMAL` in the vendor SDK; the `A6` serial suffix is the model marker |
| Firmware | `v2.8.7.20220610`, algorithm `v7.5.7.0426` (read 2026-08-21, re-read 2026-09-09, unchanged) |

The device has five interfaces in two interface associations plus a HID function:

| Interfaces | Function | Linux nodes |
| --- | --- | --- |
| 0 (VideoControl), 1 (VideoStreaming) | Depth camera, `DepthCam<serial>` | `/dev/video0` capture, `/dev/video1` metadata |
| 2 (VideoControl), 3 (VideoStreaming) | RGB camera, `RGBCam<serial>` | `/dev/video2`, `/dev/video3` |
| 4 | HID (`usbhid`, root-only `hidraw`) | unused by this project; the vendor SDK's one HID URB carried zero bytes |

Interrupt endpoints are 0x81 (interface 0), 0x83 (interface 2) and 0x85 (HID). Video data arrives on bulk endpoints 0x82 (depth) and 0x84 (RGB), both 512-byte packets, single alternate setting 0. Both UVC functions declare UVC 1.00, a 48 MHz `dwClockFrequency` and 26-byte probe/commit blocks. The depth function advertises `dwMaxVideoFrameBufferSize` 512000; the RGB function 2048000 and `dwMaxBitRate` 163.84 Mbit/s.

Each VideoControl interface has four entities: input terminal 1 (camera, 0x0201), processing unit 2 (`bmControls 5f1f`), output terminal 3 (0x0101) and extension unit 4 with GUID `C2211A6D-787E-3C4A-AC06-7E434B676F9A`, nine controls and `bmControls ffa201` (selectors 1 to 8, 10, 14, 16 and 17 advertised; selector 0x12, which the RGB exposure extension uses, is not advertised but answers). The vendor channel runs through that extension unit; see protocol-archaeology.md.

Advertised video modes:

| Function | Format | Sizes | Rates (default) |
| --- | --- | --- | --- |
| Depth | YUY2 | 640x400, 1280x800 | 5, 10, 15 fps (15) |
| Depth | Y16 | 640x400, 1280x800, 640x800 | 5, 10, 15 fps (15) |
| RGB | MJPG | 1280x800 | 10, 15, 20, 30 fps (30) |

Only Y16 640x400 depth has ever delivered frames. The full 645-byte configuration descriptor is preserved as `tests/fixtures/mini-config-descriptor.bin`; sysfs reports a wrong `st_size` (65553) for the descriptor file, so the fixture, not the size, is the reference.

Link and host facts:

- The link always negotiates 480 Mb/s high speed, including straight into a SuperSpeed root port with a USB 3 cable (three observations, 2026-08-21). This is the device's ceiling, not a cable or port defect. Depth at the advertised 15 fps would need 7.68 MB/s, well inside high speed. The vendor guide asks for USB 3 for power delivery, not bandwidth.
- Bus paths and device numbers change on every replug and after every stream close (section 7); discovery matches on VID, PID and serial, never on a path.
- A powered hub is acceptable, since a root port adds no bandwidth at 480 Mb/s. The metric validation of 2026-09 logged 28 link drops on a Realtek hub against zero on a root port; 641 frames through the owner's powered hub had no sequence drops on 2026-11-09. Watch `dropped_by_sequence`.
- Access is granted by logind's `uaccess` ACL on the seat. No udev rule is installed; a headless host would need the vendor's `cs_uvc.rules` (mode 0666) or an equivalent.
- `uvcvideo` has no quirk entry for 2207:110c and runs at compiled defaults (quirks sentinel 4294967295, `nodrop` 1, `timeout` 5000, `trace` 0). Kernel 6.14.11 at the time of the descriptor work.
- Unit selection: `SCANNER3D_SERIAL`, then `[scanner] serial` in `$XDG_CONFIG_HOME/scanner3d/config.toml`, then the single attached unit. Two attached units without a configured serial are refused. Multi-device operation has never been tested.

## 2. Stream format and units

The depth stream is V4L2 `Y16`, 640x400, `bytesperline` 1280, `sizeimage` 512000. Buffers carry `MAPPED | TIMESTAMP_MONOTONIC | TSTAMP_SRC_SOE`. The first frame arrives about 1.043 s after STREAMON (scanner-009 capture, 2026-08-22).

Each 16-bit code is a depth along the optical axis in units of 0.005 mm:

| Code | Meaning |
| --- | --- |
| 0 | no return (`NO_RETURN_SAMPLE`); the code is never a measurement |
| 1 to 65534 | depth = code x 0.005 mm |
| 65535 | never observed; treated as missing |

The unit comes from the device's depth-scale property (id 0x918, read 2026-08-22): it returns the integer 200, and `float32(1 / 200)` is `0.004999999888241291` (bits `0x3ba3d70a`), bit-identical to the vendor SDK's fallback `0.005f`. The maximum representable depth is 327.675 mm; the deepest real return seen is about 290 mm. The depth is a Z coordinate, not a ray length, and the frame is already rectified (section 8).

The RGB function is MJPG 1280x800 with `sizeimage` 8192000 (four times the descriptor's figure). A plain V4L2 STREAMON on it delivers nothing within 8 s (scanner-011, 2026-08-22). Following the SDK's ordering (depth stream first, RGB second, 1 s apart) yields a JPEG plus four opaque trailing bytes, and the image is nearly black (scanner-017/019/024, 2026-08-23). The RGB node exposes standard controls: gain 1..16 (default 7, current 16), `exposure_auto` menu 0..3 (current 3), `exposure_absolute` 1..60000 (default 496, reported current 131072, flagged INACTIVE), auto white balance on, white-balance temperature 2800..7500 (current 6500, INACTIVE). RGB has never been needed for geometry and has not been pursued since.

Valid-pixel fraction is the first health signal of any capture. It is 29 to 36% on a well-placed matte object and collapses when the subject leaves the envelope; capture `20260828-110641` recorded a fall from 24.02% to 3.60% within one sweep. The application reports this as "return health" in the preview.

## 3. What the coprocessor does

The host never sees fringe images. The device is a small Linux computer:

| Part | Role |
| --- | --- |
| Rockchip RV1109 (ARM, busybox, read-only UBIFS root, `/tmp` in RAM, `/userdata` and `/oem` writable) | runs the vendor application `zxmain` (`/tmp/zxmain`, 166,412 bytes), the USB gadget, a web server and the wireless stack |
| Rockchip RK1608 (CEVA-XM4 DSP cores) | runs `preisp.rkl` from `/userdata/firmware/preisp.rkl` (757,024 bytes, container tag `rkceva4k2022042615193025`; read twice identically on 2026-09-09). This image computes depth |
| Projector `ZX840` (blue fringe projector, `zhi_proj_set_type type = 6`) | projects the fringe sequence; default `framerate = 0x1f` at power on |
| Two monochrome cameras (left and right) | capture the fringe images that the DSP triangulates |

The DSP log shows one left/right processing pass every 443 ms. Each pass emits two frames, `send 0 z16 depth` and `send 1 z16 depth`, about 60 ms apart. On the host this is the delivery rhythm every capture shows at the 20 ms power-on timing: gaps alternating roughly 53 and 386 ms (reliability-view-b measured 57 to 386 ms), 4.5 frames a second. The frames themselves are captured more evenly than they are delivered: the 2026-09-24 ball orbit (`/home/ben/scans/diagnostics/20260924-axis-and-width/balls-20ms-a`, 830 frames) showed capture instants roughly 283 and 159 ms apart, so delivery timestamps mis-date frames by up to 0.34 degrees of turntable angle. Delivery time is a count, not a clock; angles must come from the data.

Consequences for the host: it receives finished 640x400 depth frames and nothing earlier in the pipeline, it cannot change the fringe algorithm, and its only levers on the data are the DSP's sensor timing registers (section 4). The 18-frame "high-fps" fringe pattern the SDK knows as pattern 6 is gated by the SDK to firmware 2.9.43 or later and has never been exercised on this 2.8.7 unit.

## 4. Controls the host can set, and the mechanism

All vendor control passes as UVC extension-unit requests on the depth VideoControl interface (interface 0, entity 4). The one mechanism this project uses in production is a 60-byte ASCII command written with `UVCIOC_CTRL_QUERY` on the open depth node, unit 4, selector 7, `SET_CUR`. The payload is the shell line the device's `zxmain` would run itself:

```
echo s 0x910 VALUE >/dev/rk_preisp     frame time, microseconds
echo s 0x911 VALUE >/dev/rk_preisp     exposure time, microseconds
```

NUL-padded to 60 bytes; the ioctl struct is `@BBBHP` (unit, selector, query, size, pointer). `depth_exposure.py` holds the constants (`UVCIOC_CTRL_QUERY = 0xC0107521`). Because the write goes through the V4L2 node that is already streaming, no interface detach is needed and the device keeps delivering while the registers change. That is the whole reason this mechanism is safe where the usbfs route (section 7) is not.

Order matters. Exposure must not exceed frame time, so the product shortens exposure before frame time and restores frame time before exposure (write `0x910 20000`, then `0x911 20000`). The power-on state is frame time 20000 us, exposure 20000 us, auto exposure 0, gain register 24.

The DSP rounds the request to its sensor line timing and derives a projector rate:

| Requested frame time | Sensor frame time logged | Projector value |
| --- | --- | --- |
| 20000 us | 19865 us | `0x1f` |
| 15000 us | 14738 us | `0x17` |
| 10000 us | 9612 us | `0x0f` |
| 7000 us | 6408 us | `0x0a` |

Every requested change has read back correctly through the getter ids (0x9b0 frame time, 0x9b1 exposure time, 0x9b2 auto-exposure mode, 0x9a3 gain), and every change is volatile: a power cycle returns the unit to 20/20/24.

Other confirmed-implemented DSP ids, none of which the product uses:

| Id | Name in firmware | Note |
| --- | --- | --- |
| 0x903 | set gain register | tested at 16, 24, 32 with readback (2026-09-07); 24 is the baseline |
| 0x483 | `id_msg_proj_stop_trigger_t` | accepted, idempotent, does not extinguish the idle glow |
| 0x484 | `id_msg_proj_create_one_trigger_t` | the only register literal inside `zxmain` is `echo s 0x484 1` |
| 0x485 | `id_msg_proj_catchframe_t` | exports `/tmp/webroot/data/ImageL0.bmp`; the export reports failure |
| 0x486 | `id_msg_proj_debug_t` | |
| 0x700, 0x701 | `id_msg_algo_depth_t`, `id_msg_algo_calibration_t` | |
| 0x9c0 | `id_msg_cam_get_value_by_id` | returns a buffer |

Controls the host cannot set, because the DSP rejects the id (`cam(0) unknown msg(0xNNN)` in the device kernel log): 0x921, 0x922 (laser on/off), 0x9a0 to 0x9a2, 0x9a4, 0x9b3 to 0x9b5, 0x9c1 to 0x9c4, 0xb00 to 0xb04 (LED and emitter bits), 0x487. Ids that remain unclassified after a withdrawn batch sweep: 0x401, 0x480 to 0x482, 0x488, 0x489, 0x48d to 0x48f, 0x702 to 0x708, 0x7a2, 0x900 to 0x904. The 0x910 to 0x9ff range has not been swept with a cleared log ring, and the sweep that was run cost a power cycle (section 10). The SDK's own vocabulary for the resolution (0x702), ROI (0x913), HDR (0x914 to 0x917) and fringe-pattern (0xa05) ids is listed in protocol-archaeology.md; none of it has been shown to do anything on this unit.

Standard V4L2 controls on the depth node do nothing useful: `S_PARM` at 15, 10 or 5 fps leaves delivery at 4.475 to 4.477 fps, and host buffer count or polling style has no effect (4.48 to 4.52 fps with every combination tried, 2026-09-05/06).

## 5. Timing, exposure and frame rate

Frame rate is set by the DSP's frame time register, not by V4L2. The measured map (A/B/A sequences, `tools/scanner_fps_probe.py` and `tools/scanner_timing_probe.py`, 2026-09-06 and 2026-09-07, evidence under `/home/ben/scans/diagnostics/20260906-fps/` and `/home/ben/scans/diagnostics/20260907-thorough/`):

| Frame time / exposure | Delivered fps | Valid-code fraction (same scene) |
| --- | ---: | ---: |
| 20 ms (power-on) | 4.48 to 4.53 | 29.1 to 29.8% |
| 15 ms | 6.00 to 6.04 | 27.8% |
| 14 ms, gain 24 | 6.60 (5-minute run, 1,975 frames, 2026-09-07 17:58 to 18:03 UTC) | |
| 10 ms | 8.99 to 9.07 | 28.0% |
| 9 ms | 9.60 to 9.76 | |
| 8 ms | 10.96 to 11.03 | |
| 7 ms | 12.95 to 13.04 | 26.0% |

Frame rate rises because the DSP pass shortens with the sensor frame time; the two-frames-per-pass rhythm persists at every setting.

The price is returns at the edges of the field and on dark or steep surfaces. The stationary A/B/A matrix of 2026-09-07 (fixed scene, mask of 80,595 pixels, stable set 76,742):

| Setting | fps | Interior returns | Edge returns | Pixels persistently lost |
| --- | ---: | ---: | ---: | ---: |
| 20 ms | 4.60 | 99.72% | 91.98% | 0% |
| 10 ms | 8.90 | 84.19% | 56.44% | 17.12% |
| 9 ms | 9.76 | 83.89% | 56.24% | 17.30% |
| 8 ms | 10.96 | 82.57% | 52.34% | 18.58% |
| 7 ms | 13.05 | 77.37% | 46.04% | 24.33% |
| 20 ms (return) | 4.44 | 99.75% | 92.64% | 0% |

On that scene the per-pixel repeatability of the 20 ms baseline (90th percentile 0.045 mm) was five times better than any faster candidate (0.20 to 0.22 mm), and temporal MAD at 8 ms was 0.030/0.070 mm against 0.0225/0.0525 mm. The validation campaign's conclusion stands as written: no setting both feeds 10 fps and preserves baseline depth on a dark scene; 14 ms with gain 24 was the finalist for a general compromise.

Exposure cuts the other way on bright material. On white PLA at the power-on 20 ms the sensor saturates and the depth carries a fringe-periodic bias of about 0.5 mm (period 10 to 13 pixels). On the same pixels a ramp plane fits with RMS 0.41 mm at 20 ms and 0.039 mm at 10 ms (2026-09-10, `/home/ben/scans/diagnostics/20260910-staircase-downward-iRDqsk/`). A glossy cue ball shows no exposure dependence. So the right exposure depends on the subject: matte white parts want 10 ms, dark or metallic ones want 20 ms, and nothing in between has been characterised. Whether exposure below 10 ms or gain 16 reduces the ripple further is untested.

Thermal behaviour: the device exposes two zones (`cpu-thermal`, `npu-thermal`, millidegrees) with passive trips at 75 and 85 C and a critical trip at 115 C; the test policy stops at 80 C. A 5-minute soak at 7 ms (12.987 fps, 3,891 frames) took the CPU from 61.1 to 67.3 C and the NPU from 60.4 to 66.6 C; a 5-minute GUI run at 8 ms (9.01 fps, 2,703 of 2,703 frames accepted, 307 sequence gaps reported) peaked at 64.7/64.4 C. Typical GUI sessions at 20 ms stay at or below 62.5 C. The vendor rates ambient 0 to 40 C. Depth drift with temperature has not been measured.

Product state: `scanner3d sweep --exposure-ms` sets exposure in-stream (live-verified at 10 ms on 2026-09-24, 60 frames), and `--frame-time-ms` the frame time with it, exposure first when shortening and frame time first when restoring (live-verified at 10 / 10 ms on 2026-11-09: 2,205 deliveries at 9.04 fps, read back and restored in-stream); the GUI has a capture-only exposure choice (tested only against the fake device); both record `depth-exposure.json` beside the frames and `capture.depth_exposure` in `scan.scanner3d`, and since 2026-10-15 the project file is written on the error path too. The sweep's `--frames` counts complete deliveries after the settle (the write delivery, twelve deliveries and the first second are discarded on top), with the requested, discarded, delivered and kept counts in the record. Exit status 9, `DEPTH EXPOSURE NOT RESTORED`, means the device was left off its power-on timing and must be power-cycled. The application records that hold in `depth-exposure-latch.json` beside its configuration file (with the scanner's bus, device number and port), re-raises it when a new window opens, refuses Preview and the start-up firmware read while it stands, and releases it only when the operator acknowledges it with the scanner attached at a different USB place. Until 2026-10-15 no application capture had used anything but 20 ms; since then a capture that names no exposure runs at 10 ms (`config.DEFAULT_DEPTH_EXPOSURE_MS`, or `[captures] depth_exposure_ms`), `sweep` included, and 20 has to be asked for (it sends no control).

## 6. Emitter and idle

The blue projector stays lit at low drive whenever the device is powered, stream or no stream. The owner asked for a host-side way to extinguish it and every route has been tried and shown inert (2026-08-24, illumination-actuators and dsp-protocol work):

| Route | Result |
| --- | --- |
| `0x922 0` (SDK laser off), `0xb00 0`, `0xb01 0`, `0xb04 0` (SDK LED bits) | all 60 of 60 writes accepted at the USB level; the DSP logs each as `unknown msg`; emitter visibly unchanged |
| `0x483` projector stop trigger | implemented and accepted; emitter unchanged (it stops triggered flashes, not the standing glow) |
| `zxmain`'s `preisp_set_led_on_off(int)`, which is `ioctl 0x400456cc` on `/dev/v4l-subdev3` | fires with exit 0 on the device; no change |
| the vendor's proximity-sensor path (`psensor_monitor_thread` polling `iio:device1/in_proximity_raw` every 50 ms and calling the above) | `iio:device1` does not exist on this unit (only `iio:device0`, the SARADC), so the thread never acts |
| hub per-port power switching | not implemented by any port tried; the device's own kernel reports `No GPIO consumer pwren found` for the RK1608 |
| `poweroff` on the device | would work but needs a physical replug to recover |

The status LEDs (`led-blue-booting` 0, `led-green-working` 1, `led-red-err` 0) are a separate circuit and do not drive the glow. What does drive it is not known; it is not an active trigger.

The vendor SDK's LED dispatch, for reference: for LED 0 (IR) parameter 0 writes `0xb01 1` then `0xb00 1`, 1 writes `0xb01 1` then `0xb00 0`, 2 writes `0xb01 1`, 3 writes `0xb01 0`; LED 1 (RGB) uses 0xb03 and 0xb02 the same way; LED 2 (laser) uses 0xb04 for enable (2) and disable (3). Parameters mean bright, twinkle, enable, disable. The DSP on this firmware rejects every one of them.

The practical rule since 2026-09-05: a closed stream is the only idle. The application never restarts the preview after a capture ends (a finished capture used to, and read as the scanner never shutting off). `illumination_shutdown` still sends `0x922 0` after each depth capture, because the owner asked that the attempt be durable, but the result is not scored and the `EMITTER_LIMITATION` statement is attached to every report.

## 7. USB quirks and the safe close sequence

The device re-enumerates after every stream close. STREAMOFF (or closing the node) makes the device tear down and recreate its USB gadget: the device disappears about 1.4 s after STREAMOFF and reappears with a new device number about 1.9 s after (2026-09-07 18:03:00 UTC: devnum 94 to 95; depth-frame runs step 44, 45, 46, 47 and 51, 52, 53; scanner-009 saw the new device 2.788 s after close). The `zxmain` disassembly shows this to be the vendor application's routine delayed restart, not a fault.

Anything sent to the device inside that window can hang it:

- 2026-09-11: `scanner_timing_probe --timings 20000 10000 7000`, which closes and reopens the stream between stages, got `EPROTO`, then `device descriptor read/64, error -110/-71` and `unable to enumerate`. Physical replug was needed; the power cycle also reset timing to 20/20.
- 2026-09-07 22:00 CDT: raw register sweeps through the usbfs route disconnected the device; a host-initiated port power cycle did not bring it back.
- 2026-09-08 20:01 UTC: the pocket-exposure wrapper got `EPROTO` then `ENODEV`; device 21 disconnected and enumerations 22 to 25 failed.
- 2026-08-24 (scanner-073): a wireless probe ran an unbounded `grep -rl` on the device over a 1,000 ms channel timeout and wedged the UVC control handler (`-71 EPROTO`); `USBDEVFS_RESET` produced no re-enumeration; replug. Lesson: bound every command's runtime on the device side as well as the host's.

The sequence that has never hung the unit (`depth_exposure.py`; the original `quiet_capture.py` script lives in the pocket evidence root under `/home/ben/scans/`, not in the repository):

1. Open one stream and keep it open for the whole session of control writes.
2. Write registers only through `UVCIOC_CTRL_QUERY` on the streaming file descriptor.
3. Restore the power-on registers in-stream, read them back through the getters, and only then STREAMOFF.
4. After STREAMOFF do no device I/O for 6 s (`QUIET_STOP_S`), and require the identity to be present and unchanged for the last 2 s (`STABLE_IDENTITY_S`, with a 2 s `POST_CLOSE_OBSERVATION_S` and a 10 s reopen timeout).
5. Then resolve a fresh descriptor and do at most a read-only check; a post-quiet write is a fallback only.
6. On the first transport fault (`ENODEV`, `EPROTO`, `ETIMEDOUT`, `EIO`, `EPIPE`) stop all further device I/O.

Related rules that fall out of the same behaviour:

- Leave at least 2 s between back-to-back captures (the documents advise 5 s). With no gap, 1 of 3 single-frame captures succeeded; 1 s, 2 of 5; 2 s or more, every one. Failures are always a 358,402-byte buffer (280 of 400 rows) with `V4L2_BUF_FLAG_ERROR`.
- Relaunching an application within seconds of closing a streaming one can hang the bus, because the start-up firmware-version read has no quiet wait.
- The usbfs route (claiming interface 0 with `GETDRIVER`, `DISCONNECT`, `CLAIMINTERFACE`, request, `RELEASEINTERFACE`, `CONNECT`) destroys and recreates `/dev/video0` and `/dev/video1` on each use (reconnect in 25 to 123 ms, one `Found UVC 1.00 device` line); the RGB nodes are untouched. A class request without the claim returns `EBUSY`. This route is how the firmware version, `/tmp/inited`, the intrinsics and the depth scale were read in 2026-08; it must never be used while a stream is open or inside the post-close window.
- The vendor SDK's teardown issues `USBDEVFS_RESET`; the device survives that when idle.

## 8. Calibration files and what is known

The device stores its calibration under `/data/camparam/` (also `/oem/camparam/`), read through the extension-unit file-read primitive. Only one file has ever been used:

| File | Size | Content | Status |
| --- | ---: | --- | --- |
| `Pl.bin` | 40 B | `short w, h; float[9]`: 640x400, fx = fy = 898.6829833984375, cx = 42.43747329711914, cy = 192.8326873779297 | read 2026-08-21, identical 2026-09-09; the deprojection matrix of every capture |
| `Prgb.bin` | 40 B | RGB intrinsics, same layout | fetched into the 2026-09-09 catalogue only |
| `LC_RT.bin` | 48 B | depth-to-RGB extrinsics | fetched into the catalogue only |
| `Distort.bin` | 20 B | k1..k5 | present in the fixture set (2026-09-09 review), never applied; the review found the fixtures byte-identical to fresh device files |
| `camparam.yaml` | | names a different unit (serial mismatch) | its `pL` left 3x3 equals `Pl.bin`; `LR-P` equals `pL`, `LR-Q` equals `Q`, `LR-P` differs from `pR`, so `Pl.bin` is the rectified left camera |

The principal point is 277.6 px left of the image centre, 6.6% of the width. That was the largest unverified assumption in the metric chain until a plane-angle sweep on captures already on disk located cx, cy and fx directly (archive/principal-point.md): the factory cx is real, the residual floor at the best cx is 0.59 degrees, and part of that floor is a small radial term that the sweep could see but not pin down. The mapparam files on the device hold float32 distortion vectors at byte 64. The OEM and persist scale files contain the integer 200, the crop files 50 and the resonant-frequency file 3121 (units unknown).

Metric correction. The cue-ball bracket of 2026-09-11 (`/home/ben/scans/diagnostics/20260911-cueball-bracket-2930410420/` and the rotated, ball-pair and long-turn roots beside it; caliper diameter 57.265 +/- 0.015 mm) showed the sphere reading 0.4 to 0.5% small at every exposure and x reading 0.3 to 0.4% larger than y, image-fixed. The correction applied since then (`metric_correction.CUE_BALL_20260911`) scales fy by 0.996 (895.1 px) and depth by 1.0015; raw depth lands within about 0.2% afterwards. `--no-metric-correction` is the control. A fused full ball read +0.26% on 2026-09-16, inside the owner's tolerance of 0.2 mm + 0.3% of the dimension. No capture records the unit's serial with the correction, so the correction is tied to this unit by convention only.

## 9. Firmware status and why flashing is blocked

What is on the device: ARM `zxmain` (166,412 bytes) and DSP `preisp.rkl` (757,024 bytes) were both read out in full on 2026-09-09 (firmware-device-review, `/home/ben/scans/diagnostics/20260909-fringe-capability-review/`). The `preisp.rkl` container has a 640-byte header with fourteen 20-byte records and a CRC-16 (polynomial 0x1021, MSB first, initial 65535) that verifies. The running DSP image is loaded from that file at boot but is not cryptographically bound to it. Flash layout (SPI NAND): `vnvm` 1 MiB, `uboot` 4 MiB, `misc` 1 MiB, `boot` 8 MiB, `rootfs` 80 MiB, `recovery` 16 MiB, `userdata` 6 MiB, `oem` 8 MiB, `backup` 896 KiB. No backup of the bootloader, kernel or root filesystem exists; the saved `preisp.rkl` is not a verified recovery image.

What exists publicly: nothing. The original MINI appears in desktop Revo Scan 5 (5.5.5) and is absent from Revo Scan 6; the vendor's forum reply of 2024-06-17 asks for model and installed version before offering an update; an update-failure thread dates from 2022-11-16; the current manual's screenshots show MINI 2 at v4.x. The Windows package RevoScan5-5.5.5.2012 (`3DCamera.dll` and siblings) contains a serial-aware OTA endpoint, package and MD5 strings and recovery-mode strings; none were contacted (firmware-package-review-20260909).

What the SDKs would allow: the Linux SDK's `setFringePattern` rejects firmware below 2.7.35 for every model and patterns 5 and 6 below 2.9.43; the Windows library applies its version predicate only to POP 2 (model id 10), so host-side checks do not rule out pattern 6 on a MINI at 2.8.7, but no fresh readback of a pattern change has ever been obtained and host permission is not device implementation. The SDK's update path uploads `/tmp/webroot/Firmware.img` and an updater executable, then issues a flash command; `zx_upload.cgi` on the device's web server is the likely upload door. Nothing was uploaded.

The vendor's Linux SDK could never serve as an oracle: its licence check reads `/persist/sdk-license` and `/data/sdk-license`, both of which return zero length on this unit, so `authorize failed` and `connect()` returns `ERROR_NOT_SUPPORT` (code 8). The gate is entirely inside `lib3DCamera.so` on the host; the device refused nothing. No vendor-produced frame or calibration output exists for comparison.

Flashing stays blocked until all of these exist: an authenticated image known to be compatible with this model and serial, a demonstrated reason to want it, a way to preserve the unit's calibration files, and a demonstrated recovery route (maskrom or loader) with physical access. No message has been sent to the vendor.

## 10. Working envelope

Published for the original MINI: working distance 100 to 200 mm, up to 10 fps.

Measured on this unit:

- The capture checklist found self-agreement 1.7x better at 140 mm than at 250 mm (RMSE 0.65 vs 0.723 mm, overlap 100% vs 94.8%) and set a median working distance of 117 mm, which no capture then applied.
- Fringe-order aliasing is what scanning past the far limit looks like. A surface behind the subject reappears in range at depths given by one fringe order per 0.0054 per mm of reciprocal depth (2026-09-04): a wall at 250 mm aliases to 106 and 68 mm, one at 480 mm to 134 and 78 mm. A black absorber cloth behind the turntable removed the phantoms (capture `20260904-020845`); the near limit of the alias law is about 8 cm. Never raise `DEPTH_CLIP_NEAR` to hide them.
- Mounting at 45 degrees, the geometry gives 290 mm at 8 inches and 212 mm at 6 inches; 6 inches is the better of the two and still past the published range.

Where the captures on disk were actually taken (2026-10-15 audit, from `scan.scanner3d` and frame medians):

| Capture | Median depth | Valid pixels |
| --- | ---: | ---: |
| Owner hand-held 2026-09-30 | 230 mm | 24% |
| Owner hand-held 2026-09-28 | 273 mm | 18% |
| Owner hand-held 2026-09-24 | 180 mm | 29% |
| White model 2026-09-04 | 205 mm | 35% |
| CAD target sweeps (five) | 200 to 213 mm | 30 to 36% |
| Cue ball bracket 2026-09-11 | 186 mm | 19% |
| Ball orbit 2026-09-24 | 216 mm | 20% |

Every one is at or beyond the published far limit, and every one ran at the saturating 20 ms exposure. The application's envelope constants were 84 to 290 mm until 2026-10-15 and are now the published 100 to 200 mm; its default depth clip (60 to 300 mm) still describes a range the device does not have; captures now record their band (2026-11-09), so changing the default is a recipe choice that no longer alters old captures (docs/roadmap.md, Stage 1). The registration campaigns, gates and metric correction were all tuned on that data. The checklist's answer, 117 to 140 mm and 10 ms on matte white, has still not been applied to a full capture.

## 11. Device-side services, present and unused

The 2026-08-24 wireless survey (archive/wireless-stack.md) catalogued what else the RV1109 runs. None of it is used by this project; it is recorded because it bounds what a future transport could be.

| Service | Detail |
| --- | --- |
| Wi-Fi | Broadcom `bcmdhd` on SDIO (`mmc1:0001:1` to `:3`); `wlan1` is an access point, `wlan0` a station whose `wpa_supplicant.conf` names SSID `zhixiang` and is not running |
| Access point | SSID `MINI-REVO-A2270452`, 192.168.179.1/24, `hostapd` from `/data/hostapd.conf` (`hw_mode=a`, 11n/ac, WPA2-PSK CCMP, passphrase `Revopoint3d`, POP2 markers in the file); `dhcpd` leases .100 to .110; the owner saw the beacon on 2026-08-24 |
| Web server | `lighttpd` on port 80 serving `/tmp/webroot`: `cgi-bin/zx_bt.cgi`, `zx_cmd.cgi`, `zx_media.cgi`, `zx_upload.cgi`; `data/ImageL0.bmp`, `ImageL1`, `ImageR0`, `ImageR1` (257,080-byte stereo fringe captures); `zxmain.log`, which logs every extension-unit request. `zx_cmd.cgi?system_cmd=echo s 0x912 1 >/dev/rk_preisp` is the HTTP mirror of the register door |
| SSH | `dropbear` on port 22 |
| USB gadget | configfs, started by `S50usbdevice`; `usb_rndis_en` can add RNDIS, but only `uvc.gs1`, `uvc.gs2` and `hid.usb1` are instantiated on `ffd00000.dwc3`. Recomposing the gadget tears down UVC, so the owner ruled it out |
| Tools on the device | busybox with 254 applets including `devmem`, `i2c*` and `poweroff` |

The stereo fringe BMPs are the only route to raw fringe images, and `0x485` (which exports them) reports failure on this unit; they have not been pulled over the network. The web server and SSH have not been contacted at all.

## 12. Open questions

| Question | What is known |
| --- | --- |
| What drives the idle glow | not an active trigger; every host-side actuator is inert; the proximity path the vendor built for it is absent on this unit |
| Unclassified DSP ids (0x401, 0x480 to 0x482, 0x488 to 0x489, 0x48d to 0x48f, 0x702 to 0x708, 0x7a2, 0x900 to 0x904) and the unswept 0x910 to 0x9ff range | a sweep needs a cleared log ring and costs a power cycle if it hits a timing register |
| `id_msg_algo_set_z_range` and the background and gradient thresholds as a device-side phantom fix | named in the firmware, untested, risky |
| Applying `Distort.bin`, `Prgb.bin` and `LC_RT.bin` | fixtures exist; the plane sweep saw a small radial term; nothing applies them |
| Depth-scale unit | 0.005 mm adopted from the property and confirmed by the cue ball to 0.2%; the device never states a unit |
| RGB silence under plain V4L2 | SDK-ordered paired capture works and yields a near-black JPEG; unexplained |
| Exposure below 10 ms, gain 16, and the ripple on matte white | untested |
| Thermal drift of depth | unmeasured; temperatures only |
| 10 fps end to end | the device delivers 9 to 13 fps at short frame times; the application's model update stays at 2 to 2.5 Hz |
| Multi-device, second cable | one unit, one cable; the 480 Mb/s link has not been separated from the cable |
| Fringe pattern 6 (18-frame high-fps mode) | SDK gates it on firmware 2.9.43; the device has 2.8.7; never attempted |
| Wireless and RNDIS transport | the device runs an AP (`MINI-REVO-A2270452`, 192.168.179.1, WPA2 passphrase `Revopoint3d`), lighttpd on port 80 with `zx_cmd.cgi` mirroring the register door, dropbear on 22, and a configfs gadget that can add RNDIS; recomposing the gadget would tear down UVC, so nothing has been exercised over the network (2026-08-24) |
