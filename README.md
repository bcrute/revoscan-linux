# revoscan-linux

A Linux-native toolchain for the [Revopoint MINI](https://www.revopoint3d.com/) structured-light
3D scanner (USB `2207:110c`). Revopoint ships no Linux consumer software, so this builds the
whole path from the USB bus up with no vendor SDK at runtime: device discovery and the recovered
control protocol, depth and colour capture over plain V4L2, in-stream exposure control, live
hand-held tracking with loss recovery and scanning in pieces, offline registration with a
turntable model, TSDF fusion and mesh export, and a desktop application that shows the colour
camera, the depth camera and the accumulating model at once. Everything quantitative in this
repository was measured on one unit, and the documentation says what each number does and does
not establish.

## What works today

The capture side is solid. The scanner is found from sysfs string descriptors rather than
`/dev/videoN` numbering, depth frames stream at about 4.5 fps (the frame rate follows the frame
time, which stays at 20 ms; a 10 ms exposure alone does not raise it), the colour camera is pumped alongside the depth stream (it delivers
nothing on its own), and every capture writes a `scan.scanner3d` project file beside its frames
recording the depth band, frame spacing, exposure and, after each reconstruction, where the output
went. The depth exposure defaults to 10 ms (since 2026-10-15; `depth_exposure_ms` in the config
file overrides it, `--exposure-ms` on `scanner3d sweep` overrides both, and 20 keeps the power-on
exposure with no control sent). It is set inside one open stream and restored before the stream
closes, which is the only safe way this device will take a control write.

Turntable reconstruction works. A capture whose frames repeat as a full turn is registered as one
axis and one rate with joint angle and centre refinement, which registers full turns coherently
where the frame-by-frame chain wanders; it lands the CAD target at 0.50 mm RMS against the
chain's 0.63 ([docs/registration.md](docs/registration.md)). Frames that never repeat register
frame by frame, each placed by agreement between independent references (previous frame,
keyframe, model sample) rather than by one alignment against its neighbour, with a pose-graph
optimisation against detected loop closures and a held-out closure score that is reported only
when the sweep actually revisits a viewpoint. Registration reports a coherence verdict read from
the images themselves, the support plane is removed per frame before registration and before
fusion, and a reconstruction that cannot be evidence (too few viewpoints, a fused surface that
disagrees with the frames it was fused from, an unclosed tracking loss) is refused rather than
published.

The desktop application captures, pauses, reconstructs and exports. Pause lets you pick the
object up and carry on into the same capture as a new piece; a tracking loss never ends the scan
but starts a new piece the same way; pieces are joined live when the scanner recognises overlap
and otherwise at Reconstruct, and a piece that cannot be placed safely is left out with its
reason rather than guessed. The exported mesh is a TSDF surface fused from the full-resolution
frames at the corrected poses, staged, hashed and published in one atomic rename, and the panel
under the model always names what is mounted (measured points, or a derived surface) and which
renderer is drawing it.

Two limits head everything else:

1. **Hand-held tracking is not yet reliable.** Every hand-held capture by the owner since
   2026-09-24 ended in a tracking loss. The tracker runs at the hardware's 4.5 depth frames a
   second, accepted poses drift by millimetres, and a piece can still contain a wrong stretch
   that no gate sees (a wrong-basin adjacent step is now caught; slow drift on a small patch is
   not). The 2026-09 campaign of registration experiments is written up in
   [docs/reliability-campaign.md](docs/reliability-campaign.md); the live tracker, loss
   handling, recovery and pieces are in [docs/tracking.md](docs/tracking.md).
2. **Dimensional accuracy is passing on reanalysis, fresh acquisitions owed.** Three 2026-09-10
   turns of the printed platform, re-registered under the 2026-09-24 joint refinement, read
   +0.10 to +0.24 mm against calipers, inside the owner's 0.2 mm + 0.3% tolerance, and the fused
   full-turn cue ball reads 57.174 mm against 57.265 mm (-0.16%); but those are one stream
   reprocessed, not independent acquisitions, and no second component has been scanned
   ([docs/metric-accuracy.md](docs/metric-accuracy.md)).

A 2026-10-15 audit adds the reason both are harder than they should be: every capture on disk
was taken at 200 to 273 mm median depth, outside the sensor's published 100 to 200 mm working
distance, and every application capture ran at the saturating 20 ms power-on exposure. The
registration campaigns, the gates and the metric correction were all tuned on that data. The
current state, the acceptance criteria, the scorecard and the next steps in order are in
[docs/status.md](docs/status.md).

Other known gaps: metal parts return about 2% of pixels under the blue light (chalk spray is the
practical fix and has not been tried); the projector cannot be turned off from the host, so a
closed stream is the only idle; and there is no distance readout in the application yet.

## Quick start

Requirements: CPython 3.14 (`>=3.14,<3.15`), Linux with `sysfs` mounted at `/sys`. No root, no
udev rule and no system package is needed; the device nodes must be readable and writable by
your user.

```bash
uv venv --python 3.14 .venv
uv pip install -e '.[dev]'        # everything: numpy, scipy, PySide6, ruff, mypy, pytest
# or, for use rather than development:
uv pip install -e '.[gui,scipy]'  # the window and the fast registration backend
uv pip install -e '.[gpu]'        # adds PyOpenGL for the hardware model view and GPU normals
```

Always run the project through `.venv/bin/python` (or with the venv activated). The system
`python3` on the owner's machine is older than 3.14 and fails on valid 3.14 syntax in
`discovery.py` with a misleading `SyntaxError`.

The three commands you use day to day:

```
scanner3d-gui                                    # desktop application
scanner3d config --set-captures-dir ~/scans      # where captures go, once
scanner3d sweep                                  # capture into ~/scans/sweep/<date>-<time>
scanner3d reconstruct FRAMES_DIR --backend scipy # register and score it
scanner3d reconstruct FRAMES_DIR --depth-band 130 275   # clip to the subject; see Configuration
```

`scanner3d-gui` opens the window: the colour camera for positioning, the depth camera for what
is actually being captured, and the model, orbitable, with under-scanned surface in soft red and
the newest frame lifted towards white. A live readout says whether your rotation speed is in the
band that registers well. Start capture asks for a scan name (blank means a dated folder) and
writes under `<captures>/scan/`; Pause and Resume, Stop, and Reconstruct + export are buttons.
Reconstruct asks for the capture's `scan.scanner3d` file, or any frame of an older capture that
has none, and writes `registered_cloud.ply`, `mesh.ply`, `mesh.obj` and `reconstruction.json`
into a new folder inside the capture.

`scanner3d sweep` streams depth frames to a fresh dated directory under the captures root
(or to the directory you name). Defaults: deliver 1250 frames, keep one in 3, stop after 400 s.
`--rgb` saves colour frames too. The exposure is 10 ms unless the config file or `--exposure-ms`
says otherwise; `--exposure-ms 20` keeps the power-on exposure and sends no control, and a sweep
with `--rgb` falls back to it (a named shorter exposure is not combinable with `--rgb`).
`--frame-time-ms` (7 to 20, default 20) sets the delivery rate: about 9 frames a second at 10. Turn the object slowly and come back to where you started: a sweep
that never revisits a viewpoint gets no closure score at all.

`scanner3d reconstruct` takes the capture folder, its project file or any frame inside it,
registers every frame, fuses and exports, and prints the report. `--workers 8` makes the
pairwise-alignment stage take minutes instead of tens of minutes on a 146-frame capture.
`--no-turntable`, `--no-joint-refinement`, `--no-metric-correction` and `--ignore-live-joins`
each switch off one default so a result can be compared with and without it.
`--dense-fit` switches on a fit that is under test (`scanner3d.dense_fit`: each frame placed
from its whole depth image, for long parts the default fit slides along); it is off by
default, takes one to two seconds a frame, and applies only where frames are registered one
by one. `--dense-fit-on gpu` does that fit's search of restarts, most of its time, on the graphics
card (OpenGL 4.3 compute, double precision; the CPU's answer to rounding, and the CPU itself
if no card answers).

Practical advice on distance, exposure, speed, lighting and surface preparation is in
[docs/capture-guide.md](docs/capture-guide.md).

## Configuration

`~/.config/scanner3d/config.toml` (or `$XDG_CONFIG_HOME/scanner3d/config.toml`) holds the
persistent settings. `scanner3d config` prints what is set, where each value came from and where
each capture command would write right now; `--set-...` and `--unset-...` rewrite one key and
preserve every other line of the file, comments included.

| Table | Key | Set with | Override | Meaning |
| --- | --- | --- | --- | --- |
| `[scanner]` | `serial` | edit the file | `SCANNER3D_SERIAL` | Which unit to touch. Unset, the single attached device is used; with several attached the command refuses to guess, because several operations here detach kernel drivers. |
| `[captures]` | `directory` | `--set-captures-dir DIR` / `--unset-captures-dir` | `SCANNER3D_CAPTURES_DIR` | The captures root. Each command claims a subdirectory named after itself (`sweep/`, `depth-frame/`, `scan/` for the application) and every run gets a freshly created directory inside it, dated or named by you, never one that already exists. |
| `[captures]` | `depth_exposure_ms` | `--set-depth-exposure MS` / `--unset-depth-exposure` | `--exposure-ms` on `sweep` | The capture depth exposure, whole milliseconds 7 to 20, read by the desktop application and by `sweep` (where `--exposure-ms` wins). Unset means 10, the default since 2026-10-15. 20 (the power-on value) sends no control. |
| `[captures]` | `depth_frame_time_ms` | `--set-depth-frame-time MS` / `--unset-depth-frame-time` | `--frame-time-ms` on `sweep` | The capture depth frame time, whole milliseconds 7 to 20, read by the desktop application and `sweep`; it sets the delivery rate (about 4.6 frames a second at 20, 9 at 10). Default 20, the power-on value. An exposure longer than it is cut to it. |
| `[registration]` | `depth_band` | `--set-depth-band NEAR FAR` / `--unset-depth-band` | `--depth-band` on `reconstruct` | The interval the subject occupies, in millimetres on this unit. Read by `reconstruct`, `tools/target_gate.py` and the application (the **keep depths** pair in the technical bar, with **Remember** writing it here). Unset, the sensor's own 60 to 300 is kept. |

`SCANNER3D_VIEWER` is an environment variable rather than a key: `software` forces the CPU
renderer, `opengl` demands the graphics card and reports loudly if it still has to fall back,
anything else prefers the card and falls back automatically. It never stops the window opening.

```toml
[captures]
directory = "/home/you/scans"
# depth_exposure_ms = 20   # only for a dark or metallic subject; unset means 10

[registration]
depth_band = [130, 275]
```

Two recommendations follow from the 2026-10-15 audit:

- **Leave the exposure at its 10 ms default for white prints.** The 20 ms power-on exposure
  saturates white PLA with a fringe-periodic bias of about 0.5 mm; 10 ms cuts plane RMS on the
  same pixels from 0.41 to 0.039 mm; the frame rate stays at about 4.6 fps. Dark parts may still want
  20 ms (`depth_exposure_ms = 20`, or the window's exposure choice).
  A shorter exposure applies to the capture's own stream only, with the preview staying at
  20 ms and the colour camera off for that capture, and the window will not start another
  capture until a restoration it could not verify has been cleared with **Scanner unplugged and
  replugged**.
- **Keep the subject inside 100 to 200 mm.** That is the MINI's published working distance, and
  the fringe-order alias law found on 2026-09-04 spans about the same range, so the phantom
  returns seen beyond it are what scanning out of range looks like. The audit found every
  capture on disk at 200 to 273 mm. State `depth_band` as the interval the subject actually
  occupies at that distance; the `130 275` example above is the band the out-of-range 2026-09
  captures used. Anything static in the room inside the band (a bottle behind the turntable, the
  wall) registers as a second rigid body that does not turn with the subject, and no closure
  score notices.

An explicit `--output-dir`, or `sweep`'s positional output directory, is used exactly as given,
existing or not. A relative path written into the config file is resolved against the directory
holding `config.toml`; `SCANNER3D_CAPTURES_DIR` is resolved against the working directory. A scan
name typed into the application is one folder name, not a path: `.`, `..`, separators and control
characters are refused before anything is created.

## CLI

Every command is dry by default unless the table says otherwise: without its named opt-in it
opens nothing and prints what it would do. `--json` and `--json-out PATH` are available on most
of them; `--serial` is required wherever hardware is touched.

| Command | What it does |
| --- | --- |
| `scanner3d list` | Attached matching devices, one line each (sysfs only). |
| `scanner3d config` | Show or set the persistent settings above. |
| `scanner3d doctor` | Human-readable diagnostic; `--json`, `--json-out`. `--reference-probe` runs the external vendor-SDK probe (touches hardware). |
| `scanner3d sweep [OUTPUT]` | Stream depth frames to a directory (starts a stream). `--frames`, `--decimate`, `--duration`, `--rgb`, `--exposure-ms`, `--frame-time-ms`, `--serial`. |
| `scanner3d reconstruct FRAMES` | Register, fuse and export a capture offline. `--backend`, `--workers`, `--stride`, `--depth-band`, `--point-to-point`, `--no-robust`, `--no-turntable`, `--no-joint-refinement`, `--no-metric-correction`, `--ignore-live-joins`, `--dense-fit`, `--dense-fit-on`, `--poses-out`. |
| `scanner3d session PATH` | Inspect a scan session manifest offline; `--verify` re-hashes every artifact, `--redact` for a shareable report. |
| `scanner3d depth-frame-to-ply FRAME OUT` | Deproject one raw frame to PLY with calibration given on the command line (`--fx --fy --cx --cy --depth-scale --calibration-source` all required). |
| `scanner3d trace FILE` | Decode a recorded usbfs trace offline. |
| `scanner3d firmware-version` | The one owned read-only vendor control request; `--execute`, `--detach-uvcvideo-from-interface-0`. |
| `scanner3d inited-sequence` | The four-transfer `/tmp/inited` exchange; `--execute-write-sequence` WRITES to the scanner. |
| `scanner3d depth-intrinsics` | Read the factory `/data/camparam/Pl.bin` record; `--execute-calibration-read` WRITES the key. |
| `scanner3d depth-scale` | Read the `0x918` depth-scale property; `--execute-depth-scale-read` WRITES the property id (must be typed in full). |
| `scanner3d depth-frame` | One bounded Y16 640x400 depth frame over V4L2; `--execute-depth-frame-capture --output-dir`. |
| `scanner3d rgb-frame` | One bounded MJPG 1280x800 RGB frame over V4L2; `--execute-rgb-frame-capture --output-dir`. |
| `scanner3d rgb-controls` | Fixed read-only RGB control inventory; `--read-rgb-controls`. |
| `scanner3d rgb-exposure-extension` | One fixed `GET_CUR` on the RGB extension; `--execute-rgb-exposure-extension-read`. |
| `scanner3d rgb-exposure-length` | One fixed `GET_LEN` on the same selector; `--execute-rgb-exposure-length-read`. |
| `scanner3d rgb-exposure-info` | One fixed `GET_INFO` on the same selector; `--execute-rgb-exposure-info-read`. |
| `scanner3d paired-capture` | Depth-first then one RGB frame; `--start-depth-first-rgb-second --output-dir`. |
| `scanner3d paired-rgb-series` | Depth-first then three RGB frames; `--start-depth-first-rgb-series --output-dir`, optionally `--read-rgb-controls-during-series`. |

`doctor` reports a status string and a distinct exit code per failure class (`device_absent` 2,
`permission_denied` 3, `no_frames` 4, `unsupported_mode` 5, `unexpected_identity` 6,
`internal_error` 7); checks it skipped are reported as `not run`, never as passed. The probe
commands have their own status tables, documented with the protocol in
[docs/protocol-archaeology.md](docs/protocol-archaeology.md).

## Development setup and quality gates

```bash
uv venv --python 3.14 .venv
uv pip install -e '.[dev]'
```

Or without `uv`: `python3.14 -m venv .venv && . .venv/bin/activate && pip install -e '.[dev]'`.

**Do not use `uv sync` bare.** The development tooling is a `[project.optional-dependencies]`
extra, not a PEP 735 dependency group, so `uv sync --all-groups` uninstalls `pytest`, `ruff`,
`mypy` and `coverage` instead of installing them. The lockfile-driven form is
`uv sync --frozen --extra dev`, which is what CI runs.

Every gate runs offline and needs no hardware. The test suite is fixture-driven: it synthesizes
fake `sysfs` and `dev` trees, replays a recorded byte-for-byte configuration descriptor and the
nine real frames under `tests/fixtures/frames/`, and never touches a device.

| Purpose | Command |
| --- | --- |
| Format | `.venv/bin/ruff format --check .` |
| Lint | `.venv/bin/ruff check .` |
| Types | `.venv/bin/mypy` |
| Tests | `.venv/bin/pytest` |
| Surface regression oracle | `.venv/bin/python -m tests.surface_oracle_harness --out surface-oracle-report.json` |

`.github/workflows/ci.yml` runs those as three parallel jobs on CPython 3.14 (static quality, the
offline test suite, and the surface regression oracle, which uploads its JSON report even when it
fails). The full suite takes about 30 minutes; the owner's rule is targeted tests while
developing and the full suite once when a feature is done, queued on the remote CI hosts rather
than run on the development PC (see the repository's `AGENTS.md`). The harness, replay and
fixture-builder modules without a `test_` prefix (`tests/surface_oracle_harness.py`,
`tests/surface_oracle_replay.py`, `tests/build_surface_oracle_fixtures.py`,
`tests/tsdf_benchmark.py` and their siblings) are commands and libraries that pytest does not
collect; the oracle harness has a `test_*` companion that proves it fails when it should. What the
surface oracle proves, and the conclusions of the depth-completion and shell-discriminant studies,
are in [docs/depth-processing.md](docs/depth-processing.md). Those two studies and the
reconstruction-quality harness job were removed from the tree on 2026-10-15; their code, fixtures
and tests are kept in git under the tag `backup/20261015-pre-baseline`.

## Opt-in hardware probes

These commands exist to recover and verify the vendor protocol one bounded transfer at a time.
Each is fixed at import to exactly one request or lifecycle, takes no flag that could vary a
packet, and is dry unless its own opt-in flag is given. What each one found on this unit, byte
for byte, is in [docs/protocol-archaeology.md](docs/protocol-archaeology.md); how the device
behaves (re-enumeration, exposure, emitter, timing, calibration) is in
[docs/hardware.md](docs/hardware.md).

| Command | What it touches | Opt-in |
| --- | --- | --- |
| `firmware-version` | One UVC `GET_CUR` for the firmware and algorithm version strings. Direct: `EBUSY`, because `uvcvideo` owns interface 0. | `--execute` |
| `firmware-version --detach-uvcvideo-from-interface-0` | The same read after `USBDEVFS_DISCONNECT` and claim on interface 0, then release and reconnect from a `finally`. | `--execute` |
| `inited-sequence` | Four 60-byte transfers to extension unit 4: select `/tmp/inited`, two reads, a clearing write. | `--execute-write-sequence` |
| `depth-intrinsics` | The vendor file-read protocol for `/data/camparam/Pl.bin`, at most 10 transfers, 256-byte capacity, clearing write owed. | `--execute-calibration-read` |
| `depth-scale` | Two transfers for property `0x918`; no clearing transfer exists in the vendor helper and none is invented. | `--execute-depth-scale-read` |
| `depth-frame`, `paired-capture`, `paired-rgb-series` | A depth `STREAMON` over V4L2, then one owed blue-light shutdown write through interface 0 after teardown. | `--execute-depth-frame-capture`, `--start-depth-first-rgb-second`, `--start-depth-first-rgb-series` |
| `rgb-frame`, `rgb-controls` | The RGB V4L2 node only; `uvcvideo` stays bound and nothing is written. | `--execute-rgb-frame-capture`, `--read-rgb-controls` |
| `rgb-exposure-extension`, `-length`, `-info` | One `GET_CUR`, `GET_LEN` or `GET_INFO` on selector `0x12` of entity 4; every physical run owes one off write afterwards. | `--execute-rgb-exposure-*-read` |
| `doctor --reference-probe` | Runs the external vendor-SDK probe under `reference/probe/`, built against an SDK you supply, SHA-256 checked against `src/scanner3d/data/sdk-manifest.json`, capped at 15 s. | `--reference-probe --sdk-root DIR --probe-binary PATH` |
| `reference/tracer/` | `LD_PRELOAD` interposer that records one process's `USBDEVFS_*` ioctls to one usbfs node; `scanner3d trace` decodes the file offline. Observation only. | `SCANNER3D_TRACE_TARGET` and `SCANNER3D_TRACE_OUT` both set |

Safety, in one list:

- `inited-sequence`, `depth-intrinsics` and `depth-scale` **WRITE to the scanner**. Each uses a
  deliberately distinct opt-in flag so a habit formed on the read-only command cannot write by
  accident; `depth-scale` and the capture commands are parsed with `allow_abbrev=False`, so the
  flag must be typed in full. Several refuse any serial but the one unit the owner authorized.
- Every command that takes interface 0 from `uvcvideo` gives it back from a `finally`, on
  success, failure, exception, SIGINT and SIGTERM, at most once. A cleanup that does not fully
  succeed forces exit code 9, is never reported as success, and prints the exact rebind or
  **replug** needed to recover. A clearing write that fails is exit 14 and outranks everything
  but 9.
- The device **re-enumerates for about 0.39 s every time a depth stream closes**, and a control
  write sent while the USB stack is still settling hangs it; the only recovery is to **unplug and
  replug**. The exposure sequence therefore waits a **6 s quiet boundary** with no device I/O
  after the preview's streams close, requires a stable identity before it reads the timing,
  refuses anything but 20/20 ms, and performs every write inside one open stream. The window
  shows a red banner and starts no further capture until **Scanner unplugged and replugged** is
  pressed when a restoration could not be verified.
- An executed depth capture owes one fixed blue-light shutdown write after exhaustive V4L2
  teardown. "Accepted" means the 60-byte transfer returned its length; there is no optical
  readback, so a failed or missing finalizer is a failed capture and the report says to rerun
  the bounded finalizer or physically unplug the scanner rather than claim the light is off. The
  projector cannot otherwise be turned off from the host.
- The effect of a driver detach on an active capture has not been measured. Do not run the
  probes while the application or a sweep is streaming.

## Repository layout

```
src/scanner3d/
  cli.py, gui.py                 the scanner3d and scanner3d-gui entry points
  config.py, project.py          config.toml keys; the scan.scanner3d project file
  discovery.py, usb_descriptors.py, doctor.py, errors.py
                                 sysfs discovery, descriptor parsing, diagnosis, exit codes
  control.py, ownership.py, init_sequence.py, intrinsics.py, depth_scale.py,
  illumination_shutdown.py, rgb_exposure_*.py
                                 the bounded vendor-channel probes and the interface-0 lifecycle
  v4l2_capture.py, v4l2_stream.py, v4l2_controls.py, rgb_frame.py, paired_capture.py,
  capture_sequence.py, depth_exposure.py, cadence.py
                                 V4L2 single-frame and streaming capture, in-stream exposure
  depth_metric.py, metric_correction.py, preparation.py, support_plane.py, denoise.py,
  return_health.py, depth_plausibility.py
                                 frame to points, the unit's correction, per-frame cleaning
  tracking.py, keyframe.py, relocalize.py, feature_search.py, pieces.py, live_model.py
                                 live tracking, loss recovery, scanning in pieces
  registration.py, icp_plane.py, multiview.py, revisit.py, posegraph.py, posegraph_lm.py,
  turntable.py, joint_refinement.py, coherence.py
                                 offline registration, the turntable model, closure scoring
  tsdf.py, tsdf_surface.py, fusion.py, mesh.py, texture.py, reconstruction_export.py,
  reconstruction_readiness.py, pointcloud.py, cloud_export.py
                                 fusion, meshing, the refusal gates, PLY/OBJ writing
  quality.py, simulate.py        offline oracles (not in the product path)
  cloud_viewer.py, gl_cloud_view.py, cloud_view.py, coverage*.py, preview_provenance.py
                                 the model view (OpenGL with software fallback) and coverage colouring
  compute.py, gpu_normals.py     python / numpy / scipy backends; optional GPU normals
  usbfs_trace.py, reference.py, session.py
                                 trace decoding, the SDK probe adapter, session manifests
  data/sdk-manifest.json         pinned SDK hashes, shipped so an installed CLI can verify the probe
tests/                           fixture-driven suite, harnesses, replays and fixtures
tools/                           one-off measurement scripts; tools/target_gate.py is the CAD gate
reference/probe/                 standalone C++ reference probe (source only)
reference/tracer/                LD_PRELOAD usbfs ioctl tracer (source only)
reference/analysis/, reference/targets/
                                 offline analysis scripts and the CAD target
docs/                            see below; docs/archive/ holds the originals
```

The main path and how the modules hand off to each other are described in
[docs/architecture.md](docs/architecture.md).

## Documentation

| Document | One line |
| --- | --- |
| [docs/status.md](docs/status.md) | Current state, acceptance criteria, scorecard, the 2026-10-15 audit finding and the next steps in order. |
| [docs/hardware.md](docs/hardware.md) | The device as it behaves: controls, timing, exposure, emitter, USB quirks, calibration, firmware. |
| [docs/protocol-archaeology.md](docs/protocol-archaeology.md) | The USB and DSP command reference recovered from the vendor SDK, with every measured exchange. |
| [docs/architecture.md](docs/architecture.md) | Package layout and the main capture-to-export path. |
| [docs/metric-accuracy.md](docs/metric-accuracy.md) | Calibration, the cue-ball correction and every size measurement, with what each establishes. |
| [docs/reliability-campaign.md](docs/reliability-campaign.md) | The 2026-09 tracker campaign: experiments run, rejected and kept. |
| [docs/tracking.md](docs/tracking.md) | Live hand-held tracking, loss, recovery, scanning in pieces and joint refinement. |
| [docs/capture-guide.md](docs/capture-guide.md) | Practical capture advice: distance, exposure, speed, surfaces, the turntable. |
| [docs/registration.md](docs/registration.md) | Offline reconstruction: the turntable model, coherence, closure scoring, fusion and export. |
| [docs/depth-processing.md](docs/depth-processing.md) | Per-frame depth facts and the completion, temporal and weighted-fusion studies. |
| [docs/archive/](docs/archive/) | The original per-topic notes, kept unmodified and not maintained. |

Pull request and commit conventions, the CI fleet rule and the per-session workspace rule are in
the repository's `AGENTS.md` and `CLAUDE.md`.
