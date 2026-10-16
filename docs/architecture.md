# Architecture

This document replaces the 2026-08 architecture record in place; that record's USB protocol work now lives in [protocol-archaeology.md](protocol-archaeology.md), its device facts in [hardware.md](hardware.md), and its run-by-run narrative only in git history. It also absorbs the layout facts from software-followups.md, preview-provenance.md, return-health.md and live-gpu-throughput.md, now under `docs/archive/`.
It describes the code as it stands on 2026-10-15: 83 modules and about 98,000 lines under `src/scanner3d`, two entry points, and the test and tool layout around them.

## What the software is

A Linux toolchain for the Revopoint MINI structured-light scanner with no vendor SDK at runtime. The device computes depth on its own coprocessor and delivers finished 640x400 Y16 frames over UVC; the host's job is to find the device, stream and store frames, register them into one model, fuse and mesh the result, and export it. Pure Python with optional NumPy, SciPy and PySide6 extras; the hardware and protocol layers have no dependencies at all.

Entry points (`pyproject.toml`): `scanner3d` is `scanner3d.cli:main`, `scanner3d-gui` is `scanner3d.gui:main`.

## Layers

| Layer | Modules | Depends on |
| --- | --- | --- |
| Device identity and transport | `discovery`, `usb_descriptors`, `control`, `ownership` | nothing outside the standard library |
| Device commands | `intrinsics`, `depth_scale`, `init_sequence`, `illumination_shutdown`, `depth_exposure`, `rgb_exposure_extension`, `rgb_exposure_length`, `rgb_exposure_info`, `v4l2_controls`, `rgb_frame`, `paired_capture`, `jpeg_inspect` | control, ownership, config |
| Streaming and capture | `v4l2_capture`, `v4l2_stream`, `capture_sequence`, `pointcloud`, `depth_metric`, `metric_correction`, `project`, `session` | the two layers above |
| Registration | `registration`, `icp_plane`, `posegraph`, `revisit`, `pipeline`, `tracking`, `relocalize`, `feature_search`, `multiview`, `joint_refinement`, `turntable`, `pieces`, `coherence`, `compute` | capture, geometry |
| Preparation and fusion | `preparation`, `support_plane`, `denoise`, `fusion`, `simulate`, `tsdf`, `tsdf_surface`, `mesh`, `cloud_export`, `reconstruction_readiness`, `reconstruction_export` | registration |
| Display and diagnostics | `viewer`, `cloud_view`, `gl_cloud_view`, `cloud_viewer`, `gpu_normals`, `live_model`, `cadence`, `capture_evidence`, `coverage`, `depth_plausibility`, `preview_provenance`, `return_health`, `logs` | pipeline, capture |
| Integrators | `cli`, `gui` | everything |
| Offline evidence | `doctor`, `reference`, `usbfs_trace`, `usbmon_evidence` | discovery |

Shared across all layers: `geometry` (`Rigid`, `Point`, used by 37 modules), `errors` (every module), `config`, and `compute`, which selects a `python`, `numpy` or `scipy` backend for the numeric kernels used by ICP, relocalisation, feature search, joint refinement, the turntable model, GPU-free normals and the depth filters.

## The main path

```
discovery -> v4l2_capture (control, ownership, illumination_shutdown) -> v4l2_stream
  -> capture_sequence (pointcloud, geometry)
  -> pipeline (registration, icp_plane, posegraph, revisit)
  -> tsdf -> tsdf_surface -> mesh
  -> reconstruction_export (preparation, reconstruction_readiness)
```

Step by step:

1. `discovery` enumerates USB by VID, PID and serial, never by path, because the device re-enumerates after every stream close (hardware.md section 7). `config` decides which serial is wanted.
2. `v4l2_capture` opens the depth node, streams Y16, and holds the rules about closing: a closed stream is the only idle, and nothing touches the device for six seconds after a close. `illumination_shutdown` sends the inert emitter-off command the owner asked to keep. `depth_exposure` changes the device's frame time and exposure in-stream through `UVCIOC_CTRL_QUERY` and restores them before the close.
3. `v4l2_stream` turns the stream into a sequence of timestamped frames; `capture_sequence` stores them under the configured captures directory with `scan.scanner3d` (`project`) beside them, and `pointcloud` plus `depth_metric` deproject codes to millimetres under the factory intrinsics and the cue-ball metric correction (`metric_correction.CUE_BALL_20260911`; `--no-metric-correction` is the control).
4. `pipeline.reconstruct_sweep` is the frame-by-frame registration: pairwise point-to-plane ICP (`icp_plane`, `registration`), a pose graph with closure edges (`posegraph`), revisit detection (`revisit`), frame travel verdicts, and the owner's rule that an unplaceable frame is dropped and recorded, never a reason to refuse the sweep. `joint_refinement` polishes the result.
5. `tsdf` integrates the placed frames, `tsdf_surface` extracts the surface, `mesh` cleans it.
6. `reconstruction_readiness` decides whether the result may be called a reconstruction, and `reconstruction_export` writes the mesh, cloud and provenance. `preparation` holds the depth clip (`DEPTH_CLIP_NEAR` is never raised; phantoms are fringe-order aliases, not near returns) and the support-plane search.

## Alternative registration paths

| Path | Modules | Who uses it | When |
| --- | --- | --- | --- |
| Frame by frame | `pipeline` | `scanner3d reconstruct` and the GUI, as the default and the fallback | any capture |
| Turntable model | `turntable` (one axis plus a rate, estimated from 60-degree pairs, period pairs by time and a quarter-turn seed; `coherence` checks the image period) | `scanner3d reconstruct` and the GUI when the capture proves a turn | turntable captures; the CLI and GUI call `register_turntable` first, then fall back to `reconstruct_sweep` |
| Pieces | `pieces` (`assemble_capture`): registers the capture as pieces separated by tracking losses, then joins the pieces with `feature_search`, `multiview`, `relocalize` and `joint_refinement` | `scanner3d reconstruct` and the GUI when a capture holds more than one piece | hand-held captures with losses, parts turned mid-scan |
| Live tracking | `tracking` (policy, candidates, recovery hypotheses, keyframe decisions) with `relocalize` and `multiview` | the GUI only, during a hand-held capture | judges each frame against the motion prediction and hold spacing; a loss ends a piece, never the scan |

`cli.py` does not import `tracking`, `relocalize`, `multiview`, `joint_refinement` or `feature_search`; they reach the CLI through `pipeline`, `pieces` and `turntable`. `reconstruction_export` is imported only by the GUI; the CLI's `reconstruct` writes through `pipeline`, `turntable` and `pieces` with `reconstruction_readiness`.

Modules no product path imports but kept on purpose: `quality` and `validation` are the measurement instruments (plane, sphere and cylinder fits, dimension errors, cloud agreement) the surface-oracle CI job and the Phase 2 dimension checks use; `usbmon_evidence` is the decoder for the scanner-014 evidence that protocol-archaeology.md cites. `paired_capture` is reached only by the CLI's `paired-capture` command. The rejected experiment modules (`posegraph_lm`, `keyframe`, `support`, `texture`, `coverage_view`, `rgb_project`) were removed on 2026-10-15; tag `backup/20261015-pre-baseline` holds them.

## Where the tunables live

| Setting | Where | Notes |
| --- | --- | --- |
| Which unit | `SCANNER3D_SERIAL`, then `[scanner] serial` in `$XDG_CONFIG_HOME/scanner3d/config.toml`, then the one attached unit | two units without a serial are refused |
| Captures root | `SCANNER3D_CAPTURES_DIR`, then `[captures] directory` | one namespace per command (`depth-frame`, `rgb-frame`, `paired-capture`, `paired-rgb-series`, `sweep`, `scan`) with dated leaf directories |
| Depth exposure | default 10 ms (`config.DEFAULT_DEPTH_EXPOSURE_MS`, resolved by `config.effective_depth_exposure_ms()`) unless `[captures] depth_exposure_ms` states one; `scanner3d config --set-depth-exposure MS`; `scanner3d sweep --exposure-ms` (wins over the file); the GUI capture dialog | 20 is the power-on value and sends no control; a shortened exposure is recorded in `depth-exposure.json` and `capture.depth_exposure` in `scan.scanner3d`; exit 9 means the device needs a power cycle |
| Timing constants | `depth_exposure.py`: `TIMINGS_US` 7000..20000, `FRAME_TIME_US` and `POWER_ON_EXPOSURE_US` 20000, `SETTLE_DELIVERIES` 12, `QUIET_STOP_S` 6.0, `STABLE_IDENTITY_S` 2.0, `REOPEN_TIMEOUT_S` 10.0, `TRANSPORT_ERRNOS` | the safe close sequence in hardware.md section 7 |
| Registration thresholds | `pipeline.py`: `NOISE_FLOOR`, `MIN_PLACED_FRAMES`; `tracking` and `relocalize` express theirs as multiples of `NOISE_FLOOR` | |
| Depth band | `preparation.DEPTH_CLIP_NEAR` / `DEPTH_CLIP_FAR` (60 / 300) and the registration `DepthBand`; `depth_plausibility.ENVELOPE_NEAR` / `ENVELOPE_FAR` (100 / 200) | the device's real envelope is 100 to 200 mm (hardware.md section 10; the plausibility envelope since 2026-10-15); the clip stays 60 / 300 until each capture records its band |
| Metric correction | `metric_correction.CUE_BALL_20260911` (x 0.9985, y 0.9945, z 0.9985, applied as fy x 0.996 and depth x 1.0015) | |
| Per-capture record | `scan.scanner3d` beside the frames: settings, reconstruction runs, relative paths; `reconstruct` takes that file | |

## Display and diagnostics

The preview and the live model are deliberately separate from the registration code, so a display fault cannot change a capture.

| Module | Role |
| --- | --- |
| `viewer` | Tk false-colour preview with an HTTP `/stats.json` endpoint for scripted checks |
| `return_health` | the valid-pixel fraction of each frame and its trend; a collapse (for example 24% to 3.6% inside one sweep) is shown as the subject leaving the envelope, not as a device fault |
| `preview_provenance` | says on screen what each preview is: live captures publish points only, offline reconstruction publishes its signed-distance surface, and no offline filter is applied to what the preview shows |
| `cadence`, `capture_evidence`, `depth_plausibility` | how many delivered frames one kept frame is worth, decided from the scanner's motion while scanning; a bounded diagnostic journal kept outside the reconstructable scan; and whether a frame's depth values describe a scene at all (a fixed obstruction 60 mm away failed four captures in 2026-08-31 to 09-01) |
| `live_model`, `cloud_view`, `gl_cloud_view`, `cloud_viewer`, `gpu_normals` | the growing model during a capture; `cloud_viewer` picks the OpenGL view when it is available and the software view otherwise; `gpu_normals` computes normals on the GPU with a CPU parity path, and the model still updates at 2 to 2.5 Hz regardless of the device's frame rate |
| `coverage` | which directions of the subject have been seen |
| `logs` | the application's own log file, for a window launched from a desktop menu with no terminal |

## Command-line surface

`scanner3d` subcommands: `config`, `doctor`, `list`, `trace`, `firmware-version`, `inited-sequence`, `depth-intrinsics`, `rgb-exposure-extension`, `rgb-exposure-length`, `rgb-exposure-info`, `depth-scale`, `depth-frame`, `rgb-frame`, `rgb-controls`, `paired-capture`, `paired-rgb-series`, `session`, `depth-frame-to-ply`, `sweep`, `reconstruct`. The first group reads device identity and calibration through the usbfs route and must not run while a stream is open; `sweep` captures; `reconstruct` runs the registration paths above on a `scan.scanner3d`.

The GUI (`scanner3d-gui`, PySide6) adds the live preview with return health and preview provenance, hand-held tracking, the capture dialog with its exposure choice, the live model (`live_model`, `cloud_viewer` choosing between the software and OpenGL cloud views, `gpu_normals`), and the export panel.

## Tests and tools

| Location | Contents |
| --- | --- |
| `tests/` | about 140 `test_*.py` files and the harnesses they share: `fake_v4l2.py` (a fake device for every capture and exposure test), `gui_harness.py` and `qt_offscreen.py`, `tracking_replay.py`, `readiness_replay.py`, the surface-oracle harness and replay with `harness_support.py`, `tsdf_benchmark.py`, `partial_overlap_scene.py`, `workflow_yaml.py`, fixture builders, and `uapi/v4l2_layout.c` for struct layouts |
| `tests/fixtures/` | `mini-config-descriptor.bin`, `camparam/` (`Pl.bin`, `Prgb.bin`, `LC_RT.bin`, `Distort.bin`, `camparam.yaml`), recorded captures and attempts (`scanner-009-depth-capture.json`, `scanner-010/011-rgb-attempt.json`, `scanner-014-usbmon-target.*`), and the frames, metric, quality-bridge, turntable and surface-oracle sets |
| `tools/` | 23 scripts: device probes (`scanner_fps_probe.py`, `scanner_timing_probe.py`, `scanner_lifecycle_probe.py`, `scanner_thermal_soak.py`, `scanner_gain_probe.py`, `scanner_stationary_quality.py` and their analyses), firmware work (`scanner_controller_disasm.py`, `scanner_firmware_inventory.py`), measurement (`sphere_reference.py`, `target_gate.py`, `depth_quality_compare.py`, `scanner_turntable_holdout.py`) and the frozen-revisits audit (`scanner_frozen_revisits.py`, `scanner_candidate_audit.py`, `scanner_revisit_audit.py`, `scanner_replay_inputs.py`). The September campaign's experiment and replay pairs were removed on 2026-10-15 (tag `backup/20261015-pre-baseline`) |
| `reference/` | `analysis/` (trace and UVC state scripts), `probe/` (C++ probe), `tracer/` (usbfs tracer), `targets/reconstruction_v1` |

Owner rule: targeted tests while developing; the full suite once when a feature is done, and on the remote CI hosts, not this machine.

## Reading order

[hardware.md](hardware.md) for what the device is and the rules it imposes; [protocol-archaeology.md](protocol-archaeology.md) for the wire; `status.md` for what works today; the registration, tracking and turntable documents for the paths above.
