"""The window's Reconstruct action without the window: register, check, export a mesh.

``scanner3d reconstruct`` registers a capture and writes poses and a report, but
no cloud and no mesh; the mesh has only ever come from the window
(``gui.MainWindow`` -> :func:`scanner3d.reconstruction_export.export_reconstruction`).
A job on the fleet has no display, so this tool runs the same steps in the same
order with the window's own settings:

* the capture reader, the shared preparation path and the depth band;
* the support band masked out of the frames that are fused;
* the turntable model first, the frame-by-frame chain if it is not one;
* the coherence check, refusing a definite disagreement;
* the export, with the window's voxel budget and tiling decision.

A capture scanned in pieces is not handled here (the window is, for that).

    .venv/bin/python tools/headless_export.py CAPTURE SUMMARY.json \
        [--depth-band 60 250] [--poses-out POSES.json] [--workers N] \
        [--thin-cloud-to-fit]

One thing the window does not do, and only when asked: the export writes the
placed registration clouds as one point cloud, and its writer stops at
2,048,000 points. A subject that fills the picture keeps about 2000 points a
frame, so about 1030 frames of it are refused (2026-11-10, the truck bed: 1950
frames, 3,866,451 points). ``--thin-cloud-to-fit`` then keeps every n-th point
of each placed cloud, after registration and the coherence check and for the
export only. The mesh is fused from the full frames either way; the summary
and the export's own record say what was thinned.

The export lands in a new folder inside CAPTURE, as the window's does. The
summary names it, with the registration, the coherence statement and the mesh's
size. Exit 0 exported, 1 refused (the summary says by what), 2 unusable input.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Sequence
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from scanner3d.capture_sequence import read_capture_sequence  # noqa: E402
from scanner3d.coherence import check_coherence  # noqa: E402
from scanner3d.compute import AUTO_BACKEND  # noqa: E402
from scanner3d.errors import ScannerError  # noqa: E402
from scanner3d.geometry import Point  # noqa: E402
from scanner3d.metric_correction import (  # noqa: E402
    calibrated_deprojection,
    calibration_source_statement,
)
from scanner3d.pipeline import reconstruct_sweep  # noqa: E402
from scanner3d.pointcloud import MAX_POINTS  # noqa: E402
from scanner3d.preparation import (  # noqa: E402
    RECONSTRUCT_POINTS,
    DepthBand,
    FusionMaskSummary,
    PreparationSummary,
    ensure_depth_band,
    filter_statement,
    mask_support_band,
    preparation_unit,
    prepare_frame,
)
from scanner3d.project import capture_frame_times, resolve_capture_input  # noqa: E402
from scanner3d.reconstruction_export import (  # noqa: E402
    TILED_ABOVE_VOXEL,
    export_reconstruction,
)
from scanner3d.reconstruction_readiness import ReconstructionRefused  # noqa: E402
from scanner3d.turntable import (  # noqa: E402
    TurntableNotDetected,
    TurntableRegistration,
    TurntableUnusable,
    register_turntable,
)

#: The window's own numbers (gui.RECONSTRUCT_VOXEL_BUDGET, TILING_REFERENCE_BUDGET),
#: repeated rather than imported so this tool does not load the GUI toolkit.
WINDOW_BUDGET = 128 * 128 * 128


#: The cloud writer's ceiling, the one the export refuses past.
CLOUD_CEILING = MAX_POINTS


def say(message: str) -> None:
    print(message, flush=True)


def thin_to_fit(
    clouds: Sequence[Sequence[Point]], ceiling: int
) -> tuple[list[Sequence[Point]], dict[str, int] | None]:
    """The clouds, each thinned by one common share so that together they fit ``ceiling``.

    Every n-th point of each cloud, the same share of every frame, so no frame
    loses its place in the cloud to another. Clouds that already fit are
    returned as they are, with None for the account.
    """
    total = sum(len(cloud) for cloud in clouds)
    if total <= ceiling:
        return list(clouds), None
    thinned: list[Sequence[Point]] = []
    for cloud in clouds:
        keep = len(cloud) * ceiling // total
        if keep <= 0:
            thinned.append(cloud[:0])
            continue
        step = len(cloud) / keep
        thinned.append([cloud[int(index * step)] for index in range(keep)])
    return thinned, {
        "ceiling": ceiling,
        "points_before": total,
        "points_after": sum(len(cloud) for cloud in thinned),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("summary", type=Path)
    parser.add_argument("--depth-band", type=float, nargs=2, default=(60.0, 250.0))
    parser.add_argument("--poses-out", type=Path, default=None)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument(
        "--thin-cloud-to-fit",
        action="store_true",
        help="thin the placed clouds evenly when they pass the cloud writer's ceiling",
    )
    args = parser.parse_args(argv)

    began = time.time()
    summary: dict[str, object] = {"kind": "headless-export", "capture": str(args.capture)}

    def finish(code: int) -> int:
        summary["seconds"] = round(time.time() - began)
        args.summary.write_text(json.dumps(summary, indent=1, default=str) + "\n", encoding="utf-8")
        return code

    try:
        frames_dir, project_path = resolve_capture_input(args.capture)
        sequence = read_capture_sequence(frames_dir)
        band = ensure_depth_band(DepthBand(near=args.depth_band[0], far=args.depth_band[1]))
    except ScannerError as exc:
        summary["unusable"] = f"{type(exc).__name__}: {exc}"
        return finish(2)
    if len(sequence.as_pieces()) > 1:
        summary["unusable"] = "scanned in pieces; use the window"
        return finish(2)
    paths = sequence.paths
    if len(paths) < 3:
        summary["unusable"] = f"{len(paths)} usable frame(s); a sweep needs at least three"
        return finish(2)
    boundaries = sequence.boundaries()
    intrinsics, depth_scale, correction = calibrated_deprojection()

    prepared = []
    fusion_frames = []
    for index, path in enumerate(paths):
        raw = path.read_bytes()
        frame = prepare_frame(
            raw,
            target_points=RECONSTRUCT_POINTS,
            depth_band=band,
            intrinsics=intrinsics,
            depth_scale=depth_scale,
        )
        prepared.append(frame)
        fusion_frames.append(
            mask_support_band(raw, frame.support, intrinsics=intrinsics, depth_scale=depth_scale)
        )
        if index % 200 == 0 or index == len(paths) - 1:
            say(f"read {index + 1}/{len(paths)} frames")
    clouds = [frame.points for frame in prepared]
    preparation = PreparationSummary.of(prepared)
    fusion = FusionMaskSummary.of(fusion_frames)
    raw_frames = [frame.raw for frame in fusion_frames]
    say(preparation.summary_line())
    say(fusion.summary_line())
    if correction is not None:
        say(correction.statement())

    turntable: TurntableRegistration | None = None
    if not boundaries:
        try:
            turntable = register_turntable(
                clouds,
                raws=raw_frames,
                depth_scale=depth_scale,
                times=capture_frame_times(paths, project_path),
                backend=AUTO_BACKEND,
                on_progress=say,
            )
        except TurntableNotDetected as exc:
            say(f"registering frame by frame: {exc}")
            summary["turntable"] = f"not detected: {exc}"
        except TurntableUnusable as exc:
            say(f"registering frame by frame; the turntable model was refused: {exc}")
            summary["turntable"] = f"refused: {exc}"
    try:
        if turntable is not None:
            result = turntable.as_reconstruction()
            say(turntable.statement())
            summary["registration"] = turntable.as_dict()
        else:
            result = reconstruct_sweep(
                clouds,
                backend=AUTO_BACKEND,
                workers=args.workers,
                bridges=boundaries,
                on_progress=say,
            )
            summary["registration"] = {
                "registration": "frame-by-frame",
                "placed_frames": len(result.poses),
                "dropped_frames": len(result.dropped),
            }
    except ScannerError as exc:
        summary["refused_by"] = "registration"
        summary["refusal"] = f"{type(exc).__name__}: {exc}"
        say(f"reconstruction refused: {exc}")
        return finish(1)

    positions = result.positions
    clouds = [clouds[index] for index in positions]
    fusion_frames = [fusion_frames[index] for index in positions]
    raw_frames = [frame.raw for frame in fusion_frames]
    if result.dropped:
        fusion = FusionMaskSummary.of(fusion_frames)
    summary["frames"] = {"read": len(paths), "placed": len(positions)}
    summary["converged"] = result.converged

    coherence = check_coherence(
        raw_frames,
        list(result.poses),
        intrinsics=intrinsics,
        depth_scale=depth_scale,
        depth_band=band,
    )
    say(f"coherence: {coherence.statement()}")
    summary["coherence"] = coherence.as_dict()
    if args.poses_out is not None:
        # Written whether or not the export is refused: a refused scan's poses
        # are the evidence of what was refused. Named as poses, not as a result.
        args.poses_out.write_text(
            json.dumps(
                [
                    {"frame": index, "path": str(paths[index]), **pose.as_dict()}
                    for index, pose in zip(positions, result.poses, strict=True)
                ]
            )
            + "\n",
            encoding="utf-8",
        )
    if coherence.coherent is False:
        summary["refused_by"] = "coherence"
        summary["refusal"] = coherence.refusal_text()
        say(coherence.refusal_text())
        return finish(1)

    per_frame_filter = filter_statement(preparation, fusion)
    if args.thin_cloud_to_fit:
        clouds, thinned = thin_to_fit(clouds, CLOUD_CEILING)
        if thinned is not None:
            summary["cloud_thinned"] = thinned
            statement = (
                f"the placed clouds were thinned evenly after registration, from "
                f"{thinned['points_before']} to {thinned['points_after']} points, to fit the "
                f"cloud writer's {thinned['ceiling']}-point ceiling; the mesh is fused from "
                "the full frames"
            )
            say(statement)
            per_frame_filter = f"{per_frame_filter}; {statement}"

    try:
        export = export_reconstruction(
            frames_dir,
            clouds,
            list(result.poses),
            raw_frames=raw_frames,
            intrinsics=intrinsics,
            registration=result,
            unit=preparation_unit(),
            depth_scale=depth_scale,
            calibration_source=calibration_source_statement(),
            points_per_frame_target=RECONSTRUCT_POINTS,
            per_frame_filter=per_frame_filter,
            preparation=preparation.as_dict(fusion),
            voxel_budget=WINDOW_BUDGET,
            on_progress=say,
            depth_band=band,
            tiled_above_voxel=TILED_ABOVE_VOXEL,
            tiled_reference_budget=WINDOW_BUDGET,
        )
    except ReconstructionRefused as refusal:
        summary["refused_by"] = "readiness"
        summary["refusal"] = refusal.readiness.refusal_text()
        say(refusal.readiness.refusal_text())
        return finish(1)
    except ScannerError as exc:
        summary["refused_by"] = "export"
        summary["refusal"] = f"{type(exc).__name__}: {exc}"
        say(f"export refused: {exc}")
        return finish(1)

    summary["export"] = {
        "directory": str(export.directory),
        "field": type(export.resolution).__name__,
        "resolution": export.resolution.summary,
        "points": export.point_count,
        "vertices": export.vertex_count,
        "faces": export.face_count,
        "files": sorted(path.name for path in export.directory.iterdir()),
    }
    say(f"exported {export.vertex_count} vertices, {export.face_count} faces to {export.directory}")
    return finish(0)


if __name__ == "__main__":
    raise SystemExit(main())
