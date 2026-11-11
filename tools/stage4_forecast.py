"""Stage 4's forecast: the designed part scanned cleanly, and what each fusion hands back.

Synthetic and offline. The assembled ``detailed_part_v1``, alone or on a
table, is rendered from the recipe's two rings at ten aims along its length,
fused under the true poses with a truncation of 3 voxels (what ships) and of
2 (R10's proposal), and each mesh is read by ``tools/stage4_score.py``. The
registration is not in it: this is what the fusion and the scorer do to a
scan that is placed perfectly. Lines: docs/roadmap.md, status log,
2026-11-11, "Stage 4's forecast", written before this tool was run.

    .venv/bin/python tools/stage4_forecast.py OUTPUT_DIR [--workers 4] [--directions 36]
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import sys
import time
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import drift_against_truth as drift  # noqa: E402
import r10_truncation_replay as replay  # noqa: E402
import stage4_part_check as check  # noqa: E402
import stage4_score  # noqa: E402

from scanner3d.geometry import Rigid  # noqa: E402
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402
from scanner3d.simulate_mesh import TriangleMesh, look_at, render_mesh  # noqa: E402

DEPTH = 170.0
BAND = (60.0, 250.0)
DEPTH_SCALE = 0.004999999888241291
JITTER = 0.05
ELEVATIONS = (30.0, 60.0)
AIMS_X = tuple(-135.0 + 30.0 * step for step in range(10))
TRUNCATIONS = (3.0, 2.0)
#: Where each fused mesh is moved to before the scorer is asked to place it.
MOVE_AXIS = np.array([0.3, -0.5, 0.8])
MOVE_ANGLE = 2.1
MOVE_OFFSET = np.array([40.0, -300.0, 120.0])

View = tuple[float, float, float]


def views(directions: int) -> list[View]:
    """(aim x, azimuth, elevation) for every frame."""
    return [
        (aim, 360.0 * step / directions, elevation)
        for elevation in ELEVATIONS
        for step in range(directions)
        for aim in AIMS_X
    ]


def camera_from_model(view: View) -> Rigid:
    aim, azimuth, elevation = view
    return look_at(
        (aim, 0.0, check.AIM_HEIGHT),
        azimuth_degrees=azimuth,
        elevation_degrees=elevation,
        depth=DEPTH,
    )


_MESH: TriangleMesh | None = None


def _start(table: bool) -> None:
    global _MESH
    _MESH = check.build(table)


def _render(job: tuple[int, View]) -> bytes:
    index, view = job
    assert _MESH is not None
    return render_mesh(_MESH, camera_from_model(view), jitter=JITTER, seed=index).raw


def placement(
    vertices: np.ndarray,
    rows: list[dict[str, Any]],
    part: ModuleType,
    truth: drift.Truth,
) -> dict[str, object]:
    """The scorer's own placement on this mesh: moved somewhere else, is it found again?

    A sitting's scan arrives in no known frame, so the scorer places it; here
    the frame is known, and what the placement costs can be read.
    """
    turn = drift.rotation_about(MOVE_AXIS / np.linalg.norm(MOVE_AXIS), MOVE_ANGLE)
    moved = vertices @ turn.T + MOVE_OFFSET
    began = time.time()
    pose, lies = stage4_score.place(moved, truth, part)
    half = (part.HALF_LENGTH, part.HALF_WIDTH)
    corners = np.array(
        [
            [sx * half[0], sy * half[1], z]
            for sx in (-1, 1)
            for sy in (-1, 1)
            for z in (0, part.RAIL)
        ]
    )
    back = pose.apply(corners @ turn.T + MOVE_OFFSET) - corners
    placed = stage4_score.score(pose.apply(moved), part)
    stage4_score.judge(placed, {})
    changed = [
        {"id": a["id"], "true_frame": a["error"], "placed": b["error"]}
        for a, b in zip(rows, placed, strict=True)
        if a["resolved"] != b["resolved"] or a["in_tolerance"] != b["in_tolerance"]
    ]
    both = [
        abs(a["error"] - b["error"])
        for a, b in zip(rows, placed, strict=True)
        if a["resolved"] and b["resolved"]
    ]
    return {
        "seconds": round(time.time() - began),
        "mean_distance_to_design": round(lies, 4),
        "corner_error": round(float(np.linalg.norm(back, axis=1).max()), 4),
        "largest_change_in_a_reading": round(max(both), 4) if both else None,
        "readings_that_change_verdict": changed,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--directions", type=int, default=36)
    parser.add_argument("--only", choices=("bare", "table"))
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)

    part = stage4_score.part_module()
    truth = stage4_score.design_truth(part)
    frames = views(args.directions)
    poses = [camera_from_model(view).inverse() for view in frames]
    report: dict[str, object] = {
        "kind": "stage4-forecast",
        "pre_registration": "docs/roadmap.md, status log, 2026-11-11, Stage 4's forecast",
        "frames": len(frames),
        "aims_x": AIMS_X,
        "elevations": ELEVATIONS,
        "jitter": JITTER,
        "voxel": replay.TILED_VOXEL,
        "variants": {},
    }
    variants = report["variants"]
    assert isinstance(variants, dict)
    for name in ("bare", "table"):
        if args.only and name != args.only:
            continue
        began = time.time()
        context = multiprocessing.get_context("spawn")
        with context.Pool(args.workers, initializer=_start, initargs=(name == "table",)) as pool:
            raws = pool.map(_render, list(enumerate(frames)), chunksize=4)
        print(f"{name}: rendered {len(raws)} frames in {time.time() - began:.0f} s", flush=True)
        variants[name] = {}
        for voxels in TRUNCATIONS:
            vertices, seconds = replay.fuse(
                raws, poses, FACTORY_INTRINSICS, DEPTH_SCALE, BAND, voxels, args.workers
            )
            np.save(args.output / f"vertices-{name}-{voxels:g}.npy", vertices.astype(np.float32))
            rows = stage4_score.score(vertices, part)
            summary = stage4_score.judge(rows, {})
            variants[name][f"{voxels:g}"] = {
                "vertices": len(vertices),
                "fuse_seconds": seconds,
                "summary": summary,
                "rows": rows,
                "placement": placement(vertices, rows, part, truth),
            }
            print(f"{name}, truncation {voxels:g} voxels: {len(vertices)} vertices, {seconds} s")
            print(json.dumps(summary))
            print(json.dumps({"placement": variants[name][f"{voxels:g}"]["placement"]}), flush=True)
            (args.output / "stage4-forecast.json").write_text(json.dumps(report, indent=1) + "\n")
        three, two = (variants[name][f"{voxels:g}"]["rows"] for voxels in TRUNCATIONS)
        print(f"{'reading':34} {'design':>8} {'3 voxels':>9} {'2 voxels':>9} {'tol':>6}")
        for a, b in zip(three, two, strict=True):
            cells = [
                "    -    " if row["error"] is None else f"{row['error']:+9.3f}" for row in (a, b)
            ]
            marks = "".join("" if row["in_tolerance"] else "*" for row in (a, b))
            head = f"{a['id']:34} {a['design']:8.3f}"
            print(f"{head} {cells[0]} {cells[1]} {a['tolerance']:6.3f} {marks}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
