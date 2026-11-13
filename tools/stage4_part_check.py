"""Stage 4's designed part before it is printed: can the window's registration hold it?

Synthetic and offline, R8 step 1's method on ``reference/targets/detailed_part_v1``
as assembled: the same hand-held stadium path at 30 then 60 degrees, the same
noise, preparation and registration, with nothing under the part or with the
part lying on a table. Pass lines: docs/roadmap.md, status log, 2026-11-11,
"Stage 4's part before it is printed", written before this tool.

    .venv/bin/python tools/stage4_part_check.py OUTPUT.json [--table] [--workers 4]
"""

from __future__ import annotations

import argparse
import importlib.util
import itertools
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

import r8_span  # noqa: E402

from scanner3d.dense_fit import dense_frame, depth_image  # noqa: E402
from scanner3d.errors import ScannerError  # noqa: E402
from scanner3d.geometry import Rigid  # noqa: E402
from scanner3d.pipeline import reconstruct_sweep  # noqa: E402
from scanner3d.preparation import RECONSTRUCT_POINTS, DepthBand, prepare_frame  # noqa: E402
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402
from scanner3d.simulate_mesh import TriangleMesh, look_at, render_mesh  # noqa: E402

PART = ROOT / "reference" / "targets" / "detailed_part_v1" / "generate.py"
AIM_HEIGHT = 5.0
#: The table: a slab under the part whose edges stay outside the depth band.
TABLE_HALF = (350.0, 250.0)
TABLE_THICKNESS = 10.0
#: The side of a cell of the table's top; see :func:`slab`.
TABLE_CELL = 25.0
NEAR_END = 3.0


def part_module() -> ModuleType:
    spec = importlib.util.spec_from_file_location("detailed_part_v1", PART)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def slab() -> np.ndarray:
    """The table's triangles, its top at z = 0 and in cells of :data:`TABLE_CELL`.

    The renderer drops a triangle with a corner behind the camera and does not
    clip it (``simulate_mesh.NEAR_PLANE``). Until 2026-11-11 the top was two
    triangles 700 mm long, so it went out whole or by half whenever the camera
    looked away from one of the table's corners: from frame 107 to frame 274 of
    the check's path there was no table in the image at all, and at frame 275
    all of it came back at once. In cells this small a triangle that reaches
    behind the camera ends nearer than the depth band begins.
    """
    hx, hy = TABLE_HALF
    xs = np.linspace(-hx, hx, round(2 * hx / TABLE_CELL) + 1)
    ys = np.linspace(-hy, hy, round(2 * hy / TABLE_CELL) + 1)
    top = [
        triangle
        for x0, x1 in itertools.pairwise(xs)
        for y0, y1 in itertools.pairwise(ys)
        for triangle in (
            [[x0, y0, 0.0], [x1, y0, 0.0], [x1, y1, 0.0]],
            [[x0, y0, 0.0], [x1, y1, 0.0], [x0, y1, 0.0]],
        )
    ]
    corners = np.array(
        [[sx * hx, sy * hy, z] for z in (-TABLE_THICKNESS, 0.0) for sy in (-1, 1) for sx in (-1, 1)]
    )
    # Underneath and round the sides, which no frame holds inside the band.
    quads = ((0, 2, 3, 1), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5))
    rest = [corners[[q[i] for i in order]] for q in quads for order in ((0, 1, 2), (0, 2, 3))]
    return np.concatenate([np.array(top), np.array(rest)])


def build(table: bool) -> TriangleMesh:
    triangles = np.array(part_module().assembled(), dtype=np.float64)
    if table:
        triangles = np.concatenate([triangles, slab()])
    vertices = triangles.reshape(-1, 3)
    return TriangleMesh(
        vertices=vertices, faces=np.arange(len(vertices), dtype=np.int64).reshape(-1, 3)
    )


def ends() -> tuple[np.ndarray, np.ndarray]:
    """The middle of each end wall's top."""
    part = part_module()
    walls = {
        rect.name: rect
        for piece in part.pieces()
        for rect in piece.rects
        if "end-wall" in rect.name
    }
    first, last = walls["a-end-wall"], walls["b-end-wall"]
    return (
        np.array([sum(first.x) / 2, 0.0, first.height]),
        np.array([sum(last.x) / 2, 0.0, last.height]),
    )


def pose_of(frame: dict[str, float]) -> Rigid:
    return look_at(
        (frame["x"], 0.0, AIM_HEIGHT),
        azimuth_degrees=frame["az_true"],
        elevation_degrees=frame["el_true"],
        depth=frame["depth_true"],
    )


_MESH: TriangleMesh | None = None


def _start(table: bool) -> None:
    global _MESH
    _MESH = build(table)


def _render(job: tuple[int, dict[str, float]]) -> bytes:
    index, frame = job
    assert _MESH is not None
    return render_mesh(_MESH, pose_of(frame), jitter=r8_span.JITTER, seed=index).raw


def measure(
    frames: list[dict[str, float]], truth: list[Rigid], poses: dict[int, Rigid]
) -> dict[str, Any]:
    """Span error, aim residual and verdict of placed frames against the path that made them.

    ``poses`` carries each placed frame's camera coordinates into the model's;
    ``truth`` carries the part's coordinates into each frame's camera.
    """
    first_end, last_end = ends()
    placed = sorted(poses)
    aims_true = np.array([[frames[i]["x"], 0.0, AIM_HEIGHT] for i in placed])
    aims_model = np.array(
        [
            r8_span.apply(poses[i], r8_span.apply(truth[i], aims_true[k]))
            for k, i in enumerate(placed)
        ]
    )
    rotation, translation = r8_span.kabsch(aims_model, aims_true)
    residual = np.linalg.norm(aims_model @ rotation.T + translation - aims_true, axis=1)
    p95 = float(np.percentile(residual, 95))

    def place(index: int, point: np.ndarray) -> np.ndarray:
        return r8_span.apply(poses[index], r8_span.apply(truth[index], point))

    near_first = [i for i in placed if abs(frames[i]["x"] - first_end[0]) <= NEAR_END]
    near_last = [i for i in placed if abs(frames[i]["x"] - last_end[0]) <= NEAR_END]
    span_true = float(np.linalg.norm(last_end - first_end))
    span_error = None
    spans: list[float] = []
    squarest: list[int] = []
    if near_first and near_last:
        squarest = [
            max(near, key=lambda i: frames[i]["el_true"]) for near in (near_first, near_last)
        ]
        span_error = (
            float(np.linalg.norm(place(squarest[1], last_end) - place(squarest[0], first_end)))
            - span_true
        )
        spans = [
            float(np.linalg.norm(place(j, last_end) - place(i, first_end))) - span_true
            for i in near_first
            for j in near_last
        ]
    tolerance = r8_span.TOLERANCE
    return {
        "span": {
            "true": round(span_true, 3),
            "error": None if span_error is None else round(span_error, 3),
            "frames": squarest,
            "all_pairs_error_percentiles_0_5_50_95_100": [
                round(float(x), 3) for x in np.percentile(spans, [0, 5, 50, 95, 100])
            ]
            if spans
            else None,
            "all_pairs": len(spans),
        },
        "aim_residual": {
            "median": round(float(np.median(residual)), 3),
            "p95": round(p95, 3),
            "worst": round(float(residual.max()), 3),
            "worst_frame": int(placed[int(residual.argmax())]),
        },
        "verdict": {
            "tolerance": tolerance,
            "pass": span_error is not None and abs(span_error) <= tolerance and p95 <= tolerance,
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--table", action="store_true")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--every", type=int, default=1, help="keep every Nth frame (a smoke run)")
    parser.add_argument(
        "--dense",
        action="store_true",
        help="place frames by the dense fit (scanner3d.dense_fit) instead of the thinned-cloud one",
    )
    parser.add_argument(
        "--no-joint-refinement",
        action="store_true",
        help="leave the tracker's chain as it is (a control: the tracker apart from what follows)",
    )
    args = parser.parse_args(argv)
    args.output.parent.mkdir(parents=True, exist_ok=True)

    reach = float(ends()[1][0])
    frames = r8_span.path(reach)[:: args.every]
    truth = [pose_of(frame) for frame in frames]  # camera from world
    began = time.time()
    context = multiprocessing.get_context("spawn")
    with context.Pool(args.workers, initializer=_start, initargs=(args.table,)) as pool:
        raws = pool.map(_render, list(enumerate(frames)), chunksize=8)
    rendered = time.time() - began
    print(f"rendered {len(raws)} frames in {rendered:.0f} s", flush=True)

    band = DepthBand(near=r8_span.BAND[0], far=r8_span.BAND[1])
    clouds = [
        prepare_frame(
            raw,
            target_points=RECONSTRUCT_POINTS,
            depth_band=band,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=r8_span.DEPTH_SCALE,
        ).points
        for raw in raws
    ]
    began = time.time()
    try:
        result = reconstruct_sweep(
            clouds,
            backend="auto",
            workers=args.workers,
            on_progress=lambda line: print("  " + line, flush=True),
            joint_refinement=not args.no_joint_refinement,
            dense_frame=(
                (
                    lambda index: dense_frame(
                        depth_image(raws[index], r8_span.DEPTH_SCALE), FACTORY_INTRINSICS, band
                    )
                )
                if args.dense
                else None
            ),
        )
    except ScannerError as error:  # a refusal of the whole sweep is an answer too
        refusal = {
            "kind": "stage4-part-check",
            "table": args.table,
            "every": args.every,
            "frames": len(frames),
            "refused": f"{type(error).__name__}: {error}"[:2000],
            "verdict": {"tolerance": r8_span.TOLERANCE, "pass": False},
        }
        args.output.write_text(json.dumps(refusal, indent=1) + "\n")
        print(json.dumps(refusal))
        return 1
    registered = time.time() - began
    placed = list(result.positions)
    poses = dict(zip(placed, result.poses, strict=True))  # camera to model

    report = {
        "kind": "stage4-part-check",
        "pre_registration": "docs/roadmap.md, status log, 2026-11-11, Stage 4's part before "
        "it is printed",
        "table": args.table,
        "every": args.every,
        "dense": args.dense,
        "joint_refinement": not args.no_joint_refinement,
        "tracking": {
            key: result.tracking[key]
            for key in (
                "origins",
                "rescues",
                "coarse_recoveries",
                "dense",
                "dense_closures",
                "adjacent_checks",
            )
            if result.tracking and key in result.tracking
        },
        "revisits_found": result.revisits_found,
        "optimised": result.optimised,
        "frames": len(frames),
        "placed": len(placed),
        "dropped": [{"frame": d.frame, "failure_type": d.failure_type} for d in result.dropped],
        "render_seconds": round(rendered),
        "register_seconds": round(registered),
        **measure(frames, truth, poses),
        "limitations": list(result.limitations),
    }
    args.output.write_text(json.dumps(report, indent=1) + "\n")
    print(
        json.dumps({k: report[k] for k in ("placed", "frames", "span", "aim_residual", "verdict")})
    )
    return 0 if report["verdict"]["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
