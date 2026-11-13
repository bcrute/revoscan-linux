"""R8 step 1: error the window's frame-by-frame registration builds over a long part.

Synthetic and offline. Three copies of the printed target in a row (as printed,
turned 90 degrees, mirrored), a hand-held stadium path round it at 30 then 60
degrees elevation, frames rendered by :mod:`scanner3d.simulate_mesh` with
depth noise, prepared and registered as the window does, and the result held
against the exact truth. Pass lines: docs/roadmap.md, status log, 2026-11-10,
R8 step 1, written before this tool.

    .venv/bin/python tools/r8_span.py OUTPUT_DIR [--workers 8]
"""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

from r9_visibility import TARGET, reference_points  # noqa: E402

from scanner3d.geometry import Rigid  # noqa: E402
from scanner3d.pipeline import reconstruct_sweep  # noqa: E402
from scanner3d.preparation import RECONSTRUCT_POINTS, DepthBand, prepare_frame  # noqa: E402
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402
from scanner3d.simulate_mesh import TriangleMesh, look_at, render_mesh  # noqa: E402

DEPTH = 170.0
DEPTH_SCALE = 0.004999999888241291
JITTER = 0.05
FPS = 9.0
SPEED = 25.0  # mm/s of camera travel
STEP = SPEED / FPS
AIM_HEIGHT = 28.0
GAP = 4.0
BAND = (60.0, 250.0)
TOLERANCE = 1.1  # 0.2 mm + 0.3% of 300 mm
WOBBLE_DEGREES = 1.0
WOBBLE_DEPTH = 3.0


def placements() -> list[tuple[str, np.ndarray, np.ndarray]]:
    """(name, 3x3 linear map, translation) for each copy, left to right along x."""
    turn = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    mirror = np.diag([-1.0, 1.0, 1.0])
    half_a, half_b = 46.0, 41.0  # half widths along x: as printed 92 mm, turned 82 mm
    centre_c = half_b + GAP + half_a
    return [
        ("as_printed", np.eye(3), np.array([-centre_c, 0.0, 0.0])),
        ("turned_90", turn, np.zeros(3)),
        ("mirrored", mirror, np.array([centre_c, 0.0, 0.0])),
    ]


def build_part() -> tuple[TriangleMesh, dict[str, np.ndarray]]:
    base = TriangleMesh.from_stl(TARGET / "reconstruction-target-v1.stl")
    points, _normals, _ids = reference_points()
    vertices, faces, centroids = [], [], {}
    offset = 0
    for name, linear, shift in placements():
        vertices.append(base.vertices @ linear.T + shift)
        faces.append(base.faces + offset)
        offset += len(base.vertices)
        centroids[name] = (points @ linear.T + shift).mean(axis=0)
    mesh = TriangleMesh(vertices=np.vstack(vertices), faces=np.vstack(faces))
    return mesh, centroids


def path(reach: float) -> list[dict[str, float]]:
    """Aim, azimuth and elevation per frame: two stadium loops and a climb between."""
    frames: list[dict[str, float]] = []

    def ring(elevation: float) -> None:
        horizontal = DEPTH * 1.05 * math.cos(math.radians(elevation))
        arc_steps = max(1, round(math.pi * horizontal / STEP))
        line_steps = max(1, round(2 * reach / STEP))
        for i in range(line_steps):  # along the -y side, left to right
            frames.append(
                {"x": -reach + 2 * reach * i / line_steps, "az": 0.0, "el": elevation, "seg": 1}
            )
        for i in range(arc_steps):  # round the right end
            frames.append({"x": reach, "az": 180.0 * i / arc_steps, "el": elevation, "seg": 2})
        for i in range(line_steps):  # along the +y side, right to left
            frames.append(
                {"x": reach - 2 * reach * i / line_steps, "az": 180.0, "el": elevation, "seg": 3}
            )
        for i in range(arc_steps):  # round the left end
            frames.append(
                {"x": -reach, "az": 180.0 + 180.0 * i / arc_steps, "el": elevation, "seg": 4}
            )

    ring(30.0)
    climb = round(DEPTH * 1.05 * math.radians(30.0) / STEP)
    for i in range(climb):
        frames.append({"x": -reach, "az": 0.0, "el": 30.0 + 30.0 * i / climb, "seg": 0})
    ring(60.0)
    for index, frame in enumerate(frames):
        t = index / FPS
        frame["az_true"] = frame["az"] + WOBBLE_DEGREES * math.sin(2 * math.pi * t / 3.1)
        frame["el_true"] = frame["el"] + WOBBLE_DEGREES * math.sin(2 * math.pi * t / 4.3)
        frame["depth_true"] = DEPTH + WOBBLE_DEPTH * math.sin(2 * math.pi * t / 2.3)
    return frames


def pose_of(frame: dict[str, float]) -> Rigid:
    return look_at(
        (frame["x"], 0.0, AIM_HEIGHT),
        azimuth_degrees=frame["az_true"],
        elevation_degrees=frame["el_true"],
        depth=frame["depth_true"],
    )


_MESH: TriangleMesh | None = None


def _render(job: tuple[int, dict[str, float]]) -> bytes:
    index, frame = job
    global _MESH
    if _MESH is None:
        _MESH, _ = build_part()
    return render_mesh(_MESH, pose_of(frame), jitter=JITTER, seed=index).raw


def arrays(pose: Rigid) -> tuple[np.ndarray, np.ndarray]:
    return np.array(pose.rotation), np.array(pose.translation)


def apply(pose: Rigid, point: np.ndarray) -> np.ndarray:
    rotation, translation = arrays(pose)
    return rotation @ point + translation


def kabsch(source: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    cs, ct = source.mean(axis=0), target.mean(axis=0)
    u, _s, vt = np.linalg.svd((source - cs).T @ (target - ct))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    rotation = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    return rotation, ct - rotation @ cs


def measure(
    frames: list[dict[str, float]],
    truth: list[Rigid],
    centroids: dict[str, np.ndarray],
    subset: list[int],
    result: object,
) -> dict[str, object]:
    """Step 1's measures for a registration of ``frames[subset]`` (step 2)."""
    placed = [subset[k] for k in result.positions]  # type: ignore[attr-defined]
    poses = dict(zip(placed, result.poses, strict=True))  # type: ignore[attr-defined]
    aims_true = np.array([[frames[i]["x"], 0.0, AIM_HEIGHT] for i in placed])
    aims_model = np.array(
        [apply(poses[i], apply(truth[i], aims_true[k])) for k, i in enumerate(placed)]
    )
    rotation, translation = kabsch(aims_model, aims_true)
    residual = np.linalg.norm(aims_model @ rotation.T + translation - aims_true, axis=1)
    span_true = float(np.linalg.norm(centroids["mirrored"] - centroids["as_printed"]))
    near_first = [i for i in placed if abs(frames[i]["x"] - centroids["as_printed"][0]) <= 3.0]
    near_last = [i for i in placed if abs(frames[i]["x"] - centroids["mirrored"][0]) <= 3.0]
    spans = [
        float(
            np.linalg.norm(
                apply(poses[j], apply(truth[j], centroids["mirrored"]))
                - apply(poses[i], apply(truth[i], centroids["as_printed"]))
            )
        )
        - span_true
        for i in near_first
        for j in near_last
    ]
    return {
        "frames": len(subset),
        "placed": len(placed),
        "span_true": round(span_true, 3),
        "span_error_percentiles_0_5_50_95_100": [
            round(float(x), 3) for x in np.percentile(spans, [0, 5, 50, 95, 100])
        ]
        if spans
        else None,
        "span_pairs": len(spans),
        "aim_residual": {
            "median": round(float(np.median(residual)), 3),
            "p95": round(float(np.percentile(residual, 95)), 3),
            "worst": round(float(residual.max()), 3),
        },
    }


def step2(args: argparse.Namespace) -> int:
    _mesh, centroids = build_part()
    frames = path(float(centroids["mirrored"][0]))
    truth = [pose_of(frame) for frame in frames]
    with multiprocessing.get_context("spawn").Pool(args.workers) as pool:
        raws = pool.map(_render, list(enumerate(frames)), chunksize=8)
    band = DepthBand(near=BAND[0], far=BAND[1])
    clouds = [
        prepare_frame(
            raw,
            target_points=RECONSTRUCT_POINTS,
            depth_band=band,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE,
        ).points
        for raw in raws
    ]
    ring_30 = [i for i, f in enumerate(frames) if f["el"] == 30.0 and f["seg"] != 0]
    half = [i for i in ring_30 if frames[i]["seg"] in (1, 2)]
    variants = {
        "i_all_frames_no_refinement": (list(range(len(frames))), False),
        "ii_ring_30_only": (ring_30, True),
        "iii_half_ring_no_revisit": (half, True),
    }
    report: dict[str, object] = {
        "pre_registration": "docs/roadmap.md, status log, 2026-11-10, R8 step 2",
        "variants": {},
    }
    out = report["variants"]
    assert isinstance(out, dict)
    for name, (subset, refine) in variants.items():
        began = time.time()
        result = reconstruct_sweep(
            [clouds[i] for i in subset],
            backend="auto",
            workers=args.workers,
            joint_refinement=refine,
        )
        out[name] = {
            "seconds": round(time.time() - began),
            **measure(frames, truth, centroids, subset, result),
        }
        print(name, json.dumps(out[name]), flush=True)
        (args.output / "r8-step2.json").write_text(json.dumps(report, indent=1) + "\n")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--step", type=int, choices=(1, 2), default=1)
    parser.add_argument(
        "--dense",
        action="store_true",
        help="step 1 with frames placed by the dense fit (scanner3d.dense_fit), its switch on",
    )
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    if args.step == 2:
        return step2(args)

    mesh, centroids = build_part()
    reach = float(centroids["mirrored"][0])
    frames = path(reach)
    truth = [pose_of(frame) for frame in frames]  # camera from world
    began = time.time()
    with multiprocessing.get_context("spawn").Pool(args.workers) as pool:
        raws = pool.map(_render, list(enumerate(frames)), chunksize=8)
    rendered = time.time() - began
    print(f"rendered {len(raws)} frames in {rendered:.0f} s", flush=True)

    band = DepthBand(near=BAND[0], far=BAND[1])
    clouds = [
        prepare_frame(
            raw,
            target_points=RECONSTRUCT_POINTS,
            depth_band=band,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=DEPTH_SCALE,
        ).points
        for raw in raws
    ]
    began = time.time()
    image = None
    if args.dense:
        from scanner3d.dense_fit import dense_frame, depth_image

        def image(index: int) -> object:
            return dense_frame(depth_image(raws[index], DEPTH_SCALE), FACTORY_INTRINSICS, band)

    result = reconstruct_sweep(
        clouds,
        backend="auto",
        workers=args.workers,
        on_progress=lambda line: print("  " + line, flush=True),
        dense_frame=image,
    )
    registered = time.time() - began
    placed = list(result.positions)
    poses = dict(zip(placed, result.poses, strict=True))  # camera to model

    # (b) every placed frame's aim point, after the best rigid fit to the truth.
    aims_true = np.array([[frames[i]["x"], 0.0, AIM_HEIGHT] for i in placed])
    aims_model = np.array(
        [apply(poses[i], apply(truth[i], aims_true[k])) for k, i in enumerate(placed)]
    )
    rotation, translation = kabsch(aims_model, aims_true)
    residual = np.linalg.norm(aims_model @ rotation.T + translation - aims_true, axis=1)

    # (a) the span: copy 1 and copy 3, each placed by the frame that looks most
    # squarely at it (aim within 3 mm of its centroid's x, the highest elevation).
    def squarest(name: str) -> int:
        cx = float(centroids[name][0])
        near = [i for i in placed if abs(frames[i]["x"] - cx) <= 3.0]
        return max(near, key=lambda i: frames[i]["el_true"])

    first, last = squarest("as_printed"), squarest("mirrored")
    placed_first = apply(poses[first], apply(truth[first], centroids["as_printed"]))
    placed_last = apply(poses[last], apply(truth[last], centroids["mirrored"]))
    span_true = float(np.linalg.norm(centroids["mirrored"] - centroids["as_printed"]))
    span = float(np.linalg.norm(placed_last - placed_first))
    # And every pair of frames within 3 mm of the two centroids, for the spread.
    near_first = [i for i in placed if abs(frames[i]["x"] - centroids["as_printed"][0]) <= 3.0]
    near_last = [i for i in placed if abs(frames[i]["x"] - centroids["mirrored"][0]) <= 3.0]
    spans = [
        float(
            np.linalg.norm(
                apply(poses[j], apply(truth[j], centroids["mirrored"]))
                - apply(poses[i], apply(truth[i], centroids["as_printed"]))
            )
        )
        - span_true
        for i in near_first
        for j in near_last
    ]

    p95 = float(np.percentile(residual, 95))
    span_error = span - span_true
    report = {
        "pre_registration": "docs/roadmap.md, status log, 2026-11-10, R8 step 1",
        "frames": len(frames),
        "placed": len(placed),
        "dense": args.dense,
        "dense_closures": None
        if not args.dense or result.tracking is None
        else {
            key: len(value) if isinstance(value, list) else value
            for key, value in dict(result.tracking.get("dense_closures") or {}).items()
        },
        "revisits_found": result.revisits_found,
        "dropped": [{"frame": d.frame, "failure_type": d.failure_type} for d in result.dropped],
        "render_seconds": round(rendered),
        "register_seconds": round(registered),
        "triangles": len(mesh.faces),
        "jitter": JITTER,
        "span": {
            "true": round(span_true, 3),
            "measured": round(span, 3),
            "error": round(span_error, 3),
            "frames": [first, last],
            "all_pairs_error_percentiles": [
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
        "limitations": list(result.limitations),
        "verdict": {
            "tolerance": TOLERANCE,
            "pass": abs(span_error) <= TOLERANCE and p95 <= TOLERANCE,
        },
    }
    (args.output / "r8-step1.json").write_text(json.dumps(report, indent=1) + "\n")
    np.save(args.output / "residual.npy", np.column_stack([placed, residual]))
    print(
        json.dumps({k: report[k] for k in ("placed", "span", "aim_residual", "verdict")}, indent=1)
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
