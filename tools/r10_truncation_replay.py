"""R10 step 3: a saved capture fused with a 3-voxel and a 2-voxel truncation.

R10 steps 1 and 2 (synthetic) found the mesh standing proud of free space
within one truncation distance of an outside edge, and a 2-voxel truncation
shrinking that. This fuses one of the device's own captures both ways, under
the poses its registration recorded, and reads each mesh against what the
object is known to be: the printed target's CAD, or the cue ball's sphere. The
measures and the lines are in docs/roadmap.md (status log, 2026-11-11, R10
step 3), written before this tool.

    tools/r10_truncation_replay.py target CAPTURE POSES.json OUT.json
    tools/r10_truncation_replay.py ball CAPTURE POSES.json OUT.json
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))

import drift_against_truth as drift
from stage2_score import CUE_BALL_MM, TARGET_CALIPERS_MM, deprojection, tolerance

from scanner3d.geometry import Rigid
from scanner3d.reconstruction_export import (
    TILED_VOXEL,
    TSDF_MAX_WEIGHT,
    TSDF_MIN_WEIGHT,
    TSDF_WEIGHT_POLICY,
)
from scanner3d.tiled_tsdf import tiled_surface

TRUNCATIONS = (3.0, 2.0)
#: The target's base: its top face is 6 mm up, and its side faces are read at
#: mid-height and just under the top edge.
BASE_TOP = 6.0
BASE_HALF = {"X": 46.0, "Y": 41.0}
MID_BAND = (2.0, 4.0)
EDGE_BAND = (0.25, 1.35)
FACE_REACH = 1.5
FACE_HALF_LENGTH = 30.0
OPEN_FROM_EDGE = 2.5
NEAR_EDGE = 1.35
SHARP_DEGREES = 30.0
SHELL_MM = 1.0
COVER_MM = 0.6
MATCH_MM = 2.0
FIT_ROUNDS = 6


def fuse(
    raws: list[bytes],
    poses: list[Rigid],
    intrinsics: Any,
    scale: float,
    band: tuple[float, float],
    voxels: float,
    workers: int,
) -> tuple[np.ndarray, int]:
    began = time.time()
    tiled = tiled_surface(
        raws,
        poses,
        intrinsics=intrinsics,
        depth_scale=scale,
        voxel_size=TILED_VOXEL,
        truncation=voxels * TILED_VOXEL,
        min_depth=band[0],
        max_depth=band[1],
        weight_policy=TSDF_WEIGHT_POLICY,
        max_weight=TSDF_MAX_WEIGHT,
        min_weight=TSDF_MIN_WEIGHT,
        workers=workers,
    )
    return np.array(tiled.mesh.vertices, dtype=np.float64), round(time.time() - began)


def sharp_edges(triangles: np.ndarray, spacing: float = 0.25) -> tuple[np.ndarray, np.ndarray]:
    """Points along the CAD's sharp edges: (all of them, the convex ones)."""
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normals, axis=1)
    solid = length > 1e-12
    triangles, normals = triangles[solid], normals[solid] / length[solid, None]
    centroids = triangles.mean(axis=1)
    owners: dict[tuple[Any, ...], list[int]] = {}
    ends: dict[tuple[Any, ...], tuple[np.ndarray, np.ndarray]] = {}
    for index, triangle in enumerate(triangles):
        for a, b in ((0, 1), (1, 2), (2, 0)):
            start, end = triangle[a], triangle[b]
            key = tuple(sorted((tuple(np.round(start, 4)), tuple(np.round(end, 4)))))
            owners.setdefault(key, []).append(index)
            ends[key] = (start, end)
    every, convex = [], []
    limit = np.cos(np.radians(SHARP_DEGREES))
    for key, pair in owners.items():
        if len(pair) != 2 or float(normals[pair[0]] @ normals[pair[1]]) > limit:
            continue
        start, end = ends[key]
        steps = max(2, int(np.ceil(np.linalg.norm(end - start) / spacing)) + 1)
        points = start + np.linspace(0.0, 1.0, steps)[:, None] * (end - start)
        every.append(points)
        middle = (start + end) / 2
        if float((centroids[pair[1]] - middle) @ normals[pair[0]]) < -1e-9:
            convex.append(points)
    return np.vstack(every), np.vstack(convex)


def refine(points: np.ndarray, start: drift.Pose, truth: drift.Truth) -> drift.Pose:
    """A point-to-plane fit of mesh vertices to the CAD, from a rough placement."""
    pose = start
    for _ in range(FIT_ROUNDS):
        placed = pose.apply(points)
        distance, index = truth.tree.query(placed, distance_upper_bound=MATCH_MM)
        found = np.isfinite(distance)
        placed, normal, at = placed[found], truth.normals[index[found]], truth.points[index[found]]
        residual = np.einsum("ij,ij->i", placed - at, normal)
        spread = 1.4826 * float(np.median(np.abs(residual - np.median(residual))))
        keep = np.abs(residual - np.median(residual)) <= 3.0 * max(spread, 0.05)
        placed, normal, residual = placed[keep], normal[keep], residual[keep]
        design = np.hstack([np.cross(placed, normal), normal])
        step, *_rest = np.linalg.lstsq(design, -residual, rcond=None)
        angle = float(np.linalg.norm(step[:3]))
        turn = drift.rotation_about(step[:3] / angle, angle) if angle > 0.0 else np.eye(3)
        pose = pose.then(drift.Pose(turn, step[3:]))
    return pose


def read_mesh(
    vertices: np.ndarray, truth: drift.Truth, edges: cKDTree, convex: cKDTree
) -> dict[str, Any]:
    """The lines' measures for one mesh already in the CAD's coordinates."""
    low, high = truth.points.min(axis=0) - 3.0, truth.points.max(axis=0) + 3.0
    inside = (
        (vertices[:, 2] > drift.FLOOR_MARGIN_MM)
        & (vertices >= low).all(axis=1)
        & (vertices <= high).all(axis=1)
    )
    body = vertices[inside]
    distance, index = truth.tree.query(body)
    signed = np.einsum("ij,ij->i", body - truth.points[index], truth.normals[index])
    matched = distance <= SHELL_MM
    from_edge = edges.query(body)[0]
    from_convex = convex.query(body)[0]
    open_face = matched & (from_edge >= OPEN_FROM_EDGE)
    near_edge = matched & (from_convex <= NEAR_EDGE)
    above = truth.points[:, 2] > drift.FLOOR_MARGIN_MM
    reached = cKDTree(body).query(truth.points[above])[0] <= COVER_MM
    report: dict[str, Any] = {
        "vertices": len(body),
        "open_face": {
            "vertices": int(open_face.sum()),
            "median_abs": float(np.median(np.abs(signed[open_face]))),
            "p95_abs": float(np.percentile(np.abs(signed[open_face]), 95)),
            "mean": float(signed[open_face].mean()),
        },
        "near_outside_edge": {
            "vertices": int(near_edge.sum()),
            "mean": float(signed[near_edge].mean()),
            "median": float(np.median(signed[near_edge])),
            "p95": float(np.percentile(signed[near_edge], 95)),
        },
        "shell_share": float(1.0 - matched.mean()),
        "cover": float(reached.mean()),
        "base_width": {},
    }
    for axis, name in ((0, "X"), (1, "Y")):
        other = 1 - axis
        for label, (lowest, highest) in (
            ("mid_height", MID_BAND),
            ("near_top_edge", (BASE_TOP - EDGE_BAND[1], BASE_TOP - EDGE_BAND[0])),
        ):
            band = (
                (vertices[:, 2] >= lowest)
                & (vertices[:, 2] <= highest)
                & (np.abs(vertices[:, other]) <= FACE_HALF_LENGTH)
            )
            along = vertices[band, axis]
            near = along[np.abs(np.abs(along) - BASE_HALF[name]) <= FACE_REACH]
            minus, plus = near[near < 0], near[near > 0]
            entry: dict[str, Any] = {"vertices": [len(minus), len(plus)]}
            if len(minus) >= 20 and len(plus) >= 20:
                entry["width"] = float(np.median(plus) - np.median(minus))
            report["base_width"][f"{name}_{label}"] = entry
    return report


def target(
    args: argparse.Namespace,
    recorded: list[drift.Recorded],
    raws: list[bytes],
    poses: list[Rigid],
    intrinsics: Any,
    scale: float,
) -> dict[str, Any]:
    truth = drift.load_truth()
    prints = sorted((drift.TARGET / "prints").glob("physical-print-*.json"))
    adjust = json.loads(prints[-1].read_text(encoding="utf-8"))["dense_reference_adjustment"]
    triangles = drift.read_stl(drift.TARGET / "reconstruction-target-v1.stl") * np.array(
        [adjust["scale_x"], adjust["scale_y"], adjust["scale_z"]]
    )
    every, convex = sharp_edges(triangles)
    edges, outside = cKDTree(every), cKDTree(convex[convex[:, 2] > 0.5])
    rough, log = drift.place_capture(recorded, band=args.band, intrinsics=intrinsics, scale=scale)
    report: dict[str, Any] = {"placement_log": log[-3:], "truncations": {}}
    placement = None
    for voxels in TRUNCATIONS:
        vertices, seconds = fuse(raws, poses, intrinsics, scale, args.band, voxels, args.workers)
        if placement is None:
            first = rough.apply(vertices)
            usable = (first[:, 2] > drift.FLOOR_MARGIN_MM) & (
                edges.query(first)[0] >= OPEN_FROM_EDGE
            )
            placement = refine(vertices[usable], rough, truth)
        result = read_mesh(placement.apply(vertices), truth, edges, outside)
        result["seconds"] = seconds
        report["truncations"][f"{voxels:g}"] = result
        print(f"truncation {voxels:g} voxels:", json.dumps(result)[:900], flush=True)
    three, two = report["truncations"]["3"], report["truncations"]["2"]
    widths: dict[str, Any] = {}
    for name, calipers in TARGET_CALIPERS_MM.items():
        for label, way in (("3", three), ("2", two)):
            mid = way["base_width"][f"{name}_mid_height"].get("width")
            top = way["base_width"][f"{name}_near_top_edge"].get("width")
            widths[f"{name}_{label}"] = {
                "mid_height_error": None if mid is None else mid - calipers,
                "in_tolerance": mid is not None and abs(mid - calipers) <= tolerance(calipers),
                "top_edge_less_mid": None if mid is None or top is None else top - mid,
            }
    report["widths"] = widths
    report["lines"] = {
        "1_edge_mean_smaller": abs(two["near_outside_edge"]["mean"])
        < abs(three["near_outside_edge"]["mean"]),
        "1_top_edge_width_nearer": all(
            widths[f"{n}_2"]["top_edge_less_mid"] is not None
            and widths[f"{n}_3"]["top_edge_less_mid"] is not None
            and abs(widths[f"{n}_2"]["top_edge_less_mid"])
            < abs(widths[f"{n}_3"]["top_edge_less_mid"])
            for n in TARGET_CALIPERS_MM
        ),
        "2_open_median": two["open_face"]["median_abs"] <= three["open_face"]["median_abs"] + 0.01,
        "2_open_p95": two["open_face"]["p95_abs"] <= three["open_face"]["p95_abs"] + 0.03,
        "2_shells": two["shell_share"] <= three["shell_share"] + 0.005,
        "2_cover": two["cover"] >= three["cover"] - 0.005,
        "2_widths": all(entry["in_tolerance"] for entry in widths.values()),
    }
    return report


def ball(
    args: argparse.Namespace, raws: list[bytes], poses: list[Rigid], intrinsics: Any, scale: float
) -> dict[str, Any]:
    from sphere_reference import fit_sphere

    report: dict[str, Any] = {"truncations": {}}
    for voxels in TRUNCATIONS:
        vertices, seconds = fuse(raws, poses, intrinsics, scale, args.band, voxels, args.workers)
        pick = np.random.default_rng(0).choice(len(vertices), min(len(vertices), 40_000), False)
        fit = fit_sphere(vertices[np.sort(pick)], 180.0, expected_radius=CUE_BALL_MM / 2)
        report["truncations"][f"{voxels:g}"] = {
            "vertices": len(vertices),
            "seconds": seconds,
            "diameter": fit.diameter,
            "error": fit.diameter - CUE_BALL_MM,
            "rms": fit.rms_mm,
            "inliers": fit.inliers,
        }
        print(f"truncation {voxels:g} voxels:", json.dumps(report["truncations"][f"{voxels:g}"]))
    three, two = report["truncations"]["3"], report["truncations"]["2"]
    report["lines"] = {
        "2_ball_in_tolerance": all(
            abs(way["error"]) <= tolerance(CUE_BALL_MM) for way in (three, two)
        ),
        "2_ball_agree": abs(two["diameter"] - three["diameter"]) <= 0.05,
    }
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("object", choices=("target", "ball"))
    parser.add_argument("capture", type=Path)
    parser.add_argument("poses", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--band", type=float, nargs=2, default=(60.0, 250.0))
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args(argv)
    args.band = (float(args.band[0]), float(args.band[1]))
    recorded = drift.read_poses(args.capture, args.poses, args.stride)
    intrinsics, scale, statement = deprojection(False)
    raws = [frame.path.read_bytes() for frame in recorded]
    poses = [
        Rigid.of(
            tuple(tuple(float(v) for v in row) for row in frame.pose.rotation),  # type: ignore[arg-type]
            tuple(float(v) for v in frame.pose.translation),  # type: ignore[arg-type]
            repair_roundoff=True,
        )
        for frame in recorded
    ]
    report: dict[str, Any] = {
        "kind": "r10-truncation-replay",
        "pre_registration": "docs/roadmap.md, status log, 2026-11-11, R10 step 3",
        "object": args.object,
        "capture": args.capture.name,
        "frames": len(recorded),
        "band": list(args.band),
        "voxel": TILED_VOXEL,
        "deprojection": statement,
    }
    if args.object == "target":
        report.update(target(args, recorded, raws, poses, intrinsics, scale))
    else:
        report.update(ball(args, raws, poses, intrinsics, scale))
    report["holds"] = all(report["lines"].values())
    args.out.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print("lines", json.dumps(report["lines"]), "holds", report["holds"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
