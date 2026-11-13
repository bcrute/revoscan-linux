"""The image-normal fit of ``scanner3d.dense_fit`` against a truth, before the product uses it.

Three registered tests (docs/roadmap.md, status log, 2026-11-11, "one frame
onto the one before, without sliding"):

    pairs OUT.json [--table]     T1: every adjacent pair of the part check's path, two seeds
    chain OUT.json [--table]     T2: the path placed by this fit alone, scored as the part check
    real CAPTURE OUT.json        T3: a saved capture's pairs against its accepted poses

T3 is read as amended in the same entry before its registered run: a pair in
which the fit left a direction at its seed (``held_back``) is counted and set
aside from the two closeness lines, every pair is also fitted from the
accepted motion as the seed and must stay by it, and no pair may be far off
without saying so. The figures over all pairs, as first registered, are
reported beside them.

    .venv/bin/python tools/dense_fit_study.py pairs OUT.json --table --workers 4
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import r8_span  # noqa: E402
import stage4_part_check as part_check  # noqa: E402

from scanner3d.dense_fit import (  # noqa: E402
    DenseFit,
    DenseFrame,
    DenseTarget,
    Motion,
    dense_frame,
    depth_image,
    fit_pair,
)
from scanner3d.preparation import DepthBand  # noqa: E402
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402

REGISTRATION = (
    "docs/roadmap.md, status log, 2026-11-11, one frame onto the one before, without sliding"
)
BAND = DepthBand(near=r8_span.BAND[0], far=r8_span.BAND[1])
#: T1's lines.
WORST_MM = 0.3
MOST_MM = 0.05
MOST_SHARE = 0.99
ALONG_MEAN_MM = 0.005
#: T2: a new keyframe when fewer of the frame's points than this find the keyframe.
KEYFRAME_MATCHED = 0.7
#: T2: and a new keyframe when the frame has turned further than this from it.
#: Added 2026-11-11 after the chain alone stepped 3 mm at frame 795, still on
#: a keyframe taken 160 degrees of azimuth earlier round the part's end: at 60
#: degrees of elevation the plate's top is seen from every side, so the 70%
#: above never let that keyframe go, and from opposite sides the two views
#: share no surface that faces across the part and few of the same edges (a
#: wall's top edge from one side, the foot of its far face from the other,
#: 0.3 to 3 mm apart and dropping the same way). Onto that keyframe the fits
#: are within 0.013 mm of the truth up to 62 degrees round and 0.1 to 0.5 mm
#: out from 137. The product's tracker keeps a keyframe every 6 degrees
#: (``tracking.KEYFRAME_MIN_DEGREES``) and fits onto the nearest; this is the
#: test's chain being as careful by half.
KEYFRAME_TURN_DEGREES = 30.0
#: T3's lines and sampling.
REAL_MEDIAN_MM = 0.05
REAL_P95_MM = 0.2
#: T3 as amended: beyond this from no motion, a fit must have said what it could not hold.
REAL_UNSAID_MM = 0.2
REAL_APART = 8
REAL_EVERY = 25


def _frame(
    raw: bytes, intrinsics: Any = FACTORY_INTRINSICS, scale: float = r8_span.DEPTH_SCALE
) -> DenseFrame:
    return dense_frame(depth_image(raw, scale), intrinsics, BAND)


def _centre(frame: DenseFrame) -> np.ndarray:
    centre: np.ndarray = frame.points[frame.even()].mean(axis=0)
    return centre


def _render_all(table: bool, frames: list[dict[str, float]], workers: int) -> list[bytes]:
    context = multiprocessing.get_context("spawn")
    with context.Pool(workers, initializer=part_check._start, initargs=(table,)) as pool:
        return pool.map(part_check._render, list(enumerate(frames)), chunksize=8)


# --- T1 --------------------------------------------------------------------------


def _pair(job: tuple[int, bytes, bytes, Motion, Motion]) -> dict[str, Any]:
    """One pair from both seeds: the errors against the truth at the frame's centre."""
    index, before, after, truth, step_before = job
    target = DenseTarget.of(_frame(before))
    frame = _frame(after)
    centre = _centre(frame)
    true_at = truth.apply(centre)
    travel = true_at - centre
    along = travel / max(1e-9, float(np.linalg.norm(travel)))
    row: dict[str, Any] = {"pair": index, "travel": float(np.linalg.norm(travel))}
    for name, seed in (("step_before", step_before), ("no_motion", None)):
        fit = fit_pair(frame, target, seed)
        if fit is None:
            row[name] = None
            continue
        error = fit.motion.apply(centre) - true_at
        row[name] = {
            "error": float(np.linalg.norm(error)),
            "along": float(error @ along),
            "rotation_degrees": fit.motion.compose(truth.inverse()).angle_degrees(),
            "cost": fit.cost,
            "facing": fit.facing,
            "restart_mm": fit.restart_mm,
            "restart_sigmas": fit.restart_sigmas,
            "seeded_cost": fit.seeded_cost,
            "edges_heard": fit.edges_heard,
            "held_back": fit.held_back,
        }
    return row


def _relative(truth: list[Motion], index: int) -> Motion:
    """Frame ``index``'s camera into frame ``index - 1``'s, by the path that made them."""
    return truth[index - 1].compose(truth[index].inverse())


def pairs(args: argparse.Namespace) -> dict[str, Any]:
    frames = r8_span.path(float(part_check.ends()[1][0]))[: args.frames]
    truth = [Motion.of(part_check.pose_of(frame)) for frame in frames]
    raws = _render_all(args.table, frames, args.workers)
    jobs = [
        (
            k,
            raws[k - 1],
            raws[k],
            _relative(truth, k),
            _relative(truth, k - 1) if k > 1 else Motion.identity(),
        )
        for k in range(1, len(frames))
    ]
    with multiprocessing.get_context("spawn").Pool(args.workers) as pool:
        rows = pool.map(_pair, jobs, chunksize=4)
    seeds: dict[str, Any] = {}
    for name in ("step_before", "no_motion"):
        fitted = [row[name] for row in rows if row[name] is not None]
        errors = np.array([fit["error"] for fit in fitted])
        along = np.array([fit["along"] for fit in fitted])
        turns = np.array([fit["rotation_degrees"] for fit in fitted])
        refused = len(rows) - len(fitted)
        worst = max(rows, key=lambda row: -1.0 if row[name] is None else row[name]["error"])
        lines = {
            "none_refused": refused == 0,
            "none_beyond_worst": bool(len(errors) and errors.max() <= WORST_MM),
            "most_within": bool(len(errors) and np.mean(errors <= MOST_MM) >= MOST_SHARE),
            "mean_along_travel": bool(len(along) and abs(along.mean()) <= ALONG_MEAN_MM),
        }
        seeds[name] = {
            "pairs": len(rows),
            "refused": refused,
            "error_mm": _spread(errors),
            "share_within_most": float(np.mean(errors <= MOST_MM)) if len(errors) else None,
            "mean_along_travel_mm": float(along.mean()) if len(along) else None,
            "rotation_degrees": _spread(turns),
            "restarted": sum(1 for fit in fitted if fit["restart_mm"] != 0.0),
            "held_back": sum(1 for fit in fitted if fit["held_back"]),
            "edges_heard": sum(1 for fit in fitted if fit["edges_heard"] > 0.0),
            "worst_pair": worst["pair"],
            "lines": lines,
            "pass": all(lines.values()),
        }
    return {
        "kind": "dense-fit-pairs",
        "table": args.table,
        "frames": len(frames),
        "seeds": seeds,
        "lines": {
            "worst_mm": WORST_MM,
            "most_mm": MOST_MM,
            "most_share": MOST_SHARE,
            "mean_along_travel_mm": ALONG_MEAN_MM,
        },
        "pass": all(seed["pass"] for seed in seeds.values()),
        "rows": rows,
    }


def _spread(values: np.ndarray) -> dict[str, float] | None:
    if len(values) == 0:
        return None
    return {
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "p99": float(np.percentile(values, 99)),
        "worst": float(values.max()),
    }


# --- T2 --------------------------------------------------------------------------


def chain(args: argparse.Namespace) -> dict[str, Any]:
    frames = r8_span.path(float(part_check.ends()[1][0]))[: args.frames]
    truth = [part_check.pose_of(frame) for frame in frames]
    raws = _render_all(args.table, frames, args.workers)
    began = time.time()
    first = _frame(raws[0])
    key_target, key_pose = DenseTarget.of(first), Motion.identity()
    poses: dict[int, Motion] = {0: Motion.identity()}
    last_step = Motion.identity()
    last = 0
    keyframes = [0]
    dropped: list[int] = []
    restarted: list[int] = []
    held_back: list[int] = []
    costs: list[float] = []
    for index in range(1, len(raws)):
        frame = _frame(raws[index])
        predicted = poses[last].compose(last_step)
        fit: DenseFit | None = fit_pair(frame, key_target, key_pose.inverse().compose(predicted))
        if fit is None:
            dropped.append(index)
            continue
        pose = key_pose.compose(fit.motion)
        if index == last + 1:
            last_step = poses[last].inverse().compose(pose)
        poses[index], last = pose, index
        costs.append(fit.cost)
        if fit.restart_mm != 0.0:
            restarted.append(index)
        if fit.held_back:
            held_back.append(index)
        turned = fit.motion.angle_degrees() > KEYFRAME_TURN_DEGREES
        if fit.matched < KEYFRAME_MATCHED or turned:
            key_target, key_pose = DenseTarget.of(frame), pose
            keyframes.append(index)
    seconds = time.time() - began
    measured = part_check.measure(
        frames, truth, {index: pose.rigid() for index, pose in poses.items()}
    )
    return {
        "kind": "dense-fit-chain",
        "table": args.table,
        "frames": len(frames),
        "placed": len(poses),
        "dropped": dropped,
        "keyframes": len(keyframes),
        "keyframe_turn_degrees": KEYFRAME_TURN_DEGREES,
        "restarted": restarted,
        "held_back": held_back,
        "cost": _spread(np.array(costs)),
        "fit_seconds": round(seconds),
        **measured,
        "pass": measured["verdict"]["pass"],
    }


# --- T3 --------------------------------------------------------------------------


def real(args: argparse.Namespace) -> dict[str, Any]:
    import stage2_score

    from scanner3d.icp_plane import icp_point_to_plane
    from scanner3d.preparation import RECONSTRUCT_POINTS, prepare_frame
    from scanner3d.tracking import bounded_source, retained_cloud

    capture: Path = args.capture
    recorded = {
        row["frame"]: Motion(np.array(row["rotation"]), np.array(row["translation"]))
        for row in json.loads((args.poses or capture / "poses.json").read_text())
    }
    intrinsics, scale, statement = stage2_score.deprojection(args.no_metric_correction)

    def raw(index: int) -> bytes:
        return (capture / f"frame_{index:04d}.raw").read_bytes()

    def thinned(index: int) -> Any:
        return prepare_frame(
            raw(index),
            target_points=RECONSTRUCT_POINTS,
            depth_band=BAND,
            intrinsics=intrinsics,
            depth_scale=scale,
        ).points

    rows: list[dict[str, Any]] = []
    for first in range(0, max(recorded) - REAL_APART + 1, args.every):
        second = first + REAL_APART
        if first not in recorded or second not in recorded:
            continue
        accepted = recorded[first].inverse().compose(recorded[second])
        frame = _frame(raw(second), intrinsics, scale)
        centre = _centre(frame)
        at = accepted.apply(centre)
        row: dict[str, Any] = {
            "frames": [first, second],
            "travel": float(np.linalg.norm(at - centre)),
            "dense": None,
            "shipped": None,
        }
        target = DenseTarget.of(_frame(raw(first), intrinsics, scale))
        fit = fit_pair(frame, target)
        if fit is not None:
            row["dense"] = float(np.linalg.norm(fit.motion.apply(centre) - at))
            row["cost"], row["restart_mm"], row["facing"] = fit.cost, fit.restart_mm, fit.facing
            row["restart_sigmas"], row["seen"], row["edges"] = (
                fit.restart_sigmas,
                fit.seen,
                fit.edges,
            )
            row["edges_heard"], row["held_back"] = fit.edges_heard, fit.held_back
        kept = fit_pair(frame, target, accepted)
        row["kept"] = None
        if kept is not None:
            row["kept"] = float(np.linalg.norm(kept.motion.apply(centre) - at))
            row["kept_held_back"] = kept.held_back
        try:
            shipped = icp_point_to_plane(
                bounded_source(thinned(second)),
                retained_cloud(thinned(first)),
                keep_fraction=0.8,
                max_correspondence_distance=12.0,
                voxel_size=1.5,
                backend="auto",
            )
            row["shipped"] = float(np.linalg.norm(Motion.of(shipped.transform).apply(centre) - at))
        except Exception as error:  # a refusal is a result of the comparison, not of the tool
            row["shipped_refused"] = f"{type(error).__name__}: {error}"[:300]
        rows.append(row)
    dense = np.array([row["dense"] for row in rows if row["dense"] is not None])
    held = np.array(
        [row["dense"] for row in rows if row["dense"] is not None and not row["held_back"]]
    )
    kept_errors = np.array([row["kept"] for row in rows if row["kept"] is not None])
    shipped_errors = np.array([row["shipped"] for row in rows if row["shipped"] is not None])
    shipped_held = np.array(
        [
            row["shipped"]
            for row in rows
            if row["dense"] is not None and not row["held_back"] and row["shipped"] is not None
        ]
    )
    dense_spread, held_spread = _spread(dense), _spread(held)
    kept_spread, shipped_spread = _spread(kept_errors), _spread(shipped_errors)
    shipped_held_spread = _spread(shipped_held)
    no_worse = bool(
        dense_spread
        and shipped_spread
        and dense_spread["median"] <= shipped_spread["median"]
        and dense_spread["p95"] <= shipped_spread["p95"]
    )
    # Where the fit holds nothing back it claims to know, and is compared with the shipped
    # fit on those same pairs; a pair it holds back from no motion is the seed, said to be.
    no_worse_held = bool(
        held_spread
        and shipped_held_spread
        and held_spread["median"] <= shipped_held_spread["median"]
        and held_spread["p95"] <= shipped_held_spread["p95"]
    )
    as_registered = {
        "none_refused": len(dense) == len(rows),
        "median": bool(dense_spread and dense_spread["median"] <= REAL_MEDIAN_MM),
        "p95": bool(dense_spread and dense_spread["p95"] <= REAL_P95_MM),
        "no_worse_than_shipped": no_worse,
    }
    unsaid = [
        row["frames"]
        for row in rows
        if row["dense"] is not None and row["dense"] > REAL_UNSAID_MM and not row["held_back"]
    ]
    lines = {
        "none_refused": len(dense) == len(rows) and len(kept_errors) == len(rows),
        "median_where_all_held": bool(held_spread and held_spread["median"] <= REAL_MEDIAN_MM),
        "p95_where_all_held": bool(held_spread and held_spread["p95"] <= REAL_P95_MM),
        "none_far_off_unsaid": not unsaid,
        "median_from_accepted": bool(kept_spread and kept_spread["median"] <= REAL_MEDIAN_MM),
        "p95_from_accepted": bool(kept_spread and kept_spread["p95"] <= REAL_P95_MM),
        "no_worse_than_shipped_where_all_held": no_worse_held,
    }
    return {
        "kind": "dense-fit-real",
        "capture": str(capture),
        "deprojection": statement,
        "apart": REAL_APART,
        "every": args.every,
        "registered_sampling": args.every == REAL_EVERY,
        "pairs": len(rows),
        "dense_mm": dense_spread,
        "dense_where_all_held_mm": held_spread,
        "held_back_pairs": len(dense) - len(held),
        "far_off_unsaid": unsaid,
        "from_accepted_mm": kept_spread,
        "from_accepted_held_back_pairs": sum(1 for row in rows if row.get("kept_held_back")),
        "shipped_mm": shipped_spread,
        "shipped_where_all_held_mm": shipped_held_spread,
        "shipped_refused": len(rows) - len(shipped_errors),
        "restarted": sum(1 for row in rows if row.get("restart_mm")),
        "lines_as_first_registered": as_registered,
        "lines": lines,
        "pass": all(lines.values()),
        "rows": rows,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("pairs", "chain"):
        command = commands.add_parser(name)
        command.add_argument("output", type=Path)
        command.add_argument("--table", action="store_true")
        command.add_argument("--workers", type=int, default=4)
        command.add_argument("--frames", type=int, default=None, help="only the first N (a smoke)")
    command = commands.add_parser("real")
    command.add_argument("capture", type=Path)
    command.add_argument("output", type=Path)
    command.add_argument("--poses", type=Path, default=None)
    command.add_argument("--no-metric-correction", action="store_true")
    command.add_argument(
        "--every", type=int, default=REAL_EVERY, help="anything but the default is a smoke"
    )
    args = parser.parse_args(argv)
    report = {"pairs": pairs, "chain": chain, "real": real}[args.command](args)
    report["pre_registration"] = REGISTRATION
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "rows"}, indent=1))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
