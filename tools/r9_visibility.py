"""R9 step 1: how much of the printed target the written viewing recipes observe.

Synthetic: the target's own mesh is rendered from each view with
:mod:`scanner3d.simulate_mesh`, and each of its 12,000 reference points (bed face
excluded) is judged observed or not. The pass lines are in docs/roadmap.md
(status log, 2026-11-09, R9 step 1), written before this tool.

    .venv/bin/python tools/r9_visibility.py OUTPUT_DIR
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from scanner3d.geometry import Rigid  # noqa: E402
from scanner3d.simulate_mesh import TriangleMesh, depth_image, look_at, observed  # noqa: E402

TARGET = ROOT / "reference" / "targets" / "reconstruction_v1"
DEPTH = 170.0
BAND = (60.0, 250.0)
MAX_INCIDENCE = 70.0
OVERALL_LINE = 0.97
SURFACE_LINE = 0.90
MIN_VIEWS = 2


@dataclass(frozen=True)
class Plan:
    name: str
    rings: tuple[tuple[float, int], ...]  # (elevation degrees, views)


PLANS = (
    Plan("A_turntable_30deg", ((30.0, 36),)),
    Plan("B_handheld_30_60deg", ((30.0, 24), (60.0, 24))),
)
SWEEP_ELEVATIONS = (10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0)
#: Step 1 aimed every view at the bounding-box centre, which cropped the base
#: edges out of a 121 x 76 mm frame; step 2 aims each direction at a 3 x 3 grid
#: across the part at mid-height, standing for the sweep (roadmap, R9 step 2).
STEP_AIMS = {
    1: ((0.0, 0.0, 28.0),),
    2: tuple((x, y, 28.0) for x in (-30.0, 0.0, 30.0) for y in (-27.0, 0.0, 27.0)),
}
STEP_SWEEP_VIEWS = {1: 24, 2: 12}


def reference_points() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    data = (TARGET / "reconstruction-target-v1-reference.ply").read_bytes()
    marker = b"end_header\n"
    end = data.index(marker) + len(marker)
    header = data[:end].decode("ascii").splitlines()
    (count,) = [int(line.split()[2]) for line in header if line.startswith("element vertex")]
    record = np.dtype([("p", "<f4", 3), ("n", "<f4", 3), ("id", "<u2")])
    rows = np.frombuffer(data, dtype=record, count=count, offset=end)
    return rows["p"].astype(float), rows["n"].astype(float), rows["id"].astype(int)


def surface_names() -> dict[int, str]:
    record = json.loads((TARGET / "reconstruction-target-v1.json").read_text())
    return {int(entry["id"]): name for name, entry in record["surface_ids"].items()}


def views_of(
    rings: tuple[tuple[float, int], ...], aims: tuple[tuple[float, float, float], ...]
) -> list[list[Rigid]]:
    """One list of poses per view direction: that direction aimed at each aim point."""
    directions = []
    for elevation, count in rings:
        for index in range(count):
            directions.append(
                [
                    look_at(
                        aim,
                        azimuth_degrees=360.0 * index / count,
                        elevation_degrees=elevation,
                        depth=DEPTH,
                    )
                    for aim in aims
                ]
            )
    return directions


def coverage(
    mesh: TriangleMesh, points: np.ndarray, normals: np.ndarray, directions: list[list[Rigid]]
) -> tuple[np.ndarray, np.ndarray]:
    """(directions that saw each point, best incidence per point in degrees)."""
    seen_by = np.zeros(len(points), dtype=int)
    best = np.full(len(points), np.nan)
    for poses in directions:
        seen = np.zeros(len(points), dtype=bool)
        for pose in poses:
            result = observed(
                mesh,
                points,
                normals,
                pose,
                min_depth=BAND[0],
                max_depth=BAND[1],
                max_incidence_degrees=MAX_INCIDENCE,
                depth=depth_image(mesh, pose),
            )
            seen |= result.seen
            best = np.fmin(best, result.incidence_degrees)
        seen_by += seen
    return seen_by, best


def summarise(
    seen_by: np.ndarray, best: np.ndarray, ids: np.ndarray, names: dict[int, str]
) -> dict[str, object]:
    enough = seen_by >= MIN_VIEWS
    surfaces: dict[str, object] = {}
    for surface in sorted(set(ids.tolist())):
        mask = ids == surface
        surfaces[names[surface]] = {
            "points": int(mask.sum()),
            "seen_by_2": round(float(enough[mask].mean()), 4),
            "seen_by_1": round(float((seen_by[mask] >= 1).mean()), 4),
            "median_best_incidence": (
                round(float(np.nanmedian(best[mask])), 1) if np.isfinite(best[mask]).any() else None
            ),
        }
    return {
        "seen_by_2": round(float(enough.mean()), 4),
        "seen_by_1": round(float((seen_by >= 1).mean()), 4),
        "best_incidence_percentiles": [
            round(float(x), 1) for x in np.nanpercentile(best, [50, 90, 99])
        ],
        "surfaces": surfaces,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--step", type=int, choices=sorted(STEP_AIMS), default=2)
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)

    mesh = TriangleMesh.from_stl(TARGET / "reconstruction-target-v1.stl")
    points, normals, ids = reference_points()
    names = surface_names()
    aims = STEP_AIMS[args.step]
    sweep_views = STEP_SWEEP_VIEWS[args.step]
    report: dict[str, object] = {
        "pre_registration": f"docs/roadmap.md, status log, 2026-11-09, R9 step {args.step}",
        "depth": DEPTH,
        "band": BAND,
        "max_incidence_degrees": MAX_INCIDENCE,
        "aims": aims,
        "sweep_views_per_ring": sweep_views,
        "plans": {},
        "sweep": {},
    }
    plans = report["plans"]
    assert isinstance(plans, dict)
    for plan in PLANS:
        seen_by, best = coverage(mesh, points, normals, views_of(plan.rings, aims))
        plans[plan.name] = {"rings": plan.rings, **summarise(seen_by, best, ids, names)}
        print(plan.name, plans[plan.name]["seen_by_2"], flush=True)
    sweep = report["sweep"]
    assert isinstance(sweep, dict)
    for elevation in SWEEP_ELEVATIONS:
        seen_by, best = coverage(mesh, points, normals, views_of(((elevation, sweep_views),), aims))
        sweep[str(elevation)] = summarise(seen_by, best, ids, names)
        print("ring", elevation, sweep[str(elevation)]["seen_by_2"], flush=True)

    b = plans["B_handheld_30_60deg"]
    short = {
        name: entry["seen_by_2"]
        for name, entry in b["surfaces"].items()
        if entry["seen_by_2"] < SURFACE_LINE
    }
    report["verdict"] = {
        "overall_line": OVERALL_LINE,
        "surface_line": SURFACE_LINE,
        "plan_B_overall": b["seen_by_2"],
        "plan_B_surfaces_short": short,
        "pass": b["seen_by_2"] >= OVERALL_LINE and not short,
    }
    (args.output / f"r9-step{args.step}.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report["verdict"], indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
