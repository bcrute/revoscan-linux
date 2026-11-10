"""R12 step 3: does a mesh past 1,000,000 vertices export, and at what cost?

A synthetic ridged plate 600 x 300 mm (about 0.34 m2 of surface) is rendered
with :mod:`scanner3d.simulate_mesh` from views tilted both ways across the
ridges and exported through :func:`export_reconstruction` with the window's own
budget and tiling decision, on the true poses. The pass lines are in
docs/roadmap.md (status log, 2026-11-10, R12 step 3), written before this tool.

    .venv/bin/python tools/r12_ceiling.py OUTPUT_DIR [--export-dir DIR]
"""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from scanner3d.depth_metric import DepthUnitAssumption  # noqa: E402
from scanner3d.geometry import Rigid  # noqa: E402
from scanner3d.pipeline import SweepReconstruction  # noqa: E402
from scanner3d.preparation import RECONSTRUCT_POINTS, DepthBand, prepare_frame  # noqa: E402
from scanner3d.reconstruction_export import (  # noqa: E402
    TILED_ABOVE_VOXEL,
    UPRIGHT_FROM_OPTICAL,
    export_reconstruction,
)
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402
from scanner3d.simulate_mesh import TriangleMesh, look_at, render_mesh  # noqa: E402

DEPTH = 170.0
BAND = (60.0, 250.0)
DEPTH_SCALE = 0.004999999888241291
JITTER = 0.05
LENGTH = 600.0  # x, across the ridges
WIDTH = 300.0  # y, along them
AMPLITUDE = 5.0
PERIOD = 12.0
COLUMN = 0.25  # mesh sample spacing across the ridges, mm
TILT = 35.0  # degrees from straight down, toward +x and toward -x
AIM_STEP = 40.0
#: The window's own numbers (gui.RECONSTRUCT_VOXEL_BUDGET, TILING_REFERENCE_BUDGET),
#: repeated rather than imported so this tool does not load the GUI toolkit.
WINDOW_BUDGET = 128 * 128 * 128
VERTEX_CEILING_BEFORE = 1_000_000
MEDIAN_LINE = 0.07
MEMORY_LINE_GB = 8.0
TIME_LINE_S = 3600.0


def height(x: np.ndarray) -> np.ndarray:
    return AMPLITUDE * np.sin(2.0 * math.pi * x / PERIOD)


def plate() -> TriangleMesh:
    xs = np.arange(-LENGTH / 2, LENGTH / 2 + COLUMN / 2, COLUMN)
    zs = height(xs)
    near = np.column_stack([xs, np.full_like(xs, -WIDTH / 2), zs])
    far = np.column_stack([xs, np.full_like(xs, WIDTH / 2), zs])
    vertices = np.vstack([near, far])
    n = len(xs)
    i = np.arange(n - 1)
    faces = np.vstack(
        [np.column_stack([i, i + 1, n + i]), np.column_stack([i + 1, n + i + 1, n + i])]
    ).astype(np.int64)
    return TriangleMesh(vertices=vertices, faces=faces)


def surface_area() -> float:
    xs = np.linspace(-LENGTH / 2, LENGTH / 2, 200_001)
    slope = AMPLITUDE * 2.0 * math.pi / PERIOD * np.cos(2.0 * math.pi * xs / PERIOD)
    return float(np.trapezoid(np.sqrt(1.0 + slope**2), xs) * WIDTH)


def views() -> list[tuple[float, float, float, float]]:
    """(aim x, aim y, azimuth, elevation) for every frame."""
    out = []
    for azimuth in (90.0, 270.0):
        for x in np.arange(-LENGTH / 2 + 20.0, LENGTH / 2 - 19.0, AIM_STEP):
            for y in np.arange(-WIDTH / 2 + 20.0, WIDTH / 2 - 19.0, AIM_STEP):
                out.append((float(x), float(y), azimuth, 90.0 - TILT))
    return out


def camera_from_model(view: tuple[float, float, float, float]) -> Rigid:
    x, y, azimuth, elevation = view
    return look_at((x, y, 0.0), azimuth_degrees=azimuth, elevation_degrees=elevation, depth=DEPTH)


_MESH: TriangleMesh | None = None


def _render(job: tuple[int, tuple[float, float, float, float]]) -> bytes:
    index, view = job
    global _MESH
    if _MESH is None:
        _MESH = plate()
    return render_mesh(_MESH, camera_from_model(view), jitter=JITTER, seed=index).raw


class Peak:
    """Largest summed resident memory of this process and its descendants."""

    def __init__(self) -> None:
        self.peak = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    @staticmethod
    def _tree(pid: int) -> list[int]:
        out = [pid]
        for task in Path(f"/proc/{pid}/task").glob("*"):
            try:
                children = (task / "children").read_text().split()
            except OSError:
                continue
            for child in children:
                out.extend(Peak._tree(int(child)))
        return out

    @staticmethod
    def _rss(pid: int) -> int:
        try:
            for line in Path(f"/proc/{pid}/status").read_text().splitlines():
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) * 1024
        except OSError:
            pass
        return 0

    def _run(self) -> None:
        while not self._stop.wait(0.25):
            total = sum(self._rss(pid) for pid in self._tree(os.getpid()))
            self.peak = max(self.peak, total)

    def __enter__(self) -> Peak:
        self._thread.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self._stop.set()
        self._thread.join()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--export-dir", type=Path, default=None)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    export_dir = args.export_dir or args.output / "export"
    export_dir.mkdir(parents=True, exist_ok=True)

    frames = views()
    began = time.time()
    with multiprocessing.get_context("spawn").Pool(args.workers) as pool:
        raws = pool.map(_render, list(enumerate(frames)), chunksize=4)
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
    poses = [camera_from_model(view).inverse() for view in frames]  # camera to model
    registration = SweepReconstruction(
        poses=tuple(poses),
        frames=len(poses),
        revisits_found=0,
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=False,
        limitations=("synthetic true poses; nothing here was registered",),
    )
    report: dict[str, object] = {
        "pre_registration": "docs/roadmap.md, status log, 2026-11-10, R12 step 3",
        "frames": len(frames),
        "true_surface_mm2": round(surface_area()),
        "render_seconds": round(rendered),
    }
    began = time.time()
    failure = None
    export = None
    with Peak() as peak:
        try:
            export = export_reconstruction(
                export_dir,
                clouds,
                poses,
                raw_frames=raws,
                intrinsics=FACTORY_INTRINSICS,
                registration=registration,
                unit=DepthUnitAssumption(
                    label="mm",
                    stated_by="tools/r12_ceiling.py",
                    basis="synthetic frames encoded in millimetres",
                ),
                depth_scale=DEPTH_SCALE,
                calibration_source="synthetic factory intrinsics",
                points_per_frame_target=RECONSTRUCT_POINTS,
                voxel_budget=WINDOW_BUDGET,
                on_progress=lambda line: print(line, flush=True),
                depth_band=band,
                tiled_above_voxel=TILED_ABOVE_VOXEL,
                tiled_reference_budget=WINDOW_BUDGET,
            )
        except Exception as exc:  # the refusal is the measurement
            failure = f"{type(exc).__name__}: {exc}"
    seconds = time.time() - began
    report["export_seconds"] = round(seconds)
    report["peak_memory_gb"] = round(peak.peak / 1e9, 2)
    if export is None:
        report["failure"] = failure
        report["verdict"] = {"pass": False, "reason": "no export"}
    else:
        unturned = UPRIGHT_FROM_OPTICAL.inverse()
        vertices = np.array([unturned.apply(v) for v in export.surface.vertices])
        x, y, z = vertices.T
        slope = AMPLITUDE * 2.0 * math.pi / PERIOD * np.cos(2.0 * math.pi * x / PERIOD)
        distance = np.abs(z - height(x)) / np.sqrt(1.0 + slope**2)
        inside = (np.abs(x) < LENGTH / 2 - 2.0) & (np.abs(y) < WIDTH / 2 - 2.0)
        report.update(
            {
                "field": type(export.resolution).__name__,
                "resolution": export.resolution.summary,
                "vertices": export.vertex_count,
                "faces": export.face_count,
                "files_bytes": {
                    "ply": len(export.mesh_ply.payload),
                    "obj": len(export.mesh_obj.payload),
                },
                "distance_percentiles_50_95_99": [
                    round(float(v), 4) for v in np.percentile(distance, [50, 95, 99])
                ],
                "distance_inside_percentiles_50_95_99": [
                    round(float(v), 4) for v in np.percentile(distance[inside], [50, 95, 99])
                ],
                "vertices_per_mm2": round(export.vertex_count / surface_area(), 2),
            }
        )
        lines = {
            "1_past_old_ceiling": export.vertex_count > VERTEX_CEILING_BEFORE,
            "2_median_distance": float(np.median(distance)) <= MEDIAN_LINE,
            "3_memory": peak.peak / 1e9 < MEMORY_LINE_GB,
            "3_time": seconds < TIME_LINE_S,
        }
        report["verdict"] = {"lines": lines, "pass_1_to_3": all(lines.values())}
    (args.output / "r12-step3.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
