"""R10 step 1: the smallest hole and thinnest wall the export hands back measured.

Synthetic and offline. The hole and wall gauge
(``reference/targets/hole_wall_gauge_v1``) is rendered by
:mod:`scanner3d.simulate_mesh` from rings at 30 and 60 degrees elevation with
depth noise, exported through :func:`export_reconstruction` on the true poses,
once as the window would for the gauge alone and once in blocks at the voxel a
chassis gets, and every hole and wall is measured from the mesh. The measures
and the pass lines are in docs/roadmap.md (status log, 2026-11-10, R10 step 1),
written before this tool.

Step 2 (same status log, 2026-11-11) fuses the gauge, and the gauge with its
plate 2 mm thick, by :func:`tiled_surface` at two voxels and two truncations,
and reads each hole's whole wall, the plate's width and the walls near their
crowns, to say which lever shrinks the zone beside an edge where the mesh
stands proud.

    .venv/bin/python tools/r10_gauge.py OUTPUT_DIR [--workers 4] [--step 2]
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import multiprocessing
import os
import sys
import time
from pathlib import Path
from types import ModuleType

import numpy as np
import numpy.typing as npt

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from scanner3d.depth_metric import DepthUnitAssumption  # noqa: E402
from scanner3d.geometry import Rigid  # noqa: E402
from scanner3d.pipeline import SweepReconstruction  # noqa: E402
from scanner3d.preparation import RECONSTRUCT_POINTS, DepthBand, prepare_frame  # noqa: E402
from scanner3d.reconstruction_export import (  # noqa: E402
    TILED_ABOVE_VOXEL,
    TILED_VOXEL,
    TRUNCATION_VOXELS,
    TSDF_MAX_WEIGHT,
    TSDF_MIN_WEIGHT,
    TSDF_WEIGHT_POLICY,
    UPRIGHT_FROM_OPTICAL,
    export_reconstruction,
)
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402
from scanner3d.simulate_mesh import TriangleMesh, look_at, render_mesh  # noqa: E402
from scanner3d.tiled_tsdf import tiled_surface  # noqa: E402

FloatArray = npt.NDArray[np.float64]

GAUGE = ROOT / "reference" / "targets" / "hole_wall_gauge_v1"
DEPTH = 170.0
BAND = (60.0, 250.0)
DEPTH_SCALE = 0.004999999888241291
JITTER = 0.05
ELEVATIONS = (30.0, 60.0)
#: Aim points along the hole row: the frame is about 121 x 76 mm at 170 mm, so
#: one aim at the middle crops the plate's ends whenever the row runs up the
#: image (recorded as a deviation in the roadmap before the scores were read).
AIMS_X = (-30.0, 0.0, 30.0)
DIRECTIONS = 36
#: The window's own budget (gui.RECONSTRUCT_VOXEL_BUDGET), repeated rather than
#: imported so this tool does not load the GUI toolkit.
WINDOW_BUDGET = 128 * 128 * 128

#: A hole is read from the vertices this far below the plate's top...
HOLE_BAND = (0.5, 2.0)
#: ...and no further than this outside its nominal radius.
HOLE_REACH = 1.0
HOLE_SECTORS = 12
HOLE_SECTORS_NEEDED = 9
#: A wall is read from the vertices this far above the plate, over the middle
#: of its length, and no further than WALL_REACH outside its nominal faces.
WALL_BAND = (3.0, 6.0)
WALL_HALF_LENGTH = 7.0
WALL_REACH = 1.5
WALL_VERTICES_NEEDED = 20
CENTRE_LINE = 0.2
PASS_HOLES_FROM = 3.0
PASS_WALLS_FROM = 2.0

#: Step 2. The thin plate, the ways of fusing (voxel, truncation in voxels),
#: how far from an edge a reading starts, and the slice a hole is read in.
THIN_PLATE = 2.0
WAYS = ((TILED_VOXEL, TRUNCATION_VOXELS), (TILED_VOXEL, 2.0), (0.30, 3.0), (0.30, 2.0))
EDGE_CLEAR = 0.25
SLICE = 0.25
CROWN_BAND = (0.25, 1.5)
WIDTH_HALF_LENGTH = 40.0
COVER_LINE = 0.99


def tolerance(size: float) -> float:
    """The owner's tolerance: 0.2 mm + 0.3% of the dimension."""
    return 0.2 + 0.003 * size


def gauge_module() -> ModuleType:
    spec = importlib.util.spec_from_file_location("hole_wall_gauge_v1", GAUGE / "generate.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def gauge_mesh(gauge: ModuleType, plate: float | None = None) -> TriangleMesh:
    """The gauge, or the gauge with its plate ``plate`` thick and the walls unchanged."""
    vertices = np.array(gauge.build_mesh(), dtype=np.float64).reshape(-1, 3)
    if plate is not None:
        z = vertices[:, 2]
        design = float(gauge.THICKNESS)
        vertices[:, 2] = np.where(z <= design, z * plate / design, z - design + plate)
    return TriangleMesh(
        vertices=vertices, faces=np.arange(len(vertices), dtype=np.int64).reshape(-1, 3)
    )


def views(directions: int) -> list[tuple[float, float, float]]:
    """(aim x, azimuth, elevation) for every frame."""
    return [
        (aim, 360.0 * step / directions, elevation)
        for elevation in ELEVATIONS
        for step in range(directions)
        for aim in AIMS_X
    ]


def camera_from_model(view: tuple[float, float, float], top: float) -> Rigid:
    aim, azimuth, elevation = view
    return look_at(
        (aim, 0.0, top), azimuth_degrees=azimuth, elevation_degrees=elevation, depth=DEPTH
    )


_MESHES: dict[float, TriangleMesh] = {}


def _render(job: tuple[int, tuple[float, float, float], float]) -> bytes:
    index, view, plate = job
    if plate not in _MESHES:
        _MESHES[plate] = gauge_mesh(gauge_module(), plate)
    return render_mesh(
        _MESHES[plate], camera_from_model(view, plate), jitter=JITTER, seed=index
    ).raw


def render_all(frames: list[tuple[float, float, float]], plate: float, workers: int) -> list[bytes]:
    began = time.time()
    jobs = [(index, view, plate) for index, view in enumerate(frames)]
    with multiprocessing.get_context("spawn").Pool(workers) as pool:
        raws = pool.map(_render, jobs, chunksize=4)
    print(
        f"rendered {len(raws)} frames of the {plate} mm plate in {time.time() - began:.0f} s",
        flush=True,
    )
    return raws


def fit_circle(x: FloatArray, y: FloatArray) -> tuple[float, float, float]:
    """Least-squares circle through points: (centre x, centre y, radius)."""
    design = np.column_stack([x, y, np.ones_like(x)])
    (a, b, c), *_rest = np.linalg.lstsq(design, x * x + y * y, rcond=None)
    cx, cy = a / 2.0, b / 2.0
    return float(cx), float(cy), float(math.sqrt(max(c + cx * cx + cy * cy, 0.0)))


def measure_hole(
    vertices: FloatArray, centre: tuple[float, float], diameter: float, top: float
) -> dict[str, object]:
    dx, dy = vertices[:, 0] - centre[0], vertices[:, 1] - centre[1]
    radial = np.hypot(dx, dy)
    near = radial <= diameter / 2 + HOLE_REACH
    depth = top - vertices[:, 2]
    band = near & (depth >= HOLE_BAND[0]) & (depth <= HOLE_BAND[1])
    sectors = np.unique(
        np.floor(np.degrees(np.arctan2(dy[band], dx[band])) % 360.0 / (360.0 / HOLE_SECTORS))
    )
    row: dict[str, object] = {
        "diameter": diameter,
        "tolerance": round(tolerance(diameter), 4),
        "vertices": int(band.sum()),
        "sectors": len(sectors),
        "resolved": len(sectors) >= HOLE_SECTORS_NEEDED,
        # How far down the hole any surface was made, and whether a skin lies
        # across its mouth: both beside the lines, to say what an unresolved
        # hole looks like.
        "deepest_below_top": round(float(depth[near].max()), 3) if near.any() else None,
        "vertices_across_mouth": int(
            ((radial <= diameter / 4) & (np.abs(depth) <= HOLE_BAND[0])).sum()
        ),
    }
    if row["resolved"]:
        cx, cy, radius = fit_circle(vertices[band, 0], vertices[band, 1])
        error = 2.0 * radius - diameter
        offset = math.hypot(cx - centre[0], cy - centre[1])
        row.update(
            {
                "measured_diameter": round(2.0 * radius, 4),
                "diameter_error": round(error, 4),
                "centre_error": round(offset, 4),
                "diameter_in_tolerance": abs(error) <= tolerance(diameter),
                "centre_in_line": offset <= CENTRE_LINE,
            }
        )
    row["measured"] = bool(
        row["resolved"] and row["diameter_in_tolerance"] and row["centre_in_line"]
    )
    return row


def measure_wall(
    vertices: FloatArray,
    faces: tuple[float, float],
    span: tuple[float, float],
    thickness: float,
    top: float,
) -> dict[str, object]:
    middle = (faces[0] + faces[1]) / 2
    height = vertices[:, 2] - top
    band = (
        (height >= WALL_BAND[0])
        & (height <= WALL_BAND[1])
        & (np.abs(vertices[:, 1] - (span[0] + span[1]) / 2) <= WALL_HALF_LENGTH)
        & (np.abs(vertices[:, 0] - middle) <= thickness / 2 + WALL_REACH)
    )
    x = vertices[band, 0]
    low, high = x[x < middle], x[x >= middle]
    row: dict[str, object] = {
        "thickness": thickness,
        "tolerance": round(tolerance(thickness), 4),
        "vertices": [len(low), len(high)],
        "resolved": len(low) >= WALL_VERTICES_NEEDED and len(high) >= WALL_VERTICES_NEEDED,
    }
    if row["resolved"]:
        measured = float(np.median(high) - np.median(low))
        row.update(
            {
                "measured_thickness": round(measured, 4),
                "thickness_error": round(measured - thickness, 4),
                "middle_error": round(float((np.median(high) + np.median(low)) / 2 - middle), 4),
                "face_scatter": [
                    round(float(np.percentile(np.abs(side - np.median(side)), 95)), 4)
                    for side in (low, high)
                ],
                "thickness_in_tolerance": abs(measured - thickness) <= tolerance(thickness),
            }
        )
    row["measured"] = bool(row["resolved"] and row["thickness_in_tolerance"])
    return row


def floor_of(rows: list[dict[str, object]], key: str) -> float | None:
    """The smallest size that is measured along with every larger one."""
    smallest = None
    for row in sorted(rows, key=lambda r: -float(r[key])):  # type: ignore[arg-type]
        if not row["measured"]:
            break
        smallest = float(row[key])  # type: ignore[arg-type]
    return smallest


def measure(vertices: FloatArray, gauge: ModuleType) -> dict[str, object]:
    top = float(gauge.THICKNESS)
    holes = [
        measure_hole(vertices, centre, diameter, top)
        for centre, diameter in zip(gauge.hole_centres(), gauge.HOLE_DIAMETERS, strict=True)
    ]
    walls = [
        measure_wall(vertices, faces, gauge.WALL_Y, thickness, top)
        for faces, thickness in zip(gauge.wall_faces(), gauge.WALL_THICKNESSES, strict=True)
    ]
    plate = vertices[
        (np.abs(vertices[:, 0]) <= 44.0)
        & (vertices[:, 1] >= 22.0)
        & (vertices[:, 1] <= 28.0)
        & (np.abs(vertices[:, 2] - top) <= 1.0)
    ]
    return {
        "holes": holes,
        "walls": walls,
        # The open plate beyond the walls, as the control: what the same mesh
        # does to a surface with no small feature on it.
        "plate_top_error_median_p95": [
            round(float(v), 4) for v in np.percentile(np.abs(plate[:, 2] - top), [50, 95])
        ]
        if len(plate)
        else None,
        "smallest_hole_measured": floor_of(holes, "diameter"),
        "thinnest_wall_measured": floor_of(walls, "thickness"),
        "pass_holes": all(h["measured"] for h in holes if h["diameter"] >= PASS_HOLES_FROM),  # type: ignore[operator]
        "pass_walls": all(w["measured"] for w in walls if w["thickness"] >= PASS_WALLS_FROM),  # type: ignore[operator]
    }


def table(name: str, result: dict[str, object]) -> list[str]:
    lines = [f"{name}: {result.get('field')}, voxel {result.get('voxel')}"]
    for hole in result["holes"]:  # type: ignore[attr-defined]
        if hole["resolved"]:
            lines.append(
                f"  hole {hole['diameter']:>4}: {hole['measured_diameter']:.3f} "
                f"({hole['diameter_error']:+.3f} of {hole['tolerance']:.3f}), centre "
                f"{hole['centre_error']:.3f}, {hole['sectors']} sectors"
                f"{'' if hole['measured'] else '  NOT MEASURED'}"
            )
        else:
            lines.append(
                f"  hole {hole['diameter']:>4}: not resolved ({hole['sectors']} sectors, "
                f"{hole['vertices']} vertices, deepest {hole['deepest_below_top']}, "
                f"{hole['vertices_across_mouth']} across the mouth)"
            )
    for wall in result["walls"]:  # type: ignore[attr-defined]
        if wall["resolved"]:
            lines.append(
                f"  wall {wall['thickness']:>4}: {wall['measured_thickness']:.3f} "
                f"({wall['thickness_error']:+.3f} of {wall['tolerance']:.3f})"
                f"{'' if wall['measured'] else '  NOT MEASURED'}"
            )
        else:
            lines.append(f"  wall {wall['thickness']:>4}: not resolved {wall['vertices']}")
    lines.append(
        f"  plate {result['plate_top_error_median_p95']}, smallest hole "
        f"{result['smallest_hole_measured']}, thinnest wall {result['thinnest_wall_measured']}, "
        f"pass holes {result['pass_holes']}, walls {result['pass_walls']}"
    )
    return lines


def sectors_filled(dx: FloatArray, dy: FloatArray) -> int:
    width = 360.0 / HOLE_SECTORS
    return len(np.unique(np.floor(np.degrees(np.arctan2(dy, dx)) % 360.0 / width)))


def whole_wall(
    vertices: FloatArray, centre: tuple[float, float], diameter: float, top: float
) -> dict[str, object]:
    """Step 2's reading of a hole: its whole wall, and the worst slice of it."""
    dx, dy = vertices[:, 0] - centre[0], vertices[:, 1] - centre[1]
    radial = np.hypot(dx, dy)
    depth = top - vertices[:, 2]
    near = radial <= diameter / 2 + HOLE_REACH
    band = near & (depth >= EDGE_CLEAR) & (depth <= top - EDGE_CLEAR)
    row: dict[str, object] = {
        "diameter": diameter,
        "tolerance": round(tolerance(diameter), 4),
        "vertices": int(band.sum()),
        "resolved": sectors_filled(dx[band], dy[band]) >= HOLE_SECTORS_NEEDED,
        "measured": False,
    }
    if not row["resolved"]:
        return row
    cx, cy, radius = fit_circle(vertices[band, 0], vertices[band, 1])
    error = 2.0 * radius - diameter
    offset = math.hypot(cx - centre[0], cy - centre[1])
    slices = {}
    for low in np.arange(EDGE_CLEAR, top - EDGE_CLEAR - 1e-9, SLICE):
        inside = near & (depth >= low) & (depth < low + SLICE)
        if inside.sum() and sectors_filled(dx[inside], dy[inside]) >= HOLE_SECTORS_NEEDED:
            slices[round(float(low), 2)] = round(float(2.0 * np.median(radial[inside])), 3)
    errors = [value - diameter for value in slices.values()]
    row.update(
        {
            "measured_diameter": round(2.0 * radius, 4),
            "diameter_error": round(error, 4),
            "centre_error": round(offset, 4),
            "slices": slices,
            "worst_slice_error": round(max(errors, key=abs), 3) if errors else None,
            "best_slice_error": round(min(errors, key=abs), 3) if errors else None,
            "measured": abs(error) <= tolerance(diameter) and offset <= CENTRE_LINE,
        }
    )
    return row


def plate_width(vertices: FloatArray, gauge: ModuleType, top: float) -> dict[str, object]:
    true = float(gauge.MAX_Y - gauge.MIN_Y)
    depth = top - vertices[:, 2]
    band = (
        (np.abs(vertices[:, 0]) <= WIDTH_HALF_LENGTH)
        & (depth >= EDGE_CLEAR)
        & (depth <= top - EDGE_CLEAR)
    )
    y = vertices[band, 1]
    low = y[np.abs(y - gauge.MIN_Y) <= WALL_REACH]
    high = y[np.abs(y - gauge.MAX_Y) <= WALL_REACH]
    row: dict[str, object] = {
        "width": true,
        "tolerance": round(tolerance(true), 4),
        "vertices": [len(low), len(high)],
        "resolved": len(low) >= WALL_VERTICES_NEEDED and len(high) >= WALL_VERTICES_NEEDED,
        "measured": False,
    }
    if row["resolved"]:
        measured = float(np.median(high) - np.median(low))
        row.update(
            {
                "measured_width": round(measured, 4),
                "width_error": round(measured - true, 4),
                "measured": abs(measured - true) <= tolerance(true),
            }
        )
    return row


def wall_near_crown(
    vertices: FloatArray,
    faces: tuple[float, float],
    span: tuple[float, float],
    thickness: float,
    crown: float,
) -> dict[str, object]:
    middle = (faces[0] + faces[1]) / 2
    below = crown - vertices[:, 2]
    band = (
        (below >= CROWN_BAND[0])
        & (below <= CROWN_BAND[1])
        & (np.abs(vertices[:, 1] - (span[0] + span[1]) / 2) <= WALL_HALF_LENGTH)
        & (np.abs(vertices[:, 0] - middle) <= thickness / 2 + WALL_REACH)
    )
    x = vertices[band, 0]
    low, high = x[x < middle], x[x >= middle]
    row: dict[str, object] = {
        "thickness": thickness,
        "tolerance": round(tolerance(thickness), 4),
        "vertices": [len(low), len(high)],
        "resolved": len(low) >= WALL_VERTICES_NEEDED and len(high) >= WALL_VERTICES_NEEDED,
        "measured": False,
    }
    if row["resolved"]:
        measured = float(np.median(high) - np.median(low))
        row.update(
            {
                "measured_thickness": round(measured, 4),
                "thickness_error": round(measured - thickness, 4),
                "measured": abs(measured - thickness) <= tolerance(thickness),
            }
        )
    return row


def cover(vertices: FloatArray, top: float) -> float:
    """Share of 1 mm squares of the open plate beyond the walls that hold a vertex."""
    x, y = vertices[:, 0], vertices[:, 1]
    inside = (np.abs(x) < 44.0) & (y >= 22.0) & (y < 28.0) & (np.abs(vertices[:, 2] - top) <= 1.0)
    cells = np.unique(np.floor(x[inside] + 44.0) * 6 + np.floor(y[inside] - 22.0))
    return len(cells) / (88 * 6)


def step2(args: argparse.Namespace) -> int:
    gauge = gauge_module()
    frames = views(args.directions)
    report: dict[str, object] = {
        "pre_registration": "docs/roadmap.md, status log, 2026-11-11, R10 step 2",
        "gauge": gauge.GAUGE_ID,
        "frames": len(frames),
        "jitter": JITTER,
        "plates": {},
    }
    plates = report["plates"]
    assert isinstance(plates, dict)
    for plate in (float(gauge.THICKNESS), THIN_PLATE):
        raws = render_all(frames, plate, args.workers)
        poses = [camera_from_model(view, plate).inverse() for view in frames]
        crown = plate + float(gauge.WALL_HEIGHT)
        plates[str(plate)] = {}
        for voxel, truncation_voxels in WAYS:
            began = time.time()
            name = f"voxel {voxel}, truncation {truncation_voxels:g} voxels"
            try:
                tiled = tiled_surface(
                    raws,
                    poses,
                    intrinsics=FACTORY_INTRINSICS,
                    depth_scale=DEPTH_SCALE,
                    voxel_size=voxel,
                    truncation=truncation_voxels * voxel,
                    min_depth=BAND[0],
                    max_depth=BAND[1],
                    weight_policy=TSDF_WEIGHT_POLICY,
                    max_weight=TSDF_MAX_WEIGHT,
                    min_weight=TSDF_MIN_WEIGHT,
                    workers=args.workers,
                )
            except Exception as exc:  # a refusal is a result, and the other ways still run
                plates[str(plate)][name] = {"failure": f"{type(exc).__name__}: {exc}"}
                print(f"plate {plate}, {name}: {type(exc).__name__}: {exc}", flush=True)
                continue
            vertices = np.array(tiled.mesh.vertices, dtype=np.float64)
            holes = [
                whole_wall(vertices, centre, diameter, plate)
                for centre, diameter in zip(gauge.hole_centres(), gauge.HOLE_DIAMETERS, strict=True)
            ]
            walls = [
                wall_near_crown(vertices, faces, gauge.WALL_Y, thickness, crown)
                for faces, thickness in zip(gauge.wall_faces(), gauge.WALL_THICKNESSES, strict=True)
            ]
            width = plate_width(vertices, gauge, plate)
            covered = cover(vertices, plate)
            result = {
                "voxel": voxel,
                "truncation": round(truncation_voxels * voxel, 4),
                "vertices": len(vertices),
                "seconds": round(time.time() - began),
                "holes": holes,
                "walls_near_crown": walls,
                "plate_width": width,
                "cover": round(covered, 4),
                "holds": bool(
                    all(h["measured"] for h in holes if h["diameter"] >= PASS_HOLES_FROM)  # type: ignore[operator]
                    and all(w["measured"] for w in walls if w["thickness"] >= PASS_WALLS_FROM)  # type: ignore[operator]
                    and width["measured"]
                    and covered >= COVER_LINE
                ),
            }
            plates[str(plate)][name] = result
            (args.output / "r10-step2.json").write_text(json.dumps(report, indent=1) + "\n")
            print(f"plate {plate} mm, {name}: holds {result['holds']}, cover {covered:.3f}")
            for hole in holes:
                if hole["resolved"]:
                    print(
                        f"  hole {hole['diameter']:>4}: {hole['diameter_error']:+.3f} of "
                        f"{hole['tolerance']:.3f}, centre {hole['centre_error']:.3f}, slices "
                        f"worst {hole['worst_slice_error']} best {hole['best_slice_error']}"
                        f"{'' if hole['measured'] else '  NOT MEASURED'}"
                    )
                else:
                    print(f"  hole {hole['diameter']:>4}: not resolved ({hole['vertices']})")
            print(
                "  walls near crown: "
                + ", ".join(
                    f"{w['thickness']}: "
                    + (f"{w['thickness_error']:+.3f}" if w["resolved"] else "not resolved")
                    for w in walls
                )
            )
            print(
                f"  width: {width.get('width_error')} of {width['tolerance']}",
                flush=True,
            )
    thin = plates[str(THIN_PLATE)]
    report["verdict"] = {name: way.get("holds", False) for name, way in thin.items()}
    (args.output / "r10-step2.json").write_text(json.dumps(report, indent=1) + "\n")
    print("holds on the thin plate:", json.dumps(report["verdict"]))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument("--directions", type=int, default=DIRECTIONS)
    parser.add_argument("--step", type=int, choices=(1, 2), default=1)
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    if args.step == 2:
        return step2(args)

    gauge = gauge_module()
    top = float(gauge.THICKNESS)
    frames = views(args.directions)
    raws = render_all(frames, top, args.workers)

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
    poses = [camera_from_model(view, top).inverse() for view in frames]  # camera to model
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
        "pre_registration": "docs/roadmap.md, status log, 2026-11-10, R10 step 1",
        "gauge": gauge.GAUGE_ID,
        "frames": len(frames),
        "directions_per_ring": args.directions,
        "aims_x": list(AIMS_X),
        "elevations": list(ELEVATIONS),
        "jitter": JITTER,
        "fields": {},
    }
    fields = report["fields"]
    assert isinstance(fields, dict)
    unturned = UPRIGHT_FROM_OPTICAL.inverse()
    turn, shift = np.array(unturned.rotation), np.array(unturned.translation)
    # A: what the window does for the gauge alone. B: blocks at the voxel a
    # chassis gets, forced by judging any dense voxel as too coarse.
    for name, above in (("A_window_dense", TILED_ABOVE_VOXEL), ("B_chassis_blocks", 0.01)):
        export_dir = args.output / f"export-{name}"
        export_dir.mkdir(parents=True, exist_ok=True)
        began = time.time()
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
                    stated_by="tools/r10_gauge.py",
                    basis="synthetic frames encoded in millimetres",
                ),
                depth_scale=DEPTH_SCALE,
                calibration_source="synthetic factory intrinsics",
                points_per_frame_target=RECONSTRUCT_POINTS,
                voxel_budget=WINDOW_BUDGET,
                depth_band=band,
                tiled_above_voxel=above,
                tiled_reference_budget=WINDOW_BUDGET,
            )
        except Exception as exc:  # a refusal is a result, and the other field still runs
            fields[name] = {"failure": f"{type(exc).__name__}: {exc}"}
            print(f"{name}: {fields[name]['failure']}", flush=True)
            continue
        vertices = np.array(export.surface.vertices, dtype=np.float64) @ turn.T + shift
        np.save(args.output / f"vertices-{name}.npy", vertices.astype(np.float32))
        result = {
            "field": type(export.resolution).__name__,
            "voxel": round(float(export.resolution.voxel_size), 4),
            "resolution": export.resolution.summary,
            "vertices": export.vertex_count,
            "export_seconds": round(time.time() - began),
            **measure(vertices, gauge),
        }
        fields[name] = result
        (args.output / "r10-step1.json").write_text(json.dumps(report, indent=1) + "\n")
        print("\n".join(table(name, result)), flush=True)
    done = [f for f in fields.values() if "failure" not in f]
    report["verdict"] = {
        "pass": len(done) == 2 and all(f["pass_holes"] and f["pass_walls"] for f in done),
        "holes_measured_from": PASS_HOLES_FROM,
        "walls_measured_from": PASS_WALLS_FROM,
    }
    (args.output / "r10-step1.json").write_text(json.dumps(report, indent=1) + "\n")
    print("verdict", json.dumps(report["verdict"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
