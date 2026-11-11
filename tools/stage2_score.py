"""Score one turntable acquisition: the cue ball's diameter, or the target's widths.

Why this exists
---------------
Stage 2 of docs/roadmap.md scores five independent acquisitions of the cue ball
and five of the printed target under one frozen recipe. The scorers that the
September results rest on lived in evidence folders and session scratchpads,
and the width scorer took 15 to 21 GB on a 1180-frame cloud (2026-11-09), so
two of them together ran this machine out of memory. This is the same
measurement, kept in the repository, bounded in memory, and run on what the
product produced: the poses ``scanner3d reconstruct --poses-out`` wrote. Each
frame is prepared exactly as reconstruct prepares it (the same point budget,
depth band and deprojection), so the score is of the product's registration and
nothing else.

``ball``
    The method of ``/home/ben/scans/diagnostics/20260916-cueball-fused/`` and
    ``20260924-axis-and-width/ball_joint.py``, unchanged. A single-frame sphere
    fit (:mod:`sphere_reference`) finds the ball; every frame's returns within
    the radius plus :data:`BALL_MARGIN_MM` of it, carried into the world by
    that frame's pose, are fused; a sphere seeded at the known radius is fitted
    to them, then refitted on the returns each seen within
    :data:`RIM_DEGREES` of incidence by the camera that saw them. That second
    fit is the scored diameter. The median of single-frame fits over up to
    :data:`SINGLE_FRAMES` frames is reported beside it: it involves no
    registration, so a gap between the two is the registration's or the
    fusion's. The fit is robust enough to find the ball in a smear from the
    frames near the seed, so the diameter is no registration check (coherence
    is); the share of fused returns the sphere explains, ``inlier_fraction``,
    falls in a smear (1.00 against 0.18 on the synthetic test).
``target``
    ``tools/target_gate.py`` places the CAD on the fused cloud (its coherence
    check runs first and refuses a smear), then the 2026-09-09 mid-height
    scorer reads opposing base planes against the owner's mid-height calipers,
    91.77 and 81.74 mm. Only memory changed: the cloud is fused from every
    ``--stride``-th posed frame and thinned to ``--max-points``.

Every result is scored against the owner's tolerance, 0.2 mm + 0.3% of the
dimension (docs/metric-accuracy.md). ``--no-metric-correction`` deprojects with
the factory record, the control every size result is reported beside until R2
settles the correction. Nothing here writes into the capture or opens a device.

Usage::

    tools/stage2_score.py ball CAPTURE POSES.json OUT.json [--band 60 250]
    tools/stage2_score.py target CAPTURE POSES.json OUT.json [--stride 2]
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Final

import numpy as np

ROOT: Final = Path(__file__).resolve().parents[1]
TOOLS: Final = Path(__file__).resolve().parent


def _src() -> None:
    """Make the package and the sibling tools importable from a checkout."""
    for path in (str(ROOT / "src"), str(TOOLS)):
        if path not in sys.path:
            sys.path.insert(0, path)


#: The cue ball, calipers at several orientations (docs/metric-accuracy.md).
CUE_BALL_MM: Final = 57.265
#: The printed target's base, at mid-height, by the owner's calipers (2026-09-09).
TARGET_CALIPERS_MM: Final = {"X": 91.77, "Y": 81.74}
#: Owner's tolerance (2026-09-16): this much plus :data:`TOLERANCE_FRACTION`.
TOLERANCE_MM: Final = 0.2
TOLERANCE_FRACTION: Final = 0.003
#: Fused returns this far outside the ball's radius are kept for the fit: wide
#: enough for a registration error of a few millimetres, narrow enough to leave
#: the platter out.
BALL_MARGIN_MM: Final = 6.0
#: Returns seen at more than this incidence are rim returns, the first to carry
#: bias; the scored fit leaves them out.
RIM_DEGREES: Final = 60.0
#: Frames tried for the single-frame fits, spread evenly across the capture.
SINGLE_FRAMES: Final = 25
#: Default cap on the fused cloud handed to the width placement. About 2.4 M
#: points took 15 to 21 GB; this keeps one run near 5 GB.
DEFAULT_MAX_POINTS: Final = 600_000
#: Half-width of the band either side of a nominal base face the width scorer
#: selects from, in millimetres (the 2026-09-09 scorer's value).
FACE_WINDOW_MM: Final = 3.0
#: The print record whose per-axis print scale the width scorer reads.
PRINT_RECORD: Final = (
    ROOT / "reference/targets/reconstruction_v1/prints/physical-print-20260831.json"
)


def tolerance(dimension_mm: float) -> float:
    """The owner's limit on the error of a dimension of this size."""
    return TOLERANCE_MM + TOLERANCE_FRACTION * dimension_mm


class ScoreError(Exception):
    """The acquisition cannot be scored; the message says why."""


@dataclass(frozen=True)
class PosedFrame:
    """One registered frame: its file, its position in the capture, its pose."""

    index: int
    path: Path
    rotation: np.ndarray
    translation: np.ndarray

    def to_world(self, points: np.ndarray) -> np.ndarray:
        return np.asarray(points @ self.rotation.T + self.translation)


def read_poses(capture: Path, poses: Path, stride: int = 1) -> list[PosedFrame]:
    """The poses ``reconstruct --poses-out`` wrote, matched to the capture's frames by file.

    The match is by path, not by position, because a reconstruct run with
    ``--stride`` numbers its frames after the stride. A pose naming a file that
    is not in ``capture`` is refused: scoring one capture under another's poses
    would score nothing. A capture scanned in pieces keeps the frames of each
    later piece in a ``segment-NNNN`` folder, and those are its frames too.
    """
    frames = sorted(
        [*capture.glob("frame_*.raw"), *capture.glob("segment-*/frame_*.raw")],
        key=lambda path: path.name,
    )
    where = {path.resolve(): index for index, path in enumerate(frames)}
    entries = json.loads(poses.read_text(encoding="utf-8"))
    if not isinstance(entries, list) or not entries:
        raise ScoreError(f"{poses} holds no poses")
    posed = []
    for entry in entries[:: max(1, stride)]:
        path = Path(entry["path"]).resolve()
        if path not in where:
            raise ScoreError(f"{poses} names {entry['path']}, which is not a frame of {capture}")
        posed.append(
            PosedFrame(
                index=where[path],
                path=path,
                rotation=np.asarray(entry["rotation"], dtype=float),
                translation=np.asarray(entry["translation"], dtype=float),
            )
        )
    return posed


def deprojection(factory: bool) -> tuple[Any, float, str]:
    """Intrinsics, depth scale and a statement, as reconstruct would deproject."""
    _src()
    from scanner3d.metric_correction import calibrated_deprojection

    intrinsics, scale, correction = (
        calibrated_deprojection(None) if factory else calibrated_deprojection()
    )
    statement = (
        "factory intrinsics and depth scale (--no-metric-correction)"
        if correction is None
        else correction.statement()
    )
    return intrinsics, scale, statement


def prepared_points(
    path: Path, band: tuple[float, float], intrinsics: Any, scale: float
) -> np.ndarray:
    """One frame's points, prepared as ``scanner3d reconstruct`` prepares them."""
    _src()
    from scanner3d.preparation import RECONSTRUCT_POINTS, DepthBand, prepare_frame

    cloud = prepare_frame(
        path.read_bytes(),
        target_points=RECONSTRUCT_POINTS,
        depth_band=DepthBand(*band),
        intrinsics=intrinsics,
        depth_scale=scale,
    )
    return np.asarray(cloud.points, dtype=float).reshape(-1, 3)


def _spread(count: int, upto: int) -> list[int]:
    if count <= upto:
        return list(range(count))
    return sorted({round(i * (count - 1) / (upto - 1)) for i in range(upto)})


def incidence_degrees(points: np.ndarray, centre: np.ndarray, cameras: np.ndarray) -> np.ndarray:
    """Angle between each point's sphere normal and its ray back to the camera that saw it."""
    normals = points - centre
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    to_camera = cameras - points
    to_camera /= np.linalg.norm(to_camera, axis=1)[:, None]
    return np.asarray(
        np.degrees(np.arccos(np.clip(np.sum(normals * to_camera, axis=1), -1.0, 1.0)))
    )


def fused_ball(points: np.ndarray, cameras: np.ndarray, radius: float) -> dict[str, float | int]:
    """The September two-step fit on fused ball returns and the camera centre of each."""
    from sphere_reference import fit_sphere

    every = fit_sphere(points, 180.0, radius)
    incidence = incidence_degrees(points, np.asarray(every.centre), cameras)
    facing = incidence <= RIM_DEGREES
    scored = fit_sphere(points[facing], 180.0, radius)
    return {
        "points": len(points),
        # A registration smear does not always move the diameter: the fit is
        # robust, and the frames that sit near the seed still describe the
        # ball. What it does move is how many of the fused returns the sphere
        # explains.
        "inlier_fraction": scored.inliers / max(1, int(facing.sum())),
        "all_incidence_mm": every.diameter,
        "all_incidence_rms_mm": every.rms_mm,
        "within_rim_points": int(facing.sum()),
        "diameter_mm": scored.diameter,
        "rms_mm": scored.rms_mm,
        "inliers": scored.inliers,
        "centre_world_mm": list(scored.centre),
    }


def score_ball(
    capture: Path,
    poses: Path,
    *,
    band: tuple[float, float],
    factory: bool,
    stride: int = 1,
    reference_mm: float = CUE_BALL_MM,
) -> dict[str, Any]:
    """Diameter of the cue ball fused under the saved poses, scored against its calipers."""
    _src()
    from sphere_reference import Options, SphereReferenceError, analyse_frame

    posed = read_poses(capture, poses, stride)
    intrinsics, scale, statement = deprojection(factory)
    options = Options(
        intrinsics=intrinsics,
        depth_scale=scale,
        band_mm=band,
        balls=1,
        ellipsoid=False,
        expected_diameter_mm=reference_mm,
    )
    singles: list[tuple[int, Any]] = []
    for position in _spread(len(posed), SINGLE_FRAMES):
        try:
            fitted, _ = analyse_frame(posed[position].path, options)
        except SphereReferenceError:
            continue
        singles.extend((position, ball) for ball in fitted)
    if not singles:
        raise ScoreError(
            f"no frame of {capture} gave a single-frame fit of a {reference_mm} mm sphere "
            f"in the {band[0]:g}-{band[1]:g} mm band"
        )
    seed_position, seed = min(singles, key=lambda item: item[1].sphere.rms_mm)
    guess = posed[seed_position].to_world(np.asarray([seed.sphere.centre]))[0]
    radius = reference_mm / 2.0
    gathered: list[np.ndarray] = []
    cameras: list[np.ndarray] = []
    for frame in posed:
        world = frame.to_world(prepared_points(frame.path, band, intrinsics, scale))
        near = np.linalg.norm(world - guess, axis=1) <= radius + BALL_MARGIN_MM
        gathered.append(world[near])
        cameras.append(np.repeat(frame.translation[None, :], int(near.sum()), axis=0))
    points = np.concatenate(gathered)
    if len(points) < 200:
        raise ScoreError(
            f"only {len(points)} fused returns lie within {BALL_MARGIN_MM} mm of the ball found "
            f"in frame {posed[seed_position].index}; the poses do not hold it in one place"
        )
    fused = fused_ball(points, np.concatenate(cameras), radius)
    diameters = [ball.sphere.diameter for _, ball in singles]
    limit = tolerance(reference_mm)
    error = float(fused["diameter_mm"]) - reference_mm
    return {
        "kind": "stage2-ball",
        "capture": str(capture),
        "poses": str(poses),
        "frames_scored": len(posed),
        "stride": stride,
        "band_mm": list(band),
        "deprojection": statement,
        "reference_mm": reference_mm,
        "tolerance_mm": limit,
        "seed_frame": posed[seed_position].index,
        "fused": fused,
        "error_mm": error,
        "error_percent": 100.0 * error / reference_mm,
        "in_tolerance": abs(error) <= limit,
        "single_frame": {
            "fits": len(diameters),
            "median_mm": float(np.median(diameters)),
            "spread_mm": float(np.ptp(diameters)),
            "error_mm": float(np.median(diameters)) - reference_mm,
        },
    }


def fuse_for_gate(
    posed: Sequence[PosedFrame],
    *,
    band: tuple[float, float],
    intrinsics: Any,
    scale: float,
    max_points: int,
    seed: int = 0,
) -> np.ndarray:
    """The fused cloud the width placement reads, thinned at random to ``max_points``."""
    cloud = np.concatenate(
        [frame.to_world(prepared_points(frame.path, band, intrinsics, scale)) for frame in posed]
    )
    if len(cloud) > max_points:
        keep = np.sort(np.random.default_rng(seed).choice(len(cloud), max_points, replace=False))
        cloud = cloud[keep]
    return cloud


def rigid_map(reference: np.ndarray, placed: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The rigid transform the placement applied, refusing anything that is not one."""
    ref = np.asarray(reference, dtype=float)
    dst = np.asarray(placed, dtype=float)
    u, _, vt = np.linalg.svd((dst - dst.mean(0)).T @ (ref - ref.mean(0)))
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    rotation = u @ vt
    translation = dst.mean(0) - ref.mean(0) @ rotation.T
    error = float(np.max(np.linalg.norm(ref @ rotation.T + translation - dst, axis=1)))
    if not np.isfinite(error) or error > 1e-7:
        raise ScoreError(f"the placement is not one rigid transform: max error {error}")
    return rotation, translation


def face_plane(
    points: np.ndarray, axis: int, centre: np.ndarray, minimum_points: int = 50
) -> dict[str, Any]:
    """Fit the measured coordinate of one face against its two tangent coordinates.

    The 2026-09-09 scorer, unchanged: normal and offset free, a fixed three-MAD
    trim, no print value used in the fit.
    """
    if len(points) < minimum_points:
        return {"status": "insufficient_points", "selected_points": len(points)}
    tangent = [i for i in range(3) if i != axis]
    design = np.column_stack((np.ones(len(points)), points[:, tangent] - centre[tangent]))
    retained = np.ones(len(points), dtype=bool)
    for _ in range(5):
        coefficients, _, rank, _ = np.linalg.lstsq(
            design[retained], points[retained, axis], rcond=None
        )
        if rank != 3:
            return {"status": "rank_deficient", "selected_points": len(points)}
        residual = points[:, axis] - design @ coefficients
        median = np.median(residual[retained])
        mad = np.median(np.abs(residual[retained] - median))
        selected = np.abs(residual - median) <= max(0.02, 3.0 * 1.4826 * mad)
        if selected.sum() < minimum_points:
            return {"status": "insufficient_inliers", "selected_points": len(points)}
        if np.array_equal(selected, retained):
            break
        retained = selected
    coefficients, _, _, _ = np.linalg.lstsq(design[retained], points[retained, axis], rcond=None)
    residual = points[retained, axis] - design[retained] @ coefficients
    normal_length = float(np.sqrt(1 + np.sum(coefficients[1:] ** 2)))
    return {
        "status": "fitted",
        "selected_points": len(points),
        "inliers": int(retained.sum()),
        "coordinate_at_centre_mm": float(coefficients[0]),
        "tangent_axes": tangent,
        "tangent_slopes": coefficients[1:].tolist(),
        "normal_rms_mm": float(np.sqrt(np.mean(residual**2)) / normal_length),
        "tangent_span_mm": np.ptp(points[retained][:, tangent], axis=0).tolist(),
    }


def base_width(
    points: np.ndarray, axis: int, measured: float, scales: Sequence[float]
) -> dict[str, Any]:
    """Opposite base faces at a common mid-height, in CAD coordinates (2026-09-09 scorer)."""
    scale = np.asarray(scales, dtype=float)
    centre = np.array([0.0, 0.0, 3.0 * scale[2]])
    transverse = 1 - axis
    span = (38.0 if transverse == 1 else 43.0) * scale[transverse]
    common = (
        (np.abs(points[:, transverse]) <= span)
        & (points[:, 2] >= 1.25 * scale[2])
        & (points[:, 2] <= 4.75 * scale[2])
    )
    faces = []
    for sign in (-1, 1):
        selection = common & (np.abs(points[:, axis] - sign * measured / 2) <= FACE_WINDOW_MM)
        face = face_plane(points[selection], axis, centre)
        if face["status"] == "fitted":
            spans = dict(zip(face["tangent_axes"], face["tangent_span_mm"], strict=True))
            # Broad support, not a small patch extrapolated over a whole face.
            if spans[transverse] < span or spans[2] < 1.0 * scale[2]:
                face["status"] = "insufficient_spatial_support"
        faces.append(face)
    result: dict[str, Any] = {
        "axis": "XY"[axis],
        "calipers_mm": measured,
        "tolerance_mm": tolerance(measured),
        "faces_negative_positive": faces,
        "status": "not_measurable",
    }
    if all(face["status"] == "fitted" for face in faces):
        width = faces[1]["coordinate_at_centre_mm"] - faces[0]["coordinate_at_centre_mm"]
        result.update(
            status="measured",
            scan_mm=float(width),
            error_mm=float(width - measured),
            in_tolerance=abs(width - measured) <= tolerance(measured),
        )
    return result


def score_target(
    capture: Path,
    poses: Path,
    work: Path,
    *,
    band: tuple[float, float],
    factory: bool,
    stride: int = 2,
    max_points: int = DEFAULT_MAX_POINTS,
    seed: int = 5,
) -> dict[str, Any]:
    """Widths of the printed target fused under the saved poses, through the target gate."""
    _src()
    import target_gate

    posed = read_poses(capture, poses, stride)
    intrinsics, scale, statement = deprojection(factory)
    work.mkdir(parents=True, exist_ok=True)
    cache = work / "fused.npy"
    np.save(
        cache,
        fuse_for_gate(posed, band=band, intrinsics=intrinsics, scale=scale, max_points=max_points),
    )
    cache.with_name(cache.name + ".poses.json").write_text(
        json.dumps(
            [
                {
                    "frame": frame.index,
                    "rotation": frame.rotation.tolist(),
                    "translation": frame.translation.tolist(),
                }
                for frame in posed
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    placement: dict[str, np.ndarray] = {}
    original_place = target_gate.place

    def keep_placement(cad: np.ndarray, scan: np.ndarray, *args: Any, **kwargs: Any) -> Any:
        placed, log = original_place(cad, scan, *args, **kwargs)
        rotation, translation = rigid_map(cad, placed)
        placement["scan_cad"] = (scan - translation) @ rotation
        placement["rotation"] = rotation
        placement["translation"] = translation
        return placed, log

    gate_args = [str(capture), "--depth-band", f"{band[0]:g}", f"{band[1]:g}"]
    gate_args += ["--seed", str(seed), "--cache", str(cache), "--json"]
    if factory:
        gate_args.append("--no-metric-correction")
    stdout, stderr = io.StringIO(), io.StringIO()
    target_gate.place = keep_placement
    try:
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            status = target_gate.main(gate_args)
    finally:
        target_gate.place = original_place
    (work / "gate.log").write_text(stderr.getvalue(), encoding="utf-8")
    try:
        gate = json.loads(stdout.getvalue())
    except json.JSONDecodeError:
        gate = {"unparsed_stdout": stdout.getvalue()[-4000:]}
    result: dict[str, Any] = {
        "kind": "stage2-target",
        "capture": str(capture),
        "poses": str(poses),
        "frames_scored": len(posed),
        "stride": stride,
        "fused_points": int(np.load(cache, mmap_mode="r").shape[0]),
        "max_points": max_points,
        "band_mm": list(band),
        "deprojection": statement,
        "gate_returncode": status,
        "gate": {
            key: gate[key] for key in ("accuracy", "coherence", "orthogonality") if key in gate
        },
    }
    if "scan_cad" not in placement:
        result["widths"] = []
        result["in_tolerance"] = False
        result["refused"] = "the gate placed nothing; see gate.log"
        return result
    record = json.loads(PRINT_RECORD.read_text(encoding="utf-8"))
    scales = [record["dense_reference_adjustment"]["scale_" + a] for a in "xyz"]
    widths = [
        base_width(placement["scan_cad"], axis, TARGET_CALIPERS_MM[name], scales)
        for axis, name in enumerate("XY")
    ]
    result["widths"] = widths
    result["in_tolerance"] = all(width.get("in_tolerance") is True for width in widths)
    result["placement"] = {
        "rotation": placement["rotation"].tolist(),
        "translation": placement["translation"].tolist(),
    }
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("ball", "target"):
        command = commands.add_parser(name)
        command.add_argument("capture", type=Path)
        command.add_argument("poses", type=Path, help="the JSON reconstruct --poses-out wrote")
        command.add_argument("out", type=Path, help="report to write")
        command.add_argument(
            "--band", type=float, nargs=2, default=(60.0, 250.0), metavar=("NEAR", "FAR")
        )
        command.add_argument("--no-metric-correction", action="store_true")
        command.add_argument("--stride", type=int, default=1 if name == "ball" else 2)
        if name == "target":
            command.add_argument("--max-points", type=int, default=DEFAULT_MAX_POINTS)
            command.add_argument("--seed", type=int, default=5)
    args = parser.parse_args(argv)
    band = (float(args.band[0]), float(args.band[1]))
    try:
        if args.command == "ball":
            report = score_ball(
                args.capture,
                args.poses,
                band=band,
                factory=args.no_metric_correction,
                stride=args.stride,
            )
        else:
            report = score_target(
                args.capture,
                args.poses,
                args.out.with_suffix(".work"),
                band=band,
                factory=args.no_metric_correction,
                stride=args.stride,
                max_points=args.max_points,
                seed=args.seed,
            )
    except ScoreError as error:
        print(f"not scored: {error}", file=sys.stderr)
        return 2
    args.out.write_text(json.dumps(report, indent=1, default=float) + "\n", encoding="utf-8")
    if report["kind"] == "stage2-ball":
        print(
            f"ball {report['fused']['diameter_mm']:.3f} mm, error {report['error_mm']:+.3f} "
            f"against {report['tolerance_mm']:.3f}: "
            + ("in tolerance" if report["in_tolerance"] else "OUT of tolerance")
        )
    else:
        for width in report["widths"]:
            if width["status"] == "measured":
                print(
                    f"{width['axis']} {width['scan_mm']:.3f} mm, error {width['error_mm']:+.3f} "
                    f"against {width['tolerance_mm']:.3f}"
                )
            else:
                print(f"{width['axis']} not measurable")
        print("in tolerance" if report["in_tolerance"] else "NOT in tolerance")
    return 0 if report["in_tolerance"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
