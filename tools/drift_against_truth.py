"""Measure how far each frame's recorded pose is from where the known shape puts it.

Why this exists
---------------
Stage 3 of docs/roadmap.md judges hand-held registration. Until now a hand-held
pass was judged by whether it survived: the coherence checks say nothing about
a pass that never comes back to a view, and a size read from the fused cloud
says how the whole came out, not where it went wrong. The cue ball and the
printed target are shapes that are known, so every frame can be placed against
the shape on its own, with no help from the frames around it, and the pose the
registration recorded for it compared with that. The difference is drift, in
millimetres, frame by frame.

``target``
    The truth is the CAD mesh of ``reference/targets/reconstruction_v1``,
    sampled every :data:`TRUTH_SPACING_MM` with the print's predeclared axis
    scales. Each frame is deprojected as ``scanner3d reconstruct`` deprojects
    it, thinned to :data:`FRAME_POINTS`, and fitted to the truth point to
    plane at the widths of :data:`WIDTHS_MM`, against truth that faces the
    camera only, leaving out returns within :data:`FLOOR_MARGIN_MM` of the
    base plane (the table the target stands on). The fit starts from the frame
    before it, carried by the recorded motion between the two, so it follows
    the truth however far the recorded poses have wandered; when that fails it
    starts from the CAD placed on the fused cloud (``tools/target_gate.py``).
    A frame whose view does not hold the fit in every direction is counted and
    not scored (:func:`FrameFit.measurable`).
``ball``
    A sphere of the known diameter is fitted to each frame
    (:mod:`sphere_reference`). Its centre, carried through the frame's pose,
    should stay in one place. A sphere says nothing about rotation, so the
    ball reads position only.

The error of a frame is how far its recorded pose puts the centre of the
surface it saw from where the truth puts it, after one rigid alignment of the
whole capture to the truth. Two alignments are reported. **Overall** (least
squares over the measurable frames, refitted without the frames past
:data:`TRIM_MULTIPLE` times the median) says whether the poses agree with each
other. **From the start** (the first :data:`START_FRAMES` measurable frames)
says how far they have wandered since.

``--displace FIRST LAST MM DEGREES`` moves the recorded poses of a stretch of
frames by a known amount before measuring, and the report says what was put in
beside what was read. It exists to check this tool (roadmap, 2026-11-10, lines
(b) and (e)).

Poses are matched to frames by file name, because a poses file written on
another machine names that machine's paths; the report records both paths.
Nothing here writes into the capture or opens a device.

Usage::

    tools/drift_against_truth.py target CAPTURE POSES.json OUT.json [--stride 2]
    tools/drift_against_truth.py ball CAPTURE POSES.json OUT.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Final

import numpy as np
from scipy.spatial import cKDTree

ROOT: Final = Path(__file__).resolve().parents[1]
TOOLS: Final = Path(__file__).resolve().parent
TARGET: Final = ROOT / "reference/targets/reconstruction_v1"

#: Spacing of the samples taken from the CAD mesh. A quarter of a millimetre:
#: fine enough that the nearest sample to a return is on the face the return is
#: on, down to the 1.5 mm rail.
TRUTH_SPACING_MM: Final = 0.25
#: Points of one frame handed to the fit.
FRAME_POINTS: Final = 8000
#: Returns this close to the base plane are the table, not the target.
FLOOR_MARGIN_MM: Final = 1.0
#: Correspondence widths, wide to narrow. The last is the coherence line.
WIDTHS_MM: Final = (6.0, 3.0, 1.5)
#: Steps at each width before moving on.
MAX_STEPS: Final = 20
#: A step smaller than this, in millimetres at the surface, has converged.
CONVERGED_MM: Final = 1e-3
#: Damping of the solve, as a share of a fully held direction: a direction the
#: view does not hold is left where it started rather than thrown about.
DAMPING: Final = 1e-3
#: A frame is placed when this many points match at no more than this rms.
MIN_MATCHED: Final = 300
MAX_RMS_MM: Final = 1.0
#: A placed frame is measurable when its weakest direction is held: the
#: smallest eigenvalue of the normalised normal matrix (1 is every point
#: pushing back, 0 none) and the standard error in that direction.
MIN_EIGENVALUE: Final = 0.02
MAX_WEAKEST_STDERR_MM: Final = 0.15
#: Measurable frames that define the from-the-start alignment.
START_FRAMES: Final = 20
#: The overall alignment is refitted without frames past this many medians.
TRIM_MULTIPLE: Final = 3.0
#: Half-length of the probe cross that ties rotation into the alignments.
PROBE_ARM_MM: Final = 30.0
#: The pivot of ``--displace``'s rotation, ahead of the camera.
DISPLACE_PIVOT_MM: Final = 170.0
#: Cap on the cloud fused for the placement that seeds the first frame.
PLACEMENT_FRAMES: Final = 240
PLACEMENT_POINTS: Final = 400_000


def _src() -> None:
    """Make the package and the sibling tools importable from a checkout."""
    for path in (str(ROOT / "src"), str(TOOLS)):
        if path not in sys.path:
            sys.path.insert(0, path)


class DriftError(Exception):
    """The capture cannot be measured; the message says why."""


# --- poses ---------------------------------------------------------------------


@dataclass(frozen=True)
class Pose:
    """A rigid map, ``x -> rotation @ x + translation``."""

    rotation: np.ndarray
    translation: np.ndarray

    def apply(self, points: np.ndarray) -> np.ndarray:
        return np.asarray(points @ self.rotation.T + self.translation)

    def then(self, outer: Pose) -> Pose:
        """This map followed by ``outer``."""
        return Pose(
            outer.rotation @ self.rotation, outer.rotation @ self.translation + outer.translation
        )

    def inverse(self) -> Pose:
        return Pose(self.rotation.T, -self.rotation.T @ self.translation)

    def angle_degrees(self) -> float:
        cosine = (float(np.trace(self.rotation)) - 1.0) / 2.0
        return math.degrees(math.acos(min(1.0, max(-1.0, cosine))))


@dataclass(frozen=True)
class Recorded:
    """One frame the registration placed: its file, its place in the capture, its pose."""

    index: int
    path: Path
    pose: Pose
    displaced: bool = False


def capture_frames(capture: Path) -> dict[str, tuple[int, Path]]:
    """Every frame of a capture by file name, with its place in the capture.

    A capture scanned in pieces keeps the frames of each later piece in a
    ``segment-NNNN`` folder; the numbering runs on through them, so a name is
    one frame.
    """
    paths = sorted(
        [*capture.glob("frame_*.raw"), *capture.glob("segment-*/frame_*.raw")],
        key=lambda path: path.name,
    )
    if not paths:
        raise DriftError(f"{capture} holds no frame_*.raw")
    frames = {path.name: (index, path) for index, path in enumerate(paths)}
    if len(frames) != len(paths):
        raise DriftError(f"{capture} holds two frames of one name; they cannot be told apart")
    return frames


def read_poses(capture: Path, poses: Path, stride: int = 1) -> list[Recorded]:
    """The poses ``--poses-out`` wrote, matched to the capture's frames by file name."""
    frames = capture_frames(capture)
    entries = json.loads(poses.read_text(encoding="utf-8"))
    if not isinstance(entries, list) or not entries:
        raise DriftError(f"{poses} holds no poses")
    recorded = []
    for entry in entries[:: max(1, stride)]:
        name = Path(entry["path"]).name
        if name not in frames:
            raise DriftError(f"{poses} names {name}, which is not a frame of {capture}")
        index, path = frames[name]
        recorded.append(
            Recorded(
                index=index,
                path=path,
                pose=Pose(
                    np.asarray(entry["rotation"], dtype=float),
                    np.asarray(entry["translation"], dtype=float),
                ),
            )
        )
    return recorded


def rotation_about(axis: np.ndarray, radians: float) -> np.ndarray:
    """Rodrigues: the rotation by ``radians`` about the unit vector ``axis``."""
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    turn = math.sin(radians) * cross + (1.0 - math.cos(radians)) * cross @ cross
    return np.asarray(np.eye(3) + turn)


def displacement(mm: float, degrees: float) -> Pose:
    """The known error ``--displace`` puts in, as a map of camera coordinates.

    A rotation of ``degrees`` about the camera's y through the point
    :data:`DISPLACE_PIVOT_MM` ahead, then ``mm`` along the camera's x.
    """
    rotation = rotation_about(np.array([0.0, 1.0, 0.0]), math.radians(degrees))
    pivot = np.array([0.0, 0.0, DISPLACE_PIVOT_MM])
    return Pose(rotation, pivot - rotation @ pivot + np.array([mm, 0.0, 0.0]))


def displace(recorded: Sequence[Recorded], first: int, last: int, error: Pose) -> list[Recorded]:
    """The same frames, those at positions ``first`` to ``last`` carrying ``error``."""
    return [
        Recorded(frame.index, frame.path, error.then(frame.pose), displaced=True)
        if first <= position <= last
        else frame
        for position, frame in enumerate(recorded)
    ]


def kabsch(source: np.ndarray, target: np.ndarray) -> Pose:
    """The rigid map that carries ``source`` onto ``target`` in least squares."""
    centre_s, centre_t = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((target - centre_t).T @ (source - centre_s))
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    rotation = u @ vt
    return Pose(rotation, centre_t - rotation @ centre_s)


def probes(centre: np.ndarray) -> np.ndarray:
    """The surface centre and three points a short arm from it: position and rotation both."""
    return np.asarray(centre + np.vstack([np.zeros(3), PROBE_ARM_MM * np.eye(3)]))


def percentile(values: np.ndarray, share: float) -> float | None:
    return float(np.percentile(values, share)) if len(values) else None


# --- the target ----------------------------------------------------------------


@dataclass(frozen=True)
class Truth:
    """The known surface: points, their outward unit normals, and a tree over the points."""

    points: np.ndarray
    normals: np.ndarray
    tree: Any

    @classmethod
    def of(cls, points: np.ndarray, normals: np.ndarray) -> Truth:
        return cls(points, normals, cKDTree(points))


def read_stl(path: Path) -> np.ndarray:
    """The triangles of a binary STL, (N, 3, 3)."""
    raw = path.read_bytes()
    count = int(np.frombuffer(raw, dtype="<u4", count=1, offset=80)[0])
    if len(raw) != 84 + 50 * count:
        raise DriftError(f"{path} is not a binary STL of {count} triangles")
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    return np.frombuffer(raw, dtype=record, count=count, offset=84)["vertices"].astype(float)


def sample_mesh(
    triangles: np.ndarray, spacing: float, seed: int = 0
) -> tuple[np.ndarray, np.ndarray]:
    """Points spread evenly by area over the triangles, and the normal of each one's triangle."""
    edge_a = triangles[:, 1] - triangles[:, 0]
    edge_b = triangles[:, 2] - triangles[:, 0]
    cross = np.cross(edge_a, edge_b)
    doubled = np.linalg.norm(cross, axis=1)
    solid = doubled > 1e-12
    triangles, edge_a, edge_b = triangles[solid], edge_a[solid], edge_b[solid]
    normals = cross[solid] / doubled[solid, None]
    rng = np.random.default_rng(seed)
    wanted = 0.5 * doubled[solid] / (spacing * spacing)
    counts = np.floor(wanted + rng.random(len(wanted))).astype(int)
    owner = np.repeat(np.arange(len(triangles)), counts)
    u, v = rng.random(len(owner)), rng.random(len(owner))
    over = u + v > 1.0
    u[over], v[over] = 1.0 - u[over], 1.0 - v[over]
    points = triangles[owner, 0] + u[:, None] * edge_a[owner] + v[:, None] * edge_b[owner]
    return points, normals[owner]


def load_truth(spacing: float = TRUTH_SPACING_MM) -> Truth:
    """The printed target as it was printed: the CAD mesh under the print's axis scales.

    The scales are the ones the print record predeclared and
    ``target_gate.load_reference`` applies to the CAD's points. The underside
    is left out: nothing sees it, and the table lies against it.
    """
    prints = sorted((TARGET / "prints").glob("physical-print-*.json"))
    if not prints:
        raise DriftError("no print record: cannot know this print's shrinkage")
    scale = json.loads(prints[-1].read_text(encoding="utf-8"))["dense_reference_adjustment"]
    triangles = read_stl(TARGET / "reconstruction-target-v1.stl") * np.array(
        [scale["scale_x"], scale["scale_y"], scale["scale_z"]]
    )
    underside = triangles[:, :, 2].max(axis=1) < 1e-6
    points, normals = sample_mesh(triangles[~underside], spacing)
    return Truth.of(points, normals)


@dataclass(frozen=True)
class FrameFit:
    """One frame fitted to the truth on its own."""

    #: Camera coordinates to the truth's.
    pose: Pose
    matched: int
    rms: float
    #: Smallest eigenvalue of the normalised normal matrix, and the standard
    #: error in that direction.
    eigenvalue: float
    stderr: float
    #: Centre of the surface the frame saw, in camera coordinates.
    centre: np.ndarray
    #: The direction that eigenvalue belongs to, in the truth's coordinates:
    #: a turn about the matched centre (times the rms radius), then a shift.
    weakest: np.ndarray | None = None

    @property
    def placed(self) -> bool:
        return self.matched >= MIN_MATCHED and self.rms <= MAX_RMS_MM

    @property
    def measurable(self) -> bool:
        return (
            self.placed
            and self.eigenvalue >= MIN_EIGENVALUE
            and self.stderr <= MAX_WEAKEST_STDERR_MM
        )


@dataclass(frozen=True)
class _Matches:
    rows: np.ndarray
    placed: np.ndarray
    normals: np.ndarray
    residual: np.ndarray


def _match(points: np.ndarray, pose: Pose, truth: Truth, width: float) -> _Matches | None:
    """The frame's returns paired with the truth that faces the camera, outliers trimmed."""
    placed = pose.apply(points)
    rows = np.flatnonzero(placed[:, 2] > FLOOR_MARGIN_MM)
    if len(rows) == 0:
        return None
    distance, index = truth.tree.query(placed[rows], distance_upper_bound=width)
    found = np.isfinite(distance)
    rows, index = rows[found], index[found]
    normals = truth.normals[index]
    facing = np.einsum("ij,ij->i", normals, pose.translation - placed[rows]) > 0.0
    rows, index, normals = rows[facing], index[facing], normals[facing]
    if len(rows) < 6:
        return None
    residual = np.einsum("ij,ij->i", placed[rows] - truth.points[index], normals)
    # About the median, not about zero: a start a few millimetres off has every
    # residual a few millimetres from zero, and those are the ones to solve on.
    middle = float(np.median(residual))
    spread = 1.4826 * float(np.median(np.abs(residual - middle)))
    keep = np.abs(residual - middle) <= 3.0 * max(spread, 0.15)
    if int(keep.sum()) < 6:
        return None
    return _Matches(rows[keep], placed[rows][keep], normals[keep], residual[keep])


def _normal_matrix(matches: _Matches) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Jacobian of the residuals, the normalised normal matrix, the centre and the radius.

    Rotation is taken about the matched points' centre and scaled by their rms
    radius, so every column is in millimetres at the surface and an eigenvalue
    says what share of the points pushes back along its direction.
    """
    centre = matches.placed.mean(0)
    arm = matches.placed - centre
    radius = max(1e-6, float(np.sqrt(np.mean(np.sum(arm * arm, axis=1)))))
    jacobian = np.hstack([np.cross(arm, matches.normals) / radius, matches.normals])
    return jacobian, jacobian.T @ jacobian / len(arm), centre, radius


def fit_frame(points: np.ndarray, start: Pose, truth: Truth) -> FrameFit | None:
    """Fit one frame's returns to the truth from ``start``; None when nothing matches."""
    pose = start
    for width in WIDTHS_MM:
        for _ in range(MAX_STEPS):
            matches = _match(points, pose, truth, width)
            if matches is None:
                return None
            jacobian, hessian, centre, radius = _normal_matrix(matches)
            gradient = -jacobian.T @ matches.residual / len(matches.residual)
            step = np.linalg.solve(hessian + DAMPING * np.eye(6), gradient)
            turn = step[:3] / radius
            angle = float(np.linalg.norm(turn))
            rotation = rotation_about(turn / angle, angle) if angle > 1e-12 else np.eye(3)
            pose = pose.then(Pose(rotation, centre - rotation @ centre + step[3:]))
            if angle * radius < CONVERGED_MM and float(np.linalg.norm(step[3:])) < CONVERGED_MM:
                break
    matches = _match(points, pose, truth, WIDTHS_MM[-1])
    if matches is None:
        return None
    _, hessian, _, _ = _normal_matrix(matches)
    values, directions = np.linalg.eigh(hessian)
    eigenvalue = max(0.0, float(values[0]))
    rms = float(np.sqrt(np.mean(matches.residual**2)))
    count = len(matches.rows)
    return FrameFit(
        pose=pose,
        matched=count,
        rms=rms,
        eigenvalue=eigenvalue,
        stderr=rms / math.sqrt(count * eigenvalue) if eigenvalue > 0.0 else math.inf,
        centre=points[matches.rows].mean(0),
        weakest=directions[:, 0],
    )


def frame_points(
    path: Path, band: tuple[float, float], intrinsics: Any, scale: float, limit: int = FRAME_POINTS
) -> np.ndarray:
    """One frame's in-band returns in camera coordinates, thinned evenly to ``limit``."""
    _src()
    from sphere_reference import deproject, depth_mm, load_codes

    depth = depth_mm(load_codes(path), scale)
    with np.errstate(invalid="ignore"):
        mask = np.isfinite(depth) & (depth > band[0]) & (depth < band[1])
    points = deproject(depth, mask, intrinsics)
    return np.asarray(points[:: max(1, math.ceil(len(points) / limit))])


def fit_frames(
    recorded: Sequence[Recorded],
    clouds: Any,
    truth: Truth,
    placement: Pose | None,
) -> list[tuple[FrameFit | None, str]]:
    """Every frame fitted to the truth, and where each fit started from.

    ``clouds`` gives the points of the frame at a position. ``placement``
    carries the capture's own coordinates to the truth's, roughly; it starts
    the first frame and any frame the frame before it cannot start.
    """
    fits: list[tuple[FrameFit | None, str]] = []
    last: tuple[Recorded, FrameFit] | None = None
    for position, frame in enumerate(recorded):
        points = clouds(position)
        fit, origin = None, "none"
        if last is not None:
            before, fitted = last
            # The recorded motion from the last placed frame to this one,
            # applied to where the truth put that frame.
            fit = fit_frame(points, frame.pose.then(before.pose.inverse()).then(fitted.pose), truth)
            origin = "frame before"
        if (fit is None or not fit.placed) and placement is not None:
            again = fit_frame(points, frame.pose.then(placement), truth)
            if again is not None and (fit is None or again.placed or again.matched > fit.matched):
                fit, origin = again, "placement"
        if fit is not None and fit.placed:
            last = (frame, fit)
        fits.append((fit, origin if fit is not None else "none"))
    return fits


def _summary(errors: np.ndarray, turns: np.ndarray | None, frames: np.ndarray) -> dict[str, Any]:
    if len(errors) == 0:
        return {"frames": 0}
    worst = int(np.argmax(errors))
    summary: dict[str, Any] = {
        "frames": len(errors),
        "median_mm": float(np.median(errors)),
        "p95_mm": percentile(errors, 95.0),
        "max_mm": float(errors[worst]),
        "worst_frame": int(frames[worst]),
    }
    if turns is not None:
        summary["rotation_median_degrees"] = float(np.median(turns))
        summary["rotation_p95_degrees"] = percentile(turns, 95.0)
    return summary


def longest_unread(read: Sequence[bool], frames: Sequence[int]) -> dict[str, Any]:
    """The longest run of frames the tool did not read: unread, never sound."""
    best: tuple[int, int] | None = None
    start: int | None = None
    for position, was_read in enumerate([*read, True]):
        if not was_read and start is None:
            start = position
        elif was_read and start is not None:
            if best is None or position - start > best[1] - best[0] + 1:
                best = (start, position - 1)
            start = None
    if best is None:
        return {"frames": 0}
    return {
        "frames": best[1] - best[0] + 1,
        "first_frame": int(frames[best[0]]),
        "last_frame": int(frames[best[1]]),
    }


def _against(
    recorded: Sequence[Recorded],
    fits: Sequence[tuple[FrameFit | None, str]],
    positions: Sequence[int],
    alignment: Pose,
) -> tuple[np.ndarray, np.ndarray]:
    """Error and rotation of the frames at ``positions`` under ``alignment``."""
    errors, turns = [], []
    for position in positions:
        fit = fits[position][0]
        if fit is None:
            raise DriftError(f"position {position} has no fit")
        pose = recorded[position].pose.then(alignment)
        centre = fit.centre[None, :]
        errors.append(float(np.linalg.norm(pose.apply(centre) - fit.pose.apply(centre))))
        turns.append(pose.then(fit.pose.inverse()).angle_degrees())
    return np.array(errors), np.array(turns)


def measure_poses(
    recorded: Sequence[Recorded], fits: Sequence[tuple[FrameFit | None, str]]
) -> dict[str, Any]:
    """The recorded poses against the fitted ones, under the two alignments.

    A placed frame the conditioning gate leaves out is read under the overall
    alignment too, beside the others (``left_out_error_mm``): it takes no part
    in either alignment or in any score, and is there so that the gate itself
    can be checked.
    """
    rows: list[dict[str, Any]] = []
    usable: list[int] = []
    for position, (frame, (fit, origin)) in enumerate(zip(recorded, fits, strict=True)):
        row: dict[str, Any] = {
            "frame": frame.index,
            "name": frame.path.name,
            "started_from": origin,
            "placed": bool(fit is not None and fit.placed),
            "measurable": bool(fit is not None and fit.measurable),
        }
        if fit is not None:
            row.update(
                matched=fit.matched,
                rms_mm=fit.rms,
                eigenvalue=fit.eigenvalue,
                weakest_stderr_mm=fit.stderr if math.isfinite(fit.stderr) else None,
            )
            if fit.weakest is not None:
                row["weakest_direction"] = [float(value) for value in fit.weakest]
            if fit.measurable:
                usable.append(position)
        if frame.displaced:
            row["displaced"] = True
        rows.append(row)
    report: dict[str, Any] = {
        "frames": len(recorded),
        "placed": sum(row["placed"] for row in rows),
        "measurable": len(usable),
        "measurable_share": len(usable) / max(1, len(recorded)),
        "longest_unread": longest_unread(
            [row["measurable"] for row in rows], [frame.index for frame in recorded]
        ),
        "frame_rows": rows,
    }
    if len(usable) < 3:
        report["unmeasured"] = f"only {len(usable)} measurable frame(s)"
        return report

    kept = [fits[position][0] for position in usable]
    centres = np.array([fit.centre for fit in kept if fit is not None])
    in_model = np.array(
        [recorded[p].pose.apply(probes(c)) for p, c in zip(usable, centres, strict=True)]
    )
    in_truth = np.array(
        [fit.pose.apply(probes(c)) for fit, c in zip(kept, centres, strict=True) if fit is not None]
    )
    frames = np.array([recorded[p].index for p in usable])

    def read(alignment: Pose) -> tuple[np.ndarray, np.ndarray]:
        return _against(recorded, fits, usable, alignment)

    agreeing = np.ones(len(usable), dtype=bool)
    overall = kabsch(in_model.reshape(-1, 3), in_truth.reshape(-1, 3))
    for _ in range(10):
        errors, _ = read(overall)
        refreshed = errors <= max(TRIM_MULTIPLE * float(np.median(errors[agreeing])), 0.05)
        if int(refreshed.sum()) < 3 or np.array_equal(refreshed, agreeing):
            break
        agreeing = refreshed
        overall = kabsch(in_model[agreeing].reshape(-1, 3), in_truth[agreeing].reshape(-1, 3))
    first = slice(0, min(START_FRAMES, len(usable)))
    start = kabsch(in_model[first].reshape(-1, 3), in_truth[first].reshape(-1, 3))

    errors, turns = read(overall)
    from_start, turns_from_start = read(start)
    for at, position in enumerate(usable):
        rows[position].update(
            error_mm=float(errors[at]),
            rotation_degrees=float(turns[at]),
            from_start_mm=float(from_start[at]),
            from_start_rotation_degrees=float(turns_from_start[at]),
        )
    report["overall"] = {
        **_summary(errors, turns, frames),
        "alignment_frames": int(agreeing.sum()),
    }
    report["from_start"] = _summary(from_start, turns_from_start, frames)

    moved = np.array([recorded[p].displaced for p in usable])
    if moved.any():
        report["displaced"] = _summary(errors[moved], turns[moved], frames[moved])
        report["not_displaced"] = _summary(errors[~moved], turns[~moved], frames[~moved])

    beside = [
        position
        for position, (fit, _) in enumerate(fits)
        if fit is not None and fit.placed and not fit.measurable
    ]
    if beside:
        errors, turns = _against(recorded, fits, beside, overall)
        for at, position in enumerate(beside):
            rows[position].update(
                left_out_error_mm=float(errors[at]), left_out_rotation_degrees=float(turns[at])
            )
        still = np.array([not recorded[p].displaced for p in beside])
        report["left_out"] = _summary(
            errors[still], turns[still], np.array([recorded[p].index for p in beside])[still]
        )
    return report


def place_capture(
    recorded: Sequence[Recorded],
    *,
    band: tuple[float, float],
    intrinsics: Any,
    scale: float,
    seed: int = 5,
) -> tuple[Pose, list[str]]:
    """The capture's own coordinates to the truth's, roughly: the CAD placed on the fused cloud."""
    _src()
    import target_gate
    from stage2_score import prepared_points, rigid_map

    from scanner3d.geometry import Rigid

    step = max(1, math.ceil(len(recorded) / PLACEMENT_FRAMES))
    chosen = list(recorded[::step])
    cloud = np.concatenate(
        [frame.pose.apply(prepared_points(frame.path, band, intrinsics, scale)) for frame in chosen]
    )
    if len(cloud) > PLACEMENT_POINTS:
        keep = np.random.default_rng(0).choice(len(cloud), PLACEMENT_POINTS, replace=False)
        cloud = cloud[np.sort(keep)]
    cad = target_gate.load_reference()[0]
    rigids = [
        Rigid.of(
            tuple(tuple(float(v) for v in row) for row in frame.pose.rotation),
            tuple(float(v) for v in frame.pose.translation),
            repair_roundoff=True,
        )
        for frame in chosen
    ]
    placed, log = target_gate.place(cad, cloud, seed=seed, poses=rigids)
    rotation, translation = rigid_map(cad, placed)
    return Pose(rotation, translation).inverse(), log


def measure_target(
    capture: Path,
    poses: Path,
    *,
    band: tuple[float, float],
    factory: bool,
    stride: int = 1,
    displaced: tuple[int, int, float, float] | None = None,
) -> dict[str, Any]:
    """Drift of the recorded poses of a capture of the printed target."""
    _src()
    from stage2_score import deprojection

    recorded = read_poses(capture, poses, stride)
    intrinsics, scale, statement = deprojection(factory)
    truth = load_truth()
    placement, log = place_capture(recorded, band=band, intrinsics=intrinsics, scale=scale)
    put_in = None
    if displaced is not None:
        put_in = displacement(displaced[2], displaced[3])
        recorded = displace(recorded, displaced[0], displaced[1], put_in)
    fits = fit_frames(
        recorded,
        lambda position: frame_points(recorded[position].path, band, intrinsics, scale),
        truth,
        placement,
    )
    report = measure_poses(recorded, fits)
    if put_in is not None:
        moved = []
        for frame, (fit, _), row in zip(recorded, fits, report["frame_rows"], strict=True):
            if frame.displaced and fit is not None:
                row["put_in_mm"] = float(np.linalg.norm(put_in.apply(fit.centre) - fit.centre))
                if fit.measurable:
                    moved.append(row["put_in_mm"])
        report.setdefault("displaced", {})["put_in_median_mm"] = (
            float(np.median(moved)) if moved else None
        )
        report["displaced"]["put_in_rotation_degrees"] = put_in.angle_degrees()
    return {
        "kind": "drift-target",
        "capture": str(capture),
        "poses": str(poses),
        "stride": stride,
        "band_mm": list(band),
        "deprojection": statement,
        "truth": {
            "source": "reference/targets/reconstruction_v1 CAD mesh, print axis scales",
            "points": len(truth.points),
            "spacing_mm": TRUTH_SPACING_MM,
        },
        "displace": None if displaced is None else list(displaced),
        "placement": log,
        **report,
    }


# --- the ball ------------------------------------------------------------------


def measure_centres(
    recorded: Sequence[Recorded], centres: Sequence[np.ndarray | None]
) -> dict[str, Any]:
    """How far each frame's pose puts the ball's centre from where the others put it."""
    rows: list[dict[str, Any]] = []
    usable = [position for position, centre in enumerate(centres) if centre is not None]
    for frame, centre in zip(recorded, centres, strict=True):
        row: dict[str, Any] = {
            "frame": frame.index,
            "name": frame.path.name,
            "measurable": centre is not None,
        }
        if frame.displaced:
            row["displaced"] = True
        rows.append(row)
    report: dict[str, Any] = {
        "frames": len(recorded),
        "measurable": len(usable),
        "measurable_share": len(usable) / max(1, len(recorded)),
        "longest_unread": longest_unread(
            [row["measurable"] for row in rows], [frame.index for frame in recorded]
        ),
        "frame_rows": rows,
    }
    if len(usable) < 3:
        report["unmeasured"] = f"only {len(usable)} frame(s) gave a sphere"
        return report
    world = np.array(
        [
            recorded[position].pose.apply(np.asarray(centres[position])[None, :])[0]
            for position in usable
        ]
    )
    frames = np.array([recorded[position].index for position in usable])
    middle = np.median(world, axis=0)
    beginning = np.median(world[:START_FRAMES], axis=0)
    errors = np.linalg.norm(world - middle, axis=1)
    from_start = np.linalg.norm(world - beginning, axis=1)
    for at, position in enumerate(usable):
        rows[position].update(error_mm=float(errors[at]), from_start_mm=float(from_start[at]))
    report["centre_mm"] = [float(v) for v in middle]
    report["overall"] = _summary(errors, None, frames)
    report["from_start"] = _summary(from_start, None, frames)
    moved = np.array([recorded[position].displaced for position in usable])
    if moved.any():
        report["displaced"] = _summary(errors[moved], None, frames[moved])
        report["not_displaced"] = _summary(errors[~moved], None, frames[~moved])
    return report


def measure_ball(
    capture: Path,
    poses: Path,
    *,
    band: tuple[float, float],
    factory: bool,
    stride: int = 1,
    displaced: tuple[int, int, float, float] | None = None,
) -> dict[str, Any]:
    """Wander of the cue ball's centre under the recorded poses."""
    _src()
    from sphere_reference import Options, SphereReferenceError, analyse_frame
    from stage2_score import CUE_BALL_MM, deprojection

    recorded = read_poses(capture, poses, stride)
    intrinsics, scale, statement = deprojection(factory)
    put_in = None
    if displaced is not None:
        put_in = displacement(displaced[2], displaced[3])
        recorded = displace(recorded, displaced[0], displaced[1], put_in)
    options = Options(
        intrinsics=intrinsics,
        depth_scale=scale,
        band_mm=band,
        balls=1,
        ellipsoid=False,
        expected_diameter_mm=CUE_BALL_MM,
    )
    centres: list[np.ndarray | None] = []
    for frame in recorded:
        try:
            fitted, _ = analyse_frame(frame.path, options)
        except SphereReferenceError:
            centres.append(None)
            continue
        centres.append(np.asarray(fitted[0].sphere.centre, dtype=float))
    report = measure_centres(recorded, centres)
    if put_in is not None:
        moved = [
            float(np.linalg.norm(put_in.apply(centre) - centre))
            for frame, centre in zip(recorded, centres, strict=True)
            if frame.displaced and centre is not None
        ]
        report.setdefault("displaced", {})["put_in_median_mm"] = (
            float(np.median(moved)) if moved else None
        )
    return {
        "kind": "drift-ball",
        "capture": str(capture),
        "poses": str(poses),
        "stride": stride,
        "band_mm": list(band),
        "deprojection": statement,
        "truth": {"source": "a sphere of the cue ball's diameter", "diameter_mm": CUE_BALL_MM},
        "displace": None if displaced is None else list(displaced),
        **report,
    }


# --- command line ----------------------------------------------------------------


def _line(label: str, summary: dict[str, Any]) -> str:
    if not summary.get("frames"):
        return f"{label}: no frames"
    text = (
        f"{label}: median {summary['median_mm']:.2f} mm, 95th percentile "
        f"{summary['p95_mm']:.2f}, worst {summary['max_mm']:.2f} at frame {summary['worst_frame']}"
    )
    if "rotation_median_degrees" in summary:
        text += f"; rotation median {summary['rotation_median_degrees']:.2f} degrees"
    return text


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("ball", "target"):
        command = commands.add_parser(name)
        command.add_argument("capture", type=Path)
        command.add_argument("poses", type=Path, help="the JSON --poses-out wrote")
        command.add_argument("out", type=Path, help="report to write")
        command.add_argument(
            "--band", type=float, nargs=2, default=(60.0, 250.0), metavar=("NEAR", "FAR")
        )
        command.add_argument("--no-metric-correction", action="store_true")
        command.add_argument("--stride", type=int, default=1)
        command.add_argument(
            "--displace",
            type=float,
            nargs=4,
            metavar=("FIRST", "LAST", "MM", "DEGREES"),
            help="check the tool: move these positions' poses by a known amount first",
        )
    args = parser.parse_args(argv)
    band = (float(args.band[0]), float(args.band[1]))
    displaced = (
        None
        if args.displace is None
        else (int(args.displace[0]), int(args.displace[1]), args.displace[2], args.displace[3])
    )
    measure = measure_ball if args.command == "ball" else measure_target
    try:
        report = measure(
            args.capture,
            args.poses,
            band=band,
            factory=args.no_metric_correction,
            stride=args.stride,
            displaced=displaced,
        )
    except DriftError as error:
        print(f"not measured: {error}", file=sys.stderr)
        return 2
    args.out.write_text(json.dumps(report, indent=1, default=float) + "\n", encoding="utf-8")
    print(
        f"{report['measurable']} of {report['frames']} frames measurable "
        f"({100 * report['measurable_share']:.0f}%)"
    )
    unread = report["longest_unread"]
    if unread["frames"]:
        print(
            f"longest stretch not read: {unread['frames']} frames "
            f"({unread['first_frame']} to {unread['last_frame']})"
        )
    if "unmeasured" in report:
        print(f"not measured: {report['unmeasured']}")
        return 2
    print(_line("overall", report["overall"]))
    print(_line("from the start", report["from_start"]))
    if report.get("left_out", {}).get("frames"):
        print(_line("left out by the gate, beside and unscored", report["left_out"]))
    if "displaced" in report and report["displaced"].get("frames"):
        print(_line("displaced frames", report["displaced"]))
        print(f"put in: {report['displaced']['put_in_median_mm']:.2f} mm at the median")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
