"""Render synthetic depth frames of a triangle mesh, and say which points a view sees.

:mod:`scanner3d.simulate` renders analytic shapes one ray at a time in plain
Python, which is exact and slow; a printed part of thirty thousand triangles
would take hours a frame that way. This module rasterises a mesh with numpy
instead: every triangle is projected through the same pinhole the production
deprojection inverts (``x = (u - cx) * z / fx``), and the depth at each pixel is
interpolated as ``1 / z``, which is linear in the image for a planar triangle,
so a pixel's depth is the exact depth of the plane along that pixel's ray, not
an approximation of it. The nearest triangle wins (a z-buffer).

Two products:

- :func:`render_mesh`, a real 512000-byte ``Y16`` frame like
  :func:`scanner3d.simulate.render`, for tests and simulations that need frames
  of a detailed part;
- :func:`observed`, which of a set of surface points with normals a camera at a
  pose actually sees: inside the frame and the depth band, facing the camera,
  at an incidence no steeper than a limit, and not hidden behind other surface.

The same limits as :mod:`scanner3d.simulate` apply: no speckle, no multipath, and
no shadowing between the projector and the camera, so what this calls observed
is an UPPER bound on what the device returns.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Final

import numpy as np
import numpy.typing as npt

from scanner3d.geometry import Point, Rigid
from scanner3d.intrinsics import IntrinsicsRecord
from scanner3d.simulate import (
    FACTORY_INTRINSICS,
    MAX_CODE,
    NO_RETURN,
    SceneUnusable,
    ShapeUnusable,
    SyntheticFrame,
)
from scanner3d.v4l2_capture import FRAME_HEIGHT, FRAME_WIDTH

FloatArray = npt.NDArray[np.float64]

#: A triangle with any corner nearer the camera than this, or behind it, is
#: dropped whole rather than clipped. A scanner frame never holds surface this
#: close, so nothing is lost of a mesh in small triangles; a triangle large
#: enough to reach behind the camera while part of it is in view vanishes from
#: the frame entirely, so a table, a bench or a wall has to be built in cells
#: (a two-triangle table top went missing from half a simulated scan this way;
#: tools/stage4_part_check.py, slab).
NEAR_PLANE: Final = 1.0

#: The STL header and record layout, from the format's own definition.
STL_HEADER_BYTES: Final = 80
STL_RECORD: Final = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])


@dataclass(frozen=True, slots=True, eq=False)
class TriangleMesh:
    """Vertices ``(n, 3)`` and faces ``(m, 3)``, in one frame and one unit."""

    vertices: FloatArray
    faces: npt.NDArray[np.int64]

    def __post_init__(self) -> None:
        if self.vertices.ndim != 2 or self.vertices.shape[1] != 3 or not len(self.vertices):
            raise ShapeUnusable(f"mesh vertices must be (n, 3), got {self.vertices.shape}")
        if self.faces.ndim != 2 or self.faces.shape[1] != 3 or not len(self.faces):
            raise ShapeUnusable(f"mesh faces must be (m, 3), got {self.faces.shape}")
        if not np.isfinite(self.vertices).all():
            raise ShapeUnusable("mesh vertices must be finite")
        if self.faces.min() < 0 or self.faces.max() >= len(self.vertices):
            raise ShapeUnusable("a mesh face names a vertex that does not exist")

    @classmethod
    def from_stl(cls, path: Path) -> TriangleMesh:
        """A binary STL, its triangles kept as written (vertices not merged)."""
        data = path.read_bytes()
        if len(data) < STL_HEADER_BYTES + 4:
            raise ShapeUnusable(f"{path} is too short to be a binary STL")
        (count,) = struct.unpack_from("<I", data, STL_HEADER_BYTES)
        expected = STL_HEADER_BYTES + 4 + count * STL_RECORD.itemsize
        if len(data) != expected:
            raise ShapeUnusable(
                f"{path} declares {count} triangles ({expected} bytes) but holds {len(data)}"
            )
        records = np.frombuffer(data, dtype=STL_RECORD, count=count, offset=STL_HEADER_BYTES + 4)
        vertices = records["vertices"].reshape(-1, 3).astype(np.float64)
        faces = np.arange(len(vertices), dtype=np.int64).reshape(-1, 3)
        return cls(vertices=vertices, faces=faces)

    @property
    def triangles(self) -> FloatArray:
        """``(m, 3, 3)``: each face's three corners."""
        return self.vertices[self.faces]

    @property
    def bounds(self) -> tuple[Point, Point]:
        low = self.vertices.min(axis=0)
        high = self.vertices.max(axis=0)
        return (
            (float(low[0]), float(low[1]), float(low[2])),
            (float(high[0]), float(high[1]), float(high[2])),
        )


def _rigid_arrays(pose: Rigid) -> tuple[FloatArray, FloatArray]:
    return np.array(pose.rotation, dtype=np.float64), np.array(pose.translation, dtype=np.float64)


def _pinhole(intrinsics: IntrinsicsRecord) -> tuple[float, float, float, float]:
    values = intrinsics.values
    fx, fy, cx, cy = values["fx"], values["fy"], values["cx"], values["cy"]
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy)) or fx == 0.0 or fy == 0.0:
        raise SceneUnusable(f"intrinsics cannot carry a projection: fx={fx!r} fy={fy!r}")
    return fx, fy, cx, cy


def depth_image(
    mesh: TriangleMesh,
    camera_from_model: Rigid,
    *,
    intrinsics: IntrinsicsRecord = FACTORY_INTRINSICS,
) -> FloatArray:
    """The depth ``z`` of the nearest surface at every pixel, ``inf`` where none.

    ``camera_from_model`` carries model points into the camera frame (the
    inverse of a capture's camera-to-model pose). Pixel ``(u, v)`` is the ray
    through ``((u - cx) / fx, (v - cy) / fy, 1)``, exactly the ray
    :func:`scanner3d.simulate.render` casts, so the two renderers agree on a
    shape both can draw. A pixel is covered when its centre lies inside the
    projected triangle (edges inclusive).
    """
    fx, fy, cx, cy = _pinhole(intrinsics)
    rotation, translation = _rigid_arrays(camera_from_model)
    corners = mesh.triangles @ rotation.T + translation  # (m, 3, 3) in the camera frame
    z = corners[:, :, 2]
    keep = (z > NEAR_PLANE).all(axis=1)
    corners, z = corners[keep], z[keep]
    u = fx * corners[:, :, 0] / z + cx
    v = fy * corners[:, :, 1] / z + cy
    inverse_z = 1.0 / z

    low_u = np.maximum(np.ceil(u.min(axis=1)), 0).astype(np.int64)
    high_u = np.minimum(np.floor(u.max(axis=1)), FRAME_WIDTH - 1).astype(np.int64)
    low_v = np.maximum(np.ceil(v.min(axis=1)), 0).astype(np.int64)
    high_v = np.minimum(np.floor(v.max(axis=1)), FRAME_HEIGHT - 1).astype(np.int64)
    area = (u[:, 1] - u[:, 0]) * (v[:, 2] - v[:, 0]) - (u[:, 2] - u[:, 0]) * (v[:, 1] - v[:, 0])
    visible = (high_u >= low_u) & (high_v >= low_v) & (np.abs(area) > 1e-12)

    best = np.full(FRAME_HEIGHT * FRAME_WIDTH, -np.inf)  # the largest 1/z is the nearest
    for index in np.flatnonzero(visible):
        us = np.arange(low_u[index], high_u[index] + 1, dtype=np.float64)
        vs = np.arange(low_v[index], high_v[index] + 1, dtype=np.float64)
        grid_u, grid_v = np.meshgrid(us, vs)
        tu, tv, a = u[index], v[index], area[index]
        w0 = ((tu[1] - grid_u) * (tv[2] - grid_v) - (tu[2] - grid_u) * (tv[1] - grid_v)) / a
        w1 = ((tu[2] - grid_u) * (tv[0] - grid_v) - (tu[0] - grid_u) * (tv[2] - grid_v)) / a
        w2 = 1.0 - w0 - w1
        inside = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9)
        if not inside.any():
            continue
        iz = inverse_z[index]
        value = (w0 * iz[0] + w1 * iz[1] + w2 * iz[2])[inside]
        flat = (grid_v[inside].astype(np.int64) * FRAME_WIDTH) + grid_u[inside].astype(np.int64)
        np.maximum.at(best, flat, value)
    with np.errstate(divide="ignore"):
        depth = np.where(best > 0.0, 1.0 / best, np.inf)
    return depth.reshape(FRAME_HEIGHT, FRAME_WIDTH)


def render_mesh(
    mesh: TriangleMesh,
    camera_from_model: Rigid,
    *,
    intrinsics: IntrinsicsRecord = FACTORY_INTRINSICS,
    depth_scale: float = 0.004999999888241291,
    jitter: float = 0.0,
    seed: int = 0,
) -> SyntheticFrame:
    """One real ``Y16`` frame of ``mesh``, encoded as :func:`simulate.render` encodes.

    ``jitter`` adds independent Gaussian noise of that standard deviation to
    every returned depth (seeded by ``seed``), as :func:`simulate.render`'s
    ``jitter`` does; the recorded quantisation error is against the noisy depth.
    """
    if not math.isfinite(depth_scale) or depth_scale <= 0.0:
        raise SceneUnusable(f"depth scale must be positive and finite, got {depth_scale!r}")
    if jitter < 0.0 or not math.isfinite(jitter):
        raise SceneUnusable(f"jitter must be non-negative and finite, got {jitter!r}")
    depth = depth_image(mesh, camera_from_model, intrinsics=intrinsics).ravel()
    hit = np.isfinite(depth)
    if jitter:
        depth[hit] += np.random.default_rng(seed).normal(0.0, jitter, int(hit.sum()))
    codes = np.zeros(depth.shape, dtype=np.int64)
    codes[hit] = np.rint(depth[hit] / depth_scale).astype(np.int64)
    in_range = hit & (codes > NO_RETURN) & (codes <= MAX_CODE)
    beyond = int((hit & ~in_range).sum())
    codes[~in_range] = 0
    error = np.abs(codes[in_range] * depth_scale - depth[in_range])
    return SyntheticFrame(
        raw=codes.astype("<u2").tobytes(),
        intrinsics=intrinsics,
        depth_scale=depth_scale,
        returned=int(in_range.sum()),
        dropped=0,
        beyond_range=beyond,
        max_quantisation_error=float(error.max()) if error.size else 0.0,
        shapes=(
            {
                "kind": "triangle_mesh",
                "triangles": len(mesh.faces),
                "camera_from_model": camera_from_model.as_dict(),
            },
        ),
    )


@dataclass(frozen=True, slots=True)
class Observation:
    """Per point: seen or not, and at what incidence (degrees; NaN when unseen)."""

    seen: npt.NDArray[np.bool_]
    incidence_degrees: FloatArray


def observed(
    mesh: TriangleMesh,
    points: FloatArray,
    normals: FloatArray,
    camera_from_model: Rigid,
    *,
    intrinsics: IntrinsicsRecord = FACTORY_INTRINSICS,
    min_depth: float,
    max_depth: float,
    max_incidence_degrees: float,
    occlusion_tolerance: float = 0.5,
    depth: FloatArray | None = None,
) -> Observation:
    """Which of ``points`` (model frame, with outward ``normals``) this view sees.

    A point is seen when its pixel is inside the frame, its depth is inside
    ``[min_depth, max_depth]``, its normal faces the camera at an incidence no
    steeper than ``max_incidence_degrees``, and the mesh's own depth at that
    pixel is not nearer than the point by more than ``occlusion_tolerance``
    plus the depth change across one pixel at that incidence (a surface seen
    obliquely changes depth within a pixel, and that is not occlusion).
    ``depth`` may pass a :func:`depth_image` already rendered for this view.
    """
    fx, fy, cx, cy = _pinhole(intrinsics)
    rotation, translation = _rigid_arrays(camera_from_model)
    local = points @ rotation.T + translation
    facing = normals @ rotation.T
    z = local[:, 2]
    safe_z = np.where(z > NEAR_PLANE, z, np.nan)
    u = np.rint(fx * local[:, 0] / safe_z + cx)
    v = np.rint(fy * local[:, 1] / safe_z + cy)
    in_frame = (
        (z > NEAR_PLANE)
        & (u >= 0)
        & (u <= FRAME_WIDTH - 1)
        & (v >= 0)
        & (v <= FRAME_HEIGHT - 1)
        & (z >= min_depth)
        & (z <= max_depth)
    )
    to_camera = -local / np.linalg.norm(local, axis=1, keepdims=True)
    cosine = np.einsum("ij,ij->i", facing, to_camera) / np.linalg.norm(facing, axis=1)
    incidence = np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))
    candidate = in_frame & (cosine > 0.0) & (incidence <= max_incidence_degrees)
    if depth is None:
        depth = depth_image(mesh, camera_from_model, intrinsics=intrinsics)
    seen = np.zeros(len(points), dtype=bool)
    rows = np.flatnonzero(candidate)
    if rows.size:
        surface = depth[v[rows].astype(np.int64), u[rows].astype(np.int64)]
        footprint = z[rows] / fx
        slack = occlusion_tolerance + footprint * np.tan(np.radians(incidence[rows]))
        seen[rows] = surface >= z[rows] - slack
    return Observation(seen=seen, incidence_degrees=np.where(seen, incidence, np.nan))


def look_at(
    target: Point,
    *,
    azimuth_degrees: float,
    elevation_degrees: float,
    depth: float,
    intrinsics: IntrinsicsRecord = FACTORY_INTRINSICS,
    up: Point = (0.0, 0.0, 1.0),
) -> Rigid:
    """The camera-from-model pose that puts ``target`` at the IMAGE centre.

    An operator centres the part in the picture, not on the optical axis, and
    this unit's principal point sits far from the image centre (``cx`` about
    42 of 640), so aiming the optical axis at the part would leave it at the
    frame's edge. The camera sits at ``elevation_degrees`` above the plane
    normal to ``up`` and at ``azimuth_degrees`` around it; ``target`` lands on
    the ray through pixel ``(width / 2, height / 2)`` at camera depth
    ``depth``. The image's downward axis points as nearly down ``up`` as the
    view allows.
    """
    fx, fy, cx, cy = _pinhole(intrinsics)
    centre_ray = np.array(
        [(intrinsics.width / 2 - cx) / fx, (intrinsics.height / 2 - cy) / fy, 1.0]
    )
    distance = depth * float(np.linalg.norm(centre_ray))
    centre_ray /= np.linalg.norm(centre_ray)
    azimuth, elevation = math.radians(azimuth_degrees), math.radians(elevation_degrees)
    world_up = np.array(up, dtype=np.float64)
    world_up /= np.linalg.norm(world_up)
    # Any two directions orthogonal to up, for the azimuth.
    helper = np.array([1.0, 0.0, 0.0]) if abs(world_up[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    east = np.cross(helper, world_up)
    east /= np.linalg.norm(east)
    north = np.cross(world_up, east)
    outward = math.cos(elevation) * (math.cos(azimuth) * east + math.sin(azimuth) * north)
    outward += math.sin(elevation) * world_up
    camera = np.array(target, dtype=np.float64) + distance * outward
    forward = -outward
    # A look-at frame whose optical axis is ``forward``: x right, y down.
    right = np.cross(forward, world_up)
    if np.linalg.norm(right) < 1e-9:
        right = east.copy()
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    model_from_axis = np.column_stack([right, down, forward])  # camera axes in the model frame
    # Then turn the camera so the image-centre ray, not the optical axis, meets the target.
    z_axis = np.array([0.0, 0.0, 1.0])
    axis = np.cross(centre_ray, z_axis)
    sine = float(np.linalg.norm(axis))
    cosine = float(np.dot(centre_ray, z_axis))
    if sine < 1e-12:
        to_axis = np.eye(3)
    else:
        k = axis / sine
        skew = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
        to_axis = np.eye(3) + sine * skew + (1.0 - cosine) * (skew @ skew)
    model_from_camera = model_from_axis @ to_axis
    camera_from_model = model_from_camera.T
    translation = -camera_from_model @ camera
    return Rigid.of(
        tuple(tuple(float(x) for x in row) for row in camera_from_model),  # type: ignore[arg-type]
        (float(translation[0]), float(translation[1]), float(translation[2])),
        repair_roundoff=True,
    )
