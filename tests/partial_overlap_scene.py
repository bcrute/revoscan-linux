"""Synthetic hand-held scans of box-built objects, with known truth, in numpy.

What the partial-overlap relocalization is tested against: an object scanned
from one side along a hand-held-like arc, turned about its vertical axis, and
viewed again from a side the first scan never saw - with exactly known camera
and object poses, so the bridge a relocalization returns can be compared with
the one that is true.

The renderer is exact ray-box intersection through this unit's factory pinhole
(:data:`scanner3d.simulate.FACTORY_INTRINSICS`), vectorised over a pixel grid,
in the depth parametrisation :mod:`scanner3d.depth_metric` deprojects with, so a
point comes back in the camera frame exactly where the scanner would put it.
Optional depth noise is seeded. The default object is the one the 2026-09-24
platform-width work used: a 92 x 82 x 6 base with three asymmetric blocks where
the printed target's ramp, steps and pocket block stand.

Units are the clouds' own (millimetres, as the preparation produces them).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Final

import numpy as np

from scanner3d.geometry import Point, Rigid, rotation_about_axis
from scanner3d.simulate import FACTORY_INTRINSICS

#: A box as (min corner, max corner) in the object frame, z up from the base.
BoxSpec = tuple[tuple[float, float, float], tuple[float, float, float]]

#: The printed-target stand-in: base plate, tall block, steps block, pocket block.
TARGET: Final[tuple[BoxSpec, ...]] = (
    ((-46.0, -41.0, 0.0), (46.0, 41.0, 6.0)),
    ((-9.0, -33.0, 6.0), (11.0, 33.0, 40.0)),
    ((16.0, 10.0, 6.0), (46.0, 41.0, 26.0)),
    ((-46.0, -41.0, 6.0), (-26.0, -10.0, 22.0)),
)

#: The same base with blocks that no half turn maps onto each other: the tall
#: block is a four-step ramp rising along +y (as the printed target's ramp
#: rises), the steps block keeps its corner, and a post stands off-centre on
#: the base. Scanned from one side and seen again from another, only the
#: surface both views share can place it, which is the case being tested.
ASYMMETRIC: Final[tuple[BoxSpec, ...]] = (
    ((-46.0, -41.0, 0.0), (46.0, 41.0, 6.0)),
    ((-9.0, -33.0, 6.0), (11.0, -16.5, 14.0)),
    ((-9.0, -16.5, 6.0), (11.0, 0.0, 22.0)),
    ((-9.0, 0.0, 6.0), (11.0, 16.5, 30.0)),
    ((-9.0, 16.5, 6.0), (11.0, 33.0, 38.0)),
    ((16.0, 10.0, 6.0), (46.0, 41.0, 16.0)),
    ((31.0, 25.0, 16.0), (46.0, 41.0, 26.0)),
    ((-46.0, -41.0, 6.0), (-26.0, -10.0, 22.0)),
    ((-40.0, 20.0, 6.0), (-32.0, 28.0, 34.0)),
)

#: A taller asymmetric object - posts and blocks of different heights on a
#: thin base - whose sides, not its tops, fill a view. The flat target keeps
#: at least half of any view on its tops, which the first pass saw from
#: everywhere; this is how a view can overlap by less than half and still
#: share walls that pin every direction of a placement.
TOWERS: Final[tuple[BoxSpec, ...]] = (
    ((-45.0, -40.0, 0.0), (45.0, 40.0, 5.0)),
    ((-40.0, -35.0, 5.0), (-22.0, -17.0, 58.0)),
    ((8.0, -32.0, 5.0), (40.0, -16.0, 30.0)),
    ((16.0, 4.0, 5.0), (31.0, 32.0, 46.0)),
    ((-36.0, 10.0, 5.0), (-6.0, 36.0, 21.0)),
    ((-12.0, -8.0, 5.0), (2.0, 4.0, 38.0)),
)

#: A plain box: nothing on it says which way round it is.
PLAIN_BOX: Final[tuple[BoxSpec, ...]] = (((-40.0, -40.0, 0.0), (40.0, 40.0, 30.0)),)

#: A plain slab, for a view that sees nothing but one flat face.
SLAB: Final[tuple[BoxSpec, ...]] = (((-60.0, -50.0, 0.0), (60.0, 50.0, 6.0)),)

WIDTH, HEIGHT = 640, 400


def _intrinsics() -> tuple[float, float, float, float]:
    values = FACTORY_INTRINSICS.values
    return values["fx"], values["fy"], values["cx"], values["cy"]


def _matrix(rigid: Rigid) -> np.ndarray:
    return np.asarray(rigid.rotation, dtype=np.float64)


def _rigid(rotation: np.ndarray, translation: np.ndarray) -> Rigid:
    u, _, vt = np.linalg.svd(rotation)
    fixed = u @ vt
    return Rigid.of(
        tuple(tuple(float(v) for v in row) for row in fixed),  # type: ignore[arg-type]
        (float(translation[0]), float(translation[1]), float(translation[2])),
    )


def camera_looking_at(eye: object, target: object, *, pixel=(330.0, 235.0)) -> Rigid:
    """Camera-to-world pose of a camera at ``eye`` seeing ``target`` at ``pixel``.

    The camera frame is the scanner's: x right, y down the image, z along the
    view. Built so the ray through ``pixel`` (not the principal point, which on
    this unit sits near the left edge) passes through ``target``, with the image
    upright against world z.
    """
    fx, fy, cx, cy = _intrinsics()
    eye_v = np.asarray(eye, dtype=np.float64)
    forward = np.asarray(target, dtype=np.float64) - eye_v
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, (0.0, 0.0, 1.0))
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    look = np.column_stack([right, down, forward])  # camera axes in world, z at target
    ray = np.array([(pixel[0] - cx) / fx, (pixel[1] - cy) / fy, 1.0])
    ray /= np.linalg.norm(ray)
    # The rotation, in camera coordinates, taking the pixel's ray onto +z.
    axis = np.cross(ray, (0.0, 0.0, 1.0))
    sine = np.linalg.norm(axis)
    angle = math.atan2(sine, ray[2])
    if sine > 1e-12:
        axis /= sine
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        align = np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)
    else:
        align = np.eye(3)
    return _rigid(look @ align, eye_v)


def orbit_camera(
    azimuth_deg: float,
    elevation_deg: float,
    distance: float,
    *,
    target: Sequence[float] = (0.0, 0.0, 10.0),
    pixel: tuple[float, float] = (330.0, 235.0),
) -> Rigid:
    """A camera on a sphere round ``target``: azimuth from +x towards +y, elevation up."""
    a, e = math.radians(azimuth_deg), math.radians(elevation_deg)
    t = np.asarray(target, dtype=np.float64)
    eye = t + distance * np.array(
        [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]
    )
    return camera_looking_at(eye, t, pixel=pixel)


def render(
    boxes: Sequence[BoxSpec],
    camera: Rigid,
    *,
    placement: Rigid | None = None,
    stride: int = 4,
    points: int = 900,
    noise: float = 0.0,
    seed: int = 0,
    near: float = 60.0,
    far: float = 300.0,
) -> tuple[Point, ...]:
    """What the scanner at ``camera`` sees of ``boxes`` placed at ``placement``, camera frame.

    ``placement`` carries object coordinates into the world (identity by
    default). Every ``stride``-th pixel is cast, the nearest box face each ray
    meets is kept inside the depth band, depth noise of ``noise`` (standard
    deviation) is added from ``seed``, and the result is thinned by an even
    stride to about ``points`` - the shape of a prepared 900-point frame.
    """
    fx, fy, cx, cy = _intrinsics()
    u, v = np.meshgrid(
        np.arange(0, WIDTH, stride, dtype=np.float64),
        np.arange(0, HEIGHT, stride, dtype=np.float64),
    )
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], axis=-1).reshape(-1, 3)
    place = placement if placement is not None else Rigid.identity()
    object_from_camera = place.inverse().compose(camera)
    rotation = _matrix(object_from_camera)
    origin = np.asarray(object_from_camera.translation, dtype=np.float64)
    directions = rays @ rotation.T
    depth = np.full(len(rays), np.inf)
    for low, high in boxes:
        lo = np.asarray(low, dtype=np.float64)
        hi = np.asarray(high, dtype=np.float64)
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo - origin) / directions
            t2 = (hi - origin) / directions
        t_near = np.nanmax(np.minimum(t1, t2), axis=1)
        t_far = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (t_far >= t_near) & (t_near > 0.0)
        depth = np.where(hit & (t_near < depth), t_near, depth)
    keep = np.isfinite(depth) & (depth >= near) & (depth <= far)
    z = depth[keep]
    if noise > 0.0:
        z = z + np.random.default_rng(seed).normal(0.0, noise, len(z))
    cloud = rays[keep] * z[:, None]
    if len(cloud) > points:
        cloud = cloud[(np.arange(points) * (len(cloud) / points)).astype(np.int64)]
    return tuple((float(p[0]), float(p[1]), float(p[2])) for p in cloud)


def turned(
    degrees: float, *, about: Sequence[float] = (0.0, 0.0, 0.0), shift=(0.0, 0.0, 0.0)
) -> Rigid:
    """The object turned ``degrees`` about the vertical through ``about``, moved by ``shift``."""
    spin = rotation_about_axis((0.0, 0.0, 1.0), math.radians(degrees), through=tuple(about))  # type: ignore[arg-type]
    return Rigid.of(
        spin.rotation,
        (
            spin.translation[0] + shift[0],
            spin.translation[1] + shift[1],
            spin.translation[2] + shift[2],
        ),
    )


@dataclass(frozen=True)
class Sweep:
    """Frames of one pass and the truth they were rendered from."""

    clouds: tuple[tuple[Point, ...], ...]
    #: Camera-to-OBJECT poses: where each camera stood relative to the object.
    cameras: tuple[Rigid, ...]

    def chained(self) -> tuple[Rigid, ...]:
        """The poses a segment chained to itself would carry: first one the identity."""
        anchor = self.cameras[0].inverse()
        return tuple(anchor.compose(camera) for camera in self.cameras)


def hand_held_arc(
    boxes: Sequence[BoxSpec],
    *,
    azimuths: Sequence[float] | np.ndarray,
    elevation: float,
    distance: float = 250.0,
    placement: Rigid | None = None,
    noise: float = 0.3,
    seed: int = 1,
    wobble: float = 3.0,
) -> Sweep:
    """A hand-held pass: cameras along ``azimuths`` with a deterministic wobble.

    The wobble moves each camera's elevation, distance and aim a little, as a
    hand does, from a fixed pattern rather than a random one so every run is
    identical. Poses are returned relative to the OBJECT, which is what a model
    of it is expressed in.
    """
    place = placement if placement is not None else Rigid.identity()
    clouds: list[tuple[Point, ...]] = []
    cameras: list[Rigid] = []
    for index, azimuth in enumerate(azimuths):
        phase = 1.7 * index + seed
        camera_world = orbit_camera(
            azimuth,
            elevation + wobble * math.sin(phase),
            distance + 3.0 * wobble * math.cos(1.3 * phase),
            target=(
                wobble * math.sin(0.7 * phase),
                wobble * math.cos(0.9 * phase),
                10.0 + wobble * math.sin(1.1 * phase),
            ),
        )
        # The target is fixed in the world; the object may have been moved.
        cameras.append(place.inverse().compose(camera_world))
        clouds.append(
            render(boxes, camera_world, placement=place, noise=noise, seed=seed * 1000 + index)
        )
    return Sweep(tuple(clouds), tuple(cameras))


def true_bridge(segment: Sweep) -> Rigid:
    """The bridge a relocalization should find: segment-local into the object frame."""
    return segment.cameras[0]
