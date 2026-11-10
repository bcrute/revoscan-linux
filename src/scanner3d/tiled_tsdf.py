"""One TSDF field cut into blocks, so a large part keeps a fine voxel.

Why this module exists
----------------------
:func:`scanner3d.reconstruction_export.choose_tsdf_resolution` fits the whole
placed extent into one dense field of at most :data:`scanner3d.tsdf.MAX_VOXELS`
cells. For the cue ball that is a 0.3 mm voxel. For a 610 mm chassis it is
1.05 mm, and R5 (docs/roadmap.md, 2026-11-09) measured what that costs: the
mid-height faces of a 6 mm wall read up to 0.33 mm wrong depending only on where
the grid falls, against 0.07 mm at 0.84 mm and less below. Almost all of a dense
field over a large part is air the scanner never measured. This module keeps
the same field on the same lattice but allocates only the blocks that a depth
sample falls near.

How it stays the same field
---------------------------
Every block is an ordinary :class:`scanner3d.tsdf.TsdfVolume`, integrated by
the same code with the same configuration as the dense export, whose bounds put
its voxel centres on one global lattice. A block holds ``BLOCK_VOXELS + 1``
samples a side: its last sample plane is its high neighbour's first, computed
from the same frames in the same order, so marching each block's cubes covers
every cube of the lattice exactly once and the vertices on a shared plane
coincide. They are merged by position, rounded to a millionth of a voxel, to
absorb the last bit of floating-point difference between two blocks' origins.

Which blocks exist is decided from the integrated frames themselves (every
in-band depth sample, deprojected and placed), dilated by the truncation
distance plus a voxel. That is where every zero crossing can lie, since the
field is only ever written within the truncation band of a sample. A block no
sample comes near would hold only "free space" or nothing, and marching it
finds no surface.

What this module does NOT do
----------------------------
It does not choose a voxel size, check readiness or write files: the export
does that. It does not make a pose more accurate; R5's pose budget applies
unchanged. And it does not lift the per-mesh ceilings of
:mod:`scanner3d.tsdf_surface`: the merged mesh is checked against them.
"""

from __future__ import annotations

import dataclasses
import itertools
import math
import multiprocessing
from collections.abc import Iterator, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from typing import Final

import numpy as np

from scanner3d.errors import DoctorStatus, ScannerError
from scanner3d.geometry import Point, Rigid
from scanner3d.intrinsics import IntrinsicsRecord
from scanner3d.mesh import Mesh
from scanner3d.tsdf import (
    DEFAULT_MAX_WEIGHT,
    TsdfConfig,
    TsdfVolume,
    VolumeBounds,
    WeightPolicy,
)
from scanner3d.tsdf_surface import (
    MAX_SURFACE_FACES,
    MAX_SURFACE_VERTICES,
    NoSurfaceFound,
    extract_surface,
)
from scanner3d.v4l2_capture import FRAME_HEIGHT, FRAME_WIDTH

#: Voxels per block side, before the shared sample plane. 64 keeps a block at
#: about 2 MB (65^3 float32 values and weights) and a 0.45 mm block 29 mm wide,
#: a few to a frame's view at the working distance.
BLOCK_VOXELS: Final = 64
#: The most blocks one field may allocate: 4096 blocks are about 9 GB, so the
#: ceiling is memory, stated before anything is allocated.
MAX_BLOCKS: Final = 3000
#: Vertices on a shared plane are merged at this fraction of a voxel.
MERGE_FRACTION: Final = 1e-6
#: The most worker processes: each holds its share of the blocks and a copy
#: of the frame sequence, so this bounds memory, not correctness.
MAX_WORKERS: Final = 32


class TiledTsdfNotAllowed(ScannerError):
    """A tiled field was asked for that this module refuses to build."""

    status = DoctorStatus.UNSUPPORTED_MODE


@dataclass(frozen=True, slots=True)
class TiledSurface:
    """The merged mesh and how it was built."""

    mesh: Mesh
    voxel_size: float
    blocks: int
    blocks_with_surface: int
    lattice_origin: Point

    def as_dict(self) -> dict[str, object]:
        return {
            "method": "tiled",
            "voxel_size": self.voxel_size,
            "block_voxels": BLOCK_VOXELS,
            "blocks": self.blocks,
            "blocks_with_surface": self.blocks_with_surface,
            "lattice_origin": list(self.lattice_origin),
            "vertices": self.mesh.vertex_count,
            "faces": self.mesh.face_count,
        }


def _samples(
    frame: bytes,
    pose: Rigid,
    *,
    intrinsics: IntrinsicsRecord,
    depth_scale: float,
    min_depth: float,
    max_depth: float,
) -> np.ndarray:
    """Every in-band depth sample of one frame, placed in the model frame."""
    depth = np.frombuffer(frame, dtype="<u2").astype(np.float64) * depth_scale
    keep = (depth >= min_depth) & (depth <= max_depth)
    index = np.flatnonzero(keep)
    v, u = np.divmod(index, FRAME_WIDTH)
    z = depth[index]
    values = intrinsics.values
    x = (u - values["cx"]) * z / values["fx"]
    y = (v - values["cy"]) * z / values["fy"]
    camera = np.column_stack([x, y, z])
    placed: np.ndarray = camera @ np.asarray(pose.rotation).T + np.asarray(pose.translation)
    return placed


def _block_bounds(origin: np.ndarray, block: tuple[int, int, int], voxel: float) -> VolumeBounds:
    """Bounds whose voxel centres lie on the global lattice, with one shared plane.

    The extent is ``BLOCK_VOXELS + 0.5`` voxels so that ``ceil`` in
    :attr:`TsdfConfig.shape` gives exactly ``BLOCK_VOXELS + 1`` samples
    whatever the rounding.
    """
    low = origin + np.asarray(block, dtype=np.float64) * (BLOCK_VOXELS * voxel)
    high = low + (BLOCK_VOXELS + 0.5) * voxel
    return VolumeBounds.of(tuple(low), tuple(high))


def _corners(bounds: VolumeBounds) -> np.ndarray:
    return np.array(
        list(
            itertools.product(
                (bounds.min_x, bounds.max_x),
                (bounds.min_y, bounds.max_y),
                (bounds.min_z, bounds.max_z),
            )
        )
    )


def _could_touch(
    corners: np.ndarray,
    to_camera: Rigid,
    *,
    intrinsics: IntrinsicsRecord,
    min_depth: float,
    max_depth: float,
    reach: float,
) -> bool:
    """False only when this frame can write no voxel of the block.

    The dense field writes free space (+1) into every voxel IN FRONT of an
    accepted sample, however far, so nearness is never a reason to skip; only
    lying wholly behind the farthest acceptable sample by more than the
    truncation, wholly behind the camera, or wholly outside the image is.
    Conservative: a block that straddles the camera plane is always integrated,
    and a block's projection is bounded by its corners' projections only when
    all eight lie in front.
    """
    del min_depth
    camera = corners @ np.asarray(to_camera.rotation).T + np.asarray(to_camera.translation)
    z = camera[:, 2]
    if z.max() <= 0.0 or z.min() > max_depth + reach:
        return False
    if z.min() <= 0.0:
        return True
    values = intrinsics.values
    u = values["fx"] * camera[:, 0] / z + values["cx"]
    v = values["fy"] * camera[:, 1] / z + values["cy"]
    return not (
        u.max() < -0.5
        or u.min() > FRAME_WIDTH - 0.5
        or v.max() < -0.5
        or v.min() > FRAME_HEIGHT - 0.5
    )


@dataclass(frozen=True)
class _BlockJob:
    """Everything a worker needs to fuse and march its share of the blocks."""

    frames: Sequence[bytes]
    poses: Sequence[Rigid]
    intrinsics: IntrinsicsRecord
    depth_scale: float
    origin: np.ndarray
    voxel_size: float
    truncation: float
    min_depth: float
    max_depth: float
    weight_policy: WeightPolicy
    max_weight: float
    min_weight: float
    backend: str


def _fuse_blocks(
    job: _BlockJob, blocks: Sequence[tuple[int, int, int]]
) -> dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray] | None]:
    """Integrate every frame, in order, into ``blocks``, and march each one.

    Top level so a spawned process can run it; the one-worker path runs it too,
    so the arithmetic is the same code whatever the worker count.
    """
    reach = job.truncation + job.voxel_size
    volumes: dict[tuple[int, int, int], TsdfVolume] = {}
    corners: dict[tuple[int, int, int], np.ndarray] = {}
    for block in blocks:
        bounds = _block_bounds(job.origin, block, job.voxel_size)
        config = TsdfConfig.of(
            bounds=bounds,
            voxel_size=job.voxel_size,
            truncation=job.truncation,
            min_depth=job.min_depth,
            max_depth=job.max_depth,
            weight_policy=job.weight_policy,
            max_weight=job.max_weight,
        )
        shape = config.shape
        if shape != (BLOCK_VOXELS + 1,) * 3:  # pragma: no cover - guarded by the 0.5 voxel
            raise TiledTsdfNotAllowed(f"block {block} came out {shape}, not the lattice")
        volumes[block] = TsdfVolume(config, backend=job.backend)
        corners[block] = _corners(bounds)

    for frame, pose in zip(job.frames, job.poses, strict=True):
        to_camera = pose.inverse()
        for block, volume in volumes.items():
            if _could_touch(
                corners[block],
                to_camera,
                intrinsics=job.intrinsics,
                min_depth=job.min_depth,
                max_depth=job.max_depth,
                reach=reach,
            ):
                volume.integrate(
                    [frame], [pose], intrinsics=job.intrinsics, depth_scale=job.depth_scale
                )

    marched: dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray] | None] = {}
    for block, volume in volumes.items():
        try:
            surface = extract_surface(volume, min_weight=job.min_weight)
        except NoSurfaceFound:
            marched[block] = None
            continue
        marched[block] = (
            np.asarray(surface.mesh.vertices, dtype=np.float64),
            np.asarray(surface.mesh.faces, dtype=np.int64),
        )
    return marched


def tiled_surface(
    frames: Sequence[bytes],
    poses: Sequence[Rigid],
    *,
    intrinsics: IntrinsicsRecord,
    depth_scale: float,
    voxel_size: float,
    truncation: float,
    min_depth: float,
    max_depth: float,
    weight_policy: WeightPolicy = WeightPolicy.UNIFORM,
    max_weight: float = DEFAULT_MAX_WEIGHT,
    min_weight: float = 1.0,
    lattice_origin: Point | None = None,
    max_blocks: int = MAX_BLOCKS,
    backend: str = "numpy",
    workers: int = 1,
) -> TiledSurface:
    """Fuse ``frames`` at ``poses`` (camera to model) into blocks and march them.

    ``lattice_origin`` is the low corner of voxel (0, 0, 0) of the global
    lattice. By default it sits one block-dilation below the lowest sample, so
    every block index is non-negative; passing a dense field's ``bounds.min``
    puts the two on one lattice, which is how the tiled mesh is proved equal to
    the dense one.

    ``workers`` processes each fuse and march a share of the blocks, taking
    every frame in order; the mesh, down to its vertex order, does not depend
    on the count.
    """
    if not 1 <= workers <= MAX_WORKERS:
        raise TiledTsdfNotAllowed(f"workers {workers} is outside [1, {MAX_WORKERS}]")
    if len(frames) != len(poses):
        raise TiledTsdfNotAllowed(f"{len(frames)} frames and {len(poses)} poses")
    if not frames:
        raise TiledTsdfNotAllowed("no frames to fuse")
    if not 0 < max_blocks <= MAX_BLOCKS:
        raise TiledTsdfNotAllowed(f"max_blocks {max_blocks} is outside (0, {MAX_BLOCKS}]")
    reach = truncation + voxel_size
    block_size = BLOCK_VOXELS * voxel_size

    def placed() -> Iterator[np.ndarray]:
        # Streamed, one frame at a time: a few thousand frames of placed
        # samples would otherwise be gigabytes held only to be counted.
        for frame, pose in zip(frames, poses, strict=True):
            samples = _samples(
                frame,
                pose,
                intrinsics=intrinsics,
                depth_scale=depth_scale,
                min_depth=min_depth,
                max_depth=max_depth,
            )
            if len(samples):
                yield samples

    if lattice_origin is not None:
        origin = np.asarray(lattice_origin, dtype=np.float64)
    else:
        lows = [samples.min(axis=0) for samples in placed()]
        if not lows:
            raise TiledTsdfNotAllowed("no frame has a depth sample in the band")
        origin = np.min(lows, axis=0) - (reach + voxel_size)

    occupied: set[tuple[int, int, int]] = set()
    for samples in placed():
        # Samples first collapse to cells one reach wide (a 1-D key sorts
        # fast; unique rows of a few hundred thousand samples do not). A cell
        # grown by the reach on every side is narrower than a block, so its
        # eight corners name every block any of its samples can write.
        cells = np.floor((samples - origin) / reach).astype(np.int64)
        low = cells.min(axis=0)
        span = cells.max(axis=0) - low + 1
        keys = np.unique(
            ((cells[:, 0] - low[0]) * span[1] + (cells[:, 1] - low[1])) * span[2]
            + (cells[:, 2] - low[2])
        )
        rest, k = np.divmod(keys, span[2])
        i, j = np.divmod(rest, span[1])
        cell_low = origin + reach * (np.column_stack([i, j, k]) + low)
        for corner in itertools.product((-reach, 2.0 * reach), repeat=3):
            index = np.floor((cell_low + np.asarray(corner) - origin) / block_size).astype(np.int64)
            occupied.update(map(tuple, np.unique(index, axis=0).tolist()))
        if len(occupied) > max_blocks:
            raise TiledTsdfNotAllowed(
                f"more than {max_blocks} blocks of {block_size:.1f} mm would be needed at "
                f"{voxel_size} mm; nothing was fused"
            )
    if not occupied:
        raise TiledTsdfNotAllowed("no frame has a depth sample in the band")
    blocks = sorted(occupied)

    job = _BlockJob(
        frames=frames,
        poses=poses,
        # A read-only mapping proxy does not pickle; the workers only read it.
        intrinsics=dataclasses.replace(intrinsics, values=dict(intrinsics.values)),
        depth_scale=depth_scale,
        origin=origin,
        voxel_size=voxel_size,
        truncation=truncation,
        min_depth=min_depth,
        max_depth=max_depth,
        weight_policy=weight_policy,
        max_weight=max_weight,
        min_weight=min_weight,
        backend=backend,
    )
    surfaces: dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray] | None] = {}
    if workers == 1:
        surfaces.update(_fuse_blocks(job, blocks))
    else:
        # Spawned, not forked: the window may run this beside its own threads.
        # Each process gets the frames once, so a long acquisition should come
        # as a lazy sequence (paths) rather than gigabytes of bytes.
        shares = [blocks[n::workers] for n in range(workers) if blocks[n::workers]]
        context = multiprocessing.get_context("spawn")
        with ProcessPoolExecutor(max_workers=len(shares), mp_context=context) as pool:
            for result in pool.map(_fuse_blocks, [job] * len(shares), shares):
                surfaces.update(result)

    vertex_index: dict[tuple[int, int, int], int] = {}
    vertices: list[Point] = []
    faces: list[tuple[int, int, int]] = []
    quantum = MERGE_FRACTION * voxel_size
    with_surface = 0
    # Merged in block order whatever the worker count, so the vertex and face
    # order, not only the surface, are the one-worker mesh's.
    for block in blocks:
        marched = surfaces[block]
        if marched is None:
            continue
        local, local_faces = marched
        with_surface += 1
        keys = np.round(local / quantum).astype(np.int64)
        remap = np.empty(len(local), dtype=np.int64)
        for position, key in enumerate(map(tuple, keys.tolist())):
            found = vertex_index.get(key)
            if found is None:
                found = len(vertices)
                vertex_index[key] = found
                vertices.append(tuple(local[position]))
            remap[position] = found
        faces.extend(map(tuple, remap[local_faces].tolist()))
        if len(vertices) > MAX_SURFACE_VERTICES or len(faces) > MAX_SURFACE_FACES:
            raise TiledTsdfNotAllowed(
                f"the merged surface passed {MAX_SURFACE_VERTICES} vertices or "
                f"{MAX_SURFACE_FACES} faces; no mesh is returned"
            )
    if not faces:
        raise TiledTsdfNotAllowed("no block holds a surface")
    mesh = Mesh(
        vertices=tuple(vertices),
        faces=tuple(faces),
        limitations=(
            f"tiled TSDF: {len(blocks)} blocks of {BLOCK_VOXELS} voxels at {voxel_size} mm on one "
            "lattice, marched block by block and merged on shared sample planes",
        ),
    )
    return TiledSurface(
        mesh=mesh,
        voxel_size=voxel_size,
        blocks=len(blocks),
        blocks_with_surface=with_surface,
        lattice_origin=(float(origin[0]), float(origin[1]), float(origin[2])),
    )


def dense_cells(span: Sequence[float], voxel_size: float) -> int:
    """Cells a dense field over ``span`` would need at ``voxel_size`` (for the record)."""
    return math.prod(max(1, math.ceil(extent / voxel_size)) for extent in span)
