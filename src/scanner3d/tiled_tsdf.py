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

How it uses the cores
---------------------
Each worker process owns a share of the blocks for the whole fusion. Frames
are sent to every worker in small batches, in order, so every block still takes
every frame in order and the mesh does not depend on the worker count; between
batches the caller is told which frames are done, which is where a cancelling
caller's exception lands. One worker runs the same code in this process.

What this module does NOT do
----------------------------
It does not decide when a part needs blocks, check readiness or write files:
:func:`scanner3d.reconstruction_export.export_reconstruction` does that. It
does not make a pose more accurate; R5's pose budget applies unchanged. And it
does not lift the per-mesh ceilings of :mod:`scanner3d.tsdf_surface`: the
merged mesh is checked against them.
"""

from __future__ import annotations

import contextlib
import dataclasses
import itertools
import math
import multiprocessing
import time
from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass, field
from multiprocessing.connection import Connection
from typing import Any, Final

import numpy as np

from scanner3d.errors import DoctorStatus, ScannerError
from scanner3d.geometry import Point, Rigid
from scanner3d.intrinsics import IntrinsicsRecord
from scanner3d.mesh import MAX_FACES, MAX_VERTICES, Mesh
from scanner3d.tsdf import (
    DEFAULT_MAX_WEIGHT,
    TsdfConfig,
    TsdfVolume,
    VolumeBounds,
    WeightPolicy,
)
from scanner3d.tsdf_surface import (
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
#: The most worker processes: each holds its share of the blocks and one batch
#: of frames, so this bounds memory, not correctness.
MAX_WORKERS: Final = 32
#: The most vertices and faces the merged surface may carry: the exporters' own
#: caps rather than the dense extractor's 1,000,000. A whole chassis at 0.45 mm
#: is a few tenths of a square metre at about 4.9 vertices per mm2, past the
#: dense ceiling but inside these (R12 step 3, docs/roadmap.md).
MAX_MERGED_VERTICES: Final = MAX_VERTICES
MAX_MERGED_FACES: Final = MAX_FACES
#: Frames sent to the workers at a time. The caller hears about each frame when
#: its batch is done, so a cancellation lands at most this many frames late.
BATCH_FRAMES: Final = 8

Block = tuple[int, int, int]
Marched = dict[Block, tuple[np.ndarray, np.ndarray] | None]


class TiledTsdfNotAllowed(ScannerError):
    """A tiled field was asked for that this module refuses to build."""

    status = DoctorStatus.UNSUPPORTED_MODE


@dataclass(frozen=True, slots=True)
class TiledIntegration:
    """What the fusion did, summed over the blocks.

    Voxel counts are summed over blocks, so a voxel on a shared sample plane is
    counted once per block that holds it; the frame counts are of frames.
    """

    voxel_size: float
    truncation: float
    min_depth: float
    max_depth: float
    weight_policy: str
    max_weight: float
    backend: str
    workers: int
    frames_offered: int
    frames_integrated: int
    voxel_updates: int
    ignored: dict[str, int]
    observed_voxels: int
    unobserved_voxels: int
    minimum_weight: float | None
    maximum_weight: float | None
    voxels_at_weight_cap: int
    elapsed_seconds: float

    def as_dict(self) -> dict[str, object]:
        return {
            "field": "tiled",
            "voxel_size": self.voxel_size,
            "truncation": self.truncation,
            "min_depth": self.min_depth,
            "max_depth": self.max_depth,
            "weight_policy": self.weight_policy,
            "max_weight": self.max_weight,
            "backend": self.backend,
            "workers": self.workers,
            "frames_offered": self.frames_offered,
            "frames_integrated": self.frames_integrated,
            "voxel_updates": self.voxel_updates,
            "ignored": dict(self.ignored),
            "weights": {
                "observed_voxels": self.observed_voxels,
                "unobserved_voxels": self.unobserved_voxels,
                "minimum": self.minimum_weight,
                "maximum": self.maximum_weight,
                "at_cap": self.voxels_at_weight_cap,
            },
            "elapsed_seconds": self.elapsed_seconds,
            "counting": (
                "voxel counts are summed over blocks, so a voxel on a sample plane two blocks "
                "share is counted in both; frame counts are of frames"
            ),
            "limitations": [
                "each block is an ordinary scanner3d.tsdf field on one global lattice and "
                "carries every caveat of that module's field; the blocks were integrated by "
                "the same code from the same frames in the same order",
            ],
        }


@dataclass(frozen=True, slots=True)
class TiledExtraction:
    """What marching the blocks examined and produced, summed over the blocks."""

    min_weight: float
    blocks: int
    blocks_with_surface: int
    cubes_examined: int
    cubes_eligible: int
    cubes_active: int
    vertices_before_merge: int
    vertex_count: int
    face_count: int
    #: :func:`scanner3d.tsdf_surface.extract_surface`'s ``presume_behind``, and
    #: the active cubes it added over the blocks.
    presume_behind: bool = False
    cubes_presumed: int = 0

    def as_dict(self) -> dict[str, object]:
        return {
            "field": "tiled",
            "min_weight": self.min_weight,
            "block_voxels": BLOCK_VOXELS,
            "blocks": self.blocks,
            "blocks_with_surface": self.blocks_with_surface,
            "cubes_examined": self.cubes_examined,
            "cubes_eligible": self.cubes_eligible,
            "cubes_active": self.cubes_active,
            "presume_behind": self.presume_behind,
            "cubes_active_with_a_corner_presumed_behind": self.cubes_presumed,
            "vertices_before_merge": self.vertices_before_merge,
            "vertex_count": self.vertex_count,
            "face_count": self.face_count,
            "module_vertex_ceiling": MAX_MERGED_VERTICES,
            "module_face_ceiling": MAX_MERGED_FACES,
            "merge": (
                f"blocks were marched one by one and their vertices merged by position at "
                f"{MERGE_FRACTION} of a voxel, which joins the copies on shared sample planes"
            ),
        }


@dataclass(frozen=True, slots=True)
class TiledSurface:
    """The merged mesh and how it was built."""

    mesh: Mesh
    voxel_size: float
    blocks: int
    blocks_with_surface: int
    lattice_origin: Point
    integration: TiledIntegration
    extraction: TiledExtraction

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
            "workers": self.integration.workers,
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
class _FieldSpec:
    """Everything a share of the blocks needs except the frames (picklable)."""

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
    presume_behind: bool = False


@dataclass
class _Share:
    """A share of the blocks: built once, given every frame in order, marched once.

    The one-worker path runs this in the caller's process and a worker process
    runs the same class, so the arithmetic is one piece of code.
    """

    spec: _FieldSpec
    blocks: Sequence[Block]
    volumes: dict[Block, TsdfVolume] = field(default_factory=dict)
    corners: dict[Block, np.ndarray] = field(default_factory=dict)

    def __post_init__(self) -> None:
        spec = self.spec
        for block in self.blocks:
            bounds = _block_bounds(spec.origin, block, spec.voxel_size)
            config = TsdfConfig.of(
                bounds=bounds,
                voxel_size=spec.voxel_size,
                truncation=spec.truncation,
                min_depth=spec.min_depth,
                max_depth=spec.max_depth,
                weight_policy=spec.weight_policy,
                max_weight=spec.max_weight,
            )
            shape = config.shape
            if shape != (BLOCK_VOXELS + 1,) * 3:  # pragma: no cover - guarded by the 0.5 voxel
                raise TiledTsdfNotAllowed(f"block {block} came out {shape}, not the lattice")
            self.volumes[block] = TsdfVolume(config, backend=spec.backend)
            self.corners[block] = _corners(bounds)

    def integrate(self, batch: Sequence[tuple[int, bytes, Rigid]]) -> list[int]:
        """Fold the batch in, frame by frame; the indices of frames that changed a block."""
        spec = self.spec
        reach = spec.truncation + spec.voxel_size
        changed = []
        for index, frame, pose in batch:
            to_camera = pose.inverse()
            touched = False
            for block, volume in self.volumes.items():
                if _could_touch(
                    self.corners[block],
                    to_camera,
                    intrinsics=spec.intrinsics,
                    min_depth=spec.min_depth,
                    max_depth=spec.max_depth,
                    reach=reach,
                ):
                    before = volume.frames_integrated
                    volume.integrate(
                        [frame], [pose], intrinsics=spec.intrinsics, depth_scale=spec.depth_scale
                    )
                    touched |= volume.frames_integrated > before
            if touched:
                changed.append(index)
        return changed

    def march(self) -> tuple[dict[Block, tuple[np.ndarray, np.ndarray] | None], dict[str, Any]]:
        """Each block's surface (or None), and this share's evidence as plain numbers."""
        marched: dict[Block, tuple[np.ndarray, np.ndarray] | None] = {}
        totals: dict[str, Any] = {
            "voxel_updates": 0,
            "ignored": {},
            "observed": 0,
            "unobserved": 0,
            "minimum": None,
            "maximum": None,
            "at_cap": 0,
            "cubes_examined": 0,
            "cubes_eligible": 0,
            "cubes_active": 0,
            "cubes_presumed": 0,
        }
        for block, volume in self.volumes.items():
            evidence = volume.evidence()
            totals["voxel_updates"] += evidence.voxel_updates
            for entry in evidence.ignored:
                key = str(entry.reason)
                totals["ignored"][key] = totals["ignored"].get(key, 0) + entry.count
            weights = evidence.weights
            totals["observed"] += weights.observed_voxels
            totals["unobserved"] += weights.unobserved_voxels
            totals["at_cap"] += weights.at_cap
            totals["minimum"] = _extreme(min, totals["minimum"], weights.minimum)
            totals["maximum"] = _extreme(max, totals["maximum"], weights.maximum)
            try:
                surface = extract_surface(
                    volume,
                    min_weight=self.spec.min_weight,
                    presume_behind=self.spec.presume_behind,
                )
            except NoSurfaceFound:
                marched[block] = None
                continue
            totals["cubes_examined"] += surface.evidence.cubes_examined
            totals["cubes_eligible"] += surface.evidence.cubes_eligible
            totals["cubes_active"] += surface.evidence.cubes_active
            totals["cubes_presumed"] += surface.evidence.cubes_presumed
            marched[block] = (
                np.asarray(surface.mesh.vertices, dtype=np.float64),
                np.asarray(surface.mesh.faces, dtype=np.int64),
            )
        return marched, totals


def _extreme(
    pick: Callable[[float, float], float], a: float | None, b: float | None
) -> float | None:
    if a is None:
        return b
    if b is None:
        return a
    return pick(a, b)


def _serve(connection: Connection, spec: _FieldSpec, blocks: Sequence[Block]) -> None:
    """A worker process: one share, driven by messages until it is marched."""
    try:
        share = _Share(spec, blocks)
        connection.send(("ready", None))
        while True:
            kind, payload = connection.recv()
            if kind == "integrate":
                connection.send(("integrated", share.integrate(payload)))
            elif kind == "march":
                connection.send(("marched", share.march()))
                return
            else:  # pragma: no cover - the driver sends nothing else
                raise ValueError(f"unknown message {kind!r}")
    except BaseException as exc:
        with contextlib.suppress(BrokenPipeError, OSError):
            connection.send(("failed", f"{type(exc).__name__}: {exc}"))
    finally:
        connection.close()


class _Pool:
    """The shares, in this process (one worker) or in spawned processes."""

    def __init__(self, spec: _FieldSpec, blocks: Sequence[Block], workers: int) -> None:
        self._local: _Share | None = None
        self._processes: list[multiprocessing.process.BaseProcess] = []
        self._connections: list[Connection] = []
        if workers == 1:
            self._local = _Share(spec, blocks)
            return
        # Spawned, not forked: the window may run an export beside its own threads.
        context = multiprocessing.get_context("spawn")
        shares = [blocks[n::workers] for n in range(workers) if blocks[n::workers]]
        try:
            for share in shares:
                ours, theirs = context.Pipe()
                process = context.Process(target=_serve, args=(theirs, spec, share), daemon=True)
                process.start()
                theirs.close()
                self._processes.append(process)
                self._connections.append(ours)
            for connection in self._connections:
                self._receive(connection, "ready")
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _receive(connection: Connection, expected: str) -> Any:
        try:
            kind, payload = connection.recv()
        except EOFError as exc:
            raise TiledTsdfNotAllowed("a fusion worker exited without answering") from exc
        if kind == "failed":
            raise TiledTsdfNotAllowed(f"a fusion worker failed: {payload}")
        if kind != expected:  # pragma: no cover - the protocol has no other answer
            raise TiledTsdfNotAllowed(f"a fusion worker answered {kind!r}, not {expected!r}")
        return payload

    def integrate(self, batch: Sequence[tuple[int, bytes, Rigid]]) -> set[int]:
        if self._local is not None:
            return set(self._local.integrate(batch))
        for connection in self._connections:
            connection.send(("integrate", batch))
        changed: set[int] = set()
        for connection in self._connections:
            changed.update(self._receive(connection, "integrated"))
        return changed

    def march(
        self,
    ) -> list[tuple[dict[Block, tuple[np.ndarray, np.ndarray] | None], dict[str, Any]]]:
        if self._local is not None:
            return [self._local.march()]
        for connection in self._connections:
            connection.send(("march", None))
        return [self._receive(connection, "marched") for connection in self._connections]

    def close(self) -> None:
        """Stop every worker, whether or not it finished; safe to call twice."""
        for connection in self._connections:
            connection.close()
        for process in self._processes:
            process.join(timeout=5)
            if process.is_alive():
                process.terminate()
                process.join(timeout=5)
        self._connections = []
        self._processes = []


def _plan(
    frames: Sequence[bytes],
    poses: Sequence[Rigid],
    *,
    intrinsics: IntrinsicsRecord,
    depth_scale: float,
    voxel_size: float,
    truncation: float,
    min_depth: float,
    max_depth: float,
    lattice_origin: Point | None,
    max_blocks: int,
) -> tuple[np.ndarray, list[Block]]:
    """The lattice origin and every block a depth sample can write, before allocating."""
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

    occupied: set[Block] = set()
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
    return origin, sorted(occupied)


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
    on_frame: Callable[[int, int], None] | None = None,
    presume_behind: bool = False,
) -> TiledSurface:
    """Fuse ``frames`` at ``poses`` (camera to model) into blocks and march them.

    ``lattice_origin`` is the low corner of voxel (0, 0, 0) of the global
    lattice. By default it sits one block-dilation below the lowest sample, so
    every block index is non-negative; passing a dense field's ``bounds.min``
    puts the two on one lattice, which is how the tiled mesh is proved equal to
    the dense one.

    ``workers`` processes each own a share of the blocks; the mesh, down to its
    vertex order, does not depend on the count.

    ``on_frame(done, changed)`` is called after each frame, in order, with the
    number of frames fused so far and how many of them changed the field. A
    callback that raises stops the fusion; every worker is stopped before the
    exception leaves this function.
    """
    if not 1 <= workers <= MAX_WORKERS:
        raise TiledTsdfNotAllowed(f"workers {workers} is outside [1, {MAX_WORKERS}]")
    if len(frames) != len(poses):
        raise TiledTsdfNotAllowed(f"{len(frames)} frames and {len(poses)} poses")
    if not frames:
        raise TiledTsdfNotAllowed("no frames to fuse")
    if not 0 < max_blocks <= MAX_BLOCKS:
        raise TiledTsdfNotAllowed(f"max_blocks {max_blocks} is outside (0, {MAX_BLOCKS}]")
    began = time.monotonic()
    origin, blocks = _plan(
        frames,
        poses,
        intrinsics=intrinsics,
        depth_scale=depth_scale,
        voxel_size=voxel_size,
        truncation=truncation,
        min_depth=min_depth,
        max_depth=max_depth,
        lattice_origin=lattice_origin,
        max_blocks=max_blocks,
    )
    spec = _FieldSpec(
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
        presume_behind=presume_behind,
    )
    workers = min(workers, len(blocks))
    pool = _Pool(spec, blocks, workers)
    try:
        changed: set[int] = set()
        for start in range(0, len(frames), BATCH_FRAMES):
            stop = min(start + BATCH_FRAMES, len(frames))
            batch = [(index, frames[index], poses[index]) for index in range(start, stop)]
            changed |= pool.integrate(batch)
            if on_frame is not None:
                for index in range(start, stop):
                    on_frame(index + 1, sum(1 for c in changed if c <= index))
        shares = pool.march()
    finally:
        pool.close()

    surfaces: dict[Block, tuple[np.ndarray, np.ndarray] | None] = {}
    totals: list[dict[str, Any]] = []
    for marched, share_totals in shares:
        surfaces.update(marched)
        totals.append(share_totals)

    vertex_index: dict[tuple[int, int, int], int] = {}
    vertices: list[Point] = []
    faces: list[tuple[int, int, int]] = []
    quantum = MERGE_FRACTION * voxel_size
    with_surface = 0
    before_merge = 0
    # Merged in block order whatever the worker count, so the vertex and face
    # order, not only the surface, are the one-worker mesh's.
    for block in blocks:
        marched_block = surfaces[block]
        if marched_block is None:
            continue
        local, local_faces = marched_block
        with_surface += 1
        before_merge += len(local)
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
        if len(vertices) > MAX_MERGED_VERTICES or len(faces) > MAX_MERGED_FACES:
            raise TiledTsdfNotAllowed(
                f"the merged surface passed {MAX_MERGED_VERTICES} vertices or "
                f"{MAX_MERGED_FACES} faces; no mesh is returned"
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
    ignored: dict[str, int] = {}
    for share_totals in totals:
        for reason, count in share_totals["ignored"].items():
            ignored[reason] = ignored.get(reason, 0) + count
    minimum: float | None = None
    maximum: float | None = None
    for share_totals in totals:
        minimum = _extreme(min, minimum, share_totals["minimum"])
        maximum = _extreme(max, maximum, share_totals["maximum"])
    integration = TiledIntegration(
        voxel_size=voxel_size,
        truncation=truncation,
        min_depth=min_depth,
        max_depth=max_depth,
        weight_policy=str(weight_policy),
        max_weight=max_weight,
        backend=backend,
        workers=workers,
        frames_offered=len(frames),
        frames_integrated=len(changed),
        voxel_updates=sum(s["voxel_updates"] for s in totals),
        ignored=ignored,
        observed_voxels=sum(s["observed"] for s in totals),
        unobserved_voxels=sum(s["unobserved"] for s in totals),
        minimum_weight=minimum,
        maximum_weight=maximum,
        voxels_at_weight_cap=sum(s["at_cap"] for s in totals),
        elapsed_seconds=round(time.monotonic() - began, 3),
    )
    extraction = TiledExtraction(
        min_weight=min_weight,
        blocks=len(blocks),
        blocks_with_surface=with_surface,
        cubes_examined=sum(s["cubes_examined"] for s in totals),
        cubes_eligible=sum(s["cubes_eligible"] for s in totals),
        cubes_active=sum(s["cubes_active"] for s in totals),
        presume_behind=presume_behind,
        cubes_presumed=sum(s["cubes_presumed"] for s in totals),
        vertices_before_merge=before_merge,
        vertex_count=mesh.vertex_count,
        face_count=mesh.face_count,
    )
    return TiledSurface(
        mesh=mesh,
        voxel_size=voxel_size,
        blocks=len(blocks),
        blocks_with_surface=with_surface,
        lattice_origin=(float(origin[0]), float(origin[1]), float(origin[2])),
        integration=integration,
        extraction=extraction,
    )


def dense_cells(span: Sequence[float], voxel_size: float) -> int:
    """Cells a dense field over ``span`` would need at ``voxel_size`` (for the record)."""
    return math.prod(max(1, math.ceil(extent / voxel_size)) for extent in span)
