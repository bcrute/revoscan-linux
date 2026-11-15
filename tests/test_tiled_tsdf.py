"""scanner3d.tiled_tsdf: the same field as the dense export, cut into blocks."""

from __future__ import annotations

import functools

import numpy as np
import pytest

from scanner3d.geometry import Rigid
from scanner3d.simulate import FACTORY_INTRINSICS, Sphere, turntable_sweep
from scanner3d.tiled_tsdf import TiledTsdfNotAllowed, tiled_surface
from scanner3d.tsdf import TsdfConfig, TsdfVolume, VolumeBounds
from scanner3d.tsdf_surface import extract_surface

SCALE = 0.004999999888241291
BALL = Sphere(centre=(10.0, 0.0, 175.0), radius=20.0)
#: Coarse enough that the dense field is small and the ball spans several
#: blocks: 0.25 mm x 64 voxels is a 16 mm block against a 40 mm ball.
VOXEL = 0.25
BAND = (60.0, 250.0)


@functools.cache
def _sweep() -> tuple[tuple[bytes, ...], tuple[Rigid, ...]]:
    frames, poses = turntable_sweep(
        [BALL], frames=4, axis=(0.0, 1.0, 0.0), through=(0.0, 0.0, 175.0), jitter=0.05, seed=3
    )
    return tuple(frame.raw for frame in frames), tuple(pose.inverse() for pose in poses)


def _tiled(frames, poses, **options):
    return tiled_surface(
        frames,
        poses,
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=SCALE,
        voxel_size=VOXEL,
        truncation=3 * VOXEL,
        min_depth=BAND[0],
        max_depth=BAND[1],
        **options,
    )


def test_the_tiled_mesh_is_the_dense_mesh_on_one_lattice() -> None:
    frames, poses = _sweep()
    low = (-15.0, -25.0, 150.0)
    high = (40.0, 25.0, 205.0)
    config = TsdfConfig.of(
        bounds=VolumeBounds.of(low, high),
        voxel_size=VOXEL,
        truncation=3 * VOXEL,
        min_depth=BAND[0],
        max_depth=BAND[1],
    )
    volume = TsdfVolume(config, backend="numpy")
    for frame, pose in zip(frames, poses, strict=True):
        volume.integrate([frame], [pose], intrinsics=FACTORY_INTRINSICS, depth_scale=SCALE)
    dense = extract_surface(volume).mesh

    tiled = _tiled(frames, poses, lattice_origin=low)

    assert tiled.blocks > 1
    assert tiled.mesh.face_count == dense.face_count
    assert tiled.mesh.vertex_count == dense.vertex_count
    ours = np.asarray(sorted(tiled.mesh.vertices))
    theirs = np.asarray(sorted(dense.vertices))
    assert np.abs(ours - theirs).max() < 1e-9


def test_every_vertex_lies_on_an_edge_of_the_one_lattice() -> None:
    """Blocks placed off the lattice would put vertices between its edges."""
    frames, poses = _sweep()
    tiled = _tiled(frames, poses)
    origin = np.asarray(tiled.lattice_origin)
    vertices = np.asarray(tiled.mesh.vertices)
    on_lattice = (vertices - origin) / VOXEL - 0.5
    # A marching-cubes vertex lies on a lattice edge: two of its three
    # coordinates are whole voxel indices.
    whole = np.isclose(on_lattice, np.round(on_lattice), atol=1e-6).sum(axis=1)
    assert (whole >= 2).all()
    assert tiled.blocks_with_surface > 1


def test_the_mesh_does_not_depend_on_the_worker_count() -> None:
    frames, poses = _sweep()
    one = _tiled(frames, poses).mesh
    four = _tiled(frames, poses, workers=4).mesh
    assert four.faces == one.faces
    assert four.vertices == one.vertices


def test_a_worker_count_outside_its_range_is_refused() -> None:
    frames, poses = _sweep()
    with pytest.raises(TiledTsdfNotAllowed, match="workers"):
        _tiled(frames, poses, workers=0)


def test_mismatched_frames_and_poses_are_refused() -> None:
    frames, poses = _sweep()
    with pytest.raises(TiledTsdfNotAllowed, match="frames and"):
        _tiled(frames, poses[:-1])


def test_a_field_past_its_block_ceiling_is_refused_before_fusing() -> None:
    frames, poses = _sweep()
    with pytest.raises(TiledTsdfNotAllowed, match="blocks"):
        _tiled(frames, poses, max_blocks=1)


def test_the_blocks_are_marched_with_the_rule_they_were_asked_for() -> None:
    """``presume_behind`` reaches every block; it only adds, and the record says so."""
    frames, poses = _sweep()
    without = _tiled(frames, poses)
    with_rule = _tiled(frames, poses, presume_behind=True, workers=2)

    assert without.extraction.presume_behind is False
    assert without.extraction.cubes_presumed == 0
    assert with_rule.extraction.presume_behind is True
    assert with_rule.extraction.as_dict()["presume_behind"] is True
    assert with_rule.extraction.cubes_eligible == without.extraction.cubes_eligible
    presumed = with_rule.extraction.cubes_presumed
    assert with_rule.extraction.cubes_active == without.extraction.cubes_active + presumed
    assert with_rule.extraction.as_dict()["cubes_active_with_a_corner_presumed_behind"] == presumed

    def faces(mesh) -> set[frozenset[tuple[float, ...]]]:
        vertices = np.round(np.asarray(mesh.vertices), 6)
        return {frozenset(tuple(vertices[index]) for index in face) for face in mesh.faces}

    assert faces(without.mesh) <= faces(with_rule.mesh)
    assert with_rule.mesh.face_count >= without.mesh.face_count
