"""R12 step 5: the cached lattice offsets change nothing and save time.

The first 60 frames of the R12 ridged-plate scene (``tools/r12_ceiling.py``)
are fused tiled, in one process, with the export's field settings, once with
the offset cache off and once with it on; then three blocks are integrated
directly both ways and their arrays compared bit for bit. The pass lines are
in docs/roadmap.md (status log, 2026-11-10, R12 step 5), written before this.

    .venv/bin/python tools/r12_offsets.py OUTPUT_DIR
"""

from __future__ import annotations

import argparse
import json
import multiprocessing
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import r12_ceiling  # noqa: E402

from scanner3d import tsdf  # noqa: E402
from scanner3d.reconstruction_export import (  # noqa: E402
    TILED_VOXEL,
    TRUNCATION_VOXELS,
    TSDF_MAX_WEIGHT,
    TSDF_MIN_WEIGHT,
    TSDF_WEIGHT_POLICY,
)
from scanner3d.simulate import FACTORY_INTRINSICS  # noqa: E402
from scanner3d.tiled_tsdf import tiled_surface  # noqa: E402

FRAMES = 60
TIME_LINE = 0.20


def fuse(raws: list[bytes], poses: list, *, cached: bool) -> tuple[float, object]:
    tsdf._OFFSET_CACHE.clear()
    limit = tsdf.OFFSET_CACHE_MAX_CELLS if cached else 0
    original = tsdf.OFFSET_CACHE_MAX_CELLS
    tsdf.OFFSET_CACHE_MAX_CELLS = limit  # type: ignore[misc]
    try:
        began = time.perf_counter()
        surface = tiled_surface(
            raws,
            poses,
            intrinsics=FACTORY_INTRINSICS,
            depth_scale=r12_ceiling.DEPTH_SCALE,
            voxel_size=TILED_VOXEL,
            truncation=TRUNCATION_VOXELS * TILED_VOXEL,
            min_depth=r12_ceiling.BAND[0],
            max_depth=r12_ceiling.BAND[1],
            weight_policy=TSDF_WEIGHT_POLICY,
            max_weight=TSDF_MAX_WEIGHT,
            min_weight=TSDF_MIN_WEIGHT,
            workers=1,
        )
        return time.perf_counter() - began, surface
    finally:
        tsdf.OFFSET_CACHE_MAX_CELLS = original  # type: ignore[misc]


def block_arrays(raws: list[bytes], poses: list, centre: tuple[float, float], *, cached: bool):  # noqa: ANN201
    tsdf._OFFSET_CACHE.clear()
    original = tsdf.OFFSET_CACHE_MAX_CELLS
    tsdf.OFFSET_CACHE_MAX_CELLS = original if cached else 0  # type: ignore[misc]
    try:
        v = TILED_VOXEL
        half = 32 * v
        x, y = centre
        config = tsdf.TsdfConfig.of(
            bounds=tsdf.VolumeBounds(
                min_x=x - half,
                min_y=y - half,
                min_z=-half,
                max_x=x + half + v / 2,
                max_y=y + half + v / 2,
                max_z=half + v / 2,
            ),
            voxel_size=v,
            truncation=TRUNCATION_VOXELS * v,
            min_depth=r12_ceiling.BAND[0],
            max_depth=r12_ceiling.BAND[1],
            weight_policy=TSDF_WEIGHT_POLICY,
            max_weight=TSDF_MAX_WEIGHT,
        )
        volume = tsdf.TsdfVolume(config, backend="numpy")
        volume.integrate(
            raws, poses, intrinsics=FACTORY_INTRINSICS, depth_scale=r12_ceiling.DEPTH_SCALE
        )
        return bytes(volume._tsdf), bytes(volume._weight), config.shape
    finally:
        tsdf.OFFSET_CACHE_MAX_CELLS = original  # type: ignore[misc]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)

    frames = r12_ceiling.views()[:FRAMES]
    with multiprocessing.get_context("spawn").Pool(8) as pool:
        raws = pool.map(r12_ceiling._render, list(enumerate(frames)), chunksize=4)
    poses = [r12_ceiling.camera_from_model(view).inverse() for view in frames]

    # Off first, then on, then off again, so a drift in the machine's load
    # shows up as the two "off" runs disagreeing.
    off_seconds, off = fuse(raws, poses, cached=False)
    on_seconds, on = fuse(raws, poses, cached=True)
    off_again_seconds, _ = fuse(raws, poses, cached=False)
    print(f"off {off_seconds:.1f} s, on {on_seconds:.1f} s, off {off_again_seconds:.1f} s")

    meshes_equal = (
        off.mesh.vertices == on.mesh.vertices  # type: ignore[attr-defined]
        and off.mesh.faces == on.mesh.faces  # type: ignore[attr-defined]
    )
    blocks = {}
    for centre in ((-260.0, -110.0), (-230.0, -90.0), (-200.0, -110.0)):
        a = block_arrays(raws, poses, centre, cached=False)
        b = block_arrays(raws, poses, centre, cached=True)
        blocks[str(centre)] = {
            "shape": a[2],
            "tsdf_identical": a[0] == b[0],
            "weight_identical": a[1] == b[1],
            "voxels_updated": int(np.count_nonzero(np.frombuffer(a[1], dtype=np.float32))),
        }
    off_mean = (off_seconds + off_again_seconds) / 2
    saving = 1.0 - on_seconds / off_mean
    lines = {
        "1_identical": meshes_equal
        and all(b["tsdf_identical"] and b["weight_identical"] for b in blocks.values()),
        "2_time": saving >= TIME_LINE,
    }
    report = {
        "pre_registration": "docs/roadmap.md, status log, 2026-11-10, R12 step 5",
        "frames": FRAMES,
        "seconds": {
            "off": round(off_seconds, 2),
            "on": round(on_seconds, 2),
            "off_again": round(off_again_seconds, 2),
        },
        "per_frame_on": round(on_seconds / FRAMES, 3),
        "saving": round(saving, 3),
        "vertices": len(on.mesh.vertices),  # type: ignore[attr-defined]
        "meshes_equal": meshes_equal,
        "blocks": blocks,
        "verdict": {"lines": lines, "pass": all(lines.values())},
    }
    (args.output / "r12-step5.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
