"""Join two scans of one object, each registered on its own, by one rigid motion.

The owner's way of scanning a part whole: once on the turntable, then turned
over and once more. Each scan is registered alone (the turntable model's
poses, as ``tools/headless_export.py --poses-out`` writes them); this tool
finds the one rigid motion that puts the second scan on the first, with what
joins hand-held pieces (:func:`scanner3d.pieces.assemble`: windows of frames
searched from nothing, the placement refined over every frame that lands, and
confirmed by placing two disjoint halves independently), every gate as it is.
The two scans go in as two pieces whose own registration is the poses given;
nothing is refined across them, so each stays as rigid as it came.

    .venv/bin/python tools/join_scans.py ANCHOR_CAPTURE ANCHOR_POSES.json \
        OTHER_CAPTURE OTHER_POSES.json OUT.json \
        [--anchor-stride 6] [--other-stride 12] \
        [--anchor-frames FIRST LAST] [--other-frames FIRST LAST]

OUT.json holds what became of the join (the piece join's own record) and, when
it is made, the motion (``x' = R x + t`` takes the other scan's coordinates to
the anchor's). Exit 0 joined, 1 not joined (the record says why), 2 unusable
input.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / "src").is_dir():
    sys.path.insert(0, str(ROOT / "src"))

from scanner3d.compute import AUTO_BACKEND  # noqa: E402
from scanner3d.geometry import Point, Rigid  # noqa: E402
from scanner3d.metric_correction import calibrated_deprojection  # noqa: E402
from scanner3d.pieces import DepthImages, PieceInput, assemble  # noqa: E402
from scanner3d.pipeline import SweepReconstruction  # noqa: E402
from scanner3d.preparation import (  # noqa: E402
    RECONSTRUCT_POINTS,
    DepthBand,
    ensure_depth_band,
    prepare_frame,
)
from scanner3d.support_plane import SupportPlaneResult  # noqa: E402


def say(message: str) -> None:
    print(message, flush=True)


def read_scan(
    capture: Path, poses_path: Path, stride: int, frames: tuple[int, int] | None, band: DepthBand
) -> tuple[
    list[int], list[tuple[Point, ...]], list[Rigid], list[bytes], list[SupportPlaneResult | None]
]:
    """The scan's frames taken every ``stride``: indices, clouds, poses, bytes and supports."""
    intrinsics, depth_scale, _ = calibrated_deprojection()
    records = json.loads(poses_path.read_text(encoding="utf-8"))
    indices: list[int] = []
    clouds: list[tuple[Point, ...]] = []
    poses: list[Rigid] = []
    raws: list[bytes] = []
    supports: list[SupportPlaneResult | None] = []
    for record in records:
        index = int(record["frame"])
        if frames is not None and not frames[0] <= index <= frames[1]:
            continue
        if (index - (frames[0] if frames is not None else 0)) % stride:
            continue
        raw = (capture / Path(record["path"]).name).read_bytes()
        prepared = prepare_frame(
            raw,
            target_points=RECONSTRUCT_POINTS,
            depth_band=band,
            intrinsics=intrinsics,
            depth_scale=depth_scale,
        )
        indices.append(index)
        clouds.append(tuple(prepared.points))
        raws.append(raw)
        supports.append(prepared.support)
        poses.append(
            Rigid.of(
                tuple(tuple(float(v) for v in row) for row in record["rotation"]),  # type: ignore[arg-type]
                tuple(float(v) for v in record["translation"]),  # type: ignore[arg-type]
                repair_roundoff=True,
            )
        )
    return indices, clouds, poses, raws, supports


def as_given(poses: list[Rigid]) -> SweepReconstruction:
    """A scan's own registration, as a piece's: the poses it came with, every frame placed."""
    return SweepReconstruction(
        poses=tuple(poses),
        frames=len(poses),
        revisits_found=0,
        chained_score=None,
        optimised_score=None,
        optimised=False,
        converged=True,
        limitations=("registered before the join; its poses are used as given",),
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("anchor", type=Path)
    parser.add_argument("anchor_poses", type=Path)
    parser.add_argument("other", type=Path)
    parser.add_argument("other_poses", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--anchor-stride", type=int, default=6)
    parser.add_argument("--other-stride", type=int, default=12)
    parser.add_argument("--anchor-frames", type=int, nargs=2, default=None)
    parser.add_argument("--other-frames", type=int, nargs=2, default=None)
    parser.add_argument("--depth-band", type=float, nargs=2, default=(60.0, 250.0))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args(argv)

    began = time.time()
    band = ensure_depth_band(DepthBand(near=args.depth_band[0], far=args.depth_band[1]))
    intrinsics, depth_scale, _ = calibrated_deprojection()
    record: dict[str, object] = {
        "kind": "scan-join",
        "anchor": str(args.anchor),
        "other": str(args.other),
        "anchor_stride": args.anchor_stride,
        "other_stride": args.other_stride,
        "anchor_frames": args.anchor_frames,
        "other_frames": args.other_frames,
        "depth_band": list(args.depth_band),
    }

    def finish(code: int) -> int:
        record["seconds"] = round(time.time() - began)
        args.out.write_text(json.dumps(record, indent=1, default=str) + "\n", encoding="utf-8")
        return code

    try:
        scans = [
            read_scan(args.anchor, args.anchor_poses, args.anchor_stride, args.anchor_frames, band),
            read_scan(args.other, args.other_poses, args.other_stride, args.other_frames, band),
        ]
    except (OSError, ValueError, KeyError) as exc:
        record["unusable"] = f"{type(exc).__name__}: {exc}"
        return finish(2)
    (
        (a_index, a_clouds, a_poses, a_raws, a_supports),
        (
            b_index,
            b_clouds,
            b_poses,
            b_raws,
            b_supports,
        ),
    ) = scans
    record["anchor_frames_used"] = len(a_index)
    record["other_frames_used"] = len(b_index)
    if len(a_index) <= len(b_index):
        # The larger piece is the anchor of an assembly; the anchor named here must be it.
        record["unusable"] = (
            f"the anchor holds {len(a_index)} frames and the other {len(b_index)}: "
            "thin the other further, so that the anchor is the larger"
        )
        return finish(2)
    say(f"anchor {len(a_index)} frames, other {len(b_index)} frames")

    clouds = a_clouds + b_clouds
    given = {id(a_clouds[0]): a_poses, id(b_clouds[0]): b_poses}
    pieces = [
        PieceInput(1, None, "the anchor scan", tuple(range(len(a_clouds)))),
        PieceInput(2, None, "the other scan", tuple(range(len(a_clouds), len(clouds)))),
    ]

    def register(own: object, _progress: object) -> SweepReconstruction:
        return as_given(given[id(own[0])])  # type: ignore[index]

    result = assemble(
        pieces,
        clouds,
        list(range(len(clouds))),
        backend=AUTO_BACKEND,
        workers=args.workers,
        joint_refinement=False,
        use_live_joins=False,
        on_progress=say,
        register=register,
        images=DepthImages(
            raws=a_raws + b_raws,
            depth_scale=depth_scale,
            intrinsics=intrinsics,
            band=band,
            supports=a_supports + b_supports,
        ),
    )
    record["pieces"] = list(result.pieces)
    placed = dict(zip(result.positions, result.poses, strict=True))
    first = len(a_clouds)
    if first not in placed:
        record["joined"] = False
        say("NOT JOINED")
        return finish(1)
    # One rigid motion: every frame of the other scan was moved by the same one.
    motion = placed[first].compose(b_poses[0].inverse())
    worst = 0.0
    for offset, pose in enumerate(b_poses):
        there = placed[first + offset]
        here = motion.compose(pose)
        for corner in ((0.0, 0.0, 170.0), (60.0, 0.0, 170.0), (0.0, 60.0, 170.0)):
            p, q = there.apply(corner), here.apply(corner)
            worst = max(worst, sum((x - y) ** 2 for x, y in zip(p, q, strict=True)) ** 0.5)
    anchor_moved = 0.0
    for offset, pose in enumerate(a_poses):
        p, q = placed[offset].apply((0.0, 0.0, 170.0)), pose.apply((0.0, 0.0, 170.0))
        anchor_moved = max(
            anchor_moved, sum((x - y) ** 2 for x, y in zip(p, q, strict=True)) ** 0.5
        )
    record["joined"] = True
    record["motion"] = motion.as_dict()
    record["rigid_to_mm"] = worst
    record["anchor_moved_mm"] = anchor_moved
    say(f"JOINED; one rigid motion to {worst:.2e} mm; the anchor moved {anchor_moved:.2e} mm")
    return finish(0)


if __name__ == "__main__":
    raise SystemExit(main())
