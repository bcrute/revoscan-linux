#!/usr/bin/env python3
"""Drop the stretch of a registration that disagrees with the rest, and say what is kept.

    tools/drop_disagreeing.py CAPTURE POSES.json OUT.json [--kept-poses KEPT.json]

Runs :func:`scanner3d.disagreement.drop_disagreeing` on a capture under
recorded poses (the JSON ``reconstruct --poses-out`` writes; frames are found
by file name, as ``tools/drift_against_truth.py`` finds them), beside the
ordinary coherence check on all of it. ``--kept-poses`` writes the poses of
the frames that are kept, for the drift tool to read against the known shape.

Exit 0 when a stretch was dropped and the rest accepted, 1 when nothing was
dropped or the rest may not be kept.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from drift_against_truth import DriftError, read_poses

from scanner3d.coherence import check_coherence
from scanner3d.disagreement import drop_disagreeing
from scanner3d.geometry import Rigid
from scanner3d.metric_correction import calibrated_deprojection
from scanner3d.preparation import DepthBand


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    parser.add_argument("capture", type=Path)
    parser.add_argument("poses", type=Path, help="the JSON --poses-out wrote")
    parser.add_argument("out", type=Path, help="report to write")
    parser.add_argument("--kept-poses", type=Path, help="write the kept frames' poses here")
    parser.add_argument(
        "--band", type=float, nargs=2, default=(60.0, 250.0), metavar=("NEAR", "FAR")
    )
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--no-metric-correction", action="store_true")
    args = parser.parse_args(argv)
    began = time.time()
    try:
        recorded = read_poses(args.capture, args.poses, args.stride)
    except DriftError as error:
        print(f"not run: {error}", file=sys.stderr)
        return 2
    if args.no_metric_correction:
        intrinsics, scale, _ = calibrated_deprojection(None)
    else:
        intrinsics, scale, _ = calibrated_deprojection()
    band = DepthBand(near=args.band[0], far=args.band[1])
    raws = [frame.path.read_bytes() for frame in recorded]
    poses = [
        Rigid.of(
            tuple(tuple(float(v) for v in row) for row in frame.pose.rotation),
            tuple(float(v) for v in frame.pose.translation),
            repair_roundoff=True,
        )
        for frame in recorded
    ]
    whole = check_coherence(raws, poses, intrinsics=intrinsics, depth_scale=scale, depth_band=band)
    result = drop_disagreeing(
        raws, poses, intrinsics=intrinsics, depth_scale=scale, depth_band=band
    )
    dropped = set(result.dropped)
    report = {
        "kind": "drop-disagreeing",
        "capture": str(args.capture),
        "poses": str(args.poses),
        "stride": args.stride,
        "band_mm": list(args.band),
        "check_on_all": {"coherent": whole.coherent, "statement": whole.statement()},
        **result.as_dict(),
        "dropped_frames": [
            {
                "position": position,
                "frame": recorded[position].index,
                "name": recorded[position].path.name,
            }
            for position in result.dropped
        ],
        "seconds": round(time.time() - began),
    }
    args.out.write_text(json.dumps(report, indent=1, default=str) + "\n", encoding="utf-8")
    if args.kept_poses is not None:
        names = {recorded[p].path.name for p in range(len(recorded)) if p not in dropped}
        entries = json.loads(args.poses.read_text(encoding="utf-8"))
        kept = [entry for entry in entries if Path(entry["path"]).name in names]
        args.kept_poses.write_text(json.dumps(kept) + "\n", encoding="utf-8")
    print(f"check on all of it: {whole.statement()}")
    print(
        f"{len(result.pairs)} pairs judged, {result.failing} failing; "
        f"{len(result.resolution.vouched)} of {result.frames} frames vouched for"
    )
    print(result.statement())
    return 0 if result.accepted else 1


if __name__ == "__main__":
    raise SystemExit(main())
