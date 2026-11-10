"""R2: the cue ball's single-frame diameter on a capture that has no poses.

R2 (docs/roadmap.md, status log, 2026-11-09) is decided on the median
single-frame sphere diameter that ``tools/stage2_score.py ball`` reports. That
command needs the poses ``scanner3d reconstruct`` wrote, and a lone ball on the
turntable is refused by reconstruct (2026-11-10: nothing to seed the turntable
model from), so there are none. The single-frame measure never used them: it
fits the same :data:`stage2_score.SINGLE_FRAMES` frames, spread the same way
over every frame of the capture, with the same options. This tool is that half
of ``score_ball`` and nothing else, so the number is the one R2 was written
for.

    .venv/bin/python tools/r2_single_frame.py CAPTURE OUT.json [--band 60 250]

It writes the corrected and the factory result side by side.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import stage2_score


def single_frames(capture: Path, band: tuple[float, float], *, factory: bool) -> dict[str, Any]:
    """Median single-frame diameter over the frames ``score_ball`` would fit."""
    stage2_score._src()
    from sphere_reference import Options, SphereReferenceError, analyse_frame

    frames = sorted(capture.glob("frame_*.raw"))
    if not frames:
        raise stage2_score.ScoreError(f"{capture} holds no frames")
    intrinsics, scale, statement = stage2_score.deprojection(factory)
    options = Options(
        intrinsics=intrinsics,
        depth_scale=scale,
        band_mm=band,
        balls=1,
        ellipsoid=False,
        expected_diameter_mm=stage2_score.CUE_BALL_MM,
    )
    fits = []
    for position in stage2_score._spread(len(frames), stage2_score.SINGLE_FRAMES):
        try:
            fitted, _ = analyse_frame(frames[position], options)
        except SphereReferenceError:
            continue
        fits.extend(
            {"frame": position, "diameter_mm": ball.sphere.diameter, "rms_mm": ball.sphere.rms_mm}
            for ball in fitted
        )
    if not fits:
        raise stage2_score.ScoreError(f"no frame of {capture} gave a single-frame fit")
    diameters = [fit["diameter_mm"] for fit in fits]
    median = float(np.median(diameters))
    return {
        "deprojection": statement,
        "fits": len(fits),
        "median_mm": median,
        "spread_mm": float(np.ptp(diameters)),
        "error_mm": median - stage2_score.CUE_BALL_MM,
        "error_percent": 100.0 * (median - stage2_score.CUE_BALL_MM) / stage2_score.CUE_BALL_MM,
        "frames": fits,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--band", type=float, nargs=2, default=(60.0, 250.0))
    args = parser.parse_args(argv)
    band = (float(args.band[0]), float(args.band[1]))
    report = {
        "kind": "r2-single-frame",
        "capture": str(args.capture),
        "band_mm": list(band),
        "reference_mm": stage2_score.CUE_BALL_MM,
        "corrected": single_frames(args.capture, band, factory=False),
        "factory": single_frames(args.capture, band, factory=True),
    }
    args.out.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    for name in ("corrected", "factory"):
        part = report[name]
        print(
            f"{name}: median {part['median_mm']:.3f} mm over {part['fits']} fits "
            f"({part['error_percent']:+.3f}%), spread {part['spread_mm']:.3f} mm"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
