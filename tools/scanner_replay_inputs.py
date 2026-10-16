"""The capture loader the frozen-revisits audit uses.

``load_inputs`` reads a bounded run of saved raw frames from a capture folder
and returns their paths, bytes, depth band and per-frame provenance (SHA-256
and recorded delivery time). It refuses a source whose run did not complete and
verify restoration, whose scene validity is unresolved (unless the caller asks
for the diagnostic scene), or whose frames disagree with the capture's own
hashes, lengths and strictly increasing times. Offline only: it reads files and
never opens the scanner.
"""

from __future__ import annotations

import hashlib
import json
import math
from itertools import pairwise
from pathlib import Path
from typing import Any

from scanner3d.preparation import DepthBand, ensure_depth_band


def load_inputs(
    capture: Path,
    count: int,
    skip_complete: int = 0,
    depth_band: tuple[float, float] | None = None,
    *,
    diagnostic_scene: bool = False,
    start_offset: int = 0,
) -> tuple[list[Path], list[bytes], DepthBand, list[dict[str, Any]]]:
    if not 100 <= count <= 3000 or not 0 <= skip_complete <= 40:
        raise ValueError("Bounded frame count and 0..40 complete settling frames required")
    if not 0 <= start_offset <= 3000 or (start_offset and not diagnostic_scene):
        raise ValueError("A bounded starting-view offset requires diagnostic-scene mode")
    start = skip_complete + start_offset
    paths = sorted(capture.glob("frame_*.raw"))[start : start + count]
    if len(paths) != count or any(p.is_symlink() for p in paths):
        raise ValueError("Insufficient or linked source frames")
    progress_path = capture / "capture-progress.json"
    progress = None
    if progress_path.exists():
        parent = json.loads((capture.parent / "report.json").read_text())
        progress = json.loads(progress_path.read_text())
        validity_path = capture.parent / "quality-validity.json"
        if (
            validity_path.exists()
            and json.loads(validity_path.read_text()).get("quality_qualification_allowed")
            is not True
            and not diagnostic_scene
        ):
            raise ValueError("Raw motion source has an unresolved scene-validity warning")
        if (
            parent.get("status") != "completed"
            or parent.get("restoration_verified") is not True
            or progress.get("capture_error") is not None
        ):
            raise ValueError("Raw motion source must complete and verify restoration")
        if depth_band is None:
            raise ValueError("Raw motion replay requires an explicit common depth band")
        band = ensure_depth_band(DepthBand(*depth_band))
        recorded = progress["frames"]
        stamps = [r["monotonic_s"] for r in recorded]
        if (
            len({r["path"] for r in recorded}) != len(recorded)
            or not all(math.isfinite(t) for t in stamps)
            or any(b <= a for a, b in pairwise(stamps))
        ):
            raise ValueError("Unique raw names and strictly increasing finite times required")
        if skip_complete < 12 or stamps[skip_complete] - stamps[0] < 1.0:
            raise ValueError("Raw motion needs at least 12 frames and one second settling")
        evidence = {r["path"]: r for r in recorded}
    else:
        if depth_band is not None or skip_complete or diagnostic_scene:
            raise ValueError("Legacy project replay keeps its recorded band and full prefix")
        metadata = json.loads((capture / "scan.scanner3d").read_text())
        band = ensure_depth_band(DepthBand(**metadata["capture"]["depth_band"]))
        evidence = {}
    raws = [path.read_bytes() for path in paths]
    if any(len(raw) != 512000 for raw in raws):
        raise ValueError("Incomplete source frame")
    inputs = []
    for path, raw in zip(paths, raws, strict=True):
        digest = hashlib.sha256(raw).hexdigest()
        row: dict[str, Any] = dict(path=str(path), sha256=digest)
        if progress is not None:
            saved = evidence.get(path.name)
            if saved is None or saved["sha256"] != digest or saved["bytes"] != len(raw):
                raise ValueError("Raw motion source hash/length disagrees with capture evidence")
            row.update(monotonic_s=saved["monotonic_s"], delivery_index=saved["delivery_index"])
        inputs.append(row)
    return paths, raws, band, inputs
