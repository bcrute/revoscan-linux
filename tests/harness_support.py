"""What the surface oracle harness needs to publish a report.

Plain exceptions and functions, no policy of their own: the three failure types
the harness and its tests catch, the strict number reader its gates use, and the
publication path that leaves either a whole report at the requested path or
nothing there. They were the part of the quality harness that
``tests/surface_oracle_harness.py`` imported; the rest of that harness (its
corpus, its schema and its command) was removed on 2026-10-15 and is kept in
git under the tag ``backup/20261015-pre-baseline``.
"""

from __future__ import annotations

import json
import math
import os
from collections.abc import Mapping
from pathlib import Path

from scanner3d.errors import ScannerError


class HarnessRefused(ScannerError):
    """The harness could not run at all. Exit 2, and no artifact is published."""


class FixtureUnusable(ScannerError):
    """One case fixture is not the shape a case must be. A harness failure."""


class ReportUnusable(ScannerError):
    """A harness artifact is not the shape this schema states."""


def as_number(value: object, what: str) -> float:
    """A real, finite number. A boolean is not one, whatever Python says.

    ``isinstance(True, int)`` is true, so a schema that accepted "a number"
    would accept ``true`` for a tolerance and compare it as 1.
    """
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise FixtureUnusable(f"{what} is {value!r}, which is not a number")
    number = float(value)
    if not math.isfinite(number):
        raise FixtureUnusable(f"{what} is {value!r}, which is not finite")
    return number


def to_json(document: Mapping[str, object]) -> str:
    """The one serialisation. Strict, stable and byte-identical between runs.

    ``allow_nan=False`` because ``NaN`` and ``Infinity`` are not JSON and a
    consumer that accepted them would read a value that compares false to
    everything. ``sort_keys=False`` because the insertion order of the document
    is the order a person reads it in, and it is fixed by the code rather than
    by the data.
    """
    return json.dumps(document, allow_nan=False, indent=2, sort_keys=False) + "\n"


def staging_path(path: Path) -> Path:
    """Where the artifact is written before it is renamed over ``path``."""
    return path.parent / f".{path.name}.partial"


def clear_destination(path: Path) -> Path:
    """Empty the exact requested destination, and only it, before any work.

    A requested output path must never be left holding an EARLIER report after
    an invocation that could not produce one. Nothing else makes an artifact
    dangerous in the way a plausible stale one does: it carries a real digest,
    a real decision and a real set of cases, and nothing in it says it is not
    this run's answer.

    So the destination and its staging path are removed up front - explicitly,
    by name, and nowhere else on the filesystem - and every later failure
    (a corpus that will not load, a document that will not serialise, a write
    or rename that fails) leaves no file rather than the old one. Refused
    rather than removed: a directory, a symbolic link, or a parent that is not
    a directory. Deleting either of those would be an action on something that
    is not this harness's artifact.
    """
    parent = path.parent
    if not parent.is_dir():
        raise HarnessRefused(f"{parent} is not a directory; the artifact has nowhere to go")
    if not path.name or path.name in (".", ".."):
        raise HarnessRefused(f"{path} does not name a file the artifact could be written to")
    staging = staging_path(path)
    for target in (path, staging):
        if target.is_symlink():
            raise HarnessRefused(
                f"{target} is a symbolic link. The report is written where it was asked for, not "
                "through a pointer to somewhere else"
            )
        if target.is_dir():
            raise HarnessRefused(f"{target} is a directory, not a report this run may replace")
        try:
            target.unlink(missing_ok=True)
        except OSError as error:
            raise HarnessRefused(f"{target} could not be cleared: {error}") from error
    return staging


def publish(document: Mapping[str, object], path: Path) -> None:
    """Write the artifact atomically, or leave nothing behind.

    The destination is cleared first (see :func:`clear_destination`), then the
    document is serialised in full, written to a temporary file in the SAME
    directory, flushed, fsynced and renamed over the destination. A failure at
    any point leaves no file at ``path`` and no partial one beside it: a reader
    therefore never sees half an artifact, and never sees an older one
    presented as this run's.
    """
    staging = clear_destination(path)
    text = to_json(document)
    try:
        with staging.open("w", encoding="utf-8") as handle:
            handle.write(text)
            handle.flush()
            os.fsync(handle.fileno())
        staging.replace(path)
    except OSError as error:
        staging.unlink(missing_ok=True)
        raise HarnessRefused(f"the artifact could not be published to {path}: {error}") from error
