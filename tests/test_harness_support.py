"""What the report publication path guarantees, tested without running a corpus.

``tests/harness_support.py`` is the part of the removed quality harness that
the surface oracle harness still publishes through. The guarantee it makes is
the one CI leans on: either a whole report is at the requested path, or
nothing is. Those cases used to be exercised through the quality harness's own
command; they are asserted here directly, on a document small enough that no
case has to be measured first.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from tests import harness_support as support

DOCUMENT = {"kind": "example-report", "decision": "pass", "cases": [1, 2]}


def _names(directory: Path) -> list[str]:
    return sorted(path.name for path in directory.iterdir())


def test_a_published_document_is_exactly_its_serialisation_and_nothing_else_remains(
    tmp_path: Path,
) -> None:
    out = tmp_path / "report.json"

    support.publish(DOCUMENT, out)

    assert out.read_text(encoding="utf-8") == support.to_json(DOCUMENT)
    assert _names(tmp_path) == ["report.json"]
    assert not support.staging_path(out).exists()


def test_the_serialisation_is_strict_ordered_and_byte_stable() -> None:
    text = support.to_json(DOCUMENT)

    assert text == support.to_json(dict(DOCUMENT))
    assert text.endswith("}\n")
    assert text.index('"kind"') < text.index('"decision"') < text.index('"cases"')
    for token in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            support.to_json({"value": token})


def test_publishing_replaces_an_earlier_report_and_leaves_one_file(tmp_path: Path) -> None:
    out = tmp_path / "report.json"
    out.write_text("stale", encoding="utf-8")

    support.publish(DOCUMENT, out)

    assert _names(tmp_path) == ["report.json"]
    assert out.read_text(encoding="utf-8") == support.to_json(DOCUMENT)


def test_a_document_that_cannot_be_serialised_leaves_no_report_at_all(tmp_path: Path) -> None:
    """Serialise first, rename last: an earlier report is not presented as this run's."""
    out = tmp_path / "report.json"
    out.write_text("a plausible earlier report", encoding="utf-8")

    with pytest.raises(ValueError):
        support.publish({**DOCUMENT, "decision": math.inf}, out)

    assert _names(tmp_path) == []


def test_a_report_that_cannot_be_renamed_into_place_leaves_no_file_behind(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A failed rename is the last way a stale or half-written report could survive."""
    out = tmp_path / "report.json"
    out.write_text("a plausible earlier report", encoding="utf-8")

    def refuse(self: Path, target: object) -> None:
        raise OSError("the rename failed")

    monkeypatch.setattr(Path, "replace", refuse)

    with pytest.raises(support.HarnessRefused):
        support.publish(DOCUMENT, out)

    assert _names(tmp_path) == []


def test_publishing_into_a_directory_that_does_not_exist_is_refused(tmp_path: Path) -> None:
    with pytest.raises(support.HarnessRefused, match="not a directory"):
        support.publish(DOCUMENT, tmp_path / "nowhere" / "report.json")

    assert _names(tmp_path) == []


def test_a_directory_or_a_symbolic_link_at_the_destination_is_refused_not_removed(
    tmp_path: Path,
) -> None:
    """Neither is this harness's artifact, so neither is deleted."""
    directory = tmp_path / "report.json"
    directory.mkdir()
    with pytest.raises(support.HarnessRefused, match="directory"):
        support.publish(DOCUMENT, directory)
    assert directory.is_dir()

    elsewhere = tmp_path / "elsewhere.json"
    elsewhere.write_text("keep me", encoding="utf-8")
    link = tmp_path / "link.json"
    link.symlink_to(elsewhere)
    with pytest.raises(support.HarnessRefused, match="symbolic link"):
        support.publish(DOCUMENT, link)
    assert link.is_symlink()
    assert elsewhere.read_text(encoding="utf-8") == "keep me"


def test_clearing_the_destination_removes_an_earlier_report_and_its_staging_file(
    tmp_path: Path,
) -> None:
    out = tmp_path / "report.json"
    out.write_text("stale", encoding="utf-8")
    support.staging_path(out).write_text("partial", encoding="utf-8")

    staging = support.clear_destination(out)

    assert staging == support.staging_path(out)
    assert _names(tmp_path) == []


@pytest.mark.parametrize("value", [3, 2.5, -1, 0.0])
def test_a_real_finite_number_is_read_as_a_float(value: float) -> None:
    assert support.as_number(value, "a tolerance") == float(value)


@pytest.mark.parametrize("value", [True, False, None, "1.0", [1.0], math.nan, math.inf, -math.inf])
def test_a_boolean_text_or_non_finite_value_is_not_a_number(value: object) -> None:
    """``isinstance(True, int)`` is true; a tolerance of ``true`` must not compare as 1."""
    with pytest.raises(support.FixtureUnusable, match="a tolerance"):
        support.as_number(value, "a tolerance")
