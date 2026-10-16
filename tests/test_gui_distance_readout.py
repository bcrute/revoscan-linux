"""The depth panel's distance line: median depth in millimetres, against the working range.

Why it exists
-------------
The 2026-10-15 audit found every capture on disk taken at 200 to 273 mm against a
sensor specified for 100 to 200 mm, and nothing in the window had ever told the
person holding the scanner. The line under test states the median depth of the
valid pixels of the frame on screen, beside the rotation-speed line, and turns
the panel's warning colour when that depth is outside the range.

How it is asked
---------------
Mostly of the real :meth:`~scanner3d.gui.ScannerWindow._build_depth_panel` and
the real :meth:`~scanner3d.gui.ScannerWindow._show_frame`, on the offscreen
platform, exactly as :mod:`tests.test_gui_return_health` asks the lines beside
it. Then once more through :mod:`tests.gui_harness`, whose windows carry the same
line as a stand-in label and whose real run boundaries and real frame slot must
keep it honest. The sensor's unit is written here as a literal, 0.005 mm per
code (docs/hardware.md, section 2), so the tests state it independently of the
constant the window reads it from, and the limits come from
:mod:`scanner3d.depth_plausibility` by name so they follow it when it moves.
"""

from __future__ import annotations

from typing import cast

import numpy as np
import pytest

pytest.importorskip("PySide6")

from PySide6.QtWidgets import QApplication, QLabel, QWidget

from scanner3d import gui
from scanner3d.depth_plausibility import ENVELOPE_FAR, ENVELOPE_NEAR, StaticRegionTracker
from scanner3d.gui import ScannerWindow
from scanner3d.return_health import ReturnHealthTracker
from scanner3d.v4l2_capture import FRAME_HEIGHT, FRAME_WIDTH
from scanner3d.viewer import FrameStats, render_packed_frame
from tests.gui_harness import CaptureWindow, PreviewWindow
from tests.qt_offscreen import qt_app

__all__ = ["qt_app"]

#: Millimetres per depth code. See the module docstring for why it is repeated.
MM_PER_CODE = 0.005

#: The working range as the line states it.
SPAN = f"{ENVELOPE_NEAR:.0f}-{ENVELOPE_FAR:.0f} mm"

PIXELS = FRAME_WIDTH * FRAME_HEIGHT


def frame_of(*layers: tuple[float, int]) -> bytes:
    """A whole frame. Each layer is (depth in mm, pixels returning it); the rest return nothing."""
    samples = np.zeros(PIXELS, dtype="<u2")
    start = 0
    for millimetres, pixels in layers:
        samples[start : start + pixels] = round(millimetres / MM_PER_CODE)
        start += pixels
    assert start <= PIXELS
    return samples.tobytes()


def frame_at(millimetres: float) -> bytes:
    """A third of the frame returning one depth, the rest returning nothing."""
    return frame_of((millimetres, PIXELS // 3))


class DepthPanel:
    """The real depth panel and the real slots that write it, and nothing else.

    Built as :mod:`tests.test_gui_return_health` builds its own: a slot that
    reached for a capture, a worker or the model panel would raise
    ``AttributeError`` here rather than pass quietly.
    """

    #: Named by the real builder, not by this class.
    _view: QLabel
    _frame_label: QLabel
    _distance_label: QLabel
    _speed_label: QLabel

    def __init__(self) -> None:
        self._return_health = ReturnHealthTracker()
        self._return_verdict: str | None = None
        self._static_regions = StaticRegionTracker()
        self._depth_run = 0
        self.panel: QWidget = ScannerWindow._build_depth_panel(cast(ScannerWindow, self))

    def _show_frame(self, raw: bytes) -> None:
        """The REAL one, reached the way a worker connection reaches it."""
        ScannerWindow._show_frame(cast(ScannerWindow, self), raw)

    def show_frame(self, raw: bytes) -> None:
        self._show_frame(raw)

    def _show_return_health(self, stats: FrameStats) -> None:
        ScannerWindow._show_return_health(cast(ScannerWindow, self), stats)

    def _show_plausibility(self, samples: tuple[int, ...]) -> None:
        ScannerWindow._show_plausibility(cast(ScannerWindow, self), samples)

    def _reset_return_health(self) -> None:
        ScannerWindow._reset_return_health(cast(ScannerWindow, self))

    def begin_run(self) -> None:
        ScannerWindow._begin_depth_run(cast(ScannerWindow, self))

    def end_run(self) -> None:
        ScannerWindow._end_depth_run(cast(ScannerWindow, self))

    def frame_slot(self):
        """A depth slot bound to the CURRENT run, as a worker connection is."""
        return ScannerWindow._frame_slot(cast(ScannerWindow, self), self._depth_run)


@pytest.fixture
def panel(qt_app: QApplication) -> DepthPanel:
    del qt_app  # the application must exist before a widget is built
    return DepthPanel()


def test_a_frame_at_150_mm_reads_in_range_in_the_normal_look(panel: DepthPanel) -> None:
    assert ENVELOPE_NEAR < 150 < ENVELOPE_FAR, "this case is in range only while 150 mm is"

    panel.show_frame(frame_at(150))

    label = panel._distance_label
    assert label.text() == "DISTANCE — IN RANGE  (150 mm)"
    assert label.styleSheet() == gui.DISTANCE_STYLE
    assert "too" not in label.text().lower()
    # "Normal" is the panel's own text colour: the style sets none of its own.
    assert "color" not in gui.DISTANCE_STYLE and "background" not in gui.DISTANCE_STYLE
    assert SPAN in label.toolTip()


def test_a_frame_at_250_mm_reads_too_far_in_the_warning_look(panel: DepthPanel) -> None:
    assert ENVELOPE_FAR < 250, "this case is too far only while 250 mm is beyond the limit"

    panel.show_frame(frame_at(250))

    label = panel._distance_label
    assert label.text() == f"DISTANCE — TOO FAR  (250 mm; works at {SPAN})"
    # The look the return-health and plausibility lines already use for a warning.
    assert gui.DISTANCE_WARNING_STYLE == gui.LOUD_RETURN_STYLE
    assert label.styleSheet() == gui.LOUD_RETURN_STYLE
    assert "closer" in label.toolTip()


def test_a_frame_at_80_mm_reads_too_close_in_the_warning_look(panel: DepthPanel) -> None:
    assert ENVELOPE_NEAR > 80, "this case is too close only while 80 mm is under the limit"

    panel.show_frame(frame_at(80))

    label = panel._distance_label
    assert label.text() == f"DISTANCE — TOO CLOSE  (80 mm; works at {SPAN})"
    assert label.styleSheet() == gui.LOUD_RETURN_STYLE
    assert "back" in label.toolTip()


@pytest.mark.parametrize(
    ("millimetres", "verdict"),
    [
        (ENVELOPE_NEAR - 1, "TOO CLOSE"),
        (ENVELOPE_NEAR - 0.7, "TOO CLOSE"),
        (ENVELOPE_NEAR - 0.3, "IN RANGE"),
        (ENVELOPE_NEAR, "IN RANGE"),
        (ENVELOPE_FAR, "IN RANGE"),
        (ENVELOPE_FAR + 0.3, "IN RANGE"),
        (ENVELOPE_FAR + 0.7, "TOO FAR"),
        (ENVELOPE_FAR + 1, "TOO FAR"),
    ],
)
def test_the_limits_belong_to_the_range_and_the_words_agree_with_the_figure(
    panel: DepthPanel, millimetres: float, verdict: str
) -> None:
    """The figure is rounded and THEN judged, so "200 mm" is never "TOO FAR" at a 200 mm limit."""
    assert ENVELOPE_NEAR.is_integer() and ENVELOPE_FAR.is_integer(), (
        "these cases assume whole-millimetre limits"
    )

    panel.show_frame(frame_at(millimetres))

    label = panel._distance_label
    assert label.text().startswith(f"DISTANCE — {verdict}  ({round(millimetres)} mm")
    warned = verdict != "IN RANGE"
    assert label.styleSheet() == (gui.LOUD_RETURN_STYLE if warned else gui.DISTANCE_STYLE)


def test_a_frame_with_no_returns_says_so_rather_than_too_close(panel: DepthPanel) -> None:
    """Its median code is 0 as a sentinel, not a reading; 0 mm must not be called too close."""
    panel.show_frame(frame_of())

    label = panel._distance_label
    assert label.text() == "DISTANCE — no depth returned"
    assert "too close" not in label.text().lower()
    assert label.styleSheet() == gui.DISTANCE_STYLE
    assert "no distance to judge" in label.toolTip()

    panel.show_frame(frame_at(150))
    assert label.text() == "DISTANCE — IN RANGE  (150 mm)"


def test_the_figure_is_the_median_of_the_pixels_that_returned(panel: DepthPanel) -> None:
    """Not the mean, and not diluted by the pixels that returned nothing.

    55% of the returns are at 150 mm and 45% at 300 mm: the mean is 217.5 mm
    (too far) and the median is 150 mm. Four fifths of the frame returned
    nothing; counted as zeros they would drag the median to 0 mm.
    """
    panel.show_frame(frame_of((150, 27_500), (300, 22_500)))

    assert panel._distance_label.text() == "DISTANCE — IN RANGE  (150 mm)"


def test_the_line_follows_the_scanner_from_one_frame_to_the_next(panel: DepthPanel) -> None:
    seen = []
    for millimetres in (150, 250, 150, 80, 150):
        panel.show_frame(frame_at(millimetres))
        label = panel._distance_label
        seen.append((label.text().split("  ")[0], label.styleSheet() == gui.LOUD_RETURN_STYLE))

    assert seen == [
        ("DISTANCE — IN RANGE", False),
        ("DISTANCE — TOO FAR", True),
        ("DISTANCE — IN RANGE", False),
        ("DISTANCE — TOO CLOSE", True),
        ("DISTANCE — IN RANGE", False),
    ]


def test_the_line_is_written_once_per_displayed_frame_and_restyled_only_on_a_new_verdict(
    panel: DepthPanel, qt_app: QApplication, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The preview's own cadence and no faster: no timer, no second writer."""
    label = panel._distance_label
    writes: list[tuple[str, str]] = []
    set_text, set_style = label.setText, label.setStyleSheet

    def spy_text(text: str) -> None:
        writes.append(("text", text))
        set_text(text)

    def spy_style(style: str) -> None:
        writes.append(("style", style))
        set_style(style)

    monkeypatch.setattr(label, "setText", spy_text)
    monkeypatch.setattr(label, "setStyleSheet", spy_style)

    for _ in range(3):
        panel.show_frame(frame_at(250))
    qt_app.processEvents()  # nothing else may write the line between frames
    panel.show_frame(frame_at(150))
    qt_app.processEvents()

    assert [kind for kind, _ in writes].count("text") == 4
    assert [style for kind, style in writes if kind == "style"] == [
        gui.LOUD_RETURN_STYLE,
        gui.DISTANCE_STYLE,
    ]


def test_the_run_boundaries_put_the_idle_sentence_back(panel: DepthPanel) -> None:
    label = panel._distance_label
    assert label.text() == gui.DISTANCE_IDLE_TEXT  # before any frame at all
    assert label.styleSheet() == gui.DISTANCE_STYLE

    panel.show_frame(frame_at(250))
    assert label.styleSheet() == gui.LOUD_RETURN_STYLE
    panel.end_run()

    assert label.text() == gui.DISTANCE_IDLE_TEXT
    assert label.styleSheet() == gui.DISTANCE_STYLE
    assert label.toolTip() == ""
    # The next run's first frame restyles even though its verdict is the same.
    panel.show_frame(frame_at(250))
    assert label.styleSheet() == gui.LOUD_RETURN_STYLE


def test_a_late_frame_from_an_ended_run_does_not_bring_the_readout_back(
    panel: DepthPanel,
) -> None:
    panel.begin_run()
    deliver = panel.frame_slot()
    deliver(frame_at(250))
    assert panel._distance_label.text().startswith("DISTANCE — TOO FAR")

    panel.end_run()
    deliver(frame_at(250))  # still in flight when the run ended

    assert panel._distance_label.text() == gui.DISTANCE_IDLE_TEXT
    assert panel._distance_label.styleSheet() == gui.DISTANCE_STYLE


def test_the_distance_line_sits_directly_above_the_rotation_line(panel: DepthPanel) -> None:
    layout = panel.panel.layout()
    assert layout is not None
    distance = layout.indexOf(panel._distance_label)
    assert distance >= 0
    assert layout.indexOf(panel._speed_label) == distance + 1
    assert panel._distance_label.wordWrap()


def test_the_log_records_a_change_of_verdict_and_not_a_line_per_frame(
    panel: DepthPanel, caplog: pytest.LogCaptureFixture
) -> None:
    with caplog.at_level("INFO", logger=gui.LOG.name):
        for millimetres in (150, 150, 250, 250, 250, 150):
            panel.show_frame(frame_at(millimetres))

    said = [
        (record.levelname, record.getMessage())
        for record in caplog.records
        if record.getMessage().startswith("distance:")
    ]
    assert [level for level, _ in said] == ["INFO", "WARNING", "INFO"]
    assert said[1][1] == (
        f"distance: too far - median depth 250 mm against a working range of "
        f"{ENVELOPE_NEAR:.0f}-{ENVELOPE_FAR:.0f} mm"
    )


# -- the same line through the harness windows --------------------------------


class DistanceWindow(PreviewWindow):
    """The preview harness with the distance line wired to its depth slot.

    The harness records the frames that reach its slot and draws none of them.
    This one also hands each to the REAL distance readout, so what arrives
    through the real :meth:`~scanner3d.gui.ScannerWindow._frame_slot` - run
    identity and all - ends up in the harness's stand-in label.
    """

    def _show_frame(self, raw: bytes) -> None:
        super()._show_frame(raw)
        ScannerWindow._show_distance(cast(ScannerWindow, self), render_packed_frame(raw).stats)


def test_the_harness_slot_sets_the_label_and_the_run_end_clears_it() -> None:
    window = DistanceWindow()
    window._begin_depth_run()
    deliver = window._frame_slot(window._depth_run)

    deliver(frame_at(150))
    assert window._distance_label.text == "DISTANCE — IN RANGE  (150 mm)"
    assert window._distance_label.style == gui.DISTANCE_STYLE

    deliver(frame_at(250))
    assert window._distance_label.text == f"DISTANCE — TOO FAR  (250 mm; works at {SPAN})"
    assert window._distance_label.style == gui.DISTANCE_WARNING_STYLE
    assert len(window.frames) == 2

    window._end_depth_run()
    assert window._distance_label.text == gui.DISTANCE_IDLE_TEXT
    assert window._distance_label.style == gui.DISTANCE_STYLE
    assert window._distance_label.tooltip == ""

    deliver(frame_at(250))  # a stale delivery: dropped before it can reach the line
    assert window._distance_label.text == gui.DISTANCE_IDLE_TEXT
    assert len(window.frames) == 2


@pytest.mark.parametrize("boundary", ["_begin_depth_run", "_end_depth_run"])
@pytest.mark.parametrize("kind", ["preview", "capture"])
def test_both_harness_windows_clear_the_distance_line_at_either_run_boundary(
    kind: str, boundary: str
) -> None:
    window: PreviewWindow | CaptureWindow = (
        PreviewWindow() if kind == "preview" else CaptureWindow(frames=1)
    )
    ScannerWindow._show_distance(
        cast(ScannerWindow, window), render_packed_frame(frame_at(250)).stats
    )
    assert window._distance_label.style == gui.DISTANCE_WARNING_STYLE

    getattr(window, boundary)()

    assert window._distance_label.text == gui.DISTANCE_IDLE_TEXT
    assert window._distance_label.style == gui.DISTANCE_STYLE
    assert window._said_distance == ""
