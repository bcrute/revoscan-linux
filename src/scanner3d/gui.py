"""A window you can point at an object and get a scan out of.

Why this exists
---------------
Everything this project can do was, until now, reachable only by typing a
command with the right arguments in the right order. The person holding the
scanner is standing at a turntable deciding where to point it next, and asking
them to alt-tab to a terminal to find out how the capture is going is asking
them to do the one thing the situation does not allow.

Three views, because there are three different questions
--------------------------------------------------------
COLOUR answers "is the object where I think it is" - the framing question, and
the reason the vendor's own software shows this camera rather than the depth
one while you position. It runs DURING a capture as well as before one, because
the four minutes of a sweep is precisely when the question keeps being asked.
The RGB camera returns nothing unless a depth stream is already running, so it
is started by the first delivered depth frame and stopped with that stream.

DEPTH answers "is the scanner actually seeing it" - an object can be perfectly
framed and still return almost nothing, if it is too close, too far, too shiny
or too dark. It shows every COMPLETE frame the scanner delivers, whatever the
decimation is set to: how often a picture reaches a screen and how often a frame
is written and aligned are two different questions, and answering the first one
with the second made a capture at decimate 3 look like a scanner running at a
third of its real rate. Only the saving, the deprojection and the alignment are
thinned; an incomplete delivery is still shown to nobody.

MODEL answers "what have I actually got" - the accumulated cloud, turnable,
with the under-scanned parts in soft red and the frame that has just arrived
lifted towards white on top of that meaning. This is the one that decides
whether a capture was worth the four minutes, so it gets the space; the other
two are glanced at rather than studied. It re-frames itself only at a boundary -
a new capture, a registered reconstruction - so an update that adds a frame
looks like an addition instead of being normalised back to the same apparent
size with the operator's own pan thrown away.

A third question, "is my rotation speed sensible", is answered by the travel
readout. It reports how far the surface moves between frames rather than an
angle, because a small object turning fast moves its surface less than a large
one turning slowly, and it is the millimetres that alignment cares about.

Above it, the distance readout answers "am I inside the range the sensor works
in": the median depth of the frame's valid pixels in millimetres, in the
panel's warning colour once it is too near or too far. It exists because every
capture on disk before 2026-10-15 was taken outside that range and nothing in
this window said so.

Reconstruct is where a capture becomes files
--------------------------------------------
Capture writes raw frames and nothing else. Reconstruct reads a folder of them -
the INPUT, which is what its chooser asks for - registers every one, and writes a
fresh folder beside them holding the registered point cloud, the same surface as
a PLY mesh and an OBJ, and a record naming all three with their lengths, their
digests, the axis convention and everything none of it establishes. The model
reaches the screen only once those files exist, because a picture is the wrong
thing to be the only evidence that a scan can be opened somewhere else.

Everything shown and everything written is in one upright right-handed frame -
:data:`~scanner3d.reconstruction_export.UPRIGHT_FROM_OPTICAL`, a half turn of
the depth camera's optical frame about x. Depth coordinates put +y DOWN the
image, which is correct for a camera and upside down in every viewer, this one
included. The rotation is applied at the seam between measuring and showing:
raw frames, deprojection, poses and scoring never see it, and the exported
record states it so a consumer can undo it exactly.

What this does NOT do
---------------------
The live model shown DURING a capture is a preview built from chained
alignment only. It has no loop closure, so it drifts, and on a real sweep that
drift reached 65 degrees over one revolution while every internal metric
looked healthy. Treat it as "have I pointed the scanner at that yet", never as
a measure of quality. The number that can be trusted comes from Reconstruct,
which scores against evidence it was not allowed to fit.

It is also deliberately INCOMPLETE. It is rebuilt from a fixed number of frames
sampled across the whole sweep rather than from every frame aligned so far, so
a rebuild two hundred frames in costs what one forty frames in cost. Every frame
is still on disk at full length, and Reconstruct still reads all of them.

Nothing frequent is queued to the window
----------------------------------------
Depth frames, colour frames, the saved-frame count and the model all cross to
the GUI through a one-slot channel that replaces its contents rather than
queueing them. A window that falls behind therefore skips to the newest of each
instead of working through a backlog of pictures that were true several seconds
ago.

That backlog is a risk this corrects, not a diagnosis it proves. The owner's
2026-08-26 report - the model updating two or three times and then sitting
still - is consistent with it, and offline replay of that capture ruled out the
scanner, the frames on disk and the geometry; but no trace of that run's event
loop was ever taken, so the queue is not established as its sole cause. What
IS established is that an unbounded producer wins against any consumer
eventually. The produced/applied/superseded lines in the log are what a second
physical report can be answered with.

Long work runs on worker threads, and every long job can be stopped. A window
that freezes during a four-minute capture looks crashed; a capture that cannot
be abandoned means noticing a mistake in the first ten seconds and having to
watch the remaining four minutes anyway.

Stop stops, and stays stopped
-----------------------------
Stopping a capture is a request the job honours at the next safe boundary -
after the current buffer has gone back to the driver, because a callback that
raises skips that hand-back and this hardware answers a buffer held at teardown
by re-enumerating. So Stop is never instant, and it is never a lie either: the
capture ends, the frames already written stay written, and the live view is NOT
put back up. A capture that answered Stop by restarting the preview stream is
what the owner saw on 2026-08-26, and from outside the process it is
indistinguishable from the button doing nothing at all.

A capture that reaches its own end still resumes the preview it interrupted,
because that is the view you want next when a scan finishes on its own terms.
"""

from __future__ import annotations

import json
import math
import os
import re
import sys
import threading
import time
import traceback
from collections import Counter, deque
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import CancelledError, Executor, Future
from contextvars import ContextVar
from dataclasses import dataclass, field, replace
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING, Any, Final, cast

import numpy as np
from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtGui import QAction, QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QToolBar,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from scanner3d import depth_exposure, preparation
from scanner3d.cadence import REFUSAL_REASON, CadenceController
from scanner3d.capture_sequence import (
    FRAME_GLOB,
    TRACKING_LOSS_RECORD_NAME,
    TRACKING_LOSS_STREAK,
    CaptureSequenceUnreadable,
    frame_times,
    read_capture_sequence,
)
from scanner3d.cloud_viewer import CloudViewer
from scanner3d.config import (
    CAPTURES_DIR_ENV_VAR,
    GUI_CAPTURE_COMMAND,
    CaptureDirUnavailable,
    ConfigFileUnreadable,
    ConfigWriteRefused,
    allocate_capture_dir,
    captures_dir_source,
    config_path,
    configured_captures_dir,
    configured_depth_band,
    effective_depth_exposure_ms,
    effective_depth_frame_time_ms,
    resolve_serial,
    set_captures_dir,
    set_depth_band,
    set_depth_exposure_ms,
    validate_capture_name,
)
from scanner3d.coverage import coverage_map
from scanner3d.depth_exposure import FRAME_TIME_US as POWER_ON_FRAME_TIME_US
from scanner3d.depth_exposure import MIN_DELIVERIES as EXPOSURE_MIN_DELIVERIES
from scanner3d.depth_exposure import (
    POWER_ON_EXPOSURE_US,
    QUIET_STOP_S,
    SETTLE_DELIVERIES,
    SETTLE_SECONDS,
    TIMINGS_US,
    DepthExposureRefused,
    DepthExposureSession,
    DeviceSeams,
    IdentityWitness,
    Restoration,
    UsbIdentityUnavailable,
)
from scanner3d.depth_exposure import RECORD_NAME as EXPOSURE_RECORD_NAME
from scanner3d.depth_exposure import STREAM_BUFFERS as EXPOSURE_STREAM_BUFFERS
from scanner3d.depth_plausibility import (
    ENVELOPE_FAR,
    ENVELOPE_NEAR,
    StaticRegionTracker,
    depth_profile,
    locate_cluster,
    plausibility,
)
from scanner3d.discovery import find_scanners
from scanner3d.errors import ScannerError
from scanner3d.feature_search import FeatureCloud, unavailable_reason, view_cloud
from scanner3d.geometry import Rigid
from scanner3d.logs import configure as configure_logging
from scanner3d.logs import get_logger, timed
from scanner3d.mesh import Mesh
from scanner3d.metric_correction import calibration_source_statement
from scanner3d.pipeline import travel_verdict
from scanner3d.preparation import (
    DepthBand,
    DepthBandUnusable,
    FusionFrame,
    FusionMaskSummary,
    PreparationSummary,
    PreparedCloud,
    ensure_depth_band,
    filter_statement,
    mask_support_band,
)
from scanner3d.preview_provenance import (
    RAW_DEPTH_PROVENANCE,
    ModelPicture,
    ProvenanceUnusable,
    SurfaceEvidence,
    SurfaceKind,
    model_provenance,
    surface_control,
    surface_summary,
)
from scanner3d.project import (
    FRAME_TIMES_KEY,
    PROJECT_NAME,
    PROJECT_SUFFIX,
    ProjectError,
    adopt_capture,
    capture_depth_band,
    capture_frame_times,
    record_reconstruction,
    resolve_capture_input,
    update_capture,
    write_project,
)
from scanner3d.reconstruction_export import (
    RECORD_NAME,
    TILED_ABOVE_VOXEL,
    ReconstructionExport,
    export_reconstruction,
    upright_pose,
)
from scanner3d.reconstruction_readiness import ReconstructionRefused
from scanner3d.relocalize import (
    MAX_TENTATIVE_BYTES,
    MAX_TENTATIVE_FRAMES,
    MIN_TENTATIVE_FRAMES,
    LocalEdge,
    Relocalization,
    bounded_reference,
    evidence_summary,
    local_chain_gates,
    placement_agreement,
    relocalize,
)
from scanner3d.return_health import (
    COLLAPSING,
    NO_RETURNS,
    SEVERELY_SPARSE,
    ReturnHealthTracker,
    spatial_summary,
)
from scanner3d.turntable import (
    TurntableNotDetected,
    TurntableRegistration,
    TurntableUnusable,
    register_turntable,
)
from scanner3d.v4l2_stream import (
    CALLER_STOP_REASON,
    MAX_DURATION_S,
    MAX_FRAMES,
    Cadence,
    FrameRecord,
    StreamDeviceNotReady,
    StreamResult,
    wait_for_capture_access,
)
from scanner3d.viewer import FrameStats

if TYPE_CHECKING:
    from scanner3d.depth_metric import DepthUnitAssumption
    from scanner3d.pipeline import SweepReconstruction
    from scanner3d.v4l2_stream import StreamControl

#: The only frame geometry this scanner's depth mode produces. Named here
#: rather than imported so the window does not depend on another module's
#: private surface for a number the hardware fixes.
FRAME_WIDTH: Final = 640
FRAME_HEIGHT: Final = 400

#: Keep every depth frame so a handheld scan retains overlap through starts,
#: stops and accelerations. Automatic spacing remains available as an opt-in.
DEFAULT_DECIMATE: Final = 1

#: The depth controls' range, in the deprojection's scale. Wide enough for any
#: standoff this scanner can focus at; the sensor's own interval sits inside.
DEPTH_BAND_MIN: Final = 20
DEPTH_BAND_MAX: Final = 1000

DEPTH_BAND_TOOLTIP: Final = (
    "Keep only depths inside this interval when registering - for the live\n"
    "preview, for tracking during a capture, and for Reconstruct. State the\n"
    "interval the SUBJECT occupies, not the sensor's range.\n\n"
    "Anything static in the room inside the interval - a bottle behind the\n"
    "turntable, the wall - registers as a second rigid body that does not\n"
    "turn with the subject, and the trajectory bends to fit both without any\n"
    "closure score noticing. Measured with the subject 215 mm out, 130 to 275\n"
    "made every frame agree; the sensor's own 60 to 300 did not."
)

REMEMBER_BAND_TOOLTIP: Final = (
    "Record the interval to the left in the config file, so the command line\n"
    "and the next session use it too. Until then it applies to this window only."
)

# -- the capture's depth exposure -------------------------------------------
#
# Which stream it applies to, and why only that one
# --------------------------------------------------
# The window runs three kinds of depth stream, and each is its own
# ``stream_frames`` call with its own open and close: the PREVIEW (one stream
# until it is stopped, colour pumped alongside), the CAPTURE (a separate
# stream opened after the preview has been asked to stop, and closed by its
# frame count, its duration, Stop or an error), and nothing else - Pause and
# Resume change what the capture's callbacks do with frames and never close
# its stream, and Reconstruct reads files and opens no device at all.
#
# A shorter exposure applies to the CAPTURE's stream alone, because the
# capture's frames are the only ones that become a scan. Every control goes on
# that stream's own descriptor while it is streaming - the write and its
# readback at its first complete delivery, the 20 ms restore before its
# STREAMOFF on every way out - through the ``stream_control`` and
# ``before_streamoff`` hooks :mod:`scanner3d.depth_exposure` was proven with.
# The preview is never touched: shortening it too would put controls either
# side of the preview's own close, which is the hazard below, for frames that
# are thrown away.
#
# The hazard: a control transfer sent shortly after ANY stream closes hung this
# unit's USB stack (2026-09-11; a physical replug). The capture's stream opens
# moments after the preview's closes, so a shorter-exposure capture first waits
# for the preview to be completely gone - its depth stream and its colour
# grabber's RGB streams - and only then starts the session's six-second quiet
# window, which must end in two seconds of one stable USB identity before the
# baseline is read. For the same reason the colour camera is not pumped during
# a shorter-exposure capture at all: the grabber opens and closes an RGB stream
# about twice a second, and nothing proves a control safe beside that - which
# is why ``scanner3d sweep`` refuses ``--rgb`` with ``--exposure-ms``. At 20 ms
# none of this happens: no session, no wait, no control, colour as before.

#: The depth exposures the window offers, longest first: every whole
#: millisecond :func:`scanner3d.depth_exposure.requested_exposure_us` accepts,
#: so the control can never hold a value the session would refuse. The first
#: is the scanner's own power-on 20 ms, which sends no control of any kind.
DEPTH_EXPOSURE_CHOICES_US: Final = tuple(sorted(TIMINGS_US, reverse=True))

DEPTH_EXPOSURE_TOOLTIP: Final = (
    "How long the depth camera exposes each frame of a CAPTURE.\n\n"
    "20 ms is the scanner's own power-on value: nothing is sent to the scanner\n"
    "and the capture runs exactly as it always has. On white or light parts\n"
    "20 ms saturates and leaves a fringe-shaped bias of about 0.5 mm in every\n"
    "frame; 10 ms removes most of it. Dark parts may still want 20 ms.\n\n"
    "A shorter value adds about 10 seconds either side of the capture. The\n"
    "window waits for the scanner to settle after the preview closes and reads\n"
    "its timing; writes the exposure on the capture's own stream at its first\n"
    "frame and reads it back; discards the next 12 frames and 1 s; and before\n"
    "that stream stops - however it stops - writes 20 ms back and reads it\n"
    "back, then checks it once more after the scanner has settled.\n\n"
    "The preview always runs at 20 ms, and the colour camera is off for the\n"
    "whole of a shorter-exposure capture. Fixed while a capture is running."
)

REMEMBER_EXPOSURE_TOOLTIP: Final = (
    "Record the depth exposure to the left in the config file, so the next\n"
    "session opens on it. Until then it applies to this window only.\n"
    "This application and `scanner3d sweep` both read the file (sweep's\n"
    "--exposure-ms wins); with nothing recorded, both use 10 ms."
)

#: The words on the button that acknowledges a failed restoration. Named so the
#: refusal that sends the operator to it quotes it exactly.
EXPOSURE_ACKNOWLEDGE_TITLE: Final = "Scanner unplugged and replugged"

EXPOSURE_ACKNOWLEDGE_TOOLTIP: Final = (
    "Press this only after unplugging the scanner and plugging it back in.\n\n"
    "Power-cycling is what returns its exposure to the 20 ms it starts with.\n"
    "Nothing is sent to the scanner to check: a 20 ms capture reads nothing\n"
    "from it, which is exactly why captures are held until you say so.\n\n"
    "The hold is remembered across restarts. This button only looks at the USB\n"
    "bus: it releases the hold once the scanner is attached and has been\n"
    "enumerated again since the failure, and refuses if it has not been."
)

#: The file that carries a failed restoration across restarts, beside the config
#: file: the one per-user place this application already keeps state.
EXPOSURE_LATCH_NAME: Final = "depth-exposure-latch.json"
EXPOSURE_LATCH_SCHEMA: Final = 1

#: The banner a failed restoration raises above the views. The error colour of
#: the status card, and larger, because the next capture's frames are what is
#: at stake and the action - a replug - is one only the operator can take.
EXPOSURE_ALERT_STYLE: Final = (
    "font-size:14pt; font-weight:bold; padding:8px; color:#ffffff; "
    "background:#cf222e; border-radius:4px;"
)

#: What the colour panel says while a shorter-exposure capture runs without it.
COLOUR_OFF_FOR_EXPOSURE: Final = (
    "colour camera off during a shorter-exposure capture\n(its streams would close beside "
    "the exposure controls)"
)

SCAN_STATUS_EXPOSURE_SOURCE: Final = "exposure"

#: The name every colour grabber thread carries, so a capture that is about to
#: send controls can ask whether one is still streaming from the scanner.
COLOUR_THREAD_NAME: Final = "colour-pump"

#: How long a shorter-exposure capture waits for the preview it replaced to be
#: completely gone - its depth stream closed AND its colour grabber ended -
#: before the quiet window that precedes the first control may begin. The
#: preview's own teardown can take a colour grab's 8 s capture deadline plus
#: :data:`COLOUR_STOP_TIMEOUT_S`, so this outlasts both.
PREVIOUS_STREAM_CLOSE_S: Final = 20.0

#: How long a wait the operator can cut short sleeps between looks at Stop. A
#: quarter of a second answers Stop at once as far as a person can tell, and is
#: a twenty-fourth of the longest wait it slices: the six-second quiet window.
STOP_POLL_S: Final = 0.25

#: How long closing the window waits for a capture that shortened the exposure
#: to put it back: the stream noticing the stop, the restore and its readback
#: in the stream, the six-second quiet boundary, the final readback and two
#: seconds of identity watching - about 15 s when nothing goes wrong. An
#: ordinary capture still gets the four seconds every worker gets.
EXPOSURE_CLOSE_WAIT_MS: Final = 60_000

#: Delivered-frame budget for one capture: a little over four minutes at the
#: measured 4.6 fps, enough for two full revolutions.
DEFAULT_FRAMES: Final = 1250

#: SUCCESSFUL ALIGNMENTS between live-coverage refreshes.
#:
#: Counted in alignments rather than in saved frames because the refresh is
#: built out of aligned clouds and nothing else. Keying it to saved frame
#: numbers meant a frame that failed to align at frame 12 or 24 skipped that
#: refresh entirely and the model sat still for the next two dozen frames with
#: no explanation - which is what the owner saw on 2026-08-26.
#:
#: Four, and no longer twelve, because the owner's 15:50:53 run MEASURED what
#: twelve costs: eight live models, produced at 3, 15, 27, 39, 51, 63, 75 and 87
#: aligned frames, every one of them applied and none superseded or dropped.
#: That is a picture that changes once every 8-9 seconds, which over a
#: four-minute sweep is a view the operator cannot tell from a stalled one. The
#: same run also measured what a rebuild costs now that it is bounded - 0.008 s
#: to 0.175 s, against the roughly 0.7 s each aligned frame takes - so the host
#: has room to spare and the limit was never compute. At four the same run would
#: have refreshed roughly every 2-3 seconds.
COVERAGE_EVERY: Final = 4

#: Aligned clouds needed before the model is worth drawing at all. Below this
#: the coverage grid has too few observations for its "needs more scanning"
#: judgement to mean anything, and drawing one or two frames as a model invites
#: exactly the wrong conclusion about a scan that has barely started.
MIN_COVERAGE_CLOUDS: Final = 3

#: How the depth panel's return-health line looks when there is nothing wrong:
#: no text, no colour, no space taken from the picture above it.
QUIET_RETURN_STYLE: Final = "font-size:13pt; font-weight:bold; padding:2px;"

#: ...and when there IS. Amber rather than the clipping banner's red, because
#: these are two different problems and an operator who has learned that red
#: means "the object is running off the edge" must not have to re-read it. Loud
#: enough to be unmissable beside the image, and still just a label: it takes no
#: click, no focus and no key press away from someone holding the scanner.
LOUD_RETURN_STYLE: Final = (
    "font-size:13pt; font-weight:bold; padding:6px; color:#ffffff; background:#8a4b00;"
)

#: How the depth panel's distance line looks while the scanner is inside its
#: working range: the rotation readout's weight and no colour of its own. Padded
#: as the warning is, so the line is the same height on either side of the
#: limit - a line that grew eight pixels each time the median crossed it would
#: shove the picture above it up and down for as long as someone hovered there.
DISTANCE_STYLE: Final = "font-size:13pt; font-weight:bold; padding:6px;"

#: ...and outside it: the look the return-health and plausibility lines already
#: use for a warning, so the panel has one warning colour rather than three.
#: This window has no clipping warning of its own to borrow it from - that
#: banner is the viewer's, in red - and :data:`LOUD_RETURN_STYLE` says why the
#: panel's warnings are not red.
DISTANCE_WARNING_STYLE: Final = LOUD_RETURN_STYLE

#: What the distance line says before a run's first frame and after its last.
DISTANCE_IDLE_TEXT: Final = "distance: waiting for depth"

#: The distance line's verdicts, as :class:`DistanceReadout` carries them.
DISTANCE_IN_RANGE: Final = "in range"
DISTANCE_TOO_CLOSE: Final = "too close"
DISTANCE_TOO_FAR: Final = "too far"
DISTANCE_NO_DEPTH: Final = "no depth"

#: How both provenance lines look: the one under the depth image and the one
#: under the model. Quiet - this is not a warning and there is nothing to act on
#: - but always present and never hidden behind a hover, which is the whole
#: point of it. One style for both, because they answer the same question about
#: two pictures and reading them as a pair is how the two are told apart.
PROVENANCE_STYLE: Final = "font-weight:bold; color:#3b4252; padding:2px;"

#: The primary status card has one vocabulary across capture, depth and
#: tracking.  The title carries the colour; the two lines below it stay plain
#: so the operator can read the action without decoding a paragraph.
SCAN_STATUS_STYLES: Final[dict[str, str]] = {
    "idle": (
        "font-size:17pt; font-weight:bold; padding:8px; color:#30363d; "
        "background:#eaeef2; border-radius:4px;"
    ),
    "info": (
        "font-size:17pt; font-weight:bold; padding:8px; color:#ffffff; "
        "background:#0969da; border-radius:4px;"
    ),
    "ok": (
        "font-size:17pt; font-weight:bold; padding:8px; color:#ffffff; "
        "background:#1a7f37; border-radius:4px;"
    ),
    "warning": (
        "font-size:17pt; font-weight:bold; padding:8px; color:#ffffff; "
        "background:#9a6700; border-radius:4px;"
    ),
    "error": (
        "font-size:17pt; font-weight:bold; padding:8px; color:#ffffff; "
        "background:#cf222e; border-radius:4px;"
    ),
}

SCAN_STATUS_CAPTURE_SOURCE: Final = "capture"
SCAN_STATUS_TRACKING_SOURCE: Final = "tracking"
#: Which piece of a capture scanned in pieces is being written, and whether it
#: is joined yet (since 2026-09-30). Below a tracking warning, above "tracking OK".
SCAN_STATUS_PIECE_SOURCE: Final = "piece"
SCAN_STATUS_DEPTH_SOURCE: Final = "depth"
SCAN_STATUS_MOTION_SOURCE: Final = "motion"

IDLE_SCAN_STATUS_TITLE: Final = "READY"
IDLE_SCAN_STATUS_SUMMARY: Final = "No scan is running."
IDLE_SCAN_STATUS_ACTION: Final = "Frame the object in Preview, then start a capture."

#: How many failures of one live-preview stage are reported individually before
#: the rest are summarised. A capture delivers frames at about 4.6 fps, so a
#: stage that fails on every frame would write thousands of identical lines into
#: a log whose whole purpose is being readable after the fact. The first few
#: carry the reason; the summaries prove it never recovered.
FAILURES_REPORTED: Final = 3

#: How often to restate a live-preview failure once it has stopped being news.
FAILURE_SUMMARY_EVERY: Final = 25

#: Points kept per cloud for the live preview. Low on purpose: this estimate is
#: thrown away and recomputed properly by Reconstruct.
PREVIEW_POINTS: Final = 900

#: What the Reconstruct toolbar action is CALLED, and what it says when hovered.
#:
#: Constants rather than literals inside the toolbar builder, because the wording
#: is the part of this action that has to be right: it both READS a folder and
#: CREATES one, and an operator who reads "Reconstruct..." and is then shown a
#: folder chooser has every reason to think they are being asked where to put
#: the output. Naming them here is also what makes the wording assertable
#: without a Qt toolbar, which is the only way it gets checked at all.
RECONSTRUCT_TITLE: Final = "Reconstruct + export..."
RECONSTRUCT_TOOLTIP: Final = (
    "Turn a capture you have already taken into files you can open elsewhere.\n\n"
    f"You are asked to pick the scan's project file, {PROJECT_NAME}, which sits\n"
    "beside the CAPTURED FRAMES to read - the input. Every frame is registered,\n"
    "and then a NEW folder is created inside the capture holding the registered\n"
    "point cloud (PLY), the surface as a mesh (PLY and OBJ), and a record naming\n"
    "all three with their checksums and what they do not establish; the project\n"
    "file then lists that folder too.\n\n"
    "An older capture that has no project file yet: pick any of its frames and\n"
    "one is written beside them first. An earlier reconstruction of the same\n"
    "capture is never overwritten: each run makes its own folder.\n"
    "Cancelling the chooser writes nothing."
)

#: The folder chooser's own caption, for the same reason and asserted with it.
RECONSTRUCT_DIALOG_CAPTION: Final = (
    f"Choose the scan's project file ({PROJECT_NAME}) - the captured frames to reconstruct (input)"
)

#: The chooser's filter: project files first, then anything, so an older
#: capture can be picked by one of its frames.
RECONSTRUCT_DIALOG_FILTER: Final = f"Scan project (*{PROJECT_SUFFIX});;All files (*)"

#: Points kept per frame when Reconstruct reads a capture back off disk.
#:
#: Re-exported from :mod:`scanner3d.preparation`, which owns it now: the window
#: and ``scanner3d reconstruct`` both thin to it, and the value being one
#: constant instead of two matching literals is what keeps them reconstructing
#: the same capture the same way. The name stays here because this module's
#: readers and tests reach for it here.
#:
#: What it does NOT reach is the exported surface. That mesh is fused by
#: :mod:`scanner3d.tsdf` from the ORIGINAL full-length Y16 frames - the same
#: bytes that were read off disk, at the poses the registration accepted - so
#: the thinning here bounds what registration costs and what the cloud file
#: holds, and no decimated point is what the object's shape was decided from.
#: The live preview's own bounds (:data:`LIVE_MODEL_CLOUDS`,
#: :data:`LIVE_MODEL_POINTS`) are not applied to any of it.
RECONSTRUCT_POINTS: Final = preparation.RECONSTRUCT_POINTS

#: How often the reconstruct job restates what preparation is doing to the
#: frames it is reading. The read loop already reports its progress every 25
#: frames; the filter line rides the same cadence rather than adding one of its
#: own, so a long sweep does not turn the log into a per-frame filter report.
#:
#: What every frame was actually PUT through is no longer a constant here. It is
#: assembled by :func:`scanner3d.preparation.filter_statement` from what the run
#: did, because both filters in that path can withdraw and a fixed sentence
#: saying they ran would be wrong for whichever frames they did not act on.
PREPARATION_PROGRESS_EVERY: Final = 25

#: Voxels the fused field the exported mesh is extracted from may occupy, and so
#: - with the placed extent - the resolution that surface is recovered at.
#:
#: 128^3, the same voxel count the occupancy grid this replaced was allowed, and
#: an eighth of :data:`scanner3d.tsdf.MAX_VOXELS`. Deliberately below that
#: ceiling: the field costs eight bytes a voxel and EVERY frame of a capture is
#: projected into all of them, so the module ceiling would be eight times both
#: numbers below for a resolution finer than the depth image supports at this
#: working distance.
#:
#: Measured on this machine over a synthetic 20-unit sphere at 90, whose placed
#: extent lands the walk on a 126x126x126 field of 2000376 voxels at voxel
#: 0.339: 15.3 MiB of field, 0.096 s to fuse one 512000-byte frame into it - so
#: about 9.6 s over a hundred-frame capture - and 0.428 s to extract the surface
#: from eight fused views. That is against a registration of the same capture
#: that takes minutes. NOT measured on a real capture; the numbers are the
#: arithmetic's cost, not the scanner's.
#:
#: A caller may lower it and nothing may raise it. Named here rather than left
#: to the default so that the number the record reports is a decision this
#: window made.
RECONSTRUCT_VOXEL_BUDGET: Final = 128 * 128 * 128

#: The budget the export judges a part's size at when deciding to fuse it in
#: blocks (docs/roadmap.md, the tiled field's second attempt). Bound once, when
#: this module loads, so a test that lowers :data:`RECONSTRUCT_VOXEL_BUDGET` for
#: speed still has its small scene judged as the small scene it is.
TILING_REFERENCE_BUDGET: Final = RECONSTRUCT_VOXEL_BUDGET

#: Where the numbers that turned samples into coordinates came from, for the
#: provenance of everything Reconstruct exports. Named here beside the loader
#: that actually applies them, so the claim in the file cannot describe a
#: different record from the one the points came through.
CALIBRATION_SOURCE: Final = calibration_source_statement()

#: Aligned frames the live model is built from, however many have been aligned.
#: A rebuild that uses EVERY frame so far costs more the longer the capture runs
#: - measured at 0.008 s over 3 frames and 0.200 s over 51, on a sweep that
#: keeps going for hundreds - and produces a payload that grows with it. Both
#: are wrong for a picture that is thrown away and rebuilt a dozen frames later.
#: Sampling a fixed number of them spread across the whole sweep makes the cost
#: and the size flat, and :func:`_sample_span` is what keeps "spread across the
#: whole sweep" from degenerating into "the beginning" or "the end".
#:
#: This bounds the PREVIEW only. Reconstruct reads every frame off disk and is
#: not affected by anything here.
LIVE_MODEL_CLOUDS: Final = 40


#: Keep a costly point-cloud refresh from consuming the capture thread.
#: After each build, allow at least three times its cost before the next one.
#: No live mesh is built; offline reconstruction has its own surface path.
LIVE_MODEL_DUTY: Final = 0.25

#: How expensive a refresh has to have been before :data:`LIVE_MODEL_DUTY`
#: applies to it at all.
#:
#: A 50 ms refresh already spends a substantial part of the camera's measured
#: 221 ms average interval. The former 700 ms floor let model work repeatedly
#: stall full-rate handheld tracking before the duty limiter ever engaged.
LIVE_MODEL_REFRESH_FLOOR: Final = 0.05

#: Ceiling on the points in one live model, applied where the model is BUILT.
#: Below :data:`~scanner3d.cloud_view.MAX_RENDER_POINTS`, so the view never has
#: to throw any of it away: a payload the producer bounds is one that is never
#: assembled, copied across a thread boundary and held in full just to be
#: decimated at the far end.
LIVE_MODEL_POINTS: Final = 45_000

#: Points remain selected when an offline reconstruction makes a mesh available.
SURFACE_SELECTED_BY_DEFAULT: Final = False

#: How long a stopping stream waits for the colour grabber to notice. A grab
#: that has already begun holds the RGB node for up to its own 8 s deadline, and
#: the wait is bounded rather than absent so a normal stop does not race the
#: next run for that node. Nothing depends on it succeeding: a pump that is
#: still running has already been forbidden to touch the window, and its thread
#: is a daemon, so it can neither confuse the next capture nor hold the
#: application open.
COLOUR_STOP_TIMEOUT_S: Final = 10.0

#: The namespace this window claims under the captures folder. Inside it, each
#: capture gets a freshly created directory - named by whoever started the scan,
#: or dated when they left the name blank: this window writes frame_0000.raw
#: upward, so a second capture sharing a directory would overwrite the first
#: frame by frame. Defined in :mod:`scanner3d.config` so that ``scanner3d
#: config`` reports the same name this uses.
CAPTURE_PREFIX: Final = GUI_CAPTURE_COMMAND

#: Aligned frames a capture needs before Pause is offered at all.
#:
#: Pausing is only useful because the frames collected after it can be placed
#: against the model already accepted, and that model is the reference the
#: decision is made from. Below this there is not enough accepted surface for a
#: global search to mean anything, so the control is disabled rather than
#: offered and then refused - a button that is there and never works is worse
#: than one that arrives when it becomes usable.
#:
#: Eight, which at the default decimation is a couple of seconds of scanning and
#: enough of the object for :func:`~scanner3d.relocalize.bounded_reference` to
#: build a surface rather than a scatter.
MIN_PAUSE_REFERENCE_CLOUDS: Final = 8

#: Frames a wanted pause may wait for a boundary it can be taken at.
#:
#: A pause is only safe immediately after a frame that both reached disk AND
#: aligned, because the bridge is measured against that frame's pose and the
#: durable record relates it to the frame immediately before the segment. In
#: normal scanning the very next frame is such a boundary, so this is almost
#: never reached; it is here so that a run whose alignment has stopped working
#: answers a Pause with a refusal the operator can act on rather than with a
#: control that silently never engages.
#:
#: Larger than :data:`~scanner3d.capture_sequence.TRACKING_LOSS_STREAK`, and
#: that ordering decides which answer a waiting pause gets: three consecutive
#: alignment failures end the capture as a tracking loss before eight deferred
#: frames can accumulate, so a pause waiting through failing alignment is now
#: answered by the loss rather than by the refusal below. That is the stronger
#: answer - it names what is actually wrong instead of only what cannot be done
#: about it - and the refusal is still what answers a pause deferred by frames
#: skipped for any other reason.
PAUSE_BOUNDARY_GRACE: Final = 8

#: What the Pause toolbar action is called and what it says when hovered. Named
#: constants for the same reason Reconstruct's are: the wording is the part that
#: has to be right, and this is the only way it gets asserted without a toolbar.
#:
#: Two titles for one checkable action, because one word cannot describe both of
#: its states. A control still saying "Pause" over a paused capture is telling
#: the operator that pressing it pauses - which is what the owner read it as on
#: 2026-08-28 - so the words follow the state the CAPTURE published, and
#: :data:`RESUME_TITLE` appears only while that state is actually ``paused``.
PAUSE_TITLE: Final = "Pause"
RESUME_TITLE: Final = "Resume"
PAUSE_TOOLTIP: Final = (
    "Stop adding frames so you can pick the object up and put it down\n"
    "differently, then carry on into the same scan.\n\n"
    "While paused the camera views keep running so you can frame the new\n"
    "position, and NOTHING is written or added to the model, and this\n"
    "button becomes Resume.\n\n"
    "When you press Resume scanning carries on at once, as a new piece:\n"
    "every frame is written and tracked from the first one, and nothing\n"
    "waits. If the scanner recognises surface it has already scanned, the\n"
    "piece is joined to the rest while you scan; otherwise Reconstruct joins\n"
    "the pieces afterwards, and leaves out - and names - any piece it cannot\n"
    "place safely. Show the scanner some of the side already scanned together\n"
    "with the new one, across a corner: a piece that only shows a side never\n"
    "scanned, or a shape that would sit several ways, is left out rather\n"
    "than guessed.\n\n"
    "Available once enough of the piece being scanned has been tracked."
)

#: What the Pause action is called and says once tracking has been lost.
#:
#: The control cannot be left saying "Pause". Pause exists to let the operator
#: move the object and carry on into the SAME scan, and after a loss there is no
#: same scan to carry on into - the model is frozen and nothing this version has
#: can join what follows to it. So the action is disabled AND relabelled: a
#: disabled control still reading "Pause" says "not right now", and what is true
#: is "not at all, and Stop is what you want".
TRACKING_LOST_PAUSE_TITLE: Final = "Pause (tracking lost)"
TRACKING_LOST_PAUSE_TOOLTIP: Final = (
    "Unavailable: the scan has lost track of where the object is.\n\n"
    "Pause and Resume place new frames against the model already accepted,\n"
    "and that is exactly what has stopped working here.\n\n"
    "The scan keeps looking for the object by itself until it finds it or\n"
    "you press Stop. Move back so the scanner sees part of the object you\n"
    "have already scanned.\n\n"
    "Press Stop to end the scan. Every frame written before the loss is safe\n"
    "on disk either way."
)

# -- a search that does not give up by itself --------------------------------
#
# Until 2026-09-24 a recovery after a tracking loss was bounded exactly as an
# operator's Resume was: eight searches or 180 seconds, and then the loss stood
# and the capture wrote nothing more until Stop. On capture 20260924-144314 the
# second recovery spent its eight searches in five seconds (25 deliveries), and
# the owner scanned on for another fourteen into a capture that had stopped
# looking. What they asked for is the plain thing: keep looking until the
# object is found again or they press Stop. So a recovery now ends only on a
# published segment or on Stop, and what these bound is what the looking may
# COST and how OLD an answer may be - never how long the looking may last.
#
# On 2026-09-28 the owner asked the same of a Resume (capture 20260928-150210:
# its first Resume spent its eight searches in eleven seconds on held frames a
# false local link had split in two). A Resume now searches by exactly these
# rules and ends only on a published segment, a second Pause, or the capture
# ending - and both cut their held frames back to the newest run when those
# frames disagree about where they belong (``cut_chain``).
#
# Measured on this host (20260924-144314's own frames, replayed): a search
# takes 0.32-1.00 s, median 0.53 s, on the default (scipy) backend, 0.65 s on
# numpy and 5.1 s on pure python; deprojecting and chaining one held frame on
# the stream thread costs about 0.08 s, less than the 0.13 s an ordinary
# tracked frame costs. None of the relocalization's gates moved.
#
# Since 2026-09-28 a scipy search also runs the partial-overlap feature search
# (:mod:`scanner3d.feature_search`): 0.8-1.5 s, median 1.1 s, replaying that
# capture and 20260928-150210, 0.9-2.6 s, median 1.5 s, with the host loaded
# by other work, and 1.1-4.2 s, median 2.3 s, loaded twice as heavily; the
# model's feature cloud, 0.15-0.5 s, is built once per model. The bounds below
# were not moved for it: the slowest search seen is still inside the age an
# answer is trusted for.
#
# Since 2026-09-29 the same search, deciding exactly the same things, takes
# 0.3-0.4 s (docs/tracking-loss.md, "What a search costs"), and the model's
# feature cloud is built as a Resume or a recovery begins (``warm_model``).

#: The pace of a piece's live search (since 2026-09-30; written for the
#: automatic recovery, the names are kept).
#:
#: Share of the wall clock the searches may occupy, at most. The search runs on
#: its own thread, but a thread still contends for the interpreter lock with the
#: stream thread and the window, and searching back to back for minutes would
#: take half of every second from the previews to do it. After a search that
#: took ``d`` seconds the next one waits at least ``d * (1 / RECOVERY_SEARCH_DUTY - 1)``.
RECOVERY_SEARCH_DUTY: Final = 0.5

#: The least time between one search finishing and the next starting, however
#: quick the last one was: at most about one search a second on this host.
RECOVERY_SEARCH_MIN_GAP_S: Final = 0.5

#: The newest tracked frames of a piece its live search keeps in its window: a
#: search is made over a snapshot of the newest
#: :data:`~scanner3d.relocalize.MAX_TENTATIVE_FRAMES` of them - the size every
#: live search has been decided over - and the window is that many larger
#: again, so an acceptance's frames stay in it long enough for a later search
#: to share them and confirm it. Only clouds and poses are kept: every frame
#: is already on disk.
HELD_FRAMES: Final = 2 * MAX_TENTATIVE_FRAMES

#: Frames the search after an acceptance shares with it, at least, when the
#: window allows: its snapshot is the newest frames when those include this
#: many of the acceptance's, and otherwise starts this many frames before the
#: acceptance's newest (then fewer), still holding a frame tracked after the
#: acceptance's answer came back.
CONFIRM_SHARED_FRAMES: Final = 3


#: The rule a piece is joined LIVE under, in the words written into its join
#: record. Implemented once, in the capture's ``confirm_acceptance``, on
#: :func:`scanner3d.relocalize.placement_agreement`. Reconstruct re-checks
#: every live join by its own rule (:mod:`scanner3d.pieces`).
CONFIRMATION_RULE: Final = (
    "an accepted search joins the piece live only when a later search, sharing frames with it "
    "and holding at least one frame tracked after its answer came back, is accepted too and "
    "places every frame both held within the relocalization's same-placement tolerance; it "
    "waits for one while any of its frames are in the search window, unless a later search "
    "puts the frames they share somewhere else"
)


def piece_search_policy() -> dict[str, object]:
    """The rules a piece's live search ran under, as data, for its join record.

    Since 2026-09-30 nothing waits on this search: the piece's frames are
    written and tracked as they arrive, and the search only tries to join the
    piece to the live model sooner than Reconstruct would. It ends when it
    joins the piece, the piece ends (a Pause, a tracking loss) or the capture
    does. An answer is never too old - the frames it places are on disk, in the
    piece's own coordinates - so no staleness bound applies.
    """
    return {
        "attempt_ceiling": None,
        "time_ceiling_seconds": None,
        "not_applied": ["max_attempts", "max_tentative_seconds", "stale_after"],
        "ends_only_on": "a recorded join, the piece ending, or the capture ending",
        "search_duty": RECOVERY_SEARCH_DUTY,
        "search_min_gap_seconds": RECOVERY_SEARCH_MIN_GAP_S,
        "frames_in_window": HELD_FRAMES,
        "frames_searched": MAX_TENTATIVE_FRAMES,
        "confirmation": CONFIRMATION_RULE,
    }


def _recovery_clock() -> float:
    """The clock a recovery's searching is timed and throttled by.

    :func:`time.monotonic`, behind a name of its own so a test can run a long
    recovery in a moment - and so the throttle and the age of an answer are
    read from one clock, the one the search thread times itself with.
    """
    return time.monotonic()


LOG = get_logger("gui")


@dataclass(frozen=True, slots=True)
class ScanStatus:
    """One short, current answer for the person operating the scanner.

    ``source`` lets independent evidence coexist: a healthy tracking update
    must not erase a depth-collapse warning, and a recovered depth image must
    not erase a terminal tracking loss.  The window shows the highest-priority
    active answer and keeps the full ``detail`` only as a tooltip and in the
    technical log.
    """

    source: str
    title: str
    summary: str
    action: str
    severity: str
    priority: int
    detail: str = ""


IDLE_SCAN_STATUS: Final = ScanStatus(
    source=SCAN_STATUS_CAPTURE_SOURCE,
    title=IDLE_SCAN_STATUS_TITLE,
    summary=IDLE_SCAN_STATUS_SUMMARY,
    action=IDLE_SCAN_STATUS_ACTION,
    severity="idle",
    priority=0,
)


@dataclass(frozen=True, slots=True)
class PauseState:
    """What the capture is doing about a pause, for the panel and the log.

    Carries the WORDS rather than a code the window would have to translate,
    because the interesting cases - "collecting 2 of 3", each bounded refusal
    reason - are sentences the capture thread already has and the GUI thread
    cannot re-derive. ``paused`` is what the toolbar's checked state follows, so
    a pause the capture REFUSED puts the button back up by itself.
    """

    #: ``"running"``, ``"paused"`` or :data:`TRACKING_LOSS_UNRECORDED_STATE`;
    #: the capture publishes no others.
    state: str
    detail: str
    paused: bool


class PauseControl:
    """The operator's pause request, read by the capture at its own boundary.

    Two values rather than one flag, and the second is the whole reason this is
    a class. ``paused`` is the state the operator currently wants. ``epoch``
    counts how many times a pause has been ASKED FOR, and the capture records
    which epoch it has answered - so a pause and a resume that both land between
    two frames still force the relocalization, instead of the scan quietly
    carrying on with adjacent alignment across a reposition nobody told it
    about. A toggle that is too fast for the capture to see as a state is still
    a toggle it must see as an event.

    Every method is safe from either thread and none of them block: the capture
    thread reads this between a driver buffer arriving and being handed back,
    which is the one place in this program that must never wait on the GUI.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._paused = False
        self._epoch = 0

    def pause(self) -> None:
        with self._lock:
            if not self._paused:
                self._paused = True
                self._epoch += 1

    def resume(self) -> None:
        with self._lock:
            self._paused = False

    def state(self) -> tuple[bool, int]:
        """``(paused, epoch)``, read together so they cannot disagree."""
        with self._lock:
            return self._paused, self._epoch

    @property
    def paused(self) -> bool:
        with self._lock:
            return self._paused


class Stopped(Exception):
    """Raised inside a job when the user pressed Stop.

    Carried as an exception rather than a return value so it unwinds through
    :func:`~scanner3d.v4l2_stream.stream_frames`, whose ``finally`` performs
    STREAMOFF, unmap, release and close. Stopping a capture must leave the
    device as tidy as finishing one.
    """


class CaptureFrameNotWritten(ScannerError):
    """A frame of a shorter-exposure capture could not be written to disk.

    Raised in place of the ``OSError`` for the reason ``scanner3d sweep``
    raises its own: the exposure session sends nothing more after a USB
    transport fault, and ``EIO`` from a full or failing disk is spelt exactly
    like one. Mistaking the disk for the scanner would skip the 20 ms restore
    the stream still owes, and leave the scanner at the shorter exposure.
    """


class DepthExposureNotVerified(ScannerError):
    """The scanner did not read back the exposure written to it, so nothing was kept."""


class LatestOnly:
    """One slot holding the newest payload, in place of a queue that can grow.

    A Qt queued connection is a QUEUE. A worker that emits faster than the GUI
    thread can draw does not slow down - it accumulates, and what the operator
    then watches is a backlog of pictures that were true several seconds ago,
    arriving in order, long after the moment they described. Seen from outside
    the process that is one of the things "the model updates two or three times
    and then freezes" can look like - which is a reason to bound the boundary,
    not a finding about any particular run - and no amount of making the drawing
    faster removes it: a producer with no backpressure will always win
    eventually.

    A depth frame, a colour frame, a saved-frame count and an accumulated model
    are all things where an older payload is not partial information, it is
    WRONG information - the newest one supersedes it completely. So this keeps
    exactly one slot, replaces it in place, and wakes the GUI at most once per
    slot. Fifty frames produced while the GUI is busy cost one redraw of the
    fiftieth, not fifty redraws ending at the fiftieth.

    Deliberately shaped like a Qt signal - :meth:`connect` and :meth:`emit` -
    so that a job producing these payloads reads the same either way, and the
    decision to coalesce lives in ONE place instead of at every call site.

    NOT for anything whose older values still matter. ``progress`` stays an
    ordinary signal: it appends lines to a report, and a coalesced log is a log
    with holes in it.

    :meth:`emit` runs on the producing thread and :meth:`deliver` on the GUI
    one; the slot and the counters are guarded by one lock held only for the
    handful of instructions between them.
    """

    def __init__(self, name: str, notify: Callable[[LatestOnly], None]) -> None:
        self.name = name
        self._notify = notify
        self._lock = threading.Lock()
        self._pending: tuple[object, ...] | None = None
        #: Whether the GUI has already been woken for the current slot and has
        #: not drained it yet. This, not the payload, is what makes N emissions
        #: cost one wake-up.
        self._waiting = False
        self._slots: list[Callable[..., object]] = []
        #: Offered by the producer, applied to the window, and replaced while
        #: still waiting to be drawn. Counted rather than silently dropped
        #: because a physical report has to be able to tell "the model was never
        #: produced" from "it was produced and superseded before it was drawn",
        #: and those two have entirely different causes.
        self.offered = 0
        self.applied = 0
        self.superseded = 0
        #: Payloads dropped by :meth:`discard` because whatever produced them
        #: ended before the window drew them. Separate from ``superseded``: one
        #: is "a newer one replaced it", the other is "it stopped being true".
        self.discarded = 0

    def connect(self, slot: Callable[..., object]) -> None:  # Qt's name
        self._slots.append(slot)

    def emit(self, *payload: object) -> None:  # Qt's name
        """Offer the newest payload. PRODUCER THREAD; never waits for the GUI."""
        with self._lock:
            self.offered += 1
            stale = self._pending is not None
            self._pending = payload
            waiting, self._waiting = self._waiting, True
            if stale:
                self.superseded += 1
        if stale:
            # DEBUG because at capture rates this is the common case and the
            # readable form of it is the one-line summary at the end of the run.
            LOG.debug("%s: an update was superseded before it could be drawn", self.name)
        if not waiting:
            self._notify(self)

    def deliver(self) -> None:
        """Apply whatever is in the slot right now. GUI THREAD.

        Empty is normal and is not an error: two wake-ups can be outstanding
        across a producer that emitted either side of a drain.
        """
        with self._lock:
            payload, self._pending = self._pending, None
            self._waiting = False
        if payload is None:
            return
        self.applied += 1
        for slot in self._slots:
            slot(*payload)

    def discard(self) -> bool:
        """Empty the slot so a queued wake-up applies nothing. ANY THREAD.

        Refusing to produce more is not enough to stop a producer that has
        already ended from reaching the window. One payload can be sitting in
        the slot with its wake-up already posted, and that wake-up is answered
        whenever the GUI next gets a turn - which can be after the stream that
        produced it has been torn down, and after the NEXT one has put its own
        picture on the screen. What the operator then sees is the previous
        scan's frame, arriving on top of the current one, with nothing to
        distinguish it.

        So teardown says so explicitly rather than relying on the emission
        guard. The wake-up itself is left outstanding on purpose: an empty
        delivery is already a normal outcome, and cancelling it is not
        something a producer thread can do to a queued Qt event anyway.

        Returns whether anything was actually dropped, and counts it: a payload
        that was produced and never drawn must not be indistinguishable from
        one that was never produced.
        """
        with self._lock:
            payload, self._pending = self._pending, None
            if payload is None:
                return False
            self.discarded += 1
        LOG.debug("%s: an update was dropped because its stream ended first", self.name)
        return True

    def summary(self) -> str:
        """One line naming what this channel produced, drew, and did not draw."""
        return (
            f"{self.name}: {self.offered} produced, {self.applied} applied, "
            f"{self.superseded} superseded before they could be drawn, "
            f"{self.discarded} dropped when the stream ended"
        )


class Worker(QThread):
    """Runs one long job off the UI thread and reports back by signal."""

    progress = Signal(str)
    finished_ok = Signal(object)
    stopped = Signal()
    failed = Signal(str)
    #: What a shorter-exposure capture is doing about the exposure: a
    #: :class:`ScanStatus` to show, or ``None`` to withdraw it. An ordinary
    #: queued signal rather than a :class:`LatestOnly` channel, and not the
    #: ``scan_status`` channel either: that one slot is shared by every source,
    #: so a tracking update emitted on the same delivery could supersede the
    #: "settled" answer and leave "settling" standing for the whole capture.
    #: There are four of these per capture at most, so a queue costs nothing.
    exposure_state = Signal(object)
    #: Wakes the GUI for ONE :class:`LatestOnly` channel. It carries the channel
    #: and not the payload, which is the whole difference: by the time this
    #: arrives, what should be drawn is whatever is in that channel's slot then,
    #: not whatever was in it when the wake-up was posted.
    _ready = Signal(object)

    def __init__(self, job: Callable[[Worker], object]) -> None:
        super().__init__()
        self._job = job
        self.cancelled = False
        # A QThread OBJECT lives in the thread that created it - the GUI one -
        # so this is a queued connection from run() and _deliver really does
        # happen on the GUI thread.
        self._ready.connect(self._deliver)
        #: Every kept depth frame. Latest-only: a frame the operator never saw
        #: is not worth catching up on.
        self.preview = LatestOnly("depth preview", self._wake)
        self.colour = LatestOnly("colour preview", self._wake)
        self.coverage = LatestOnly("live model", self._wake)
        #: One saved frame. Deliberately the cheapest payload here - an integer,
        #: no geometry - because it is the only thing that fires on EVERY kept
        #: frame and it is what tells the operator the capture is still alive
        #: between the much rarer model refreshes. Coalescing it loses nothing:
        #: the count only ever climbs, so the newest one is the true one.
        self.saved = LatestOnly("saved-frame count", self._wake)
        self.travel = LatestOnly("rotation speed", self._wake)
        #: What the capture is doing about a pause. Latest-only like the rest:
        #: this is a STATE, so an operator who is two updates behind wants the
        #: current one, not the one before it. Every bounded refusal reason also
        #: goes to :attr:`progress` and to the log, which are not coalesced, so
        #: nothing that has to be readable afterwards depends on this one.
        self.pause_state = LatestOnly("pause state", self._wake)
        #: The one operator-facing answer to "what is happening right now?".
        #: Full diagnostics continue through ``progress``; this channel is
        #: deliberately latest-only because a person moving the scanner needs
        #: the current instruction, not a queue of instructions that have
        #: already ceased to be true.
        self.scan_status = LatestOnly("scan status", self._wake)

    def channels(self) -> tuple[LatestOnly, ...]:
        """Every coalescing channel, for reporting what the run cost the GUI."""
        return (
            self.preview,
            self.colour,
            self.coverage,
            self.saved,
            self.travel,
            self.pause_state,
            self.scan_status,
        )

    def _wake(self, channel: LatestOnly) -> None:
        """PRODUCER THREAD. One posted event, whatever is waiting in the slot."""
        self._ready.emit(channel)

    def _deliver(self, channel: object) -> None:
        """GUI THREAD, by queued connection from :meth:`_wake`."""
        if isinstance(channel, LatestOnly):
            channel.deliver()

    def cancel(self) -> None:
        """Ask the job to stop. Checked by the job at its own safe points."""
        self.cancelled = True

    def check(self) -> None:
        if self.cancelled:
            raise Stopped

    def run(self) -> None:
        try:
            self.finished_ok.emit(self._job(self))
        except Stopped:
            self.stopped.emit()
        # A GUI must show the failure, not die: an unhandled worker exception
        # would leave the window alive but permanently busy with no way to
        # find out why.
        except Exception:
            self.failed.emit(traceback.format_exc())


def read_firmware_version(serial: str) -> str:
    """The scanner's own firmware string, or a reason it could not be read.

    This briefly unbinds ``uvcvideo`` from interface 0, performs one read-only
    60-byte control transfer, and hands the interface back. Measured on this
    hardware the whole sequence takes about 16 ms and streaming works normally
    afterwards - verified by capturing frames immediately after.

    It is worth being explicit that this is the same CLASS of operation that
    wedged this scanner earlier in development, when repeated unbounded control
    traffic left the endpoint returning EPROTO. The difference is that this is
    one bounded transfer with an explicit timeout, and the interface is restored
    in every path. It is nonetheless the most invasive thing this window does,
    which is why it reports what happened rather than failing silently.

    Never raises. A version string is a nice thing to know and never a reason to
    stop the application from opening.
    """
    try:
        from scanner3d.ownership import UsbfsOwnershipBackend
    except Exception as exc:
        return f"unavailable ({type(exc).__name__})"
    try:
        outcome = UsbfsOwnershipBackend().run(serial)
    except Exception as exc:
        return f"not read ({type(exc).__name__})"
    response = outcome.as_dict().get("response")
    if isinstance(response, dict):
        version = response.get("firmware_version")
        if isinstance(version, str) and version:
            algorithm = response.get("algorithm_version")
            if isinstance(algorithm, str) and algorithm:
                return f"{version}  (algorithm {algorithm})"
            return version
    return "not read"


def _depth_unit() -> DepthUnitAssumption:
    """What ``raw * scale`` is assumed to measure here, and on whose authority.

    Delegated to :func:`scanner3d.preparation.preparation_unit`, which owns it
    for both entry points. This assumption reaches the deprojection inside the
    shared preparation path AND the provenance written into every exported
    file, and the window used to keep its own copy of the three strings - free
    to drift from the CLI's copy of the same claim without anything noticing.

    Imported inside the function for the reason every heavy import in this
    module is: a window that opens has not yet been asked to deproject
    anything.
    """
    from scanner3d.preparation import preparation_unit

    return preparation_unit()


def _prepare_frame(
    raw: bytes, target_points: int, depth_band: DepthBand | None = None
) -> PreparedCloud:
    """One raw depth frame through the shared preparation path, with its evidence.

    This window and ``scanner3d reconstruct`` each used to write the steps out
    for themselves - deproject, clip, thin, denoise - with a comment in each
    asking the reader to check the other still agreed. They now call
    :func:`scanner3d.preparation.prepare_frame`, which owns the order and the
    thresholds, so the two entry points cannot reconstruct the same captured
    frames into two different clouds. :mod:`scanner3d.preparation` states why
    the steps are in the order they are.

    Returns the whole record rather than just the points, because the
    reconstruction path has to report what the filters did - in particular which
    frames kept their support plane and why - and a count that has to be
    recomputed from the cloud is a count that can disagree with it.
    """
    from scanner3d.metric_correction import calibrated_deprojection
    from scanner3d.preparation import prepare_frame

    intrinsics, depth_scale, _ = calibrated_deprojection()
    return prepare_frame(
        raw,
        target_points=target_points,
        depth_band=depth_band,
        intrinsics=intrinsics,
        depth_scale=depth_scale,
    )


def _cloud_from_bytes(
    raw: bytes, target_points: int, depth_band: DepthBand | None = None
) -> tuple[tuple[float, float, float], ...]:
    """The prepared cloud alone, for the capture paths that need no record.

    Split out from :func:`_load_cloud` for the frames a resumed capture holds
    TENTATIVELY: they have been delivered and selected, and they must not be
    written as ``frame_*.raw`` until the relocalization that would justify them
    has been accepted, so there is no path to read them back from. The
    arithmetic is the same arithmetic either way, which is the point of it being
    one function - and the same arithmetic again as the reconstruction path,
    which differs only in keeping the record :func:`_prepare_frame` returns.
    """
    return _prepare_frame(raw, target_points, depth_band).points


def _load_cloud(
    path: Path, target_points: int, depth_band: DepthBand | None = None
) -> tuple[tuple[float, float, float], ...]:
    return _cloud_from_bytes(path.read_bytes(), target_points, depth_band)


def _coloured_cloud(
    clouds: Sequence[Sequence[tuple[float, float, float]]],
    poses: Sequence[Rigid],
) -> tuple[np.ndarray, np.ndarray, float, np.ndarray]:
    """Place every frame in world space and flag the points that need more scanning.

    Coverage is decided per CELL by :mod:`scanner3d.coverage`, then applied back
    to the points that fall in each cell. Colouring the points rather than the
    cells is what makes the picture look like the object instead of like a
    voxel grid, while the judgement stays where it was measured.

    The fourth value flags the points contributed by the LAST cloud given, which
    for a live model is the frame that has just arrived. It is built here rather
    than inferred by a caller counting backwards from the end, because the
    per-cloud ordering of the points is this function's own business and a
    caller that recomputed it would silently mislabel the highlight the first
    time that ordering changed. What the flag MEANS is the caller's: a
    reconstruction hands over frames the optimiser placed all at once, and
    nothing in one of those is new.
    """
    report = coverage_map(list(clouds), list(poses), cell=6.0, min_observations=3)
    thin_cells = {cell.cell_index for cell in report.thin_cells()}
    size = report.cell_size
    points: list[tuple[float, float, float]] = []
    thin: list[bool] = []
    newest: list[bool] = []
    last = len(clouds) - 1
    for index, (cloud, pose) in enumerate(zip(clouds, poses, strict=True)):
        for point in pose.apply_all(cloud):
            points.append(point)
            key = (
                math.floor(point[0] / size),
                math.floor(point[1] / size),
                math.floor(point[2] / size),
            )
            thin.append(key in thin_cells)
            newest.append(index == last)
    return (
        np.array(points, dtype=np.float32).reshape(-1, 3),
        np.array(thin, dtype=bool),
        report.well_covered_fraction,
        np.array(newest, dtype=bool),
    )


def _surface_arrays(surface: Mesh | None) -> tuple[np.ndarray, np.ndarray]:
    """One mesh as the two arrays a view draws, or two empty ones for no mesh.

    The conversion happens on the PRODUCING thread, with the rest of the
    snapshot, so nothing but arrays crosses to the GUI: a tuple of a hundred
    thousand Python tuples is exactly the kind of payload this window bounds
    everywhere else, and unpacking one on the thread that has to stay responsive
    would undo that.
    """
    if surface is None or not surface.faces:
        return (np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.int32))
    return (
        np.array(surface.vertices, dtype=np.float32).reshape(-1, 3),
        np.array(surface.faces, dtype=np.int32).reshape(-1, 3),
    )


@dataclass(frozen=True, slots=True)
class ModelSnapshot:
    """One accumulated model, carrying the counts it was BUILT from.

    The counts travel WITH the picture instead of being read off the window at
    the moment it is drawn, and that is the whole reason this type exists. A
    snapshot can be superseded, and a snapshot can be drawn a moment after
    several more frames have landed on disk; a panel that says "rebuilt after 41
    frames" while showing the model built at frame 27 is describing something
    that was never on the screen, and it is worse than saying nothing because it
    is believable.
    """

    points: np.ndarray
    thin: np.ndarray  #: Parallel to ``points``: which of them came from the newest contributing
    #: frame. All false for a registered reconstruction, where every frame was
    #: placed at once and calling one of them "new" would be a decoration
    #: pretending to be information.
    newest: np.ndarray
    well_covered: float
    #: Aligned clouds and saved frames AT BUILD TIME, never at draw time.
    aligned: int
    saved: int
    #: How many of those aligned clouds actually contributed points, which is
    #: :data:`LIVE_MODEL_CLOUDS` once a sweep is longer than that.
    sampled: int
    note: str
    #: Whether drawing this should re-frame the view. True at a boundary - the
    #: first model of a capture, a registered reconstruction - and false for
    #: every incremental update, which is what lets the operator keep the pan
    #: and zoom they chose and see the model GROW rather than be renormalised.
    reframe: bool = False
    #: The offline reconstruction's mesh, as vertices and triangle indices.
    #: Live capture snapshots leave both arrays empty.
    #:
    #: Carried WITH the points rather than sent separately for the reason every
    #: other count on this record is: a panel showing a surface built at frame
    #: 40 beside points built at frame 52 is describing something that never
    #: existed. They are produced together and they are drawn together.
    surface_vertices: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=np.float32))
    surface_faces: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=np.int32))
    #: The voxel/cell edge that the supplied surface was marched at, or 0.0
    #: when no surface was supplied. Live captures always use 0.0.
    surface_voxel: float = 0.0
    #: WHICH surface that is, set by the producer that built it and by nothing
    #: else, and ``None`` when the producer carried no surface to describe.
    #:
    #: Historical live occupancy and reconstructed signed-distance meshes make
    #: different claims, so the producer's identity remains explicit. New live
    #: snapshots carry no mesh. Never infer the kind from :attr:`note`,
    #: :attr:`reframe`, the checkbox or a default.
    surface_kind: SurfaceKind | None = None
    #: Why there is no surface, in the operator's own words, or empty. Empty
    #: covers both the ordinary cases - there IS one, or the capture has not
    #: built its first yet - and is only filled in when a surface that could
    #: have been drawn was deliberately withheld. A panel that simply stopped
    #: showing a surface, or one that showed a coarser surface without saying
    #: so, is the silent degradation this replaced.
    surface_note: str = ""

    @property
    def has_surface(self) -> bool:
        """Whether this snapshot carries a surface worth drawing."""
        return bool(len(self.surface_faces))


#: The most global searches a capture runs at once. Not a speed-up: it is what
#: lets a new piece's first search start while a search the capture has
#: abandoned is still running, which a single worker could not do (see
#: :func:`_relocalization_executor`). Never fewer than two, so one abandoned
#: search cannot hold up the next piece even on a one-CPU host; never more than
#: four, because each search already spreads itself over the compute backend's
#: own pool and more threads would only fight over it.
RELOCALIZATION_WORKERS: Final = max(2, min(4, os.cpu_count() or 1))


@dataclass(slots=True)
class _QueuedTask:
    """One task waiting for a :class:`_DaemonExecutor` thread."""

    future: Future[Any]
    run: Callable[[], None]


class _FeatureModelCache:
    """The accepted model's feature cloud, built once and shared by the search threads.

    One entry: the cloud, with the model it was built from, keyed by how many
    frames had been accepted and the last pose. The whole of :meth:`get` holds
    the lock, so a search that arrives while another is building the same model
    waits for that build and reads it, instead of building its own (about 0.4 s
    and a model's worth of memory each); one that arrives for a different model
    waits too, then replaces the entry, as it would have anyway. A failed build
    is cached as ``None`` like any other: every search for that model is told
    the same thing, instead of each retrying it.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._entry: tuple[tuple[int, Rigid | None], FeatureCloud | None] | None = None

    def get(
        self,
        key: tuple[int, Rigid | None],
        build: Callable[[], FeatureCloud | None],
    ) -> FeatureCloud | None:
        """The cloud for ``key``, from ``build`` if no search has built it yet."""
        with self._lock:
            if self._entry is not None and self._entry[0] == key:
                return self._entry[1]
            built = build()
            self._entry = (key, built)
            return built


class _DaemonExecutor(Executor):
    """A small thread pool whose threads never keep the process alive.

    ``concurrent.futures.ThreadPoolExecutor`` cannot do this: its threads are
    not daemons, and at interpreter exit it joins every one of them whatever
    ``shutdown(wait=False)`` was told. A search still running when the window
    closes - and a running future cannot be cancelled - would therefore hold the
    process up until it finished, which is the hang the 2026-10-15 review found.
    These threads are daemons, started one at a time as tasks arrive (only when
    nobody is waiting for the task) up to ``max_workers``, and they are never
    joined at exit.

    Only what the capture uses is provided: :meth:`submit`, and :meth:`shutdown`
    with the standard library's meaning of ``wait`` and ``cancel_futures``. A
    task that has not begun is cancelled by ``cancel_futures`` exactly as the
    standard library cancels it; one that has begun runs to its end on its own
    thread, and its answer is the caller's to ignore.
    """

    def __init__(self, max_workers: int, *, thread_name_prefix: str) -> None:
        if max_workers < 1:
            raise ValueError("max_workers must be at least 1")
        self._max_workers = max_workers
        self._prefix = thread_name_prefix
        #: Guards everything below, and is what idle workers wait on.
        self._wake = threading.Condition()
        self._queue: deque[_QueuedTask] = deque()
        self._threads: list[threading.Thread] = []
        #: Workers waiting for a task. A worker the next ``notify`` has already
        #: picked still counts until it takes its task, and the task stays in
        #: the queue until then, so ``idle > len(queue)`` really means one
        #: waiting worker per queued task and one over.
        self._idle = 0
        self._closed = False

    def submit[**P, T](self, fn: Callable[P, T], /, *args: P.args, **kwargs: P.kwargs) -> Future[T]:
        future: Future[T] = Future()

        def run() -> None:
            # False for a future cancelled while it waited: nothing to run.
            if not future.set_running_or_notify_cancel():
                return
            try:
                result = fn(*args, **kwargs)
            except BaseException as exc:  # a task that raises is a result, not a crash
                future.set_exception(exc)
            else:
                future.set_result(result)

        with self._wake:
            if self._closed:
                raise RuntimeError("cannot schedule new futures after shutdown")
            if self._idle <= len(self._queue) and len(self._threads) < self._max_workers:
                # Nobody is free to take this one. Started before anything is
                # queued, so a thread that cannot start leaves no task behind.
                thread = threading.Thread(
                    target=self._work,
                    name=f"{self._prefix}_{len(self._threads)}",
                    daemon=True,
                )
                thread.start()
                self._threads.append(thread)
            self._queue.append(_QueuedTask(future, run))
            self._wake.notify()
        return future

    def _work(self) -> None:
        while True:
            with self._wake:
                while not self._queue:
                    if self._closed:
                        return
                    self._idle += 1
                    self._wake.wait()
                    self._idle -= 1
                task = self._queue.popleft()
            task.run()

    def shutdown(self, wait: bool = True, *, cancel_futures: bool = False) -> None:
        with self._wake:
            self._closed = True
            if cancel_futures:
                while self._queue:
                    queued = self._queue.popleft().future
                    if queued.cancel():
                        # Cancelled and announced, as the standard library's own
                        # worker would have done on reaching it.
                        queued.set_running_or_notify_cancel()
            self._wake.notify_all()
            threads = tuple(self._threads)
        if wait:
            for thread in threads:
                thread.join()


#: What a task handed to the search threads is, for the line the capture's end
#: writes about the ones it cancelled or left running.
SEARCH_TASK: Final = "search"
WARMUP_TASK: Final = "model warm-up"


def _counted_tasks(labels: Sequence[str]) -> str:
    """``1 search, 2 model warm-ups``, or ``none``: how the closing line counts tasks."""
    plurals = {SEARCH_TASK: "searches", WARMUP_TASK: "model warm-ups"}
    parts = [
        f"{count} {label if count == 1 else plurals.get(label, label + 's')}"
        for label, count in sorted(Counter(labels).items())
    ]
    return ", ".join(parts) or "none"


def _relocalization_executor() -> Executor:
    """The threads a capture's global searches run on.

    A module-level function rather than a constructor call inside the capture
    for two reasons, and neither is decoration. The first is the contract: this
    search must not run on the stream thread, because that thread is between
    ``VIDIOC_DQBUF`` and the next delivery and everything queued behind it - the
    depth preview, the colour pump's turn, the Stop poll - waits for it; and it
    must not run on the GUI thread either. The second is that a test can replace
    it with an executor it drives by hand, which is the only way to hold a
    search IN FLIGHT and then assert what the capture did while it was.

    Up to :data:`RELOCALIZATION_WORKERS` threads, since 2026-10-15; it was one,
    on the argument that a second concurrent search would be a second answer for
    the same segment arriving in an order nothing defines. Nothing depends on
    arrival order. The capture runs at most one LIVE search - the ``searching``
    slot, which no new search overwrites - and an answer is applied only
    through that slot together with its own ticket, so an answer for anything
    else reaches nobody; the retry policy, which wants new evidence between
    attempts, is a property of that slot too, not of the thread count. What one
    worker did instead was make a piece wait: a search the capture has given up
    on (a pause, a join, a new piece) cannot be cancelled once it is running,
    so the next piece's model warm-up and first search queued behind it for as
    long as it took to finish. They now run beside it. Searches read tuples
    snapshotted for them and share one structure, the feature-model cache,
    which is locked (:class:`_FeatureModelCache`).

    The threads are daemons (:class:`_DaemonExecutor`), so a search still
    running when the window closes cannot keep the process alive. It still runs
    to the end of its own accord, on a thread nothing waits for: stopping one
    early would take a cancellation point inside
    :func:`~scanner3d.relocalize.relocalize`, which has none.

    A thread, not a process, and that carries a limitation worth stating: a pure
    Python search still contends for the interpreter lock. It is survivable here
    because the stream thread spends almost all of its time inside ``poll`` and
    ``ioctl``, which release it, and because the search runs through the
    selected :mod:`scanner3d.compute` backend - so the way to make it genuinely
    parallel is to give it a backend that leaves Python, not to move it back
    onto the thread that owns the device.
    """
    return _DaemonExecutor(RELOCALIZATION_WORKERS, thread_name_prefix="scanner3d-relocalize")


@dataclass(slots=True)
class TentativeSegment:
    """Frames a resumed capture is holding until it knows where they belong.

    Nothing in here is counted or promised as a scan frame. Only publication
    can join these frames to the scan. The separate bounded diagnostic spool
    may retain raw copies, but cannot resolve a loss or authorize reconstruction.

    Bounded, because "hold frames until it works" is otherwise a memory leak
    with a friendly name: by a frame count and a byte count. When either bound
    is reached the OLDEST tentative frame is dropped rather than the newest
    refused, and the local chain is re-anchored on what is left - so the
    segment keeps describing where the scanner is now, which is the thing the
    operator is currently moving. Neither an automatic recovery (since
    2026-09-24) nor an operator's Resume (since 2026-09-28) has a clock or an
    attempt count: both slide for as long as they search, and both can cut the
    chain short when its frames disagree (:meth:`cut_before`).
    """

    raws: list[bytes]
    clouds: list[tuple[tuple[float, float, float], ...]]
    poses: list[Rigid]
    #: Parallel to the frames: how the link from the PREVIOUS held frame to this
    #: one measured, or ``None`` for the anchor, which has no link. Written into
    #: the durable record beside the bridge, so an accepted segment carries the
    #: evidence for its own chain and not only for where that chain was put.
    edges: list[LocalEdge | None]
    started: float = 0.0
    #: Set only when no segment a decision could be made from can EVER be held
    #: - a frame so large that the three a decision needs break the byte
    #: ceiling - so the operator is told once and no further CPU is spent.
    #: Cleared only by :meth:`clear`, which is the operator pausing again.
    #: Until 2026-09-28 a Resume also set it when its eight searches or 180
    #: seconds ran out; nothing ends a Resume by count or clock now.
    exhausted: bool = False
    #: Why, in the operator's words. Empty while ``exhausted`` is false.
    exhausted_reason: str = ""
    #: Tentative frames dropped by the sliding bound, for the log.
    dropped: int = 0
    #: Tentative frames dropped by :meth:`cut_before`, for the log.
    cut: int = 0
    #: Diagnostic mapping, kept parallel to raws and never a validity signal.
    delivery_indices: list[int | None] = field(default_factory=list)

    @classmethod
    def empty(cls) -> TentativeSegment:
        return cls(raws=[], clouds=[], poses=[], edges=[])

    @property
    def frames(self) -> int:
        return len(self.raws)

    @property
    def held_bytes(self) -> int:
        return sum(len(raw) for raw in self.raws)

    def clear(self, *, now: float = 0.0) -> None:
        self.raws.clear()
        self.clouds.clear()
        self.poses.clear()
        self.edges.clear()
        self.delivery_indices.clear()
        self.started = now
        self.exhausted = False
        self.exhausted_reason = ""
        self.dropped = 0
        self.cut = 0

    def cut_before(self, position: int) -> int:
        """Drop every held frame before ``position``; keep the rest, re-anchored.

        The frames kept are re-anchored and their links renumbered exactly as
        the sliding bound does it (:meth:`_drop_oldest`, one frame at a time),
        so the chain that is left is one the durable record can describe:
        the frame at ``position`` becomes the anchor, with no link of its own.
        Returns how many frames were dropped.
        """
        dropped = 0
        for _ in range(max(0, min(position, self.frames - 1))):
            self._drop_oldest()
            self.dropped -= 1
            dropped += 1
        self.cut += dropped
        return dropped

    def add(
        self,
        raw: bytes,
        cloud: tuple[tuple[float, float, float], ...],
        pose: Rigid,
        edge: LocalEdge | None,
        *,
        delivery_index: int | None = None,
    ) -> str:
        """Take one chained tentative frame, then apply the bounds.

        Returns "" when the frame is being held, or the reason it can never be:
        the byte ceiling is a real ceiling, so a frame that alone would exceed it
        is refused rather than admitted and then counted as an exception to the
        bound. That was the previous behaviour and it made
        :data:`~scanner3d.relocalize.MAX_TENTATIVE_BYTES` a number that stopped
        applying exactly when it mattered - the minimum three frames were kept
        whatever their size.
        """
        if MIN_TENTATIVE_FRAMES * len(raw) > MAX_TENTATIVE_BYTES:
            # Refused BEFORE it is held, because the alternative is to hold it
            # and then break the ceiling to keep it: the previous version made
            # the minimum three frames an exception to the byte bound, which is
            # the bound not applying in the one case it was written for.
            return (
                f"a frame of this mode is {len(raw)} bytes, and {MIN_TENTATIVE_FRAMES} of them "
                f"do not fit inside the {MAX_TENTATIVE_BYTES}-byte ceiling on frames held "
                "back. A segment this decision could be made from can never be collected."
            )
        # Legacy/synthetic construction can have unknown delivery provenance.
        while len(self.delivery_indices) < len(self.raws):
            self.delivery_indices.append(None)
        self.delivery_indices.append(delivery_index)
        self.raws.append(raw)
        self.clouds.append(cloud)
        self.poses.append(pose)
        self.edges.append(edge)
        # ``> 1`` rather than ``> MIN_TENTATIVE_FRAMES``: the bound holds at
        # every size, and a segment squeezed below the minimum by it is a resume
        # that cannot be decided rather than a reason to break the bound.
        while self.frames > HELD_FRAMES or (
            self.frames > 1 and self.held_bytes > MAX_TENTATIVE_BYTES
        ):
            self._drop_oldest()
        return ""

    def snapshot(
        self, limit: int = MAX_TENTATIVE_FRAMES, *, first: int | None = None
    ) -> TentativeSegment:
        """The newest ``limit`` held frames, as a segment of their own: what one search is over.

        Since 2026-09-30 every delivery is held, including while a search
        runs, so a search cannot be over "the frames held": they change under
        it. It is over this copy instead - its frames, their chained poses
        re-anchored on the first of them, and their links renumbered from it,
        as the sliding bound re-anchors (:meth:`_drop_oldest`), so it is a
        segment the durable record can describe and the one published if the
        search is confirmed. The raw bytes are shared, not copied.

        ``first``, when given, is the position of the snapshot's first frame
        instead: the ``limit`` frames from there, for a search that has to
        share frames with an acceptance waiting to be confirmed.
        """
        start = max(0, self.frames - limit) if first is None else max(0, first)
        end = min(self.frames, start + limit)
        poses = self.poses[start:end]
        if start and poses:
            base = poses[0].inverse()
            poses = [base.compose(pose) for pose in poses]
        edges: list[LocalEdge | None] = [
            None if position == 0 or edge is None else replace(edge, frame=position)
            for position, edge in enumerate(self.edges[start:end])
        ]
        return TentativeSegment(
            raws=self.raws[start:end],
            clouds=self.clouds[start:end],
            poses=poses,
            edges=edges,
            started=self.started,
            delivery_indices=self.delivery_indices[start:end],
        )

    def holds(self, delivery_indices: Sequence[int | None]) -> bool:
        """Whether every one of those deliveries is still held (none unknown)."""
        held = set(self.delivery_indices)
        return all(index is not None and index in held for index in delivery_indices)

    def position_of(self, delivery_index: int | None) -> int | None:
        """Where a delivery sits in the held frames, or ``None`` if it is not held."""
        if delivery_index is None:
            return None
        try:
            return self.delivery_indices.index(delivery_index)
        except ValueError:
            return None

    def _drop_oldest(self) -> None:
        """Forget the front of the buffer and re-anchor the chain on the rest.

        The poses are a chain whose first entry is the identity by construction,
        so dropping the frame that identity refers to without re-anchoring would
        leave every remaining pose expressed against a frame that is no longer
        in the segment. It would still align, and the transform it produced
        would be wrong by exactly the step that was dropped - which is the kind
        of error that survives every check except this comment.
        """
        if self.frames <= 1:
            return
        del self.raws[0]
        if self.delivery_indices:
            del self.delivery_indices[0]
        del self.clouds[0]
        base = self.poses[1].inverse()
        del self.poses[0]
        self.poses[:] = [base.compose(pose) for pose in self.poses]
        # The dropped frame's own link went with it, and the link that described
        # the step INTO the new anchor no longer describes anything in this
        # segment: the anchor is where the chain now starts.
        del self.edges[0]
        if self.edges:
            self.edges[0] = None
        # And every remaining link moves down one position with its frame. A
        # link's ``frame`` is its position IN THE SEGMENT, which the durable
        # record is checked against - exactly positions 1 to n-1 - and a chain
        # that kept the numbers it was added under would describe a segment
        # that starts somewhere past its own anchor. Unreachable while every
        # tentative segment was ended by an eight-attempt ceiling before it
        # could slide; a recovery and a Resume now slide as long as they search.
        self.edges[:] = [
            None if edge is None else replace(edge, frame=position)
            for position, edge in enumerate(self.edges)
        ]
        self.dropped += 1

    def chain_record(self) -> dict[str, object]:
        """The local chain as the durable record embeds it: gates and edges."""
        return {
            "gates": local_chain_gates(),
            "edges": [edge.as_dict() for edge in self.edges if edge is not None],
            "anchor_frames": sum(1 for edge in self.edges if edge is None),
        }


def _confirmation_words(confirmation: Mapping[str, object]) -> str:
    """How two searches agreed, in the words a status line can carry."""
    compared = confirmation.get("frames_compared")
    degrees = confirmation.get("worst_rotation_degrees")
    distance = confirmation.get("worst_translation")
    if not isinstance(degrees, (int, float)) or not isinstance(distance, (int, float)):
        return f"{compared} shared frame(s)"
    return f"{compared} shared frame(s), at worst {degrees:.2f} degrees and {distance:.2f} mm apart"


@dataclass(slots=True)
class _SearchTicket:
    """What one relocalization search was asked about, and what it cost.

    Taken on the stream thread at the moment the search is submitted - for an
    operator's Resume and an automatic recovery alike - because the answer is
    only about those frames: which deliveries were held, their chained poses,
    and how far the capture had got. The two times are written by the search
    thread itself, before its future completes, and read on the stream thread
    only after it has - the future's own lock orders them.
    """

    submitted_at: float
    #: Selected frames delivered when the search started, for the answer's age in frames.
    delivered_at: int
    #: The held frames' delivery indices and chained poses, parallel.
    frame_ids: tuple[int | None, ...]
    local_poses: tuple[Rigid, ...]
    started_at: float | None = None
    finished_at: float | None = None
    #: The frames themselves, as the search was handed them (since
    #: 2026-09-30): what is published if the answer is confirmed.
    segment: TentativeSegment | None = None

    def placements(self, bridge: Rigid) -> dict[int, Rigid]:
        """Where an accepted bridge puts each held frame in the accepted model.

        Keyed by delivery, so two searches over a segment that slid between
        them still compare frame with frame: a bridge carries the segment's
        ANCHOR, and composing it with each frame's own chained pose removes
        the dependence on which frame that happened to be.
        """
        return {
            frame: bridge.compose(pose)
            for frame, pose in zip(self.frame_ids, self.local_poses, strict=True)
            if frame is not None
        }


@dataclass(frozen=True, slots=True)
class _Acceptance:
    """An accepted search waiting for a later one to confirm it.

    Since 2026-09-30 it waits for any later search that shares its frames -
    not only the next - until one confirms it, one places its frames
    elsewhere, or its frames leave the held window. ``held_then`` is every
    delivery held when its answer came back: a search that confirms it has to
    hold at least one frame delivered after that.
    """

    result: Relocalization
    placements: dict[int, Rigid]
    held_then: frozenset[int | None] = frozenset()


@dataclass(frozen=True, slots=True)
class ReconstructionOutcome:
    """What a finished Reconstruct produced: the poses, and the files.

    Both, together, because the report has to name both and neither can be
    re-derived from the other. Keeping them in one value also means the
    completion callback cannot be reached with an export that has not happened:
    this object is built after the writing is done, on the same line the job
    returns.
    """

    registration: SweepReconstruction
    export: ReconstructionExport


def _sample_span(
    clouds: Sequence[Sequence[tuple[float, float, float]]],
    poses: Sequence[Rigid],
    limit: int,
) -> tuple[list[Sequence[tuple[float, float, float]]], list[Rigid]]:
    """At most ``limit`` frames, spread evenly across the WHOLE sweep.

    Not the first ``limit`` and not the last ``limit``, both of which are a
    cheaper way to bound this and both of which answer the model panel's one
    question wrongly. "Have I pointed the scanner at that yet" is about the
    object, so a model that quietly stops including anything after frame 40
    reports an object that stops there, and one that keeps only the last 40
    forgets the half already scanned and sends the operator back over it.

    The first and last frames are always kept: the last is the one that has just
    arrived, and the first is where the sweep started from.
    """
    total = len(clouds)
    if total <= limit:
        return list(clouds), list(poses)
    picks = [round(index * (total - 1) / (limit - 1)) for index in range(limit)]
    return [clouds[index] for index in picks], [poses[index] for index in picks]


def _live_snapshot(
    clouds: Sequence[Sequence[tuple[float, float, float]]],
    poses: Sequence[Rigid],
    *,
    saved: int,
    aligned: int,
    reframe: bool = False,
) -> ModelSnapshot:
    """The disposable "scanned so far" model, bounded where it is BUILT.

    Two bounds, both applied here rather than in the view. Which frames
    contribute is bounded by :data:`LIVE_MODEL_CLOUDS`, which is what keeps the
    cost of a rebuild flat as the sweep grows; how many points cross to the GUI
    is bounded by :data:`LIVE_MODEL_POINTS`, which is what keeps a payload from
    being assembled in full, copied across a thread boundary and held, only for
    the view to throw most of it away at the far end.

    Neither bound touches the capture. Every frame is on disk at full length and
    Reconstruct reads all of them; what is sampled here is only the picture.

    Both bounds carry the "this is the newest frame" flags with the points they
    describe. That is what makes the highlight survivable: :func:`_sample_span`
    always ends its span on the frame that has just arrived, so there is always
    something to highlight, and the point limiting below steps all three arrays
    together so the flags never come loose from the geometry.

    ``reframe`` is passed through to the view rather than decided here. The
    producer knows whether this is the first model of a capture; the widget
    knows what a camera is; neither should be guessing at the other's job.

    Live captures publish points only. Experimental occupancy meshing is
    retired: no grid is accumulated and no triangle arrays are built here.
    Reconstruct builds and publishes its signed-distance surface separately.

    The points cross to the view in the UPRIGHT presentation frame, through the
    same :func:`~scanner3d.reconstruction_export.upright_pose` composition
    Reconstruct exports through. One frame for both, because there is only one
    :class:`~scanner3d.cloud_view.CloudView`: it draws +y up and +z towards the
    viewer, and handing it the depth camera's optical frame - +y DOWN the image,
    +z away - would draw the live model upside down and back to front while the
    registered model beside it was neither. The poses themselves are untouched;
    this composes a copy for the picture and nothing else sees it.
    """
    sampled_clouds, sampled_poses = _sample_span(clouds, poses, LIVE_MODEL_CLOUDS)
    points, thin, well_covered, newest = _coloured_cloud(
        sampled_clouds, [upright_pose(pose) for pose in sampled_poses]
    )
    if len(points) > LIVE_MODEL_POINTS:
        # Every mask with the points, on the same step. Decimating the points
        # alone would leave flags indexed against an array that no longer
        # exists, which numpy answers with either an exception or - worse - a
        # picture whose colours have quietly slid off the geometry.
        step = len(points) // LIVE_MODEL_POINTS + 1
        points, thin, newest = points[::step], thin[::step], newest[::step]
    return ModelSnapshot(
        points=points,
        thin=thin,
        newest=newest,
        well_covered=well_covered,
        aligned=aligned,
        saved=saved,
        sampled=len(sampled_clouds),
        note=f"preview after {aligned} aligned frames of {saved} saved -",
        reframe=reframe,
    )


class ColourPump:
    """Pulls colour frames for as long as a depth stream is up, and no longer.

    MEASURED: the RGB camera delivers nothing on its own - a lone capture times
    out after 8 s with no buffer - but returns frames reliably while a depth
    stream is running. The vendor's own depth-first ordering is therefore a
    requirement, not a habit, and it is why :meth:`start` is called from the
    first delivered depth frame rather than before the stream opens.

    It is specifically STREAMING that is required, not merely the depth node
    being open: holding the node open with no STREAMON still times out at 8 s.
    So a colour preview cannot be had with the projector dark. This project has
    separately failed to darken the emitter by any means - registers 0x922,
    0xb04, 0xb01, 0xb00 and the device's own actuator ioctl were all accepted
    while the owner watched it stay lit - so the blue light while colour is
    running is not a bug and is not currently avoidable.

    ONE thread per stream. Not one per frame, and never one that outlives the
    stream that started it: a grabber still running after a capture ends holds
    the RGB node the NEXT preview or capture wants, and keeps pushing pictures
    into a window that has moved on to a different scan. :meth:`stop` therefore
    runs from the stream's ``finally`` - on completion, on Stop and on failure
    alike - and it both ends the loop and closes the door on any picture already
    in flight.
    """

    def __init__(
        self,
        serial: str,
        emit: Callable[[bytes], None],
        *,
        should_stop: Callable[[], bool],
    ) -> None:
        self._serial = serial
        self._emit = emit
        self._should_stop = should_stop
        # Reentrant because :meth:`_publish` holds it ACROSS the emission - that
        # is what makes the "stopped means stopped" guarantee airtight - and a
        # slot on the far end is entitled to answer a picture by stopping the
        # pump that sent it.
        self._lock = threading.RLock()
        self._stopped = False
        self._thread: threading.Thread | None = None
        #: Pictures handed to the window, and grabs that produced none.
        self.frames = 0
        self.failures = 0

    def start(self) -> None:
        """Begin pumping, at most once. Called once DEPTH has delivered."""
        with self._lock:
            if self._stopped or self._thread is not None or self._should_stop():
                return
            self._thread = threading.Thread(target=self._run, name=COLOUR_THREAD_NAME, daemon=True)
            self._thread.start()
        LOG.info("colour pump started, after the first depth frame")

    def stop(self) -> None:
        """End the pump and forbid any further emission. Bounded, idempotent."""
        with self._lock:
            already, self._stopped = self._stopped, True
            thread = self._thread
            # A stop reached from the pump's OWN thread - a colour slot deciding
            # it has seen enough - cannot join itself, and has no need to: the
            # flag is set, so nothing further is published and the loop ends at
            # its next turn.
            joinable = thread is not None and thread is not threading.current_thread()
        if already or thread is None:
            return
        if joinable:
            thread.join(COLOUR_STOP_TIMEOUT_S)
            if thread.is_alive():
                LOG.warning(
                    "the colour grabber has not finished within %.0fs; it can no longer reach "
                    "the window and it is a daemon thread, so it cannot outlast the application",
                    COLOUR_STOP_TIMEOUT_S,
                )
        LOG.info(
            "colour pump ended: %d pictures shown, %d grabs without one",
            self.frames,
            self.failures,
        )

    def _done(self) -> bool:
        with self._lock:
            if self._stopped:
                return True
        return self._should_stop()

    def _publish(self, frame: bytes) -> None:
        """Hand one picture to the window, unless the pump has been stopped.

        Under the same lock :meth:`stop` sets its flag with, so a picture
        grabbed in the instant before Stop cannot arrive in a window that has
        already moved on. Cheap to hold: the far end is a one-slot channel that
        does not wait for the GUI.
        """
        with self._lock:
            if self._stopped:
                return
            self.frames += 1
            self._emit(frame)

    def _run(self) -> None:
        """The pump itself. COLOUR THREAD. Never raises into the depth stream."""
        import tempfile

        from scanner3d.rgb_frame import V4l2RgbFrameBackend

        statuses = 0
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)
            frame = target / "rgb-frame.jpg"
            backend = V4l2RgbFrameBackend()
            while not self._done():
                try:
                    outcome = backend.run(self._serial, target)
                except Exception as exc:
                    # Colour is a convenience for framing. Losing it must never
                    # take the depth stream down with it - but it must not
                    # vanish silently either, or a blank colour panel is
                    # unexplainable. Reported once and then given up on: a
                    # grabber that raised on the device is not going to succeed
                    # on the next turn of this loop, and retrying it twice a
                    # second for a four-minute capture is a thousand identical
                    # lines in a log whose only purpose is being read afterwards.
                    self.failures += 1
                    LOG.warning("colour grab failed, giving up: %s", exc)
                    return
                status = outcome.as_dict().get("status")
                if status != "ok":
                    # Not a failure of the run - the depth stream is unaffected
                    # and the next grab may well succeed - so it is reported on
                    # the same "first few, then summaries" budget the live model
                    # failures use rather than once per grab.
                    statuses += 1
                    self.failures += 1
                    if statuses <= FAILURES_REPORTED:
                        LOG.info("colour grab status %s (%d so far)", status, statuses)
                    elif statuses % FAILURE_SUMMARY_EVERY == 0:
                        LOG.info("colour grab status %s, %d times now", status, statuses)
                if frame.exists():
                    payload = frame.read_bytes()
                    frame.unlink(missing_ok=True)
                    self._publish(payload)


def stream_with_colour(
    worker: Worker,
    serial: str | None,
    on_frame: Callable[[bytes, FrameRecord], None],
    *,
    frames: int,
    decimate: int | Cadence,
    duration_s: float,
    after_frame: Callable[[bytes, FrameRecord], None] | None = None,
    on_delivery: Callable[[bytes, FrameRecord], None] | None = None,
    exposure: DepthExposureSession | None = None,
) -> StreamResult:
    """Run the depth stream with the colour camera pumped alongside it.

    Shared by preview and capture because the ORDER is a device requirement
    rather than a preference. Launching the grabber first meant it sat timing
    out while depth was still starting and the first picture took 22 s to appear
    instead of about one; and starting no grabber at all during a capture - which
    is what happened until now - meant the colour panel froze for the entire
    sweep, at exactly the moment the operator is deciding where to point next.

    ``serial`` may be ``None``. A scanner whose serial could not be read is
    still perfectly capturable, and colour is the part that is given up.

    ``on_delivery`` is offered every COMPLETE delivery rather than every keep,
    and is how the depth view moves at the rate the scanner is delivering while
    the writing and the alignment stay decimated. It is optional because the
    preview path runs at ``decimate=1``, where the two are the same frames.

    ``decimate`` is passed straight through and may be a controller as well as a
    number - see :func:`~scanner3d.v4l2_stream.stream_frames`. Nothing here
    reads it, so a spacing that varies changes neither the colour pump nor the
    order the two streams are started in.

    ``after_frame`` is offered the same frames as ``on_frame``, after the driver
    has its buffer back. Passed straight through; see
    :func:`~scanner3d.v4l2_stream.stream_frames` for why the distinction
    matters.

    ``exposure`` is a prepared shorter-exposure session (its baseline already
    read), and only a capture passes one. The stream is then the one the
    session was proven on: bound to the session's serial, eight buffers, the
    write and settle count on its ``stream_control`` hook, the 20 ms restore on
    its ``before_streamoff`` hook, and a stop as soon as a write fails to
    verify. The colour camera is NOT pumped: every grab opens and closes an
    RGB stream, and those closes would land among the exposure's controls -
    see the note above :data:`DEPTH_EXPOSURE_CHOICES_US`. ``None`` - every
    preview, and every 20 ms capture - is the exact stream this always ran.
    """
    from scanner3d.v4l2_stream import stream_frames

    pump = (
        ColourPump(serial, worker.colour.emit, should_stop=lambda: worker.cancelled)
        if serial and exposure is None
        else None
    )

    started = False

    def delivered(buf: bytes, record: FrameRecord) -> None:
        # Depth first, always. The frame is what the run is FOR, and starting
        # the pump is the last thing done with the FIRST one - once, here, and
        # not once per frame. :meth:`ColourPump.start` refuses a second thread
        # by itself as well, but a callback that asks per frame is a callback
        # one edit away from meaning it.
        #
        # The FIRST COMPLETE DELIVERY, which at a decimation above one arrives
        # before the first keep does. What the RGB camera needs is a depth
        # stream that is running, and a delivery is proof of exactly that;
        # waiting for a frame this run happens to want to save would delay the
        # colour view for no reason the device knows about.
        nonlocal started
        if on_delivery is not None:
            on_delivery(buf, record)
        if pump is not None and not started:
            started = True
            pump.start()

    try:
        if exposure is not None:
            session = exposure
            return stream_frames(
                serial=session.serial,
                frames=frames,
                decimate=decimate,
                duration_s=duration_s,
                on_frame=on_frame,
                after_frame=after_frame,
                on_delivery=delivered,
                # A write that did not verify ends the run at once: nothing
                # after it is worth keeping, and the restore is owed either way.
                should_stop=lambda: worker.cancelled or session.should_stop(),
                buffers=EXPOSURE_STREAM_BUFFERS,
                stream_control=_reported_exposure_control(worker, session),
                before_streamoff=session.before_streamoff,
            )
        return stream_frames(
            frames=frames,
            decimate=decimate,
            duration_s=duration_s,
            on_frame=on_frame,
            after_frame=after_frame,
            on_delivery=delivered,
            # Stopping through the flag rather than by raising: the stream
            # re-queues the buffer first, and every frame already written stays
            # written.
            should_stop=lambda: worker.cancelled,
        )
    finally:
        # Every path out: the stream's own end, the operator's Stop, and an
        # exception on the way through. A pump that survives any of them keeps
        # the RGB node away from the next run and keeps drawing into a window
        # that is no longer showing this capture.
        if pump is not None:
            pump.stop()
        # AFTER the stop, and never before it: the stop is what guarantees no
        # further picture can be published, so this is the last one there will
        # ever be. Stopping the pump closes the door on future emissions but
        # says nothing about a picture already in the slot with its wake-up
        # posted - and that one, drawn whenever the GUI next gets a turn, would
        # land in whatever run is on screen by then. Frames already APPLIED are
        # untouched: this empties one slot, it does not undraw anything.
        if worker.colour.discard():
            LOG.info("colour: a picture offered before teardown was dropped rather than shown")


def _depth_frame_time_us() -> int:
    """The frame time the next capture uses, in microseconds, from the config file.

    ``[captures] depth_frame_time_ms``, or the power-on 20 ms. A file that cannot
    be read, or states a value the control would refuse, is logged and the
    capture keeps 20 ms, the value that sends nothing, as the exposure does.
    """
    try:
        return effective_depth_frame_time_ms() * 1000
    except ConfigFileUnreadable as exc:
        LOG.error("capture depth frame time not read, keeping the power-on 20 ms: %s", exc)
        return POWER_ON_FRAME_TIME_US


def depth_exposure_choice() -> QComboBox:
    """The capture's depth-exposure control: every accepted value, power-on first.

    Each entry carries its value in microseconds as its data, which is what
    :meth:`ScannerWindow._depth_exposure_us` reads - never the text.
    """
    choice = QComboBox()
    for exposure_us in DEPTH_EXPOSURE_CHOICES_US:
        power_on = " (power-on)" if exposure_us == POWER_ON_EXPOSURE_US else ""
        choice.addItem(f"{exposure_us // 1000} ms{power_on}", exposure_us)
    choice.setToolTip(DEPTH_EXPOSURE_TOOLTIP)
    return choice


def _exposure_status(
    title: str, summary: str, action: str, *, severity: str, priority: int, detail: str = ""
) -> ScanStatus:
    """One answer on the status card about the capture's depth exposure."""
    return ScanStatus(
        source=SCAN_STATUS_EXPOSURE_SOURCE,
        title=title,
        summary=summary,
        action=action,
        severity=severity,
        priority=priority,
        detail=detail,
    )


def _preparing_status(session: DepthExposureSession) -> ScanStatus:
    """What the card says from the capture's start until its exposure is written."""
    return _exposure_status(
        f"PREPARING THE {session.exposure_us / 1000:g} ms EXPOSURE",
        "Waiting for the preview to close and the scanner to settle, then reading its timing.",
        "Hold still; the capture starts by itself.",
        severity="info",
        priority=25,
    )


def _colour_grabber_running() -> bool:
    """Whether any colour grabber thread is still alive, and so may still stream.

    Asked by name rather than of one pump, because the pump that matters
    belongs to a PREVIEW that has already handed its worker back: a grabber
    whose join timed out is a daemon that nothing else still holds.
    """
    return any(
        thread.name == COLOUR_THREAD_NAME and thread.is_alive() for thread in threading.enumerate()
    )


#: The check that makes the quiet window's waiting answerable to Stop, or
#: ``None`` while nothing may interrupt it. Armed by
#: :meth:`ScannerWindow._prepare_depth_exposure` around ``session.prepare()``
#: and by nothing else: the same witnesses run the session's quiet boundary
#: after the stream has closed, and a Stop must never cut short the restore
#: that the Stop has itself made necessary. A context variable rather than a
#: flag on the session, so it belongs to the worker thread that armed it.
_STOP_CHECK: ContextVar[Callable[[], None] | None] = ContextVar("exposure_stop_check", default=None)


def _look_for_stop() -> None:
    """Raise :class:`Stopped` when the armed check says the operator pressed Stop."""
    check = _STOP_CHECK.get()
    if check is not None:
        check()


def _wait_unless_stopped(worker: Worker, finished: Callable[[int], bool], limit_s: float) -> bool:
    """Wait up to ``limit_s`` for ``finished``, one :data:`STOP_POLL_S` at a time. WORKER THREAD.

    ``finished`` is a Qt-style ``wait(msec)``: True once what it waits for has
    happened, False when the slice it was given ran out. A plain
    ``wait(20000)`` does not hear Stop for its whole length; this asks the same
    question in short slices and looks at the worker before each.

    Returns True when ``finished`` did, and False when the budget ran out or
    the operator had pressed Stop: the caller's next ``worker.check()`` tells
    the two apart, and raises for Stop first. The budget is a count of slices,
    so a stand-in whose ``wait`` returns at once is asked as many times as the
    budget allows instead of being spun on a clock.
    """
    for _ in range(max(1, math.ceil(limit_s / STOP_POLL_S))):
        if worker.cancelled:
            return False
        if finished(round(STOP_POLL_S * 1000)):
            return True
    return False


class _StoppableWitness:
    """A USB identity witness whose observing Stop can cut short. WORKER THREAD.

    Wraps whatever :attr:`DeviceSeams.witness` built and is that witness for
    everything but ``observe``: ``report`` is the inner witness's own dict, and
    any other attribute is the inner witness's too. While :data:`_STOP_CHECK` is
    armed, ``observe`` is taken in :data:`STOP_POLL_S` slices with a look at
    Stop before each and after the last. Otherwise it passes straight through,
    unchanged, so the observation that follows a stream closing still runs to
    its end whatever was pressed.

    A sliced pass takes one reading more per slice than an unbroken one, since
    each slice opens with a reading. That is a few more sysfs reads, and it
    changes nothing the quiet window judges: it looks only at the last
    seconds' worth.
    """

    def __init__(self, inner: IdentityWitness) -> None:
        self._inner = inner
        self.report: dict[str, Any] = inner.report

    def observe(self, phase: str, seconds: float) -> None:
        check = _STOP_CHECK.get()
        if check is None:
            self._inner.observe(phase, seconds)
            return
        slices = max(1, math.ceil(seconds / STOP_POLL_S))
        for _ in range(slices):
            check()
            self._inner.observe(phase, seconds / slices)
        check()

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)


def _stop_aware_seams(seams: DeviceSeams) -> DeviceSeams:
    """``seams`` with the quiet window's waiting made answerable to Stop.

    The six seconds before a session's first control are sysfs only: nothing
    is sent in them, so a Stop has nothing to wait for. The window lives in
    :mod:`scanner3d.depth_exposure`, which gives a Stop no way in, so this
    supplies the seams instead. The witnesses it builds observe in slices, and
    each quiet boundary looks at Stop before it starts and after it ends -
    which also covers a boundary that does not observe through its witness.
    None of it acts until :data:`_STOP_CHECK` is armed.
    """
    build_witness = seams.witness
    quiet_boundary = seams.quiet_stop

    def witness(serial: str) -> IdentityWitness:
        return _StoppableWitness(build_witness(serial))

    def quiet_stop(settled: Any) -> None:
        _look_for_stop()
        quiet_boundary(settled)
        _look_for_stop()

    return replace(seams, witness=witness, quiet_stop=quiet_stop)


@dataclass(frozen=True, slots=True)
class UsbPlace:
    """Where a scanner sat on the USB bus: its bus, its device number and its port.

    The device number is what changes when the scanner is enumerated again.
    That happens after a replug, and also after every stream close - which is
    why nothing in this application opens a stream while the hold stands.
    """

    bus: int
    devnum: int
    usb_path: str


@dataclass(frozen=True, slots=True)
class PlaceLookup:
    """Where the scanner is now, or why that is not one answer."""

    place: UsbPlace | None
    reason: str = ""


@dataclass(frozen=True, slots=True)
class ExposureLatch:
    """A restoration that could not be verified, as it is kept on disk.

    The scanner keeps a shorter exposure until it loses power, and a 20 ms
    capture reads nothing that would notice. So the hold that follows a failed
    restoration has to outlive the window that raised it (code review
    2026-10-15, item 10): this is that hold, written when it is raised and
    removed when the operator acknowledges it with the scanner seen to have
    been enumerated again.
    """

    #: The operator's sentence, which is also the banner's text.
    message: str
    #: The scanner that may still be at the shorter exposure, when known.
    serial: str | None = None
    exposure_us: int | None = None
    #: UTC, ``YYYY-MM-DDTHH:MM:SSZ``.
    latched_at: str | None = None
    #: The capture folder whose restoration failed, when there was one.
    capture: str | None = None
    #: Where that scanner was on the bus when the hold was raised. The
    #: acknowledgement is refused while it is still there. ``None`` when it was
    #: not one answer - the scanner had gone, or two were attached.
    place: UsbPlace | None = None

    def as_json(self) -> dict[str, object]:
        return {
            "schema_version": EXPOSURE_LATCH_SCHEMA,
            "message": self.message,
            "serial": self.serial,
            "exposure_us": self.exposure_us,
            "latched_at": self.latched_at,
            "capture": self.capture,
            "place": None
            if self.place is None
            else {
                "bus": self.place.bus,
                "devnum": self.place.devnum,
                "usb_path": self.place.usb_path,
            },
        }


def exposure_latch_path() -> Path:
    """Where the hold is kept: beside the config file. Not created, and need not exist."""
    return config_path().parent / EXPOSURE_LATCH_NAME


def _utc_stamp() -> str:
    return datetime.now(UTC).isoformat(timespec="seconds").replace("+00:00", "Z")


def save_exposure_latch(latch: ExposureLatch) -> Path:
    """Write the hold so that the file is whole or absent, and say where. May raise OSError."""
    target = exposure_latch_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(f".{target.name}.tmp")
    try:
        with temporary.open("w", encoding="utf-8") as handle:
            handle.write(json.dumps(latch.as_json(), indent=2, sort_keys=True) + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        temporary.replace(target)
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise
    return target


def remove_exposure_latch() -> None:
    """Delete the hold. A file that is already gone is the same fact. May raise OSError."""
    exposure_latch_path().unlink(missing_ok=True)


def _unreadable_latch(path: Path, why: str) -> ExposureLatch:
    """The hold for a file that is there and cannot be understood.

    A file that cannot be read still says that something put it there, and the
    cost of holding on a wrong guess is one button press where the cost of
    releasing on one is a scan at the wrong exposure. So it holds, says why,
    and knows nothing about where the scanner was.
    """
    return ExposureLatch(
        message=(
            f"DEPTH EXPOSURE NOT RESTORED: {path} records that an earlier capture may have left "
            f"the scanner at a shorter exposure, but {why}. Unplug the scanner and plug it back "
            "in before the next capture."
        )
    )


def load_exposure_latch() -> ExposureLatch | None:
    """The hold a previous run left, or ``None`` when there is none. Never raises."""
    path = exposure_latch_path()
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    except (OSError, UnicodeDecodeError) as exc:
        return _unreadable_latch(path, f"it could not be read ({exc})")
    try:
        data = json.loads(text)
    except ValueError as exc:
        return _unreadable_latch(path, f"it is not valid JSON ({exc})")
    if not isinstance(data, dict):
        return _unreadable_latch(path, "it is not a JSON object")
    message = data.get("message")
    if data.get("schema_version") != EXPOSURE_LATCH_SCHEMA or not isinstance(message, str):
        return _unreadable_latch(path, "it is not a version this window writes")

    def text_of(key: str) -> str | None:
        value = data.get(key)
        return value if isinstance(value, str) else None

    exposure_us = data.get("exposure_us")
    raw_place = data.get("place")
    place: UsbPlace | None = None
    if isinstance(raw_place, dict):
        bus, devnum, usb_path = (raw_place.get(key) for key in ("bus", "devnum", "usb_path"))
        if isinstance(bus, int) and isinstance(devnum, int) and isinstance(usb_path, str):
            place = UsbPlace(bus, devnum, usb_path)
    return ExposureLatch(
        message=message,
        serial=text_of("serial"),
        exposure_us=exposure_us if isinstance(exposure_us, int) else None,
        latched_at=text_of("latched_at"),
        capture=text_of("capture"),
        place=place,
    )


def _look_up_scanner(serial: str | None) -> PlaceLookup:
    """Where the scanner is on the USB bus right now, from sysfs alone. Never raises.

    ``serial`` names the scanner when it is known. Without one, a single
    attached scanner is taken to be it, and anything else is not one answer.
    """
    try:
        devices = list(find_scanners())
    except Exception as exc:
        return PlaceLookup(None, f"the USB bus could not be listed: {exc}")
    if serial is not None:
        devices = [device for device in devices if device.serial == serial]
        if not devices:
            return PlaceLookup(None, f"no attached scanner has serial {serial}")
    elif not devices:
        return PlaceLookup(None, "no scanner is attached")
    if len(devices) != 1:
        return PlaceLookup(
            None, f"{len(devices)} scanners are attached and the held one cannot be told apart"
        )
    device = devices[0]
    if device.bus_number is None or device.device_number is None:
        return PlaceLookup(None, "its bus or device number could not be read")
    return PlaceLookup(UsbPlace(device.bus_number, device.device_number, device.usb_path))


def _replug_not_seen(latch: ExposureLatch | None) -> str | None:
    """Why the USB bus does not show the scanner replugged, or ``None`` when it does.

    The bus is all that can be asked without touching the scanner, and it
    cannot prove a power cycle: a stream close enumerates the scanner again
    without one. What it can refuse is the acknowledgement that nothing at all
    has happened since - the scanner not there, or exactly where it was.
    """
    where = _look_up_scanner(None if latch is None else latch.serial)
    again = f'press "{EXPOSURE_ACKNOWLEDGE_TITLE}" again'
    if where.place is None:
        return (
            f"The scanner cannot be seen on the USB bus ({where.reason}). Plug it back in, give "
            f"it a few seconds, then {again}."
        )
    recorded = None if latch is None else latch.place
    if recorded is not None and where.place == recorded:
        return (
            "The scanner has not been unplugged since its exposure failed to restore: it is "
            f"still on bus {recorded.bus} as device {recorded.devnum} at port "
            f"{recorded.usb_path}, and a replug gives it a new device number. Unplug it, plug it "
            f"back in, then {again}. If it was power-cycled some other way, delete "
            f"{exposure_latch_path()} and restart this window."
        )
    return None


def _exposure_owed_message(session: DepthExposureSession) -> str | None:
    """The operator's sentence when the scanner may still be at the shorter exposure, else None.

    ``None`` for a session that never wrote - refused, stopped or failed before
    the first delivery, so nothing could be left behind - and for one whose
    restoration was read back.
    """
    if not session.written:
        return None
    if session.outcome in (Restoration.IN_STREAM_VERIFIED, Restoration.POST_QUIET_RESTORED):
        return None
    if session.outcome is Restoration.FAILED:
        return session.failure_message()
    return (
        "DEPTH EXPOSURE NOT RESTORED: the capture ended before the scanner's exposure "
        f"could be read back. The scanner may still be at the "
        f"{session.exposure_us / 1000:g} ms exposure until it is power-cycled: unplug "
        "it and plug it back in before the next capture."
    )


def _remember_unrestored_exposure(session: object, *, still_running: bool) -> None:
    """Leave the hold behind for the next window when this one closes owing a restore.

    Called with the window going away. Nothing after that point raises the
    banner - the capture's endings are queued to a GUI thread that will not run
    them - so this is the only chance to remember it. Best effort: a file that
    cannot be written is logged, there being no one left to tell.

    ``still_running`` is a capture that never returned in the time it was
    given; otherwise the session is asked what its job left.
    """
    serial = getattr(session, "serial", None)
    exposure_us = getattr(session, "exposure_us", None)
    if still_running:
        shorter = f"{exposure_us / 1000:g} ms" if isinstance(exposure_us, int) else "shorter"
        message: str | None = (
            "DEPTH EXPOSURE NOT RESTORED: the window was closed before the capture could read "
            f"the scanner's exposure back. The scanner may still be at the {shorter} exposure "
            "until it is power-cycled: unplug it and plug it back in before the next capture."
        )
    elif isinstance(session, DepthExposureSession):
        message = _exposure_owed_message(session)
    else:
        message = None
    if message is None:
        return
    serial = serial if isinstance(serial, str) else None
    latch = ExposureLatch(
        message=message,
        serial=serial,
        exposure_us=exposure_us if isinstance(exposure_us, int) else None,
        latched_at=_utc_stamp(),
        place=_look_up_scanner(serial).place,
    )
    try:
        written = save_exposure_latch(latch)
    except OSError as exc:
        LOG.error("the depth exposure hold could not be saved on closing: %s", exc)
    else:
        LOG.error("window closing with the exposure owed; hold saved to %s: %s", written, message)


def _reported_exposure_control(worker: Worker, session: DepthExposureSession) -> StreamControl:
    """The session's per-delivery control, telling the operator as each step lands.

    STREAM THREAD, once per delivery, with the delivery's buffer already back
    with the driver. The session does all of the work - the write and its
    readback on the first complete delivery, then the settle count - and this
    only notices when each has happened, so the operator is told once each
    rather than left watching a capture that saves nothing for its first few
    seconds. It never raises: the session's own hook does not, and neither
    does anything here.
    """
    requested = f"{session.exposure_us / 1000:g} ms"
    said_written = False
    said_settled = False

    def control(fd: int, record: FrameRecord) -> None:
        nonlocal said_written, said_settled
        session.stream_control(fd, record)
        if session.written and not said_written:
            said_written = True
            if session.applied_verified and session.applied_readback is not None:
                readback = ", ".join(
                    f"{key} {value}" for key, value in session.applied_readback.items()
                )
                LOG.info(
                    "depth exposure %s written at delivery %s and read back: %s",
                    requested,
                    session.applied_at_delivery,
                    readback,
                )
                worker.progress.emit(
                    f"\nDepth exposure {requested} written on the capture's own stream at "
                    f"delivery {session.applied_at_delivery} and read back ({readback}). The next "
                    f"{SETTLE_DELIVERIES} frames and at least {SETTLE_SECONDS:g} s are discarded "
                    "while it settles; nothing is saved until then."
                )
                worker.exposure_state.emit(
                    _exposure_status(
                        f"SETTLING THE {requested} EXPOSURE",
                        "The first frames after the change are discarded, never saved.",
                        "Keep the scanner on the object; saving starts by itself.",
                        severity="info",
                        priority=25,
                    )
                )
            else:
                LOG.error("depth exposure %s did not verify: %s", requested, session.abort_reason)
                worker.progress.emit(
                    f"\nDepth exposure {requested} NOT accepted: {session.abort_reason}. Nothing "
                    "is kept and the capture is stopping; whether the scanner reads back 20 ms "
                    "is reported once its stream has closed."
                )
        if session.first_keepable is not None and not said_settled:
            said_settled = True
            LOG.info("depth exposure settled; frames kept from delivery %d", session.first_keepable)
            worker.progress.emit(
                f"\nDepth exposure {requested} settled: frames are saved from delivery "
                f"{session.first_keepable} on."
            )
            worker.exposure_state.emit(None)

    return control


@dataclass(frozen=True, slots=True)
class CaptureRun:
    """The capture one Start began: its own folder and its own project file.

    Made once, in :meth:`ScannerWindow._start_capture`, and assigned by nothing
    else, so every ending of that capture finds the project it belongs to. The
    window's ``_project_path`` is not that: Reconstruct points it at whichever
    scan it was asked to open. A Stop that arrived during a reconstruction used
    to write the capture ending into that other scan's project file -
    ``stopped_early``, the frame counts of the last capture's folder and
    possibly its ``tracking_lost`` (code review 2026-10-15, item 7).
    """

    directory: Path
    #: ``None`` when the project file could not be written; the frames are
    #: still captured, and there is then nothing for an ending to update.
    project_path: Path | None


@dataclass(frozen=True, slots=True)
class _FrameCounts:
    """What a finished capture folder holds, split by what it can be used for.

    Two numbers rather than one, because after a recovery they are genuinely
    two different facts and only the first is a scan: ``frames`` are the frames
    the reader hands over as one reconstructable sequence, and ``excluded`` are
    the frames written while tracking was lost, kept exactly where they were as
    evidence and deliberately not part of it. Reporting only the first made a
    recovered capture finish on a SMALLER number than the live saved counter had
    already shown, with nothing said about the difference.
    """

    frames: int
    excluded: int
    #: How many pieces the capture was scanned in (since 2026-09-30): 1 for a
    #: capture that was never paused and never lost tracking.
    pieces: int = 1

    @property
    def total(self) -> int:
        """Every raw frame on disk - which is what the live counter counted."""
        return self.frames + self.excluded


def _raw_frames_on_disk(directory: Path) -> int:
    """Every raw frame under a capture folder, with no reader in between.

    Recursive, because a capture repositioned mid-sweep keeps its later frames
    in each boundary's own directory; and counted whether or not the reader
    would hand them over, because this is the number the live counter showed
    and the frames written after a loss are still frames on disk.
    """
    return sum(1 for _ in directory.rglob(FRAME_GLOB))


def _recorded_frame_times(directory: Path) -> list[float] | None:
    """The delivery times of the frames the reader hands over, for the project file.

    The turntable registration needs them when the interval between kept
    frames varied, which held spacing makes the rule; taken here from the
    files while they are fresh, because a copied capture can lose them. None
    when the reader refuses the folder: no times for frames nobody can read.
    """
    try:
        paths = read_capture_sequence(directory).paths
    except ScannerError, OSError:
        return None
    return list(frame_times(paths))


def _has_tracking_loss_record(directory: Path | None) -> bool:
    """Whether the capture folder itself records that tracking was lost."""
    return directory is not None and (directory / TRACKING_LOSS_RECORD_NAME).is_file()


def _frame_counts(directory: Path | None) -> _FrameCounts:
    """What a finished capture left, counted authoritatively.

    Through :func:`~scanner3d.capture_sequence.read_capture_sequence` rather
    than a glob, because a capture that was repositioned mid-sweep keeps the
    frames after each boundary in that boundary's own directory - and a glob of
    the root would report the capture as having stopped at the pause. A folder
    the reader refuses is reported as nothing rather than guessed at: these
    numbers go into a sentence telling the operator their frames are safe, and
    that sentence must not be the only place a broken capture folder is
    discovered.
    """
    if directory is None:
        return _FrameCounts(frames=0, excluded=0)
    try:
        sequence = read_capture_sequence(directory)
    except (CaptureSequenceUnreadable, OSError) as exc:
        LOG.warning("cannot count the frames in %s: %s", directory, exc)
        return _FrameCounts(frames=0, excluded=0)
    return _FrameCounts(
        frames=len(sequence.frames),
        excluded=len(sequence.excluded),
        pieces=len(sequence.as_pieces()),
    )


def _pieces_note(counts: _FrameCounts) -> str:
    """One sentence for a capture scanned in pieces, or "" for one that was not."""
    if counts.pieces < 2:
        return ""
    return (
        f"This capture was scanned in {counts.pieces} pieces. Reconstruct registers each on its "
        "own and joins them by evidence; a piece it cannot place safely is left out, and the "
        "report names it and says why."
    )


def _excluded_note(counts: _FrameCounts) -> str:
    """One sentence accounting for frames on disk that are not the scan, or "".

    Said only when there are any, and always beside the reconstructable count
    rather than instead of it. A capture that recovered from a tracking loss
    wrote more files than it hands over, and the live saved counter counted all
    of them - so an ending that printed only the smaller number would look like
    frames had gone missing, and one that printed only the larger would be
    calling failure evidence part of the scan.
    """
    if not counts.excluded:
        return ""
    return (
        f"{counts.excluded} further frame(s) - {counts.total} files in all - were written while "
        "tracking was lost. They are still on disk exactly where they were written, as the "
        f"evidence for that loss, and they are NOT part of the {counts.frames} reconstructable "
        "frames above."
    )


#: The pause-channel state a capture publishes, once, when the loss it has
#: contained could not be made durable: there is NO ``tracking-loss.json`` in
#: the folder, and the capture is cancelling itself because every frame it went
#: on to write would be unmarked in a sequence nothing records as broken. It
#: travels on that channel because it drives the same banner, the same label and
#: the same control the pause states drive, and a second channel for one
#: terminal message would be a second thing to keep in step with them.
#:
#: It is the only loss the window gets a state for. Since 2026-09-30 a loss that
#: IS recorded ends its piece and the scan carries on in the next one, and the
#: window hears of it only as that piece's ordinary ``running`` state and card;
#: the ``tracking_lost``, ``recovering_tracking`` and ``tracking_recovered``
#: states, and the handlers that drew them, were removed on 2026-10-15 when
#: nothing was left to publish them. A banner that pointed the operator at a
#: record that is not there would be telling a later reader - through the same
#: sentence - that the folder carries its own explanation when it does not.
TRACKING_LOSS_UNRECORDED_STATE: Final = "tracking_loss_unrecorded"

#: What a piece's card says once a search has found the object and the next has
#: to confirm it (since 2026-09-30: the owner's live Resume of that day took 32 s
#: because the scanner kept moving between the searches that would have
#: confirmed it).
FOUND_CONFIRMING_SUMMARY: Final = "Found it — confirming, hold still"


@dataclass(frozen=True)
class JobProgress:
    """One reading of a reconstruction's progress, taken from its own report line.

    ``done`` and ``total`` are both present or both absent: a line such as
    "fused frame 9/146" is a count, and a line that opens a stage without one
    ("looking for revisited viewpoints") is a stage the bar can name but not
    measure.
    """

    stage: str
    done: int | None = None
    total: int | None = None


#: The report lines a reconstruction writes, in the words it writes them, and
#: the stage each one belongs to. The bar is drawn from the same lines the
#: report panel shows, so it can never say something the panel does not: a
#: line with a count moves the bar, a line that opens a stage names it, and
#: everything else - summaries, coherence, the folder written - leaves it be.
_JOB_STAGES: Final[tuple[tuple[re.Pattern[str], str], ...]] = (
    (re.compile(r"^read (\d+)/(\d+) input frames$"), "reading frames"),
    (re.compile(r"^aligning \d+ frames"), "aligning frames"),
    (re.compile(r"^aligned (\d+)/(\d+)$"), "aligning frames"),
    (re.compile(r"^placing \d+ frames"), "placing frames"),
    (re.compile(r"^placed (\d+)/(\d+)$"), "placing frames"),
    (re.compile(r"^looking for revisited viewpoints"), "finding revisits"),
    (re.compile(r"^optimising against"), "optimising"),
    (re.compile(r"^joint refinement: "), "refining poses"),
    (re.compile(r"^joint \d+ (\d+)/(\d+):"), "refining poses"),
    (re.compile(r"^checking reconstruction readiness"), "checking"),
    (re.compile(r"^fusing at "), "fusing frames"),
    (re.compile(r"^fused frame (\d+)/(\d+),"), "fusing frames"),
    (re.compile(r"^sampling the full-resolution frames"), "checking the surface"),
    (re.compile(r"^checking the fused surface"), "checking the surface"),
    (re.compile(r"^writing "), "writing"),
)


def reconstruction_progress(line: str) -> JobProgress | None:
    """What one report line of a reconstruction says about its progress, if anything."""
    text = line.strip()
    for pattern, stage in _JOB_STAGES:
        found = pattern.match(text)
        if found is None:
            continue
        if found.groups():
            return JobProgress(stage, int(found.group(1)), int(found.group(2)))
        return JobProgress(stage)
    return None


def capture_progress_text(
    saved: int, refreshed_at: int | None, refreshes: int, *, running: bool = True
) -> str:
    """What the model panel says about the capture it is showing.

    Two different facts, kept apart on purpose. ``saved`` advances on every
    frame written and is the heartbeat: while that number climbs, the capture is
    alive, whatever the picture below it is doing. ``refreshed_at`` is the saved
    frame count the accumulated model was last rebuilt at, and it moves far less
    often - a rebuild registers every aligned frame so far, so it is deliberately
    occasional.

    Conflating them is what made a working capture look dead: the 3D view
    changes subtly between refreshes on a slowly turning object, and with
    nothing else moving there was no way to tell "still scanning" from "stopped
    responding".

    ``running`` false is the same two counts after the capture has ended, by any
    route. The tense matters: a label still saying "Capturing" over a scan that
    stopped a minute ago is the same lie in the opposite direction.

    A pure function of its arguments so the sentence can be tested without a
    display; the caller owns the label.
    """
    if saved <= 0:
        return "No frames saved yet." if running else "No frames were saved."
    frames = "1 frame" if saved == 1 else f"{saved} frames"
    lead = f"Capturing: {frames} saved." if running else f"Capture ended: {frames} saved."
    if refreshed_at is None:
        tail = (
            "The model below appears once enough of them have aligned."
            if running
            else "Too few of them aligned to build a model here; Reconstruct still can."
        )
    else:
        rebuilds = "1 rebuild" if refreshes == 1 else f"{refreshes} rebuilds"
        tail = f"The model below was last rebuilt after {refreshed_at} of them ({rebuilds})."
    return f"{lead} {tail}"


@dataclass(frozen=True, slots=True)
class DistanceReadout:
    """The depth panel's distance line for one frame: what it says and how loudly.

    ``millimetres`` is the median depth rounded to the whole millimetre the text
    states, or None for a frame that returned nothing. ``advice`` is the
    tooltip, and carries no figure of the frame's own: the tooltip is rewritten
    only when the verdict changes, so a number in it would go stale on the next
    frame.
    """

    verdict: str
    text: str
    advice: str
    millimetres: int | None

    @property
    def warning(self) -> bool:
        """Outside the working range, on the near side or the far."""
        return self.verdict in {DISTANCE_TOO_CLOSE, DISTANCE_TOO_FAR}


def distance_readout(stats: FrameStats) -> DistanceReadout:
    """How far the scanner is from what it sees, judged against its working range.

    The figure is the median depth, in millimetres, of the pixels that returned
    a value: :attr:`~scanner3d.viewer.FrameStats.median_code`, which already
    leaves the no-return zeros out, times the sensor's 0.005 mm per code. It is
    the median of EVERYTHING that returned, not of the object alone - a wall
    behind a small object pulls it farther - and the tooltip says so.

    The figure is rounded first and the rounded figure is what is judged
    against :data:`~scanner3d.depth_plausibility.ENVELOPE_NEAR` and
    :data:`~scanner3d.depth_plausibility.ENVELOPE_FAR`, so the line can never
    read "200 mm - TOO FAR" against a 200 mm limit. A frame with no returns has
    a median code of 0 as a sentinel, not as a depth: it gets a sentence of its
    own and is never called too close.

    A pure function of its statistics so the sentences can be tested without a
    display; the caller owns the label.
    """
    # Local, exactly as _show_plausibility imports it, to keep the module graph
    # acyclic. Named for metres, but the value is millimetres per code
    # (docs/hardware.md, section 2), which is how every caller here uses it.
    from scanner3d.cli import DEPTH_SCALE_METRES as MILLIMETRES_PER_CODE

    span = f"{ENVELOPE_NEAR:.0f}-{ENVELOPE_FAR:.0f} mm"
    median_note = (
        "The figure is the median depth of every pixel that returned a value, not of the "
        "object alone: a wall behind a small object pulls it farther."
    )
    if stats.returned <= 0:
        return DistanceReadout(
            DISTANCE_NO_DEPTH,
            "DISTANCE — no depth returned",
            "No pixel of this frame returned a depth, so there is no distance to judge.",
            None,
        )
    millimetres = round(stats.median_code * MILLIMETRES_PER_CODE)
    if millimetres < ENVELOPE_NEAR:
        return DistanceReadout(
            DISTANCE_TOO_CLOSE,
            f"DISTANCE — TOO CLOSE  ({millimetres} mm; works at {span})",
            f"Move the scanner back from the object. It is specified for {span}. {median_note}",
            millimetres,
        )
    if millimetres > ENVELOPE_FAR:
        return DistanceReadout(
            DISTANCE_TOO_FAR,
            f"DISTANCE — TOO FAR  ({millimetres} mm; works at {span})",
            f"Move the scanner closer to the object. It is specified for {span}; beyond that "
            f"its depth agrees with itself less and a surface behind the object can come back "
            f"as phantom returns. {median_note}",
            millimetres,
        )
    return DistanceReadout(
        DISTANCE_IN_RANGE,
        f"DISTANCE — IN RANGE  ({millimetres} mm)",
        f"Inside the {span} the scanner is specified for. {median_note}",
        millimetres,
    )


class ScannerWindow(QMainWindow):
    """Capture and reconstruct, showing both what the scanner sees and what it has."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("3D Scanner")
        self.resize(1400, 820)
        self._worker: Worker | None = None
        self._firmware_worker: Worker | None = None
        self._preview_worker: Worker | None = None
        self._previous_stream: Worker | None = None
        #: Whether the running capture interrupted a preview. For the wording of
        #: the capture's last line only: NOTHING restarts the preview. See
        #: :meth:`_consume_preview_interrupted`.
        self._preview_interrupted = False
        self._capture_dir: Path | None = None
        #: The project file of the running capture, or of the capture last
        #: reconstructed; what the reconstruct chooser opens on.
        self._project_path: Path | None = None
        #: The capture this window last began, with the folder and project file
        #: THAT capture owns. Only :meth:`_start_capture` assigns it, so
        #: Reconstruct repointing ``_project_path`` cannot redirect a capture's
        #: ending; see :class:`CaptureRun`.
        self._capture_run: CaptureRun | None = None
        self._firmware = "reading..."
        # The heartbeat's counters. All live on the GUI thread and are written
        # only by its slots; the worker sends numbers, not state.
        self._saved_frames = 0
        self._model_refreshes = 0
        self._model_refreshed_at: int | None = None
        self._capturing = False
        self._async_coverage = True
        #: The bounded recent-yield window the depth warning is measured
        #: against. One window per RUN: reset where a preview or a capture
        #: BEGINS and where it ENDS by any route, and when the window closes,
        #: so a scan is never judged against the collapse of the scan before
        #: it and no warning outlives the run that raised it.
        self._return_health = ReturnHealthTracker()
        #: The value half of frame health - see
        #: :mod:`scanner3d.depth_plausibility`. Held beside the return tracker
        #: because the two answer different halves of one question and an
        #: operator needs both: where the returns are, and whether their
        #: distances describe a scene.
        self._static_regions = StaticRegionTracker()
        #: Which run the depth panel is currently showing. Bumped by
        #: :meth:`_begin_depth_run` and :meth:`_end_depth_run`; every depth
        #: frame is delivered through a slot that remembers the run it was
        #: connected for (:meth:`_frame_slot`), so a frame emitted by a preview
        #: that has already been stopped is dropped instead of redrawing the
        #: panel or seeding the next run's baseline. A queued signal really can
        #: arrive after the stop - that ordering is what this counter is for,
        #: rather than a hope about timing.
        self._depth_run = 0
        #: The last verdict shown, so the log records TRANSITIONS rather than a
        #: line per frame. Ten frames a second of "still sparse" is a flood
        #: that buries the moment it changed.
        self._return_verdict: str | None = None
        #: The running capture's pause request, or ``None`` between captures.
        #: Created by :meth:`_start_capture` and dropped when the capture ends by
        #: any route, so a Pause pressed against a finished scan cannot reach a
        #: worker that has gone.
        self._pause: PauseControl | None = None
        #: What the capture said when it lost tracking AND could not record it,
        #: or ``None``. Set once per capture and left set until the next one
        #: starts: the state is terminal, the capture is cancelling itself, and
        #: the failure that follows has to be named for what it is. It denies
        #: Pause, because the scan no longer knows where the object is.
        self._tracking_loss_unrecorded: str | None = None
        #: Aligned clouds the last model snapshot was built from. What decides
        #: whether Pause is offered, because it is the accepted geometry a
        #: relocalization would be measured against.
        self._aligned_frames = 0
        #: Independent capture, tracking and depth evidence contributes to one
        #: prominent operator answer.  The highest-priority current answer is
        #: drawn; full evidence remains in the technical log.
        self._scan_statuses: dict[str, ScanStatus] = {IDLE_SCAN_STATUS.source: IDLE_SCAN_STATUS}
        #: Secondary evidence and the event log are collapsed together by
        #: default. Hiding these widgets is presentation only; no evidence is
        #: dropped and no decision changes.
        self._technical_details_visible = False
        self._technical_widgets: list[QWidget | QAction] = []
        #: Compact live model metrics. The verbose model sentence remains
        #: available in technical details.
        self._coverage_well: float | None = None
        self._coverage_needs: float | None = None
        #: The running capture's shorter-exposure session, or ``None`` - for
        #: every 20 ms capture and between captures. Made on the GUI thread by
        #: :meth:`_start_capture`, prepared, streamed and finished by the
        #: capture job, and read back by :meth:`_end_depth_exposure` once that
        #: job has returned by any route.
        self._exposure_session: DepthExposureSession | None = None
        #: The operator's sentence for a restoration that could not be
        #: verified, while it is unacknowledged. It holds every further capture
        #: - a 20 ms capture reads nothing from the scanner that would notice
        #: it is still at the shorter exposure - until the operator says the
        #: scanner has been power-cycled. See :meth:`_hold_captures_for_replug`.
        self._exposure_unrestored: str | None = None
        #: The same hold as the file :func:`exposure_latch_path` names, with
        #: where the scanner sat when it was raised. ``None`` exactly when
        #: nothing is held (or the stand-in that set the message did not make
        #: one).
        self._exposure_latch: ExposureLatch | None = None

        self._build_toolbar()

        # Three views, sized by what each is FOR. Colour and depth are things
        # you glance at to check the scanner is seeing what you think it is;
        # the model is the thing you turn around and interrogate, so it gets
        # the room. Splitters throughout, because which one matters most
        # changes depending on whether you are framing or reviewing.
        monitors = QSplitter(Qt.Orientation.Vertical)
        monitors.addWidget(self._build_colour_panel())
        monitors.addWidget(self._build_depth_panel())
        monitors.setSizes([340, 340])

        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(monitors)
        split.addWidget(self._build_model_panel())
        split.setSizes([460, 940])

        centre = QWidget()
        layout = QVBoxLayout(centre)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.addWidget(self._build_exposure_alert())
        layout.addWidget(split, stretch=3)
        self._technical_toggle = QToolButton()
        self._technical_toggle.setCheckable(True)
        self._technical_toggle.setText("Show technical details")
        self._technical_toggle.setToolTip(
            "Show advanced capture settings, raw frame statistics, provenance, renderer "
            "information and the full event log."
        )
        self._technical_toggle.toggled.connect(self._toggle_technical_details)
        layout.addWidget(self._technical_toggle)
        self._report = QPlainTextEdit()
        self._report.setReadOnly(True)
        self._report.setPlaceholderText("Technical events appear here.")
        self._report.setMaximumHeight(190)
        layout.addWidget(self._report, stretch=1)
        self._register_technical_widget(self._report)
        self.setCentralWidget(centre)

        self.setStatusBar(QStatusBar())
        # After the results panel exists, because a viewer that has ALREADY
        # fallen back - a PySide6 with no OpenGL module at all - reports itself
        # into that panel the moment it is asked.
        self._show_viewer_backend(self._cloud.backend_description)
        # Before anything below touches the scanner. A hold from the last run
        # stands until the operator has replugged it, and the firmware read
        # that would otherwise follow borrows interface 0 - and the preview that
        # follows that opens a stream, which enumerates the scanner again and
        # would make the replug indistinguishable from this.
        held = ScannerWindow._restore_exposure_latch(self)
        if held:
            self._firmware = "not read (captures are held until the scanner is replugged)"
        self._refresh_device()
        if not held:
            self._start_firmware_read()

    # -- construction ------------------------------------------------------
    def _register_technical_widget(self, widget: QWidget | QAction) -> None:
        """Put one secondary widget or toolbar action behind Details."""
        widgets = getattr(self, "_technical_widgets", None)
        if widgets is None:
            # Small panel-only test fixtures deliberately own no application
            # shell. In that context the panel remains self-describing.
            return
        widgets.append(widget)
        widget.setVisible(self._technical_details_visible)

    def _set_technical_widget_visible(self, widget: QWidget, relevant: bool) -> None:
        """Respect Details while allowing a panel-only fixture to stand alone."""
        shown = getattr(self, "_technical_details_visible", True)
        widget.setVisible(relevant and shown)

    def _toggle_technical_details(self, shown: bool) -> None:
        """Show or collapse every diagnostic surface as one UI choice."""
        self._technical_details_visible = shown
        self._technical_toggle.setText(
            "Hide technical details" if shown else "Show technical details"
        )
        for widget in self._technical_widgets:
            widget.setVisible(shown)

    def _replace_scan_statuses(self, *statuses: ScanStatus) -> None:
        """Begin a new operator context with no stale warning from the last one."""
        self._scan_statuses.clear()
        for status in statuses:
            self._scan_statuses[status.source] = status
        self._render_scan_status()

    def _show_scan_status(self, status: ScanStatus) -> None:
        """Add or replace one source's current answer, then show the strongest."""
        self._scan_statuses[status.source] = status
        self._render_scan_status()

    def _clear_scan_status(self, source: str) -> None:
        """Withdraw one source without disturbing another source's warning."""
        self._scan_statuses.pop(source, None)
        self._render_scan_status()

    def _render_scan_status(self) -> None:
        """Render the highest-priority current status in three short lines."""
        if not hasattr(self, "_scan_status_title"):
            return
        statuses = getattr(self, "_scan_statuses", None)
        status = max(
            statuses.values() if statuses else (),
            key=lambda item: item.priority,
            default=IDLE_SCAN_STATUS,
        )
        style = SCAN_STATUS_STYLES.get(status.severity, SCAN_STATUS_STYLES["idle"])
        detail = status.detail or "\n".join(
            part for part in (status.summary, status.action) if part
        )
        self._scan_status_title.setText(status.title)
        self._scan_status_title.setStyleSheet(style)
        self._scan_status_title.setToolTip(detail)
        self._scan_status_summary.setText(status.summary)
        self._scan_status_summary.setToolTip(detail)
        self._scan_status_action.setText(f"Next: {status.action}" if status.action else "")
        self._scan_status_action.setVisible(bool(status.action))
        self._scan_status_action.setToolTip(detail)

    def _refresh_scan_metrics(self) -> None:
        """Keep the useful live numbers to one glanceable line."""
        saved = getattr(self, "_saved_frames", 0)
        capturing = getattr(self, "_capturing", False)
        coverage_well = getattr(self, "_coverage_well", None)
        coverage_needs = getattr(self, "_coverage_needs", None)
        aligned = getattr(self, "_aligned_frames", 0)
        if saved <= 0:
            text = "Starting scan…" if capturing else "No scan data yet."
        else:
            frame_word = "frame" if saved == 1 else "frames"
            parts = [f"{saved} {frame_word} saved"]
            if coverage_well is not None and coverage_needs is not None:
                parts.extend(
                    (
                        f"{100.0 * coverage_well:.0f}% covered",
                        f"{100.0 * coverage_needs:.0f}% still needs scanning",
                    )
                )
            elif aligned > 0:
                parts.append(f"{aligned} aligned")
            else:
                parts.append("building the first model")
            text = "  •  ".join(parts)
        self._scan_metrics.setText(text)

    def _build_toolbar(self) -> None:
        bar = QToolBar("Controls")
        bar.setMovable(False)
        self.addToolBar(bar)

        self._preview_action = QAction("Preview", self)
        self._preview_action.setCheckable(True)
        self._preview_action.setToolTip(
            "Show what the scanner sees without recording anything.\n"
            "Use it to frame and position the object before committing to a capture."
        )
        self._preview_action.toggled.connect(self._toggle_preview)
        bar.addAction(self._preview_action)

        self._capture_action = QAction("Start capture", self)
        self._capture_action.setToolTip(
            "Record a scan. You are asked for a name first - give it one you will\n"
            "recognise, or leave it blank and today's date and time are used.\n\n"
            "Every scan gets a brand-new folder of its own under the captures\n"
            "folder, so a scan can never be written on top of an earlier one. If\n"
            "the name is already taken, -2, -3 and so on are added."
        )
        self._capture_action.triggered.connect(self._start_capture)
        bar.addAction(self._capture_action)

        # Between Start and Stop, because that is the order they are reached in
        # and because Pause is the one of the three whose availability changes
        # DURING a run: it appears when the scan has enough of the object to
        # recognise itself by, and Stop is never anything but available.
        self._pause_action = QAction(PAUSE_TITLE, self)
        self._pause_action.setCheckable(True)
        self._pause_action.setToolTip(PAUSE_TOOLTIP)
        self._pause_action.setEnabled(False)
        self._pause_action.toggled.connect(self._toggle_pause)
        bar.addAction(self._pause_action)

        self._stop_action = QAction("Stop", self)
        self._stop_action.triggered.connect(self._stop)
        self._stop_action.setEnabled(False)
        bar.addAction(self._stop_action)

        self._recon_action = QAction(RECONSTRUCT_TITLE, self)
        self._recon_action.setToolTip(RECONSTRUCT_TOOLTIP)
        self._recon_action.triggered.connect(self._start_reconstruct)
        bar.addAction(self._recon_action)
        bar.addSeparator()

        self._captures_action = QAction("Captures folder...", self)
        self._captures_action.triggered.connect(self._choose_captures_dir)
        bar.addAction(self._captures_action)
        self._refresh_captures_action()
        ScannerWindow._register_technical_widget(self, bar.addSeparator())

        frames_label = QLabel(" frames ")
        ScannerWindow._register_technical_widget(self, bar.addWidget(frames_label))
        self._frames_spin = QSpinBox()
        self._frames_spin.setRange(30, 5000)
        self._frames_spin.setValue(DEFAULT_FRAMES)
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._frames_spin))

        decimate_label = QLabel(" use 1 frame in every ")
        ScannerWindow._register_technical_widget(self, bar.addWidget(decimate_label))
        self._decimate_spin = QSpinBox()
        self._decimate_spin.setRange(1, 10)
        self._decimate_spin.setValue(DEFAULT_DECIMATE)
        self._decimate_spin.setToolTip(
            "Keeps every Nth frame as it arrives and discards the rest unexamined.\n"
            "It does NOT pick the best frame out of each group - nothing is compared.\n\n"
            "The point is spacing, not quality: frames arrive faster than the object\n"
            "turns, and near-identical frames add capture time without adding\n"
            "information. At the measured cadence, 3 gives roughly two degrees\n"
            "between kept frames on a turntable turning once in two minutes.\n\n"
            "For a HAND-CARRIED sweep set this to 1. The scanner delivers about\n"
            "4.5 depth frames a second, so keeping one in three triples the motion\n"
            "between the frames the tracker sees, and a hand moves the whole\n"
            "surface where a turntable moves it only near its rim."
        )
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._decimate_spin))

        #: Automatic spacing is opt-in now that full-rate tracking is viable.
        #: Coarsening while a hand pauses can discard the overlap needed when
        #: it starts moving again, before the controller can react. The default
        #: therefore keeps every frame even through a stationary interval.
        self._hold_cadence = QCheckBox("hold spacing")
        self._hold_cadence.setChecked(False)
        self._hold_cadence.setToolTip(
            "Treats the number to the left as a starting point and then moves it,\n"
            "between 1 and 10, to hold the MEASURED travel between kept frames\n"
            "inside the band that registers well.\n\n"
            "It keeps more frames when you speed up and fewer when you crawl, and\n"
            "any frame the tracker refuses makes it finer at once. It is not a fix\n"
            "for moving too fast: the finest it can go is every frame, which you\n"
            "can also just set here yourself. What it buys is the other end - a\n"
            "sweep so slow that each alignment measures noise rather than motion."
        )
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._hold_cadence))
        ScannerWindow._register_technical_widget(self, bar.addSeparator())

        depth_label = QLabel(" keep depths ")
        ScannerWindow._register_technical_widget(self, bar.addWidget(depth_label))
        self._depth_near = QSpinBox()
        self._depth_near.setRange(DEPTH_BAND_MIN, DEPTH_BAND_MAX)
        self._depth_near.setSuffix(" mm")
        self._depth_near.setToolTip(DEPTH_BAND_TOOLTIP)
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._depth_near))
        to_label = QLabel(" to ")
        ScannerWindow._register_technical_widget(self, bar.addWidget(to_label))
        self._depth_far = QSpinBox()
        self._depth_far.setRange(DEPTH_BAND_MIN, DEPTH_BAND_MAX)
        self._depth_far.setSuffix(" mm")
        self._depth_far.setToolTip(DEPTH_BAND_TOOLTIP)
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._depth_far))
        self._remember_band = QPushButton("Remember")
        self._remember_band.setToolTip(REMEMBER_BAND_TOOLTIP)
        self._remember_band.clicked.connect(self._remember_depth_band)
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._remember_band))
        self._load_depth_band()
        ScannerWindow._register_technical_widget(self, bar.addSeparator())

        # Beside the depth band because both are read once, when a capture
        # starts, and both are remembered the same way. A choice rather than a
        # number to type: every entry is a value the exposure session accepts.
        exposure_label = QLabel(" depth exposure ")
        exposure_label.setToolTip(DEPTH_EXPOSURE_TOOLTIP)
        ScannerWindow._register_technical_widget(self, bar.addWidget(exposure_label))
        self._exposure_choice = depth_exposure_choice()
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._exposure_choice))
        self._remember_exposure = QPushButton("Remember")
        self._remember_exposure.setToolTip(REMEMBER_EXPOSURE_TOOLTIP)
        self._remember_exposure.clicked.connect(self._remember_depth_exposure)
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._remember_exposure))
        self._load_depth_exposure()
        ScannerWindow._register_technical_widget(self, bar.addSeparator())

        compute_label = QLabel(" compute ")
        ScannerWindow._register_technical_widget(self, bar.addWidget(compute_label))
        self._backend = QComboBox()
        self._backend.addItems(["auto", "scipy", "numpy", "python"])
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._backend))
        self._gpu_normals = QCheckBox("GPU normals")
        self._gpu_normals.setChecked(True)
        self._gpu_normals.setToolTip(
            "Accelerate live normal estimation with OpenGL FP64 compute when available.\n"
            "Requires SciPy and PyOpenGL; self-tests the driver and reports CPU fallback.\n"
            "Tracking gates, saved depth resolution and offline reconstruction are unchanged."
        )
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._gpu_normals))

        workers_label = QLabel(" workers ")
        ScannerWindow._register_technical_widget(self, bar.addWidget(workers_label))
        self._workers = QSpinBox()
        self._workers.setRange(1, 32)
        self._workers.setValue(1)
        ScannerWindow._register_technical_widget(self, bar.addWidget(self._workers))
        ScannerWindow._register_technical_widget(self, bar.addSeparator())

        refresh = QPushButton("Refresh device")
        refresh.clicked.connect(self._refresh_device)
        bar.addWidget(refresh)

    def _build_exposure_alert(self) -> QWidget:
        """The banner a failed exposure restoration raises; hidden until one does.

        Above all three views and outside the technical details, because it is
        the one message in this window that asks for a physical action before
        anything else is done: until the scanner is power-cycled it may still
        be at the shorter exposure, and a 20 ms capture reads nothing from it
        that would notice. The button beside it is the acknowledgement that
        lets captures start again - see :meth:`_acknowledge_exposure_failure`.
        """
        alert = QWidget()
        row = QHBoxLayout(alert)
        row.setContentsMargins(0, 0, 0, 0)
        self._exposure_alert_text = QLabel("")
        self._exposure_alert_text.setWordWrap(True)
        self._exposure_alert_text.setStyleSheet(EXPOSURE_ALERT_STYLE)
        row.addWidget(self._exposure_alert_text, stretch=1)
        acknowledge = QPushButton(EXPOSURE_ACKNOWLEDGE_TITLE)
        acknowledge.setToolTip(EXPOSURE_ACKNOWLEDGE_TOOLTIP)
        acknowledge.clicked.connect(self._acknowledge_exposure_failure)
        row.addWidget(acknowledge)
        alert.setVisible(False)
        self._exposure_alert = alert
        return alert

    def _build_colour_panel(self) -> QWidget:
        """The colour camera: for framing, never recorded into the model."""
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        title = QLabel("Colour camera - for positioning")
        title.setStyleSheet("font-weight:bold;")
        layout.addWidget(title)
        self._colour_view = QLabel("preview off")
        self._colour_view.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._colour_view.setMinimumSize(300, 190)
        self._colour_view.setStyleSheet("background:#111; color:#888;")
        layout.addWidget(self._colour_view, stretch=1)
        self._colour_label = QLabel("-")
        self._colour_label.setWordWrap(True)
        layout.addWidget(self._colour_label)
        ScannerWindow._register_technical_widget(self, self._colour_label)
        return panel

    def _build_depth_panel(self) -> QWidget:
        """The depth camera: what actually becomes the model."""
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        title = QLabel("Depth camera - what is captured")
        title.setStyleSheet("font-weight:bold;")
        layout.addWidget(title)
        self._view = QLabel("no frames yet")
        self._view.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._view.setMinimumSize(300, 190)
        self._view.setStyleSheet("background:#111; color:#888;")
        layout.addWidget(self._view, stretch=1)
        # Directly under the depth image and above the numeric line, because a
        # frame the sensor returned nothing for used to be a black rectangle
        # with a quiet caption under it, which reads as a broken panel rather
        # than as missing data. Prominent, and never modal: it must not take a
        # click, or the focus, from someone whose hands are on the scanner.
        self._return_label = QLabel("")
        self._return_label.setWordWrap(True)
        self._return_label.setStyleSheet(QUIET_RETURN_STYLE)
        layout.addWidget(self._return_label)
        self._plausibility_label = QLabel("")
        self._plausibility_label.setWordWrap(True)
        self._plausibility_label.setStyleSheet(QUIET_RETURN_STYLE)
        layout.addWidget(self._plausibility_label)
        #: The last plausibility verdict said, so the log records the CHANGE
        #: rather than one line per frame - the same rule the return-health
        #: label follows.
        self._said_plausibility = ""
        self._return_advice = QLabel("")
        self._return_advice.setWordWrap(True)
        layout.addWidget(self._return_advice)

        self._frame_label = QLabel("-")
        self._frame_label.setWordWrap(True)
        layout.addWidget(self._frame_label)
        ScannerWindow._register_technical_widget(self, self._frame_label)

        # What that picture and those numbers ARE, permanently, without a hover.
        # The panel above shows raw sensor codes and a checker where the sensor
        # returned nothing; neither of those facts was stated anywhere on the
        # screen, so a sparse frame beside a lumpy surface left an operator to
        # infer which of the two contained measurements. Set once at build and
        # never rewritten: it describes the panel, not the frame, so no depth
        # frame, run boundary or return-health verdict may touch it.
        self._depth_provenance = QLabel(RAW_DEPTH_PROVENANCE)
        self._depth_provenance.setWordWrap(True)
        self._depth_provenance.setStyleSheet(PROVENANCE_STYLE)
        layout.addWidget(self._depth_provenance)
        ScannerWindow._register_technical_widget(self, self._depth_provenance)

        # The distance readout sits with the speed readout, for the same reason:
        # it is measured from the depth data and describes what is being captured.
        # Above it, because how fast the scanner moves means little until it is
        # inside the range the sensor works in. Stacked rather than side by side:
        # this is the narrow column of the window, and two 13pt bold sentences in
        # one row would wrap each other into four lines.
        self._distance_label = QLabel(DISTANCE_IDLE_TEXT)
        self._distance_label.setStyleSheet(DISTANCE_STYLE)
        self._distance_label.setWordWrap(True)
        layout.addWidget(self._distance_label)
        #: The last distance verdict said, so the style, the tooltip and the log
        #: change when the verdict does and not once per frame.
        self._said_distance = ""

        # The speed readout sits under DEPTH because it is measured from depth
        # alignment - it describes the data being captured, not the colour view.
        self._speed_label = QLabel("rotation speed: waiting for motion")
        self._speed_label.setStyleSheet("font-size:13pt; font-weight:bold; padding:2px;")
        self._speed_label.setWordWrap(True)
        layout.addWidget(self._speed_label)
        self._speed_advice = QLabel("")
        self._speed_advice.setWordWrap(True)
        layout.addWidget(self._speed_advice)
        return panel

    def _build_model_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        title = QLabel("What has been scanned so far")
        title.setStyleSheet("font-weight:bold;")
        layout.addWidget(title)
        self._scan_status_title = QLabel("")
        self._scan_status_title.setWordWrap(True)
        layout.addWidget(self._scan_status_title)
        self._scan_status_summary = QLabel("")
        self._scan_status_summary.setWordWrap(True)
        self._scan_status_summary.setStyleSheet("font-size:13pt; padding:2px;")
        layout.addWidget(self._scan_status_summary)
        self._scan_status_action = QLabel("")
        self._scan_status_action.setWordWrap(True)
        self._scan_status_action.setStyleSheet("font-size:13pt; font-weight:bold; padding:2px;")
        layout.addWidget(self._scan_status_action)
        self._scan_metrics = QLabel("")
        self._scan_metrics.setWordWrap(True)
        self._scan_metrics.setStyleSheet("font-weight:bold; padding:2px;")
        layout.addWidget(self._scan_metrics)
        self._cloud = CloudViewer()
        layout.addWidget(self._cloud, stretch=1)
        #: The triangle count and cell edge of the surface the panel currently
        #: HOLDS, or ``None`` when it holds none. Kept beside the viewer rather
        #: than read back off it, because the numbers belong to the model that
        #: was published and the viewer is entitled to stride a large mesh down
        #: before drawing it. Written in exactly one place - :meth:`_show_coverage`,
        #: at the same moment the surface itself is given to or taken from the
        #: viewer - so the two can never describe different models.
        self._surface_evidence: SurfaceEvidence | None = None
        # Immediately under the picture and above everything about how to move
        # it: what this view is showing, in one line, always present. Which of
        # the two pictures it describes is derived from the mounted viewer in
        # :meth:`_mounted_picture` - not from the checkbox below and not from
        # the remembered preference - so a surface that could not be drawn
        # cannot be described as though it were on the screen.
        self._model_provenance = QLabel(model_provenance(ModelPicture.NOTHING))
        self._model_provenance.setWordWrap(True)
        self._model_provenance.setStyleSheet(PROVENANCE_STYLE)
        layout.addWidget(self._model_provenance)
        ScannerWindow._register_technical_widget(self, self._model_provenance)
        key = QLabel(
            "left-drag to turn (all the way over, in any direction)   "
            "shift+left-drag to roll   middle-drag to move   wheel to zoom        "
            "RED = still needs scanning"
        )
        key.setWordWrap(True)
        layout.addWidget(key)
        ScannerWindow._register_technical_widget(self, key)
        # A toggle and not a replacement, and one the operator has to reach for.
        # A surface is easier to read as a shape, but while a capture runs it is
        # an occupancy preview that stands outside its own samples and was
        # observed lumpy beside clean dots at its finest cell edge - see
        # SURFACE_SELECTED_BY_DEFAULT - while the points are what the coverage
        # measurement is made on and "where do I still need to scan" is the
        # question this panel exists to answer. So the panel opens on the points
        # and offers the other picture.
        # Built with the wording for a panel that holds NO surface, because at
        # this point it holds none: naming one of the two producers here would be
        # the guess :func:`~scanner3d.preview_provenance.surface_control` exists
        # to refuse. :meth:`_refresh_model_provenance` names whichever surface
        # arrives, at the moment it arrives.
        self._surface_toggle = QCheckBox(surface_control(None).title)
        #: What the OPERATOR last asked for, which is not the same thing as what
        #: is on the screen. A surface goes away when a new capture starts;
        #: live captures are points-only. The control has to follow the
        #: screen while remembering the choice, so the choice comes back with the
        #: surface instead of being silently reset by it.
        #:
        #: Starts at :data:`SURFACE_SELECTED_BY_DEFAULT`, so the first surface a
        #: scan produces ENABLES this control without selecting it: a surface
        #: becoming available is not the operator asking for it.
        self._surface_wanted = SURFACE_SELECTED_BY_DEFAULT
        # Unchecked and disabled to begin with, because at this point there is
        # no surface: a ticked box over a panel that is showing points is a
        # control claiming a picture nobody can see.
        self._surface_toggle.setChecked(False)
        self._surface_toggle.setEnabled(False)
        self._cloud.set_show_surface(False)
        self._surface_toggle.setToolTip(surface_control(None).tooltip)
        self._surface_toggle.toggled.connect(self._toggle_surface)
        layout.addWidget(self._surface_toggle)
        # Which renderer is drawing the panel above, said where it is being
        # looked at. "It feels smooth" does not distinguish a graphics card from
        # a CPU that is keeping up with a small cloud, and the difference is the
        # whole reason this machine's card was brought in - so it is stated
        # rather than inferred, and the reason is given when it is a fallback.
        self._viewer_backend = QLabel("")
        self._viewer_backend.setWordWrap(True)
        self._viewer_backend.setStyleSheet("color:#8a8f99;")
        layout.addWidget(self._viewer_backend)
        ScannerWindow._register_technical_widget(self, self._viewer_backend)
        self._cloud.backend_changed.connect(self._show_viewer_backend)
        # Above the coverage summary and separate from it, because they answer
        # different questions at different rates: this one says the capture is
        # still running, the one below says what the model currently contains.
        self._capture_progress = QLabel(capture_progress_text(0, None, 0))
        self._capture_progress.setWordWrap(True)
        self._capture_progress.setStyleSheet("font-weight:bold; padding:2px;")
        layout.addWidget(self._capture_progress)
        ScannerWindow._register_technical_widget(self, self._capture_progress)
        #: The one job that runs long enough to need a bar: a reconstruction of
        #: a real capture is minutes of silence otherwise, and the first
        #: operator to run one asked whether it was working at all. Not a
        #: technical widget, deliberately - it is the one thing to watch.
        #: Hidden until a reconstruction starts, moved by its own report lines
        #: (:func:`reconstruction_progress`), taken down by ``_busy(False)``
        #: whatever way the job ended.
        self._job_progress = QProgressBar()
        self._job_progress.setTextVisible(True)
        self._job_progress.setVisible(False)
        self._job_progress_active = False
        layout.addWidget(self._job_progress)
        self._coverage_summary = QLabel("No coverage yet.")
        self._coverage_summary.setWordWrap(True)
        layout.addWidget(self._coverage_summary)
        ScannerWindow._register_technical_widget(self, self._coverage_summary)
        # Only present while a pause is in play. A line that is always there
        # saying "not paused" is a line that stops being read, and this one has
        # to be read: while it is showing, frames are being held back from the
        # scan and the operator is the only one who can change that.
        self._pause_label = QLabel("")
        self._pause_label.setWordWrap(True)
        self._pause_label.setStyleSheet("font-weight:bold; color:#9a6700; padding:2px;")
        self._pause_label.setVisible(False)
        layout.addWidget(self._pause_label)
        ScannerWindow._register_technical_widget(self, self._pause_label)
        # Derived once from the viewer that has just been built, rather than
        # left at the constructed text: the label's opening state is subject to
        # exactly the rule every later one is.
        self._refresh_model_provenance()
        ScannerWindow._render_scan_status(self)
        ScannerWindow._refresh_scan_metrics(self)
        return panel

    def _show_viewer_backend(self, description: str) -> None:
        """Say what is drawing the model. GUI THREAD.

        Also into the results panel when it is a fallback, because that is the
        one the operator did not choose and the one they may want to act on; a
        working graphics card is worth stating quietly and no more.

        The provenance line is re-derived here because a fallback rebuilds the
        picture: :meth:`~scanner3d.cloud_viewer.CloudViewer.fall_back` restores
        the cloud, the surface and the operator's choice onto the replacement
        before it says so, and this asks the replacement what it ended up
        drawing. A report from a renderer that has already been swapped out
        never reaches here at all - that viewer drops it - so an obsolete
        failure cannot relabel the picture that replaced it.
        """
        self._viewer_backend.setText(f"3D view: {description}")
        self._refresh_model_provenance()
        if self._cloud.is_software and "OpenGL unavailable" in description:
            self._log(f"3D view fell back to software rendering: {description}")

    # -- device ------------------------------------------------------------
    def _start_firmware_read(self) -> None:
        """Read the firmware version in the background, once, at startup.

        On a worker thread because it touches the device: a read that hangs
        must not stop the window from appearing. It also runs BEFORE any
        capture, which is the safest moment to borrow interface 0 - doing it
        mid-stream would interrupt a sweep the user cannot recapture.
        """
        try:
            devices = find_scanners()
        except Exception:
            self._firmware = "no device"
            return
        if not devices:
            self._firmware = "no device"
            return
        serial = devices[0].serial
        if not serial:
            # The read mutates kernel driver binding, so it must never be aimed
            # at "whatever is plugged in".
            self._firmware = "no serial"
            return

        worker = Worker(lambda _worker: read_firmware_version(serial))
        self._firmware_worker = worker
        worker.finished_ok.connect(self._firmware_read)
        worker.failed.connect(lambda _text: self._firmware_read("not read"))
        worker.start()

    def _firmware_read(self, version: object) -> None:
        self._firmware = str(version)
        self._refresh_device()
        # Only now: the firmware read borrows interface 0, and starting a
        # stream while it holds it would collide. Previewing on open matches
        # what the object is actually for - you look before you scan.
        if self._capture_action.isEnabled():
            self._preview_action.setChecked(True)

    def _refresh_device(self) -> None:
        try:
            devices = find_scanners()
        except Exception as exc:
            self.statusBar().showMessage(f"could not enumerate: {exc}")
            return
        if not devices:
            self.statusBar().showMessage("No scanner found. Check it is plugged in.")
            self._capture_action.setEnabled(False)
            return
        device = devices[0]
        self.statusBar().showMessage(
            f"Serial: {device.serial}    "
            f"USB ID: {device.vendor_id:04x}:{device.product_id:04x}    "
            f"Port: {device.usb_path}    "
            f"Link: {device.usb_speed_label}    "
            f"Firmware: {self._firmware}"
        )
        self._capture_action.setEnabled(True)

    # -- preview -----------------------------------------------------------
    def _toggle_preview(self, on: bool) -> None:
        if on:
            self._start_preview()
        else:
            self._stop_preview()

    def _show_colour(self, jpeg: bytes) -> None:
        """Show the colour camera. Used for framing, never recorded."""
        image = QImage()
        if not image.loadFromData(jpeg):
            return
        self._colour_view.setPixmap(
            QPixmap.fromImage(image).scaled(
                self._colour_view.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
        )
        self._colour_label.setText(f"{image.width()}x{image.height()}, about 2 frames a second")

    def _scanner_serial(self) -> str | None:
        """The serial the COLOUR camera will be aimed at, or ``None``.

        Resolved by :func:`~scanner3d.config.resolve_serial`, which is the same
        authority :func:`~scanner3d.v4l2_stream.stream_frames` resolves the
        depth node through: configuration first, and the single attached device
        only when nothing is configured. Asking the enumeration directly for
        whichever scanner it happened to list first was wrong on the one bench
        where it matters - two units plugged in and a serial written in the
        config file - because then colour and depth are two different scanners
        and the framing view shows an object the capture is not recording.

        ``None`` means "not resolvable", and that covers both unavailability
        (nothing attached, enumeration failed, the config file unreadable) and
        AMBIGUITY (several attached, none configured). Refusing the ambiguous
        case is the point: this feeds an optional convenience view, and the
        cost of guessing wrong is a silently misleading picture.

        It changes nothing about the depth capture either way. Every caller
        treats ``None`` as a reason to do less - a capture without a resolvable
        serial is still a capture, just without colour - and the depth stream
        resolves its own node, so an ambiguity that stops colour still reaches
        the operator as the stream's own explicit refusal rather than as this
        quietly doing nothing.

        Never raises. GUI thread, before the job starts.
        """
        try:
            return resolve_serial()
        except Exception as exc:
            # Once per run, not per frame. A blank colour panel with nothing in
            # the log is unexplainable, and "which scanner" is exactly the
            # question a two-scanner bench needs answered in words.
            LOG.info("no colour camera this run: %s", exc)
            return None

    def _start_preview(self) -> None:
        """Stream frames to the screen and write nothing.

        Framing an object is the first thing anyone does, and doing it by
        starting a real capture means either committing to four minutes or
        leaving junk on disk. This records nothing at all.
        """
        if self._preview_worker is not None and self._preview_worker.isRunning():
            return
        held = getattr(self, "_exposure_unrestored", None)
        if held is not None:
            ScannerWindow._refuse_preview_while_held(self, held)
            return
        if hasattr(self, "_scan_statuses"):
            ScannerWindow._replace_scan_statuses(
                self,
                ScanStatus(
                    source=SCAN_STATUS_CAPTURE_SOURCE,
                    title="PREVIEW — NOT RECORDING",
                    summary="Use the colour and depth views to frame the object.",
                    action="Start capture when the depth view is returning the surface clearly.",
                    severity="info",
                    priority=10,
                ),
            )
        # A preview is a run. Whatever the last one saw collapse is not
        # evidence about this one's first frames, and the new identity means a
        # frame still in flight from the last one cannot be drawn as this one's.
        self._begin_depth_run()
        # One identity for the whole run, exactly as in a capture: colour is
        # aimed at it and the readiness wait waits for it, so a configured bench
        # cannot end up watching one scanner become usable and streaming
        # another. Framing that cannot be resolved to one scanner must still not
        # decide whether the DEPTH view runs: None keeps its "any scanner"
        # meaning in the wait, and the stream resolves its own node and says so
        # out loud when it cannot - that message is worth more to the operator
        # than a Preview button that silently does nothing.
        serial = self._scanner_serial()

        def job(worker: Worker) -> object:
            self._await_device(serial)
            # The module's own ceilings rather than a number of my choosing.
            # They exist as runaway guards, and a preview that runs until the
            # user stops it is exactly the shape of thing they guard against -
            # so it ends on its own if the stop signal is ever missed. At the
            # measured rate MAX_FRAMES is about twenty minutes of framing.
            #
            # Colour is pumped by the shared helper, which starts it on the
            # first delivered depth frame and stops it on every way out. It used
            # to be a thread started here that ended only when this worker was
            # CANCELLED - so a preview that hit its own ceiling left a grabber
            # running against a stream that had closed.
            return stream_with_colour(
                worker,
                serial,
                lambda buf, _record: worker.preview.emit(buf),
                frames=MAX_FRAMES,
                decimate=1,
                duration_s=MAX_DURATION_S,
            )

        worker = Worker(job)
        self._preview_worker = worker
        # Connected FOR this run, so a frame this worker emits after the run
        # has ended is dropped rather than drawn - see :meth:`_frame_slot`.
        worker.preview.connect(self._frame_slot(self._depth_run))
        worker.colour.connect(self._show_colour)
        # Bound to this run for the same reason the frame slot is: Qt queues a
        # worker's terminal signal too, so a preview that finished a moment
        # before Stop can have its completion delivered after the capture that
        # replaced it has begun. See :meth:`_preview_end_slot`.
        worker.failed.connect(self._preview_end_slot(self._depth_run, self._preview_failed))
        worker.finished_ok.connect(self._preview_end_slot(self._depth_run, self._preview_ended))
        worker.start()
        self.statusBar().showMessage("previewing - nothing is being recorded", 4000)

    def _refuse_preview_while_held(self, held: str) -> None:
        """Untick Preview and say why nothing started. GUI THREAD.

        A preview opens a stream, and closing it enumerates the scanner again -
        the very change the acknowledgement reads as the operator's replug. It
        would also show a scanner that may still be at the shorter exposure as
        though it were ready.
        """
        LOG.warning("preview not started: captures are held for a replug")
        self._preview_action.setChecked(False)
        # Unticking stops a preview that is not running, which puts the idle
        # card up over the hold. Put the hold back.
        ScannerWindow._show_exposure_hold(self, held)
        QMessageBox.warning(
            self,
            "3D Scanner",
            f"{held}\n\nThe preview was not started: it would open a stream on the scanner. "
            f'Unplug the scanner, plug it back in, then press "{EXPOSURE_ACKNOWLEDGE_TITLE}" '
            "above the views.",
        )

    def _stop_preview(self) -> None:
        """Ask the preview to stop. Does NOT wait for it.

        Waiting here would block the GUI thread for as long as it takes the
        stream to notice - and then again for the device to re-enumerate, which
        it does on every stream close. That was measured at up to eleven
        seconds of unresponsive window, which is indistinguishable from a crash
        to the person looking at it.

        The waiting still has to happen; it happens on the WORKER thread that
        needs the device next, via :meth:`_await_device`. Nothing here blocks.
        """
        # The run ends here, whether or not there is a worker to ask: the
        # warning describes a stream that is stopping, and a frame already in
        # flight from it belongs to the run being ended, not to whatever runs
        # next.
        self._end_depth_run()
        if hasattr(self, "_scan_statuses"):
            ScannerWindow._replace_scan_statuses(self, IDLE_SCAN_STATUS)
        worker = self._preview_worker
        if worker is None:
            return
        LOG.info("preview stop requested")
        worker.cancel()
        self._previous_stream = worker
        self._preview_worker = None

    def _await_device(self, serial: str | None) -> None:
        """Wait until the depth node is USABLE. WORKER THREAD ONLY.

        Two openers of one V4L2 node fails in a way that reads as the scanner
        being broken, so the wait for the previous stream genuinely must
        happen - just not where the user can feel it.

        The second half used to be two back-to-back calls to an
        enumeration-only wait, and that was the defect the owner hit on
        2026-08-26: this device re-enumerates on the USB bus every time a stream
        closes, both calls returned in milliseconds, and the open that followed
        failed with ``EACCES`` on a node created in the same second - a node
        that carried a valid ACL for this account when it was inspected
        afterwards. That the ACL had not yet been attached at the instant of
        that open is the inference those observations support; it was not
        separately recorded. Either way the node was registered before it was
        openable, so asking whether it is readable and writable is the question
        that was actually being asked - once, because asking the wrong one
        twice never helped.

        ``serial`` is the identity already resolved by :meth:`_scanner_serial`,
        so a configured run waits for the same scanner colour and depth will
        use. ``None`` carries its meaning through unchanged: wait for any
        scanner, and leave ambiguity to the stream's own resolver.

        Raises :class:`~scanner3d.v4l2_stream.StreamDeviceNotReady` rather than
        returning, so a permission problem that never clears reaches the
        operator as a stated failure instead of a stream opened on a node this
        process cannot use.
        """
        previous = self._previous_stream
        if previous is not None:
            with timed(LOG, "waiting for the previous stream to end", warn_after=2.0):
                previous.wait(8000)
            self._previous_stream = None
        with timed(LOG, "waiting for the depth node to become usable", warn_after=2.0):
            readiness = wait_for_capture_access(serial)
        if not readiness.ready:
            LOG.error("device not ready after %d checks: %s", readiness.polls, readiness.reason)
            raise StreamDeviceNotReady(readiness.failure_text(), status=readiness.status)
        LOG.info(
            "device ready after %.3fs and %d checks: %s",
            readiness.waited_s,
            readiness.polls,
            readiness.reason,
        )

    def _preview_ended(self, _result: object) -> None:
        """The stream hit its own ceiling. Untick, so it does not look frozen."""
        LOG.info("preview stream ended on its own")
        self._end_depth_run()
        self._preview_action.setChecked(False)
        if hasattr(self, "_scan_statuses"):
            ScannerWindow._replace_scan_statuses(
                self,
                ScanStatus(
                    source=SCAN_STATUS_CAPTURE_SOURCE,
                    title="PREVIEW ENDED",
                    summary="Nothing is being recorded.",
                    action="Press Preview to resume framing.",
                    severity="idle",
                    priority=5,
                ),
            )
        self.statusBar().showMessage("preview ended - press Preview to resume", 6000)

    def _preview_failed(self, text: str) -> None:
        LOG.error("preview failed: %s", text.strip().splitlines()[-1] if text.strip() else text)
        self._end_depth_run()
        self._preview_action.setChecked(False)
        self._log("\nPreview failed:\n" + text)
        if hasattr(self, "_scan_statuses"):
            ScannerWindow._replace_scan_statuses(
                self,
                ScanStatus(
                    source=SCAN_STATUS_CAPTURE_SOURCE,
                    title="PREVIEW FAILED",
                    summary="The live camera stream stopped with an error.",
                    action="Open technical details, then try Preview again.",
                    severity="error",
                    priority=100,
                    detail=text,
                ),
            )

    # -- plumbing ----------------------------------------------------------
    def _busy(self, busy: bool) -> None:
        self._capture_action.setEnabled(not busy)
        self._recon_action.setEnabled(not busy)
        self._preview_action.setEnabled(not busy)
        self._stop_action.setEnabled(busy)
        # A capture reads the exposure once, when it starts, and a control
        # that could be moved while it runs would name an exposure nobody is
        # using. Held for every job rather than captures alone, which costs
        # nothing: a reconstruction reads no exposure at all.
        for control in (
            getattr(self, "_exposure_choice", None),
            getattr(self, "_remember_exposure", None),
        ):
            if control is not None:
                control.setEnabled(not busy)
        if not busy:
            self._end_job_progress()
            # Whatever ended - a capture, a reconstruction, a failure - there is
            # no live scan to pause now. Reset rather than left as it was, so a
            # Pause left checked by the run that just finished cannot be
            # inherited by the next one.
            self._end_pause()

    # -- pause and reposition ----------------------------------------------
    def _end_pause(self) -> None:
        """Put the Pause control back to "no capture is running". GUI THREAD.

        The words as well as the state: a run that ended while paused would
        otherwise leave a toolbar offering "Resume" over a scan that has
        finished, which is an offer nothing behind it can honour.
        """
        self._pause = None
        self._aligned_frames = 0
        self._set_pause_toggle(False)
        self._pause_action.setEnabled(False)
        # The tooltip too, for the same reason as the title: a capture that lost
        # tracking leaves both saying so, and after that capture has ended they
        # would be describing a scan that is over. ``_tracking_loss_unrecorded``
        # itself is deliberately NOT cleared here - the failure's title still
        # has to be the true one.
        self._pause_action.setToolTip(PAUSE_TOOLTIP)

    def _set_pause_toggle(self, paused: bool) -> None:
        """Point the toggle - its words as well as its state - at ``paused``.

        The capture publishes the pause STATE, and a refused pause therefore has
        to put the button back up. Doing that by setting the action would fire
        :meth:`_toggle_pause` and ask the capture to resume something it never
        started, so the signal is blocked across the change.

        The title moves with that state and only with it. A control that renamed
        itself on the click would say "Resume" over a capture that had refused
        the pause and was still writing, and over the seconds between the press
        and the frame boundary the pause is actually taken at. So "waiting for a
        boundary" and every refusal read ``Pause``, because that is what
        pressing it would do then; only the published ``paused`` state reads
        ``Resume``.

        The title is set unconditionally rather than behind the same early
        return the checked state uses: the two can legitimately disagree - a
        capture republishing ``paused`` while the toggle is already down - and a
        title skipped because the checkmark had not moved is exactly the stale
        word this exists to prevent.
        """
        self._pause_action.setText(RESUME_TITLE if paused else PAUSE_TITLE)
        if self._pause_action.isChecked() == paused:
            return
        blocked = self._pause_action.blockSignals(True)
        try:
            self._pause_action.setChecked(paused)
        finally:
            self._pause_action.blockSignals(blocked)

    def _toggle_pause(self, on: bool) -> None:
        """The operator asked to pause or to resume. GUI THREAD.

        A request, never an effect: the capture applies it at its own frame
        boundary, after the driver buffer in flight has been handed back. What
        the panel says is what the CAPTURE published, not what was clicked, so
        the words on screen can never run ahead of the scan.
        """
        if self._capturing and self._lost_tracking:
            # The toolbar action is disabled the moment the loss is published,
            # so this is only reachable by a route that goes round it. Answered
            # rather than ignored: a control that silently does nothing is
            # indistinguishable from one that is broken, and Pause is exactly
            # the control the operator will try when the model stops moving.
            self._deny_pause_after_loss()
            self.statusBar().showMessage(
                "tracking is lost - Pause cannot repair it. The scan is looking for the object "
                "by itself; move back over what you already scanned, or press Stop to end the "
                "scan.",
                6000,
            )
            return
        control = self._pause
        if control is None:
            self._set_pause_toggle(False)
            return
        if on:
            LOG.info("pause requested by the operator")
            control.pause()
            self.statusBar().showMessage("pausing at the next frame...", 6000)
        else:
            LOG.info("resume requested by the operator")
            control.resume()
            self.statusBar().showMessage("resuming - collecting frames to place...", 6000)

    def _show_pause_state(self, state: PauseState) -> None:
        """Say where the pause got to, in the capture's own words. GUI THREAD.

        The capture publishes three states and no others: ``running``,
        ``paused`` and :data:`TRACKING_LOSS_UNRECORDED_STATE`.
        """
        if state.state == TRACKING_LOSS_UNRECORDED_STATE:
            self._show_tracking_loss_unrecorded(state.detail)
            return
        self._set_pause_toggle(state.paused)
        self._pause_label.setText(state.detail)
        ScannerWindow._set_technical_widget_visible(
            self,
            self._pause_label,
            state.state != "running" or bool(state.detail),
        )
        if state.state == "paused":
            ScannerWindow._show_scan_status(
                self,
                ScanStatus(
                    source=SCAN_STATUS_TRACKING_SOURCE,
                    title="SCAN PAUSED",
                    summary="The live views continue, but no frames are being added.",
                    action="Move the camera or object, then press Resume.",
                    severity="info",
                    priority=55,
                    detail=state.detail,
                ),
            )

    def _show_tracking_loss_unrecorded(self, detail: str) -> None:
        """The scan lost tracking and could NOT write the record. GUI THREAD.

        Everything the recorded case does to the window, and none of what it
        says about the disk. The capture is already cancelling itself and the
        job will raise, so a failure dialog follows this; what this is for is
        the seconds before it, during which the toolbar must not still be
        offering a Pause that cannot be honoured.
        """
        self._tracking_loss_unrecorded = detail
        self._deny_pause_after_loss()
        self._pause_label.setText(detail)
        ScannerWindow._set_technical_widget_visible(self, self._pause_label, True)
        ScannerWindow._show_scan_status(
            self,
            ScanStatus(
                source=SCAN_STATUS_TRACKING_SOURCE,
                title="SCAN FAILED — TRACKING LOST",
                summary="The scan stopped and its tracking-loss record could not be written.",
                action="Press Stop. The frames already written are untouched.",
                severity="error",
                priority=100,
                detail=detail,
            ),
        )

    @property
    def _lost_tracking(self) -> bool:
        """Whether this capture has stopped, having lost tracking with no record of it.

        The one loss that stops a capture. A recorded loss ends its piece and
        the next begins at once (since 2026-09-30), so Pause stays what it was;
        this one cancels the capture, denies Pause and freezes the model until
        the failure dialog follows.
        """
        return self._tracking_loss_unrecorded is not None

    def _deny_pause_after_loss(self) -> None:
        """Put Pause up, disable it, and make it say why. GUI THREAD.

        The title is set AFTER :meth:`_set_pause_toggle`, which writes the
        ordinary "Pause"/"Resume" wording unconditionally; doing it the other
        way round would leave the control reading "Pause" over a scan that
        cannot be paused.
        """
        self._set_pause_toggle(False)
        self._pause_action.setEnabled(False)
        self._pause_action.setText(TRACKING_LOST_PAUSE_TITLE)
        self._pause_action.setToolTip(TRACKING_LOST_PAUSE_TOOLTIP)

    def _stop(self) -> None:
        """Ask the running job to stop. Once, and only the once.

        Cancellation is a request the job honours at its own safe boundary - for
        a capture, after the current buffer has been handed back to the driver.
        Asking twice cannot make that boundary arrive sooner, so a second press
        is dropped rather than logged again.
        """
        worker = self._worker
        if worker is None or not worker.isRunning() or worker.cancelled:
            return
        LOG.info("stop requested by the operator")
        worker.cancel()
        self._stop_action.setEnabled(False)
        self._log("\nStopping at the next frame...")

    def _log(self, message: str) -> None:
        self._report.appendPlainText(message)

    def _consume_preview_interrupted(self) -> bool:
        """Whether the capture interrupted a preview, clearing the record as it answers.

        Read exactly once per job, on whichever path that job ended by, and
        used for one sentence: the capture's ending says the preview was not
        put back, so a live view that does not come back is not a mystery.
        Nothing restarts the preview on any ending. It used to come back after
        a capture that finished on its own, and that read as the scanner
        never shutting off (2026-09-05): the emitter has no off command of
        its own (``docs/illumination-actuators.md``), so the only idle the
        scanner has is a closed stream, and a finished capture is no more a
        request to light it again than a Stop is (2026-08-26).
        """
        interrupted, self._preview_interrupted = self._preview_interrupted, False
        return interrupted

    def _was_stopped(self) -> None:
        """The operator's Stop, arrived at after the device has been let go.

        Deliberately NOT a completion. Preview is not restarted here even when
        it was running before the capture: the person who pressed Stop asked for
        the scanner to stop, and answering that by putting the live stream back
        up - projector lit, frames flowing - is indistinguishable from the button
        having done nothing. That is exactly how it read to the owner on
        2026-08-26.

        Two kinds of job end this way and only one of them is a capture. A Stop
        that ended a RECONSTRUCTION is answered with a reconstruction stop and
        nothing else: it used to be answered as a capture's, written into the
        project file Reconstruct had just pointed the window at, with the frame
        counts and the tracking loss of whichever capture came last (code review
        2026-10-15, item 7). So whether a capture is running is read first, and
        a capture's ending goes to the folder and project file that capture was
        started with - see :class:`CaptureRun` - never to what the window points
        at by now.
        """
        # Ended before the rest, so a frame the stopping capture still has in
        # flight cannot be drawn against whatever comes next.
        self._end_depth_run()
        self._busy(False)
        resume = self._consume_preview_interrupted()
        # Read BEFORE ``_finish_progress``, which is what clears it. Only a
        # capture that is running makes a capture ending.
        run = getattr(self, "_capture_run", None) if self._capturing else None
        self._finish_progress()
        if run is None:
            ScannerWindow._reconstruction_was_stopped(self)
            return
        counts = _frame_counts(run.directory)
        self._finish_project(frames=counts.frames, stopped=True)
        LOG.info(
            "capture stopped by the operator with %d reconstructable frames written and "
            "%d excluded frame(s) kept as evidence",
            counts.frames,
            counts.excluded,
        )
        self._log(
            f"Stopped. {counts.frames} frames were already written and are safe to reconstruct."
        )
        # Only when there are any, and never folded into the number above:
        # a recovered capture holds frames that are on disk and are NOT part
        # of the scan, and calling them either "written and safe to
        # reconstruct" or nothing at all are both untrue.
        excluded = _excluded_note(counts)
        if excluded:
            self._log(excluded)
        if _pieces_note(counts):
            self._log(_pieces_note(counts))
        self._replace_scan_statuses(
            ScanStatus(
                source=SCAN_STATUS_CAPTURE_SOURCE,
                title="SCAN STOPPED",
                summary=f"{counts.frames} frames are safely stored.",
                action="Reconstruct this scan, or start another capture.",
                severity="info",
                priority=20,
            )
        )
        if resume:
            self._log("Preview was NOT restarted. Press Preview when you want the live view back.")
        ScannerWindow._report_depth_exposure_ending(self)

    def _reconstruction_was_stopped(self) -> None:
        """The operator's Stop, when what it stopped was a reconstruction. GUI THREAD.

        Says so and writes nothing. A reconstruction builds its export aside and
        renames it into place only when every file has been verified, so a
        stopped one leaves no partial export; the captured frames and every
        project file are exactly what they were. There is no capture ending to
        record, no frame count of a capture to quote and no tracking loss to
        report: the window's capture fields describe the LAST capture, which
        this job was not.
        """
        LOG.info("reconstruction stopped by the operator")
        self._log(
            "Reconstruction stopped. The captured frames were not changed, and a stopped run "
            "leaves no partial export."
        )
        self._replace_scan_statuses(
            ScanStatus(
                source=SCAN_STATUS_CAPTURE_SOURCE,
                title="RECONSTRUCTION STOPPED",
                summary="The captured frames are unchanged and no partial export was left.",
                action="Press Reconstruct to run it again, or start another capture.",
                severity="info",
                priority=20,
            )
        )

    def _fail(self, text: str) -> None:
        # Before anything else, and before any preview is put back: this run is
        # over, so its warning goes with it.
        self._end_depth_run()
        self._busy(False)
        # Consumed and dropped: leaving the record set would let it colour the
        # next job's last line.
        self._consume_preview_interrupted()
        self._finish_progress()
        self._log("\nFAILED:\n" + text)
        title = (
            "SCAN FAILED — TRACKING LOST"
            if self._tracking_loss_unrecorded is not None
            else "OPERATION FAILED"
        )
        self._replace_scan_statuses(
            ScanStatus(
                source=SCAN_STATUS_CAPTURE_SOURCE,
                title=title,
                summary="The operation stopped with an error.",
                action="Open technical details for the exact cause, then retry.",
                severity="error",
                priority=100,
                detail=text,
            )
        )
        # A capture that failed can still owe the scanner its 20 ms - and one
        # that failed on a transport fault is exactly the one that could not
        # put it back. That goes in the same dialog, after the failure itself.
        lines = text.strip().splitlines()
        shown = lines[-1] if lines else text
        unrestored = ScannerWindow._end_depth_exposure(self)
        if unrestored is not None:
            shown = f"{shown}\n\n{unrestored}"
        QMessageBox.critical(self, "3D Scanner", shown)

    def _show_frame(self, raw: bytes) -> None:
        """Draw one depth frame and say how much of it came back. GUI THREAD.

        ONE :func:`~scanner3d.viewer.render_frame` produces the picture, the
        numbers and the return-health evidence, so the frame is unpacked once
        per displayed frame rather than once for colour and again for
        statistics - and the picture and the sentence beside it are guaranteed
        to describe the same samples.

        The same slot serves preview and capture (both workers connect their
        ``preview`` signal here), so there is exactly one place in this window
        that decides what a depth frame looks like and what is said about it.

        The distance line is written from the same statistics in the same call,
        so it moves at exactly the cadence of the picture beside it and has no
        timer of its own.
        """
        from scanner3d.viewer import render_packed_frame

        rendered = render_packed_frame(raw)
        stats = rendered.stats
        image = QImage(
            rendered.rgb,
            FRAME_WIDTH,
            FRAME_HEIGHT,
            FRAME_WIDTH * 3,
            QImage.Format.Format_RGB888,
        )
        self._view.setPixmap(
            QPixmap.fromImage(image).scaled(
                self._view.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
        )
        self._frame_label.setText(
            f"returns {stats.returned} of {stats.samples} "
            f"({100.0 * stats.yield_fraction:.1f}% of the frame)   "
            f"depth codes {stats.min_code} to {stats.max_code}, median {stats.median_code}"
        )
        # Unbound, like _show_scan_status: the depth-panel stand-ins in the tests
        # carry the label this writes, not the method.
        ScannerWindow._show_distance(self, stats)
        self._show_return_health(stats)
        self._show_plausibility(rendered.samples)

    def _show_distance(self, stats: FrameStats) -> None:
        """Restate how far the scanner is from what it sees. GUI THREAD.

        The third advisory line beside the picture, after the return-health and
        plausibility lines, and advisory in the same way: it writes one label
        and nothing else. Called from :meth:`_show_frame` and from nowhere else,
        so it runs once per displayed frame, from statistics that frame already
        carries.

        The text is rewritten on every frame, because the figure moves with the
        scanner. The style and the tooltip are rewritten, and the LOG is
        written, only when the verdict changes: restyling a label ten times a
        second is wasted work, and a line per frame saying "still too far"
        buries the moment it changed.
        """
        readout = distance_readout(stats)
        self._distance_label.setText(readout.text)
        if readout.verdict == self._said_distance:
            return
        self._said_distance = readout.verdict
        self._distance_label.setToolTip(readout.advice)
        self._distance_label.setStyleSheet(
            DISTANCE_WARNING_STYLE if readout.warning else DISTANCE_STYLE
        )
        if readout.millimetres is None:
            LOG.info("distance: no depth returned in this frame")
        elif readout.warning:
            LOG.warning(
                "distance: %s - median depth %d mm against a working range of %.0f-%.0f mm",
                readout.verdict,
                readout.millimetres,
                ENVELOPE_NEAR,
                ENVELOPE_FAR,
            )
        else:
            LOG.info("distance: in range - median depth %d mm", readout.millimetres)

    def _show_plausibility(self, samples: Sequence[int]) -> None:
        """Restate what this frame's DISTANCES look like. GUI THREAD. NEVER raises.

        The sibling of :meth:`_show_return_health`, and advisory in exactly the
        same way: it writes one label and nothing else. It accepts and refuses
        no frame, stops no capture, moves no tracking gate and clips no sample.

        This exists because between 2026-08-31 and 2026-09-01 four captures
        failed with something sitting 60 units from the scanner while the
        object sat at 180, and every panel in this window reported health. The
        return count was normal; it was the values that were wrong, and nothing
        here was looking at those.

        Wrapped whole, because a preview that stopped drawing because an
        advisory indicator raised would be strictly worse than no indicator.
        """
        # Local, exactly as scanner3d.preparation imports it, to keep the
        # module graph acyclic.
        from scanner3d.cli import DEPTH_SCALE_METRES

        try:
            region = self._static_regions.observe(
                samples, FRAME_WIDTH, FRAME_HEIGHT, depth_scale=DEPTH_SCALE_METRES
            )
            profile = depth_profile(samples, depth_scale=DEPTH_SCALE_METRES)
            # Localised only when there is something to localise: the second
            # pass walks the frame again, and an ordinary frame must not pay
            # for it.
            located = (
                None
                if profile.detached is None
                else locate_cluster(
                    samples,
                    FRAME_WIDTH,
                    FRAME_HEIGHT,
                    profile.detached,
                    depth_scale=DEPTH_SCALE_METRES,
                )
            )
            verdict = plausibility(profile, region, located)
        except Exception as exc:  # advisory: never allowed to stop the preview
            LOG.debug("depth plausibility skipped this frame: %s", exc)
            return
        if verdict.verdict != self._said_plausibility:
            self._said_plausibility = verdict.verdict
            if verdict.warning:
                LOG.warning("frame plausibility: %s - %s", verdict.verdict, verdict.detail)
        self._plausibility_label.setText(
            f"{verdict.verdict.upper()} — {verdict.detail}" if verdict.warning else ""
        )
        self._plausibility_label.setToolTip(verdict.advice)
        self._plausibility_label.setStyleSheet(
            LOUD_RETURN_STYLE if verdict.warning else QUIET_RETURN_STYLE
        )

    def _show_return_health(self, stats: FrameStats) -> None:
        """Restate the return-health warning from this frame. GUI THREAD.

        Advisory only, and it says so by what it does NOT do: nothing here
        accepts or refuses a frame, stops a capture, moves a tracking gate or
        changes a reconstruction threshold. It writes two labels.

        The labels are rewritten on every displayed frame, so a recovered frame
        clears the warning without waiting for anything. The LOG is written
        only when the verdict changes, because a line per frame at ten frames a
        second buries the transition that is the only interesting part of it.
        """
        health = self._return_health.update(stats.yield_fraction)
        titles = {
            NO_RETURNS: "NO DEPTH SIGNAL",
            SEVERELY_SPARSE: "DEPTH SIGNAL TOO LOW",
            COLLAPSING: "DEPTH SIGNAL COLLAPSING",
        }
        title = titles.get(health.verdict, "")
        action = (
            "Stop moving. Turn back toward the last good view and aim the surface more squarely."
        )
        technical = (
            f"{health.advice}\n\n{spatial_summary(stats.spatial)}" if health.is_warning else ""
        )
        self._return_label.setText(
            f"{title} — {100.0 * health.yield_fraction:.1f}% returned" if health.is_warning else ""
        )
        self._return_label.setToolTip(technical)
        self._return_label.setStyleSheet(
            LOUD_RETURN_STYLE if health.is_warning else QUIET_RETURN_STYLE
        )
        self._return_advice.setText(action if health.is_warning else "")
        self._return_advice.setToolTip(technical)
        if hasattr(self, "_scan_statuses"):
            if health.is_warning:
                if health.verdict == COLLAPSING and health.baseline_fraction is not None:
                    summary = (
                        f"{health.yield_fraction:.1%} of this view returned depth, down from "
                        f"{health.baseline_fraction:.1%}."
                    )
                    priority = 80
                elif health.verdict == NO_RETURNS:
                    summary = "This view returned no usable depth."
                    priority = 90
                else:
                    summary = f"Only {health.yield_fraction:.1%} of this view returned depth."
                    priority = 85
                ScannerWindow._show_scan_status(
                    self,
                    ScanStatus(
                        source=SCAN_STATUS_DEPTH_SOURCE,
                        title=title,
                        summary=summary,
                        action=action,
                        severity="warning",
                        priority=priority,
                        detail=technical,
                    ),
                )
            else:
                ScannerWindow._clear_scan_status(self, SCAN_STATUS_DEPTH_SOURCE)
        if health.verdict != self._return_verdict:
            LOG.info(
                "depth return health: %s (%s) - returns %.1f%% of the frame, recent baseline %s",
                health.verdict,
                health.reason,
                100.0 * health.yield_fraction,
                "none yet"
                if health.baseline_fraction is None
                else f"{100.0 * health.baseline_fraction:.1f}%",
            )
            self._return_verdict = health.verdict

    def _reset_return_health(self) -> None:
        """Forget the return-health history, and clear the warning.

        Called wherever a run begins or ends and when the window closes: an old
        scan's collapse is not evidence about a new one, and a warning left
        standing after a run has ended describes a frame that is no longer
        being produced.
        """
        self._return_health.reset()
        self._return_verdict = None
        self._return_label.setText("")
        self._return_label.setToolTip("")
        self._return_label.setStyleSheet(QUIET_RETURN_STYLE)
        self._return_advice.setText("")
        self._return_advice.setToolTip("")
        # The value half resets with the presence half: an old scan's intruder
        # is not evidence about a new one either.
        self._static_regions.reset()
        self._said_plausibility = ""
        self._plausibility_label.setText("")
        self._plausibility_label.setToolTip("")
        self._plausibility_label.setStyleSheet(QUIET_RETURN_STYLE)
        # The distance line goes with the other two: a figure left standing after
        # its run has ended describes a scanner position nobody is measuring.
        self._said_distance = ""
        self._distance_label.setText(DISTANCE_IDLE_TEXT)
        self._distance_label.setToolTip("")
        self._distance_label.setStyleSheet(DISTANCE_STYLE)
        if hasattr(self, "_scan_statuses"):
            ScannerWindow._clear_scan_status(self, SCAN_STATUS_DEPTH_SOURCE)

    def _begin_depth_run(self) -> None:
        """A preview or a capture is starting. New identity, empty history."""
        self._depth_run += 1
        self._reset_return_health()

    def _end_depth_run(self) -> None:
        """A preview or a capture has ended, by ANY route.

        Manual stop, the stream reaching its own ceiling, normal completion and
        failure all come here. Moving the identity on is what makes a frame
        still in flight from the ended run stop being displayed
        (:meth:`_frame_slot`); clearing the history is what stops the next run
        being judged against this one's last frames; clearing the labels is
        what stops a warning about a stream that is no longer running from
        sitting on screen as though it were current.
        """
        self._depth_run += 1
        self._reset_return_health()

    def _preview_end_slot[T](self, run: int, end: Callable[[T], None]) -> Callable[[T], None]:
        """A preview's completion or failure slot, belonging to ONE run.

        ``finished_ok`` and ``failed`` are queued across threads exactly as
        ``preview`` is. A preview that hit its ceiling, or died, in the instant
        before the operator pressed Stop therefore has its terminal signal
        delivered to the GUI thread AFTER the capture that replaced it has
        started - and unguarded, that stale callback ends the new run: it
        advances the run identity (so the capture's own frames are then
        dropped by :meth:`_frame_slot`), clears the capture's return-health
        warning, and unticks Preview against a stream that is not the one it
        belongs to.

        The run is captured when the signal is connected, so this is an
        identity comparison rather than a guess about elapsed time. A stale
        ending is not silent - a failure in particular is real news about the
        device, and is logged - but it changes nothing about the run that is
        now live.
        """

        def ended(payload: T) -> None:
            if run != self._depth_run:
                # One line, at the end of a run rather than per frame, and
                # trimmed to a failure's last line: the news is kept, the
                # stale run's control over the live one is not.
                lines = payload.strip().splitlines() if isinstance(payload, str) else []
                text = lines[-1] if lines else "ended"
                LOG.info(
                    "ignored the ending of depth run %d; run %d is current: %s",
                    run,
                    self._depth_run,
                    text,
                )
                return
            end(payload)

        return ended

    def _frame_slot(self, run: int) -> Callable[[bytes], None]:
        """A depth-frame slot that belongs to ONE run.

        Qt delivers a worker's ``preview`` emissions to the GUI thread through
        a queue, so a frame emitted by a preview just before it was stopped can
        be delivered after the capture that replaced it has already begun. Left
        unguarded that frame redraws the new run's panel and, worse, becomes
        the first entry in its return-health baseline - the new capture is then
        measured against the run it replaced.

        The run this slot was connected for is captured here, so the check is
        an identity comparison rather than a guess about how much time has
        passed.
        """

        def deliver(raw: bytes) -> None:
            if run != self._depth_run:
                # Not an error, and not worth a line per frame: a couple of
                # frames in flight at a run boundary is the ordinary shape of a
                # stop. DEBUG so it is still answerable from a log.
                LOG.debug(
                    "dropped a depth frame from run %d; run %d is current", run, self._depth_run
                )
                return
            self._show_frame(raw)

        return deliver

    def _show_travel(self, travel: float) -> None:
        verdict, advice = travel_verdict(travel)
        colour = {"good": "#1a7f37", "too slow": "#9a6700", "too fast": "#9a6700"}.get(
            verdict, "#666"
        )
        self._speed_label.setText(f"ROTATION — {verdict.upper()}  ({travel:.1f} per frame)")
        self._speed_label.setStyleSheet(
            f"font-size:15pt; font-weight:bold; padding:4px; color:{colour};"
        )
        short_advice = {
            "too slow": "Speed the rotation up.",
            "too fast": "Slow the rotation down.",
            "no motion": "Start the turntable, or move the scanner.",
        }.get(verdict, "")
        self._speed_label.setToolTip(advice)
        self._speed_advice.setText(short_advice)
        self._speed_advice.setToolTip(advice)
        if verdict in {"too slow", "too fast"} and hasattr(self, "_scan_statuses"):
            ScannerWindow._show_scan_status(
                self,
                ScanStatus(
                    source=SCAN_STATUS_MOTION_SOURCE,
                    title=f"ROTATION {verdict.upper()}",
                    summary="Motion between saved frames is outside the alignment band.",
                    action=short_advice,
                    severity="warning",
                    priority=45,
                    detail=advice,
                ),
            )
        elif hasattr(self, "_scan_statuses"):
            ScannerWindow._clear_scan_status(self, SCAN_STATUS_MOTION_SOURCE)

    def _refresh_capture_progress(self) -> None:
        """Restate the heartbeat from the counters. GUI THREAD."""
        self._capture_progress.setText(
            capture_progress_text(
                self._saved_frames,
                self._model_refreshed_at,
                self._model_refreshes,
                running=self._capturing,
            )
        )

    def _show_saved(self, saved: int) -> None:
        """One frame reached the disk. GUI THREAD.

        The cheapest thing this window does per frame, and the only one that is
        guaranteed to happen on every one of them: a label with a number in it.
        """
        self._saved_frames = saved
        self._refresh_capture_progress()
        self._refresh_scan_metrics()

    def _finish_progress(self) -> None:
        """Put the heartbeat into the past tense, once, when a capture ends.

        A no-op for a job that was not a capture, so a stopped or failed
        reconstruction leaves the last capture's summary standing rather than
        overwriting it with a claim about frames it never wrote.
        """
        if not self._capturing:
            return
        self._capturing = False
        self._refresh_capture_progress()
        self._refresh_scan_metrics()
        self._log_feedback_load()

    def _log_feedback_load(self) -> None:
        """What the run cost the GUI, once, at the end of a capture.

        The readable form of what the per-event DEBUG lines record. It is the
        difference between the three explanations a physical "it froze" report
        cannot otherwise be told apart by: a model that was never PRODUCED (the
        alignment or the build failed), one that was produced and APPLIED (the
        picture really did change and was too subtle to see), and one produced
        and then SUPERSEDED before it could be drawn (the window could not keep
        up, which is the failure this bounding exists to prevent, and which
        nothing in the previous run's evidence could have told apart from the
        other two).
        """
        worker = self._worker
        if worker is None:
            return
        for channel in worker.channels():
            LOG.info("live feedback - %s", channel.summary())

    def _show_coverage(self, snapshot: ModelSnapshot) -> None:
        """Draw one accumulated model, described by ITS OWN counts. GUI THREAD.

        ``snapshot.saved`` rather than ``self._saved_frames``: the frame count
        that belongs to this picture is the one it was built at, and by the time
        it is drawn the live count may have moved on. Reading the live one made
        the panel claim a rebuild that had not happened yet.

        The snapshot also carries whether the view should re-frame itself, and
        the answer is no for every incremental update. Framing a model that has
        just grown normalises the growth away and throws out the pan and zoom
        the operator chose, which together are what made a live model that WAS
        changing look like one that had stopped.
        """
        self._cloud.set_cloud(snapshot.points, snapshot.thin, snapshot.newest, fit=snapshot.reframe)
        # After the cloud, always: set_cloud is what frames a view that has
        # never been framed, and it frames from the POINTS - so a surface
        # applied first would be framed against and then re-framed against
        # something else in the same update.
        # What the panel will be HOLDING when this update is finished, or None.
        # One record, read twice below - by the provenance line and by the
        # coverage summary - because two sentences about one mesh that are
        # assembled separately are two sentences that can disagree.
        evidence: SurfaceEvidence | None = None
        if snapshot.has_surface:
            # WHICH surface this is, from the producer that built it. Refused
            # rather than guessed: the two candidates are the live occupancy
            # preview and the exported signed-distance surface, and each of
            # their sentences is false about the other - so a mesh that arrived
            # without saying which it is has no truthful description here.
            if snapshot.surface_kind is None:
                raise ProvenanceUnusable(
                    "this model carries a surface but does not say which surface it is; "
                    "the producer sets ModelSnapshot.surface_kind"
                )
            # The record that describes the surface the viewer is about to
            # HOLD, taken from the same snapshot the geometry came from and
            # built in the same breath as it. Any other moment - a later
            # refresh, a toggle, a renderer swap - would be a moment at which
            # the description and the mesh could belong to two different models.
            #
            # Built BEFORE the mesh is mounted, so a surface this seam refuses
            # to describe is never drawn under a sentence at all.
            evidence = SurfaceEvidence(
                kind=snapshot.surface_kind,
                faces=len(snapshot.surface_faces),
                cell=snapshot.surface_voxel,
            )
            self._cloud.set_surface(snapshot.surface_vertices, snapshot.surface_faces)
            self._surface_evidence = evidence
        else:
            self._cloud.clear_surface()
            self._surface_evidence = None
        # After both, because this is what re-derives the provenance line, and a
        # line derived before the viewer was given its picture would describe the
        # one before it.
        self._show_surface_control(snapshot.has_surface)
        self._model_refreshes += 1
        self._model_refreshed_at = snapshot.saved
        # Pause becomes available here and nowhere else, because this is where
        # the window learns how much ACCEPTED geometry the scan has - which is
        # exactly what a relocalization would have to recognise the object by.
        # Offering it earlier would be offering a control whose only possible
        # answer is a refusal.
        self._aligned_frames = snapshot.aligned
        self._coverage_well = snapshot.well_covered
        self._coverage_needs = self._cloud.thin_fraction
        ScannerWindow._refresh_scan_metrics(self)
        # Never after a loss. No model refresh should reach here at all once
        # tracking is lost - nothing is added to the model - but re-enabling
        # Pause is the one thing a stray late snapshot must not be able to do.
        if self._capturing and self._pause is not None and not self._lost_tracking:
            self._pause_action.setEnabled(snapshot.aligned >= MIN_PAUSE_REFERENCE_CLOUDS)
        # Said only when there is something to see: a registered model has no
        # newest frame, and a sentence pointing at a highlight that is not there
        # is worse than no sentence.
        highlight = (
            "  The brightest points are the newest frame." if bool(np.any(snapshot.newest)) else ""
        )
        # Said whenever there is a surface, whether or not it is the picture
        # showing, because the coverage percentages either side of it are
        # measured on the POINTS - and an operator looking at a shaded shape
        # while reading a number about a cloud is owed the sentence that says
        # which is which.
        # And when there is NOT one, why - whenever the producer had a reason
        # worth giving. A panel that just stops showing a surface is
        # indistinguishable from one whose scan has stalled, and the operator
        # who reported a blob had no way to tell either from a surface that had
        # quietly been redrawn at half the resolution.
        if evidence is not None:
            # From the SAME record the provenance line above it is written from,
            # so the two cannot disagree about what this mesh is: a summary
            # calling the exported reconstruction an experimental occupancy
            # preview is exactly the contradiction that made the persistent line
            # untrustworthy.
            surface = f"  {surface_summary(evidence)}"
        elif snapshot.surface_note:
            surface = f"  {snapshot.surface_note}"
        else:
            surface = ""
        self._coverage_summary.setText(
            f"{snapshot.note}   {100.0 * snapshot.well_covered:.0f}% of the surface is covered, "
            f"{100.0 * self._cloud.thin_fraction:.0f}% of the POINTS still need scanning"
            f"{highlight}{surface}"
        )
        LOG.info(
            "live model applied: %d points from %d aligned frames of %d saved",
            len(snapshot.points),
            snapshot.aligned,
            snapshot.saved,
        )
        # Restated here so the heartbeat can say when the picture below it last
        # changed - which is the difference between a model that is holding
        # still because nothing is happening and one that is between rebuilds.
        if self._capturing:
            self._refresh_capture_progress()

    def _toggle_surface(self, on: bool) -> None:
        """The operator choosing a picture, remembered as well as applied.

        Remembered because the choice outlives the surface. A capture that
        outgrows the live cell budget has no surface to show and the control
        goes down with it; when a later capture has one again, the operator gets
        back the picture they picked rather than this window's default.

        The provenance line moves with the picture and in the same call, so
        there is no moment - not even one repaint - at which the panel is
        showing one thing and claiming the other.
        """
        self._surface_wanted = on
        self._cloud.set_show_surface(on)
        self._refresh_model_provenance()

    def _show_surface_control(self, has_surface: bool) -> None:
        """Keep the Surface control describing what is actually on the screen.

        A box that stays ticked over a panel with no surface in it is a control
        claiming a picture nobody can see, and it is exactly the state that made
        a withdrawn or coarsened surface hard to tell from a scan that had
        stopped. So no surface means the box goes down and the panel falls back
        to the points - which are authoritative anyway, and are where coverage is
        measured.

        It never ticks the box on the operator's behalf either. The remembered
        preference starts at :data:`SURFACE_SELECTED_BY_DEFAULT`, which is False,
        so a scan producing its first surface makes this control USABLE and
        nothing more; the picture stays on the points until the operator asks for
        the other one, and that asking is what brings it back when a later
        surface appears.

        Moved without it looking like the operator moved it, for the reason
        :meth:`_set_pause_toggle` gives: firing ``toggled`` here would overwrite
        the very preference this is preserving.
        """
        showing = has_surface and self._surface_wanted
        self._surface_toggle.setEnabled(has_surface)
        if self._surface_toggle.isChecked() != showing:
            blocked = self._surface_toggle.blockSignals(True)
            try:
                self._surface_toggle.setChecked(showing)
            finally:
                self._surface_toggle.blockSignals(blocked)
        self._cloud.set_show_surface(showing)
        self._refresh_model_provenance()

    def _mounted_picture(self) -> ModelPicture:
        """Which picture is ACTUALLY on the screen, asked of the viewer itself.

        Not of :attr:`_surface_wanted`, and not of the checkbox. Those two say
        what the operator asked for, which is the thing that can disagree with
        the screen: a preference for the surface survives a capture that has no
        surface to draw, and the panel answers such a capture with the points.
        A label built from the request rather than from the result is exactly
        the sentence that would then be false.

        :attr:`~scanner3d.cloud_viewer.CloudViewer.showing_surface` and
        :attr:`~scanner3d.cloud_viewer.CloudViewer.has_cloud` are forwarded to
        whichever backend is mounted, so this follows a GPU-to-software fallback
        without being told one happened.
        """
        if self._cloud.showing_surface:
            return ModelPicture.SURFACE
        if self._cloud.has_cloud:
            return ModelPicture.POINTS
        return ModelPicture.NOTHING

    def _refresh_model_provenance(self) -> None:
        """Restate what the model panel is showing. GUI THREAD.

        The only writer of that line, called from every event that can change
        which picture is mounted: a published model, the toggle, the control
        following a surface that arrived or went away, and a renderer swap.
        One writer rather than a sentence assembled in each of those handlers,
        because the way this claim goes wrong is two handlers that disagree.

        The surface's numbers are passed only when the surface is what is drawn.
        :func:`~scanner3d.preview_provenance.model_provenance` refuses them
        otherwise, which is what stops a triangle count from ever appearing
        beside the dots.

        The surface control's own title and tooltip are rewritten here too, from
        the same record, because they are the other visible claim about the same
        mesh. A box that says it draws the occupancy grid while the panel holds
        the exported signed-distance surface contradicts the line above it, and a
        line adjacent product text contradicts is not a line an operator can act
        on. The control describes what the panel HOLDS rather than what is
        mounted: it is the control for showing that surface, and it says which
        surface that would be even while the dots are the picture.
        """
        picture = self._mounted_picture()
        evidence = self._surface_evidence if picture is ModelPicture.SURFACE else None
        self._model_provenance.setText(model_provenance(picture, evidence))
        control = surface_control(self._surface_evidence)
        # setText on a checkbox changes no check state and emits no ``toggled``,
        # so this cannot look like the operator moving the control - which is the
        # care :meth:`_show_surface_control` takes for the same reason.
        self._surface_toggle.setText(control.title)
        self._surface_toggle.setToolTip(control.tooltip)

    def _begin_job_progress(self, stage: str) -> None:
        """Show the bar, busy, named for the stage a job is about to enter."""
        bar = getattr(self, "_job_progress", None)
        if bar is None:
            return
        self._job_progress_active = True
        bar.setFormat(stage)
        bar.setRange(0, 0)
        bar.setVisible(True)

    def _follow_job_progress(self, line: str) -> None:
        """Move the bar from one report line, when a job that has a bar is running.

        Wired to every worker's progress signal, and inert unless
        :meth:`_begin_job_progress` was called for the job: a capture's lines
        never reach the bar, and nothing a capture reports resembles the
        reconstruction's stage lines anyway.
        """
        bar = getattr(self, "_job_progress", None)
        if bar is None or not getattr(self, "_job_progress_active", False):
            return
        step = reconstruction_progress(line)
        if step is None:
            return
        if step.done is None or step.total is None:
            bar.setFormat(step.stage)
            bar.setRange(0, 0)
        else:
            bar.setFormat(f"{step.stage} %v of %m")
            bar.setRange(0, step.total)
            bar.setValue(step.done)

    def _end_job_progress(self) -> None:
        """Take the bar down; a no-op when no job had one."""
        bar = getattr(self, "_job_progress", None)
        if bar is None:
            return
        self._job_progress_active = False
        bar.setVisible(False)

    def _run(self, job: Callable[[Worker], object], done: Callable[[object], None]) -> None:
        worker = Worker(job)
        self._worker = worker
        worker.progress.connect(self._log)
        worker.progress.connect(self._follow_job_progress)
        worker.preview.connect(self._frame_slot(self._depth_run))
        worker.colour.connect(self._show_colour)
        worker.saved.connect(self._show_saved)
        worker.coverage.connect(self._show_coverage)
        worker.travel.connect(self._show_travel)
        worker.pause_state.connect(self._show_pause_state)
        worker.scan_status.connect(self._show_scan_status)
        worker.exposure_state.connect(self._show_exposure_state)
        worker.finished_ok.connect(done)
        worker.stopped.connect(self._was_stopped)
        worker.failed.connect(self._fail)
        worker.start()

    # -- where captures go -------------------------------------------------
    def _effective_captures_dir(self) -> tuple[Path | None, str | None]:
        """The captures root that will actually be used, and what states it.

        Both, always together. The file is not the only thing that answers this
        question, and reporting a value without its source is how someone ends
        up looking for their frames under the folder they just chose while an
        environment variable quietly sends them somewhere else.
        """
        try:
            return configured_captures_dir(), captures_dir_source()
        except ConfigFileUnreadable:
            return None, None

    def _write_project(self, target: Path, capture: dict[str, object]) -> Path | None:
        """Write the capture's project file beside its frames, saying how they are taken.

        A failure is logged and the capture goes on: the frames are the
        evidence and a folder without a project file can still be adopted
        later, whereas a capture refused for a metadata file it could not
        write is a scan nobody asked to lose.
        """
        try:
            path = write_project(target, source="desktop-application", capture=capture)
        except (ProjectError, OSError) as exc:
            LOG.error("project file not written: %s", exc)
            self._log(f"Project file NOT written ({exc}); the frames are still captured.")
            return None
        self._log(f"Project file: {path.name} (pick this file to reconstruct the scan).")
        return path

    def _finish_project(self, *, frames: int | None, stopped: bool) -> None:
        """Record how the capture ended in its project file, if it has one.

        Two of the facts come from the capture folder rather than from the
        window, because the two have disagreed. Capture 20260904-164506 ended
        with a ``tracking-loss.json`` on disk and a project file saying
        ``tracking_lost: false`` and ``frames_written: 0``: Stop was pressed
        before the loss had reached the window, and the reader refused the
        folder, so the authoritative count came back as nothing. The folder is
        the evidence and the record has to agree with it. So the loss is also
        read from the folder, ``frames_written`` counts the raw frames on disk
        (the number the operator watched climb), and the reader's own count -
        the frames that form one reconstructable sequence - is recorded
        separately as ``reconstructable_frames`` when there is one.

        The project file is the capture's OWN - the one :class:`CaptureRun`
        carries from the Start that began it - and not the one ``_project_path``
        points at, which Reconstruct moves to whichever scan it was asked to
        open. Nothing is written when no capture has begun in this window.
        """
        run = getattr(self, "_capture_run", None)
        if run is None or run.project_path is None:
            return
        folder = run.directory
        lost = _has_tracking_loss_record(folder)
        fields: dict[str, object] = {"stopped_early": stopped, "tracking_lost": lost}
        fields["frames_written"] = _raw_frames_on_disk(folder)
        times = _recorded_frame_times(folder)
        if times is not None:
            fields[FRAME_TIMES_KEY] = times
        if frames is not None:
            fields["reconstructable_frames"] = frames
        try:
            update_capture(run.project_path, **fields)
        except (ProjectError, OSError) as exc:
            LOG.error("project file not updated: %s", exc)

    def _load_depth_band(self) -> None:
        """Seed the depth controls from the config file, or the recipe's band.

        A file that cannot be read is logged and the controls fall back to the
        default: the window must still open, and the tooltip on the controls
        says what they mean either way.
        """
        try:
            stated = configured_depth_band()
        except ConfigFileUnreadable as exc:
            LOG.error("registration depth band not read: %s", exc)
            stated = None
        band = DepthBand.recipe() if stated is None else DepthBand(near=stated[0], far=stated[1])
        self._depth_near.setValue(round(band.near))
        self._depth_far.setValue(round(band.far))

    def _depth_band(self) -> DepthBand:
        """The interval every frame of the next capture or reconstruction is clipped to.

        Raises :class:`~scanner3d.preparation.DepthBandUnusable` when the two
        controls are not in order, because two spin boxes cannot express an
        interval's order themselves and guessing which end the operator meant
        would clip every frame to nothing.
        """
        return ensure_depth_band(
            DepthBand(near=float(self._depth_near.value()), far=float(self._depth_far.value()))
        )

    def _remember_depth_band(self) -> None:
        """Record the depth controls in the config file, so every entry point shares them."""
        try:
            band = self._depth_band()
            changed = set_depth_band(band.near, band.far)
        except (DepthBandUnusable, ConfigFileUnreadable, ConfigWriteRefused) as exc:
            LOG.error("depth band not recorded: %s", exc)
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return
        recorded = "recorded in" if changed else "already recorded in"
        message = f"depth band {band.describe()} mm {recorded} {config_path()}"
        self._log(message)
        self.statusBar().showMessage(message, 8000)

    # -- the capture's depth exposure ----------------------------------------
    def _load_depth_exposure(self) -> None:
        """Seed the exposure control from the config file, or the default.

        The default is :data:`~scanner3d.config.DEFAULT_DEPTH_EXPOSURE_MS`,
        10 ms since 2026-10-15, the same answer ``scanner3d sweep`` gets from
        :func:`~scanner3d.config.effective_depth_exposure_ms`. A file that
        cannot be read, or that states a value the control would refuse, is
        logged and the control falls back to 20 ms, NOT the default: the window
        must still open, and a file that cannot be trusted is no reason to
        start writing controls to the scanner. 20 ms is the one value that
        sends nothing.
        """
        try:
            wanted = effective_depth_exposure_ms() * 1000
        except ConfigFileUnreadable as exc:
            LOG.error("capture depth exposure not read, opening at the power-on 20 ms: %s", exc)
            wanted = POWER_ON_EXPOSURE_US
        index = self._exposure_choice.findData(wanted)
        self._exposure_choice.setCurrentIndex(max(index, 0))

    def _depth_exposure_us(self) -> int:
        """The exposure the next capture will use, in microseconds. GUI THREAD.

        Always one of :data:`DEPTH_EXPOSURE_CHOICES_US`, and the power-on
        20000 - no control at all - for a window with no control to ask, which
        is what a panel-only test fixture is.
        """
        choice = getattr(self, "_exposure_choice", None)
        if choice is None:
            return POWER_ON_EXPOSURE_US
        value = choice.currentData()
        if isinstance(value, int) and value in DEPTH_EXPOSURE_CHOICES_US:
            return value
        return POWER_ON_EXPOSURE_US

    def _remember_depth_exposure(self) -> None:
        """Record the exposure control in the config file, so the next session opens on it."""
        milliseconds = ScannerWindow._depth_exposure_us(self) // 1000
        try:
            changed = set_depth_exposure_ms(milliseconds)
        except (ConfigFileUnreadable, ConfigWriteRefused) as exc:
            LOG.error("capture depth exposure not recorded: %s", exc)
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return
        recorded = "recorded in" if changed else "already recorded in"
        message = f"capture depth exposure {milliseconds} ms {recorded} {config_path()}"
        self._log(message)
        self.statusBar().showMessage(message, 8000)

    def _exposure_session_for(
        self, exposure_us: int, *, frame_time_us: int = POWER_ON_FRAME_TIME_US
    ) -> DepthExposureSession | None:
        """A session for a shorter-exposure capture, or None after saying why not.

        GUI THREAD, before a capture folder exists or the preview is touched,
        so a refusal here costs nothing and changes nothing. Building the
        session opens and sends nothing either; the first device access is
        its :meth:`~scanner3d.depth_exposure.DepthExposureSession.prepare`, on
        the capture's worker.

        A session needs the ONE scanner it will control, by serial: it
        re-finds the depth node by serial after the scanner re-enumerates, and
        watches that serial's USB identity. So a serial this window cannot
        resolve - two scanners and none configured - refuses the shorter
        exposure rather than guessing, where a 20 ms capture would go ahead.
        """
        frames = self._frames_spin.value()
        requested = f"{exposure_us / 1000:g} ms"
        reason: str | None = None
        serial: str | None = None
        if frames < EXPOSURE_MIN_DELIVERIES:
            reason = (
                f"{frames} frames leaves nothing to keep at {requested}: the frame the exposure "
                f"is written on and {SETTLE_DELIVERIES} settling frames come first, so at least "
                f"{EXPOSURE_MIN_DELIVERIES} are needed"
            )
        else:
            serial = self._scanner_serial()
            if serial is None:
                reason = (
                    f"a {requested} depth exposure needs one identified scanner, and none could "
                    "be resolved (two attached with no serial configured, or none at all). Set "
                    "one with SCANNER3D_SERIAL or the config file, or capture at 20 ms"
                )
        session: DepthExposureSession | None = None
        if reason is None and serial is not None:
            try:
                session = DepthExposureSession(
                    exposure_us,
                    serial,
                    seams=_stop_aware_seams(depth_exposure.live_seams()),
                    frame_time_us=frame_time_us,
                )
            except ScannerError as exc:
                reason = str(exc)
        if session is None:
            LOG.warning("shorter-exposure capture refused before it started: %s", reason)
            QMessageBox.warning(self, "3D Scanner", f"No capture was started: {reason}.")
        return session

    def _show_exposure_state(self, status: object) -> None:
        """What a shorter-exposure capture is doing about the exposure. GUI THREAD.

        A status goes on the card under its own source, beneath any warning
        that outranks it; ``None`` withdraws it, which is how "settled" is said.
        Every status also tells the colour panel why it has stopped. The first
        can arrive while the preview is still closing, so a last preview
        picture may land on top of it - and the next status, sent once that
        preview has gone, says it again.
        """
        if status is None:
            ScannerWindow._clear_scan_status(self, SCAN_STATUS_EXPOSURE_SOURCE)
            return
        if isinstance(status, ScanStatus):
            ScannerWindow._show_scan_status(self, status)
            colour = getattr(self, "_colour_view", None)
            if colour is not None:
                colour.setText(COLOUR_OFF_FOR_EXPOSURE)

    def _await_previous_stream_closed(self, worker: Worker) -> None:
        """Wait until nothing else is streaming from the scanner. WORKER THREAD ONLY.

        Only a capture that will send controls calls this, and it must return
        BEFORE the session's quiet window starts: that window is what separates
        the last stream close from the first control, so it can only begin once
        every stream has closed. Two can still be closing when a capture
        starts. The preview's depth stream, which the capture has only just
        asked to stop; and its colour grabber, which opens and closes RGB
        streams of its own and can take a grab's 8 s capture deadline plus
        :data:`COLOUR_STOP_TIMEOUT_S` to notice. A 20 ms capture needs neither
        wait - it sends no control, and :meth:`_await_device` already waits for
        the node it opens.

        Every wait here hears Stop within :data:`STOP_POLL_S`: the two thread
        waits are taken in slices of that length with a look at the worker
        between them, and the colour loop looks every 50 ms. They were three
        unbroken waits of up to 20 s each, and a Stop pressed during them was
        not heard until the last returned (code review 2026-10-15, item 14).
        Nothing has been sent by then, so stopping costs nothing.

        Raises :class:`Stopped` when the operator presses Stop, and
        :class:`~scanner3d.depth_exposure.DepthExposureRefused` when either is
        still running at the deadline - having sent nothing in both cases.
        """
        deadline = time.monotonic() + PREVIOUS_STREAM_CLOSE_S
        # The startup firmware read borrows interface 0 and sends a control of
        # its own. It is over within milliseconds of the window opening, so
        # this never waits in practice - but nothing else may be talking to
        # the scanner while the quiet window runs, and now it provably is not.
        firmware = getattr(self, "_firmware_worker", None)
        if firmware is not None:
            read_over = _wait_unless_stopped(worker, firmware.wait, PREVIOUS_STREAM_CLOSE_S)
            worker.check()
            if not read_over:
                raise DepthExposureRefused(
                    "the startup firmware read had not finished, so the depth exposure was not "
                    "changed and nothing was sent to the scanner. Start the capture again"
                )
        previous = getattr(self, "_previous_stream", None)
        if previous is not None:
            with timed(LOG, "waiting for the preview's streams to close", warn_after=2.0):
                ended = _wait_unless_stopped(worker, previous.wait, PREVIOUS_STREAM_CLOSE_S)
            worker.check()
            if not ended:
                raise DepthExposureRefused(
                    f"the preview had not closed its streams within {PREVIOUS_STREAM_CLOSE_S:.0f} "
                    "s, so the depth exposure was not changed and nothing was sent to the "
                    "scanner. Start the capture again"
                )
            self._previous_stream = None
        while _colour_grabber_running():
            worker.check()
            if time.monotonic() >= deadline:
                raise DepthExposureRefused(
                    "the colour camera was still grabbing when the capture was due to start, so "
                    "the depth exposure was not changed and nothing was sent to the scanner. "
                    "Start the capture again"
                )
            time.sleep(0.05)

    def _prepare_depth_exposure(self, worker: Worker, session: DepthExposureSession) -> None:
        """The quiet window and the baseline read, told to the operator. WORKER THREAD.

        After :meth:`_await_previous_stream_closed`, so the window it waits out
        starts after the last stream closed. The session reads sysfs only for
        six seconds, needs two of them to show one stable USB identity, and
        only then opens a control descriptor and READS the timing - writing
        nothing, and refusing anything but the power-on 20000 / 20000 / 0.

        Tried twice at most, and the second time only when the first found the
        scanner's USB identity missing or moving: the preview's close
        re-enumerates the scanner about a second and a half later, and a
        capture that started inside that moment has sent nothing yet - that
        refusal is raised before any descriptor is opened. Every other refusal
        is final.

        Stop is heard within :data:`STOP_POLL_S` for as long as the window
        runs (:func:`_stop_aware_seams`), having opened nothing, and between
        the two attempts. The baseline read itself, once begun, is one short
        exchange on a descriptor that is better read through than abandoned;
        a Stop pressed during it is honoured when it returns.
        """
        worker.check()
        requested = f"{session.exposure_us / 1000:g} ms"
        worker.progress.emit(
            f"\nDepth exposure {requested}: waiting {QUIET_STOP_S:.0f} s for the scanner to settle "
            "after the last stream closed, then reading its timing baseline. Nothing is written "
            "until the capture's own stream is running."
        )
        # Armed for exactly this call and disarmed on every way out: the same
        # witnesses run the session's quiet boundary after the stream, which a
        # Stop must not cut short.
        armed = _STOP_CHECK.set(worker.check)
        try:
            for attempt in (1, 2):
                worker.check()
                try:
                    session.prepare()
                    break
                except DepthExposureRefused as exc:
                    unsettled = isinstance(exc.__cause__, UsbIdentityUnavailable)
                    if attempt == 2 or not unsettled or session.baseline is not None:
                        raise
                    LOG.info("the scanner's identity had not settled; waiting once more: %s", exc)
                    worker.progress.emit(
                        "\nThe scanner was still re-enumerating after the last stream closed; "
                        "waiting once more before anything is read."
                    )
        finally:
            _STOP_CHECK.reset(armed)
        baseline = ", ".join(f"{key} {value}" for key, value in (session.baseline or {}).items())
        worker.progress.emit(
            f"\nTiming baseline read back as the scanner's power-on values ({baseline}); "
            f"{requested} is written on the capture's stream at its first frame."
        )

    def _finish_depth_exposure(
        self,
        worker: Worker,
        session: DepthExposureSession,
        target: Path,
        project_path: Path | None,
    ) -> None:
        """Put 20 ms back if it is owed, and record what happened. WORKER THREAD.

        Runs in the capture job's ``finally``, after the stream has closed by
        whatever route - so the session's quiet boundary, its read-only check
        of the restore made in the stream (or the fallback write, if that one
        did not verify) and the identity watch all happen before the job, and
        with it the busy window, can end. Nothing else in this window opens the
        scanner meanwhile: the preview and capture controls stay disabled until
        the job has returned.

        Never raises: the capture's own outcome is already on its way out, and
        a failure here is recorded as an unverified restoration, which
        :meth:`_end_depth_exposure` puts in front of the operator.
        """
        requested = f"{session.exposure_us / 1000:g} ms"
        if session.written:
            worker.exposure_state.emit(
                _exposure_status(
                    "RESTORING THE 20 ms EXPOSURE",
                    "The capture's stream has closed; the scanner's exposure is being read back.",
                    "Do not unplug the scanner; this takes about 10 seconds.",
                    severity="warning",
                    priority=98,
                )
            )
            worker.progress.emit(
                f"\nThe capture's stream has closed. Waiting {QUIET_STOP_S:.0f} s for the scanner "
                f"to re-enumerate, then reading its exposure back to confirm it is no longer at "
                f"{requested}."
            )
        try:
            session.finish()
        except Exception as exc:  # pragma: no cover - finish() records its own failures
            LOG.error("the depth exposure session did not finish: %s", exc)
        try:
            (target / EXPOSURE_RECORD_NAME).write_text(
                json.dumps(session.record(detail=True), indent=2) + "\n", encoding="utf-8"
            )
        except (OSError, TypeError, ValueError) as exc:
            LOG.error("%s not written: %s", EXPOSURE_RECORD_NAME, exc)
            worker.progress.emit(f"\n{EXPOSURE_RECORD_NAME} was NOT written: {exc}")
        if project_path is not None:
            try:
                update_capture(project_path, depth_exposure=session.record())
            except (ProjectError, OSError) as exc:
                LOG.error("project file not updated with the depth exposure: %s", exc)
        worker.exposure_state.emit(None)

    def _end_depth_exposure(self) -> str | None:
        """Say how the capture's exposure ended, and hold captures if it was not restored.

        GUI THREAD, from every ending of a capture - completion, Stop and
        failure - after its job has returned, so the session's ``finish`` has
        already run in that job. Returns the operator's sentence when the
        scanner may still be at the shorter exposure, having raised the banner
        that holds every further capture; ``None`` otherwise, including for a
        20 ms capture, which has no session.
        """
        session: DepthExposureSession | None = getattr(self, "_exposure_session", None)
        if session is None:
            return None
        self._exposure_session = None
        for line in session.summary_lines():
            self._log(line)
        message = _exposure_owed_message(session)
        if message is None:
            if session.written and session.identity_unstable_after_close:
                warning = (
                    "WARNING: the scanner's USB identity changed within 2 s of the final "
                    "readback's descriptor closing, which the proven sequence never showed. Its "
                    "exposure had read back 20000 us before that close."
                )
                LOG.warning(warning)
                self._log(warning)
            return None
        ScannerWindow._hold_captures_for_replug(self, message, session=session)
        return message

    def _hold_captures_for_replug(
        self, message: str, *, session: DepthExposureSession | None = None
    ) -> None:
        """Raise the banner, keep the hold on disk, and refuse captures until it is acknowledged.

        The file is what makes it a hold rather than a mood: it outlives this
        window, so closing and reopening after a failed restore no longer lets
        a 20 ms capture - which reads nothing from the scanner - run against a
        scanner that may still be at 10 ms (code review 2026-10-15, item 10).
        It records where the scanner sat on the bus, which the acknowledgement
        is checked against. A file that cannot be written does not lift the
        hold; it is said loudly, and the hold stands in this window only.
        """
        LOG.error("%s", message)
        self._exposure_unrestored = message
        serial = None if session is None else session.serial
        run = getattr(self, "_capture_run", None)
        latch = ExposureLatch(
            message=message,
            serial=serial,
            exposure_us=None if session is None else session.exposure_us,
            latched_at=_utc_stamp(),
            capture=None if run is None else str(run.directory),
            place=_look_up_scanner(serial).place,
        )
        self._exposure_latch = latch
        self._log("\n" + message)
        ScannerWindow._show_exposure_hold(self, message)
        try:
            written = save_exposure_latch(latch)
        except OSError as exc:
            LOG.error("the depth exposure hold could not be saved: %s", exc)
            self._log(
                f"The hold could not be saved to {exposure_latch_path()} ({exc}). It stands in "
                "this window only: if the window is closed it is forgotten, so do not capture "
                "from this scanner again until it has been unplugged and plugged back in."
            )
        else:
            LOG.info("depth exposure hold saved to %s", written)

    def _show_exposure_hold(self, message: str) -> None:
        """Put the hold in front of the operator: the banner and the status card. GUI THREAD."""
        self._exposure_alert_text.setText(message)
        self._exposure_alert.setVisible(True)
        ScannerWindow._show_scan_status(
            self,
            _exposure_status(
                "DEPTH EXPOSURE NOT RESTORED",
                "The scanner may still be at the shorter exposure.",
                f'Unplug the scanner, plug it back in, then press "{EXPOSURE_ACKNOWLEDGE_TITLE}".',
                severity="error",
                priority=110,
                detail=message,
            ),
        )

    def _restore_exposure_latch(self) -> bool:
        """Raise the hold a previous run left behind. GUI THREAD, once, at startup.

        Returns whether there was one. The scanner is not touched either way;
        what the caller does next is the difference.
        """
        latch = load_exposure_latch()
        if latch is None:
            return False
        self._exposure_unrestored = latch.message
        self._exposure_latch = latch
        LOG.error("depth exposure hold restored from %s: %s", exposure_latch_path(), latch.message)
        when = "" if latch.latched_at is None else f" It was raised at {latch.latched_at}"
        where = "" if latch.capture is None else f", after the capture in {latch.capture}"
        self._log(
            "A previous session left the scanner's exposure unverified"
            f"{where}.{when}. Captures and the preview are held until the scanner has been "
            "unplugged and plugged back in.\n" + latch.message
        )
        ScannerWindow._show_exposure_hold(self, latch.message)
        return True

    def _acknowledge_exposure_failure(self) -> None:
        """The operator says the scanner has been unplugged and replugged. GUI THREAD.

        Nothing is sent to the scanner to check it. A power cycle is what puts
        the timing back to 20/20 ms; the next shorter-exposure capture reads
        the baseline and refuses anything else anyway, and a 20 ms capture
        reads nothing - which is exactly why captures wait for this.

        What is looked at is the USB bus, from sysfs alone: the hold is
        released only with the scanner attached and no longer where it was when
        the hold was raised. That cannot prove a power cycle - a stream close
        enumerates the scanner again too, which is why the preview is held as
        well - but it refuses a button pressed with nothing done. The file goes
        first: a hold that came back at the next start would be worse than one
        that stayed.
        """
        message = self._exposure_unrestored
        if message is None:
            return
        latch: ExposureLatch | None = getattr(self, "_exposure_latch", None)
        refusal = _replug_not_seen(latch)
        if refusal is None:
            try:
                remove_exposure_latch()
            except OSError as exc:
                refusal = (
                    f"{exposure_latch_path()} could not be removed ({exc}), so the hold would "
                    "come back the next time the window opens. Remove it by hand, then press "
                    f'"{EXPOSURE_ACKNOWLEDGE_TITLE}" again'
                )
        if refusal is not None:
            LOG.warning("depth exposure hold not released: %s", refusal)
            self._log(f"Not acknowledged: {refusal}")
            self.statusBar().showMessage("captures are still held", 8000)
            QMessageBox.warning(self, "3D Scanner", f"{refusal}\n\nCaptures stay held.")
            return
        self._exposure_unrestored = None
        self._exposure_latch = None
        self._exposure_alert.setVisible(False)
        self._exposure_alert_text.setText("")
        LOG.warning("the operator acknowledged power-cycling the scanner after: %s", message)
        self._log(
            "Acknowledged: the scanner was unplugged and plugged back in, so its exposure is back "
            "at the power-on 20 ms. Captures can start again."
        )
        ScannerWindow._clear_scan_status(self, SCAN_STATUS_EXPOSURE_SOURCE)
        self.statusBar().showMessage("captures can start again", 6000)

    def _refresh_captures_action(self) -> None:
        """Keep the toolbar honest about where the next capture will land."""
        try:
            configured = configured_captures_dir()
            source = captures_dir_source()
        except ConfigFileUnreadable as exc:
            self._captures_action.setToolTip(f"Captures folder unreadable:\n{exc}")
            return
        if configured is None:
            current = "Not set - you are asked for a folder every time."
        else:
            current = f"Currently: {configured}\nStated by: {source}"
        self._captures_action.setToolTip(
            "Where captures go. Set it once and every capture lands in a fresh\n"
            f"folder of its own under {CAPTURE_PREFIX}/, without being asked where.\n"
            "Each scan is named when you start it, or dated if you leave the\n"
            "name blank.\n\n" + current
        )

    def _choose_captures_dir(self) -> None:
        """Record a captures folder, so captures stop asking where to go."""
        try:
            start = configured_captures_dir()
        except ConfigFileUnreadable:
            start = None
        directory = QFileDialog.getExistingDirectory(
            self, "Where should captures go?", str(start or Path.home())
        )
        if not directory:
            return
        try:
            target = set_captures_dir(Path(directory)).path
        except (ConfigFileUnreadable, ConfigWriteRefused) as exc:
            LOG.error("captures folder not recorded: %s", exc)
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return
        self._refresh_captures_action()
        # Reported from the setting read back, never from the folder that was
        # chosen: an environment variable outranks the file, and saying
        # "captures will go under <what you picked>" when they will not is
        # exactly the surprise this whole setting exists to remove.
        effective, source = self._effective_captures_dir()
        if source == CAPTURES_DIR_ENV_VAR:
            message = (
                f"Recorded {target}, but {CAPTURES_DIR_ENV_VAR} is set in this session and "
                f"wins: captures go under {effective}/{CAPTURE_PREFIX}, in a new folder each "
                "time, named when you start the scan."
            )
        else:
            message = (
                f"Captures will go under {effective}/{CAPTURE_PREFIX}, in a new folder each "
                "time, named when you start the scan."
            )
        self._log(message)
        self.statusBar().showMessage(f"captures folder: {effective}", 6000)

    def _capture_name(self) -> str | None:
        """What to call this scan: a validated leaf name, "" for dated, or None.

        None means "do not capture" and covers both ways of saying it - the
        dialog was cancelled, or the name it returned cannot be a folder name.
        Both are the same instruction to the caller, and both happen before
        anything is created, so there is nothing for the caller to undo.

        Asked before the preview is released and long before a device is
        opened, because a cancelled prompt must cost nothing: no directory, no
        interrupted preview, no scanner touched.
        """
        typed, accepted = QInputDialog.getText(
            self,
            "Start capture",
            "Name this scan (optional).\n"
            "Leave it blank and the folder is named with today's date and time.\n"
            "One folder name, please: no '/' or '\\', and no tabs or line breaks.",
        )
        if not accepted:
            return None
        try:
            return validate_capture_name(typed)
        except CaptureDirUnavailable as exc:
            # CaptureNameInvalid, in practice. Caught by the base class so that
            # a name refused for a reason added later still stops the capture
            # here rather than escaping into a traceback.
            LOG.warning("scan name refused: %s", exc)
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return None

    def _capture_target(self) -> Path | None:
        """The directory for the capture about to start, or None if there is none.

        Always a directory created here and now, one level down inside the
        captures root's ``scan`` namespace, that no earlier capture can already
        have written into. Never the captures root itself and never a folder
        somebody merely pointed at: this window writes ``frame_0000.raw``
        upward, so a second capture sharing a directory would overwrite the
        first frame by frame.

        A recorded captures folder is the whole point of having one: it answers
        where without a dialog. Without one, the question still has to be
        asked - and what the answer names is the captures ROOT, with the fresh
        per-scan folder allocated underneath it exactly as if it had been
        recorded.

        A folder that is recorded but cannot be allocated is refused rather
        than quietly demoted to the dialog: the answer to "I cannot write where
        you told me to" is to say so, not to put the frames somewhere else.
        """
        name = self._capture_name()
        if name is None:
            return None
        try:
            root = configured_captures_dir()
        except ConfigFileUnreadable as exc:
            LOG.warning("captures folder unreadable, asking instead: %s", exc)
            root = None
        if root is None:
            directory = QFileDialog.getExistingDirectory(
                self, "Which folder should captures go under?"
            )
            if not directory:
                return None
            root = Path(directory)
        try:
            return allocate_capture_dir(CAPTURE_PREFIX, root=root, name=name)
        except CaptureDirUnavailable as exc:
            LOG.error("no capture folder could be created: %s", exc)
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return None

    # -- capture -----------------------------------------------------------
    def _start_capture(self) -> None:
        # First of all: a scanner that may still be at a shorter exposure is
        # not captured from until the operator says it has been power-cycled.
        # A 20 ms capture reads nothing that would notice, and its frames and
        # project file would then describe an exposure they were not taken at.
        unrestored = getattr(self, "_exposure_unrestored", None)
        if unrestored is not None:
            QMessageBox.warning(
                self,
                "3D Scanner",
                f"{unrestored}\n\nNo capture was started. Unplug the scanner, plug it back in, "
                f'then press "{EXPOSURE_ACKNOWLEDGE_TITLE}" above the views.',
            )
            return
        # Before a capture directory exists: a band the clip cannot apply is
        # the operator's to fix, and an empty dated folder is not a capture.
        try:
            band = self._depth_band()
        except DepthBandUnusable as exc:
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return
        # Read once, here, and fixed for the whole capture. 20 ms - the
        # scanner's power-on value - makes no session at all, so the capture
        # below is the one this window always ran: no wait, no control, colour.
        exposure_us = ScannerWindow._depth_exposure_us(self)
        frame_time_us = _depth_frame_time_us()
        if exposure_us > frame_time_us:
            LOG.info(
                "capture depth exposure %d ms is longer than the %d ms frame time; using %d ms",
                exposure_us // 1000,
                frame_time_us // 1000,
                frame_time_us // 1000,
            )
            exposure_us = frame_time_us
        session: DepthExposureSession | None = None
        if exposure_us != POWER_ON_EXPOSURE_US or frame_time_us != POWER_ON_FRAME_TIME_US:
            session = ScannerWindow._exposure_session_for(
                self, exposure_us, frame_time_us=frame_time_us
            )
            if session is None:
                return
        target = self._capture_target()
        if target is None:
            return
        # Preview holds the same V4L2 node a capture needs. Released here, and
        # waited for, before anything tries to open it again.
        was_previewing = self._preview_action.isChecked()
        self._preview_action.setChecked(False)
        self._stop_preview()
        self._preview_interrupted = was_previewing
        self._capture_dir = target
        # Withdrawn here and made again once the project file is written below,
        # so a capture that does not get that far is never ended against the
        # run before it.
        self._capture_run = None
        # Same reason as the counters below: this capture's return health is
        # measured against this capture's own frames, starting with none - and
        # the preview just stopped above may still have a frame in flight, which
        # the new run identity keeps out of this capture entirely.
        self._begin_depth_run()
        # The heartbeat describes THIS capture. Left where the last one finished
        # it would open by claiming frames that are not in this folder.
        self._saved_frames = 0
        self._model_refreshes = 0
        self._model_refreshed_at = None
        self._coverage_well = None
        self._coverage_needs = None
        # And neither does the last capture's SURFACE describe this one. It is
        # left in the viewer rather than thrown away - a fallback would only
        # have to rebuild it - but it stops being the picture, so a new scan
        # cannot open on a derived shell whose triangle count and cell edge
        # belong to a capture that has already finished. The operator's
        # remembered choice is untouched, so the first surface THIS capture
        # builds brings their picture back with it.
        self._show_surface_control(False)
        self._capturing = True
        # One control per capture, made here and handed to the job below, so a
        # Pause pressed against a finished scan has nothing to reach. The action
        # stays disabled until the model panel reports enough accepted geometry
        # to be a reference - see :meth:`_show_coverage`.
        self._pause = PauseControl()
        self._aligned_frames = 0
        # A new capture is a capture that has not lost tracking. Left set from
        # the last one it would disable this one's Pause and end it with the
        # wrong sentence.
        self._tracking_loss_unrecorded = None
        self._set_pause_toggle(False)
        self._pause_action.setEnabled(False)
        self._refresh_capture_progress()
        self._refresh_scan_metrics()
        self._replace_scan_statuses(
            ScanStatus(
                source=SCAN_STATUS_CAPTURE_SOURCE,
                title="STARTING SCAN",
                summary="Waiting for the first depth frame to align.",
                action="Rotate steadily and keep previously scanned detail in view.",
                severity="info",
                priority=20,
            )
        )
        frames = self._frames_spin.value()
        decimate = self._decimate_spin.value()
        hold_cadence = self._hold_cadence.isChecked()
        backend = self._backend.currentText()
        self._report.clear()
        self._log(f"Capturing to {target}")
        capture_record: dict[str, object] = {
            "frames_requested": frames,
            "decimate": decimate,
            "hold_cadence": hold_cadence,
            "depth_band": band.as_dict(),
            "backend": backend,
            "gpu_normals_requested": bool(
                getattr(self, "_gpu_normals", None) is not None
                and self._gpu_normals.isChecked()
                and backend in ("auto", "scipy")
            ),
        }
        if session is not None:
            # The record ``scanner3d sweep`` writes, under the same key. Stated
            # now, before anything has been sent, so a capture that never
            # finishes still says what was asked for and that its restoration
            # outcome is unknown; the job replaces it with the finished record
            # - and writes the detailed one beside the frames - once the
            # session has read the scanner back.
            capture_record["depth_exposure"] = session.record()
        self._project_path = self._write_project(target, capture_record)
        project_path = self._project_path
        # This capture's own folder and project file, fixed now and read by
        # every ending it can have. ``_project_path`` above is only where the
        # reconstruct chooser opens; Reconstruct moves it, and this does not.
        self._capture_run = CaptureRun(directory=target, project_path=project_path)
        self._log(f"Registering depths from {band.describe()} mm only.")
        if session is not None:
            self._log(
                f"Depth exposure {exposure_us / 1000:g} ms for this capture's own stream only; "
                "the preview stays at 20 ms, and the colour camera is off until the capture "
                "has ended."
            )
        self._log("Move all the way around, and come BACK to where you started.")
        # Before ``_busy``: every ending reads it back, and from here on the
        # capture's ending is the only thing that clears it.
        self._exposure_session = session
        self._busy(True)
        # Read here rather than on the worker, once, and used for both things
        # that need an identity: which scanner the readiness wait waits for and
        # whether the colour camera can be pumped alongside the depth stream. A
        # scanner that will not say who it is is still perfectly capturable -
        # None means "any scanner" to the wait and "no colour" to the pump. A
        # shorter-exposure capture already resolved its one identity, and the
        # wait, the session and the stream all use that one.
        serial = self._scanner_serial() if session is None else session.serial
        control = self._pause
        gpu_runtime_notes: list[dict[str, object]] = []

        def job(worker: Worker) -> object:
            """The capture, and for a shorter exposure the restore it always owes.

            ``finally`` rather than a handler, because every way out owes it:
            completion, Stop, a tracking loss, a refusal, an exception from
            the stream. The session's ``finish`` sends nothing when nothing
            was written, so a capture refused before its stream costs only
            the record of why.
            """
            if session is None:
                return capture(worker)
            try:
                return capture(worker)
            finally:
                ScannerWindow._finish_depth_exposure(self, worker, session, target, project_path)

        def capture(worker: Worker) -> object:
            from scanner3d.capture_evidence import CaptureEvidence
            from scanner3d.capture_sequence import (
                FRAME_TEMPLATE,
                MIN_PIECE_FRAMES,
                TRACKING_INPUT_EMPTY_TYPE,
                TRACKING_INPUT_UNUSABLE_TYPE,
                AlignmentFailure,
                publish_piece,
                publish_tracking_loss,
                record_piece_end,
                record_piece_join,
            )
            from scanner3d.geometry import Rigid
            from scanner3d.tracking import (
                ANCHOR_ORIGIN,
                MODEL_ORIGIN,
                PRIOR_SEED,
                RECOVERY_ORIGIN,
                TRACK_NO_CANDIDATE_TYPE,
                IncrementalTracker,
                TrackDecision,
            )

            if session is not None:
                # Said before the wait below, which can outlast a colour grab's
                # whole deadline: the card must not spend it saying the scan
                # is starting.
                worker.exposure_state.emit(_preparing_status(session))
                # Every stream closed - the preview's depth stream and its
                # colour grabber's - BEFORE the quiet window that precedes the
                # first control can begin. See the note above
                # DEPTH_EXPOSURE_CHOICES_US for why the order is the point.
                ScannerWindow._await_previous_stream_closed(self, worker)
                worker.check()
            try:
                self._await_device(serial)
            except StreamDeviceNotReady:
                # The operator pressed Stop while that wait was running and it
                # then timed out. They are no longer waiting for the scanner,
                # so answering with a permission failure they never asked about
                # would be a dialog about a capture they had already abandoned.
                # A Stop that did NOT happen leaves check() a no-op and the
                # readiness failure propagates untouched.
                worker.check()
                raise
            # Stop pressed while that wait was running - and it can be a long
            # wait: the previous stream has to end and the device has to come
            # back on the bus and become usable. Without this the capture would
            # go on to open the node, take a buffer and write one frame for a
            # sweep the operator has already abandoned. Raising is safe HERE
            # precisely because nothing has been opened yet: no V4L2 buffer is
            # owned, so there is no VIDIOC_QBUF to skip, and no artifact has
            # been written.
            worker.check()
            if session is not None:
                # Six seconds of sysfs only, then one READ of the timing on a
                # control descriptor - nothing is written before the stream.
                # A Stop pressed in the six seconds is heard within a quarter
                # of a second, having opened nothing; one pressed during the
                # read is honoured once it has returned. Either way before any
                # stream is opened, so no write is made only to be restored a
                # frame later.
                ScannerWindow._prepare_depth_exposure(self, worker, session)
                worker.check()

            target.mkdir(parents=True, exist_ok=True)
            kept = 0
            clouds: list[tuple[tuple[float, float, float], ...]] = []
            poses: list[Rigid] = []
            #: What actually decides where every ordinary frame goes. The SAME
            #: module and the same policy the offline reconstruction runs, so a
            #: pose this capture accepts and a pose the reconstruction accepts
            #: are decided by one implementation rather than by two that agree
            #: today. ``clouds`` and ``poses`` above are this window's mirror of
            #: what the tracker accepted - the live model view, the pause
            #: reference and the export all read them - and never a second place
            #: a pose is worked out.
            tracker = IncrementalTracker(backend=backend)
            #: The frame spacing, while the operator asked for it to be held.
            #: ``None`` for the ordinary fixed-cadence capture, in which case
            #: nothing below it does anything at all and the stream is handed
            #: the same plain integer it always was.
            cadence = CadenceController(decimate) if hold_cadence else None
            #: Every cadence change, for the line the operator is shown and for
            #: the run's own summary. A count and the reason rather than a list
            #: per frame: "it moved four times, twice because frames were
            #: refused" is the status; a line per decision is a wall of text at
            #: the rate this delivers.
            cadence_changes: list[object] = []
            #: How many frames each kind of reference placed, so the operator is
            #: told which one is carrying the scan rather than only that it is
            #: still going. Reported on the model-refresh line rather than per
            #: frame: at ten frames a second a per-frame line is not a status,
            #: it is a wall of text.
            placements: dict[str, int] = {}
            #: Whether the operator has already been told, once, that the scan
            #: is being held by something other than the previous frame. The
            #: first time is news; the two hundredth is noise.
            said_model_placement = False
            said_rescue = False
            said_coarse_recovery = False
            said_motion_prior = False
            #: Aligned clouds at the last SUCCESSFUL model refresh; 0 for never.
            #: A count rather than a flag, so a refresh that failed to build
            #: leaves the next frame due for another attempt instead of moving
            #: the goalposts past it.
            refreshed_at = 0
            #: The monotonic time before which no further refresh may be taken,
            #: set from what the last one actually cost. Zero until one has run,
            #: so the first is never held off. See :data:`LIVE_MODEL_DUTY`.
            next_refresh_at = 0.0
            from scanner3d.live_model import AsyncCoverage

            model_builder: AsyncCoverage | None = None
            if getattr(self, "_async_coverage", False):
                try:
                    model_builder = AsyncCoverage()
                except Exception as exc:
                    worker.progress.emit(
                        f"\nCoverage helper unavailable; synchronous display: {exc}"
                    )
            failures = {"alignment": 0, "model": 0, "relocalization": 0}
            #: Ordinary live-alignment failures SINCE THE LAST SUCCESS, in the
            #: order they happened. The list rather than a counter because the
            #: durable record needs the frames and the messages themselves, and
            #: because "how long is it" and "what were they" must not be two
            #: variables that can disagree.
            #:
            #: Emptied by any successful alignment. Deliberately not
            #: ``failures["alignment"]``, which is cumulative, rises on a scan
            #: that is working fine and must never decide this.
            streak: list[AlignmentFailure] = []
            #: Whether this capture has lost tracking. Terminal once set: there
            #: is no path back, on purpose, because recovering from a loss means
            #: relating the frames after it to the ones before it and nothing
            #: here can do that. Owned by the stream thread alone, like ``mode``.
            tracking_lost = False
            #: The piece frames are written into and tracked in NOW (since
            #: 2026-09-30): 1 is the capture root, and a Resume and a tracking
            #: loss each start the next one at once (``start_piece``).
            piece_number = 1
            #: The current piece's frames as its own tracker accepted them, in
            #: its own coordinates, with their global indices.
            piece_clouds: list[tuple[tuple[float, float, float], ...]] = []
            piece_poses: list[Rigid] = []
            piece_frames: list[int] = []
            #: Carries the current piece's coordinates into the live model's -
            #: the identity for the root piece, ``None`` for a piece no live
            #: search has joined yet.
            piece_bridge: Rigid | None = Rigid.identity()
            #: Frames written into the current piece, the last one, and the last
            #: one its tracker placed (``-1`` for none: a loss records it).
            piece_written = 0
            piece_last_written: int | None = None
            piece_last_aligned = -1
            #: The global index of each frame of the live model, beside
            #: ``clouds`` and ``poses``: what a live join is recorded against.
            model_frames: list[int] = []
            #: Pieces after the first that a live search joined.
            pieces_joined_live = 0
            #: When the current piece's live search began.
            search_started = 0.0
            #: Searches made for the current piece.
            searches_made = 0
            #: Accepted searches a later one did not confirm, for the current
            #: piece.
            unconfirmed = 0
            #: Every selected frame this capture has been handed, whatever it
            #: then did with it.
            selected_frames = 0
            #: Frames tracked since the last search started. A search is only
            #: worth making once new evidence has arrived.
            fresh_frames = 0
            #: The clock before which no further search may start.
            next_search_at = 0.0
            #: What the in-flight search was asked about.
            search_ticket: _SearchTicket | None = None
            #: An accepted answer waiting for a later search to confirm it.
            candidate: _Acceptance | None = None
            #: The newest frame the last search started was over: a search
            #: shifted back to share frames with ``candidate`` must still hold a
            #: frame newer than this, so none repeats another's evidence.
            last_searched: int | None = None
            #: The latest reason the piece has not been placed live, in the
            #: operator's words, for the status line.
            search_reason = ""
            #: The refusal to raise once the device has been let go, when the
            #: loss could not be made durable or the next piece could not be
            #: published. Either one is a capture whose disk does not say what
            #: happened, which is the exact silent state all of this exists to
            #: prevent, so it fails the capture instead of ending it quietly.
            loss_failure: BaseException | None = None
            #: Selected frames that arrived after the loss and were dropped.
            #: The 2026-08-28 capture wrote 120-odd of these; counting them is
            #: how a later reader sees that this run did not.
            dropped_after_loss = 0
            #: ``"running"`` or ``"paused"``. Owned by this
            #: thread alone; the operator's REQUEST lives in ``control`` and is
            #: read here, which is what keeps the state and the request from
            #: ever being the same variable.
            mode = "running"
            #: The pause epoch this capture has answered. A pause and a resume
            #: that both land between two frames leave the state unchanged and
            #: the epoch advanced, and the epoch is what makes that still count.
            handled_epoch = 0
            #: Where frames are written NOW: the capture root for the first
            #: piece, and each later piece's own directory once it starts.
            #: Global frame indices carry on regardless.
            current_dir = target
            #: Global index of the last frame that both reached disk and
            #: aligned. A pause takes effect immediately after one of those,
            #: so a piece always ends on a frame its tracker placed.
            last_aligned = -1
            #: Frames a wanted pause has waited for a boundary to arrive.
            waiting_to_pause = 0
            #: The window of the current piece's newest tracked frames its live
            #: search is made over (since 2026-09-30; raw bytes are not kept -
            #: every frame is already on disk).
            tentative = TentativeSegment.empty()
            #: The threads the global search runs on, made on first use so an
            #: ordinary capture that is never paused never starts one.
            searcher: Executor | None = None
            #: Why the placement search cannot use local features on this
            #: capture's backend, or ``None`` when it can (since 2026-09-28; see
            #: :mod:`scanner3d.feature_search`). Decided once: a capture's
            #: backend does not change while it runs.
            feature_unavailable = unavailable_reason(backend)
            #: The accepted model as the feature search reads it - voxel grid,
            #: descriptors and what its cameras saw through - with the model it
            #: was built from, keyed by how many frames had been accepted and
            #: the last pose. Built on a search thread by the first search
            #: that needs it and reused while the model is unchanged, which it
            #: is while a piece is unjoined: its frames are not in the model
            #: until a join is recorded. Shared by every search thread, which
            #: is why it is a locked :class:`_FeatureModelCache`.
            feature_model = _FeatureModelCache()
            #: The search currently running, or ``None``. A search in flight is
            #: the only thing that stops another starting; it is over a
            #: snapshot of the piece's frames, so the answer always describes
            #: the frames it was asked about.
            searching: Future[Relocalization] | None = None
            #: Searches abandoned mid-flight, for the log. An answer for a
            #: segment the operator has already thrown away reaches nobody:
            #: ``searching`` is cleared, so nothing ever asks the future for its
            #: result, and the frames it was about no longer exist.
            abandoned = 0
            #: Every task handed to ``searcher`` that had not finished when the
            #: last one was submitted, with what it is, so that the closing log
            #: line can say what the shutdown cancelled and what it left running.
            submitted: list[tuple[str, Future[Any]]] = []

            def submit_to_searcher[T](
                label: str, task: Callable[..., T], *args: object
            ) -> Future[T]:
                """Hand ``task`` to the search threads, making them on first use."""
                nonlocal searcher
                if searcher is None:
                    searcher = _relocalization_executor()
                future = searcher.submit(task, *args)
                submitted[:] = [(name, other) for name, other in submitted if not other.done()]
                submitted.append((label, future))
                return future

            def note_failure(stage: str, exc: BaseException | str) -> None:
                """Say why a live-preview stage failed, without flooding the log.

                These failures were previously swallowed whole. That is defensible
                for the CAPTURE - a frame that will not align is already safely on
                disk and Reconstruct will do the job properly later - but it left
                a stalled-looking model view with no recorded reason anywhere,
                which is precisely the state the owner had to guess about.

                Takes a plain reason as well as an exception: a frame that
                deprojects to nothing raises nothing, and it is still a live
                stage that did not produce what it exists to produce.
                """
                failures[stage] += 1
                count = failures[stage]
                if count <= FAILURES_REPORTED:
                    LOG.warning(
                        "live %s failed on frame %d (%d so far): %s", stage, kept, count, exc
                    )
                elif count % FAILURE_SUMMARY_EVERY == 0:
                    LOG.info("live %s has now failed %d times; latest: %s", stage, count, exc)

            def publish_alignment_status(
                decision: TrackDecision, frame_index: int, *, after_dropout: bool
            ) -> None:
                """Publish only the current tracking answer, never its evidence wall."""
                origin = decision.origin
                detail = decision.message()
                if origin == RECOVERY_ORIGIN:
                    status = ScanStatus(
                        source=SCAN_STATUS_TRACKING_SOURCE,
                        title="TRACKING RECOVERED",
                        summary=f"Frame {frame_index} was recovered from the existing model.",
                        action="Slow down and keep previously scanned detail in view.",
                        severity="warning",
                        priority=55,
                        detail=detail,
                    )
                elif decision.rescue or decision.dissenting:
                    status = ScanStatus(
                        source=SCAN_STATUS_TRACKING_SOURCE,
                        title="TRACKING WEAK",
                        summary=f"Frame {frame_index} aligned, but the available views disagreed.",
                        action="Slow down and turn back toward surface already scanned.",
                        severity="warning",
                        priority=50,
                        detail=detail,
                    )
                elif after_dropout:
                    status = ScanStatus(
                        source=SCAN_STATUS_TRACKING_SOURCE,
                        title="TRACKING RESTORED",
                        summary=f"Frame {frame_index} aligned; the scan is connected again.",
                        action="Continue slowly with overlap to the previous view.",
                        severity="ok",
                        priority=35,
                        detail=detail,
                    )
                else:
                    status = ScanStatus(
                        source=SCAN_STATUS_TRACKING_SOURCE,
                        title="SCANNING — TRACKING OK",
                        summary=f"Frame {frame_index} aligned • {kept} frames saved.",
                        action="Keep rotating steadily.",
                        severity="ok",
                        priority=20,
                        detail=detail,
                    )
                worker.scan_status.emit(status)

            def say_placement(decision: object) -> None:
                """Tell the operator, once, when the scan stops resting on the
                previous frame alone. NEVER raises.

                The distinction matters to the person holding the scanner and it
                is invisible without this. "Still tracking" while every pose
                comes from the accepted model means the individual views have
                gone weak - a flat panel, a fast sweep - and the scan is being
                held up by geometry captured minutes ago. That is not a failure,
                but it is the last warning before a refusal, and an operator who
                is told it can slow down or move back into the overlap.

                Said once per kind per capture. At ten frames a second, a line
                per frame is not a status.
                """
                nonlocal said_model_placement, said_rescue, said_coarse_recovery
                nonlocal said_motion_prior
                origin = getattr(decision, "origin", None)
                # FIRST, and it does not return: this is a statement about how
                # the frame was reached rather than about which reference placed
                # it, so it can be true at the same time as any of the three
                # below. Each of the four is said once in a whole capture, so
                # two lines on one frame is two facts, not a repeat.
                #
                # It is also the most ACTIONABLE of them. The others say the
                # scan is leaning on older geometry; this one says the scanner
                # moved far enough between two frames that the previous one
                # could no longer place this one from a standing start, and the
                # operator can do something about that in the next second.
                if not said_motion_prior and any(
                    getattr(candidate, "accepted", False)
                    and getattr(candidate, "seed", None) == PRIOR_SEED
                    for candidate in getattr(decision, "candidates", ())
                ):
                    said_motion_prior = True
                    message = (
                        "That frame took a second attempt: the previous frame could not place "
                        "it from a standing start, and only did once the solve was started from "
                        "how the scanner was already moving. The scan is still tracking, but "
                        "you are moving far enough between frames that alignment is no longer "
                        "finding the object where it starts looking. Slow down."
                    )
                    LOG.info(
                        "a frame was placed by the adjacent retry seeded from the motion prior"
                    )
                    worker.progress.emit("\n" + message)
                    say(mode, message)
                if origin == RECOVERY_ORIGIN:
                    # Said BEFORE the rescue and model lines, and it is a
                    # different event from either: the ordinary references did
                    # not agree with each other, and this frame is only here
                    # because a coarse search found a placement that two
                    # reference sets sharing no accepted frame both confirmed.
                    # Telling the operator "poses are coming from the accepted
                    # model" for that would describe a scan that is going well.
                    if said_coarse_recovery:
                        return
                    said_coarse_recovery = True
                    message = (
                        "The references disagreed about where that frame went, and a bounded "
                        "coarse search recovered it - two independent parts of the model agreed "
                        "on the placement. The scan is still connected, but this is the last "
                        "warning before a refusal: slow down, and move back over surface you "
                        "have already scanned."
                    )
                    LOG.info("tracking held by a bounded coarse recovery")
                    worker.progress.emit("\n" + message)
                    say(mode, message)
                    return
                if getattr(decision, "rescue", False) and not said_rescue:
                    said_rescue = True
                    message = (
                        "The previous frame could not place this one on its own; the accepted "
                        "model did, against several earlier viewpoints. The scan is still "
                        "tracking, but individual views have gone weak - move more slowly, and "
                        "keep surface you have already scanned in view."
                    )
                    LOG.info("tracking held by a model-only rescue")
                    worker.progress.emit("\n" + message)
                    say(mode, message)
                    return
                if origin == MODEL_ORIGIN and not said_model_placement:
                    said_model_placement = True
                    LOG.info("tracking is being carried by the accepted model reference")
                    worker.progress.emit(
                        "\nPoses are now coming from the accepted model rather than from the "
                        "previous frame alone. That is the tracker doing its job on weaker "
                        "views; the scan is still connected."
                    )

            def note_cadence(travel: float | None) -> None:
                """Offer one measurement to the frame spacing. NEVER raises.

                ``travel`` is an accepted frame's measured surface travel, or
                ``None`` for a frame that could not be placed at all. Both are
                inputs; see :mod:`scanner3d.cadence` for why the second one is.

                Does nothing at all when the operator did not ask for the
                spacing to be held, which is the default - so an ordinary
                capture runs the code path it always did and hands the stream
                the same fixed number.

                Never raises for the same reason its callers do not: this runs
                inside the stream's own loop, between the driver handing a
                buffer over and getting it back.
                """
                if cadence is None:
                    return
                try:
                    change = cadence.placed(travel) if travel is not None else cadence.refused()
                except Exception as exc:
                    # A controller that cannot decide leaves the spacing where
                    # it is, which is a working capture at the operator's own
                    # setting. It must never be the thing that ends one.
                    LOG.warning("the cadence controller refused a measurement: %s", exc)
                    return
                if not change.changed:
                    return
                cadence_changes.append(change)
                LOG.info(
                    "frame spacing %d -> %d (%s)", change.previous, change.current, change.reason
                )

            def note_tracking_failure(frame_index: int, kind: str, message: str) -> None:
                """Extend the consecutive-failure streak, and act if it is long
                enough. NEVER raises.

                One failure is a bad frame and two is a bad moment; see
                :data:`~scanner3d.capture_sequence.TRACKING_LOSS_STREAK` for why
                the third in a row is not.

                Every way a selected frame can fail to be placed comes through
                here, not only a failed alignment: a frame that deprojects to
                nothing, and a deprojection that raises, leave the model exactly
                as stationary as a singular ICP solve does, and a mechanism that
                counted only the last of the three would let the same frozen
                model run forever on either of the other two.

                A frame index that does not follow the previous one RESTARTS the
                streak. Ordinarily it cannot happen - every selected frame is
                either accepted or recorded here - but a frame skipped for any
                other reason (a Stop landing mid-frame) breaks the run, and a
                streak is a run. It is also what keeps the published record's
                own shape true: the reader requires one consecutive run of
                failures, so a streak that had a hole in it could not be
                published at all.

                Nothing is recorded once the capture is cancelling. A Stop is
                not a tracking failure, and a frame dropped because the operator
                ended the run must never be a third of a loss.
                """
                if worker.cancelled:
                    return
                # BEFORE the streak, and after the cancel guard. Every way a
                # selected frame can fail to be placed already funnels through
                # here, which is exactly what the cadence wants: a refusal is
                # the one speed signal that arrives before the travel
                # measurement that would have explained it, because a frame that
                # was not placed has no travel. A Stop is not one, which the
                # guard above has already settled.
                journal.event(
                    "tracking_failure",
                    frame_index=frame_index,
                    failure_type=kind,
                    message=message,
                )
                note_cadence(None)
                if streak and frame_index != streak[-1].frame_index + 1:
                    streak.clear()
                streak.append(
                    AlignmentFailure(frame_index=frame_index, failure_type=kind, message=message)
                )
                failed = len(streak)
                safe_through = (
                    f"frame {last_aligned}" if last_aligned >= 0 else "no aligned frame yet"
                )
                worker.scan_status.emit(
                    ScanStatus(
                        source=SCAN_STATUS_TRACKING_SOURCE,
                        title=(
                            "TRACKING LOST"
                            if failed >= TRACKING_LOSS_STREAK
                            else f"TRACKING WARNING — {failed} OF {TRACKING_LOSS_STREAK}"
                        ),
                        summary=(
                            f"Frame {frame_index} did not align; the scan is safe through "
                            f"{safe_through}."
                        ),
                        action="Stop moving and turn back toward the last good view.",
                        severity="error" if failed >= TRACKING_LOSS_STREAK else "warning",
                        priority=90 if failed >= TRACKING_LOSS_STREAK else 60 + failed,
                        detail=message,
                    )
                )
                if len(streak) >= TRACKING_LOSS_STREAK:
                    enter_tracking_lost()

            def note_alignment_failure(frame_index: int, exc: BaseException) -> None:
                """One live alignment that raised, as a tracking failure. NEVER raises."""
                note_tracking_failure(frame_index, type(exc).__name__, str(exc))

            def enter_tracking_lost() -> None:
                """Stop the scan pretending it knows where the object is. NEVER raises.

                Since 2026-09-30 the loss ends the PIECE, not the scan: once it is
                on disk, the next piece starts at once (:func:`start_piece`).

                Three steps, and the ORDER is the whole of this function:

                1. The containment flag is set FIRST, before the record is even
                   attempted. From this line on no frame is written, no count
                   moves, no pose is placed and no model is refreshed, whatever
                   the disk does next. This runs on the stream thread, which is
                   the only thread that reads it, so setting it is the whole of
                   "atomically".
                2. The record is published.
                3. ONLY THEN is the formal ``tracking_lost`` state reported.

                Containment and the reported loss are deliberately two things.
                Stopping is always safe and always right, so it happens first
                and unconditionally. But "this capture lost tracking" is a claim
                about what is ON DISK - it sends the operator to a file and it
                tells every later reader the folder explains itself - and that
                claim may not be made before the file it refers to exists. So a
                publication that fails reports :data:`TRACKING_LOSS_UNRECORDED_STATE`
                instead, which says the opposite in as many words.

                A publication that fails does NOT leave the capture running
                either. An unmarked capture that has silently stopped tracking
                is the 2026-08-28 failure exactly, and it is strictly worse than
                a capture that ends with an error on screen - so the capture is
                stopped and ``loss_failure`` fails it once the device is let go.
                """
                nonlocal tracking_lost, loss_failure
                tracking_lost = True
                frames_failed = ", ".join(str(item.frame_index) for item in streak)
                frozen = (
                    f"frame {piece_last_aligned}"
                    if piece_last_aligned >= 0
                    else f"nothing at all - no frame of piece {piece_number} ever aligned"
                )
                try:
                    # Into the run that actually lost tracking, which is the
                    # capture root until a boundary has been accepted and that
                    # boundary's own directory afterwards. A record always
                    # written at the root would be overwritten - and therefore
                    # refused - by a second loss in a long capture, and would
                    # describe frames that are not in the directory it sits in.
                    record = publish_tracking_loss(
                        current_dir,
                        last_aligned_frame_index=piece_last_aligned,
                        failures=streak,
                    )
                except Exception as exc:
                    loss_failure = exc
                    LOG.error(
                        "tracking lost after %d saved frames (failed frames %s) AND the loss "
                        "record could not be written: %s",
                        kept,
                        frames_failed,
                        exc,
                    )
                    detail = (
                        f"TRACKING LOST after {kept} frames, and the record of it could NOT be "
                        f"written: {exc}. There is NO {TRACKING_LOSS_RECORD_NAME} in this "
                        "folder and nothing on disk says where these frames stop being one "
                        "scan. Nothing more is being written. This capture is stopping now and "
                        "will report that failure; the frames already on disk are untouched."
                    )
                    worker.progress.emit("\n" + detail)
                    # The state that says no record exists: a banner that sent
                    # the operator to a file that is not there would be false.
                    say(TRACKING_LOSS_UNRECORDED_STATE, detail)
                    # The capture cannot be left running: every frame it went on
                    # to write would be an unmarked frame in a sequence nothing
                    # records as broken.
                    worker.cancel()
                    return
                LOG.error(
                    "tracking lost after %d saved frames: %d consecutive live alignment "
                    "failures on frames %s; piece %d frozen at %s; recorded in %s",
                    kept,
                    len(streak),
                    frames_failed,
                    piece_number,
                    frozen,
                    record,
                )
                # Since 2026-09-30 a loss never ends the scan and never waits:
                # the piece that lost tracking ends at its last aligned frame,
                # the failed frames stay on disk as the evidence and out of
                # every piece, and the NEXT piece starts at once, from the next
                # frame, tracked on its own. Reconstruct joins it by evidence,
                # or leaves it out; a live search may join it sooner.
                detail = (
                    f"TRACKING LOST after {kept} frames: live alignment failed {len(streak)} "
                    f"times in a row, on frames {frames_failed}, and {record.name} records it. "
                    f"Every frame written before the loss is safe on disk. The scan does not stop: "
                    f"piece {piece_number + 1} starts now, from the next frame, tracked on its own "
                    "- keep scanning. It will be joined to the rest when you reconstruct (sooner "
                    "if the scanner recognises the overlap); the frames written as tracking was "
                    "lost are kept as evidence and are not part of any piece."
                )
                worker.progress.emit("\n" + detail)
                if start_piece("tracking_loss", loss_dir=record.parent, detail=detail):
                    tracking_lost = False

            def model_for_search(
                model_clouds: tuple[tuple[tuple[float, float, float], ...], ...],
                model_poses: tuple[Rigid, ...],
            ) -> FeatureCloud | None:
                """The model's feature cloud, built once per model. NEVER raises.

                ``None`` - and the search ranks the principal frames alone,
                saying why - when the backend cannot run the feature search or
                the cloud could not be built from these frames. Runs on the
                search threads, of which there can be several: a second caller
                for the same model waits for the first's build and reads it
                (:class:`_FeatureModelCache`), instead of building its own.
                """
                if feature_unavailable is not None:
                    return None
                key = (len(model_clouds), model_poses[-1] if model_poses else None)

                def build() -> FeatureCloud | None:
                    try:
                        return view_cloud(model_clouds, model_poses, with_free_space=True)
                    except Exception as exc:
                        LOG.warning(
                            "the feature search's model could not be built (%s: %s); ranking "
                            "principal frames only",
                            type(exc).__name__,
                            exc,
                        )
                        return None

                return feature_model.get(key, build)

            def warm_model() -> None:
                """Build the model's feature cloud before a search asks for it. NEVER raises.

                Since 2026-09-29, as a piece's live search begins: on a search
                thread, ahead of any search, from the joined model as
                it stands - which is the model every search for this piece
                reads, since nothing joins it while the piece is unjoined (the
                piece's frames go to the piece). It takes about 0.4 s on this
                host with a hundred frames accepted, and the first search
                cannot start before three of the piece's frames are tracked,
                about 0.7 s in; so the first search finds it built instead of
                building it. The same cloud either way. If the first search
                does ask first, it waits on ``feature_lock`` for this build
                rather than starting a second.
                """
                if feature_unavailable is not None or not clouds:
                    return
                try:
                    submit_to_searcher(WARMUP_TASK, model_for_search, tuple(clouds), tuple(poses))
                except Exception as exc:
                    note_failure("relocalization", exc)

            def begin_search() -> None:
                """Start the live search of a new piece from nothing. NEVER raises.

                No search in flight, no acceptance waiting, the counters a join
                record carries reset, and the next search due as soon as three
                of the piece's frames are tracked.
                """
                nonlocal search_started, searches_made, unconfirmed, fresh_frames
                nonlocal next_search_at, candidate, search_reason, last_searched
                abandon_search()
                search_started = _recovery_clock()
                searches_made = unconfirmed = fresh_frames = 0
                next_search_at = 0.0
                candidate = None
                last_searched = None
                search_reason = ""
                tentative.clear(now=search_started)
                if piece_searchable():
                    warm_model()

            def on_delivery(buf: bytes, _record: FrameRecord) -> None:
                """Show the depth camera at the rate it delivers. NEVER raises.

                Every complete delivery, including the ones decimation does not
                keep. The picture is a one-slot emission that costs the producer
                a lock and a pointer swap, while a keep costs a half-megabyte
                write, a deprojection and an alignment - so tying the first to
                the second bought nothing and cost the operator two thirds of
                the depth view's motion at the default decimation of 3.

                A capture that is stopping still shows what it is being handed:
                this is the frame the scanner delivered a moment ago, drawing it
                is free, and a view that goes dark before the stream does is a
                Stop that looks like a crash.
                """
                worker.preview.emit(buf)
                journal.delivery(
                    buf,
                    _record,
                    # A delivery the exposure session will not let be kept is
                    # named as such, so the journal never files a settle
                    # discard as an ordinary running frame.
                    "exposure_settle"
                    if session is not None and not session.may_keep(_record)
                    else "lost"
                    if tracking_lost
                    else mode,
                )

            def say(state: str, detail: str, *, paused: bool = False) -> None:
                """Publish where the pause has got to, in one place. NEVER raises."""
                worker.pause_state.emit(PauseState(state=state, detail=detail, paused=paused))

            def enter_paused() -> None:
                """Stop committing frames. Previews keep running; nothing is kept."""
                nonlocal mode, waiting_to_pause, candidate
                mode = "paused"
                waiting_to_pause = 0
                # A search still running for the segment being thrown away is
                # abandoned rather than waited for: its answer is about frames
                # that no longer exist, and the operator is holding the object.
                # An acceptance waiting to be confirmed goes with its frames.
                abandon_search()
                candidate = None
                tentative.clear()
                detail = (
                    f"PAUSED after {kept} frames. No scan frames are being written or added to the "
                    f"model. Reposition the object, then press {RESUME_TITLE}: scanning carries "
                    f"on at once as piece {piece_number + 1}, and the pieces are joined when you "
                    "reconstruct - sooner, if the scanner recognises surface it has already seen."
                )
                LOG.info("capture paused at %d saved frames, %d aligned", kept, len(clouds))
                worker.progress.emit(f"\nPaused. Reposition, then press {RESUME_TITLE}.")
                say("paused", detail, paused=True)

            def refuse_pause(epoch: int, why: str) -> None:
                """Answer a pause that cannot be honoured, and put the button back up."""
                nonlocal mode, handled_epoch, waiting_to_pause, candidate
                mode = "running"
                waiting_to_pause = 0
                handled_epoch = epoch
                abandon_search()
                candidate = None
                control.resume()
                LOG.info("pause refused: %s", why)
                worker.progress.emit(f"\nPause not taken: {why}")
                say("running", f"Pause not taken: {why}", paused=False)

            def piece_banner(number: int) -> str:
                """The one line an operator needs while a piece is not joined yet."""
                return (
                    f"Piece {number} — keep scanning; it will be joined to the rest when you "
                    "reconstruct (sooner if the scanner recognises the overlap)."
                )

            def piece_searchable() -> bool:
                """Whether a live search can try to join the current piece now."""
                return (
                    piece_bridge is None
                    and len(clouds) >= MIN_PAUSE_REFERENCE_CLOUDS
                    and not worker.cancelled
                )

            def end_piece() -> None:
                """Record how the current piece ended, and whether it can join. NEVER raises.

                Written once, when the next piece starts or the capture ends,
                and only for a capture in pieces - a capture that was never
                paused and never lost tracking is byte for byte what it was.
                """
                try:
                    record_piece_end(
                        current_dir,
                        number=piece_number,
                        frames_written=piece_written,
                        frames_tracked=len(piece_clouds),
                        last_frame_index=piece_last_written,
                    )
                except Exception as exc:
                    note_failure("relocalization", exc)
                    LOG.warning("the end of piece %d could not be recorded: %s", piece_number, exc)
                    return
                if len(piece_clouds) < MIN_PIECE_FRAMES:
                    worker.progress.emit(
                        f"\nPiece {piece_number} ended with {len(piece_clouds)} tracked frame(s), "
                        f"under the {MIN_PIECE_FRAMES} a piece is joined from; it is recorded as "
                        "too short to join, and Reconstruct will leave it out."
                    )

            def start_piece(
                started_by: str,
                *,
                epoch: int | None = None,
                loss_dir: Path | None = None,
                detail: str = "",
            ) -> bool:
                """Start the next piece AT ONCE: a directory, a fresh tracker. NEVER raises.

                Since 2026-09-30, for a Resume and for a tracking loss alike.
                The piece's directory is published - with a record saying it
                is NOT joined and carries no transform - before any frame of
                it is written, every frame after it is written into it as it
                arrives, and a fresh tracker anchored on its first frame places
                them. Nothing is held and nothing waits on a search: a live
                search tries to join the piece in the background
                (:func:`take_answer`), and Reconstruct joins it by evidence
                whether or not that ever happens.

                A piece that cannot be published stops the capture: a frame
                written without one would sit in the last piece's directory as
                though it continued it, which is the one thing a piece exists
                to prevent.
                """
                nonlocal piece_number, current_dir, tracker, piece_clouds, piece_poses
                nonlocal piece_frames, piece_bridge, piece_written, piece_last_aligned
                nonlocal piece_last_written, mode, handled_epoch, loss_failure, waiting_to_pause
                nonlocal refreshed_at
                end_piece()
                try:
                    publication = publish_piece(
                        target,
                        number=piece_number + 1,
                        start_index=kept,
                        started_by=started_by,
                        loss_dir=loss_dir,
                    )
                except Exception as exc:
                    loss_failure = exc
                    note_failure("relocalization", exc)
                    LOG.error("piece %d could NOT be started: %s", piece_number + 1, exc)
                    text = (
                        f"A new piece could NOT be started: {exc}. A frame written now would sit "
                        f"in piece {piece_number} as though it continued it, so nothing more is "
                        "being written and this capture is stopping; every frame already on disk "
                        "is safe."
                    )
                    worker.progress.emit("\n" + text)
                    say(
                        TRACKING_LOSS_UNRECORDED_STATE
                        if started_by == "tracking_loss"
                        else "running",
                        text,
                    )
                    worker.cancel()
                    return False
                piece_number = publication.number
                current_dir = publication.directory
                tracker = IncrementalTracker(backend=backend)
                piece_clouds = []
                piece_poses = []
                piece_frames = []
                piece_bridge = None
                piece_written = 0
                piece_last_aligned = -1
                piece_last_written = None
                streak.clear()
                waiting_to_pause = 0
                mode = "running"
                if epoch is not None:
                    handled_epoch = epoch
                begin_search()
                # The model panel shows this piece from its first picture, and
                # never a picture of the piece that just ended: one still being
                # built in the background is discarded unseen.
                refreshed_at = 0
                if model_builder is not None:
                    try:
                        model_builder.discard()
                    except Exception as exc:
                        note_failure("model", exc)
                journal.event(
                    "piece_started",
                    piece=piece_number,
                    directory=str(current_dir.relative_to(target)),
                    started_by=started_by,
                    first_frame_index=kept,
                )
                banner = piece_banner(piece_number)
                searchable = piece_searchable()
                LOG.info(
                    "piece %d started by %s at frame %d in %s; %s",
                    piece_number,
                    started_by,
                    kept,
                    current_dir.name,
                    "a live search will try to join it"
                    if searchable
                    else "too little is joined yet for a live search; Reconstruct will join it",
                )
                worker.progress.emit(f"\n{banner}")
                worker.scan_status.emit(
                    ScanStatus(
                        source=SCAN_STATUS_PIECE_SOURCE,
                        title=f"PIECE {piece_number} — NOT JOINED YET",
                        summary=banner,
                        action="Keep scanning.",
                        severity="info",
                        priority=40,
                        detail=detail or banner,
                    )
                )
                say("running", detail or banner)
                return True

            def report_searching(note: str = "") -> None:
                """Say where the current piece's live search has got to. NEVER raises."""
                if piece_bridge is not None or worker.cancelled:
                    return
                confirming = candidate is not None
                banner = piece_banner(piece_number)
                parts = [banner]
                if confirming:
                    parts.append(
                        f"{FOUND_CONFIRMING_SUMMARY}: the next search has to put the same "
                        "frames in the same place before the piece is joined live."
                    )
                parts.append(
                    f"{len(piece_clouds)} frame(s) of this piece tracked; {searches_made} live "
                    "search(es) so far."
                )
                if note or search_reason:
                    parts.append(note or f"Last search: {search_reason}")
                worker.scan_status.emit(
                    ScanStatus(
                        source=SCAN_STATUS_PIECE_SOURCE,
                        title=f"PIECE {piece_number} — NOT JOINED YET",
                        summary=FOUND_CONFIRMING_SUMMARY if confirming else banner,
                        action="Hold still a moment." if confirming else "Keep scanning.",
                        severity="info",
                        priority=40,
                        detail=" ".join(parts),
                    )
                )
                say("running", " ".join(parts))

            def accept_piece_join(
                result: Relocalization,
                confirmation: dict[str, object],
                segment: TentativeSegment | None,
            ) -> bool:
                """Record where the live search placed this piece; join it live. NEVER raises.

                ``segment`` is the confirming search's snapshot of the piece's
                frames, its poses anchored on its first. The placement carries
                the piece's own coordinates into the model's; it is recorded
                once, in the piece's ``join.json``, against the newest frame of
                the model - and only once it is on disk do the piece's frames
                join the live model. A join that cannot be recorded joins
                nothing: the piece stays unjoined, and Reconstruct joins it.
                """
                nonlocal piece_bridge, pieces_joined_live, refreshed_at, candidate
                bridge = result.bridge
                if (
                    bridge is None
                    or segment is None
                    or not segment.delivery_indices
                    or not piece_frames
                    or not model_frames
                ):
                    return False
                try:
                    first = piece_frames.index(cast(int, segment.delivery_indices[0]))
                except ValueError:
                    return False
                placement = bridge.compose(piece_poses[first].inverse())
                reference = model_frames[-1]
                transform = poses[-1].inverse().compose(placement).compose(piece_poses[0])
                evidence = dict(result.as_dict())
                evidence["confirmation"] = confirmation
                evidence["piece_search"] = {
                    **piece_search_policy(),
                    "searches": searches_made,
                    "unconfirmed_acceptances": unconfirmed,
                    "seconds_since_piece_started": round(
                        max(0.0, _recovery_clock() - search_started), 3
                    ),
                    "frames_tracked": len(piece_clouds),
                    "searched_frames": list(segment.delivery_indices),
                }
                try:
                    path = record_piece_join(
                        current_dir,
                        number=piece_number,
                        anchor_index=piece_frames[0],
                        reference_index=reference,
                        transform=transform,
                        evidence=evidence,
                        limitations=result.limitations,
                    )
                except Exception as exc:
                    note_failure("relocalization", exc)
                    LOG.warning(
                        "piece %d was placed live and the join could NOT be recorded (%s); it "
                        "stays unjoined and Reconstruct will join it",
                        piece_number,
                        exc,
                    )
                    return False
                for frame, cloud, pose in zip(piece_frames, piece_clouds, piece_poses, strict=True):
                    clouds.append(cloud)
                    poses.append(placement.compose(pose))
                    model_frames.append(frame)
                piece_bridge = placement
                pieces_joined_live += 1
                abandon_search()
                candidate = None
                tentative.clear()
                summary = evidence_summary(result)
                journal.event(
                    "piece_joined",
                    piece=piece_number,
                    record=str(path.relative_to(target)),
                    summary=summary,
                )
                LOG.info(
                    "relocalization accepted: piece %d joined live: %s; recorded in %s",
                    piece_number,
                    summary,
                    path,
                )
                text = (
                    f"Piece {piece_number} was recognised and joined to the scan - {summary}, "
                    f"confirmed by the search before it ({_confirmation_words(confirmation)}). "
                    "Reconstruct re-checks this join before it uses it."
                )
                worker.progress.emit("\n" + text)
                worker.scan_status.emit(
                    ScanStatus(
                        source=SCAN_STATUS_PIECE_SOURCE,
                        title=f"PIECE {piece_number} — JOINED",
                        summary=f"Piece {piece_number} was recognised and joined to the scan.",
                        action="Keep scanning.",
                        severity="ok",
                        priority=25,
                        detail=text,
                    )
                )
                say("running", text)
                refreshed_at = 0
                refresh_model(force=True)
                return True

            def publish_model(snapshot: ModelSnapshot, elapsed: float, *, blocking: bool) -> None:
                nonlocal refreshed_at, next_refresh_at
                refreshed_at = snapshot.aligned
                next_refresh_at = (
                    time.monotonic() + elapsed * (1.0 / LIVE_MODEL_DUTY - 1.0)
                    if blocking and elapsed > LIVE_MODEL_REFRESH_FLOOR
                    else 0.0
                )
                LOG.info(
                    "live model produced: %d points from %d of %d aligned frames "
                    "in %.3fs, at %d saved; points only (live mesh disabled); "
                    "placed by %s over %d keyframes; blocking=%s",
                    len(snapshot.points),
                    snapshot.sampled,
                    snapshot.aligned,
                    elapsed,
                    snapshot.saved,
                    ", ".join(f"{count} {origin}" for origin, count in sorted(placements.items()))
                    or "nothing yet",
                    len(tracker.keyframes),
                    blocking,
                )
                worker.coverage.emit(snapshot)

            def refresh_model(*, force: bool = False) -> None:
                """Publish only completed snapshots; independent display jobs never hold capture."""
                nonlocal model_builder
                # The current piece and every piece joined to it (since
                # 2026-09-30): a piece nothing has placed is shown on its own,
                # because no transform relates it to the rest yet.
                shown_clouds, shown_poses = (
                    (clouds, poses) if piece_bridge is not None else (piece_clouds, piece_poses)
                )
                aligned = len(shown_clouds)
                if aligned < MIN_COVERAGE_CLOUDS or worker.cancelled:
                    return
                if model_builder is not None:
                    try:
                        if force:
                            model_builder.discard()
                        else:
                            ready = model_builder.poll()
                            if ready is not None:
                                publish_model(*ready, blocking=False)
                    except Exception as exc:
                        model_builder.close()
                        model_builder = None
                        note_failure("model", exc)
                        worker.progress.emit(
                            "\nCoverage helper failed; synchronous display fallback."
                        )
                due = force or refreshed_at == 0 or aligned - refreshed_at >= COVERAGE_EVERY
                if not due:
                    return
                started = time.monotonic()
                if not force and started < next_refresh_at:
                    return
                # The first picture is tiny and immediate. Forced pause/recovery
                # boundaries remain synchronous and discard every older request.
                if model_builder is not None and refreshed_at and not force:
                    try:
                        model_builder.request(
                            shown_clouds, shown_poses, saved=kept, aligned=aligned
                        )
                        return
                    except Exception as exc:
                        model_builder.close()
                        model_builder = None
                        note_failure("model", exc)
                        worker.progress.emit(
                            "\nCoverage helper failed; synchronous display fallback."
                        )
                try:
                    snapshot = _live_snapshot(
                        shown_clouds,
                        shown_poses,
                        saved=kept,
                        aligned=aligned,
                        reframe=refreshed_at == 0,
                    )
                except Exception as exc:
                    note_failure("model", exc)
                    return
                publish_model(snapshot, time.monotonic() - started, blocking=True)

            def abandon_search() -> None:
                """Stop caring about a search still running. NEVER blocks.

                Cancelling only takes effect if the worker has not picked the
                task up yet, and that is fine: the snapshots it was handed are
                tuples nobody else will touch, so a search nobody is waiting for
                finishes harmlessly into a result that is dropped. Waiting for
                it is what must not happen - the operator has just pressed
                something, and this runs on the stream thread.
                """
                nonlocal searching, abandoned, search_ticket
                if searching is not None:
                    # Cancelling only works if the worker has not started it.
                    # Either way this stops caring: ``abandoned`` is what makes
                    # an answer that arrives anyway reach nobody.
                    searching.cancel()
                    abandoned += 1
                searching = None
                search_ticket = None

            def start_search() -> None:
                """Ask, off this thread, where the current piece belongs. NEVER raises."""
                nonlocal searching, search_ticket, last_searched
                # Snapshots, taken here on the stream thread, of everything the
                # search reads. The joined model is not mutated while the piece
                # is unjoined - its frames go to the piece - but a search
                # reading lists another thread OWNS is a race waiting for the
                # first exception to that rule, and a tuple costs pointers. The
                # piece's window DOES change while the search runs - every
                # tracked frame goes into it - so the search is over a snapshot
                # of the newest of them, which is also what a confirmed join
                # is measured over (``TentativeSegment.snapshot``).
                segment = tentative.snapshot()
                if candidate is not None:
                    segment = shared_snapshot(candidate, segment)
                last_searched = segment.delivery_indices[-1] if segment.delivery_indices else None
                segment_clouds = tuple(segment.clouds)
                segment_poses = tuple(segment.poses)
                model_clouds = tuple(clouds)
                model_poses = tuple(poses)
                # And what the answer will be ABOUT - which deliveries were
                # held, their chained poses, and how far the capture had got -
                # so that its age can be judged and two answers compared frame
                # for frame. A Resume and a recovery both publish only on two
                # agreeing answers, so both keep it.
                ticket = _SearchTicket(
                    submitted_at=_recovery_clock(),
                    delivered_at=selected_frames,
                    frame_ids=tuple(segment.delivery_indices),
                    local_poses=segment_poses,
                    segment=segment,
                )

                def search() -> Relocalization:
                    ticket.started_at = _recovery_clock()
                    try:
                        reference = bounded_reference(model_clouds, model_poses)
                        return relocalize(
                            list(segment_clouds),
                            list(segment_poses),
                            reference,
                            backend=backend,
                            model=model_for_search(model_clouds, model_poses),
                        )
                    finally:
                        ticket.finished_at = _recovery_clock()

                try:
                    searching = submit_to_searcher(SEARCH_TASK, search)
                    search_ticket = ticket
                except Exception as exc:
                    # A thread that could not be started is a refusal to search,
                    # not a capture that ends. The frames stay held and the next
                    # one tries again.
                    note_failure("relocalization", exc)
                    searching = None
                    search_ticket = None
                    return
                LOG.debug(
                    "piece %d search %d started over %d of its frames",
                    piece_number,
                    searches_made,
                    len(segment_clouds),
                )

            def shared_snapshot(waiting: _Acceptance, newest: TentativeSegment) -> TentativeSegment:
                """What a search can confirm ``waiting`` over: ``newest``, or shifted back.

                The newest held frames when they include
                :data:`CONFIRM_SHARED_FRAMES` of the acceptance's. Otherwise -
                the search that found it was slow, or one after it was refused
                without contradicting it - the frames from that many of its
                newest onwards, or from fewer of them as the searches go on:
                always sharing frames with it, always holding a frame delivered
                after its answer came back (without one no search can confirm
                it: ``confirm_acceptance``), and always holding a frame newer
                than any the last search was over, so a search never repeats
                another's evidence. When no such frames are held, ``newest`` -
                which cannot confirm it, and may find a placement of its own.
                """
                placed = set(waiting.placements)
                held = tentative.delivery_indices
                if len(placed.intersection(newest.delivery_indices)) >= CONFIRM_SHARED_FRAMES:
                    return newest
                mine = [position for position, index in enumerate(held) if index in placed]
                searched = tentative.position_of(last_searched)
                for share in range(min(CONFIRM_SHARED_FRAMES, len(mine)), 0, -1):
                    shifted = tentative.snapshot(first=mine[-share])
                    last = mine[-share] + shifted.frames - 1
                    if set(shifted.delivery_indices) - waiting.held_then and (
                        searched is None or last > searched
                    ):
                        return shifted
                return newest

            def take_search_result() -> bool:
                """Apply a finished search, if one finished. NEVER raises.

                Returns whether the search slot is free - false means one is
                still running, and the caller must not start another or add to
                the segment underneath it.
                """
                nonlocal searching, search_ticket
                if searching is None:
                    return True
                if not searching.done():
                    return False
                finished = searching
                ticket = search_ticket
                searching = None
                search_ticket = None
                try:
                    result = finished.result()
                except CancelledError:
                    return True
                except Exception as exc:
                    note_failure("relocalization", exc)
                    schedule_next_search(ticket)
                    report_searching()
                    return True
                take_answer(result, ticket)
                return True

            def confirm_acceptance(
                result: Relocalization, ticket: _SearchTicket | None
            ) -> dict[str, object] | None:
                """The confirmation rule, for a Resume and a recovery alike. NEVER raises.

                ``result`` is an accepted answer, fresh enough to use and about
                frames still held. It joins the scan only if a waiting
                acceptance shares frames with it, and this one holds at least
                one frame that one did not, and every frame both held lands in
                the same place (:func:`~scanner3d.relocalize.placement_agreement`,
                the relocalization's own same-placement tolerance). Then this
                returns the confirmation record the published segment carries,
                and nothing is left waiting. Otherwise ``result`` becomes the
                acceptance a later search has to confirm, and this returns
                ``None``.

                See :func:`~scanner3d.relocalize.placement_agreement` for why:
                on 20260924-144314 four accepted searches over the same frames
                placed them up to 13 degrees and 30 mm apart. The owner asked
                for it on an automatic recovery and then on a Resume, on
                2026-09-24. Until 2026-09-30 only the NEXT search could
                confirm; since then any later one sharing the frames can, while
                they are held (``CONFIRMATION_RULE``).
                """
                nonlocal candidate, unconfirmed
                placements = (
                    ticket.placements(result.bridge)
                    if ticket is not None and result.bridge is not None
                    else {}
                )
                expire_candidate()
                if candidate is not None:
                    agreement = placement_agreement(candidate.placements, placements)
                    fresh = set(placements) - set(candidate.placements)
                    # Delivered after the waiting answer came back: without one
                    # the two searches are over the same moment's frames, and
                    # an ambiguous view gives the same wrong answer twice
                    # (20260928-150210's first Resume, replayed 2026-09-30).
                    later = set(placements) - candidate.held_then
                    if agreement.compared and agreement.agree and later:
                        earlier = candidate.result
                        candidate = None
                        return {
                            **agreement.as_dict(),
                            "rule": CONFIRMATION_RULE,
                            "earlier_search": {
                                "frames": earlier.frames,
                                "summary": evidence_summary(earlier),
                                "runner_up_margin": (
                                    earlier.runner_up_margin
                                    if math.isfinite(earlier.runner_up_margin)
                                    else None
                                ),
                                "bridge": (
                                    earlier.bridge.as_dict() if earlier.bridge is not None else None
                                ),
                            },
                            "frames_new_to_the_confirming_search": len(fresh),
                            "frames_delivered_after_the_earlier_answer": len(later),
                        }
                    unconfirmed += 1
                    if agreement.compared and agreement.agree:
                        LOG.info(
                            "an accepted search agreed with the waiting one but held no frame "
                            "delivered after its answer came back, so it cannot confirm it"
                        )
                        worker.progress.emit(
                            "  an accepted search held no frame delivered after the waiting one's "
                            "answer, so it cannot confirm it; searching on."
                        )
                    else:
                        LOG.warning(
                            "two accepted searches did not agree over %d shared frame(s): worst "
                            "%.2f deg, %.2f apart; neither is used",
                            agreement.compared,
                            agreement.worst_degrees,
                            agreement.worst_distance,
                        )
                        worker.progress.emit(
                            "  two accepted searches put the same held frames in different places "
                            f"({agreement.worst_degrees:.1f} degrees, "
                            f"{agreement.worst_distance:.1f} mm apart at worst), so neither joins "
                            "the scan; searching on."
                            if agreement.compared
                            else "  an accepted search held none of the frames the waiting one "
                            "placed, so it cannot confirm it; searching on."
                        )
                candidate = _Acceptance(
                    result=result,
                    placements=placements,
                    held_then=frozenset(tentative.delivery_indices),
                )
                return None

            def expire_candidate() -> None:
                """Withdraw a waiting acceptance none of whose frames is still held. NEVER raises.

                A later search can only confirm it by sharing its frames, so
                once they have all left the held window - slid out, cut, or
                dropped by a restart - nothing can.
                """
                if candidate is None:
                    return
                held = set(tentative.delivery_indices)
                if not any(frame in held for frame in candidate.placements):
                    withdraw_acceptance(
                        "its frames all left the held frames before a later search confirmed it"
                    )

            def refusal_contradicts(result: Relocalization, ticket: _SearchTicket | None) -> bool:
                """Whether a refused search put a waiting acceptance's frames somewhere else.

                A refusal says a gate did not clear; where its best refined
                placement put the frames it shares with the waiting acceptance
                is still a measurement. Different - outside the same-placement
                tolerance - and the waiting acceptance is contradicted and
                withdrawn; the same, or no placement at all to compare, and
                it keeps waiting (since 2026-09-30; until then every refusal
                withdrew it).
                """
                if candidate is None or ticket is None:
                    return False
                best = result.best
                if best is None or not best.finite:
                    return False
                agreement = placement_agreement(
                    candidate.placements, ticket.placements(best.transform)
                )
                return agreement.compared > 0 and not agreement.agree

            def withdraw_acceptance(why: str) -> bool:
                """A waiting acceptance was contradicted or can no longer be confirmed: not used.

                Returns whether there was one to withdraw.
                """
                nonlocal candidate, unconfirmed
                if candidate is None:
                    return False
                unconfirmed += 1
                candidate = None
                LOG.info("an accepted search was not confirmed: %s", why)
                return True

            def schedule_next_search(ticket: _SearchTicket | None) -> None:
                """Hold the next search back by what the last one cost.

                At least :data:`RECOVERY_SEARCH_MIN_GAP_S` after it finished, and
                long enough that searching occupies no more than
                :data:`RECOVERY_SEARCH_DUTY` of the wall clock. Timed on the
                search thread itself, so the time it spent queued behind
                nothing and the time the answer sat waiting to be looked at are
                not charged to it.
                """
                nonlocal next_search_at
                now = _recovery_clock()
                started = ticket.started_at if ticket is not None else None
                ended = ticket.finished_at if ticket is not None else None
                took = (
                    max(0.0, ended - started) if started is not None and ended is not None else 0.0
                )
                after = ended if ended is not None else now
                next_search_at = after + max(
                    RECOVERY_SEARCH_MIN_GAP_S, took * (1.0 / RECOVERY_SEARCH_DUTY - 1.0)
                )

            def take_answer(result: Relocalization, ticket: _SearchTicket | None) -> None:
                """What the current piece's live search does with one finished search. NEVER raises.

                The next search is scheduled from what this one cost. A
                refusal is reported, and withdraws an acceptance waiting to be
                confirmed only when it puts the frames they share somewhere
                else. An acceptance joins the piece live only when a later
                search confirms it (:func:`confirm_acceptance`). An answer is
                never too old: the frames it places are the piece's own, on
                disk, in the piece's own coordinates, and they stay where it
                put them however long the search took.
                """
                nonlocal search_reason
                schedule_next_search(ticket)
                if piece_bridge is not None or ticket is None:
                    return
                if not result.accepted or result.bridge is None:
                    reason = result.refusals[0] if result.refusals else "not enough evidence yet"
                    withdrawn = refusal_contradicts(result, ticket) and withdraw_acceptance(
                        f"the search after it put the same frames elsewhere ({reason})"
                    )
                    search_reason = f"not placed: {reason}"
                    LOG.info("piece %d search %d refused: %s", piece_number, searches_made, reason)
                    report_searching(
                        "A later search put the frames of the placement found before somewhere "
                        f"else, so it is not used. Last search: {search_reason}"
                        if withdrawn
                        else ""
                    )
                    return
                confirmation = confirm_acceptance(result, ticket)
                if confirmation is not None:
                    accept_piece_join(result, confirmation, ticket.segment)
                    return
                summary = evidence_summary(result)
                search_reason = (
                    f"a match was found ({summary}); the piece joins live only if a later search, "
                    "holding newer frames too, puts the same frames in the same place."
                )
                LOG.info(
                    "piece %d search %d accepted; waiting for confirmation: %s",
                    piece_number,
                    searches_made,
                    summary,
                )
                report_searching()

            def maybe_search() -> None:
                """Start the current piece's next live search if one is due. NEVER raises.

                Due means all of: the piece is not joined and a live search can
                place it at all; no search is in flight - one at a time, on one
                thread; at least :data:`~scanner3d.relocalize.MIN_TENTATIVE_FRAMES`
                of its frames are tracked; at least one has been tracked since
                the last search started; and the clock has reached what the
                last search's cost allows (:func:`schedule_next_search`).
                """
                nonlocal searches_made, fresh_frames
                if searching is not None or not piece_searchable():
                    return
                if tentative.frames < MIN_TENTATIVE_FRAMES or fresh_frames < 1:
                    return
                if _recovery_clock() < next_search_at:
                    return
                searches_made += 1
                fresh_frames = 0
                start_search()
                # An answer that is already here is used now rather than at the
                # next frame.
                take_search_result()

            def commit_frame(buf: bytes, _record: FrameRecord) -> None:
                """The ordinary route for one delivery: write it, track it, grow the model.

                NEVER raises, for the reason ``on_frame`` never does. Taken out
                of ``on_frame`` on 2026-09-30 so that the frames a Resume or a
                recovery held after the ones it published can follow them down
                exactly this route, in order (``follow_published``): every one of
                them written, counted and tracked by the ordinary tracker under
                its ordinary gates, as if it had just arrived.
                """
                nonlocal kept, last_aligned, piece_written, piece_last_aligned, piece_last_written
                nonlocal fresh_frames
                path = current_dir / FRAME_TEMPLATE.format(index=kept)
                try:
                    path.write_bytes(buf)
                except OSError as exc:
                    if session is None:
                        raise
                    # Never an OSError out of here while an exposure restore is
                    # owed: see CaptureFrameNotWritten.
                    raise CaptureFrameNotWritten(f"{path} could not be written: {exc}") from exc
                kept += 1
                piece_written += 1
                piece_last_written = kept - 1
                journal.event(
                    "saved",
                    delivery_index=_record.index,
                    frame_index=kept - 1,
                    path=str(path.relative_to(target)),
                )
                # Before anything that can be skipped, and never skipped itself:
                # the frame IS on disk, so the count must say so.
                worker.saved.emit(kept)

                # Everything below is the live model, and all of it is expensive
                # enough to be worth not doing for a capture that is ending.
                # Checked at each stage rather than once, because a Stop pressed
                # during deprojection should not still pay for the alignment
                # after it.
                if worker.cancelled:
                    return

                # Live coverage is chained alignment only - no loop closure, so
                # it drifts. It answers "have I pointed at that yet", nothing
                # more, and Reconstruct recomputes it honestly afterwards.
                # Both ways this can fail to produce something placeable are
                # tracking failures, not silent skips. Before this, a frame that
                # deprojected to nothing - or one whose deprojection raised, which
                # also escaped a callback documented never to - simply returned
                # here, leaving the model stationary without extending the streak.
                # A capture doing that on every frame is the 2026-08-28 failure
                # with a different cause and no bound at all.
                #
                # Cancellation is checked at each step and is never one of them.
                try:
                    cloud = _load_cloud(path, PREVIEW_POINTS, band)
                except Exception as exc:
                    note_failure("alignment", exc)
                    note_tracking_failure(
                        kept - 1,
                        TRACKING_INPUT_UNUSABLE_TYPE,
                        "preparing the frame for tracking failed before alignment was "
                        f"attempted: {type(exc).__name__}: {exc}",
                    )
                    return
                # One statement, two different reasons to stop here, and only
                # one of them is a tracking failure. A Stop that landed during
                # the deprojection above ends the frame and is classified as
                # nothing; a frame that yielded no points is the streak.
                if not cloud or worker.cancelled:
                    if not cloud:
                        unusable = (
                            "the frame deprojected to no usable points, so there was nothing "
                            "to align it by and nothing to add to the model"
                        )
                        note_failure("alignment", unusable)
                        # Records nothing if the capture is cancelling: the
                        # guard for that lives in one place, inside it.
                        note_tracking_failure(kept - 1, TRACKING_INPUT_EMPTY_TYPE, unusable)
                    return
                # One decision, three references, and none of the arithmetic
                # here. Where the frame goes is decided by the tracker against
                # the previous accepted frame, a selected keyframe and a bounded
                # sample of the accepted model, and a placement only two of them
                # agree on. A frame the tracker refuses is dropped from the
                # PREVIEW only; the raw frame is already safely on disk.
                #
                # ``offer`` never raises for ordinary data, and a refusal
                # mutates nothing - so a refused frame leaves the tracker, the
                # keyframes and the model exactly as the last accepted frame
                # left them. Exceptions are still caught, because "never raises"
                # is a property of this repository's code and this callback runs
                # between the driver handing a buffer over and getting it back.
                try:
                    decision = tracker.offer(cloud)
                except Exception as exc:
                    note_failure("alignment", exc)
                    note_alignment_failure(kept - 1, exc)
                    return
                journal.event(
                    "tracking",
                    delivery_index=_record.index,
                    frame_index=kept - 1,
                    decision=decision.as_dict(),
                )
                if not decision.accepted or decision.pose is None:
                    note_failure("alignment", decision.message())
                    # The cumulative count above says how the capture has been
                    # going. THIS says whether the chain is still connected, and
                    # on the third consecutive failure it ends the capture's
                    # claim to know where the object is.
                    note_tracking_failure(
                        kept - 1,
                        decision.failure_type or TRACK_NO_CANDIDATE_TYPE,
                        decision.message(),
                    )
                    return
                # Into the current piece, in its own coordinates; into the live
                # model as well once the piece is joined to it - the root piece
                # always is - and otherwise into the window its live search
                # reads (since 2026-09-30).
                piece_clouds.append(cloud)
                piece_poses.append(decision.pose)
                piece_frames.append(kept - 1)
                piece_last_aligned = kept - 1
                if piece_bridge is not None:
                    clouds.append(cloud)
                    poses.append(piece_bridge.compose(decision.pose))
                    model_frames.append(kept - 1)
                elif piece_searchable():
                    tentative.add(b"", cloud, decision.pose, None, delivery_index=kept - 1)
                    fresh_frames += 1
                    expire_candidate()
                placements[decision.origin or ""] = placements.get(decision.origin or "", 0) + 1
                if decision.origin != ANCHOR_ORIGIN:
                    # Measured from the placement that was actually accepted, so
                    # it reflects the motion the registration actually sees.
                    worker.travel.emit(decision.travel)
                    say_placement(decision)
                    # The same measurement the readout above shows, handed to
                    # the thing that can act on it. Fed here rather than beside
                    # the write, because a travel is only a travel once a
                    # placement was accepted - the anchor has none, and a
                    # refused frame's is deliberately infinite.
                    note_cadence(decision.travel)

                # One alignment that worked ends the streak, whatever came
                # before it: an isolated failure, or two, is a dropout and not a
                # loss, and a scan that recovers by itself must not be carrying
                # two thirds of a verdict into the rest of the capture.
                publish_alignment_status(decision, kept - 1, after_dropout=bool(streak))
                streak.clear()
                # This frame both reached disk and aligned, so it is a position
                # a pause may be taken from. Set AFTER the alignment, never
                # beside the write: a frame on disk with no pose is not a place
                # a bridge can be measured against.
                last_aligned = kept - 1
                # The first useful model as soon as there is one, then on a
                # fixed alignment interval. ``>=`` rather than equality so a
                # refresh that was skipped or failed is caught up on rather than
                # lost until the next multiple comes round.
                refresh_model()

            def on_frame(buf: bytes, _record: FrameRecord) -> None:
                """Save the frame, then keep the model view honest about it.

                Never raises, and specifically never raises
                :class:`Stopped`: this runs between the driver handing a buffer
                over and ``stream_frames`` handing it back, and an exception here
                would skip that ``VIDIOC_QBUF`` and leave userspace owning a
                buffer at teardown - which this hardware answers by
                re-enumerating. Cancellation is read, not thrown.

                The pause state machine sits at the top of it, before anything
                is written, because everything below this is what a pause exists
                to prevent: a paused capture writes no file, moves no count,
                places no pose and draws no model. A resumed one starts the
                next piece at once (since 2026-09-30): its frames are written
                and tracked on their own, and join the model only by evidence.
                """
                nonlocal kept, refreshed_at, mode, handled_epoch, waiting_to_pause, last_aligned
                nonlocal dropped_after_loss, selected_frames
                if session is not None and not session.may_keep(_record):
                    # The delivery the exposure was written on, a settle
                    # discard, or anything after a write that did not verify:
                    # exposed at a setting that is not the capture's, so it is
                    # never written, counted, placed or drawn - exactly as
                    # ``scanner3d sweep`` never keeps one. Before the pause and
                    # loss machinery too, so none of them ever sees it.
                    return
                # Whatever happens to it next. A search's answer is judged
                # stale by how many of these arrived after the search began.
                selected_frames += 1
                if tracking_lost:
                    # Only between a loss and the next piece starting - which is
                    # at once, unless the piece could not be published and the
                    # capture is stopping (see ``start_piece``). Nothing is
                    # written into a run that has stopped knowing where it is.
                    dropped_after_loss += 1
                    return
                paused_now, epoch = control.state()
                #: A pause that has been asked for and is waiting for a frame it
                #: can be taken at. The frame in hand is committed as usual, and
                #: it must NOT be mistaken for a resume by the epoch check
                #: below - the request has not been answered yet, it has been
                #: deferred, and answering it here would start a relocalization
                #: against a pause that never happened.
                deferring = False

                if paused_now and mode != "paused":
                    if len(piece_clouds) < MIN_PAUSE_REFERENCE_CLOUDS:
                        refuse_pause(
                            epoch,
                            f"only {len(piece_clouds)} frames of this piece have aligned so far, "
                            f"under the {MIN_PAUSE_REFERENCE_CLOUDS} needed for the piece to be "
                            "recognised again after the object is moved. Keep scanning, then "
                            "Pause.",
                        )
                        paused_now = False
                    elif last_aligned != kept - 1:
                        # The bridge is measured against the last aligned pose
                        # and RECORDED against the frame immediately before the
                        # segment, so a pause is only safe where those are the
                        # same frame. Normally the very next frame is one.
                        waiting_to_pause += 1
                        if waiting_to_pause > PAUSE_BOUNDARY_GRACE:
                            refuse_pause(
                                epoch,
                                f"the last {waiting_to_pause} frames would not align, so there "
                                "is no reliable position to pause from. Hold still until the "
                                "model is moving again, then Pause.",
                            )
                            paused_now = False
                        else:
                            deferring = True
                            say(
                                "running",
                                "Pausing at the next frame that aligns - the scan has to know "
                                "where it is before it can be moved.",
                                paused=True,
                            )
                        # Committed anyway, on both branches. The pause is
                        # waiting for a frame that ALIGNS, and dropping frames
                        # while it waits would guarantee there is never another
                        # one - the wait would then always end in the refusal
                        # above, which is the opposite of deferring it.
                        paused_now = False
                    else:
                        enter_paused()
                        return
                if paused_now:
                    # Paused, and staying paused. The depth and colour previews
                    # are fed from ``on_delivery`` and the colour pump, neither
                    # of which is on this path, so the operator can frame the
                    # new position with everything still moving.
                    return

                # Since 2026-09-30 a Resume starts the next piece AT ONCE: this
                # very frame is its first, written and tracked below by a fresh
                # tracker anchored on it. Nothing is held, and nothing waits on
                # a search.
                if (
                    not deferring
                    and (mode == "paused" or (mode == "running" and epoch != handled_epoch))
                    and not start_piece("resume", epoch=epoch)
                ):
                    return

                commit_frame(buf, _record)

            def after_frame(buf: bytes, _record: FrameRecord) -> None:
                """The current piece's live search, with the buffer already back. NEVER raises.

                Nothing in here waits for the search: a finished one is
                applied, and the next is started if one is due. Every frame was
                already written and tracked in ``on_frame``.
                """
                if worker.cancelled or mode != "running" or piece_bridge is not None:
                    return
                if take_search_result():
                    maybe_search()

            metadata: dict[str, object] = dict(
                serial=serial,
                frames_requested=frames,
                decimate=decimate,
                hold_cadence=hold_cadence,
                backend_requested=backend,
                depth_band=band.as_dict(),
                device_settings_readback=None,
                gpu_runtime_notes=list(gpu_runtime_notes),
            )
            if session is not None:
                # The journal still holds no readback of its own; this says
                # which exposure its deliveries were taken at, and where the
                # readbacks that establish it are.
                metadata["depth_exposure"] = dict(
                    requested_us=session.exposure_us,
                    baseline_readback=session.baseline,
                    readbacks_in=EXPOSURE_RECORD_NAME,
                    settle_deliveries_journaled_as="exposure_settle",
                )
            journal = CaptureEvidence(
                target, metadata, lambda line: worker.progress.emit("\n" + line)
            )
            stream_returned = False
            try:
                result = stream_with_colour(
                    worker,
                    serial,
                    on_frame,
                    frames=frames,
                    decimate=(lambda: cadence.decimate) if cadence is not None else decimate,
                    duration_s=900.0,
                    after_frame=after_frame,
                    on_delivery=on_delivery,
                    exposure=session,
                )
                stream_returned = True
                journal.event("stream", summary=result.as_dict())
                for record in result.records:
                    if not record.complete:
                        journal.event(
                            "short_delivery",
                            record=record.as_dict(),
                            monotonic_s=record.monotonic,
                        )
                if model_builder is not None and not tracking_lost and mode == "running":
                    # Once acquisition has ended, catch up the final picture.
                    # Never after Stop/loss; refresh_model checks cancellation.
                    refresh_model(force=True)
            finally:
                # The last piece ends with the capture, and says so - but only in
                # a capture scanned in pieces, so one that never was is byte for
                # byte what it always was.
                if piece_number > 1:
                    end_piece()
                journal.event("gpu_runtime", notes=gpu_runtime_notes)
                journal.close(
                    stream_returned=stream_returned,
                    tracking_lost=tracking_lost,
                    mode=mode,
                    recovering=False,
                    scan_frames_written=kept,
                )
                if model_builder is not None:
                    model_builder.close()
                # ``wait=False``: a Stop must not sit behind a global search
                # that has already started, and it does not have to - the search
                # holds only the tuples it was handed, publishes nothing and
                # touches no device, and its thread is a daemon, so it cannot
                # keep the process alive either. ``cancel_futures`` stops the
                # tasks that have not begun, and the line below says which.
                if searcher is not None:
                    cancelled_already = {task for _, task in submitted if task.cancelled()}
                    searcher.shutdown(wait=False, cancel_futures=True)
                    cancelled_now = [
                        label
                        for label, task in submitted
                        if task.cancelled() and task not in cancelled_already
                    ]
                    still_running = [label for label, task in submitted if task.running()]
                    if cancelled_now or still_running:
                        LOG.info(
                            "relocalization threads closed with work outstanding: cancelled before "
                            "they began: %s; left running to finish on their own daemon threads, "
                            "their answers reaching nobody: %s",
                            _counted_tasks(cancelled_now),
                            _counted_tasks(still_running),
                        )
                if tracking_lost:
                    LOG.info(
                        "capture ended with tracking lost after %d saved frames; %d selected "
                        "frame(s) arrived afterwards and were deliberately not written",
                        kept,
                        dropped_after_loss,
                    )
                if abandoned:
                    LOG.info(
                        "%d relocalization search(es) were abandoned mid-flight; none of them "
                        "could reach the scan",
                        abandoned,
                    )
                if cadence is not None:
                    # Said at the end rather than per change, for the same
                    # reason the placement lines are said once: at this
                    # scanner's rate a line per decision is a wall of text. And
                    # said AT ALL, rather than left in the log, because the
                    # frame spacing is the one capture setting the operator
                    # typed in and then did not get - a folder whose frames are
                    # unevenly spaced is a folder they should know about.
                    summary = cadence.record()
                    refusals = sum(
                        1
                        for change in cadence_changes
                        if getattr(change, "reason", None) == REFUSAL_REASON
                    )
                    LOG.info("frame spacing over the capture: %s", summary)
                    if summary["changes"]:
                        line = (
                            f"Frame spacing moved {summary['changes']} time(s) during this "
                            f"capture: you set 1 in {summary['nominal']}, and it ran between "
                            f"1 in {summary['lowest']} and 1 in {summary['highest']}, "
                            f"finishing at 1 in {summary['final']}."
                        )
                        if refusals:
                            line += (
                                f" {refusals} of those were frames the tracker could not place, "
                                "which is the scan telling you it was going too fast."
                            )
                        worker.progress.emit("\n" + line)
                    else:
                        worker.progress.emit(
                            f"\nFrame spacing held at 1 in {summary['nominal']} for the whole "
                            "capture - your speed stayed inside the band that registers well."
                        )
            # Only now, with the stream returned and its finally block done -
            # STREAMOFF, unmap, buffers released, node closed. Raising this any
            # earlier would unwind through the callback and skip the re-queue
            # that keeps the device healthy; raising it here simply routes the
            # finished job to the stopped outcome instead of the completed one.
            #
            # The stream's own result is the authority, and deliberately the
            # ONLY thing consulted. ``worker.cancelled`` is not: a Stop pressed
            # in the moment between a normal return and this line would relabel
            # a capture that ran to its full frame count - or out its duration -
            # as stopped, printing "frames were already written" about a sweep
            # that in fact finished. The stream polls ``should_stop`` after
            # every re-queue, so a stop it could act on is one it reports.
            # Before the Stop check, deliberately. The capture cancelled
            # ITSELF to get here, so the stream reports a caller stop and the
            # operator pressed nothing; routing this to the quiet "stopped"
            # outcome would file the one failure that must never be quiet under
            # the one ending that says nothing at all.
            #
            # An exposure the scanner did not read back stopped the stream the
            # same way, through ``should_stop``, and is the same kind of
            # ending: a failure the operator must be told about, never a
            # quiet "stopped". The restore it is owed happens in the job's
            # ``finally`` either way.
            if session is not None and session.abort_reason is not None:
                raise DepthExposureNotVerified(
                    f"the scanner did not take the {session.exposure_us / 1000:g} ms depth "
                    f"exposure ({session.abort_reason}), so the capture stopped at once and no "
                    "frame was kept. Whether the 20 ms restore read back is in the report."
                )
            if loss_failure is not None:
                raise loss_failure
            if result.stopped_early and result.stop_reason == CALLER_STOP_REASON:
                raise Stopped
            return result

        gpu_toggle = getattr(self, "_gpu_normals", None)
        if gpu_toggle is not None and gpu_toggle.isChecked() and backend in ("auto", "scipy"):
            # Qt requires surface creation/destruction on the GUI thread, even
            # though its OpenGL context is created and used by the worker.
            from PySide6.QtGui import QOffscreenSurface, QSurfaceFormat

            surface = QOffscreenSurface(parent=self)
            fmt = QSurfaceFormat()
            fmt.setVersion(4, 3)
            fmt.setProfile(QSurfaceFormat.OpenGLContextProfile.CoreProfile)
            surface.setFormat(fmt)
            surface.create()

            def accelerated_job(worker: Worker) -> object:
                from scanner3d.gpu_normals import live_normals

                def gpu_notice(line: str) -> None:
                    if len(gpu_runtime_notes) < 16:
                        gpu_runtime_notes.append(dict(monotonic_s=time.monotonic(), message=line))
                    worker.progress.emit("\n" + line)

                try:
                    with live_normals(surface, gpu_notice):
                        return job(worker)
                finally:
                    # Queued back to the object's GUI owner; never destroy an
                    # offscreen window in the capture thread.
                    surface.deleteLater()

            self._run(accelerated_job, self._capture_done)
        else:
            self._run(job, self._capture_done)

    def _capture_done(self, result: object) -> None:
        """A capture that ran to its own end. Never the operator's Stop.

        Stop arrives at :meth:`_was_stopped` instead. The two endings differ in
        their words and their record, not in what they do to the scanner: both
        leave it idle. A finished capture used to put the interrupted preview
        back, projector lit and frames flowing, and from the bench that read
        as the scanner never shutting off; the emitter has no off command of
        its own, so a closed stream is the only idle it has.
        """
        self._end_depth_run()
        self._busy(False)
        interrupted = self._consume_preview_interrupted()
        self._finish_progress()
        # This capture's own folder, as it was started with.
        run = getattr(self, "_capture_run", None)
        directory = None if run is None else run.directory
        counts = _frame_counts(directory)
        self._finish_project(frames=counts.frames, stopped=False)
        self._log(f"\nCaptured {counts.frames} frames to {directory}")
        if interrupted:
            self._log(
                "Preview was NOT restarted: the scanner is idle. Press Preview to look again."
            )
        excluded = _excluded_note(counts)
        if excluded:
            self._log(excluded)
        if _pieces_note(counts):
            self._log(_pieces_note(counts))
        # Said out loud only when it happened. The stream drops a buffer the
        # device delivered short of a whole frame, which is the right thing to
        # do with it and is also invisible from here: the folder simply holds
        # fewer files than were asked for. Without this line that gap has no
        # explanation, and the obvious guess - that the scan failed - is wrong.
        short = getattr(result, "short_frames", 0)
        if short:
            self._log(
                f"{short} incomplete frame(s) arrived from the scanner and were skipped, "
                "so there are fewer here than you asked for. Every file above is a whole "
                "frame; a partial one is not usable and is never written."
            )
        self._log("Press Reconstruct to register them and get a score you can trust.")
        self._replace_scan_statuses(
            ScanStatus(
                source=SCAN_STATUS_CAPTURE_SOURCE,
                title="SCAN COMPLETE",
                summary=f"{counts.frames} frames are ready to reconstruct.",
                action="Press Reconstruct + export.",
                severity="ok",
                priority=20,
            )
        )
        ScannerWindow._report_depth_exposure_ending(self)

    def _report_depth_exposure_ending(self) -> None:
        """The exposure's part of a capture ending that is not a failure. GUI THREAD.

        Last, after the ending has replaced the status card, so the banner's
        own status outranks the ending's words; and with a dialog, because a
        completed or stopped capture raises none of its own and a replug is
        not a thing to find out about later. A failed capture folds the same
        sentence into its own dialog instead - see :meth:`_fail`.
        """
        unrestored = ScannerWindow._end_depth_exposure(self)
        if unrestored is not None:
            QMessageBox.critical(self, "3D Scanner", unrestored)

    # -- reconstruct -------------------------------------------------------
    def _start_reconstruct(self) -> None:
        """Register a folder of captured frames, and export what comes out.

        The folder dialog asks for INPUT - the frames a capture already wrote -
        and every word the operator sees says so, because this action both reads
        a folder and creates one and the two are easy to confuse. The one it
        creates is made on the worker, after registration has succeeded, and it
        is named in the report when it is finished; cancelling the dialog writes
        nothing anywhere.
        """
        # This capture first, then the folder they all live in: both beat
        # opening the file dialog wherever the process happens to have started.
        try:
            configured = configured_captures_dir()
        except ConfigFileUnreadable:
            configured = None
        start = str(self._project_path or self._capture_dir or configured or "")
        chosen, _selected_filter = QFileDialog.getOpenFileName(
            self, RECONSTRUCT_DIALOG_CAPTION, start, RECONSTRUCT_DIALOG_FILTER
        )
        if not chosen:
            # Nothing has been created, opened or written at this point, and
            # nothing will be: the output folder is made by the export itself.
            return
        try:
            frames_dir, project_path = resolve_capture_input(Path(chosen))
            adopted = project_path is None
            if project_path is None:
                project_path = adopt_capture(frames_dir)
        except ProjectError as exc:
            LOG.error("reconstruction input refused: %s", exc)
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return
        self._project_path = project_path
        backend = self._backend.currentText()
        workers = self._workers.value()
        # The band the capture recorded, as the command line reads it: the
        # frames were taken for that setup, and the controls may have been
        # moved since. The controls apply to a capture that recorded none.
        try:
            recorded = capture_depth_band(project_path)
            band = (
                self._depth_band()
                if recorded is None
                else ensure_depth_band(DepthBand(near=recorded[0], far=recorded[1]))
            )
        except (DepthBandUnusable, ProjectError) as exc:
            QMessageBox.warning(self, "3D Scanner", str(exc))
            return
        self._report.clear()
        self._replace_scan_statuses(
            ScanStatus(
                source=SCAN_STATUS_CAPTURE_SOURCE,
                title="RECONSTRUCTING",
                summary=f"Registering the frames in {frames_dir.name}.",
                action="Wait for registration, scoring and export to finish.",
                severity="info",
                priority=30,
                detail=str(frames_dir),
            )
        )
        self._log(f"Reading the captured frames in {frames_dir}")
        if adopted:
            self._log(
                f"That capture had no project file; {project_path.name} was written beside its "
                "frames so it can be picked directly next time."
            )
        self._log(
            "They are the INPUT. Registering them, then writing a registered point cloud, a "
            "triangle mesh as PLY and OBJ, and a record of all three into a NEW folder inside "
            "that one. Nothing already there is changed.\n"
        )
        self._log(
            f"Registering depths from {band.describe()} mm only"
            + (
                ", the band this capture recorded."
                if recorded is not None
                else ", from the depth controls (this capture recorded no band)."
            )
        )
        self._busy(True)

        def job(worker: Worker) -> object:
            from scanner3d.coherence import RegistrationIncoherent, check_coherence
            from scanner3d.metric_correction import calibrated_deprojection
            from scanner3d.pipeline import reconstruct_sweep

            # The same deprojection _prepare_frame used for the registration
            # clouds, so the fusion input, the coherence check and the export
            # describe the frames under one calibration.
            intrinsics, depth_scale, correction = calibrated_deprojection()

            # The authoritative reader, not a glob. A capture that was
            # repositioned mid-sweep keeps its later frames in the boundary
            # directories, and it carries a recorded transform for each seam
            # that MUST be used instead of aligning that pair - a glob would
            # return neither.
            sequence = read_capture_sequence(frames_dir)
            paths = sequence.paths
            # Scanned in pieces (since 2026-09-30) - any segment at all, a
            # legacy pause or recovery boundary included: each piece is
            # registered on its own and joined by evidence (scanner3d.pieces),
            # and a join recorded during the capture is re-checked, never
            # simply used. One piece is the sweep it always was.
            pieces = sequence.as_pieces()
            in_pieces = len(pieces) > 1
            boundaries = () if in_pieces else sequence.boundaries()
            if boundaries:
                worker.progress.emit(
                    f"  {len(boundaries)} recorded relocalization bridge(s) in this capture; "
                    "those pairs are placed from their records rather than aligned."
                )
            if in_pieces:
                worker.progress.emit(
                    f"  scanned in {len(pieces)} pieces; each is registered on its own and the "
                    "pieces are joined by evidence - a piece that cannot be placed safely is "
                    "left out and named."
                )
            # The reader's own account of a capture that lost tracking: which
            # frames are on disk and not in the scan, and a loss it ended in.
            if sequence.excluded:
                for limitation in sequence.limitations:
                    worker.progress.emit(f"  capture: {limitation}")
            # The raw bytes are kept beside the thinned cloud, not re-read
            # later: the export fuses its final surface from the FULL-resolution
            # frames and registers from the thinned ones, and reading each file
            # twice would leave a window in which the two halves of one export
            # could come from different bytes.
            clouds = []
            fusion_frames: list[FusionFrame] = []
            prepared: list[PreparedCloud] = []
            for index, path in enumerate(paths):
                worker.check()
                raw = path.read_bytes()
                frame = _prepare_frame(raw, RECONSTRUCT_POINTS, band)
                prepared.append(frame)
                clouds.append(frame.points)
                # The SAME plane, applied a second time to the frame that will
                # be FUSED. Registration and fusion read this capture through
                # two different paths - a decimated cloud and the full-
                # resolution samples - and a support surface removed from only
                # the first of them stays in the exported mesh, which is the
                # artifact the operator opens. Derived in memory: the file this
                # was read from is not written to, and a frame the filter
                # withdrew on is fused byte for byte as captured.
                fusion_frames.append(
                    mask_support_band(
                        raw,
                        frame.support,
                        intrinsics=intrinsics,
                        depth_scale=depth_scale,
                    )
                )
                # One-based and always at the last frame, so a bar drawn from
                # this line ends at "N of N" rather than one report short of it.
                if index % PREPARATION_PROGRESS_EVERY == 0 or index == len(paths) - 1:
                    worker.progress.emit(f"  read {index + 1}/{len(paths)} input frames")
                if index % PREPARATION_PROGRESS_EVERY == 0:
                    # Bounded to the same cadence as the read line. A frame whose
                    # support plane was NOT removed is the interesting one - it
                    # still contains whatever the object was standing on - so the
                    # running tally names withdrawals rather than only successes.
                    worker.progress.emit(f"    {PreparationSummary.of(prepared).summary_line()}")
            summary = PreparationSummary.of(prepared)
            fusion = FusionMaskSummary.of(fusion_frames)
            raw_frames = [frame.raw for frame in fusion_frames]
            worker.progress.emit(f"  {len(clouds)} input frames loaded")
            worker.progress.emit(f"  {summary.summary_line()}")
            worker.progress.emit(f"  {fusion.summary_line()}")

            def report_progress(message: str) -> None:
                worker.check()
                worker.progress.emit(message)

            if correction is not None:
                report_progress(correction.statement())

            # A full turn of a turntable is one axis and one rate, and
            # registers far better as that than as a chain of frames
            # (scanner3d.turntable). Tried first; a capture whose frames
            # never repeat is not one, and the chain is used as before.
            #
            # Not for a capture with recorded bridges: the model takes none,
            # and would place the frames either side of a reposition about
            # one axis as though nothing had moved. A scan made in pieces is
            # registered piece by piece, each piece tried as a turn of the
            # turntable on its own (scanner3d.pieces, 2026-11-13): a part
            # scanned on the turntable, turned over at Pause and scanned
            # again is two turns.
            turntable: TurntableRegistration | None = None
            if in_pieces:
                report_progress(
                    f"registering piece by piece: this capture was scanned in {len(pieces)} "
                    "pieces, and one turntable axis cannot describe a reposition; each "
                    "piece is tried as a turn of the turntable on its own"
                )
            elif boundaries:
                report_progress(
                    f"registering frame by frame: this capture has {len(boundaries)} recorded "
                    "relocalization bridge(s) - it was paused and repositioned, or recovered "
                    "from a tracking loss - and one turntable axis cannot describe a "
                    "reposition, so the recorded bridges are used instead"
                )
            else:
                try:
                    turntable = register_turntable(
                        clouds,
                        raws=raw_frames,
                        depth_scale=depth_scale,
                        times=capture_frame_times(paths, project_path),
                        backend=backend,
                        on_progress=report_progress,
                    )
                except TurntableNotDetected as exc:
                    report_progress(f"registering frame by frame: {exc}")
                except TurntableUnusable as exc:
                    report_progress(
                        f"registering frame by frame; the turntable model was refused: {exc}"
                    )
            registration_record: dict[str, object] = (
                turntable.as_dict() if turntable is not None else {"registration": "frame-by-frame"}
            )
            if turntable is not None:
                result = turntable.as_reconstruction()
                report_progress(turntable.statement())
            elif in_pieces:
                from scanner3d.pieces import DepthImages, TurntableFrames, assemble_capture

                registration_record["registration"] = "pieces"
                result = assemble_capture(
                    sequence,
                    clouds,
                    backend=backend,
                    workers=workers,
                    on_progress=report_progress,
                    turntable=TurntableFrames(
                        raws=raw_frames,
                        depth_scale=depth_scale,
                        times=capture_frame_times(paths, project_path),
                    ),
                    # The frames as they are fused: the support band is masked out already.
                    images=DepthImages(
                        raws=raw_frames,
                        depth_scale=depth_scale,
                        intrinsics=intrinsics,
                        band=band,
                    ),
                )
                for piece in result.pieces:
                    report_progress(f"  {piece.get('statement', '')}")
            else:
                result = reconstruct_sweep(
                    clouds,
                    backend=backend,
                    workers=workers,
                    bridges=boundaries,
                    on_progress=report_progress,
                )
                if result.joint_refinement is not None:
                    registration_record["joint_refinement"] = result.joint_refinement.as_dict()
                if result.dropped:
                    registration_record["placed_frames"] = len(result.poses)
                    registration_record["dropped_frames"] = [
                        {
                            "frame": item.frame,
                            "path": str(paths[item.frame]),
                            "failure_type": item.failure_type,
                            "message": item.message,
                        }
                        for item in result.dropped
                    ]
                    report_progress(result.placement_statement())
            # The frames the poses belong to. A frame the registration could
            # not place has no pose, and nothing below - the coherence check,
            # the fusion, the export, the model panel - uses it.
            positions = result.positions
            clouds = [clouds[index] for index in positions]
            fusion_frames = [fusion_frames[index] for index in positions]
            raw_frames = [frame.raw for frame in fusion_frames]
            if result.dropped:
                fusion = FusionMaskSummary.of(fusion_frames)
            # Judged by the images themselves, and said before the export:
            # closure is scored on the constraints the optimiser was given, so
            # a trajectory bent between them reads as healthy there. See
            # scanner3d.coherence.
            piece_of: tuple[int, ...] | None = None
            if in_pieces:
                from scanner3d.pieces import piece_numbers

                piece_of = piece_numbers(sequence, positions)
            coherence = check_coherence(
                raw_frames,
                list(result.poses),
                intrinsics=intrinsics,
                depth_scale=depth_scale,
                depth_band=band,
                # Pieces share the object and not the table under it, so
                # frames of two pieces can rightly hold one pose and different
                # images: the pose-matched pairs are taken inside a piece.
                pieces=piece_of,
            )
            report_progress(f"coherence: {coherence.statement()}")
            # Readiness judges the poses against themselves and has passed a
            # smear of misplaced frames; the images are the independent witness.
            # A definite disagreement exports nothing and draws nothing, as a
            # readiness refusal does. A sweep with no revisit is not refused here.
            if coherence.coherent is False:
                refusal = RegistrationIncoherent(coherence)
                for line in coherence.refusal_text().splitlines():
                    worker.progress.emit(line)
                raise refusal
            report_progress(
                "exporting the registered cloud from the filtered points, and a mesh fused "
                f"from all {len(raw_frames)} full-resolution frames"
                + (" that were placed" if result.dropped else "")
                + f", {fusion.masked_frames} of them with a proved support band masked out"
            )
            # Every frame and every point that was registered, into a folder of
            # its own. This happens BEFORE the model reaches the screen: a
            # picture of a reconstruction that failed to export is a picture of
            # something the operator cannot open anywhere else, and it would be
            # the only evidence they were given that the run succeeded.
            try:
                export = export_reconstruction(
                    frames_dir,
                    clouds,
                    list(result.poses),
                    raw_frames=raw_frames,
                    intrinsics=intrinsics,
                    registration=result,
                    unit=_depth_unit(),
                    depth_scale=depth_scale,
                    calibration_source=CALIBRATION_SOURCE,
                    points_per_frame_target=RECONSTRUCT_POINTS,
                    per_frame_filter=filter_statement(summary, fusion),
                    preparation=summary.as_dict(fusion),
                    voxel_budget=RECONSTRUCT_VOXEL_BUDGET,
                    on_progress=report_progress,
                    depth_band=band,
                    # A part too large for a fine field at this budget is fused
                    # in blocks rather than meshed coarse (R5, docs/roadmap.md).
                    tiled_above_voxel=TILED_ABOVE_VOXEL,
                    tiled_reference_budget=TILING_REFERENCE_BUDGET,
                )
            except ReconstructionRefused as refusal:
                # Every failed gate, in the report, in the same words the
                # command line prints - and BEFORE the exception carries the
                # last of them into the failure dialog. A refusal is the most
                # useful thing this action can tell an operator when it is true,
                # and a one-line dialog is not room for four reasons and four
                # pieces of advice.
                #
                # Then re-raised, unchanged. Nothing was exported and nothing
                # may be drawn: the model panel is refreshed further down, and a
                # picture of a reconstruction that was refused is exactly the
                # plausible-looking result this gate exists to prevent.
                for line in refusal.readiness.refusal_text().splitlines():
                    worker.progress.emit(line)
                raise
            # Into the project file, so the scan's own record names this run.
            # A failure here is reported and does not undo an export that is
            # already on disk and verified.
            try:
                record_reconstruction(
                    project_path,
                    directory=export.directory,
                    record_name=RECORD_NAME,
                    details={
                        "depth_band": band.as_dict(),
                        "coherence": coherence.statement(),
                        "registration": registration_record,
                        "points": export.point_count,
                        "vertices": export.vertex_count,
                        "faces": export.face_count,
                    },
                )
                report_progress(f"recorded in {project_path.name}")
            except (ProjectError, OSError) as exc:
                report_progress(f"project file NOT updated ({exc}); the export is complete")
            # Every frame, every point: this is the one the operator is being
            # asked to trust, it is built once at the end rather than a dozen
            # times a minute, and nothing about the live preview's bounds
            # applies to it.
            #
            # Through the SAME upright presentation frame the files were written
            # in, composed with each accepted pose by the one function that owns
            # that composition - so what is on the screen and what is in the
            # exported PLY are the same arithmetic rather than two versions of
            # it that could disagree about which way up the object is.
            points, thin, well_covered, _newest = _coloured_cloud(
                clouds, [upright_pose(pose) for pose in result.poses]
            )
            surface_vertices, surface_faces = _surface_arrays(export.surface)
            worker.coverage.emit(
                ModelSnapshot(
                    points=points,
                    thin=thin,
                    # Deliberately discarded, and deliberately not the flags the
                    # builder just computed. "Newest" means "this arrived while
                    # you were watching"; a reconstruction places every frame at
                    # once, hours after the sweep if that is when it was run, and
                    # highlighting its last file would be an animation cue
                    # attached to nothing that happened.
                    newest=np.zeros(len(points), dtype=bool),
                    well_covered=well_covered,
                    aligned=len(clouds),
                    saved=len(paths),
                    sampled=len(clouds),
                    note="registered -",
                    # A different object from whatever was on screen: every
                    # frame, every point, and poses the optimiser moved. This is
                    # the other boundary that is entitled to frame the view.
                    reframe=True,
                    # The surface that was just WRITTEN, not a second one
                    # reconstructed for the screen. The export kept it so this
                    # panel and the two mesh files in the folder cannot be
                    # different surfaces, and this one is built from the
                    # corrected poses - which the live preview's is not.
                    surface_vertices=surface_vertices,
                    surface_faces=surface_faces,
                    surface_voxel=export.resolution.voxel_size,
                    # And said so, in the type the panel reads rather than in a
                    # comment: this is the fused signed-distance surface, so the
                    # sentence beside it, the coverage clause under it and the
                    # control that draws it all describe THAT rather than the
                    # occupancy preview they would otherwise have described.
                    surface_kind=SurfaceKind.RECONSTRUCTED_TSDF,
                )
            )
            return ReconstructionOutcome(registration=result, export=export)

        self._begin_job_progress("reading frames")
        self._run(job, self._reconstruct_done)

    def _reconstruct_done(self, result: object) -> None:
        """Say where the scan went, then what the evidence says about it.

        The folder first, and before the score, because "where is my scan" is
        the question this action was pressed to answer and a report that opens
        with three angles in degrees buries it.
        """
        self._busy(False)
        export = getattr(result, "export", None)
        # Tolerated rather than required, so that a caller holding a bare
        # registration - which is what this method took before there was
        # anything to export - still gets its score reported.
        registration = getattr(result, "registration", result)
        if isinstance(export, ReconstructionExport):
            self._log(f"\nEXPORTED to {export.directory}")
            for path in export.paths:
                self._log(f"  {path.name}")
            closed = "measured closed" if export.watertight else "measured NOT closed"
            # Both halves, and which points each one came from. They are built
            # from different inputs - the cloud from the thinned and filtered
            # points, the surface from every full-resolution frame - and a line
            # that said "a mesh" left an operator to assume the file they can
            # measure was fitted to the file they can see. "Full-resolution"
            # rather than "raw": a frame whose support plane was proved is
            # fused with that band masked out, which the progress above and the
            # exported record both say in full.
            self._log(
                f"\n{export.point_count} registered points (thinned and filtered), and a TSDF "
                f"surface of {export.vertex_count} vertices and {export.face_count} faces "
                f"({closed}) fused from {export.integration.frames_offered} full-resolution "
                "frames "
                f"at {export.resolution.summary}, truncated at "
                f"{export.resolution.truncation!r}."
            )
            self._log(
                "The mesh and the cloud are in the same right-handed upright frame, so they "
                "open the right way up; reconstruction.json states the axis mapping back to "
                "the camera's own frame, every file's SHA-256, and what none of it establishes."
            )
            self.statusBar().showMessage(f"exported: {export.summary}", 15000)
        optimised = getattr(registration, "optimised_score", None)
        chained = getattr(registration, "chained_score", None)
        self._log("")
        self._log(f"frames {getattr(registration, 'frames', '?')}")
        # Each piece of a capture scanned in pieces, and what became of it:
        # the anchor, joined live, joined offline, or left out and why.
        for piece in getattr(registration, "pieces", ()) or ():
            self._log(f"  {piece.get('statement', '')}")
        placement = getattr(registration, "placement_statement", None)
        if getattr(registration, "dropped", ()) and callable(placement):
            # Before any score: every number below describes the placed frames.
            self._log(str(placement()))
        self._log(f"revisited viewpoints found: {getattr(registration, 'revisits_found', 0)}")
        # Said where the score is said, because it is part of reading it: those
        # seams were not measured by this run, and the limitations below name
        # what they were measured by instead.
        bridges = getattr(registration, "bridges", ())
        if bridges:
            self._log(
                f"recorded relocalization bridges used: {', '.join(bridges)} - those pairs "
                "were placed from the evidence saved during the capture, not aligned here."
            )
        if optimised is None or chained is None:
            joint = getattr(registration, "joint_refinement", None)
            self._log(
                "\nNOT SCORED by held-out closure; corrected by the joint refinement only."
                if getattr(joint, "adopted", False)
                else "\nNOT SCORED, and not corrected."
            )
            self._log(
                "Too few revisited viewpoints. Without somewhere the scanner returned to, a "
                "drifting scan cannot be caught, so no number here would mean anything. "
                "Capture a path that comes back to where it started."
            )
        else:
            self._log("\nHELD-OUT CLOSURE ERROR (scored against constraints never fitted):")
            self._log(
                f"  before  median {math.degrees(chained.median_error_radians):7.3f} deg"
                f"   worst {math.degrees(chained.worst_error_radians):7.3f}"
            )
            self._log(
                f"  after   median {math.degrees(optimised.median_error_radians):7.3f} deg"
                f"   worst {math.degrees(optimised.worst_error_radians):7.3f}"
            )
            self._log(
                f"  {optimised.used_for_fitting} constraints fitted, "
                f"{optimised.held_out} withheld and used only to score"
            )
        for limitation in getattr(registration, "limitations", ()):
            self._log(f"\n  - {limitation}")
        if isinstance(export, ReconstructionExport):
            self._replace_scan_statuses(
                ScanStatus(
                    source=SCAN_STATUS_CAPTURE_SOURCE,
                    title="RECONSTRUCTION COMPLETE",
                    summary=f"Point cloud and mesh exported to {export.directory}.",
                    action="Review the measured points first; the mesh is derived geometry.",
                    severity="ok",
                    priority=20,
                    detail=export.summary,
                )
            )
        else:
            self._replace_scan_statuses(
                ScanStatus(
                    source=SCAN_STATUS_CAPTURE_SOURCE,
                    title="REGISTRATION COMPLETE",
                    summary="The capture finished registering.",
                    action="Open technical details for its score and limitations.",
                    severity="ok",
                    priority=20,
                )
            )

    def closeEvent(self, event: object) -> None:
        """Stop every worker before the window goes away.

        Qt destroys a running QThread noisily and the process can die on the
        way out - which, for someone who has just finished a capture, looks
        like the application crashing rather than closing. The waits here are
        bounded: a worker that will not stop must not hold the window open
        forever either.
        """
        LOG.info("window closing, stopping workers")
        ScannerWindow._stop_workers(self)
        LOG.info("workers stopped")
        # The window is going: whatever run was on screen ends with it, and a
        # frame still queued from it must not reach a torn-down panel.
        self._end_depth_run()
        super().closeEvent(event)  # type: ignore[arg-type]

    def _stop_workers(self) -> None:
        """Cancel every worker, then wait for each, boundedly. GUI THREAD, on close.

        A capture holding a shorter exposure owes the scanner its 20 ms, and
        the process going away mid-restore is the one ending that cannot finish
        it. So that one worker is given long enough to - the stop, the restore
        in the stream, the quiet boundary and the final readback - and every
        other gets the four seconds it always had. Still bounded: a worker
        that will not stop must not hold the window open forever.
        """
        workers = (self._preview_worker, self._worker, self._previous_stream)
        for worker in workers:
            if worker is not None and worker.isRunning():
                worker.cancel()
        owing = getattr(self, "_exposure_session", None)
        restoring = owing is not None
        unfinished = False
        for worker in workers:
            if worker is not None and worker.isRunning():
                owes = restoring and worker is self._worker
                if owes:
                    LOG.info("waiting for the capture to put the scanner's 20 ms exposure back")
                worker.wait(EXPOSURE_CLOSE_WAIT_MS if owes else 4000)
                if owes and worker.isRunning():
                    unfinished = True
                    LOG.error(
                        "the window closed before the capture could put the scanner's exposure "
                        "back; unplug the scanner and plug it back in before the next capture"
                    )
        if restoring:
            # Whether it finished or not: the capture's endings are queued to
            # a GUI thread that is about to stop running them, so a restoration
            # that failed inside this wait would otherwise never raise the
            # banner, and the next window would not know.
            _remember_unrestored_exposure(owing, still_running=unfinished)


def main(argv: list[str] | None = None) -> int:
    path = configure_logging()
    LOG.info("scanner3d-gui starting; log at %s", path)
    app = QApplication(argv if argv is not None else sys.argv)
    window = ScannerWindow()
    window.show()
    return int(app.exec())


if __name__ == "__main__":
    raise SystemExit(main())
