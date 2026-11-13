"""``scanner3d reconstruct``: the joint refinement's switch and record, and frames left out.

Driven through :func:`scanner3d.cli.main` over a folder of real sphere frames,
with :func:`scanner3d.pipeline.reconstruct_sweep` stood in for so that what is
under test is the command: that ``--no-joint-refinement`` reaches the
registration, that its record reaches the report, and that a registration
which left a frame out is never paired one pose per frame - the coherence
check, the readiness gates and ``--poses-out`` all take the placed frames, by
their positions, and ``--poses-out`` names each pose's frame.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Final

import pytest

from scanner3d import coherence, pipeline, reconstruction_readiness
from scanner3d.cli import DEPTH_SCALE_METRES, main
from scanner3d.errors import EXIT_CODES, DoctorStatus
from scanner3d.geometry import Point, Rigid, rotation_about_axis
from scanner3d.joint_refinement import JointRefinement, skipped
from scanner3d.pipeline import DroppedFrame, SweepReconstruction
from scanner3d.simulate import FACTORY_INTRINSICS, Sphere, render
from scanner3d.tracking import TRACK_DISAGREEMENT_TYPE

_CENTRE: Final = (0.0, 0.0, 120.0)
_STEP_RADIANS: Final = 0.30


def capture_of(tmp_path: Path, frames: int) -> Path:
    """A folder of real, identical frames of one sphere."""
    frames_dir = tmp_path / "capture"
    frames_dir.mkdir()
    raw = render(
        [Sphere(centre=_CENTRE, radius=20.0)],
        intrinsics=FACTORY_INTRINSICS,
        depth_scale=DEPTH_SCALE_METRES,
    ).raw
    for index in range(frames):
        (frames_dir / f"frame_{index:04d}.raw").write_bytes(raw)
    return frames_dir


def _turned(index: int) -> Rigid:
    return rotation_about_axis((0.0, 1.0, 0.0), _STEP_RADIANS * index, through=_CENTRE)


def _registration(
    calls: list[dict[str, object]],
    *,
    dropped: Sequence[int] = (),
    refinement: JointRefinement | None = None,
) -> Callable[..., SweepReconstruction]:
    """A stand-in registration that places every frame but ``dropped``, turning about the sphere."""

    def run(clouds: Sequence[Sequence[Point]], **kwargs: object) -> SweepReconstruction:
        calls.append({"frames": len(clouds), **kwargs})
        placed = tuple(k for k in range(len(clouds)) if k not in dropped)
        return SweepReconstruction(
            poses=tuple(_turned(k) for k in placed),
            frames=len(clouds),
            revisits_found=0,
            chained_score=None,
            optimised_score=None,
            optimised=False,
            converged=False,
            limitations=("a synthetic registration",),
            placed=placed,
            dropped=tuple(
                DroppedFrame(
                    k,
                    TRACK_DISAGREEMENT_TYPE,
                    "tracking refused this frame: the references put it 5.9 mm apart",
                    {"accepted": False, "failure_type": TRACK_DISAGREEMENT_TYPE},
                )
                for k in dropped
            ),
            joint_refinement=refinement or skipped("a synthetic reason", len(placed)),
        )

    return run


def test_no_joint_refinement_reaches_the_registration_and_the_default_asks_for_it(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir = capture_of(tmp_path, frames=4)
    calls: list[dict[str, object]] = []
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration(calls))

    assert main(["reconstruct", str(frames_dir), "--no-turntable"]) == 0
    assert main(["reconstruct", str(frames_dir), "--no-turntable", "--no-joint-refinement"]) == 0

    assert [call["joint_refinement"] for call in calls] == [True, False]
    assert "--no-joint-refinement" not in capsys.readouterr().err


def test_dense_fit_hands_the_registration_each_frames_image_and_the_default_hands_none(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    pytest.importorskip("scipy")
    from scanner3d.dense_fit import DenseFrame

    frames_dir = capture_of(tmp_path, frames=4)
    calls: list[dict[str, object]] = []
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration(calls))

    assert main(["reconstruct", str(frames_dir), "--no-turntable", "--json"]) == 0
    assert "dense_fit" not in json.loads(capsys.readouterr().out)["registration"]
    assert main(["reconstruct", str(frames_dir), "--no-turntable", "--dense-fit", "--json"]) == 0
    assert json.loads(capsys.readouterr().out)["registration"]["dense_fit"] is True

    assert calls[0]["dense_frame"] is None
    image = calls[1]["dense_frame"]
    assert callable(image)
    assert isinstance(image(3), DenseFrame)


def test_dense_fit_on_gpu_is_asked_for_recorded_and_given_back(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    pytest.importorskip("scipy")
    from scanner3d import dense_fit, dense_gpu

    frames_dir = capture_of(tmp_path, frames=4)
    during: list[str] = []

    def registration(*_args: object, **_kwargs: object) -> object:
        during.append(dense_fit.fit_on())
        return _registration([])(*_args, **_kwargs)

    monkeypatch.setattr(pipeline, "reconstruct_sweep", registration)
    asked = ["reconstruct", str(frames_dir), "--no-turntable", "--dense-fit", "--json"]

    assert main(asked) == 0
    assert json.loads(capsys.readouterr().out)["registration"]["dense_fit_on"] == "cpu"

    monkeypatch.setattr(dense_gpu, "GpuFit", object)  # a GPU that is there
    assert main([*asked, "--dense-fit-on", "gpu"]) == 0
    assert json.loads(capsys.readouterr().out)["registration"]["dense_fit_on"] == "gpu"
    assert dense_fit.fit_on() == "cpu"

    def no_gpu() -> None:
        raise RuntimeError("refusing a software renderer: llvmpipe")

    monkeypatch.setattr(dense_gpu, "GpuFit", no_gpu)
    assert main([*asked[:-1], "--dense-fit-on", "gpu"]) == 0
    assert "the fits stay on the CPU: no GPU to fit on: refusing a software" in (
        capsys.readouterr().err
    )
    assert during == ["cpu", "gpu", "cpu"]


def test_the_refinement_record_reaches_the_report_and_the_registration_block(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir = capture_of(tmp_path, frames=4)
    calls: list[dict[str, object]] = []
    refinement = skipped("it was not requested", 4)
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration(calls, refinement=refinement))

    assert main(["reconstruct", str(frames_dir), "--no-turntable", "--json"]) == 0

    payload = json.loads(capsys.readouterr().out)
    assert payload["joint_refinement"] == refinement.as_dict()
    assert payload["registration"]["registration"] == "frame-by-frame"
    assert payload["registration"]["joint_refinement"] == refinement.as_dict()
    assert "dropped_frames" not in payload
    assert "dropped_frames" not in payload["registration"]


def test_a_frame_the_registration_left_out_is_used_by_nothing_and_named_everywhere(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir = capture_of(tmp_path, frames=6)
    calls: list[dict[str, object]] = []
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration(calls, dropped=(2,)))
    judged: list[tuple[int, int]] = []
    real_coherence = coherence.check_coherence

    def spy_coherence(frames, poses, **kwargs):
        judged.append((len(frames), len(poses)))
        return real_coherence(frames, poses, **kwargs)

    gated: list[tuple[int, int]] = []
    real_readiness = reconstruction_readiness.evaluate_readiness

    def spy_readiness(frames_dir, clouds, poses, **kwargs):
        gated.append((len(clouds), len(poses)))
        return real_readiness(frames_dir, clouds, poses, **kwargs)

    monkeypatch.setattr(coherence, "check_coherence", spy_coherence)
    monkeypatch.setattr(reconstruction_readiness, "evaluate_readiness", spy_readiness)
    poses_out = tmp_path / "poses.json"

    code = main(["reconstruct", str(frames_dir), "--no-turntable", "--poses-out", str(poses_out)])
    out = capsys.readouterr()

    assert code == 0, out.err
    # Five placed frames, five poses, everywhere.
    assert judged == [(5, 5)]
    assert gated == [(5, 5)]
    written = json.loads(poses_out.read_text())
    assert [entry["frame"] for entry in written] == [0, 1, 3, 4, 5]
    assert [Path(entry["path"]).name for entry in written] == [
        "frame_0000.raw",
        "frame_0001.raw",
        "frame_0003.raw",
        "frame_0004.raw",
        "frame_0005.raw",
    ]
    assert written[2]["rotation"] == [list(row) for row in _turned(3).rotation]
    # Said plainly, in the text a person reads.
    assert "placed 5 of 6 frames; 1 could not be placed and were left out: 2" in out.out
    assert "placed 5 of 6 frames" in out.err


def test_the_json_names_the_frame_left_out_and_why(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir = capture_of(tmp_path, frames=6)
    calls: list[dict[str, object]] = []
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration(calls, dropped=(2,)))

    assert main(["reconstruct", str(frames_dir), "--no-turntable", "--json"]) == 0

    payload = json.loads(capsys.readouterr().out)
    assert payload["frames"] == 6
    assert payload["placed_frames"] == [0, 1, 3, 4, 5]
    (dropped,) = payload["dropped_frames"]
    assert dropped["frame"] == 2
    assert dropped["failure_type"] == TRACK_DISAGREEMENT_TYPE
    assert dropped["decision"]["accepted"] is False
    (named,) = payload["registration"]["dropped_frames"]
    assert Path(named["path"]).name == "frame_0002.raw"
    assert named["message"].startswith("tracking refused this frame")
    assert payload["registration"]["placed_frames"] == 5


def _judged(agreement: float) -> Callable[..., coherence.CoherenceReport]:
    """A stand-in coherence check that returns one period pair at ``agreement``."""

    def check(frames, poses, **kwargs) -> coherence.CoherenceReport:
        return coherence.CoherenceReport(
            period=3,
            tolerance=1.5,
            required_agreement=0.75,
            pairs=(coherence.PeriodPair(0, 3, 3, 0.0, agreement),),
        )

    return check


def test_an_incoherent_registration_is_refused_and_nothing_is_written(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir = capture_of(tmp_path, frames=6)
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration([]))
    monkeypatch.setattr(coherence, "check_coherence", _judged(0.4))
    poses_out = tmp_path / "poses.json"
    json_out = tmp_path / "reconstruct.json"

    code = main(
        [
            "reconstruct",
            str(frames_dir),
            "--no-turntable",
            "--poses-out",
            str(poses_out),
            "--json-out",
            str(json_out),
        ]
    )
    err = capsys.readouterr().err

    assert code == EXIT_CODES[DoctorStatus.UNSUPPORTED_MODE]
    assert "RECONSTRUCTION REFUSED" in err
    assert coherence.INCOHERENT_ADVICE in err
    assert not poses_out.exists()
    payload = json.loads(json_out.read_text())
    assert payload["coherence"]["coherent"] is False
    assert payload["command"]["refused"] is True
    assert payload["command"]["refused_by"] == "coherence"
    assert payload["command"]["exported"] is False


def test_a_coherent_registration_is_not_refused(
    tmp_path: Path, monkeypatch, capsys: pytest.CaptureFixture[str]
) -> None:
    frames_dir = capture_of(tmp_path, frames=6)
    monkeypatch.setattr(pipeline, "reconstruct_sweep", _registration([]))
    monkeypatch.setattr(coherence, "check_coherence", _judged(0.95))
    poses_out = tmp_path / "poses.json"

    code = main(["reconstruct", str(frames_dir), "--no-turntable", "--poses-out", str(poses_out)])

    assert code == 0, capsys.readouterr().err
    assert poses_out.exists()
