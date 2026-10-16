# Documentation

Consolidated on 2026-10-15 from about 110 documents into the pages below. Each
one opens with a note saying which originals it absorbed; the originals are
kept unchanged under [archive/](archive/README.md) and are not maintained.
Update these pages in place rather than adding dated checkpoints.

| Document | What it holds |
| --- | --- |
| [status.md](status.md) | Current state in one page: objective, acceptance criteria, scorecard, the 2026-10-15 envelope finding, next steps in order. Start here. |
| [roadmap.md](roadmap.md) | The plan from the 2026-10-15 tree to a baseline and then a working scanner: phases, exit criteria, ground rules, status log. Read after status.md. |
| [code-review-20261015.md](code-review-20261015.md) | The 2026-10-15 read-only review of the 29 days of uncommitted work: gate results, confirmed defects in order, plausible ones, test gaps, what was checked and sound. |
| [capture-guide.md](capture-guide.md) | How to take a capture that will reconstruct: working distance, exposure, background, subject preparation, turntable versus hand-held, reading the log. |
| [hardware.md](hardware.md) | The device as it behaves: USB identity, stream format and units, what the coprocessor does, controls the host can and cannot set, timing and exposure trade-offs, emitter and idle, USB quirks and the safe close sequence, calibration files, firmware status, working envelope. |
| [protocol-archaeology.md](protocol-archaeology.md) | Reference tables for driving the device: transport, extension-unit primitives, DSP ids, SDK vocabulary, owned transfers and their results. |
| [architecture.md](architecture.md) | The package: layers, the main path from capture to export, the registration paths and which entry point uses each, where the tunables live, tests and tools layout. |
| [tracking.md](tracking.md) | Live hand-held tracking, loss and recovery, scanning in pieces, offline joins and joint refinement, the owner's rules, measured limits, what was tried and rejected, open problems. |
| [registration.md](registration.md) | Offline reconstruction: preparation and depth band, the chain pipeline, the turntable model and its refinement, the coherence check, readiness gates, TSDF fusion and export, failure modes against ground truths, current numbers. |
| [depth-processing.md](depth-processing.md) | Per-frame depth facts: units, clip versus envelope, plausibility, fringe-order aliases, incidence and noise, the 20 ms ripple, and where each processing study (temporal, weighted TSDF, completion, surface oracle, shell discriminant) ended. |
| [metric-accuracy.md](metric-accuracy.md) | Dimensional accuracy and calibration: references and their uncertainties, every sensor measurement with its status, the metric correction and what contradicts it, the chronology of attributions and retractions, open items. |
| [reliability-campaign.md](reliability-campaign.md) | The September 2026 tracker campaign (M1 to M27 and the experiments around it): every experiment, its outcome and evidence root, the lessons, superseded claims. |

Evidence for every number lives outside git under `/home/ben/scans/` and is
cited by directory name. A clone does not carry it.
