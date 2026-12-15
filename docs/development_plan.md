# Portable control library roadmap

The goal is a capability-complete, DSP-independent EPTLIB remake with independently composable C objects. Original operations define the baseline whether or not applications called them. Algorithms and mechanisms may improve, but reusable functional scope must not shrink. API/ABI compatibility is not required. Preserve peripheral calculations and data processing; move actual device configuration and I/O responsibility to the consuming application, with no DSP adapter inside the library.

The implemented foundation includes: limiter, ramp, PI, exponential LPF1, biquad LPF/HPF/BPF/Notch, basic sensor conversion, SOGI, standalone FLL, optional SOGI-FLL, two-axis composition example and Clarke/Park transforms. This does not establish full EPTLIB coverage, a published release or MCU qualification. [Validation](validation.md) and [portability](portability.md) retain the measured subset results.

## Specification

- [Capability review](eptlib_capability_review.md): gaps, source evidence and numerical ambiguities.
- [Symbol inventory](eptlib_inventory.csv) and [source manifest](eptlib_source_manifest.csv): all three original variants, including unused public operations and source-only helpers.
- [Target design](remake_design.md): file grouping, precision, composition and numerical/platform boundaries.
- [Execution plan](superpowers/plans/2026-12-15-eptlib-remake.md): dependencies, work units and completion checks.

These repository documents are the current planning authority. The original EPT workspace plan remains reference material. [Numerical contracts](numerical_contract.md) continue to describe implemented behavior until each planned change lands.

## Milestones

Version labels are implementation milestones, not published tags or release dates. The v0.2 numerical foundation is complete: consolidated dual-precision filters, full P/I/D and P/PI/PD/PID, sensor conversion/calibration/NTC/ADC decoding, limits, maps/constants, ramp, frames and angles. All v0.2 inventory entries identify numerical replacements or explicit application acquisition responsibilities. Clang/GCC and precision gates pass as recorded in [portability](portability.md). The v0.3 synchronization/modulation milestone is also complete: independent sequence extraction, optional DSOGI-FLL, basic/SRF/SOGI/DSRF PLL, both SVPWM input forms, third-harmonic injection and timer compare counts. Clang/GCC pass 71/71 tests and F64 OFF passes 45/45. v0.4–v0.5 remain in progress; hardware acquisition is an application boundary, not a claimed host-test result.

| Milestone | Required scope | Exit condition |
| --- | --- | --- |
| v0.2 — Complete numerical foundations | Physically unify filters; P/I/D and P/PI/PD/PID; first/second-order APF/LPF/HPF/BPF/BSF capabilities; F32/F64; limiter variants; integer/real maps/constants; sensor correction/calibration/NTC/ADC value decoding; full frames/angles; retain ramp and SOGI/FLL | Every v0.2 inventory row has replacement and test evidence; individual filter files and `pelib_pi.h/.c` removed; compiler/precision gates pass |
| v0.3 — Synchronization and modulation | Independent sequence extraction, DSOGI-FLL composition, detector-independent PLL, SRF/SOGI/DSRF compositions, SVPWM input forms, third-harmonic injection and timer conversion | Sequence/phase/frequency and six-sector/overmodulation references pass; all F32/F64; public composition examples |
| v0.4 — Reusable converter controls | Buck and buck-boost voltage/current/inductor control; PFC1 reconstruction/CCM/DCM feedforward/current/voltage; PFC3 estimation/dq/current/voltage/decoupling/vector saturation | Library operations, not example-only replacements; independent equations and host plant checks with failure/recovery coverage |
| v0.5 — Portable peripheral values and integration | PWM timing/count/dead-time/phase calculations; ADC decoding, CAN payload and DAC word processing; SPI/I2C timing values; explicit application handoff for every device operation | Host references and boundary checks pass without any SDK; all device-dependent inventory rows have an application contract; no registers, CPU ownership APIs or actual bus I/O in the library |

Dependency order: filter consolidation → precision → complete numerical families → synchronization/modulation → converter composition → portable I/O integration. Timer-count conversion needed by modulation can land in `pelib_pwm` during v0.3. Sensor correction/calibration follows its filter prerequisite; it does not wait for PLL or converter work. One verified behavior change or migration per commit.

## Extension roadmap

These retain the original plan's future topics and separate them from missing baseline capabilities. They are not required for original EPTLIB parity and are not implemented now.

| Extension milestone | Scope | Gate before implementation |
| --- | --- | --- |
| v0.6 — Filters and resonant control | MAF, DC-rejecting SOGI, MSOGI, PR/quasi-PR | Define window/storage, DC estimator, harmonic coupling, resonant bandwidth and stability; test rejection and off-nominal response. Filters remain in `pelib_filter.h/.c`; resonant controllers use `pelib_pid.h/.c` and shared filter primitives |
| v0.7 — Calibration and controller extensions | Nonlinear/temperature calibration beyond NTC; back-calculation, manual/automatic tracking and gain-change behavior where required | Specify calibration domain/data and transition semantics with independent expected results; no runtime framework machinery |
| Application expansion | Standalone boost use case and Buck/Boost/PFC integration examples | Reuse buck-boost operations where complete; use public value APIs. Actual board wiring, SDK and qualification remain consuming-application work |

Automatic offset calibration, PID, APF, SVPWM, PLL and DSRF are baseline requirements above, not optional extension candidates. Sequence extraction is explicitly scheduled for v0.3.

## Completion rules

Specify units, precision, initialization/reset/seeding, finite/domain validation, saturation and failure preservation per family. References must not merely repeat production code or replay defective original arithmetic. Apply [CODE_STYLE.md](../CODE_STYLE.md), isolated public-header checks, SDK-free builds and tests active under `NDEBUG`.

Update inventory replacement/test evidence as implementation lands. Record measured validation only after running checks. Portable library completion does not require a DSP device and does not establish real-device timing or power-stage qualification.
