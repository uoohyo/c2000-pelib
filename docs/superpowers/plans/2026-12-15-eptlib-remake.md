# EPTLIB capability restoration plan

**Status:** implementation in progress; filter consolidation and precision infrastructure complete.

**Goal:** Restore all reusable capabilities of the three audited EPTLIB variants, including unused functions, and consolidate every filter implementation into one file pair while preserving independent objects.

**Architecture:** DSP-independent numerical/value-processing `pelib`, application-owned scheduling/hardware; family files, F32/F64 APIs and explicit public lifecycles.

**Tech stack:** C11, CMake/CTest, GCC/Clang, pinned clang-format, Python reference tooling, SDK-free host validation; target-toolchain checks only when integrating an application.

**Specification:** [Review](../../eptlib_capability_review.md), [inventory](../../eptlib_inventory.csv), [design](../../remake_design.md), [roadmap](../../development_plan.md), [code style](../../../CODE_STYLE.md).

**Global constraints:** Original sources are read-only. No usage-based pruning, duplicate algorithms, forwarding filter headers, generic HAL, allocation or hidden mutable globals. Preserve unrelated user changes, especially `.cproject`. English documents/comments. Main-branch commits follow the authorized project workflow, one verified work unit at a time, with one gitmoji and an English imperative title.

**Review focus:** All variants and precisions, physical units, independent primitives, signed gain and saturation, actual filter order, transaction boundaries, complete file deletion/caller migration, honest hardware qualification.

## Work sequence

Use [numerical foundations](2026-12-15-eptlib-numerical-foundations.md) for immediate implementation and [compositions/I/O boundaries](2026-12-15-eptlib-compositions-and-io.md) for subsequent milestones.

| Order | Work unit | Dependency | Deliverable and verification |
| --- | --- | --- | --- |
| 1 | Filter consolidation (complete) | Current baseline | Move all SOGI/FLL/composition declarations and code; delete six files; existing tests and family-header consumers pass |
| 2 | Precision infrastructure (complete) | Consolidation | F32/F64 format/build contract; enabled/disabled F64 header/link checks |
| 3 | Complete filters | Precision | First-order/APF and band design coverage; both precisions; retain SOGI/FLL; independent gain/phase/stability checks |
| 4 | Complete sensors | Filters | Correction, offset calibration, NTC and signed ADC decoding; external acquisition |
| 5 | Complete controllers | Filters/precision | Move PI; independent terms and all controller combinations, bounds and seeds; transition/saturation tests |
| 6 | Limits/utilities/ramp precision | Precision | One-sided limits, wrapping, typed maps/constants and F64 ramp; extreme-domain checks |
| 7 | Frames/angles | Limits/precision | Line/two-line, normalization, angle operations, F64 and sequence-frame transforms |
| 8 | v0.2 closure | 1–7 | Foundation inventory mapped to APIs/tests; full host matrix and accurate current-behavior docs |
| 9 | Sequence tracking and PLL | v0.2 | Extraction, DSOGI-FLL, basic/SRF/SOGI/DSRF PLL; signed-sequence and phase tests |
| 10 | Modulation | Frames/limits | SVPWM forms, third-harmonic injection and count conversion; all sectors/overmodulation |
| 11 | v0.3 closure | 9–10 | Both precisions; synchronization/modulation acceptance and public examples |
| 12 | Buck / buck-boost | Controllers/limits | Separate outer/inner/feedforward/duty operations and mode handling |
| 13 | PFC3 / PFC1 | Controllers/filters/frames | Estimation, decoupling, reconstruction, feedforward, current/voltage loops |
| 14 | v0.4 closure | 12–13 | Equation/averaged-plant tests, public examples and converter inventory mapping |
| 15 | Portable peripheral values | Numerical modules | PWM timing/dead-time/phase, typed samples, CAN/DAC/ADC words and bus timing; no SDK |
| 16 | v0.5 closure | Portable value APIs | Host references, all device operations assigned to explicit application contracts, full SDK-free build checks |

Do not move baseline capabilities into extension milestones to make a stage appear complete. Resolve equation/domain ambiguities with documented decisions and tests while retaining their inventory rows.

## Implementation cycle

1. Read the family declarations, sources, callers and inventory. Check Git status and preserve unrelated edits.
2. Specify the public contract and independent tests. For new behavior, demonstrate a failing test for the absent/incorrect behavior. A file-only migration establishes and retains a passing baseline instead.
3. Implement the complete behavior in its designated files. Update callers, tests, fixtures/generators, build lists, standalone commands and exports together.
4. Run focused checks, then the required milestone checks. Fix failures; do not loosen tolerances merely to accept output.
5. Add replacement API/test evidence to inventory rows, update current-behavior docs, inspect the staged diff and commit. Push completed units under existing authorization. Never stage unrelated `.cproject` changes.

## Host validation gates

Use separate build directories per compiler, precision setting and sanitizer. The current baseline has 24 CTest cases; new work increases the count, so completion is not tied to a fixed test total.

```sh
cmake -S . -B build/remake-debug -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build/remake-debug --parallel
ctest --test-dir build/remake-debug --output-on-failure
cmake --build build/remake-debug --target format-check
cmake -S . -B build/remake-release -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/remake-release --parallel
ctest --test-dir build/remake-release --output-on-failure
python3 tools/check_core_dependencies.py
cmake -S . -B build/remake-core -DBUILD_TESTING=OFF
cmake --build build/remake-core --parallel
```

After implementing the precision option, repeat core/header checks with `PELIB_ENABLE_F64` OFF and ON. At milestone closure run GCC/Clang Debug/Release and Clang ASan/UBSan using [portability](../../portability.md). Verify compiler identity; Apple's `gcc` alias is not another compiler. Core-only builds must discover neither Python nor an SDK.

Retain invalid-input, overflow, reset/reinit, instance independence and failure-preservation tests. Add analytical invariants and independent references. F64 needs exact analytical cases or greater-precision offline references, not F32 outputs cast to double. Checks remain active under `NDEBUG`.

Run the pinned formatter for changed C/H files and review naming, Doxygen and units separately. Compile public headers twice in isolation and link minimal family-header consumers. Tests must not require the original EPT source tree.

## Completion evidence and device boundary

Every inventory function/type/macro/enum value needs a destination. Multiple names may map to one correct primitive when the entire capability remains available; document that mapping. Source-only helpers need a named reusable or internal role, not a duplicate public symbol for each original name.

Mechanism and logic improvements must retain reusable functional scope. Remove DSP register/SDK/CPU dependencies rather than replacing them with wrappers. Preserve device-related calculations and encoding as public value operations. Record actual acquisition, register configuration, interrupts and transport as application responsibilities for every affected inventory row. A library milestone must be completable without selecting a DSP or board; later application qualification needs actual hardware and cannot be inferred from host tests.

Planning completion covers the review, inventory/manifest, design, roadmap and execution plans. It makes no claim that missing algorithms or file cleanup are already implemented.
