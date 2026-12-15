# Composition and portable I/O implementation plan

**Goal:** Complete v0.3–v0.5 capabilities after the numerical foundation, retaining independently callable synchronization, modulation, converter and device-independent value-processing operations; actual device operations remain application responsibilities.

**Architecture / tech stack:** C11 numerical families with F32/F64, CMake/CTest, Python offline references, SDK-free PWM/bus calculations and value codecs, explicit application I/O contracts.

**Specification:** [Design](../../remake_design.md), [inventory](../../eptlib_inventory.csv), [parent plan](2026-12-15-eptlib-remake.md). Apply the parent's constraints, commit cycle and host gates throughout.

**Review focus:** Sequence signs, PLL/FLL independence, sample order, saturation, converter domains, CPU ownership, wire encoding and measured target evidence. No hardware register API is implemented in the library.

## Sequence extraction and tracking

Modify only `control_filter.h/.c` for filter-family production work. Extend `examples/frequency_tracking.h/.c` and `tests/test_frequency_tracking.c`; add `tests/test_sequence.c`, `tests/test_sequence_f64.c` and deterministic sequence fixtures under `tests/reference/` using `tools/generate_sequence_reference.py`. Register new tests and F64 paths in CMake.

Expose `extractSequenceF32` and F64: two SOGI value outputs in, a positive/negative stationary-vector pair out, returning `CONTROL_STATUS`. Use the four equations in the design and test their lagging-quadrature convention before any frequency adaptation. This operation owns no state or frequency tracker. Use `f32SequenceOutput` with `stPositive` and `stNegative`; frame types come from the independent frame header, which must not include filters.

Provide an optional `f32DsogiFllState`/F64 composition with init/reset/step and configuration owning two SOGIs and one FLL. Its implementation calls public primitives. Keep application-owned composition equally usable; no mandatory combined type or hidden detector normalization. Preserve the existing mean-of-axis detector contract and define whether the sequence output reflects current pre-retune coefficients (it must).

Checks: pure positive and negative rotations; 30% negative sequence; reconstruction of both axes; zero input and DC offset; amplitude/frequency steps; individual-axis retuning failure; complete rollback; reset to initial common frequency. Reuse the current 50→55→50 and 60→65→60 Hz tracking scenarios and ±0.1 Hz after one second where the same detector/configuration applies. Add sequence amplitude/error budgets separately; do not infer DC rejection from basic SOGI.

Commits: stateless extraction and tests; optional DSOGI-FLL and public composition example.

## PLL family

Add `include/control/control_pll.h`, `source/control_pll.c`, `tests/test_pll.c`, `test_dsrf_pll.c`, F64 cases, `tools/generate_pll_reference.py`, fixtures and CMake/header entries. Extend `control_frame` only for missing public sequence-frame operations; all LPFs/SOGIs remain in `control_filter`.

Basic types: `f32PllConfig` contains nominal/min/max frequency, Ts, PI config, frequency-filter cutoff and initial angle; `f32PllState` owns controller/filter/angle states; `f32PllOutput` returns radian phase and Hz. Provide `initPllF32`, `resetPllF32`, `stepPllF32(state, detectorError, output)` and F64. Frequency correction and nominal frequency are explicitly different quantities. Bounds constrain the integrator/controller appropriately; no embedded 60 Hz constant.

Provide `initSrfPllF32`, `stepSrfPllF32`, `resetSrfPllF32`; equivalent SOGI-PLL and DSRF-PLL families and F64. SRF/DSRF accept stationary-vector values; SOGI-PLL accepts one scalar. Phase detectors use public transforms. DSRF maintains positive/negative LPF state, decouples using the previous filtered opposite sequence, updates all four filters, then advances the basic loop. Make sequence cutoff and detector normalization threshold configuration. Return sequence values needed by callers rather than hiding them in private state.

Specify the low-amplitude policy before coding: below the configured detector-normalization threshold, hold frequency correction and advance phase at the last valid frequency; reject invalid signals with full rollback. This is not a lock/protection assertion. Reset clears filter/controller histories and restores configured initial frequency/angle together.

Checks: independently computed phase error, equilibrium at 50/60 Hz, phase and frequency steps, negative sequence/unbalance, voltage sag/loss/restart, detector denominator threshold, large finite inputs, bounds/reset/rollback. For the published nominal normalized-input fixture, require frequency error ≤0.1 Hz and phase error ≤1 degree by 1.5 seconds after each transition; explicitly record tuning, Ts and disturbance magnitude. Use separate acceptance envelopes for disturbed inputs. Host synchronization does not imply plant stability.

Commit basic loop, SRF/SOGI compositions, and DSRF composition separately with focused tests.

## Modulation

Add `control_svpwm.h/.c`, `tests/test_svpwm.c`, F64 cases, `tools/generate_svpwm_reference.py`, fixtures and build/header entries. Use frame and limit public APIs.

Provide `spaceVectorStationaryF32(stationary, dcLink, dutyOut)` and `spaceVectorRotatingF32(rotating, angleRad, dcLink, dutyOut)` with F64 counterparts and `CONTROL_STATUS`. Inputs are physical voltage values; output is `f32Duty3`/F64 with normalized phase duties and a saturation indication. Zero vector yields centered duties. The rotating form converts the complete vector before sector selection. Provide `thirdHarmonicInjectionF32/F64` as a separate specified operation and `dutyToCompareF32/F64` in `control_pwm.h/.c`, taking explicit timer period and checked unsigned compare outputs. Introduce that family and its header/build entries in this unit; the v0.5 work extends it.

Define the injection equation, amplitude convention and linear modulation range in `numerical_contract.md` before implementation. Do not use the original empirical coefficients as the reference. Use a single original dwell sum to normalize overmodulation; duties must remain finite in `[0,1]`. Specify nearest-count rounding with endpoint saturation; reject zero period or invalid DC link. No integer conversion precedes validation.

Checks: six sector interiors/boundaries, zero/negative vector directions, nonzero d and q, rotating/stationary equivalence, line-voltage reconstruction in the linear range, overmodulation at multiple angles, count endpoints/max period, injection common-mode cancellation from line voltages, precision and rollback. Close v0.3 with the full host matrix and all corresponding inventory rows mapped.

## Buck and buck-boost controls

Add `control_buck.h/.c`, `control_buckboost.h/.c`, `tests/test_buck.c`, `test_buckboost.c`, F64 cases and CMake/header entries. Add `examples/converter_control.h/.c` and an integration test. Use public PID/filter/limit operations without direct nested-state writes.

Expose voltage, aggregate-current and inductor-current config/state families using equipment naming such as `BUCK_IND_CURR_CTRL_F32`. Each has init/reset and step operations. Preserve phase-count scaling and separately callable feedback and duty steps: `stepBuckInductorCurrentF32` takes command/measurement/input voltage and produces a voltage correction; `computeBuckDutyF32` combines that correction with output/input voltages and configured duty bounds. F64 mirrors the contract. A combined convenience step must use those same public operations.

For buck-boost, return a value structure containing mode, buck duty, boost duty and ADC sampling-duty recommendation. Define the equality case at the mode boundary and use the audited intended buck/boost equations with explicit domains. Controller and integral bounds that depend on input voltage are updated through a public validated controller-bound operation; implement it in `control_pid`, with transactional state handling, rather than modifying nested fields. Positive phase count and input voltage are mandatory.

Checks: exact outer-loop scaling for one/multiple phases; zero-error feedforward; duty endpoints; input/output voltage sweeps; buck/boost boundary from both directions; invalid input voltage; controller/output saturation and recovery; separate versus combined-step equivalence; both precisions and reset/rollback. Offline averaged-plant scenarios must include their plant parameters and stability assumptions. Example success is not hardware qualification.

Commit each converter family independently, then its integration scenario.

## PFC families

Add `control_pfc_3p.h/.c`, `control_pfc_1p.h/.c`, `tests/test_pfc_3p.c`, `test_pfc_1p.c`, F64 cases and CMake/header entries. Add `tools/generate_converter_reference.py` for equation and averaged-plant fixtures; extend the converter example through public operations.

| Public operation family | Explicit inputs/configuration | Outputs and acceptance |
| --- | --- | --- |
| `init/reset/stepPfc3CurrentEstimatorF32/F64` | Ts, derivative/LPF tuning; DC voltage, filtered DC/grid d voltage, d current, grid-present state | Estimated load/converter current and filtered result; test grid-present/lost transitions and energy-balance reference |
| `init/reset/stepPfc3CurrentCtrlF32/F64` | d/q L/R, configured coefficient, PI configs and limits; commands/measurements, grid voltage, DC link and angular frequency | d/q voltage and saturation indication; verify cross-coupling signs, feedforward, radial limit `Vdc/sqrt(3)` and zero magnitude |
| `init/reset/stepPfc3VoltageCtrlF32/F64` | PI and output bounds; DC command/measurement, filtered DC, estimated load current and grid d voltage | d-current command plus explicit q policy; verify power feedforward and invalid denominator behavior |
| `init/reset/reconstructPfc1CurrentF32/F64` | L, Ts; current command, two sampled currents, grid magnitude/angle, DC voltage and applied duty | Average current, CCM/DCM quantities and feedforward; test both conduction domains and their boundary |
| `stepPfc1CurrentCtrlF32/F64` | Command, reconstructed current/feedforward and PI config/state | Limited duty; independent of acquisition timing; compare staged and composed operation |
| `init/reset/stepPfc1VoltageCtrlF32/F64` | PI/bounds, command and measured DC voltage | Limited current command; saturation/recovery/reference checks |

Use explicit value/config/state types for these signatures and document physical units before coding. Arm/group structures in the inventory map to typed application-facing values; device handles stay outside the numerical module. Replace hidden nominal frequency and hard-coded cutoffs with config. Validate all denominator, square-root and finite domains before committing any state. Distinguish saturation success from invalid input or numerical failure.

Checks must cover nonzero d/q commands, both current directions where the selected physical domain permits them, feedforward disabled/zero coefficient, DC/grid collapse, grid restoration, phase-count/arm independence, CCM/DCM transitions, tuning/reset, multi-step rollback and both precisions. Validate equations separately from the averaged plant. Close v0.4 only after every Buck/BuckBoost/PFC row has API and test evidence.

## Portable peripheral calculations and data processing

Extend `control_pwm.h/.c`; add `control_io.h/.c`, `tests/test_pwm.c`, `tests/test_io.c`, `docs/io_integration.md` and `examples/io_values.h/.c` with an integration test. Update CMake source/header/test entries. Do not add a TI adapter target, SDK include, peripheral register or CPU-specific source. The numerical library remains the only required build target.

Read each device-dependent inventory row and extract the reusable calculation or data operation before assigning the hardware action to the application. The `boundary` column distinguishes portable numerical operations, mixed value/transport behavior and application device bindings. Names that only select a CPU or access registers have no library wrapper; their application responsibility remains recorded. This is removal of DSP dependence, not permission to omit their reusable surrounding calculations.

| Portable operation | Required value contract | Application responsibility |
| --- | --- | --- |
| PWM period/frequency | Timer clock Hz, requested frequency, up or up/down cycle convention, allowed count range; return achieved frequency and period | Clock tree/divider selection and period-register write |
| PWM duty/dead time/phase | Duty or explicit count; rise/fall seconds, phase radians and timer clock/count period; return bounded compare/dead-time/phase counts and compensation result | Register polarity/action qualifiers, shadow load, SOC A/B, ISR, sync, counter freeze/start |
| SPI/I2C timing | Caller-supplied peripheral clock and explicit integer divider/count constraints; compute achieved rate and high/low counts without register encodings | Device-specific divider encoding/limits, pins, master/mode/TALK, FIFO, reads/writes and CPU ownership |
| CAN payload | Pack/unpack an explicit eight-octet payload from/to `uint64_t`, with named byte order; octet elements use a type supported on non-eight-bit-byte targets | Bit timing, message object/frame/flags, initialization/start and transport |
| DAC samples/words | Signed/unsigned 16/32/64 and F32/F64 values, four independent channel configs, input bounds and 12-bit codes; encode documented command/channel fields into transport words | Sample acquisition, SPI/chip selects and bounded transfer completion |
| External ADC words | Explicit received word values/order, valid bit count and alignment; reconstruct signed code and pass it to `control_sensor` | Conversion/ready GPIO, word transfers, stale-data handling and transport recovery |
| DSP ADC samples | Decoded scalar/code plus scale/offset/correction and calibration state | SOC/channel/window/trigger configuration, readiness and register read |

Define precise value APIs before implementation: `computePwmPeriodF32/F64`, `computePwmDeadTimeF32/F64`, `computePwmPhaseF32/F64`, existing `dutyToCompareF32/F64`, `compensatePwmDutyF32/F64`, `computeSpiClock`, `computeI2cTiming`, `packCanPayload`, `unpackCanPayload`, `encodeDac12Word` and `decodeSerialAdc18`. Return `CONTROL_STATUS` and preserve outputs on failure. Timing structs contain physical values and count constraints, not register addresses, SDK types or fake device handles. Each operation accepts only the constraints needed by its actual calculation; do not build a universal timer/bus framework.

For PWM calculations, document count-versus-register-offset convention and up/down endpoints explicitly. Original dead-time compensation modes must map to named mathematical operations with direction and saturation tests. The application supplies device limits. Define achieved-rate error and rounding rules rather than claiming every requested frequency is exactly representable.

For SPI/I2C, use explicit divisor/count semantics supplied by the application, not hard-coded C2000 register formulas disguised as portable algorithms. Validate known clock/rate examples and unattainable requests. Pure device settings that have no numerical transform are documented handoff values, not no-op functions.

For DAC, retain typed conversion and four independent channels without untyped pointer capture. Validate signed/unsigned 64-bit endpoints without conversion through F32. Document command-word format and distinguish it from generic numerical quantization. For external ADC, verify source protocol word ordering and bit placement, then implement masks/shifts; never depend on C union/bit-field layout. The original two-channel object only supports two indices even though its enum lists four: reject unsupported indices and document that distinction.

Checks: min/max period, both count modes, zero/negative/out-of-range times/frequencies, compensation signs, duty/phase wrapping and limits, unattainable bus rates, all CAN octet positions including high bits, round-trip payload packing, DAC code/channel/type extrema, ADC negative/zero/positive extrema and malformed words, both numeric precisions and output preservation. Add a host-only end-to-end example from synthetic received words through sensor/control/modulation to transmit words; actual transport remains outside it.

Commit PWM calculations, bus timing, payload/DAC/ADC processing, and integration contract as separately verified units. Reuse existing mapping/decoding operations instead of implementing them again.

## DSP-independence and closure

Run the full host matrix with the EPT tree and any TI SDK absent from include/search paths. Compile every public header independently and link minimal value-processing consumers. Extend dependency-scanner tests for newly encountered register/SDK spellings without weakening its numerical-core boundary. Inspect the complete source and exported symbols for TI types, intrinsics, registers, CPU ownership and actual bus/device access.

The integration document must map every original hardware operation to its application responsibilities: clocks/pins, action/trigger/interrupt routing, ownership, initialization/start/stop, acquisition validity, transfer completion and recovery. Mixed functions must identify both the portable replacement and the external action. No inventory row disappears because its source mentions a peripheral.

Close v0.5 when the portable calculations/codecs and integration example pass, the inventory is fully mapped and no DSP dependence remains. A DSP board, SDK or flashing operation is not required for this gate. Physical timing, protection and power-stage qualification remain separate consuming-application work; never report them as established by host tests.
