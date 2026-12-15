# EPTLIB capability review

Review date: 2026-12-15. Implementation baseline: `6f32f0d`.

The current library is a validated subset, not a capability-complete EPTLIB remake. Feature selection must use the original library's available operations, including operations with no application callers. API and ABI compatibility are not required; capability coverage is required. Mechanisms and logic may improve, but reusable functional scope must not shrink. DSP register/SDK/CPU dependencies are removed. A portable feature remains incomplete until its replacement, tests and integration are present; actual device operations are mapped explicitly to the consuming application.

## Evidence and coverage

The source baseline is the `EPT/LIBRARY/` tree in the EPT workspace associated with `docs/superpowers/plans/2026-12-15-portable-control-library.md`. The reference tree is read-only and is not distributed with this repository.

| Evidence label | Path relative to `EPT/LIBRARY/` | Headers / sources | Declared functions |
| --- | --- | --- | --- |
| D-CPU1 | `TMS320F28377D/CCS/EPTLIB_28377D/EPTLIB_CPU1/` | 20 / 20 | 310 |
| D-CPU2 | `TMS320F28377D/CCS/EPTLIB_28377D/EPTLIB_CPU2/` | 20 / 20 | 304 |
| S-CPU1 | `TMS320F28377S/CCS/EPTLIB_28377S/EPTLIB_CPU1/` | 21 / 21 | 323 |

[The inventory](eptlib_inventory.csv) contains the union: **328 declared function names**, **23 additional source-defined helper names**, **94 named types**, **123 non-guard macros**, and **21 enum values**. Each row records its variants, source locations, destination family, milestone and portability boundary. [The manifest](eptlib_source_manifest.csv) records SHA-256 hashes for all 122 custom header/source files. Counts describe symbols, not independent features or a completion percentage. Types and macros are capability evidence; their original names/layouts are not mandatory exports.

All custom `include/` and `source/` files in these three variants were inventoried. TI support trees, generated builds, IDE metadata, and application call sites are not the capability baseline. Source-only helpers are tracked so that reusable term processing and sequence decoupling do not disappear behind header-only accounting. Full numerical qualification remains implementation-stage work. Actual peripheral configuration and I/O are application responsibilities, not DSP adapter deliverables in this library.

D-CPU2 omits six CPU1 operations: five peripheral-ownership setters and `initPwmSync`. S-CPU1 omits those five ownership setters and adds 18 single-phase PFC functions. Other observed numerical differences include intrinsic versus ordinary division and `logl` versus `log` in CPU2 NTC conversion. They require precision validation, not separate duplicate numerical cores.

## Capability matrix

In this table, `pelib_*.h/.c` means the matching public header under `include/pelib/` and implementation under `source/`. Every numerical family below requires F32 and F64 coverage. Existing F32 behavior is only credited where its contract matches the capability; there is currently no public F64 family.

| Family and original evidence | Current coverage and gap | Required destination / milestone |
| --- | --- | --- |
| `ept_cpu1_filter.h`: 1st APF/LPF/HPF, band-pass/stop; 2nd APF/LPF/HPF, band-pass/stop; reset/run | F32 exponential LPF1 and biquad LPF/HPF/BPF/Notch exist. APF1/APF2, HPF1, bilinear LPF1, band-edge design and all F64 are absent. “1st” band APIs already use two delays; names cannot define actual order. | `pelib_filter.h/.c`, v0.2; distinguish exponential and bilinear LPF contracts, provide center/Q and edge specifications |
| `ept_cpu1_pid.h` and term functions in `.c`: P/I/D terms, P/PI/PD/PID, gain/correction, state clearing | Only F32 PI with conditional integration and final output limits. No P/PD/PID, independent I/D, derivative policy, gain/correction, independent integral bounds, or F64. | `pelib_pid.h/.c`, v0.2; migrate and delete `pelib_pi.h/.c` |
| `ept_cpu1_limiter.h`: bounded, upper-only, lower-only, range wrapping | Only bounded F32 clamp. Wrapping is not saturation. | `pelib_limit.h/.c`, v0.2; complete wrap semantics and F64 |
| `ept_cpu1_util.h`: signed/unsigned 16/32-bit maps, F32/F64 maps, numerical constants and type tags | No public map family or constant set. Sensor scale alone is not a replacement for integer maps. | `pelib_util.h/.c`, v0.2; named constants, checked mapping, typed sample conversion |
| `ept_cpu1_frame.h`: zero construction, phase/line/two-line conversions, Clarke/Park inverses, magnitude/normalization, angle step/compensation/half-range, sin/cos and double angle | F32 Clarke/Park/inverses with zero sequence only. Remaining operations and all F64 absent. | `pelib_frame.h/.c`, v0.2; zero constructors may map to documented initialization; explicit angle and normalization APIs |
| `sensor/ept_cpu1_sensor.h`: gain, raw offset, additive correction, measurement LPF, counted offset LPF updates | F32 `(input-offset)*scale` and optional measurement LPF only. Independent correction, calibration lifecycle and F64 missing. | `pelib_sensor.h/.c`, v0.2; reusable calibration separate from measurement stepping |
| `sensor/ept_cpu1_sensor_adc_ntc.h`: divider resistance and beta temperature, composed acquisition/calibration | No NTC. | Pure resistance/temperature in `pelib_sensor.h/.c`, v0.2; application acquisition handoff, v0.5 |
| `ept_cpu1_svpwm.h`: stationary-sector and angle-based modulation, third-harmonic injection, timer result conversion | Absent. | `pelib_svpwm.h/.c`, v0.3; normalized duties plus checked timer-count conversion |
| `control/ept_cpu1_ctr_pll.h`: PI loop, frequency LPF, nominal frequency, angle integration | FLL does not replace phase tracking. PLL absent. | `pelib_pll.h/.c`, v0.3; detector-independent loop and explicit nominal frequency |
| `control/ept_cpu1_ctr_pll_dsrf.h` and source helpers: positive/negative rotation, decoupling, four LPFs, normalized phase detector, PLL | Two-axis SOGI/FLL example provides neither DSRF nor sequence extraction. | Transform operations in `pelib_frame`, filter operations in `pelib_filter`, synchronization composition in `pelib_pll`, v0.3 |
| `control/ept_cpu1_ctr_buck.h`: voltage and aggregate-current loops, phase count scaling, inductor-current loop, voltage feedforward and duty calculation | Synthetic PI example is not a converter-controller replacement. | Reusable `pelib_buck.h/.c`, v0.4; split feedback and modulation operations remain available |
| `control/ept_cpu1_ctr_buckboost.h`: same loops plus buck/boost selection, two duty outputs and ADC timing result | Absent. | Reusable `pelib_buckboost.h/.c`, v0.4; explicit mode and transition behavior |
| `control/ept_cpu1_ctr_pfc_3p.h`: current estimator, d/q current loops and decoupling, voltage loop, vector saturation, arm types | Absent. | Reusable `pelib_pfc_3p.h/.c`, v0.4; public estimator/current/voltage operations and documented arm data |
| S-CPU1 `control/ept_cpu1_ctr_pfc_1p.h`: sampled-current reconstruction, CCM/DCM feedforward, current and voltage PI | Absent; this family is not in the D-CPU1 header set. | Reusable `pelib_pfc_1p.h/.c`, v0.4; preserve separate reconstruction and feedback steps |
| `sensor/ept_cpu1_sensor_adc.h`: SOC/channel/window/trigger, raw read, sensor and calibration integration | Application-owned acquisition boundary exists, but no portable acquisition-value integration contract. | Portable decoding/sensor composition plus documented application SOC/acquisition/ownership responsibilities, v0.5 |
| `ept_cpu1_pwm.h`: clock/frequency/period, duty/dead-time compensation, phase, action qualifiers, SOCA/B, ISR, sync, freeze/start | No timer/dead-time/phase calculation family. Host duty clamping is not equivalent coverage. | `pelib_pwm.h/.c` for timing/count calculations; action/trigger/ISR/sync/register writes in the application, v0.5 |
| `communication/ept_cpu1_comm_spi.h`: format/clock/master/talk/polarity/phase, FIFO, transfer, ownership | Absent. | `pelib_io.h/.c` for reusable timing values; SPI format/FIFO/transfer/ownership in the application, v0.5 |
| `communication/ept_cpu1_comm_can.h`: module/bit timing/start, message objects, eight-octet TX/RX, ownership | Absent. | `pelib_io.h/.c` for explicit payload packing; CAN module/object/transport in the application, v0.5 |
| `communication/ept_cpu1_comm_i2c.h`: module clock/high-low periods and ownership | Absent. Original API is setup-only, not a full transaction engine. | `pelib_io.h/.c` for timing values; module setup/ownership in the application, v0.5; no invented transaction engine |
| `module/ept_cpu1_module_dac.h`: four channels, eight source types, clamp/map to 12-bit, SPI/chip select | Absent. | Typed mapping in `pelib_util`, v0.2; channel/value/word processing in `pelib_io`, v0.5; SPI/chip select in the application |
| `module/ept_cpu1_module_sub_adc.h`: two-channel serial acquisition, signed decoding, ready/conversion handshake, per-channel sensor/calibration | Absent. | Value decoding/calibration in `pelib_sensor`, v0.2; explicit word unpacking/integration contract in `pelib_io`, v0.5; ready/conversion/transport in the application |

The inventory's `current_family_status` is deliberately a family-level label, not a claim that every symbol in a partial family exists. This matrix identifies the actual implemented subset. At implementation time, add replacement API and test evidence to the relevant rows before changing their status.

The generic original filter type exposes coefficients and history. Preserve custom stable coefficients and history seeding through public validated operations in `pelib_filter`, in addition to named presets. The complete controller family must retain signed term gains, and sensor conversion must support an independent additive correction and zero gain. Existing narrow validation rules are not the final capability boundary.

## Remake additions that must remain available

Asymmetric ramp, SOGI, standalone FLL, SOGI-FLL composition, and application-owned two-axis tracking are already implemented. Keep their validated contracts while moving **all filter-family types, declarations, helpers and implementations into `pelib_filter.h/.c`**. Independent state and lifecycles remain mandatory. FLL must accept externally formed detector values without owning a SOGI or fixing an axis count.

Add sequence extraction as an independent operation so two SOGIs, an extractor and one FLL can form DSOGI-FLL without a mandatory container. A convenience composition may own these objects, but cannot be the sole public entry point. Two orthogonal filters alone do not constitute positive/negative-sequence extraction; see the [Imperix SOGI discussion](https://imperix.com/doc/implementation/sogi-pll).

## Contract defects and ambiguities to resolve

These findings distinguish preserving an operation from copying its current arithmetic. Locations below use D-CPU1 unless stated otherwise; exact function locations and file hashes are in the inventory and manifest.

| Evidence | Finding | Required acceptance decision |
| --- | --- | --- |
| `source/ept_cpu1_filter.c`, `init2st*Filter`, `dof32Filter` and F64 counterparts | Trigonometric frequency is formed as `2*pi*Freq` without sample-period normalization. Processing adds stored feedback terms; coefficient signs differ across designs. | Derive and document one denominator/sign convention; compare poles, gain and phase to independent transfer functions. Never use the original output as the sole oracle. |
| Same file, `init1stBandPass*` / `init1stBandStop*` | Both use second-delay terms; the names suggest a first-order response that the recurrence does not establish. | Preserve band selection through a documented two-pole design with ordered lower/upper edges; do not publish a misleading one-pole band-pass promise. |
| `source/ept_cpu1_pid.c`, `initf32Dterm` / `initf64Dterm` | Initialization does not set previous error, although the first derivative uses it. | Deterministic initialization and public seeding; first-sample derivative tests from nonzero-filled storage. |
| Same file, `oper*Dterm`, `do*Ctrl` | Derivative gain scales a sample difference without dividing by Ts; gain/correction are applied after summing terms; only the integrator is limited. | Document physical derivative gain with explicit Ts, sample-gain conversion, independent integral/output bounds and gain/correction order. Test signed gain and saturation recovery. |
| `include/control/ept_cpu1_ctr_buck.h`, `doBuckIndCurrCtrlF64` | Declared in all three variants, no matching definition in their custom sources. | Cover the intended combined operation through public feedback and duty steps; do not count a declaration as implemented behavior. |
| `source/ept_cpu1_limiter.c`, `do*RangeLimiter` | Corrects by one range width only. | Define multi-period wrapping with an explicit endpoint convention; test negative and large finite inputs. |
| `source/ept_cpu1_frame.c`, `*AngleHalf` | Header describes conversion to a half-circle range; source retains the supplied limiter and does not establish that range. | Provide explicit modulo-pi folding, distinct from halving angle or angular velocity. |
| Same file, `*InvClarkTrans`, `*Normalize*` | Inverse drops zero sequence; normalization divides by magnitude without a zero-vector policy. | Retain current remake zero-sequence round trips; reject zero-vector normalization with unchanged output. |
| `source/ept_cpu1_svpwm.c`, `do*SpaceVector*` | Overmodulation changes T1 before using `T1+T2` to scale T2. Angle-sector path uses a separate indexing convention. | Calculate a common scale from unmodified dwell times; verify every sector boundary and equivalent input representations. |
| Same file, `do*TrdHmcInj` | Uses empirical factors and casts signed phase-derived results to unsigned counts. | Define centered normalized duties, selected injection formula, clamping and quantization before integer conversion. |
| `source/control/ept_cpu1_ctr_pll.c`, PFC3 source | Fixed nominal angular frequency and filter cutoffs are embedded in algorithms. | Make physical tuning explicit configuration; verify both 50 Hz and 60 Hz without editing source. |
| `source/sensor/ept_cpu1_sensor.c` | Conversion includes additive correction; bypass detection occurs after LPF initialization with zero Ts. | Explicit bypass configuration and independent correction; no invalid coefficient calculation on bypass. |
| NTC, mapping, converter and module sources | Division/logarithm domains, integer ranges and peripheral readiness need explicit contracts. | Test invalid domains and unchanged numerical outputs; application transport timeout/recovery must report actual device state; the library does not write hardware. |

The [W3C Audio EQ Cookbook](https://www.w3.org/TR/audio-eq-cookbook/) defines normalized digital frequency and the normalized biquad recurrence used as one independent filter reference. Broader controller and peripheral claims require their own references and tests during implementation.

## Architectural corrections

1. At the reviewed baseline, `control_filter.h` included separate SOGI/FLL headers. The destination family is now named `pelib_filter`. That is umbrella access, not the required physical consolidation. Move definitions and implementations, then delete the six individual SOGI/FLL/SOGI-FLL files; update all callers and build lists in the same change.
2. PI-only and F32-only scope must not be described as completion of the remake. Keep v0.1 host results as evidence for that subset; use the new milestone gates for broader completion.
3. Converter algorithms are reusable library modules, not merely board examples. Hardware access belongs to the consuming application; there is no DSP adapter target in the remake. Preserve reusable PWM/bus calculations and codecs, and document every hardware handoff. SDK independence cannot justify dropping sensor, converter or data-processing capabilities.
4. The roadmap, design, executable plans and inventory in this repository are the current specification. The EPT workspace plan is a reference baseline, not a second document to keep synchronized.

See the [target design](remake_design.md), [milestones](development_plan.md), and [execution plan](superpowers/plans/2026-12-15-eptlib-remake.md).
