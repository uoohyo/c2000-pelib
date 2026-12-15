# Numerical library roadmap

The library provides independent, caller-owned C11 numerical objects in F32 and
optional F64. [Design](remake_design.md) defines module ownership and composition;
[numerical contracts](numerical_contract.md) define implemented behavior.

## Implemented scope

- Utilities, typed maps, checked quantization, limits, wrapping and ramps.
- Exponential and bilinear first-order filters, second-order LPF/HPF/BPF/notch/APF,
  custom coefficients, history seeding, SOGI, FLL and sequence extraction.
- Independent SOGI/FLL objects and optional SOGI-FLL/DSOGI-FLL compositions.
- P/I/D terms, P/PI/PD/PID compositions, derivative filtering, integral and output
  limits, conditional integration, seeding and runtime PI limit updates.
- Sensor scaling, correction, offset calibration, optional filtering and NTC conversion.
- Coordinate transforms, angle operations, basic/SRF/SOGI/DSRF PLL, stationary and
  rotating SVPWM, and third-harmonic injection.

## Delivery

The [delivery plan](superpowers/plans/2026-12-16-numerical-core-delivery.md) covers
six host test configurations, twelve CCS C28x build/link configurations and English/
Korean public API documentation with same-revision evidence. See
[documentation and downloads](documentation.md) for reproduction and verification.

## Extension roadmap

These are design topics, not implemented APIs or published version commitments.

| Topic | Required design and validation |
| --- | --- |
| MAF, DC-rejecting SOGI, MSOGI | Window/storage, DC estimation, harmonic coupling, rejection and off-nominal response; implementations remain in `pelib_filter.h/.c` |
| PR/quasi-PR | Resonant bandwidth, discretization and stability; use shared filter primitives |
| Calibration beyond NTC | Explicit calibration domain/data, independent expected values and failure contracts |
| PID back-calculation and manual/automatic tracking | Integral recovery, transition continuity and gain-change semantics |

Add only specified behavior with independent references, lifecycle tests and both
precision gates. MCU execution and timing require application-specific qualification.
