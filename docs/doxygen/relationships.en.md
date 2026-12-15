# Code relationships {#code_relationships}

This C library has no inheritance. Structures own state by value; functions compose behavior through public APIs. These diagrams are extracted from the current headers and sources at build time. F32 is shown; F64 has the same ownership relationships.

## Module dependencies

<img src="diagrams/modules.svg" alt="Module dependencies">

A dashed A → B means A directly includes B's public header in its header or implementation; it does not imply a function call or execution order. The common status/numeric-format contract pelib_status.h is omitted to avoid repetitive edges.

## State ownership

The filled diamond is at the owner. Edge labels are actual member names. Embedded state objects and angle values are shown; configuration copies and scalar histories are omitted. Pointer references and function calls are not ownership.

### pelib_sensor

<img src="diagrams/owns_sensor.svg" alt="pelib_sensor state ownership">

@ref pelib_sensor.h

### pelib_filter

<img src="diagrams/owns_filter.svg" alt="pelib_filter state ownership">

@ref pelib_filter.h

### pelib_pid

<img src="diagrams/owns_pid.svg" alt="pelib_pid state ownership">

@ref pelib_pid.h

### pelib_pll

<img src="diagrams/owns_pll.svg" alt="pelib_pll state ownership">

@ref pelib_pll.h

## Public API composition paths

| Caller | Public operations used directly |
| --- | --- |
| @ref stepSensorF32 | @ref stepLpf1F32 |
| @ref stepPidCtrlF32 | @ref computePTermF32, @ref stepITermF32, @ref stepDTermF32 |
| @ref stepSogiFllF32 | @ref stepSogiF32, @ref stepFllF32, @ref updateSogiFrequencyF32 |
| @ref stepDsogiFllF32 | @ref stepSogiF32 × 2, @ref extractSequenceF32, @ref stepFllF32, @ref updateSogiFrequencyF32 × 2 |
| @ref stepPllF32 | @ref stepPiCtrlF32, @ref stepLpf1F32, @ref limitF32 |
| @ref stepSogiPllF32 | @ref stepSogiF32, @ref stepSrfPllF32, @ref updateSogiFrequencyF32 |
| @ref stepDsrfPllF32 | @ref parkF32, @ref parkNegativeF32, @ref decoupleRotatingSinCosF32, @ref stepLpf1F32 × 4, @ref stepPllF32 |

Read ownership diagrams with the control blocks to distinguish object layout from signal wiring. Applications can connect independent SOGI/FLL instances or choose the supplied compositions.
