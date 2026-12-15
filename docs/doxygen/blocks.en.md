# Control blocks {#control_blocks}

Rectangles are operations or transfer blocks, circles are summing junctions, and z⁻¹ is one sample delay. Solid arrows carry values; dashed arrows mark settings, next-sample feedback or explicit application. Diagrams describe mathematical structure; API validation, saturation and failure contracts remain authoritative. F32 represents both precisions when F64 is enabled.

Blocks follow the implemented discrete operations rather than continuous-time approximations. Mathematical symbols and identifiers are shared between languages.

## Scalar utilities {#block_util}

<img src="diagrams/util.svg" alt="Scalar utilities">

Real and integer maps share affine endpoints; integer maps truncate toward zero. Quantization is a separate saturating, truncate-toward-zero operation. Constants have no runtime block.

@ref pelib_util.h · @ref mapF32

## Limits and wrapping {#block_limit}

<img src="diagrams/limit.svg" alt="Limits and wrapping">

Upper-only and lower-only limits use one boundary. Wrapping uses an exclusive upper endpoint; saturation uses inclusive bounds.

@ref pelib_limit.h · @ref limitF32

## Asymmetric slew ramp {#block_ramp}

<img src="diagrams/ramp.svg" alt="Asymmetric slew ramp">

Select rise or fall rate from the sign of target minus previous output. The step never overshoots its target.

@ref pelib_ramp.h · @ref stepRampF32

## Sensor conversion, calibration and NTC {#block_sensor}

<img src="diagrams/sensor.svg" alt="Sensor conversion, calibration and NTC">

Calibration uses an independent bilinear first-order filter and an explicit sample count. Apply its offset through setSensorOffsetF32. NTC conversion uses physical voltages and beta-model parameters; it does not acquire samples.

@ref pelib_sensor.h · @ref stepSensorF32

## Exponential LPF1 {#block_lpf}

<img src="diagrams/lpf.svg" alt="Exponential LPF1">

The matched-pole coefficient differs from the bilinear first-order family. Reset clears the previous output.

@ref pelib_filter.h · @ref stepLpf1F32

## Bilinear LPF1, HPF1 and APF1 {#block_first_order}

<img src="diagrams/first_order.svg" alt="Bilinear LPF1, HPF1 and APF1">

These designs share one recurrence and history type. Cutoff is prewarped; seeding sets previous input and output.

@ref pelib_filter.h · @ref stepFirstOrderF32

## Second-order filters and custom coefficients {#block_biquad}

<img src="diagrams/biquad.svg" alt="Second-order filters and custom coefficients">

LPF2, HPF2, BPF2, notch and APF2 share direct form I. Band-edge constructors and custom coefficients use the same state. Feedback subtracts a1 and a2. Coefficient updates preserve history.

@ref pelib_filter.h · @ref stepBiquadF32

## Independent SOGI {#block_sogi}

<img src="diagrams/sogi.svg" alt="Independent SOGI">

Both discrete transfer paths share the denominator. Public retuning changes coefficients without clearing histories. The quadrature output lags at the center frequency.

@ref pelib_filter.h · @ref stepSogiF32

## Independent FLL {#block_fll}

<img src="diagrams/fll.svg" alt="Independent FLL">

FLL receives error product and signal power, without owning a SOGI. Power gates adaptation; it does not divide the error. Low power holds the previous frequency.

@ref pelib_filter.h · @ref stepFllF32

## SOGI-FLL composition {#block_sogi_fll}

<img src="diagrams/sogi_fll.svg" alt="SOGI-FLL composition">

The detector connects independent SOGI and FLL operations. Retuning affects the next sample. A failed composition commits no partial state.

@ref pelib_filter.h · @ref stepSogiFllF32

## DSOGI-FLL and sequence extraction {#block_dsogi_fll}

<img src="diagrams/dsogi_fll.svg" alt="DSOGI-FLL and sequence extraction">

Two SOGIs share one FLL. Sequence extraction is also independently callable using extractSequenceF32. d and q here mean in-phase and quadrature SOGI outputs, not rotating-frame coordinates.

@ref pelib_filter.h · @ref stepDsogiFllF32

## Independent P, I and D terms {#block_pid_terms}

<img src="diagrams/pid_terms.svg" alt="Independent P, I and D terms">

I has its own bounds and seed. D accepts a separate input, allowing error or negative measurement; its optional LPF uses the shared filter implementation.

@ref pelib_pid.h · @ref computePTermF32

## P, PI, PD and PID compositions {#block_pid}

<img src="diagrams/pid.svg" alt="P, PI, PD and PID compositions">

P selects P; PI selects P+I; PD selects P+D; PID selects all terms. Gain and correction are per-step inputs. Integral bounds and optional final output bounds are independent. Conditional integration checks gain times the integral increment. The compact stepPiF32 API is a separate PI state with its own documented limits and anti-windup contract.

@ref pelib_pid.h · @ref stepPidCtrlF32

## Compact PI {#block_pi}

<img src="diagrams/pi.svg" alt="Compact PI">

The compact PI owns one scalar integral, without independent integral bounds or an
output gain/correction input. An outward integral increment is rejected when its
candidate output exceeds a bound, then the accepted output is clamped. This API is
separate from the configurable PI composition.

@ref pelib_pid.h · @ref stepPiF32

## Frames, angles and normalization {#block_frame}

<img src="diagrams/frame.svg" alt="Frames, angles and normalization">

Transforms are stateless value operations. Angle stepping explicitly receives and returns an angle value. Line reconstruction assumes zero common mode. Rotating-frame decoupling also has independent angle and cached sine/cosine APIs.

@ref pelib_frame.h · @ref clarkeF32

## Detector-independent PLL {#block_pll}

<img src="diagrams/pll.svg" alt="Detector-independent PLL">

PI output is angular-frequency correction. LPF precedes conversion to Hz and addition of nominal frequency. The phase output belongs to the next sample.

@ref pelib_pll.h · @ref stepPllF32

## SRF-PLL and SOGI-PLL {#block_srf_sogi_pll}

<img src="diagrams/srf_sogi_pll.svg" alt="SRF-PLL and SOGI-PLL">

SRF-PLL starts at the alpha/beta input; SOGI-PLL adds the single-phase SOGI front end. Below the amplitude threshold, correction state is held while phase continues at the held frequency.

@ref pelib_pll.h · @ref stepSogiPllF32

## DSRF-PLL {#block_dsrf_pll}

<img src="diagrams/dsrf_pll.svg" alt="DSRF-PLL">

Decoupling uses previous filtered opposite-sequence values. The detector divides current decoupled positive q by filtered positive magnitude; both input and positive magnitudes must pass the gate. All four filters and loop state commit together.

@ref pelib_pll.h · @ref stepDsrfPllF32

## SVPWM and third-harmonic injection {#block_svpwm}

<img src="diagrams/svpwm.svg" alt="SVPWM and third-harmonic injection">

Stationary input bypasses inverse Park; rotating input uses spaceVectorRotatingF32. SVPWM and thirdHarmonicInjectionF32 are separate choices, not serial stages. Both return normalized duties and a saturation flag.

@ref pelib_svpwm.h · @ref spaceVectorStationaryF32
