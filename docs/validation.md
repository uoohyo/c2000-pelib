# v0.1 numerical validation

The host acceptance suite covers the source and tests at `82daaa1`. The environments and build commands are recorded in [portability.md](portability.md). These results are bounded experiments, not guarantees for every finite configuration or control system.

## Comparison method

Tests use `abs(actual-reference) <= atol + rtol*abs(reference)` and reject nonfinite values. All checks remain active under `NDEBUG`. C computations use binary32 state and coefficients; Python reference generators use binary64 arithmetic and quantize input samples to binary32 before comparison. Generators do not import or invoke production functions.

| Coverage | Reference or acceptance | Tolerance |
| --- | --- | --- |
| Limiter, ramp, PI, sensor, LPF1 | Known values, analytic LPF step, lifecycle and transactional failures | Usually `atol=1e-6`, `rtol=1e-5`; exact bounds/status/history checks where appropriate |
| Biquad LPF/HPF/BPF/Notch | 2,048 fixed rows from binary64 transposed direct form II; production uses direct form I | `atol=6e-5`, `rtol=1e-4` |
| Biquad gains | Analytic bilinear-transformed transfer gain at 50/100/200 Hz, center 100 Hz, Q=2/10; additional DC/cutoff checks | Absolute gain error <=0.002 for the sweep, <=0.001 or tighter for selected checks |
| Fixed SOGI | 2,048 fixed rows from independent trapezoidal state-space integration | `atol=2e-4`, `rtol=2e-4` per output |
| SOGI tone | 50/60 Hz, Fs=5/10/20 kHz, k=0.5/sqrt(2)/2, 20 cycles, fit last 5 cycles | Both amplitudes `1 ± 0.001`; relative quadrature phase `-90° ± 0.1°` |
| SOGI DC | Unit input, same configurations, 20 nominal cycles | In-phase within 0.001 of zero; quadrature k within `atol=0.001`, `rtol=0.001` |
| Standalone FLL | Hand-calculated ±1 rad/s changes, detector sign, exact threshold, bounds, hold, reset, invalid inputs | Frequency absolute error <=1e-5 Hz for known increments; exact status and failure-preservation checks |
| FLL transient reference | 12,000 samples: frequency change, loss, restart, phase jump, harmonics, and DC | Signals `atol=0.001`, `rtol=0.001`; frequency absolute error <=0.02 Hz; adaptation flags equal |
| FLL tracking reference | Independent binary64 endpoint, ripple, and settling metrics for 18 segments | Final frequency error <=0.05 Hz; ripple difference <0.02 Hz; 1 pu settling difference <0.01 s |
| Clarke/Park | Known basis/common-mode/sign values and 201 unbalanced round trips, bounded positive/negative angles and 2*pi periodicity | `atol=1e-6`, `rtol=1e-5` |
| Two-axis SOGI/FLL | 50→55→50 and 60→65→60 Hz, balanced and 30% sequence unbalance, loss/restart, shared estimate, coordinated reset, rollback | Frequency within ±0.1 Hz and in-phase error <0.01 pu from 1 s onward in each 1.5 s segment |
| Integration | Binary64 sensor-LPF-PI chain, two synthetic 500-sample ramps with reset | `atol=1e-6`, `rtol=1e-5`; final duty about 0.430250 |

Filter response tolerances allow coefficient rounding and recurrence accumulation over the stated intervals. FLL additionally accumulates float angular-frequency updates, and the surrounding composition retunes rounded SOGI coefficients. Its low-amplitude endpoint tolerance reflects that accumulated error and quantization; it is not a convergence guarantee. Analytic tone/gain checks constrain the reference models independently. No bitwise cross-platform output guarantee is made.

For the fixed SOGI reference, with `t=tan(pi*f0*Ts)`, previous states D and Q, and previous input u:

```text
rhs1 = (1-k*t)*D - t*Q + k*t*(input+u)
rhs2 = t*D + Q
Dnext = (rhs1-t*rhs2)/(1+k*t+t*t)
Qnext = rhs2+t*Dnext
```

The FLL reference retains direct-form input/output histories while retuning coefficients in binary64. A variable-frequency state-space filter would require a state-mapping convention to match that history-preserving retuning contract. The independent fixed-SOGI model, analytical response checks, and FLL convergence/bound tests supplement this reference.

## Notch measurements

Fs=10 kHz, unit sine, 20,000 samples, RMS gain over the last 10,000. Representative Apple Clang Debug results:

| Center | Q | Center gain | Center response |
| --- | --- | --- | --- |
| 100 Hz | 2 | 0.00004016 | -87.92 dB |
| 100 Hz | 10 | 0.00011673 | -78.66 dB |
| 120 Hz | 2 | 0.00003024 | -90.39 dB |
| 120 Hz | 10 | 0.00018835 | -74.50 dB |

The acceptance threshold is center gain <=0.001, not these exact measured values. DC gain and twice-center-frequency gain also pass their analytic checks. Frequency drift moves a signal away from the notch center.

## FLL tracking

Settings: Fs=10 kHz, k=sqrt(2), gamma=10000 rad/s²/pu², range 40–70 Hz, minimum filtered amplitude 0.05 pu. Each segment lasts 3 seconds. Settling time is the first time after the last excursion outside ±0.1 Hz within that observation window. Ripple is peak-to-peak frequency over the last 0.1 seconds. Values below are representative Apple Clang Debug results; the suite also compares binary64 metrics in `tests/reference/sogi_fll_tracking.csv`.

| Initial frequency | Amplitude | Initial settling | +5 Hz settling | Return settling | Largest final-window ripple |
| --- | --- | --- | --- | --- | --- |
| 50 Hz | 0.1 pu | Within band throughout | Not settled within 3 s | Not settled within 3 s | 0.05591 Hz |
| 60 Hz | 0.1 pu | Within band throughout | Not settled within 3 s | Not settled within 3 s | 0.05153 Hz |
| 50 Hz | 0.5 pu | 0.3322 s | 0.7641 s | 0.6728 s | Below displayed precision |
| 60 Hz | 0.5 pu | 0.3592 s | 0.9058 s | 0.8161 s | Below displayed precision |
| 50 Hz | 1 pu | 0.1421 s | 0.1823 s | 0.1590 s | 0.00087 Hz |
| 60 Hz | 1 pu | 0.1645 s | 0.2180 s | 0.1937 s | 0.00048 Hz |

The 1 pu acceptance goal of entering and staying within ±0.1 Hz within 1 second is met for these scenarios. At 0.1 pu, the final 55/65 Hz step estimates after 3 seconds are about 52.204/61.953 Hz; after returning to 50/60 Hz they are about 51.114/61.108 Hz. Binary64 endpoint differences remain within 0.05 Hz. Zero displayed ripple can reflect float integrator resolution and does not establish exact convergence.

Input loss is applied for one second, followed by 100 extra zero samples checking exact estimate hold and a disabled adaptation flag. Reapplying a unit sine without reset re-enables adaptation and restores the frequency within 0.1 Hz after one second.

Stress tests use 3 seconds and a one-radian phase jump after one second. Estimates and angular integrator states stay within configured limits:

| Input | Final frequency | Final-window ripple |
| --- | --- | --- |
| 30 Hz sine | 40 Hz lower bound | 0 Hz |
| 80 Hz sine | 70 Hz upper bound | 0 Hz |
| 50 Hz plus 0.1 pu third and 0.05 pu fifth harmonics | About 49.956 Hz | About 0.278 Hz |
| 50 Hz plus 0.1 pu DC | About 49.287 Hz | About 1.067 Hz |

The DC case demonstrates bias and ripple; this is not a DC-rejecting SOGI-FLL. No stability or tracking guarantee is made for arbitrary gain, amplitude, distortion, or sample-period combinations. Fixed SOGI and FLL execution time, stack use, and code size have not been measured on an MCU.

## Independent composition checks

The standalone FLL and two-axis example tests compile and run using `pelib_filter.c` and `pelib_limit.c`. They use independent public objects through the unified filter header. File consolidation preserves the numerical fixtures and state contracts; separate object-file linkage is not part of the independence contract.

The public SOGI retuning tests use public headers only and verify unchanged histories after successful retuning and complete state preservation on invalid or unrepresentable frequencies. Two-axis rollback tests exercise a nonfinite second-axis input, detector overflow, and a second-axis retuning failure after the first axis retuned successfully. The source and setup are described in [filter_composition.md](filter_composition.md).

## Reproduce reference data

```sh
python3 tools/generate_filter_reference.py
python3 tools/generate_sogi_reference.py
python3 tools/generate_sogi_fll_reference.py
git diff --exit-code -- tests/reference
```

All four CSV files reproduce byte-for-byte on the recorded Python 3.9.6 host. The C tests read checked-in fixtures, so a normal build does not regenerate expected values. Tiny last-digit differences in Python math-library results on another host should be investigated separately from production numerical tolerances.

## Binary64 filters

The F64 suite checks an analytical exponential step (absolute/relative budgets 2e-15),
first-order and APF signed sinusoidal responses (1e-12 absolute), and exact rational
quarter-rate biquad/SOGI impulses (2e-15 absolute). Band edges use a 0.001 gain budget
for finite observation windows. Custom coefficients, state seeding, independent instances,
reset, nonfinite inputs and overflow preserve the same contracts as F32.

F64 SOGI-FLL tests use 50→55→50 Hz and 60→65→60 Hz at amplitudes 0.1/0.5/1 pu.
Each segment lasts `3/amplitude²` seconds because the detector is not amplitude-normalized.
Final error must be below 0.1 Hz and final-window ripple below 0.02 Hz; unit amplitude
must settle within one second. Low-signal hold/recovery, clamp limits, phase steps, DC,
harmonics and late retuning failures are checked separately. Standalone FLL tests cover
threshold values whose square would overflow or underflow binary64.

## SRF and SOGI PLL tracking

`test_sync_pll` and its F64 counterpart independently integrate the source phase for
50→55→50 Hz and 60→65→60 Hz. Each segment lasts two seconds at Ts=0.0001 s.
The middle segment adds 0.4 rad of phase and reduces amplitude from 1 to 0.2; the last
restores amplitude to 1. The source starts at 0.4 rad and the loop at 0.2 rad.
Loop tuning is Kp=80 rad/s per detector unit, Ki=1600 rad/s squared per detector unit,
correction LPF cutoff=100 Hz, frequency bounds=40–70 Hz, minimum amplitude=0.05 and
SOGI damping=sqrt(2). Both loops stay within 0.1 Hz and one degree from 1.5 seconds after
each transition to the end of that segment. Phase comparison accounts for the returned
next-sample timestamp.

Tests also cover one second of zero input, two seconds of restoration, exact threshold
inclusion, preserved PI/filter histories during hold, coordinated reset, extreme/nonfinite
signals and failed retuning after successful signal/loop updates. Host convergence for
these specified signals does not establish synchronization under arbitrary harmonics,
unbalance or a physical power-stage control loop.


## DSRF PLL tracking

`test_dsrf_pll` and F64 use the SRF/SOGI scenario above with sequence LPFs at 16 Hz.
Additional inputs contain 30% negative sequence: alpha=`amplitude*1.3*cos(phase)` and
beta=`amplitude*0.7*sin(phase)`. Both nominal frequencies, the simultaneous middle-segment
frequency/phase/amplitude change, and restoration meet the same 0.1 Hz/one-degree limits
from 1.5 seconds onward. Filtered positive d matches the positive amplitude and negative d
matches the negative amplitude within 0.01 input units; both q components remain within
0.01. Tests include zero sequence, immediate input-loss gating, restart/reset, invalid
configuration and controller overflow after all four candidate LPFs have advanced.
Cached-coefficient decoupling is checked independently in the frame tests.


## Modulation and timer counts

`generate_svpwm_reference.py` independently evaluates six-sector active-vector dwells for
SVPWM and trigonometric cosine/third-harmonic phase values for injection. The 720 fixture
rows cover zero, linear and overmodulated amplitudes across the full circle, including
sector boundaries. Both precision tests compare duties and saturation flags, reconstruct
line voltages in the linear range, and compare nonzero d/q rotating input with explicit
inverse-Park composition. Huge/subnormal voltage ratios and the smallest nonzero equal
input/DC values verify bounded outputs and correct radial-saturation decisions.

Timer tests verify nearest-count rounding, half-count ties, exact zero/unity and UINT32_MAX
endpoints, all 4097 exactly representable 12-bit duty steps, saturation and invalid-input
preservation. No PWM register, clock divider, switching edge or device timing is exercised.
