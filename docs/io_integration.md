# Application I/O integration

The library accepts values and owns numerical histories. The application owns device
handles, register layouts, pins, clocks, interrupt routing and transport. No library
object stores a register address or performs acquisition. The inventory records each
source symbol's numerical replacement and its application responsibility.

## ADC and NTC acquisition

| Operation | Library value processing | Application responsibility |
| --- | --- | --- |
| Internal ADC initialization and register selection | Independent `f32SensorState` / `f64SensorState` and outputs | Bind ADC/result registers; configure channel, acquisition window and trigger |
| ADC trigger selection | None; trigger identifiers are device values | Select software, GPIO, CPU timer or PWM SOCA/SOCB source and configure its routing |
| Raw internal ADC sample | Supply the decoded scalar to `stepSensorF32/F64` | Read a completed sample; for the audited 12-bit unsigned format use `raw = resultWord & UINT16_C(0x0FFF)`; other formats require their own specified decoding |
| Gain, correction and measurement filtering | `initSensorF32/F64` with explicit config | Supply scale, units, cutoff and sample period |
| Offset calibration | `init/step/resetSensorOffsetF32/F64`, then `setSensorOffsetF32/F64` | Collect valid calibration samples under the intended zero-input condition and apply the returned offset |
| NTC processing | Sensor conversion followed by `computeNtcResistanceF32/F64` and `convertNtcF32/F64` | Supply divider voltage and physical thermistor parameters; acquisition uses the same ADC boundary |

`ADCSOCCTL_BITS` and `ADCSOCCTL_REG` describe hardware layout; they do not belong in a
numerical state. The application uses its SDK's definitions. `f32DSPADC`/`f64DSPADC`
map to an application acquisition object plus independent sensor state/output. NTC
configuration contains physical parameters and owns no ADC reference.

Process each fresh raw sample once. Measurement filtering and calibration are independently
callable; calibration consumes its own configured sample count. If a multi-object sample
must be atomic, execute on candidate copies and publish only after every status succeeds.
Define acquisition timeout, clipping detection, freshness and fault behavior in the application;
a finite numerical input alone provides no acquisition-validity guarantee.

## Two-channel serial ADC

`decodeAdc18Serial(firstWord, secondWord, &code)` accepts two 10-bit words in received
high-word/low-word order. It concatenates them, removes the two least-significant padding
bits and decodes the 18-bit two's-complement value. `decodeAdc18` accepts the assembled
18-bit payload. Both reject bits outside their declared input width. Bit-field/union layouts
are never used as wire formats. `tests/test_adc_decode.c` verifies all 262144 payloads
through both routes, including nonzero padding.

For the audited two-channel board, the receive sequence is CH2 high, CH2 low, CH1 high,
CH1 low. The application checks readiness of both channels, obtains four words with a
bounded transfer, decodes each pair, then passes signed codes to independent sensor objects.
F32 represents every 18-bit code exactly; F64 is also available. Gain/correction/filter and
calibration operations are the same as for other sensor inputs.

The application owns SPI setup (including 10-bit transfers), FIFO configuration and flag
clearing, CPU ownership, conversion-start and ready GPIO, pulse widths, transfer completion,
stale-data rejection and recovery. Timing must follow the selected board/ADC specification;
CPU NOP counts are not a portable delay contract. `initSubAdc2Ch*` device actions map to
these responsibilities. `SUB_ADC_2CH` maps to two acquisition channels and two sensor states;
`SUB_ADC_MODULE` maps to one such channel. `SUB_ADC_READ`, `SUB_ADC_READ_SPI` and
`SUB_ADC_READ_18BIT` map to explicit words and an `int32_t` result.

The audited object stores only two channels. Application indexing for that board accepts
CH1/CH2 and rejects CH3/CH4, despite the broader source enum. The scalar decoder itself
has no channel index or fixed channel-count limit. Applications with a different board
supply that board's channel count and receive order explicitly.

## Validation boundary

Host tests verify decoding, conversion, calibration, resistance and temperature. They do
not execute device initialization or transport. Hardware actions above require integration
validation in the consuming application; a documentation mapping is not a successful target
test. Portable PWM/bus/output-codec contracts are specified in the composition and I/O plan
and remain separate implementation milestones.
