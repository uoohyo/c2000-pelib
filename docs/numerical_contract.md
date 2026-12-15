# Numerical and object contracts

Common status codes are defined in `include/control/control_status.h`. The object and operation contracts below guide future numerical modules; they do not describe algorithms already implemented.

## Platform and types

- Use C11 and standard `float` for the initial API. Check `FLT_RADIX == 2`, `FLT_MANT_DIG == 24`, and `FLT_MAX_EXP == 128` at compile time.
- Do not assume `sizeof(float) == 4` or eight-bit bytes. Do not use structure layouts as file, communication, or binary ABI formats.
- The core uses only standard C and its own headers. It has no TI SDK, register, OS, I/O, dynamic allocation, or hidden mutable global-state dependencies.
- Express sample periods in seconds, frequencies in Hz, angles in rad, and angular frequencies in rad/s. Callers define physical units and per-unit bases.
- Do not use fast-math in baseline validation. Optimizations that change nonfinite-input checks or operation ordering require contract verification.

## State and return values

| Return value | Meaning |
| --- | --- |
| `CONTROL_OK` | Successful processing, including saturation at specified limits |
| `CONTROL_INVALID_ARGUMENT` | A NULL argument, nonfinite input, or out-of-range configuration |
| `CONTROL_NUMERIC_ERROR` | A nonfinite calculation result or coefficients that fail representability or stability requirements |

A failed call preserves the existing state and output arguments. Stateless operations accept values without unnecessary state objects. Pass read-only scalars by value, configurations through `const` pointers, and the object being modified as the first state-pointer argument. Calculations that report errors use a status code and output arguments.

The caller owns storage for state objects. `init` copies validated configuration and clears history to zero, preserving an existing object on failure. `step` processes one sample. `reset` clears history while retaining configuration. Call `step` and `reset` only on successfully initialized objects.

Public structures expose storage, not permission for applications to modify coefficients or accumulated state directly. Change configuration through `init`. Applications serialize concurrent access to the same object; distinct instances do not share state. State, configuration, and output storage must not overlap.

## Composition boundaries

A sensor object owns `(input - offset) * scale` conversion and an optional shared LPF. The application owns ADC acquisition, code decoding, units, and conversion coefficients. With filtering disabled, the converted and filtered outputs are equal. With filtering enabled, history starts at zero. Failure in the nested LPF preserves the entire sensor object and its outputs.

A SOGI-FLL object owns its nested SOGI. It processes the current sample using the current coefficients; coefficients derived from the updated frequency apply to the next sample. Coefficient updates preserve history. Commit candidate state only when the entire candidate is valid. Applications must not execute nested state independently.

Use direct calls and object composition. The current scope does not require runtime algorithm switching, inheritance, virtual function tables, or a generic HAL.

## Validation rules

Use `abs(actual-reference) <= atol + rtol*abs(reference)` for numerical comparisons. Initial tolerances for normalized basic operations are `atol=1e-6` and `rtol=1e-5`. Long-running filter responses require separately justified error budgets. NaN and Infinity always fail comparison regardless of tolerance.

Test helpers require finite inputs, references, and tolerances, with nonnegative tolerances. Host comparisons use `double` intermediates to avoid overflow when subtracting opposite single-precision extremes. Each module tests error returns, state preservation, reinitialization, configuration copying, and instance independence. Do not generate expected values by calling the production functions being tested.
