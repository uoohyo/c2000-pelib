# c2000-pelib

A portable C11 control and signal-processing library project. The core is independent of any specific DSP, MCU, operating system, or TI SDK. Applications own sample acquisition, execution timing, and device outputs.

The **v0.1 core and host validation are implemented**: scalar limiter, asymmetric ramp, PI with conditional anti-windup, LPF1, biquad LPF/HPF/BPF/Notch, sensor conversion, independent SOGI and FLL, an optional SOGI-FLL composition, and Clarke/Park transforms with inverses. See the [numerical contracts](docs/numerical_contract.md) and [measured validation results](docs/validation.md). MCU execution and timing have not been validated.

This is a subset of the full EPTLIB remake. The [capability review](docs/eptlib_capability_review.md) inventories all three original variants, including unused operations. The [roadmap](docs/development_plan.md) preserves their reusable functional scope while improving algorithms and removing DSP dependencies: complete numerical families/F64, synchronization/modulation, converter controls and portable peripheral value processing. Actual device I/O belongs to applications. Physical filter consolidation is implemented; the remaining restoration follows the [implementation plan](docs/superpowers/plans/2026-12-15-eptlib-remake.md).

SOGI and FLL have separate state and lifecycle APIs. Use `control/control_filter.h` to access the filter primitives together. All filter declarations and implementations reside in `control_filter.h/.c`; include this header for LPF, biquad, SOGI, FLL and optional SOGI-FLL composition. An application can connect one or two SOGIs to the same FLL; see [filter composition](docs/filter_composition.md) for current signal contracts, reset behavior and a tested two-axis example.

## Repository layout

| Path | Purpose |
| --- | --- |
| `include/control/` | Public C headers and common error contracts |
| `source/` | Independent numerical core implementations and optional compositions |
| `tests/` | Numerical, lifecycle, integration, header, and dependency tests; fixed reference vectors |
| `examples/` | Host control loop and two-axis SOGI/FLL composition examples |
| `tools/` | Dependency checks and independent reference generators |
| `docs/` | Development scope, numerical and object contracts, portability, and validation |
| `.github/workflows/host.yml` | GCC/Clang Debug/Release tests and formatting checks |

## Host build and tests

Requirements: a C11 compiler, CMake 3.20 or later, and Python 3.9 or later. Python is required only for test tooling, not for using the core. The build does not download a C test framework or the TI SDK.

```sh
cmake -S . -B build/host-debug -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build/host-debug --parallel
ctest --test-dir build/host-debug --output-on-failure

cmake -S . -B build/host-release -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/host-release --parallel
ctest --test-dir build/host-release --output-on-failure

python3 tools/check_core_dependencies.py
```

When changing compilers, use a separate build directory with `-DCMAKE_C_COMPILER=clang` or `-DCMAKE_C_COMPILER=gcc`. On macOS, `/usr/bin/gcc` may be Apple Clang; check the actual compiler with `--version`.

`pelib::pelib` aliases the static `pelib` library (`libpelib.a` on the validated hosts). It publishes the C11 requirement and `include/` path and links the standard math library on the validated Unix toolchains. A consuming CMake target can use `target_link_libraries(my_application PRIVATE pelib::pelib)` after `add_subdirectory`.

The numeric build requires binary32 `float` and binary64 `double`, including for F32 coefficient design. `-DPELIB_ENABLE_F64=OFF` disables F64 APIs as they are introduced; CMake propagates this setting to consumers. Direct builds must use the same definition in all translation units. The default is ON.

Use `-DBUILD_TESTING=OFF` for the library alone; this does not discover Python or build host executables. With testing enabled, run the example using:

```sh
./build/host-debug/control_loop_example
```

It simulates 12-bit ADC codes mapped to volts, applies a 20 Hz sensor LPF, compares the filtered voltage to 2.5 V, and computes a duty command limited to `[0, 0.95]`. It demonstrates public `init`, `step`, and `reset` calls; it does not model a plant or drive hardware. The [example source](examples/control_loop.c) checks every API return value.

## Coding style checks

[CODE_STYLE.md](CODE_STYLE.md) is mandatory. C/H files use four-space indentation, Allman braces, type-prefixed names, and English Doxygen comments. Repository documentation is also written in English.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-dev.txt
cmake -S . -B build/host-debug -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build/host-debug --target format-check
```

These development-tool commands target macOS/Linux. On Windows, use `.venv/Scripts/python.exe` and `.venv/Scripts/clang-format.exe`, and set `-DCLANG_FORMAT=<executable>` if needed. Apply `clang-format -i <file>` only to C/H files being changed. Review naming, comments, units, and contracts separately from formatting.

## CCS

The root `.project`, `.cproject`, and `.ccsproject` files describe a C2000 static-library project. Both `Debug` and `Release` use the project root as their source scope and search `include/`. They explicitly exclude `tests/`, `examples/`, `build/`, `Debug/`, `Release/`, and `.venv/` from the CCS build. Core sources, public headers, documentation, and project settings remain included in the project scope; host test and example `main` functions stay out of the library.

The first MCU, board, ABI, C language mode, and validated toolchain have not yet been selected. The existing CCS settings do not establish platform support. The default host build does not read them. See [portability and validation](docs/portability.md) for boundaries and recorded checks.

## Development rules

- Follow the [numerical and object contracts](docs/numerical_contract.md) and [development roadmap](docs/development_plan.md) when adding modules.
- Add independent expected values and failure/recovery tests for new behavior. Tests must remain active under `NDEBUG`.
- Compile each new public header in isolation without prerequisite headers.
- Keep generated files in `build/`, `Debug/`, or `Release/` and out of version control.
- GitHub Actions validates pull requests and pushes to `main`; it does not publish releases or create tags.
- Write repository documentation and code comments in English.

A distribution license has not yet been selected.
