# c2000-pelib

A portable C11 control and signal-processing library project. The core is independent of any specific DSP, MCU, operating system, or TI SDK. Applications own sample acquisition, execution timing, and device outputs.

The numerical core provides F32 and optional F64 filters, full P/I/D and P/PI/PD/PID,
sensor scaling/calibration/NTC, limits, typed maps, ramps, frames and angles.
Synchronization includes independent SOGI/FLL, sequence extraction, optional
SOGI-FLL/DSOGI-FLL and basic/SRF/SOGI/DSRF PLL. Modulation includes stationary/
rotating SVPWM and third-harmonic injection.

[English API](https://uoohyo.github.io/c2000-pelib/en/) ·
[한국어 API](https://uoohyo.github.io/c2000-pelib/ko/) ·
[Downloads and test results](https://uoohyo.github.io/c2000-pelib/) ·
[English PDF](https://uoohyo.github.io/c2000-pelib/pelib-en.pdf) ·
[한국어 PDF](https://uoohyo.github.io/c2000-pelib/pelib-ko.pdf)

Both language editions display control blocks inside the corresponding function
documentation, member relationships on structure pages, and header dependencies on
file pages. The PDFs contain the same public API contracts and verification results.

The published package contains twelve C28x libraries: Debug/Release × F64 ON/OFF ×
softlib/fpu32/fpu64. Choose one library matching your application and MCU. See
[delivery](docs/documentation.md), [numerical contracts](docs/numerical_contract.md),
[roadmap](docs/development_plan.md) and [application integration](docs/io_integration.md).

All filter declarations and implementations reside in `pelib_filter.h/.c`. Include `pelib/pelib_filter.h` for LPF, HPF, APF, biquad, SOGI, FLL, sequence extraction and optional compositions. Independent objects remain directly callable and have their own state; see [filter composition](docs/filter_composition.md). PLL uses those public primitives from `pelib_pll.h/.c`.

## Repository layout

| Path | Purpose |
| --- | --- |
| `include/pelib/` | Public C headers and common error contracts |
| `source/` | Independent numerical core implementations and optional compositions |
| `tests/` | Numerical, lifecycle, integration, header, and dependency tests; fixed reference vectors |
| `examples/` | Host control loop and two-axis SOGI/FLL composition examples |
| `tools/` | Dependency checks and independent reference generators |
| `docs/` | Development scope, numerical and object contracts, portability, and validation |
| `.github/workflows/host.yml` | Host tests, CCS build/link matrix, formatting and bilingual documentation delivery |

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

The numeric build requires binary32 `float` and binary64 `double`, including for F32 coefficient design. `-DPELIB_ENABLE_F64=OFF` disables F64 APIs; CMake propagates this setting to consumers. Direct builds must use the same definition in all translation units. The default is ON.

Use `-DBUILD_TESTING=OFF` for the library alone; this does not discover Python or build host executables. With testing enabled, run the example using:

```sh
./build/host-debug/control_loop_example
```

It simulates synthetic sensor samples mapped to volts, applies a 20 Hz sensor LPF, compares the filtered voltage to 2.5 V, and computes a duty command limited to `[0, 0.95]`. It demonstrates public `init`, `step`, and `reset` calls; it does not model a plant or drive hardware. The [example source](examples/control_loop.c) checks every API return value.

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

CCS 21.1 and C28x CGT 25.11.1.LTS build with C11, EABI and strict floating-point
semantics. The checked-in project defaults to softlib with F64 enabled. The delivery
script builds all twelve variants in temporary projects and verifies every enabled
public symbol against its math runtime. FPU variants require compatible hardware.
See [portability](docs/portability.md) for reproduction and validation boundaries.

## Development rules

- Follow the [numerical and object contracts](docs/numerical_contract.md) and [development roadmap](docs/development_plan.md) when adding modules.
- Add independent expected values and failure/recovery tests for new behavior. Tests must remain active under `NDEBUG`.
- Compile each new public header in isolation without prerequisite headers.
- Keep generated files in `build/`, `Debug/`, or `Release/` and out of version control.
- GitHub Actions validates pull requests and pushes to `main`; successful main runs publish verified libraries and documentation to GitHub Pages.
- Write source comments and repository documentation in English; maintain the Korean API translation catalog.

A distribution license has not yet been selected.
