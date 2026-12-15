# Portability and validation

## Build boundaries

The host build produces the static `pelib` library from an explicit C11 source list. Python is used for test tooling and independent reference generation, not by the library. With `BUILD_TESTING=OFF`, CMake does not search for Python or build tests/examples. Unix consumers link the standard math library; `pelib::pelib` propagates that dependency on the validated compilers.

Baseline GNU/Clang core flags include `-Wall -Wextra -Wpedantic -Werror -ffp-contract=off`. Debug and Release use CMake's normal optimization settings; fast-math is not enabled. Coefficient design and some validation expressions use `double`, which is binary64 on the verified hosts. Public numerical storage uses binary32 float and binary64 double where F64 APIs are available. A non-binary64 double model is rejected at compile time because the coefficient-design path requires it. Other math libraries, byte widths and ABIs require independent verification. `PELIB_ENABLE_F64` defaults to ON; OFF disables F64 exports without relaxing coefficient-design precision.

The CCS project stores C2000 CGT `25.11.1.LTS`, COFF ABI, and `Debug`/`Release` configurations. These are project settings, not a list of validated platforms. Both configurations use the project root as their source scope, search `include/`, and exclude `tests/`, `examples/`, `build/`, `Debug/`, `Release/`, and `.venv/` from compilation. Keep core implementations in `source/`. Validate C11 support, math functions, language options, ABI, and target MCU before a target build.

## Check coverage

| Check | Coverage |
| --- | --- |
| `public_headers` | Each public header is compiled in a separate translation unit with repeated inclusion; float characteristics are checked |
| Module tests and `example` | Numerical references, bounds, initialization/reset, independent objects, error preservation, and public API composition |
| `test_support` | Absolute/relative tolerances, nonfinite values, negative tolerances, and extreme values |
| `test_support_ndebug` | Checks remain active when `NDEBUG` is defined |
| `*_reject_*` | Process failure for false conditions, NaN, and mismatched values |
| `core_dependencies` | Allowed core headers and known device, OS, allocation, and I/O dependencies |
| `dependency_scanner` | Regression coverage for forbidden inputs, comments, strings, line splicing, and CLI exit codes |
| `format-check` | C/H formatting with the pinned clang-format version |

The `*_reject_*` CTest cases expect a failing process exit as their correct result. Test macros do not use `assert`. When splitting tests into helper functions, propagate failure returns to the caller.

The dependency checker is a lexical guard that ignores comments and string literals; it is not a complete C preprocessor or call-graph analyzer. Review macro-generated headers/identifiers and indirect device access alongside actual SDK-free builds. The standard-header allowlist contains only headers needed by the core; validate additions when extending it.

## Reproduction commands

Use the Debug/Release commands in the [README](../README.md). On supported Clang hosts, run address and undefined-behavior checks in a separate directory.

```sh
cmake -S . -B build/host-sanitize \
    -DCMAKE_C_COMPILER=clang -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON \
    -DCMAKE_C_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
    -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
cmake --build build/host-sanitize --parallel
ctest --test-dir build/host-sanitize --output-on-failure
```

GitHub Actions targets GCC and Clang in Debug and Release on Ubuntu 24.04. A workflow definition is separate from a successful remote run. Host tests do not establish MCU execution time, ADC/PWM timing, or control-system stability.

## Verified environments

Validation date: 2026-12-15. Source and tests: `82daaa1`. The results below establish host behavior only; no other architecture, MCU, Windows toolchain, or CCS compiler is claimed as verified.

| Item | Result |
| --- | --- |
| macOS host | arm64, Darwin 27.2.0 |
| macOS compiler | Apple Clang 21.0.0 (`clang-2100.4.1.1`) |
| macOS tools | CMake/CTest 4.5.1, Python 3.9.6, clang-format 18.1.8 |
| Clang Debug / Release | CTest 24/24 passed in each; Release uses `-O3 -DNDEBUG` |
| Clang sanitizers | CTest 24/24 passed with AddressSanitizer and UndefinedBehaviorSanitizer |
| Linux host | Docker Linux aarch64, `gcc:14` image |
| GNU compiler | GCC 14.4.0, independent of Apple's `/usr/bin/gcc` alias |
| Linux tools | CMake/CTest 3.31.6, Python 3.13.5 |
| GCC Debug / Release | CTest 24/24 passed in each without a TI SDK or TI environment settings |
| Dependency scanner | 19 core C/header files pass; seven scanner regression tests pass |
| Style | Pinned formatter passes; naming, English comments, Doxygen, initialization declarations, and guards reviewed |
| Core-only build | Static library builds with `BUILD_TESTING=OFF` without Python discovery |
| Direct compiler builds | Clang builds the control-loop example; standalone FLL and the two-axis example also link and run without the SOGI-FLL convenience source |
| Reference reproducibility | All four CSV fixtures reproduce byte-for-byte on Python 3.9.6 |
| CCS | Committed XML configuration reviewed; CCS compilation and device execution not performed |
| GitHub Actions | Workflow configured for GCC/Clang on Ubuntu; remote execution is not included in these local results |

The Linux container received only a read-only source mount. Build outputs and package installation stayed in its temporary filesystem. Image digest: `sha256:ae5dd864170e7b0829922d8f25a9bf69443d304ef2b86aef6f86b858a4899779`.

To repeat the GCC checks from the repository root with Docker available:

```sh
docker run --rm --mount "type=bind,source=$PWD,target=/src,readonly" \
    gcc:14@sha256:ae5dd864170e7b0829922d8f25a9bf69443d304ef2b86aef6f86b858a4899779 \
    bash -c 'set -eu
apt-get update -qq
apt-get install -y -qq cmake python3
for mode in Debug Release; do
    cmake -S /src -B /tmp/host-$mode -DCMAKE_C_COMPILER=gcc \
        -DCMAKE_BUILD_TYPE=$mode -DBUILD_TESTING=ON
    cmake --build /tmp/host-$mode -j4
    ctest --test-dir /tmp/host-$mode --output-on-failure
done'
```

Package repositories can change the CMake/Python versions installed by that command; inspect versions in each run. The verified container architecture was aarch64.

Direct Clang example build:

```sh
mkdir -p build
clang -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -ffp-contract=off \
    -Iinclude -Iexamples source/*.c examples/control_loop.c examples/main.c \
    -lm -o build/control_loop_direct
./build/control_loop_direct
```

Detailed response models, tolerances, convergence measurements, and DC limitations are recorded in [validation.md](validation.md). No performance optimization, real-time scheduling guarantee, or hardware protection behavior is claimed.

Independent FLL and two-axis composition checks:

```sh
clang -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -ffp-contract=off \
    -Iinclude tests/test_fll.c source/pelib_filter.c source/pelib_limit.c \
    -lm -o build/fll_independent
./build/fll_independent

clang -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -ffp-contract=off \
    -Iinclude -Iexamples tests/test_frequency_tracking.c examples/frequency_tracking.c \
    source/pelib_filter.c source/pelib_limit.c \
    -lm -o build/dual_fll_independent
./build/dual_fll_independent
```

## Numeric build contract checks

The consolidated filter and numeric-format configuration pass Clang Debug/Release and F32-only
CTest runs (27/27 each). Core-only builds pass with F64 enabled and disabled. Public definitions
propagate through `pelib::pelib`; direct consumers default to `PELIB_ENABLE_F64=1` and may select 0.
Compile checks reject invalid option values and deliberately unsupported float/double formats.
The comparison tests cover opposite `DBL_MAX` values without accepting overflow as equality and
remain active under `NDEBUG`. These checks establish infrastructure, not completion of the F64
algorithm families scheduled in the roadmap.

## Dual-precision filter verification

On the macOS Clang host, the complete filter API passes Debug and Release CTest runs
(37/37 each), and the F64-disabled Release build passes 29/29. Public-header compilation
rejects F64 types/functions when disabled, and the disabled archive exports no F64 symbols.
The pinned formatter and dependency scanner pass. These results cover host behavior;
they do not qualify CCS, an MCU ABI, execution time or hardware I/O.

## Sensor foundation verification

The filter and sensor foundation passes 43/43 tests in Clang Debug, Release and
AddressSanitizer/UndefinedBehaviorSanitizer builds, and 32/32 in the F64-disabled Release
build. GCC 14.4.0 in the pinned Linux aarch64 container above passes 43/43 in both Debug
and Release. Sensor tests cover both precisions, correction, explicit offset calibration,
NTC resistance/temperature and every 18-bit ADC code through direct and serial decoding.
The sensor configuration includes an explicit correction field; all repository callers
initialize it. Physical acquisition, target compilation and MCU timing remain unverified.

## Controller foundation verification

With independent controller terms and full P/PI/PD/PID compositions, Clang Debug, Release
and AddressSanitizer/UndefinedBehaviorSanitizer builds pass 48/48 tests each. The F64-disabled
Release build passes 34/34. The simple PI regression and integration example remain passing.
These controller results are from the macOS host; the preceding GCC result covers the
filter/sensor foundation before the controller extensions.


## Numerical foundation verification

On 2026-12-15, numerical source `7c218d6` passes 57/57 tests in Clang Debug,
Release and AddressSanitizer/UndefinedBehaviorSanitizer, and 38/38 in the F64-disabled
Release build. GCC 14.4.0 in the pinned Linux aarch64 container passes 57/57 in Debug
and Release. This includes full controllers, integer/real utilities, all frame and angle
operations, and the existing filter/sensor/integration regressions.

Core-only ON/OFF builds require no Python discovery. Disabled archives contain no F64
exports; public filter/limit/sensor/ramp/PID/frame F64 declarations are unavailable when
disabled. Public-header isolation, the pinned formatter and dependency checks pass.
All six CSV fixtures reproduce byte-for-byte using the four reference generators.
The [I/O integration contract](io_integration.md) assigns ADC/NTC register, trigger and
transport behavior to the application. No CCS build, MCU timing or physical acquisition
has been validated by these host checks.


## Synchronization and modulation verification

On 2026-12-15, source `abc3480` passes 71/71 tests in Clang Debug, Release and
AddressSanitizer/UndefinedBehaviorSanitizer, and 45/45 with F64 disabled. GCC 14.4.0
in the pinned Linux aarch64 image passes 71/71 in both Debug and Release. These checks
include independent sequence extraction, optional DSOGI-FLL, basic/SRF/SOGI/DSRF PLL,
cached sequence decoupling, SVPWM, third-harmonic injection and timer compare counts.

Core-only ON/OFF builds discover no Python. Independent headers, disabled F64 declaration
visibility and absence of F64 archive exports pass. A direct compiler consumer links and
runs the basic PLL, rotating SVPWM and count conversion against either core archive.
All nine CSV fixtures from seven reference generators reproduce byte-for-byte. The pinned
formatter and dependency checks pass. Target compilation, physical I/O and timing are
outside these host results.
