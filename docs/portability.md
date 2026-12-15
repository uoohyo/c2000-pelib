# Portability and validation

## Build boundaries

The host build compiles headers and tests using a C11 compiler and CMake. Python is used only for core dependency checks and checker regression tests. With `BUILD_TESTING=OFF`, CMake does not search for Python. The core target is currently INTERFACE and contains neither numerical implementations nor a binary library.

The CCS project stores C2000 CGT `25.11.1.LTS`, COFF ABI, and `Debug`/`Release` configurations. These are project settings, not a list of validated platforms. Both configurations use the project root as their source scope, search `include/`, and exclude `tests/`, `examples/`, `build/`, `Debug/`, `Release/`, and `.venv/` from compilation. Keep core implementations in `source/`. Validate C11 support, language options, ABI, and target MCU when introducing the first implementation.

## Check coverage

| Check | Coverage |
| --- | --- |
| `public_headers` | Isolated and repeated inclusion of the current public header, and float characteristics |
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

## Verified environment

The following results describe foundation validation on 2026-12-15. They are not a supported-platform list for numerical algorithms.

| Item | Result |
| --- | --- |
| Host | macOS, arm64, Darwin 27.2.0 |
| C compiler | Apple Clang 21.0.0 (`clang-2100.4.1.1`) |
| Tools | CMake/CTest 4.5.1, Python 3.9.6, clang-format 18.1.8 |
| Debug / Release | CTest 11/11 passed in each; Release `-DNDEBUG` confirmed |
| Sanitizers | CTest 11/11 passed with AddressSanitizer and UndefinedBehaviorSanitizer |
| Checker tests | Seven Python dependency-checker regression tests passed |
| Style | C/H formatting, English comments, file Doxygen, include guards, and naming reviewed |
| Header-only configuration | Configured and built with `BUILD_TESTING=OFF` without searching for Python |
| CCS settings | XML parsed and source/include paths checked in both configurations; CCS build not run |
| GitHub Actions | YAML syntax and configuration checked; remote runs and GNU GCC validation not performed |
