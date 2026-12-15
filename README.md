# c2000-pelib

A portable C11 control and signal-processing library project. The core is independent of any specific DSP, MCU, operating system, or TI SDK. Applications own sample acquisition, execution timing, and device outputs.

The current scope is **repository structure, common status codes, coding standards, and host build/test infrastructure**. Limiters, PI controllers, filters, sensor processing, SOGI, FLL, and coordinate transforms are planned in the [development roadmap](docs/development_plan.md) and are not yet implemented.

## Repository layout

| Path | Purpose |
| --- | --- |
| `include/control/` | Public C headers and common error contracts |
| `source/` | Numerical core implementations; currently empty |
| `tests/` | Header isolation, test helpers, and dependency-checker regression tests |
| `examples/` | Host and application examples; currently empty |
| `tools/` | Core dependency checks |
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

Currently, `pelib::pelib` is a [CMake INTERFACE target](https://cmake.org/cmake/help/latest/command/add_library.html#interface-libraries) that provides C11 requirements and include paths. It does not produce an `.a` or `.lib` archive. When adding the first core implementation, convert `pelib` to a `STATIC` target and list its source files explicitly. Passing these tests does not establish algorithm correctness or device compatibility.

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
