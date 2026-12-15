# Portability and validation

## Build contract

The core uses C11 without an SDK, OS, allocation or peripheral access. CMake lists
all numerical sources explicitly. Python is needed only for test tooling;
`BUILD_TESTING=OFF` builds the library alone. `pelib::pelib` propagates include paths,
the precision definition and the Unix math-runtime dependency.

`float` must be binary32 and `double` binary64. `PELIB_ENABLE_F64=OFF` removes F64
APIs but coefficient design still needs binary64. Compile-time checks reject an
incompatible numeric model. GNU/Clang builds enable warnings as errors and disable
FP contraction; fast-math is unsupported.

## Host verification

```sh
cmake -S . -B build/host -DCMAKE_C_COMPILER=clang \
    -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure --output-junit junit.xml
```

Use separate directories for GCC/Clang Debug/Release, Clang Release with
`-DPELIB_ENABLE_F64=OFF`, and Clang Debug with
`-DCMAKE_C_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer"`.
On macOS, `/usr/bin/gcc` may be Apple Clang; check the compiler identity.

Tests cover independent numerical references, boundaries, lifecycle and error
preservation, module composition, isolated public headers, checks under `NDEBUG`,
SDK dependency scanning and delivery evidence validation. Reference generation is
documented in [validation](validation.md).

## CCS C28x matrix

CCS 21.1 / C28x CGT 25.11.1.LTS builds twelve libraries with C11, EABI and strict FP:
Debug/Release × F64 ON/OFF × softlib/fpu32/fpu64. Filenames encode all three settings.
F64 API selection and hardware FP support are independent settings. Match the
consumer's `PELIB_ENABLE_F64`, ABI and floating-point support to the selected library.
FPU32/FPU64 require a compatible MCU. F64-off still requires binary64 intermediates.

```sh
python3 tools/check_ccs.py --ccs-root /Applications/ti/ccs2110/ccs \
    --output build/ccs --revision "$(git rev-parse HEAD)"
```

On Linux, supply the installed CCS root (CI uses `/opt/ti/ccs`). Use a fresh output
directory. Each temporary CCS project is outside the repository. All enabled public
functions must be exported and resolve against the matching C28x runtime; F64-off
libraries must omit F64 functions. Reports record settings and library SHA256 hashes.

The checked-in CCS project includes `source/` and `include/`; host tests, examples and
build output are excluded from compilation. Both configurations default to softlib
and F64 ON. Delivery overrides only temporary project settings.

Link checks use a synthetic memory map. Executables are verification artifacts,
not board firmware. MCU execution, interrupt latency, timing, peripherals and
protection are not tested. Consumers supply their actual linker script and device
integration. Same-revision results and reproduction are available in
[documentation and delivery](documentation.md).
