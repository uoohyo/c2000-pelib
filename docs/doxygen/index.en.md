# pelib C API

Portable C11 numerical building blocks for power electronics and control.
Start with the public headers in the **Files** index; structures describe
configuration, state and outputs. Every function documents its units,
preconditions and failure behavior.

- **Signals:** scalar utilities, limiting, ramps, sensor conversion, calibration and NTC.
- **Filters:** first/second-order filters, SOGI, independent FLL and their compositions.
- **Control:** P/I/D terms, PI/PD/PID, frames, PLL and SVPWM.

Objects are caller-owned. Initialize an object before stepping it, and use its
API to change settings. Failed operations preserve state and outputs. Keep
configuration, object and output storage separate as documented. The core performs
no allocation or peripheral access; acquisition, scheduling and protection belong
to the application.

`PELIB_ENABLE_F64`: Enable the binary64 public API; use the same setting in consumers.

`float` must be binary32 and `double` binary64. F32 and F64 APIs use distinct
types and names. Define `PELIB_ENABLE_F64=0` consistently in the library and
consumer to omit the F64 API; coefficient calculations still require binary64.
This reference shows both precisions. C28x downloads offer F64-enabled and F64-disabled variants.

## Build and use

```sh
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Release
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure
```

Link the CMake target `pelib::pelib`, or include `pelib/pelib_<module>.h` and
link the library and your standard math runtime. C28x downloads use TI CGT
25.11.1.LTS, EABI, C11 and strict floating-point mode. Choose one of twelve
libraries: Debug/Release × F64 ON/OFF × softlib/fpu32/fpu64. Consumers must
match these settings. FPU variants require compatible hardware. Supply your application's actual memory map and peripheral integration.

See @ref verification for this revision's individual test results and target
build/link evidence. Host numerical tests do not establish MCU execution,
interrupt timing, peripheral behavior or power-stage protection.

[한국어](../ko/index.html) · [Downloads](../index.html) ·
[Source and integration examples](https://github.com/uoohyo/c2000-pelib)

See @ref control_blocks for signal-flow diagrams and @ref code_relationships for C state ownership and dependencies. [Download PDF](../pelib-en.pdf).

Control blocks appear in the execution functions' detailed descriptions. Structure pages show Doxygen member relationship diagrams; file pages show header dependencies.
