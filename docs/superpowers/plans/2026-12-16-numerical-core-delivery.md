# Numerical core and C28x delivery

## Scope

Provide filters and frequency tracking, P/I/D and PID compositions, PLLs, sensor
scaling and calibration, NTC conversion, scalar utilities, ramps, coordinate
transforms and voltage modulation. Keep the core independent of device protocols
and timer encodings. Public files use the `pelib_` prefix and the existing C style.

## Implementation

1. Remove device-specific parsing and timer calculations with their tests and
   documentation. Preserve independent numerical regression fixes and all retained
   public contracts. Verify the host suite with F64 enabled and disabled.
2. Build Debug/Release × F64 ON/OFF × softlib/FPU32/FPU64 using C28x 25.11.1,
   C11, EABI and strict floating-point semantics. Use the matching runtime for
   each variant, verify its exported API and link every enabled function.
3. Publish all twelve libraries with unambiguous filenames and settings metadata,
   the common headers, raw verification results, and English/Korean Doxygen sites.
   Reject missing variants, mixed revisions, failed checks and stale translations.

## Verification

- Retained PID, PLL, sensor/NTC, filter, frame and modulation tests pass.
- Device-specific APIs and obsolete scope documents are absent.
- Disabled F64 variants contain no F64 public symbols.
- Each floating-point configuration links its complete public API with its TI runtime.
- Both languages show the same API and every Korean description renders correctly.
- Published checksums, variant identities and offline links are valid.

Target checks establish build and link compatibility only. FPU32/FPU64 binaries
require a matching MCU; execution, timing and physical integration remain outside
the validation scope.
