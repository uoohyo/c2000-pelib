# C coding standards

These rules apply to C implementations, public headers, tests, and examples in this repository. This document is the source of truth for code presentation; `.clang-format` implements the mechanically checkable rules. Algorithms and object behavior follow the [numerical contracts](docs/numerical_contract.md).

Repository documentation, including the README, design documents, development guides, and code comments, must be written in English. The Korean Doxygen introduction and translation catalog under `docs/doxygen/` provide the requested Korean API edition; source comments remain English.

## Formatting and declarations

- Indent with four spaces. Do not use tabs.
- Use Allman braces: opening braces for functions and control statements go on the next line at the same indentation level as the function or statement.
- Always brace `if`, `else`, `for`, `while`, and `do` bodies, even for a single statement. Place `else` and `else if` on the line after the preceding closing brace.
- Put one space between `if`, `for`, `while`, or `switch` and the opening parenthesis. Keep function names adjacent to the opening parenthesis. Do not add spaces just inside parentheses.
- Put a space after commas and around binary operators. Do not add spaces around `.` or `->`.
- Attach pointer stars to the type: `float* pf32Output;`.
- Keep return types, specifiers, and function names on the same line in declarations and definitions.
- Align types and names in related global declarations, macro values, and member comments within their groups. Do not impose a single alignment column across unrelated groups.
- Group related declarations and operations, separating groups with blank lines. Put each initialization assignment on its own line.
- The formatter uses a 100-column limit. Do not move a return type onto a separate line.

## Naming

| Element | Rule and examples |
| --- | --- |
| Functions | Start with a lowercase action followed by the subject: `initPiF32`, `resetPiF32`, `stepPiF32` |
| Interrupt handlers | Use the `isr` prefix. Interrupt handlers do not belong in the core. |
| Numerical functions | Use `F32` consistently in the same position within a function family |
| Numerical variables, parameters, and members | Prefix matching the actual type's precision, signedness, and width, followed by a meaningful name: `f32SampleTimeSec`, `f64Reference`, `u16SampleCount` |
| Structure variables | Use `st`: `f32PiState stCurrentPi` |
| Pointers | Use `p` plus the pointed-to type prefix: `pf32Output`, `pstState`, `pcText` |
| Numerical types | Precision prefix followed by words: `f32PiState`, `f32Stationary` |
| Control types and status enums | Uppercase with underscores: `CONTROL_STATUS` |
| Macros and enum values | Uppercase with underscores: `CONTROL_OK` |

Do not change a type merely to match a name. TI typedefs are not required. Use `i` for standard `int` without assuming a fixed width, `b` for `bool`, `e` for enum variables, `pc` for character pointers, and `ppc` for pointers to character pointers. Include physical quantities, devices, roles, and units in meaningful names. Retain prefixes for mathematical names such as `f32Kp` and `f32Ts`. Respect external API names and the language entry point `main`.

## Comments and Doxygen

- Write descriptive C comments in English, including file, function, type, member, macro, body, and section comments.
- Begin new C/H files with a `/*! ... */` block containing `@file`, `@author`, `@date`, and `@brief`. Use only verified author and date information.
- Document public function contracts primarily in headers with `@fn`, `@brief`, `@param[in]`, `@param[out]`, and `@return`. Use `@param[in,out]` for modified arguments.
- Describe types with `@struct`, `@union`, or `@enum` as appropriate.
- Place short member and macro descriptions to the right of declarations using `///<`. Explain multiline macros in a Doxygen comment immediately above them.
- Keep body comments brief, explaining intent or context that the code does not make clear. Leave a blank line after long stage comments. Do not add formulaic stage comments to simple calculations.
- Keep change histories, internal task identifiers, review discussions, and unsolicited TODOs out of code.

## Files and headers

- Put implementations in `source/` and public headers in `include/pelib/`. Corresponding `.c` and `.h` files share the same base name, such as `pelib_filter`.
- Do not add CPU prefixes to a CPU-independent core.
- Name application files by role, such as `Machine.c`, `Sequence.c`, or `Fault.c`, and use `main.c` for the executable entry point. Name tests `test_<subject>.c`.
- Group includes by their actual source, such as the standard library, this library, and the application. Add section comments where useful. Do not merge these groups through automatic sorting.
- Use an uppercase, underscore-separated include guard derived from the filename. Add the guard name in a comment on the final `#endif`.
- Keep related global definitions in `.c` files and `extern` declarations in `.h` files in matching groups and order. The core must not contain hidden mutable global state.

## Validation

Install the development tools and run the [README's style-check commands](README.md#coding-style-checks). The formatter is pinned to `clang-format==18.1.8` in `requirements-dev.txt`.

The formatter checks whitespace, braces, pointer placement, and line breaks. Review naming, correspondence between actual types and prefixes, comment language, Doxygen content, units, and file responsibilities separately. Passing formatting checks does not establish compliance with every coding rule.

Configuration reference: [ClangFormat style options](https://clang.llvm.org/docs/ClangFormatStyleOptions.html).
