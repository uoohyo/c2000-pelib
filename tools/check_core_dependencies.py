"""Reject known platform dependencies in the portable C core.

This lexical guard is not a C preprocessor or a complete dependency analysis.
Compiler checks and review remain necessary for macro-expanded dependencies.
"""

from pathlib import Path
import re
import sys


STANDARD_HEADERS = {
    "float.h", "limits.h", "math.h", "stdbool.h", "stddef.h", "stdint.h", "string.h",
}
TOKENS = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', re.S)
INCLUDES = re.compile(r'^\s*#\s*include\s*([<"])([^>"\n]+)[>"]', re.M)
FORBIDDEN = re.compile(
    r'\b(?:malloc|calloc|realloc|free|aligned_alloc|printf|fprintf|sprintf|snprintf|'
    r'puts|putchar|fopen|fclose|fread|fwrite|exit|abort|system|sleep|usleep|'
    r'clock|time|main|pthread_\w+|thrd_\w+|mtx_\w+|cnd_\w+|'
    r'(?:ADC|EPWM|GPIO|CAN|SPI|I2C)_\w+|SysCtl_\w+|Interrupt_\w+|'
    r'HWREG\w*|__\w+)\s*\(|\b\w+Regs\b|\b__interrupt\b|'
    r'\b(?:EALLOW|EDIS|float32|float64|(?:Uint|int)(?:8|16|32|64)|PINT|\w+_REGS)\b'
)


def find_violations(source):
    """Return readable violations while ignoring comments and string contents."""
    source = re.sub(r'\\\r?\n', '', source)
    without_comments = TOKENS.sub(
        lambda match: re.sub(r'[^\n]', ' ', match[0])
        if match[0].startswith(('//', '/*')) else match[0], source
    )
    violations = []
    for match in INCLUDES.finditer(without_comments):
        header = match[2]
        if header not in STANDARD_HEADERS and not re.fullmatch(
            r'(?:pelib/)?pelib_[a-z0-9_]+\.h', header
        ):
            violations.append(f"external header: {header}")

    code = TOKENS.sub(' ', without_comments)
    for match in FORBIDDEN.finditer(code):
        violations.append(f"platform/runtime dependency: {match[0].strip()}")
    return violations


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
    if not (root / "include/pelib").is_dir() or not (root / "source").is_dir():
        print(f"Missing core directories: {root}", file=sys.stderr)
        return 1

    violations = []
    files = sorted(path for directory in (root / "include/pelib", root / "source")
                   for path in directory.rglob('*') if path.suffix in {'.c', '.h'})
    for path in files:
        for violation in find_violations(path.read_text(encoding="utf-8")):
            violations.append(f"{path.relative_to(root)}: {violation}")
    if violations:
        print('\n'.join(violations))
        return 1
    print(f"Core dependency check passed ({len(files)} C/header files).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
