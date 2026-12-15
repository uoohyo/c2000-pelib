"""Compile consumers with supported and deliberately unsupported numeric settings."""

from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    compiler, include = sys.argv[1:]
    cases = [
        ("default", "", True),
        ("f32_only", "#define PELIB_ENABLE_F64 0\n", True),
        ("dual", "#define PELIB_ENABLE_F64 1\n", True),
        ("invalid_option", "#define PELIB_ENABLE_F64 2\n", False),
        ("narrow_float", "#undef FLT_MANT_DIG\n#define FLT_MANT_DIG 16\n", False),
        ("narrow_double", "#undef DBL_MANT_DIG\n#define DBL_MANT_DIG 24\n", False),
        ("narrow_double_f32", "#define PELIB_ENABLE_F64 0\n#undef DBL_MANT_DIG\n"
                              "#define DBL_MANT_DIG 24\n", False),
    ]
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        for name, settings, accepted in cases:
            source = root / (name + ".c")
            source.write_text('#include <float.h>\n' + settings +
                              '#include "pelib/pelib_status.h"\n'
                              '#include "pelib/pelib_status.h"\n'
                              'int main(void) { return CONTROL_OK; }\n')
            result = subprocess.run([compiler, '-std=c11', '-I' + include, '-c', str(source),
                                     '-o', str(root / (name + '.o'))],
                                    capture_output=True, text=True)
            if (result.returncode == 0) != accepted:
                print(f"{name}: expected accepted={accepted}, exit={result.returncode}")
                print(result.stderr)
                return 1
        for enabled in (0, 1):
            source = root / 'filter_api.c'
            source.write_text('#include "pelib/pelib_filter.h"\n'
                              '#include "pelib/pelib_limit.h"\n'
                              'int main(void) { f64Lpf1State s; double y;\n'
                              'return initLpf1F64(&s, 10.0, 0.001) + '
                              'limitF64(0.5, 0.0, 1.0, &y); }\n')
            result = subprocess.run([compiler, '-std=c11', '-Werror', '-I' + include,
                                     '-DPELIB_ENABLE_F64=' + str(enabled), '-c', str(source),
                                     '-o', str(root / 'filter_api.o')],
                                    capture_output=True, text=True)
            if (result.returncode == 0) != bool(enabled):
                print(f"F64 API visibility: enabled={enabled}, exit={result.returncode}")
                print(result.stderr)
                return 1
    print("Numeric-format compile contracts passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
