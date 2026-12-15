"""Check that the core scanner catches dependencies without parsing comments."""

import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "tools/check_core_dependencies.py"
SPEC = importlib.util.spec_from_file_location("core_dependencies", SCRIPT)
SCANNER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SCANNER)


class CoreDependencyTests(unittest.TestCase):
    def test_allows_standard_and_library_headers(self):
        self.assertEqual(SCANNER.find_violations(
            '#include <math.h>\n#include "pelib/pelib_status.h"\n'
            'float f32Value = sinf(1.0F);\n'
        ), [])

    def test_rejects_external_headers(self):
        for header in ["driverlib.h", "F28x_Project.h", "pthread.h", "stdio.h"]:
            with self.subTest(header=header):
                self.assertTrue(SCANNER.find_violations(f'#include "{header}"\n'))

    def test_rejects_platform_and_runtime_calls(self):
        for call in ["malloc(4)", "free(p)", "printf(\"x\")", "sleep(1)",
                     "__sin(1)", "__divf32(1, 2)", "ADC_readResult(1, 0)",
                     "EPWM_setCounterCompareValue(1, 2, 3)", "CAN_sendMessage(1, 2, 8, p)",
                     "SPI_readDataBlockingNonFIFO(1)", "I2C_putData(1, 2)"]:
            with self.subTest(call=call):
                self.assertTrue(SCANNER.find_violations(call))

    def test_rejects_register_access_and_entrypoints(self):
        for code in ["EPwm1Regs.TBPRD = 1;", "AdcaResultRegs.ADCRESULT0;",
                     "HWREG(0x1234) = 1;", "int main(void) {}",
                     "__interrupt void isrAdc(void) {}", "EALLOW;", "EDIS;",
                     "Uint16 u16Value;", "float32 f32Value;", "int16 i16Value;"]:
            with self.subTest(code=code):
                self.assertTrue(SCANNER.find_violations(code))

    def test_ignores_comments_and_string_literals(self):
        code = ('// malloc(4);\n/* #include "driverlib.h" */\n'
                'const char* pcText = "printf(\\\"x\\\");";\n')
        self.assertEqual(SCANNER.find_violations(code), [])

    def test_handles_multiline_comments_and_line_splicing(self):
        self.assertTrue(SCANNER.find_violations('mal\\\nloc(4);'))
        self.assertTrue(SCANNER.find_violations('malloc /* why */ (4);'))
        self.assertTrue(SCANNER.find_violations('# /* why */ include "driverlib.h"'))
        self.assertEqual(SCANNER.find_violations('/* malloc(4)\nADC_readResult(1,0) */'), [])

    def test_cli_reports_failure_and_does_not_scan_tests(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "include/pelib").mkdir(parents=True)
            (root / "source").mkdir()
            (root / "tests").mkdir()
            (root / "tests/test.c").write_text('printf("allowed in tests");')
            command = [sys.executable, str(SCRIPT), str(root)]
            self.assertEqual(subprocess.run(command, capture_output=True).returncode, 0)
            (root / "source/bad.c").write_text('#include "driverlib.h"\n')
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("source/bad.c", result.stdout)


if __name__ == "__main__":
    unittest.main()
