"""Check that missing evidence and public API drift prevent delivery."""

import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import sys
import re
import json
import hashlib
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    with patch.object(sys, "path", [str(ROOT / "tools")] + sys.path):
        spec.loader.exec_module(module)
    return module


class DeliveryTests(unittest.TestCase):
    def test_ccs_matrix_covers_each_setting_once(self):
        module = load_tool("check_ccs")
        variants = module.build_variants()
        self.assertEqual(len(variants), 12)
        self.assertEqual(len({item["library"] for item in variants}), 12)
        for floating in ("softlib", "fpu32", "fpu64"):
            for f64 in (False, True):
                self.assertEqual({item["build_type"] for item in variants
                                  if item["float_support"] == floating and item["f64"] == f64},
                                 {"Debug", "Release"})
        self.assertTrue(all("F64" not in name
                            for name in module.public_functions(f64=False)))

    def test_ccs_project_preserves_format_and_applies_settings(self):
        module = load_tool("check_ccs")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / ".cproject"
            for variant in module.build_variants():
                module.configure_variant(path, variant)
                self.assertIn("<?fileVersion 4.0.0?>", path.read_text())
                compilers = [tool for tool in ET.parse(path).findall(".//tool")
                             if tool.get("name") == "C2000 Compiler"]
                self.assertEqual(len(compilers), 2)
                for compiler in compilers:
                    floating = [option.get("value").rsplit(".", 1)[-1]
                                for option in compiler.findall("option")
                                if option.get("superClass", "").endswith(".FLOAT_SUPPORT")]
                    self.assertEqual(floating, [variant["float_support"]])
                    definitions = [value.get("value") for value in compiler.findall(".//listOptionValue")
                                   if value.get("value", "").startswith("PELIB_ENABLE_F64")]
                    self.assertEqual(definitions, [f"PELIB_ENABLE_F64={int(variant['f64'])}"])

    def test_ccs_delivery_rejects_incomplete_or_corrupted_matrix(self):
        module = load_tool("build_docs")
        variants = module.build_variants()
        report = {"revision": "revision", "status": "passed", "abi": "EABI",
                  "fp_mode": "strict", "functions": module.public_functions(),
                  "execution": "build-and-link-only", "variants": variants}
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for variant in variants:
                data = variant["library"].encode()
                (root / variant["library"]).write_bytes(data)
                variant.update(status="passed", functions=module.public_functions(f64=variant["f64"]),
                               sha256=hashlib.sha256(data).hexdigest())
            module.validate_ccs(report, root, "revision")
            with self.assertRaisesRegex(ValueError, "twelve unique"):
                module.validate_ccs({**report, "variants": variants[:-1]}, root, "revision")
            variant = variants[-1]
            variant["f64"] = True
            with self.assertRaisesRegex(ValueError, "settings or API mismatch"):
                module.validate_ccs(report, root, "revision")
            variant["f64"] = False
            (root / variant["library"]).write_bytes(b"corrupted")
            with self.assertRaisesRegex(ValueError, "checksum"):
                module.validate_ccs(report, root, "revision")

    def test_translation_catalog_is_complete_and_preserves_code(self):
        module = load_tool("build_docs")
        catalog = module.translation_catalog()
        for header in (ROOT / "include/pelib").glob("*.h"):
            original = header.read_text()
            translated = module.rewrite_comments(original, catalog.__getitem__)
            comments = re.compile(r"/\*.*?\*/|//[^\n]*", re.S)
            self.assertEqual(comments.sub("", original), comments.sub("", translated))
        with self.assertRaises(KeyError):
            module.rewrite_comments("/*! @brief New undocumented translation. */", catalog.__getitem__)
        for bad in ({}, {**catalog, "Removed description.": "삭제된 설명."}):
            with patch.object(module.json, "loads", return_value=bad):
                with self.assertRaisesRegex(ValueError, "Translation drift"):
                    module.translation_catalog()

    def test_empty_delivery_evidence_is_rejected(self):
        module = load_tool("build_docs")
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                module.load_reports(Path(directory), "revision")
            (Path(directory) / "host.json").write_text(json.dumps(
                {"revision": "different", "status": "passed"}))
            with self.assertRaisesRegex(ValueError, "mixed-revision"):
                module.load_reports(Path(directory), "revision")

    def test_document_links_require_files_and_anchors(self):
        module = load_tool("build_docs")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "index.html").write_text('<a href="api.html#entry">API</a>')
            with self.assertRaises(ValueError):
                module.check_links(root)
            (root / "api.html").write_text('<h1 id="different">API</h1>')
            with self.assertRaises(ValueError):
                module.check_links(root)
            (root / "api.html").write_text('<h1 id="entry">API</h1>')
            module.check_links(root)

    def test_object_embedded_svg_requires_an_asset(self):
        module = load_tool("build_docs")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "index.html").write_text('<object data="pid.svg" type="image/svg+xml"></object>')
            with self.assertRaises(ValueError):
                module.check_links(root)
            (root / "pid.svg").write_text('<svg xmlns="http://www.w3.org/2000/svg"/>')
            module.check_links(root)

    def test_cmake_cache_accepts_explicit_compiler_type(self):
        module = load_tool("collect_results")
        for kind in ("FILEPATH", "STRING", "UNINITIALIZED"):
            cache = module.parse_cache(f"// Comment\nCMAKE_C_COMPILER:{kind}=/usr/bin/clang\n")
            self.assertEqual(cache["CMAKE_C_COMPILER"], "/usr/bin/clang")

    def test_reject_failed_missing_duplicate_or_skipped_test(self):
        module = load_tool("collect_results")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "junit.xml"
            for body in ('', '<testcase name="one"><failure/></testcase>',
                         '<testcase name="one"><skipped/></testcase>',
                         '<testcase name="one" status="notrun"/>',
                         '<testcase name="one"/><testcase name="one"/>'):
                path.write_text(f"<testsuite>{body}</testsuite>")
                with self.assertRaises(ValueError):
                    module.read_tests(path, ["one"])
            path.write_text('<testsuite><testcase name="one" time="0.2"/></testsuite>')
            self.assertEqual(module.read_tests(path, ["one"])[0]["name"], "one")

    def test_public_inventory_requires_documented_declarations(self):
        module = load_tool("check_ccs")
        names = module.public_functions()
        for name in ("stepPidCtrlF32", "stepPllF64", "convertNtcF32", "stepSogiF64"):
            self.assertIn(name, names)
        for name in ("decodeAdc18", "dutyToCompareF32", "stepBuckVoltageF32", "encodeDac12Word"):
            self.assertNotIn(name, names)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            headers = root / "include/pelib"
            headers.mkdir(parents=True)
            (headers / "test.h").write_text("int missingDocumentation(void);\n")
            with self.assertRaises(ValueError):
                module.public_functions(root)


if __name__ == "__main__":
    unittest.main()
