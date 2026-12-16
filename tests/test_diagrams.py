"""Check diagram ownership semantics and documentation coverage."""

from pathlib import Path
import re
import tempfile
import unittest

from test_delivery import load_tool

ROOT = Path(__file__).resolve().parents[1]


class DiagramTests(unittest.TestCase):
    def test_ownership_excludes_pointers_and_configuration(self):
        module = load_tool("render_diagrams")
        source = '''typedef struct {
            f32LoopState stLoop;
            f32LoopState* pstBorrowed;
            f32Config stConfig;
            f32Angle stAngle;
            float f32Output;
        } f32ContainerState;'''
        self.assertEqual(module.owned_states(source), [
            ("f32ContainerState", "f32LoopState", "stLoop"),
            ("f32ContainerState", "f32Angle", "stAngle")])

    def test_both_precisions_have_the_same_owned_states(self):
        module = load_tool("render_diagrams")
        for header in (ROOT / "include/pelib").glob("*.h"):
            source = header.read_text()
            parts = source.split("#if PELIB_ENABLE_F64")
            if len(parts) == 2:
                self.assertEqual(module.owned_states(parts[0]),
                                 module.owned_states(parts[1].replace("f64", "f32")), header.name)

    def test_dependencies_include_header_and_source_but_not_common_status(self):
        module = load_tool("render_diagrams")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "include/pelib").mkdir(parents=True)
            (root / "source").mkdir()
            (root / "include/pelib/pelib_sensor.h").write_text(
                '#include "pelib_filter.h"\n#include "pelib_status.h"\n')
            (root / "source/pelib_sensor.c").write_text(
                '#include "pelib/pelib_sensor.h"\n#include "pelib/pelib_limit.h"\n')
            self.assertEqual(module.module_dependencies(root), [
                ("pelib_sensor", "pelib_filter"), ("pelib_sensor", "pelib_limit")])

    def test_control_images_are_attached_to_api_comments_in_both_precisions(self):
        module = load_tool("render_diagrams")
        images = module.inline_images()
        figures = {path.name.replace(".dot", ".svg")
                   for path in (ROOT / "docs/doxygen/diagrams").glob("*.dot")}
        self.assertEqual(set(images.values()), figures)
        for name, image in images.items():
            if name.endswith("F32"):
                self.assertEqual(images[name[:-3] + "F64"], image)
        module = load_tool("build_docs")
        comment = "/*! @fn stepExampleF32\n * @brief Example.\n * @details\n * @image html pid.svg\n */"
        translated = module.rewrite_comments(comment, lambda prose: "설명.")
        self.assertIn("@image html pid.svg", translated)
        self.assertIn("@details", translated)

    def test_all_modules_and_figures_are_documented_in_both_languages(self):
        expected = {path.stem for path in (ROOT / "docs/doxygen/diagrams").glob("*.dot")}
        expected |= {"modules", "owns_sensor", "owns_filter", "owns_pid", "owns_pll"}
        for language in ("en", "ko"):
            pages = "\n".join((ROOT / f"docs/doxygen/{page}.{language}.md").read_text()
                              for page in ("blocks", "relationships"))
            actual = re.findall(r'src="diagrams/(\w+)\.svg"', pages)
            self.assertEqual(len(actual), len(set(actual)))
            self.assertEqual(set(actual), expected)
            for source in (ROOT / "source").glob("*.c"):
                self.assertIn(source.stem + ".h", pages)


if __name__ == "__main__":
    unittest.main()
