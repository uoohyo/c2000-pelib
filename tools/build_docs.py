"""Build public English/Korean Doxygen sites from verified delivery evidence."""

import argparse
import hashlib
import html
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from urllib.parse import unquote, urlsplit

from check_ccs import build_variants, public_functions
from collect_results import read_tests
from render_diagrams import render_diagrams, validate_inline_diagrams
from build_pdf import build_pdf


ROOT = Path(__file__).resolve().parents[1]
COMMENTS = re.compile(r"/\*!([\s\S]*?)\*/|///<([^\n]*)")
PROSE = re.compile(r"(@(?:brief|return)\s+|@param\[[^\]]+\]\s+\w+\s+)([\s\S]*)")
HOSTS = {"gcc-debug", "gcc-release", "clang-debug", "clang-release", "clang-f32", "clang-sanitize"}


def rewrite_comments(source, translate):
    def rewrite(match):
        if match[2] is not None:
            # Block comments keep multiline macro descriptions separate from preprocessor lines.
            return "/**< " + translate(" ".join(match[2].split())) + " */"
        text = re.sub(r"^\s*\* ?", "", match[1], flags=re.M).strip()
        parts = []
        for part in re.split(r"\n(?=@)", text):
            prose = PROSE.fullmatch(part)
            if prose:
                part = prose[1] + translate(" ".join(prose[2].split()))
            elif not part.startswith("@"):
                part = translate(" ".join(part.split()))
            # Bare @fn names hide declarations in Doxygen; attach to the adjacent prototype.
            elif part.startswith(("@author ", "@date ", "@fn ")):
                continue
            parts.append(part)
        return "/*!\n * " + "\n * ".join(parts) + "\n */"
    return COMMENTS.sub(rewrite, source)


def prose_inventory():
    entries = set()
    for path in sorted((ROOT / "include/pelib").glob("*.h")):
        rewrite_comments(path.read_text(encoding="utf-8"), lambda text: entries.add(text) or text)
    return entries


def translation_catalog():
    catalog = json.loads((ROOT / "docs/doxygen/ko.json").read_text(encoding="utf-8"))
    expected = prose_inventory()
    if set(catalog) != expected:
        raise ValueError(f"Translation drift: missing={sorted(expected - set(catalog))}, "
                         f"stale={sorted(set(catalog) - expected)}")
    if any(not re.search(r"[가-힣]", value) for value in catalog.values()):
        raise ValueError("Every translated description must contain Korean prose")
    return catalog


def validate_ccs(ccs, directory, revision):
    if (ccs["revision"] != revision or ccs["status"] != "passed"
            or ccs["abi"] != "EABI" or ccs["fp_mode"] != "strict"
            or ccs["functions"] != public_functions()
            or ccs["execution"] != "build-and-link-only"):
        raise ValueError("CCS report does not match the public API, settings and revision")
    expected = {variant["library"]: variant for variant in build_variants()}
    actual = {variant["library"]: variant for variant in ccs["variants"]}
    if len(ccs["variants"]) != len(expected) or set(actual) != set(expected):
        raise ValueError("CCS report must contain all twelve unique build variants")
    if {path.name for path in directory.glob("*.lib")} != set(expected):
        raise ValueError("CCS libraries do not match the complete build matrix")
    for name, settings in expected.items():
        variant = actual[name]
        if (any(variant[key] != value for key, value in settings.items())
                or variant["status"] != "passed"
                or variant["functions"] != public_functions(f64=settings["f64"])):
            raise ValueError(f"CCS variant settings or API mismatch: {name}")
        library = directory / name
        if not library.stat().st_size or hashlib.sha256(library.read_bytes()).hexdigest() != variant["sha256"]:
            raise ValueError(f"CCS library checksum mismatch: {name}")


def load_reports(directory, revision):
    hosts = {}
    for path in directory.rglob("host.json"):
        report = json.loads(path.read_text())
        if report["revision"] != revision or report["status"] != "passed":
            raise ValueError(f"Unverified or mixed-revision report: {path}")
        name = report["name"]
        if name in hosts:
            raise ValueError(f"Duplicate host report: {name}")
        tests = read_tests(path.with_name("junit.xml"), report["expected_tests"])
        if tests != report["tests"]:
            raise ValueError(f"JUnit and summary disagree: {path}")
        hosts[name] = report
    if set(hosts) != HOSTS:
        raise ValueError(f"Host reports must cover exactly {sorted(HOSTS)}")
    paths = list(directory.rglob("ccs.json"))
    if len(paths) != 1:
        raise ValueError("Exactly one CCS report is required")
    ccs = json.loads(paths[0].read_text())
    validate_ccs(ccs, paths[0].parent, revision)
    return hosts, ccs, paths[0].parent


def results_page(hosts, ccs, language):
    korean = language == "ko"
    title = "검증 결과" if korean else "Verification results"
    text = [f"# {title} {{#verification}}", "", f"Commit: `{ccs['revision']}`", ""]
    text += ["호스트에서 수치 동작을 시험했습니다. CCS 검증은 빌드·링크만 수행하며 MCU에서 실행하지 않았습니다."
             if korean else "Numerical tests ran on hosts. CCS verification builds and links only; it does not execute on an MCU.",
             "", "| 구성 | 컴파일러 | F64 | 통과 / 전체 |" if korean else
             "| Configuration | Compiler | F64 | Passed / Total |", "| --- | --- | --- | --- |"]
    for name, report in sorted(hosts.items()):
        count = len(report["tests"])
        text.append(f"| {name} | {report['compiler']} | {report['f64']} | {count} / {count} |")
    text += ["", f"CCS {ccs['ccs']}; {ccs['compiler']}; {ccs['abi']}; {ccs['fp_mode']}.", "",
             "| 라이브러리 | 공개 함수 링크 |" if korean else "| Library | Public functions linked |",
             "| --- | ---: |"]
    text += [f"| `{variant['library']}` | {len(variant['functions'])} |" for variant in ccs["variants"]]
    text += ["",
             "[라이브러리·헤더·원본 결과 다운로드](../pelib-package.zip)" if korean else
             "[Download libraries, headers and raw results](../pelib-package.zip)", "",
             "## 개별 테스트" if korean else "## Individual tests", "",
             "각 행은 CTest 시험 항목이며 모든 입력 조합에 대한 증명을 의미하지 않습니다."
             if korean else "Each row is a CTest case, not a proof over every possible input.", ""]
    text += ["각 셀은 통과 여부와 실행 시간(초)입니다. —는 해당 구성에서 빌드하지 않는 시험입니다."
             if korean else "Cells show a pass and elapsed seconds. — means the case is not built in that configuration.", ""]
    columns = sorted(hosts)
    cases = {name: {test["name"]: test["seconds"] for test in hosts[name]["tests"]}
             for name in columns}
    text += ["| " + ("시험" if korean else "Test") + " | " + " | ".join(columns) + " |",
             "| " + " | ".join(["---"] * (len(columns) + 1)) + " |"]
    for test in sorted(set().union(*(set(tests) for tests in cases.values()))):
        cells = [(f"{'통과' if korean else 'Pass'} {cases[name][test]:.6f}"
                  if test in cases[name] else "—") for name in columns]
        text.append(f"| {test} | " + " | ".join(cells) + " |")
    return "\n".join(text)


def api_inventory(path):
    root = ET.parse(path).getroot()
    return {(item.get("kind"), item.findtext("name"))
            for item in root.findall(".//member") + root.findall("compound")}


class Links(HTMLParser):
    def __init__(self, source):
        super().__init__()
        self.links = []
        self.anchors = set()
        self.text = []
        self.feed(source)

    def handle_data(self, data):
        self.text.append(data)

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if "id" in attrs:
            self.anchors.add(attrs["id"])
        if tag == "a" and "name" in attrs:
            self.anchors.add(attrs["name"])
        for attribute in (("href", "src", "data") if tag == "object" else ("href", "src")):
            if attribute in attrs:
                self.links.append(attrs[attribute])


def check_links(directory):
    pages = {path.resolve(): Links(path.read_text(encoding="utf-8"))
             for path in directory.rglob("*.html")}
    for path, page in pages.items():
        for link in page.links:
            url = urlsplit(link)
            if url.scheme or url.netloc:
                continue
            target = (path.parent / unquote(url.path)).resolve() if url.path else path
            if not target.is_file():
                raise ValueError(f"Broken document link: {path.name}: {link}")
            if url.fragment and target in pages and unquote(url.fragment) not in pages[target].anchors:
                raise ValueError(f"Broken document anchor: {path.name}: {link}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reports", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    args = parser.parse_args()
    catalog = translation_catalog()
    hosts, ccs, ccs_directory = load_reports(args.reports, args.revision)
    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        parser.error("Use an empty output directory to avoid publishing stale generated files")
    output.mkdir(parents=True, exist_ok=True)
    work = output.parent / (output.name + "-inputs")
    diagrams = render_diagrams(work / "diagrams")
    pdfs = []
    inline_evidence = {}
    for language, doxygen_language in (("en", "English"), ("ko", "Korean")):
        inputs = work / language
        inputs.mkdir(parents=True, exist_ok=True)
        for header in sorted((ROOT / "include/pelib").glob("*.h")):
            source = rewrite_comments(header.read_text(encoding="utf-8"),
                                      catalog.__getitem__ if language == "ko" else lambda value: value)
            source = source.replace("\n */", "\n * @see control_blocks\n * @see code_relationships\n */", 1)
            (inputs / header.name).write_text(source, encoding="utf-8")
        shutil.copy2(ROOT / f"docs/doxygen/index.{language}.md", inputs / "index.md")
        for name in ("blocks", "relationships"):
            shutil.copy2(ROOT / f"docs/doxygen/{name}.{language}.md", inputs / f"{name}.md")
        shutil.copytree(work / "diagrams", output / language / "diagrams")
        (inputs / "results.md").write_text(results_page(hosts, ccs, language), encoding="utf-8")
        config = (ROOT / "docs/doxygen/Doxyfile").read_text()
        config += (f'\nIMAGE_PATH = "{work / "diagrams"}"\nINPUT = "{inputs}"\nOUTPUT_DIRECTORY = "{output / language}"\n'
                   f'USE_MDFILE_AS_MAINPAGE = "{inputs / "index.md"}"\n'
                   f'OUTPUT_LANGUAGE = {doxygen_language}\nPROJECT_NUMBER = {args.revision[:12]}\n'
                   f'GENERATE_TAGFILE = "{work / (language + ".tag")}"\n')
        config_path = work / f"Doxyfile.{language}"
        config_path.write_text(config, encoding="utf-8")
        subprocess.run(["doxygen", str(config_path)], check=True, cwd=ROOT)
        inline_evidence[language] = validate_inline_diagrams(output / language, work / (language + ".tag"))
    inventory = api_inventory(work / "en.tag")
    if inventory != api_inventory(work / "ko.tag"):
        raise ValueError("English and Korean API inventories differ")
    if {name for kind, name in inventory if kind == "function"} != set(public_functions()):
        raise ValueError("Doxygen did not include every public function")
    korean_text = " ".join(" ".join(
        " ".join(Links(path.read_text(encoding="utf-8")).text)
        for path in (output / "ko").glob("*.html")).split())
    missing = [source for source, translated in catalog.items() if translated not in korean_text]
    if missing:
        raise ValueError(f"Korean descriptions missing from rendered pages: {missing}")
    for language in ("en", "ko"):
        pdfs.append(build_pdf(output / language, work / (language + ".tag"),
                              output / f"pelib-{language}.pdf", language, args.revision))
    offline_download = '<p><a href="pelib-docs.zip">Offline English / 한국어 documentation</a></p>'
    index = ('<!doctype html><html lang="en"><meta charset="utf-8">'
             '<meta name="viewport" content="width=device-width, initial-scale=1">'
             '<title>pelib documentation</title><h1>pelib</h1>'
             '<p><a href="en/index.html" lang="en">English</a> · '
             '<a href="ko/index.html" lang="ko">한국어</a></p>'
             f'<p>Commit: <code>{html.escape(args.revision)}</code></p>'
             '<p><a href="pelib-package.zip">Libraries, headers and test results</a></p>'
             '<p><a href="en/control_blocks.html">Control blocks</a> · '
             '<a href="ko/control_blocks.html">제어 블록도</a></p>'
             '<p><a href="pelib-en.pdf">English PDF</a> · '
             '<a href="pelib-ko.pdf">한국어 PDF</a></p>'
             + offline_download + '</html>')
    (output / "index.html").write_text(index, encoding="utf-8")
    (output / ".nojekyll").touch()
    manifest = {"revision": args.revision,
                "doxygen": subprocess.check_output(["doxygen", "--version"], text=True).strip(),
                "translated_descriptions": len(catalog), "diagrams": diagrams, "pdfs": pdfs,
                "inline_diagrams": inline_evidence,
                "public_functions": len(public_functions()), "host_configurations": sorted(hosts),
                "target": {key: value for key, value in ccs.items() if key not in ("functions", "variants")},
                "variants": [{key: value for key, value in variant.items() if key != "functions"}
                             for variant in ccs["variants"]]}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    with zipfile.ZipFile(output / "pelib-package.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        for path in sorted((ROOT / "include").rglob("*.h")):
            archive.write(path, path.relative_to(ROOT))
        for path in sorted(ccs_directory.glob("*.lib")):
            archive.write(path, "lib/" + path.name)
        for path in sorted(args.reports.rglob("*")):
            if path.is_file() and path.suffix in (".json", ".xml", ".log", ".map"):
                archive.write(path, "results/" + str(path.relative_to(args.reports)))
        archive.writestr("REVISION", args.revision + "\n")
        archive.write(output / "manifest.json", "manifest.json")
        archive.writestr("README.txt", "C28x EABI, C11, strict floating-point semantics.\n"
                         "Choose ONE library: Debug/Release x F64 on/off x softlib/fpu32/fpu64.\n"
                         "Match the application's floating-point mode and PELIB_ENABLE_F64 setting.\n"
                         "FPU32/FPU64 require a compatible MCU. See manifest.json for settings and hashes.\n"
                         "Use a board-specific linker script. Hardware execution is not verified.\n")
    with zipfile.ZipFile(output / "pelib-docs.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(output.rglob("*")):
            if path.is_file() and path.name != "pelib-docs.zip":
                if path == output / "index.html":
                    archive.writestr("index.html", index.replace(offline_download, ""))
                else:
                    archive.write(path, path.relative_to(output))
    with tempfile.TemporaryDirectory(prefix="pelib-docs-") as temporary:
        with zipfile.ZipFile(output / "pelib-docs.zip") as archive:
            archive.extractall(temporary)
        check_links(Path(temporary))
    (output / "SHA256SUMS").write_text("".join(
        hashlib.sha256((output / name).read_bytes()).hexdigest() + "  " + name + "\n"
        for name in ("pelib-package.zip", "pelib-docs.zip", "pelib-en.pdf", "pelib-ko.pdf")))
    check_links(output)
    print(f"Built English/Korean documentation; translated {len(catalog)} descriptions")


if __name__ == "__main__":
    main()
