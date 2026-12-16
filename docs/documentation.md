# Documentation and delivery

The [published site](https://uoohyo.github.io/c2000-pelib/) provides English and
Korean public API references, same-revision verification results and these downloads:

- `pelib-package.zip`: twelve C28x libraries (Debug/Release × F64 ON/OFF × softlib/fpu32/fpu64), public headers, JUnit reports,
  build/link logs, maps and revision identity.
- `pelib-en.pdf` / `pelib-ko.pdf`: printable API references with control blocks, code
  relationships and verification results.
- `pelib-docs.zip`: both offline language editions, both PDFs and the library/result bundle.
  Extract it and open `index.html`.

`SHA256SUMS` identifies both archives and both PDFs. Libraries use C11, EABI, strict
floating-point semantics. Select one library matching the consumer's F64 definition
and floating-point support; FPU variants require a compatible MCU. Each variant's
settings and SHA256 hash are recorded in `manifest.json`.
Link-verification executables are intentionally excluded: their synthetic memory
map is not suitable for any board. No target execution, timing or peripheral
qualification is implied by the reports.

## Pipeline

`.github/workflows/host.yml` runs six host configurations, the formatter and CCS
21.1 / C28x 25.11.1. The CCS image is pinned by digest. Host jobs retain the CTest
inventory and JUnit evidence, including failed-run logs. The documentation job
requires all checks to succeed and rejects missing, failed, skipped, duplicated
or mixed-revision evidence. The F64-disabled configuration intentionally omits F64
tests; the result table marks these as not built.

Only a successful main run may deploy to GitHub Pages. Pull requests produce
validation artifacts without Pages or identity-token permissions. The workflow
uses the repository's GitHub token; no translation service or extra secret is
required. A failed run leaves the previous successful deployment available.

## Local reproduction

Run the host and CCS commands in [portability](portability.md). Add
`--output-junit junit.xml` to CTest and collect each configuration:

```sh
python3 tools/collect_results.py build/host --name clang-debug \
    --revision "$(git rev-parse HEAD)" --output build/reports/clang-debug
```

The six configuration names are `gcc-debug`, `gcc-release`, `clang-debug`,
`clang-release`, `clang-f32` and `clang-sanitize`. To reproduce the complete
documentation from CI evidence, download all artifacts from one successful run
of the checked-out revision, then use Doxygen 1.9.8, Graphviz, WeasyPrint, Beautiful Soup, Noto CJK fonts,
Poppler utilities and Python 3.9 or later:

```sh
gh run download RUN_ID --dir build/reports
python3 tools/build_docs.py --reports build/reports \
    --output build/site --revision "$(git rev-parse HEAD)"
```

Use fresh report and output directories for each run. Generation is validated with
Ubuntu 24.04's packaged Doxygen 1.9.8, including in a local Linux container. The build treats
documentation warnings as errors and verifies the public function inventory,
matching language inventories, and local page/resource/anchor links.

On macOS, the same documentation environment can run in Docker:

```sh
docker run --rm -v "$PWD:/project" \
    -e DOCUMENTATION_REVISION="$(git rev-parse HEAD)" ubuntu:24.04 sh -c \
    'apt-get update -qq && apt-get install --no-install-recommends -y doxygen python3 graphviz weasyprint \
       python3-bs4 fonts-noto-cjk poppler-utils &&
     cd /project && python3 tools/build_docs.py --reports build/reports \
       --output build/site --revision "$DOCUMENTATION_REVISION"'
```

## Translation and content policy

English comments in `include/pelib/` remain authoritative. `docs/doxygen/ko.json`
maps complete normalized description strings to Korean. Add or update a catalog
entry whenever public prose changes; missing, obsolete or untranslated entries
fail the build. `tests/test_delivery.py` verifies that translation leaves code
unchanged. Identifiers, units and formulas retain their source meaning.

The generator creates temporary header copies, omits author/date display and
lets each adjacent declaration identify its function instead of the short `@fn`
marker. Trailing member comments become block comments in these copies so that
multiline macro documentation cannot absorb preprocessor directives. The original
headers remain unchanged. `OUTPUT_LANGUAGE` translates
Doxygen's interface; the catalog translates the API prose separately.

Inputs are public headers, language-specific introductions and diagram guides, and
generated verification results. Source browsing, private/static implementation extraction,
TODO/test-history lists and LaTeX/XML output are disabled. Header include graphs and
structure collaboration graphs are generated directly on their API reference pages. Search,
file/type navigation and complete public contracts remain available.

References: [Doxygen configuration](https://www.doxygen.nl/manual/config.html),
[GitHub Pages deployment](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site).

## Control blocks, relationships and PDF

`docs/doxygen/diagrams/*.dot` describes discrete signal-flow blocks. Graphviz renders
SVG so diagrams remain scalable in HTML and PDF. `tools/render_diagrams.py` derives
module include dependencies and embedded state ownership directly from current C
headers/sources. Filled diamonds denote ownership by value; the library has no
inheritance. F32 diagrams also represent F64; tests check that their state ownership
matches. Header/type references connect diagrams to the public API contracts.

`tools/build_pdf.py` reuses the rendered Doxygen content. It includes the introduction,
control blocks, relationships, verification tables, public files and structures.
Navigation chrome and repeated declaration tables are omitted. Native Doxygen SVG
objects and relationship frames are retained as embedded PDF images. PDF bookmarks and
internal links connect the remaining content; Noto CJK fonts provide Korean text.
PDF generation checks the revision, every public function and translated chapter
text using `pdftotext`. `manifest.json` records PDF filenames/page counts and the
diagram inventory. CI publishes PDFs as direct downloads and inside the offline ZIP.

After changing a figure, inspect the rendered HTML and PDF at page size, especially
feedback direction, sample delays, labels and page breaks. Mathematical structure
is maintained against the implementation; source-derived relationships are rebuilt
automatically. This documentation does not introduce new numerical algorithms.

Rendering reference: [WeasyPrint PDF and SVG support](https://doc.courtbouillon.org/weasyprint/stable/api_reference.html).

## Diagrams inside API references

Execution functions carry `@image html` commands in their public Doxygen comments.
`IMAGE_PATH` points to the generated SVGs, so each block appears in that function's
full documentation in both languages. The caption identifies the function. The
separate guide pages provide an overview; they are not required to see API diagrams.

Doxygen's `COLLABORATION_GRAPH` displays member-type relationships directly on
structure pages, including configurations and nested states. `INCLUDE_GRAPH` displays
header dependencies on file pages. Graph depth and size are bounded to keep diagrams
readable; following a type link opens its own relationships. These graphs describe
C composition and dependencies, with no inheritance in this library.

Delivery validates image placement within each function's documentation, expected
state relationship graphs, image assets and retention during PDF conversion. The
manifest records inline API diagram coverage independently of the overview inventory.
