"""Render control blocks and source-derived C composition diagrams as SVG."""

from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
STYLE = '''
 graph [rankdir=LR, bgcolor="white", pad=0.2, nodesep=0.3, ranksep=0.45];
 node [shape=box, style="rounded,filled", fillcolor="#eef5fb", color="#365b75",
       fontname="DejaVu Sans", fontsize=12, margin="0.14,0.10"];
 edge [color="#365b75", fontname="DejaVu Sans", fontsize=10, arrowsize=0.7];
'''


def owned_states(source):
    """Read embedded state/value members; pointers and configuration are not ownership."""
    edges = []
    for body, owner in re.findall(r"typedef struct\s*\{([^}]+)\}\s*(f32\w+State);", source):
        for child, member in re.findall(r"^\s*(f32\w+)\s+(st\w+)\s*;", body, re.M):
            if child.endswith("State") or child == "f32Angle":
                edges.append((owner, child, member))
    return edges


def module_dependencies(root=ROOT):
    edges = set()
    for header in (root / "include/pelib").glob("*.h"):
        source = root / "source" / (header.stem + ".c")
        text = header.read_text() + (source.read_text() if source.exists() else "")
        for dependency in re.findall(r'#include "(?:pelib/)?(pelib_\w+)\.h"', text):
            if dependency not in (header.stem, "pelib_status"):
                edges.add((header.stem, dependency))
    return sorted(edges)


def render_diagrams(output, root=ROOT):
    output.mkdir(parents=True, exist_ok=True)
    diagrams = {path.stem: path.read_text(encoding="utf-8")
                for path in (root / "docs/doxygen/diagrams").glob("*.dot")}
    modules = sorted(path.stem for path in (root / "source").glob("*.c"))
    diagrams["modules"] = ('digraph modules {\n' + '\n'.join(f'"{name}";' for name in modules)
                           + '\n' + '\n'.join(f'"{a}" -> "{b}" [style=dashed];'
                                                for a, b in module_dependencies(root)) + '\n}')
    for family in ("sensor", "filter", "pid", "pll"):
        edges = owned_states((root / f"include/pelib/pelib_{family}.h").read_text())
        if not edges:
            raise ValueError(f"No owned state found in {family}")
        diagrams["owns_" + family] = ('digraph ownership {\n' + '\n'.join(
            f'"{owner}" -> "{child}" [dir=both, arrowtail=diamond, arrowhead=none, label="{member}"];'
            for owner, child, member in edges) + '\n}')
    for name, source in sorted(diagrams.items()):
        styled = source.replace("{", "{" + STYLE, 1)
        path = output / (name + ".svg")
        subprocess.run(["dot", "-Tsvg", "-o", str(path)], input=styled, text=True, check=True)
        svg = ET.parse(path).getroot()
        if float(svg.get("width").removesuffix("pt")) > 750:
            subprocess.run(["dot", "-Tsvg", "-o", str(path)],
                           input=styled.replace("rankdir=LR", "rankdir=TB"), text=True, check=True)
        if ET.parse(path).getroot().tag != "{http://www.w3.org/2000/svg}svg":
            raise ValueError(f"Invalid SVG: {path}")
    return sorted(diagrams)


def inline_images(root=ROOT):
    images = {}
    for header in (root / "include/pelib").glob("*.h"):
        for comment in re.findall(r"/\*!.*?\*/", header.read_text(), re.S):
            function = re.search(r"@fn\s+(\w+)", comment)
            image = re.search(r"@image html (\w+\.svg)", comment)
            if function and image:
                images[function[1]] = image[1]
    return images


def validate_inline_diagrams(site, tagfile, root=ROOT):
    """Require images inside the corresponding API contracts, not just elsewhere on the page."""
    from bs4 import BeautifulSoup

    compounds = ET.parse(tagfile).getroot().findall("compound")
    functions = {member.findtext("name"): member
                 for compound in compounds for member in compound.findall("member[@kind='function']")}
    expected = inline_images(root)
    pages = {}

    def page(filename):
        if filename not in pages:
            pages[filename] = BeautifulSoup((site / filename).read_text(), "html.parser")
        return pages[filename]

    for name, image in expected.items():
        member = functions[name]
        anchor = page(member.findtext("anchorfile")).find(id=member.findtext("anchor"))
        contract = anchor.find_next("div", class_="memitem").select_one(".memdoc") if anchor else None
        if contract is None or not contract.select(f'img[src="{image}"], object[data="{image}"]'):
            raise ValueError(f"Missing inline control block in {name}")
        if not (site / image).is_file():
            raise ValueError(f"Missing inline image asset: {image}")
    owned = {owner for header in (root / "include/pelib").glob("*.h")
             for owner, _, _ in owned_states(header.read_text())}
    owned |= {name.replace("f32", "f64", 1) for name in owned}
    filenames = {item.findtext("name"): item.findtext("filename") for item in compounds}
    for name in owned:
        if not page(filenames[name]).select('.dyncontent iframe[src$="__coll__graph.svg"]'):
            raise ValueError(f"Missing Doxygen collaboration graph: {name}")
    include_graphs = sum(bool(page(item.findtext("filename")).select(
        '.dyncontent iframe[src$="__incl.svg"]')) for item in compounds if item.get("kind") == "file")
    if not expected or not owned or not include_graphs:
        raise ValueError("Inline API diagrams are incomplete")
    return {"functions": len(expected), "state_relationships": len(owned), "header_dependencies": include_graphs}
