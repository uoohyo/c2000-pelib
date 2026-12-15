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
