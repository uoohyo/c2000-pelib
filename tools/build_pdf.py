"""Print the generated public Doxygen pages, preserving local links and SVG figures."""

import html
from pathlib import Path
import re
import subprocess
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

from check_ccs import public_functions

ROOT = Path(__file__).resolve().parents[1]


def build_pdf(site, tagfile, destination, language, revision):
    from bs4 import BeautifulSoup
    from weasyprint import HTML

    compounds = ET.parse(tagfile).getroot().findall("compound")
    chapters = ["index.html", "control_blocks.html", "code_relationships.html", "verification.html"]
    files = sorted({item.findtext("filename") for item in compounds if item.get("kind") == "file"})
    structs = sorted({item.findtext("filename") for item in compounds if item.get("kind") == "struct"})
    pages = chapters + files + structs
    if len(pages) != len(set(pages)):
        raise ValueError("Duplicate PDF chapters")
    bodies = []
    toc = []
    figure_count = 0
    for filename in pages:
        source = BeautifulSoup((site / filename).read_text(encoding="utf-8"), "html.parser")
        title = source.select_one(".header .title")
        body = source.select_one("div.contents")
        if title is None or body is None:
            raise ValueError(f"Missing printable Doxygen content: {filename}")
        prefix = Path(filename).stem
        # Doxygen repeats declarations and brief prose before the full member contracts.
        for redundant in body.select(".memberdecls, .permalink"):
            redundant.decompose()
        for anchor in body.select("a[name]"):
            anchor["id"] = anchor.get("id", anchor["name"])
            del anchor["name"]
        for element in body.select("[id]"):
            element["id"] = prefix + "--" + element["id"]
        for link in body.select("a[href]"):
            url = urlsplit(link["href"])
            if url.scheme or url.netloc:
                continue
            target = unquote(url.path) or filename
            if target in pages:
                link["href"] = "#" + Path(target).stem + ("--" + unquote(url.fragment) if url.fragment else "")
            elif target.startswith("../"):
                link["href"] = "https://uoohyo.github.io/c2000-pelib/" + target[3:]
            else:
                raise ValueError(f"Unmapped PDF link: {filename}: {link['href']}")
        figure_count += len(body.select('img[src], iframe[src$=".svg"], object[data$=".svg"]'))
        for frame in body.select('iframe[src$=".svg"], object[data$=".svg"]'):
            image = source.new_tag("img", src=frame.get("src", frame.get("data")))
            image["alt"] = "Doxygen relationship graph"
            frame.replace_with(image)
        for image in body.select("img[src]"):
            image["src"] = (site / image["src"]).resolve().as_uri()
        label = html.escape(title.get_text(" ", strip=True))
        kind = "chapter" if filename in chapters + files else "structure"
        toc.append(f'<li><a href="#{prefix}">{label}</a></li>')
        bodies.append(f'<section class="{kind}" id="{prefix}"><h1>{label}</h1>{body}</section>')
    title = "pelib — API 및 제어 블록" if language == "ko" else "pelib — API and control blocks"
    contents = "목차" if language == "ko" else "Contents"
    css = (ROOT / "docs/doxygen/print.css").read_text()
    document = (f'<!doctype html><html lang="{language}"><meta charset="utf-8">'
                f'<title>{title}</title><style>{css}</style><body>'
                f'<header><h1>{title}</h1><p>Commit: {revision}</p></header>'
                f'<nav><h1>{contents}</h1><ul>{"".join(toc)}</ul></nav>'
                + "".join(bodies) + '</body></html>')
    soup = BeautifulSoup(document, "html.parser")
    if soup.select('iframe, object') or len(soup.select('img[src]')) != figure_count:
        raise ValueError("PDF conversion dropped a Doxygen figure")
    identifiers = [node["id"] for node in soup.select("[id]")]
    if len(identifiers) != len(set(identifiers)):
        raise ValueError("Duplicate PDF anchors")
    for member in ET.parse(tagfile).getroot().findall(".//member[@kind='function']"):
        anchor = Path(member.findtext("anchorfile")).stem + "--" + member.findtext("anchor")
        if anchor not in identifiers:
            raise ValueError(f"PDF is missing the function contract anchor: {member.findtext('name')}")
    for link in soup.select('a[href^="#"]'):
        if link["href"][1:] not in identifiers:
            # Summary anchors disappear with repeated declaration tables; keep their page link.
            page = link["href"].split("--", 1)[0]
            if page[1:] not in identifiers:
                raise ValueError(f"Broken PDF link: {link['href']}")
            link["href"] = page
    # Keep print inputs outside the published site for reproducible rendering checks.
    print_input = tagfile.with_suffix(".print.html")
    print_input.write_text(str(soup), encoding="utf-8")
    HTML(filename=str(print_input)).write_pdf(str(destination))
    text = subprocess.check_output(["pdftotext", str(destination), "-"], text=True)
    compact = re.sub(r"\s+", "", text)
    missing = [name for name in public_functions() if name not in compact]
    if missing or revision not in compact:
        raise ValueError(f"PDF is missing revision or public functions: {missing}")
    required = ("제어블록도", "코드관계", "검증결과") if language == "ko" else (
        "Controlblocks", "Coderelationships", "Verificationresults")
    if any(label not in compact for label in required):
        raise ValueError("PDF is missing translated chapters or readable text")
    bounds = subprocess.check_output(["pdftotext", "-bbox", str(destination), "-"], text=True)
    ns = {"x": "http://www.w3.org/1999/xhtml"}
    for page in ET.fromstring(bounds).findall(".//x:page", ns):
        for word in page.findall(".//x:word", ns):
            if float(word.get("xMin")) < 0 or float(word.get("xMax")) > float(page.get("width")):
                raise ValueError(f"PDF text exceeds page width: {word.text}")
    info = subprocess.check_output(["pdfinfo", str(destination)], text=True)
    count = int(re.search(r"^Pages:\s+(\d+)", info, re.M)[1])
    return {"file": destination.name, "pages": count, "public_functions": len(public_functions()), "figures": figure_count}
