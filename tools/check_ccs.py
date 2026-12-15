"""Build CCS libraries and resolve every public API against the C28x runtime."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def public_functions(root=ROOT, f64=True):
    names = []
    for header in sorted((root / "include/pelib").glob("*.h")):
        source = header.read_text(encoding="utf-8")
        declared = re.findall(r"^\w+[ *]+([a-z]\w*)\([^;]*\);", source, re.M)
        documented = re.findall(r"@fn\s+(\w+)", source)
        if set(declared) != set(documented):
            raise ValueError(f"Public declaration/documentation mismatch: {header.name}")
        names.extend(declared)
    if not names or len(names) != len(set(names)):
        raise ValueError("Empty or duplicate public function inventory")
    return sorted(name for name in names if f64 or "F64" not in name)


def build_variants():
    return [{"build_type": config, "f64": f64, "float_support": floating,
             "library": f"pelib-c28x-{floating}-f64-{'on' if f64 else 'off'}-{config.lower()}.lib"}
            for floating in ("softlib", "fpu32", "fpu64")
            for f64 in (True, False) for config in ("Debug", "Release")]


def configure_variant(path, variant):
    tree = ET.parse(ROOT / ".cproject")
    for tool in tree.findall(".//tool"):
        if tool.get("name") != "C2000 Compiler":
            continue
        for option in tool.findall("option"):
            if option.get("superClass", "").endswith(".FLOAT_SUPPORT"):
                option.set("value", option.get("superClass") + "." + variant["float_support"])
        prefix = "com.ti.ccstudio.buildDefinitions.C2000_25.11.compilerID.DEFINE"
        define = next((option for option in tool.findall("option")
                       if option.get("superClass") == prefix), None)
        if define is None:
            define = ET.SubElement(tool, "option", {
                "id": prefix + ".matrix." + tool.get("id").split(".")[-1],
                "superClass": prefix, "valueType": "definedSymbols"})
        for value in list(define):
            if value.get("value", "").split("=", 1)[0] == "PELIB_ENABLE_F64":
                define.remove(value)
        ET.SubElement(define, "listOptionValue", {
            "value": f"PELIB_ENABLE_F64={int(variant['f64'])}"})
    path.write_text('<?xml version="1.0" encoding="UTF-8" standalone="no"?>\n'
                    '<?fileVersion 4.0.0?>' + ET.tostring(tree.getroot(), encoding="unicode"),
                    encoding="utf-8")


def run(command, log, cwd):
    with log.open("w", encoding="utf-8") as stream:
        result = subprocess.run([str(arg) for arg in command], cwd=cwd,
                                stdout=stream, stderr=subprocess.STDOUT, check=False)
    if result.returncode:
        raise RuntimeError(f"Command failed ({result.returncode}): {log}\n"
                           + log.read_text(encoding="utf-8")[-12000:])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ccs-root", type=Path, required=True,
                        help="CCS directory containing tools/ and eclipse/ or ccs-server.app/")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    args = parser.parse_args()
    ccs = args.ccs_root.resolve()
    compiler = ccs / "tools/compiler/ti-cgt-c2000_25.11.1.LTS"
    cl = compiler / "bin/cl2000"
    cli = ccs / "eclipse/ccs-server-cli.sh"
    if not cli.is_file():
        cli = ccs / "ccs-server.app/Contents/MacOS/ccs-server-cli.sh"
    if not cli.is_file() or not cl.is_file():
        parser.error("CCS launcher and C28x 25.11.1.LTS compiler must be installed")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if any(path.name != "container.log" for path in output.iterdir()):
        parser.error("Use an empty output directory to avoid stale libraries or reports")
    variants = build_variants()
    all_names = set(public_functions())
    with tempfile.TemporaryDirectory(prefix="pelib-ccs-") as temporary:
        stage = Path(temporary) / "project"
        stage.mkdir()
        for name in (".project", ".cproject", ".ccsproject"):
            shutil.copy2(ROOT / name, stage / name)
        for name in ("source", "include"):
            shutil.copytree(ROOT / name, stage / name)
        for variant in variants:
            config = variant["build_type"]
            label = Path(variant["library"]).stem
            names = public_functions(f64=variant["f64"])
            configure_variant(stage / ".cproject", variant)
            run([cli, "-workspace", Path(temporary) / "workspace", "-application", "projectBuild",
                 "-ccs.locations", stage, "-ccs.autoImport", "-ccs.configuration", config,
                 "-ccs.buildType", "full", "-ccs.listProblems"],
                output / f"{label}-build.log", ROOT)
            library = output / variant["library"]
            shutil.copy2(stage / config / "c2000-pelib.lib", library)
            symbols = subprocess.check_output([str(compiler / "bin/nm2000"), "-g", str(library)],
                                              text=True)
            exported = set(re.findall(r"^[0-9a-fA-F]+\s+T\s+(\w+)$", symbols, re.M)) & all_names
            if exported != set(names):
                raise ValueError(f"Public symbols do not match the selected F64 setting: {label}")
            command_file = Path(temporary) / "link.cmd"
            command_file.write_text(
                "/* Synthetic address space for link verification only. */\n"
                "MEMORY { PAGE 0: CODE: origin=0x100000, length=0x100000\n"
                "         PAGE 1: DATA: origin=0x100, length=0xFF00 }\n"
                "SECTIONS { .text > CODE, PAGE=0\n .cinit > CODE, PAGE=0\n"
                " .const > CODE, PAGE=0\n .switch > CODE, PAGE=0\n"
                " .init_array > CODE, PAGE=0\n .bss > DATA, PAGE=1\n"
                " .data > DATA, PAGE=1\n .sysmem > DATA, PAGE=1\n"
                " .stack > DATA, PAGE=1 }\n"
                + "\n".join(f"--undef_sym={name}" for name in names) + "\n",
                encoding="utf-8")
            runtime = "ml" if variant["float_support"] == "softlib" else variant["float_support"]
            run([cl, "--abi=eabi", "--c11", f"--float_support={variant['float_support']}",
                 f"--define=PELIB_ENABLE_F64={int(variant['f64'])}", "--fp_mode=strict",
                 f"--include_path={ROOT / 'include'}", f"--include_path={compiler / 'include'}",
                 f"--obj_directory={temporary}", ROOT / "tests/test_headers.c",
                 "--run_linker", "--rom_model", "--reread_libs", "--warn_sections", "--stack_size=0x800",
                 f"--search_path={compiler / 'lib'}", f"--library=rts2800_{runtime}_eabi.lib",
                 library, command_file, f"--output_file={output / (label + '-link.out')}",
                 f"--map_file={output / (label + '-link.map')}"],
                output / f"{label}-link.log", ROOT)
            variant.update({"functions": names, "sha256": hashlib.sha256(library.read_bytes()).hexdigest(),
                            "runtime": f"rts2800_{runtime}_eabi.lib", "status": "passed"})
            print(f"{label}: built library and linked {len(names)} public functions", flush=True)
    report = {"revision": args.revision, "compiler": "TI C28x 25.11.1.LTS",
              "ccs": "21.1", "abi": "EABI", "fp_mode": "strict", "variants": variants,
              "functions": sorted(all_names),
              "execution": "build-and-link-only", "status": "passed"}
    (output / "ccs.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
