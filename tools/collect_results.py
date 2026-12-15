"""Preserve the CTest inventory, JUnit evidence and build identity together."""

import argparse
import json
import platform
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET


def read_tests(path, expected):
    cases = ET.parse(path).getroot().findall(".//testcase")
    names = [case.get("name") for case in cases]
    if not names or len(names) != len(set(names)) or set(names) != set(expected):
        raise ValueError(f"Missing, unexpected or duplicate test cases: {path}")
    for case in cases:
        if (case.find("failure") is not None or case.find("error") is not None
                or case.find("skipped") is not None or case.get("status") not in (None, "run")):
            raise ValueError(f"Unsuccessful test: {case.get('name')}")
    return [{"name": case.get("name"), "seconds": float(case.get("time", "0"))}
            for case in cases]


def parse_cache(text):
    return {line.split("=", 1)[0].split(":", 1)[0]: line.split("=", 1)[1]
            for line in text.splitlines()
            if line and not line.startswith(("#", "//")) and "=" in line}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("--name", required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    inventory = json.loads(subprocess.check_output(
        ["ctest", "--test-dir", str(args.build), "--show-only=json-v1"], text=True))
    expected = [test["name"] for test in inventory["tests"]]
    tests = read_tests(args.build / "junit.xml", expected)
    cache = parse_cache((args.build / "CMakeCache.txt").read_text())
    compiler = cache["CMAKE_C_COMPILER"]
    compiler_version = subprocess.check_output([compiler, "--version"], text=True).splitlines()[0]
    report = {"name": args.name, "revision": args.revision, "compiler": compiler_version,
              "platform": f"{platform.system()} {platform.machine()}",
              "flags": cache.get("CMAKE_C_FLAGS", ""),
              "build_type": cache["CMAKE_BUILD_TYPE"],
              "f64": cache["PELIB_ENABLE_F64"], "tests": tests,
              "expected_tests": expected, "status": "passed"}
    args.output.mkdir(parents=True, exist_ok=True)
    shutil.copy2(args.build / "junit.xml", args.output / "junit.xml")
    (args.output / "host.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"{args.name}: {len(tests)} tests passed")


if __name__ == "__main__":
    main()
