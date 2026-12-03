"""Generate a requirement-to-test Markdown matrix from pytest JUnit XML."""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path
from typing import Any

import yaml


ROOT = Path(__file__).resolve().parents[1]
REQUIREMENTS_FILE = ROOT / "requirements" / "requirements.yaml"


def load_requirements(path: Path) -> list[dict[str, Any]]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, list):
        raise ValueError(f"{path} must contain a YAML list of requirements")

    requirements: list[dict[str, Any]] = []
    seen_ids: set[str] = set()
    for entry in data:
        if not isinstance(entry, dict):
            raise ValueError(f"{path} contains a requirement that is not a mapping")
        requirement_id = entry.get("id")
        if not isinstance(requirement_id, str) or not requirement_id:
            raise ValueError(f"{path} contains a requirement with no valid 'id'")
        if requirement_id in seen_ids:
            raise ValueError(f"{path} contains duplicate requirement ID {requirement_id}")
        seen_ids.add(requirement_id)
        requirements.append(entry)
    return requirements


def parse_junit(path: Path) -> dict[str, list[tuple[str, str]]]:
    root = ET.parse(path).getroot()
    tests_by_requirement: dict[str, list[tuple[str, str]]] = defaultdict(list)

    for testcase in root.iter("testcase"):
        result = "PASS"
        if testcase.find("failure") is not None or testcase.find("error") is not None:
            result = "FAIL"
        elif testcase.find("skipped") is not None:
            result = "SKIP"

        classname = testcase.get("classname", "")
        name = testcase.get("name", "unnamed test")
        test_name = f"{classname}::{name}" if classname else name
        for prop in testcase.findall("./properties/property"):
            if prop.get("name") == "requirement_id" and prop.get("value"):
                tests_by_requirement[prop.attrib["value"]].append((test_name, result))
    return tests_by_requirement


def summarize(results: list[tuple[str, str]]) -> str:
    states = {result for _, result in results}
    if states == {"PASS"}:
        return "PASS"
    if states == {"SKIP"}:
        return "SKIP"
    if states == {"FAIL"}:
        return "FAIL"
    return "MIXED"


def markdown_cell(value: str) -> str:
    return value.replace("|", r"\|").replace("\n", " ")


def render_matrix(
    requirements: list[dict[str, Any]],
    tests_by_requirement: dict[str, list[tuple[str, str]]],
    commit: str,
) -> str:
    lines = [
        "# Requirements traceability matrix",
        "",
        f"Commit: `{commit}`",
        "",
        "> JUnit status reports test execution only. Placeholder tests do not prove "
        "that a requirement is satisfied.",
        "",
        "| Requirement | Test(s) | JUnit result | Commit |",
        "|---|---|---|---|",
    ]

    for requirement in requirements:
        requirement_id = requirement["id"]
        results = tests_by_requirement.get(requirement_id, [])
        if not results:
            test_names = "-"
            result = "NO TEST"
        else:
            test_names = "<br>".join(
                f"`{markdown_cell(name)}` ({state})" for name, state in results
            )
            result = summarize(results)

        title = markdown_cell(str(requirement.get("title", "")))
        lines.append(
            f"| `{requirement_id}` - {title} | {test_names} | {result} | `{commit}` |"
        )
    return "\n".join(lines) + "\n"


def current_commit() -> str:
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    dirty = subprocess.run(
        ["git", "status", "--porcelain"],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return f"{commit} (working tree dirty)" if dirty else commit


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    report_source = parser.add_mutually_exclusive_group(required=True)
    report_source.add_argument(
        "--junitxml",
        type=Path,
        help="read an existing pytest JUnit XML report",
    )
    report_source.add_argument(
        "--run-tests",
        action="store_true",
        help="run pytest, use a temporary JUnit report, and print the matrix",
    )
    parser.add_argument(
        "--requirements",
        type=Path,
        default=REQUIREMENTS_FILE,
        help=f"YAML requirements file (default: {REQUIREMENTS_FILE})",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="write the Markdown matrix to this file instead of stdout",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    requirements = load_requirements(args.requirements)
    pytest_returncode = 0

    if args.run_tests:
        with tempfile.TemporaryDirectory(prefix="bldc-junit-") as temp_dir:
            report_path = Path(temp_dir) / "junit.xml"
            pytest_returncode = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "pytest",
                    f"--junitxml={report_path}",
                ],
                cwd=ROOT,
                check=False,
            ).returncode
            tests_by_requirement = parse_junit(report_path)
    else:
        tests_by_requirement = parse_junit(args.junitxml)

    matrix = render_matrix(requirements, tests_by_requirement, current_commit())
    if args.output is None:
        sys.stdout.write(matrix)
    else:
        args.output.write_text(matrix, encoding="utf-8")
        print(f"Wrote {args.output}")
    return pytest_returncode


if __name__ == "__main__":
    raise SystemExit(main())
