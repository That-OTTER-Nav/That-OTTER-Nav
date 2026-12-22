#!/usr/bin/env python3
"""Summarize JaCoCo XML coverage reports for every Java module as Markdown.

Usage (from the repo root, after `./gradlew test jacocoTestReport`):
    python devTools/testing/coverage_summary.py [--packages] > out.md

Upstream modules write their reports to two different places:
  - shared/common.gradle  -> <module>/build/customJacocoReportDir/test/jacocoTestReport.xml
  - shared/javacommon.gradle -> <module>/build/reports/jacoco/test/jacocoTestReport.xml
"""

import argparse
import glob
import os
import sys
import xml.etree.ElementTree as ET

REPORT_GLOBS = [
    "*/build/customJacocoReportDir/test/jacocoTestReport.xml",
    "*/build/reports/jacoco/test/jacocoTestReport.xml",
]
JAVA_MODULES = ["photon-core", "photon-lib", "photon-server", "photon-targeting"]
COUNTERS = ["LINE", "BRANCH", "METHOD", "CLASS"]


def counters(elem):
    out = {}
    for c in elem.findall("counter"):
        out[c.get("type")] = (int(c.get("covered")), int(c.get("missed")))
    return out


def pct(cov_missed):
    if not cov_missed:
        return "—"
    cov, missed = cov_missed
    total = cov + missed
    return "—" if total == 0 else f"{100.0 * cov / total:.1f}%"


def frac(cov_missed):
    if not cov_missed:
        return "—"
    cov, missed = cov_missed
    return f"{cov}/{cov + missed}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--packages", action="store_true", help="include a per-package table"
    )
    ap.add_argument("--root", default=".")
    args = ap.parse_args()

    reports = {}
    for pattern in REPORT_GLOBS:
        for path in glob.glob(os.path.join(args.root, pattern)):
            module = os.path.relpath(path, args.root).split(os.sep)[0]
            reports[module] = ET.parse(path).getroot()

    print("| Module | Lines | Line % | Branch % | Method % | Classes |")
    print("|---|---|---|---|---|---|")
    totals = {k: [0, 0] for k in COUNTERS}
    for module in JAVA_MODULES:
        root = reports.get(module)
        if root is None:
            print(f"| `{module}` | no report (no tests) | 0% | 0% | 0% | — |")
            continue
        c = counters(root)
        for k in COUNTERS:
            if k in c:
                totals[k][0] += c[k][0]
                totals[k][1] += c[k][1]
        print(
            f"| `{module}` | {frac(c.get('LINE'))} | {pct(c.get('LINE'))} | {pct(c.get('BRANCH'))} "
            f"| {pct(c.get('METHOD'))} | {frac(c.get('CLASS'))} |"
        )
    t = {k: tuple(v) for k, v in totals.items()}
    print(
        f"| **All measured** | {frac(t['LINE'])} | {pct(t['LINE'])} | {pct(t['BRANCH'])} "
        f"| {pct(t['METHOD'])} | {frac(t['CLASS'])} |"
    )

    if args.packages:
        for module in JAVA_MODULES:
            root = reports.get(module)
            if root is None:
                continue
            print(f"\n#### `{module}` by package\n")
            print("| Package | Lines | Line % | Branch % |")
            print("|---|---|---|---|")
            rows = []
            for p in root.findall("package"):
                c = counters(p)
                line = c.get("LINE", (0, 0))
                rows.append((p.get("name").replace("/", "."), line, c.get("BRANCH")))
            rows.sort(key=lambda r: (r[1][0] / max(1, sum(r[1])), -sum(r[1])))
            for name, line, branch in rows:
                print(f"| `{name}` | {frac(line)} | {pct(line)} | {pct(branch)} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
