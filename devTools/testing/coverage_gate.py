#!/usr/bin/env python3
"""Coverage gate: fail if any Java module's line or branch coverage drops below the baseline.

Usage (from the repo root, after `./gradlew test jacocoTestReport`):
    python devTools/testing/coverage_gate.py            # check against the baseline
    python devTools/testing/coverage_gate.py --update   # rewrite the baseline from these reports

The baseline (devTools/testing/coverage_baseline.json) only ever moves up: run --update in the PR
that adds tests, and commit the new file. A drop of more than TOLERANCE percentage points fails.
The tolerance absorbs small run-to-run and platform differences (CI runs on Linux; a few branches
depend on the OS), not real regressions.

A module listed in the baseline that has no report fails too, so a module can't drop out of the
gate by losing its tests. A module with a report but no baseline entry only warns.
"""

import argparse
import json
import os
import sys
import xml.etree.ElementTree as ET

REPORT_PATHS = [
    "{module}/build/customJacocoReportDir/test/jacocoTestReport.xml",  # shared/common.gradle
    "{module}/build/reports/jacoco/test/jacocoTestReport.xml",  # shared/javacommon.gradle
]
JAVA_MODULES = ["photon-core", "photon-lib", "photon-server", "photon-targeting"]
METRICS = ["LINE", "BRANCH"]
TOLERANCE = 0.25  # percentage points
DEFAULT_BASELINE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "coverage_baseline.json"
)


def read_report(path):
    """Return {metric: percent} from a JaCoCo XML report's top-level counters."""
    root = ET.parse(path).getroot()
    out = {}
    for c in root.findall("counter"):
        kind = c.get("type")
        if kind in METRICS:
            covered, missed = int(c.get("covered")), int(c.get("missed"))
            total = covered + missed
            out[kind] = round(100.0 * covered / total, 2) if total else 0.0
    return out


def measure(root):
    measured = {}
    for module in JAVA_MODULES:
        for pattern in REPORT_PATHS:
            path = os.path.join(root, pattern.format(module=module))
            if os.path.exists(path):
                measured[module] = read_report(path)
                break
    return measured


def compare(baseline, measured, tolerance=TOLERANCE):
    """Return (failures, warnings, improvements) as lists of strings."""
    failures, warnings, improvements = [], [], []
    for module, base in sorted(baseline.items()):
        now = measured.get(module)
        if now is None:
            failures.append(f"{module}: no coverage report (baseline expects one)")
            continue
        for metric in METRICS:
            if metric not in base:
                continue
            b, n = base[metric], now.get(metric, 0.0)
            if n < b - tolerance:
                failures.append(
                    f"{module} {metric.lower()}: {n:.2f}% < baseline {b:.2f}%"
                )
            elif n > b + tolerance:
                improvements.append(
                    f"{module} {metric.lower()}: {n:.2f}% > baseline {b:.2f}%"
                )
    for module in sorted(set(measured) - set(baseline)):
        warnings.append(f"{module}: has a report but no baseline entry (run --update)")
    return failures, warnings, improvements


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=".")
    ap.add_argument("--baseline", default=DEFAULT_BASELINE)
    ap.add_argument(
        "--update", action="store_true", help="write the baseline from the reports"
    )
    ap.add_argument("--tolerance", type=float, default=TOLERANCE)
    ap.add_argument("--json-out", help="also write the measured coverage to this file")
    args = ap.parse_args(argv)

    measured = measure(args.root)
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump(measured, f, indent=2, sort_keys=True)
            f.write("\n")

    if args.update:
        if not measured:
            print("No JaCoCo reports found; run ./gradlew test jacocoTestReport first.")
            return 2
        with open(args.baseline, "w", encoding="utf-8", newline="\n") as f:
            json.dump(measured, f, indent=2, sort_keys=True)
            f.write("\n")
        print(f"Wrote {args.baseline}")
        return 0

    with open(args.baseline, encoding="utf-8") as f:
        baseline = json.load(f)
    failures, warnings, improvements = compare(baseline, measured, args.tolerance)

    print(f"{'Module':<18} {'Metric':<7} {'Baseline':>9} {'Now':>9}")
    for module in sorted(set(baseline) | set(measured)):
        for metric in METRICS:
            b = baseline.get(module, {}).get(metric)
            n = measured.get(module, {}).get(metric)
            bs = f"{b:.2f}%" if b is not None else "-"
            ns = f"{n:.2f}%" if n is not None else "-"
            print(f"{module:<18} {metric.lower():<7} {bs:>9} {ns:>9}")
    for w in warnings:
        print("WARNING: " + w)
    for i in improvements:
        print("Improved (consider --update): " + i)
    for fl in failures:
        print("FAIL: " + fl)
    if failures:
        print(
            f"Coverage gate failed ({len(failures)} regression(s), tolerance {args.tolerance} pp)."
        )
        return 1
    print("Coverage gate passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
