"""Writes src/data/matches.json, the matches in the website's chart, from the benchmark results.

Run it again when devTools/bench/benchmarks/simulation.csv changes:
    python website/scripts/match_errors.py
"""

import csv
import json
from pathlib import Path

WEBSITE = Path(__file__).resolve().parent.parent
RESULTS = WEBSITE.parent / "devTools/bench/benchmarks/simulation.csv"
ROUND = "cde8896f (2026-12-31)"
SYSTEMS = {
    "Gyro + tags + VIO, default settings": "vio",
    "Tag odometry: PhotonVision + wheels, gyro yaw where tags measure it poorly": "wheels",
}


def name(scenario: str) -> str:
    words = scenario.split("_")
    year = next(w for w in words if w.isdigit())
    period = {"auto": " autonomous", "teleop": " teleop"}.get(words[0], "")
    return year + period


runs: dict = {}
with RESULTS.open(encoding="utf-8") as f:
    for row in csv.DictReader(f):
        if row["round"] == ROUND and row["system"] in SYSTEMS:
            run = runs.setdefault((row["scenario"], row["sim"]), {})
            run[SYSTEMS[row["system"]]] = round(float(row["field_rmse_m"]) * 100, 1)

matches = [
    {"name": name(scenario), "hard": "_hard_" in scenario, **run}
    for (scenario, _), run in runs.items()
    if len(run) == len(SYSTEMS)
]
matches.sort(key=lambda m: -m["wheels"])
lines = ",\n".join("  " + json.dumps(m).replace("{", "{ ").replace("}", " }") for m in matches)
out = WEBSITE / "src/data/matches.json"
out.write_text(f"[\n{lines}\n]\n", encoding="utf-8", newline="\n")
print(len(matches), "matches")
