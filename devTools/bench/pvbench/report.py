"""Per-run JSON and an HTML summary of a results directory."""

from __future__ import annotations

import html
import json
from pathlib import Path

COLUMNS = [
    ("ATE field (m)", lambda m: _g(m, "ate", "field", "trans_m", "rmse")),
    ("ATE yaw-aligned (m)", lambda m: _g(m, "ate", "yaw_aligned", "trans_m", "rmse")),
    ("ATE SE3 (m)", lambda m: _g(m, "ate", "se3_aligned", "trans_m", "rmse")),
    ("Yaw err (deg)", lambda m: _g(m, "ate", "field", "yaw_deg", "rmse")),
    ("RPE 1 m (%)", lambda m: _g(m, "rpe", "1m", "trans_pct", "median")),
    ("RPE 1 s rot (deg)", lambda m: _g(m, "rpe", "1s", "rot_deg", "median")),
    ("Drift (%/m)", lambda m: _g(m, "drift", "pct_per_m")),
    ("Reacq median (s)", lambda m: _g(m, "reacquisition", "median_s")),
    ("Reacq unresolved", lambda m: _reacq(m)),
    ("Latency p95 (ms)", lambda m: _g(m, "latency", "p95_ms")),
    ("CPU cores", lambda m: _g(m, "cost", "cpu_cores")),
    ("Realtime x", lambda m: _g(m, "cost", "realtime_factor")),
]


def _g(m, *keys):
    for k in keys:
        if not isinstance(m, dict) or m.get(k) is None:
            return None
        m = m[k]
    return m


def _reacq(m):
    r = m.get("reacquisition")
    return None if not r else f"{r['unresolved']}/{r['events']}"


def _fmt(v):
    if v is None:
        return "–"
    if isinstance(v, float):
        return f"{v:.3g}" if abs(v) < 1000 else f"{v:.0f}"
    return str(v)


def collect(root: Path) -> list[dict]:
    out = []
    for p in sorted(Path(root).glob("**/metrics.json")):
        m = json.loads(p.read_text(encoding="utf-8"))
        m["_path"] = str(p.parent.relative_to(root))
        out.append(m)
    return out


def write_html(root: Path) -> Path:
    runs = collect(root)
    groups = {}
    for m in runs:
        groups.setdefault(m.get("mode", "?") + (f" | imu {m['imu']}" if m.get("imu") else ""), []).append(m)
    parts = [f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>pvbench: {html.escape(Path(root).name)}</title>",
             "<style>body{font-family:system-ui,sans-serif;margin:24px;color:#222}table{border-collapse:collapse;"
             "font-size:13px;margin-bottom:28px}th,td{border:1px solid #ddd;padding:4px 8px;text-align:right}"
             "th{background:#f4f4f4;position:sticky;top:0}td:first-child,th:first-child{text-align:left}"
             "caption{text-align:left;font-weight:600;font-size:15px;padding:6px 0}.err{color:#b00}</style></head><body>",
             f"<h1>pvbench results: {html.escape(Path(root).name)}</h1>",
             "<p>Field = no alignment (WPILib field frame). Yaw-aligned = rotation about z plus translation; "
             "SE3 = full rigid alignment. RPE over 1 m of travel and 1 s. Reacquisition: time from tags coming back "
             "into view until the field error is under 0.15 m and 3 deg. CPU cores = CPU seconds per second of data.</p>"]
    head = "".join(f"<th>{html.escape(c)}</th>" for c, _ in COLUMNS)
    for g, ms in sorted(groups.items()):
        rows = []
        for m in sorted(ms, key=lambda m: m.get("dataset", "")):
            if m.get("error"):
                rows.append(f"<tr><td>{html.escape(m.get('dataset', '?'))}</td>"
                            f"<td class='err' colspan='{len(COLUMNS)}' style='text-align:left'>{html.escape(m['error'])}</td></tr>")
                continue
            rows.append("<tr><td>" + html.escape(m.get("dataset", "?")) + "</td>"
                        + "".join(f"<td>{_fmt(f(m))}</td>" for _, f in COLUMNS) + "</tr>")
        parts.append(f"<table><caption>{html.escape(g)} ({len(ms)} runs)</caption><tr><th>Dataset</th>{head}</tr>"
                     + "".join(rows) + "</table>")
    parts.append("</body></html>")
    out = Path(root) / "index.html"
    out.write_text("\n".join(parts), encoding="utf-8")
    return out
