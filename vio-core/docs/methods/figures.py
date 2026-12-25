"""Figures for the methods PDF, as inline SVG: plots from data.json and explanatory drawings."""

import json
from pathlib import Path

DATA = json.loads((Path(__file__).parent / "data.json").read_text())
BLUE, ORANGE, AQUA, INK, MUTED, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e4e4e4"


def text(x, y, s, size=11, fill=MUTED, anchor="start", weight="400"):
    return f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" text-anchor="{anchor}" font-weight="{weight}">{s}</text>'


def line(x1, y1, x2, y2, color=INK, width=1.2, dash="", arrow=False):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a = ' marker-end="url(#arrow)"' if arrow else ""
    return f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{color}" stroke-width="{width}"{d}{a}/>'


def rect(x, y, w, h, fill, stroke="none", r=3):
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r}" fill="{fill}" stroke="{stroke}"/>'


def svg(w, h, body, label):
    marker = (
        '<defs><marker id="arrow" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" orient="auto">'
        f'<path d="M0 0L8 4L0 8z" fill="{INK}"/></marker></defs>'
    )
    return f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="{label}">{marker}{"".join(body)}</svg>'


def panel(x0, y0, w, h, xr, yr, xt, yt, title, xlabel, ylabel, series, fmt="{:g}"):
    """One set of axes. series: (points, color, label, (label x, label y) in data units, dash)."""

    def X(v):
        return x0 + (v - xr[0]) / (xr[1] - xr[0]) * w

    def Y(v):
        return y0 + h - (min(max(v, yr[0]), yr[1]) - yr[0]) / (yr[1] - yr[0]) * h

    out = [text(x0, y0 - 24, title, 12, INK, weight="600"), text(x0, y0 - 9, ylabel, 10.5)]
    for v in yt:
        out += [line(x0, Y(v), x0 + w, Y(v), GRID, 1), text(x0 - 6, Y(v) + 3.5, fmt.format(v), 10, anchor="end")]
    out += [text(X(v), y0 + h + 14, f"{v:g}", 10, anchor="middle") for v in xt]
    out += [text(x0 + w / 2, y0 + h + 29, xlabel, 10.5, anchor="middle")]
    for pts, color, label, at, dash in series:
        d = "M" + "L".join(f"{X(a):.1f} {Y(b):.1f}" for a, b in pts if xr[0] <= a <= xr[1])
        ds = f' stroke-dasharray="{dash}"' if dash else ""
        out.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="2" stroke-linejoin="round"{ds}/>')
        if label:
            lx, ly = X(at[0]), Y(at[1])
            out += [line(lx, ly - 4, lx + 14, ly - 4, color, 2, dash), text(lx + 18, ly, label, 10.5, INK)]
    return "".join(out)


def live_rule():
    b = [text(0, 14, "At this frame, the filter may use", 12, INK, weight="600")]
    y = 62
    b += [rect(20, y - 16, 330, 32, "#e3eefb"), rect(350, y - 16, 270, 32, "#f1f1f1")]
    b += [line(20, y, 625, y, INK, 1.2, arrow=True), text(628, y + 4, "time", 11)]
    b += [f'<circle cx="{20 + i * 11}" cy="{y}" r="2.4" fill="{BLUE if i <= 30 else "#bdbdbd"}"/>' for i in range(55)]
    b += [rect(x - 5, y - 13, 10, 26, ORANGE if x <= 350 else "#d0d0d0") for x in range(75, 620, 55)]
    b += [line(350, 26, 350, 98, INK, 1.4), text(350, 112, "now", 11, INK, "middle", "600")]
    b += [text(185, 112, "readings and images already received", 11, INK, "middle"), text(490, 112, "not here yet: never used", 11, MUTED, "middle")]
    b += [rect(20, 126, 10, 12, ORANGE), text(35, 136, "image", 10.5, INK), f'<circle cx="87" cy="132" r="3" fill="{BLUE}"/>', text(95, 136, "gyro + accelerometer reading", 10.5, INK)]
    b += [text(300, 136, "Also known: calibration and the tag map. Ground truth is used only to score.", 10.5)]
    return svg(660, 144, b, "Timeline: only readings already received may be used")


def covariance_bug():
    a = panel(44, 50, 260, 150, (0, 20), (0, 2.5), (0, 5, 10, 15, 20), (0, 1, 2), "Accelerometer bias estimate", "seconds", "m/s²",
              [(DATA["bug_ba_old"], ORANGE, "before the fix", (8, 1.9), ""), (DATA["bug_ba_new"], BLUE, "after", (8, 1.55), "")])
    b = panel(376, 50, 260, 150, (0, 20), (0, 6), (0, 5, 10, 15, 20), (0, 2, 4, 6), "Position error on the field", "seconds", "m",
              [(DATA["bug_err_old"], ORANGE, "before the fix", (2, 5.2), ""), (DATA["bug_err_new"], BLUE, "after", (2, 4.4), "")])
    return svg(660, 236, [a, b], "Accelerometer bias and position error before and after the covariance fix")


def tag_placement():
    b = [text(0, 14, "Corner noise: averages out", 12, INK, weight="600"), text(350, 14, "A turned tag: moves every corner together", 12, INK, weight="600")]
    for x0, turned in ((0, False), (350, True)):
        b += [f'<path d="M{x0 + 30} 92l-14 -9v18z" fill="{BLUE}"/>', text(x0 + 10, 118, "camera", 10.5, INK)]
        b += [line(x0 + 34, 92, x0 + 248, 52, "#a9c9f1", 1), line(x0 + 34, 92, x0 + 248, 132, "#a9c9f1", 1)]
        b += [line(x0 + 250, 50, x0 + 250, 134, INK, 4)]
        if turned:
            b += [line(x0 + 240, 51, x0 + 260, 133, ORANGE, 3)]
            b += [f'<path d="M{x0 + 32} 62l-14 -9v18z" fill="none" stroke="{ORANGE}" stroke-width="1.5"/>', line(x0 + 50, 90, x0 + 50, 64, ORANGE, 1.4)]
            b += [text(x0 + 58, 48, "pose shifts by about", 10.5, INK), text(x0 + 58, 61, "angle × distance", 10.5, INK)]
            b += [text(x0 + 228, 44, "real tag", 10.5, INK, "end"), text(x0 + 262, 48, "on map", 10.5, INK)]
        else:
            b += [f'<circle cx="{x0 + 250 + dx}" cy="{y}" r="3.5" fill="{ORANGE}"/>' for y, dx in ((50, 6), (78, -6), (106, 5), (134, -5))]
            b += [text(x0 + 64, 160, "more corners and more frames: less error", 10.5)]
    b += [text(414, 160, "more frames of the same tag: same error", 10.5)]
    return svg(660, 168, b, "Corner noise against a misplaced tag")


def tag_effect():
    out = []
    for x0, k, title, unit, top, f in ((44, 1, "Known-tag frames thrown away", "% of frames", 40, lambda v: v * 100),):
        w, h, y0 = 560, 130, 46
        out += [text(x0, y0 - 26, title, 12, INK, weight="600"), text(x0, y0 - 11, unit, 10.5)]
        for v in (0, 10, 20, 30, 40):
            y = y0 + h - v / top * h
            out += [line(x0, y, x0 + w, y, GRID, 1), text(x0 - 6, y + 3.5, str(v), 10, anchor="end")]
        for i, s in enumerate(("as", "af", "bs", "bf")):
            cx = x0 + 70 + i * 140
            for j, (arm, c) in enumerate((("vio-placed", ORANGE), ("vio", BLUE))):
                v = f(DATA["nees"][f"{s}.{arm}"][k])
                bh = v / top * h
                x = cx - 31 + j * 33
                out += [rect(x, y0 + h - bh, 30, bh, c, r=2), text(x + 15, y0 + h - bh - 5, f"{v:.0f}", 10.5, INK, "middle")]
            out.append(text(cx, y0 + h + 16, s, 11, INK, "middle"))
        out += [rect(300, 12, 10, 10, ORANGE), text(315, 21, "tags assumed perfect", 10.5, INK), rect(440, 12, 10, 10, BLUE), text(455, 21, "tags may be 1 cm, 1° off", 10.5, INK)]
    return svg(640, 200, out, "Share of tag frames rejected, before and after")


def offset_idea():
    import math

    b = []
    for x0, shift, title in ((20, 26, "Images stamped late: the two curves disagree"), (350, 0, "Offset corrected: they line up")):
        b += [text(x0, 14, title, 12, INK, weight="600"), line(x0, 100, x0 + 285, 100, GRID, 1)]

        def f(u):
            return 100 - 40 * math.exp(-(((u - 90) / 28) ** 2)) + 34 * math.exp(-(((u - 180) / 30) ** 2))

        gyro = "M" + "L".join(f"{x0 + u} {f(u):.1f}" for u in range(0, 286, 3))
        b.append(f'<path d="{gyro}" fill="none" stroke="{BLUE}" stroke-width="2"/>')
        b += [f'<circle cx="{x0 + u + shift}" cy="{f(u):.1f}" r="4" fill="{ORANGE}" stroke="#fff"/>' for u in range(6, 256, 16)]
        if shift:
            b += [line(x0 + 68, 82, x0 + 68, 125, MUTED, 1, "3 3"), line(x0 + 94, 82, x0 + 94, 125, MUTED, 1, "3 3"), text(x0 + 81, 139, "offset", 10.5, INK, "middle")]
            b += [text(x0 + 205, 60, "no turning, no gap:", 10.5, INK), text(x0 + 205, 74, "nothing to learn here", 10.5, INK)]
    b += [line(180, 160, 198, 160, BLUE, 2), text(203, 164, "turn rate from the gyro", 10.5, INK), f'<circle cx="350" cy="160" r="4" fill="{ORANGE}"/>', text(359, 164, "turn rate from the camera", 10.5, INK)]
    return svg(660, 172, b, "Turn rate seen by camera and gyro, with and without a time offset")


def offset_curve():
    return svg(660, 236, [panel(50, 50, 560, 150, (-60, 60), (0, 8), (-60, -40, -20, 0, 20, 40, 60), (0, 2, 4, 6, 8), "Camera against gyro, for every assumed offset",
                                "assumed offset (ms)", "median disagreement (deg/s)",
                                [(DATA["curve_as"], BLUE, "as (hand-held walk)", (-14, 7.4), ""), (DATA["curve_V1_03"], ORANGE, "V1_03 (drone)", (-14, 6.5), "")])], "Disagreement against assumed offset, lowest at zero")


def offset_converges():
    cols = {-30: BLUE, 0: AQUA, 40: ORANGE}
    names = {-30: "stamped 30 ms early", 0: "on time", 40: "stamped 40 ms late"}

    def ser(s, arm):
        return [(DATA[f"td_{s}_{arm}_{m}"], c, "", None, "") for m, c in cols.items()] + [([[0, -m], [60, -m]], "#9a9a9a", "", None, "2 4") for m in cols]

    args = ((0, 60), (-45, 35), (0, 20, 40, 60), (-40, 0, 30))
    b = [panel(40, 74, 170, 140, *args, "as, moving from the start", "seconds", "estimate (ms)", ser("as", "relearn")),
         panel(262, 74, 170, 140, *args, "V1_01, first version", "seconds", "estimate (ms)", ser("V1_01_easy", "old")),
         panel(484, 74, 170, 140, *args, "V1_01, final version", "seconds", "estimate (ms)", ser("V1_01_easy", "relearn"))]
    x = 40
    for m, c in cols.items():
        b += [line(x, 14, x + 16, 14, c, 2), text(x + 21, 18, names[m], 10.5, INK)]
        x += 150
    b += [line(x, 14, x + 16, 14, "#9a9a9a", 2, "2 4"), text(x + 21, 18, "right answer", 10.5, INK)]
    return svg(664, 250, b, "Offset estimate over time for three injected offsets")


def offset_certainty():
    return svg(660, 216, [panel(50, 50, 560, 130, (0, 5.4), (0, 22), (0, 1, 2, 3, 4, 5), (0, 5, 10, 15, 20), "How sure the filter was, while V1_01's drone stood on the floor",
                                "seconds", "uncertainty of the offset (ms)",
                                [(DATA["sig_old"], ORANGE, "first version", (3.6, 17), ""), (DATA["sig_relearn"], BLUE, "final version", (3.6, 14), "")])], "Offset uncertainty while standing still")
