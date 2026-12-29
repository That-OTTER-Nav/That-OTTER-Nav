"""Builds ../vio-methods.pdf: python vio-core/docs/methods/build.py [--chrome PATH]

Needs only Python and Chrome or Edge. The plots come from data.json and the result tables from
results.json, both extracted from vioReplay's output, so the recordings aren't needed.
"""

import argparse
import json
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import figures as F

HERE = Path(__file__).parent
R = json.loads((HERE / "results.json").read_text())
PENN = ("as", "af", "bs", "bf")
BROWSERS = (
    "C:/Program Files/Google/Chrome/Application/chrome.exe",
    "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
    "google-chrome",
    "chromium",
)

CSS = """
@page { size: Letter; margin: 15mm 17mm 13mm; }
body { font: 10.3pt/1.45 "Segoe UI", Arial, sans-serif; color: #191919; margin: 0; }
h1 { font-size: 22pt; line-height: 1.15; margin: 0 0 4pt; }
h2 { font-size: 14.5pt; margin: 20pt 0 5pt; break-after: avoid; }
h3 { font-size: 11pt; margin: 12pt 0 3pt; break-after: avoid; }
p { margin: 0 0 7pt; orphans: 3; widows: 3; }
ul, ol { margin: 0 0 7pt; padding-left: 16pt; } li { margin-bottom: 3pt; }
.sub { color: #666; margin-bottom: 12pt; }
figure { margin: 9pt 0 11pt; break-inside: avoid; } figure svg { width: 100%; height: auto; font-family: inherit; }
figcaption, .note { font-size: 9pt; color: #555; }
table { border-collapse: collapse; width: 100%; margin: 6pt 0 10pt; font-size: 9pt; line-height: 1.35; }
thead { display: table-header-group; } tr, .keep { break-inside: avoid; }
th { text-align: left; border-bottom: 1.2pt solid #191919; padding: 3pt 7pt 3pt 0; vertical-align: bottom; }
td { border-bottom: .5pt solid #ddd; padding: 3.5pt 7pt 3.5pt 0; vertical-align: top; }
.n { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
.eq { margin: 4pt 0 9pt 14pt; font-family: Cambria, Georgia, serif; font-size: 11.5pt; }
"""


def table(head, rows, numeric=()):
    def cells(tag, row):
        return "".join("<" + tag + (" class=n" if i in numeric else "") + f">{c}</{tag}>" for i, c in enumerate(row))

    body = "".join("<tr>" + cells("td", r) + "</tr>" for r in rows)
    keep = " class=keep" if len(rows) < 13 and sum(map(len, map(str, rows))) < 1100 else ""
    return f"<table{keep}><thead><tr>" + cells("th", head) + "</tr></thead><tbody>" + body + "</tbody></table>"


def signed(v):
    return "0.0" if abs(v) < 0.05 else f"{v:+.1f}".replace("-", "−")


def fig(svg, caption):
    return f"<figure>{svg}<figcaption>{caption}</figcaption></figure>"


def mean(v):
    v = list(v)
    return sum(v) / len(v)


def html():
    field, ate = R["field"], R["ate"]
    old, fixed, final = field["before"], field["placed"], field["final"]
    seqs = list(final)
    geo = {k: math.exp(mean(math.log(field[k][s][0]) for s in seqs)) for k in field}
    offs, lag = R["offset"], R["lag"]
    worst = max(abs(v) for s in offs["final"].values() for v in s)
    cases = sum(len(s) for s in offs["final"].values())
    bad = sum(any(abs(v) > 3 for v in s) for s in offs["first"].values())
    names = {"euroc_MH_04": "MH_04*", "euroc_V1_01": "V1_01*", "euroc_V1_03": "V1_03*"}

    def cell(k, s):
        return f"{field[k][s][0]:.2f} ({field[k][s][1]:.2f})"

    b = []
    b.append(f"""
<h1>How the VIO filter was improved, and why</h1>
<p class="sub">photonvision-vio, vio-core. Measured {R["date"]} on recorded data; nothing here has run on a robot or an Orange Pi yet.</p>
<p>This document lists every rule and setting added to make visual-inertial odometry (VIO) more accurate, what evidence led to it, and
what was tried and dropped. "VO" is motion measured by the stereo cameras alone; VIO combines it with the gyro and accelerometer in
a Kalman filter.</p>
<h3>The short version</h3>
<ul>
<li><b>Only information a robot would have.</b> Earlier tests started at the true pose, which hid two faults. Tests now start knowing nothing (section 1).</li>
<li><b>A mathematical error was the biggest problem.</b> With it and the smaller faults fixed, <i>bs</i> went from {old["bs"][0]:.1f} m of error to {fixed["bs"][0]:.2f} m (sections 2 and 3).</li>
<li><b>Tags are trusted less than their corners suggest</b>, because a real tag is never exactly where the map says (section 4).</li>
<li><b>The camera's time offset is learned from motion</b>, from the disagreement between camera and gyro. It is treated as a constant (section 6).</li>
<li><b>Images must be stamped when they are taken.</b> No offset, constant or adapting, can repair random delivery lag (section 7).</li>
</ul>""")
    b.append("<h3>Position error on the field with AprilTags, in metres: typical (worst)</h3>")
    b.append(table(["Recording", "Before", "Filter fixed, tags assumed perfect", "Final"],
                   [[names.get(s, s), cell("before", s), cell("placed", s), cell("final", s)] for s in seqs]
                   + [["<b>Average (geometric)</b>", f"{geo['before']:.3f}", f"{geo['placed']:.3f}", f"<b>{geo['final']:.3f}</b>"]], (1, 2, 3)))
    b.append(f"""<p class="note">Typical is the RMS error. All start without ground truth and are scored from the first tag. The first four are PennCOSYVIO:
hand-held walks of about 150 m past real tags, with ground truth good to about 10 cm. * EuRoC drone flights with tags drawn into the images at
exactly known places, so allowing for misplaced tags can only cost accuracy there. One run each; differences of about 0.02 m mean nothing. The last two
columns include a later fix: recognising a familiar view can no longer place the robot on the field before a tag has. That fault never occurred in these runs.</p>""")

    b.append("<h2>1. The rule: only what a robot would have</h2>")
    b.append(fig(F.live_rule(), "Figure 1. What the filter may use at each frame."))
    b.append("""
<p>Ground truth never fed the running filter, but an audit found that the tests were still easier than real life:</p>""")
    b.append(table(["What was found", "Why it matters", "Now"], [
        ["Runs with tags started at the true position, heading and speed", "A robot doesn't know them until it sees a tag", "Starts unplaced; the first tag places it"],
        ["Levelling averaged the accelerometer over 0.2 s <i>after</i> the start too", "That is reading the future", "Only the 0.2 s before the first frame"],
        ["Every frame was processed, however slow the computer", "A live camera drops frames", "<code>--compute-ms</code> skips frames as a slow computer would"],
        ["Error was averaged from before the first tag", "It mixed waiting time into accuracy", "Scored from the first fix; the wait is reported"],
    ]))
    b.append("""<p><b>How it is enforced.</b> An automatic test replays a recording, then replays it with the ground truth deleted and the second half cut off.
Every pose in the first half must be identical to the last bit. If anything peeked ahead, it would fail.</p>""")

    b.append("<h2>2. The error that mattered most: turning the uncertainty</h2>")
    b.append(f"""
<p><b>Symptom.</b> With the true start removed, <i>bs</i> failed ({old["bs"][0]:.1f} m). In <i>bf</i>, the frame-by-frame log showed one camera motion
raise the accelerometer bias from 0.2 to over 2 m/s² in a single step, with a <i>negative</i> error statistic. That statistic is a squared
distance and can't be negative.</p>
<p><b>Cause.</b> A Kalman filter keeps a matrix saying how uncertain each quantity is and how their errors are linked. The first tag tells the
robot its heading, so the filter turns its velocity to match. The code turned the velocity's own uncertainty but not its links to tilt and bias:</p>
<p class="eq">wrong: P<sub>vv</sub> ← A P<sub>vv</sub> A<sup>T</sup> &nbsp;&nbsp;&nbsp;&nbsp; right: also P<sub>vx</sub> ← A P<sub>vx</sub> for every other quantity x</p>
<p>The result was no longer a valid uncertainty, and later updates pushed the biases by nonsense amounts. A start at the true heading needs
no turn, which is why the old tests never showed it.</p>""")
    b.append(fig(F.covariance_bug(), "Figure 2. The first 20 s of <i>bf</i>, in the build before the fix and the final one. The final build also has the smaller changes below; a separate test isolates this fix."))
    b.append("""<p><b>Check.</b> A test starts the filter at four headings and requires the matrix to stay valid. It fails with the old line put back.</p>""")

    b.append("<h2>3. Smaller corrections to the motion model</h2>")
    b.append(table(["Change", "What led to it"], [
        ["Use the average of two neighbouring gyro and accelerometer readings, not the later one", "The estimated time offset sat 2 ms from zero on synchronised recordings. Holding the later reading puts the motion half a sample (2.5 ms) ahead. Averaging moved the estimate to within 0.3 ms of zero on the hand-held recordings and about 1 ms on the drone ones."],
        ["Starting speed is unknown (±2 m/s) until the camera measures it", "The filter assumed it was standing still whenever the accelerometer was calm. An accelerometer can't feel steady motion: <i>af</i> starts at 0.39 m/s and was taken as still. A robot restarting VIO in a match would hit this."],
        ["Tilt is trusted less when the accelerometer is not calm", "Beyond 0.3 m/s² of shaking or acceleration, the average reading is not gravity alone. The tilt uncertainty grows with the excess."],
    ]))

    b.append("<h2>4. How much to trust a tag</h2>")
    n = F.DATA["nees"]
    b.append(f"""
<p><b>Symptom.</b> The filter threw away {100 * min(n[s + ".vio-placed"][1] for s in PENN):.0f} to {100 * max(n[s + ".vio-placed"][1] for s in PENN):.0f}% of frames with good tags. The squared error of
tag poses, in units of their stated uncertainty, had a median near 1,000 to 1,500, where 5 would be right.</p>
<h3>What was checked</h3>
<p>Every factor teams use for tag trust was compared with the error left over after the stated uncertainty, on the four recordings with real tags.
A factor earns a place in the model only if it matters in most recordings, so one odd recording can't create a rule.</p>""")
    b.append(table(["Factor", "Link to leftover error (as, af, bs, bf)", "Decision"], [
        ["Distance to the tag", "−0.06, −0.21, −0.06, −0.37", "Already covered: far tags have a larger stated uncertainty"],
        ["Robot speed", "−0.16, −0.03, +0.13, −0.29", "No consistent effect; not modelled"],
        ["Turning speed", "+0.12, +0.03, +0.04, +0.25", "No consistent effect; not modelled"],
        ["Vibration", "+0.00, −0.05, +0.03, −0.17", "No effect; not modelled"],
        ["Viewing angle", "−0.19, −0.05, −0.06, −0.18", "Already covered"],
        ["Spread of tags in the image", "+0.34, +0.46, +0.36, +0.40", "Yes: the wider the view, the more overconfident"],
        ["Number of tags seen", "+0.31, +0.38, +0.31, +0.22", "Yes, same direction"],
        ["Misfit of the corners", "+0.32, +0.37, +0.34, +0.30", "Yes: tags don't agree with each other"],
    ]))
    b.append("""<p class="note">Rank correlation, from −1 to +1; near 0 is no link. These walks reach 1.9 m/s and about 100°/s, and tags are 2 to 4 m away. A robot goes
faster, so motion blur may matter there. <code>python -m pvbench.tagtrust</code> repeats this table on the simulated matches when they arrive.</p>
<h3>The rule</h3>
<p>The three factors that matter point to one cause. Image noise shrinks as more corners are seen, so the filter became very sure when it saw
several tags. A tag hung slightly wrong moves all four of its corners together, and that doesn't average out.</p>""")
    b.append(fig(F.tag_placement(), "Figure 3. Why corner noise alone makes the filter overconfident."))
    b.append("""<p>So each tag is allowed to be <b>1 cm out of place and 1° turned</b> (one standard deviation). That is carried through the pose calculation
for the tags in view, so distance, angle and number of tags all get the right effect with no separate rule for each.</p>""")
    b.append(fig(F.tag_effect(), "Figure 4. Frames with a known tag that the filter rejected, on the four recordings with real tags."))
    b.append(f"""
<p><b>How 1 cm and 1° were chosen.</b> They are plausible for a hand-hung tag, and were screened on three recordings (<i>as</i>, <i>bs</i>, V1_01) with four held back.
2 cm and 2° scored the same (0.097 against 0.096 m), so the exact value isn't critical and the tighter one was kept. Tags are still somewhat
overconfident: the median is now about 30 instead of 5, partly because this ground truth is itself only good to 10 cm.</p>
<p><b>The gain is uneven.</b> It lowers the average from {geo["placed"]:.3f} to {geo["final"]:.3f} m. See the table on page 1 for the recordings where it costs accuracy.</p>
<h3>Tried and dropped</h3>""")
    b.append(table(["Idea", "Screening error (m)", "Why not"], [
        ["Tag placement 1 cm, 1° (<b>kept</b>)", "0.096", ""],
        ["Also a fixed mounting error (2 cm, 0.6°)", "0.098", "No gain"],
        ["Count repeated frames as less than independent", "0.108", "Worse"],
        ["Accept borderline tags at reduced weight", "0.093", "Gain too small to justify another rule"],
        ["All of these together", "0.109", "Worse"],
        ["No change", "0.593", ""],
    ], (1,)))
    b.append("""<p class="note">Geometric mean over the three screening recordings, measured before the error in section 2 was found. They are fair for comparing the ideas
with each other; the "no change" row is mostly that error.</p>
<h3>Tags with two possible poses</h3>""")
    d = field["dropped"]
    b.append(f"""<p>A single distant or head-on tag can fit two camera poses. PhotonVision's ambiguity score flags these. Teams usually drop them; here the filter keeps
the <i>position</i> and takes the rotation from the gyro. Over all seven recordings that gives {geo["final"]:.3f} m, against {geo["dropped"]:.3f} m when they are dropped.
It isn't better everywhere (MH_04: {final["euroc_MH_04"][0]:.2f} against {d["euroc_MH_04"][0]:.2f} m). The rule was chosen on these recordings, so the simulated matches are the real test.</p>""")

    b.append("<h2>5. Recovering from a wrong position</h2>")
    b.append("""
<p>If the robot is told the wrong starting place, every tag looks wrong and is rejected. The rule: after <b>5 rejected tags in a row that agree with
each other</b>, believe the tags. "Agree" means the motion between two tag poses matches the filter's own motion within 0.3 m and 5°, so scattered
misreads can't move the robot. If the tags also disagree with the filter's idea of "up", tilt, speed and accelerometer bias are relearned.</p>""")
    b.append(table(["Rejections needed", "Error, normal start (m)", "Seconds from first tag to recovery (af, as, bf, bs)"], [
        ["3", "0.113", "0.2, 3.0, 14.4, 0.2"], ["<b>5</b>", "0.112", "2.4, 3.2, 16.9, 29.2"], ["8", "0.122", "2.5, 3.3, 17.1, 29.4"]], (1,)))
    b.append("""<p><b>Why 5 and not 3.</b> 3 was used at first, because of one short tag sighting in <i>bs</i>. That is fitting a rule to one recording, so it was undone.
Accuracy doesn't separate them, and 5 gives a misread tag less chance of moving the robot. The cost is slower recovery when tags are rare: in <i>bs</i> the
robot had to wait for its next clear view. In MH_04, where tags are rarest, it took 93 s with any setting; in V1_01 and V1_03 it was immediate. The start was
wrong by 2 m, 90° of heading and 20° of tilt. These runs predate the final time-offset rules.</p>
<p><b>Limit.</b> The same wrong tag seen steadily for 5 frames would still move the robot. So would a tag that has been moved.</p>""")

    b.append("<h2>6. How the camera's time offset is found</h2>")
    b.append("""
<p>Each image carries a time stamp. If the camera's clock or driver stamps it 20 ms late, the filter compares the image with the gyro from the wrong
moment. At 180°/s that is a 3.6° error. The offset can't be measured directly, but it leaves a pattern.</p>
<h3>The idea</h3>""")
    b.append(fig(F.offset_idea(), "Figure 5. Drawing, not data. Camera and gyro measure the same turning. A wrong time stamp slides one curve along the other."))
    b.append("""<p>The camera's rotation between frames and the gyro's rotation over the same time must be equal. Slide the image times until they agree best, and
that shift is the offset. Doing this on whole recordings shows how sharp the answer is:</p>""")
    b.append(fig(F.offset_curve(), "Figure 6. Real data. For each assumed offset: the typical difference between the camera's turn rate and the gyro's. Both recordings are synchronised in hardware, and both have their lowest point within 0.15 ms of zero."))
    b.append("""<p class="note">Figure 6 is an independent check that looks at a whole recording afterward. The robot can't do that, so the filter works as follows.</p>
<h3>What the filter does, one frame at a time</h3>
<ol>
<li>It keeps the offset <i>t<sub>d</sub></i> as one more unknown, starting at 0 ± 20 ms, and moves its state to the time <i>stamp + t<sub>d</sub></i>.</li>
<li>It predicts the camera's motion since the last image from the gyro and accelerometer, and compares it with the motion the camera measured.</li>
<li>If <i>t<sub>d</sub></i> is wrong by <i>δ</i>, the pose is off in a known direction: rotation by <i>ω·δ</i> and position by <i>v·δ</i>, where ω is the turn rate and v the speed.</li>
<li>It checks how much of the disagreement looks like that, and moves <i>t<sub>d</sub></i> by a share that depends on how sure it already is.</li>
</ol>
<p class="eq">disagreement in rotation ≈ (ω<sub>now</sub> − ω<sub>last image</sub>) · δ + noise</p>
<p>The offset therefore shows up when the motion <i>changes</i>. Turning at a perfectly steady rate looks the same at any offset. This is the method of Li and
Mourikis, "Online temporal calibration for camera–IMU systems" (IJRR 2014).</p>""")
    f0, f1 = offs["first"]["V1_01"][0], offs["final"]["V1_01"][0]
    b.append(f"""
<h3>What went wrong with the first version</h3>
<p>Tested only with images stamped 20 ms <i>late</i>, it looked perfect. With images stamped 30 ms <i>early</i> it settled on a wrong answer in {bad} of {len(offs["first"])}
recordings, all of them drones that begin standing on the floor. The propellers shake the gyro, the filter took the shaking for motion, and it became sure of an offset
while nothing moved. It then rejected the good camera motions that would have corrected it.</p>""")
    b.append(fig(F.offset_certainty(), "Figure 7. V1_01, images stamped 30 ms early, before take-off. The first version becomes sure within half a second. The final version waits for motion; the drop at 0.6 s is a brief jolt in the recording."))
    b.append("""<h3>Two rules fixed it</h3>
<ul>
<li><b>Not moving: learn nothing.</b> Below 0.1 rad/s (6°/s) <i>and</i> 0.1 m/s, images don't touch the offset. The turn rate is also averaged over 20 ms, so shaking counts for less.</li>
<li><b>Lost: start again.</b> When 5 camera motions in a row are rejected, the filter already resets its speed. A wrong offset is one possible cause, so it now also returns the offset's uncertainty to 20 ms.</li>
</ul>""")
    b.append(fig(F.offset_converges(), "Figure 8. The estimate over time, with images stamped 30 ms early, on time and 40 ms late."))
    b.append(table(["Recording", "First version: early, on time, late", "Final version: early, on time, late"],
                   [[s, ", ".join(map(signed, offs["first"][s])), ", ".join(map(signed, offs["final"][s]))] for s in offs["final"]], (1, 2)))
    b.append(f"""<p class="note">Remaining offset error in ms after 1,200 frames (60 s). In the final version all {cases} cases are within {math.ceil(worst * 10) / 10:.1f} ms.
On V1_01 the early case went from {signed(f0)} to {signed(f1)} ms.</p>
<p>The thresholds were set by judgement (well above gyro shaking, well below driving) and not tuned. The filter reports about ±0.1 ms, which is
too confident: real errors reach {worst:.1f} ms.</p>""")

    b.append("<h2>7. Changing lag: should the offset adapt?</h2>")
    b.append("""<p>The offset is treated as a <b>constant</b> of the camera and its driver. Slow <i>delivery</i> doesn't change it: an image that arrives late still
carries the time it was taken. Delivery lag matters only if images are stamped on arrival. That case was simulated in two ways, against an offset allowed to adapt quickly
(about 1 ms per frame) and against no offset estimate.</p>""")
    label = {"none": "No added lag", "step": "Halfway through, 30 ms slower and stays so", "jitter": "Random lag on every frame, 10 ms on average"}
    b.append(table(["Lag", "Recording", "Constant (m)", "Adapting (m)", "Off (m)"],
                   [[label[c] if i == 0 else "", s, *(f"{v:.3f}" for v in lag[c][s])] for c in ("none", "step", "jitter") for i, s in enumerate(lag[c])], (2, 3, 4)))
    b.append("""<ul>
<li><b>Steady lag, or a lasting change:</b> constant and adapting do about equally well. After the change, the constant offset is relearned to within 0.3 ms through the "lost" rule above.</li>
<li><b>Random lag:</b> everything fails, and which one fails least differs by recording. The lag is different on every frame, so no single value, slow or fast, fits it.</li>
</ul>
<p><b>Decision.</b> Keep the constant, because that is what the offset physically is and adapting showed no reliable gain. <b>Require capture time stamps.</b>
PhotonVision's Pi camera path already subtracts the measured latency, and its USB path uses the frame time reported by WPILib's camera library. How precise that is
on the Orange Pi 5 must be measured on the board.</p>
<p class="note">If a driver can only stamp on arrival, a frame can be late but never early, so fitting the earliest arrivals to a steady frame rate should recover the capture times. That has not been built or tested.</p>""")

    b.append("<h2>8. Slower computers</h2>")
    b.append("""<p>With frames skipped as a slow computer would, tagged accuracy held: 0.112 m using every frame, 0.108 m at 70 ms per frame and 0.106 m at 120 ms, where more than half
the frames are skipped. These recordings are slower than a robot, so this says the filter copes with gaps, not that 120 ms is enough. Results were measured before the
final time-offset rules.</p>
<h3>Tags and familiar views, looked for beside VIO</h3>
<p><b>Symptom.</b> Looking for tags took about 37 of the 47 ms per 1280×816 frame on a desktop, and the pose waited for it. <b>Change.</b> Tags and familiar views are now looked for
on separate threads, so their results come in a few frames late. The filter keeps its state for those frames. It goes back to the frame the tag was seen in, applies it there, and runs the later
IMU readings and camera motions again. Nothing is approximated, and a pose already given never changes.</p>""")
    b.append(table(["Frames searched for tags", "Applied on time (m)", "Applied late (m)"], [
        ["Every one; 1 frame late", "0.101", "0.102"], ["Every 3rd; 150 ms late", "0.119", "0.121"], ["Every 5th; 250 ms late", "0.115", "0.119"]], (1, 2)))
    b.append("""<p class="note">Geometric mean over the seven recordings with tags, without familiar views. Late costs at most 4 mm on any of them. The rise with fewer frames is almost all
from <i>bf</i> (0.23 to 0.44 m), which jumps between those values with any small change, such as another corner threshold; its median error stays at 0.08 m.</p>
<h3>The size of the images VIO tracks on</h3>
<p><b>Symptom.</b> With tags out of the way, preparing and matching 1280×816 images was the largest cost. <b>Change.</b> VIO can track on a smaller image, while tags are still looked for in the full one.
Features without a left-right match are searched for along the row every fifth frame, not every frame, unless fewer than 90 have a match.</p>""")
    b.append(table(["Tracking image", "Error (m)", "Time per frame, V1_02 (ms)"], [
        ["1280×816, row search every frame", "0.074", "12.2"], ["1280×816", "0.076", "10.3"], ["960×612", "0.056", "7.2"], ["800×510", "0.036", "6.4"],
        ["640×408", "0.036", "5.9"], ["480×306", "0.036", "4.9"], ["320×204", "0.052", "not timed"]], (1, 2)))
    b.append("""<p class="note">Geometric mean over eight EuRoC recordings enlarged to 1280×816. Full size lost track in the fast V1_03 (2.7 m).</p>
<p><b>Decision.</b> The server tracks at 640 wide by default; narrower cameras keep their size. On the original 752×480 recordings, 640 gave 0.061 m against 0.071 m (11 EuRoC)
and 0.113 m against 0.164 m (4 PennCOSYVIO with tags). Three recordings make most of that difference; on the others the two sizes are about equal.</p>
<p><b>Tried and left out: cropping.</b> Rectification already leaves only the view both cameras share at a distance. Removing the strip that only one sees up close (3 % of the image at 2 m)
changed nothing measurable. Keeping only the middle 85 % or 70 %, for more detail in as many pixels, lost track 1.6 to 3.5 times as often. All figures: devTools/bench/SPEED.md.</p>""")

    b.append("<h2>9. Starting while the robot moves</h2>")
    b.append("""<p><b>Symptom.</b> VIO takes "down" from the accelerometer over the 0.2 s before it starts. If it restarts during a match, the robot's own acceleration is in those readings too:
"down" was up to 16° off in recordings that start in motion. The filter trusted it to about 0.6° and blamed the rest on the accelerometer.</p>
<p><b>Change.</b> If the images of the first 150 ms show motion, "down" is trusted less, and the images correct it. If it was learned beforehand, the learned one is used instead.</p>""")
    b.append("""<p><b>A level calibration.</b> "Down" can be learned before a match and saved, from 3 s of standing still or the mean of 20 s of driving. Standing still is preferred: the accelerometer then shows only gravity.
A robot that tilts by more than 3° (RMS) is refused, as it is probably being carried. The result is dropped when the IMU changes or moves. Against the ground truth of real recordings, "up" was 0.3° off standing still
(median; worst 1.0°, 12 windows) and 0.6° off while moving (worst 3.2°, 53 windows), well within the 6° that a start in motion allows.</p>
<p><b>Slopes.</b> The 2026 field has bumps that slope by 14.6°, where "level" is wrong. We cut 154 starts in motion from 14 simulated 2026 runs, 66 of them on a bump, and also gave the filter the true "down", to see the most that could be gained.
The true "down" gave the <i>worst</i> result. The cause was a bug: the uncertainty of the tilt was taken along the IMU's own axes, so that on a slope, or with an IMU mounted askew, part of it was heading, which then turned by up to 10°.</p>""")
    b.append(table(["Median error after 3 s (cm); \u201cdown\u201d is", "Bump, before", "Bump, fixed", "Flat, before", "Flat, fixed"], [
        ["from the accelerometer", "20.6", "18.5", "28.4", "22.4"], ["level (calibrated)", "15.8", "15.5", "19.4", "19.4"], ["the truth", "27.0", "14.5", "19.4", "19.4"]], (1, 2, 3, 4)))
    b.append("""<p><b>On real recordings</b> the fix alone brought the median error of 124 ten-second clips from 15.2 to 8.4 cm, because many of their IMUs are not mounted level. Trusting "down" less after a start in motion adds 10% to that. Before the fix that change seemed to be worth 43%: it was mostly making up for the bug.</p>
<p><b>How far to trust level.</b> It is wrong on a bump, and the images then have to find the slope. As robots run it (the accelerometer trusted less, the stereo calibration refined while driving), trusting level to 3° made a start on a bump worse than no calibration at all.
At 6° it does not, for 0.3 to 0.4 cm on the flat, so that is the setting now.</p>""")
    b.append(table(["Median error (cm)", "Bump, 1 s", "Bump, 3 s", "Flat, 1 s", "Flat, 3 s"], [
        ["No level calibration", "13.7", "14.9", "8.2", "15.2"], ["Level, to 3°", "17.2", "13.4", "3.2", "11.2"], ["Level, to 6°", "11.7", "10.9", "3.6", "11.5"]], (1, 2, 3, 4)))
    b.append("""<p><b>With AprilTags</b>, level used to replace the slope that a tag had just measured. Now a tag that came first keeps its say: the median error on a bump went from 19.3 to 13.6 cm, and the largest from 80 to 39 cm; on the flat nothing changed.</p>
<p>The page warns if the calibration was probably done on a slope. None of this has been tried on a robot yet.</p>""")

    b.append("<h2>10. Earlier decisions</h2><p>Made before this round, with the evidence recorded at the time. Details: PHASE3_STATUS.md and devTools/bench/ABLATION.md.</p>")
    b.append(table(["Method", "What led to it", "Effect measured then"], [
        ["Treat gyro and accelerometer as 10× noisier than the datasheet", "Shaking on the drone measured about 12× the datasheet's gyro noise. With datasheet values, good camera motions were rejected.", "Better on 9 of 10 recordings. With measured FRC vibration added, 1× and 10× agree."],
        ["Recognise places seen before", "Idea from ORB-SLAM3", "Error to 41% of the baseline; the largest gain. Assumes the scene stays put."],
        ["Learn the right camera's pitch and roll", "In EuRoC's V2 room the camera sits 0.21° from its calibration, so left and right images didn't match up", "V2 room: 2.29 to 0.68 m"],
        ["Spread features over a grid; average each point over its sightings", "Ideas from ORB-SLAM3 and Basalt, tested one at a time", "71% and 73% of the baseline"],
        ["Basalt's patch tracker", "Speed", "About a third less time per frame"],
        ["Close-object search along the row", "A drone on the floor saw only things too close for stereo", "V2_03 without it: 0.30 to 0.68 m"],
        ["Hold still when the camera is blind and the image doesn't move", "V1_02 gained 3 m/s of false speed in 3 s on the floor", "V1_02 stopped diverging. Used with the camera working, it hurt MH_01 (0.09 to 1.08 m), so it isn't."],
        ["After 5 rejected camera motions, reset speed only", "Resetting the biases too let one fast turn cause a lasting 12° heading error", "<i>as</i>: 2.88 to 0.70 m"],
        ["Keep a fisheye lens's own focal length", "The default kept nearly the whole view and left 2 pixels of depth at 3 m", "room1 tracking failures: 631 to 450"],
        ["Not used: bundle adjustment", "Helps the original project on KITTI", "Worse on 15 recordings, better on 4, and slower"],
    ]))

    b.append("<h2>11. Every setting in one place</h2>")
    b.append(table(["Setting", "Value", "Basis"], [
        ["Tag placement error", "1 cm, 1°", "Plausible, then screened; 2 cm and 2° scored the same"],
        ["Tag corner noise", "at least 0.5 px", "Raised to the fit's own misfit when that is larger"],
        ["Refuse a tag pose above", "4 px misfit", "Judgement: a misread, not noise"],
        ["Outlier gate", "1 in 10,000", "Standard chi-square limit"],
        ["Re-anchor on tags after", "5 agreeing rejections", "3, 5 and 8 compared"],
        ["Tags agree within", "0.3 m, 5°", "Judgement"],
        ["Time offset, starting uncertainty", "20 ms", "Judgement; offsets to 40 ms tested"],
        ["Time offset, drift allowed", "0.01 ms per √second", "Nearly constant by design"],
        ["Time offset, limit", "100 ms", "Safety limit"],
        ["Counts as moving", "0.1 rad/s or 0.1 m/s", "Judgement"],
        ["Turn-rate averaging for the offset", "20 ms", "Judgement"],
        ["Levelling window", "0.2 s", "Earlier choice, now only past readings"],
        ["Start counts as in motion", "0.1 m/s and 0.5 px in the first 150 ms", "Above what images at rest showed in simulation"],
        ["Trust in \u201cdown\u201d after such a start", "0.2 rad; 0.1 rad if learned or from the mounting", "0.2: 34 simulated clips, checked on 42 others and the real ones. 0.1: 154 starts on and off bumps"],
        ["Level calibration", "3 s at rest or 20 s driving, at most 3° RMS of tilting", "Judgement"],
        ["Starting speed uncertainty", "2 m/s", "An accelerometer can't measure speed"],
        ["Gyro and accelerometer noise", "10× datasheet", "Measured drone vibration"],
    ]))

    b.append("<h2>12. Without tags, and what is still open</h2>")

    def avg(k, group):
        return mean(ate[k][s] for s in group)

    e8 = [s for s in ate["published"] if s[:2] in ("MH", "V1")]
    v2 = [s for s in ate["published"] if s[:2] == "V2"]
    rooms = [s for s in ate["published"] if s[:4] == "room"]
    b.append(table(["VIO without tags, average error (m)", "Published before", "Final"],
                   [[lab, f"{avg('published', g):.3f}", f"{avg('final', g):.3f}"] for lab, g in (("EuRoC machine hall and V1 (8)", e8), ("EuRoC V2 (3)", v2), ("TUM-VI rooms (6)", rooms), ("PennCOSYVIO (4)", PENN))], (1, 2)))
    b.append(f"""
<ul>
<li><b>Some results got worse without tags.</b> <i>bs</i> went from {ate["published"]["bs"]:.2f} to {ate["final"]["bs"]:.2f} m. The old run levelled itself with readings from after the start.
A small starting tilt now grows over a 150 m walk. It was not tuned away. V2_03, a dark and violent
flight, is erratic: two nearly identical builds gave 0.83 and {ate["final"]["V2_03"]:.2f} m, so its result says little either way.</li>
<li><b>No robot data yet.</b> The simulated FRC matches are the fair test of the tag rules, and are being rendered on another computer.</li>
<li><b>Speed, blur and vibration</b> need checking at robot speeds, where they may matter.</li>
<li><b>Capture time stamps and processing time</b> need the Orange Pi 5.</li>
<li><b>One run per recording.</b> Small changes can swing a hard recording, so conclusions rest on several recordings, never one.</li>
</ul>
<h3>Reproducing</h3>
<p class="note"><code>vioReplay DATASET --mode vio --imu-noise-scale 10 --tags</code> gives the final results. Add <code>--tag-sigma 0,0</code> to assume perfect tags,
<code>--tag-gyro-yaw 0</code> to drop ambiguous tags, <code>--start-error 2,90,20</code> for a wrong start, and <code>--camera-delay-ms</code>, <code>--camera-delay-step-ms</code> or
<code>--camera-jitter-ms</code> for lag. This file is built by <code>vio-core/docs/methods/build.py</code>.</p>""")
    return f'<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>How the VIO filter was improved, and why</title><style>{CSS}</style></head><body>{"".join(b)}</body></html>'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--chrome", help="Chrome or Edge (default: the usual places)")
    ap.add_argument("--out", type=Path, default=HERE.parent / "vio-methods.pdf")
    args = ap.parse_args()
    browser = next((b for b in ([args.chrome] if args.chrome else BROWSERS) if shutil.which(b)), None)
    if not browser:
        ap.error("no Chrome or Edge found: give --chrome")
    tmp = tempfile.mkdtemp()
    try:
        page = Path(tmp) / "methods.html"
        page.write_text(html(), encoding="utf-8")
        subprocess.run([browser, "--headless=new", "--disable-gpu", f"--user-data-dir={tmp}/profile", "--no-pdf-header-footer",
                        f"--print-to-pdf={args.out.resolve()}", page.as_uri()], check=True, capture_output=True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)  # the browser may still hold its profile
    print(args.out)


if __name__ == "__main__":
    main()
