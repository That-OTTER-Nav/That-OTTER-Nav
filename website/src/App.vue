<script setup lang="ts">
import DepthChart from "./components/DepthChart.vue";
import Wordmark from "./components/Wordmark.vue";
import matches from "./data/matches.json";

const docs = "https://that-otter-nav.readthedocs.io/en/latest/";
const repo = "https://github.com/That-OTTER-Nav/That-OTTER-Nav";
const bench = repo + "/blob/main/devTools/bench/";
const releases = repo + "/releases";

// The VIO that gave the results on this page
const builds = {
  matches: { commit: "cde8896f", date: "2026-12-31" },
  recordings: { commit: "1c9de474", date: "2026-12-31" },
  orangePi: { commit: "2bfd3094", date: "2026-12-31" },
};

// Not "/images/": on GitHub Pages the site is in a folder
const images = import.meta.env.BASE_URL + "images/";
</script>

<template>
  <header class="hero">
    <nav class="wrap" aria-label="Main">
      <a href="#results">Results</a>
      <a href="#how">How it works</a>
      <a href="#limits">Limits</a>
      <a href="#hardware">Hardware</a>
      <a :href="docs">Documentation</a>
      <a :href="repo">GitHub</a>
    </nav>
    <div class="wrap columns">
      <img
        class="otter"
        :src="images + 'otter.svg'"
        width="1300"
        height="970"
        alt="An otter looking up out of the water"
      />
      <div class="intro">
        <Wordmark stacked />
        <p class="tagline">Play the water game with us</p>
        <h1>Visual-inertial odometry for FRC robots</h1>
        <p>
          Two cameras and an IMU measure how your robot moves, and AprilTags
          place it on the field. Visual-inertial odometry (VIO) keeps the
          position while no tag is in view, and wheel slip doesn't affect it.
        </p>
        <p class="actions">
          <a class="button" :href="docs + 'docs/quick-start/quick-install.html'"
            >Install it</a
          >
          <a :href="releases">Latest coprocessor images</a>
          <a href="#how">How VIO works</a>
        </p>
        <p class="status">
          This is the first release. It has run on an Orange Pi 5, but not on a
          robot yet. We released it without robot testing to comply with R303,
          the rule on software written before the build season. The results
          below come from benchmark VIO dataset recordings and simulated
          matches.
        </p>
        <p class="status">
          <Wordmark /> is short for <b>O</b>ptical <b>T</b>racking and
          <b>T</b>ag-based <b>E</b>stimation for <b>R</b>eal-time Nav.
        </p>
      </div>
    </div>
  </header>

  <main>
    <section id="results" class="water">
      <div class="wrap columns">
        <DepthChart />
        <div class="reading">
          <h2>Position error in 101 simulated matches</h2>
          <p>
            Each pair of bars is one match. The deeper a bar goes, the farther
            the estimated position was from the true one. Both estimates use the
            same gyro and the same AprilTags.
          </p>
          <ul class="legend">
            <li><i class="key wheels"></i>Gyro, tags and wheels</li>
            <li><i class="key vio"></i>Gyro, tags and VIO</li>
            <li><i class="key buoy-key"></i>Match with hard collisions</li>
          </ul>
          <div class="scroll">
            <table>
              <thead>
                <tr>
                  <th scope="col">Position from</th>
                  <th scope="col">Median error</th>
                  <th scope="col">1 match in 10 is worse than</th>
                  <th scope="col">Median, hard collisions</th>
                </tr>
              </thead>
              <tbody>
                <tr>
                  <th scope="row">Gyro, tags and wheels</th>
                  <td>15.5 cm</td>
                  <td>63.7 cm</td>
                  <td>22.4 cm</td>
                </tr>
                <tr>
                  <th scope="row">Gyro, tags and VIO</th>
                  <td>1.9 cm</td>
                  <td>4.4 cm</td>
                  <td>3.9 cm</td>
                </tr>
              </tbody>
            </table>
          </div>
          <div class="note">
            <p>
              VIO was closer in 99 of the 101 matches. Its largest error was
              21.8 cm, against 167.7 cm with wheels. In the ten matches with
              hard collisions, opponents ram the robot 3 to 8 times.
            </p>
            <p>
              Measured with commit
              <a :href="repo + '/commit/' + builds.matches.commit">{{
                builds.matches.commit
              }}</a>
              ({{ builds.matches.date }}).
            </p>
          </div>
        </div>
        <details>
          <summary>Show all 101 matches as a table</summary>
          <div class="scroll all-matches" tabindex="0">
            <table>
              <thead>
                <tr>
                  <th scope="col">Match</th>
                  <th scope="col">With wheels</th>
                  <th scope="col">With VIO</th>
                </tr>
              </thead>
              <tbody>
                <tr v-for="(m, i) in matches" :key="i">
                  <th scope="row">
                    {{ m.name
                    }}<template v-if="m.hard">, hard collisions</template>
                  </th>
                  <td>{{ m.wheels.toFixed(1) }} cm</td>
                  <td>{{ m.vio.toFixed(1) }} cm</td>
                </tr>
              </tbody>
            </table>
          </div>
        </details>
      </div>
    </section>

    <section id="how" class="wrap columns">
      <h2>VIO works like an otter at play</h2>
      <div>
        <ul class="facts">
          <li>
            <b>Eyes that see clearly underwater.</b> An otter reshapes the
            lenses of its eyes when it dives, so the water doesn't blur its
            view. Calibration does the same for our two cameras: it measures how
            each lens bends the image, and corrects for it. VIO then follows
            small details from image to image to work out how the robot moved.
          </li>
          <li>
            <b>Whiskers for murky water.</b> When an otter can't see, its
            whiskers feel the water move, and it finds its way by that. The IMU
            is our whiskers. It feels every turn and push, and keeps the
            position going for a second or two while the cameras are blocked or
            the image is a blur.
          </li>
          <li>
            <b>Landmarks on the shore.</b> An otter knows its own stretch of
            river. AprilTags are our landmarks: each good view of one shows
            where on the field the robot is, and removes the drift since the
            last.
          </li>
          <li>
            <b>Ready for the water game.</b> If <i>FIRST</i> ever gives us a
            water game, <Wordmark /> will be ready. Because we rely on vision,
            inertial measurements, and landmarks, we're like an otter ready for
            rushing rivers or raging seas.
          </li>
        </ul>
        <p>
          <a :href="docs + 'docs/vio/index.html'"
            >How VIO works, without otters</a
          >
        </p>
      </div>
    </section>

    <section class="wrap columns">
      <h2>Between tags, wheels drift far more than VIO</h2>
      <div>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">Time since the last usable tag</th>
                <th scope="col">Tags and wheels</th>
                <th scope="col">Tags and slip-corrected wheels</th>
                <th scope="col">Tags, VIO and slip-corrected wheels</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Under 0.1 s</th>
                <td>20 cm</td>
                <td>11 cm</td>
                <td>3.5 cm</td>
              </tr>
              <tr>
                <th scope="row">0.1 to 1 s</th>
                <td>32 cm</td>
                <td>17 cm</td>
                <td>4.0 cm</td>
              </tr>
              <tr>
                <th scope="row">1 to 2 s</th>
                <td>48 cm</td>
                <td>28 cm</td>
                <td>3.8 cm</td>
              </tr>
              <tr>
                <th scope="row">2 s or more</th>
                <td>71 cm</td>
                <td>42 cm</td>
                <td>4.0 cm</td>
              </tr>
            </tbody>
          </table>
        </div>
        <div class="note">
          <p>
            Median position error in WPILib's pose estimator, in 67 simulated
            swerve matches. A usable tag is a single one within 4 m, or two or
            more at any distance. For 21% of the time the last one was more than
            a second ago. The wheels are modeled from one team's match logs, and
            that robot slips a lot. Tags get the trust that PhotonVision's
            example code gives them.
          </p>
        </div>
        <h3>When VIO fails</h3>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">Position from</th>
                <th scope="col">Plain wheels</th>
                <th scope="col">Slip-corrected wheels</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Tags and wheels, no VIO</th>
                <td>27.6 cm</td>
                <td>18.8 cm</td>
              </tr>
              <tr>
                <th scope="row">The same, with VIO that stops after 3 s</th>
                <td>24.2 cm</td>
                <td>16.0 cm</td>
              </tr>
              <tr>
                <th scope="row">VIO that is out for 2 of every 5 s</th>
                <td>23.6 cm</td>
                <td>16.9 cm</td>
              </tr>
              <tr>
                <th scope="row">VIO that works throughout</th>
                <td>5.3 cm</td>
                <td>3.9 cm</td>
              </tr>
            </tbody>
          </table>
        </div>
        <div class="note">
          <p>
            Through the pose estimator, a coprocessor that stops leaves you
            where you would be without VIO, not worse. Same 67 matches, commit
            <a :href="repo + '/commit/' + builds.matches.commit">{{
              builds.matches.commit
            }}</a>
            ({{ builds.matches.date }}).
          </p>
        </div>
      </div>
    </section>

    <section class="wrap columns">
      <h2>What the tags and the IMU add</h2>
      <div>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">VIO with</th>
                <th scope="col">Median error</th>
                <th scope="col">1 match in 10 is worse than</th>
                <th scope="col">Lost track</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Cameras, IMU and AprilTags</th>
                <td>1.9 cm</td>
                <td>4.4 cm</td>
                <td>0 of 101</td>
              </tr>
              <tr>
                <th scope="row">Cameras and IMU</th>
                <td>3.7 cm</td>
                <td>11.4 cm</td>
                <td>0 of 112</td>
              </tr>
              <tr>
                <th scope="row">Cameras only</th>
                <td>10.0 cm</td>
                <td>66.3 cm</td>
                <td>9 of 112</td>
              </tr>
            </tbody>
          </table>
        </div>
        <div class="note">
          <p>
            These are simulated matches too, from the same commit. With tags,
            the error is in the position on the field. Without them, it is in
            the shape of the path, because VIO then only knows how the robot
            moved from where it started. The cameras-only runs did not use the
            automatic stereo correction that is now on by default, so they may
            do better than this.
          </p>
        </div>
        <h3>Bridging VIO's delay</h3>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">Position from</th>
                <th scope="col">Whole match</th>
                <th scope="col">1 match in 10 is worse than</th>
                <th scope="col">Steady, straight</th>
                <th scope="col">Tight curve</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Default VIO, as it arrives</th>
                <td>9.7 cm</td>
                <td>23.1 cm</td>
                <td>14.7 cm</td>
                <td>15.8 cm</td>
              </tr>
              <tr>
                <th scope="row">Default, with plain wheel odometry</th>
                <td>5.3 cm</td>
                <td>10.0 cm</td>
                <td>5.5 cm</td>
                <td>5.3 cm</td>
              </tr>
              <tr>
                <th scope="row">Default, with slip-corrected wheel odometry</th>
                <td>3.9 cm</td>
                <td>8.1 cm</td>
                <td>4.7 cm</td>
                <td>4.4 cm</td>
              </tr>
              <tr>
                <th scope="row">Default VIO, moved on by its own speed</th>
                <td>3.1 cm</td>
                <td>10.3 cm</td>
                <td>2.7 cm</td>
                <td>4.1 cm</td>
              </tr>
            </tbody>
          </table>
        </div>
        <div class="note">
          <p>
            VIO's pose is 50 ms old when it arrives, so here it is compared with
            where the robot is by then. Moving it on by its last speed assumes
            that the robot goes straight on. That is best on a straight, but the
            error grows by half in a tight curve, where the wheels, which
            measure the curve, are about as good.
          </p>
          <p>
            Median errors in the 67 swerve matches. The last two columns are for
            driving faster than 1 m/s: with under 1 m/s² of acceleration along
            the path and under 0.5 m/s² sideways (43 matches), and with over 4
            m/s² sideways (27 matches).
          </p>
        </div>
        <p>
          <a :href="bench + 'BENCHMARKS.md'"
            >All results and how we measured them</a
          >
        </p>
      </div>
    </section>

    <section id="limits" class="wrap columns">
      <h2>Known limits</h2>
      <ul class="facts">
        <li>
          <b>No robot test yet, but it is easy to try.</b> Everything
          PhotonVision does keeps running: its pipelines, web interface and
          PhotonLib classes, under the same names. VIO is off until you turn it
          on, so your tag code works as before, and you can log VIO's pose next
          to it before you use it.
        </li>
        <li>
          <b>Give it the starting pose.</b> Robot code can tell VIO where you
          placed the robot, and VIO is on the field from the start. Without
          that, VIO has no field position until it sees a tag. In the matches
          with tags above, every system was told its true starting position,
          with a typical error of 1.5° in the heading.
          <a :href="docs + 'docs/vio/robot-code.html#setting-the-starting-pose'"
            >How to set the starting pose</a
          >
        </li>
        <li>
          <b>It drifts while no tag is in view.</b> In the median simulated
          match, VIO takes about 17 s without a tag to drift 11 cm. In one match
          of ten it takes 3.5 s or less. After 5 s the median drift is 4 cm. The
          next good view of a tag corrects it.
        </li>
        <li>
          <b>QuestNav's headset may be more accurate between tags.</b> In a
          study with a person walking in a room, a Quest 3 was 2.6 cm off and
          our VIO 4.1 cm, with commit
          <a :href="repo + '/commit/' + builds.recordings.commit">{{
            builds.recordings.commit
          }}</a>
          ({{ builds.recordings.date }}). The gap was widest between bare walls,
          with 3.1 against 5.7 cm. With textured walls it was 2.2 against 3.9
          cm, and a typical FRC field gives the cameras plenty to follow. The
          two have not been compared on a driving robot.
          <a :href="bench + 'QUESTNAV.md'">Comparison with QuestNav</a>
        </li>
      </ul>
    </section>

    <section class="wrap columns">
      <h2>Finding AprilTags on an Orange Pi 5</h2>
      <div>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col"></th>
                <th scope="col">PhotonVision's default</th>
                <th scope="col">Our default, NAPA</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Time per image, one fast core</th>
                <td>60 ms</td>
                <td>1.0 ms</td>
              </tr>
              <tr>
                <th scope="row">Time per image, one small core</th>
                <td>198 ms</td>
                <td>2.8 ms</td>
              </tr>
              <tr>
                <th scope="row">Tag views found</th>
                <td>62%</td>
                <td>83%</td>
              </tr>
              <tr>
                <th scope="row">Wrong tags</th>
                <td>0</td>
                <td>0</td>
              </tr>
              <tr>
                <th scope="row">Two 60 fps cameras, with VIO running</th>
                <td>20 fps each</td>
                <td>59 fps each</td>
              </tr>
              <tr>
                <th scope="row">Delay of the tag results</th>
                <td>65 ms</td>
                <td>10 ms</td>
              </tr>
              <tr>
                <th scope="row">Cores in use, of 8</th>
                <td>7.5</td>
                <td>3.6</td>
              </tr>
            </tbody>
          </table>
        </div>
        <div class="note">
          <p>
            1280x780 images from three simulated matches, measured on the board
            on 2026-12-30. Found is out of the 661 views that any setting found,
            with the default decision margin cutoff of 35. We set NAPA to look
            for tags down to 16 pixels wide, which finds more than its own
            default or its fine search. That is always on, and there is nothing
            to choose.
          </p>
          <p>
            On a recording with real tags, NAPA at its own default found 75% of
            the views and PhotonVision's detector 60%. On one with tags drawn
            into the images it found 10% fewer. You can switch back to the
            AprilTag library in each pipeline.
          </p>
        </div>
      </div>
    </section>

    <section id="hardware" class="wrap columns">
      <h2>What you need</h2>
      <div class="hardware">
        <ul class="facts">
          <li>
            <b>Two global-shutter cameras,</b> side by side on a stiff plate and
            set to the same resolution. About 20 cm apart did best in our
            simulations. Two of the same model are best, but they don't have to
            match: the median error without tags was 3.0 cm with matching
            cameras and 3.9 cm with two different cameras or lenses (52 and 60
            simulated matches).
          </li>
          <li>
            <b>A trigger wire between them,</b> so that both expose at once.
            Software can't line them up. Two free-running 60 fps cameras are up
            to 8.3 ms apart, and in a 180°/s turn 5 ms already shifts one image
            by 0.9°. A camera that far out of line made VIO five to eight times
            worse. The VIO page shows how far apart the images are, and VIO
            drops pairs over a limit you can set. The default of 5 ms is loose:
            with a trigger wire, set it to 1 ms.
          </li>
          <li>
            <b>A coprocessor about as fast as an Orange Pi 5.</b> An Orange Pi 5
            keeps up with about 60 pairs of images a second at 1280x800,
            measured with commit
            <a :href="repo + '/commit/' + builds.orangePi.commit">{{
              builds.orangePi.commit
            }}</a>
            ({{ builds.orangePi.date }}).
          </li>
          <li>
            <b>Your IMU's raw readings on NetworkTables.</b> Robot code sends
            the gyro and accelerometer readings, at 100 Hz or more.
            <a :href="docs + 'docs/vio/imu.html'">Code for each IMU</a>
          </li>
          <li>
            <b>Our PhotonLib</b> in place of the original, for Java or
            <span class="nowrap">C++.</span> It is fully compatible with the
            original, so your code stays as it is. It adds a PhotonVio class,
            which gives WPILib's pose estimator the pose, its time and its
            uncertainty.
            <a :href="docs + 'docs/programming/photonlib/adding-vendordep.html'"
              >Install it</a
            >. For Python you still build it yourself.
          </li>
          <li>
            <b>Our image on the coprocessor.</b> There is one for each supported
            device. <a :href="releases">Latest images</a>
          </li>
          <li>
            <a :href="docs + 'docs/vio/setup.html'"
              >Mounting and setting up the cameras</a
            >
          </li>
        </ul>
        <figure>
          <img
            :src="images + 'vio-status.png'"
            alt="The VIO page shows the position with its uncertainty, the path from above, the camera rates and the compute time"
            width="809"
            height="1547"
            loading="lazy"
          />
          <figcaption>The VIO page in the browser while it runs</figcaption>
        </figure>
      </div>
    </section>

    <section id="contribute" class="wrap columns">
      <h2>Contributors welcome</h2>
      <div>
        <p>
          <Wordmark /> is open source, and anyone can help: with code, tests on
          a robot, match recordings or documentation. We keep trying new ideas
          throughout the season.
        </p>
        <p>
          You are welcome to use AI, as long as you test rigorously. Every
          change needs proof that it does what you say and that nothing gets
          worse, measured on the same benchmark before and after.
        </p>
        <p>
          <a :href="docs + 'docs/contributing/guidelines.html'"
            >How to contribute</a
          >
        </p>
      </div>
    </section>

    <section class="wrap columns">
      <h2>Built on PhotonVision</h2>
      <div>
        <p>
          <Wordmark /> is a project for the <i>FIRST</i>® Robotics Competition,
          with initial development by 4967, That ONE Team - Our Next Engineers.
          It is built on PhotonVision, but not affiliated with or endorsed by
          it. The camera support, pipelines, web interface and PhotonLib are the
          work of the PhotonVision contributors. Object detection works as it
          does there. The NAPA tag detector is by
          <a href="https://github.com/zwatx/NAPA">Zachary Wilson</a>.
        </p>
        <p>
          <Wordmark /> is free under the GNU GPL v3. The
          <a :href="repo">source code</a>, the
          <a :href="repo + '/tree/main/devTools/bench'">benchmarks</a> and the
          <a href="https://huggingface.co/datasets/jnemecek/FRC-VIO-sim"
            >simulated matches</a
          >
          are public.
        </p>
      </div>
    </section>
  </main>

  <footer>
    <div class="wrap">
      <Wordmark />
      <a :href="docs">Documentation</a>
      <a :href="repo">GitHub</a>
      <a :href="repo + '/issues'">Report a problem</a>
    </div>
  </footer>
</template>
