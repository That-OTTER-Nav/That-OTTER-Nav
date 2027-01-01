<script setup lang="ts">
import DepthChart from "./components/DepthChart.vue";
import Wordmark from "./components/Wordmark.vue";
import matches from "./data/matches.json";

const docs = "https://that-otter-nav.readthedocs.io/en/latest/";
const repo = "https://github.com/That-OTTER-Nav/That-OTTER-Nav";
const bench = repo + "/blob/main/devTools/bench/";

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
          <a :href="docs + 'docs/vio/index.html'">How VIO works</a>
        </p>
        <p class="status">
          This is the first release. It has run on an Orange Pi 5, but not on a
          robot yet. The results below come from recordings and simulated
          matches, processed on a desktop.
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
          <p>
            VIO was closer in 99 of the 101 matches. Its largest error was 21.8
            cm, against 167.7 cm with wheels. In the ten matches with hard
            collisions, opponents ram the robot 3 to 8 times.
          </p>
          <p>
            Measured with commit
            <a :href="repo + '/commit/' + builds.matches.commit">{{
              builds.matches.commit
            }}</a>
            ({{ builds.matches.date }}).
          </p>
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

    <section class="wrap columns">
      <h2>Where VIO helps, and where it doesn't</h2>
      <div>
        <div class="scroll">
          <table class="situations">
            <thead>
              <tr>
                <th scope="col">Situation</th>
                <th scope="col">Gyro, tags and wheels</th>
                <th scope="col">With VIO</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">No tag in view</th>
                <td>The wheels carry the position, and their slip adds up.</td>
                <td>The cameras and the IMU carry it, with slow drift.</td>
              </tr>
              <tr>
                <th scope="row">Wheels slip, or a robot rams yours</th>
                <td>The error stays until the next tag.</td>
                <td>
                  No effect from slip, because VIO doesn't use the wheels.
                </td>
              </tr>
              <tr>
                <th scope="row">Cameras blocked for a moment</th>
                <td>The wheels carry on without tags.</td>
                <td>The IMU carries on for a second or two.</td>
              </tr>
              <tr>
                <th scope="row">Coprocessor stops</th>
                <td>The wheels carry on without tags.</td>
                <td>
                  VIO stops too. If you feed it to WPILib's pose estimator, the
                  wheels take over.
                </td>
              </tr>
            </tbody>
          </table>
        </div>
        <p>
          If your robot sees tags nearly all the time and its position is good
          enough now, VIO is probably not worth a second camera.
        </p>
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
        <p>
          These are simulated matches too, from the same commit. With tags, the
          error is in the position on the field. Without them, it is in the
          shape of the path, because VIO then only knows how the robot moved
          from where it started. The cameras-only runs did not use the automatic
          stereo correction that is now on by default, so they may do better
          than this.
        </p>
        <h3>With wheel odometry</h3>
        <p>
          In 67 of these matches the robot has a swerve drive. Here WPILib's
          pose estimator combines VIO, which arrives 50 ms late, with wheel
          odometry. The wheels are modeled from one team's match logs.
        </p>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">Position from</th>
                <th scope="col">Median error</th>
                <th scope="col">1 match in 10 is worse than</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Default VIO, as it arrives</th>
                <td>9.7 cm</td>
                <td>23.1 cm</td>
              </tr>
              <tr>
                <th scope="row">Default, with plain wheel odometry</th>
                <td>5.3 cm</td>
                <td>10.0 cm</td>
              </tr>
              <tr>
                <th scope="row">Default, with slip-corrected wheel odometry</th>
                <td>3.9 cm</td>
                <td>8.1 cm</td>
              </tr>
              <tr>
                <th scope="row">
                  Default VIO, moved on to now by its own speed
                </th>
                <td>3.1 cm</td>
                <td>10.3 cm</td>
              </tr>
            </tbody>
          </table>
        </div>
        <p>
          These errors are larger than the ones above because they count VIO's
          delay: they compare with where the robot is at each moment.
        </p>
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
          <b>No robot test yet.</b> In the simulated matches, the robots, their
          calibration errors and their collisions are models. Try it on your
          robot before you rely on it.
        </li>
        <li>
          <b>It needs a first tag.</b> With AprilTags on, VIO gives no position
          on the field until it has seen one, unless robot code tells it where
          the robot starts.
        </li>
        <li>
          <b>It drifts while no tag is in view.</b> The next good view of a tag
          corrects that.
        </li>
        <li>
          <b>QuestNav's headset may be more accurate between tags.</b> In a
          study with a person walking in a room, a Quest 3 was 2.6 cm off and
          our VIO 4.1 cm, with commit
          <a :href="repo + '/commit/' + builds.recordings.commit">{{
            builds.recordings.commit
          }}</a>
          ({{ builds.recordings.date }}). The two have not been compared on a
          driving robot.
          <a :href="bench + 'QUESTNAV.md'">Comparison with QuestNav</a>
        </li>
      </ul>
    </section>

    <section class="wrap columns">
      <h2>Finding AprilTags</h2>
      <div>
        <p>
          The default tag detector is NAPA, by Zachary Wilson. We compared it
          with PhotonVision's default on a recording with real tags.
        </p>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">Detector</th>
                <th scope="col">Tag views found</th>
                <th scope="col">Error in a tag's edge</th>
                <th scope="col">Time per image</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">PhotonVision's default</th>
                <td>60.4%</td>
                <td>6.8 mm</td>
                <td>10.69 ms</td>
              </tr>
              <tr>
                <th scope="row">NAPA</th>
                <td>75.1%</td>
                <td>4.9 mm</td>
                <td>0.20 ms</td>
              </tr>
              <tr>
                <th scope="row">NAPA, fine search</th>
                <td>89.6%</td>
                <td>5.3 mm</td>
                <td>0.26 ms</td>
              </tr>
            </tbody>
          </table>
        </div>
        <p>
          Times are for one desktop core. In a second test NAPA found 10% fewer
          tags than PhotonVision's default, but placed their corners more
          accurately. You can still choose the other detectors.
        </p>
      </div>
    </section>

    <section id="hardware" class="wrap columns">
      <h2>What you need</h2>
      <div class="hardware">
        <ul class="facts">
          <li>
            <b>Two identical global-shutter cameras</b> that take their images
            at the same moment, side by side on a stiff plate. About 20 cm apart
            did best in our simulations.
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
            <b>An IMU with raw gyro and accelerometer readings.</b> It is
            optional, but we recommend it. Robot code can send the readings of
            the IMU you already have.
          </li>
          <li>
            <b>Robot code in Java, C++ or Python.</b> The <code>PhotonVio</code>
            class gives a WPILib pose estimator the pose, its time and its
            uncertainty. It has no release yet, so for now you
            <a :href="docs + 'docs/contributing/building-photon.html'"
              >build PhotonLib yourself</a
            >.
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

    <section class="wrap columns">
      <h2>Built on PhotonVision</h2>
      <div>
        <p>
          <Wordmark /> is a project for the <i>FIRST</i>® Robotics Competition.
          It is built on PhotonVision, but not affiliated with or endorsed by
          it. The camera support, pipelines, web interface and PhotonLib are the
          work of the PhotonVision contributors. Object detection works as it
          does there.
        </p>
        <p>
          It is free under the GNU GPL v3. The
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
