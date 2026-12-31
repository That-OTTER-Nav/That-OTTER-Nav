<script setup lang="ts">
import DepthChart from "./components/DepthChart.vue";
import Wordmark from "./components/Wordmark.vue";
import matches from "./data/matches.json";

const docs = "https://that-otter-nav.readthedocs.io/en/latest/";
const repo = "https://github.com/That-OTTER-Nav/That-OTTER-Nav";
const bench = repo + "/blob/main/devTools/bench/";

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
                  <td>64.6 cm</td>
                  <td>22.8 cm</td>
                </tr>
                <tr>
                  <th scope="row">Gyro, tags and VIO</th>
                  <td>2.3 cm</td>
                  <td>7.0 cm</td>
                  <td>4.4 cm</td>
                </tr>
              </tbody>
            </table>
          </div>
          <p>
            VIO was closer in 95 of the 101 matches. Its largest error was 70.4
            cm, against 167.7 cm with wheels. In the ten matches with hard
            collisions, opponents ram the robot 3 to 8 times.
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
                <th scope="row">Cameras covered for 1 second</th>
                <td>The wheels carry on without tags.</td>
                <td>
                  The IMU carries on. In our test the error was 4.7 cm, against
                  3.6 cm with nothing covered.
                </td>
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
      <h2>On real recordings</h2>
      <div>
        <p>
          These are public recordings from research, with cameras and an IMU but
          no FRC robot. ORB-SLAM3 and BASALT are research systems that do the
          same job. In the first two rows, their figures are the published ones.
        </p>
        <div class="scroll">
          <table>
            <thead>
              <tr>
                <th scope="col">Recording</th>
                <th scope="col">Our VIO</th>
                <th scope="col">ORB-SLAM3</th>
                <th scope="col">BASALT</th>
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Drone, 8 flights</th>
                <td>5.5 cm</td>
                <td>3.9 cm</td>
                <td>5.8 cm</td>
              </tr>
              <tr>
                <th scope="row">Hand-held in one room</th>
                <td>2.0 cm</td>
                <td>1.0 cm</td>
                <td>8.2 cm</td>
              </tr>
              <tr>
                <th scope="row">Cart and scooter, 80 to 239 m</th>
                <td>35 cm</td>
                <td class="none">No result</td>
                <td>68 cm</td>
              </tr>
              <tr>
                <th scope="row">Walks of 150 m, no tags</th>
                <td>95 cm</td>
                <td class="none">No result</td>
                <td class="none">No result</td>
              </tr>
              <tr>
                <th scope="row">The same walks, with AprilTags</th>
                <td>13.9 cm</td>
                <td class="none">No result</td>
                <td class="none">No result</td>
              </tr>
            </tbody>
          </table>
        </div>
        <p>
          ORB-SLAM3 was more accurate on both recordings we can compare. In 112
          simulated matches without tags, using its drone settings, it lost
          track in 31. Our VIO lost track in 1 and BASALT in none.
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
          <b>Without tags, the error grows with distance.</b> On the 150 m walks
          it averaged 95 cm.
        </li>
        <li>
          <b>Darkness together with violent motion is the weak spot.</b> One
          drone flight like that had an error of 49 cm.
        </li>
        <li>
          <b>A Quest 3 headset was more accurate without tags.</b> In a study of
          a person walking in a room, it was 2.6 cm off and our VIO 4.3 cm.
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
          Times are for one desktop core. On another recording, with tags drawn
          into the images, NAPA found 10% fewer tags than PhotonVision's default
          and placed their corners more accurately. You can still choose the
          other detectors.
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
            <b>A coprocessor about as fast as an Orange Pi 5.</b> From desktop
            timings, we estimate 9 to 19 ms of computing there for each pair of
            images at 752x480.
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
          <Wordmark /> is a separate project for the <i>FIRST</i>® Robotics
          Competition. It is built on PhotonVision, but not affiliated with or
          endorsed by it. The camera support, pipelines, web interface and
          PhotonLib are the work of the PhotonVision contributors. Object
          detection works as it does there.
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
