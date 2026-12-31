<script setup lang="ts">
import Button from "./components/Button.vue";
import GridSection from "./components/GridSection.vue";

const docs = "https://that-otter-nav.readthedocs.io/en/latest/";
const repo = "https://github.com/That-OTTER-Nav/That-OTTER-Nav";

// Not "/images/": on GitHub Pages the site is in a folder
const images = import.meta.env.BASE_URL + "images/";

const navLinks = [
  { href: docs, label: "Documentation", icon: "fa-solid fa-book" },
  { href: repo, label: "GitHub", icon: "fab fa-github" },
];

const vioFeatures = [
  {
    icon: "fa-solid fa-location-arrow",
    title: "A Position Between Tags",
    description:
      "Two cameras follow the scene itself, so the robot knows where it is while no AprilTag is in view.",
  },
  {
    icon: "fa-solid fa-arrows-rotate",
    title: "No Wheels Involved",
    description:
      "Wheel slip and shoving don't affect it, because it never looks at the wheels.",
  },
  {
    icon: "fa-solid fa-compass",
    title: "Your Robot's IMU",
    description:
      "Robot code sends the gyro and accelerometer readings. They carry the estimate when the cameras see too little.",
  },
  {
    icon: "fa-solid fa-code",
    title: "Ready for a Pose Estimator",
    description:
      "PhotonVio gives Java and C++ robot code the pose, its time and how far to trust it.",
  },
];

const features = [
  {
    icon: "fa-solid fa-bolt",
    title: "NAPA Tag Detector",
    description:
      "Finds AprilTags with much less computing than the usual detector, which you can still choose.",
  },
  {
    icon: "fa-solid fa-chess-board",
    title: "Stereo and IMU Calibration",
    description:
      "Calibrate one camera, a pair, or a pair with its IMU in the browser.",
  },
  {
    icon: "fa-solid fa-brain",
    title: "Object Detection",
    description:
      "PhotonVision's game piece detection, on coprocessors with a supported NPU.",
  },
  {
    icon: "fa-solid fa-layer-group",
    title: "PhotonLib Compatible",
    description:
      "The same classes as PhotonVision's library, so existing robot code keeps working.",
  },
];

const fossFeatures = [
  {
    icon: "fa-solid fa-camera",
    title: "Built on PhotonVision",
    description:
      "Cameras, pipelines and PhotonLib are the work of the PhotonVision contributors. We are a separate project, not affiliated with them.",
  },
  {
    icon: "fa-solid fa-balance-scale",
    title: "GNU GPL v3",
    description:
      "The license lets you use, change and share the source code, and keeps it open.",
  },
  {
    icon: "fab fa-github",
    title: "Results You Can Check",
    description:
      "The benchmarks, the simulated matches and the code that scores them are public.",
  },
];
</script>

<template>
  <div id="page-wrapper" class="h-screen overflow-y-auto scroll-smooth">
    <header
      id="header"
      class="bg-[#000a11]/80 backdrop-blur-md flex items-center justify-between sticky top-0 w-full z-50 border-b border-zinc-700/50 px-4 md:px-8"
    >
      <a href="#" class="flex items-center gap-3 py-2 group">
        <img
          :src="images + 'otter.svg'"
          alt=""
          class="w-10 h-10 group-hover:scale-110 transition-transform duration-300"
        />
        <span class="font-bold text-xl hidden sm:block text-white">
          That OTTER Nav
        </span>
      </a>
      <div>
        <!-- Mobile menu button -->
        <button
          class="p-3 hover:bg-zinc-700/50 rounded-lg cursor-pointer flex md:!hidden transition-colors anchor/my-anchor"
          popovertarget="mobile-nav"
          aria-label="Open mobile navigation menu"
        >
          <i class="fa-solid fa-bars text-xl"></i>
        </button>

        <div class="relative">
          <div
            popover
            id="mobile-nav"
            class="bg-zinc-900/95 backdrop-blur-lg transition-opacity starting:open:opacity-0 open:opacity-100 opacity-0 duration-300 transition-discrete open:flex open:flex-col md:open:hidden items-center justify-center gap-2 anchored/my-anchor anchored-bottom-span-left overflow-clip p-2 rounded-b-2xl"
          >
            <a
              v-for="link in navLinks"
              :key="link.href"
              :href="link.href"
              class="flex items-center gap-3 px-6 py-4 text-xl text-white hover:text-brand-yellow transition-colors"
            >
              <i :class="link.icon"></i>
              {{ link.label }}
            </a>
          </div>
        </div>
      </div>

      <!-- Desktop nav -->
      <nav id="nav" class="hidden md:flex items-center gap-1">
        <a
          v-for="link in navLinks"
          :key="link.href"
          :href="link.href"
          class="flex items-center gap-2 px-4 py-2 rounded-lg hover:bg-zinc-700/50 hover:text-brand-yellow transition-all duration-200"
        >
          <i :class="[link.icon, 'text-sm opacity-70']"></i>
          {{ link.label }}
        </a>
      </nav>
    </header>

    <section
      class="flex flex-col min-h-[calc(100vh_-_56px)] md:justify-center items-center p-8 md:p-16 relative overflow-hidden"
    >
      <div
        class="flex justify-center md:justify-start flex-col md:flex-row items-start"
      >
        <span class="self-center md:self-initial mb-8 md:mb-0 md:me-12 shrink">
          <img
            :src="images + 'otter.svg'"
            alt="An otter's head above the water"
            class="w-40 md:w-80 max-w-none drop-shadow-2xl md:p-0 transition-transform duration-500"
          />
        </span>
        <header
          class="flex flex-col gap-6 items-center md:items-start justify-center text-center md:text-start"
        >
          <h2
            class="text-5xl md:text-6xl font-bold drop-shadow-lg font-heading"
          >
            That OTTER Nav
          </h2>
          <div
            class="text-xl md:text-2xl max-w-128 text-zinc-300 leading-relaxed"
          >
            Know where your robot is, even with no AprilTag in sight. Free
            vision and odometry software for the FIRST® Robotics Competition,
            built on PhotonVision.
          </div>
          <Button
            :href="docs + 'docs/quick-start/quick-install.html'"
            variant="primary"
            size="lg"
            class="self-center md:self-start rounded-xl"
          >
            Get Started
          </Button>
        </header>
      </div>
      <a
        href="#vio"
        class="absolute bottom-8 p-4 text-brand-yellow/70 hover:text-brand-yellow hover:translate-y-1 transition-all duration-300 animate-bounce"
      >
        <i class="fa-solid fa-chevron-down text-2xl"></i>
      </a>
    </section>

    <GridSection
      id="vio"
      description="Visual-inertial odometry follows the robot with two cameras side by side and an IMU. AprilTags place it on the field."
      :features="vioFeatures"
      :columns="2"
      show-scroll-indicator
      scroll-target="#results"
    >
      <template #title>
        It Swims <span class="text-brand-yellow">Between Tags</span>
      </template>
    </GridSection>

    <section
      id="results"
      class="relative flex flex-col lg:flex-row items-center justify-center gap-12 py-20 px-8 md:px-16 lg:px-28 bg-zinc-900"
    >
      <img
        :src="images + 'vio-status.png'"
        alt="The web interface shows the robot's position, its path from above and the cameras' speed"
        width="809"
        height="1547"
        loading="lazy"
        class="w-full max-w-xs h-auto rounded-xl shadow-2xl border border-zinc-700/50"
      />
      <div class="max-w-xl">
        <h2 class="text-4xl font-bold font-heading mb-6">
          101 Simulated Matches
        </h2>
        <table class="w-full text-left text-lg">
          <thead class="text-zinc-400">
            <tr>
              <th class="py-3 pr-4 font-medium">Position from</th>
              <th class="py-3 pr-4 font-medium">Median error</th>
              <th class="py-3 font-medium">1 in 10 worse than</th>
            </tr>
          </thead>
          <tbody>
            <tr class="border-t border-zinc-700 text-brand-yellow">
              <td class="py-3 pr-4">Gyro, tags and VIO</td>
              <td class="py-3 pr-4">2 cm</td>
              <td class="py-3">7 cm</td>
            </tr>
            <tr class="border-t border-zinc-700">
              <td class="py-3 pr-4">Gyro, tags and wheels</td>
              <td class="py-3 pr-4">16 cm</td>
              <td class="py-3">65 cm</td>
            </tr>
          </tbody>
        </table>
        <p class="mt-6 text-zinc-300">
          These are simulations, computed on a desktop. It has not driven on a
          real robot yet, so test it on yours.
        </p>
        <Button
          :href="docs + 'docs/vio/performance.html'"
          variant="primary"
          class="mt-8"
        >
          All Results
        </Button>
      </div>
    </section>

    <GridSection
      id="features"
      description="Everything else you need from a vision coprocessor is here too, set up in a browser."
      :features="features"
      :columns="2"
    >
      <template #title>
        And the Rest of the <span class="text-brand-yellow">Raft</span>
      </template>
    </GridSection>

    <GridSection
      id="foss"
      description="Free to use, read and change."
      :features="fossFeatures"
      :columns="3"
      reverse-cards
    >
      <template #title>
        Open <span class="text-brand-yellow">Source</span>
      </template>
    </GridSection>

    <footer id="footer" class="py-12 px-8 bg-zinc-800 border-t border-zinc-700">
      <div
        class="max-w-6xl mx-auto flex flex-col md:flex-row items-center justify-between gap-8"
      >
        <div class="flex items-center gap-4">
          <img
            :src="images + 'otter.svg'"
            class="w-12 h-12 hover:scale-110 transition-transform duration-300"
            alt=""
          />
          <span class="font-semibold text-lg">That OTTER Nav</span>
        </div>
        <div class="flex gap-6">
          <a
            v-for="link in navLinks"
            :key="link.href"
            :href="link.href"
            class="text-zinc-400 hover:text-brand-yellow transition-colors"
            :aria-label="link.label"
          >
            <i :class="[link.icon, 'text-2xl']"></i>
          </a>
        </div>
        <p class="text-sm text-zinc-400">
          GPL v3. Uses work of the PhotonVision contributors, and NAPA by
          Zachary Wilson.
        </p>
      </div>
    </footer>
  </div>
</template>
