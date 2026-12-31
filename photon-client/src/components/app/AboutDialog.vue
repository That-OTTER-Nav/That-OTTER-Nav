<script setup lang="ts">
import { useSettingsStore } from "@/stores/settings/GeneralSettingsStore";

const show = defineModel<boolean>({ required: true });

// The words behind the letters, the letter itself split off to highlight it. The hyphens don't break
const acronym = [
  ["O", "ptical"],
  ["T", "racking and"],
  ["T", "ag‑based"],
  ["E", "stimation for"],
  ["R", "eal‑time Nav"]
];
</script>

<template>
  <v-dialog v-model="show" width="560" dark>
    <v-card color="surface" flat>
      <v-card-text class="text-center">
        <img class="about-logo" src="@/assets/images/logoLarge.svg" alt="That OTTER Nav" />
        <p class="mt-4 acronym">
          <span v-for="([letter, rest], i) in acronym" :key="i"
            ><span class="letter">{{ letter }}</span
            >{{ rest }}{{ i < acronym.length - 1 ? " " : "" }}</span
          >
        </p>
        <p class="mt-1">Version {{ useSettingsStore().general.version || "unknown" }}</p>
      </v-card-text>
      <v-card-text class="pt-0">
        <p>
          That OTTER Nav is built on
          <a href="https://photonvision.org" target="_blank" rel="noopener">PhotonVision</a>, the computer vision
          software for the <i>FIRST</i> Robotics Competition, and would not exist without the work of its
          <a href="https://github.com/PhotonVision/photonvision/graphs/contributors" target="_blank" rel="noopener"
            >contributors</a
          >. Cameras, pipelines, calibration and PhotonLib come from PhotonVision; That OTTER Nav adds visual-inertial
          odometry.
        </p>
        <p class="mt-3">
          AprilTags are found by
          <a href="https://github.com/zwatx/NAPA" target="_blank" rel="noopener">NAPA</a>, Copyright (c) 2026 Zachary
          Wilson, or by the AprilTag library, as each pipeline's settings say. VIO can use
          <a href="https://github.com/verlab/accelerated_features" target="_blank" rel="noopener">XFeat</a>, which runs
          on the NPU with <a href="https://github.com/ruisv/rcdl" target="_blank" rel="noopener">RCDL</a>; both are
          under the Apache License 2.0.
        </p>
        <p class="mt-3">
          That OTTER Nav is a separate project, not affiliated with or endorsed by PhotonVision. Please don't ask the
          PhotonVision team for help with it.
        </p>
        <p class="mt-3">
          All are free software under the
          <a href="https://www.gnu.org/licenses/gpl-3.0.html" target="_blank" rel="noopener"
            >GNU General Public License v3</a
          >.
        </p>
      </v-card-text>
      <v-card-actions class="pa-5 pt-0">
        <v-spacer />
        <v-btn color="buttonActive" variant="elevated" class="text-black" @click="show = false">Close</v-btn>
      </v-card-actions>
    </v-card>
  </v-dialog>
</template>

<style scoped>
.about-logo {
  width: 100%;
  max-height: 120px;
  object-fit: contain;
}

.acronym {
  font-size: 1.2rem;
  text-wrap: balance;
  color: rgba(255, 255, 255, 0.75);
}

.letter {
  color: white;
  font-weight: bold;
}

a {
  color: rgb(var(--v-theme-buttonActive));
}
</style>
