<script setup lang="ts">
import { computed } from "vue";
import { useTheme } from "vuetify";
import { degreesFromAxis } from "@/lib/VioUtils";
import { useVioStore } from "@/stores/VioStore";

/** Farther than this from what the mounting says, one of the two is wrong (deg) */
const SUSPICIOUS = 5;

const theme = useTheme();
const vio = useVioStore();

const active = computed(() => vio.status?.activity === "LEVEL_CALIBRATION");
const progress = computed(() => vio.status?.level);
const saved = computed(() => vio.settings?.level);
const shown = computed(() => (active.value ? (progress.value?.ok ? progress.value : undefined) : saved.value));
const suspicious = computed(() => (shown.value?.mountingDeg ?? 0) > SUSPICIOUS);
/** Without the camera's angles to compare with: most IMUs sit square on the robot */
const askew = computed(() => (shown.value && shown.value.mountingDeg === null ? degreesFromAxis(shown.value.up) : 0));
const usesImu = computed(() => vio.settings?.mode === "CAMERAS_AND_IMU");
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title>Level Calibration</v-card-title>
    <v-card-text class="pt-0">
      <div class="pb-2">
        Finds out which way is up on the robot, and remembers it. VIO needs that if it ever has to start while the robot
        drives, during a match for instance. Do it last, before you compete.
      </div>
      <template v-if="active">
        <div class="py-2">
          Leave the robot standing on a level floor for a few seconds. If it cannot stand still, drive it around on the
          floor for 20 seconds.
        </div>
        <v-progress-linear
          :model-value="100 * (progress?.progress ?? 0)"
          :color="progress?.ok ? 'success' : 'primary'"
          height="8"
          rounded
          aria-label="Level calibration"
        />
        <v-alert
          class="my-3"
          density="compact"
          :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
          :color="progress?.ok ? 'success' : 'info'"
          :text="
            progress?.ok
              ? progress.atRest
                ? 'Done.'
                : 'There is a result. Standing still gives a better one.'
              : progress?.problem || 'Waiting for images and IMU readings.'
          "
          data-testid="vio-level-hint"
        />
      </template>
      <v-table v-if="shown" density="compact" data-testid="vio-level-result">
        <tbody>
          <tr>
            <td>Found</td>
            <td class="number">{{ shown.atRest ? "standing still" : "while driving" }}</td>
          </tr>
          <tr>
            <td>Tilting meanwhile</td>
            <td class="number">{{ shown.spreadDeg.toFixed(2) }}°</td>
          </tr>
          <tr v-if="shown.mountingDeg !== null">
            <td>Away from the camera's angles on the robot</td>
            <td class="number">{{ shown.mountingDeg.toFixed(1) }}°</td>
          </tr>
        </tbody>
      </v-table>
      <v-alert
        v-if="suspicious"
        class="mt-3"
        density="compact"
        :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
        color="warning"
        text="That is a lot. Check the angles of Left Camera on the Robot, and that the robot stood level."
      />
      <v-alert
        v-if="askew > SUSPICIOUS"
        class="mt-3"
        density="compact"
        :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
        color="warning"
        :text="`Either the IMU sits ${askew.toFixed(0)}° askew on the robot, or the robot stood on a slope. If it was a slope, calibrate again on a level floor.`"
      />
      <v-btn
        v-if="!active"
        class="mt-3"
        block
        size="small"
        color="buttonActive"
        prepend-icon="mdi-flag-outline"
        :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
        :disabled="vio.unavailable !== null || vio.calibrating || !vio.settings?.stereo || !usesImu"
        @click="vio.post('calibration/level/start')"
        >{{ saved ? "Calibrate Again" : "Start Calibration" }}</v-btn
      >
      <div v-if="!active && !vio.settings?.stereo" class="pt-2 text-caption">Do the stereo calibration first.</div>
      <div v-if="active" class="d-flex pt-3">
        <v-col cols="6" class="pa-0 pr-2">
          <v-btn
            block
            size="small"
            color="buttonActive"
            prepend-icon="mdi-flag-checkered"
            :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
            :disabled="!progress?.ok"
            @click="vio.post('calibration/level/finish')"
            >Finish Calibration</v-btn
          >
        </v-col>
        <v-col cols="6" class="pa-0 pl-2">
          <v-btn
            block
            size="small"
            color="error"
            prepend-icon="mdi-flag-off-outline"
            :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
            @click="vio.post('calibration/cancel')"
            >Cancel Calibration</v-btn
          >
        </v-col>
      </div>
    </v-card-text>
  </v-card>
</template>

<style scoped>
.number {
  text-align: right;
  font-variant-numeric: tabular-nums;
}
.v-table {
  background: transparent;
}
</style>
