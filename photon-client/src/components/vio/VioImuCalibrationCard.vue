<script setup lang="ts">
import { computed } from "vue";
import { useTheme } from "vuetify";
import { useVioStore } from "@/stores/VioStore";

/** Turning about each axis that makes for a reliable result (deg) */
const ENOUGH_TURNING = 180;

const theme = useTheme();
const vio = useVioStore();

const active = computed(() => vio.status?.activity === "IMU_CALIBRATION");
const progress = computed(() => vio.status?.imu);
const result = computed(() => vio.settings?.imuCalibration);
const angles = computed(() => (active.value ? progress.value?.mount : vio.settings?.imuToCamera));
const numbers = computed(() => (active.value ? (progress.value?.ok ? progress.value : undefined) : result.value));

const axes = computed(() =>
  ["Nod up and down", "Turn left and right", "Tilt side to side"].map((name, i) => {
    const turned = progress.value?.turnedDeg?.[i] ?? 0;
    return { name, turned, percent: Math.min(100, (100 * turned) / ENOUGH_TURNING) };
  })
);
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title>IMU Calibration</v-card-title>
    <v-card-text class="pt-0">
      <div class="pb-2">
        Finds how the left camera is turned against the IMU, and how much later the images arrive than the IMU's
        readings. The cameras and the IMU have to move as one, so turn the whole robot, or the plate they are mounted
        on. Skip it if you did the Stereo Calibration as a Recording with the IMU, which finds the same.
      </div>
      <template v-if="active">
        <div class="py-2">
          Turn it back and forth about all three directions, at a steady pace, facing something with detail.
        </div>
        <div v-for="axis in axes" :key="axis.name" class="py-1">
          <div class="d-flex justify-space-between">
            <span>{{ axis.name }}</span
            ><span class="number">{{ axis.turned.toFixed(0) }}°</span>
          </div>
          <v-progress-linear
            :model-value="axis.percent"
            :color="axis.percent >= 100 ? 'success' : 'primary'"
            height="8"
            rounded
            :aria-label="axis.name"
          />
        </div>
        <v-alert
          class="my-3"
          density="compact"
          :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
          :color="progress?.ok ? 'success' : 'info'"
          :text="
            progress?.ok
              ? 'There is a result. It gets better until all three bars are full.'
              : progress?.problem || 'Waiting for images and IMU readings.'
          "
          data-testid="vio-imu-hint"
        />
      </template>
      <v-table v-if="numbers && angles" density="compact" data-testid="vio-imu-result">
        <tbody>
          <tr>
            <td>Camera on the IMU: roll, pitch, yaw</td>
            <td class="number">
              {{ angles.rollDeg.toFixed(2) }}°, {{ angles.pitchDeg.toFixed(2) }}°, {{ angles.yawDeg.toFixed(2) }}°
            </td>
          </tr>
          <tr>
            <td>Repeatability of the angles</td>
            <td class="number">± {{ numbers.rotationSigmaDeg.toFixed(2) }}°</td>
          </tr>
          <tr>
            <td>Added to the images' time</td>
            <td class="number">
              {{ numbers.timeOffsetMs.toFixed(1) }} ± {{ numbers.timeOffsetSigmaMs.toFixed(1) }} ms
            </td>
          </tr>
          <tr v-if="numbers.residualDegPerSec">
            <td>Left over between camera and gyro</td>
            <td class="number">{{ numbers.residualDegPerSec.toFixed(2) }}°/s</td>
          </tr>
        </tbody>
      </v-table>
      <v-btn
        v-if="!active"
        class="mt-3"
        block
        size="small"
        color="buttonActive"
        prepend-icon="mdi-flag-outline"
        :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
        :disabled="vio.unavailable !== null || vio.calibrating || !vio.settings?.stereo"
        @click="vio.post('calibration/imu/start')"
        >{{ result ? "Calibrate Again" : "Start Calibration" }}</v-btn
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
            @click="vio.post('calibration/imu/finish')"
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
