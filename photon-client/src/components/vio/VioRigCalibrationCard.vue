<script setup lang="ts">
import { computed } from "vue";
import { useTheme } from "vuetify";
import PhotonCameraStream from "@/components/app/photon-camera-stream.vue";
import VioBoardInput from "@/components/vio/VioBoardInput.vue";
import { useVioStore } from "@/stores/VioStore";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";
import { CalibrationBoardTypes } from "@/types/SettingTypes";

/** What makes for a good result. The server also solves with less. */
const GOALS = { views: 300, stereoViews: 20, turnedDeg: 360 };

const theme = useTheme();
const vio = useVioStore();

const active = computed(() => vio.status?.activity === "RIG_CALIBRATION");
const rig = computed(() => vio.status?.rig);
const state = computed(() => rig.value?.state ?? "RECORDING");
const usesImu = computed(() => vio.settings?.mode === "CAMERAS_AND_IMU");
const charuco = computed(() => vio.board.boardType === CalibrationBoardTypes.Charuco);
const button = computed(() => (theme.global.current.value.dark ? "outlined" : "elevated"));
const cameras = computed(() => {
  const all = useCameraSettingsStore().cameras;
  return [vio.settings?.leftCamera, vio.settings?.rightCamera].flatMap((n) => (n && all[n] ? [all[n]] : []));
});

const steps = computed(() => {
  const r = rig.value;
  const out = [
    { name: "Places both cameras saw the board from", value: r?.stereoViews ?? 0, goal: GOALS.stereoViews, unit: "" }
  ];
  if (r?.usesImu) {
    out.push({ name: "Images for the IMU", value: r.views ?? 0, goal: GOALS.views, unit: "" });
    ["x", "y", "z"].forEach((axis, i) =>
      out.push({
        name: `Turned about the IMU's ${axis} axis`,
        value: r.turnedDeg?.[i] ?? 0,
        goal: GOALS.turnedDeg,
        unit: "°"
      })
    );
  }
  return out;
});

const hint = computed(() => {
  const r = rig.value;
  if (state.value === "SOLVING") return { color: "info", text: "Calculating. This can take a minute." };
  if (state.value === "FAILED") return { color: "error", text: r?.message };
  if (state.value === "DONE") {
    return r?.message
      ? { color: "warning", text: `Only part of it was found. ${r.message}` }
      : { color: "success", text: "Check that the numbers fit the robot, then use them." };
  }
  if (r?.seconds === undefined) return { color: "info", text: "Waiting for images." };
  if (!r.leftUsable || !r.rightUsable) {
    const side = r.leftUsable ? "The right camera does" : r.rightUsable ? "The left camera does" : "The cameras do";
    return { color: "info", text: `${side} not see enough of the board.` };
  }
  if (r.usesImu && !r.imuReadings) return { color: "warning", text: "No IMU readings are coming." };
  if (steps.value.every((s) => s.value >= s.goal)) return { color: "success", text: "That is enough." };
  return { color: "info", text: "Keep moving: tilt, turn and shift the robot." };
});

const results = computed(() => {
  const { stereo, imu } = rig.value ?? {};
  const rows: { name: string; value: string; sigma: string }[] = [];
  if (stereo) {
    rows.push({
      name: "Distance between the cameras",
      value: `${(1000 * stereo.baselineMeters).toFixed(1)} mm`,
      sigma: `± ${(1000 * stereo.positionSigma[1]).toFixed(1)} mm`
    });
    rows.push({ name: "Row error", value: `${stereo.rowErrorPixels.toFixed(2)} px`, sigma: "" });
  }
  if (imu) {
    const m = imu.imuToCamera;
    const c = imu.calibration;
    [m.x, m.y, m.z].forEach((v, i) =>
      rows.push({
        name: `Camera on the IMU: ${["forward", "left", "up"][i]}`,
        value: `${(1000 * v).toFixed(0)} mm`,
        sigma: imu.measured[i]
          ? `± ${(1000 * (c.positionSigmaMeters?.[i] ?? 0)).toFixed(0)} mm`
          : "not measured, kept as it was"
      })
    );
    rows.push({
      name: "Camera on the IMU: roll, pitch, yaw",
      value: [m.rollDeg, m.pitchDeg, m.yawDeg].map((v) => `${v.toFixed(2)}°`).join(", "),
      sigma: `± ${c.rotationSigmaDeg.toFixed(2)}°`
    });
    rows.push({
      name: "Added to the images' time",
      value: `${c.timeOffsetMs.toFixed(1)} ms`,
      sigma: `± ${c.timeOffsetSigmaMs.toFixed(1)} ms`
    });
  }
  return rows;
});
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title>Rig Calibration</v-card-title>
    <v-card-text class="pt-0">
      <div class="pb-2">
        <template v-if="usesImu">
          Does the stereo and the IMU calibration in one go, and measures how far the camera is from the IMU, so you
          don't have to.
        </template>
        <template v-else>The stereo calibration from one recording, without taking snapshots.</template>
        It needs a ChArUco board. Calibrate each camera by itself on the Camera page first.
      </div>

      <template v-if="!active">
        <vio-board-input />
        <div v-if="!charuco" class="pt-2 text-caption">Only a ChArUco board works here.</div>
        <v-btn
          class="mt-3"
          block
          size="small"
          color="buttonActive"
          prepend-icon="mdi-flag-outline"
          :variant="button"
          :disabled="vio.unavailable !== null || vio.calibrating || !charuco"
          @click="vio.post('calibration/rig/start', vio.board)"
          >Start Recording</v-btn
        >
      </template>

      <template v-else>
        <div v-if="state === 'RECORDING'" class="py-2">
          Fix the board in place, 0.5 to 1 m away. For about 30 seconds, tilt, turn and shift the robot (or the cameras
          and the IMU together, on the part that holds them), smoothly but briskly. Keep the board in both images.
        </div>
        <v-row v-if="state === 'RECORDING'" no-gutters>
          <v-col v-for="(camera, i) in cameras" :key="camera.uniqueName" cols="6" :class="i ? 'pl-1' : 'pr-1'">
            <photon-camera-stream
              :id="`vio-rig-stream-${i}`"
              :camera-settings="camera"
              stream-type="Processed"
              style="width: 100%"
            />
          </v-col>
        </v-row>
        <v-alert
          class="my-3"
          density="compact"
          :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
          :color="hint.color"
          :text="hint.text"
          data-testid="vio-rig-hint"
        />
        <template v-if="state === 'RECORDING'">
          <div v-for="step in steps" :key="step.name" class="py-1">
            <div class="d-flex justify-space-between">
              <span>{{ step.name }}</span
              ><span class="number">{{ step.value.toFixed(0) }}{{ step.unit }}</span>
            </div>
            <v-progress-linear
              :model-value="Math.min(100, (100 * step.value) / step.goal)"
              :color="step.value >= step.goal ? 'success' : 'primary'"
              height="8"
              rounded
              :aria-label="step.name"
            />
          </div>
        </template>
        <v-table v-if="state === 'DONE'" density="compact" data-testid="vio-rig-result">
          <tbody>
            <tr v-for="row in results" :key="row.name">
              <td>{{ row.name }}</td>
              <td class="number">{{ row.value }}</td>
              <td class="number">{{ row.sigma }}</td>
            </tr>
          </tbody>
        </v-table>
        <div class="d-flex pt-3">
          <v-col v-if="state === 'RECORDING' || state === 'DONE'" cols="6" class="pa-0 pr-2">
            <v-btn
              v-if="state === 'RECORDING'"
              block
              size="small"
              color="buttonActive"
              prepend-icon="mdi-flag-checkered"
              :variant="button"
              :disabled="rig?.seconds === undefined"
              @click="vio.post('calibration/rig/finish')"
              >Finish Recording</v-btn
            >
            <v-btn
              v-else
              block
              size="small"
              color="buttonActive"
              prepend-icon="mdi-check"
              :variant="button"
              @click="vio.post('calibration/rig/apply')"
              >Use These Values</v-btn
            >
          </v-col>
          <v-col class="pa-0">
            <v-btn
              block
              size="small"
              color="error"
              prepend-icon="mdi-flag-off-outline"
              :variant="button"
              @click="vio.post('calibration/cancel')"
              >{{ state === "DONE" || state === "FAILED" ? "Discard" : "Cancel Calibration" }}</v-btn
            >
          </v-col>
        </div>
      </template>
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
