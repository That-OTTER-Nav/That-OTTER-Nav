<script setup lang="ts">
import { computed, ref } from "vue";
import { useTheme } from "vuetify";
import PvSelect from "@/components/common/pv-select.vue";
import VioBoardInput from "@/components/vio/VioBoardInput.vue";
import VioRecordingCalibration from "@/components/vio/VioRecordingCalibration.vue";
import VioSnapshotCalibration from "@/components/vio/VioSnapshotCalibration.vue";
import { useVioStore } from "@/stores/VioStore";
import { CalibrationBoardTypes } from "@/types/SettingTypes";

enum Type {
  Snapshots,
  Recording
}

const theme = useTheme();
const vio = useVioStore();

const running = computed(() => {
  if (vio.status?.activity === "STEREO_CALIBRATION") return Type.Snapshots;
  if (vio.status?.activity === "RIG_CALIBRATION") return Type.Recording;
  return null;
});
const chosen = ref(Type.Snapshots);
const type = computed({ get: () => running.value ?? chosen.value, set: (t) => (chosen.value = t) });
const usesImu = computed(() => vio.settings?.mode === "CAMERAS_AND_IMU");
const types = computed(() => [
  "Snapshots: cameras only",
  usesImu.value ? "Recording: cameras and IMU" : "Recording: cameras only"
]);
const about = computed(() => {
  if (type.value === Type.Snapshots) {
    return [
      { name: "Finds", text: "How the right camera sits next to the left one. It also refines both lenses for VIO." },
      { name: "How", text: "The robot stands still. You move the board and take about 20 pictures." },
      { name: "Board", text: "Any type." },
      { name: "Use it", text: "For the most careful stereo calibration, and whenever a camera has moved." }
    ];
  }
  if (usesImu.value) {
    return [
      {
        name: "Finds",
        text:
          "How the right camera sits next to the left one, where the left camera sits on the IMU and how it is " +
          "turned, and the delay between the two. It does not refine the lenses."
      },
      { name: "How", text: "The board stays fixed. You move the robot in front of it for about 30 seconds." },
      { name: "Board", text: "ChArUco only." },
      {
        name: "Use it",
        text:
          "When the IMU or a camera has moved, or you cannot measure the distance between them. It replaces the IMU " +
          "Calibration. It also replaces the stereo result, so for the best of both, do Snapshots after it."
      }
    ];
  }
  return [
    { name: "Finds", text: "How the right camera sits next to the left one. It does not refine the lenses." },
    { name: "How", text: "The board stays fixed. You move the cameras in front of it for about 30 seconds." },
    { name: "Board", text: "ChArUco only." },
    { name: "Use it", text: "For a quick calibration. Snapshots take longer, but refine the lenses too." }
  ];
});

const wrongBoard = computed(
  () => type.value === Type.Recording && vio.board.boardType !== CalibrationBoardTypes.Charuco
);
const start = () => vio.post(`calibration/${type.value === Type.Snapshots ? "stereo" : "rig"}/start`, vio.board);

const result = computed(() => vio.settings?.stereo);
const quality = computed(() => {
  const e = result.value?.rowErrorPixels ?? 0;
  if (e < 0.5) return { text: "Good", color: "success" };
  if (e < 1) return { text: "Usable, but worth repeating", color: "warning" };
  return { text: "Poor: repeat it", color: "error" };
});
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title>Stereo Calibration</v-card-title>
    <v-card-text class="pt-0">
      <div class="pb-2">
        VIO measures distances with both cameras, so it has to know exactly how they sit next to each other. There are
        two ways to find out. Calibrate each camera by itself on the Camera page first, at the resolution you use here.
      </div>
      <pv-select
        v-model="type"
        label="Type"
        tooltip="How the calibration is done, and what it finds"
        :select-cols="8"
        :items="types"
        :disabled="vio.calibrating"
      />
      <v-table class="about py-2" density="compact" data-testid="vio-stereo-about">
        <tbody>
          <tr v-for="row in about" :key="row.name">
            <td class="font-weight-bold">{{ row.name }}</td>
            <td>{{ row.text }}</td>
          </tr>
        </tbody>
      </v-table>

      <vio-snapshot-calibration v-if="running === Type.Snapshots" />
      <vio-recording-calibration v-else-if="running === Type.Recording" />
      <template v-else>
        <template v-if="result">
          <v-card-subtitle class="pl-0 pt-2 opacity-100">Current Result</v-card-subtitle>
          <v-table density="compact" data-testid="vio-stereo-result">
            <tbody>
              <tr>
                <td>Distance between the cameras</td>
                <td class="number">{{ (1000 * result.baselineMeters).toFixed(1) }} mm</td>
              </tr>
              <tr v-if="result.snapshots">
                <td>
                  Row error
                  <v-chip
                    class="ml-2"
                    size="small"
                    label
                    :color="quality.color"
                    :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
                    >{{ quality.text }}</v-chip
                  >
                </td>
                <td class="number">{{ result.rowErrorPixels.toFixed(2) }} px</td>
              </tr>
              <tr v-if="result.snapshots">
                <td>Reprojection error</td>
                <td class="number">{{ result.rmsPixels.toFixed(2) }} px</td>
              </tr>
              <tr>
                <td>Resolution</td>
                <td class="number">{{ result.width }}x{{ result.height }}</td>
              </tr>
              <tr v-if="result.snapshots">
                <td>Snapshots used</td>
                <td class="number">
                  {{ result.snapshots
                  }}<template v-if="result.taken > result.snapshots"> of {{ result.taken }}</template>
                </td>
              </tr>
            </tbody>
          </v-table>
        </template>
        <vio-board-input />
        <div v-if="wrongBoard" class="pt-2 text-caption">Recording needs a ChArUco board.</div>
        <v-btn
          class="mt-3"
          block
          size="small"
          color="buttonActive"
          prepend-icon="mdi-flag-outline"
          :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
          :disabled="vio.unavailable !== null || vio.calibrating || wrongBoard"
          @click="start"
          >{{ type === Type.Recording ? "Start Recording" : "Start Calibration" }}</v-btn
        >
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
.about td {
  height: auto !important;
  border: none !important;
  padding: 2px 12px 2px 0 !important;
  vertical-align: top;
}
</style>
