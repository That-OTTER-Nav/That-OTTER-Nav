<script setup lang="ts">
import { computed, reactive } from "vue";
import { useTheme } from "vuetify";
import PvSelect from "@/components/common/pv-select.vue";
import PvSwitch from "@/components/common/pv-switch.vue";
import PvNumberInput from "@/components/common/pv-number-input.vue";
import PhotonCameraStream from "@/components/app/photon-camera-stream.vue";
import { useVioStore, type VioCalibrationBoard } from "@/stores/VioStore";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";
import { CalibrationBoardTypes, CalibrationTagFamilies } from "@/types/SettingTypes";

const theme = useTheme();
const vio = useVioStore();

const board = reactive<VioCalibrationBoard>({
  patternWidth: 8,
  patternHeight: 8,
  squareSizeIn: 1,
  markerSizeIn: 0.75,
  boardType: CalibrationBoardTypes.Charuco,
  tagFamily: CalibrationTagFamilies.Dict_4X4_1000,
  useOldPattern: false
});

const active = computed(() => vio.status?.activity === "STEREO_CALIBRATION");
const progress = computed(() => vio.status?.stereo);
const result = computed(() => vio.settings?.stereo);
const enough = computed(() => (progress.value?.snapshots ?? 0) >= (progress.value?.minSnapshots ?? Infinity));
const cameras = computed(() => {
  const all = useCameraSettingsStore().cameras;
  return [vio.settings?.leftCamera, vio.settings?.rightCamera].flatMap((n) => (n && all[n] ? [all[n]] : []));
});

const hint = computed(() => {
  const p = progress.value;
  if (p?.commonCorners === undefined) return "Waiting for images.";
  if (p.commonCorners < 8) return "Hold the board where both cameras see it.";
  if (!p.steady) return "Hold the board still.";
  if (p.waiting) return "Taking the snapshot.";
  return "Ready for a snapshot.";
});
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
        Finds how the right camera sits next to the left one. Calibrate each camera by itself on the Camera page first,
        at the resolution you use here, and repeat this whenever a camera moves.
      </div>
      <v-table v-if="result && !active" density="compact" data-testid="vio-stereo-result">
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
            <td class="number">{{ result.snapshots }}</td>
          </tr>
        </tbody>
      </v-table>

      <template v-if="!active">
        <v-card-subtitle class="pl-0 pt-4 opacity-100">Calibration Board</v-card-subtitle>
        <pv-select
          v-model="board.boardType"
          label="Board Type"
          tooltip="ChArUco boards also work when a camera sees only part of them"
          :select-cols="8"
          :items="['Chessboard', 'ChArUco']"
        />
        <pv-select
          v-if="board.boardType === CalibrationBoardTypes.Charuco"
          v-model="board.tagFamily"
          label="Tag Family"
          tooltip="Dictionary of ArUco markers on the ChArUco board"
          :select-cols="8"
          :items="['Dict_4X4_1000', 'Dict_5X5_1000', 'Dict_6X6_1000', 'Dict_7X7_1000']"
        />
        <pv-number-input
          v-model="board.squareSizeIn"
          label="Pattern Spacing (in)"
          tooltip="Measure it on the print: it sets the scale of everything VIO measures"
          :label-cols="4"
          :step="0.01"
        />
        <pv-number-input
          v-if="board.boardType === CalibrationBoardTypes.Charuco"
          v-model="board.markerSizeIn"
          label="Marker Size (in)"
          tooltip="Size of the markers, smaller than the pattern spacing"
          :label-cols="4"
          :step="0.01"
        />
        <pv-number-input
          v-model="board.patternWidth"
          label="Board Width (squares)"
          tooltip="Width of the board in squares"
          :label-cols="4"
        />
        <pv-number-input
          v-model="board.patternHeight"
          label="Board Height (squares)"
          tooltip="Height of the board in squares"
          :label-cols="4"
        />
        <pv-switch
          v-if="board.boardType === CalibrationBoardTypes.Charuco"
          v-model="board.useOldPattern"
          label="Old OpenCV Pattern"
          tooltip="For boards made with an old version of OpenCV"
          :switch-cols="8"
        />
        <v-btn
          class="mt-3"
          block
          size="small"
          color="buttonActive"
          prepend-icon="mdi-flag-outline"
          :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
          :disabled="vio.unavailable !== null || vio.calibrating"
          @click="vio.post('calibration/stereo/start', board)"
          >{{ result ? "Calibrate Again" : "Start Calibration" }}</v-btn
        >
      </template>

      <template v-else>
        <v-row no-gutters>
          <v-col v-for="(camera, i) in cameras" :key="camera.uniqueName" cols="6" :class="i ? 'pl-1' : 'pr-1'">
            <photon-camera-stream
              :id="`vio-stream-${i}`"
              :camera-settings="camera"
              stream-type="Processed"
              style="width: 100%"
            />
          </v-col>
        </v-row>
        <v-alert
          class="mt-3"
          density="compact"
          :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
          :color="progress?.usable ? 'success' : 'info'"
          :text="hint"
          data-testid="vio-stereo-hint"
        />
        <div class="py-3">
          Corners seen: {{ progress?.leftCorners ?? 0 }} left, {{ progress?.rightCorners ?? 0 }} right,
          {{ progress?.commonCorners ?? 0 }} in both. Between snapshots, move the board to another part of the images,
          tilt it, and change its distance.
        </div>
        <div class="d-flex justify-center pb-3">
          <v-chip
            label
            :color="enough ? 'success' : undefined"
            :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
            data-testid="vio-stereo-count"
            >Snapshots: {{ progress?.snapshots ?? 0 }} of at least {{ progress?.minSnapshots ?? 0 }}</v-chip
          >
        </div>
        <div class="d-flex">
          <v-col cols="6" class="pa-0 pr-2">
            <v-btn
              block
              size="small"
              color="buttonActive"
              prepend-icon="mdi-camera"
              :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
              :loading="progress?.waiting"
              @click="vio.post('calibration/stereo/snapshot')"
              >Take Snapshot</v-btn
            >
          </v-col>
          <v-col cols="6" class="pa-0 pl-2">
            <v-btn
              block
              size="small"
              color="buttonPassive"
              prepend-icon="mdi-undo"
              :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
              :disabled="!progress?.snapshots"
              @click="vio.post('calibration/stereo/undo')"
              >Remove Last</v-btn
            >
          </v-col>
        </div>
        <div class="d-flex pt-3">
          <v-col cols="6" class="pa-0 pr-2">
            <v-btn
              block
              size="small"
              color="buttonActive"
              prepend-icon="mdi-flag-checkered"
              :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
              :disabled="!enough"
              @click="vio.post('calibration/stereo/finish')"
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
