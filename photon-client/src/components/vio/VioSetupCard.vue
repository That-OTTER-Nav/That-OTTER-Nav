<script setup lang="ts">
import { computed, ref, watch } from "vue";
import { useTheme } from "vuetify";
import PvSelect from "@/components/common/pv-select.vue";
import PvSwitch from "@/components/common/pv-switch.vue";
import PvInput from "@/components/common/pv-input.vue";
import PvNumberInput from "@/components/common/pv-number-input.vue";
import VioMountInput from "@/components/vio/VioMountInput.vue";
import { useVioStore } from "@/stores/VioStore";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";
import { mergeServerChanges, numbersComplete, trackingSizes } from "@/lib/VioUtils";
import type { VioSettings } from "@/types/VioTypes";

const theme = useTheme();
const vio = useVioStore();

const copy = (s: VioSettings): VioSettings => JSON.parse(JSON.stringify(s));
const draft = ref<VioSettings>();
watch(
  () => vio.settings,
  (now, before) => {
    if (!now) return;
    draft.value = draft.value && before ? mergeServerChanges(draft.value, copy(before), copy(now)) : copy(now);
  },
  { immediate: true }
);

const changed = computed(() => JSON.stringify(draft.value) !== JSON.stringify(vio.settings));
const usesImu = computed(() => draft.value?.mode === "CAMERAS_AND_IMU");

const cameras = computed(() =>
  Object.values(useCameraSettingsStore().cameras)
    .filter((c) => c.uniqueName !== "Placeholder Name")
    .map((c) => ({ name: c.nickname, value: c.uniqueName }))
);
// What the cameras send: as calibrated, else as they are set now
const cameraSize = computed(() => {
  const d = draft.value;
  if (d?.stereo && d.stereo.leftCamera === d.leftCamera) return { width: d.stereo.width, height: d.stereo.height };
  const camera = d && useCameraSettingsStore().cameras[d.leftCamera];
  return camera?.validVideoFormats[camera.pipelineSettings.cameraVideoModeIndex]?.resolution;
});
const problem = computed(() => {
  const d = draft.value;
  if (!d) return undefined;
  if (d.leftCamera && d.leftCamera === d.rightCamera) return "Choose two different cameras.";
  if (!numbersComplete(d)) return "Fill in every number.";
  return undefined;
});

const save = async () => {
  if (draft.value) await vio.saveSettings({ ...draft.value, enabled: vio.settings?.enabled ?? false });
};
const undo = () => {
  if (vio.settings) draft.value = copy(vio.settings);
};
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title>Setup</v-card-title>
    <v-card-text v-if="draft" class="pt-0">
      <pv-select
        v-model="draft.leftCamera"
        label="Left Camera"
        tooltip="Left as seen from behind the cameras, looking the way they look"
        :select-cols="8"
        :items="cameras"
        :disabled="vio.calibrating"
      />
      <pv-select
        v-model="draft.rightCamera"
        label="Right Camera"
        tooltip="The other camera of the pair. Both need the same resolution, and to take their images at the same moment."
        :select-cols="8"
        :items="cameras"
        :disabled="vio.calibrating"
      />
      <pv-number-input
        v-model="draft.maxSkewMs"
        label="Time Between Images (ms)"
        tooltip="Images taken farther apart than this are not used as a pair. Keep it small: a moving robot sees something else a few milliseconds later."
        :label-cols="4"
        :disabled="vio.calibrating"
      />
      <pv-select
        v-model="draft.trackingWidth"
        label="Video Motion Tracking Dimensions"
        tooltip="For VIO only: the image size in which it follows the video's motion. Smaller is faster. The default, 640 wide, was also the more accurate with wide images in our tests; much below 480 is less so. AprilTags are always looked for in the full image."
        :select-cols="8"
        :items="trackingSizes(cameraSize, draft.trackingWidth)"
      />
      <vio-mount-input
        v-model="draft.robotToCamera"
        label="Left Camera on the Robot"
        tooltip="From the robot's centre on the floor to the left camera. A camera tilted up has a negative pitch."
      />
      <v-divider class="my-3" />
      <pv-select
        v-model="draft.mode"
        label="Sensors"
        tooltip="With an IMU, the estimate carries on through blur and blank walls"
        :select-cols="8"
        :items="[
          { name: 'Cameras only', value: 'CAMERAS_ONLY' },
          { name: 'Cameras and IMU', value: 'CAMERAS_AND_IMU' }
        ]"
        :disabled="vio.calibrating"
      />
      <template v-if="usesImu">
        <pv-select
          v-model="draft.imuPreset"
          label="IMU"
          tooltip="Sets how much noise to expect. Only IMUs that give out raw rotation rates and accelerations are listed. If yours is not, choose the most similar one."
          :select-cols="8"
          :items="vio.imuPresets.map((p) => ({ name: p.device, value: p.name }))"
          :disabled="vio.calibrating"
        />
        <pv-select
          v-model="draft.imuSource"
          label="IMU Connected To"
          tooltip="The robot controller, whose code sends the readings, or the device That OTTER Nav runs on. The latter needs a Linux driver for the IMU (Industrial I/O)."
          :select-cols="8"
          :items="[
            { name: 'Robot controller', value: 'ROBOT' },
            { name: 'This device', value: 'THIS_DEVICE' }
          ]"
          :disabled="vio.calibrating"
        />
        <pv-input
          v-if="draft.imuSource === 'ROBOT'"
          v-model="draft.imuTopic"
          label="NetworkTables Topic"
          tooltip="Where robot code sends the IMU's readings"
          :input-cols="8"
          :disabled="vio.calibrating"
        />
        <pv-number-input
          v-model="draft.imuNoiseScale"
          label="Noise Scale"
          tooltip="How many times noisier than its datasheet the IMU is on a driving robot"
          :label-cols="4"
          :disabled="vio.calibrating"
        />
        <pv-number-input
          v-model="draft.accelNoiseScale"
          label="Accelerometer Noise"
          tooltip="How many times noisier still the accelerometer is, which feels the robot's shaking most"
          :label-cols="4"
          :disabled="vio.calibrating"
        />
        <vio-mount-input
          v-model="draft.imuToCamera"
          label="Left Camera on the IMU"
          tooltip="From the IMU to the left camera, along the IMU's own axes. The IMU calibration below finds the three angles; measure the distances."
          :disabled="vio.calibrating"
        />
      </template>
      <v-divider class="my-3" />
      <pv-switch
        v-model="draft.useTags"
        label="Use AprilTags"
        tooltip="Finds the robot's position on the field, from the field layout loaded in Settings"
        :switch-cols="8"
      />
      <pv-number-input
        v-if="draft.useTags"
        v-model="draft.tagSizeMeters"
        label="Tag Size (m)"
        tooltip="Width of the tag's black square: 0.1651 m on the FRC field"
        :label-cols="4"
        :step="0.001"
      />
      <pv-switch
        v-model="draft.mapReuse"
        label="Recognize Places"
        tooltip="Corrects drift when the robot comes back to a place it has seen"
        :switch-cols="8"
      />
      <pv-switch
        v-if="draft.mapReuse"
        v-model="draft.xfeatPlaces"
        label="Recognize Places with XFeat"
        tooltip="Experimental. Knows places again with a small neural network, which copes better with other angles and light. It needs the NPU of an RK3588, such as the Orange Pi 5's."
        :switch-cols="8"
      />
      <pv-switch
        v-model="draft.xfeatRecover"
        label="Recover Lost Features with XFeat"
        tooltip="Experimental. Finds features again that VIO lost, after a hit or a blurred image, with a small neural network. It needs the NPU of an RK3588, such as the Orange Pi 5's, and some processor time."
        :switch-cols="8"
      />
      <pv-switch
        v-model="draft.learnStereoError"
        label="Refine Stereo Calibration"
        tooltip="Learns while driving what little the stereo calibration is off by, and keeps it for the next start. Turning this off forgets it, and so does a new stereo calibration."
        :switch-cols="8"
      />
      <pv-switch
        v-if="draft.mode === 'CAMERAS_AND_IMU'"
        v-model="draft.tightFusion"
        label="Tight Camera and IMU Fusion"
        tooltip="While no AprilTags are seen, solves the last camera views and IMU readings together, about 12 times a second beside VIO. It makes VIO more accurate without tags and rests while they are in view. It uses part of one more processor core."
        :switch-cols="8"
      />
      <v-alert
        v-if="problem"
        class="mt-2"
        density="compact"
        color="error"
        :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
        :text="problem"
      />
      <div class="d-flex pt-4">
        <v-col cols="6" class="pa-0 pr-2">
          <v-btn
            block
            size="small"
            color="buttonActive"
            prepend-icon="mdi-content-save"
            :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
            :disabled="!changed || problem !== undefined"
            @click="save"
            >Save</v-btn
          >
        </v-col>
        <v-col cols="6" class="pa-0 pl-2">
          <v-btn
            block
            size="small"
            color="buttonPassive"
            prepend-icon="mdi-undo"
            :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
            :disabled="!changed"
            @click="undo"
            >Undo Changes</v-btn
          >
        </v-col>
      </div>
    </v-card-text>
  </v-card>
</template>
