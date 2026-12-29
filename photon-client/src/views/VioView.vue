<script setup lang="ts">
import { computed, watch } from "vue";
import VioStatusCard from "@/components/vio/VioStatusCard.vue";
import VioSetupCard from "@/components/vio/VioSetupCard.vue";
import VioStereoCalibrationCard from "@/components/vio/VioStereoCalibrationCard.vue";
import VioImuCalibrationCard from "@/components/vio/VioImuCalibrationCard.vue";
import VioLevelCalibrationCard from "@/components/vio/VioLevelCalibrationCard.vue";
import VioRigCalibrationCard from "@/components/vio/VioRigCalibrationCard.vue";
import VioRecordingCard from "@/components/vio/VioRecordingCard.vue";
import { useStateStore } from "@/stores/StateStore";
import { useVioStore } from "@/stores/VioStore";

const vio = useVioStore();
watch(
  () => useStateStore().backendConnected,
  (connected) => {
    if (connected) vio.load();
  },
  { immediate: true }
);
const usesImu = computed(() => vio.settings?.mode === "CAMERAS_AND_IMU" || vio.status?.activity === "IMU_CALIBRATION");
</script>

<template>
  <v-row no-gutters class="pa-3">
    <v-col cols="12" md="7">
      <vio-setup-card />
      <vio-stereo-calibration-card />
      <vio-imu-calibration-card v-if="usesImu" />
      <vio-rig-calibration-card />
      <vio-level-calibration-card v-if="usesImu" />
    </v-col>
    <v-col class="pl-md-3" cols="12" md="5">
      <vio-status-card />
      <vio-recording-card />
    </v-col>
  </v-row>
</template>
