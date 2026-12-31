<script setup lang="ts">
import { computed, inject, ref, watch } from "vue";
import { useTheme } from "vuetify";
import PvDeleteModal from "@/components/common/pv-delete-modal.vue";
import { useStateStore } from "@/stores/StateStore";
import { useVioStore } from "@/stores/VioStore";
import { formatBytes, formatDuration } from "@/lib/VioUtils";

const theme = useTheme();
const vio = useVioStore();
const address = inject<string>("backendHost");

const recording = computed(() => vio.status?.recording);
const possible = computed(() => vio.status?.activity === "RUNNING" || vio.status?.activity === "IMU_CALIBRATION");
const busy = ref(false);
const toDelete = ref("");
const confirming = ref(false);

const toggle = async () => {
  busy.value = true;
  await vio.post(recording.value ? "recordings/stop" : "recordings/start");
  busy.value = false;
};
const remove = async () => {
  if (await vio.post("recordings/delete", { name: toDelete.value })) vio.loadRecordings();
};
const download = (name: string) => `http://${address}/api/vio/recordings/download?name=${encodeURIComponent(name)}`;

watch(
  () => useStateStore().backendConnected,
  (connected) => {
    if (connected) vio.loadRecordings();
  },
  { immediate: true }
);
// It ended, here or by itself. What was waiting is written within a second or so.
watch(
  () => recording.value?.name,
  (now, before) => {
    if (before && !now) setTimeout(() => vio.loadRecordings(), 1500);
  }
);
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title>Recordings</v-card-title>
    <v-card-text class="pt-0">
      <div class="pb-3">
        Saves the raw images, the IMU readings and VIO's results, to replay a problem later. Hold the robot still for a
        second after starting.
      </div>
      <v-btn
        block
        size="small"
        :color="recording ? 'error' : 'primary'"
        :prepend-icon="recording ? 'mdi-stop' : 'mdi-record'"
        :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
        :disabled="!recording && !possible"
        :loading="busy"
        data-testid="vio-record"
        @click="toggle"
        >{{ recording ? "Stop Recording" : "Start Recording" }}</v-btn
      >
      <div v-if="!recording && !possible" class="pt-2 text-caption">Turn VIO on to record.</div>
      <v-table v-if="recording" density="compact" class="mt-3" data-testid="vio-recording">
        <tbody>
          <tr>
            <td>Recorded</td>
            <td class="number">{{ formatDuration(recording.seconds) }}, {{ formatBytes(recording.bytes) }}</td>
          </tr>
          <tr>
            <td>Stereo pairs</td>
            <td class="number">{{ recording.pairs }}</td>
          </tr>
          <tr>
            <td>Free space</td>
            <td class="number">{{ formatBytes(recording.freeBytes) }}</td>
          </tr>
        </tbody>
      </v-table>
      <v-alert
        v-if="recording && recording.dropped > 0"
        class="mt-3"
        density="compact"
        color="warning"
        icon="mdi-alert"
        :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
        :text="`${recording.dropped} pairs were left out: this device cannot save the images as fast as they come. Lower the cameras' resolution or frame rate.`"
      />
      <v-table v-if="vio.recordings.length" density="compact" class="mt-3">
        <tbody>
          <tr v-for="r in vio.recordings" :key="r.name">
            <td>
              {{ r.name }}
              <div class="text-caption">
                {{ r.complete ? `${formatDuration(r.seconds)}, ` : "Cut off, " }}{{ formatBytes(r.bytes) }}
              </div>
            </td>
            <td class="number">
              <v-btn
                :href="download(r.name)"
                icon="mdi-download"
                variant="text"
                size="small"
                :aria-label="`Download ${r.name}`"
              />
              <v-btn
                icon="mdi-delete"
                variant="text"
                size="small"
                :aria-label="`Delete ${r.name}`"
                @click="
                  toDelete = r.name;
                  confirming = true;
                "
              />
            </td>
          </tr>
        </tbody>
      </v-table>
      <v-divider class="my-4" />
      <div class="pb-3">
        VIO also logs its results and diagnostics whenever it is on, without images. Open the logs in AdvantageScope.
      </div>
      <v-btn
        block
        size="small"
        color="primary"
        prepend-icon="mdi-download"
        :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
        :href="`http://${address}/api/vio/logs/download`"
        data-testid="vio-logs"
        >Download Logs</v-btn
      >
    </v-card-text>
    <pv-delete-modal
      v-model="confirming"
      :on-confirm="remove"
      title="Delete Recording"
      :description="`This deletes ${toDelete} from the device. It cannot be undone.`"
    />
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
