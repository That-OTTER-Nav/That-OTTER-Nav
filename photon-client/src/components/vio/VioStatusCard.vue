<script setup lang="ts">
import { computed } from "vue";
import { useTheme } from "vuetify";
import { useVioStore } from "@/stores/VioStore";
import { quaternionYawDeg } from "@/lib/VioUtils";

const theme = useTheme();
const vio = useVioStore();

const frame = computed(() => (vio.status?.activity === "RUNNING" ? vio.status.frame : undefined));
const running = computed(() => frame.value?.status === "running" && frame.value.pose !== undefined);
const usesImu = computed(() => vio.settings?.mode === "CAMERAS_AND_IMU");

const state = computed<{ text: string; color: string; icon: string }>(() => {
  switch (vio.status?.activity) {
    case "STEREO_CALIBRATION":
      return { text: "Calibrating the cameras", color: "primary", icon: "mdi-checkerboard" };
    case "IMU_CALIBRATION":
      return { text: "Calibrating the IMU", color: "primary", icon: "mdi-axis-arrow" };
    case "LEVEL_CALIBRATION":
      return { text: "Finding out which way is up", color: "primary", icon: "mdi-axis-arrow" };
    case "RIG_CALIBRATION":
      return { text: "Calibrating the rig", color: "primary", icon: "mdi-axis-arrow" };
    case "RUNNING":
      break;
    default:
      return { text: "Off", color: "grey", icon: "mdi-power" };
  }
  switch (frame.value?.status) {
    case "running":
      return { text: "Running", color: "success", icon: "mdi-check-circle" };
    case "waitingForTag":
      return { text: "Waiting for an AprilTag", color: "warning", icon: "mdi-timer-sand" };
    case "waitingForImu":
      return { text: "Waiting for the IMU", color: "warning", icon: "mdi-timer-sand" };
    default:
      return { text: "Not running yet", color: "warning", icon: "mdi-timer-sand" };
  }
});

const fixed = (v: number | undefined, digits: number): string => (v === undefined ? "–" : v.toFixed(digits));

const poseRows = computed(() => {
  const pose = frame.value?.pose;
  const sigma = frame.value?.stdDevs;
  if (!running.value || !pose) return [];
  return [
    { name: "X", value: `${fixed(pose[0], 2)} m`, sigma: `± ${fixed(sigma?.[0], 2)} m` },
    { name: "Y", value: `${fixed(pose[1], 2)} m`, sigma: `± ${fixed(sigma?.[1], 2)} m` },
    {
      name: "Heading",
      value: `${fixed(quaternionYawDeg(pose.slice(3)), 1)}°`,
      sigma: `± ${fixed(((sigma?.[2] ?? 0) * 180) / Math.PI, 1)}°`
    }
  ];
});

const speed = computed(() => {
  const v = frame.value?.velocity;
  return v ? Math.hypot(v[0], v[1]) : undefined;
});

const rates = computed(() => {
  const s = vio.status;
  if (!s || s.activity === "OFF") return [];
  const rows = [
    { name: "Left camera", value: `${fixed(s.leftFps, 0)} FPS` },
    { name: "Right camera", value: `${fixed(s.rightFps, 0)} FPS` },
    { name: "Stereo pairs", value: `${fixed(s.pairFps, 0)} FPS, ${fixed(s.skewMs, 2)} ms apart` }
  ];
  if (usesImu.value || s.activity === "IMU_CALIBRATION") {
    rows.push({ name: "IMU readings", value: `${fixed(s.imuHz, 0)} per second` });
    if (s.imuMissing !== undefined) {
      rows.push({
        name: "IMU readings missing",
        value: `${fixed(100 * s.imuMissing, 0)}%, longest gap ${fixed(s.imuLongestGapMs, 0)} ms`
      });
    }
  }
  const f = frame.value;
  if (f && running.value) {
    rows.push({ name: "Speed", value: `${fixed(speed.value, 2)} m/s` });
    rows.push({ name: "Matched features", value: `${f.inliers ?? "–"} of ${f.features ?? "–"}` });
    if (vio.settings?.useTags) rows.push({ name: "AprilTags used", value: `${f.tagsUsed ?? 0} of ${f.tagsSeen ?? 0}` });
    if (f.disparityOffsetPx !== undefined) {
      rows.push({
        name: "Stereo correction",
        value: `${fixed(f.disparityOffsetPx, 2)} ± ${fixed(f.disparityOffsetSigmaPx, 2)} px`
      });
    }
    rows.push({ name: "Compute time", value: `${fixed(f.computeMs, 0)} ms` });
    rows.push({ name: "Latency", value: `${fixed(s.latencyMs, 0)} ms` });
    if (usesImu.value) {
      rows.push({
        name: "Image to IMU time",
        value: `${fixed(f.timeOffsetMs, 1)} ± ${fixed(f.timeOffsetSigmaMs, 1)} ms`
      });
    }
  }
  return rows;
});

// The path from above: x to the right, y up, as the field is drawn
const map = computed(() => {
  const points = vio.path;
  if (!points.length) return undefined;
  const xs = points.map((p) => p[0]);
  const ys = points.map((p) => -p[1]);
  const [minX, maxX, minY, maxY] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
  const width = Math.max(1.2 * (maxX - minX), 1.6 * 1.2 * (maxY - minY), 2);
  const height = width / 1.6;
  const left = (minX + maxX - width) / 2;
  const top = (minY + maxY - height) / 2;
  return {
    viewBox: `${left} ${top} ${width} ${height}`,
    unit: width / 100,
    line: points.map((p) => `${p[0]},${-p[1]}`).join(" "),
    x: points[points.length - 1][0],
    y: -points[points.length - 1][1],
    width
  };
});
const heading = computed(() => (frame.value?.pose ? -quaternionYawDeg(frame.value.pose.slice(3)) : 0));
</script>

<template>
  <v-card class="mb-3 rounded-12" color="surface" dark>
    <v-card-title class="d-flex justify-space-between align-center">
      <span>Visual-Inertial Odometry</span>
      <v-chip
        :color="state.color"
        :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
        :prepend-icon="state.icon"
        label
        data-testid="vio-state"
        >{{ state.text }}</v-chip
      >
    </v-card-title>
    <v-card-text class="pt-0">
      <v-switch
        :model-value="vio.settings?.enabled ?? false"
        :disabled="!vio.settings || vio.unavailable !== null || vio.calibrating"
        label="Estimate the robot's position"
        color="primary"
        hide-details
        density="compact"
        @update:model-value="(on) => vio.setEnabled(on ?? false)"
      />
      <v-alert
        v-for="warning in vio.status?.warnings ?? []"
        :key="warning"
        class="mt-3"
        density="compact"
        color="warning"
        icon="mdi-alert"
        :variant="theme.global.current.value.dark ? 'tonal' : 'elevated'"
        :text="warning"
      />
      <v-table v-if="poseRows.length" density="compact" class="mt-3" data-testid="vio-pose">
        <tbody>
          <tr v-for="row in poseRows" :key="row.name">
            <td>{{ row.name }}</td>
            <td class="number">{{ row.value }}</td>
            <td class="number">{{ row.sigma }}</td>
          </tr>
        </tbody>
      </v-table>
      <div v-if="running && !frame?.onField" class="pt-2 text-caption">
        Measured from where the robot was when VIO started. For its position on the field, turn on AprilTags or have
        robot code say where it starts.
      </div>
      <div v-if="map && running" class="mt-3">
        <svg class="map" :viewBox="map.viewBox" role="img" aria-label="The robot's path from above">
          <polyline :points="map.line" fill="none" class="path" :stroke-width="0.5 * map.unit" />
          <path
            class="robot"
            :d="`M ${2.6 * map.unit} 0 L ${-1.6 * map.unit} ${1.6 * map.unit} L ${-0.8 * map.unit} 0 L ${-1.6 * map.unit} ${-1.6 * map.unit} Z`"
            :transform="`translate(${map.x} ${map.y}) rotate(${heading})`"
          />
        </svg>
        <div class="text-caption">Path from above, {{ map.width.toFixed(1) }} m wide, X to the right</div>
      </div>
      <v-table v-if="rates.length" density="compact" class="mt-3">
        <tbody>
          <tr v-for="row in rates" :key="row.name">
            <td>{{ row.name }}</td>
            <td class="number">{{ row.value }}</td>
          </tr>
        </tbody>
      </v-table>
      <v-btn
        v-if="vio.status?.activity === 'RUNNING'"
        class="mt-4"
        size="small"
        block
        color="buttonPassive"
        prepend-icon="mdi-restart"
        :variant="theme.global.current.value.dark ? 'outlined' : 'elevated'"
        @click="vio.reset()"
        >Start Over</v-btn
      >
    </v-card-text>
  </v-card>
</template>

<style scoped>
.number {
  text-align: right;
  font-variant-numeric: tabular-nums;
}
.map {
  width: 100%;
  aspect-ratio: 1.6;
  border: 1px solid rgba(var(--v-border-color), var(--v-border-opacity));
  border-radius: 8px;
}
.path {
  stroke: rgb(var(--v-theme-primary));
  stroke-linejoin: round;
}
.robot {
  fill: rgb(var(--v-theme-on-surface));
}
.v-table {
  background: transparent;
}
</style>
