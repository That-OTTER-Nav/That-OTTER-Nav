<script setup lang="ts">
import TooltippedLabel from "@/components/common/pv-tooltipped-label.vue";
import type { VioMount } from "@/types/VioTypes";

const mount = defineModel<VioMount>({ required: true });
defineProps<{ label: string; tooltip: string; disabled?: boolean }>();

const fields: { key: keyof VioMount; label: string; step: number }[] = [
  { key: "x", label: "X forward (m)", step: 0.01 },
  { key: "y", label: "Y left (m)", step: 0.01 },
  { key: "z", label: "Z up (m)", step: 0.01 },
  { key: "rollDeg", label: "Roll (°)", step: 1 },
  { key: "pitchDeg", label: "Pitch (°)", step: 1 },
  { key: "yawDeg", label: "Yaw (°)", step: 1 }
];

const set = (key: keyof VioMount, text: string) => {
  mount.value = { ...mount.value, [key]: parseFloat(text) };
};
const shown = (v: number) => (Number.isFinite(v) ? Math.round(v * 1e4) / 1e4 : undefined);
</script>

<template>
  <div class="pt-4">
    <tooltipped-label :label="label" :tooltip="tooltip" />
    <v-row no-gutters class="pt-2">
      <v-col v-for="f in fields" :key="f.key" cols="4" class="pr-3 pb-2">
        <v-text-field
          :model-value="shown(mount[f.key])"
          :label="f.label"
          :step="f.step"
          :disabled="disabled"
          type="number"
          density="compact"
          variant="underlined"
          color="primary"
          hide-details
          @update:model-value="(v) => set(f.key, String(v))"
        />
      </v-col>
    </v-row>
  </div>
</template>
