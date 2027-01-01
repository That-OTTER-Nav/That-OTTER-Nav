<script setup lang="ts">
import { computed, ref } from "vue";
import matches from "../data/matches.json";

const DEPTH = 175; // cm, the bottom of the chart
const ticks = [50, 100, 150];

const selected = ref<number | null>(null);
const match = computed(() =>
  selected.value === null ? null : matches[selected.value],
);

const cm = (value: number) => `${value.toFixed(1)} cm`;
const spoken = computed(() =>
  match.value
    ? `${match.value.name}${match.value.hard ? ", hard collisions" : ""}: ${cm(match.value.vio)} with VIO, ${cm(match.value.wheels)} with wheels`
    : "No match selected",
);

const tooltipPlace = computed(() => {
  if (selected.value === null || !match.value) return {};
  const x = (selected.value + 0.5) / matches.length;
  const y = Math.max(match.value.vio, match.value.wheels) / DEPTH;
  return {
    left: `${x * 100}%`,
    top: `${Math.min(y, 0.7) * 100}%`,
    transform: `translateX(${-x * 100}%)`,
  };
});

function point(event: PointerEvent) {
  const box = (event.currentTarget as HTMLElement).getBoundingClientRect();
  const i = Math.floor(
    ((event.clientX - box.left) / box.width) * matches.length,
  );
  selected.value = Math.max(0, Math.min(matches.length - 1, i));
}

function key(event: KeyboardEvent) {
  const last = matches.length - 1;
  const i = selected.value ?? 0;
  const to = {
    ArrowRight: i + 1,
    ArrowUp: i + 1,
    ArrowLeft: i - 1,
    ArrowDown: i - 1,
    PageUp: i + 10,
    PageDown: i - 10,
    Home: 0,
    End: last,
  }[event.key];
  if (to === undefined) return;
  event.preventDefault();
  selected.value = Math.max(0, Math.min(last, to));
}
</script>

<template>
  <div class="depth">
    <div
      v-for="t in ticks"
      :key="t"
      class="tick"
      :style="{ top: (t / DEPTH) * 100 + '%' }"
    >
      {{ t }} cm
    </div>
    <div
      class="plot"
      tabindex="0"
      role="slider"
      aria-label="Position error in each of 101 simulated matches"
      aria-valuemin="1"
      :aria-valuemax="matches.length"
      :aria-valuenow="(selected ?? 0) + 1"
      :aria-valuetext="spoken"
      @pointermove="point"
      @pointerdown="point"
      @pointerleave="selected = null"
      @focus="selected ??= 0"
      @blur="selected = null"
      @keydown="key"
    >
      <svg
        :viewBox="`0 0 ${matches.length} ${DEPTH}`"
        preserveAspectRatio="none"
        aria-hidden="true"
      >
        <rect
          v-if="selected !== null"
          class="selected"
          :x="selected"
          y="0"
          width="1"
          :height="DEPTH"
        />
        <g class="bars">
          <template v-for="(m, i) in matches" :key="i">
            <rect
              class="wheels"
              :x="i + 0.1"
              y="0"
              width="0.36"
              :height="m.wheels"
            />
            <rect
              class="vio"
              :x="i + 0.54"
              y="0"
              width="0.36"
              :height="m.vio"
            />
          </template>
        </g>
      </svg>
      <template v-for="(m, i) in matches" :key="i">
        <span
          v-if="m.hard"
          class="buoy"
          :style="{ left: ((i + 0.5) / matches.length) * 100 + '%' }"
        ></span>
      </template>
      <div
        v-if="match"
        class="tooltip"
        :style="tooltipPlace"
        aria-hidden="true"
      >
        <p>
          {{ match.name
          }}<template v-if="match.hard">, hard collisions</template>
        </p>
        <p>
          <i class="key vio"></i><b>{{ cm(match.vio) }}</b> with VIO
        </p>
        <p>
          <i class="key wheels"></i><b>{{ cm(match.wheels) }}</b> with wheels
        </p>
      </div>
    </div>
  </div>
</template>
