<script setup lang="ts">
// The name as it is lettered in the logo: THAT and NAV in Pirulen, OTTER in Squarefont.
// These are the logo's own outlines, so the page needs neither font.
defineProps<{ stacked?: boolean }>();

const that =
  "M2.3,-70.4L88.4,-70.4 88.4,-60 52.5,-60 52.5,0 39.2,0 39.2,-60 2.3,-60 2.3,-70.4ZM97.3,-70.4L110.6,-70.4 110.6,-42.4 168.2,-42.4 168.2,-70.4 181.5,-70.4 181.5,0 168.2,0 168.2,-32 110.6,-32 110.6,0 97.3,0 97.3,-70.4ZM234.8,-70.4L244.5,-70.4 291,0 276,0 239.7,-56.7 202.8,0 188,0 234.8,-70.4ZM293.3,-70.4L379.4,-70.4 379.4,-60 343.5,-60 343.5,0 330.2,0 330.2,-60 293.3,-60 293.3,-70.4Z";
const otter = [
  "M18.4,-58.1L18.4,-12 40.4,-12 40.4,-58.1 18.4,-58.1ZM4.9,-70.1L53,-70.1 53,0 4.9,0 4.9,-70.1Z",
  "M62.8,-70.1L110.9,-70.1 110.9,-58.1 94.5,-58.1 94.5,0 81,0 81,-58.1 62.8,-58.1 62.8,-70.1Z",
  "M120.7,-70.1L168.8,-70.1 168.8,-58.1 152.4,-58.1 152.4,0 138.9,0 138.9,-58.1 120.7,-58.1 120.7,-70.1Z",
  "M178.6,-70.1L226.8,-70.1 226.8,-58.1 192.1,-58.1 192.1,-40.8 226.8,-40.8 226.8,-29.3 192.1,-29.3 192.1,-12 226.8,-12 226.8,0 178.6,0 178.6,-70.1Z",
  "M250,-58.1L250,-40.8 272,-40.8 272,-58.1 250,-58.1ZM236.5,-70.1L284.7,-70.1 284.7,-29.3 268.2,-29.3 284.7,0 272,0 254.7,-29.3 250,-29.3 250,0 236.5,0 236.5,-70.1Z",
];
const nav =
  "M6.5,-70.4L18,-70.4 88.1,-18.1 88.1,-70.4 99.7,-70.4 99.7,0 93.2,0 18.1,-54.8 18.1,0 6.5,0 6.5,-70.4ZM153,-70.4L162.7,-70.4 209.2,0 194.2,0 157.9,-56.7 121,0 106.2,0 153,-70.4ZM209.2,-70.4L224.3,-70.4 261.1,-13.7 297.5,-70.4 312.2,-70.4 265.7,0 256,0 209.2,-70.4Z";
</script>

<template>
  <svg
    v-if="stacked"
    class="wordmark-stacked"
    viewBox="141.9 14 139 74.1"
    role="img"
    aria-label="That OTTER Nav"
  >
    <path :d="that" transform="translate(141.5 28.1) scale(0.1997)" />
    <path :d="otter.join('')" transform="translate(139.6 68.4) scale(0.4961)" />
    <path :d="nav" transform="translate(218.5 88) scale(0.1997)" />
  </svg>
  <svg
    v-else
    class="wordmark"
    viewBox="0 -70.4 1053.2 70.4"
    role="img"
    aria-label="That OTTER Nav"
  >
    <path :d="that" transform="translate(-2.3 0)" />
    <!-- In one line OTTER is no larger than the rest, so it is made bold: 4 units thicker on every side -->
    <g
      transform="translate(416.3 -3.6) scale(0.8976)"
      stroke="currentColor"
      stroke-width="8"
    >
      <path
        v-for="(letter, i) in otter"
        :key="i"
        :d="letter"
        :transform="`translate(${8 * i} 0)`"
      />
    </g>
    <path :d="nav" transform="translate(741 0)" />
  </svg>
</template>
