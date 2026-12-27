<script setup lang="ts">
import PvSelect from "@/components/common/pv-select.vue";
import PvSwitch from "@/components/common/pv-switch.vue";
import PvNumberInput from "@/components/common/pv-number-input.vue";
import { useVioStore } from "@/stores/VioStore";
import { CalibrationBoardTypes } from "@/types/SettingTypes";

const vio = useVioStore();
</script>

<template>
  <div>
    <v-card-subtitle class="pl-0 pt-4 opacity-100">Calibration Board</v-card-subtitle>
    <pv-select
      v-model="vio.board.boardType"
      label="Board Type"
      tooltip="ChArUco boards also work when a camera sees only part of them"
      :select-cols="8"
      :items="['Chessboard', 'ChArUco']"
    />
    <pv-select
      v-if="vio.board.boardType === CalibrationBoardTypes.Charuco"
      v-model="vio.board.tagFamily"
      label="Tag Family"
      tooltip="Dictionary of ArUco markers on the ChArUco board"
      :select-cols="8"
      :items="['Dict_4X4_1000', 'Dict_5X5_1000', 'Dict_6X6_1000', 'Dict_7X7_1000']"
    />
    <pv-number-input
      v-model="vio.board.squareSizeIn"
      label="Pattern Spacing (in)"
      tooltip="Measure it on the print: it sets the scale of everything VIO measures"
      :label-cols="4"
      :step="0.01"
    />
    <pv-number-input
      v-if="vio.board.boardType === CalibrationBoardTypes.Charuco"
      v-model="vio.board.markerSizeIn"
      label="Marker Size (in)"
      tooltip="Size of the markers, smaller than the pattern spacing"
      :label-cols="4"
      :step="0.01"
    />
    <pv-number-input
      v-model="vio.board.patternWidth"
      label="Board Width (squares)"
      tooltip="Width of the board in squares"
      :label-cols="4"
    />
    <pv-number-input
      v-model="vio.board.patternHeight"
      label="Board Height (squares)"
      tooltip="Height of the board in squares"
      :label-cols="4"
    />
    <pv-switch
      v-if="vio.board.boardType === CalibrationBoardTypes.Charuco"
      v-model="vio.board.useOldPattern"
      label="Old OpenCV Pattern"
      tooltip="For boards made with an old version of OpenCV"
      :switch-cols="8"
    />
  </div>
</template>
