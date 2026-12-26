import { mount } from "@vue/test-utils";
import { createPinia, setActivePinia } from "pinia";
import type { Component } from "vue";
import { createVuetify } from "vuetify";
import { useStateStore } from "@/stores/StateStore";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";
import { PlaceholderCameraSettings, type UiCameraConfiguration } from "@/types/SettingTypes";

/** New stores with a left camera, which is the current one, and a right camera. */
export const setUpCameras = () => {
  setActivePinia(createPinia());
  const camera = (uniqueName: string, nickname: string): UiCameraConfiguration => ({
    ...JSON.parse(JSON.stringify(PlaceholderCameraSettings)),
    uniqueName,
    nickname
  });
  useCameraSettingsStore().cameras = {
    "left-id": camera("left-id", "Left"),
    "right-id": camera("right-id", "Right")
  };
  useStateStore().$patch({ currentCameraUniqueName: "left-id" });
};

export const mountComponent = (component: Component, props: Record<string, unknown> = {}) =>
  mount(component, { props, global: { plugins: [createVuetify()] }, attachTo: document.body });
