import "vuetify/styles";
import("@mdi/font/css/materialdesignicons.css");
import type { ThemeDefinition } from "vuetify/lib/composables/theme";
import { createVuetify } from "vuetify";

const CommonColors = {
  // From the logo
  otterBlue: "#0189CD",
  rayYellow: "#FFD843",
  ink: "#000A11",
  // Between them
  brightBlue: "#2BA6E6",
  deepBlue: "#004A73",
  darkWater: "#0B1C28",
  slate: "#1B3142"
};

export const DarkTheme: ThemeDefinition = {
  dark: true,
  colors: {
    background: CommonColors.ink,
    sidebar: CommonColors.ink,

    surface: CommonColors.darkWater,
    primary: CommonColors.brightBlue,
    secondary: CommonColors.rayYellow,
    accent: CommonColors.otterBlue,

    toggle: CommonColors.otterBlue,
    logsBackground: CommonColors.ink,

    buttonActive: CommonColors.rayYellow,
    buttonPassive: CommonColors.brightBlue,

    "surface-variant": "#485b70",
    "on-surface-variant": "#f0f0f0",

    error: "#ff2e2e",
    info: "#2196F3",
    success: "#4CAF50",
    warning: "#FFC107"
  }
};

export const LightTheme: ThemeDefinition = {
  dark: false,
  colors: {
    background: CommonColors.slate,
    sidebar: CommonColors.ink,

    surface: CommonColors.deepBlue,
    primary: CommonColors.rayYellow,
    secondary: CommonColors.brightBlue,
    accent: CommonColors.rayYellow,

    toggle: CommonColors.brightBlue,
    logsBackground: CommonColors.slate,

    buttonActive: CommonColors.rayYellow,
    buttonPassive: CommonColors.brightBlue,

    "surface-variant": "#8f8f8fff",

    error: "#b80000",
    info: "#2196F3",
    success: "#4CAF50",
    warning: "#FFC107"
  },
  variables: { "medium-emphasis-opacity": 1, "high-emphasis-opacity": 1 }
};

export default createVuetify({
  theme: { defaultTheme: "LightTheme", themes: { LightTheme: LightTheme, DarkTheme: DarkTheme } },
  display: { thresholds: { md: 1460, lg: 2000 } }
});
