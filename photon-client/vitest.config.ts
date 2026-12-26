import { fileURLToPath, URL } from "node:url";
import vue from "@vitejs/plugin-vue";
import vuetify from "vite-plugin-vuetify";
import { defineConfig } from "vitest/config";

// Unit tests (Vitest) live next to the code in src/**/__tests__/*.test.ts. Tests of components start
// with `// @vitest-environment happy-dom` and mount them with src/__tests__/mountComponent.ts.
// End-to-end tests (Playwright) live in tests/ and are run with `pnpm test`.
export default defineConfig({
  plugins: [vue(), vuetify({ styles: "none" })],
  resolve: {
    alias: {
      "@": fileURLToPath(new URL("./src", import.meta.url))
    }
  },
  test: {
    include: ["src/**/__tests__/*.test.ts"],
    environment: "node",
    server: { deps: { inline: ["vuetify"] } }
  }
});
