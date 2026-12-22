import { fileURLToPath, URL } from "node:url";
import { defineConfig } from "vitest/config";

// Unit tests (Vitest) live next to the code in src/**/__tests__/*.test.ts.
// End-to-end tests (Playwright) live in tests/ and are run with `pnpm test`.
export default defineConfig({
  resolve: {
    alias: {
      "@": fileURLToPath(new URL("./src", import.meta.url))
    }
  },
  test: {
    include: ["src/**/__tests__/*.test.ts"],
    environment: "node"
  }
});
