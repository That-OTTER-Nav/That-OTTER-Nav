import { defineConfig } from "vite";
import tailwindcss from "@tailwindcss/vite";
import vue from "@vitejs/plugin-vue";

export default defineConfig({
  // GitHub Pages' folder, the repository's name. With a domain of its own it would be "/"
  base: "/That-OTTER-Nav/",
  publicDir: "public",
  plugins: [vue(), tailwindcss()],
});
