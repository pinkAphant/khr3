import { defineConfig } from "vite";
import * as path from "node:path";

export default defineConfig({
  publicDir: false,
  build: {
    minify: false,
    sourcemap: true,
    target: "es2022",
    emptyOutDir: true,
    lib: {
      formats: ["es"],
      entry: {
        index: "src/index.ts",
        react: "src/react.ts",
        ecctrl: "src/ecctrl.ts",
        vehicle: "src/vehicle.ts",
        gate: "src/gate.ts",
      },
      fileName: (_format, entryName) => `${entryName}.js`,
    },
    rollupOptions: {
      external: (id) => !id.startsWith(".") && !path.isAbsolute(id),
      output: {
        chunkFileNames: "chunks/[name]-[hash].js",
        manualChunks(id) {
          const normalized = id.split(path.sep).join("/");
          if (normalized.includes("/src/core/")) {
            return "core";
          }
          if (normalized.includes("/src/react/")) {
            return "react-shared";
          }
          return undefined;
        },
      },
    },
  },
});
