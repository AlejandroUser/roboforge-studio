import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

export default defineConfig({
  plugins: [react()],
  server: {
    port: 5173,
    proxy: {
      "/api": "http://127.0.0.1:8000",
    },
  },
  build: {
    outDir: "dist",
    emptyOutDir: true,
    rollupOptions: {
      output: {
        manualChunks(id) {
          const normalized = id.replaceAll("\\", "/");
          if (normalized.includes("node_modules/three/")) {
            return "vendor-three";
          }
          if (normalized.includes("node_modules/@react-three/")) {
            return "vendor-r3f";
          }
          if (
            normalized.includes("node_modules/react/") ||
            normalized.includes("node_modules/react-dom/")
          ) {
            return "vendor-react";
          }
          return undefined;
        },
      },
    },
  },
});
