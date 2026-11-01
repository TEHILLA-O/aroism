import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

const api = process.env.AEROSIM_API ?? "http://127.0.0.1:8000";

export default defineConfig({
  plugins: [react()],
  server: {
    host: "127.0.0.1",
    port: Number(process.env.AEROSIM_WEB_PORT ?? 5173),
    proxy: {
      "/api": { target: api, ws: true },
    },
  },
});
