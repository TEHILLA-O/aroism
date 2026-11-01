/** @type {import('tailwindcss').Config} */
export default {
  content: ["./index.html", "./src/**/*.{ts,tsx}"],
  theme: {
    extend: {
      fontFamily: {
        sans: ["Outfit", "Segoe UI", "sans-serif"],
        mono: ["IBM Plex Mono", "ui-monospace", "monospace"],
      },
      colors: {
        ink: "#e7e4df",
        muted: "#93a0b5",
        cyan: "#3dd6ff",
        violet: "#b3a6ff",
        amber: "#f0b429",
        coral: "#ff7d72",
        emerald: "#3dcc97",
      },
    },
  },
  plugins: [],
};
