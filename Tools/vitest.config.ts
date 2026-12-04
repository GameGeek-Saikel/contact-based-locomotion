import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";
import react from "@vitejs/plugin-react";
import { defineConfig } from "vitest/config";
import { cliff } from "@cliff-format/vite";

const here = path.dirname(fileURLToPath(import.meta.url));
const pkg = JSON.parse(readFileSync(path.join(here, "package.json"), "utf8")) as { version: string };

export default defineConfig({
  plugins: [
    react(),
    cliff({
      dirs: ["src/locales"],
      dts: false,
      virtualModule: "virtual:cliff",
      reloadOnChange: false,
    }),
  ],
  define: {
    __APP_VERSION__: JSON.stringify(pkg.version),
    __STANDALONE__: JSON.stringify(false),
  },
  test: {
    environment: "node",
    include: ["src/**/*.test.ts"],
    globals: false,
    reporters: ["default"],
    testTimeout: 30_000,
  },
});
