import { createReadStream, readFileSync, statSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";
import react from "@vitejs/plugin-react";
import { defineConfig } from "vite";
import type { Connect, Plugin } from "vite";
import { viteSingleFile } from "vite-plugin-singlefile";
import { cliff } from "@cliff-format/vite";

const here = path.dirname(fileURLToPath(import.meta.url));
const pkg = JSON.parse(readFileSync(path.join(here, "package.json"), "utf8")) as { version: string };

const DEMO_CONTENT_TYPES: Record<string, string> = {
  ".glb": "model/gltf-binary",
  ".gltf": "model/gltf+json",
  ".bin": "application/octet-stream",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
  ".webp": "image/webp",
};

/**
 * Serve the repository Demo/Assets directory at /Demo/Assets during dev and preview.
 *
 * The demo bundle stays outside Tools; static builds read the same path from the repository
 * root, and a missing directory just returns 404 so the studio falls back to manual import.
 */
function demoAssetsPlugin(): Plugin {
  const assetsRoot = path.resolve(here, "..", "Demo", "Assets");
  const serve: Connect.NextHandleFunction = (request, response, next) => {
    const url = request.url;
    if (url === undefined || !url.startsWith("/Demo/Assets/")) {
      next();
      return;
    }
    const relative = decodeURIComponent(url.slice("/Demo/Assets/".length).split("?")[0] ?? "");
    const file = path.resolve(assetsRoot, relative);
    if (file !== assetsRoot && !file.startsWith(assetsRoot + path.sep)) {
      response.statusCode = 403;
      response.end("Forbidden");
      return;
    }
    try {
      const info = statSync(file);
      if (!info.isFile()) {
        next();
        return;
      }
      response.setHeader("Content-Type", DEMO_CONTENT_TYPES[path.extname(file).toLowerCase()] ?? "application/octet-stream");
      response.setHeader("Content-Length", String(info.size));
      response.setHeader("Cache-Control", "no-cache");
      createReadStream(file).pipe(response);
    } catch {
      response.statusCode = 404;
      response.end("Not found");
    }
  };
  return {
    name: "demo-assets",
    configureServer(server) {
      server.middlewares.use(serve);
    },
    configurePreviewServer(server) {
      server.middlewares.use(serve);
    },
  };
}

// The project root is Tools/. Relative base keeps dist/ portable to any static server or subfolder.
export default defineConfig(({ mode }) => {
  const standalone = mode === "standalone";
  return {
    root: here,
    base: "./",
    plugins: [
      react(),
      cliff({
        dirs: ["src/locales"],
        dts: "src/types/cliff.d.ts",
        virtualModule: "virtual:cliff",
      }),
      demoAssetsPlugin(),
      ...(standalone ? [viteSingleFile({ removeViteModuleLoader: true })] : []),
    ],
    define: {
      __APP_VERSION__: JSON.stringify(pkg.version),
      __STANDALONE__: JSON.stringify(standalone),
    },
    build: {
      outDir: standalone ? "dist-standalone" : "dist",
      emptyOutDir: true,
      target: "es2022",
      assetsInlineLimit: standalone ? 100_000_000 : 4096,
      chunkSizeWarningLimit: 4096,
      sourcemap: false,
      reportCompressedSize: false,
    },
    worker: { format: "es" },
    server: { host: "127.0.0.1", port: 5273 },
    preview: { port: 5274 },
  };
});
