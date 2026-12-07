import { readdirSync, readFileSync, writeFileSync } from "node:fs";
import { resolve } from "node:path";
import { gzipSync } from "node:zlib";
import { defineConfig, type Plugin } from "vite";

/**
 * GitHub Pages gzips HTML/JS/CSS but sends mesh files (.stl) as they are. UR's binary STLs shrink 4.5x
 * (250 kB -> 56 kB), so the build writes a gzipped copy next to each one in dist/ for <ur5-viewer> to fetch;
 * the originals under robots/ur5/meshes/ stay untouched.
 */
function gzipMeshes(): Plugin {
  return {
    name: "gzip-meshes",
    apply: "build",
    closeBundle() {
      const dir = resolve(__dirname, "dist/ur5/meshes/collision");
      for (const name of readdirSync(dir).filter((f) => f.endsWith(".stl"))) {
        writeFileSync(`${dir}/${name}.gz`, gzipSync(readFileSync(`${dir}/${name}`), { level: 9 }));
      }
    },
  };
}

export default defineConfig({
  plugins: [gzipMeshes()],
  build: {
    // dist/widgets.js is the small lazy loader; each widget becomes its own chunk next to it (see src/loader.ts).
    lib: {
      entry: resolve(__dirname, "src/loader.ts"),
      formats: ["es"],
      fileName: () => "widgets.js",
    },
    outDir: "dist",
    emptyOutDir: true,
    sourcemap: false,
    minify: "esbuild",
  },
  // <ur5-viewer> imports ../robots/ur5/ur5.urdf?raw (one URDF for Python and the browser); the build
  // allows that already, the dev server and vitest need permission to read outside web/.
  server: { fs: { allow: [".."] } },
  test: {
    environment: "node",
    include: ["src/__tests__/**/*.test.ts"],
  },
});
