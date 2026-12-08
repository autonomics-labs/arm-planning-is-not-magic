/**
 * The eager "everything" module: every widget in `src/widgets.json`, registered at once, plus the course's core
 * algorithms. The vitest suites and the dev playground (index.html) use it; the docs load `loader.ts`, which
 * registers each widget only when its element is near the viewport.
 */

import MANIFEST from "./widgets.json";

export * from "./core/index";

const MODULES = import.meta.glob<Record<string, () => void>>("./widgets/*.ts", { eager: true });
for (const [tag, register] of Object.entries(MANIFEST)) MODULES[`./widgets/${tag}.ts`][register]();
