# Web Widgets (`web/`)

Zero-framework TypeScript core and interactive Web Components embedded directly in the MkDocs documentation site (`docs/` chapters) and previewed locally via Vite.

---

## Architecture: Core vs. Widgets

```
web/
├── src/
│   ├── core/                # Pure math, collision, planners & timing (no DOM)
│   │   ├── prng.ts          # mulberry32 32-bit PRNG (bit-for-bit match with Python)
│   │   ├── planar2link.ts   # 2-link FK/IK, segment-circle clearance, C-space grid
│   │   ├── planners.ts      # Seeded RRT, RRT-Connect, RRT*, Lazy PRM + live onEvent()
│   │   ├── edgeCheck.ts     # Discrete sampling vs. continuous reference sweep
│   │   ├── toppra.ts        # Grid TOPP-RA phase plane + 1-DOF S-curve timing
│   │   └── index.ts         # Public core exports + presets
│   ├── widgets/             # Standalone Custom Elements (Canvas2D / Shadow DOM)
│   │   ├── cspace-twin.ts         # <cspace-twin>        (Widget 1, Chapter 01)
│   │   ├── edge-tunnel.ts         # <edge-tunnel>        (Widget 3, Chapter 04/05)
│   │   └── toppra-phase-plane.ts  # <toppra-phase-plane> (Widget 5, Chapter 08)
│   ├── __tests__/           # Vitest unit & golden-fixture parity suites
│   └── widgets.ts           # Single ES module entrypoint -> web/dist/widgets.js
├── fixtures/                # Golden JSON outputs exported from Python source of truth
├── index.html               # Local Playground gallery preview (`npm --prefix web run dev`)
├── vite.config.ts           # Builds ES module `dist/widgets.js`
└── tsconfig.json
```

Keeping `src/core/` DOM-free makes every algorithm unit-testable in Node against Python outputs and reusable across multiple interactive widgets.

---

## The `data-*` Embed Contract

The GitHub Pages workflow runs `npm --prefix web ci && npm --prefix web run build`, copies `web/dist/*` to `docs/assets/widgets/`, and loads `assets/widgets/widgets.js` with `type="module"` in `mkdocs.yml`.

Every widget follows four rules so pages degrade gracefully when JS or `web/dist/` is absent:

1. **Single ES module bundle (`web/dist/widgets.js`):** Core widgets bundle their Shadow DOM CSS inline (zero external CSS requests). Any optional lazy assets/chunks (such as `three`) are emitted next to `widgets.js` in `web/dist/` and resolved relative to `import.meta.url`.
2. **Light-DOM static fallback:** Chapters embed raw HTML wrapping the static PNG figure:
   ```html
   <cspace-twin data-preset="chapter01">
     <img src="figures/01_cspace_2link_twin.png" alt="2-link workspace and C-space twin">
   </cspace-twin>
   ```
   Widgets use `this.attachShadow({ mode: "open" })` **without a `<slot>`**, so the fallback `<img>` renders when scripts do not load and disappears automatically once the custom element upgrades.
3. **`data-*` attribute configuration only:** Options pass through attributes (`data-preset`, `data-q`, `data-edge-step`, `data-order`, `data-v-max`, etc.).
4. **Theme & cleanup:** Components read MkDocs Material's `[data-md-color-scheme="slate"]` via CSS custom properties, cancel pending `requestAnimationFrame` work in `disconnectedCallback()`, and respect `prefers-reduced-motion`.

---

## Golden Fixture Sync Contract (`tools/export_fixtures.py`)

Python remains the single source of truth. [`tools/export_fixtures.py`](../tools/export_fixtures.py) exports deterministic JSON files into `web/fixtures/`:

| Fixture | Verified in TS (`vitest`) | Python source of truth |
|---|---|---|
| `prng.json` | Exact uint32/float64 `mulberry32` parity across seeds | `Mulberry32` in `tools/export_fixtures.py` |
| `kinematics_2link.json` | Exact FK positions & `41x41` link C-obstacle grids | `Planar2LinkRobot` |
| `collision.json` | 2D segment-to-circle and arm-to-circle collision cases | `point_to_segment_distance_2d` / `core.collision_manager` |
| `planners_2link.json` | Seeded RRT, RRT-Connect, RRT*, PRM traces (stats, paths, events) | `planners/scratch.py` driven by `Mulberry32` |
| `toppra.json` | MVC, controllable sets, duration, and 1-DOF S-curve profiles | Real `toppra` & `ruckig` libraries |

- Python drift check (run in CI): `python tools/export_fixtures.py --check`
- TypeScript parity check (run in Vitest): `npm --prefix web test`

---

## How to Add a Widget in 5 Steps

The widgets are frozen (CONTRIBUTING.md, "What a change may touch"): a new one needs an issue first. These steps are for
reworking one.

1. **Add or reuse pure logic in `web/src/core/`:** Keep kinematics, collision, or planner logic framework- and DOM-free, exporting types cleanly from `web/src/core/index.ts`.
2. **Export golden fixtures in Python (`tools/export_fixtures.py`):** Emit deterministic expected outputs into `web/fixtures/<topic>.json` and register it with `--check`.
3. **Create the Web Component in `web/src/widgets/<widget-name>.ts`:** Extend `HTMLElement` (with an SSR-safe `typeof HTMLElement !== "undefined"` guard), attach Shadow DOM with no `<slot>`, configure via `observedAttributes` (`data-*`), support dark/light Material tokens and keyboard `aria-label`s, and export a `register<Name>()` helper.
4. **Register it once:** add `"<tag>": "register<Name>"` to `web/src/widgets.json`, the one list of widgets (the loader, `src/widgets.ts`, the site tools and the accessibility tests read it), and replace the matching placeholder slot in `web/index.html`.
5. **Write Vitest + parity tests in `web/src/__tests__/`:** Verify core parity against `web/fixtures/*.json` and upgrade/interaction behavior under `@vitest-environment jsdom`, then run the checks below.

---

## Testing & Building

```bash
# 1. Install locked dependencies (matches CI)
npm --prefix web ci

# 2. Run unit tests & Python fixture parity suite
npm --prefix web test

# 3. Type-check strictly and bundle web/dist/widgets.js
npm --prefix web run build

# 4. Preview the full gallery interactively in a browser
npm --prefix web run dev
```

Also verify Python stays in sync with `web/fixtures/`:

```bash
python tools/export_fixtures.py --check
```
