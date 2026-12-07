#!/usr/bin/env python3
"""
Headless Playwright/Chromium frame-time benchmark for the built web widgets.

Drives a realistic drag/slider interaction for each widget in ``web/dist``
(``cspace-twin``, ``edge-tunnel``, ``toppra-phase-plane``, ``path-smoothing``,
``ur5-viewer``) over N animation frames and reports:
  - main-thread frame work time (sync event handler + rAF paint callback)
  - wall-clock rAF frame interval (captures WebGL / compositor backpressure)
against the 16.7 ms (60 fps) budget.

Widgets already exported by ``web/dist/widgets.js`` are loaded directly from
the built bundle; any widget not yet registered in ``web/dist/widgets.js`` is
loaded via Vite's local dev server from ``web/src/widgets/*.ts``.

Usage:
    python benchmarks/widget_perf.py
    python benchmarks/widget_perf.py --frames 45
"""

import argparse
import functools
import http.server
import re
import socket
import socketserver
import subprocess
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = ROOT / "web"
DIST_DIR = WEB_DIR / "dist"
BUDGET_MS = 16.7

WIDGET_SPECS: List[Dict[str, str]] = [
    {
        "tag": "cspace-twin",
        "module": "/src/widgets/cspace-twin.ts",
        "register": "registerCSpaceTwin",
        "attrs": 'data-preset="chapter01"',
        "interaction": "drag Obstacle 1 across Workspace (cspaceGrid(180) + dual-canvas repaint)",
    },
    {
        "tag": "cspace-twin-slider",
        "tag_name": "cspace-twin",
        "module": "/src/widgets/cspace-twin.ts",
        "register": "registerCSpaceTwin",
        "attrs": 'data-preset="chapter01"',
        "interaction": "sweep Obstacle 1 radius slider (cspaceGrid(180) + dual-canvas repaint)",
    },
    {
        "tag": "edge-tunnel",
        "module": "/src/widgets/edge-tunnel.ts",
        "register": "registerEdgeTunnel",
        "attrs": 'data-preset="chapter04" data-edge-step="0.50"',
        "interaction": "sweep edge-step slider + wall-radius slider (evaluateEdgeTunnelling + cspaceGrid)",
    },
    {
        "tag": "toppra-phase-plane",
        "module": "/src/widgets/toppra-phase-plane.ts",
        "register": "registerToppraPhasePlane",
        "attrs": 'data-preset="chapter08"',
        "interaction": "sweep v_max slider 0.3..2.9 (solveTopp(200) + scurve + 4-canvas repaint)",
    },
    {
        "tag": "path-smoothing",
        "module": "/src/widgets/path-smoothing.ts",
        "register": "registerPathSmoothing",
        "attrs": 'data-preset="chapter06" data-shortcut-iterations="0"',
        "interaction": "sweep shortcut-iterations slider 0..60 (smoothPath + dual-canvas repaint)",
    },
    {
        "tag": "path-smoothing-drag",
        "tag_name": "path-smoothing",
        "module": "/src/widgets/path-smoothing.ts",
        "register": "registerPathSmoothing",
        "attrs": 'data-preset="chapter06" data-shortcut-iterations="20"',
        "interaction": "drag Obstacle 1 across Workspace (cspaceGrid(180) + RRT replan + smoothPath)",
    },
    {
        "tag": "ur5-viewer-solid",
        "tag_name": "ur5-viewer",
        "module": "/src/widgets/ur5-viewer.ts",
        "register": "registerUr5Viewer",
        "attrs": 'data-preset="chapter02"',
        "interaction": "sweep q1 slider -2.0..+2.0 without ghosts (Three.js WebGL + URDF FK)",
    },
    {
        "tag": "ur5-viewer",
        "module": "/src/widgets/ur5-viewer.ts",
        "register": "registerUr5Viewer",
        "attrs": 'data-preset="chapter03"',
        "interaction": "sweep q1 slider -2.0..+2.0 with 8 IK ghosts visible (Three.js WebGL + URDF FK)",
    },
]


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _serve_dist(directory: Path) -> Tuple[socketserver.ThreadingTCPServer, str]:
    handler = functools.partial(_QuietHandler, directory=str(directory))
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}"


def _start_vite() -> Tuple[subprocess.Popen, str]:
    port = _free_port()
    vite_bin = WEB_DIR / "node_modules" / ".bin" / "vite"
    proc = subprocess.Popen(
        [str(vite_bin), "--host", "127.0.0.1", "--port", str(port), "--strictPort"],
        cwd=str(WEB_DIR),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    assert proc.stdout is not None
    ansi_re = re.compile(r"\x1b\[[0-9;]*m")
    for raw_line in proc.stdout:
        line = ansi_re.sub("", raw_line)
        if "Local:" in line or f":{port}" in line:
            def _drain(pipe):
                for _ in pipe:
                    pass
            threading.Thread(target=_drain, args=(proc.stdout,), daemon=True).start()
            return proc, f"http://127.0.0.1:{port}"
    proc.terminate()
    raise RuntimeError("Vite exited before becoming ready")


RAF_PROBE_JS = """
(() => {
  window.__benchRafTimes = [];
  const orig = window.requestAnimationFrame.bind(window);
  window.requestAnimationFrame = (cb) => {
    return orig((ts) => {
      const t0 = performance.now();
      cb(ts);
      window.__benchRafTimes.push(performance.now() - t0);
    });
  };
})();
"""


WAIT_UPGRADE_JS = """
async (tag) => {
  const el = document.querySelector(tag);
  if (!el) throw new Error(`Element <${tag}> not found`);
  let root = null;
  const deadline = performance.now() + 12000;
  while (performance.now() < deadline) {
    root = el.shadowRoot;
    if (root && root.querySelector("canvas") && root.querySelector("input[type='range']")) {
      if (tag !== "ur5-viewer" || root.querySelectorAll("input[type='range']").length >= 6) break;
    }
    await new Promise((r) => setTimeout(r, 25));
  }
  if (!root || !root.querySelector("canvas")) {
    throw new Error(`<${tag}> did not upgrade within timeout (defined=${!!customElements.get(tag)})`);
  }
  await new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r)));
}
"""


DRIVE_SLIDER_JS = """
async ({ id, tag, frames }) => {
  const el = document.querySelector(tag);
  const root = el.shadowRoot;
  const nextFrame = () => new Promise((resolve) => requestAnimationFrame((ts) => resolve(ts)));

  let stepFn;
  let verifyChange = () => true;

  if (id === "cspace-twin-slider") {
    const slider = root.getElementById("r1-slider");
    const before = el.getState().obstacles[0].r;
    stepFn = (i) => {
      const val = 0.10 + (i / Math.max(1, frames - 1)) * 0.35;
      slider.value = val.toFixed(2);
      slider.dispatchEvent(new Event("input", { bubbles: true }));
    };
    verifyChange = () => Math.abs(el.getState().obstacles[0].r - before) > 0.1;
  } else if (id === "edge-tunnel") {
    const stepSlider = root.getElementById("step-slider");
    const radSlider = root.getElementById("rad-slider");
    const before = el.getState().edgeStep;
    stepFn = (i) => {
      const val = 0.04 + (i / Math.max(1, frames - 1)) * 1.76;
      stepSlider.value = val.toFixed(2);
      stepSlider.dispatchEvent(new Event("input", { bubbles: true }));
      const rad = 0.05 + (i / Math.max(1, frames - 1)) * 0.20;
      radSlider.value = rad.toFixed(2);
      radSlider.dispatchEvent(new Event("input", { bubbles: true }));
    };
    verifyChange = () => Math.abs(el.getState().edgeStep - before) > 0.1;
  } else if (id === "toppra-phase-plane") {
    const slider = root.getElementById("v-slider");
    const beforeV = el.getState().vMax;
    stepFn = (i) => {
      const val = 0.3 + (i / Math.max(1, frames - 1)) * 2.6;
      slider.value = val.toFixed(2);
      slider.dispatchEvent(new Event("input", { bubbles: true }));
    };
    verifyChange = () => Math.abs(el.getState().vMax - beforeV) > 1.0;
  } else if (id === "path-smoothing") {
    const slider = root.getElementById("iters-slider");
    const before = el.getState().shortcutIterations;
    stepFn = (i) => {
      const val = Math.round((i / Math.max(1, frames - 1)) * 60);
      slider.value = String(val);
      slider.dispatchEvent(new Event("input", { bubbles: true }));
    };
    verifyChange = () => el.getState().shortcutIterations !== before;
  } else if (id === "ur5-viewer" || id === "ur5-viewer-solid") {
    const toggle = root.querySelector(".toggle");
    if (id === "ur5-viewer" && toggle && toggle.getAttribute("aria-pressed") !== "true") {
      toggle.click();
      await nextFrame();
    }
    const slider = root.querySelectorAll("input[type='range']")[0];
    const readout = root.querySelector(".readout");
    const before = readout.textContent;
    stepFn = (i) => {
      const val = -2.0 + (i / Math.max(1, frames - 1)) * 4.0;
      slider.value = val.toFixed(3);
      slider.dispatchEvent(new Event("input", { bubbles: true }));
    };
    verifyChange = () => readout.textContent !== before;
  }

  for (let w = 0; w < 3; w++) {
    stepFn(w);
    await nextFrame();
  }

  const workSamples = [];
  const rafIntervals = [];
  let prevTs = await nextFrame();

  for (let i = 0; i < frames; i++) {
    window.__benchRafTimes.length = 0;
    const t0 = performance.now();
    stepFn(i);
    const syncMs = performance.now() - t0;
    const ts = await nextFrame();
    const rafMs = window.__benchRafTimes.reduce((acc, v) => acc + v, 0);
    workSamples.push(syncMs + rafMs);
    rafIntervals.push(ts - prevTs);
    prevTs = ts;
  }

  return { workSamples, rafIntervals, verified: verifyChange() };
}
"""


def _drive_mouse_drag(page, tag: str, frames: int, world_lim: float, start_obs: Tuple[float, float]) -> Dict[str, Any]:
    """Use real Playwright mouse events to drag Obstacle 1 across the Workspace canvas."""
    rect = page.evaluate(
        "(t) => { const r = document.querySelector(t).shadowRoot.getElementById('ws-canvas').getBoundingClientRect(); return {left:r.left, top:r.top, width:r.width, height:r.height}; }",
        tag,
    )
    before_cx = page.evaluate("(t) => document.querySelector(t).getState().obstacles[0].cx", tag)

    def world_to_client(wx: float, wy: float) -> Tuple[float, float]:
        cx = rect["left"] + ((wx + world_lim) / (2.0 * world_lim)) * rect["width"]
        cy = rect["top"] + ((world_lim - wy) / (2.0 * world_lim)) * rect["height"]
        return cx, cy

    sx, sy = world_to_client(*start_obs)
    page.mouse.move(sx, sy)
    page.mouse.down()

    work_samples: List[float] = []
    raf_intervals: List[float] = []

    for w in range(3):
        tx, ty = world_to_client(start_obs[0] - 0.1 * (w + 1), start_obs[1] - 0.05 * (w + 1))
        page.mouse.move(tx, ty)
        page.evaluate("() => new Promise(r => requestAnimationFrame(r))")

    prev_ts = page.evaluate("() => new Promise(r => requestAnimationFrame(ts => r(ts)))")
    for i in range(frames):
        frac = i / max(1, frames - 1)
        wx = start_obs[0] - 0.45 * frac
        wy = start_obs[1] - 0.30 * np.sin(frac * np.pi)
        tx, ty = world_to_client(float(wx), float(wy))
        page.evaluate("() => { window.__benchRafTimes.length = 0; }")
        page.mouse.move(tx, ty)
        res = page.evaluate(
            "() => new Promise(r => requestAnimationFrame(ts => { const rafMs = window.__benchRafTimes.reduce((a,b)=>a+b,0); r({ts, rafMs}); }))"
        )
        work_samples.append(float(res["rafMs"]))
        raf_intervals.append(float(res["ts"] - prev_ts))
        prev_ts = res["ts"]

    page.mouse.up()
    after_cx = page.evaluate("(t) => document.querySelector(t).getState().obstacles[0].cx", tag)
    return {
        "workSamples": work_samples,
        "rafIntervals": raf_intervals,
        "verified": abs(after_cx - before_cx) > 0.05,
    }


POINTERMOVE_PROBE_JS = """
(tag) => {
  const ws = document.querySelector(tag).shadowRoot.getElementById("ws-canvas");
  window.__benchPointerTimes = [];
  ws.addEventListener("pointermove", () => {
    window.__benchPointerStart = performance.now();
  }, true);
  ws.addEventListener("pointermove", () => {
    if (window.__benchPointerStart !== undefined) {
      window.__benchPointerTimes.push(performance.now() - window.__benchPointerStart);
    }
  }, false);
}
"""


def _benchmark_widget(page, base_url: str, spec: Dict[str, str], use_dist: bool, frames: int) -> Dict[str, Any]:
    bench_id = spec["tag"]
    tag = spec.get("tag_name", spec["tag"])
    script_tag = (
        '<script type="module" src="/widgets.js"></script>'
        if use_dist
        else (
            f'<script type="module">'
            f'import {{ {spec["register"]} }} from "{spec["module"]}";'
            f'{spec["register"]}();'
            f"</script>"
        )
    )
    html = f"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><style>body{{max-width:920px;margin:20px auto;}}</style></head>
<body>
  <{tag} {spec["attrs"]}></{tag}>
  {script_tag}
</body></html>"""

    page_url = f"{base_url}/__bench_{bench_id}.html"
    page.route(page_url, lambda route: route.fulfill(status=200, content_type="text/html", body=html))
    page.add_init_script(RAF_PROBE_JS)
    errors: List[str] = []
    page.on("pageerror", lambda exc: errors.append(str(exc)))
    page.goto(page_url, wait_until="networkidle")
    page.evaluate(WAIT_UPGRADE_JS, tag)

    if bench_id == "cspace-twin":
        page.evaluate(POINTERMOVE_PROBE_JS, tag)
        data = _drive_mouse_drag(page, tag, frames, world_lim=2.0, start_obs=(0.9, 0.7))
        ptr_times = page.evaluate("() => window.__benchPointerTimes")
        sync_tail = (
            ptr_times[-len(data["workSamples"]):]
            if len(ptr_times) >= len(data["workSamples"])
            else [0.0] * len(data["workSamples"])
        )
        data["workSamples"] = [w + s for w, s in zip(data["workSamples"], sync_tail)]
    elif bench_id == "path-smoothing-drag":
        page.evaluate(POINTERMOVE_PROBE_JS, tag)
        data = _drive_mouse_drag(page, tag, frames, world_lim=2.02, start_obs=(1.15, 0.75))
        ptr_times = page.evaluate("() => window.__benchPointerTimes")
        sync_tail = (
            ptr_times[-len(data["workSamples"]):]
            if len(ptr_times) >= len(data["workSamples"])
            else [0.0] * len(data["workSamples"])
        )
        data["workSamples"] = [w + s for w, s in zip(data["workSamples"], sync_tail)]
    else:
        data = page.evaluate(DRIVE_SLIDER_JS, {"id": bench_id, "tag": tag, "frames": frames})

    work = np.asarray(data["workSamples"], dtype=float)
    intervals = np.asarray(data["rafIntervals"], dtype=float)
    is_mouse_ipc = bench_id in ("cspace-twin", "path-smoothing-drag")
    # For in-page rAF loops, check both JS work (<= 16.7 ms) and wall-clock rAF cadence (<= 20.0 ms,
    # catching GPU/WebGL compositor stalls like SwiftShader on 3D scenes).
    within_budget = bool(np.percentile(work, 95) <= BUDGET_MS) and (
        is_mouse_ipc or bool(np.percentile(intervals, 95) <= 20.0)
    )
    return {
        "id": bench_id,
        "tag": tag,
        "source": "web/dist/widgets.js" if use_dist else f"vite:{spec['module']}",
        "interaction": spec["interaction"],
        "frames": int(frames),
        "verified": bool(data["verified"]),
        "median_ms": float(np.median(work)),
        "p95_ms": float(np.percentile(work, 95)),
        "max_ms": float(np.max(work)),
        "raf_median_ms": float(np.median(intervals)),
        "raf_p95_ms": float(np.percentile(intervals, 95)),
        "within_budget": within_budget,
        "errors": errors,
    }


def _check_dist_tags(dist_url: str, browser) -> set[str]:
    if not (DIST_DIR / "widgets.js").exists():
        return set()
    tags = sorted({s.get("tag_name", s["tag"]) for s in WIDGET_SPECS})
    # widgets.js loads a widget's chunk only when one of its elements is on the page (web/src/loader.ts).
    elements = "".join(f"<{t}></{t}>" for t in tags)
    page = browser.new_page(viewport={"width": 1100, "height": 900})
    probe_url = f"{dist_url}/__probe.html"
    page.route(
        probe_url,
        lambda route: route.fulfill(
            status=200,
            content_type="text/html",
            body=f'<!doctype html>{elements}<script type="module" src="/widgets.js"></script>',
        ),
    )
    page.goto(probe_url, wait_until="networkidle")
    defined = page.evaluate(
        "(tags) => tags.filter((t) => !!customElements.get(t))",
        tags,
    )
    page.close()
    return set(defined)


def run_widget_benchmarks(frames: int = 45) -> List[Dict[str, Any]]:
    dist_server, dist_url = _serve_dist(DIST_DIR)
    vite_proc: Optional[subprocess.Popen] = None
    vite_url: Optional[str] = None
    results: List[Dict[str, Any]] = []
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            try:
                dist_tags = _check_dist_tags(dist_url, browser)
                need_vite = any(s.get("tag_name", s["tag"]) not in dist_tags for s in WIDGET_SPECS)
                if need_vite:
                    vite_proc, vite_url = _start_vite()

                for spec in WIDGET_SPECS:
                    tag = spec.get("tag_name", spec["tag"])
                    use_dist = tag in dist_tags
                    base_url = dist_url if use_dist else vite_url
                    assert base_url is not None
                    page = browser.new_page(viewport={"width": 1100, "height": 900})
                    try:
                        res = _benchmark_widget(page, base_url, spec, use_dist=use_dist, frames=frames)
                        results.append(res)
                    finally:
                        page.close()
            finally:
                browser.close()
    finally:
        dist_server.shutdown()
        if vite_proc is not None:
            vite_proc.terminate()
            try:
                vite_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                vite_proc.kill()
    return results


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", type=int, default=45, help="Frames per widget interaction (default: 45)")
    args = parser.parse_args(argv)

    results = run_widget_benchmarks(frames=args.frames)
    print(f"Widget frame-time check (budget = {BUDGET_MS} ms / 60 fps, frames={args.frames}):")
    print(
        f"{'Widget':<21} {'Work Med':>9} {'Work p95':>9} {'rAF Med':>9} {'rAF p95':>9} {'Verified':>9}  Budget"
    )
    print("-" * 82)
    for r in results:
        status = "OK" if r["within_budget"] else f"OVER (>{BUDGET_MS}ms)"
        print(
            f"{r['id']:<21} {r['median_ms']:>8.2f}m {r['p95_ms']:>8.2f}m "
            f"{r['raf_median_ms']:>8.2f}m {r['raf_p95_ms']:>8.2f}m {str(r['verified']):>9}  {status}"
        )
        if r["errors"]:
            print(f"  errors: {r['errors']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
