import {
  AxesHelper,
  Box3,
  BufferGeometry,
  Color,
  DirectionalLight,
  GridHelper,
  Group,
  HemisphereLight,
  Material,
  Matrix4,
  Mesh,
  MeshStandardMaterial,
  Object3D,
  PerspectiveCamera,
  Scene,
  Sphere,
  SphereGeometry,
  Spherical,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import type { URDFRobot } from "urdf-loader";
import urdfText from "../../../robots/ur5/ur5.urdf?raw";
import ikFixture from "../../fixtures/ur5_ik.json";
import { Pose, Ur5IkFixture, parseUr5, setJoints, toolPose } from "../core/ur5";
export { describe } from "../core/ur5";

/**
 * The three.js half of <ur5-viewer>, loaded on demand so pages without the widget never download three.js.
 * One solid UR5 follows the sliders, and each IK branch is a translucent ghost of it in its own colour.
 * All of them show the URDF's collision primitives at first and Universal Robots' meshes once those load.
 */

export const fixture = ikFixture as Ur5IkFixture;

/** Okabe-Ito, colour-blind safe; black swapped for grey so it reads as a ghost. */
export const BRANCH_COLORS = ["#e69f00", "#56b4e9", "#009e73", "#f0e442", "#0072b2", "#d55e00", "#cc79a7", "#999999"];

export interface Ur5Scene {
  setArm(q: readonly number[]): Pose;
  showGhosts(visible: boolean): void;
  dispose(): void;
}

const ghostMaterial = (color: string) =>
  new MeshStandardMaterial({ color, transparent: true, opacity: 0.3, depthWrite: false });

/** The URDF's collision primitives as one plain shape: shown at once, and kept if the meshes fail. */
function primitives(material: MeshStandardMaterial): URDFRobot {
  const robot = parseUr5(urdfText, "collision");
  robot.traverse((o) => {
    if (o instanceof Mesh) o.material = material;
  });
  return robot;
}

/**
 * Universal Robots ship every link twice: a detailed visual DAE (96k faces in all, 2.1 MB gzipped) and a
 * simple STL (5k faces, 0.25 MB). The browser draws the STL twin of each DAE the URDF names: same shape at
 * a glance, a tenth of the download, and in software WebGL several times cheaper per frame. Each file is
 * fetched once per page, and every arm on it (solid or ghost) shares the one geometry.
 */
const geometries = new Map<string, Promise<BufferGeometry>>();
/** The cached STL geometries: shared by every viewer on the page, so a scene's dispose() leaves them alone. */
const sharedGeometries = new WeakSet<BufferGeometry>();
function loadGeometry(url: string): Promise<BufferGeometry> {
  let geometry = geometries.get(url);
  if (!geometry) {
    geometry = fetchStl(url).then((bytes) => {
      const g = new STLLoader().parse(bytes);
      g.computeVertexNormals(); // UR's STLs store all-zero normals, which would light the arm solid black
      sharedGeometries.add(g);
      return g;
    });
    geometry.catch(() => geometries.delete(url)); // let the next viewer try again
    geometries.set(url, geometry);
  }
  return geometry;
}

/**
 * GitHub Pages sends .stl files uncompressed, so the build also writes a gzipped copy of each (vite.config.ts,
 * 250 kB -> 56 kB for the arm). Fetch that and unzip it here; fall back to the plain file (dev server, an old
 * browser without DecompressionStream, or a missing .gz).
 */
async function fetchStl(url: string): Promise<ArrayBuffer> {
  if (!import.meta.env.DEV && typeof DecompressionStream !== "undefined") {
    const gz = await fetch(`${url}.gz`).catch(() => null);
    if (gz?.ok) {
      const bytes = new Uint8Array(await gz.arrayBuffer());
      if (bytes[0] !== 0x1f || bytes[1] !== 0x8b) return bytes.buffer; // the server already unzipped it
      return new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
    }
  }
  const res = await fetch(url);
  if (!res.ok) throw new Error(`HTTP ${res.status}: ${url}`);
  return res.arrayBuffer();
}

/** Each link's visual mesh, as the URDF names it: link, mesh file, and the visual origin. */
const LINK_MESHES = [...new DOMParser().parseFromString(urdfText, "text/xml").querySelectorAll("link")].flatMap((link) => {
  const mesh = link.querySelector("visual mesh");
  if (!mesh) return [];
  const origin = link.querySelector("visual origin");
  const numbers = (name: string) => (origin?.getAttribute(name) ?? "0 0 0").trim().split(/\s+/).map(Number);
  return [{ link: link.getAttribute("name")!, file: mesh.getAttribute("filename")!, xyz: numbers("xyz"), rpy: numbers("rpy") }];
});

// web/public/ur5/meshes links to robots/ur5/meshes. The dev server serves web/public at the site root; a
// build copies it next to this chunk. (A variable, so Vite leaves the URL to the browser.)
const folder = "ur5/";
const MESH_BASE = import.meta.env.DEV ? new URL(`/${folder}`, location.href).href : new URL(folder, import.meta.url).href;

/**
 * Swap a robot's primitive shapes for Universal Robots' meshes, all or nothing: if any file fails, the
 * primitives stay. The robot object, its joints and its visibility are untouched.
 */
async function dressInMeshes(robot: URDFRobot, material: MeshStandardMaterial): Promise<void> {
  const meshes = await Promise.all(
    LINK_MESHES.map(async ({ link, file, xyz, rpy }) => {
      const url = new URL(file.replace("/visual/", "/collision/").replace(/\.dae$/i, ".stl"), MESH_BASE).href;
      const mesh = new Mesh(await loadGeometry(url), material);
      mesh.position.set(xyz[0], xyz[1], xyz[2]);
      mesh.rotation.set(rpy[0], rpy[1], rpy[2], "ZYX"); // URDF roll-pitch-yaw
      return { link, mesh };
    }),
  );
  robot.traverse((o) => {
    if ((o as Object3D & { isURDFCollider?: boolean }).isURDFCollider) o.visible = false;
  });
  meshes.forEach(({ link, mesh }) => robot.links[link].add(mesh));
}

export function createUr5Scene(canvas: HTMLCanvasElement, target: Pose | null, branches: number[][]): Ur5Scene {
  const renderer = new WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5)); // sharper costs GPU time on every frame

  const scene = new Scene();
  scene.add(new HemisphereLight(0xffffff, 0x445566, 2.2));
  const sun = new DirectionalLight(0xffffff, 1.6);
  sun.position.set(2, 3, 1.5);
  scene.add(sun);
  scene.add(new GridHelper(2, 20, new Color(0x888888), new Color(0x888888).multiplyScalar(0.6)));

  // URDF is z-up, three.js is y-up: everything robot-side lives in one rotated group.
  const world = new Group();
  world.rotation.x = -Math.PI / 2;
  scene.add(world);

  // Every arm starts as primitives and is dressed in UR's meshes once they arrive (or stays as it is).
  const arm = primitives(new MeshStandardMaterial({ color: 0x7a8794 }));
  world.add(arm);
  const ghosts = branches.map((q, i) => {
    const material = ghostMaterial(BRANCH_COLORS[i % BRANCH_COLORS.length]);
    const g = primitives(material);
    setJoints(g, q);
    g.visible = false;
    world.add(g);
    return { robot: g, material };
  });

  if (target) {
    // The pose every ghost's tool sits on: a gold ball with x/y/z axes (red, green, blue), big enough to spot.
    const marker = new Group();
    marker.add(new AxesHelper(0.2), new Mesh(new SphereGeometry(0.03), new MeshStandardMaterial({ color: 0xe6b800 })));
    marker.matrixAutoUpdate = false;
    marker.matrix.copy(new Matrix4().set(...(target.flat() as Parameters<Matrix4["set"]>)));
    world.add(marker);
  }

  const camera = new PerspectiveCamera(40, 1, 0.01, 20);
  camera.position.set(0.95, 0.8, 1.1); // only the viewing direction matters: frame() sets the distance
  // The wheel zooms only with Ctrl/Cmd (a trackpad pinch sends ctrlKey); a plain wheel scrolls the page.
  // Registered before OrbitControls so it decides first; the second listener re-enables pinch on touch.
  canvas.addEventListener("wheel", (e) => (controls.enableZoom = e.ctrlKey || e.metaKey));
  const controls = new OrbitControls(camera, canvas);
  canvas.addEventListener("wheel", () => (controls.enableZoom = true));
  if (window.matchMedia?.("(pointer: coarse)").matches) canvas.style.touchAction = "pan-y"; // vertical swipes scroll
  controls.target.set(0, 0.3, 0);

  // Fit everything worth seeing (the arm, every ghost, the target) into the canvas, whatever its shape: the
  // camera sits far enough back that their bounding sphere fits the narrower of the two fields of view. It
  // refits when the canvas is resized, until the learner moves the view themselves.
  let learnerMoved = false;
  controls.addEventListener("start", () => (learnerMoved = true));
  const frameAll = () => {
    scene.updateMatrixWorld(true);
    const sphere = new Box3().setFromObject(world).getBoundingSphere(new Sphere());
    const vertical = (camera.fov * Math.PI) / 180;
    const narrowest = camera.aspect < 1 ? 2 * Math.atan(Math.tan(vertical / 2) * camera.aspect) : vertical;
    const direction = camera.position.clone().sub(controls.target).normalize();
    controls.target.copy(sphere.center);
    camera.position.copy(sphere.center).addScaledVector(direction, (1.05 * sphere.radius) / Math.sin(narrowest / 2));
    controls.update();
    controls.saveState(); // "0" and reset() come back to this view
  };

  // At most one render per display frame, however many slider or orbit events arrive in between.
  let frame = 0;
  let disposed = false;
  const render = () => {
    if (disposed) return; // e.g. meshes that arrive after the widget left the page
    frame ||= requestAnimationFrame(() => {
      frame = 0;
      renderer.render(scene, camera);
    });
  };
  controls.addEventListener("change", render);

  // Keyboard view control: arrows turn the camera around the arm, +/- zoom, 0 resets.
  const view = new Spherical();
  const moveCamera = (turn: number, tilt: number, zoom: number) => {
    learnerMoved = true;
    view.setFromVector3(camera.position.clone().sub(controls.target));
    view.theta += turn;
    view.phi = Math.min(Math.PI - 0.05, Math.max(0.05, view.phi + tilt));
    view.radius = Math.min(4, Math.max(0.4, view.radius * zoom));
    camera.position.copy(controls.target).add(new Vector3().setFromSpherical(view));
    controls.update();
  };
  const keys: Record<string, () => void> = {
    ArrowLeft: () => moveCamera(-0.15, 0, 1),
    ArrowRight: () => moveCamera(0.15, 0, 1),
    ArrowUp: () => moveCamera(0, -0.1, 1),
    ArrowDown: () => moveCamera(0, 0.1, 1),
    "+": () => moveCamera(0, 0, 0.9),
    "=": () => moveCamera(0, 0, 0.9),
    "-": () => moveCamera(0, 0, 1.1),
    "0": () => controls.reset(),
  };
  canvas.addEventListener("keydown", (e) => {
    if (!keys[e.key]) return;
    e.preventDefault();
    keys[e.key]();
  });

  const resize = () => {
    const { clientWidth: w, clientHeight: h } = canvas;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    if (!learnerMoved) frameAll();
    render();
  };
  const observer = new ResizeObserver(resize);
  observer.observe(canvas);

  // On failure an arm keeps its primitives: same kinematics, plainer shapes.
  // Materials belong to this scene, never to the module: three.js attaches a per-renderer listener to each
  // material it draws, so a material shared across scenes would keep every disposed renderer alive.
  const grey = new MeshStandardMaterial({ color: 0xc9ced3, metalness: 0.1, roughness: 0.6 });
  for (const { robot, material } of [{ robot: arm, material: grey }, ...ghosts]) {
    dressInMeshes(robot, material).then(render, () => {});
  }

  return {
    setArm(q) {
      const pose = toolPose(arm, q);
      render();
      return pose;
    },
    showGhosts(visible) {
      ghosts.forEach((g) => (g.robot.visible = visible));
      render();
    },
    dispose() {
      disposed = true;
      cancelAnimationFrame(frame);
      observer.disconnect();
      controls.dispose();
      // Free this scene's GPU objects: every material, and every geometry except the page-wide STL cache.
      scene.traverse((o) => {
        const drawn = o as Object3D & { geometry?: BufferGeometry; material?: Material | Material[] };
        if (drawn.geometry && !sharedGeometries.has(drawn.geometry)) drawn.geometry.dispose();
        if (drawn.material) [drawn.material].flat().forEach((m) => m.dispose());
      });
      grey.dispose(); // not in `world` until the meshes arrive
      renderer.dispose();
      renderer.forceContextLoss(); // release the WebGL context now, not when the browser hits its cap
    },
  };
}
