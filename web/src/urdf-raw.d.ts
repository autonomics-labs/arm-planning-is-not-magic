/// <reference types="vite/client" />
// vite/client: import.meta.env.DEV (widgets/ur5-scene.ts).
// Vite's `?raw` import: the file's text, bundled (used for robots/ur5/ur5.urdf).
declare module "*.urdf?raw" {
  const text: string;
  export default text;
}
