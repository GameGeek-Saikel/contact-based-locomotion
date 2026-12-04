/// <reference types="vite/client" />

/** Injected by Vite. `package.json` version of the studio. */
declare const __APP_VERSION__: string;

/** True when the bundle was built by `npm run build:standalone`. */
declare const __STANDALONE__: boolean;

declare module "*.glb?url" {
  const src: string;
  export default src;
}

declare module "*.gltf?url" {
  const src: string;
  export default src;
}

declare module "*.fbx?url" {
  const src: string;
  export default src;
}
