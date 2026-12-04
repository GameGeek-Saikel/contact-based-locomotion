# Third-party notices

The CBL Parameter Studio is released under the MIT license (see LICENSE).
It bundles the following third-party packages. Each remains under its own license.

## Runtime dependencies

| Package | Version range | License | Purpose |
|---|---|---|---|
| react | ^19.3.1 | MIT | UI runtime |
| react-dom | ^19.3.1 | MIT | UI rendering |
| three | ^0.187.0 | MIT | 3D scene, skeleton, animation, loaders |
| zustand | ^5.1.0 | MIT | State containers |
| zod | ^4.6.7 | MIT | Session document validation |
| immer | ^11.0.0 | MIT | Immutable store updates |
| @cliff-format/core | ^0.2.0 | MIT | CLIFF 1.1 data model, parser, serializer, validator |
| @cliff-format/i18n | ^0.2.0 | MIT | CLIFF runtime, ICU formatting, React adapter |
| messageformat | ^4.1.0 | Apache-2.0 | ICU MessageFormat runtime used by `@cliff-format/i18n` |
| @messageformat/icu-messageformat-1 | ^0.13.0 | Apache-2.0 | ICU MessageFormat 1 compiler used by `@cliff-format/i18n` |

## Build and test dependencies

| Package | Version range | License | Purpose |
|---|---|---|---|
| vite | ^8.3.8 | MIT | Bundler and dev server |
| @vitejs/plugin-react | ^6.3.0 | MIT | React transform |
| vite-plugin-singlefile | ^2.3.4 | MIT | Single-file build |
| @cliff-format/vite | ^0.2.0 | MIT | `.cliff` imports and the `virtual:cliff` module |
| typescript | ^5.9.3 | Apache-2.0 | Type checking |
| vitest | ^5.1.1 | MIT | Unit tests |
| @playwright/test | ^1.65.1 | Apache-2.0 | End-to-end tests |
| jsdom | ^27.0.0 | MIT | DOM test environment |
| @types/react, @types/react-dom, @types/three, @types/node | see package.json | MIT | Type definitions |

## Notes

- Three.js ships its official loaders (GLTFLoader, FBXLoader, OrbitControls, SkeletonUtils, MeshoptDecoder)
  inside the package; they are bundled from `node_modules`, never fetched from a CDN.
- The demo bundle reads Universal Animation Library packs (UAL1, UAL2, and the Jog entry supplement)
  from `Demo/Assets`. Those packs are CC0 1.0; the source tree keeps them out of the build, and the
  release archive ships them under `Demo/Assets` so the Studio works without a separate download.
- No fonts, images, or other assets are downloaded from external hosts at runtime.
- The exact versions installed are pinned in `package-lock.json`. Full license texts ship inside each
  package under `node_modules/<package>/LICENSE`.
