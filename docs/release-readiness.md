# KHR3 0.10.0 verification and limitations

This checkout preserves the four-package architecture: glTF extension loading and authoring in Core, exact modular construction in C12, road geometry in Roads, and heightfield terrain in World. Rapier owns the simulation.

## Corrections and migration

- The React adapter uses collider geometry and density for Rapier mass, center of mass and inertia. It retains authored mass properties as metadata. This behavior change from 0.9 warrants a pre-1.0 minor release. All four packages use 0.10.0 together.
- Strict TypeScript consumers no longer need the previous test-only private-path mapping. The shipped React entry supplies React Three Rapier 2.2's missing math aliases through Rapier's public types. No dependency files are patched.
- Reproduced: glTF 2.1 was rejected by the byte loader but accepted by the production plugin. All loading paths now enforce the supported document/minimum-version boundary. Existing 2.0 fixtures still load.
- The former browser check used uncompressed KTX2Exporter output. It could not verify Basis decoding. The replacement tests real ETC1S and UASTC payloads, worker/WASM transcoding, GPU upload/readback, preload and the mounted hook. CI and publication require them.

## Repeatable checks

Run individually from the repository root using Node 24 or 26:

```sh
npm ci
npm run typecheck
npm run build
npm test
npx playwright install chromium
npm run test:browser
npm run bench --workspace @khr3/c12
```

`npm test` packs the release files and installs them into an isolated temporary application. It first installs Core with Three.js alone, then adds all four packages and the pinned React/Rapier peers. It strictly compiles and executes all 23 README/API examples without TypeScript path aliases or `skipLibCheck`.

| Runtime check | Evidence exercised |
| --- | --- |
| Mass properties | A mounted unit box has density-derived mass, centered COM and geometric inertia despite different authored metadata; density changes recompute mass/inertia; changing `fixedRoot` restores a dynamic body. |
| Joint loops | An R3F assembly with three connections checks free rotation around a shared anchor, signed limits, independent joint lookups, and cleanup on unmount and remount. |
| Articulation | An exported/reloaded cabinet with a hinged door, fixed handle, sliding drawer and rotating latch settles onto generated road triangles over 360 steps. Checks contact events, nested joint connectivity, limits, friction and sensor enter/exit. |
| Collision filtering | Independent assets share system names per world. Allow lists, exclusions, a unilateral veto and unfiltered terrain are tested against actual contact manifolds and separation response. |
| C12 | Three-storey towers at all 12 yaws, exact pose serialization, atomic blueprint failure and removal of all unsupported dependents. The placement benchmark constructs 2,941 pieces. |
| Roads | Two junctions in one connected network, rejection of overlapping junctions, stacked bridge heights, and Rapier raycasts against generated collision triangles. |
| Terrain | Non-square heightfield ordering and triangle interpolation agree with Rapier raycasts; footprint checks detect an interior elevation spike; terrain mesh normals are finite. |
| Formats | Legacy 2.0 documents are accepted; unsupported version/minimum-version documents are rejected by validation, direct loading and the production plugin. |
| Textures | Chromium/WebGL verifies both ETC1S and UASTC through the production byte loader and the mounted/preloaded hook. |

`npm run test:published` repeats the package installation and runtime checks using the exact version fetched from npm, rather than local archives. Publishing runs this after uploading the tested archives.

For the [ShapeTypes reference asset](https://github.com/eoineoineoin/glTF_Physics/blob/master/samples/ShapeTypes/ShapeTypes.glb), run `node scripts/shape-types.mjs /path/to/ShapeTypes.glb` after building. The test mounts the GLB in R3F, steps the host world 360 times, checks contacts and verifies cleanup. Tested against blob `8c0256399c16e0976730314ecc6fd057cf549dd4`.

## Known limits and unverified behavior

- **glTF 2.1:** evaluated against the [review draft](https://github.com/KhronosGroup/glTF/tree/draft-2.1/specification/2.1). Core shapes, unified file references, external asset instancing, packaging, promoted core properties and GLB version 3 are not implemented. The package deliberately supports legacy 2.0 assets and rejects 2.1 documents rather than silently omitting their physics. Existing GLB version 2 remains the export format.
- **Draft physics:** the [legacy physics and shapes definitions](https://github.com/eoineoineoin/glTF_Physics/tree/9dc61cb3474ff9a51f58d3592f79d5c9e572056a/extensions/2.0/Khronos) are pinned by `PINNED_KHR_SPECS`. Supporting them does not imply conformance to later draft revisions.
- **Joints** use React Three Rapier’s typed hooks and `useImpulseJoint` for generic constraints. Fixed, revolute, prismatic, spherical and axis-aligned generic joints can close loops. Each body mounts once. Rapier 0.19 cannot apply authored soft limits or motor force caps. The loader reports them in `bundle.diagnostics`. Soft axes remain free and capped drives stay disabled. Hard limits and supported drives on the other axes remain active. Coupled or overlapping limits, multiple drives, and attachment frames that cannot align with native axes are rejected.
- **Filtering:** Rapier supplies 16 group bits per world, including the reserved default system. Exhaustion throws. Arbitrary unlimited named systems are not supported.
- **Friction/materials:** Rapier uses one friction coefficient; the adapter prefers dynamic friction, falling back to static friction. Combine modes are mapped to native Rapier rules. Rapier's precedence is `Max > Multiply > Min > Average`, whereas the legacy draft prefers `Average > Minimum > Maximum > Multiply`. Mixed-mode contacts follow Rapier, not the draft's precedence. Authored values remain available for inspection/export. See [Rapier colliders](https://rapier.rs/docs/user_guides/javascript/colliders/).
- **Geometry:** tapering and nonuniformly scaled round primitives use sampled convex hulls. A finite single-sided plane uses a thin cuboid approximation; a finite double-sided plane uses a triangle mesh. Infinite double-sided and half-infinite planes are unsupported. Bake model scale into the asset; `KhrAssembly` requires unit scale. Zero-scale colliders currently throw rather than being dynamically disabled.
- **Textures:** Node's headless inspection path stubs textures; it does not validate decoding. The browser regression covers Chromium's selected GPU format, not every device, browser or compressed target. Applications must host the matching Basis transcoder files and configure a renderer for KTX2.
- **TypeScript:** strict installed-consumer coverage uses TypeScript Bundler module resolution and the pinned peer versions. Other peer combinations and NodeNext declaration resolution are not covered.
- **Warnings:** the pinned peers emit Three.js `Clock` and Rapier initialization deprecation warnings. The browser runner can also emit a `NO_COLOR`/`FORCE_COLOR` warning. They remain visible; tests do not suppress them.

The [Rapier joints guide](https://rapier.rs/docs/user_guides/javascript/joints/) and the installed Rapier 0.19.2 APIs were checked alongside runtime behavior. Current online Rapier guides may describe newer APIs; these tests exercise the installed version.
