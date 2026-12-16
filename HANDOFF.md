# KHR3 implementation handoff

Work in /Users/nate/Documents/GitHub/khr3 only. The working tree on main contains uncommitted changes. Read the current source, tests and manifests and preserve other edits. No historical recovery, archives, migration directories, additional packages, MCP, commits, publishing or pushing. Leave frontage and settlements deleted. The only external inputs are the two read-only elevator GLBs. The user specifically wants PMNDRS math used where appropriate.

## Current checkpoint

- The Street ground pad, four sockets and independent support are retained. edgeSpan(socket) and edgeSpan(socket,true) connect outgoing and incoming C12 edges to spline terminals. All 12 yaws passed. See c12/README.md.
- Run npm run build before tests. npm run typecheck and npm run build passed. After the export cleanup, node --test test/glb.test.mjs test/physics.test.mjs test/workspaces.test.mjs passed 23/23. npm run example -w @khr3/c12 printed exact ring closure. npm run bench -w @khr3/c12 passed 2,941 placements in 274.5 ms on this machine.
- KHR3_BROWSER_TEST=1 npm test passed all 41 tests with both GLBs loaded from the installed core tarball. All four tarballs installed independently. KHR3_RELEASE_DIR returned exactly four readable archives in a temporary test directory. The deleted building consumer was replaced by public.mts and react.mts. The non-React consumer uses strict NodeNext. The React consumer uses strict Bundler with skipLibCheck for upstream Rapier declarations.
- Recheck git status. test/browser/ is new and untracked. No source changes were made outside KHR3.

## Physics

The public workflow is useKhrGlb(url) and KhrAssembly from @khr3/core/react inside the host Canvas and Physics. The host owns stepping, controls and renderer. Use npm run demo for the interactive Vite harness. Add ?size=6x6 for the larger fixture. npm run test:browser exercises the built React entry. KHR3_ASSETS overrides ../Kolmo/site/public/house. KHR3_CHROME selects a headless browser. The tested executable was the chrome-headless-shell under ~/Library/Caches/ms-playwright/chromium_headless_shell-1255/. Playwright is dev-only. KHR3_SHOTS=test-results saves images if that directory exists.

The Chromium test passed for both real URLs against the packed core implementation. It uses one host Physics, manual 60 Hz stepping in test mode, a floor, a dynamic rider, StrictMode and up to two translated/rotated instances. Counts per instance were 16 bodies, 44 colliders and 15 joints. Checked door motion, 0–6 m limits, independent commands, mesh/body/collider origin alignment, scene cleanup, stale handles, cache hits and GPU disposal after the final unmount. Inspected test-results/3x3.png and 6x6.png. These are ignored local outputs.

| GLB | 3 m command at 4 iterations | Zero gravity | 32 iterations with gravity | Door travel magnitude |
| --- | ---: | ---: | ---: | ---: |
| c12_elevator_3x3.glb | 2.79823 | 2.99993 | 2.97487 | 0.6 |
| c12_elevator_6x6.glb | 2.85623 | 2.99983 | 2.98184 | 1.2 |

The larger GLB actually specifies 1.2 m. The loaded force motor's shortfall under gravity decreased with each doubling of Rapier iterations. At 64 it reached 2.98724 and 2.99064 m. This is evidence of solver convergence under load. No offsets, geometry edits, mass injection or library-wide solver changes were applied. The host test varies gravity and solver settings for diagnosis.

- src/core/exporter.ts generates two attachment nodes per joint. The parent marker carries the joint, the child marker is connectedNode. Local frame and connectedFrame are optional. Signed and diagonal directions are represented by frame rotations. src/core/loader.ts resolves motion ancestors and fixed references, retains raw JSON and joint data, and orients the tree. The elevator files use legacy geometry.node and direct motion links. Their initial pose is treated as joint zero with a diagnostic. Review this compatibility heuristic against further fixtures.
- src/core/assemblyPlan.ts maps each visual basis into the Rapier body's basis at creation so the two local frames share one native axis. Both anchors, colliders, sensors and rendered nodes use that basis. No coordinate reconstruction loop. Test coverage includes rotated pivot fixtures, a sibling chain, a fixed reference, drives, density, sensors and GLB round trips. Verify more multi-link rotated chains and assembly trigger callbacks if needed.
- Named filters stay in decoded data. Existing mask mapping runs at assembly time, with default bit and 15 further names per asset. Separate assets can assign different meanings to the same bit. Do not add a global registry. Unsupported generic constraints, cycles, multiple drives, soft limits and force caps must be diagnosed rather than approximated. Audit schema validation and unsupported diagnostics against the actual draft. The validator is not a full glTF validator.
- Cache retention moved to commit to accommodate discarded React renders. Detached articulated meshes must remain retained until final release.
- Removed @khr3/core/rapier, @khr3/core/building, the duplicate C12 compiler, native additional inertia helper, public mounting/planning APIs, settlement generation and MCP implementation. Keep the Street ground pad and its four exact edge sockets for the city generator. C12 exports buildFootprint directly. Density is runtime collider data. Authored mass properties stay in GLB metadata and may differ from Rapier results.

## Work still required

- Road geometry is implemented in roads/src/network.ts. The tests cover shared seams, winding, triangle overlap, banked and curved approaches, removal, elevated crossings and native Rapier raycasts. Review tight turns and short approaches. Inspect the requested overhead, wireframe and grazing views.
- C12 exact closure, transforms, placement, rejection, removal and batching now have regression tests. Keep Street and its spline connection intact. The host still owns city generation.
- Check the current world workspace for progress on normals, indexed terrain geometry, full footprint suitability and edit consistency. The last verified world tests covered interpolation, edits and column-major samples.
- Finish the remaining documentation and verify every example against packed exports. Run the full suite after any further changes.
