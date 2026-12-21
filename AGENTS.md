# AGENTS.md — `khr3` Architecture & Collaboration Contract

## 1. Collaboration & Verification
- Take literal questions and spoken design exploration strictly at face value: answer the exact technical question directly and inspect live source files before asserting dimensions, symbols, or behavior.
- Standardize all identifiers, diagnostics, comments, and docs on American English (`story`, `stories`, `meters`, `center`, `centerline`, `normalized`).

## 2. Package Boundaries (`khr3`)
- `@khr3/core`: Headless `three`-only `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` kernel (`|scale - 1| <= 1e-6` unit-scale contract, closed-form mass/inertia properties, `ArrayBufferView` slice-safe GLB parsing, negative-determinant collider winding preservation, and `bakeKhrClearance` compile-time swept `{ solid, clearance }` OBB baking).
- `@khr3/r3f`: Thin declarative `<KhrGlb />` bridge for React Three Fiber and `@react-three/rapier`.
- `@khr3/c12`: Zero-dependency exact $\mathbb{Z}[\frac{1}{2}, \sqrt{3}]$ cyclotomic uniform $N \times N \times N$ modular lattice (default `3.0 m`), full-story `45°` roofs (`RoofSlope`, `RoofTriangleSlope`) + pure derived conditional fills (`resolveConditionalPieces` → `RoofTriangleInverted`, `RoofSideLeft`, `RoofSideRight`), discrete city `Street` tiles, continuous $\mathrm{SE}(3)$-rooted `C12Site` building territories, magnetic `snapRay` socket picking with dependency-inverted `validateFootprint`, and pure `{ solid, clearance }` 3D OBB + convex-prism interior placement.
- `@khr3/roads`: Zero-dependency spline highways and racetracks (`connectRoad`, `connectBranch`, `extrudeRoadWall`, `placeRoadBarriers`, `clearance`, `intersects`), joining discrete C12 city `Street` edges via `edgeSpan`.
- `@khr3/world`: Zero-dependency deterministic heightfields with Rapier diagonal parity, `gradeTerrainAlongRoad` / `gradeTerrainUnderFootprint` embankment sealing, hydrological rivers (`traceRiver`, `riverFromPoints`, `carveRiver`), tilted zero-floating `groundTerrainPose`, and `populateWorld` corridor zoning & respawn rotation.

## 3. C12 Uniform `N × N × N` Deep-Skirt Foundation Law
- Canonical ring math keeps `SIDE = STORY = 3` canonical units (canceling `1/3` in $\frac{\sqrt{3}}{3}$ inside $\mathbb{Z}[\frac{1}{2}, \sqrt{3}]$) and projects uniformly by `moduleMeters / 3` (`N × N × N`, default `N = 3.0 m`) so `45°` roofs/stairs and ring closure stay invariant at any physical scale `N`.
- Foundations (`FoundationSquare`, `FoundationTriangle`) span the full `N` vertical module (`y ∈ [-N, 0]`) and embed into static terrain without mutating heightfield vertices.
- Let $y_{\min} = \min_{p \in \text{footprint}} y_{\text{terrain}}(p)$ across corners, edge midpoints, and centroid. Placement elevation `deckY` satisfies the exact two-rule window with zero artificial offsets:
  $$y_{\min} \;\le\; \text{deckY} \;\le\; y_{\min} + N$$
  1. **Top Exposed (`deckY >= yMin`):** At least part of the top deck sits at or above terrain (`0.000 m` exact flush on flat ground; coplanar depth ties resolve in the renderer via material `polygonOffset`).
  2. **Bottom Buried (`deckY - N <= yMin`):** Every corner of the foundation bottom sits at or below terrain.
- Once a foundation is placed, its edge and top sockets accept walls, doorways, floors, roofs, and stairs unconditionally even when uphill terrain enters part of the interior floor.
