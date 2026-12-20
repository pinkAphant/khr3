# AGENTS.md — `khr3` Architecture & Collaboration Contract

## 1. Collaboration & Verification
- Take literal questions and spoken design exploration strictly at face value: answer the exact technical question directly and inspect live source files before asserting dimensions, symbols, or behavior.
- Standardize all identifiers, diagnostics, comments, and docs on American English (`story`, `stories`, `meters`, `center`, `centerline`, `normalized`).

## 2. Package Boundaries (`khr3`)
- `@khr3/core`: Headless `three`-only `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` kernel (`|scale - 1| <= 1e-6` unit-scale contract, closed-form mass/inertia properties, `ArrayBufferView` slice-safe GLB parsing, negative-determinant collider winding preservation).
- `@khr3/r3f`: Thin declarative `<KhrGlb />` bridge for React Three Fiber and `@react-three/rapier`.
- `@khr3/c12`: Zero-dependency exact $\mathbb{Z}[\frac{1}{2}, \sqrt{3}]$ cyclotomic `3.0 m` modular lattice, discrete city `Street` tiles, continuous $\mathrm{SE}(3)$-rooted `C12Site` building territories, and magnetic `snapRay` socket picking.
- `@khr3/roads`: Zero-dependency spline highways and racetracks (`connectRoad`, `connectBranch`, `extrudeRoadWall`, `placeRoadBarriers`, `clearance`), joining discrete C12 city `Street` edges via `edgeSpan`.
- `@khr3/world`: Zero-dependency deterministic heightfields with Rapier diagonal parity, `gradeTerrainAlongRoad` embankment sealing, and headless world + road placement queries.

## 3. C12 `3 m × 3 m × 3 m` Deep-Skirt Foundation Law
- Foundations (`FoundationSquare`, `FoundationTriangle`) span the full `3.000 m` vertical module (`y ∈ [-3.000, 0.000]`) and embed into static terrain without mutating heightfield vertices.
- Let $y_{\min} = \min_{p \in \text{footprint}} y_{\text{terrain}}(p)$ across corners, edge midpoints, and centroid. Placement elevation `deckY` satisfies the exact two-rule window with zero artificial offsets:
  $$y_{\min} \;\le\; \text{deckY} \;\le\; y_{\min} + 3.0$$
  1. **Top Exposed (`deckY >= yMin`):** At least part of the top deck sits at or above terrain (`0.000 m` exact flush on flat ground; coplanar depth ties resolve in the renderer via material `polygonOffset`).
  2. **Bottom Buried (`deckY - 3.0 <= yMin`):** Every corner of the `3.000 m` foundation bottom sits at or below terrain.
- Once a foundation is placed, its edge and top sockets accept walls, doorways, floors, and stairs unconditionally even when uphill terrain enters part of the interior floor.
