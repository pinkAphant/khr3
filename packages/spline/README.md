# @khr3/spline

Centripetal Catmull–Rom through XYZ points. No runtime dependencies. All distances are in meters.

```ts
import { splineFromPoints, offset } from "@khr3/spline";

const path = splineFromPoints([[0, 0, 0], [8, 1, 20], [-8, 4, 55], [0, 5, 80]], { step: 0.5 });
const frame = path.at(12);                // 12 m along the curve, including rise
const post = offset(frame, 2, 0.4);      // 2 m left, 0.4 m up
```

- `at(s)` returns `s`, `pos`, unit `tangent`, `left`, `up` and unsigned `curvature` in m⁻¹. The axes are local +Z, +X and +Y respectively. At an interior control point curvature is measured on the incoming span.
- Repeat the first control point to close a loop. Open stations clamp. Closed stations wrap, including negative distances. `samples` keeps the exact terminal station at `length` for both.
- `step` bounds the gap between samples (default 1 m). Bends receive extra samples. Distance and orientation queries are independent of this mesh spacing.
- `up` sets the initial orientation. The default is world +Y, or −Z for a vertical start. An explicit up vector must be nonzero and nonparallel to the starting tangent. The frame follows the tangent by parallel transport. A closed loop distributes residual roll over its length so the seam meets.
- `rollFrame(frame, radians)` rotates about +Z. Positive angles raise the left side. `offset(frame, left, up)` returns a world point.
- `catmullRom(points)` exposes `closed` and cubic `spans` for other distance conventions. Each span evaluates `point(t)`, `velocity(t)` and `acceleration(t)` with local t from 0 to 1. `integrateSpeed(speed, lo, hi)` integrates one smooth subinterval by five-point Gauss–Legendre quadrature.

Repeated adjacent controls, cusps without a tangent and nonfinite inputs are invalid. The 3D sampler allows up to two million intervals.
