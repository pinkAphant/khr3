import { offset, rollFrame, type Frame, type Point, type Spline } from "@khr3/spline";

export interface TrackOptions {
  /** Clear distance between the inner rail faces in meters. Default 1.435. */
  gauge?: number;
  /** Roll in radians about the tangent, constant or by 3D station in meters. */
  cant?: number | ((s: number) => number);
}

export interface TrackSection extends Frame {
  readonly cant: number;
  /** Inner top edges, ordered right to left along the direction of travel. */
  readonly edges: readonly [Point, Point];
}

export interface Track extends Spline {
  readonly gauge: number;
  readonly samples: readonly TrackSection[];
  at(s: number): TrackSection;
}

function positive(x: number) {
  if (!(x > 0 && Number.isFinite(x))) throw new RangeError("Rail dimensions must be finite and positive");
}

/** The spline follows the midpoint of the two running surfaces. */
export function railTrack(path: Spline, { gauge = 1.435, cant = 0 }: TrackOptions = {}): Track {
  positive(gauge);
  function section(frame: Frame): TrackSection {
    const angle = typeof cant === "function" ? cant(frame.s) : cant;
    const basis = rollFrame(frame, angle);
    return { ...basis, cant: angle, edges: [offset(basis, -gauge / 2), offset(basis, gauge / 2)] };
  }
  const samples = path.samples.map(section);
  // The end angles may differ by whole turns.
  if (path.closed && Math.abs(Math.sin((samples[0].cant - samples.at(-1)!.cant) / 2)) > 1e-10)
    throw new RangeError("Cant must match across a closed track's seam");
  return { gauge, samples, length: path.length, closed: path.closed, at: s => section(path.at(s)) };
}

export interface RailProfile {
  /** Each rail extends outward from its gauge face. Default 0.07 m. */
  width?: number;
  /** Depth below the running surface. Default 0.15 m. */
  height?: number;
}

/** Two solid, indexed rail sections. Open track ends are capped, closed seams welded. */
export function railMesh(track: Track, { width = 0.07, height = 0.15 }: RailProfile = {}) {
  positive(width);
  positive(height);
  const { samples, closed, gauge } = track;
  const rings = samples.length - (closed ? 1 : 0);
  const positions = new Float32Array(2 * rings * 4 * 3);
  const indices = new Uint32Array(2 * ((samples.length - 1) * 24 + (closed ? 0 : 12)));
  let cursor = 0;
  function quad(a: number, b: number, c: number, d: number) {
    indices.set([a, b, c, a, c, d], cursor);
    cursor += 6;
  }
  function projection(u: number, v: number, axis: Point) {
    return (positions[v] - positions[u]) * axis[0] + (positions[v + 1] - positions[u + 1]) * axis[1]
      + (positions[v + 2] - positions[u + 2]) * axis[2];
  }
  for (const side of [0, 1]) {
    const base = side * rings * 4;
    const x = side === 0 ? -gauge / 2 - width : gauge / 2;
    for (let i = 0; i < rings; i++) {
      const frame = samples[i], start = (base + 4 * i) * 3;
      positions.set(offset(frame, x), start);
      positions.set(offset(frame, x, -height), start + 3);
      positions.set(offset(frame, x + width, -height), start + 6);
      positions.set(offset(frame, x + width), start + 9);
      // Check the actual Float32 edges, including the gap between rails.
      if (!(projection(start, start + 9, frame.left) > 0 && projection(start + 3, start, frame.up) > 0
          && projection(start + 3, start + 6, frame.left) > 0 && projection(start + 6, start + 9, frame.up) > 0
          && (!side || projection(i * 12 + 9, start, frame.left) > 0)))
        throw new RangeError("Rail profile collapsed at Float32 precision near station " + frame.s);
    }
    for (let i = 0; i < samples.length - 1; i++) {
      const a = base + 4 * i, b = base + 4 * ((i + 1) % rings);
      if (Math.abs(samples[i + 1].cant - samples[i].cant) >= Math.PI)
        throw new RangeError("Undersampled cant near station " + samples[i].s);
      for (let j = 0; j < 4; j++) {
        const k = (j + 1) % 4;
        // A swept corner moving backwards folds the inside rail on a tight turn.
        const u = 3 * (a + j), v = 3 * (b + j);
        if (!(projection(u, v, samples[i].tangent) > 0 && projection(u, v, samples[i + 1].tangent) > 0))
          throw new RangeError("Folded or collapsed rail near station " + samples[i].s);
        quad(a + j, a + k, b + k, b + j);
      }
    }
    if (!closed) {
      const end = base + (rings - 1) * 4;
      quad(base, base + 3, base + 2, base + 1);
      quad(end, end + 1, end + 2, end + 3);
    }
  }
  return { positions, indices };
}
