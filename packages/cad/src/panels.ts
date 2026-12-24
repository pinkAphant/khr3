import { qMm } from './lattice.js';

type Triple = [number, number, number];
export interface ControlSurface<Tag extends string> {
  positions: readonly Triple[];
  offsets: readonly Triple[];
  triangles: readonly Triple[];
  faceTags: readonly Tag[];
}

/** Extrude a face partition using shared vertex offsets. Source i has inner twin -1-i. */
export function panelSolid<Tag extends string>(hull: ControlSurface<Tag>, id: Tag, thicknessM: number,
  quantize: (meters: number) => number = qMm) {
  if (!(thicknessM > 0 && Number.isFinite(thicknessM))) throw new RangeError('Expected positive panel thickness');
  if (hull.triangles.length !== hull.faceTags.length || hull.positions.length !== hull.offsets.length)
    throw new RangeError('Every triangle needs an owner and every vertex needs an offset');
  const faces = hull.triangles.filter((_, i) => hull.faceTags[i] === id);
  if (faces.length === 0) return null;
  const local = new Map<number, number>();
  const positions: [number, number, number][] = [];
  const sourceIds: number[] = [];
  const outer = (g: number): number => {
    let l = local.get(g);
    if (l === undefined) { l = positions.push(hull.positions[g]) - 1; sourceIds.push(g); local.set(g, l); }
    return l;
  };
  const innerMap = new Map<number, number>();
  const inner = (g: number): number => {
    let l = innerMap.get(g);
    if (l === undefined) {
      const p = hull.positions[g];
      const o = hull.offsets[g];
      l = positions.push([quantize(p[0] + o[0] * thicknessM), quantize(p[1] + o[1] * thicknessM), quantize(p[2] + o[2] * thicknessM)]) - 1;
      sourceIds.push(-1 - g);
      innerMap.set(g, l);
    }
    return l;
  };
  const triangles: [number, number, number][] = [];
  const directed = new Set<string>();
  for (const [a, b, c] of faces) { directed.add(`${a},${b}`); directed.add(`${b},${c}`); directed.add(`${c},${a}`); }
  for (const [a, b, c] of faces) {
    triangles.push([outer(a), outer(b), outer(c)]);
    triangles.push([inner(a), inner(c), inner(b)]);
    for (const [u, v] of [[a, b], [b, c], [c, a]]) {
      if (directed.has(`${v},${u}`)) continue; // interior edge
      // Boundary edge u→v: wall uses v→u on the outer skin and u'→v' on the inner skin.
      triangles.push([outer(v), outer(u), inner(u)]);
      triangles.push([outer(v), inner(u), inner(v)]);
    }
  }
  return { id, positions, triangles, sourceIds };
}

/** Split the outer skin into convex cells, keeping each sampled vertex with its inner twin.
 * The caller groups only faces that may share a convex envelope (never across a hole). */
export function panelCells(
  solid: {
    positions: readonly Triple[];
    triangles: readonly Triple[];
    sourceIds: readonly number[];
  },
  pivot: readonly number[],
  group: (face: Triple[]) => string,
): { name: string; vertices: Float32Array<ArrayBuffer> }[] {
  const inner = new Map<number, Triple>();
  solid.sourceIds.forEach((id, i) => {
    if (id < 0) inner.set(-1 - id, solid.positions[i]!);
  });
  const cells = new Map<string, Set<number>>();
  for (const face of solid.triangles) {
    if (face.some((i) => solid.sourceIds[i]! < 0)) continue;
    const name = group(face.map((i) => solid.positions[i]!));
    const cell = cells.get(name) ?? new Set<number>();
    cells.set(name, cell);
    for (const i of face) cell.add(i);
  }
  return Array.from(cells, ([name, ids]) => {
    const vertices = new Float32Array(ids.size * 6);
    let index = 0;
    for (const i of ids) {
      const twin = inner.get(solid.sourceIds[i]!);
      if (!twin) throw new RangeError('Panel vertex has no inner offset');
      for (const point of [solid.positions[i]!, twin])
        for (let axis = 0; axis < 3; axis++) vertices[index++] = point[axis]! - pivot[axis]!;
    }
    return { name, vertices };
  });
}
