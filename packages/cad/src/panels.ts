import { qMm } from "./mesh.js";
import { BufferAttribute, BufferGeometry, type Material } from "three";
import { ensureOutwardWinding } from "./diagnostics.js";
import { faceNormal, type KhrCadColliderMaterial, type KhrCadColliderSpec, type KhrCadSolidPayload, type ShellFace, type Vec3 } from "./types.js";

export interface ControlSurface<Tag extends string = string> {
    positions: readonly (readonly [number, number, number])[];
    offsets: readonly (readonly [number, number, number])[];
    triangles: readonly (readonly [number, number, number])[];
    faceTags: readonly Tag[];
}

export interface PanelSolid<Tag extends string = string> {
  id: Tag;
  positions: Vec3[];
  triangles: ShellFace[];
  /** Non-negative for outer vertex `i`, `-1 - i` for inner vertex corresponding to source vertex `i`. */
  sourceIds: number[];
}

function assertFiniteMeters(value: number): number {
  if (!Number.isFinite(value)) throw new RangeError("Expected finite panel coordinate in meters");
  return Object.is(value, -0) ? 0 : value;
}

function solvePlaneOffset(planes: readonly Vec3[], minCos: number): Vec3 {
  if (planes.length === 0) return [0, -1, 0];
  const clampMiter = (dx: number, dy: number, dz: number): Vec3 => {
    const maxLen = 1 / minCos;
    const len = Math.hypot(dx, dy, dz);
    if (!(len > 1e-12)) {
      const p0 = planes[0]!;
      return [-p0[0], -p0[1], -p0[2]];
    }
    if (len > maxLen) {
      const s = maxLen / len;
      return [dx * s, dy * s, dz * s];
    }
    return [dx, dy, dz];
  };
  if (planes.length === 1) {
    const n = planes[0]!;
    return [-n[0], -n[1], -n[2]];
  }
  if (planes.length === 2) {
    const n0 = planes[0]!,
      n1 = planes[1]!;
    const c = n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2];
    const denom = Math.max(2 * minCos * minCos, 1 + c);
    return clampMiter(-(n0[0] + n1[0]) / denom, -(n0[1] + n1[1]) / denom, -(n0[2] + n1[2]) / denom);
  }
  // Cluster nearly-parallel normals (tessellated or slightly warped faces along one crease)
  // so rank-2 ridges reduce to the 2-plane bisector without tangential blow-up.
  const distinct: Vec3[] = [];
  const counts: number[] = [];
  for (const [nx, ny, nz] of planes) {
    let merged = false;
    for (let i = 0; i < distinct.length; i++) {
      const d = distinct[i]!;
      if (d[0] * nx + d[1] * ny + d[2] * nz > 0.985) {
        const w = counts[i]!;
        const sx = d[0] * w + nx;
        const sy = d[1] * w + ny;
        const sz = d[2] * w + nz;
        const len = Math.hypot(sx, sy, sz);
        if (len > 1e-12) distinct[i] = [sx / len, sy / len, sz / len];
        counts[i] = w + 1;
        merged = true;
        break;
      }
    }
    if (!merged) {
      distinct.push([nx, ny, nz]);
      counts.push(1);
    }
  }
  if (distinct.length === 1) {
    const n = distinct[0]!;
    return [-n[0], -n[1], -n[2]];
  }
  if (distinct.length === 2) {
    const n0 = distinct[0]!,
      n1 = distinct[1]!;
    const c = n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2];
    const denom = Math.max(2 * minCos * minCos, 1 + c);
    return clampMiter(-(n0[0] + n1[0]) / denom, -(n0[1] + n1[1]) / denom, -(n0[2] + n1[2]) / denom);
  }

  let g00 = 0,
    g01 = 0,
    g02 = 0,
    g11 = 0,
    g12 = 0,
    g22 = 0;
  let bx = 0,
    by = 0,
    bz = 0;
  for (const [nx, ny, nz] of distinct) {
    g00 += nx * nx;
    g01 += nx * ny;
    g02 += nx * nz;
    g11 += ny * ny;
    g12 += ny * nz;
    g22 += nz * nz;
    bx -= nx;
    by -= ny;
    bz -= nz;
  }
  // Full-rank corner: solve the 3x3 normal equations G o = b directly (Cramer's rule).
  const trace = g00 + g11 + g22;
  const c00 = g11 * g22 - g12 * g12;
  const c01 = g02 * g12 - g01 * g22;
  const c02 = g01 * g12 - g02 * g11;
  const c11 = g00 * g22 - g02 * g02;
  const c12 = g01 * g02 - g00 * g12;
  const c22 = g00 * g11 - g01 * g01;
  const det = g00 * c00 + g01 * c01 + g02 * c02;
  if (det > 1e-4 * trace * trace * trace) {
    return clampMiter(
      (c00 * bx + c01 * by + c02 * bz) / det,
      (c01 * bx + c11 * by + c12 * bz) / det,
      (c02 * bx + c12 * by + c22 * bz) / det,
    );
  }
  // Rank-2 fan of >= 3 distinct planes sharing an edge: bisect the two most-opposed planes.
  let bestA = distinct[0]!,
    bestB = distinct[1]!,
    minDot = Infinity;
  for (let i = 0; i < distinct.length; i++) {
    for (let j = i + 1; j < distinct.length; j++) {
      const a = distinct[i]!,
        b = distinct[j]!;
      const dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      if (dot < minDot) {
        minDot = dot;
        bestA = a;
        bestB = b;
      }
    }
  }
  if (minDot > -0.98) {
    const denom = Math.max(2 * minCos * minCos, 1 + minDot);
    return clampMiter(-(bestA[0] + bestB[0]) / denom, -(bestA[1] + bestB[1]) / denom, -(bestA[2] + bestB[2]) / denom);
  }
  let sx = 0,
    sy = 0,
    sz = 0;
  for (const [nx, ny, nz] of planes) {
    sx -= nx;
    sy -= ny;
    sz -= nz;
  }
  const len = Math.hypot(sx, sy, sz);
  return len > 1e-12 ? clampMiter(sx / len, sy / len, sz / len) : [-planes[0]![0], -planes[0]![1], -planes[0]![2]];
}

/** Computes triangulation-invariant inward unit-thickness miter vectors across shared surface creases. */
export function computeSurfaceOffsets(
  positions: readonly Vec3[],
  triangles: readonly ShellFace[],
  minCos = 0.25,
): Vec3[] {
  if (!(minCos > 0 && minCos <= 1)) throw new RangeError("minCos must lie in (0, 1]");
  const cleanPos = positions.map(([x, y, z]): Vec3 => [
    assertFiniteMeters(x),
    assertFiniteMeters(y),
    assertFiniteMeters(z),
  ]);
  const incident: Vec3[][] = cleanPos.map(() => []);
  for (const [a, b, c] of triangles) {
    const pa = cleanPos[a],
      pb = cleanPos[b],
      pc = cleanPos[c];
    if (!pa || !pb || !pc) throw new RangeError("Surface triangle vertex index out of bounds");
    const n = faceNormal(pa, pb, pc);
    for (const idx of [a, b, c]) {
      const list = incident[idx]!;
      if (!list.some((m) => m[0] * n[0] + m[1] * n[1] + m[2] * n[2] > 1 - 1e-7)) {
        list.push(n);
      }
    }
  }
  return incident.map((planes) => solvePlaneOffset(planes, minCos));
}

/** Thickens the tagged face subset of a shared `ControlSurface` into a watertight mitered `PanelSolid`. */
export function panelSolid<Tag extends string>(surface: ControlSurface<Tag>, tag: Tag, thicknessM: number): PanelSolid<Tag> {
  const solid = taggedPanel(surface, tag, thicknessM, value => value);
  if (!solid) throw new RangeError(`No faces tagged "${tag}" in ControlSurface`);
  return solid;
}

/** Optional partitions share the exact outer seam. Snap inner coordinates to the authoring grid. */
export function taggedPanel<Tag extends string>(
  surface: ControlSurface<Tag>, tag: Tag, thicknessM: number, quantize: (meters: number) => number = qMm,
): PanelSolid<Tag> | null {
  if (!Number.isFinite(thicknessM) || thicknessM <= 0) {
    throw new RangeError("panelSolid requires positive finite thicknessM");
  }
  if (surface.triangles.length !== surface.faceTags.length || surface.positions.length !== surface.offsets.length) {
    throw new RangeError("ControlSurface array lengths mismatch");
  }
  const faces = surface.triangles.filter((_, i) => surface.faceTags[i] === tag);
  if (faces.length === 0) return null;

  const positions: Vec3[] = [];
  const sourceIds: number[] = [];
  const outerMap = new Map<number, number>();
  const innerMap = new Map<number, number>();

  const outer = (src: number): number => {
    let idx = outerMap.get(src);
    if (idx === undefined) {
      const p = surface.positions[src]!;
      idx = positions.push([p[0], p[1], p[2]]) - 1;
      sourceIds.push(src);
      outerMap.set(src, idx);
    }
    return idx;
  };
  const inner = (src: number): number => {
    let idx = innerMap.get(src);
    if (idx === undefined) {
      const p = surface.positions[src]!;
      const d = surface.offsets[src]!;
      const inner: Vec3 = [p[0] + d[0] * thicknessM, p[1] + d[1] * thicknessM, p[2] + d[2] * thicknessM];
      idx = positions.push(inner.map(value => quantize(value)) as Vec3) - 1;
      sourceIds.push(-1 - src);
      innerMap.set(src, idx);
    }
    return idx;
  };

  const directed = new Set<string>();
  for (const [a, b, c] of faces) {
    directed.add(`${a},${b}`);
    directed.add(`${b},${c}`);
    directed.add(`${c},${a}`);
  }
  const triangles: ShellFace[] = [];
  for (const [a, b, c] of faces) {
    triangles.push([outer(a), outer(b), outer(c)]);
    triangles.push([inner(a), inner(c), inner(b)]);
    for (const [u, v] of [
      [a, b],
      [b, c],
      [c, a],
    ] as const) {
      if (directed.has(`${v},${u}`)) continue;
      triangles.push([outer(v), outer(u), inner(u)]);
      triangles.push([outer(v), inner(u), inner(v)]);
    }
  }
  return { id: tag, positions, triangles, sourceIds };
}

function isConvexPrismPatch(
  outerFaces: readonly ShellFace[],
  faceIndices: readonly number[],
  outerPos: readonly Vec3[],
  innerByOuterIdx: ReadonlyMap<number, Vec3>,
): boolean {
  const directed = new Set<string>();
  const vertIndices = new Set<number>();
  for (const fi of faceIndices) {
    const [a, b, c] = outerFaces[fi]!;
    directed.add(`${a},${b}`);
    directed.add(`${b},${c}`);
    directed.add(`${c},${a}`);
    vertIndices.add(a);
    vertIndices.add(b);
    vertIndices.add(c);
  }
  const pts: Vec3[] = [];
  let minX = Infinity,
    minY = Infinity,
    minZ = Infinity;
  let maxX = -Infinity,
    maxY = -Infinity,
    maxZ = -Infinity;
  for (const vi of vertIndices) {
    const o = outerPos[vi]!;
    const inn = innerByOuterIdx.get(vi)!;
    for (const p of [o, inn]) {
      pts.push(p);
      if (p[0] < minX) minX = p[0];
      if (p[1] < minY) minY = p[1];
      if (p[2] < minZ) minZ = p[2];
      if (p[0] > maxX) maxX = p[0];
      if (p[1] > maxY) maxY = p[1];
      if (p[2] > maxZ) maxZ = p[2];
    }
  }
  const scale = Math.max(1e-6, Math.hypot(maxX - minX, maxY - minY, maxZ - minZ));
  const tol = 1e-7 * scale;
  const boundaryTris: [Vec3, Vec3, Vec3][] = [];
  for (const fi of faceIndices) {
    const [a, b, c] = outerFaces[fi]!;
    const oa = outerPos[a]!,
      ob = outerPos[b]!,
      oc = outerPos[c]!;
    const ia = innerByOuterIdx.get(a)!,
      ib = innerByOuterIdx.get(b)!,
      ic = innerByOuterIdx.get(c)!;
    boundaryTris.push([oa, ob, oc], [ia, ic, ib]);
    for (const [u, v] of [
      [a, b],
      [b, c],
      [c, a],
    ] as const) {
      if (directed.has(`${v},${u}`)) continue;
      const ou = outerPos[u]!,
        ov = outerPos[v]!;
      const iu = innerByOuterIdx.get(u)!,
        iv = innerByOuterIdx.get(v)!;
      boundaryTris.push([ov, ou, iu], [ov, iu, iv]);
    }
  }
  let vol6 = 0;
  for (const [p0, p1, p2] of boundaryTris) {
    vol6 +=
      p0[0] * (p1[1] * p2[2] - p1[2] * p2[1]) +
      p0[1] * (p1[2] * p2[0] - p1[0] * p2[2]) +
      p0[2] * (p1[0] * p2[1] - p1[1] * p2[0]);
  }
  const sign = vol6 < 0 ? -1 : 1;
  for (const [p0, p1, p2] of boundaryTris) {
    const ux = p1[0] - p0[0],
      uy = p1[1] - p0[1],
      uz = p1[2] - p0[2];
    const vx = p2[0] - p0[0],
      vy = p2[1] - p0[1],
      vz = p2[2] - p0[2];
    const cx = (uy * vz - uz * vy) * sign;
    const cy = (uz * vx - ux * vz) * sign;
    const cz = (ux * vy - uy * vx) * sign;
    const area2 = Math.hypot(cx, cy, cz);
    if (!(area2 > 1e-14 * scale * scale)) continue;
    const nx = cx / area2,
      ny = cy / area2,
      nz = cz / area2;
    for (const q of pts) {
      const dist = nx * (q[0] - p0[0]) + ny * (q[1] - p0[1]) + nz * (q[2] - p0[2]);
      if (dist > tol) return false;
    }
  }
  return true;
}

/** Decomposes a `PanelSolid` into minimal convex prism cells around `pivot`, keeping notches and cutouts open. */
export function panelCells(
  solid: PanelSolid,
  pivot: Readonly<Vec3>,
  baseName: string | ((face: [Vec3, Vec3, Vec3], index: number) => string | null) = solid.id,
): Array<{ name: string; vertices: Float32Array }> {
  const innerBySrc = new Map<number, Vec3>();
  solid.sourceIds.forEach((id, i) => {
    if (id < 0) innerBySrc.set(-1 - id, solid.positions[i]!);
  });
  const innerByOuterIdx = new Map<number, Vec3>();
  const outerFaces: ShellFace[] = [];
  for (const face of solid.triangles) {
    if (face.some((i) => solid.sourceIds[i]! < 0)) continue;
    for (const i of face) {
      const inn = innerBySrc.get(solid.sourceIds[i]!);
      if (inn) innerByOuterIdx.set(i, inn);
    }
    outerFaces.push(face);
  }

  const groups = new Map<string, number[]>();
  if (typeof baseName === "function") {
    outerFaces.forEach(([a, b, c], index) => {
      const key = baseName([solid.positions[a]!, solid.positions[b]!, solid.positions[c]!], index);
      if (key === null) return;
      if (!groups.has(key)) groups.set(key, []);
      groups.get(key)!.push(index);
    });
  }
  const labels = [...groups.keys()];
  let patches: number[][] = typeof baseName === "function" ? [...groups.values()] : outerFaces.map((_, fi) => [fi]);
  const sharesEdge = (pA: readonly number[], pB: readonly number[]): boolean => {
    const edgesA = new Set<string>();
    for (const fi of pA) {
      const [a, b, c] = outerFaces[fi]!;
      edgesA.add(`${b},${a}`);
      edgesA.add(`${c},${b}`);
      edgesA.add(`${a},${c}`);
    }
    for (const fi of pB) {
      const [a, b, c] = outerFaces[fi]!;
      if (edgesA.has(`${a},${b}`) || edgesA.has(`${b},${c}`) || edgesA.has(`${c},${a}`)) return true;
    }
    return false;
  };

  let merged = typeof baseName === "string";
  while (merged) {
    merged = false;
    outer: for (let i = 0; i < patches.length; i++) {
      for (let j = i + 1; j < patches.length; j++) {
        if (!sharesEdge(patches[i]!, patches[j]!)) continue;
        const cand = [...patches[i]!, ...patches[j]!];
        if (isConvexPrismPatch(outerFaces, cand, solid.positions, innerByOuterIdx)) {
          patches[i] = cand;
          patches.splice(j, 1);
          merged = true;
          break outer;
        }
      }
    }
  }

  return patches.map((patch, idx) => {
    const vertSet = new Set<number>();
    for (const fi of patch) {
      const [a, b, c] = outerFaces[fi]!;
      vertSet.add(a);
      vertSet.add(b);
      vertSet.add(c);
    }
    const verts = [...vertSet];
    const vertices = new Float32Array(verts.length * 6);
    let offset = 0;
    for (const vi of verts) {
      const o = solid.positions[vi]!;
      const inn = innerByOuterIdx.get(vi)!;
      vertices[offset++] = o[0] - pivot[0];
      vertices[offset++] = o[1] - pivot[1];
      vertices[offset++] = o[2] - pivot[2];
      vertices[offset++] = inn[0] - pivot[0];
      vertices[offset++] = inn[1] - pivot[1];
      vertices[offset++] = inn[2] - pivot[2];
    }
    return { name: labels[idx] ?? `${baseName}_Cell_${idx}`, vertices };
  });
}

export interface PanelPayloadOptions {
  pivot: Vec3;
  densityKgM3: number;
  name?: string;
  material?: Material;
  colliderMaterial?: KhrCadColliderMaterial;
}

export function panelPayload(solid: PanelSolid, options: PanelPayloadOptions): KhrCadSolidPayload {
  if (!Number.isFinite(options.densityKgM3) || options.densityKgM3 <= 0) {
    throw new RangeError("panelPayload requires positive finite densityKgM3");
  }
  const pivot = options.pivot;
  const baseName = options.name ?? solid.id;
  const positions = new Float32Array(solid.positions.length * 3);
  for (let i = 0; i < solid.positions.length; i++) {
    const p = solid.positions[i]!;
    positions[i * 3] = p[0] - pivot[0];
    positions[i * 3 + 1] = p[1] - pivot[1];
    positions[i * 3 + 2] = p[2] - pivot[2];
  }
  const indices = new Uint32Array(solid.triangles.length * 3);
  for (let i = 0; i < solid.triangles.length; i++) {
    const [ia, ib, ic] = solid.triangles[i]!;
    indices[i * 3] = ia;
    indices[i * 3 + 1] = ib;
    indices[i * 3 + 2] = ic;
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setIndex(new BufferAttribute(indices, 1));
  ensureOutwardWinding(geometry);
  geometry.userData.sourceIds = [...solid.sourceIds];
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  let vol6 = 0;
  let cx24 = 0,
    cy24 = 0,
    cz24 = 0;
  for (let i = 0; i < solid.triangles.length; i++) {
    const [ia, ib, ic] = solid.triangles[i]!;
    const ax = positions[ia * 3]!,
      ay = positions[ia * 3 + 1]!,
      az = positions[ia * 3 + 2]!;
    const bx = positions[ib * 3]!,
      by = positions[ib * 3 + 1]!,
      bz = positions[ib * 3 + 2]!;
    const cx = positions[ic * 3]!,
      cy = positions[ic * 3 + 1]!,
      cz = positions[ic * 3 + 2]!;
    const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    vol6 += det;
    cx24 += det * (ax + bx + cx);
    cy24 += det * (ay + by + cy);
    cz24 += det * (az + bz + cz);
  }
  const volume = Math.abs(vol6) / 6;
  const centerOfMass: Vec3 =
    Math.abs(vol6) > 1e-18 ? [cx24 / (4 * vol6), cy24 / (4 * vol6), cz24 / (4 * vol6)] : [0, 0, 0];
  const mass = volume * options.densityKgM3;

  const colliders: KhrCadColliderSpec[] = panelCells(solid, pivot, baseName).map(({ name, vertices }) => ({
    shape: { type: "convexHull", vertices, meshNodeName: name },
    localPosition: [0, 0, 0],
    localQuaternion: [0, 0, 0, 1],
    density: options.densityKgM3,
    ...options.colliderMaterial,
  }));

  return {
    name: baseName,
    geometry,
    ...(options.material ? { material: options.material } : {}),
    colliders,
    volume,
    centerOfMass,
    mass,
  };
}
