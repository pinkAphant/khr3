import * as THREE from 'three';

function isWatertightClosedMesh(
  vertices: Float32Array,
  indices: Uint32Array | null,
  exactVertexKey = false,
): boolean {
  const triCount = indices ? Math.floor(indices.length / 3) : Math.floor(vertices.length / 9);
  if (triCount < 4) return false;

  const vCount = Math.floor(vertices.length / 3);
  if (vCount < 4) return false;
  const canonIds = new Int32Array(vCount);
  const seenVertex = new Map<string, number>();
  let nextCanon = 0;
  for (let i = 0; i < vCount; i++) {
    const vx = vertices[i * 3]!;
    const vy = vertices[i * 3 + 1]!;
    const vz = vertices[i * 3 + 2]!;
    if (!Number.isFinite(vx) || !Number.isFinite(vy) || !Number.isFinite(vz)) return false;
    const key = exactVertexKey
      ? `${vx},${vy},${vz}`
      : `${Math.round(vx * 1e5)},${Math.round(vy * 1e5)},${Math.round(vz * 1e5)}`;
    let cid = seenVertex.get(key);
    if (cid === undefined) {
      cid = nextCanon++;
      seenVertex.set(key, cid);
    }
    canonIds[i] = cid;
  }
  if (nextCanon < 4) return false;

  const directedCounts = new Map<string, number>();
  const undirectedCounts = new Map<string, number>();
  let validTris = 0;
  for (let t = 0; t < triCount; t++) {
    const i0 = indices ? indices[t * 3]! : t * 3;
    const i1 = indices ? indices[t * 3 + 1]! : t * 3 + 1;
    const i2 = indices ? indices[t * 3 + 2]! : t * 3 + 2;
    if (i0 >= vCount || i1 >= vCount || i2 >= vCount) return false;
    const a = canonIds[i0]!;
    const b = canonIds[i1]!;
    const c = canonIds[i2]!;
    if (a === b || b === c || c === a) continue;
    validTris++;
    for (const [u, v] of [
      [a, b],
      [b, c],
      [c, a],
    ] as const) {
      const dirKey = `${u}:${v}`;
      const curDir = (directedCounts.get(dirKey) ?? 0) + 1;
      if (curDir > 1) return false;
      directedCounts.set(dirKey, curDir);
      const lo = u < v ? u : v;
      const hi = u < v ? v : u;
      const undirKey = `${lo}:${hi}`;
      undirectedCounts.set(undirKey, (undirectedCounts.get(undirKey) ?? 0) + 1);
    }
  }
  if (validTris < 4 || undirectedCounts.size === 0) return false;
  for (const [undirKey, total] of undirectedCounts) {
    if (total !== 2) return false;
    const sep = undirKey.indexOf(':');
    const lo = undirKey.slice(0, sep);
    const hi = undirKey.slice(sep + 1);
    if (directedCounts.get(`${lo}:${hi}`) !== 1 || directedCounts.get(`${hi}:${lo}`) !== 1) return false;
  }
  return true;
}

/** Signed volume of one closed BufferGeometry in its local frame (`0` for open shells). */
export function computeSignedGeometryVolume(geometry: THREE.BufferGeometry): number {
  const pos = geometry.getAttribute('position');
  if (!pos || pos.count < 3) return 0;
  const vCount = pos.count;
  const verts = new Float32Array(vCount * 3);
  let rx = 0;
  let ry = 0;
  let rz = 0;
  for (let i = 0; i < vCount; i++) {
    const vx = pos.getX(i);
    const vy = pos.getY(i);
    const vz = pos.getZ(i);
    verts[i * 3] = vx;
    verts[i * 3 + 1] = vy;
    verts[i * 3 + 2] = vz;
    rx += vx;
    ry += vy;
    rz += vz;
  }
  const idx = geometry.index ? Uint32Array.from(geometry.index.array as ArrayLike<number>) : null;
  if (!isWatertightClosedMesh(verts, idx, false)) return 0;

  rx /= vCount;
  ry /= vCount;
  rz /= vCount;

  const triCount = idx ? Math.floor(idx.length / 3) : Math.floor(vCount / 3);
  let vol6 = 0;
  for (let t = 0; t < triCount; t++) {
    const i0 = (idx ? idx[t * 3]! : t * 3) * 3;
    const i1 = (idx ? idx[t * 3 + 1]! : t * 3 + 1) * 3;
    const i2 = (idx ? idx[t * 3 + 2]! : t * 3 + 2) * 3;
    const ax = verts[i0]! - rx;
    const ay = verts[i0 + 1]! - ry;
    const az = verts[i0 + 2]! - rz;
    const bx = verts[i1]! - rx;
    const by = verts[i1 + 1]! - ry;
    const bz = verts[i1 + 2]! - rz;
    const cx = verts[i2]! - rx;
    const cy = verts[i2 + 1]! - ry;
    const cz = verts[i2 + 2]! - rz;
    vol6 += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
  }
  const signedVol = vol6 / 6;
  return Math.abs(signedVol) > 1e-9 ? signedVol : 0;
}

export interface PartMassItem {
  massKg: number;
  center: [number, number, number];
  articulated?: boolean;
  name?: string;
}

export interface MassSummary {
  totalMassKg: number;
  chassisMassKg: number;
  centerOfMass: [number, number, number];
  /** Explicit design-constraint adjustments applied to requested part masses. */
  clampWarnings?: string[];
}

export interface ChassisColliderBox {
  name: string;
  size: [number, number, number];
  center: [number, number, number];
  rotation?: [number, number, number];
}

export interface MeshMassProperties {
  center: [number, number, number];
  massKg: number;
  volumeM3: number;
  areaM2: number;
  closedMeshCount: number;
  openMeshCount: number;
}

export interface MassIntegrationOptions {
  /** Physical thickness used only for open paper-shell surfaces. */
  shellThicknessM?: number;
  /** Common material density used to combine solid and open-shell submeshes. */
  densityKgPerM3?: number;
}

/**
 * Scalar mass sum and weighted geometric centroid for CAD layout & static axle balance.
 * Rigid-body inertia tensors are computed natively in Rapier WASM from colliders.
 */
export function computeCompositeMass(parts: readonly PartMassItem[]): MassSummary {
  if (parts.length === 0) throw new Error('computeCompositeMass: vehicle has no mass parts');

  const clampWarnings: string[] = [];
  const resolved = parts.map((part, index) => {
    const label = part.name ?? `part ${index + 1}`;
    if (!Number.isFinite(part.massKg)) throw new Error(`computeCompositeMass: ${label} has non-finite mass`);
    if (!part.center.every(Number.isFinite)) throw new Error(`computeCompositeMass: ${label} has a non-finite center`);
    const massKg = Math.max(0.05, part.massKg);
    if (massKg !== part.massKg) clampWarnings.push(`${label}: mass clamped from ${part.massKg} kg to ${massKg} kg`);
    return { ...part, massKg };
  });

  const totalMass = resolved.reduce((sum, part) => sum + part.massKg, 0);
  const nonArticulated = resolved.filter((part) => !part.articulated);
  const bodyParts = nonArticulated.length > 0 ? nonArticulated : resolved;
  const bodyMass = bodyParts.reduce((sum, part) => sum + part.massKg, 0);
  const chassisMass = Math.max(50, nonArticulated.length > 0 ? bodyMass : totalMass);
  if (nonArticulated.length > 0 && chassisMass !== bodyMass) {
    clampWarnings.push(`Chassis: mass clamped from ${bodyMass} kg to ${chassisMass} kg`);
  }
  if (!Number.isFinite(totalMass) || !Number.isFinite(chassisMass) || totalMass <= 0 || chassisMass <= 0) {
    throw new Error('computeCompositeMass: vehicle has no finite positive-mass parts');
  }

  const center: [number, number, number] = [0, 0, 0];
  for (const part of bodyParts) {
    for (let axis = 0; axis < 3; axis++) center[axis]! += part.massKg * part.center[axis]!;
  }
  for (let axis = 0; axis < 3; axis++) center[axis]! /= bodyMass;

  return {
    totalMassKg: totalMass,
    chassisMassKg: chassisMass,
    centerOfMass: center,
    ...(clampWarnings.length > 0 ? { clampWarnings } : {}),
  };
}

function isGeometryClosed(geometry: THREE.BufferGeometry): boolean {
  const pos = geometry.attributes.position as THREE.BufferAttribute | undefined;
  if (!pos || pos.count < 3) return false;
  const verts = new Float32Array(pos.count * 3);
  for (let i = 0; i < pos.count; i++) {
    verts[i * 3] = pos.getX(i);
    verts[i * 3 + 1] = pos.getY(i);
    verts[i * 3 + 2] = pos.getZ(i);
  }
  const idx = geometry.index ? Uint32Array.from(geometry.index.array as ArrayLike<number>) : null;
  return isWatertightClosedMesh(verts, idx, false);
}

function isVisibleUnder(node: THREE.Object3D, stopAt: THREE.Object3D): boolean {
  let cur: THREE.Object3D | null = node;
  while (cur) {
    if (!cur.visible) return false;
    if (cur === stopAt) break;
    cur = cur.parent;
  }
  return true;
}

/**
 * Integrates geometric volume, surface area, and centroid of every visible mesh under `obj`
 * in `root` local space. Closed, consistently wound solids use signed tetrahedron volume and
 * first moments; open panels use exact triangle area/centroids with `shellThicknessM`.
 */
export function integrateObjectMassProperties(
  obj: THREE.Object3D,
  root: THREE.Object3D,
  options: MassIntegrationOptions = {},
): MeshMassProperties | null {
  const shellThicknessM = options.shellThicknessM ?? 0.02;
  const densityKgPerM3 = options.densityKgPerM3 ?? 1;
  if (!Number.isFinite(shellThicknessM) || shellThicknessM <= 0) {
    throw new Error('integrateObjectMassProperties: shellThicknessM must be finite and positive');
  }
  if (!Number.isFinite(densityKgPerM3) || densityKgPerM3 <= 0) {
    throw new Error('integrateObjectMassProperties: densityKgPerM3 must be finite and positive');
  }

  root.updateWorldMatrix(true, true);
  const invRoot = root.matrixWorld.clone().invert();
  const relative = new THREE.Matrix4();
  const a = new THREE.Vector3();
  const b = new THREE.Vector3();
  const c = new THREE.Vector3();
  const ab = new THREE.Vector3();
  const ac = new THREE.Vector3();
  const cross = new THREE.Vector3();

  let integratedMass = 0;
  let volumeM3 = 0;
  let areaM2 = 0;
  let closedMeshCount = 0;
  let openMeshCount = 0;
  const weightedCenter = new THREE.Vector3();

  obj.traverse((child) => {
    if (!(child instanceof THREE.Mesh) || !child.geometry) return;
    if (!isVisibleUnder(child, root)) return;
    const position = child.geometry.attributes.position as THREE.BufferAttribute | undefined;
    if (!position || position.count < 3) return;
    const index = child.geometry.index ?? null;
    const count = Math.floor((index?.count ?? position.count) / 3) * 3;
    if (count === 0) return;
    relative.multiplyMatrices(invRoot, child.matrixWorld);

    const closed = isGeometryClosed(child.geometry);
    let signedVolume6 = 0;
    const volumeMoment = new THREE.Vector3();
    let area = 0;
    const areaMoment = new THREE.Vector3();

    for (let i = 0; i < count; i += 3) {
      const ia = index ? index.getX(i) : i;
      const ib = index ? index.getX(i + 1) : i + 1;
      const ic = index ? index.getX(i + 2) : i + 2;
      for (const vertexIndex of [ia, ib, ic]) {
        if (
          !Number.isFinite(position.getX(vertexIndex)) ||
          !Number.isFinite(position.getY(vertexIndex)) ||
          !Number.isFinite(position.getZ(vertexIndex))
        ) {
          throw new Error(
            `integrateObjectMassProperties: mesh "${child.name || child.uuid}" has a non-finite vertex at index ${vertexIndex}`,
          );
        }
      }
      a.fromBufferAttribute(position, ia).applyMatrix4(relative);
      b.fromBufferAttribute(position, ib).applyMatrix4(relative);
      c.fromBufferAttribute(position, ic).applyMatrix4(relative);

      cross.crossVectors(b, c);
      const tetra6 = a.dot(cross);
      signedVolume6 += tetra6;
      volumeMoment.x += (tetra6 * (a.x + b.x + c.x)) / 4;
      volumeMoment.y += (tetra6 * (a.y + b.y + c.y)) / 4;
      volumeMoment.z += (tetra6 * (a.z + b.z + c.z)) / 4;

      ab.subVectors(b, a);
      ac.subVectors(c, a);
      cross.crossVectors(ab, ac);
      const triangleArea = cross.length() * 0.5;
      area += triangleArea;
      areaMoment.x += (triangleArea * (a.x + b.x + c.x)) / 3;
      areaMoment.y += (triangleArea * (a.y + b.y + c.y)) / 3;
      areaMoment.z += (triangleArea * (a.z + b.z + c.z)) / 3;
    }

    const signedVolume = signedVolume6 / 6;
    areaM2 += area;
    const useSolid = closed && Math.abs(signedVolume) > 1e-12;
    const meshMass = useSolid ? Math.abs(signedVolume) * densityKgPerM3 : area * shellThicknessM * densityKgPerM3;
    if (!Number.isFinite(meshMass) || meshMass <= 1e-12) return;

    if (useSolid) {
      volumeM3 += Math.abs(signedVolume);
      closedMeshCount++;
      const solidMass = Math.abs(signedVolume) * densityKgPerM3;
      weightedCenter.x += solidMass * (volumeMoment.x / signedVolume6);
      weightedCenter.y += solidMass * (volumeMoment.y / signedVolume6);
      weightedCenter.z += solidMass * (volumeMoment.z / signedVolume6);
    } else {
      openMeshCount++;
      weightedCenter.addScaledVector(areaMoment, shellThicknessM * densityKgPerM3);
    }
    integratedMass += meshMass;
  });

  if (!Number.isFinite(integratedMass) || integratedMass <= 1e-12) return null;
  return {
    center: [weightedCenter.x / integratedMass, weightedCenter.y / integratedMass, weightedCenter.z / integratedMass],
    massKg: integratedMass,
    volumeM3,
    areaM2,
    closedMeshCount,
    openMeshCount,
  };
}

/** Geometric centroid of one assigned mass bucket in `root` local space. */
export function volumeCentroid(obj: THREE.Object3D, root: THREE.Object3D): [number, number, number] | null {
  return integrateObjectMassProperties(obj, root)?.center ?? null;
}
