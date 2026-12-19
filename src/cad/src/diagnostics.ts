import * as THREE from 'three';

export interface GeometryDiagnostics {
  finite: boolean;
  triangleCount: number;
  signedVolume: number;
  duplicateTriangleKeys: string[];
  nonManifoldEdgeKeys: string[];
  boundaryEdgeKeys: string[];
  inconsistentOrientationEdgeCount: number;
  degenerateTriangleCount: number;
}

function coordinateKey(position: THREE.BufferAttribute | THREE.InterleavedBufferAttribute, index: number): string {
  return [position.getX(index), position.getY(index), position.getZ(index)]
    .map((value) => Math.round(value * 1e6))
    .join(',');
}

export function analyzeGeometry(geometry: THREE.BufferGeometry): GeometryDiagnostics {
  const position = geometry.getAttribute('position');
  if (!position) {
    return {
      finite: true,
      triangleCount: 0,
      signedVolume: 0,
      duplicateTriangleKeys: [],
      nonManifoldEdgeKeys: [],
      boundaryEdgeKeys: [],
      inconsistentOrientationEdgeCount: 0,
      degenerateTriangleCount: 0,
    };
  }
  const indexBuffer = geometry.index;
  const edgeCounts = new Map<string, number>();
  const directedEdgeCounts = new Map<string, number>();
  const triangleKeys = new Set<string>();
  const duplicateTriangleKeys = new Set<string>();
  let finite = true;
  let signedVolume = 0;
  let degenerateTriangleCount = 0;
  const a = new THREE.Vector3();
  const b = new THREE.Vector3();
  const c = new THREE.Vector3();
  const ab = new THREE.Vector3();
  const ac = new THREE.Vector3();
  const cross = new THREE.Vector3();
  const totalVertices = indexBuffer?.count ?? position.count;
  const triangleCount = Math.floor(totalVertices / 3);
  for (let index = 0; index + 2 < totalVertices; index += 3) {
    const i0 = indexBuffer ? indexBuffer.getX(index) : index;
    const i1 = indexBuffer ? indexBuffer.getX(index + 1) : index + 1;
    const i2 = indexBuffer ? indexBuffer.getX(index + 2) : index + 2;
    a.fromBufferAttribute(position, i0);
    b.fromBufferAttribute(position, i1);
    c.fromBufferAttribute(position, i2);
    finite &&=
      Number.isFinite(a.x) &&
      Number.isFinite(a.y) &&
      Number.isFinite(a.z) &&
      Number.isFinite(b.x) &&
      Number.isFinite(b.y) &&
      Number.isFinite(b.z) &&
      Number.isFinite(c.x) &&
      Number.isFinite(c.y) &&
      Number.isFinite(c.z);
    signedVolume += a.dot(cross.crossVectors(b, c)) / 6;
    if (ab.subVectors(b, a).cross(ac.subVectors(c, a)).lengthSq() < 1e-20) {
      degenerateTriangleCount += 1;
    }
    const k0 = coordinateKey(position, i0);
    const k1 = coordinateKey(position, i1);
    const k2 = coordinateKey(position, i2);
    const keys = [k0, k1, k2];
    const triangleKey = [...keys].sort().join('|');
    if (triangleKeys.has(triangleKey)) duplicateTriangleKeys.add(triangleKey);
    triangleKeys.add(triangleKey);
    for (const [from, to] of [
      [0, 1],
      [1, 2],
      [2, 0],
    ] as const) {
      const u = keys[from]!;
      const v = keys[to]!;
      const edge = u < v ? `${u}|${v}` : `${v}|${u}`;
      edgeCounts.set(edge, (edgeCounts.get(edge) ?? 0) + 1);
      const dirEdge = `${u}->${v}`;
      directedEdgeCounts.set(dirEdge, (directedEdgeCounts.get(dirEdge) ?? 0) + 1);
    }
  }
  const nonManifoldEdgeKeys: string[] = [];
  const boundaryEdgeKeys: string[] = [];
  for (const [edge, count] of edgeCounts) {
    if (count === 1) boundaryEdgeKeys.push(edge);
    if (count !== 2) nonManifoldEdgeKeys.push(edge);
  }
  let inconsistentOrientationEdgeCount = 0;
  for (const count of directedEdgeCounts.values()) {
    if (count > 1) inconsistentOrientationEdgeCount += 1;
  }
  return {
    finite,
    triangleCount,
    signedVolume,
    duplicateTriangleKeys: [...duplicateTriangleKeys],
    nonManifoldEdgeKeys,
    boundaryEdgeKeys,
    inconsistentOrientationEdgeCount,
    degenerateTriangleCount,
  };
}

export function ensureOutwardWinding(geometry: THREE.BufferGeometry): THREE.BufferGeometry {
  const pos = geometry.getAttribute('position');
  if (!pos || pos.count < 3) return geometry;
  if (analyzeGeometry(geometry).signedVolume < 0) {
    const indexBuffer = geometry.index;
    if (indexBuffer) {
      for (let index = 0; index + 2 < indexBuffer.count; index += 3) {
        const i1 = indexBuffer.getX(index + 1);
        indexBuffer.setX(index + 1, indexBuffer.getX(index + 2));
        indexBuffer.setX(index + 2, i1);
      }
      indexBuffer.needsUpdate = true;
    } else {
      for (const attr of Object.values(geometry.attributes)) {
        if (!attr || attr.count < 3) continue;
        const itemSize = attr.itemSize;
        const tmp = new Float64Array(itemSize);
        for (let index = 0; index + 2 < attr.count; index += 3) {
          const v1 = index + 1;
          const v2 = index + 2;
          if (itemSize === 1) {
            const a = attr.getX(v1);
            attr.setX(v1, attr.getX(v2));
            attr.setX(v2, a);
          } else if (itemSize === 2) {
            const a = attr.getX(v1), b = attr.getY(v1);
            attr.setXY(v1, attr.getX(v2), attr.getY(v2));
            attr.setXY(v2, a, b);
          } else if (itemSize === 3) {
            const a = attr.getX(v1), b = attr.getY(v1), c = attr.getZ(v1);
            attr.setXYZ(v1, attr.getX(v2), attr.getY(v2), attr.getZ(v2));
            attr.setXYZ(v2, a, b, c);
          } else if (itemSize === 4) {
            const a = attr.getX(v1), b = attr.getY(v1), c = attr.getZ(v1), d = attr.getW(v1);
            attr.setXYZW(v1, attr.getX(v2), attr.getY(v2), attr.getZ(v2), attr.getW(v2));
            attr.setXYZW(v2, a, b, c, d);
          } else {
            const arr = attr.array as THREE.TypedArray;
            const o1 = v1 * itemSize;
            const o2 = v2 * itemSize;
            for (let k = 0; k < itemSize; k++) tmp[k] = arr[o1 + k]!;
            for (let k = 0; k < itemSize; k++) arr[o1 + k] = arr[o2 + k]!;
            for (let k = 0; k < itemSize; k++) arr[o2 + k] = tmp[k]!;
          }
        }
        attr.needsUpdate = true;
      }
    }
    const tangent = geometry.getAttribute('tangent');
    if (tangent && tangent.itemSize >= 4) {
      for (let i = 0; i < tangent.count; i++) {
        tangent.setW(i, -tangent.getW(i));
      }
      tangent.needsUpdate = true;
    }
    if (geometry.getAttribute('normal')) {
      geometry.computeVertexNormals();
    }
  }
  return geometry;
}

export function countObjectRawTris(root: THREE.Object3D): number {
  let tris = 0;
  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh) || !obj.geometry) return;
    const idx = obj.geometry.index;
    const pos = obj.geometry.getAttribute('position');
    if (idx) tris += Math.floor(idx.count / 3);
    else if (pos) tris += Math.floor(pos.count / 3);
  });
  return tris;
}
