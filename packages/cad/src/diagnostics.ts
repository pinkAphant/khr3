import { type BufferAttribute, type BufferGeometry, Vector3 } from "three";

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

function coordinateKey(position: BufferAttribute, index: number): string {
  return [position.getX(index), position.getY(index), position.getZ(index)]
    .map((value) => Math.round(value * 1e6))
    .join(",");
}

export function analyzeGeometry(geometry: BufferGeometry): GeometryDiagnostics {
  const position = geometry.getAttribute("position") as BufferAttribute | undefined;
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

  const a = new Vector3();
  const b = new Vector3();
  const c = new Vector3();
  const ab = new Vector3();
  const ac = new Vector3();
  const cross = new Vector3();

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

    ab.subVectors(b, a);
    ac.subVectors(c, a);
    cross.crossVectors(ab, ac);
    if (cross.lengthSq() <= 1e-20) {
      degenerateTriangleCount++;
    }
    signedVolume += a.dot(cross.crossVectors(b, c)) / 6;

    const k0 = coordinateKey(position, i0);
    const k1 = coordinateKey(position, i1);
    const k2 = coordinateKey(position, i2);
    const triKey = [k0, k1, k2].sort().join("|");
    if (triangleKeys.has(triKey)) duplicateTriangleKeys.add(triKey);
    else triangleKeys.add(triKey);

    for (const [u, v] of [
      [k0, k1],
      [k1, k2],
      [k2, k0],
    ] as const) {
      if (u === v) continue;
      const undirected = u < v ? `${u}~${v}` : `${v}~${u}`;
      edgeCounts.set(undirected, (edgeCounts.get(undirected) ?? 0) + 1);
      const directed = `${u}->${v}`;
      directedEdgeCounts.set(directed, (directedEdgeCounts.get(directed) ?? 0) + 1);
    }
  }

  const nonManifoldEdgeKeys: string[] = [];
  const boundaryEdgeKeys: string[] = [];
  let inconsistentOrientationEdgeCount = 0;
  for (const [edge, count] of edgeCounts.entries()) {
    if (count === 1) boundaryEdgeKeys.push(edge);
    else if (count > 2) nonManifoldEdgeKeys.push(edge);
    else if (count === 2) {
      const [u, v] = edge.split("~");
      if ((directedEdgeCounts.get(`${u}->${v}`) ?? 0) !== 1 || (directedEdgeCounts.get(`${v}->${u}`) ?? 0) !== 1) {
        inconsistentOrientationEdgeCount++;
      }
    }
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

export function ensureOutwardWinding<T extends BufferGeometry>(geometry: T): T {
  const pos = geometry.getAttribute("position");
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
        for (let index = 0; index + 2 < attr.count; index += 3) {
          const v1 = index + 1;
          const v2 = index + 2;
          for (let k = 0; k < itemSize; k++) {
            const a = attr.array[v1 * itemSize + k]!;
            attr.array[v1 * itemSize + k] = attr.array[v2 * itemSize + k]!;
            attr.array[v2 * itemSize + k] = a;
          }
        }
        attr.needsUpdate = true;
      }
    }
    const normal = geometry.getAttribute("normal");
    if (normal) {
      for (let i = 0; i < normal.count; i++) {
        normal.setXYZ(i, -normal.getX(i), -normal.getY(i), -normal.getZ(i));
      }
      normal.needsUpdate = true;
    }
  }
  return geometry;
}
