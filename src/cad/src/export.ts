import * as THREE from 'three';
import { parseGlbJson, patchGlbJsonChunk as corePatchGlbJsonChunk } from './khr/index.js';

export interface LocalJointBounds {
  center: [number, number, number];
  size: [number, number, number];
}

export interface BakeExportResult {
  geometries: THREE.BufferGeometry[];
  materials: THREE.Material[];
}

export interface GltfNodeJson {
  name?: string;
  mesh?: number;
  children?: number[];
  translation?: number[];
  rotation?: number[];
  scale?: number[];
  extras?: Record<string, unknown>;
  extensions?: Record<string, unknown>;
  [key: string]: unknown;
}

export interface GltfAccessorJson {
  bufferView?: number;
  byteOffset?: number;
  componentType: number;
  count: number;
  type: string;
  min?: number[];
  max?: number[];
}

export interface GltfBufferViewJson {
  buffer: number;
  byteOffset?: number;
  byteLength: number;
  byteStride?: number;
}

export interface GltfMeshJson {
  name?: string;
  primitives: {
    attributes: Record<string, number>;
    indices?: number;
    material?: number;
    mode?: number;
  }[];
}

export interface GltfRootJson {
  asset?: { version?: string; generator?: string; extras?: Record<string, unknown> };
  extensionsUsed?: string[];
  extensionsRequired?: string[];
  extensions?: Record<string, unknown>;
  nodes?: GltfNodeJson[];
  meshes?: GltfMeshJson[];
  accessors?: GltfAccessorJson[];
  bufferViews?: GltfBufferViewJson[];
  textures?: unknown[];
  extras?: Record<string, unknown>;
  [key: string]: unknown;
}

function isFlatMaterial(mat: THREE.Material | undefined): boolean {
  return Boolean(mat && 'flatShading' in mat && (mat as THREE.MeshStandardMaterial).flatShading === true);
}

function writeFaceNormalsRange(
  pos: THREE.BufferAttribute,
  nrm: THREE.BufferAttribute,
  startVert: number,
  endVert: number,
): void {
  const limit = Math.min(pos.count, endVert);
  for (let i = startVert; i + 2 < limit; i += 3) {
    const ax = pos.getX(i), ay = pos.getY(i), az = pos.getZ(i);
    const e1x = pos.getX(i + 1) - ax, e1y = pos.getY(i + 1) - ay, e1z = pos.getZ(i + 1) - az;
    const e2x = pos.getX(i + 2) - ax, e2y = pos.getY(i + 2) - ay, e2z = pos.getZ(i + 2) - az;
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    const len = Math.hypot(nx, ny, nz);
    const ux = len > 1e-8 ? nx / len : 0;
    const uy = len > 1e-8 ? ny / len : 1;
    const uz = len > 1e-8 ? nz / len : 0;
    nrm.setXYZ(i, ux, uy, uz);
    nrm.setXYZ(i + 1, ux, uy, uz);
    nrm.setXYZ(i + 2, ux, uy, uz);
  }
}

function shouldStripExportTexture(tex: THREE.Texture | null | undefined): boolean {
  if (!tex) return false;
  if (tex.userData?._cadProceduralGrain === true) return true;
  if (tex instanceof THREE.DataTexture) return true;
  return false;
}

/**
 * Converts a material into a GLTF-export-safe `MeshStandardMaterial`, stripping procedural
 * `DataTexture` / `_cadProceduralGrain` maps when requested and converting `MeshBasicMaterial` /
 * `ShaderMaterial` to standard PBR.
 */
export function makeExportStandardMaterial(
  source: THREE.Material,
  name = source.name,
  stripProceduralTextures = false,
): THREE.MeshStandardMaterial {
  if (source instanceof THREE.MeshStandardMaterial) {
    const stripMap = stripProceduralTextures && shouldStripExportTexture(source.map);
    const stripRough = stripProceduralTextures && shouldStripExportTexture(source.roughnessMap);
    const stripMetal = stripProceduralTextures && shouldStripExportTexture(source.metalnessMap);
    if (!stripMap && !stripRough && !stripMetal) {
      return source;
    }
    const cloned = source.clone();
    if (stripMap) cloned.map = null;
    if (stripRough) cloned.roughnessMap = null;
    if (stripMetal) cloned.metalnessMap = null;
    cloned.needsUpdate = true;
    return cloned;
  }

  const std = source as Partial<THREE.MeshStandardMaterial> & Partial<THREE.MeshBasicMaterial>;
  const color = std.color instanceof THREE.Color ? std.color.clone() : new THREE.Color(0xd8dee0);
  const transparent = Boolean(std.transparent);
  return new THREE.MeshStandardMaterial({
    name,
    color,
    map: stripProceduralTextures && shouldStripExportTexture(std.map) ? null : (std.map ?? null),
    vertexColors: Boolean(std.vertexColors),
    roughness: typeof std.roughness === 'number' ? THREE.MathUtils.clamp(std.roughness, 0.04, 1) : 0.65,
    metalness: typeof std.metalness === 'number' ? THREE.MathUtils.clamp(std.metalness, 0, 1) : 0.08,
    transparent,
    opacity: typeof std.opacity === 'number' ? std.opacity : 1,
    flatShading: !transparent,
    side: std.side ?? THREE.FrontSide,
  });
}

function sanitizeExportMaterialCached(
  mat: THREE.Material,
  cache: Map<THREE.Material, THREE.Material>,
  tempMats: THREE.Material[],
  stripProceduralTextures: boolean,
): THREE.Material {
  const hit = cache.get(mat);
  if (hit) return hit;
  const converted = makeExportStandardMaterial(mat, mat.name, stripProceduralTextures);
  cache.set(mat, converted);
  if (converted !== mat) tempMats.push(converted);
  return converted;
}

/**
 * Sanitizes all materials in a scene tree for GLB export (converts `ShaderMaterial` /
 * `MeshBasicMaterial` and optionally strips procedural `DataTexture` maps).
 */
export function sanitizeMaterialsForGlbExport(
  root: THREE.Object3D,
  opts?: { stripProceduralTextures?: boolean },
): THREE.Material[] {
  const stripProceduralTextures = opts?.stripProceduralTextures ?? true;
  const cache = new Map<THREE.Material, THREE.Material>();
  const tempMats: THREE.Material[] = [];
  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh)) return;
    if (obj.material instanceof THREE.ShaderMaterial && obj.userData.opticLensType !== undefined) {
      const kind = obj.userData.opticLensType as string | undefined;
      const color =
        kind === 'red-dot'
          ? 0xff2d55
          : kind === 'thermal-ir'
            ? 0x22c55e
            : kind === 'zoom-scope'
              ? 0x0ea5e9
              : 0x38bdf8;
      const lensMat = new THREE.MeshStandardMaterial({
        name: `Mat_OpticLens_${kind ?? 'holo'}`,
        color,
        emissive: color,
        emissiveIntensity: 1.2,
        roughness: 0.12,
        metalness: 0.1,
        transparent: true,
        opacity: 0.4,
        side: THREE.DoubleSide,
        flatShading: true,
      });
      tempMats.push(lensMat);
      obj.material = lensMat;
      return;
    }
    if (Array.isArray(obj.material)) {
      obj.material = obj.material.map((m) =>
        m ? sanitizeExportMaterialCached(m, cache, tempMats, stripProceduralTextures) : m,
      );
    } else if (obj.material) {
      obj.material = sanitizeExportMaterialCached(obj.material, cache, tempMats, stripProceduralTextures);
    }
  });
  return tempMats;
}

/**
 * Bakes flat face normals for `flatShading` materials, strips `_cadBary`/`_cadEdge` attributes,
 * and optionally sanitizes materials into export-safe PBR `MeshStandardMaterial`s.
 */
export function bakeFlatNormalsForExport(
  root: THREE.Object3D,
  opts?: { sanitizeMaterials?: boolean; stripProceduralTextures?: boolean },
): BakeExportResult {
  const tempGeos: THREE.BufferGeometry[] = [];
  const tempMats: THREE.Material[] = [];
  const matCache = new Map<THREE.Material, THREE.Material>();
  const doSanitize = opts?.sanitizeMaterials ?? false;
  const stripTex = opts?.stripProceduralTextures ?? true;

  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh) || !obj.geometry) return;
    if (doSanitize) {
      if (Array.isArray(obj.material)) {
        obj.material = obj.material.map((m) =>
          m ? sanitizeExportMaterialCached(m, matCache, tempMats, stripTex) : m,
        );
      } else if (obj.material) {
        obj.material = sanitizeExportMaterialCached(obj.material, matCache, tempMats, stripTex);
      }
    }

    const geo = obj.geometry.index ? obj.geometry.toNonIndexed() : obj.geometry.clone();
    const pos = geo.attributes.position as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) {
      geo.dispose();
      return;
    }

    if (!geo.attributes.normal) {
      geo.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(pos.count * 3), 3));
      writeFaceNormalsRange(pos, geo.attributes.normal as THREE.BufferAttribute, 0, pos.count);
    } else {
      const nrm = geo.attributes.normal as THREE.BufferAttribute;
      if (Array.isArray(obj.material) && geo.groups.length > 0) {
        for (const grp of geo.groups) {
          const m = obj.material[grp.materialIndex ?? 0] ?? obj.material[0];
          if (isFlatMaterial(m)) writeFaceNormalsRange(pos, nrm, grp.start, grp.start + grp.count);
        }
      } else {
        const m = Array.isArray(obj.material) ? obj.material[0] : obj.material;
        if (isFlatMaterial(m)) writeFaceNormalsRange(pos, nrm, 0, pos.count);
      }
      for (let i = 0; i < nrm.count; i++) {
        const nx = nrm.getX(i), ny = nrm.getY(i), nz = nrm.getZ(i);
        const len = Math.hypot(nx, ny, nz);
        if (!Number.isFinite(len) || len < 1e-6) nrm.setXYZ(i, 0, 1, 0);
        else nrm.setXYZ(i, nx / len, ny / len, nz / len);
      }
    }

    if (!Array.isArray(obj.material)) geo.clearGroups();
    if (geo.attributes._cadBary) geo.deleteAttribute('_cadBary');
    if (geo.attributes._cadEdge) geo.deleteAttribute('_cadEdge');
    obj.geometry = geo;
    tempGeos.push(geo);
  });

  return { geometries: tempGeos, materials: tempMats };
}

/**
 * Filters degenerate triangles (`crossLen <= 1e-10`), computes crisp flat face normals,
 * and ensures valid `position`, `normal`, and `uv` attributes for flat-shaded GLB export.
 */
export function sanitizeGeometryForFlatGlbExport(geom: THREE.BufferGeometry): THREE.BufferGeometry {
  const nonIdx = geom.index ? geom.toNonIndexed() : geom.clone();
  const pos = nonIdx.attributes.position as THREE.BufferAttribute | undefined;
  if (!pos || pos.count < 3) return nonIdx;

  const uv = nonIdx.attributes.uv as THREE.BufferAttribute | undefined;
  const triCount = Math.floor(pos.count / 3);
  const validTris: number[] = [];

  for (let t = 0; t < triCount; t++) {
    const v0 = t * 3;
    const ax = pos.getX(v0), ay = pos.getY(v0), az = pos.getZ(v0);
    const e1x = pos.getX(v0 + 1) - ax, e1y = pos.getY(v0 + 1) - ay, e1z = pos.getZ(v0 + 1) - az;
    const e2x = pos.getX(v0 + 2) - ax, e2y = pos.getY(v0 + 2) - ay, e2z = pos.getZ(v0 + 2) - az;
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    const crossLen = Math.hypot(nx, ny, nz);
    if (Number.isFinite(crossLen) && crossLen > 1e-10) {
      validTris.push(t);
    }
  }

  const outCount = validTris.length * 3;
  const outPos = new Float32Array(outCount * 3);
  const outNorm = new Float32Array(outCount * 3);
  const outUv = new Float32Array(outCount * 2);

  for (let i = 0; i < validTris.length; i++) {
    const v0 = validTris[i]! * 3;
    const ax = pos.getX(v0), ay = pos.getY(v0), az = pos.getZ(v0);
    const bx = pos.getX(v0 + 1), by = pos.getY(v0 + 1), bz = pos.getZ(v0 + 1);
    const cx = pos.getX(v0 + 2), cy = pos.getY(v0 + 2), cz = pos.getZ(v0 + 2);
    const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
    const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
    let nx = e1y * e2z - e1z * e2y;
    let ny = e1z * e2x - e1x * e2z;
    let nz = e1x * e2y - e1y * e2x;
    const len = Math.hypot(nx, ny, nz) || 1;
    nx /= len;
    ny /= len;
    nz /= len;

    const pBase = i * 9;
    outPos[pBase] = ax; outPos[pBase + 1] = ay; outPos[pBase + 2] = az;
    outPos[pBase + 3] = bx; outPos[pBase + 4] = by; outPos[pBase + 5] = bz;
    outPos[pBase + 6] = cx; outPos[pBase + 7] = cy; outPos[pBase + 8] = cz;

    for (let k = 0; k < 3; k++) {
      outNorm[pBase + k * 3] = nx;
      outNorm[pBase + k * 3 + 1] = ny;
      outNorm[pBase + k * 3 + 2] = nz;
      const uOff = i * 6 + k * 2;
      if (uv) {
        outUv[uOff] = uv.getX(v0 + k);
        outUv[uOff + 1] = uv.getY(v0 + k);
      } else {
        outUv[uOff] = (pos.getZ(v0 + k) * 4) % 1;
        outUv[uOff + 1] = 0.875;
      }
    }
  }

  nonIdx.dispose();
  const clean = new THREE.BufferGeometry();
  clean.setAttribute('position', new THREE.BufferAttribute(outPos, 3));
  clean.setAttribute('normal', new THREE.BufferAttribute(outNorm, 3));
  clean.setAttribute('uv', new THREE.BufferAttribute(outUv, 2));
  return clean;
}

/** Measures local bounding boxes for named joint nodes in `root`. */
export function measureJointBounds(
  root: THREE.Object3D,
  nodeNames: readonly string[],
  minSize = 0.04,
): Map<string, LocalJointBounds> {
  const map = new Map<string, LocalJointBounds>();
  if (nodeNames.length === 0) return map;
  root.updateMatrixWorld(true);
  const wanted = new Set(nodeNames);
  const invTarget = new THREE.Matrix4();
  const rel = new THREE.Matrix4();
  const v = new THREE.Vector3();
  const box = new THREE.Box3();
  root.traverse((obj) => {
    if (!wanted.has(obj.name) || map.has(obj.name)) return;
    invTarget.copy(obj.matrixWorld).invert();
    box.makeEmpty();
    obj.traverse((child) => {
      if (!(child instanceof THREE.Mesh) || !child.geometry) return;
      const pos = child.geometry.attributes.position;
      if (!pos || pos.count === 0) return;
      rel.multiplyMatrices(invTarget, child.matrixWorld);
      for (let i = 0; i < pos.count; i++) box.expandByPoint(v.fromBufferAttribute(pos, i).applyMatrix4(rel));
    });
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    const s = box.getSize(new THREE.Vector3());
    map.set(obj.name, {
      center: [c.x, c.y, c.z],
      size: [Math.max(minSize, s.x), Math.max(minSize, s.y), Math.max(minSize, s.z)],
    });
  });
  return map;
}

/** Projects a joint mesh's vertices onto a unit axis relative to `pivot` to measure `[min, max]` span. */
export function measureJointAxisBounds(
  mesh: THREE.Object3D,
  pivot: THREE.Vector3,
  axis: THREE.Vector3,
): { min: number; max: number; span: number } {
  const unitAxis = axis.clone().normalize();
  const v = new THREE.Vector3();
  let min = Infinity;
  let max = -Infinity;
  mesh.updateMatrixWorld(true);
  mesh.traverse((child) => {
    if (!(child instanceof THREE.Mesh) || !child.geometry) return;
    const pos = child.geometry.attributes.position;
    if (!pos) return;
    for (let i = 0; i < pos.count; i++) {
      v.fromBufferAttribute(pos, i).applyMatrix4(child.matrixWorld).sub(pivot);
      const proj = v.dot(unitAxis);
      if (proj < min) min = proj;
      if (proj > max) max = proj;
    }
  });
  if (!Number.isFinite(min) || !Number.isFinite(max)) return { min: 0, max: 0, span: 0 };
  return { min, max, span: max - min };
}


function asRecord(value: unknown): Record<string, unknown> | null {
  if (!value || typeof value !== 'object' || Array.isArray(value)) return null;
  return value as Record<string, unknown>;
}

function stripOmiHolder(holder: { extensions?: Record<string, unknown>; extras?: Record<string, unknown> }): void {
  if (holder.extensions) {
    for (const key of Object.keys(holder.extensions)) {
      if (key.startsWith("OMI_")) delete holder.extensions[key];
    }
  }
  const stuffed = asRecord(holder.extras?.gltfExtensions);
  if (!stuffed) return;
  for (const key of Object.keys(stuffed)) {
    if (key.startsWith("OMI_")) delete stuffed[key];
  }
  if (Object.keys(stuffed).length === 0 && holder.extras) delete holder.extras.gltfExtensions;
}

function stripOmiExtensions(gltf: GltfRootJson): void {
  stripOmiHolder(gltf);
  for (const node of gltf.nodes ?? []) stripOmiHolder(node);
  if (gltf.extensionsUsed) {
    const used = gltf.extensionsUsed.filter((name) => !name.startsWith("OMI_"));
    if (used.length === 0) delete gltf.extensionsUsed;
    else gltf.extensionsUsed = used;
  }
  if (gltf.extensionsRequired) {
    const required = gltf.extensionsRequired.filter((name) => !name.startsWith("OMI_"));
    if (required.length === 0) delete gltf.extensionsRequired;
    else gltf.extensionsRequired = required;
  }
}

/**
 * Patches the JSON chunk of a GLB binary and drops `OMI_*` physics and vehicle extensions.
 * `KHR_physics_rigid_bodies`, `KHR_implicit_shapes`, and `extras.ecctrl` stay.
 */
export function patchGlbJsonChunk(
  originalBuffer: ArrayBuffer,
  mutator: (gltf: GltfRootJson) => void,
): ArrayBuffer {
  return corePatchGlbJsonChunk(originalBuffer, (rawGltf) => {
    const gltf = rawGltf as GltfRootJson;
    mutator(gltf);
    stripOmiExtensions(gltf);
  });
}

export function finiteNumberArray(value: readonly number[], length?: number): boolean {
  return (length === undefined || value.length === length) && value.every(Number.isFinite);
}

export function nearScalar(actual: number, expected: number, tolerance = 1e-5): boolean {
  return (
    Number.isFinite(actual) &&
    Math.abs(actual - expected) <= tolerance * Math.max(1, Math.abs(expected))
  );
}

export function validateExpectedPayload(
  actual: unknown,
  expected: unknown,
  path: string,
  errors: string[],
): void {
  if (typeof expected === 'number') {
    if (typeof actual !== 'number' || !nearScalar(actual, expected)) {
      errors.push(`${path} expected ${expected}, got ${String(actual)}`);
    }
    return;
  }
  if (typeof expected === 'string' || typeof expected === 'boolean' || expected === null) {
    if (actual !== expected) errors.push(`${path} expected ${String(expected)}, got ${String(actual)}`);
    return;
  }
  if (Array.isArray(expected)) {
    if (!Array.isArray(actual) || actual.length !== expected.length) {
      errors.push(`${path} expected ${expected.length} entries`);
      return;
    }
    for (let i = 0; i < expected.length; i++) {
      validateExpectedPayload(actual[i], expected[i], `${path}[${i}]`, errors);
    }
    return;
  }
  if (typeof expected === 'object' && expected !== null) {
    if (typeof actual !== 'object' || actual === null) {
      errors.push(`${path} is missing`);
      return;
    }
    for (const [key, value] of Object.entries(expected)) {
      if (value !== undefined) {
        validateExpectedPayload((actual as Record<string, unknown>)[key], value, `${path}.${key}`, errors);
      }
    }
  }
}

export function parseRawGlbJsonDocument<T = Record<string, unknown>>(buffer: ArrayBuffer | Uint8Array): T {
  const ab =
    buffer instanceof Uint8Array
      ? (buffer.buffer.slice(buffer.byteOffset, buffer.byteOffset + buffer.byteLength) as ArrayBuffer)
      : buffer;
  return parseGlbJson(ab) as unknown as T;
}

export function extractGlbJsonManifest(
  buffer: ArrayBuffer,
): { manifestJson: string; extensionsUsed: string[] } {
  if (buffer.byteLength < 20) return { manifestJson: '{}', extensionsUsed: [] };
  const parsed = parseRawGlbJsonDocument<{ extensionsUsed?: string[] }>(buffer);
  return {
    manifestJson: JSON.stringify(parsed, null, 2),
    extensionsUsed: Array.isArray(parsed.extensionsUsed) ? parsed.extensionsUsed : [],
  };
}

export function validateRawGlbJointReferences(buffer: ArrayBuffer): string[] {
  const errors: string[] = [];
  try {
    const doc = parseRawGlbJsonDocument<{
      nodes?: Array<{
        name?: string;
        extensions?: { KHR_physics_rigid_bodies?: { joint?: { connectedNode?: unknown } } };
      }>;
    }>(buffer);
    const nodes = doc.nodes ?? [];
    for (let index = 0; index < nodes.length; index++) {
      const node = nodes[index];
      const joint = node?.extensions?.KHR_physics_rigid_bodies?.joint;
      if (!joint) continue;
      const connected = joint.connectedNode;
      if (
        typeof connected !== 'number' ||
        !Number.isInteger(connected) ||
        connected < 0 ||
        connected >= nodes.length
      ) {
        errors.push(`Joint "${node?.name ?? `node_${index}`}" targets missing connectedNode index ${String(connected)}`);
      }
    }
  } catch (err) {
    errors.push(`Invalid GLB JSON: ${err instanceof Error ? err.message : String(err)}`);
  }
  return errors;
}
