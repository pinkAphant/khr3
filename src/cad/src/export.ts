import * as THREE from 'three';
import { parseGlbJson, patchGlbJsonChunk as corePatchGlbJsonChunk } from './khr/index.js';
import { solveWheelLoads, type EcctrlWheelTag, type KolmoAssetBundle, type KolmoSocketPose } from './bundle.js';
import { type VehicleExportNode } from './vehicleGlb.js';
import type { CarConfigType } from './ecctrlTypes.js';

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

/** Builds a canonical `CarConfigType` ground-vehicle tune from engine horsepower and optional overrides. */
export function buildEcctrlVehicleTune(
  engineHp: number,
  overrides?: Partial<CarConfigType>,
): Partial<CarConfigType> {
  return {
    controlMode: 'VELOCITY',
    engineHorsepower: Math.max(90, Math.round(engineHp)),
    engineMaxRPM: 6500,
    gearRatios: [3.55, 2.18, 1.42, 1.0, 0.82],
    finalDriveRatio: 3.42,
    transmissionMode: 'auto',
    shiftUpRPM: 5600,
    shiftDownRPM: 2300,
    shiftCooldown: 0.32,
    steerRate: Math.round(Math.PI * 2.2 * 1000) / 1000,
    maxSteerAngle: Math.round((Math.PI / 5.5) * 1000) / 1000,
    reverseTorqueScale: 1,
    reverseRPMScale: 0.45,
    ...overrides,
  };
}

export interface VehicleChassisColliderBox {
  name?: string;
  size: readonly [number, number, number];
  center: readonly [number, number, number];
  rotation?: readonly [number, number, number];
}

export interface VehicleJointInput {
  nodeName: string;
  connectedNodeName: string;
  kind: 'fixed' | 'revolute' | 'prismatic';
  axis: [number, number, number];
  limits: [number, number];
  stiffness: number;
  damping: number;
  driveMode?: 'acceleration' | 'force';
  massKg: number;
  role: string;
  breakawayImpulseNs: number;
  colliderSize?: [number, number, number];
}

export interface VehicleWheelInput {
  name: string;
  position: [number, number, number];
  radius: number;
  width: number;
  steer: boolean;
  steerInvert?: boolean;
  drive: boolean;
  brake: boolean;
  travel: number;
  driveTorqueWeight?: number;
  tireGripFactor?: number;
}

const SOCKET_PREFIX_RE = /^(?:socket|ik)_(.+)$/i;

/** Socket poses are in asset coordinates, even when the asset is mounted in a scene. */
export function collectCanonicalSockets(
  root: THREE.Object3D,
  defaultParentPartName: string | null = null,
  bodies?: ReadonlySet<THREE.Object3D>,
) {
  root.updateWorldMatrix(true, true);
  const inverse = root.matrixWorld.clone().invert();
  const sockets: Record<string, [number, number, number]> = Object.create(null);
  const socketPoses: Record<string, KolmoSocketPose> = Object.create(null);
  const relative = new THREE.Matrix4();
  const p = new THREE.Vector3(), q = new THREE.Quaternion(), scale = new THREE.Vector3();
  root.traverse((obj) => {
    if (obj === root) return;
    const short = SOCKET_PREFIX_RE.exec(obj.name)?.[1];
    const id = typeof obj.userData.socketId === 'string' ? obj.userData.socketId : '';
    if (!short && !id && !obj.userData.isIkAnchor) return;
    relative.multiplyMatrices(inverse, obj.matrixWorld).decompose(p, q, scale);
    const position: [number, number, number] = p.toArray();
    const quaternion: [number, number, number, number] = q.normalize().toArray();
    let owner = obj.parent;
    if (bodies) {
      while (owner && owner !== root && !bodies.has(owner)) owner = owner.parent;
      if (owner && !bodies.has(owner)) owner = null;
    }
    const parentPartName = bodies ? owner?.name || defaultParentPartName :
      defaultParentPartName ?? (owner !== root && owner?.name || null);
    for (const name of [obj.name, short, id]) {
      if (!name) continue;
      sockets[name] = position;
      socketPoses[name] = { name, position, quaternion, parentPartName };
    }
  });
  return { sockets, socketPoses };
}

export function normalizeJointAxis(axis: readonly [number, number, number]): {
  primary: 0 | 1 | 2;
  unit: [number, number, number];
} {
  const len = Math.hypot(axis[0], axis[1], axis[2]) || 1;
  const ux = axis[0] / len;
  const uy = axis[1] / len;
  const uz = axis[2] / len;
  const ax = Math.abs(ux);
  const ay = Math.abs(uy);
  const az = Math.abs(uz);
  const primary: 0 | 1 | 2 = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
  return { primary, unit: [ux, uy, uz] };
}

/** Clone a rig once per asset, keeping material and geometry sharing within the instance. */
export function prepareVehicleRig(root: THREE.Group, consume: boolean) {
  const scene = consume ? root : root.clone(true);
  if (!consume) cloneSceneMaterials(scene, { cloneGeometries: true });
  scene.updateMatrixWorld(true);
  const objByName = new Map<string, THREE.Object3D>();
  scene.traverse(obj => {
    if (obj.name && !objByName.has(obj.name)) objByName.set(obj.name, obj);
    if (obj instanceof THREE.SpotLight && obj.userData.kolmoHeadlight) {
      const target = obj.children.find(child => child.name === obj.target.name);
      if (target) obj.target = target;
    }
  });
  const chassisTarget = objByName.get('Chassis') ?? scene;
  if (!chassisTarget.name) chassisTarget.name = 'Chassis';
  return { scene, objByName, chassisTarget };
}

/**
 * Deduplicated deep clone of every `BufferGeometry` and `Material` on meshes under `root`
 * so export sanitization or disposal never mutates or frees caller-owned live GPU resources.
 */
export function cloneSceneMaterials(
  root: THREE.Object3D,
  opts?: { cloneGeometries?: boolean },
): { geometries: THREE.BufferGeometry[]; materials: THREE.Material[] } {
  const cloneGeos = opts?.cloneGeometries ?? false;
  const geoMap = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();
  const matMap = new Map<THREE.Material, THREE.Material>();
  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh)) return;
    if (cloneGeos && obj.geometry instanceof THREE.BufferGeometry) {
      let gHit = geoMap.get(obj.geometry);
      if (!gHit) {
        gHit = obj.geometry.clone();
        geoMap.set(obj.geometry, gHit);
      }
      obj.geometry = gHit;
    }
    const cloneMat = (m: THREE.Material): THREE.Material => {
      let mHit = matMap.get(m);
      if (!mHit) {
        mHit = m.clone();
        matMap.set(m, mHit);
      }
      return mHit;
    };
    if (Array.isArray(obj.material)) {
      obj.material = obj.material.map((m) => (m ? cloneMat(m) : m));
    } else if (obj.material) {
      obj.material = cloneMat(obj.material);
    }
  });
  return {
    geometries: [...geoMap.values()],
    materials: [...matMap.values()],
  };
}

export interface VehicleThrusterInput {
  name: string;
  maxThrust: number;
  maxGimbalAngle?: number;
  torqueRatio?: number;
  invertThrust?: boolean;
  invertTorque?: boolean;
  spinVisual?: boolean;
  boostMultiplier?: number;
  idleSpin?: number;
}

export interface BuildVehicleKhrSpecsOptions {
  root: THREE.Object3D;
  chassisName: string;
  chassisMassKg: number;
  totalMassKg: number;
  centerOfMass: [number, number, number];
  joints: readonly VehicleJointInput[];
  jointBounds: ReadonlyMap<string, LocalJointBounds>;
  wheels: ReadonlyMap<string, VehicleWheelInput>;
  thrusters: ReadonlyMap<string, VehicleThrusterInput>;
  maxSteerAngle?: number;
  chassisColliders?: readonly VehicleChassisColliderBox[];
  ownedPieceMeshes?: (body: THREE.Object3D, isBodyBoundary: (o: THREE.Object3D) => boolean) => THREE.Mesh[];
  includeRollingResistance?: boolean;
  emitThrusterForce?: boolean;
  colliderProps?: { friction: number; restitution: number };
}

const tempColliderNodesByRoot = new WeakMap<THREE.Object3D, THREE.Object3D[]>();

/** Removes any temporary `*_Col` nodes attached under `root` by `buildKhrSpecsForVehicle`. */
export function cleanupKhrSpecTempNodes(root: THREE.Object3D): void {
  const prev = tempColliderNodesByRoot.get(root);
  if (!prev) return;
  for (const node of prev) {
    node.parent?.remove(node);
  }
  tempColliderNodesByRoot.delete(root);
}

/**
 * Shared KHR physics node spec builder for ground cars and aircraft/drones.
 * Supports either explicit box colliders (`chassisColliders`) or per-piece `convexHull` meshes (`ownedPieceMeshes`).
 * Omits explicit `centerOfMass` / `inertiaDiagonal` / `inertiaOrientation` on `motion` so Rapier WASM computes
 * exact inertia tensors natively from colliders.
 */
export function buildKhrSpecsForVehicle(opts: BuildVehicleKhrSpecsOptions): VehicleExportNode[] {
  const {
    root,
    chassisName,
    chassisMassKg,
    totalMassKg,
    joints,
    jointBounds,
    wheels,
    thrusters,
    maxSteerAngle,
  } = opts;
  const colProps = opts.colliderProps ?? { friction: 0.6, restitution: 0.08 };

  // Remove any previously attached temporary collider nodes so repeated calls never accumulate duplicates.
  cleanupKhrSpecTempNodes(root);
  const addedTempNodes: THREE.Object3D[] = [];

  let chassisObj: THREE.Object3D | null = null;
  const objByName = new Map<string, THREE.Object3D>();
  root.traverse((obj) => {
    if (obj.name && !objByName.has(obj.name)) objByName.set(obj.name, obj);
    if (obj.name === chassisName && !chassisObj) chassisObj = obj;
  });
  const chassisTarget: THREE.Object3D = chassisObj ?? root;
  if (!chassisTarget.name) chassisTarget.name = chassisName;

  const claimed = new Set<string>([chassisTarget.name]);
  const specs: VehicleExportNode[] = [
    {
      nodeName: chassisTarget.name,
      motion: { mass: chassisMassKg },
      extras: { role: 'chassis' },
    },
  ];

  const bodyNames = new Set([chassisTarget.name, ...joints.map((j) => j.nodeName), ...wheels.keys(), ...thrusters.keys()]);
  const pieceSpecs = (body: THREE.Object3D): VehicleExportNode[] => {
    if (!opts.ownedPieceMeshes) return [];
    return opts.ownedPieceMeshes(body, (o) => bodyNames.has(o.name)).map((mesh) => {
      let name = mesh.name || `${body.name}_Piece`;
      for (let n = 2; claimed.has(name) || (objByName.get(name) ?? mesh) !== mesh; n++) {
        name = `${mesh.name || `${body.name}_Piece`}_${n}`;
      }
      mesh.name = name;
      claimed.add(name);
      return { nodeName: name, collider: { meshNodeName: name, convexHull: true, ...colProps } };
    });
  };

  if (opts.chassisColliders) {
    for (let i = 0; i < opts.chassisColliders.length; i++) {
      const col = opts.chassisColliders[i]!;
      let colName = col.name || `${chassisTarget.name}_Col_${i}`;
      while (claimed.has(colName) || objByName.has(colName)) colName += `_${i}`;
      claimed.add(colName);
      const colNode = new THREE.Object3D();
      colNode.name = colName;
      colNode.position.set(col.center[0], col.center[1], col.center[2]);
      if (col.rotation) colNode.rotation.set(col.rotation[0], col.rotation[1], col.rotation[2]);
      chassisTarget.add(colNode);
      addedTempNodes.push(colNode);
      specs.push({ nodeName: colName, collider: { shape: { type: 'box', size: [col.size[0], col.size[1], col.size[2]] }, ...colProps } });
    }
  } else {
    specs.push(...pieceSpecs(chassisTarget));
  }

  for (const j of joints) {
    const jObj = objByName.get(j.nodeName);
    if (!jObj || claimed.has(j.nodeName)) continue;
    claimed.add(j.nodeName);

    const bounds = jointBounds.get(j.nodeName);
    const center = bounds?.center ?? [0, 0, 0];
    const jointSpec: NonNullable<VehicleExportNode['joint']> =
      j.kind === 'fixed'
        ? { connectedNodeName: j.connectedNodeName, kind: 'fixed' }
        : {
            connectedNodeName: j.connectedNodeName,
            kind: j.kind,
            axis: j.axis,
            limits: j.limits,
            drive: {
              mode: j.driveMode ?? 'acceleration',
              positionTarget: 0,
              velocityTarget: 0,
              stiffness: j.stiffness,
              damping: j.damping,
            },
          };

    if (opts.ownedPieceMeshes) {
      const pieces = pieceSpecs(jObj);
      if (!pieces.length) continue;
      specs.push(
        {
          nodeName: j.nodeName,
          motion: { mass: j.massKg },
          joint: jointSpec,
          extras: {
            role: j.role,
            ...(j.breakawayImpulseNs > 0 ? { breakaway: { breakImpulseNs: j.breakawayImpulseNs } } : {}),
          },
        },
        ...pieces,
      );
    } else {
      const size = j.colliderSize ?? bounds?.size;
      if (!size) continue;
      let colName = `${j.nodeName}_Col`;
      for (let n = 2; claimed.has(colName) || objByName.has(colName); n++) {
        colName = `${j.nodeName}_Col_${n}`;
      }
      const colNode = new THREE.Object3D();
      colNode.name = colName;
      colNode.position.set(center[0], center[1], center[2]);
      jObj.add(colNode);
      addedTempNodes.push(colNode);
      claimed.add(colName);
      specs.push(
        {
          nodeName: j.nodeName,
          motion: { mass: j.massKg },
          joint: jointSpec,
          extras: {
            role: j.role,
            ...(j.breakawayImpulseNs > 0 ? { breakaway: { breakImpulseNs: j.breakawayImpulseNs } } : {}),
          },
        },
        { nodeName: colName, collider: { shape: { type: 'box', size }, ...colProps } },
      );
    }
  }

  if (addedTempNodes.length > 0) {
    tempColliderNodesByRoot.set(root, addedTempNodes);
  }

  const activeWheelTags: EcctrlWheelTag[] = [];
  for (const [name, wheel] of wheels) {
    const wObj = objByName.get(name);
    if (!wObj || claimed.has(name)) continue;
    claimed.add(name);
    activeWheelTags.push({
      nodeName: name,
      object: wObj,
      position: wheel.position,
      radius: wheel.radius,
      width: wheel.width,
      steer: wheel.steer,
      drive: wheel.drive,
      brake: wheel.brake,
      travel: wheel.travel,
      driveTorqueWeight: wheel.driveTorqueWeight,
      tireGripFactor: wheel.tireGripFactor,
    });
  }

  const r2 = (n: number) => Math.round(n * 100) / 100;
  for (const { tag, cornerMassKg, springK, dampingC } of solveWheelLoads(activeWheelTags, totalMassKg)) {
    const wheel = wheels.get(tag.nodeName)!;
    const sk = r2(springK);
    const dampC = r2(dampingC);
    const maxForce = r2(cornerMassKg * 9.81);
    const steerAngle = wheel.steer && maxSteerAngle !== undefined ? maxSteerAngle : undefined;
    specs.push({
      nodeName: tag.nodeName,
      wheel: {
        radius: wheel.radius,
        width: wheel.width,
        steering: wheel.steer,
        propulsion: wheel.drive,
        ...(wheel.steer && wheel.steerInvert ? { currentSteeringRatio: -1 } : {}),
        suspensionTravel: wheel.travel,
        suspensionStiffness: sk,
        suspensionDampingCompression: dampC,
        suspensionDampingRebound: dampC,
        maxForce: wheel.brake ? maxForce : 0,
        ...(steerAngle !== undefined ? { maxSteeringAngle: steerAngle } : {}),
      },
      extras: {
        role: 'wheel',
        ecctrl: opts.includeRollingResistance ? { rollingResistanceCoef: wheel.drive ? 0.004 : 0.0002 } : {},
      },
    });
  }

  for (const [name, thruster] of thrusters) {
    if (!objByName.has(name) || claimed.has(name)) continue;
    claimed.add(name);
    specs.push({
      nodeName: name,
      ...(opts.emitThrusterForce
        ? {
            thruster: {
              maxForce: thruster.maxThrust,
              ...(thruster.maxGimbalAngle !== undefined ? { maxGimbalAngle: thruster.maxGimbalAngle } : {}),
            },
          }
        : {}),
      extras: {
        role: opts.emitThrusterForce ? (thruster.spinVisual ? 'propeller' : 'booster') : 'thruster',
        ecctrl: {
          ...(thruster.torqueRatio !== undefined ? { torqueRatio: thruster.torqueRatio } : {}),
          ...(thruster.invertThrust !== undefined ? { invertThrust: thruster.invertThrust } : {}),
          ...(thruster.invertTorque !== undefined ? { invertTorque: thruster.invertTorque } : {}),
          ...(thruster.spinVisual !== undefined ? { spinVisual: thruster.spinVisual } : {}),
          ...(thruster.boostMultiplier !== undefined ? { boostMultiplier: thruster.boostMultiplier } : {}),
          ...(thruster.idleSpin !== undefined ? { idleSpin: thruster.idleSpin } : {}),
        },
      },
    });
  }

  return specs;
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

export function validateLoadedKhrRigBodies(
  bundle: KolmoAssetBundle,
  expectedJointCount: number,
  expectedChassisMassKg: number,
  expectedCenterOfMass: readonly [number, number, number],
  requireConvexHullColliders: boolean,
  errors: string[],
): {
  bodyByName: Map<string, KolmoAssetBundle['bodies'][number]>;
  chassis: KolmoAssetBundle['bodies'][number] | undefined;
} {
  const bodyByName = new Map(bundle.bodies.map((body) => [body.nodeName, body]));
  const chassis = bodyByName.get('Chassis') ?? bundle.bodies.find((body) => body.role === 'chassis');
  if (!chassis) errors.push('Missing KHR_physics_rigid_bodies chassis body');
  if (bundle.bodies.length !== expectedJointCount + 1) {
    errors.push(`Body count expected ${expectedJointCount + 1}, got ${bundle.bodies.length}`);
  }

  for (const body of bundle.bodies) {
    const label = `Body "${body.nodeName}"`;
    if (body.mass !== undefined && (!Number.isFinite(body.mass) || body.mass <= 0)) errors.push(`${label} has invalid mass ${String(body.mass)}`);
    if (body.centerOfMass !== undefined && !finiteNumberArray(body.centerOfMass, 3)) errors.push(`${label} has non-finite center of mass`);
    if (!finiteNumberArray(body.localPosition, 3)) errors.push(`${label} has non-finite transform position`);
    if (!finiteNumberArray(body.localQuaternion, 4) || !nearScalar(Math.hypot(...body.localQuaternion), 1)) {
      errors.push(`${label} has an invalid transform quaternion`);
    }
    if (body.colliders.length === 0) errors.push(`${label} has no collider`);
    for (let i = 0; i < body.colliders.length; i++) {
      const collider = body.colliders[i]!;
      if (!finiteNumberArray(collider.localPosition, 3) || !finiteNumberArray(collider.localQuaternion, 4)) {
        errors.push(`${label} collider ${i} has a non-finite transform`);
      }
      if (requireConvexHullColliders && collider.shape.type !== 'convexHull') {
        errors.push(`${label} collider ${i} expected convexHull, got ${collider.shape.type}`);
      } else if (
        collider.shape.type === 'box' &&
        (!finiteNumberArray(collider.shape.size, 3) || collider.shape.size.some((n) => n <= 0))
      ) {
        errors.push(`${label} collider ${i} has invalid box dimensions`);
      }
    }
  }

  if (chassis) {
    if (chassis.mass === undefined || !nearScalar(chassis.mass, expectedChassisMassKg)) {
      errors.push(`Chassis mass expected ${expectedChassisMassKg}, got ${chassis.mass}`);
    }
    if (chassis.centerOfMass !== undefined) {
      for (let i = 0; i < 3; i++) {
        if (!nearScalar(chassis.centerOfMass[i]!, expectedCenterOfMass[i]!)) {
          errors.push(`Chassis centerOfMass[${i}] does not match source`);
        }
      }
    }
  }

  return { bodyByName, chassis };
}

export interface ValidateVehicleContractOptions {
  joints: readonly VehicleJointInput[];
  wheels: readonly VehicleWheelInput[];
  thrusters: readonly VehicleThrusterInput[];
  tune?: unknown;
  droneTune?: unknown;
  flightTune?: unknown;
  normalizeJointAxis?: boolean;
  checkWorldAnchorCoincidence?: boolean;
  checkSpinVisual?: boolean;
  wheelLabel?: string;
}

export function validateLoadedVehicleContract(
  bundle: KolmoAssetBundle,
  bodyByName: ReadonlyMap<string, KolmoAssetBundle['bodies'][number]>,
  opts: ValidateVehicleContractOptions,
  errors: string[],
): {
  wheelByName: Map<string, KolmoAssetBundle['wheels'][number]>;
  thrusterByName: Map<string, KolmoAssetBundle['propellers'][number]>;
} {
  const wheelLabel = opts.wheelLabel ?? 'Wheel';
  for (const expected of opts.joints) {
    const body = bodyByName.get(expected.nodeName);
    if (!body) {
      errors.push(`Missing joint body "${expected.nodeName}"`);
      continue;
    }
    if (!body.joint) {
      errors.push(`Joint body "${expected.nodeName}" has no connected joint`);
      continue;
    }
    if (body.joint.kind !== expected.kind) errors.push(`Joint "${expected.nodeName}" kind does not match source`);
    if (body.joint.connectedNodeName !== expected.connectedNodeName) {
      errors.push(
        `Joint "${expected.nodeName}" expected connected node "${expected.connectedNodeName}", got "${body.joint.connectedNodeName}"`,
      );
    }
    if (body.mass === undefined || !nearScalar(body.mass, expected.massKg)) errors.push(`Joint "${expected.nodeName}" mass does not match source`);
    const axisLen = opts.normalizeJointAxis ? Math.hypot(...expected.axis) : 1;
    if (opts.normalizeJointAxis && axisLen <= 1e-8) {
      errors.push(`Joint "${expected.nodeName}" source axis is degenerate`);
    } else {
      for (let i = 0; i < 3; i++) {
        const expAxis = expected.axis[i]! / axisLen;
        if (!nearScalar(body.joint.axis[i]!, expAxis)) {
          errors.push(`Joint "${expected.nodeName}" axis[${i}] does not match source`);
        }
      }
    }
    if (opts.checkWorldAnchorCoincidence) {
      const connected = bodyByName.get(body.joint.connectedNodeName);
      if (connected) {
        connected.object.updateWorldMatrix(true, false);
        body.object.updateWorldMatrix(true, false);
        const a1 = new THREE.Vector3(...body.joint.anchor1).applyMatrix4(connected.object.matrixWorld);
        const a2 = new THREE.Vector3(...body.joint.anchor2).applyMatrix4(body.object.matrixWorld);
        if (a1.distanceTo(a2) > 1e-5) errors.push(`Joint "${expected.nodeName}" exported anchors are not coincident`);
      }
    }
    if (expected.kind !== 'fixed') {
      if (
        !body.joint.limits ||
        !nearScalar(body.joint.limits[0], expected.limits[0]) ||
        !nearScalar(body.joint.limits[1], expected.limits[1])
      ) {
        errors.push(`Joint "${expected.nodeName}" limits do not match source`);
      }
      const modeMatches = !opts.normalizeJointAxis || body.joint.drive?.mode === (expected.driveMode ?? 'acceleration');
      if (
        !body.joint.drive ||
        !modeMatches ||
        !nearScalar(body.joint.drive.stiffness ?? 0, expected.stiffness) ||
        !nearScalar(body.joint.drive.damping ?? 0, expected.damping)
      ) {
        errors.push(`Joint "${expected.nodeName}" drive tuning does not match source`);
      }
    }
  }

  const wheelByName = new Map(bundle.wheels.map((w) => [w.nodeName, w]));
  if (bundle.wheels.length !== opts.wheels.length) {
    errors.push(`${wheelLabel} count expected ${opts.wheels.length}, got ${bundle.wheels.length}`);
  }
  for (const expected of opts.wheels) {
    const actual = wheelByName.get(expected.name);
    if (!actual) {
      errors.push(`Missing ${wheelLabel.toLowerCase()} "${expected.name}"`);
      continue;
    }
    for (const key of ['radius', 'width', 'travel'] as const) {
      if (!nearScalar(actual[key], expected[key])) errors.push(`Wheel "${expected.name}" ${key} does not match source`);
    }
    if (actual.steer !== expected.steer || actual.drive !== expected.drive || actual.brake !== expected.brake) {
      errors.push(`Wheel "${expected.name}" steering/drive/brake roles do not match source`);
    }
  }

  const thrusterByName = new Map(bundle.propellers.map((t) => [t.nodeName, t]));
  if (bundle.propellers.length !== opts.thrusters.length) {
    errors.push(`Thruster count expected ${opts.thrusters.length}, got ${bundle.propellers.length}`);
  }
  for (const expected of opts.thrusters) {
    const actual = thrusterByName.get(expected.name);
    if (!actual) {
      errors.push(`Missing thruster "${expected.name}"`);
      continue;
    }
    if (!nearScalar(actual.maxThrust, expected.maxThrust) || actual.maxThrust <= 0) {
      errors.push(`Thruster "${expected.name}" maxForce does not match source`);
    }
    if (!finiteNumberArray(actual.position, 3)) errors.push(`Thruster "${expected.name}" has a non-finite position`);
    const ud = (actual.object?.userData ?? {}) as Record<string, unknown>;
    if (expected.torqueRatio !== undefined) {
      const actualTorqueRatio = typeof ud.torqueRatio === 'number' ? ud.torqueRatio : actual.torqueRatio;
      if (actualTorqueRatio === undefined || !nearScalar(actualTorqueRatio, expected.torqueRatio)) {
        errors.push(`Thruster "${expected.name}" torqueRatio does not match source`);
      }
    }
    if (expected.invertThrust !== undefined) {
      const actualInvertThrust = typeof ud.invertThrust === 'boolean' ? ud.invertThrust : actual.invertThrust;
      if (actualInvertThrust !== expected.invertThrust) {
        errors.push(`Thruster "${expected.name}" invertThrust does not match source`);
      }
    }
    if (expected.invertTorque !== undefined) {
      const actualInvertTorque = typeof ud.invertTorque === 'boolean' ? ud.invertTorque : actual.invertTorque;
      if (actualInvertTorque !== expected.invertTorque) {
        errors.push(`Thruster "${expected.name}" invertTorque does not match source`);
      }
    }
    if (opts.checkSpinVisual && expected.spinVisual !== undefined) {
      const actualSpinVisual = typeof ud.spinVisual === 'boolean' ? ud.spinVisual : actual.spinVisual;
      if (actualSpinVisual !== expected.spinVisual) {
        errors.push(`Thruster "${expected.name}" spinVisual does not match source`);
      }
    }
    if (expected.boostMultiplier !== undefined) {
      const actualBoost = typeof ud.boostMultiplier === 'number' ? ud.boostMultiplier : actual.boostMultiplier;
      if (actualBoost === undefined || !nearScalar(actualBoost, expected.boostMultiplier)) {
        errors.push(`Thruster "${expected.name}" boostMultiplier does not match source`);
      }
    }
    if (expected.idleSpin !== undefined) {
      const actualIdleSpin = typeof ud.idleSpin === 'number' ? ud.idleSpin : actual.idleSpin;
      if (actualIdleSpin === undefined || !nearScalar(actualIdleSpin, expected.idleSpin)) {
        errors.push(`Thruster "${expected.name}" idleSpin does not match source`);
      }
    }
  }

  if (opts.tune) validateExpectedPayload(bundle.tune, opts.tune, 'scene.extras.tune', errors);
  if (opts.droneTune) validateExpectedPayload(bundle.droneTune, opts.droneTune, 'scene.extras.droneTune', errors);
  if (opts.flightTune) validateExpectedPayload(bundle.flightTune, opts.flightTune, 'scene.extras.flightTune', errors);
  if (!Number.isFinite(bundle.totalDynamicMass) || bundle.totalDynamicMass <= 0) {
    errors.push('Exported assembly has invalid total dynamic mass');
  }

  return { wheelByName, thrusterByName };
}
