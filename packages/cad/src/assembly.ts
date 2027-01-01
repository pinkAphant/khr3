import {
  compileKhrScene,
  exportKhrGlb,
  type KhrExportNodeFields,
  type KhrExportNodeSpec,
  type KhrImplicitShape,
  type KhrMotion,
  type KhrParsedAsset,
} from "@khr3/core";
import {
  BufferAttribute,
  BufferGeometry,
  Group,
  type Material,
  Mesh,
  MeshStandardMaterial,
  Object3D,
  Points,
  PointsMaterial,
  Quaternion,
  Scene,
  Vector3,
} from "three";
import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { needsNativeMass, nativeMass, validateCollider, type MassPart } from "./nativeMass.js";
import { implicitMesh, implicitShapeMetrics, implicitVolume, validateImplicitShape } from "./implicit.js";
import type {
  KhrCadColliderMaterial,
  KhrCadColliderShape,
  KhrCadColliderSpec,
  KhrCadSolidPayload,
  Quat,
  Vec3,
} from "./types.js";

function isIdentityPose(pos?: Vec3, quat?: Quat): boolean {
  const pOk = !pos || (Math.abs(pos[0]) <= 1e-9 && Math.abs(pos[1]) <= 1e-9 && Math.abs(pos[2]) <= 1e-9);
  if (!pOk) return false;
  if (!quat) return true;
  const q = new Quaternion(quat[0], quat[1], quat[2], quat[3]).normalize();
  return Math.abs(q.w) >= 1 - 1e-12;
}

/** An initialized `@pinkaphant/rapier3d-simd-compat` module (after `await RAPIER.init()`). */
export type KhrCadRapier = typeof RAPIER;

function geometryTrimesh(geometry: BufferGeometry): { vertices: Float32Array; indices: Uint32Array } {
  const pos = geometry.getAttribute("position");
  const vertices = new Float32Array(pos.count * 3);
  for (let i = 0; i < pos.count; i++) {
    vertices[i * 3] = pos.getX(i);
    vertices[i * 3 + 1] = pos.getY(i);
    vertices[i * 3 + 2] = pos.getZ(i);
  }
  const indices = geometry.index
    ? Uint32Array.from(geometry.index.array)
    : Uint32Array.from({ length: pos.count }, (_, i) => i);
  return { vertices, indices };
}

function implicitPartCentroid(shape: KhrImplicitShape, pos?: Vec3, quat?: Quat): Vec3 {
  const px = pos?.[0] ?? 0;
  const py = pos?.[1] ?? 0;
  const pz = pos?.[2] ?? 0;
  const cy = implicitShapeMetrics(shape).centerY;
  if (cy === 0) return [px, py, pz];
  if (!quat) return [px, py + cy, pz];
  const q = new Quaternion(quat[0], quat[1], quat[2], quat[3]).normalize();
  const c = new Vector3(0, cy, 0).applyQuaternion(q);
  return [px + c.x, py + c.y, pz + c.z];
}

function colliderMaterialFields(
  col: KhrCadColliderMaterial,
  defaults?: KhrCadColliderMaterial,
): KhrCadColliderMaterial {
  const out: KhrCadColliderMaterial = { ...defaults };
  if (col.friction !== undefined) out.friction = col.friction;
  if (col.staticFriction !== undefined) out.staticFriction = col.staticFriction;
  if (col.dynamicFriction !== undefined) out.dynamicFriction = col.dynamicFriction;
  if (col.restitution !== undefined) out.restitution = col.restitution;
  if (col.frictionCombine !== undefined) out.frictionCombine = col.frictionCombine;
  if (col.restitutionCombine !== undefined) out.restitutionCombine = col.restitutionCombine;
  if (col.collisionSystems !== undefined) out.collisionSystems = [...col.collisionSystems];
  if (col.collideWithSystems !== undefined) out.collideWithSystems = [...col.collideWithSystems];
  if (col.notCollideWithSystems !== undefined) out.notCollideWithSystems = [...col.notCollideWithSystems];
  return out;
}

function validatePose(pos?: Vec3, quat?: Quat): void {
  if (pos !== undefined && (pos.length !== 3 || !pos.every(Number.isFinite))) {
    throw new RangeError("position must be a finite 3-tuple");
  }
  if (quat !== undefined) {
    if (quat.length !== 4 || !quat.every(Number.isFinite)) {
      throw new RangeError("quaternion must be a finite 4-tuple");
    }
    const lenSq = quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3];
    if (!(lenSq > 1e-12)) {
      throw new RangeError("quaternion must be non-zero");
    }
  }
}

function applyLocalPose(node: Object3D, pos?: Vec3, quat?: Quat): void {
  validatePose(pos, quat);
  if (pos) node.position.set(pos[0], pos[1], pos[2]);
  if (quat) node.quaternion.set(quat[0], quat[1], quat[2], quat[3]).normalize();
}

function claimUniqueName(desired: string, used: Set<string>): string {
  const base = desired.trim();
  if (!base) throw new RangeError("KHR scene node name must be non-empty");
  if (!used.has(base)) {
    used.add(base);
    return base;
  }
  let suffix = 1;
  while (used.has(`${base}_${suffix}`)) suffix++;
  const next = `${base}_${suffix}`;
  used.add(next);
  return next;
}

let sharedColliderOnlyMaterial: MeshStandardMaterial | null = null;
let sharedColliderOnlyPointsMaterial: PointsMaterial | null = null;

function getColliderOnlyPointsMaterial(): PointsMaterial {
  if (!sharedColliderOnlyPointsMaterial) {
    sharedColliderOnlyPointsMaterial = new PointsMaterial({
      name: "khrColliderOnlyPoints",
      size: 0,
      opacity: 0,
      alphaTest: 1,
      transparent: false,
      depthWrite: false,
      colorWrite: false,
    });
    sharedCadMaterials.add(sharedColliderOnlyPointsMaterial);
  }
  return sharedColliderOnlyPointsMaterial;
}

const sharedCadMaterials = new WeakSet<Material>();

export function isSharedCadMaterial(mat: Material): boolean {
  return sharedCadMaterials.has(mat);
}

/**
 * Standard glTF 2.0 `alphaMode: "MASK"` (`alphaCutoff: 1, baseColorFactor: [1,1,1,0]`) material
 * so collider-only trimesh/convex-hull nodes remain `node.visible === true` for `GLTFExporter`
 * and `compileKhrScene` while discarding 100% of rendered fragments in every glTF 2.0 viewer.
 */
export function getColliderOnlyMaterial(): MeshStandardMaterial {
  if (!sharedColliderOnlyMaterial) {
    sharedColliderOnlyMaterial = new MeshStandardMaterial({
      name: "khrColliderOnly",
      opacity: 0,
      alphaTest: 1,
      transparent: false,
      depthWrite: false,
      colorWrite: false,
    });
    sharedCadMaterials.add(sharedColliderOnlyMaterial);
  }
  return sharedColliderOnlyMaterial;
}

const flatMaterialCache = new WeakMap<Material, Material>();

function ensureMaterialForGeometry(mat: Material, geometry: BufferGeometry): Material {
  if (geometry.getAttribute("normal")) return mat;
  const std = mat as MeshStandardMaterial;
  if (std.flatShading === true) return mat;
  let cached = flatMaterialCache.get(mat);
  if (!cached) {
    const flatClone = mat.clone() as MeshStandardMaterial;
    flatClone.flatShading = true;
    cached = flatClone;
    flatMaterialCache.set(mat, cached);
    if (sharedCadMaterials.has(mat)) sharedCadMaterials.add(cached);
  }
  return cached;
}

function meshOptions(shape: Extract<KhrCadColliderShape, { vertices: Float32Array }>) {
  validateCollider(shape);
  return {
    convexHull: shape.type === "convexHull" || shape.type === "convexMesh",
    meshMode: shape.type === "convexMesh" || shape.type === "convexDecomposition" ? shape.type : undefined,
    borderRadius: "borderRadius" in shape ? shape.borderRadius : undefined,
  };
}

function makeMeshColliderNode(
  nodeName: string,
  shape: Extract<KhrCadColliderShape, { vertices: Float32Array }>,
  pos?: Vec3,
  quat?: Quat,
): Mesh | Points {
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(new Float32Array(shape.vertices), 3));
  if ("indices" in shape) {
    geometry.setIndex(new BufferAttribute(new Uint32Array(shape.indices), 1));
    const mesh = new Mesh(geometry, getColliderOnlyMaterial());
    mesh.name = nodeName;
    mesh.castShadow = false;
    mesh.receiveShadow = false;
    mesh.userData.khrColliderOnly = true;
    applyLocalPose(mesh, pos, quat);
    return mesh;
  }
  // glTF 2.0 §3.7.2.1: arbitrary vertex counts (e.g. 8-vertex quad prisms) are mode 0 (POINTS), not unindexed mode 4 (TRIANGLES).
  const pts = new Points(geometry, getColliderOnlyPointsMaterial());
  pts.name = nodeName;
  pts.frustumCulled = false;
  pts.userData.khrColliderOnly = true;
  applyLocalPose(pts, pos, quat);
  return pts;
}

export interface AttachCollidersOptions {
  defaults?: KhrCadColliderMaterial;
  usedNames?: Set<string>;
}

export function attachColliders(
  bodyNode: Object3D,
  colliders: readonly KhrCadColliderSpec[],
  options: AttachCollidersOptions = {},
): { inlineCollider?: KhrExportNodeFields["collider"]; childSpecs: KhrExportNodeSpec[] } {
  if (!bodyNode.name) throw new RangeError("attachColliders requires a named bodyNode");
  if (colliders.length === 0) return { childSpecs: [] };
  const used = options.usedNames ?? new Set([bodyNode.name]);
  used.add(bodyNode.name);
  if (colliders.length === 1) {
    const only = colliders[0]!;
    if (
      !("vertices" in only.shape) &&
      isIdentityPose(only.localPosition, only.localQuaternion)
    ) {
      return {
        inlineCollider: {
          shape: structuredClone(only.shape),
          ...colliderMaterialFields(only, options.defaults),
        },
        childSpecs: [],
      };
    }
  }
  const childSpecs: KhrExportNodeSpec[] = [];
  for (let i = 0; i < colliders.length; i++) {
    const col = colliders[i]!;
    const matFields = colliderMaterialFields(col, options.defaults);
    if ("vertices" in col.shape) {
      const desired = col.shape.meshNodeName || `${bodyNode.name}_Hull_${i}`;
      const nodeName = claimUniqueName(desired, used);
      const mesh = makeMeshColliderNode(nodeName, col.shape, col.localPosition, col.localQuaternion);
      bodyNode.add(mesh);
      childSpecs.push({
        node: mesh,
        nodeName,
        collider: {
          meshNode: mesh,
          meshNodeName: nodeName,
          ...meshOptions(col.shape),
          ...matFields,
        },
      });
    } else {
      const nodeName = claimUniqueName(`${bodyNode.name}_Col_${i}`, used);
      const child = new Object3D();
      child.name = nodeName;
      applyLocalPose(child, col.localPosition, col.localQuaternion);
      bodyNode.add(child);
      childSpecs.push({
        node: child,
        nodeName,
        collider: {
          shape: structuredClone(col.shape),
          ...matFields,
        },
      });
    }
  }
  return { childSpecs };
}

export interface KhrAssetPartSpec {
  name?: string;
  shape: KhrImplicitShape;
  position?: Vec3;
  quaternion?: Quat;
  material?: Material;
  collider?: boolean;
  visual?: boolean;
  colliderMaterial?: KhrCadColliderMaterial;
  radialSegments?: number;
  capSegments?: number;
}

export interface KhrAssetBodyOptions {
  parent?: Object3D;
  position?: Vec3;
  quaternion?: Quat;
  motion?: "fixed" | "dynamic" | "kinematic" | KhrMotion;
  density?: number;
  material?: Material;
  colliderMaterial?: KhrCadColliderMaterial;
  parts?: readonly KhrAssetPartSpec[];
  solid?: KhrCadSolidPayload | readonly KhrCadSolidPayload[];
  colliders?: readonly KhrCadColliderSpec[];
  visual?: Object3D | readonly Object3D[];
  joint?: KhrExportNodeFields["joint"];
  extras?: Record<string, unknown>;
}

export interface KhrAssetTriggerOptions {
  parent?: Object3D;
  position?: Vec3;
  quaternion?: Quat;
  shape: KhrCadColliderShape;
  collisionSystems?: string[];
  collideWithSystems?: string[];
  notCollideWithSystems?: string[];
  extras?: Record<string, unknown>;
}

export interface KhrAssetSocketOptions {
  parent?: Object3D;
  position?: Vec3;
  quaternion?: Quat;
  extras?: Record<string, unknown>;
}

export interface KhrAssetBuilder {
  readonly scene: Scene;
  readonly specs: KhrExportNodeSpec[];
  addBody(bodyName: string, options?: KhrAssetBodyOptions): Object3D;
  addTrigger(triggerName: string, options: KhrAssetTriggerOptions): Object3D;
  addSocket(socketName: string, options?: KhrAssetSocketOptions): Object3D;
  compile<TBody = unknown, TJoint = unknown>(sceneExtras?: Record<string, unknown>): KhrParsedAsset<TBody, TJoint>;
  toGlb(sceneExtras?: Record<string, unknown>): Promise<ArrayBuffer>;
}

export interface KhrAssetOptions {
  /**
   * Initialized Rapier module. Required only for bodies that mix densities, so Rapier (parry + glamx)
   * computes their exact compound inertia, which `KHR_physics_rigid_bodies` cannot express per collider.
   */
  rapier?: KhrCadRapier;
}

export function createKhrAsset(name = "Asset", assetOptions: KhrAssetOptions = {}): KhrAssetBuilder {
  const scene = new Scene();
  scene.name = name;
  const specs: KhrExportNodeSpec[] = [];
  const usedNames = new Set<string>();

  const validateSubtreeNames = (root: Object3D, staged: Set<string>) => {
    root.traverse((obj) => {
      if (!obj.name) return;
      if (staged.has(obj.name)) {
        throw new RangeError(`Duplicate scene node name "${obj.name}"`);
      }
      staged.add(obj.name);
    });
  };

  return {
    scene,
    specs,
    addBody(bodyName: string, options: KhrAssetBodyOptions = {}): Object3D {
      const trimmed = bodyName.trim();
      if (!trimmed) throw new RangeError("Body name must be non-empty");
      if (usedNames.has(trimmed)) throw new RangeError(`Duplicate scene node name "${trimmed}"`);
      validatePose(options.position, options.quaternion);
      if (options.density !== undefined && (!Number.isFinite(options.density) || options.density <= 0)) {
        throw new RangeError("density must be finite and positive");
      }
      const stagedNames = new Set(usedNames);
      stagedNames.add(trimmed);
      let defaultMatCache: Material | undefined;
      const getDefaultMat = () => options.material ?? (defaultMatCache ??= new MeshStandardMaterial());

      const parts = options.parts ?? [];
      const physicalPartCount = parts.reduce((n, p) => n + (p.collider === false ? 0 : 1), 0);
      const solids: readonly KhrCadSolidPayload[] = options.solid
        ? Array.isArray(options.solid)
          ? options.solid
          : [options.solid as KhrCadSolidPayload]
        : [];
      const solidColliders = solids.flatMap((s) => s.colliders);
      const rawExtraColliders = options.colliders ?? [];
      const extraColliders = [...solidColliders, ...rawExtraColliders];
      const visuals: readonly Object3D[] = options.visual
        ? Array.isArray(options.visual)
          ? [...options.visual]
          : [options.visual as Object3D]
        : [];
      for (const v of visuals) validateSubtreeNames(v, stagedNames);

      const useNative = parts.some((p) => p.collider !== false && needsNativeMass(p.shape)) ||
        extraColliders.some((c) => needsNativeMass(c.shape));
      let partsVolume = 0;
      for (const p of parts) {
        validatePose(p.position, p.quaternion);
        validateImplicitShape(p.shape);
        if (!useNative && p.collider !== false) partsVolume += implicitVolume(p.shape);
      }

      let extraImplicitVolume = 0;
      let hasUncoveredMeshCollider = false;
      let solidsTotalMass = 0;
      let allSolidsHaveMass = solids.length > 0;
      for (const s of solids) {
        if (s.mass !== undefined && Number.isFinite(s.mass) && s.mass >= 0) {
          solidsTotalMass += s.mass;
        } else {
          allSolidsHaveMass = false;
        }
      }
      for (const col of rawExtraColliders) {
        if ("vertices" in col.shape) hasUncoveredMeshCollider = true;
        else if (!useNative) extraImplicitVolume += implicitVolume(col.shape);
      }
      if (!allSolidsHaveMass) {
        for (const col of solidColliders) {
          if ("vertices" in col.shape) hasUncoveredMeshCollider = true;
          else if (!useNative) extraImplicitVolume += implicitVolume(col.shape);
        }
      }

      let motion: KhrMotion | undefined;
      if (options.motion === "kinematic") {
        motion = { isKinematic: true };
      } else if (
        options.motion === "dynamic" ||
        (typeof options.motion === "object" && options.motion !== null)
      ) {
        const base: KhrMotion = typeof options.motion === "object" ? { ...options.motion } : {};
        if (!base.isKinematic && useNative) {
          // Bake the same native shapes used for collision, including all density and pose contributions.
          const masses: MassPart[] = [];
          for (const p of parts) {
            if (p.collider === false) continue;
            masses.push({ shape: p.shape, position: p.position, quaternion: p.quaternion, density: options.density ?? 1 });
          }
          for (const s of solids) {
            if (s.mass !== undefined && s.volume > 0) {
              masses.push({ shape: { type: "trimesh", ...geometryTrimesh(s.geometry) }, density: s.mass / s.volume });
            } else {
              for (const c of s.colliders) {
                masses.push({ shape: c.shape, position: c.localPosition, quaternion: c.localQuaternion, density: c.density ?? options.density ?? 1 });
              }
            }
          }
          for (const c of rawExtraColliders) {
            masses.push({ shape: c.shape, position: c.localPosition, quaternion: c.localQuaternion, density: c.density ?? options.density ?? 1 });
          }
          const mixed = masses.some((m) => m.density !== masses[0]?.density);
          if (base.mass === undefined || mixed) {
            const result = nativeMass(assetOptions.rapier, masses);
            const targetMass = base.mass ?? result.mass;
            base.mass = targetMass;
            if (mixed) {
              base.centerOfMass ??= result.center;
              if (!base.inertiaDiagonal && !base.inertiaOrientation) {
                const ratio = targetMass > 0 ? targetMass / result.mass : 1;
                base.inertiaDiagonal = result.inertia.map((v) => v * ratio) as Vec3;
                base.inertiaOrientation = result.frame;
              }
            }
          }
        } else if (!base.isKinematic) {
          if (base.mass === undefined && options.density !== undefined && hasUncoveredMeshCollider) {
            throw new RangeError(
              `Body "${trimmed}" specifies density with mesh colliders lacking solid.mass; pass solid.mass or motion.mass instead`,
            );
          }
          const densities: number[] = [];
          for (const col of extraColliders) {
            if (col.density !== undefined && Number.isFinite(col.density) && col.density > 0) {
              densities.push(col.density);
            }
          }
          for (const s of solids) {
            if (
              s.mass !== undefined &&
              s.volume > 0 &&
              !s.colliders.some((c) => c.density !== undefined && c.density > 0)
            ) {
              densities.push(s.mass / s.volume);
            }
          }
          if (
            options.density !== undefined &&
            (physicalPartCount > 0 || rawExtraColliders.some((c) => c.density === undefined))
          ) {
            densities.push(options.density);
          }
          const hasMixedDensities =
            densities.length > 1 &&
            densities.some((d) => Math.abs(d - densities[0]!) > 1e-6 * Math.max(1, densities[0]!));

          if (hasMixedDensities) {
            let totalM = 0;
            let wx = 0,
              wy = 0,
              wz = 0;
            const massColliders: MassPart[] = [];
            let canDeriveInertia = true;
            const addWeighted = (m: number, c: Vec3, collider?: (typeof massColliders)[number]) => {
              if (!(m > 0)) return;
              totalM += m;
              wx += m * c[0];
              wy += m * c[1];
              wz += m * c[2];
              if (collider) massColliders.push(collider);
              else canDeriveInertia = false;
            };
            for (const s of solids) {
              if (s.mass === undefined || !Number.isFinite(s.mass)) {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes densities across solids lacking mass`);
                }
                canDeriveInertia = false;
              } else {
                addWeighted(s.mass, s.centerOfMass, {
                  shape: { type: "trimesh", ...geometryTrimesh(s.geometry) },
                  density: s.mass / s.volume,
                });
              }
            }
            for (const p of parts) {
              if (p.collider === false) continue;
              if (options.density === undefined) {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes solid and implicit parts without body density`);
                }
                canDeriveInertia = false;
              } else {
                addWeighted(
                  implicitVolume(p.shape) * options.density,
                  implicitPartCentroid(p.shape, p.position, p.quaternion),
                  { shape: p.shape, density: options.density, position: p.position, quaternion: p.quaternion },
                );
              }
            }
            for (const col of rawExtraColliders) {
              if ("vertices" in col.shape) {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes raw mesh colliders across densities without centerOfMass`);
                }
                canDeriveInertia = false;
                continue;
              }
              const d = col.density ?? options.density;
              if (d === undefined) {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes extra implicit colliders without density`);
                }
                canDeriveInertia = false;
              } else {
                addWeighted(
                  implicitVolume(col.shape) * d,
                  implicitPartCentroid(col.shape, col.localPosition, col.localQuaternion),
                  { shape: col.shape, density: d, position: col.localPosition, quaternion: col.localQuaternion },
                );
              }
            }
            if (totalM > 0) {
              const massScale = base.mass !== undefined ? base.mass / totalM : 1;
              base.mass ??= totalM;
              const resolvedCom: Vec3 = base.centerOfMass ?? [wx / totalM, wy / totalM, wz / totalM];
              base.centerOfMass = resolvedCom;
              if (canDeriveInertia && base.inertiaDiagonal === undefined && base.inertiaOrientation === undefined) {
                const rapier = assetOptions.rapier;
                if (!rapier) {
                  throw new RangeError(
                    `Body "${trimmed}" mixes densities; pass { rapier } (an initialized @pinkaphant/rapier3d-simd-compat) so Rapier computes its exact inertia`,
                  );
                }
                const result = nativeMass(rapier, massColliders);
                base.inertiaDiagonal = result.inertia.map((v) => v * massScale) as Vec3;
                base.inertiaOrientation = result.frame;
              }
            }
          } else if (base.mass === undefined) {
            const totalImplicitVolume = partsVolume + extraImplicitVolume;
            const coveredSolidsMass = allSolidsHaveMass ? solidsTotalMass : 0;
            if (options.density !== undefined) {
              const derivedMass = coveredSolidsMass + totalImplicitVolume * options.density;
              if (derivedMass > 0) base.mass = derivedMass;
            } else if (allSolidsHaveMass && physicalPartCount === 0 && rawExtraColliders.length === 0) {
              base.mass = solidsTotalMass;
            }
          }
        }
        motion = base;
      }

      const singleInlinePart =
        parts.length === 1 &&
        extraColliders.length === 0 &&
        visuals.length === 0 &&
        solids.length === 0 &&
        isIdentityPose(parts[0]!.position, parts[0]!.quaternion);

      let bodyNode: Object3D;
      let inlineCollider: KhrExportNodeFields["collider"] | undefined;
      const childSpecs: KhrExportNodeSpec[] = [];

      if (singleInlinePart) {
        const p = parts[0]!;
        if (p.visual !== false && !(p.shape.type === "plane" && p.shape.sizeX === 0)) {
          bodyNode = implicitMesh(trimmed, p.shape, p.material ?? getDefaultMat(), p);
        } else {
          bodyNode = new Group();
          bodyNode.name = trimmed;
        }
        if (p.collider !== false) {
          inlineCollider = {
            shape: structuredClone(p.shape),
            ...options.colliderMaterial,
            ...p.colliderMaterial,
          };
        }
      } else {
        bodyNode = new Group();
        bodyNode.name = trimmed;
        for (let i = 0; i < solids.length; i++) {
          const s = solids[i]!;
          const solidMat = ensureMaterialForGeometry(s.material ?? getDefaultMat(), s.geometry);
          const solidMesh = new Mesh(s.geometry, solidMat);
          solidMesh.name = claimUniqueName(
            s.name ?? (solids.length === 1 ? `${trimmed}_Mesh` : `${trimmed}_Mesh_${i}`),
            stagedNames,
          );
          solidMesh.castShadow = true;
          solidMesh.receiveShadow = true;
          bodyNode.add(solidMesh);
        }
        for (let i = 0; i < parts.length; i++) {
          const p = parts[i]!;
          const partName = claimUniqueName(p.name ?? `${trimmed}_Part_${i}`, stagedNames);
          let partNode: Object3D;
          if (p.visual !== false && !(p.shape.type === "plane" && p.shape.sizeX === 0)) {
            partNode = implicitMesh(partName, p.shape, p.material ?? getDefaultMat(), p);
          } else {
            partNode = new Object3D();
            partNode.name = partName;
            applyLocalPose(partNode, p.position, p.quaternion);
          }
          bodyNode.add(partNode);
          if (p.collider !== false) {
            childSpecs.push({
              node: partNode,
              nodeName: partName,
              collider: {
                shape: structuredClone(p.shape),
                ...options.colliderMaterial,
                ...p.colliderMaterial,
              },
            });
          }
        }
        if (extraColliders.length > 0) {
          const attached = attachColliders(bodyNode, extraColliders, {
            defaults: options.colliderMaterial,
            usedNames: stagedNames,
          });
          if (attached.inlineCollider && childSpecs.length === 0) {
            inlineCollider = attached.inlineCollider;
          } else if (attached.inlineCollider) {
            const colNodeName = claimUniqueName(`${trimmed}_Col_0`, stagedNames);
            const colNode = new Object3D();
            colNode.name = colNodeName;
            bodyNode.add(colNode);
            childSpecs.push({ node: colNode, nodeName: colNodeName, collider: attached.inlineCollider });
          }
          childSpecs.push(...attached.childSpecs);
        }
        for (const v of visuals) bodyNode.add(v);
      }

      applyLocalPose(bodyNode, options.position, options.quaternion);
      const isStaticFixed = options.motion === undefined || options.motion === "fixed";
      if (options.extras) {
        bodyNode.userData = { ...bodyNode.userData, ...structuredClone(options.extras) };
      }
      for (const n of stagedNames) usedNames.add(n);
      (options.parent ?? scene).add(bodyNode);

      const emitBodySpec = Boolean(
        motion || inlineCollider || options.joint || (options.extras && !(isStaticFixed && !options.joint)),
      );
      if (emitBodySpec) {
        specs.push({
          node: bodyNode,
          nodeName: trimmed,
          ...(motion ? { motion } : {}),
          ...(inlineCollider ? { collider: inlineCollider } : {}),
          ...(options.joint ? { joint: options.joint } : {}),
          ...(options.extras ? { extras: options.extras } : {}),
        });
      }
      specs.push(...childSpecs);
      return bodyNode;
    },

    addTrigger(triggerName: string, options: KhrAssetTriggerOptions): Object3D {
      const trimmed = triggerName.trim();
      if (!trimmed) throw new RangeError("Trigger name must be non-empty");
      if (usedNames.has(trimmed)) throw new RangeError(`Duplicate scene node name "${trimmed}"`);
      validatePose(options.position, options.quaternion);
      const filterFields = {
        ...(options.collisionSystems ? { collisionSystems: options.collisionSystems } : {}),
        ...(options.collideWithSystems ? { collideWithSystems: options.collideWithSystems } : {}),
        ...(options.notCollideWithSystems ? { notCollideWithSystems: options.notCollideWithSystems } : {}),
      };
      if ("vertices" in options.shape) {
        if (!options.shape.vertices || options.shape.vertices.length < 9 || options.shape.vertices.length % 3 !== 0) {
          throw new RangeError("Mesh trigger requires at least 3 finite 3D vertices");
        }
        const mesh = makeMeshColliderNode(
          trimmed,
          options.shape,
          [...(options.position ?? [0, 0, 0])] as Vec3,
          [...(options.quaternion ?? [0, 0, 0, 1])] as Quat,
        );
        if (options.extras) mesh.userData = { ...mesh.userData, ...structuredClone(options.extras) };
        usedNames.add(trimmed);
        (options.parent ?? scene).add(mesh);
        specs.push({
          node: mesh,
          nodeName: trimmed,
          trigger: {
            meshNode: mesh,
            meshNodeName: trimmed,
            ...meshOptions(options.shape),
            ...filterFields,
          },
          ...(options.extras ? { extras: options.extras } : {}),
        });
        return mesh;
      }
      validateImplicitShape(options.shape);
      const node = new Object3D();
      node.name = trimmed;
      applyLocalPose(node, options.position, options.quaternion);
      if (options.extras) node.userData = structuredClone(options.extras);
      usedNames.add(trimmed);
      (options.parent ?? scene).add(node);
      specs.push({
        node,
        nodeName: trimmed,
        trigger: {
          shape: structuredClone(options.shape),
          ...filterFields,
        },
        ...(options.extras ? { extras: options.extras } : {}),
      });
      return node;
    },

    addSocket(socketName: string, options: KhrAssetSocketOptions = {}): Object3D {
      const trimmed = socketName.trim();
      if (!trimmed) throw new RangeError("Socket name must be non-empty");
      if (usedNames.has(trimmed)) throw new RangeError(`Duplicate scene node name "${trimmed}"`);
      const node = new Object3D();
      node.name = trimmed;
      applyLocalPose(node, options.position, options.quaternion);
      if (options.extras) {
        node.userData = { ...node.userData, ...structuredClone(options.extras) };
      }
      usedNames.add(trimmed);
      (options.parent ?? scene).add(node);
      return node;
    },

    compile<TBody = unknown, TJoint = unknown>(sceneExtras?: Record<string, unknown>): KhrParsedAsset<TBody, TJoint> {
      return compileKhrScene<TBody, TJoint>(scene, specs, sceneExtras);
    },

    toGlb(sceneExtras?: Record<string, unknown>): Promise<ArrayBuffer> {
      return exportKhrGlb(scene, specs, sceneExtras);
    },
  };
}
