import {
  compileKhrScene,
  exportKhrGlb,
  hideColliderOnly,
  roundHullMassProperties,
  type KhrColliderSpec,
  type KhrExportNodeSpec,
  type KhrImplicitShape,
  type KhrParsedAsset,
  type QuatTuple,
  type Vec3Tuple,
} from '@khr3/core';
import {
  BufferAttribute,
  BufferGeometry,
  Group,
  Material,
  Mesh,
  MeshStandardMaterial,
  Object3D,
  Quaternion,
  Scene,
  Vector3,
} from 'three';
import { implicitMesh, implicitVolume, validateImplicitShape, type ImplicitGeometryOptions } from './implicit.js';
import type { Vec3 } from './types.js';

export type KhrColliderMaterialSpec = Omit<
  NonNullable<KhrExportNodeSpec['collider']>,
  'shape' | 'meshNodeName' | 'convexHull'
>;

export interface KhrImplicitPartSpec extends ImplicitGeometryOptions {
  name?: string;
  shape: KhrImplicitShape;
  position?: Vec3;
  quaternion?: QuatTuple;
  material?: Material;
  /** Emit a visible `THREE.Mesh` for this implicit shape (default `true`). */
  visual?: boolean;
  /** Emit a `KHR_implicit_shapes` collider for this shape (default `true`). */
  collider?: boolean;
  colliderMaterial?: KhrColliderMaterialSpec;
}

export interface KhrSolidPayload {
  geometry: BufferGeometry;
  colliders: readonly KhrColliderSpec[];
  volume?: number;
  mass?: number;
  centerOfMass?: Vec3;
  material?: Material;
  name?: string;
}

export interface KhrSocketAuthorSpec {
  parent?: Object3D;
  position?: Vec3;
  quaternion?: QuatTuple;
  extras?: Record<string, unknown>;
}

export interface KhrBodyAuthorSpec {
  parent?: Object3D;
  position?: Vec3;
  quaternion?: QuatTuple;
  /** Prebuilt `profileSolid`, `panelPayload`, or `{ geometry, colliders, mass }` payload (or array of compound solids). */
  solid?: KhrSolidPayload | readonly KhrSolidPayload[];
  /** Material used when mounting `solid.geometry` or `parts` without an explicit material. */
  material?: Material;
  /** Additional visual `Object3D` children to attach to the rigid body node. */
  visual?: Object3D | readonly Object3D[];
  /** Analytic `KHR_implicit_shapes` parts authored directly in body local coordinates. */
  parts?: readonly KhrImplicitPartSpec[];
  /** Uniform body density in `kg/m^3` used only to set scalar `motion.mass`; physics engine computes CoM and inertia from colliders. */
  density?: number;
  /** Explicit colliders (for example from `profileSolid`, `panelPayload`, or `primitiveCollider`). */
  colliders?: readonly KhrColliderSpec[];
  /** Default friction, restitution, and collision filter systems applied to this body's colliders. */
  colliderMaterial?: KhrColliderMaterialSpec;
  /** `'fixed'` (static, default), `'kinematic'`, `'dynamic'`, or an explicit KHR `motion` object. */
  motion?: 'fixed' | 'kinematic' | 'dynamic' | NonNullable<KhrExportNodeSpec['motion']>;
  /** KHR joint attaching this body to `connectedNode` or `connectedNodeName` (accepts `{ connectedNode, ...drivenAxis(...) }` or `{ connectedNodeName, ...drivenAxis(...) }`). */
  joint?: NonNullable<KhrExportNodeSpec['joint']>;
  extras?: Record<string, unknown>;
}

export interface KhrTriggerAuthorSpec {
  parent?: Object3D;
  position?: Vec3;
  quaternion?: QuatTuple;
  shape: KhrColliderSpec['shape'];
  collisionSystems?: string[];
  collideWithSystems?: string[];
  notCollideWithSystems?: string[];
  extras?: Record<string, unknown>;
}

export interface KhrAssetBuilder {
  readonly scene: Scene;
  readonly specs: KhrExportNodeSpec[];
  addBody(name: string, options?: KhrBodyAuthorSpec): Object3D;
  addTrigger(name: string, options: KhrTriggerAuthorSpec): Object3D;
  addSocket(name: string, options?: KhrSocketAuthorSpec): Object3D;
  compile<TBody = unknown, TJoint = unknown>(sceneExtras?: Record<string, unknown>): KhrParsedAsset<TBody, TJoint>;
  toGlb(sceneExtras?: Record<string, unknown>): Promise<ArrayBuffer>;
}

function isIdentityPose(pos?: readonly number[], quat?: readonly number[]): boolean {
  const pOk = !pos || (Math.abs(pos[0]!) <= 1e-9 && Math.abs(pos[1]!) <= 1e-9 && Math.abs(pos[2]!) <= 1e-9);
  if (!pOk) return false;
  if (!quat) return true;
  const q = new Quaternion(quat[0]!, quat[1]!, quat[2]!, quat[3]!).normalize();
  return Math.abs(q.w) >= 1 - 1e-12;
}

function implicitPartCentroid(shape: KhrImplicitShape, pos?: Vec3, quat?: QuatTuple): Vec3Tuple {
  const px = pos?.[0] ?? 0;
  const py = pos?.[1] ?? 0;
  const pz = pos?.[2] ?? 0;
  if (shape.type === 'plane' || shape.type === 'box' || shape.type === 'sphere' || shape.radiusTop === shape.radiusBottom) {
    return [px, py, pz];
  }
  const cy = roundHullMassProperties(shape).centerY;
  if (!quat) return [px, py + cy, pz];
  const q = new Quaternion(quat[0], quat[1], quat[2], quat[3]).normalize();
  const c = new Vector3(0, cy, 0).applyQuaternion(q);
  return [px + c.x, py + c.y, pz + c.z];
}

function colliderMaterialFields(
  col: Partial<KhrColliderSpec>,
  defaults?: KhrColliderMaterialSpec,
): KhrColliderMaterialSpec {
  const out: KhrColliderMaterialSpec = { ...defaults };
  if (col.friction !== undefined) out.friction = col.friction;
  if (col.staticFriction !== undefined) out.staticFriction = col.staticFriction;
  if (col.dynamicFriction !== undefined) out.dynamicFriction = col.dynamicFriction;
  if (col.restitution !== undefined) out.restitution = col.restitution;
  if (col.frictionCombine !== undefined) out.frictionCombine = col.frictionCombine;
  if (col.restitutionCombine !== undefined) out.restitutionCombine = col.restitutionCombine;
  return out;
}

function validatePose(pos?: readonly number[], quat?: readonly number[]): void {
  if (pos !== undefined && (pos.length !== 3 || !pos.every(Number.isFinite))) {
    throw new RangeError('position must be a finite 3-tuple');
  }
  if (quat !== undefined) {
    if (quat.length !== 4 || !quat.every(Number.isFinite)) {
      throw new RangeError('quaternion must be a finite 4-tuple');
    }
    const lenSq = quat[0]! * quat[0]! + quat[1]! * quat[1]! + quat[2]! * quat[2]! + quat[3]! * quat[3]!;
    if (!(lenSq > 1e-12)) {
      throw new RangeError('quaternion must be non-zero');
    }
  }
}

function applyLocalPose(node: Object3D, pos?: readonly number[], quat?: readonly number[]): void {
  validatePose(pos, quat);
  if (pos) node.position.set(pos[0]!, pos[1]!, pos[2]!);
  if (quat) node.quaternion.set(quat[0]!, quat[1]!, quat[2]!, quat[3]!).normalize();
}

function claimUniqueName(desired: string, used: Set<string>): string {
  const base = desired.trim();
  if (!base) throw new RangeError('KHR scene node name must be non-empty');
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

function makeMeshColliderNode(
  nodeName: string,
  shape: Extract<KhrColliderSpec['shape'], { type: 'convexHull' | 'trimesh' }>,
  pos: Vec3Tuple,
  quat: QuatTuple,
): Mesh {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(new Float32Array(shape.vertices), 3));
  if (shape.type === 'trimesh') {
    geometry.setIndex(new BufferAttribute(new Uint32Array(shape.indices), 1));
  }
  const mesh = new Mesh(geometry);
  mesh.name = nodeName;
  mesh.userData.khrColliderOnly = true;
  hideColliderOnly(mesh);
  applyLocalPose(mesh, pos, quat);
  return mesh;
}

/**
 * Attaches `KhrColliderSpec[]` (implicit shapes, convex-hull cells, or trimesh buffers)
 * to `bodyNode`, returning an inline collider when a single identity-posed implicit shape
 * fits directly on `bodyNode`, plus `KhrExportNodeSpec[]` for any child collider nodes.
 */
export function attachColliders(
  bodyNode: Object3D,
  colliders: readonly KhrColliderSpec[],
  options: { defaults?: KhrColliderMaterialSpec; usedNames?: Set<string> } = {},
): { inlineCollider?: KhrExportNodeSpec['collider']; childSpecs: KhrExportNodeSpec[] } {
  if (!bodyNode.name) throw new RangeError('attachColliders requires a named bodyNode');
  if (colliders.length === 0) return { childSpecs: [] };

  const used = options.usedNames ?? new Set<string>([bodyNode.name]);
  used.add(bodyNode.name);

  if (colliders.length === 1) {
    const only = colliders[0]!;
    if (
      only.shape.type !== 'convexHull' &&
      only.shape.type !== 'trimesh' &&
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
    if (col.shape.type === 'convexHull' || col.shape.type === 'trimesh') {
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
          convexHull: col.shape.type === 'convexHull',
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

/**
 * Headless builder for `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` scenes.
 * Emits Three.js nodes + `KhrExportNodeSpec[]` and delegates GLB serialization to `@khr3/core`,
 * leaving rigid-body center of mass and inertia tensor derivation to the physics engine's colliders.
 */
export function createKhrAsset(name = 'Asset'): KhrAssetBuilder {
  const scene = new Scene();
  scene.name = name;
  const specs: KhrExportNodeSpec[] = [];
  const usedNames = new Set<string>();

  const validateSubtreeNames = (root: Object3D, staged: Set<string>): void => {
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

    addBody(bodyName: string, options: KhrBodyAuthorSpec = {}): Object3D {
      const trimmed = bodyName.trim();
      if (!trimmed) throw new RangeError('Body name must be non-empty');
      if (usedNames.has(trimmed)) throw new RangeError(`Duplicate scene node name "${trimmed}"`);
      validatePose(options.position, options.quaternion);
      if (options.density !== undefined && (!Number.isFinite(options.density) || options.density <= 0)) {
        throw new RangeError('density must be finite and positive');
      }

      const stagedNames = new Set(usedNames);
      stagedNames.add(trimmed);

      let defaultMatCache: MeshStandardMaterial | undefined;
      const getDefaultMat = (): Material => options.material ?? (defaultMatCache ??= new MeshStandardMaterial());
      const parts = options.parts ?? [];
      const physicalPartCount = parts.reduce((n, p) => n + (p.collider === false ? 0 : 1), 0);
      const solids: readonly KhrSolidPayload[] = options.solid
        ? Array.isArray(options.solid)
          ? options.solid
          : [options.solid as KhrSolidPayload]
        : [];
      const solidColliders = solids.flatMap((s) => s.colliders);
      const rawExtraColliders = options.colliders ?? [];
      const extraColliders = [...solidColliders, ...rawExtraColliders];
      const visuals = options.visual
        ? Array.isArray(options.visual)
          ? [...options.visual]
          : [options.visual]
        : [];

      for (const v of visuals) {
        validateSubtreeNames(v, stagedNames);
      }

      let partsVolume = 0;
      for (const p of parts) {
        validatePose(p.position, p.quaternion);
        validateImplicitShape(p.shape);
        if (p.collider !== false) {
          partsVolume += implicitVolume(p.shape);
        }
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
        if (col.shape.type === 'convexHull' || col.shape.type === 'trimesh') {
          hasUncoveredMeshCollider = true;
        } else {
          extraImplicitVolume += implicitVolume(col.shape);
        }
      }
      if (!allSolidsHaveMass) {
        for (const col of solidColliders) {
          if (col.shape.type === 'convexHull' || col.shape.type === 'trimesh') {
            hasUncoveredMeshCollider = true;
          } else {
            extraImplicitVolume += implicitVolume(col.shape);
          }
        }
      }

      // Compute scalar motion.mass (and mass-weighted motion.centerOfMass when a single body mixes
      // distinct densities, since KHR colliders carry no per-collider density field); rotational
      // inertia tensor integration is always delegated natively to the physics engine's colliders.
      let motion: KhrExportNodeSpec['motion'] | undefined;
      if (options.motion === 'kinematic') {
        motion = { isKinematic: true };
      } else if (options.motion === 'dynamic' || (typeof options.motion === 'object' && options.motion !== null)) {
        const base = typeof options.motion === 'object' ? { ...options.motion } : {};
        if (!base.isKinematic) {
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
              s.volume !== undefined &&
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
            let wx = 0, wy = 0, wz = 0;
            const addWeighted = (m: number, c: readonly [number, number, number]) => {
              if (!(m > 0)) return;
              totalM += m;
              wx += m * c[0];
              wy += m * c[1];
              wz += m * c[2];
            };
            for (const s of solids) {
              if (s.mass === undefined || !Number.isFinite(s.mass) || !s.centerOfMass) {
                if (!base.centerOfMass) {
                  throw new RangeError(
                    `Body "${trimmed}" mixes densities across solids lacking mass or centerOfMass`,
                  );
                }
              } else {
                addWeighted(s.mass, s.centerOfMass);
              }
            }
            for (const p of parts) {
              if (p.collider === false) continue;
              if (options.density === undefined) {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes solid and implicit parts without body density`);
                }
              } else {
                addWeighted(implicitVolume(p.shape) * options.density, implicitPartCentroid(p.shape, p.position, p.quaternion));
              }
            }
            for (const col of rawExtraColliders) {
              if (col.shape.type === 'convexHull' || col.shape.type === 'trimesh') {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes raw mesh colliders across densities without centerOfMass`);
                }
                continue;
              }
              const d = col.density ?? options.density;
              if (d === undefined) {
                if (!base.centerOfMass) {
                  throw new RangeError(`Body "${trimmed}" mixes extra implicit colliders without density`);
                }
              } else {
                addWeighted(implicitVolume(col.shape) * d, implicitPartCentroid(col.shape, col.localPosition, col.localQuaternion));
              }
            }
            if (totalM > 0) {
              base.mass ??= totalM;
              base.centerOfMass ??= [wx / totalM, wy / totalM, wz / totalM];
            }
          } else if (base.mass === undefined) {
            const totalImplicitVolume = partsVolume + extraImplicitVolume;
            const coveredSolidsMass = allSolidsHaveMass ? solidsTotalMass : 0;
            if (options.density !== undefined) {
              const derivedMass = coveredSolidsMass + totalImplicitVolume * options.density;
              if (derivedMass > 0) {
                base.mass = derivedMass;
              }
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
      let inlineCollider: KhrExportNodeSpec['collider'] | undefined;
      const childSpecs: KhrExportNodeSpec[] = [];

      if (singleInlinePart) {
        const p = parts[0]!;
        if (p.visual !== false && !(p.shape.type === 'plane' && p.shape.sizeX === 0)) {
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
          const solidMesh = new Mesh(s.geometry, s.material ?? getDefaultMat());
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
          if (p.visual !== false && !(p.shape.type === 'plane' && p.shape.sizeX === 0)) {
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

        for (const v of visuals) {
          bodyNode.add(v);
        }
      }

      applyLocalPose(bodyNode, options.position, options.quaternion);
      const isStaticFixed = options.motion === undefined || options.motion === 'fixed';
      if (options.extras && isStaticFixed && !options.joint) {
        bodyNode.userData = { ...bodyNode.userData, ...structuredClone(options.extras) };
      }

      for (const name of stagedNames) usedNames.add(name);
      (options.parent ?? scene).add(bodyNode);

      const emitBodySpec = Boolean(
        motion ||
        inlineCollider ||
        options.joint ||
        (options.extras && !(isStaticFixed && !options.joint)),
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

    addTrigger(triggerName: string, options: KhrTriggerAuthorSpec): Object3D {
      const trimmed = triggerName.trim();
      if (!trimmed) throw new RangeError('Trigger name must be non-empty');
      if (usedNames.has(trimmed)) throw new RangeError(`Duplicate scene node name "${trimmed}"`);
      validatePose(options.position, options.quaternion);

      const filterFields = {
        ...(options.collisionSystems ? { collisionSystems: options.collisionSystems } : {}),
        ...(options.collideWithSystems ? { collideWithSystems: options.collideWithSystems } : {}),
        ...(options.notCollideWithSystems ? { notCollideWithSystems: options.notCollideWithSystems } : {}),
      };

      if (options.shape.type === 'convexHull' || options.shape.type === 'trimesh') {
        if (!options.shape.vertices || options.shape.vertices.length < 9 || options.shape.vertices.length % 3 !== 0) {
          throw new RangeError('Mesh trigger requires at least 3 finite 3D vertices');
        }
        const mesh = makeMeshColliderNode(
          trimmed,
          options.shape,
          [...(options.position ?? [0, 0, 0])] as Vec3Tuple,
          [...(options.quaternion ?? [0, 0, 0, 1])] as QuatTuple,
        );
        usedNames.add(trimmed);
        (options.parent ?? scene).add(mesh);
        specs.push({
          node: mesh,
          nodeName: trimmed,
          trigger: {
            meshNode: mesh,
            meshNodeName: trimmed,
            convexHull: options.shape.type === 'convexHull',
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

    addSocket(socketName: string, options: KhrSocketAuthorSpec = {}): Object3D {
      const trimmed = socketName.trim();
      if (!trimmed) throw new RangeError('Socket name must be non-empty');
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

    compile<TBody = unknown, TJoint = unknown>(
      sceneExtras?: Record<string, unknown>,
    ): KhrParsedAsset<TBody, TJoint> {
      return compileKhrScene<TBody, TJoint>(scene, specs, sceneExtras);
    },

    toGlb(sceneExtras?: Record<string, unknown>): Promise<ArrayBuffer> {
      return exportKhrGlb(scene, specs, sceneExtras);
    },
  };
}
