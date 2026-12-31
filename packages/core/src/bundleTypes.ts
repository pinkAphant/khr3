import * as THREE from "three";
import { SCALE_UNIFORM_TOL, type RawGltfJson } from "./glb.js";
import { type KhrColliderShape as KhrCadColliderShape, KhrValidationError, type KhrCollisionFilter, type KhrCombineMode, type KhrImplicitShape, type KhrJointDriveSpec, type QuatTuple, type Vec3Tuple } from "./schema.js";

export const KHR_BUNDLE_USERDATA_KEY = "khrBundle";
export type KhrMeshColliderGeometry = Extract<KhrCadColliderShape, { vertices: Float32Array }> & { meshNodeName: string };

export function meshColliderOptions(shape: KhrMeshColliderGeometry) {
    return {
        convexHull: shape.type === "convexHull" || shape.type === "convexMesh",
        meshMode: shape.type === "convexMesh" || shape.type === "convexDecomposition" ? shape.type : undefined,
        borderRadius: "borderRadius" in shape ? shape.borderRadius : undefined,
    };
}

export type KhrColliderGeometry = KhrImplicitShape | KhrMeshColliderGeometry;
export type KhrColliderShape = KhrColliderGeometry;

export interface KhrColliderSpec {
    density?: number;
    shape: KhrColliderGeometry;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    friction?: number;
    staticFriction?: number;
    dynamicFriction?: number;
    restitution?: number;
    frictionCombine?: KhrCombineMode;
    restitutionCombine?: KhrCombineMode;
    collisionFilter?: number;
    collisionGroups?: number;
}

export interface KhrTriggerSpec {
    collisionFilter?: number;
    collisionGroups?: number;
    nodeName: string;
    ownerBodyNodeName: string | null;
    shape: KhrColliderGeometry;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    object: THREE.Object3D;
}

export interface KhrJointSpec {
    definition?: Record<string, unknown>;
    frame1?: [number, number, number, number];
    frame2?: [number, number, number, number];
    attachmentNodeNames?: [string, string];
    unsupported?: string;
    index: number;
    nodeName: string;
    connectedNodeName: string;
    kind: "revolute" | "prismatic" | "fixed" | "spherical" | "generic";
    axes?: ("unlimited" | "locked" | [number, number])[];
    softAxes?: number[];
    axis: [number, number, number];
    limits: [number, number] | null;
    limitStiffness?: number;
    limitDamping?: number;
    enableCollision: boolean;
    drive?: KhrJointDriveSpec | null;
    drives: KhrJointDriveSpec[];
    anchor1: [number, number, number];
    anchor2: [number, number, number];
}

export interface KhrBodySpec {
    nodeName: string;
    isKinematic: boolean;
    hasExplicitMotion?: boolean;
    mass?: number;
    centerOfMass?: [number, number, number];
    inertiaDiagonal?: [number, number, number];
    inertiaOrientation?: [number, number, number, number];
    linearVelocity?: [number, number, number];
    angularVelocity?: [number, number, number];
    gravityFactor?: number;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    colliders: KhrColliderSpec[];
    joint: KhrJointSpec | null;
    object: THREE.Object3D;
}

export interface KhrAssetBundle {
    json?: RawGltfJson;
    collisionFilters?: KhrCollisionFilter[];
    joints?: KhrJointSpec[];
    diagnostics?: string[];
    scene: THREE.Group;
    bodies: KhrBodySpec[];
    triggers?: KhrTriggerSpec[];
}

export type KhrLoadedBundle = KhrAssetBundle;

export function exportJointKind(
    kind: KhrJointSpec["kind"],
    nodeName: string,
): "revolute" | "prismatic" | "fixed" | "spherical" {
    if (kind === "generic") {
        throw new KhrValidationError(`exportKhrGlb: generic joint on "${nodeName}" is not a KHR joint kind`);
    }
    return kind;
}

export function nearEqualScale(a: number, b: number): boolean {
    return Math.abs(a - b) <= SCALE_UNIFORM_TOL * Math.max(a, b);
}

const _one = new THREE.Vector3(1, 1, 1);

function isUnitScalar(v: unknown): boolean {
    return typeof v === "number" && Number.isFinite(v) && Math.abs(v - 1) <= 1e-4;
}

export function assertUnitScale(scale: unknown, owner: string): void {
    if (scale === undefined) return;
    let ok = false;
    if (typeof scale === "number") ok = isUnitScalar(scale);
    else if (Array.isArray(scale)) ok = scale.length === 3 && scale.every(isUnitScalar);
    else if (typeof scale === "object" && scale && "x" in scale && "y" in scale && "z" in scale) {
        const v = scale as { x: unknown; y: unknown; z: unknown };
        ok = isUnitScalar(v.x) && isUnitScalar(v.y) && isUnitScalar(v.z);
    }
    if (!ok) {
        throw new KhrValidationError(
            `${owner}: scale must be 1 (got ${typeof scale === "number" && !Number.isFinite(scale) ? String(scale) : JSON.stringify(scale)}); bake scale into the .glb at import`,
        );
    }
}

export function computeRelativePose(
    ownerObj: THREE.Object3D,
    childObj: THREE.Object3D,
): { localPosition: Vec3Tuple; localQuaternion: QuatTuple } {
    const ownerPos = ownerObj.getWorldPosition(new THREE.Vector3());
    const ownerInvQuat = ownerObj.getWorldQuaternion(new THREE.Quaternion()).invert();
    const pos = childObj.getWorldPosition(new THREE.Vector3()).sub(ownerPos).applyQuaternion(ownerInvQuat);
    const quat = ownerInvQuat.multiply(childObj.getWorldQuaternion(new THREE.Quaternion()));
    return {
        localPosition: [pos.x, pos.y, pos.z],
        localQuaternion: [quat.x, quat.y, quat.z, quat.w],
    };
}

export function extractMeshColliderShape(
    targetObj: THREE.Object3D,
    meshNodeName: string,
    convexHull: boolean,
    meshOnly?: ReadonlySet<THREE.Object3D>,
    options: { meshMode?: "convexMesh" | "convexDecomposition"; borderRadius?: number } = {},
): KhrColliderShape {
    targetObj.updateWorldMatrix(true, true);
    const invOwner = targetObj.matrixWorld.clone().invert();
    const rel = new THREE.Matrix4();
    const v = new THREE.Vector3();
    const verts: number[] = [];
    const indices: number[] = [];
    targetObj.traverse((child) => {
        const mesh = child as THREE.Mesh;
        const hullPoints = convexHull && !options.meshMode && (child as THREE.Points).isPoints;
        if ((!mesh.isMesh && !hullPoints) || !mesh.geometry) return;
        if (meshOnly && !meshOnly.has(mesh)) return;
        const posAttr = mesh.geometry.getAttribute("position");
        if (!posAttr || posAttr.count === 0) return;
        rel.multiplyMatrices(invOwner, mesh.matrixWorld);
        const base = verts.length / 3;
        for (let i = 0; i < posAttr.count; i++) {
            if (hullPoints) v.fromBufferAttribute(posAttr, i);
            else mesh.getVertexPosition(i, v);
            v.applyMatrix4(rel);
            if (!Number.isFinite(Math.fround(v.x)) || !Number.isFinite(Math.fround(v.y)) || !Number.isFinite(Math.fround(v.z))) {
                throw new KhrValidationError(`Non-finite vertex in collider mesh "${meshNodeName}"`);
            }
            verts.push(v.x, v.y, v.z);
        }
        const idx = mesh.geometry.getIndex();
        if (convexHull && !options.meshMode) return;
        const count = idx?.count ?? posAttr.count;
        if (count % 3 !== 0) throw new KhrValidationError(`Incomplete triangle in collider mesh "${meshNodeName}"`);
        for (let i = 0; i < count; i++) {
            const index = idx ? idx.getX(i) : i;
            if (!Number.isInteger(index) || index < 0 || index >= posAttr.count) {
                throw new KhrValidationError(`Invalid index in collider mesh "${meshNodeName}"`);
            }
            indices.push(base + index);
        }
    });
    if (verts.length < 9) throw new KhrValidationError(`Collider node "${meshNodeName}" has fewer than 3 vertices`);
    const border = options.borderRadius ? { borderRadius: options.borderRadius } : {};
    if (convexHull && !options.meshMode) return { type: "convexHull", vertices: new Float32Array(verts), meshNodeName, ...border };
    if (indices.length < 3) throw new KhrValidationError(`Trimesh node "${meshNodeName}" has fewer than 3 indices`);
    return { type: options.meshMode ?? "trimesh", vertices: new Float32Array(verts), indices: new Uint32Array(indices), meshNodeName, ...border };
}

export function bodyPoseMatrix(body: KhrBodySpec, target = new THREE.Matrix4()): THREE.Matrix4 {
    return target.compose(
        new THREE.Vector3().fromArray(body.localPosition),
        new THREE.Quaternion().fromArray(body.localQuaternion),
        _one,
    );
}

export function roundHull(
    shape: Extract<KhrColliderShape, { type: "sphere" | "capsule" | "cylinder" }>,
    scale = new THREE.Vector3(1, 1, 1),
): Float32Array {
    const points: number[] = [];
    function ring(radius: number, y: number) {
        for (let i = 0; i < 32; i++) {
            const angle = (i * Math.PI) / 16;
            points.push(scale.x * radius * Math.cos(angle), scale.y * y, scale.z * radius * Math.sin(angle));
        }
    }
    function sphere(radius: number, center: number) {
        for (let i = -8; i <= 8; i++) {
            const a = (i * Math.PI) / 16;
            ring(radius * Math.cos(a), center + radius * Math.sin(a));
        }
    }
    if (shape.type === "sphere") sphere(shape.radius, 0);
    else {
        const end = shape.type === "cylinder" ? ring : sphere;
        end(shape.radiusTop, shape.height / 2);
        end(shape.radiusBottom, -shape.height / 2);
    }
    return new Float32Array(points);
}

export function scaleColliderShape(shape: KhrColliderShape, node: THREE.Object3D): KhrColliderShape {
    const scale = node.getWorldScale(new THREE.Vector3());
    const [x, y, z] = scale.toArray().map(Math.abs);
    if (![x, y, z].every((n) => Number.isFinite(n) && n > 0)) {
        throw new KhrValidationError(`Invalid collider scale on "${node.name}"`);
    }
    if (Math.max(Math.abs(x - 1), Math.abs(y - 1), Math.abs(z - 1)) < 1e-14 && scale.equals(new THREE.Vector3(x, y, z))) return shape;
    const circular = nearEqualScale(x, z);
    const uniform = circular && nearEqualScale(x, y);
    const radius = "borderRadius" in shape ? shape.borderRadius : undefined;
    if (radius && !uniform) throw new KhrValidationError(`Nonuniform scale cannot preserve a spherical border on "${node.name}"`);
    const border = radius ? { borderRadius: radius * x } : {};
    switch (shape.type) {
        case "box":
            return { type: "box", ...border, size: [x * shape.size[0], y * shape.size[1], z * shape.size[2]] };
        case "plane":
            return { ...shape, sizeX: x * shape.sizeX, sizeZ: z * shape.sizeZ };
        case "convexHull":
        case "convexMesh":
        case "convexDecomposition":
        case "trimesh": {
            const vertices = new Float32Array(shape.vertices);
            for (let i = 0; i < vertices.length; i += 3) {
                vertices[i]! *= scale.x;
                vertices[i + 1]! *= scale.y;
                vertices[i + 2]! *= scale.z;
            }
            if (!vertices.every(Number.isFinite)) {
                throw new KhrValidationError(`Scaled collider mesh "${node.name}" exceeds Float32 range`);
            }
            if ("indices" in shape && scale.x * scale.y * scale.z < 0) {
                const indices = shape.indices.slice();
                for (let i = 0; i < indices.length; i += 3) [indices[i+1], indices[i+2]] = [indices[i+2], indices[i+1]];
                return { ...shape, ...border, vertices, indices };
            }
            return { ...shape, ...border, vertices };
        }
    }
    if (shape.type === "sphere" && uniform) return { type: "sphere", radius: x * shape.radius };
    if (shape.type !== "sphere" && (shape.type === "cylinder" ? circular : uniform)) {
        return { ...shape, ...border, height: y * shape.height, radiusTop: x * shape.radiusTop, radiusBottom: x * shape.radiusBottom };
    }
    return { type: "convexHull", meshNodeName: node.name, vertices: roundHull(shape, scale) };
}

export interface KhrSocketPose {
    name: string;
    position: Vec3Tuple;
    quaternion: QuatTuple;
    parentPartName: string | null;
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
  const socketPoses: Record<string, KhrSocketPose> = Object.create(null);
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
