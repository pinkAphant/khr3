import type { KhrSchemaShape } from "./schema.js";
import * as THREE from "three";
import * as WebGLTextureUtils from "three/examples/jsm/utils/WebGLTextureUtils.js";
import { GLTFExporter, type GLTFExporterOptions } from "three/examples/jsm/exporters/GLTFExporter.js";
import { readUnitQuat, readFiniteVec3 } from "./inertia.js";
import { decodeMotion, ensureHeadlessFileReader, type MutableGltfJson, packJsonToGlb, patchGlbJsonChunk } from "./glb.js";
import {
    COMBINE_MODES,
    isFiniteNum,
    isNonNegNum,
    isObj,
    isPosNum,
    type KhrAttachmentFrame,
    type KhrExportNodeSpec,
    type KhrImplicitShape,
    type KhrJointDriveSpec,
    KhrValidationError,
    optFiniteNum,
} from "./types.js";

export { patchGlbJsonChunk };

function encodeShape(shape: KhrImplicitShape, nodeName: string): KhrSchemaShape {
    if (shape.type === "box") {
        if (!Array.isArray(shape.size) || shape.size.length !== 3 || !shape.size.every(isPosNum)) {
            throw new KhrValidationError(`exportKhrGlb: invalid box.size on "${nodeName}"`);
        }
        return { type: "box", box: { size: shape.size } };
    }
    if (shape.type === "sphere") {
        if (!isPosNum(shape.radius))
            throw new KhrValidationError(`exportKhrGlb: invalid sphere.radius on "${nodeName}"`);
        return { type: "sphere", sphere: { radius: shape.radius } };
    }
    if (shape.type === "plane") {
        if (!isNonNegNum(shape.sizeX) || !isNonNegNum(shape.sizeZ))
            throw new KhrValidationError(`exportKhrGlb: invalid plane size on "${nodeName}"`);
        if ((shape.sizeX === 0) !== (shape.sizeZ === 0))
            throw new KhrValidationError(`exportKhrGlb: half-infinite plane (${shape.sizeX}, ${shape.sizeZ}) on "${nodeName}" is invalid`);
        if (typeof shape.doubleSided !== "boolean")
            throw new KhrValidationError(`exportKhrGlb: non-boolean plane.doubleSided on "${nodeName}"`);
        return {
            type: "plane",
            plane: { sizeX: shape.sizeX, sizeZ: shape.sizeZ, doubleSided: shape.doubleSided },
        };
    }
    if (!isPosNum(shape.height) || !isNonNegNum(shape.radiusTop) || !isNonNegNum(shape.radiusBottom) || !(shape.radiusTop || shape.radiusBottom)) {
        throw new KhrValidationError(`exportKhrGlb: invalid ${shape.type} dimensions on "${nodeName}"`);
    }
    const round = { height: shape.height, radiusTop: shape.radiusTop, radiusBottom: shape.radiusBottom };
    return shape.type === "capsule" ? { type: "capsule", capsule: round } : { type: "cylinder", cylinder: round };
}

export function normalizeJointAxis(axis: unknown, kind: string, nodeName: string): { primary: 0 | 1 | 2; unit: [number, number, number] } {
    if (!Array.isArray(axis) || axis.length !== 3 || !axis.every(isFiniteNum)) {
        throw new KhrValidationError(`exportKhrGlb: ${kind} joint on "${nodeName}" requires a finite axis`);
    }
    const len = Math.hypot(axis[0], axis[1], axis[2]);
    if (len <= 1e-8)
        throw new KhrValidationError(`exportKhrGlb: ${kind} joint on "${nodeName}" requires non-zero axis`);
    const ux = axis[0] / len, uy = axis[1] / len, uz = axis[2] / len;
    const ax = Math.abs(ux), ay = Math.abs(uy), az = Math.abs(uz);
    const primary: 0 | 1 | 2 = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
    return { primary, unit: [ux, uy, uz] };
}

function encodeJointDrive(
    drive: KhrJointDriveSpec,
    defaultType: "linear" | "angular",
    defaultAxis: 0 | 1 | 2,
    nodeName: string,
): Record<string, unknown> {
    if (!isObj(drive))
        throw new KhrValidationError(`exportKhrGlb: joint drive on "${nodeName}" must be an object`);
    if (drive.mode !== "force" && drive.mode !== "acceleration") {
        throw new KhrValidationError(`exportKhrGlb: joint drive on "${nodeName}" requires drive.mode ("force" | "acceleration")`);
    }
    if (drive.type !== undefined && drive.type !== "linear" && drive.type !== "angular")
        throw new KhrValidationError(`exportKhrGlb: joint drive on "${nodeName}" has invalid drive.type`);
    if (drive.axis !== undefined && drive.axis !== 0 && drive.axis !== 1 && drive.axis !== 2)
        throw new KhrValidationError(`exportKhrGlb: joint drive on "${nodeName}" has invalid drive.axis`);

    const positionTarget = optFiniteNum(drive.positionTarget, `joint drive.positionTarget on "${nodeName}"`);
    const velocityTarget = optFiniteNum(drive.velocityTarget, `joint drive.velocityTarget on "${nodeName}"`);
    if (positionTarget === undefined && velocityTarget === undefined) {
        throw new KhrValidationError(`exportKhrGlb: joint drive on "${nodeName}" requires finite positionTarget or velocityTarget`);
    }
    const stiffness = optFiniteNum(drive.stiffness, `joint drive.stiffness on "${nodeName}"`, true);
    const damping = optFiniteNum(drive.damping, `joint drive.damping on "${nodeName}"`, true);
    const maxForce = optFiniteNum(drive.maxForce, `joint drive.maxForce on "${nodeName}"`, true);
    return {
        type: drive.type ?? defaultType,
        mode: drive.mode,
        axis: drive.axis ?? defaultAxis,
        ...(positionTarget === undefined ? {} : { positionTarget }),
        ...(velocityTarget === undefined ? {} : { velocityTarget }),
        ...(stiffness === undefined ? {} : { stiffness }),
        ...(damping === undefined ? {} : { damping }),
        ...(maxForce === undefined ? {} : { maxForce }),
    };
}

function encodeJoint(j: NonNullable<KhrExportNodeSpec["joint"]>, nodeName: string): Record<string, unknown> {
    if (j.kind !== "fixed" && j.kind !== "spherical" && j.kind !== "revolute" && j.kind !== "prismatic") {
        throw new KhrValidationError(`exportKhrGlb: invalid joint.kind "${String(j.kind)}" on "${nodeName}"`);
    }
    if (j.kind === "fixed" || j.kind === "spherical") {
        if (j.drive || (j.drives && j.drives.length > 0)) {
            throw new KhrValidationError(`exportKhrGlb: ${j.kind} joint on "${nodeName}" cannot define drives`);
        }
        if (j.limits || j.limitStiffness !== undefined || j.limitDamping !== undefined)
            throw new KhrValidationError(`exportKhrGlb: ${j.kind} joint on "${nodeName}" cannot define single-axis limits`);
        const translation = { linearAxes: [0, 1, 2], min: 0, max: 0 };
        return { limits: j.kind === "spherical" ? [translation] :
            [translation, { angularAxes: [0, 1, 2], min: 0, max: 0 }] };
    }
    const { primary: ax } = normalizeJointAxis(j.axis ?? [1, 0, 0], j.kind, nodeName);
    const lockedAxes = ([0, 1, 2] as const).filter((i) => i !== ax);
    if (j.limits && (!Number.isFinite(j.limits[0]) || !Number.isFinite(j.limits[1]) || j.limits[0] > j.limits[1])) {
        throw new KhrValidationError(`exportKhrGlb: joint on "${nodeName}" has invalid joint.limits`);
    }
    const stiffness = optFiniteNum(j.limitStiffness, `joint.limitStiffness on "${nodeName}"`, true);
    const damping = optFiniteNum(j.limitDamping, `joint.limitDamping on "${nodeName}"`, true);
    const freeKey = j.kind === "revolute" ? "angularAxes" : "linearAxes";
    const freeLimit = j.limits || stiffness !== undefined || damping !== undefined
        ? [{ [freeKey]: [ax], ...(j.limits ? { min: j.limits[0], max: j.limits[1] } : {}), ...(stiffness === undefined ? {} : { stiffness }), ...(damping === undefined ? {} : { damping }) }]
        : [];
    const out: Record<string, unknown> = {
        limits: j.kind === "revolute"
            ? [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, { angularAxes: lockedAxes, min: 0, max: 0 }, ...freeLimit]
            : [{ angularAxes: [0, 1, 2], min: 0, max: 0 }, { linearAxes: lockedAxes, min: 0, max: 0 }, ...freeLimit],
    };
    const drives = j.drives ?? (j.drive ? [j.drive] : []);
    const expectedType = j.kind === "revolute" ? "angular" : "linear";
    for (const drive of drives) {
        if (drive.type !== undefined && drive.type !== expectedType)
            throw new KhrValidationError(`exportKhrGlb: joint drive.type on "${nodeName}" must be "${expectedType}"`);
        if (drive.axis !== undefined && drive.axis !== ax)
            throw new KhrValidationError(`exportKhrGlb: joint drive.axis on "${nodeName}" must match joint axis ${ax}`);
    }
    if (drives.length > 0) {
        out.drives = drives.map((d) => encodeJointDrive(d, expectedType, ax, nodeName));
    }
    return out;
}

function encodeMotion(m: NonNullable<KhrExportNodeSpec["motion"]>, nodeName: string): Record<string, unknown> {
    decodeMotion(m, true, nodeName);
    return { ...m };
}

function encodePhysicsMaterial(col: NonNullable<KhrExportNodeSpec["collider"]>, nodeName: string): Record<string, unknown> | null {
    const friction = optFiniteNum(col.friction, `collider.friction on "${nodeName}"`, true);
    const staticFriction = optFiniteNum(col.staticFriction, `collider.staticFriction on "${nodeName}"`, true);
    const dynamicFriction = optFiniteNum(col.dynamicFriction, `collider.dynamicFriction on "${nodeName}"`, true);
    const restitution = optFiniteNum(col.restitution, `collider.restitution on "${nodeName}"`, true);
    for (const [k, v] of [["frictionCombine", col.frictionCombine], ["restitutionCombine", col.restitutionCombine]] as const) {
        if (v !== undefined && (typeof v !== "string" || !COMBINE_MODES.has(v))) {
            throw new KhrValidationError(`exportKhrGlb: invalid collider.${k} "${String(v)}" on "${nodeName}"`);
        }
    }
    if (friction === undefined && staticFriction === undefined && dynamicFriction === undefined && restitution === undefined && col.frictionCombine === undefined && col.restitutionCombine === undefined) {
        return null;
    }
    const encodedStatic = staticFriction ?? friction;
    const encodedDynamic = dynamicFriction ?? friction;
    return {
        ...(encodedStatic === undefined ? {} : { staticFriction: encodedStatic }),
        ...(encodedDynamic === undefined ? {} : { dynamicFriction: encodedDynamic }),
        ...(restitution === undefined ? {} : { restitution }),
        ...(col.frictionCombine === undefined ? {} : { frictionCombine: col.frictionCombine }),
        ...(col.restitutionCombine === undefined ? {} : { restitutionCombine: col.restitutionCombine }),
    };
}

function validateCanonicalSystems(arr: unknown, label: string, nodeName: string): string[] {
    if (!Array.isArray(arr) || arr.some((s) => typeof s !== "string" || s.length === 0)) {
        throw new KhrValidationError(`exportKhrGlb: collider.${label} on "${nodeName}" must be an array of non-empty strings`);
    }
    return [...new Set(arr)];
}

function encodeCollisionFilter(col: NonNullable<KhrExportNodeSpec["collider"]>, nodeName: string): Record<string, unknown> | null {
    if (col.collideWithSystems !== undefined && col.notCollideWithSystems !== undefined) {
        throw new KhrValidationError(`exportKhrGlb: collider on "${nodeName}" cannot specify both collideWithSystems and notCollideWithSystems`);
    }
    if (col.collisionSystems === undefined && col.collideWithSystems === undefined && col.notCollideWithSystems === undefined) {
        return null;
    }
    return {
        ...(col.collisionSystems === undefined ? {} : { collisionSystems: validateCanonicalSystems(col.collisionSystems, "collisionSystems", nodeName) }),
        ...(col.collideWithSystems === undefined ? {} : { collideWithSystems: validateCanonicalSystems(col.collideWithSystems, "collideWithSystems", nodeName) }),
        ...(col.notCollideWithSystems === undefined ? {} : { notCollideWithSystems: validateCanonicalSystems(col.notCollideWithSystems, "notCollideWithSystems", nodeName) }),
    };
}

function internJson(table: Record<string, unknown>[], map: Map<string, number>, item: Record<string, unknown>): number {
    const key = JSON.stringify(item);
    let idx = map.get(key);
    if (idx === undefined) {
        idx = table.length;
        table.push(item);
        map.set(key, idx);
    }
    return idx;
}

async function serializeExportRootToRawGlb(
    exportRoot: THREE.Object3D,
    options: Omit<GLTFExporterOptions, "binary"> = {},
): Promise<ArrayBuffer> {
    ensureHeadlessFileReader();
    exportRoot.updateMatrixWorld(true);
    const exporter = new GLTFExporter();
    if (typeof document !== "undefined") exporter.setTextureUtils(WebGLTextureUtils);
    const res = await exporter.parseAsync(exportRoot, { ...options, binary: true });
    return res instanceof ArrayBuffer ? res : packJsonToGlb(res);
}

export async function exportSceneToRawGlb(
    root: THREE.Object3D,
    options: Omit<GLTFExporterOptions, "binary"> = {},
): Promise<ArrayBuffer> {
    return serializeExportRootToRawGlb(root, options);
}

const TEMP_NODE_ID_KEY = "__khrNodeId";

export function isObject3D(v: unknown): v is THREE.Object3D {
    return isObj(v) && (v as { isObject3D?: boolean }).isObject3D === true;
}

function collectVisibleSceneObjects(root: THREE.Object3D): Map<string, THREE.Object3D[]> {
    const byName = new Map<string, THREE.Object3D[]>();
    const visit = (obj: THREE.Object3D): void => {
        if (!obj.visible)
            return;
        if (obj.name) {
            const list = byName.get(obj.name);
            if (list)
                list.push(obj);
            else
                byName.set(obj.name, [obj]);
        }
        for (const child of obj.children)
            visit(child);
    };
    if (root instanceof THREE.Scene) {
        for (const child of root.children)
            visit(child);
    }
    else {
        visit(root);
    }
    return byName;
}

// The draft measures the connected frame in the joint node's coordinates.
// Put the joint on the parent so positive targets move the child along +axis.
function attachmentFrames(
    child: THREE.Object3D,
    parent: THREE.Object3D,
    label: string,
    joint: NonNullable<KhrExportNodeSpec["joint"]>,
): Array<{ translation: number[]; rotation: number[] }> {
    const pose = (frame?: KhrAttachmentFrame) => ({
        p: new THREE.Vector3(...readFiniteVec3(frame?.translation ?? [0, 0, 0], "frame.translation")),
        q: new THREE.Quaternion(...readUnitQuat(frame?.rotation ?? [0, 0, 0, 1], "frame.rotation")),
    });
    const b = pose(joint.frame);
    const a = joint.connectedFrame ? pose(joint.connectedFrame) : {
        p: parent.worldToLocal(child.localToWorld(b.p.clone())),
        q: parent.getWorldQuaternion(new THREE.Quaternion()).invert()
            .multiply(child.getWorldQuaternion(new THREE.Quaternion())).multiply(b.q),
    };
    if (joint.kind === "revolute" || joint.kind === "prismatic") {
        const { primary, unit } = normalizeJointAxis(joint.axis ?? [1, 0, 0], joint.kind, label);
        const basis = new THREE.Vector3().setComponent(primary, 1);
        const turn = new THREE.Quaternion().setFromUnitVectors(basis, new THREE.Vector3(...unit));
        a.q.multiply(turn);
        b.q.multiply(turn);
    }
    return [a, b].map(({ p, q }) => ({ translation: p.toArray(), rotation: q.normalize().toArray() }));
}

export interface KhrSpecPatchContext {
    gltf: MutableGltfJson;
    specs: readonly KhrExportNodeSpec[];
    sceneExtras?: Record<string, unknown>;
    objectToNodeIdx: ReadonlyMap<THREE.Object3D, number>;
    visibleByName: ReadonlyMap<string, readonly THREE.Object3D[]>;
    nodeIdxToObject?: ReadonlyMap<number, THREE.Object3D>;
    onNodeExtras?: (nodeIdx: number, extras: Record<string, unknown>) => void;
    onNodeExtensions?: (nodeIdx: number, extensions: Record<string, unknown>) => void;
    onJointAttachmentNodes?: (
        connIdx: number,
        firstIdx: number,
        firstPose: { translation: number[]; rotation: number[] },
        targetIdx: number,
        connectedIdx: number,
        connectedPose: { translation: number[]; rotation: number[] },
    ) => void;
}

export function applyKhrSpecsToGltf(ctx: KhrSpecPatchContext): void {
    const { gltf, specs, sceneExtras, objectToNodeIdx, visibleByName, nodeIdxToObject } = ctx;
    const nodes = (gltf.nodes ??= []);
    const nameToIndices = new Map<string, number[]>();
    nodes.forEach((n, idx) => {
        if (!n.name)
            return;
        const list = nameToIndices.get(n.name);
        if (list)
            list.push(idx);
        else
            nameToIndices.set(n.name, [idx]);
    });

    const resolveTarget = (
        obj: unknown,
        name: string | undefined,
        role: string,
    ): { idx: number; object: THREE.Object3D; label: string } => {
        if (obj !== undefined) {
            if (!isObject3D(obj))
                throw new KhrValidationError(`exportKhrGlb: ${role} must be a THREE.Object3D`);
            const label = name || obj.name || "<unnamed>";
            const idx = objectToNodeIdx.get(obj);
            if (idx === undefined)
                throw new KhrValidationError(`exportKhrGlb: missing scene node "${label}"`);
            return { idx, object: obj, label };
        }
        if (name === undefined) {
            throw new KhrValidationError(`exportKhrGlb: ${role} requires node or nodeName`);
        }
        const list = nameToIndices.get(name);
        if (!list || list.length === 0)
            throw new KhrValidationError(`exportKhrGlb: missing scene node "${name}"`);
        if (list.length > 1)
            throw new KhrValidationError(`exportKhrGlb: ambiguous duplicate scene node "${name}" (${list.length} matches)`);
        const idx = list[0]!;
        const foundObj = nodeIdxToObject?.get(idx) ?? visibleByName.get(name)?.[0];
        if (!foundObj)
            throw new KhrValidationError(`exportKhrGlb: missing scene node "${name}"`);
        return { idx, object: foundObj, label: name };
    };

    const shapes: Record<string, unknown>[] = [];
    const shapeMap = new Map<string, number>();
    const materials: Record<string, unknown>[] = [];
    const matMap = new Map<string, number>();
    const filters: Record<string, unknown>[] = [];
    const filterMap = new Map<string, number>();
    const joints: Record<string, unknown>[] = [];
    const jointMap = new Map<string, number>();
    const seenSpecNodeIndices = new Set<number>();
    const used = new Set(gltf.extensionsUsed ?? []);
    let hasPhysics = false;

    for (const spec of specs) {
        if (!isObj(spec))
            throw new KhrValidationError("exportKhrGlb: spec must be an object");
        const target = resolveTarget(spec.node, spec.nodeName, "spec");
        if (seenSpecNodeIndices.has(target.idx)) {
            throw new KhrValidationError(`exportKhrGlb: duplicate spec for node "${target.label}"`);
        }
        seenSpecNodeIndices.add(target.idx);
        const node = nodes[target.idx]!;
        if (spec.extras) {
            node.extras = { ...node.extras, ...spec.extras };
            ctx.onNodeExtras?.(target.idx, spec.extras);
        }
        if (spec.extensions !== undefined) {
            if (!isObj(spec.extensions))
                throw new KhrValidationError(`exportKhrGlb: extensions on "${target.label}" must be an object`);
            if (
                Object.hasOwn(spec.extensions, "KHR_physics_rigid_bodies") &&
                spec.extensions.KHR_physics_rigid_bodies !== undefined &&
                (spec.motion !== undefined || spec.collider !== undefined || spec.trigger !== undefined || spec.joint !== undefined)
            ) {
                throw new KhrValidationError(`exportKhrGlb: node "${target.label}" cannot specify both extensions.KHR_physics_rigid_bodies and motion/collider/trigger/joint`);
            }
            node.extensions = { ...node.extensions, ...spec.extensions };
            for (const extName of Object.keys(spec.extensions))
                used.add(extName);
            ctx.onNodeExtensions?.(target.idx, spec.extensions);
        }

        const khr: Record<string, unknown> = {};
        if (spec.motion) {
            hasPhysics = true;
            khr.motion = encodeMotion(spec.motion, spec.nodeName ?? target.label);
        }
        if (spec.collider) {
            hasPhysics = true;
            const col: Record<string, unknown> = {};
            const hasMeshRef = spec.collider.meshNode !== undefined || spec.collider.meshNodeName !== undefined;
            if (spec.collider.shape !== undefined && (hasMeshRef || spec.collider.convexHull !== undefined)) {
                throw new KhrValidationError(`exportKhrGlb: collider on "${target.label}" cannot specify both implicit shape and meshNodeName/convexHull`);
            }
            if (spec.collider.shape) {
                col.geometry = { shape: internJson(shapes, shapeMap, encodeShape(spec.collider.shape, target.label)) };
            }
            else if (spec.collider.meshNode !== undefined || spec.collider.meshNodeName) {
                if (typeof spec.collider.convexHull !== "boolean") {
                    throw new KhrValidationError(`exportKhrGlb: mesh collider on "${target.label}" requires explicit boolean convexHull`);
                }
                const meshTarget = resolveTarget(
                    spec.collider.meshNode,
                    spec.collider.meshNodeName,
                    `collider.meshNode on "${target.label}"`,
                );
                col.geometry = {
                    node: meshTarget.idx,
                    convexHull: spec.collider.convexHull,
                };
            }
            else {
                throw new KhrValidationError(`exportKhrGlb: collider on "${target.label}" requires shape or meshNodeName`);
            }
            const mat = encodePhysicsMaterial(spec.collider, target.label);
            if (mat)
                col.physicsMaterial = internJson(materials, matMap, mat);
            const filter = encodeCollisionFilter(spec.collider, target.label);
            if (filter)
                col.collisionFilter = internJson(filters, filterMap, filter);
            khr.collider = col;
        }
        if (spec.trigger) {
            hasPhysics = true;
            const t = spec.trigger;
            const hasTriggerMesh = t.meshNode !== undefined || t.meshNodeName !== undefined;
            if (Number(t.shape !== undefined) + Number(hasTriggerMesh) !== 1) {
                throw new KhrValidationError(`exportKhrGlb: trigger on "${target.label}" requires exactly one of shape or meshNodeName`);
            }
            if (t.shape !== undefined) {
                if (t.convexHull !== undefined)
                    throw new KhrValidationError(`exportKhrGlb: trigger on "${target.label}" sets convexHull without meshNodeName`);
                khr.trigger = { geometry: { shape: internJson(shapes, shapeMap, encodeShape(t.shape, target.label)) } };
            }
            else {
                if (typeof t.convexHull !== "boolean")
                    throw new KhrValidationError(`exportKhrGlb: mesh trigger on "${target.label}" requires explicit boolean convexHull`);
                const trigMesh = resolveTarget(t.meshNode, t.meshNodeName, `trigger.meshNode on "${target.label}"`);
                khr.trigger = { geometry: { node: trigMesh.idx, convexHull: t.convexHull } };
            }
            const filter = encodeCollisionFilter(t, target.label);
            if (filter)
                (khr.trigger as Record<string, unknown>).collisionFilter = internJson(filters, filterMap, filter);
        }
        if (spec.joint) {
            hasPhysics = true;
            const connTarget = resolveTarget(
                spec.joint.connectedNode,
                spec.joint.connectedNodeName,
                `joint.connectedNode on "${target.label}"`,
            );
            if (connTarget.idx === target.idx) {
                throw new KhrValidationError(`exportKhrGlb: joint on "${target.label}" cannot connect to itself`);
            }
            const jIdx = internJson(joints, jointMap, encodeJoint(spec.joint, target.label));
            const [a, b] = attachmentFrames(target.object, connTarget.object, target.label, spec.joint);
            const connectedNode = nodes.push(b) - 1;
            const joint = { joint: jIdx, connectedNode, enableCollision: spec.joint.enableCollision ?? false };
            const first = nodes.push({ ...a, extensions: { KHR_physics_rigid_bodies: { joint } } }) - 1;
            (nodes[connTarget.idx]!.children ??= []).push(first);
            (node.children ??= []).push(connectedNode);
            ctx.onJointAttachmentNodes?.(connTarget.idx, first, a, target.idx, connectedNode, b);
        }
        if (Object.keys(khr).length > 0) {
            node.extensions = {
                ...node.extensions,
                KHR_physics_rigid_bodies: khr,
            };
        }
    }

    const scene = gltf.scenes?.[gltf.scene ?? 0] ?? gltf;
    if (sceneExtras || scene.extras)
        scene.extras = { ...scene.extras, ...sceneExtras };
    gltf.extensions ??= {};
    if (shapes.length > 0) {
        used.add("KHR_implicit_shapes");
        gltf.extensions.KHR_implicit_shapes = { shapes };
    }
    if (hasPhysics) {
        used.add("KHR_physics_rigid_bodies");
        gltf.extensions.KHR_physics_rigid_bodies = {
            ...(materials.length > 0 ? { physicsMaterials: materials } : {}),
            ...(filters.length > 0 ? { collisionFilters: filters } : {}),
            ...(joints.length > 0 ? { physicsJoints: joints } : {}),
        };
    }
    if (used.size > 0)
        gltf.extensionsUsed = [...used];
}

export async function exportKhrGlb(
    root: THREE.Object3D,
    specs: readonly KhrExportNodeSpec[],
    sceneExtras?: Record<string, unknown>,
): Promise<ArrayBuffer> {
    const taggedObjToId = new Map<THREE.Object3D, number>();
    const savedUserData = new Map<THREE.Object3D, Record<string, unknown>>();
    let nextNodeId = 1;
    const tagObject = (obj: unknown, role: string): void => {
        if (obj === undefined)
            return;
        if (!isObject3D(obj))
            throw new KhrValidationError(`exportKhrGlb: ${role} must be a THREE.Object3D`);
        if (obj === root && root instanceof THREE.Scene)
            return;
        if (taggedObjToId.has(obj))
            return;
        const id = nextNodeId++;
        taggedObjToId.set(obj, id);
        savedUserData.set(obj, obj.userData);
        obj.userData = { ...obj.userData, [TEMP_NODE_ID_KEY]: id };
    };

    let rawBuf: ArrayBuffer;
    try {
        for (const spec of specs) {
            if (!isObj(spec))
                throw new KhrValidationError("exportKhrGlb: spec must be an object");
            tagObject(spec.node, "spec.node");
            tagObject(spec.collider?.meshNode, "collider.meshNode");
            tagObject(spec.trigger?.meshNode, "trigger.meshNode");
            tagObject(spec.joint?.connectedNode, "joint.connectedNode");
        }
        rawBuf = await serializeExportRootToRawGlb(root, { animations: root.animations ?? [] });
    }
    finally {
        for (const [obj, prevUserData] of savedUserData) {
            obj.userData = prevUserData;
        }
    }

    const visibleByName = collectVisibleSceneObjects(root);

    return patchGlbJsonChunk(rawBuf, (gltf) => {
        const nodes = gltf.nodes ?? [];
        const idToNodeIdx = new Map<number, number>();
        nodes.forEach((n, idx) => {
            if (isObj(n.extras) && typeof n.extras[TEMP_NODE_ID_KEY] === "number") {
                idToNodeIdx.set(n.extras[TEMP_NODE_ID_KEY], idx);
                delete n.extras[TEMP_NODE_ID_KEY];
                if (Object.keys(n.extras).length === 0)
                    delete n.extras;
            }
        });
        for (const sc of gltf.scenes ?? []) {
            if (isObj(sc.extras) && TEMP_NODE_ID_KEY in sc.extras) {
                delete sc.extras[TEMP_NODE_ID_KEY];
                if (Object.keys(sc.extras).length === 0)
                    delete sc.extras;
            }
        }
        const objectToNodeIdx = new Map<THREE.Object3D, number>();
        for (const [obj, id] of taggedObjToId) {
            const idx = idToNodeIdx.get(id);
            if (idx !== undefined)
                objectToNodeIdx.set(obj, idx);
        }

        applyKhrSpecsToGltf({
            gltf,
            specs,
            sceneExtras,
            objectToNodeIdx,
            visibleByName,
        });
    });
}
