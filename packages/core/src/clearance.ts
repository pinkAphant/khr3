import * as THREE from "three";
import { bodyPoseMatrix } from "./inertia.js";
import type { KhrAssetBundle, KhrBodySpec, KhrColliderSpec, KhrJointSpec } from "./types.js";

export interface KhrClearanceBox {
    readonly center: [number, number, number];
    readonly size: [number, number, number];
    readonly rotation?: [number, number, number, number];
    readonly label?: string;
}

export interface KhrBakedClearance {
    /** Resting collider OBBs in bundle scene space. */
    readonly solid: KhrClearanceBox[];
    /** Additional OBBs swept out when bounded joints exercise across their `[min, max]` limits. */
    readonly clearance: KhrClearanceBox[];
}

export interface BakeKhrClearanceOptions {
    /** Maximum angular interval in radians when sampling revolute limits (default `Math.PI / 36` = `5 deg`). */
    readonly maxAngleStepRad?: number;
    /** Maximum linear interval in meters when sampling prismatic limits (default `0.5`). */
    readonly maxSlideStepMeters?: number;
}

function colliderLocalBounds(col: KhrColliderSpec): { localCenter: THREE.Vector3; size: [number, number, number] } {
    const s = col.shape;
    switch (s.type) {
        case "box":
            return { localCenter: new THREE.Vector3(0, 0, 0), size: [s.size[0], s.size[1], s.size[2]] };
        case "sphere": {
            const d = s.radius * 2;
            return { localCenter: new THREE.Vector3(0, 0, 0), size: [d, d, d] };
        }
        case "cylinder": {
            const r = Math.max(s.radiusTop, s.radiusBottom);
            return { localCenter: new THREE.Vector3(0, 0, 0), size: [2 * r, s.height, 2 * r] };
        }
        case "capsule": {
            const r = Math.max(s.radiusTop, s.radiusBottom);
            const yMin = -s.height * 0.5 - s.radiusBottom;
            const yMax = s.height * 0.5 + s.radiusTop;
            return {
                localCenter: new THREE.Vector3(0, (yMin + yMax) * 0.5, 0),
                size: [2 * r, yMax - yMin, 2 * r],
            };
        }
        case "plane":
            return { localCenter: new THREE.Vector3(0, 0, 0), size: [s.sizeX, 0.01, s.sizeZ] };
        case "convexHull":
        case "trimesh": {
            let minX = Infinity, minY = Infinity, minZ = Infinity;
            let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
            for (let i = 0; i < s.vertices.length; i += 3) {
                const vx = s.vertices[i]!, vy = s.vertices[i + 1]!, vz = s.vertices[i + 2]!;
                if (vx < minX) minX = vx;
                if (vy < minY) minY = vy;
                if (vz < minZ) minZ = vz;
                if (vx > maxX) maxX = vx;
                if (vy > maxY) maxY = vy;
                if (vz > maxZ) maxZ = vz;
            }
            if (!Number.isFinite(minX)) {
                return { localCenter: new THREE.Vector3(0, 0, 0), size: [0.01, 0.01, 0.01] };
            }
            return {
                localCenter: new THREE.Vector3((minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5),
                size: [Math.max(0.01, maxX - minX), Math.max(0.01, maxY - minY), Math.max(0.01, maxZ - minZ)],
            };
        }
    }
}

/**
 * Pure rigid SE(3) matrix of `body` in `bundle.scene` space (unit scale).
 * Collider shapes and relative offsets in `KhrBodySpec` already have node scale baked in by `loadKhrGlb`,
 * so using `body.object.matrixWorld` directly would double-scale colliders (`s^2`).
 */
function bodySceneRigidMatrix(invSceneRigid: THREE.Matrix4, body: KhrBodySpec): THREE.Matrix4 {
    return invSceneRigid.clone().multiply(bodyPoseMatrix(body));
}

function sceneInverseRigid(scene: THREE.Object3D): THREE.Matrix4 {
    scene.updateMatrixWorld(true);
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scl = new THREE.Vector3();
    scene.matrixWorld.decompose(pos, quat, scl);
    quat.normalize();
    return new THREE.Matrix4().compose(pos, quat, new THREE.Vector3(1, 1, 1)).invert();
}

function rigidToBox(
    worldMat: THREE.Matrix4,
    size: readonly [number, number, number],
    label: string,
): KhrClearanceBox {
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scl = new THREE.Vector3();
    worldMat.decompose(pos, quat, scl);
    quat.normalize();
    const isIdentityRot = Math.abs(quat.x) < 1e-7 && Math.abs(quat.y) < 1e-7 && Math.abs(quat.z) < 1e-7;
    return {
        center: [pos.x, pos.y, pos.z],
        size: [Math.abs(size[0]), Math.abs(size[1]), Math.abs(size[2])],
        ...(isIdentityRot ? {} : { rotation: [quat.x, quat.y, quat.z, quat.w] }),
        label,
    };
}

function colliderBoxPose(bodySceneMat: THREE.Matrix4, col: KhrColliderSpec): {
    mat: THREE.Matrix4;
    size: [number, number, number];
} {
    const { localCenter, size } = colliderLocalBounds(col);
    const colMat = new THREE.Matrix4().compose(
        new THREE.Vector3(...col.localPosition),
        new THREE.Quaternion(...col.localQuaternion).normalize(),
        new THREE.Vector3(1, 1, 1),
    );
    const centerMat = new THREE.Matrix4().makeTranslation(localCenter.x, localCenter.y, localCenter.z);
    return { mat: bodySceneMat.clone().multiply(colMat).multiply(centerMat), size };
}

function attachmentMatrix(
    anchor: readonly [number, number, number],
    frame?: readonly [number, number, number, number],
): THREE.Matrix4 {
    const q = frame ? new THREE.Quaternion(...frame).normalize() : new THREE.Quaternion(0, 0, 0, 1);
    return new THREE.Matrix4().compose(new THREE.Vector3(...anchor), q, new THREE.Vector3(1, 1, 1));
}

function jointLocalDelta(joint: KhrJointSpec, qVal: number): THREE.Matrix4 {
    if (joint.kind === "fixed") return new THREE.Matrix4();
    const ax = new THREE.Vector3(...joint.axis);
    const len = ax.length();
    if (!(len > 1e-12)) return new THREE.Matrix4();
    ax.divideScalar(len);
    if (joint.kind === "prismatic") {
        return new THREE.Matrix4().makeTranslation(ax.x * qVal, ax.y * qVal, ax.z * qVal);
    }
    return new THREE.Matrix4().makeRotationAxis(ax, qVal);
}

/**
 * Exact child rigid transform in parent rigid frame at joint coordinate `qVal`:
 * `F1 * D(qVal) * F2^-1` (honors authored `anchor1`/`frame1` and `anchor2`/`frame2`).
 */
function jointChildInParent(
    f1: THREE.Matrix4,
    invF2: THREE.Matrix4,
    joint: KhrJointSpec,
    qVal: number,
): THREE.Matrix4 {
    return f1.clone().multiply(jointLocalDelta(joint, qVal)).multiply(invF2);
}

/**
 * Analytically exact minimum enclosing OBB in `midBoxMat` orientation covering a box of `size`
 * swept continuously across `[-halfDelta, +halfDelta]` around `(pivotScene, axisScene)` (revolute)
 * or along `axisScene` (prismatic). Guarantees zero gaps between consecutive swept boxes.
 */
function sweptIntervalBox(
    midBoxMat: THREE.Matrix4,
    size: readonly [number, number, number],
    kind: "revolute" | "prismatic",
    pivotScene: THREE.Vector3,
    axisScene: THREE.Vector3,
    halfDelta: number,
    label: string,
): KhrClearanceBox {
    if (!(halfDelta > 1e-9)) {
        return rigidToBox(midBoxMat, size, label);
    }
    const hx = size[0] * 0.5;
    const hy = size[1] * 0.5;
    const hz = size[2] * 0.5;

    const midPos = new THREE.Vector3();
    const midQuat = new THREE.Quaternion();
    const midScl = new THREE.Vector3();
    midBoxMat.decompose(midPos, midQuat, midScl);
    midQuat.normalize();
    const invMidQuat = midQuat.clone().invert();

    const u = axisScene.clone().applyQuaternion(invMidQuat).normalize();

    if (kind === "prismatic") {
        const padX = halfDelta * Math.abs(u.x);
        const padY = halfDelta * Math.abs(u.y);
        const padZ = halfDelta * Math.abs(u.z);
        return rigidToBox(midBoxMat, [2 * (hx + padX), 2 * (hy + padY), 2 * (hz + padZ)], label);
    }

    // Revolute: express hinge pivot in midBox local coordinates.
    // For each corner c_i, decompose (c_i - p0) = axial * u + v (radial), so under R(t) around (p0, u):
    //   p(t) = (p0 + axial * u) + cos(t) * v + sin(t) * (u x v)
    // Along each local box axis m in {0, 1, 2}, f_m(t) = base_m + A_m cos(t) + B_m sin(t).
    // Exact extrema on [-halfDelta, +halfDelta] occur at endpoints or stationary angles atan2(±B_m, ±A_m).
    const p0 = pivotScene.clone().sub(midPos).applyQuaternion(invMidQuat);
    const cosD = Math.cos(halfDelta);
    const sinD = Math.sin(halfDelta);

    const minL: [number, number, number] = [Infinity, Infinity, Infinity];
    const maxL: [number, number, number] = [-Infinity, -Infinity, -Infinity];
    const signs = [-1, 1] as const;

    const rel = new THREE.Vector3();
    const vRad = new THREE.Vector3();
    const wTan = new THREE.Vector3();
    const base = new THREE.Vector3();

    for (const sx of signs) {
        for (const sy of signs) {
            for (const sz of signs) {
                rel.set(sx * hx - p0.x, sy * hy - p0.y, sz * hz - p0.z);
                const axial = rel.dot(u);
                base.set(p0.x + axial * u.x, p0.y + axial * u.y, p0.z + axial * u.z);
                vRad.set(rel.x - axial * u.x, rel.y - axial * u.y, rel.z - axial * u.z);
                wTan.crossVectors(u, vRad);

                const bases = [base.x, base.y, base.z] as const;
                const As = [vRad.x, vRad.y, vRad.z] as const;
                const Bs = [wTan.x, wTan.y, wTan.z] as const;

                for (let m = 0; m < 3; m++) {
                    const b0 = bases[m]!;
                    const A = As[m]!;
                    const B = Bs[m]!;
                    const vNeg = b0 + A * cosD - B * sinD;
                    const vPos = b0 + A * cosD + B * sinD;
                    const vZero = b0 + A;
                    let lo = Math.min(vNeg, vPos, vZero);
                    let hi = Math.max(vNeg, vPos, vZero);

                    const amp = Math.hypot(A, B);
                    if (amp > 1e-12) {
                        const tMax = Math.atan2(B, A);
                        if (tMax > -halfDelta && tMax < halfDelta) {
                            hi = Math.max(hi, b0 + amp);
                        }
                        const tMin = Math.atan2(-B, -A);
                        if (tMin > -halfDelta && tMin < halfDelta) {
                            lo = Math.min(lo, b0 - amp);
                        }
                    }

                    if (lo < minL[m]!) minL[m] = lo;
                    if (hi > maxL[m]!) maxL[m] = hi;
                }
            }
        }
    }

    const offsetLocal = new THREE.Vector3(
        (minL[0] + maxL[0]) * 0.5,
        (minL[1] + maxL[1]) * 0.5,
        (minL[2] + maxL[2]) * 0.5,
    );
    const shiftedCenter = midPos.clone().add(offsetLocal.applyQuaternion(midQuat));
    const shiftedMat = new THREE.Matrix4().compose(shiftedCenter, midQuat, new THREE.Vector3(1, 1, 1));
    return rigidToBox(
        shiftedMat,
        [maxL[0] - minL[0], maxL[1] - minL[1], maxL[2] - minL[2]],
        label,
    );
}

interface JointChainLink {
    readonly joint: KhrJointSpec;
    readonly parentRest: THREE.Matrix4;
    readonly f1: THREE.Matrix4;
    readonly invF2: THREE.Matrix4;
    readonly axisInParent: THREE.Vector3;
    readonly anchorInParent: THREE.Vector3;
    readonly active: boolean;
    readonly lo: number;
    readonly hi: number;
}

function isFiniteBoundedJoint(j: KhrJointSpec): boolean {
    return (
        (j.kind === "revolute" || j.kind === "prismatic") &&
        j.limits !== null &&
        Number.isFinite(j.limits[0]) &&
        Number.isFinite(j.limits[1]) &&
        j.limits[1] >= j.limits[0]
    );
}

/**
 * Bake `{ solid, clearance }` OBB envelopes in bundle scene space from a `KhrAssetBundle` once at load/export time.
 * Exercises every finite-bounded `revolute` and `prismatic` `KHR_physics_rigid_bodies` joint across `[min, max]`
 * using tree-oriented `body.joint` poses (`F1 * D(q) * F2^-1`) and analytically exact interval-swept OBB bounds,
 * producing plain float box specs ready for `@khr3/c12` `PlaceableVolumeSpec` with zero runtime joint math.
 */
export function bakeKhrClearance(
    bundle: KhrAssetBundle,
    options: BakeKhrClearanceOptions = {},
): KhrBakedClearance {
    const maxAngleStep = options.maxAngleStepRad ?? Math.PI / 36;
    const maxSlideStep = options.maxSlideStepMeters ?? 0.5;
    if (!(maxAngleStep > 0) || !Number.isFinite(maxAngleStep) || !(maxSlideStep > 0) || !Number.isFinite(maxSlideStep)) {
        throw new RangeError("bakeKhrClearance: step options must be positive finite numbers");
    }

    const invScene = sceneInverseRigid(bundle.scene);
    const bodyByName = new Map<string, KhrBodySpec>();
    const restMatrixByName = new Map<string, THREE.Matrix4>();
    for (const b of bundle.bodies) {
        bodyByName.set(b.nodeName, b);
        restMatrixByName.set(b.nodeName, bodySceneRigidMatrix(invScene, b));
    }

    // Prefer tree-oriented `body.joint` (properly reversed by `orientTree`), falling back to `bundle.joints`
    // only for bundles constructed synthetically without `orientTree`.
    const jointByChild = new Map<string, KhrJointSpec>();
    for (const b of bundle.bodies) {
        if (b.joint) {
            jointByChild.set(b.nodeName, b.joint);
        }
    }
    for (const j of bundle.joints ?? []) {
        if (!jointByChild.has(j.nodeName)) {
            jointByChild.set(j.nodeName, j);
        }
    }

    const solid: KhrClearanceBox[] = [];
    const clearance: KhrClearanceBox[] = [];

    for (const body of bundle.bodies) {
        const restMat = restMatrixByName.get(body.nodeName)!;
        for (const col of body.colliders) {
            const { mat, size } = colliderBoxPose(restMat, col);
            solid.push(rigidToBox(mat, size, body.nodeName));
        }

        // Collect ancestor joint chain (including `fixed` joints so rigidly-mounted children sweep with their parent)
        const chain: JointChainLink[] = [];
        const visited = new Set<string>([body.nodeName]);
        let curName: string | undefined = body.nodeName;
        let guard = 16;
        while (curName && guard-- > 0) {
            const j = jointByChild.get(curName);
            if (!j) break;
            if (visited.has(j.connectedNodeName)) break;
            const parentRest = restMatrixByName.get(j.connectedNodeName);
            if (!parentRest) break;
            const active = isFiniteBoundedJoint(j);
            if (!active && j.kind !== "fixed") break;

            const f1 = attachmentMatrix(j.anchor1, j.frame1);
            const invF2 = attachmentMatrix(j.anchor2, j.frame2).invert();
            const f1Quat = j.frame1 ? new THREE.Quaternion(...j.frame1).normalize() : new THREE.Quaternion(0, 0, 0, 1);
            const axisInParent = new THREE.Vector3(...j.axis).normalize().applyQuaternion(f1Quat);
            const anchorInParent = new THREE.Vector3(...j.anchor1);

            chain.unshift({
                joint: j,
                parentRest,
                f1,
                invF2,
                axisInParent,
                anchorInParent,
                active,
                lo: active ? j.limits![0] : 0,
                hi: active ? j.limits![1] : 0,
            });
            visited.add(j.connectedNodeName);
            curName = j.connectedNodeName;
        }

        const activeIndices = chain.map((l, idx) => (l.active ? idx : -1)).filter((idx) => idx >= 0);
        if (activeIndices.length === 0) continue;

        const lastActiveIdx = activeIndices[activeIndices.length - 1]!;
        const intervalsPerLink = chain.map((link, idx) => {
            if (!link.active) {
                return [{ mid: 0, halfDelta: 0 }];
            }
            const span = link.hi - link.lo;
            if (span <= 1e-8) {
                return [{ mid: link.lo, halfDelta: 0 }];
            }
            const isLeafActive = idx === lastActiveIdx;
            if (!isLeafActive) {
                const stepLim = link.joint.kind === "revolute"
                    ? Math.max(maxAngleStep * 2, Math.PI / 6)
                    : Math.max(maxSlideStep * 2, 0.5);
                const steps = Math.max(1, Math.min(8, Math.ceil(span / stepLim)));
                const vals = new Set<number>([link.lo, link.hi]);
                if (link.lo < 0 && link.hi > 0) vals.add(0);
                for (let k = 1; k < steps; k++) {
                    vals.add(link.lo + (span * k) / steps);
                }
                return Array.from(vals).sort((a, b) => a - b).map((v) => ({ mid: v, halfDelta: 0 }));
            }
            const stepLim = link.joint.kind === "revolute" ? maxAngleStep : maxSlideStep;
            const steps = Math.max(1, Math.min(64, Math.ceil(span / stepLim)));
            const out: { mid: number; halfDelta: number }[] = [];
            for (let k = 0; k < steps; k++) {
                const a = link.lo + (span * k) / steps;
                const b = link.lo + (span * (k + 1)) / steps;
                out.push({ mid: 0.5 * (a + b), halfDelta: 0.5 * (b - a) });
            }
            return out;
        });

        const walk = (
            idx: number,
            parentSceneMat: THREE.Matrix4,
            leafSweep: {
                kind: "revolute" | "prismatic";
                pivotScene: THREE.Vector3;
                axisScene: THREE.Vector3;
                halfDelta: number;
            } | null,
        ) => {
            const link = chain[idx]!;
            const intervals = intervalsPerLink[idx]!;
            const isLeafActive = idx === lastActiveIdx;

            let pivotScene: THREE.Vector3 | null = null;
            let axisScene: THREE.Vector3 | null = null;
            if (isLeafActive && link.active) {
                pivotScene = link.anchorInParent.clone().applyMatrix4(parentSceneMat);
                const parentQuat = new THREE.Quaternion();
                const tmpPos = new THREE.Vector3();
                const tmpScl = new THREE.Vector3();
                parentSceneMat.decompose(tmpPos, parentQuat, tmpScl);
                parentQuat.normalize();
                axisScene = link.axisInParent.clone().applyQuaternion(parentQuat).normalize();
            }

            for (const iv of intervals) {
                const relMat = jointChildInParent(link.f1, link.invF2, link.joint, iv.mid);
                const curSceneMat = parentSceneMat.clone().multiply(relMat);
                const nextSweep = isLeafActive && link.active && pivotScene && axisScene
                    ? {
                        kind: link.joint.kind as "revolute" | "prismatic",
                        pivotScene,
                        axisScene,
                        halfDelta: iv.halfDelta,
                    }
                    : leafSweep;

                if (idx + 1 < chain.length) {
                    walk(idx + 1, curSceneMat, nextSweep);
                } else {
                    for (const col of body.colliders) {
                        const { mat, size } = colliderBoxPose(curSceneMat, col);
                        if (nextSweep && nextSweep.halfDelta > 1e-9) {
                            clearance.push(
                                sweptIntervalBox(
                                    mat,
                                    size,
                                    nextSweep.kind,
                                    nextSweep.pivotScene,
                                    nextSweep.axisScene,
                                    nextSweep.halfDelta,
                                    `${body.nodeName}:sweep`,
                                ),
                            );
                        } else {
                            clearance.push(rigidToBox(mat, size, `${body.nodeName}:sweep`));
                        }
                    }
                }
            }
        };

        walk(0, chain[0]!.parentRest, null);
    }

    return { solid, clearance };
}
