import * as THREE from "three";
import type { KhrLocalFrame, KhrParsedAsset, KhrParsedBody, KhrParsedCollider, KhrParsedJoint } from "./schema.js";
import { extractColliderBuffers } from "./scene.js";

export interface KhrClearanceBox {
    readonly center: [number, number, number];
    readonly size: [number, number, number];
    readonly rotation?: [number, number, number, number];
    readonly label?: string;
}

export interface KhrBakedClearance {
    /** Resting collider OBBs in asset scene space. */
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

function colliderLocalBounds(
    item: KhrParsedCollider,
    asset: KhrParsedAsset,
): { localCenter: THREE.Vector3; size: [number, number, number] } | null {
    const geo = item.data.geometry;
    const [sx, sy, sz] = item.scale.toArray().map(Math.abs);
    const rScale = 0.5 * (sx + sz);

    if (geo.shape !== undefined) {
        const s = asset.shapes?.[geo.shape];
        if (!s) return null;
        switch (s.type) {
            case "box": {
                const [w, h, d] = s.box?.size ?? [1, 1, 1];
                return { localCenter: new THREE.Vector3(0, 0, 0), size: [w * sx, h * sy, d * sz] };
            }
            case "sphere": {
                const d = (s.sphere?.radius ?? 0.5) * 2 * rScale;
                return { localCenter: new THREE.Vector3(0, 0, 0), size: [d, d, d] };
            }
            case "cylinder": {
                const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = s.cylinder ?? {};
                const r = Math.max(radiusTop, radiusBottom) * rScale;
                return { localCenter: new THREE.Vector3(0, 0, 0), size: [2 * r, height * sy, 2 * r] };
            }
            case "capsule": {
                const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = s.capsule ?? {};
                const rb = radiusBottom * rScale;
                const rt = radiusTop * rScale;
                const r = Math.max(rb, rt);
                const halfH = height * sy * 0.5;
                const yMin = -halfH - rb;
                const yMax = halfH + rt;
                return {
                    localCenter: new THREE.Vector3(0, (yMin + yMax) * 0.5, 0),
                    size: [2 * r, yMax - yMin, 2 * r],
                };
            }
            case "plane": {
                const { sizeX = 0, sizeZ = 0 } = s.plane ?? {};
                if (!sizeX || !sizeZ) return null;
                return { localCenter: new THREE.Vector3(0, 0, 0), size: [sizeX * sx, 0.01, sizeZ * sz] };
            }
        }
    }

    const buf = extractColliderBuffers(item, asset);
    if (!buf || typeof buf === "string") return null;
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (let i = 0; i < buf.points.length; i += 3) {
        const vx = buf.points[i]!, vy = buf.points[i + 1]!, vz = buf.points[i + 2]!;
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

function sceneInverseRigid(scene: THREE.Object3D): THREE.Matrix4 {
    scene.updateMatrixWorld(true);
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scl = new THREE.Vector3();
    scene.matrixWorld.decompose(pos, quat, scl);
    quat.normalize();
    return new THREE.Matrix4().compose(pos, quat, new THREE.Vector3(1, 1, 1)).invert();
}

function bodySceneRigidMatrix(invSceneRigid: THREE.Matrix4, body: KhrParsedBody): THREE.Matrix4 {
    return invSceneRigid.clone().multiply(
        new THREE.Matrix4().compose(body.position, body.rotation.clone().normalize(), new THREE.Vector3(1, 1, 1)),
    );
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

function colliderBoxPose(
    bodySceneMat: THREE.Matrix4,
    item: KhrParsedCollider,
    asset: KhrParsedAsset,
): { mat: THREE.Matrix4; size: [number, number, number] } | null {
    const bounds = colliderLocalBounds(item, asset);
    if (!bounds) return null;
    const colMat = new THREE.Matrix4().compose(
        item.position,
        item.quaternion.clone().normalize(),
        new THREE.Vector3(1, 1, 1),
    );
    const centerMat = new THREE.Matrix4().makeTranslation(
        bounds.localCenter.x,
        bounds.localCenter.y,
        bounds.localCenter.z,
    );
    return { mat: bodySceneMat.clone().multiply(colMat).multiply(centerMat), size: bounds.size };
}

function frameMatrix(frame: KhrLocalFrame): THREE.Matrix4 {
    return new THREE.Matrix4().compose(
        frame.position,
        frame.quaternion.clone().normalize(),
        new THREE.Vector3(1, 1, 1),
    );
}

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
                        if (tMax > -halfDelta && tMax < halfDelta) hi = Math.max(hi, b0 + amp);
                        const tMin = Math.atan2(-B, -A);
                        if (tMin > -halfDelta && tMin < halfDelta) lo = Math.min(lo, b0 - amp);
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
    return rigidToBox(shiftedMat, [maxL[0] - minL[0], maxL[1] - minL[1], maxL[2] - minL[2]], label);
}

interface OrientedLink {
    readonly parent: KhrParsedBody;
    readonly child: KhrParsedBody;
    readonly kind: "fixed" | "revolute" | "prismatic" | "spherical";
    readonly f1: THREE.Matrix4;
    readonly invF2: THREE.Matrix4;
    readonly localAxis: THREE.Vector3;
    readonly axisInParent: THREE.Vector3;
    readonly anchorInParent: THREE.Vector3;
    readonly active: boolean;
    readonly lo: number;
    readonly hi: number;
}

function orientJointTree(asset: KhrParsedAsset): Map<KhrParsedBody, OrientedLink> {
    const adjacent = new Map<KhrParsedBody, KhrParsedJoint[]>();
    const incoming = new Set<KhrParsedBody>();
    for (const b of asset.bodies) adjacent.set(b, []);
    for (const j of asset.joints) {
        adjacent.get(j.first)?.push(j);
        adjacent.get(j.second)?.push(j);
        incoming.add(j.second);
    }
    const rank = (b: KhrParsedBody) =>
        !b.motion ? 0 : b.motion.isKinematic ? 1 : incoming.has(b) ? 3 : 2;
    const visited = new Set<KhrParsedBody>();
    const used = new Set<KhrParsedJoint>();
    const byChild = new Map<KhrParsedBody, OrientedLink>();

    for (const root of [...asset.bodies].sort((a, b) => rank(a) - rank(b))) {
        if (visited.has(root)) continue;
        visited.add(root);
        const queue = [root];
        for (const parent of queue) {
            for (const j of adjacent.get(parent) ?? []) {
                if (used.has(j)) continue;
                used.add(j);
                const reverse = parent === j.second;
                const child = reverse ? j.first : j.second;
                if (visited.has(child)) continue;
                visited.add(child);
                queue.push(child);

                const frameParent = reverse ? j.b : j.a;
                const frameChild = reverse ? j.a : j.b;
                const kind: OrientedLink["kind"] =
                    j.axis === undefined ? "fixed" : j.spherical ? "spherical" : j.axis < 3 ? "prismatic" : "revolute";
                const localAxis = new THREE.Vector3();
                if (j.axis !== undefined && !j.spherical) {
                    localAxis.setComponent(j.axis % 3, reverse ? -1 : 1);
                }
                const active =
                    (kind === "revolute" || kind === "prismatic") &&
                    j.bounds !== undefined &&
                    Number.isFinite(j.bounds[0]) &&
                    Number.isFinite(j.bounds[1]) &&
                    j.bounds[1] >= j.bounds[0];

                byChild.set(child, {
                    parent,
                    child,
                    kind,
                    f1: frameMatrix(frameParent),
                    invF2: frameMatrix(frameChild).invert(),
                    localAxis,
                    axisInParent: localAxis.clone().applyQuaternion(frameParent.quaternion.clone().normalize()),
                    anchorInParent: frameParent.position.clone(),
                    active,
                    lo: active ? j.bounds![0] : 0,
                    hi: active ? j.bounds![1] : 0,
                });
            }
        }
    }
    return byChild;
}

/**
 * Bake `{ solid, clearance }` OBB envelopes in asset scene space directly from a `KhrParsedAsset`.
 * Exercises every finite-bounded `revolute` and `prismatic` joint across `[min, max]` using exact
 * interval-swept OBB bounds, ready for `@khr3/c12` `PlaceableVolumeSpec`.
 */
export function bakeKhrClearance(
    asset: KhrParsedAsset,
    options: BakeKhrClearanceOptions = {},
): KhrBakedClearance {
    const maxAngleStep = options.maxAngleStepRad ?? Math.PI / 36;
    const maxSlideStep = options.maxSlideStepMeters ?? 0.5;
    if (!(maxAngleStep > 0) || !Number.isFinite(maxAngleStep) || !(maxSlideStep > 0) || !Number.isFinite(maxSlideStep)) {
        throw new RangeError("bakeKhrClearance: step options must be positive finite numbers");
    }

    const invScene = sceneInverseRigid(asset.scene);
    const restByBody = new Map<KhrParsedBody, THREE.Matrix4>();
    for (const b of asset.bodies) {
        restByBody.set(b, bodySceneRigidMatrix(invScene, b));
    }
    const linkByChild = orientJointTree(asset);

    const solid: KhrClearanceBox[] = [];
    const clearance: KhrClearanceBox[] = [];

    for (const body of asset.bodies) {
        const restMat = restByBody.get(body)!;
        const label = body.object.name || "body";
        const solidColliders = body.colliders.filter((c) => !c.sensor);
        for (const col of solidColliders) {
            const posed = colliderBoxPose(restMat, col, asset);
            if (posed) solid.push(rigidToBox(posed.mat, posed.size, col.name || label));
        }
        if (solidColliders.length === 0) continue;

        const chain: OrientedLink[] = [];
        const visited = new Set<KhrParsedBody>([body]);
        let cur: KhrParsedBody | undefined = body;
        let guard = 16;
        while (cur && guard-- > 0) {
            const link = linkByChild.get(cur);
            if (!link || visited.has(link.parent)) break;
            if (!link.active && link.kind !== "fixed") break;
            chain.unshift(link);
            visited.add(link.parent);
            cur = link.parent;
        }

        const activeIndices = chain.map((l, idx) => (l.active ? idx : -1)).filter((idx) => idx >= 0);
        if (activeIndices.length === 0) continue;
        const lastActiveIdx = activeIndices[activeIndices.length - 1]!;

        const intervalsPerLink = chain.map((link, idx) => {
            if (!link.active) return [{ mid: 0, halfDelta: 0 }];
            const span = link.hi - link.lo;
            if (span <= 1e-8) return [{ mid: link.lo, halfDelta: 0 }];
            const isLeafActive = idx === lastActiveIdx;
            const stepLim = link.kind === "revolute"
                ? (isLeafActive ? maxAngleStep : Math.max(maxAngleStep, Math.PI / 12))
                : (isLeafActive ? maxSlideStep : Math.max(maxSlideStep, 0.25));
            const maxSteps = isLeafActive ? 64 : 16;
            const steps = Math.max(1, Math.min(maxSteps, Math.ceil(span / stepLim)));
            const out: { mid: number; halfDelta: number }[] = [];
            for (let k = 0; k < steps; k++) {
                const a = link.lo + (span * k) / steps;
                const b = link.lo + (span * (k + 1)) / steps;
                out.push({ mid: 0.5 * (a + b), halfDelta: 0.5 * (b - a) });
            }
            return out;
        });

        type ActiveSweep = {
            kind: "revolute" | "prismatic";
            pivotScene: THREE.Vector3;
            axisScene: THREE.Vector3;
            halfDelta: number;
        };

        const walk = (
            idx: number,
            parentSceneMat: THREE.Matrix4,
            sweeps: readonly ActiveSweep[],
        ) => {
            const link = chain[idx]!;
            const intervals = intervalsPerLink[idx]!;

            let pivotScene: THREE.Vector3 | null = null;
            let axisScene: THREE.Vector3 | null = null;
            if (link.active) {
                pivotScene = link.anchorInParent.clone().applyMatrix4(parentSceneMat);
                const parentQuat = new THREE.Quaternion();
                const tmpPos = new THREE.Vector3();
                const tmpScl = new THREE.Vector3();
                parentSceneMat.decompose(tmpPos, parentQuat, tmpScl);
                parentQuat.normalize();
                axisScene = link.axisInParent.clone().applyQuaternion(parentQuat).normalize();
            }

            for (const iv of intervals) {
                const delta =
                    link.kind === "fixed"
                        ? new THREE.Matrix4()
                        : link.kind === "prismatic"
                            ? new THREE.Matrix4().makeTranslation(
                                link.localAxis.x * iv.mid,
                                link.localAxis.y * iv.mid,
                                link.localAxis.z * iv.mid,
                            )
                            : new THREE.Matrix4().makeRotationAxis(link.localAxis, iv.mid);
                const relMat = link.f1.clone().multiply(delta).multiply(link.invF2);
                const curSceneMat = parentSceneMat.clone().multiply(relMat);
                const nextSweeps =
                    link.active && pivotScene && axisScene && iv.halfDelta > 1e-9
                        ? [
                            ...sweeps,
                            {
                                kind: link.kind as "revolute" | "prismatic",
                                pivotScene,
                                axisScene,
                                halfDelta: iv.halfDelta,
                            },
                        ]
                        : sweeps;

                if (idx + 1 < chain.length) {
                    walk(idx + 1, curSceneMat, nextSweeps);
                } else {
                    for (const col of solidColliders) {
                        const posed = colliderBoxPose(curSceneMat, col, asset);
                        if (!posed) continue;
                        if (nextSweeps.length > 0) {
                            let curMat = posed.mat;
                            let curSize = posed.size;
                            let box: KhrClearanceBox | null = null;
                            for (let s = nextSweeps.length - 1; s >= 0; s--) {
                                const sw = nextSweeps[s]!;
                                box = sweptIntervalBox(
                                    curMat,
                                    curSize,
                                    sw.kind,
                                    sw.pivotScene,
                                    sw.axisScene,
                                    sw.halfDelta,
                                    `${label}:sweep`,
                                );
                                if (s > 0) {
                                    curMat = new THREE.Matrix4().compose(
                                        new THREE.Vector3(...box.center),
                                        box.rotation
                                            ? new THREE.Quaternion(...box.rotation)
                                            : new THREE.Quaternion(0, 0, 0, 1),
                                        new THREE.Vector3(1, 1, 1),
                                    );
                                    curSize = box.size;
                                }
                            }
                            clearance.push(box!);
                        } else {
                            clearance.push(rigidToBox(posed.mat, posed.size, `${label}:sweep`));
                        }
                    }
                }
            }
        };

        walk(0, restByBody.get(chain[0]!.parent)!, []);
    }

    return { solid, clearance };
}
