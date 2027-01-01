import * as THREE from "three";
import { MeshBVH } from "three-mesh-bvh";

export interface WeldedGraph {
    readonly vCount: number;
    readonly cCount: number;
    readonly canonOf: Int32Array;
    readonly members: readonly (readonly number[])[];
    readonly adj: readonly Int32Array[];
}

export interface BvhSliceTarget {
    readonly geo: THREE.BufferGeometry;
    readonly bvh: MeshBVH;
}

export interface BindPoseBodyTarget {
    readonly bbox: THREE.Box3;
    readonly size: THREE.Vector3;
    readonly positions: readonly number[];
    readonly chest: { readonly width: number; readonly depth: number; readonly cz: number };
    readonly waist: { readonly width: number; readonly depth: number; readonly cz: number };
    readonly hips: { readonly width: number; readonly depth: number; readonly cz: number };
    readonly shoulderPivot: { readonly x: number; readonly y: number; readonly z: number; readonly armAngleRad: number };
    readonly boneCount: number;
    readonly armBoneSet: ReadonlySet<number>;
    readonly protectedMaskBones: ReadonlySet<number>;
    readonly fingerToHandMap: Int32Array;
    readonly full: BvhSliceTarget;
    readonly noArms: BvhSliceTarget;
    readonly noHands: BvhSliceTarget;
}

const _originalBodyIndex = new WeakMap<THREE.Object3D | THREE.BufferGeometry, THREE.BufferAttribute>();

export function getOriginalBodyIndex(
    target: THREE.Object3D | THREE.BufferGeometry,
): THREE.BufferAttribute | undefined {
    return _originalBodyIndex.get(target);
}

export function setOriginalBodyIndex(
    target: THREE.Object3D | THREE.BufferGeometry,
    index: THREE.BufferAttribute,
): void {
    _originalBodyIndex.set(target, index);
}

const _v = new THREE.Vector3();
const _p = new THREE.Vector3();
const _hitPt = new THREE.Vector3();
const _triA = new THREE.Vector3();
const _triB = new THREE.Vector3();
const _triC = new THREE.Vector3();
const _e1 = new THREE.Vector3();
const _e2 = new THREE.Vector3();
const _bodyNrm = new THREE.Vector3();
const _diff = new THREE.Vector3();
const _bary = new THREE.Vector3();

/**
 * Welds vertices within `bucketM` (`0.0004 m` = `0.4 mm` in `[1, 1, 1]` SI meters) so double-walled
 * and UV-seamed garments diffuse anti-penetration displacement without splitting seams or hems.
 */
export function buildWeldedGraph(
    posArr: ArrayLike<number>,
    indices: ArrayLike<number> | null,
    bucketM = 0.0004,
): WeldedGraph {
    const vCount = Math.floor(posArr.length / 3);
    const inv = 1 / Math.max(1e-6, bucketM);
    const keyToCanon = new Map<string, number>();
    const canonOf = new Int32Array(vCount);
    const members: number[][] = [];

    for (let i = 0; i < vCount; i++) {
        const kx = Math.round(posArr[i * 3]! * inv);
        const ky = Math.round(posArr[i * 3 + 1]! * inv);
        const kz = Math.round(posArr[i * 3 + 2]! * inv);
        const key = `${kx},${ky},${kz}`;
        let c = keyToCanon.get(key);
        if (c === undefined) {
            c = members.length;
            keyToCanon.set(key, c);
            members.push([i]);
        } else {
            members[c]!.push(i);
        }
        canonOf[i] = c;
    }

    const adjSet = Array.from({ length: members.length }, () => new Set<number>());
    const link = (a: number, b: number): void => {
        const ca = canonOf[a]!;
        const cb = canonOf[b]!;
        if (ca !== cb) {
            adjSet[ca]!.add(cb);
            adjSet[cb]!.add(ca);
        }
    };

    if (indices) {
        for (let i = 0; i + 2 < indices.length; i += 3) {
            link(indices[i]!, indices[i + 1]!);
            link(indices[i + 1]!, indices[i + 2]!);
            link(indices[i + 2]!, indices[i]!);
        }
    } else {
        for (let i = 0; i + 2 < vCount; i += 3) {
            link(i, i + 1);
            link(i + 1, i + 2);
            link(i + 2, i);
        }
    }

    return {
        vCount,
        cCount: members.length,
        canonOf,
        members,
        adj: adjSet.map((s) => Int32Array.from(s)),
    };
}

export function discoverAvatarSkinRig(root: THREE.Object3D): {
    readonly primarySkeleton: THREE.Skeleton;
    readonly bodyMeshes: readonly THREE.SkinnedMesh[];
} | null {
    const bodyMeshes: THREE.SkinnedMesh[] = [];
    let primarySkeleton: THREE.Skeleton | null = null;
    root.traverse((obj) => {
        const sm = obj as THREE.SkinnedMesh;
        if (sm.isSkinnedMesh && sm.geometry && !sm.userData?.isWardrobeGarment) {
            bodyMeshes.push(sm);
            if (!primarySkeleton && sm.skeleton) {
                primarySkeleton = sm.skeleton;
            }
        }
    });
    if (!primarySkeleton || bodyMeshes.length === 0) return null;
    return { primarySkeleton, bodyMeshes };
}

/**
 * Extracts 3-slice bind-pose `MeshBVH` targets (`full`, `noArms` = exclude-all-arms, `noHands` = exclude-hands-and-lower-arms),
 * torso slice dimensions, bind-arm elevation angle, protected mask bones, and `fingerToHandMap`.
 */
export function extractBindPoseBodyTarget(
    primarySkeleton: THREE.Skeleton,
    bodyMeshes: readonly THREE.SkinnedMesh[],
): BindPoseBodyTarget | null {
    if (!primarySkeleton || bodyMeshes.length === 0) return null;

    const boneToIdx = new Map<THREE.Bone | string, number>();
    primarySkeleton.bones.forEach((b, idx) => {
        boneToIdx.set(b, idx);
        if (b.name) boneToIdx.set(b.name, idx);
    });

    const armBoneSet = new Set<number>();
    const handOnlyBoneSet = new Set<number>();
    const protectedMaskBones = new Set<number>();
    let leftHandIdx = -1;
    let rightHandIdx = -1;

    primarySkeleton.bones.forEach((b, idx) => {
        const nm = b.name || "";
        if (/left.*hand$/i.test(nm) || /^hand_l$/i.test(nm)) leftHandIdx = idx;
        if (/right.*hand$/i.test(nm) || /^hand_r$/i.test(nm)) rightHandIdx = idx;
        if (/upperarm|lowerarm|forearm|leftarm|rightarm|arm_[lr]|hand|thumb|index|middle|ring|pinky|little|wrist/i.test(nm)) {
            armBoneSet.add(idx);
        }
        if (/lowerarm|forearm|hand|thumb|index|middle|ring|pinky|little|wrist/i.test(nm)) {
            handOnlyBoneSet.add(idx);
        }
        if (/head|neck|jaw|eye|face|hair|hand|thumb|index|middle|ring|pinky|little|wrist|foot|toes/i.test(nm)) {
            protectedMaskBones.add(idx);
        }
    });

    const fingerToHandMap = new Int32Array(primarySkeleton.bones.length);
    for (let i = 0; i < primarySkeleton.bones.length; i++) {
        fingerToHandMap[i] = i;
        const nm = primarySkeleton.bones[i]!.name || "";
        if (/thumb|index|middle|ring|pinky|little/i.test(nm)) {
            if (/left|_l$|\.l$/i.test(nm) && leftHandIdx >= 0) fingerToHandMap[i] = leftHandIdx;
            else if (/right|_r$|\.r$/i.test(nm) && rightHandIdx >= 0) fingerToHandMap[i] = rightHandIdx;
        }
    }

    const positions: number[] = [];
    const skinIndices: number[] = [];
    const skinWeights: number[] = [];
    const allTris: number[] = [];
    const torsoLegTris: number[] = [];
    const upperWithArmsTris: number[] = [];
    const bbox = new THREE.Box3();

    for (const sm of bodyMeshes) {
        const geo = sm.geometry;
        const pos = geo.getAttribute("position");
        if (!pos) continue;
        const si = geo.getAttribute("skinIndex");
        const sw = geo.getAttribute("skinWeight");
        const origIdx = getOriginalBodyIndex(sm) ?? getOriginalBodyIndex(geo) ?? geo.getIndex();
        const bindMat = sm.bindMatrix || new THREE.Matrix4();
        const meshBones = sm.skeleton ? sm.skeleton.bones : primarySkeleton.bones;

        const mapBone = (local: number): number => {
            const b = meshBones[local];
            return b ? (boneToIdx.get(b) ?? boneToIdx.get(b.name) ?? 0) : 0;
        };

        const base = positions.length / 3;
        const domBone = new Int32Array(pos.count);

        for (let i = 0; i < pos.count; i++) {
            _v.fromBufferAttribute(pos, i).applyMatrix4(bindMat);
            positions.push(_v.x, _v.y, _v.z);
            bbox.expandByPoint(_v);

            if (si && sw) {
                const b0 = mapBone(si.getComponent(i, 0));
                const b1 = mapBone(si.getComponent(i, 1));
                const b2 = mapBone(si.getComponent(i, 2));
                const b3 = mapBone(si.getComponent(i, 3));
                const w0 = sw.getComponent(i, 0);
                const w1 = sw.getComponent(i, 1);
                const w2 = sw.getComponent(i, 2);
                const w3 = sw.getComponent(i, 3);
                skinIndices.push(b0, b1, b2, b3);
                skinWeights.push(w0, w1, w2, w3);
                let bestB = b0;
                let bestW = w0;
                if (w1 > bestW) { bestW = w1; bestB = b1; }
                if (w2 > bestW) { bestW = w2; bestB = b2; }
                if (w3 > bestW) { bestW = w3; bestB = b3; }
                domBone[i] = bestB;
            } else {
                skinIndices.push(0, 0, 0, 0);
                skinWeights.push(1, 0, 0, 0);
                domBone[i] = 0;
            }
        }

        const triCount = origIdx ? Math.floor(origIdx.count / 3) : Math.floor(pos.count / 3);
        for (let t = 0; t < triCount; t++) {
            const la = origIdx ? origIdx.getX(t * 3) : t * 3;
            const lb = origIdx ? origIdx.getX(t * 3 + 1) : t * 3 + 1;
            const lc = origIdx ? origIdx.getX(t * 3 + 2) : t * 3 + 2;
            const ga = base + la;
            const gb = base + lb;
            const gc = base + lc;
            allTris.push(ga, gb, gc);
            if (!armBoneSet.has(domBone[la]!) && !armBoneSet.has(domBone[lb]!) && !armBoneSet.has(domBone[lc]!)) {
                torsoLegTris.push(ga, gb, gc);
            }
            if (!handOnlyBoneSet.has(domBone[la]!) && !handOnlyBoneSet.has(domBone[lb]!) && !handOnlyBoneSet.has(domBone[lc]!)) {
                upperWithArmsTris.push(ga, gb, gc);
            }
        }
    }

    if (positions.length < 9) return null;

    const posAttr = new THREE.Float32BufferAttribute(positions, 3);
    const siAttr = new THREE.Uint16BufferAttribute(skinIndices, 4);
    const swAttr = new THREE.Float32BufferAttribute(skinWeights, 4);

    const makeTarget = (tris: number[]): BvhSliceTarget => {
        const g = new THREE.BufferGeometry();
        g.setAttribute("position", posAttr);
        g.setAttribute("skinIndex", siAttr);
        g.setAttribute("skinWeight", swAttr);
        g.setIndex(tris.length >= 12 ? tris : allTris);
        g.computeVertexNormals();
        return { geo: g, bvh: new MeshBVH(g) };
    };

    const size = bbox.getSize(new THREE.Vector3());
    const measureTorsoSlice = (yMinFrac: number, yMaxFrac: number) => {
        const y0 = bbox.min.y + size.y * yMinFrac;
        const y1 = bbox.min.y + size.y * yMaxFrac;
        const xCap = size.y * 0.165;
        let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity, n = 0;
        for (let i = 0; i < positions.length; i += 3) {
            const b0 = skinIndices[(i / 3) * 4]!;
            if (armBoneSet.has(b0)) continue;
            const x = positions[i]!, y = positions[i + 1]!, z = positions[i + 2]!;
            if (y >= y0 && y <= y1 && Math.abs(x) <= xCap) {
                if (x < minX) minX = x;
                if (x > maxX) maxX = x;
                if (z < minZ) minZ = z;
                if (z > maxZ) maxZ = z;
                n++;
            }
        }
        return n > 6
            ? { width: maxX - minX, depth: maxZ - minZ, cz: (minZ + maxZ) * 0.5 }
            : { width: size.y * 0.19, depth: size.y * 0.135, cz: 0 };
    };

    let armAngleRad = 0;
    let shoulderX = size.y * 0.105;
    let shoulderY = bbox.min.y + size.y * 0.815;
    let shoulderZ = 0;
    {
        let nearX = 0, nearY = 0, nearZ = 0, nearN = 0;
        let farX = 0, farY = 0, farN = 0;
        for (let i = 0; i < positions.length; i += 3) {
            const b0 = skinIndices[(i / 3) * 4]!;
            const ax = positions[i]!;
            const ay = positions[i + 1]!;
            const az = positions[i + 2]!;
            if (armBoneSet.has(b0) && ax > size.y * 0.08) {
                if (ax < size.y * 0.17) { nearX += ax; nearY += ay; nearZ += az; nearN++; }
                else if (ax > size.y * 0.27) { farX += ax; farY += ay; farN++; }
            }
        }
        if (nearN > 3 && farN > 3) {
            shoulderX = nearX / nearN;
            shoulderY = nearY / nearN;
            shoulderZ = nearZ / nearN;
            armAngleRad = Math.atan2(farY / farN - shoulderY, farX / farN - shoulderX);
        }
    }

    return {
        bbox,
        size,
        positions,
        chest: measureTorsoSlice(0.64, 0.76),
        waist: measureTorsoSlice(0.52, 0.63),
        hips: measureTorsoSlice(0.45, 0.55),
        shoulderPivot: { x: shoulderX, y: shoulderY, z: shoulderZ, armAngleRad },
        boneCount: primarySkeleton.bones.length,
        armBoneSet,
        protectedMaskBones,
        fingerToHandMap,
        full: makeTarget(allTris),
        noArms: makeTarget(torsoLegTris),
        noHands: makeTarget(upperWithArmsTris),
    };
}

/**
 * Bilateral 8-band leg/ankle centerline shift so wide-stance or narrow-stance pants/shorts
 * center onto the character's actual leg axes without splitting crotch seams.
 */
export function alignLowerBodyLegAxes(
    workPos: Float32Array,
    bodyTarget: BindPoseBodyTarget,
    gMinY: number,
    gMaxY: number,
): void {
    const aBox = bodyTarget.bbox;
    const aH = bodyTarget.size.y;
    const pelvisY = aBox.min.y + aH * 0.485;
    if (gMinY > aBox.min.y + aH * 0.44 || gMaxY > aBox.min.y + aH * 0.65) return;

    const bPositions = bodyTarget.positions;
    const measureAxis = (arr: ArrayLike<number>, y: number): number => {
        const band = 0.045 * aH;
        let sum = 0, cnt = 0;
        for (let i = 0; i < arr.length; i += 3) {
            const px = Math.abs(arr[i]!);
            const py = arr[i + 1]!;
            if (Math.abs(py - y) <= band && px > 0.015 * aH && px < 0.26 * aH) {
                sum += px;
                cnt++;
            }
        }
        return cnt >= 6 ? sum / cnt : 0;
    };

    const bands = 8;
    const topY = Math.min(gMaxY, pelvisY);
    const ys: number[] = [];
    const gAx: number[] = [];
    const bAx: number[] = [];
    for (let s = 0; s <= bands; s++) {
        const y = THREE.MathUtils.lerp(gMinY + 0.008 * aH, Math.max(gMinY + 0.025 * aH, topY), s / bands);
        ys.push(y);
        gAx.push(measureAxis(workPos, y));
        bAx.push(measureAxis(bPositions, y));
    }

    const vCount = workPos.length / 3;
    for (let i = 0; i < vCount; i++) {
        const gx = workPos[i * 3]!;
        const gy = workPos[i * 3 + 1]!;
        if (gy >= pelvisY + 0.035 * aH || Math.abs(gx) < 0.008 * aH) continue;
        const t = THREE.MathUtils.clamp(((gy - ys[0]!) / Math.max(1e-4, ys[bands]! - ys[0]!)) * bands, 0, bands - 0.001);
        const i0 = Math.floor(t);
        const fr = t - i0;
        const ga = THREE.MathUtils.lerp(gAx[i0]!, gAx[Math.min(bands, i0 + 1)]!, fr);
        const ba = THREE.MathUtils.lerp(bAx[i0]!, bAx[Math.min(bands, i0 + 1)]!, fr);
        if (ga > 0.015 * aH && ba > 0.015 * aH) {
            const sign = gx >= 0 ? 1 : -1;
            const hipFade = 1 - THREE.MathUtils.smoothstep(gy, pelvisY - 0.05 * aH, pelvisY + 0.035 * aH);
            const crotchGuard = THREE.MathUtils.smoothstep(Math.abs(gx), 0.008 * aH, Math.max(0.02 * aH, ga * 0.42));
            workPos[i * 3] = gx + sign * (ba - ga) * hipFade * crotchGuard;
        }
    }
}

/**
 * Underarm-gated A-pose sleeve lifter (`expectedSleeveY - 0.105 * H` .. `expectedSleeveY - 0.035 * H`):
 * rotates angled A-pose jacket sleeves up to horizontal T-pose bind arms while keeping lower torso side-hems vertical.
 */
export function alignSleevesToBindArms(workPos: Float32Array, bodyTarget: BindPoseBodyTarget): void {
    const aBox = bodyTarget.bbox;
    const aH = bodyTarget.size.y;
    const armAngleRad = bodyTarget.shoulderPivot.armAngleRad;
    const pivX = Math.max(bodyTarget.shoulderPivot.x * 1.12, aH * 0.13);
    const pivY = aBox.min.y + aH * 0.795;

    let sumDx = 0, sumDy = 0, cnt = 0;
    for (let i = 0; i < workPos.length; i += 3) {
        const ax = Math.abs(workPos[i]!);
        const ay = workPos[i + 1]!;
        if (ax > aH * 0.2) {
            sumDx += ax - pivX;
            sumDy += ay - pivY;
            cnt++;
        }
    }
    if (cnt < 12) return;
    const sleeveAngle = Math.atan2(sumDy / cnt, sumDx / cnt);
    const deltaAng = armAngleRad - sleeveAngle;
    if (Math.abs(deltaAng) < 0.1) return;

    const slope = Math.tan(sleeveAngle);
    for (let i = 0; i < workPos.length; i += 3) {
        const x = workPos[i]!;
        const y = workPos[i + 1]!;
        const ax = Math.abs(x);
        if (ax <= pivX * 0.96) continue;
        const expectedSleeveY = pivY + (ax - pivX) * slope;
        const underarmMask = THREE.MathUtils.smoothstep(y, expectedSleeveY - aH * 0.105, expectedSleeveY - aH * 0.035);
        const lateralMask = THREE.MathUtils.smoothstep(ax, pivX * 0.96, pivX * 1.36);
        const w = lateralMask * underarmMask;
        if (w <= 1e-4) continue;

        const sign = x >= 0 ? 1 : -1;
        const ang = deltaAng * w;
        const cosA = Math.cos(ang);
        const sinA = Math.sin(ang);
        const dx = ax - pivX;
        const dy = y - pivY;
        workPos[i] = sign * (pivX + dx * cosA - dy * sinA);
        workPos[i + 1] = pivY + dx * sinA + dy * cosA;
    }
}

/**
 * 8-ring `0.0004 m`-welded displacement diffusion (`alpha = 0.55` max-envelope + projection clamp + post-diffusion
 * exact BVH floor check) moving double-walled inner & outer garment shells uniformly outward with zero penetration.
 */
export function applySmoothShellClearance(
    workPos: Float32Array,
    graph: WeldedGraph,
    bvhTarget: BvhSliceTarget,
    clearanceFloorM: number,
    unitScale = 1,
): void {
    const { bvh, geo: bGeo } = bvhTarget;
    const bPos = bGeo.getAttribute("position");
    const bIdx = bGeo.getIndex()!;
    const hitTarget = { point: _hitPt, distance: 0, faceIndex: 0 };
    const { cCount, members, adj } = graph;

    const reqDisp = new Float32Array(cCount * 3);
    const reqMag = new Float32Array(cCount);
    const disp = new Float32Array(cCount * 3);

    const getTriNormal = (faceIndex: number, out: THREE.Vector3): void => {
        const i0 = bIdx.getX(faceIndex * 3);
        const i1 = bIdx.getX(faceIndex * 3 + 1);
        const i2 = bIdx.getX(faceIndex * 3 + 2);
        _triA.fromBufferAttribute(bPos, i0);
        _triB.fromBufferAttribute(bPos, i1);
        _triC.fromBufferAttribute(bPos, i2);
        _e1.subVectors(_triB, _triA);
        _e2.subVectors(_triC, _triA);
        out.crossVectors(_e1, _e2);
        const l = out.length();
        if (l > 1e-9) out.divideScalar(l);
        else out.set(0, 1, 0);
    };

    for (let c = 0; c < cCount; c++) {
        const vi = members[c]![0]!;
        _p.set(workPos[vi * 3]!, workPos[vi * 3 + 1]!, workPos[vi * 3 + 2]!);
        const hit = bvh.closestPointToPoint(_p, hitTarget, 0, 0.22 * unitScale);
        if (!hit) continue;
        getTriNormal(hit.faceIndex, _bodyNrm);
        const sd = _diff.subVectors(_p, _hitPt).dot(_bodyNrm);
        if (sd < clearanceFloorM && sd > -0.14 * unitScale) {
            const push = clearanceFloorM - sd;
            reqDisp[c * 3] = _bodyNrm.x;
            reqDisp[c * 3 + 1] = _bodyNrm.y;
            reqDisp[c * 3 + 2] = _bodyNrm.z;
            reqMag[c] = push;
            disp[c * 3] = _bodyNrm.x * push;
            disp[c * 3 + 1] = _bodyNrm.y * push;
            disp[c * 3 + 2] = _bodyNrm.z * push;
        }
    }

    const alpha = 0.55;
    const nextDisp = new Float32Array(cCount * 3);
    for (let ring = 0; ring < 8; ring++) {
        for (let c = 0; c < cCount; c++) {
            const nb = adj[c]!;
            const c3 = c * 3;
            let ax = disp[c3]!;
            let ay = disp[c3 + 1]!;
            let az = disp[c3 + 2]!;
            if (nb.length > 0) {
                let sx = 0, sy = 0, sz = 0;
                let maxNbMag = 0;
                let mx = 0, my = 0, mz = 0;
                for (let j = 0; j < nb.length; j++) {
                    const n3 = nb[j]! * 3;
                    const nx = disp[n3]!;
                    const ny = disp[n3 + 1]!;
                    const nz = disp[n3 + 2]!;
                    sx += nx;
                    sy += ny;
                    sz += nz;
                    const m = Math.hypot(nx, ny, nz);
                    if (m > maxNbMag) {
                        maxNbMag = m;
                        mx = nx;
                        my = ny;
                        mz = nz;
                    }
                }
                const inv = 1 / nb.length;
                ax = disp[c3]! * (1 - alpha) + (sx * inv * 0.65 + mx * 0.35) * alpha;
                ay = disp[c3 + 1]! * (1 - alpha) + (sy * inv * 0.65 + my * 0.35) * alpha;
                az = disp[c3 + 2]! * (1 - alpha) + (sz * inv * 0.65 + mz * 0.35) * alpha;
            }
            const need = reqMag[c]!;
            if (need > 0) {
                const nx = reqDisp[c3]!;
                const ny = reqDisp[c3 + 1]!;
                const nz = reqDisp[c3 + 2]!;
                const proj = ax * nx + ay * ny + az * nz;
                if (proj < need) {
                    const add = need - proj;
                    ax += nx * add;
                    ay += ny * add;
                    az += nz * add;
                }
            }
            nextDisp[c3] = ax;
            nextDisp[c3 + 1] = ay;
            nextDisp[c3 + 2] = az;
        }
        disp.set(nextDisp);
    }

    for (let c = 0; c < cCount; c++) {
        let dx = disp[c * 3]!;
        let dy = disp[c * 3 + 1]!;
        let dz = disp[c * 3 + 2]!;
        const vi0 = members[c]![0]!;
        _p.set(workPos[vi0 * 3]! + dx, workPos[vi0 * 3 + 1]! + dy, workPos[vi0 * 3 + 2]! + dz);
        const postHit = bvh.closestPointToPoint(_p, hitTarget, 0, 0.22 * unitScale);
        if (postHit) {
            getTriNormal(postHit.faceIndex, _bodyNrm);
            const sd = _diff.subVectors(_p, _hitPt).dot(_bodyNrm);
            if (sd < clearanceFloorM && sd > -0.14 * unitScale) {
                const extra = clearanceFloorM - sd;
                dx += _bodyNrm.x * extra;
                dy += _bodyNrm.y * extra;
                dz += _bodyNrm.z * extra;
            }
        }
        if (Math.abs(dx) + Math.abs(dy) + Math.abs(dz) < 1e-7) continue;
        for (const vi of members[c]!) {
            workPos[vi * 3]! += dx;
            workPos[vi * 3 + 1]! += dy;
            workPos[vi * 3 + 2]! += dz;
        }
    }
}

/**
 * Transfers normalized top-4 `skinIndex` / `skinWeight` influences from `bvhTarget` onto `geo`
 * with optional `boneRemap` (e.g. `fingerToHandMap` collapsing phalanges onto `leftHand`/`rightHand`).
 */
export function transferWeightsViaBVH(
    geo: THREE.BufferGeometry,
    posArr: ArrayLike<number>,
    graph: WeldedGraph,
    bvhTarget: BvhSliceTarget,
    boneCount: number,
    blurPasses = 2,
    boneRemap: Int32Array | null = null,
): void {
    const { bvh, geo: bGeo } = bvhTarget;
    const bPos = bGeo.getAttribute("position");
    const bIdx = bGeo.getIndex()!;
    const bSi = bGeo.getAttribute("skinIndex");
    const bSw = bGeo.getAttribute("skinWeight");
    const hitTarget = { point: _hitPt, distance: 0, faceIndex: 0 };

    let canonW = new Float32Array(graph.cCount * boneCount);
    for (let c = 0; c < graph.cCount; c++) {
        const vi = graph.members[c]![0]!;
        _p.set(posArr[vi * 3]!, posArr[vi * 3 + 1]!, posArr[vi * 3 + 2]!);
        const hit = bvh.closestPointToPoint(_p, hitTarget);
        const row = c * boneCount;
        if (!hit) {
            canonW[row] = 1;
            continue;
        }
        const i0 = bIdx.getX(hit.faceIndex * 3);
        const i1 = bIdx.getX(hit.faceIndex * 3 + 1);
        const i2 = bIdx.getX(hit.faceIndex * 3 + 2);
        _triA.fromBufferAttribute(bPos, i0);
        _triB.fromBufferAttribute(bPos, i1);
        _triC.fromBufferAttribute(bPos, i2);
        THREE.Triangle.getBarycoord(_hitPt, _triA, _triB, _triC, _bary);
        const corners: ReadonlyArray<readonly [number, number]> = [
            [i0, Math.max(0, _bary.x)],
            [i1, Math.max(0, _bary.y)],
            [i2, Math.max(0, _bary.z)],
        ];
        for (let ci = 0; ci < 3; ci++) {
            const [bv, bw] = corners[ci]!;
            if (bw <= 1e-6) continue;
            for (let k = 0; k < 4; k++) {
                const w = bSw.getComponent(bv, k);
                if (w > 1e-6) {
                    const rawBone = bSi.getComponent(bv, k);
                    const mappedBone = boneRemap ? boneRemap[rawBone]! : rawBone;
                    canonW[row + mappedBone]! += bw * w;
                }
            }
        }
    }

    if (blurPasses > 0) {
        let nextW = new Float32Array(graph.cCount * boneCount);
        for (let p = 0; p < blurPasses; p++) {
            for (let c = 0; c < graph.cCount; c++) {
                const nb = graph.adj[c]!;
                const row = c * boneCount;
                if (nb.length === 0) {
                    for (let b = 0; b < boneCount; b++) nextW[row + b] = canonW[row + b]!;
                    continue;
                }
                const inv = 1 / nb.length;
                for (let b = 0; b < boneCount; b++) {
                    let s = 0;
                    for (let j = 0; j < nb.length; j++) s += canonW[nb[j]! * boneCount + b]!;
                    nextW[row + b] = 0.5 * canonW[row + b]! + 0.5 * (s * inv);
                }
            }
            const tmp = canonW;
            canonW = nextW;
            nextW = tmp;
        }
    }

    const vCount = Math.floor(posArr.length / 3);
    const outSi = new Uint16Array(vCount * 4);
    const outSw = new Float32Array(vCount * 4);
    for (let c = 0; c < graph.cCount; c++) {
        const row = c * boneCount;
        let b0 = 0, b1 = 0, b2 = 0, b3 = 0;
        let w0 = 0, w1 = 0, w2 = 0, w3 = 0;
        for (let b = 0; b < boneCount; b++) {
            const w = canonW[row + b]!;
            if (w <= w3) continue;
            if (w > w0) { w3 = w2; b3 = b2; w2 = w1; b2 = b1; w1 = w0; b1 = b0; w0 = w; b0 = b; }
            else if (w > w1) { w3 = w2; b3 = b2; w2 = w1; b2 = b1; w1 = w; b1 = b; }
            else if (w > w2) { w3 = w2; b3 = b2; w2 = w; b2 = b; }
            else { w3 = w; b3 = b; }
        }
        const sum = w0 + w1 + w2 + w3;
        if (sum > 1e-6) { w0 /= sum; w1 /= sum; w2 /= sum; w3 /= sum; }
        else { w0 = 1; }
        for (const vi of graph.members[c]!) {
            const v4 = vi * 4;
            outSi[v4] = b0; outSw[v4] = w0;
            outSi[v4 + 1] = b1; outSw[v4 + 1] = w1;
            outSi[v4 + 2] = b2; outSw[v4 + 2] = w2;
            outSi[v4 + 3] = b3; outSw[v4 + 3] = w3;
        }
    }

    geo.setAttribute("skinIndex", new THREE.Uint16BufferAttribute(outSi, 4));
    geo.setAttribute("skinWeight", new THREE.Float32BufferAttribute(outSw, 4));
}
