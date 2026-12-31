import * as THREE from "three";
import { ensureOutwardWinding } from "./diagnostics.js";
import {
    applyBoxUVs, applyCadCreaseAttributes, createShapeFromContours2D, ellipseProfile,
    makeChamferBox, makeLathe, makeSweptTube, makeTaperedStrut, mergeOwnedGeometries,
    qMm, type HoleSpec2D, type Vec2, type Vec3,
} from "./mesh.js";

export interface SceneClipTransform {
    offset: Vec3;
    rotationDeg: Vec3;
    scale: number;
}

export interface ScenePlaneClipReport {
    before: number;
    after: number;
    clippedMeshes: number;
    yRange: [number, number];
}

export function buildClipTransformMatrix(transform: SceneClipTransform): THREE.Matrix4 {
    const euler = new THREE.Euler(
        THREE.MathUtils.degToRad(transform.rotationDeg[0]),
        THREE.MathUtils.degToRad(transform.rotationDeg[1]),
        THREE.MathUtils.degToRad(transform.rotationDeg[2]),
        "XYZ",
    );
    return new THREE.Matrix4().compose(
        new THREE.Vector3(...transform.offset),
        new THREE.Quaternion().setFromEuler(euler),
        new THREE.Vector3(transform.scale, transform.scale, transform.scale),
    );
}

function getOrSaveOriginalGeometry(mesh: THREE.Mesh): THREE.BufferGeometry {
    const existing = mesh.userData.khrOriginalGeometry as THREE.BufferGeometry | undefined;
    if (existing) return existing;
    mesh.userData.khrOriginalGeometry = mesh.geometry;
    return mesh.geometry;
}

export function computeAlignedSceneYRange(
    root: THREE.Object3D,
    transform: SceneClipTransform = { offset: [0, 0, 0], rotationDeg: [0, 0, 0], scale: 1 },
): [number, number] {
    root.updateMatrixWorld(true);
    const wrapper = buildClipTransformMatrix(transform);
    const mat = new THREE.Matrix4();
    const pt = new THREE.Vector3();
    let minY = Infinity, maxY = -Infinity;
    root.traverse((object) => {
        if (!(object instanceof THREE.Mesh)) return;
        const geom = (object.userData.khrOriginalGeometry as THREE.BufferGeometry | undefined) ?? object.geometry;
        const pos = geom.getAttribute("position");
        if (!pos || pos.count === 0) return;
        mat.multiplyMatrices(wrapper, object.matrixWorld);
        for (let i = 0; i < pos.count; i++) {
            pt.fromBufferAttribute(pos, i).applyMatrix4(mat);
            if (pt.y < minY) minY = pt.y;
            if (pt.y > maxY) maxY = pt.y;
        }
    });
    if (!Number.isFinite(minY) || !Number.isFinite(maxY)) return [-0.5, 0.5];
    return [Number(minY.toFixed(4)), Number(maxY.toFixed(4))];
}

function readAttrComponents(attr: THREE.BufferAttribute | THREE.InterleavedBufferAttribute, vertexIndex: number): number[] {
    const out: number[] = [];
    for (let c = 0; c < attr.itemSize; c++) {
        if (c === 0) out.push(attr.getX(vertexIndex));
        else if (c === 1) out.push(attr.getY(vertexIndex));
        else if (c === 2) out.push(attr.getZ(vertexIndex));
        else out.push(attr.getW(vertexIndex));
    }
    return out;
}

export function clipGeometryBelowPlane(geometry: THREE.BufferGeometry, plane: THREE.Plane): THREE.BufferGeometry {
    const posAttr = geometry.getAttribute("position");
    const output = new THREE.BufferGeometry();
    if (!posAttr || posAttr.count === 0) return output;
    const attrEntries = Object.entries(geometry.attributes).map(([name, attr]) => ({
        name,
        attr,
        itemSize: attr.itemSize,
        values: [] as number[],
    }));
    const index = geometry.index;
    const triCount = countBufferGeometryTriangles(geometry);
    const eps = 1e-6;
    interface ClipVertex {
        pos: THREE.Vector3;
        dist: number;
        attrs: number[][];
    }
    const makeVertex = (vIdx: number): ClipVertex => {
        const pos = new THREE.Vector3().fromBufferAttribute(posAttr, vIdx);
        return { pos, dist: plane.distanceToPoint(pos), attrs: attrEntries.map((entry) => readAttrComponents(entry.attr, vIdx)) };
    };
    const lerpVertex = (a: ClipVertex, b: ClipVertex): ClipVertex => {
        const denom = a.dist - b.dist;
        const t = Math.abs(denom) > 1e-12 ? THREE.MathUtils.clamp(a.dist / denom, 0, 1) : 0.5;
        const pos = new THREE.Vector3().lerpVectors(a.pos, b.pos, t);
        const attrs = attrEntries.map((entry, idx) => {
            const av = a.attrs[idx]!, bv = b.attrs[idx]!;
            const res = new Array<number>(entry.itemSize);
            for (let c = 0; c < entry.itemSize; c++) res[c] = av[c]! + (bv[c]! - av[c]!) * t;
            if (entry.name === "normal" && entry.itemSize === 3) {
                const len = Math.hypot(res[0]!, res[1]!, res[2]!);
                if (len > 1e-8) {
                    res[0]! /= len;
                    res[1]! /= len;
                    res[2]! /= len;
                }
            }
            return res;
        });
        return { pos, dist: 0, attrs };
    };
    const emitTri = (v0: ClipVertex, v1: ClipVertex, v2: ClipVertex) => {
        const ab = new THREE.Vector3().subVectors(v1.pos, v0.pos);
        const ac = new THREE.Vector3().subVectors(v2.pos, v0.pos);
        if (ab.cross(ac).lengthSq() <= 1e-16) return;
        for (const v of [v0, v1, v2]) {
            for (let i = 0; i < attrEntries.length; i++) {
                const vals = v.attrs[i]!;
                for (let c = 0; c < vals.length; c++) attrEntries[i]!.values.push(vals[c]!);
            }
        }
    };
    for (let t = 0; t < triCount; t++) {
        const i0 = index ? index.getX(t * 3) : t * 3;
        const i1 = index ? index.getX(t * 3 + 1) : t * 3 + 1;
        const i2 = index ? index.getX(t * 3 + 2) : t * 3 + 2;
        const poly = [makeVertex(i0), makeVertex(i1), makeVertex(i2)];
        if (poly[0]!.dist < -eps && poly[1]!.dist < -eps && poly[2]!.dist < -eps) continue;
        if (poly[0]!.dist >= -eps && poly[1]!.dist >= -eps && poly[2]!.dist >= -eps) {
            emitTri(poly[0]!, poly[1]!, poly[2]!);
            continue;
        }
        const clipped: ClipVertex[] = [];
        for (let i = 0; i < 3; i++) {
            const curr = poly[i]!, next = poly[(i + 1) % 3]!;
            const currIn = curr.dist >= -eps, nextIn = next.dist >= -eps;
            if (currIn) clipped.push(curr);
            if (currIn !== nextIn) clipped.push(lerpVertex(curr, next));
        }
        if (clipped.length === 3) emitTri(clipped[0]!, clipped[1]!, clipped[2]!);
        else if (clipped.length === 4) {
            emitTri(clipped[0]!, clipped[1]!, clipped[2]!);
            emitTri(clipped[0]!, clipped[2]!, clipped[3]!);
        }
    }
    for (const entry of attrEntries) {
        output.setAttribute(entry.name, new THREE.Float32BufferAttribute(entry.values, entry.itemSize));
    }
    if (!output.getAttribute("normal") && output.getAttribute("position")?.count) output.computeVertexNormals();
    output.computeBoundingBox();
    output.computeBoundingSphere();
    return output;
}

export function clipSceneBelowY(
    root: THREE.Object3D,
    cutY: number,
    transform: SceneClipTransform = { offset: [0, 0, 0], rotationDeg: [0, 0, 0], scale: 1 },
): ScenePlaneClipReport {
    root.updateMatrixWorld(true);
    const wrapper = buildClipTransformMatrix(transform);
    const worldPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -cutY);
    const meshToAligned = new THREE.Matrix4();
    const alignedToMesh = new THREE.Matrix4();
    const localPlane = new THREE.Plane();
    let before = 0, after = 0, clippedMeshes = 0;
    root.traverse((object) => {
        if (!(object instanceof THREE.Mesh)) return;
        const orig = getOrSaveOriginalGeometry(object);
        const origTris = countBufferGeometryTriangles(orig);
        before += origTris;
        if (object instanceof THREE.SkinnedMesh) {
            after += countBufferGeometryTriangles(object.geometry);
            return;
        }
        meshToAligned.multiplyMatrices(wrapper, object.matrixWorld);
        alignedToMesh.copy(meshToAligned).invert();
        localPlane.copy(worldPlane).applyMatrix4(alignedToMesh);
        const clipped = clipGeometryBelowPlane(orig, localPlane);
        if (object.geometry !== orig) object.geometry.dispose();
        object.geometry = clipped;
        const nextTris = countBufferGeometryTriangles(clipped);
        after += nextTris;
        if (nextTris < origTris) clippedMeshes++;
    });
    return { before, after, clippedMeshes, yRange: computeAlignedSceneYRange(root, transform) };
}

export function restoreUnclippedScene(root: THREE.Object3D): void {
    root.traverse((object) => {
        if (!(object instanceof THREE.Mesh)) return;
        const original = object.userData.khrOriginalGeometry as THREE.BufferGeometry | undefined;
        if (!original || object.geometry === original) return;
        object.geometry.dispose();
        object.geometry = original;
    });
}
export type UvTrimBand = 0 | 1 | 2 | 3;

export interface CircularHole2D {
    kind: "circle";
    cx: number;
    cy: number;
    r: number;
    segments?: number;
}

export interface PolygonHole2D {
    kind: "poly";
    points: [number, number][];
}

export type Hole2D = CircularHole2D | PolygonHole2D;

const _mVA = new THREE.Vector3();
const _mVB = new THREE.Vector3();
const _mVC = new THREE.Vector3();
const _mE1 = new THREE.Vector3();
const _mE2 = new THREE.Vector3();
const _mFn = new THREE.Vector3();
const _mTan = new THREE.Vector3();
const _mDir = new THREE.Vector3();
const _mQuat = new THREE.Quaternion();
const _mUpY = new THREE.Vector3(0, 1, 0);

function pingPong01(val: number): number {
    const m = ((val % 2) + 2) % 2;
    return m <= 1 ? m : 2 - m;
}

export function cloneGeometryWithMatrix(source: THREE.BufferGeometry, matrix: THREE.Matrix4): THREE.BufferGeometry {
    const geometry = source.clone();
    geometry.applyMatrix4(matrix);
    if (matrix.determinant() >= 0) return geometry;
    const position = geometry.getAttribute("position");
    if (!position) return geometry;
    let index = geometry.getIndex();
    if (!index) {
        const sequential = position.count <= 65535 ? new Uint16Array(position.count) : new Uint32Array(position.count);
        for (let i = 0; i < position.count; i++) sequential[i] = i;
        index = new THREE.BufferAttribute(sequential, 1);
        geometry.setIndex(index);
    }
    for (let i = 0; i + 2 < index.count; i += 3) {
        const b = index.getX(i + 1);
        index.setX(i + 1, index.getX(i + 2));
        index.setX(i + 2, b);
    }
    index.needsUpdate = true;
    const tangent = geometry.getAttribute("tangent");
    if (tangent && tangent.itemSize >= 4) {
        for (let i = 0; i < tangent.count; i++) tangent.setW(i, -tangent.getW(i));
        tangent.needsUpdate = true;
    }
    return geometry;
}

export function sanitizeAndBoxProjectGeometry(
    rawGeo: THREE.BufferGeometry,
    uvScalePerMeter = 8.0,
    uvBand: UvTrimBand = 3,
    preserveExistingUvs = false,
): THREE.BufferGeometry {
    const nonIdx = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo.clone();
    const posAttr = nonIdx.attributes.position as THREE.BufferAttribute;
    const existingUv = preserveExistingUvs ? (nonIdx.attributes.uv as THREE.BufferAttribute | undefined) : undefined;
    const triCount = Math.floor(posAttr.count / 3);
    const vMin = uvBand * 0.25 + 0.015, vSpan = 0.22;
    const validPositions: number[] = [];
    const validNormals: number[] = [];
    const validTangents: number[] = [];
    const validUvs: number[] = [];

    for (let t = 0; t < triCount; t++) {
        const i0 = t * 3;
        _mVA.fromBufferAttribute(posAttr, i0);
        _mVB.fromBufferAttribute(posAttr, i0 + 1);
        _mVC.fromBufferAttribute(posAttr, i0 + 2);
        if (
            !Number.isFinite(_mVA.x) || !Number.isFinite(_mVA.y) || !Number.isFinite(_mVA.z) ||
            !Number.isFinite(_mVB.x) || !Number.isFinite(_mVB.y) || !Number.isFinite(_mVB.z) ||
            !Number.isFinite(_mVC.x) || !Number.isFinite(_mVC.y) || !Number.isFinite(_mVC.z)
        ) {
            continue;
        }
        _mE1.subVectors(_mVB, _mVA);
        _mE2.subVectors(_mVC, _mVA);
        _mFn.crossVectors(_mE1, _mE2);
        const area2 = _mFn.length();
        if (area2 < 1e-10) continue;
        _mFn.divideScalar(area2);
        const ax = Math.abs(_mFn.x), ay = Math.abs(_mFn.y), az = Math.abs(_mFn.z);
        if (ax >= ay && ax >= az) _mTan.set(0, 0, 1);
        else if (ay >= ax && ay >= az) _mTan.set(0, 0, 1);
        else _mTan.set(1, 0, 0);
        _mTan.addScaledVector(_mFn, -_mTan.dot(_mFn));
        const tanLen = _mTan.length();
        if (tanLen > 1e-5) _mTan.divideScalar(tanLen);
        else _mTan.set(1, 0, 0);

        const verts = [_mVA, _mVB, _mVC];
        for (let v = 0; v < 3; v++) {
            const p = verts[v]!;
            validPositions.push(p.x, p.y, p.z);
            validNormals.push(_mFn.x, _mFn.y, _mFn.z);
            validTangents.push(_mTan.x, _mTan.y, _mTan.z, 1.0);
            if (existingUv) {
                validUvs.push(existingUv.getX(i0 + v), existingUv.getY(i0 + v));
            } else {
                let rawU = 0, rawV = 0;
                if (ax >= ay && ax >= az) {
                    rawU = p.z * uvScalePerMeter;
                    rawV = p.y * uvScalePerMeter;
                } else if (ay >= ax && ay >= az) {
                    rawU = p.z * uvScalePerMeter;
                    rawV = p.x * uvScalePerMeter;
                } else {
                    rawU = p.x * uvScalePerMeter;
                    rawV = p.y * uvScalePerMeter;
                }
                validUvs.push(rawU, vMin + pingPong01(rawV) * vSpan);
            }
        }
    }
    nonIdx.dispose();
    const out = new THREE.BufferGeometry();
    out.setAttribute("position", new THREE.Float32BufferAttribute(validPositions, 3));
    out.setAttribute("normal", new THREE.Float32BufferAttribute(validNormals, 3));
    out.setAttribute("tangent", new THREE.Float32BufferAttribute(validTangents, 4));
    out.setAttribute("uv", new THREE.Float32BufferAttribute(validUvs, 2));
    out.computeBoundingBox();
    out.computeBoundingSphere();
    return out;
}

export function projectPrimitive(rawGeo: THREE.BufferGeometry, uvBand: UvTrimBand = 3, uvScalePerMeter = 9.0): THREE.BufferGeometry {
    const clean = sanitizeAndBoxProjectGeometry(rawGeo, uvScalePerMeter, uvBand, false);
    clean.userData.trimProjected = true;
    rawGeo.dispose();
    return clean;
}

export function buildMachinedBlock(
    widthX: number,
    heightY: number,
    depthZ: number,
    bevelM?: number,
    uvBand: UvTrimBand = 3,
    uvScalePerMeter = 9.0,
): THREE.BufferGeometry {
    const minDim = Math.min(widthX, heightY, depthZ);
    const b = bevelM ?? Math.min(0.0006, minDim * 0.14);
    const raw = makeChamferBox([widthX, heightY, depthZ], b, { snapToLattice: false });
    return projectPrimitive(raw, uvBand, uvScalePerMeter);
}

export function mergeClean(
    geometries: THREE.BufferGeometry[],
    defaultBand: UvTrimBand = 3,
    uvScalePerMeter = 8.0,
): THREE.BufferGeometry {
    const merged = mergeOwnedGeometries(geometries, {
        prepare(raw) {
            if (raw.userData.trimProjected) return raw.index ? raw.toNonIndexed() : raw.clone();
            return sanitizeAndBoxProjectGeometry(raw, uvScalePerMeter, defaultBand, false);
        },
    });
    try {
        const clean = sanitizeAndBoxProjectGeometry(merged, uvScalePerMeter, defaultBand, true);
        clean.userData.trimProjected = true;
        return clean;
    } finally {
        merged.dispose();
    }
}

export function extrudeSideProfile(
    pointsZY: [number, number][],
    widthX: number,
    bevel = 0,
    holesZY: [number, number][][] = [],
    uvBand: UvTrimBand = 3,
): THREE.BufferGeometry {
    const validHoles = holesZY.filter((h) => h.length >= 3);
    const shape = createShapeFromContours2D(pointsZY, validHoles);
    const useBevel = bevel > 0.0004;
    const b = useBevel ? Math.min(bevel, widthX * 0.24) : 0;
    const depth = Math.max(0.0008, widthX - b * 2);
    const geo = new THREE.ExtrudeGeometry(shape, {
        depth,
        steps: 1,
        curveSegments: 6,
        bevelEnabled: useBevel,
        bevelThickness: b,
        bevelSize: b,
        bevelSegments: 1,
    });
    geo.translate(0, 0, -depth * 0.5);
    geo.rotateY(-Math.PI / 2);
    ensureOutwardWinding(geo);
    return projectPrimitive(geo, uvBand, 9.0);
}

export function extrudeFrontProfile(
    pointsXY: [number, number][],
    lengthZ: number,
    bevel = 0,
    holesXY: Hole2D[] = [],
    uvBand: UvTrimBand = 3,
): THREE.BufferGeometry {
    const mappedHoles: HoleSpec2D[] = holesXY.map((h) =>
        h.kind === "circle"
            ? { kind: "polygon", points: ellipseProfile(h.r, h.r, [h.cx, h.cy], Math.min(14, Math.max(6, h.segments ?? 12))) }
            : { kind: "polygon", points: h.points },
    );
    const shape = createShapeFromContours2D(pointsXY, mappedHoles);
    const useBevel = bevel > 0.0004;
    const b = useBevel ? Math.min(bevel, lengthZ * 0.2) : 0;
    const depth = Math.max(0.0008, lengthZ - b * 2);
    const geo = new THREE.ExtrudeGeometry(shape, {
        depth,
        steps: 1,
        curveSegments: 6,
        bevelEnabled: useBevel,
        bevelThickness: b,
        bevelSize: b,
        bevelSegments: 1,
    });
    geo.translate(0, 0, -depth * 0.5);
    ensureOutwardWinding(geo);
    return projectPrimitive(geo, uvBand, 9.0);
}

function closeLatheProfileForSolid(pointsRY: readonly [number, number][]): Vec2[] {
    if (pointsRY.length < 2) return pointsRY.map(([r, y]) => [Math.max(0, r), y]);
    const first = pointsRY[0]!, last = pointsRY[pointsRY.length - 1]!;
    const isSimpleDescending = pointsRY.every((p, i) => i === 0 || p[1] <= pointsRY[i - 1]![1] + 1e-6);
    const ordered: [number, number][] =
        isSimpleDescending && first[1] > last[1]
            ? [...pointsRY].reverse().map(([r, y]) => [r <= 0.00015 ? 0 : r, y])
            : pointsRY.map(([r, y]) => [r <= 0.00015 ? 0 : r, y]);
    const head = ordered[0]!, tail = ordered[ordered.length - 1]!;
    if (Math.hypot(head[0] - tail[0], head[1] - tail[1]) <= 1e-5 || (head[0] <= 1e-5 && tail[0] <= 1e-5)) return ordered;
    const out: [number, number][] = [...ordered];
    if (head[0] > 1e-5 && tail[0] <= 1e-5) out.unshift([0, head[1]]);
    else if (head[0] <= 1e-5 && tail[0] > 1e-5) out.push([0, tail[1]]);
    else out.push([head[0], head[1]]);
    return out;
}

export function buildSafeLathe(
    pointsRY: [number, number][],
    radialSegments = 12,
    alignZ = false,
    uvBand: UvTrimBand = 3,
    uvScalePerMeter = 9.0,
): THREE.BufferGeometry {
    const raw = makeLathe(closeLatheProfileForSolid(pointsRY), Math.max(3, Math.round(radialSegments)), {
        snapToLattice: false,
        rotate: alignZ ? [Math.PI / 2, 0, 0] : undefined,
    });
    return projectPrimitive(raw, uvBand, uvScalePerMeter);
}

export function buildHollowTubeZ(
    outerRadius: number,
    innerRadius: number,
    zStart: number,
    zEnd: number,
    radialSegments = 12,
    frontCrownBevel = 0,
    uvBand: UvTrimBand = 3,
): THREE.BufferGeometry {
    const segs = Math.min(18, Math.max(6, radialSegments));
    const ir = Math.min(innerRadius, outerRadius - 0.0006);
    const dir = Math.sign(zEnd - zStart) || 1;
    const cb = frontCrownBevel > 0.0003 ? Math.min(frontCrownBevel, (outerRadius - ir) * 0.45, Math.abs(zEnd - zStart) * 0.15) : 0;
    const pts: Vec2[] =
        cb > 0
            ? [[ir, zStart], [outerRadius, zStart], [outerRadius, zEnd - dir * cb], [outerRadius - cb, zEnd], [ir, zEnd], [ir, zStart]]
            : [[ir, zStart], [outerRadius, zStart], [outerRadius, zEnd], [ir, zEnd], [ir, zStart]];
    const raw = makeLathe(pts, segs, { snapToLattice: false, rotate: [Math.PI / 2, 0, 0] });
    return projectPrimitive(raw, uvBand, 8.0);
}

export function buildStrutBetween(
    p0: [number, number, number],
    p1: [number, number, number],
    r0: number,
    r1: number,
    radialSegments = 12,
    uvBand: UvTrimBand = 3,
): THREE.BufferGeometry {
    return projectPrimitive(makeTaperedStrut(p0, p1, r0, r1, radialSegments, { snapToLattice: false }), uvBand, 9.0);
}

export function buildTurnedKnobAt(
    rootPos: [number, number, number],
    tipPos: [number, number, number],
    radius: number,
    neckRadius: number,
    radialSegments = 12,
    uvBand: UvTrimBand = 3,
): THREE.BufferGeometry {
    _mVA.set(rootPos[0], rootPos[1], rootPos[2]);
    _mVB.set(tipPos[0], tipPos[1], tipPos[2]);
    _mDir.subVectors(_mVB, _mVA).normalize();
    _mQuat.setFromUnitVectors(_mUpY, _mDir);
    const pts: Vec2[] = [
        [0, -radius * 1.35],
        [neckRadius * 1.12, -radius * 1.35],
        [neckRadius * 1.18, -radius * 0.82],
        [radius * 0.76, -radius * 0.52],
        [radius * 0.98, -radius * 0.14],
        [radius, radius * 0.22],
        [radius * 0.84, radius * 0.62],
        [radius * 0.48, radius * 0.88],
        [0, radius * 0.96],
    ];
    const raw = makeLathe(pts, radialSegments, { snapToLattice: false });
    raw.applyQuaternion(_mQuat);
    raw.translate(_mVB.x, _mVB.y, _mVB.z);
    return projectPrimitive(raw, uvBand, 9.0);
}

export function buildHelicalSpringZ(coilRadius: number, wireRadius: number, lengthZ: number, turns = 12): THREE.BufferGeometry {
    const safeTurns = Math.max(2, Math.min(18, Math.round(turns)));
    const safeCoilR = Math.max(0.001, coilRadius);
    const safeWireR = Math.max(0.0002, Math.min(wireRadius, safeCoilR * 0.48, Math.abs(lengthZ) / (safeTurns * 2.2)));
    const meanR = Math.max(safeWireR * 1.1, safeCoilR - safeWireR);
    const totalSteps = safeTurns * 4;
    const path: [number, number, number][] = [];
    for (let i = 0; i <= totalSteps; i++) {
        const u = i / totalSteps;
        const angle = u * safeTurns * Math.PI * 2;
        path.push([Math.cos(angle) * meanR, Math.sin(angle) * meanR, u * lengthZ]);
    }
    const raw = makeSweptTube(path, safeWireR, {
        tubularSegments: totalSteps,
        radialSegments: 5,
        closed: false,
        cad: { snapToLattice: false },
    });
    return projectPrimitive(raw, 0, Math.max(8, (safeTurns / Math.max(0.02, Math.abs(lengthZ))) * 0.35));
}

export interface LocalJointBounds {
    center: [number, number, number];
    size: [number, number, number];
}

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

export function measureJointAxisBounds(
    mesh: THREE.Object3D,
    pivot: THREE.Vector3,
    axis: THREE.Vector3,
): { min: number; max: number; span: number } {
    const unitAxis = axis.clone().normalize();
    const v = new THREE.Vector3();
    let min = Infinity, max = -Infinity;
    mesh.updateMatrixWorld(true);
    mesh.traverse((child) => {
        if (!(child instanceof THREE.Mesh) || !child.geometry) return;
        const pos = child.geometry.attributes.position;
        if (!pos) return;
        for (let i = 0; i < pos.count; i++) {
            const proj = v.fromBufferAttribute(pos, i).applyMatrix4(child.matrixWorld).sub(pivot).dot(unitAxis);
            if (proj < min) min = proj;
            if (proj > max) max = proj;
        }
    });
    if (!Number.isFinite(min) || !Number.isFinite(max)) return { min: 0, max: 0, span: 0 };
    return { min, max, span: max - min };
}
export function countBufferGeometryTriangles(geometry: THREE.BufferGeometry): number {
    return Math.floor((geometry.index?.count ?? geometry.getAttribute("position")?.count ?? 0) / 3);
}

export function countMeshTriangles(mesh: THREE.Mesh): number {
    return countBufferGeometryTriangles(mesh.geometry) * (mesh instanceof THREE.InstancedMesh ? mesh.count : 1);
}

export function countObjectTriangles(root: THREE.Object3D): number {
    for (let parent = root.parent; parent; parent = parent.parent) {
        if (!parent.visible) return 0;
    }
    let total = 0;
    root.traverseVisible((object) => {
        if (object instanceof THREE.Mesh) total += countMeshTriangles(object);
    });
    return total;
}
