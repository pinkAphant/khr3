import * as THREE from "three";
import type { KhrImplicitShape } from "@khr3/core";

export function boxMassProperties(
    size: [number, number, number],
    density: number,
): { mass: number; inertiaDiagonal: [number, number, number] } {
    if (![...size, density].every((n) => Number.isFinite(n) && n > 0)) {
        throw new RangeError("Dimensions and density must be finite and positive");
    }
    const [x, y, z] = size;
    const mass = x * y * z * density;
    const moment = (a: number, b: number) => (mass * (a * a + b * b)) / 12;
    return { mass, inertiaDiagonal: [moment(y, z), moment(x, z), moment(x, y)] };
}

function isWatertightClosedMesh(vertices: Float32Array, indices: Uint32Array | null, exactVertexKey = false): boolean {
    const triCount = indices ? Math.floor(indices.length / 3) : Math.floor(vertices.length / 9);
    if (triCount < 4) return false;
    const vCount = Math.floor(vertices.length / 3);
    if (vCount < 4) return false;
    const canonIds = new Int32Array(vCount);
    const seenVertex = new Map<string, number>();
    let nextCanon = 0;
    for (let i = 0; i < vCount; i++) {
        const vx = vertices[i * 3]!, vy = vertices[i * 3 + 1]!, vz = vertices[i * 3 + 2]!;
        if (!Number.isFinite(vx) || !Number.isFinite(vy) || !Number.isFinite(vz)) return false;
        const key = exactVertexKey ? `${vx},${vy},${vz}` : `${Math.round(vx * 1e5)},${Math.round(vy * 1e5)},${Math.round(vz * 1e5)}`;
        let cid = seenVertex.get(key);
        if (cid === undefined) {
            cid = nextCanon++;
            seenVertex.set(key, cid);
        }
        canonIds[i] = cid;
    }
    if (nextCanon < 4) return false;
    const directedCounts = new Map<string, number>();
    const undirectedCounts = new Map<string, number>();
    let validTris = 0;
    for (let t = 0; t < triCount; t++) {
        const i0 = indices ? indices[t * 3]! : t * 3;
        const i1 = indices ? indices[t * 3 + 1]! : t * 3 + 1;
        const i2 = indices ? indices[t * 3 + 2]! : t * 3 + 2;
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) return false;
        const a = canonIds[i0]!, b = canonIds[i1]!, c = canonIds[i2]!;
        if (a === b || b === c || c === a) continue;
        validTris++;
        for (const [u, v] of [[a, b], [b, c], [c, a]] as const) {
            const dirKey = `${u}:${v}`;
            const curDir = (directedCounts.get(dirKey) ?? 0) + 1;
            if (curDir > 1) return false;
            directedCounts.set(dirKey, curDir);
            const lo = u < v ? u : v, hi = u < v ? v : u;
            const undirKey = `${lo}:${hi}`;
            undirectedCounts.set(undirKey, (undirectedCounts.get(undirKey) ?? 0) + 1);
        }
    }
    if (validTris < 4 || undirectedCounts.size === 0) return false;
    for (const [undirKey, total] of undirectedCounts) {
        if (total !== 2) return false;
        const sep = undirKey.indexOf(":");
        const lo = undirKey.slice(0, sep), hi = undirKey.slice(sep + 1);
        if (directedCounts.get(`${lo}:${hi}`) !== 1 || directedCounts.get(`${hi}:${lo}`) !== 1) return false;
    }
    return true;
}

export function computeSignedGeometryVolume(geometry: THREE.BufferGeometry): number {
    const pos = geometry.getAttribute("position");
    if (!pos || pos.count < 3) return 0;
    const vCount = pos.count;
    const verts = new Float32Array(vCount * 3);
    let rx = 0, ry = 0, rz = 0;
    for (let i = 0; i < vCount; i++) {
        const vx = pos.getX(i), vy = pos.getY(i), vz = pos.getZ(i);
        verts[i * 3] = vx;
        verts[i * 3 + 1] = vy;
        verts[i * 3 + 2] = vz;
        rx += vx;
        ry += vy;
        rz += vz;
    }
    const idx = geometry.index ? Uint32Array.from(geometry.index.array as ArrayLike<number>) : null;
    if (!isWatertightClosedMesh(verts, idx, false)) return 0;
    rx /= vCount;
    ry /= vCount;
    rz /= vCount;
    const triCount = idx ? Math.floor(idx.length / 3) : Math.floor(vCount / 3);
    let vol6 = 0;
    for (let t = 0; t < triCount; t++) {
        const i0 = (idx ? idx[t * 3]! : t * 3) * 3;
        const i1 = (idx ? idx[t * 3 + 1]! : t * 3 + 1) * 3;
        const i2 = (idx ? idx[t * 3 + 2]! : t * 3 + 2) * 3;
        const ax = verts[i0]! - rx, ay = verts[i0 + 1]! - ry, az = verts[i0 + 2]! - rz;
        const bx = verts[i1]! - rx, by = verts[i1 + 1]! - ry, bz = verts[i1 + 2]! - rz;
        const cx = verts[i2]! - rx, cy = verts[i2 + 1]! - ry, cz = verts[i2 + 2]! - rz;
        vol6 += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
    }
    const signedVol = vol6 / 6;
    return Math.abs(signedVol) > 1e-9 ? signedVol : 0;
}

export interface MeshMassProperties {
    center: [number, number, number];
    massKg: number;
    volumeM3: number;
    areaM2: number;
    closedMeshCount: number;
    openMeshCount: number;
}

export interface MassIntegrationOptions {
    shellThicknessM?: number;
    densityKgPerM3?: number;
}

function isGeometryClosed(geometry: THREE.BufferGeometry): boolean {
    const pos = geometry.attributes.position as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) return false;
    const verts = new Float32Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) {
        verts[i * 3] = pos.getX(i);
        verts[i * 3 + 1] = pos.getY(i);
        verts[i * 3 + 2] = pos.getZ(i);
    }
    const idx = geometry.index ? Uint32Array.from(geometry.index.array as ArrayLike<number>) : null;
    return isWatertightClosedMesh(verts, idx, false);
}

function isVisibleUnder(node: THREE.Object3D, stopAt: THREE.Object3D): boolean {
    let cur: THREE.Object3D | null = node;
    while (cur) {
        if (!cur.visible) return false;
        if (cur === stopAt) break;
        cur = cur.parent;
    }
    return true;
}

export function integrateObjectMassProperties(
    obj: THREE.Object3D,
    root: THREE.Object3D,
    options: MassIntegrationOptions = {},
): MeshMassProperties | null {
    const shellThicknessM = options.shellThicknessM ?? 0.02;
    const densityKgPerM3 = options.densityKgPerM3 ?? 1;
    if (!Number.isFinite(shellThicknessM) || shellThicknessM <= 0) {
        throw new Error("integrateObjectMassProperties: shellThicknessM must be finite and positive");
    }
    if (!Number.isFinite(densityKgPerM3) || densityKgPerM3 <= 0) {
        throw new Error("integrateObjectMassProperties: densityKgPerM3 must be finite and positive");
    }
    root.updateWorldMatrix(true, true);
    const invRoot = root.matrixWorld.clone().invert();
    const relative = new THREE.Matrix4();
    const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
    const ab = new THREE.Vector3(), ac = new THREE.Vector3(), cross = new THREE.Vector3();
    let integratedMass = 0, volumeM3 = 0, areaM2 = 0, closedMeshCount = 0, openMeshCount = 0;
    const weightedCenter = new THREE.Vector3();

    obj.traverse((child) => {
        if (!(child instanceof THREE.Mesh) || !child.geometry || !isVisibleUnder(child, root)) return;
        const position = child.geometry.attributes.position as THREE.BufferAttribute | undefined;
        if (!position || position.count < 3) return;
        const index = child.geometry.index ?? null;
        const count = Math.floor((index?.count ?? position.count) / 3) * 3;
        if (count === 0) return;
        relative.multiplyMatrices(invRoot, child.matrixWorld);
        const closed = isGeometryClosed(child.geometry);
        let signedVolume6 = 0;
        const volumeMoment = new THREE.Vector3();
        let area = 0;
        const areaMoment = new THREE.Vector3();
        for (let i = 0; i < count; i += 3) {
            const ia = index ? index.getX(i) : i;
            const ib = index ? index.getX(i + 1) : i + 1;
            const ic = index ? index.getX(i + 2) : i + 2;
            for (const vertexIndex of [ia, ib, ic]) {
                if (!Number.isFinite(position.getX(vertexIndex)) || !Number.isFinite(position.getY(vertexIndex)) || !Number.isFinite(position.getZ(vertexIndex))) {
                    throw new Error(`integrateObjectMassProperties: mesh "${child.name || child.uuid}" has a non-finite vertex at index ${vertexIndex}`);
                }
            }
            a.fromBufferAttribute(position, ia).applyMatrix4(relative);
            b.fromBufferAttribute(position, ib).applyMatrix4(relative);
            c.fromBufferAttribute(position, ic).applyMatrix4(relative);
            cross.crossVectors(b, c);
            const tetra6 = a.dot(cross);
            signedVolume6 += tetra6;
            volumeMoment.x += (tetra6 * (a.x + b.x + c.x)) / 4;
            volumeMoment.y += (tetra6 * (a.y + b.y + c.y)) / 4;
            volumeMoment.z += (tetra6 * (a.z + b.z + c.z)) / 4;
            ab.subVectors(b, a);
            ac.subVectors(c, a);
            cross.crossVectors(ab, ac);
            const triangleArea = cross.length() * 0.5;
            area += triangleArea;
            areaMoment.x += (triangleArea * (a.x + b.x + c.x)) / 3;
            areaMoment.y += (triangleArea * (a.y + b.y + c.y)) / 3;
            areaMoment.z += (triangleArea * (a.z + b.z + c.z)) / 3;
        }
        const signedVolume = signedVolume6 / 6;
        areaM2 += area;
        const useSolid = closed && Math.abs(signedVolume) > 1e-12;
        const meshMass = useSolid ? Math.abs(signedVolume) * densityKgPerM3 : area * shellThicknessM * densityKgPerM3;
        if (!Number.isFinite(meshMass) || meshMass <= 1e-12) return;
        if (useSolid) {
            volumeM3 += Math.abs(signedVolume);
            closedMeshCount++;
            const solidMass = Math.abs(signedVolume) * densityKgPerM3;
            weightedCenter.x += solidMass * (volumeMoment.x / signedVolume6);
            weightedCenter.y += solidMass * (volumeMoment.y / signedVolume6);
            weightedCenter.z += solidMass * (volumeMoment.z / signedVolume6);
        } else {
            openMeshCount++;
            weightedCenter.addScaledVector(areaMoment, shellThicknessM * densityKgPerM3);
        }
        integratedMass += meshMass;
    });

    if (!Number.isFinite(integratedMass) || integratedMass <= 1e-12) return null;
    return {
        center: [weightedCenter.x / integratedMass, weightedCenter.y / integratedMass, weightedCenter.z / integratedMass],
        massKg: integratedMass,
        volumeM3,
        areaM2,
        closedMeshCount,
        openMeshCount,
    };
}

export function volumeCentroid(obj: THREE.Object3D, root: THREE.Object3D): [number, number, number] | null {
    return integrateObjectMassProperties(obj, root)?.center ?? null;
}

export interface TaperedCapsuleMassProps {
    volume: number;
    centerY: number;
    ixx: number;
    iyy: number;
}

export interface PrincipalMassProps extends TaperedCapsuleMassProps {
    izz: number;
}

interface SlabMoments {
    volume: number;
    centerY: number;
    jx: number;
    jy: number;
}

function sphericalCapSlab(hCap: number, q: number, poleSign: -1 | 1, sphereCenterY: number): SlabMoments {
    const denom = 3 * q + hCap;
    if (!(hCap > 0) || !(denom > 0)) return { volume: 0, centerY: sphereCenterY, jx: 0, jy: 0 };
    const h2 = hCap * hCap;
    const q2 = q * q;
    const volume = (Math.PI * h2 * denom) / 6;
    const centerY = sphereCenterY + (poleSign * 3 * q2) / (2 * denom);
    const jx = (Math.PI * h2 * hCap * (10 * q2 + 5 * q * hCap + h2)) / 120;
    const jy = (Math.PI * h2 * h2 * (10 * q2 + 8 * q * hCap + h2)) / (120 * denom);
    return { volume, centerY, jx, jy };
}

function conicalFrustumSlab(height: number, radiusBottom: number, radiusTop: number, midY: number): SlabMoments {
    const rb2 = radiusBottom * radiusBottom;
    const rt2 = radiusTop * radiusTop;
    const rSum2 = rb2 + radiusBottom * radiusTop + rt2;
    if (!(height > 0) || !(rSum2 > 0)) return { volume: 0, centerY: midY, jx: 0, jy: 0 };
    const volume = (Math.PI * height * rSum2) / 3;
    const centerY = midY + (height * (radiusTop - radiusBottom) * (radiusTop + radiusBottom)) / (4 * rSum2);
    const r4Sum = rb2 * rb2 + rb2 * radiusBottom * radiusTop + rb2 * rt2 + radiusBottom * rt2 * radiusTop + rt2 * rt2;
    const jx = (Math.PI * height * r4Sum) / 20;
    const jy =
        (Math.PI *
            height *
            height *
            height *
            (rb2 * rb2 + 4 * rb2 * radiusBottom * radiusTop + 10 * rb2 * rt2 + 4 * radiusBottom * rt2 * radiusTop + rt2 * rt2)) /
        (80 * rSum2);
    return { volume, centerY, jx, jy };
}

function taperedCapsuleSecondMoments(height: number, radiusBottom: number, radiusTop: number): SlabMoments {
    const halfH = height * 0.5;
    const dr = radiusBottom - radiusTop;
    const absDr = Math.abs(dr);
    if (height <= absDr) {
        const r = Math.max(radiusBottom, radiusTop);
        const volume = (4 / 3) * Math.PI * r * r * r;
        const centerY = radiusBottom >= radiusTop ? -halfH : halfH;
        const j = 0.2 * volume * r * r;
        return { volume, centerY, jx: j, jy: j };
    }
    const hPlus = height + dr;
    const hMinus = height - dr;
    const sinT = dr / height;
    const cosT = Math.sqrt(hMinus * hPlus) / height;
    const frustumLen = (hMinus * hPlus) / height;
    const frustumMidY = 0.5 * (radiusBottom + radiusTop) * sinT;

    const bot = radiusBottom > 0 ? sphericalCapSlab((radiusBottom * hPlus) / height, (radiusBottom * hMinus) / height, -1, -halfH) : undefined;
    const mid = frustumLen > 0 ? conicalFrustumSlab(frustumLen, radiusBottom * cosT, radiusTop * cosT, frustumMidY) : undefined;
    const top = radiusTop > 0 ? sphericalCapSlab((radiusTop * hMinus) / height, (radiusTop * hPlus) / height, 1, halfH) : undefined;

    let volume = 0;
    let weightedY = 0;
    let jx = 0;
    for (const s of [bot, mid, top]) {
        if (!s) continue;
        volume += s.volume;
        weightedY += s.volume * s.centerY;
        jx += s.jx;
    }
    const centerY = volume > 0 ? weightedY / volume : 0;
    let jy = 0;
    for (const s of [bot, mid, top]) {
        if (!s) continue;
        const dy = s.centerY - centerY;
        jy += s.jy + s.volume * dy * dy;
    }
    return { volume, centerY, jx, jy };
}

export function taperedCapsuleMassProperties(height: number, radiusBottom: number, radiusTop: number): TaperedCapsuleMassProps {
    const { volume, centerY, jx, jy } = taperedCapsuleSecondMoments(height, radiusBottom, radiusTop);
    return { volume, centerY, ixx: jy + jx, iyy: 2 * jx };
}

export function taperedCylinderMassProperties(height: number, radiusBottom: number, radiusTop: number): TaperedCapsuleMassProps {
    const { volume, centerY, jx, jy } = conicalFrustumSlab(height, radiusBottom, radiusTop, 0);
    return { volume, centerY, ixx: jy + jx, iyy: 2 * jx };
}

export function roundHullMassProperties(
    shape: Extract<KhrImplicitShape, { type: "sphere" | "capsule" | "cylinder" }>,
    sx = 1,
    sy = 1,
    sz = 1,
): PrincipalMassProps {
    const ax = Math.abs(sx), ay = Math.abs(sy), az = Math.abs(sz);
    if (shape.type === "sphere") {
        const a = ax * shape.radius, b = ay * shape.radius, c = az * shape.radius;
        const volume = (4 / 3) * Math.PI * a * b * c;
        const k = 0.2 * volume;
        return { volume, centerY: 0, ixx: k * (b * b + c * c), iyy: k * (a * a + c * c), izz: k * (a * a + b * b) };
    }
    const base =
        shape.type === "cylinder"
            ? conicalFrustumSlab(shape.height, shape.radiusBottom, shape.radiusTop, 0)
            : taperedCapsuleSecondMoments(shape.height, shape.radiusBottom, shape.radiusTop);
    const det = ax * ay * az;
    const jx = det * ax * ax * base.jx;
    const jy = det * ay * ay * base.jy;
    const jz = det * az * az * base.jx;
    return { volume: det * base.volume, centerY: ay * base.centerY, ixx: jy + jz, iyy: jx + jz, izz: jy + jx };
}

export type TaperedCapsuleParts =
    | { kind: "ball"; radius: number; y: number; massProps: TaperedCapsuleMassProps }
    | { kind: "capsule"; halfHeight: number; radius: number; massProps: TaperedCapsuleMassProps }
    | {
          kind: "tapered";
          ball: { radius: number; y: number };
          cone: { halfHeight: number; baseRadius: number; borderRadius: number; y: number; flipX: boolean };
          massProps: TaperedCapsuleMassProps;
      };

export function decomposeTaperedCapsule(height: number, radiusBottom: number, radiusTop: number): TaperedCapsuleParts {
    const halfH = height * 0.5;
    const dr = radiusBottom - radiusTop;
    const massProps = taperedCapsuleMassProperties(height, radiusBottom, radiusTop);
    if (Math.abs(dr) <= 1e-6 * Math.max(radiusBottom, radiusTop)) {
        return { kind: "capsule", halfHeight: halfH, radius: (radiusBottom + radiusTop) * 0.5, massProps };
    }
    if (height <= Math.abs(dr)) {
        return radiusBottom >= radiusTop
            ? { kind: "ball", radius: radiusBottom, y: -halfH, massProps }
            : { kind: "ball", radius: radiusTop, y: halfH, massProps };
    }
    const bottomBigger = radiusBottom > radiusTop;
    const rBig = bottomBigger ? radiusBottom : radiusTop;
    const rSmall = bottomBigger ? radiusTop : radiusBottom;
    const dR = rBig - rSmall;
    const cosT = Math.sqrt(Math.max(0, (height - dR) * (height + dR))) / height;
    const halfHCore = ((height - dR) * (height + dR)) / (2 * height);
    const rCore = dR * cosT;
    return {
        kind: "tapered",
        ball: { radius: rBig, y: bottomBigger ? -halfH : halfH },
        cone: {
            halfHeight: halfHCore,
            baseRadius: rCore,
            borderRadius: rSmall,
            y: bottomBigger ? halfH - halfHCore : -halfH + halfHCore,
            flipX: !bottomBigger,
        },
        massProps,
    };
}

/**
 * Preserve each stock assembly's mass budget as an effective density.
 * CAD integrates closed solids by volume and thin skins by area. If a
 * change in tessellation switches the closure test, compare like surfaces.
 */
export function recipeMassKg(stockKg: number, stock: THREE.Object3D, edited: THREE.Object3D): number {
    const reference = integrateObjectMassProperties(stock, stock);
    const current = integrateObjectMassProperties(edited, edited);
    if (!reference || !current) return stockKg;
    if (
        reference.closedMeshCount !== current.closedMeshCount ||
        reference.openMeshCount !== current.openMeshCount
    ) {
        return (stockKg * current.areaM2) / reference.areaM2;
    }
    const density = stockKg / reference.massKg;
    return density * current.massKg;
}

/** Root-local stock dimensions and signed volumes of visible meshes. Inward
 * faces remain in the report but do not contribute positive material. */
export function measureStock(root: THREE.Object3D, density: (mesh: THREE.Mesh) => number) {
    root.updateWorldMatrix(true, true);
    const inverse = root.matrixWorld.clone().invert();
    const relative = new THREE.Matrix4(), point = new THREE.Vector3();
    const bounds = new THREE.Box3();
    const meshVolumes: { name: string; signedVolumeM3: number; densityKgM3: number }[] = [];
    let volumeM3 = 0, massKg = 0;
    root.traverseVisible(mesh => {
        if (!(mesh instanceof THREE.Mesh) || !mesh.geometry) return;
        const positions = mesh.geometry.getAttribute("position");
        if (!positions?.count) return;
        relative.multiplyMatrices(inverse, mesh.matrixWorld);
        for (let i = 0; i < positions.count; i++) {
            bounds.expandByPoint(point.fromBufferAttribute(positions, i).applyMatrix4(relative));
        }
        const signedVolumeM3 = computeSignedGeometryVolume(mesh.geometry) * relative.determinant();
        const densityKgM3 = density(mesh);
        if (!(densityKgM3 >= 0 && Number.isFinite(densityKgM3))) throw new RangeError("Invalid material density");
        meshVolumes.push({ name: mesh.name || "UnnamedMesh", signedVolumeM3, densityKgM3 });
        if (densityKgM3 > 0 && signedVolumeM3 > 0) {
            volumeM3 += signedVolumeM3;
            massKg += signedVolumeM3 * densityKgM3;
        }
    });
    return { bounds, volumeM3, massKg, meshVolumes };
}
