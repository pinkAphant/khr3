import type { KhrSchemaShape } from "./schema.js";
import * as THREE from "three";
import { zlibSync } from "three/examples/jsm/libs/fflate.module.js";
import * as WebGLTextureUtils from "three/examples/jsm/utils/WebGLTextureUtils.js";
import { GLTFExporter, type GLTFExporterOptions } from "three/examples/jsm/exporters/GLTFExporter.js";
import { readUnitQuat, readFiniteVec3 } from "./inertia.js";
import { bytesToBase64, decodeMotion, ensureHeadlessFileReader, type MutableGltfJson, packJsonToGlb, patchGlbJsonChunk } from "./glb.js";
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

function normalizeJointAxis(axis: unknown, kind: string, nodeName: string): { primary: 0 | 1 | 2; unit: [number, number, number] } {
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

interface DataTextureImageLike {
    data: Uint8Array | Uint8ClampedArray | Float32Array | ArrayLike<number>;
    width: number;
    height: number;
}

function isDataTextureImage(image: unknown): image is DataTextureImageLike {
    return isObj(image) &&
        image.data !== undefined &&
        image.data !== null &&
        typeof image.width === "number" &&
        Number.isInteger(image.width) &&
        image.width > 0 &&
        typeof image.height === "number" &&
        Number.isInteger(image.height) &&
        image.height > 0;
}

function hasValidTextureImage(tex: THREE.Texture): boolean {
    const img = tex.image as unknown;
    if (!img)
        return false;
    if (isObj(img) && "data" in img)
        return isDataTextureImage(img);
    return true;
}

function extractRgba8FromDataImage(
    image: DataTextureImageLike,
    format: number,
    maxTextureSize: number,
): { rgba: Uint8Array; width: number; height: number } {
    const srcW = image.width;
    const srcH = image.height;
    const src = image.data;
    const pixelCount = srcW * srcH;
    const channels = src.length === pixelCount * 4
        ? 4
        : src.length === pixelCount * 3
            ? 3
            : src.length === pixelCount * 2
                ? 2
                : src.length === pixelCount
                    ? 1
                    : (format === THREE.RGBAFormat ? 4 : format === THREE.RGFormat ? 2 : 1);
    const isFloat = src instanceof Float32Array;
    const toByte = (v: number): number => {
        if (isFloat)
            return Math.max(0, Math.min(255, Math.round(v * 255)));
        return Math.max(0, Math.min(255, Math.round(v)));
    };

    const dstW = Number.isFinite(maxTextureSize) ? Math.min(srcW, Math.max(1, Math.floor(maxTextureSize))) : srcW;
    const dstH = Number.isFinite(maxTextureSize) ? Math.min(srcH, Math.max(1, Math.floor(maxTextureSize))) : srcH;

    if (dstW === srcW && dstH === srcH && channels === 4 && (src instanceof Uint8Array || src instanceof Uint8ClampedArray)) {
        return { rgba: src instanceof Uint8Array ? src : new Uint8Array(src.buffer, src.byteOffset, src.byteLength), width: dstW, height: dstH };
    }

    const out = new Uint8Array(dstW * dstH * 4);
    for (let y = 0; y < dstH; y++) {
        const sy = dstH === srcH ? y : Math.min(srcH - 1, Math.floor((y * srcH) / dstH));
        for (let x = 0; x < dstW; x++) {
            const sx = dstW === srcW ? x : Math.min(srcW - 1, Math.floor((x * srcW) / dstW));
            const sIdx = (sy * srcW + sx) * channels;
            const dIdx = (y * dstW + x) * 4;
            if (channels === 4) {
                out[dIdx] = toByte(src[sIdx]);
                out[dIdx + 1] = toByte(src[sIdx + 1]);
                out[dIdx + 2] = toByte(src[sIdx + 2]);
                out[dIdx + 3] = toByte(src[sIdx + 3]);
            }
            else if (channels === 3) {
                out[dIdx] = toByte(src[sIdx]);
                out[dIdx + 1] = toByte(src[sIdx + 1]);
                out[dIdx + 2] = toByte(src[sIdx + 2]);
                out[dIdx + 3] = 255;
            }
            else if (channels === 2) {
                out[dIdx] = toByte(src[sIdx]);
                out[dIdx + 1] = toByte(src[sIdx + 1]);
                out[dIdx + 2] = 0;
                out[dIdx + 3] = 255;
            }
            else {
                const v = toByte(src[sIdx]);
                out[dIdx] = v;
                out[dIdx + 1] = v;
                out[dIdx + 2] = v;
                out[dIdx + 3] = 255;
            }
        }
    }
    return { rgba: out, width: dstW, height: dstH };
}

function srgbByteToLinearByte(byteVal: number): number {
    const c = byteVal / 255;
    const lin = c < 0.04045 ? c * 0.0773993808 : Math.pow(c * 0.9478672986 + 0.0521327014, 2.4);
    return Math.max(0, Math.min(255, Math.round(lin * 255)));
}

interface GltfWriterLike {
    options: { binary?: boolean; maxTextureSize?: number };
    byteOffset: number;
    json: {
        images?: Array<Record<string, unknown>>;
        bufferViews?: Array<Record<string, unknown>>;
    };
    cache: { images: Map<unknown, Record<string, number>> };
    processBuffer: (buffer: ArrayBuffer) => number;
    processImage: (image: unknown, format: number, flipY: boolean, mimeType?: string) => number;
    buildMetalRoughTextureAsync: (metalnessMap: THREE.Texture | null, roughnessMap: THREE.Texture | null) => Promise<THREE.Texture>;
}

function registerHeadlessDataTexturePlugin(exporter: GLTFExporter): void {
    exporter.register((writerUnknown) => {
        const writer = writerUnknown as unknown as GltfWriterLike;
        const origProcessImage = writer.processImage.bind(writer);
        const origBuildMetalRough = writer.buildMetalRoughTextureAsync.bind(writer);

        writer.processImage = (image: unknown, format: number, flipY: boolean, mimeType = "image/png"): number => {
            const shouldEncodeHeadless = isDataTextureImage(image) &&
                (typeof document === "undefined" || typeof ImageData === "undefined" || mimeType === "image/png");
            if (!shouldEncodeHeadless)
                return origProcessImage(image, format, flipY, mimeType);

            let cachedImages = writer.cache.images.get(image);
            if (!cachedImages) {
                cachedImages = {};
                writer.cache.images.set(image, cachedImages);
            }
            const outMime = "image/png";
            const key = `${outMime}:flipY/${String(Boolean(flipY))}`;
            if (cachedImages[key] !== undefined)
                return cachedImages[key];

            const maxSize = writer.options.maxTextureSize ?? Infinity;
            const { rgba, width, height } = extractRgba8FromDataImage(image, format, maxSize);
            const pngBytes = encodeRgba8ToPng(rgba, width, height, Boolean(flipY));

            if (!writer.json.images)
                writer.json.images = [];
            const imageDef: Record<string, unknown> = { mimeType: outMime };
            if (writer.options.binary === true) {
                if (!writer.json.bufferViews)
                    writer.json.bufferViews = [];
                const paddedLen = (pngBytes.byteLength + 3) & ~3;
                const paddedBuf = new ArrayBuffer(paddedLen);
                new Uint8Array(paddedBuf).set(pngBytes);
                const bufferViewDef = {
                    buffer: writer.processBuffer(paddedBuf),
                    byteOffset: writer.byteOffset,
                    byteLength: pngBytes.byteLength,
                };
                writer.byteOffset += paddedLen;
                imageDef.bufferView = writer.json.bufferViews.push(bufferViewDef) - 1;
            }
            else {
                imageDef.uri = `data:${outMime};base64,${bytesToBase64(pngBytes)}`;
            }
            const index = writer.json.images.push(imageDef) - 1;
            cachedImages[key] = index;
            return index;
        };

        writer.buildMetalRoughTextureAsync = async (
            metalnessMap: THREE.Texture | null,
            roughnessMap: THREE.Texture | null,
        ): Promise<THREE.Texture> => {
            if (metalnessMap === roughnessMap && metalnessMap)
                return metalnessMap;
            const mIsData = Boolean(metalnessMap && isDataTextureImage(metalnessMap.image));
            const rIsData = Boolean(roughnessMap && isDataTextureImage(roughnessMap.image));
            if ((!metalnessMap || mIsData) && (!roughnessMap || rIsData) && (mIsData || rIsData)) {
                const mImg = mIsData ? extractRgba8FromDataImage(metalnessMap!.image as DataTextureImageLike, metalnessMap!.format, Infinity) : null;
                const rImg = rIsData ? extractRgba8FromDataImage(roughnessMap!.image as DataTextureImageLike, roughnessMap!.format, Infinity) : null;
                const width = Math.max(mImg?.width ?? 0, rImg?.width ?? 0);
                const height = Math.max(mImg?.height ?? 0, rImg?.height ?? 0);
                const composite = new Uint8Array(width * height * 4);
                for (let i = 0; i < composite.length; i += 4) {
                    composite[i] = 0;
                    composite[i + 1] = 255;
                    composite[i + 2] = 255;
                    composite[i + 3] = 255;
                }
                if (mImg && metalnessMap) {
                    const srgb = metalnessMap.colorSpace === THREE.SRGBColorSpace;
                    const flip = metalnessMap.flipY;
                    for (let y = 0; y < height; y++) {
                        const syRaw = height === mImg.height ? y : Math.min(mImg.height - 1, Math.floor((y * mImg.height) / height));
                        const sy = flip ? mImg.height - 1 - syRaw : syRaw;
                        for (let x = 0; x < width; x++) {
                            const sx = width === mImg.width ? x : Math.min(mImg.width - 1, Math.floor((x * mImg.width) / width));
                            const val = mImg.rgba[(sy * mImg.width + sx) * 4 + 2];
                            composite[(y * width + x) * 4 + 2] = srgb ? srgbByteToLinearByte(val) : val;
                        }
                    }
                }
                if (rImg && roughnessMap) {
                    const srgb = roughnessMap.colorSpace === THREE.SRGBColorSpace;
                    const flip = roughnessMap.flipY;
                    for (let y = 0; y < height; y++) {
                        const syRaw = height === rImg.height ? y : Math.min(rImg.height - 1, Math.floor((y * rImg.height) / height));
                        const sy = flip ? rImg.height - 1 - syRaw : syRaw;
                        for (let x = 0; x < width; x++) {
                            const sx = width === rImg.width ? x : Math.min(rImg.width - 1, Math.floor((x * rImg.width) / width));
                            const val = rImg.rgba[(sy * rImg.width + sx) * 4 + 1];
                            composite[(y * width + x) * 4 + 1] = srgb ? srgbByteToLinearByte(val) : val;
                        }
                    }
                }
                const reference = (metalnessMap || roughnessMap)!;
                const outTex = new THREE.DataTexture(composite, width, height, THREE.RGBAFormat);
                outTex.name = reference.name;
                outTex.channel = reference.channel;
                outTex.wrapS = reference.wrapS;
                outTex.wrapT = reference.wrapT;
                outTex.magFilter = reference.magFilter;
                outTex.minFilter = reference.minFilter;
                outTex.offset.copy(reference.offset);
                outTex.repeat.copy(reference.repeat);
                outTex.rotation = reference.rotation;
                outTex.colorSpace = THREE.NoColorSpace;
                outTex.flipY = false;
                outTex.needsUpdate = true;
                return outTex;
            }
            return origBuildMetalRough(metalnessMap, roughnessMap);
        };

        return {};
    });
}

/**
 * Replaces meshes' material references with shallow material clones ONLY when an unloaded headless Texture
 * (`!tex.image`) is present, keeping loaded `DataTexture` maps and live WebGL materials untouched.
 */
function isolateUnloadedTextures(root: THREE.Object3D): Array<{ mesh: THREE.Mesh; origMat: THREE.Material | THREE.Material[]; clones: THREE.Material[] }> {
    const swaps: Array<{ mesh: THREE.Mesh; origMat: THREE.Material | THREE.Material[]; clones: THREE.Material[] }> = [];
    const clonedByMat = new Map<THREE.Material, THREE.Material>();

    const sanitizeMat = (mat: THREE.Material): THREE.Material => {
        const cached = clonedByMat.get(mat);
        if (cached)
            return cached;
        const rec = mat as unknown as Record<string, unknown>;
        let hasUnloaded = false;
        for (const slot of Object.keys(rec)) {
            const val = rec[slot];
            if (val && typeof val === "object" && (val as { isTexture?: boolean }).isTexture && !hasValidTextureImage(val as THREE.Texture)) {
                hasUnloaded = true;
                break;
            }
        }
        if (!hasUnloaded)
            return mat;
        const clone = mat.clone();
        const cloneRec = clone as unknown as Record<string, unknown>;
        for (const slot of Object.keys(cloneRec)) {
            const val = cloneRec[slot];
            if (val && typeof val === "object" && (val as { isTexture?: boolean }).isTexture && !hasValidTextureImage(val as THREE.Texture)) {
                cloneRec[slot] = null;
            }
        }
        clonedByMat.set(mat, clone);
        return clone;
    };

    root.traverse((obj) => {
        const mesh = obj as THREE.Mesh;
        if (!mesh.isMesh || !mesh.material)
            return;
        if (Array.isArray(mesh.material)) {
            const next = mesh.material.map(sanitizeMat);
            if (next.some((m, idx) => m !== (mesh.material as THREE.Material[])[idx])) {
                swaps.push({ mesh, origMat: mesh.material, clones: next.filter((m, idx) => m !== (mesh.material as THREE.Material[])[idx]) });
                mesh.material = next;
            }
        }
        else {
            const next = sanitizeMat(mesh.material);
            if (next !== mesh.material) {
                swaps.push({ mesh, origMat: mesh.material, clones: [next] });
                mesh.material = next;
            }
        }
    });
    return swaps;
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
    registerHeadlessDataTexturePlugin(exporter);
    // KTX2 textures are block-compressed on load. The exporter draws them back to pixels to write them.
    if (typeof document !== "undefined") exporter.setTextureUtils(WebGLTextureUtils);
    const swaps = isolateUnloadedTextures(exportRoot);
    try {
        const res = await exporter.parseAsync(exportRoot, { ...options, binary: true });
        return res instanceof ArrayBuffer ? res : packJsonToGlb(res);
    }
    finally {
        for (const s of swaps) {
            s.mesh.material = s.origMat;
            for (const c of s.clones)
                c.dispose();
        }
    }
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

const PNG_CRC32_TABLE = (() => {
    const table = new Uint32Array(256);
    for (let n = 0; n < 256; n++) {
        let c = n;
        for (let k = 0; k < 8; k++) {
            c = (c & 1) !== 0 ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
        }
        table[n] = c >>> 0;
    }
    return table;
})();

function crc32Bytes(type: Uint8Array, data: Uint8Array): number {
    let c = 0xffffffff;
    for (let i = 0; i < type.length; i++)
        c = PNG_CRC32_TABLE[(c ^ type[i]) & 0xff] ^ (c >>> 8);
    for (let i = 0; i < data.length; i++)
        c = PNG_CRC32_TABLE[(c ^ data[i]) & 0xff] ^ (c >>> 8);
    return (c ^ 0xffffffff) >>> 0;
}

function writePngChunk(out: Uint8Array, offset: number, typeAscii: string, data: Uint8Array): number {
    const dv = new DataView(out.buffer, out.byteOffset, out.byteLength);
    dv.setUint32(offset, data.length, false);
    const type = new Uint8Array(4);
    for (let i = 0; i < 4; i++) {
        type[i] = typeAscii.charCodeAt(i);
        out[offset + 4 + i] = type[i];
    }
    out.set(data, offset + 8);
    dv.setUint32(offset + 8 + data.length, crc32Bytes(type, data), false);
    return offset + 12 + data.length;
}

/** Encodes raw RGBA8 pixel rows into a valid compressed PNG byte buffer using Three's `fflate.zlibSync`. */
export function encodeRgba8ToPng(
    rgba: Uint8Array | Uint8ClampedArray,
    width: number,
    height: number,
    flipY = false,
): Uint8Array {
    if (!Number.isInteger(width) || width <= 0 || !Number.isInteger(height) || height <= 0) {
        throw new KhrValidationError(`encodeRgba8ToPng: invalid dimensions ${width}x${height}`);
    }
    if (typeof flipY !== "boolean") {
        throw new KhrValidationError("encodeRgba8ToPng: flipY must be a boolean");
    }
    const expectedBytes = width * height * 4;
    if (rgba.byteLength !== expectedBytes) {
        throw new KhrValidationError(`encodeRgba8ToPng: expected ${expectedBytes} RGBA bytes, got ${rgba.byteLength}`);
    }

    const rowStride = width * 4;
    const raw = new Uint8Array(height * (1 + rowStride));
    for (let y = 0; y < height; y++) {
        const srcY = flipY ? height - 1 - y : y;
        const dstOffset = y * (1 + rowStride);
        const row = rgba.subarray(srcY * rowStride, (srcY + 1) * rowStride);
        raw[dstOffset] = 1;
        for (let i = 0; i < rowStride; i++) {
            raw[dstOffset + 1 + i] = (row[i]! - (i >= 4 ? row[i - 4]! : 0)) & 0xff;
        }
    }

    const idatData = zlibSync(raw);

    const ihdrData = new Uint8Array(13);
    const ihdrDv = new DataView(ihdrData.buffer);
    ihdrDv.setUint32(0, width, false);
    ihdrDv.setUint32(4, height, false);
    ihdrData[8] = 8;
    ihdrData[9] = 6;
    ihdrData[10] = 0;
    ihdrData[11] = 0;
    ihdrData[12] = 0;

    const totalSize = 8 + (12 + 13) + (12 + idatData.length) + 12;
    const png = new Uint8Array(totalSize);
    png.set([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a], 0);
    let pos = 8;
    pos = writePngChunk(png, pos, "IHDR", ihdrData);
    pos = writePngChunk(png, pos, "IDAT", idatData);
    writePngChunk(png, pos, "IEND", new Uint8Array(0));
    return png;
}
