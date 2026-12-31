import * as THREE from "three";
import { isObj } from "./glb.js";
import { bytesToBase64 } from "./fileReader.js";
import { GLTFExporter } from "three/examples/jsm/exporters/GLTFExporter.js";
import { KhrValidationError } from "./schema.js";

const PNG_CRC32_TABLE = (() => {
    const table = new Uint32Array(256);
    for (let n = 0; n < 256; n++) {
        let c = n;
        for (let k = 0; k < 8; k++) c = (c & 1) !== 0 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
        table[n] = c >>> 0;
    }
    return table;
})();

function crc32Bytes(type: Uint8Array, data: Uint8Array): number {
    let c = 0xffffffff;
    for (let i = 0; i < type.length; i++) c = PNG_CRC32_TABLE[(c ^ type[i]!) & 0xff]! ^ (c >>> 8);
    for (let i = 0; i < data.length; i++) c = PNG_CRC32_TABLE[(c ^ data[i]!) & 0xff]! ^ (c >>> 8);
    return (c ^ 0xffffffff) >>> 0;
}

function adler32Bytes(data: Uint8Array): number {
    let s1 = 1;
    let s2 = 0;
    const MOD = 65521;
    for (let i = 0; i < data.length; i++) {
        s1 = (s1 + data[i]!) % MOD;
        s2 = (s2 + s1) % MOD;
    }
    return ((s2 << 16) | s1) >>> 0;
}

function writePngChunk(out: Uint8Array, offset: number, typeAscii: string, data: Uint8Array): number {
    const dv = new DataView(out.buffer, out.byteOffset, out.byteLength);
    dv.setUint32(offset, data.length, false);
    const type = new Uint8Array(4);
    for (let i = 0; i < 4; i++) {
        type[i] = typeAscii.charCodeAt(i);
        out[offset + 4 + i] = type[i]!;
    }
    out.set(data, offset + 8);
    dv.setUint32(offset + 8 + data.length, crc32Bytes(type, data), false);
    return offset + 12 + data.length;
}

export function encodeRgba8ToPng(
    rgba: Uint8Array | Uint8ClampedArray,
    width: number,
    height: number,
    flipY = false,
): Uint8Array {
    if (!Number.isInteger(width) || width <= 0 || !Number.isInteger(height) || height <= 0) {
        throw new KhrValidationError(`encodeRgba8ToPng: invalid dimensions ${width}x${height}`);
    }
    const expectedBytes = width * height * 4;
    if (rgba.byteLength !== expectedBytes) {
        throw new KhrValidationError(`encodeRgba8ToPng: expected ${expectedBytes} RGBA bytes, got ${rgba.byteLength}`);
    }
    const rowStride = width * 4;
    const rawLen = height * (1 + rowStride);
    const raw = new Uint8Array(rawLen);
    for (let y = 0; y < height; y++) {
        const srcY = flipY ? height - 1 - y : y;
        const dstOffset = y * (1 + rowStride);
        raw[dstOffset] = 0;
        raw.set(rgba.subarray(srcY * rowStride, (srcY + 1) * rowStride), dstOffset + 1);
    }
    const maxBlock = 65535;
    const blockCount = Math.max(1, Math.ceil(rawLen / maxBlock));
    const zlibLen = 2 + blockCount * 5 + rawLen + 4;
    const idatData = new Uint8Array(zlibLen);
    idatData[0] = 0x78;
    idatData[1] = 0x01;
    let zPos = 2;
    let rPos = 0;
    for (let b = 0; b < blockCount; b++) {
        const len = Math.min(maxBlock, rawLen - rPos);
        const isFinal = b === blockCount - 1;
        idatData[zPos] = isFinal ? 0x01 : 0x00;
        idatData[zPos + 1] = len & 0xff;
        idatData[zPos + 2] = (len >>> 8) & 0xff;
        const nlen = ~len & 0xffff;
        idatData[zPos + 3] = nlen & 0xff;
        idatData[zPos + 4] = (nlen >>> 8) & 0xff;
        idatData.set(raw.subarray(rPos, rPos + len), zPos + 5);
        zPos += 5 + len;
        rPos += len;
    }
    new DataView(idatData.buffer, idatData.byteOffset, idatData.byteLength).setUint32(zPos, adler32Bytes(raw), false);
    const ihdrData = new Uint8Array(13);
    const ihdrDv = new DataView(ihdrData.buffer);
    ihdrDv.setUint32(0, width, false);
    ihdrDv.setUint32(4, height, false);
    ihdrData[8] = 8;
    ihdrData[9] = 6;
    const totalSize = 8 + (12 + 13) + (12 + idatData.length) + 12;
    const png = new Uint8Array(totalSize);
    png.set([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a], 0);
    let pos = 8;
    pos = writePngChunk(png, pos, "IHDR", ihdrData);
    pos = writePngChunk(png, pos, "IDAT", idatData);
    writePngChunk(png, pos, "IEND", new Uint8Array(0));
    return png;
}

interface DataTextureImageLike {
    data: Uint8Array | Uint8ClampedArray | Float32Array | ArrayLike<number>;
    width: number;
    height: number;
}

function isDataTextureImage(image: unknown): image is DataTextureImageLike {
    return (
        isObj(image) &&
        image.data !== undefined &&
        image.data !== null &&
        typeof image.width === "number" &&
        Number.isInteger(image.width) &&
        image.width > 0 &&
        typeof image.height === "number" &&
        Number.isInteger(image.height) &&
        image.height > 0
    );
}

function hasValidTextureImage(tex: THREE.Texture): boolean {
    const img = tex.image as unknown;
    if (!img) return false;
    if (isObj(img) && "data" in img) return isDataTextureImage(img);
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
    const channels =
        src.length === pixelCount * 4
            ? 4
            : src.length === pixelCount * 3
              ? 3
              : src.length === pixelCount * 2
                ? 2
                : src.length === pixelCount
                  ? 1
                  : format === THREE.RGBAFormat
                    ? 4
                    : format === THREE.RGFormat
                      ? 2
                      : 1;
    const isFloat = src instanceof Float32Array;
    const toByte = (v: number): number => Math.max(0, Math.min(255, Math.round(isFloat ? v * 255 : v)));
    const dstW = Number.isFinite(maxTextureSize) ? Math.min(srcW, Math.max(1, Math.floor(maxTextureSize))) : srcW;
    const dstH = Number.isFinite(maxTextureSize) ? Math.min(srcH, Math.max(1, Math.floor(maxTextureSize))) : srcH;
    if (dstW === srcW && dstH === srcH && channels === 4 && (src instanceof Uint8Array || src instanceof Uint8ClampedArray)) {
        return {
            rgba: src instanceof Uint8Array ? src : new Uint8Array(src.buffer, src.byteOffset, src.byteLength),
            width: dstW,
            height: dstH,
        };
    }
    const out = new Uint8Array(dstW * dstH * 4);
    for (let y = 0; y < dstH; y++) {
        const sy = dstH === srcH ? y : Math.min(srcH - 1, Math.floor((y * srcH) / dstH));
        for (let x = 0; x < dstW; x++) {
            const sx = dstW === srcW ? x : Math.min(srcW - 1, Math.floor((x * srcW) / dstW));
            const sIdx = (sy * srcW + sx) * channels;
            const dIdx = (y * dstW + x) * 4;
            if (channels === 4) {
                out[dIdx] = toByte(src[sIdx]!);
                out[dIdx + 1] = toByte(src[sIdx + 1]!);
                out[dIdx + 2] = toByte(src[sIdx + 2]!);
                out[dIdx + 3] = toByte(src[sIdx + 3]!);
            } else if (channels === 3) {
                out[dIdx] = toByte(src[sIdx]!);
                out[dIdx + 1] = toByte(src[sIdx + 1]!);
                out[dIdx + 2] = toByte(src[sIdx + 2]!);
                out[dIdx + 3] = 255;
            } else if (channels === 2) {
                out[dIdx] = toByte(src[sIdx]!);
                out[dIdx + 1] = toByte(src[sIdx + 1]!);
                out[dIdx + 2] = 0;
                out[dIdx + 3] = 255;
            } else {
                const v = toByte(src[sIdx]!);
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

export function registerHeadlessDataTexturePlugin(exporter: GLTFExporter): void {
    exporter.register((writerUnknown) => {
        const writer = writerUnknown as unknown as GltfWriterLike;
        const origProcessImage = writer.processImage.bind(writer);
        const origBuildMetalRough = writer.buildMetalRoughTextureAsync.bind(writer);

        writer.processImage = (image: unknown, format: number, flipY: boolean, mimeType = "image/png"): number => {
            const shouldEncodeHeadless =
                isDataTextureImage(image) && (typeof document === "undefined" || typeof ImageData === "undefined" || mimeType === "image/png");
            if (!shouldEncodeHeadless) return origProcessImage(image, format, flipY, mimeType);

            let cachedImages = writer.cache.images.get(image);
            if (!cachedImages) {
                cachedImages = {};
                writer.cache.images.set(image, cachedImages);
            }
            const outMime = "image/png";
            const key = `${outMime}:flipY/${String(Boolean(flipY))}`;
            if (cachedImages[key] !== undefined) return cachedImages[key]!;

            const maxSize = writer.options.maxTextureSize ?? Infinity;
            const { rgba, width, height } = extractRgba8FromDataImage(image, format, maxSize);
            const pngBytes = encodeRgba8ToPng(rgba, width, height, Boolean(flipY));

            if (!writer.json.images) writer.json.images = [];
            const imageDef: Record<string, unknown> = { mimeType: outMime };
            if (writer.options.binary === true) {
                if (!writer.json.bufferViews) writer.json.bufferViews = [];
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
            } else {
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
            if (metalnessMap === roughnessMap && metalnessMap) return metalnessMap;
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
                            const val = mImg.rgba[(sy * mImg.width + sx) * 4 + 2]!;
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
                            const val = rImg.rgba[(sy * rImg.width + sx) * 4 + 1]!;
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

export function isolateUnloadedTextures(root: THREE.Object3D): Array<{ mesh: THREE.Mesh; origMat: THREE.Material | THREE.Material[]; clones: THREE.Material[] }> {
    const swaps: Array<{ mesh: THREE.Mesh; origMat: THREE.Material | THREE.Material[]; clones: THREE.Material[] }> = [];
    const clonedByMat = new Map<THREE.Material, THREE.Material>();
    const sanitizeMat = (mat: THREE.Material): THREE.Material => {
        const cached = clonedByMat.get(mat);
        if (cached) return cached;
        const rec = mat as unknown as Record<string, unknown>;
        let hasUnloaded = false;
        for (const slot of Object.keys(rec)) {
            const val = rec[slot];
            if (val && typeof val === "object" && (val as { isTexture?: boolean }).isTexture && !hasValidTextureImage(val as THREE.Texture)) {
                hasUnloaded = true;
                break;
            }
        }
        if (!hasUnloaded) return mat;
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
        if (!mesh.isMesh || !mesh.material) return;
        if (Array.isArray(mesh.material)) {
            const next = mesh.material.map(sanitizeMat);
            if (next.some((m, idx) => m !== (mesh.material as THREE.Material[])[idx])) {
                swaps.push({
                    mesh,
                    origMat: mesh.material,
                    clones: next.filter((m, idx) => m !== (mesh.material as THREE.Material[])[idx]),
                });
                mesh.material = next;
            }
        } else {
            const next = sanitizeMat(mesh.material);
            if (next !== mesh.material) {
                swaps.push({ mesh, origMat: mesh.material, clones: [next] });
                mesh.material = next;
            }
        }
    });
    return swaps;
}
