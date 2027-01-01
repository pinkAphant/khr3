import { decodePhysics } from "./decode.js";
import { isObj, KhrValidationError, type KhrNodePhysicsExt, type KhrRootPhysicsExt, type KhrRootShapesExt } from "./schema.js";

/** GLB container work only: header, chunks and packing. `scene.ts` decodes the physics extensions. */

/** ASCII "glTF" little-endian fourCC. */
export const GLB_MAGIC = 0x46546c67;
/** ASCII "JSON" little-endian fourCC. */
export const GLB_JSON_CHUNK = 0x4e4f534a;
/** ASCII "BIN\0" little-endian fourCC. */
export const GLB_BIN_CHUNK = 0x004e4942;

export interface GltfJson {
  asset?: { version?: string; minVersion?: string; [key: string]: unknown };
  scene?: number;
  scenes?: Array<{ nodes?: number[]; extras?: Record<string, unknown>; extensions?: Record<string, unknown> }>;
  nodes?: Array<{
    name?: string;
    mesh?: number;
    children?: number[];
    translation?: number[];
    rotation?: number[];
    scale?: number[];
    extras?: Record<string, unknown>;
    extensions?: { KHR_physics_rigid_bodies?: KhrNodePhysicsExt; [key: string]: unknown };
  }>;
  meshes?: Array<Record<string, unknown>>;
  extras?: Record<string, unknown>;
  extensionsUsed?: string[];
  extensionsRequired?: string[];
  extensions?: {
    KHR_implicit_shapes?: KhrRootShapesExt;
    KHR_physics_rigid_bodies?: KhrRootPhysicsExt;
    [key: string]: unknown;
  };
  [key: string]: unknown;
}

const bytesOf = (source: ArrayBuffer | ArrayBufferView): Uint8Array =>
  source instanceof ArrayBuffer ? new Uint8Array(source) : new Uint8Array(source.buffer, source.byteOffset, source.byteLength);

/** Check the GLB header and every chunk boundary, then split the JSON from the chunks after it. */
export function readGlb(source: ArrayBuffer | ArrayBufferView): { json: GltfJson; rest: Uint8Array } {
  const bytes = bytesOf(source);
  if (bytes.length < 20) throw new KhrValidationError("GLB buffer shorter than 20-byte header");
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (view.getUint32(0, true) !== GLB_MAGIC) throw new KhrValidationError("Invalid GLB magic");
  if (view.getUint32(4, true) !== 2) throw new KhrValidationError("Unsupported GLB version");
  if (view.getUint32(8, true) !== bytes.length) throw new KhrValidationError("GLB declared length does not match supplied byte length");
  if (view.getUint32(16, true) !== GLB_JSON_CHUNK) throw new KhrValidationError("Missing GLB JSON chunk");
  for (let offset = 12, index = 0; offset < bytes.length; index++) {
    if (offset + 8 > bytes.length) throw new KhrValidationError("Truncated GLB chunk header");
    const length = view.getUint32(offset, true), type = view.getUint32(offset + 4, true);
    if ((length & 3) !== 0) throw new KhrValidationError(`GLB chunk[${index}] length (${length}) is not 4-byte aligned`);
    if (offset + 8 + length > bytes.length) throw new KhrValidationError(`Truncated GLB chunk[${index}]`);
    if ((type === GLB_JSON_CHUNK && index !== 0) || (type === GLB_BIN_CHUNK && index !== 1)) {
      throw new KhrValidationError(`Misplaced GLB chunk[${index}]`);
    }
    offset += 8 + length;
  }
  const end = 20 + view.getUint32(12, true);
  let json: unknown;
  try {
    json = JSON.parse(new TextDecoder().decode(bytes.subarray(20, end)));
  } catch {
    throw new KhrValidationError("Malformed GLB JSON chunk");
  }
  if (!isObj(json)) throw new KhrValidationError("GLB JSON root must be an object");
  return { json: json as GltfJson, rest: bytes.subarray(end) };
}

export function parseGlbJson(source: ArrayBuffer | ArrayBufferView): GltfJson {
  return readGlb(source).json;
}

/** Pack glTF JSON, and any chunks that follow it, into a fresh GLB. */
export function packJsonToGlb(json: object, rest: Uint8Array = new Uint8Array()): ArrayBuffer {
  const text = new TextEncoder().encode(JSON.stringify(json));
  const jsonLength = (text.length + 3) & ~3;
  const out = new Uint8Array(20 + jsonLength + rest.length);
  const view = new DataView(out.buffer);
  [GLB_MAGIC, 2, out.length, jsonLength, GLB_JSON_CHUNK].forEach((word, i) => view.setUint32(i * 4, word, true));
  out.fill(0x20, 20, 20 + jsonLength).set(text, 20);
  out.set(rest, 20 + jsonLength);
  return out.buffer;
}

/** Edit the JSON of a GLB and return a fresh one. The binary chunks are copied unchanged. */
export function patchGlbJsonChunk(source: ArrayBuffer | ArrayBufferView, edit: (json: GltfJson) => void): ArrayBuffer {
  const { json, rest } = readGlb(source);
  edit(json);
  return packJsonToGlb(json, rest);
}

/**
 * Used by the Python package up to 0.44, which installs the latest `@khr3/cad` and calls this on its output.
 * @deprecated Load the file with `loadKhrGlb`, which throws on a bad one.
 */
export function validateKhrGlb(source: ArrayBuffer | ArrayBufferView): { valid: boolean; issues: string[] } {
  try {
    decodePhysics(readGlb(source).json);
    return { valid: true, issues: [] };
  } catch (error) {
    if (error instanceof KhrValidationError) return { valid: false, issues: [error.message] };
    throw error;
  }
}
