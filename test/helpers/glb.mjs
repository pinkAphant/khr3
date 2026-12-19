const encoder = new TextEncoder();

export function makeGlb(json, bin) {
  const bytes = encoder.encode(JSON.stringify(json));
  const jsonPad = (4 - (bytes.length % 4)) % 4;
  const jsonChunk = new Uint8Array(bytes.length + jsonPad);
  jsonChunk.set(bytes);
  jsonChunk.fill(0x20, bytes.length);

  let binChunk;
  if (bin) {
    const source = bin instanceof Uint8Array ? bin : new Uint8Array(bin);
    const binPad = (4 - (source.length % 4)) % 4;
    binChunk = new Uint8Array(source.length + binPad);
    binChunk.set(source);
  }

  const total = 12 + 8 + jsonChunk.length + (binChunk ? 8 + binChunk.length : 0);
  const glb = new Uint8Array(total);
  const view = new DataView(glb.buffer);
  view.setUint32(0, 0x46546c67, true);
  view.setUint32(4, 2, true);
  view.setUint32(8, total, true);
  view.setUint32(12, jsonChunk.length, true);
  view.setUint32(16, 0x4e4f534a, true);
  glb.set(jsonChunk, 20);
  if (binChunk) {
    const offset = 20 + jsonChunk.length;
    view.setUint32(offset, binChunk.length, true);
    view.setUint32(offset + 4, 0x004e4942, true);
    glb.set(binChunk, offset + 8);
  }
  return `data:model/gltf-binary;base64,${Buffer.from(glb).toString("base64")}`;
}

export function cubeMesh() {
  const positions = new Float32Array([
    -0.5, -0.5, -0.5, 0.5, -0.5, -0.5, 0.5, 0.5, -0.5, -0.5, 0.5, -0.5,
    -0.5, -0.5, 0.5, 0.5, -0.5, 0.5, 0.5, 0.5, 0.5, -0.5, 0.5, 0.5,
  ]);
  const indices = new Uint16Array([
    0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6,
    0, 4, 5, 0, 5, 1, 3, 2, 6, 3, 6, 7,
    0, 3, 7, 0, 7, 4, 1, 5, 6, 1, 6, 2,
  ]);
  const bin = new Uint8Array(positions.byteLength + indices.byteLength);
  bin.set(new Uint8Array(positions.buffer), 0);
  bin.set(new Uint8Array(indices.buffer), positions.byteLength);
  return {
    bin,
    meshes: [{ primitives: [{ attributes: { POSITION: 0 }, indices: 1 }] }],
    bufferViews: [
      { buffer: 0, byteOffset: 0, byteLength: positions.byteLength, target: 34962 },
      { buffer: 0, byteOffset: positions.byteLength, byteLength: indices.byteLength, target: 34963 },
    ],
    accessors: [
      { bufferView: 0, componentType: 5126, count: 8, type: "VEC3", min: [-0.5, -0.5, -0.5], max: [0.5, 0.5, 0.5] },
      { bufferView: 1, componentType: 5123, count: 36, type: "SCALAR" },
    ],
  };
}
