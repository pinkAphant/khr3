Compressed KTX2 regression fixtures from Three.js r184 (MIT):

- https://github.com/mrdoob/three.js/blob/r184/examples/textures/ktx2/2d_etc1s.ktx2
- https://github.com/mrdoob/three.js/blob/r184/examples/textures/ktx2/2d_uastc.ktx2

These contain Basis ETC1S and UASTC payloads and exercise the worker/WASM
transcoder, unlike KTX2Exporter output containing uncompressed RGBA pixels.
Three.js license: https://github.com/mrdoob/three.js/blob/r184/LICENSE
