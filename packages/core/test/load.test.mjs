import fs from "node:fs";
import test from "node:test";
import assert from "node:assert/strict";
import { inflateSync } from "node:zlib";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { Bone, BoxGeometry, BufferAttribute, BufferGeometry, DataTexture, Group, Mesh, MeshBasicMaterial, Skeleton, SkinnedMesh } from "three";
import { compileKhrScene, exportKhrGlb, extractColliderBuffers, KhrValidationError, loadKhrGlb } from "@khr3/core";
import { packJsonToGlb, parseGlbJson, patchGlbJsonChunk } from "@khr3/core/glb";

const KEY = "KHR_physics_rigid_bodies";
const load = (physics, shapes, nodes = []) => loadKhrGlb(packJsonToGlb({
  asset: { version: "2.0" }, scene: 0, scenes: [{ nodes: nodes.map((_, i) => i) }],
  nodes: nodes.map((ext) => ({ extensions: { [KEY]: ext } })),
  extensionsUsed: [KEY, "KHR_implicit_shapes"],
  extensions: { [KEY]: physics, KHR_implicit_shapes: { shapes } },
}));

test("a textured, jointed asset loads headlessly from a byte view", async () => {
  const root = new Group();
  const base = new Mesh(new BoxGeometry(), new MeshBasicMaterial({ map: new DataTexture(new Uint8Array([1, 2, 3, 255]), 1, 1) }));
  const door = new Mesh(new BoxGeometry());
  base.name = "base";
  door.name = "door";
  door.position.x = 1;
  root.add(base, door);
  const collider = { shape: { type: "box", size: [1, 1, 1] }, friction: 0.4 };
  const asset = await loadKhrGlb(new Uint8Array(await exportKhrGlb(root, [
    { node: base, motion: { isKinematic: true }, collider },
    { node: door, motion: { mass: 5 }, collider, joint: { kind: "revolute", connectedNodeName: "base", axis: [0, 1, 0], limits: [-1, 1] } },
  ], { author: "test" })));
  assert.equal(asset.parser.json.images[0].mimeType, "image/png");
  assert.equal(asset.scene.userData.author, "test");
  assert.deepEqual(asset.bodies.map((b) => b.object.name), ["base", "door"]);
  assert.deepEqual(asset.joints[0].axisBounds[4], [-1, 1]);
  await assert.rejects(loadKhrGlb(new Uint8Array(11)), /GLB/);
});

test("omitted values take the schema defaults", async () => {
  const { shapes, physics } = await load({ physicsMaterials: [{}] },
    [{ type: "box" }, { type: "sphere" }, { type: "capsule", capsule: { height: 1 } }, { type: "cylinder" }]);
  assert.deepEqual(shapes[0].box, { size: [1, 1, 1] });
  const other = await load({}, [{ type: "box" }]);
  assert.notEqual(other.shapes[0].box.size, shapes[0].box.size, "each asset owns its default dimensions");
  assert.deepEqual(shapes[1].sphere, { radius: 0.5 });
  assert.deepEqual(shapes[2].capsule, { height: 1, radiusTop: 0.25, radiusBottom: 0.25 });
  assert.deepEqual(shapes[3].cylinder, { height: 0.5, radiusTop: 0.25, radiusBottom: 0.25 });
  assert.deepEqual(physics.physicsMaterials[0], { staticFriction: 0.6, dynamicFriction: 0.6, restitution: 0 });
});

test("the plugin refuses values and references the mount could not use", async () => {
  const box = [{ type: "box" }], collider = { geometry: { shape: 0 } };
  const bad = {
    "box size": [{}, [{ type: "box", box: { size: [1, 0, 1] } }]],
    "sphere radius": [{}, [{ type: "sphere", sphere: { radius: -1 } }]],
    "cylinder radii": [{}, [{ type: "cylinder", cylinder: { radiusTop: 0, radiusBottom: 0 } }]],
    "zero plane": [{}, [{ type: "plane", plane: { sizeX: 0, sizeZ: 0 } }]],
    "half-infinite plane": [{}, [{ type: "plane", plane: { sizeX: 2 } }]],
    "doubleSided": [{}, [{ type: "plane", plane: { doubleSided: "false" } }]],
    "friction": [{ physicsMaterials: [{ dynamicFriction: -1 }] }],
    "combine mode": [{ physicsMaterials: [{ frictionCombine: "sum" }] }],
    "both filter lists": [{ collisionFilters: [{ collideWithSystems: ["a"], notCollideWithSystems: ["b"] }] }],
    "limit axes": [{ physicsJoints: [{ limits: [{ linearAxes: [3] }] }] }],
    "limit range": [{ physicsJoints: [{ limits: [{ linearAxes: [0], min: 1, max: 0 }] }] }],
    "drive mode": [{ physicsJoints: [{ drives: [{ type: "linear", axis: 0 }] }] }],
    "mass": [{}, box, [{ motion: { mass: -1 }, collider }]],
    "centre of mass": [{}, box, [{ motion: { centerOfMass: [0, 1] } }]],
    "missing shape": [{}, box, [{ collider: { geometry: { shape: 4 } } }]],
    "shape and mesh": [{}, box, [{ collider: { geometry: { shape: 0, mesh: 0 } } }]],
    "missing material": [{}, box, [{ collider: { ...collider, physicsMaterial: 0 } }]],
    "missing filter": [{}, box, [{ trigger: { ...collider, collisionFilter: 0 } }]],
    "empty trigger": [{}, box, [{ trigger: {} }]],
    "missing joint": [{}, box, [{ joint: { joint: 0, connectedNode: 0 } }]],
    "missing connected node": [{ physicsJoints: [{}] }, box, [{ joint: { joint: 0, connectedNode: 9 } }]],
  };
  for (const [name, args] of Object.entries(bad)) await assert.rejects(load(...args), KhrValidationError, name);
});

test("mesh colliders are written by mesh index, and the node reference of older khr3 files still loads", async () => {
  const mesh = new Mesh(new BoxGeometry(2, 2, 2));
  mesh.name = "Crate";
  const glb = await exportKhrGlb(mesh, [{ node: mesh, motion: {}, collider: { meshNode: mesh, convexHull: true } }]);
  assert.deepEqual(parseGlbJson(glb).nodes[0].extensions[KEY].collider.geometry, { mesh: 0, convexHull: true });
  const old = patchGlbJsonChunk(glb, (json) => { json.nodes[0].extensions[KEY].collider.geometry = { node: 0, convexHull: true }; });
  const [a, b] = await Promise.all([glb, old].map(async (bytes) => {
    const asset = await loadKhrGlb(bytes);
    return extractColliderBuffers(asset.bodies[0].colliders[0], asset).points;
  }));
  assert.equal(a.length, 72);
  assert.deepEqual(a, b);
});

test("an infinite plane is written without sizes, because the spec prohibits zero extents", async () => {
  const ground = new Group();
  ground.name = "Ground";
  const plane = (size) => ({ shape: { type: "plane", sizeX: size, sizeZ: size, doubleSided: false } });
  const write = async (size) => parseGlbJson(await exportKhrGlb(ground, [{ node: ground, collider: plane(size) }])).extensions.KHR_implicit_shapes.shapes[0].plane;
  assert.deepEqual(await write(0), { doubleSided: false });
  assert.deepEqual(await write(4), { sizeX: 4, sizeZ: 4, doubleSided: false });
});

test("a collider uses its mesh as authored, without skinning, and one without vertices is reported", () => {
  const points = (mesh) => {
    const asset = compileKhrScene(new Group().add(mesh), [{ node: mesh, collider: { meshNode: mesh, convexHull: true } }]);
    return extractColliderBuffers(asset.bodies[0].colliders[0], asset);
  };
  const box = new BoxGeometry(2, 2, 2);
  const skinned = new SkinnedMesh(box.clone());
  const count = box.attributes.position.count;
  skinned.geometry.setAttribute("skinIndex", new BufferAttribute(new Uint16Array(count * 4), 4));
  skinned.geometry.setAttribute("skinWeight", new BufferAttribute(new Float32Array(count * 4).map((_, i) => Number(i % 4 === 0)), 4));
  const bone = new Bone();
  skinned.add(bone);
  skinned.bind(new Skeleton([bone]));
  bone.position.y = 5;
  assert.equal(points(skinned).points.length, count * 3);
  assert.deepEqual(points(skinned).points, points(new Mesh(box)).points);
  assert.equal(points(new Mesh(new BufferGeometry())), "mesh primitive has no POSITION");
});

test("published khr3 for Python 0.44 still finds what its runner imports from core", async () => {
  const { disposeSceneResources } = await import("@khr3/core/bundle");
  const { validateKhrGlb } = await import("@khr3/core/glb");
  assert.equal(typeof disposeSceneResources, "function");
  assert.deepEqual(validateKhrGlb(packJsonToGlb({ asset: { version: "2.0" } })), { valid: true, issues: [] });
  const bad = { asset: { version: "2.0" }, extensions: { KHR_implicit_shapes: { shapes: [{ type: "sphere", sphere: { radius: -1 } }] } } };
  assert.match(validateKhrGlb(packJsonToGlb(bad)).issues[0], /radius/);
});

test("a loader can be reused without collecting plugins", async () => {
  const loader = new GLTFLoader(), before = loader.pluginCallbacks.length;
  const glb = packJsonToGlb({ asset: { version: "2.0" }, scene: 0, scenes: [{}] });
  await Promise.all([loadKhrGlb(glb, loader), loadKhrGlb(glb, loader)]);
  await assert.rejects(loadKhrGlb(packJsonToGlb({ asset: { version: "1.0" } }), loader));
  assert.equal(loader.pluginCallbacks.length, before);
});

test("malformed physics on a node is a validation error, whatever its type", async () => {
  for (const ext of [{ collider: 5 }, { trigger: "x" }, { collider: { geometry: null } }, 7]) {
    await assert.rejects(load({}, [], [ext]), KhrValidationError, JSON.stringify(ext));
  }
});

test("headless textures are compressed, keep every pixel and export the same bytes each time", async () => {
  const size = 256, maps = [0, 1].map((k) => new DataTexture(Uint8Array.from({ length: size * size * 4 }, (_, i) => (i % 4 === 3 ? 255 : (i >> 8) + k)), size, size));
  const root = new Group().add(...maps.map((map) => new Mesh(new BoxGeometry(), new MeshBasicMaterial({ map }))));
  const glb = new Uint8Array(await exportKhrGlb(root));
  assert.deepEqual(new Uint8Array(await exportKhrGlb(root)), glb);
  assert.ok(glb.length < size * size, `${glb.length} bytes for ${2 * size * size * 4} of pixels`);
  const json = parseGlbJson(glb), view = new DataView(glb.buffer), bin = 28 + view.getUint32(12, true);
  json.images.forEach(({ bufferView }, k) => {
    const { byteOffset = 0, byteLength } = json.bufferViews[bufferView];
    const png = Buffer.from(glb.buffer, bin + byteOffset, byteLength);
    const at = png.indexOf("IDAT"), rows = inflateSync(png.subarray(at + 4, at + 4 + png.readUInt32BE(at - 4)));
    for (const [x, y] of [[0, 0], [255, 255], [17, 130]]) {
      const found = rows.subarray(y * (1 + size * 4) + 1 + x * 4).subarray(0, 4);
      const want = maps[k].image.data.subarray((y * size + x) * 4).subarray(0, 4); // DataTexture has flipY off
      assert.deepEqual([...found], [...want], `image ${k} at ${x},${y}`);
    }
  });
});


test("a loaded spot or directional light still aims along its own node", async () => {
  const asset = await loadKhrGlb(fs.readFileSync(new URL("./fixtures/pickup.glb", import.meta.url)));
  const lights = [];
  for (const root of [asset.scene, ...asset.bodies.filter((b) => b.motion).map((b) => b.object)]) root.traverse((o) => o.target && lights.push(o));
  assert.ok(lights.length > 0);
  for (const light of lights) assert.equal(light.target.parent, light, light.name);
});

test("one GLB load reads each implicit shape's parameters once", async () => {
  let reads = 0;
  const loader = new GLTFLoader().register(parser => ({
    name: "countShapeReads",
    beforeRoot() {
      const [shape] = parser.json.extensions.KHR_implicit_shapes.shapes;
      const radius = shape.sphere.radius;
      Object.defineProperty(shape.sphere, "radius", { get() { reads++; return radius; } });
    },
  }));
  const asset = await loadKhrGlb(packJsonToGlb({
    asset: { version: "2.0" }, scene: 0, scenes: [{ nodes: [0] }],
    nodes: [{ extensions: { [KEY]: { collider: { geometry: { shape: 0 } } } } }],
    extensionsUsed: [KEY, "KHR_implicit_shapes"],
    extensions: { [KEY]: {}, KHR_implicit_shapes: { shapes: [{ type: "sphere", sphere: { radius: 2 } }] } },
  }), loader);
  assert.equal(asset.shapes[0].sphere.radius, 2);
  assert.equal(reads, 1);
});
