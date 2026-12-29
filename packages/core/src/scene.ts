import {
  type AnimationClip,
  Group,
  Line,
  Material,
  Matrix4,
  Mesh,
  Object3D,
  Points,
  Quaternion,
  Scene,
  SkinnedMesh,
  Texture,
  Vector3,
} from "three";
import { GLTFLoader, type GLTF, type GLTFLoaderPlugin, type GLTFParser } from "three/examples/jsm/loaders/GLTFLoader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";
import { clone } from "three/examples/jsm/utils/SkeletonUtils.js";
import { applyKhrSpecsToGltf, ensureHeadlessFileReader, isObj, isObject3D, type MutableGltfJson } from "./exporter.js";
import {
  compileKhrJointLimits,
  type KhrExportNodeSpec,
  type KhrLocalFrame,
  type KhrMeshBuffers,
  type KhrMotion,
  type KhrNodeJoint,
  type KhrNodePhysicsExt,
  type KhrParsedAsset,
  type KhrParsedBody,
  type KhrParsedCollider,
  type KhrParsedJoint,
  type KhrRootPhysicsExt,
  type KhrRootShapesExt,
  KhrValidationError,
} from "./schema.js";

const HEADLESS_TEXTURE_EXT_NAMES = ["EXT_texture_webp", "EXT_texture_avif", "KHR_texture_basisu"] as const;

function isHeadlessEnv(): boolean {
  return typeof document === "undefined" && (typeof createImageBitmap === "undefined" || typeof self === "undefined");
}

function stubTextureInParser(parser: GLTFParser, textureIndex: number): Promise<Texture> {
  const tex = new Texture();
  tex.flipY = false;
  parser.associations.set(tex, { textures: textureIndex } as never);
  return Promise.resolve(tex);
}

export function createHeadlessTexturePlugin(): (parser: GLTFParser) => GLTFLoaderPlugin {
  return (parser: GLTFParser): GLTFLoaderPlugin => ({
    name: "khr3_headless_texture",
    beforeRoot(): Promise<void> | null {
      const plugins = parser.plugins;
      if (!plugins) return null;
      for (const extName of HEADLESS_TEXTURE_EXT_NAMES) {
        const existing = plugins[extName];
        if (!existing) continue;
        existing.loadTexture = (textureIndex: number) => {
          const texDef = (parser.json as { textures?: Array<{ extensions?: Record<string, unknown> }> })?.textures?.[textureIndex];
          return texDef?.extensions?.[extName] ? stubTextureInParser(parser, textureIndex) : null;
        };
      }
      return null;
    },
    loadTexture: (textureIndex: number) => stubTextureInParser(parser, textureIndex),
  });
}

export function createKhrLoaderPlugin<TBody = unknown, TJoint = unknown>(
  options: { src?: string; headlessTextures?: boolean } = {},
): (parser: GLTFParser) => GLTFLoaderPlugin {
  const headless = options.headlessTextures ?? isHeadlessEnv();
  return (parser: GLTFParser): GLTFLoaderPlugin => {
    const base = headless ? createHeadlessTexturePlugin()(parser) : null;
    return {
      name: "KHR_physics_rigid_bodies",
      ...(base?.beforeRoot ? { beforeRoot: () => base.beforeRoot!() } : {}),
      ...(base?.loadTexture ? { loadTexture: base.loadTexture } : {}),
      afterRoot(gltf: GLTF): null {
        gltf.userData = { ...gltf.userData, khr: readScene<TBody, TJoint>(gltf, options.src ?? "embedded glTF") };
        return null;
      },
    };
  };
}

export async function loadKhrGlb<TBody = unknown, TJoint = unknown>(
  source: ArrayBuffer | ArrayBufferView,
  options: { loader?: GLTFLoader; src?: string } = {},
): Promise<KhrParsedAsset<TBody, TJoint>> {
  ensureHeadlessFileReader();
  const buf =
    source instanceof ArrayBuffer
      ? source
      : source.byteOffset === 0 && source.byteLength === source.buffer.byteLength && source.buffer instanceof ArrayBuffer
        ? source.buffer
        : (source.buffer.slice(source.byteOffset, source.byteOffset + source.byteLength) as ArrayBuffer);

  const loader = options.loader ?? new GLTFLoader();
  if (!options.loader) {
    try {
      loader.setMeshoptDecoder(MeshoptDecoder);
    } catch {
      // Optional in runtimes without WebAssembly support
    }
  }
  const plugin = createKhrLoaderPlugin<TBody, TJoint>({ src: options.src });
  loader.register(plugin);
  let pending: Promise<GLTF>;
  try {
    pending = loader.parseAsync(buf, "");
  } finally {
    loader.unregister(plugin);
  }
  const gltf = await pending;
  return (
    (gltf.userData.khr as KhrParsedAsset<TBody, TJoint> | undefined) ??
    readScene<TBody, TJoint>(gltf, options.src ?? "embedded glTF")
  );
}

const KNOWN_NODE_EXTENSIONS = new Set(["KHR_physics_rigid_bodies", "KHR_implicit_shapes", "KHR_lights_punctual"]);

function cloneJsonExtras(raw: Record<string, unknown> | undefined): Record<string, unknown> {
  if (!raw || Object.keys(raw).length === 0) return {};
  try {
    const parsed = JSON.parse(JSON.stringify(raw)) as unknown;
    if (!isObj(parsed)) return {};
    delete parsed.gltfExtensions;
    return parsed;
  } catch {
    return {};
  }
}

export function compileKhrScene<TBody = unknown, TJoint = unknown>(
  root: Object3D,
  specs: readonly KhrExportNodeSpec[] = [],
  sceneExtras?: Record<string, unknown>,
): KhrParsedAsset<TBody, TJoint> {
  if (!isObject3D(root)) throw new KhrValidationError("compileKhrScene: root must be a THREE.Object3D");
  root.updateMatrixWorld(true);
  const clonedRoot = clone(root);

  const objectToNodeIdx = new Map<Object3D, number>();
  const nodeIdxToObject = new Map<number, Object3D>();
  const nodeIdxToCloned = new Map<number, Object3D>();
  const visibleByName = new Map<string, Object3D[]>();
  const associations = new Map<unknown, { nodes?: number; meshes?: number } | undefined>();
  const gltfNodes: NonNullable<MutableGltfJson["nodes"]> = [];
  let meshCount = 0;

  const buildNode = (orig: Object3D, cloned: Object3D): number | null => {
    if (!orig.visible) {
      cloned.removeFromParent();
      return null;
    }
    if (!orig.matrixAutoUpdate) {
      orig.matrix.decompose(cloned.position, cloned.quaternion, cloned.scale);
      cloned.matrixAutoUpdate = true;
    }
    if (orig.name) visibleByName.set(orig.name, [...(visibleByName.get(orig.name) ?? []), orig]);

    const rawUserExt = isObj(orig.userData?.gltfExtensions) ? cloneJsonExtras(orig.userData.gltfExtensions) : undefined;
    const extras = cloneJsonExtras(orig.userData);
    cloned.userData = { ...extras };
    const hasMesh = Boolean((orig as Mesh).geometry && ((orig as Mesh).isMesh || (orig as Line).isLine || (orig as Points).isPoints));
    const meshIdx = hasMesh ? meshCount++ : undefined;

    const nodeDef: NonNullable<MutableGltfJson["nodes"]>[number] = {
      ...(orig.name ? { name: String(orig.name) } : {}),
      ...(Object.keys(extras).length > 0 ? { extras } : {}),
      ...(rawUserExt && Object.keys(rawUserExt).length > 0 ? { extensions: rawUserExt } : {}),
      ...(meshIdx !== undefined ? { mesh: meshIdx } : {}),
    };
    const nodeIdx = gltfNodes.push(nodeDef) - 1;
    objectToNodeIdx.set(orig, nodeIdx);
    nodeIdxToObject.set(nodeIdx, orig);
    nodeIdxToCloned.set(nodeIdx, cloned);
    associations.set(cloned, meshIdx === undefined ? { nodes: nodeIdx } : { nodes: nodeIdx, meshes: meshIdx });

    const clonedChildren = [...cloned.children];
    const childIndices: number[] = [];
    for (let i = 0; i < orig.children.length; i++) {
      const childIdx = buildNode(orig.children[i]!, clonedChildren[i]!);
      if (childIdx !== null) childIndices.push(childIdx);
    }
    if (childIndices.length > 0) nodeDef.children = childIndices;
    return nodeIdx;
  };

  const sourceScene = new Group();
  const rootIndices: number[] = [];
  const rootUserExt = isObj(root.userData?.gltfExtensions) ? cloneJsonExtras(root.userData.gltfExtensions) : undefined;
  const sceneDef: NonNullable<MutableGltfJson["scenes"]>[number] = {
    ...(rootUserExt && Object.keys(rootUserExt).length > 0 ? { extensions: rootUserExt } : {}),
  };

  if ((root as Scene).isScene) {
    if (root.name) sourceScene.name = root.name;
    const rootExtras = cloneJsonExtras(root.userData);
    if (Object.keys(rootExtras).length > 0) sceneDef.extras = rootExtras;
    const clonedChildren = [...clonedRoot.children];
    for (let i = 0; i < root.children.length; i++) {
      const childIdx = buildNode(root.children[i]!, clonedChildren[i]!);
      if (childIdx !== null) {
        sourceScene.add(clonedChildren[i]!);
        rootIndices.push(childIdx);
      }
    }
  } else {
    sourceScene.name = "AuxScene";
    const rootIdx = buildNode(root, clonedRoot);
    if (rootIdx !== null) {
      sourceScene.add(clonedRoot);
      rootIndices.push(rootIdx);
    }
  }
  if (rootIndices.length > 0) sceneDef.nodes = rootIndices;

  const gltf: MutableGltfJson = {
    scene: 0,
    scenes: [sceneDef],
    nodes: gltfNodes,
  };

  applyKhrSpecsToGltf({
    gltf,
    specs,
    sceneExtras,
    objectToNodeIdx,
    visibleByName,
    nodeIdxToObject,
    onNodeExtras(nodeIdx, specExtras) {
      const cloned = nodeIdxToCloned.get(nodeIdx);
      if (cloned) cloned.userData = { ...cloned.userData, ...cloneJsonExtras(specExtras) };
    },
    onNodeExtensions(nodeIdx, specExtensions) {
      const cloned = nodeIdxToCloned.get(nodeIdx);
      if (!cloned) return;
      const unknown: Record<string, unknown> = {};
      for (const [k, v] of Object.entries(specExtensions)) {
        if (!KNOWN_NODE_EXTENSIONS.has(k)) unknown[k] = v;
      }
      if (Object.keys(unknown).length > 0) {
        cloned.userData = {
          ...cloned.userData,
          gltfExtensions: {
            ...(isObj(cloned.userData.gltfExtensions) ? cloned.userData.gltfExtensions : {}),
            ...cloneJsonExtras(unknown),
          },
        };
      }
    },
    onJointAttachmentNodes(connIdx, firstIdx, firstPose, targetIdx, connectedIdx, connectedPose) {
      const bObj = new Object3D();
      bObj.position.fromArray(connectedPose.translation);
      bObj.quaternion.fromArray(connectedPose.rotation);
      nodeIdxToCloned.get(targetIdx)!.add(bObj);
      nodeIdxToCloned.set(connectedIdx, bObj);
      associations.set(bObj, { nodes: connectedIdx });

      const aObj = new Object3D();
      aObj.position.fromArray(firstPose.translation);
      aObj.quaternion.fromArray(firstPose.rotation);
      nodeIdxToCloned.get(connIdx)!.add(aObj);
      nodeIdxToCloned.set(firstIdx, aObj);
      associations.set(aObj, { nodes: firstIdx });
    },
  });

  if (sceneDef.extras) sourceScene.userData = cloneJsonExtras(sceneDef.extras);
  const animations = (root.animations ?? []).map((clip) => clip.clone());
  return readSceneInternal<TBody, TJoint>({ parser: { json: gltf as RawSceneJson, associations }, scene: sourceScene, animations }, "embedded glTF", true);
}

interface RawSceneJson {
  extensions?: {
    KHR_physics_rigid_bodies?: KhrRootPhysicsExt;
    KHR_implicit_shapes?: KhrRootShapesExt;
  };
  nodes?: Array<{ mesh?: number; extensions?: { KHR_physics_rigid_bodies?: KhrNodePhysicsExt } }>;
}

function local<TBody>(body: KhrParsedBody<TBody>, node: Object3D): KhrLocalFrame {
  const inverse = body.rotation.clone().invert();
  return {
    position: node.getWorldPosition(new Vector3()).sub(body.position).applyQuaternion(inverse),
    quaternion: inverse.multiply(node.getWorldQuaternion(new Quaternion())),
  };
}

export function readScene<TBody = unknown, TJoint = unknown>(
  gltf: {
    parser: { json: unknown; associations: Map<unknown, { nodes?: number; meshes?: number } | undefined> };
    scene: Object3D;
    animations?: readonly AnimationClip[];
  },
  src = "embedded glTF",
): KhrParsedAsset<TBody, TJoint> {
  return readSceneInternal(gltf as { parser: { json: RawSceneJson; associations: Map<unknown, { nodes?: number; meshes?: number } | undefined> }; scene: Object3D; animations?: readonly AnimationClip[] }, src, false);
}

function readSceneInternal<TBody = unknown, TJoint = unknown>(
  {
    parser,
    scene: sourceScene,
    animations: sourceAnimations,
  }: {
    parser: { json: RawSceneJson; associations: Map<unknown, { nodes?: number; meshes?: number } | undefined> };
    scene: Object3D;
    animations?: readonly AnimationClip[];
  },
  src: string,
  precloned: boolean,
): KhrParsedAsset<TBody, TJoint> {
  const warned = new Set<string>();
  const label = src.startsWith("data:") ? "embedded glTF" : src.split(/[?#]/, 1)[0];
  function warn(message: string) {
    if (!warned.has(message)) {
      warned.add(message);
      console.warn(`[@khr3/core] ${label} — ${message}`);
    }
    return null;
  }

  sourceScene.updateMatrixWorld(true);
  const scene = precloned ? sourceScene : clone(sourceScene);
  const animations = sourceAnimations?.length ? [...sourceAnimations] : [...sourceScene.animations];
  if (animations.length && !scene.animations.length) scene.animations = [...animations];
  scene.updateMatrixWorld(true);

  const physics: KhrRootPhysicsExt = parser.json.extensions?.KHR_physics_rigid_bodies ?? {};
  const implicit: KhrRootShapesExt = parser.json.extensions?.KHR_implicit_shapes ?? {};
  const nodes = new Map<number, { source: Object3D; node: Object3D; owner: KhrParsedBody<TBody> }>();
  const meshes = new Map<number, Object3D>();
  const bodies: KhrParsedBody<TBody>[] = [];
  const links: { index: number; data: KhrNodeJoint }[] = [];
  const compoundTriggers: {
    index: number;
    owner: KhrParsedBody<TBody>;
    name: string;
    childIndices: number[];
    collisionFilter?: number;
  }[] = [];
  const claimedByCompound = new Set<number>();

  const rawNodes = parser.json.nodes ?? [];
  for (let idx = 0; idx < rawNodes.length; idx++) {
    const trig = rawNodes[idx]?.extensions?.KHR_physics_rigid_bodies?.trigger;
    if (trig && "nodes" in trig) {
      for (const childIdx of trig.nodes) claimedByCompound.add(childIdx);
    }
  }

  function makeBody(object: Object3D, motion?: KhrMotion): KhrParsedBody<TBody> {
    const b: KhrParsedBody<TBody> = {
      object,
      motion,
      colliders: [],
      ref: { current: null },
      position: object.getWorldPosition(new Vector3()),
      rotation: object.getWorldQuaternion(new Quaternion()),
      scale: object.getWorldScale(new Vector3()),
    };
    bodies.push(b);
    return b;
  }

  const fixed = makeBody(scene);
  function walk(source: Object3D, node: Object3D, owner: KhrParsedBody<TBody>) {
    const assoc = parser.associations.get(source);
    if (assoc?.meshes !== undefined && !meshes.has(assoc.meshes)) {
      meshes.set(assoc.meshes, precloned ? clone(source) : source);
    }
    const index = assoc?.nodes;
    if (index !== undefined) {
      const meshIdx = rawNodes[index]?.mesh;
      if (meshIdx !== undefined && !meshes.has(meshIdx)) {
        meshes.set(meshIdx, precloned ? clone(source) : source);
      }
      const ext: KhrNodePhysicsExt = rawNodes[index]?.extensions?.KHR_physics_rigid_bodies ?? {};
      const { collider, trigger, joint } = ext;
      if (ext.motion || (trigger && "nodes" in trigger && owner === fixed)) owner = makeBody(node, ext.motion);
      nodes.set(index, { source: precloned ? clone(source) : source, node, owner });
      if (trigger && "nodes" in trigger) {
        compoundTriggers.push({
          index,
          owner,
          name: node.name,
          childIndices: trigger.nodes,
          collisionFilter: trigger.collisionFilter,
        });
      }
      const standaloneTrigger =
        trigger && "geometry" in trigger && !claimedByCompound.has(index) ? trigger : undefined;
      if (collider || standaloneTrigger) {
        const scale = node.getWorldScale(new Vector3());
        if (scale.lengthSq() > 0) {
          const pose = { ...local(owner, node), scale, name: node.name, index };
          if (collider) owner.colliders.push({ ...pose, data: collider, sensor: false });
          if (standaloneTrigger) owner.colliders.push({ ...pose, data: standaloneTrigger, sensor: true });
        }
      }
      if (joint) links.push({ index, data: joint });
    }
    for (let i = 0; i < source.children.length; i++) {
      walk(source.children[i]!, node.children[i]!, owner);
    }
  }
  walk(sourceScene, scene, fixed);

  for (const compound of compoundTriggers) {
    for (const childIdx of compound.childIndices) {
      const entry = nodes.get(childIdx);
      const childTrig = rawNodes[childIdx]?.extensions?.KHR_physics_rigid_bodies?.trigger;
      if (!entry || !childTrig || !("geometry" in childTrig)) {
        warn(`Node ${compound.index}: compound trigger child ${childIdx} has no geometry trigger`);
        continue;
      }
      const scale = entry.node.getWorldScale(new Vector3());
      if (scale.lengthSq() > 0) {
        compound.owner.colliders.push({
          ...local(compound.owner, entry.node),
          scale,
          name: compound.name || entry.node.name,
          index: childIdx,
          data: {
            geometry: childTrig.geometry,
            collisionFilter: compound.collisionFilter ?? childTrig.collisionFilter,
          },
          sensor: true,
        });
      }
    }
  }

  const joints: KhrParsedJoint<TBody, TJoint>[] = links.flatMap(({ index, data }) => {
    function skip(reason: string): never[] {
      warn(`Node ${index}: skipped joint ${data.joint} — ${reason}`);
      return [];
    }
    const a = nodes.get(index)!;
    const b = nodes.get(data.connectedNode);
    const definition = physics.physicsJoints?.[data.joint];
    if (!b || a.owner === b.owner || !definition) return skip("invalid joint or connected node");

    const limits = definition.limits ?? [];
    const compiled = compileKhrJointLimits(limits);
    if (compiled.unsupported) return skip(compiled.unsupported);

    const { lockedAxes, axisBounds } = compiled;
    const freeAxes: number[] = [];
    for (let ax = 0; ax < 6; ax++) {
      if ((lockedAxes & (1 << ax)) === 0) freeAxes.push(ax);
    }
    const spherical = lockedAxes === 0b000111 && axisBounds.every((bound) => bound === undefined);
    const axis = spherical ? 3 : freeAxes.length === 1 ? freeAxes[0] : undefined;
    const bounds = freeAxes.length === 1 && axis !== undefined ? axisBounds[axis] : undefined;

    const drives = (definition.drives ?? []).filter((d) => {
      const idx = d.axis + (d.type === "angular" ? 3 : 0);
      if (idx < 0 || idx > 5 || (lockedAxes & (1 << idx)) !== 0) {
        warn(`Node ${index}: skipped motor on joint ${data.joint} — drive targets locked axis ${idx}`);
        return false;
      }
      return true;
    });

    return [
      {
        index,
        name: a.node.name || b.node.name,
        ref: { current: null },
        first: a.owner,
        second: b.owner,
        contacts: data.enableCollision ?? false,
        a: local(a.owner, a.node),
        b: local(b.owner, b.node),
        limits,
        lockedAxes,
        axisBounds,
        spherical,
        axis,
        bounds,
        drives,
      },
    ];
  });

  for (const { motion, object, scale } of bodies) {
    if (!motion) continue;
    object.removeFromParent();
    object.position.set(0, 0, 0);
    object.quaternion.identity();
    object.scale.copy(scale);
    object.updateMatrix();
  }
  if (!fixed.colliders.length && !joints.some((j) => j.first === fixed || j.second === fixed)) bodies.shift();
  return { scene, animations, nodes, meshes, bodies, joints, physics, shapes: implicit.shapes, parser, warn };
}

export function extractColliderBuffers<TBody, TJoint>(
  item: KhrParsedCollider,
  asset: KhrParsedAsset<TBody, TJoint>,
): KhrMeshBuffers | string | undefined {
  const { data, scale } = item;
  const geo = data.geometry;
  if (!geo) return undefined;
  const shape = geo.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  const [x, , z] = scale.toArray().map(Math.abs);
  if (shape?.type === "plane") {
    const { sizeX, sizeZ, doubleSided } = shape.plane ?? {};
    if (!sizeX || !sizeZ || !(sizeX > 0 && sizeZ > 0 && Number.isFinite(sizeX) && Number.isFinite(sizeZ))) {
      return "infinite plane";
    }
    const w = (sizeX * x) / 2,
      d = (sizeZ * z) / 2;
    return {
      points: new Float32Array([-w, 0, -d, w, 0, -d, w, 0, d, -w, 0, d]),
      indices: new Uint32Array(doubleSided ? [0, 2, 1, 0, 3, 2, 0, 1, 2, 0, 2, 3] : [0, 2, 1, 0, 3, 2]),
    };
  }
  const target =
    geo.shape !== undefined
      ? undefined
      : geo.node !== undefined
        ? asset.nodes.get(geo.node)?.source
        : geo.mesh !== undefined
          ? asset.meshes.get(geo.mesh)
          : undefined;
  if (!target) return undefined;

  const vertices: number[] = [];
  const indices: number[] = [];
  const v = new Vector3();
  function collect(part: Object3D, transform: Matrix4): string | undefined {
    if ((part as Mesh).isMesh || (geo.convexHull && ((part as Line).isLine || (part as Points).isPoints))) {
      const { geometry } = part as Mesh | Line | Points;
      const { index, attributes } = geometry;
      if (!attributes.position) return "mesh primitive has no POSITION";
      const offset = vertices.length / 3;
      for (let i = 0; i < attributes.position.count; i++) {
        if ((part as Mesh).isMesh) (part as Mesh).getVertexPosition(i, v);
        else v.fromBufferAttribute(attributes.position, i);
        v.applyMatrix4(transform);
        vertices.push(v.x, v.y, v.z);
      }
      if (!geo.convexHull) {
        const count = index?.count ?? attributes.position.count;
        if (transform.determinant() < 0 && count % 3 === 0) {
          for (let i = 0; i < count; i += 3) {
            indices.push(
              offset + (index ? index.getX(i) : i),
              offset + (index ? index.getX(i + 2) : i + 2),
              offset + (index ? index.getX(i + 1) : i + 1),
            );
          }
        } else {
          for (let i = 0; i < count; i++) indices.push(offset + (index ? index.getX(i) : i));
        }
      }
    }
    for (const child of part.children) {
      const error = collect(child, transform.clone().multiply(child.matrix));
      if (error) return error;
    }
  }

  const error = collect(target, new Matrix4().makeScale(scale.x, scale.y, scale.z));
  if (error) return error;
  if (!vertices.length) return "empty collider mesh";
  if (!geo.convexHull && indices.length < 3) return "empty collider trimesh";
  return { points: new Float32Array(vertices), indices: new Uint32Array(indices) };
}

type DisposableSceneInput = Object3D | Pick<KhrParsedAsset, "scene" | "bodies">;

export function disposeSceneResources(roots: DisposableSceneInput | readonly DisposableSceneInput[]): void {
  const inputs: readonly DisposableSceneInput[] = Array.isArray(roots) ? roots : [roots as DisposableSceneInput];
  const list = new Set<Object3D>();
  for (const entry of inputs) {
    if (isObject3D(entry)) {
      list.add(entry);
    } else if (entry) {
      list.add(entry.scene);
      for (const body of entry.bodies) list.add(body.object);
    }
  }
  const materials = new Set<Material>();
  const textures = new Set<Texture>();
  const skeletons = new Set<import("three").Skeleton>();
  for (const root of list) {
    root.traverse((obj: Object3D) => {
      if ((obj as Mesh).geometry) (obj as Mesh).geometry.dispose();
      const sk = obj as SkinnedMesh;
      if (sk.isSkinnedMesh && sk.skeleton) skeletons.add(sk.skeleton);
      const rawMat = (obj as Mesh).material;
      if (!rawMat) return;
      for (const m of Array.isArray(rawMat) ? rawMat : [rawMat]) {
        if (!m) continue;
        materials.add(m);
        for (const val of Object.values(m)) {
          if (val && typeof val === "object" && (val as Texture).isTexture) textures.add(val as Texture);
        }
      }
    });
  }
  textures.forEach((t) => t.dispose());
  materials.forEach((m) => m.dispose());
  skeletons.forEach((s) => s.dispose());
}
