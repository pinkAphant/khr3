import {
  type AnimationClip,
  Group,
  Line,
  Material,
  Matrix4,
  Mesh,
  Object3D,
  Points,
  PropertyBinding,
  Quaternion,
  Scene,
  SkinnedMesh,
  Texture,
  Vector3,
} from "three";
import { type GLTF, GLTFLoader, type GLTFLoaderPlugin, type GLTFParser } from "three/addons/loaders/GLTFLoader.js";
import { decodePhysics } from "./decode.js";
import { cloneTree } from "./tree.js";
import { applyKhrSpecsToGltf, isObject3D } from "./exporter.js";
import { type GltfJson, readGlb } from "./glb.js";
import {
  compileKhrJointLimits,
  isObj,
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
  KhrValidationError,
} from "./schema.js";

const HEADLESS_TEXTURE_EXT_NAMES = ["EXT_texture_webp", "EXT_texture_avif", "KHR_texture_basisu"] as const;

function stubTextureInParser(parser: GLTFParser, textureIndex: number): Promise<Texture> {
  const tex = new Texture();
  tex.flipY = false;
  parser.associations.set(tex, { textures: textureIndex } as never);
  return Promise.resolve(tex);
}

function createHeadlessTexturePlugin(): (parser: GLTFParser) => GLTFLoaderPlugin {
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
  const headless = options.headlessTextures === true;
  return (parser: GLTFParser): GLTFLoaderPlugin => {
    const base = headless ? createHeadlessTexturePlugin()(parser) : null;
    return {
      name: "KHR_physics_rigid_bodies",
      ...(base?.beforeRoot ? { beforeRoot: () => base.beforeRoot!() } : {}),
      ...(base?.loadTexture ? { loadTexture: base.loadTexture } : {}),
      async afterRoot(gltf: GLTF): Promise<void> {
        const json = gltf.parser.json as GltfJson;
        const decoded = decodePhysics(json); // Refuse a bad file before following its references.
        // GLTFLoader only builds meshes that a node renders. Physics may name others.
        const rendered = new Set<number | undefined>();
        gltf.scene.traverse((object) => rendered.add((gltf.parser.associations.get(object) as { meshes?: number } | undefined)?.meshes));
        const meshes = new Map<number, Object3D>();
        for (const node of json.nodes ?? []) {
          const { collider, trigger } = node.extensions?.KHR_physics_rigid_bodies ?? {};
          for (const item of [collider, trigger]) {
            const mesh = item && "geometry" in item ? item.geometry?.mesh : undefined;
            if (mesh !== undefined && json.meshes?.[mesh] && !rendered.has(mesh) && !meshes.has(mesh)) {
              meshes.set(mesh, (await gltf.parser.getDependency("mesh", mesh)) as Object3D);
            }
          }
        }
        const khr = readSceneInternal<TBody, TJoint>(gltf, options.src ?? "embedded glTF", meshes, decoded);
        gltf.userData = { ...gltf.userData, khr };
      },
    };
  };
}

/** Load GLB bytes through the plugin. Pass a `GLTFLoader` of your own to add decoders or plugins. */
export async function loadKhrGlb<TBody = unknown, TJoint = unknown>(
  source: ArrayBuffer | ArrayBufferView,
  loader = new GLTFLoader(),
): Promise<KhrParsedAsset<TBody, TJoint>> {
  readGlb(source);
  const bytes = source instanceof ArrayBuffer
    ? source
    : (source.buffer.slice(source.byteOffset, source.byteOffset + source.byteLength) as ArrayBuffer);
  // Parsing creates its plugins at once, so the loader can be handed back before it finishes.
  const release = registerKhrPlugins(loader, { headlessTextures: typeof document === "undefined" });
  let parsing: Promise<GLTF>;
  try {
    parsing = loader.parseAsync(bytes, "");
  } finally {
    release();
  }
  return (await parsing).userData.khr;
}

/** Register the decoder and claim both extension names, so a file may list them as required. Returns the undo. */
export function registerKhrPlugins(loader: GLTFLoader, options?: Parameters<typeof createKhrLoaderPlugin>[0]): () => void {
  const plugins = [createKhrLoaderPlugin(options), (): GLTFLoaderPlugin => ({ name: "KHR_implicit_shapes" })];
  for (const plugin of plugins) loader.register(plugin);
  return () => {
    for (const plugin of plugins) loader.unregister(plugin);
  };
}

const KNOWN_NODE_EXTENSIONS = new Set(["KHR_physics_rigid_bodies", "KHR_implicit_shapes", "KHR_lights_punctual"]);

function cloneJsonExtras(raw: Record<string, unknown> | undefined, stripGltfExtensions = false): Record<string, unknown> {
  if (!raw || Object.keys(raw).length === 0) return {};
  const parsed = JSON.parse(JSON.stringify(raw)) as unknown;
  if (!isObj(parsed)) return {};
  if (stripGltfExtensions) delete parsed.gltfExtensions;
  return parsed;
}

export function compileKhrScene<TBody = unknown, TJoint = unknown>(
  root: Object3D,
  specs: readonly KhrExportNodeSpec[] = [],
  sceneExtras?: Record<string, unknown>,
): KhrParsedAsset<TBody, TJoint> {
  if (!isObject3D(root)) throw new KhrValidationError("compileKhrScene: root must be a THREE.Object3D");
  root.updateMatrixWorld(true);
  const clonedRoot = cloneTree(root);

  const objectToNodeIdx = new Map<Object3D, number>();
  const nodeIdxToObject = new Map<number, Object3D>();
  const nodeIdxToCloned = new Map<number, Object3D>();
  const visibleByName = new Map<string, Object3D[]>();
  const associations = new Map<unknown, { nodes?: number; meshes?: number } | undefined>();
  const gltfNodes: NonNullable<GltfJson["nodes"]> = [];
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
    const extras = cloneJsonExtras(orig.userData, true);
    cloned.userData = { ...extras };
    const hasMesh = Boolean((orig as Mesh).geometry && ((orig as Mesh).isMesh || (orig as Line).isLine || (orig as Points).isPoints));
    const meshIdx = hasMesh ? meshCount++ : undefined;

    const nodeDef: NonNullable<GltfJson["nodes"]>[number] = {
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
  const sceneDef: NonNullable<GltfJson["scenes"]>[number] = {
    ...(rootUserExt && Object.keys(rootUserExt).length > 0 ? { extensions: rootUserExt } : {}),
  };

  if ((root as Scene).isScene) {
    if (root.name) sourceScene.name = root.name;
    const rootExtras = cloneJsonExtras(root.userData, true);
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

  const gltf: GltfJson = {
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
  const json = Object.assign(gltf, {
    asset: { version: "2.0" },
    meshes: Array.from({length: meshCount}, () => ({})),
  });
  return readSceneInternal<TBody, TJoint>({ parser: { json, associations }, scene: sourceScene, animations }, "embedded glTF");
}

type Associations = Map<unknown, { nodes?: number; meshes?: number } | undefined>;
interface SceneInput {
  parser: { json: GltfJson; associations: Associations };
  scene: Object3D;
  animations?: readonly AnimationClip[];
}

function local<TBody>(body: KhrParsedBody<TBody>, node: Object3D): KhrLocalFrame {
  const inverse = body.rotation.clone().invert();
  return {
    position: node.getWorldPosition(new Vector3()).sub(body.position).applyQuaternion(inverse),
    quaternion: inverse.multiply(node.getWorldQuaternion(new Quaternion())),
  };
}

export function readScene<TBody = unknown, TJoint = unknown>(
  gltf: { parser: { json: unknown; associations: Associations }; scene: Object3D; animations?: readonly AnimationClip[] },
  src = "embedded glTF",
): KhrParsedAsset<TBody, TJoint> {
  return readSceneInternal(gltf as SceneInput, src);
}

function readSceneInternal<TBody = unknown, TJoint = unknown>(
  { parser, scene: sourceScene, animations: sourceAnimations }: SceneInput,
  src: string,
  /** Meshes only physics uses, by glTF index. */
  meshes = new Map<number, Object3D>(),
  { physics, shapes } = decodePhysics(parser.json),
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
  const animations = sourceAnimations?.length ? [...sourceAnimations] : [...sourceScene.animations];
  const animated = new Set<Object3D>();
  for (const { name } of animations.flatMap((clip) => clip.tracks)) {
    const { nodeName, propertyName } = PropertyBinding.parseTrackName(name);
    if (!["position", "quaternion", "rotation", "scale"].includes(propertyName)) continue;
    const target = PropertyBinding.findNode(sourceScene, nodeName) as Object3D | null;
    if (!target) continue;
    // Tracks find a nameless node by its uuid, which a clone does not keep. Its name it does.
    target.name ||= nodeName;
    animated.add(target);
  }
  // A glTF scene is a THREE.Scene, so saving it again writes its userData on the scene and adds no node.
  const copy = cloneTree(sourceScene);
  const scene = Object3D.prototype.copy.call(new Scene(), copy, false) as Scene;
  for (const child of [...copy.children]) scene.add(child);
  if (animations.length && !scene.animations.length) scene.animations = [...animations];
  scene.updateMatrixWorld(true);

  const nodes = new Map<number, { source: Object3D; node: Object3D; owner: KhrParsedBody<TBody> }>();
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

  const physical = new Set<number>();
  rawNodes.forEach(({ extensions }, idx) => {
    const { collider, trigger, joint } = extensions?.KHR_physics_rigid_bodies ?? {};
    if (collider || trigger || joint) physical.add(idx);
    if (joint) physical.add(joint.connectedNode);
  });
  function carriesPhysics(source: Object3D): boolean {
    const index = parser.associations.get(source)?.nodes;
    return (index !== undefined && physical.has(index)) || source.children.some(carriesPhysics);
  }

  function makeBody(object: Object3D, motion?: KhrMotion, follows = false): KhrParsedBody<TBody> {
    const b: KhrParsedBody<TBody> = {
      object,
      motion,
      ...(follows ? { animated: true } : {}),
      colliders: [],
      ref: { current: null },
      position: object.getWorldPosition(new Vector3()),
      rotation: object.getWorldQuaternion(new Quaternion()),
      scale: object.getWorldScale(new Vector3()),
    };
    bodies.push(b);
    return b;
  }

  /** Nodes an animation moves relative to their body. */
  const movingNodes = new Set<number>();
  const fixed = makeBody(scene);
  /** `moving`: an animation moves this node, or one between it and its body. */
  function walk(source: Object3D, node: Object3D, owner: KhrParsedBody<TBody>, moving: boolean) {
    const follows = animated.has(source);
    moving ||= follows;
    const assoc = parser.associations.get(source);
    if (assoc?.meshes !== undefined && !meshes.has(assoc.meshes)) {
      meshes.set(assoc.meshes, source);
    }
    const index = assoc?.nodes;
    if (index !== undefined) {
      const meshIdx = rawNodes[index]?.mesh;
      if (meshIdx !== undefined && !meshes.has(meshIdx)) {
        meshes.set(meshIdx, source);
      }
      const ext: KhrNodePhysicsExt = rawNodes[index]?.extensions?.KHR_physics_rigid_bodies ?? {};
      const { collider, trigger, joint } = ext;
      if (ext.motion || (owner === fixed && ((trigger && "nodes" in trigger) || (follows && carriesPhysics(source))))) {
            owner = makeBody(node, ext.motion, follows);
        moving = false;
      }
      nodes.set(index, { source, node, owner });
      if (moving) movingNodes.add(index);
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
        const e = node.matrixWorld.elements;
        const sx = Math.hypot(e[0]!, e[1]!, e[2]!);
        const sy = Math.hypot(e[4]!, e[5]!, e[6]!);
        const sz = Math.hypot(e[8]!, e[9]!, e[10]!);
        if (sx > 1e-6 && sy > 1e-6 && sz > 1e-6) {
          const scale = node.getWorldScale(new Vector3());
          const pose = { ...local(owner, node), scale, name: node.name, index, ...(moving || owner.animated ? { animated: true } : {}) };
          if (collider) owner.colliders.push({ ...pose, data: collider, sensor: false });
          if (standaloneTrigger) owner.colliders.push({ ...pose, data: standaloneTrigger, sensor: true });
        }
      }
      if (joint) links.push({ index, data: joint });
    }
    for (let i = 0; i < source.children.length; i++) {
      walk(source.children[i]!, node.children[i]!, owner, moving);
    }
  }
  walk(sourceScene, scene, fixed, false);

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
          ...(movingNodes.has(childIdx) || entry.owner !== compound.owner ? { animated: true } : {}),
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

    const { lockedAxes, axisBounds, compound } = compileKhrJointLimits(limits);
    const freeAxes = [0, 1, 2, 3, 4, 5].filter((ax) => (lockedAxes & (1 << ax)) === 0);
    const ball = lockedAxes === 0b000111 && axisBounds.every((bound) => bound === undefined);
    const drives = (definition.drives ?? []).filter((d) => {
      const bit = 1 << (d.axis + (d.type === "angular" ? 3 : 0));
      if ((lockedAxes & bit) === 0) return true;
      warn(`Node ${index}: skipped motor on joint ${data.joint} — drive targets locked ${d.type} axis ${d.axis}`);
      return false;
    });
    const rawBreakaway = definition.extras?.khr3?.breakaway ?? definition.extras?.breakaway;
    const breakaway =
      rawBreakaway && (rawBreakaway.maxForceN !== undefined || rawBreakaway.maxTorqueNm !== undefined)
        ? {
            ...(rawBreakaway.maxForceN !== undefined ? { maxForceN: rawBreakaway.maxForceN } : {}),
            ...(rawBreakaway.maxTorqueNm !== undefined ? { maxTorqueNm: rawBreakaway.maxTorqueNm } : {}),
          }
        : undefined;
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
        ...(movingNodes.has(index) || movingNodes.has(data.connectedNode)
          ? { follow: [index, data.connectedNode].map((i) => (movingNodes.has(i) ? i : undefined)) as [number | undefined, number | undefined] }
          : {}),
        lockedAxes,
        axisBounds,
        compound,
        axis: ball ? 3 : freeAxes.length === 1 ? freeAxes[0] : undefined,
        drives,
        ...(breakaway ? { breakaway } : {}),
      },
    ];
  });

  for (const { motion, animated: follows, object, scale } of bodies) {
    if (!motion || follows) continue;
    object.removeFromParent();
    object.position.set(0, 0, 0);
    object.quaternion.identity();
    object.scale.copy(scale);
    object.updateMatrix();
  }
  if (!fixed.colliders.length && !joints.some((j) => j.first === fixed || j.second === fixed)) bodies.shift();
  return { scene, animations, nodes, meshes, bodies, joints, physics, shapes, parser, warn };
}

/** Collision mesh of a finite plane or a `geometry.mesh`, in the collider's frame. A string names why there is none. */
export function extractColliderBuffers<TBody, TJoint>(
  item: KhrParsedCollider,
  asset: KhrParsedAsset<TBody, TJoint>,
): KhrMeshBuffers | string | undefined {
  const { scale, data: { geometry: geo } } = item;
  const shape = geo.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  if (shape) {
    if (shape.type !== "plane") return undefined;
    const { sizeX, sizeZ, doubleSided } = shape.plane ?? {};
    if (!sizeX || !sizeZ) return "infinite plane";
    const w = (sizeX * Math.abs(scale.x)) / 2, d = (sizeZ * Math.abs(scale.z)) / 2;
    return {
      points: new Float32Array([-w, 0, -d, w, 0, -d, w, 0, d, -w, 0, d]),
      indices: new Uint32Array(doubleSided ? [0, 2, 1, 0, 3, 2, 0, 1, 2, 0, 2, 3] : [0, 2, 1, 0, 3, 2]),
    };
  }
  const target = geo.node === undefined ? asset.meshes.get(geo.mesh!) : asset.nodes.get(geo.node)?.source;
  if (!target) return "missing collider mesh";

  const points: number[] = [], indices: number[] = [];
  const v = new Vector3();
  let bare = false;
  function collect(part: Object3D, transform: Matrix4): void {
    const { isMesh, geometry } = part as Mesh;
    // A hull encloses every primitive. A concave collider uses only the triangles.
    if (isMesh || (geo.convexHull && ((part as Line).isLine || (part as Points).isPoints))) {
      const { index, attributes: { position } } = geometry;
      if (!position) return void (bare = true);
      // Morph targets count. Skinning does not: a collider is its mesh, and physics may be all that uses it.
      const still = isMesh ? new Mesh(geometry) : undefined;
      if (still) still.morphTargetInfluences = (part as Mesh).morphTargetInfluences;
      const offset = points.length / 3;
      for (let i = 0; i < position.count; i++) {
        if (still) still.getVertexPosition(i, v);
        else v.fromBufferAttribute(position, i);
        points.push(...v.applyMatrix4(transform).toArray());
      }
      if (!geo.convexHull) {
        const at = (i: number) => offset + (index ? index.getX(i) : i);
        const flip = transform.determinant() < 0 ? 1 : 0;
        for (let i = 0; i + 2 < (index ?? position).count; i += 3) indices.push(at(i), at(i + 1 + flip), at(i + 2 - flip));
      }
    }
    for (const child of part.children) {
      if (asset.parser.associations.get(child)?.nodes === undefined) collect(child, transform.clone().multiply(child.matrix));
    }
  }
  collect(target, new Matrix4().makeScale(scale.x, scale.y, scale.z));
  if (bare) return "mesh primitive has no POSITION";
  if (!points.length || (!geo.convexHull && !indices.length)) return "empty collider mesh";
  return { points: new Float32Array(points), indices: new Uint32Array(indices) };
}
