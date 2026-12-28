import { type AnimationClip, Group, Line, Material, Matrix4, Mesh, Object3D, Points, Quaternion, Scene, SkinnedMesh, Texture, Vector3 } from "three";
import { GLTFLoader, type GLTF, type GLTFLoaderPlugin, type GLTFParser } from "three/examples/jsm/loaders/GLTFLoader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";
import { clone } from "three/examples/jsm/utils/SkeletonUtils.js";
import { HIDDEN_COLLIDER_MATERIAL, hideColliderOnly } from "./colliderOnly.js";
import { applyKhrSpecsToGltf, isObject3D } from "./exporter.js";
import { ensureHeadlessFileReader, type MutableGltfJson, type RawGltfJson, scanGlbChunks, validateDocument, validateGlbHeader } from "./glb.js";
import { isObj, type KhrExportNodeSpec, KhrValidationError } from "./types.js";
import type {
  KhrLocalFrame,
  KhrMeshBuffers,
  KhrMotion,
  KhrNodeJoint,
  KhrNodePhysicsExt,
  KhrParsedAsset,
  KhrParsedBody,
  KhrParsedCollider,
  KhrParsedJoint,
  KhrRootPhysicsExt,
  KhrRootShapesExt,
} from "./schema.js";

const HEADLESS_TEXTURE_EXT_NAMES = ["EXT_texture_webp", "EXT_texture_avif", "KHR_texture_basisu"] as const;

export function isHeadlessTextureEnv(): boolean {
  return typeof document === "undefined" && (typeof createImageBitmap === "undefined" || typeof self === "undefined");
}

function stubTextureInParser(parser: GLTFParser, textureIndex: number): Promise<import("three").Texture> {
  return import("three").then(({ Texture }) => {
    const tex = new Texture();
    tex.flipY = false;
    parser.associations.set(tex, { textures: textureIndex } as never);
    return tex;
  });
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
          const textureDef = (parser.json as { textures?: Array<{ extensions?: Record<string, unknown> }> } | undefined)?.textures?.[textureIndex];
          if (!textureDef?.extensions?.[extName]) return null;
          return stubTextureInParser(parser, textureIndex);
        };
      }
      return null;
    },
    loadTexture: (textureIndex: number) => stubTextureInParser(parser, textureIndex),
  });
}

/**
 * Validates and loads a GLB binary directly into the single canonical `KhrParsedAsset` representation
 * via Three's `GLTFLoader` + `readScene`.
 */
export async function loadKhrGlb<TBody = unknown, TJoint = unknown>(
  source: ArrayBuffer | ArrayBufferView,
  options: { loader?: GLTFLoader; src?: string } = {},
): Promise<KhrParsedAsset<TBody, TJoint>> {
  ensureHeadlessFileReader();
  const buf = source instanceof ArrayBuffer
    ? source
    : (source.byteOffset === 0 && source.byteLength === source.buffer.byteLength && source.buffer instanceof ArrayBuffer
      ? source.buffer
      : (source.buffer.slice(source.byteOffset, source.byteOffset + source.byteLength) as ArrayBuffer));
  const { issues, binChunkLength } = scanGlbChunks(buf, validateGlbHeader(buf));
  if (issues.length) throw new KhrValidationError(issues.join("; "));

  const loader = options.loader ?? new GLTFLoader();
  if (!options.loader) {
    try {
      loader.setMeshoptDecoder(MeshoptDecoder);
    } catch {
      // Optional in runtimes without WebAssembly support
    }
  }
  const headless = isHeadlessTextureEnv();
  const plugin = (parser: GLTFParser): GLTFLoaderPlugin => {
    const report = validateDocument(parser.json, binChunkLength);
    if (!report.valid) throw new KhrValidationError(report.issues.join("; "));
    if (headless) return createHeadlessTexturePlugin()(parser);
    return { name: "khr3_validate" };
  };

  let pending: Promise<GLTF>;
  loader.register(plugin);
  try {
    pending = loader.parseAsync(buf, "");
  } finally {
    loader.unregister(plugin);
  }
  const gltf = await pending;
  return readScene<TBody, TJoint>(gltf, options.src ?? "embedded glTF");
}

const KNOWN_GLTFLOADER_NODE_EXTENSIONS = new Set([
  "KHR_physics_rigid_bodies",
  "KHR_implicit_shapes",
  "KHR_lights_punctual",
]);

function cloneJsonExtras(raw: Record<string, unknown> | undefined): Record<string, unknown> {
  if (!raw || Object.keys(raw).length === 0) return {};
  try {
    const parsed = JSON.parse(JSON.stringify(raw)) as unknown;
    return isObj(parsed) ? parsed : {};
  } catch {
    return {};
  }
}

/**
 * Compiles a live Three.js `Object3D` hierarchy and `KhrExportNodeSpec[]` directly in memory into the
 * canonical `KhrParsedAsset` representation without binary `.glb` or texture serialization overhead.
 */
export function compileKhrScene<TBody = unknown, TJoint = unknown>(
  root: Object3D,
  specs: readonly KhrExportNodeSpec[],
  sceneExtras?: Record<string, unknown>,
): KhrParsedAsset<TBody, TJoint> {
  if (!isObject3D(root)) {
    throw new KhrValidationError("compileKhrScene: root must be a THREE.Object3D");
  }
  root.updateMatrixWorld(true);
  const clonedRoot = clone(root);

  const objectToNodeIdx = new Map<Object3D, number>();
  const nodeIdxToObject = new Map<number, Object3D>();
  const nodeIdxToCloned = new Map<number, Object3D>();
  const visibleByName = new Map<string, Object3D[]>();
  const associations = new Map<unknown, { nodes?: number; meshes?: number } | undefined>();
  const gltfNodes: NonNullable<MutableGltfJson["nodes"]> = [];
  const gltfMeshes: Array<Record<string, unknown>> = [];
  const meshKeyToIdx = new Map<object, Map<unknown, number>>();

  const internMesh = (obj: Object3D): number | undefined => {
    const geom = (obj as Mesh).geometry as object | undefined;
    const isRenderable = (obj as Mesh).isMesh || (obj as Line).isLine || (obj as Points).isPoints;
    if (!isRenderable || !geom) return undefined;
    const matKey: unknown = (obj as Mesh).material;
    let byMat = meshKeyToIdx.get(geom);
    if (!byMat) {
      byMat = new Map<unknown, number>();
      meshKeyToIdx.set(geom, byMat);
    }
    let idx = byMat.get(matKey);
    if (idx === undefined) {
      idx = gltfMeshes.push({ ...(obj.name ? { name: obj.name } : {}), primitives: [{}] }) - 1;
      byMat.set(matKey, idx);
    }
    return idx;
  };

  const buildNode = (orig: Object3D, cloned: Object3D): number | null => {
    if (!orig.visible) {
      cloned.removeFromParent();
      return null;
    }
    if (!orig.matrixAutoUpdate) {
      orig.matrix.decompose(cloned.position, cloned.quaternion, cloned.scale);
      cloned.matrixAutoUpdate = true;
    }
    if (orig.name) {
      const list = visibleByName.get(orig.name);
      if (list) list.push(orig);
      else visibleByName.set(orig.name, [orig]);
    }

    const nodeDef: NonNullable<MutableGltfJson["nodes"]>[number] = {};
    if (orig.name !== "") nodeDef.name = String(orig.name);
    if (cloned.position.x !== 0 || cloned.position.y !== 0 || cloned.position.z !== 0) {
      nodeDef.translation = cloned.position.toArray();
    }
    if (cloned.quaternion.x !== 0 || cloned.quaternion.y !== 0 || cloned.quaternion.z !== 0 || cloned.quaternion.w !== 1) {
      nodeDef.rotation = cloned.quaternion.toArray();
    }
    if (cloned.scale.x !== 1 || cloned.scale.y !== 1 || cloned.scale.z !== 1) {
      (nodeDef as Record<string, unknown>).scale = cloned.scale.toArray();
    }
    const extras = cloneJsonExtras(orig.userData);
    cloned.userData = { ...extras };
    if (Object.keys(extras).length > 0) nodeDef.extras = extras;

    const meshIdx = internMesh(orig);
    if (meshIdx !== undefined) nodeDef.mesh = meshIdx;

    const nodeIdx = gltfNodes.push(nodeDef) - 1;
    objectToNodeIdx.set(orig, nodeIdx);
    nodeIdxToObject.set(nodeIdx, orig);
    nodeIdxToCloned.set(nodeIdx, cloned);
    associations.set(cloned, meshIdx === undefined ? { nodes: nodeIdx } : { nodes: nodeIdx, meshes: meshIdx });

    const origChildren = orig.children;
    const clonedChildren = [...cloned.children];
    const childIndices: number[] = [];
    for (let i = 0; i < origChildren.length; i++) {
      const childIdx = buildNode(origChildren[i]!, clonedChildren[i]!);
      if (childIdx !== null) childIndices.push(childIdx);
    }
    if (childIndices.length > 0) nodeDef.children = childIndices;
    return nodeIdx;
  };

  const sourceScene = new Group();
  const rootNodeIndices: number[] = [];
  const sceneDef: { name?: string; nodes?: number[]; extras?: Record<string, unknown> } = {};
  if ((root as Scene).isScene) {
    if (root.name !== "") {
      sourceScene.name = root.name;
      sceneDef.name = root.name;
    }
    const rootExtras = cloneJsonExtras(root.userData);
    if (Object.keys(rootExtras).length > 0) sceneDef.extras = rootExtras;
    const origChildren = root.children;
    const clonedChildren = [...clonedRoot.children];
    for (let i = 0; i < origChildren.length; i++) {
      const clonedChild = clonedChildren[i]!;
      const childIdx = buildNode(origChildren[i]!, clonedChild);
      if (childIdx !== null) {
        sourceScene.add(clonedChild);
        rootNodeIndices.push(childIdx);
      }
    }
  } else {
    sourceScene.name = "AuxScene";
    sceneDef.name = "AuxScene";
    const rootIdx = buildNode(root, clonedRoot);
    if (rootIdx !== null) {
      sourceScene.add(clonedRoot);
      rootNodeIndices.push(rootIdx);
    }
  }
  if (rootNodeIndices.length > 0) sceneDef.nodes = rootNodeIndices;

  const gltf: MutableGltfJson & { asset: { version: string }; meshes?: Array<Record<string, unknown>> } = {
    asset: { version: "2.0" },
    scene: 0,
    scenes: [sceneDef],
    nodes: gltfNodes,
    ...(gltfMeshes.length > 0 ? { meshes: gltfMeshes } : {}),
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
      if (cloned) {
        cloned.userData = { ...cloned.userData, ...cloneJsonExtras(specExtras) };
      }
    },
    onNodeExtensions(nodeIdx, specExtensions) {
      const cloned = nodeIdxToCloned.get(nodeIdx);
      if (!cloned) return;
      const unknown: Record<string, unknown> = {};
      for (const [k, v] of Object.entries(specExtensions)) {
        if (!KNOWN_GLTFLOADER_NODE_EXTENSIONS.has(k)) unknown[k] = v;
      }
      if (Object.keys(unknown).length > 0) {
        const clonedUnknown = cloneJsonExtras(unknown);
        cloned.userData = {
          ...cloned.userData,
          gltfExtensions: { ...(isObj(cloned.userData.gltfExtensions) ? cloned.userData.gltfExtensions : {}), ...clonedUnknown },
        };
      }
    },
    onJointAttachmentNodes(connIdx, firstIdx, firstPose, targetIdx, connectedIdx, connectedPose) {
      const clonedTarget = nodeIdxToCloned.get(targetIdx)!;
      const bObj = new Object3D();
      bObj.position.fromArray(connectedPose.translation);
      bObj.quaternion.fromArray(connectedPose.rotation);
      clonedTarget.add(bObj);
      nodeIdxToCloned.set(connectedIdx, bObj);
      associations.set(bObj, { nodes: connectedIdx });

      const clonedConn = nodeIdxToCloned.get(connIdx)!;
      const aObj = new Object3D();
      aObj.position.fromArray(firstPose.translation);
      aObj.quaternion.fromArray(firstPose.rotation);
      clonedConn.add(aObj);
      nodeIdxToCloned.set(firstIdx, aObj);
      associations.set(aObj, { nodes: firstIdx });
    },
  });

  if (sceneDef.extras) {
    sourceScene.userData = cloneJsonExtras(sceneDef.extras);
  }

  const report = validateDocument(gltf as unknown as RawGltfJson, undefined);
  if (!report.valid) {
    throw new KhrValidationError(report.issues.join("; "));
  }

  const animations = (root.animations ?? []).map((clip) => clip.clone());
  return readScene<TBody, TJoint>({ parser: { json: gltf as unknown as RawGltfJson, associations }, scene: sourceScene, animations }, "embedded glTF");
}

function local<TBody>(body: KhrParsedBody<TBody>, node: Object3D): KhrLocalFrame {
  const inverse = body.rotation.clone().invert();
  return {
    position: node.getWorldPosition(new Vector3()).sub(body.position).applyQuaternion(inverse),
    quaternion: inverse.multiply(node.getWorldQuaternion(new Quaternion())),
  };
}

export function readScene<TBody = unknown, TJoint = unknown>(
  {
    parser,
    scene: sourceScene,
    animations: sourceAnimations,
  }: {
    parser: {
      json: RawGltfJson;
      associations: Map<unknown, { nodes?: number; meshes?: number } | undefined>;
    };
    scene: Object3D;
    animations?: readonly AnimationClip[];
  },
  src: string,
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
  const scene = clone(sourceScene);
  const animations = sourceAnimations?.length ? [...sourceAnimations] : [...sourceScene.animations];
  if (animations.length && !scene.animations.length) {
    scene.animations = [...animations];
  }
  scene.traverse(hideColliderOnly);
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

  const rawNodes: { mesh?: number; extensions?: { KHR_physics_rigid_bodies?: KhrNodePhysicsExt } }[] =
    parser.json.nodes ?? [];
  for (let idx = 0; idx < rawNodes.length; idx++) {
    const trig = rawNodes[idx]?.extensions?.KHR_physics_rigid_bodies?.trigger;
    if (trig && "nodes" in trig) {
      for (const childIdx of trig.nodes) claimedByCompound.add(childIdx);
    }
  }

  function body(object: Object3D, motion?: KhrMotion): KhrParsedBody<TBody> {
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

  const fixed = body(scene);
  function walk(source: Object3D, node: Object3D, owner: KhrParsedBody<TBody>) {
    const assoc = parser.associations.get(source) as { nodes?: number; meshes?: number } | undefined;
    if (assoc?.meshes !== undefined && !meshes.has(assoc.meshes)) {
      meshes.set(assoc.meshes, source);
    }
    const index = assoc?.nodes;
    if (index !== undefined) {
      if (rawNodes[index]?.mesh !== undefined && !meshes.has(rawNodes[index].mesh!)) {
        meshes.set(rawNodes[index].mesh!, source);
      }
      const ext: KhrNodePhysicsExt = rawNodes[index]?.extensions?.KHR_physics_rigid_bodies ?? {};
      const trig = rawNodes[index]?.extensions?.KHR_physics_rigid_bodies?.trigger;
      if (ext.motion || (trig && "nodes" in trig && owner === fixed)) owner = body(node, ext.motion);
      nodes.set(index, { source, node, owner });
      const { collider, trigger, joint } = ext;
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
    source.children.forEach((child, i) => walk(child, node.children[i], owner));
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
    const free = new Set([0, 1, 2, 3, 4, 5]);
    let bounds: [number, number] | undefined;
    let boundedAxis: number | undefined;
    for (const limit of definition.limits ?? []) {
      const axes = limit.linearAxes ?? limit.angularAxes ?? [];
      if (limit.stiffness !== undefined || (limit.damping ?? 0) !== 0) return skip("soft limits");
      const offset = limit.angularAxes ? 3 : 0;
      if (limit.max === 0 && (limit.min === 0 || (limit.min === undefined && axes.length > 1))) {
        for (const i of axes) free.delete(i + offset);
      } else {
        if (axes.length !== 1 || bounds) return skip("coupled limits");
        boundedAxis = axes[0] + offset;
        bounds = [limit.min ?? -Infinity, limit.max ?? Infinity];
      }
    }
    const axis = [...free][0];
    const frameA = local(a.owner, a.node),
      frameB = local(b.owner, b.node);
    if (bounds && (free.size !== 1 || boundedAxis !== axis)) return skip("limits do not match the free axis");
    const spherical = free.size === 3 && axis === 3 && free.has(4) && free.has(5);
    if (free.size !== 0 && !spherical) {
      if (free.size !== 1) return skip("unsupported axes");
      const dirA = new Vector3().setComponent(axis % 3, 1).applyQuaternion(frameA.quaternion);
      const dirB = new Vector3().setComponent(axis % 3, 1).applyQuaternion(frameB.quaternion);
      const needsFullFrameMatch =
        axis < 3 || bounds !== undefined || (definition.drives ?? []).some((d) => d.positionTarget !== undefined);
      if (needsFullFrameMatch ? frameA.quaternion.angleTo(frameB.quaternion) > 1e-4 : dirA.angleTo(dirB) > 1e-4)
        return skip("unsupported axes or mismatched frames");
    }
    let drives = definition.drives ?? [];
    if (
      drives.length > 1 ||
      drives.some(
        (d) => free.size !== 1 || d.axis + (d.type === "angular" ? 3 : 0) !== axis,
      )
    ) {
      warn(`Node ${index}: skipped motor on joint ${data.joint} — unsupported axis or drive count`);
      drives = [];
    }
    return [
      {
        index,
        name: a.node.name || b.node.name,
        ref: { current: null },
        first: a.owner,
        second: b.owner,
        contacts: data.enableCollision ?? false,
        a: frameA,
        b: frameB,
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
  const vertices: number[] = [],
    indices: number[] = [];
  const v = new Vector3();
  function collect(part: Object3D, transform: Matrix4): string | undefined {
    if ((part as Mesh).isMesh || (geo.convexHull && ((part as Line).isLine || (part as Points).isPoints))) {
      const error = append(part as Mesh | Line | Points, transform);
      if (error) return error;
    }
    for (const child of part.children) {
      const error = collect(child, transform.clone().multiply(child.matrix));
      if (error) return error;
    }
  }
  function append(part: Mesh | Line | Points, transform: Matrix4) {
    const { geometry } = part;
    const { index, attributes } = geometry;
    if (!attributes.position) return "mesh primitive has no POSITION";
    const offset = vertices.length / 3;
    for (let i = 0; i < attributes.position.count; i++) {
      if ((part as Mesh).isMesh) (part as Mesh).getVertexPosition(i, v);
      else v.fromBufferAttribute(attributes.position, i);
      v.applyMatrix4(transform);
      vertices.push(v.x, v.y, v.z);
    }
    if (geo.convexHull) return;
    const count = index?.count ?? attributes.position.count;
    const flipWinding = transform.determinant() < 0;
    if (flipWinding && count % 3 === 0) {
      for (let i = 0; i < count; i += 3) {
        const i0 = offset + (index ? index.getX(i) : i);
        const i1 = offset + (index ? index.getX(i + 1) : i + 1);
        const i2 = offset + (index ? index.getX(i + 2) : i + 2);
        indices.push(i0, i2, i1);
      }
    } else {
      for (let i = 0; i < count; i++) {
        indices.push(offset + (index ? index.getX(i) : i));
      }
    }
  }
  const error = collect(target, new Matrix4().makeScale(scale.x, scale.y, scale.z));
  if (error) return error;
  if (!vertices.length) return "empty collider mesh";
  if (!geo.convexHull && indices.length < 3) return "empty collider trimesh";
  return { points: new Float32Array(vertices), indices: new Uint32Array(indices) };
}

type DisposableSceneInput = Object3D | Pick<KhrParsedAsset, "scene" | "bodies">;

/** Disposes geometries, materials, textures, and skeletons across one or more Three.js roots or parsed assets. */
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
        if (!m || m === HIDDEN_COLLIDER_MATERIAL) continue;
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
