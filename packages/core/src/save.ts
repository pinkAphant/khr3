/** Save a loaded asset: its scene as it is in memory, with the physics and authored names it was loaded with. */
import { type DirectionalLight, type Material, Matrix4, Mesh, Object3D, PropertyBinding, type SkinnedMesh } from "three";
import type { GLTFExporterPlugin, GLTFWriter } from "three/addons/exporters/GLTFExporter.js";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { exportObject } from "./exporter.js";
import type { GltfJson } from "./glb.js";
import { isObj, type KhrParsedAsset } from "./schema.js";
import { cloneTree } from "./tree.js";

type Writer = GLTFWriter & { json: GltfJson; nodeMap: Map<Object3D, number>; extensionsUsed: Record<string, boolean> };
type Json = Record<string, any>;

const PHYSICS = "KHR_physics_rigid_bodies";
const SHAPES = "KHR_implicit_shapes";

function pair(source: Object3D, copy: Object3D, out: Map<Object3D, Object3D>): void {
  out.set(source, copy);
  source.children.forEach((child, i) => pair(child, copy.children[i]!, out));
}

/** GLTFLoader splits a mesh with several primitives into a group. Make it one mesh again. */
function joinPrimitives(group: Object3D, count: number): Mesh | undefined {
  const parts = group.children.slice(0, count) as Mesh[];
  if (parts.length < count || !parts.every((part) => part.isMesh)) return;
  const indexed = parts.every((part) => part.geometry.index);
  const geometry = mergeGeometries(parts.map((part) => (indexed || !part.geometry.index ? part.geometry : part.geometry.toNonIndexed())), true);
  if (!geometry) return;
  geometry.userData = parts[0]!.geometry.userData;
  const mesh = new Mesh(geometry, parts.map((part) => part.material as Material));
  mesh.name = group.name;
  mesh.userData = group.userData;
  mesh.position.copy(group.position);
  mesh.quaternion.copy(group.quaternion);
  mesh.scale.copy(group.scale);
  for (const child of group.children.slice(count)) mesh.add(child);
  if (group.parent) {
    const siblings = group.parent.children;
    siblings[siblings.indexOf(group)] = mesh;
    mesh.parent = group.parent;
    group.parent = null;
  }
  return mesh;
}

/** The loader's form of an authored name: sanitized, and numbered when it repeats. */
function isLoadedName(name: string, authored: string): boolean {
  const base = PropertyBinding.sanitizeNodeName(authored);
  return name === base || (name.startsWith(`${base}_`) && /^\d+$/.test(name.slice(base.length + 1)));
}

export async function exportKhrAsset(asset: KhrParsedAsset<any, any>): Promise<ArrayBuffer> {
  const source = asset.parser.json as Json;
  const map = new Map<Object3D, Object3D>();
  const copyOf = (object: Object3D) => {
    const copy = cloneTree(object);
    pair(object, copy, map);
    return copy;
  };
  const scene = copyOf(asset.scene);
  const detached = asset.bodies.filter((body) => body.motion && !body.animated);
  for (const body of detached) copyOf(body.object);

  const nodes = new Map<number, Object3D>();
  for (const [index, entry] of asset.nodes) nodes.set(index, map.get(entry.node)!);

  // Loading moved each moving body to its own root. Put it back where the file has it.
  const parents = new Map<number, number>();
  (source.nodes as Json[]).forEach((node, i) => node.children?.forEach((child: number) => parents.set(child, i)));
  const roots = new Set(detached.map((body) => map.get(body.object)!));
  for (const [index, node] of nodes) {
    if (!roots.has(node)) continue;
    const { matrix, translation = [0, 0, 0], rotation = [0, 0, 0, 1], scale = [1, 1, 1] } = (source.nodes as Json[])[index]!;
    if (matrix) new Matrix4().fromArray(matrix).decompose(node.position, node.quaternion, node.scale);
    else {
      node.position.fromArray(translation);
      node.quaternion.fromArray(rotation);
      node.scale.fromArray(scale);
    }
    (nodes.get(parents.get(index) ?? -1) ?? scene).add(node);
  }

  // GLTFLoader hangs each light's target under it. Keep aiming at it, and leave it out of the file's nodes.
  for (const [from, to] of map) {
    const target = (from as DirectionalLight).target;
    const copy = target && (map.get(target) as Object3D | undefined);
    if (!(from as DirectionalLight).isLight || !copy || copy.parent !== to) continue;
    to.children.splice(to.children.indexOf(copy), 1);
    (to as DirectionalLight).target = copy;
  }

  // Bones may sit in another tree than their skin, which cloning tree by tree does not rebind.
  for (const [from, to] of map) {
    const skin = from as SkinnedMesh;
    if (skin.isSkinnedMesh) (to as SkinnedMesh).skeleton.bones = skin.skeleton.bones.map((bone) => (map.get(bone) as typeof bone) ?? bone);
  }

  for (const [index, node] of nodes) {
    const mesh = (source.nodes as Json[])[index]!.mesh;
    const count = mesh === undefined ? 0 : (source.meshes[mesh].primitives?.length ?? 1);
    const joined = count > 1 ? joinPrimitives(node, count) : undefined;
    if (joined) nodes.set(index, joined);
  }

  // Meshes that only physics uses are on no node. Write each through a node that is taken out again.
  const meshOnly = new Map<number, Object3D>();
  const rendered = new Set((source.nodes as Json[]).map((node) => node.mesh));
  for (const node of source.nodes as Json[]) {
    const physics = node.extensions?.[PHYSICS];
    for (const item of [physics?.collider, physics?.trigger]) {
      const mesh: number | undefined = item?.geometry?.mesh;
      if (mesh === undefined || rendered.has(mesh) || meshOnly.has(mesh)) continue;
      const found = asset.meshes.get(mesh) as Mesh | undefined;
      if (!found) continue;
      const parts = (found.isMesh ? [found] : found.children) as Mesh[];
      const geometry = parts.length > 1 ? mergeGeometries(parts.map((part) => part.geometry), true)! : parts[0]!.geometry;
      meshOnly.set(mesh, new Mesh(geometry, parts.length > 1 ? parts.map((part) => part.material as Material) : parts[0]!.material));
    }
  }
  for (const holder of meshOnly.values()) scene.add(holder);
  scene.animations = [...asset.animations];

  const plugin = (raw: GLTFWriter): GLTFExporterPlugin => {
    const writer = raw as Writer;
    return {
      afterParse() {
        const out = writer.json as Json;
        const written = out.nodes as Json[];
        const indexOf = (node: number) => writer.nodeMap.get(nodes.get(node)!)!;
        const meshes = new Map<number, number>();
        for (const [index, node] of nodes) {
          const mesh = (source.nodes as Json[])[index]!.mesh;
          if (mesh !== undefined) meshes.set(mesh, written[indexOf(index)]!.mesh);
        }
        for (const [mesh, holder] of meshOnly) meshes.set(mesh, written[writer.nodeMap.get(holder)!]!.mesh);

        for (const [index, object] of nodes) {
          const from = (source.nodes as Json[])[index]!;
          const to = written[indexOf(index)]!;
          if (from.name === undefined) delete to.name;
          else if (isLoadedName(object.name, from.name)) to.name = from.name;
          // GLTFLoader adds the authored name to userData. It is not one of the author's extras.
          if (isObj(to.extras) && !(isObj(from.extras) && "name" in from.extras) && to.extras.name === from.name) {
            delete to.extras.name;
            if (Object.keys(to.extras).length === 0) delete to.extras;
          }
          const physics = from.extensions?.[PHYSICS];
          if (!physics) continue;
          const ext = structuredClone(physics) as Json;
          if (ext.joint) ext.joint.connectedNode = indexOf(ext.joint.connectedNode);
          if (ext.trigger?.nodes) ext.trigger.nodes = ext.trigger.nodes.map(indexOf);
          for (const item of [ext.collider, ext.trigger]) {
            const geometry = item?.geometry;
            if (!geometry) continue;
            const mesh = geometry.mesh ?? (geometry.node === undefined ? undefined : (source.nodes as Json[])[geometry.node]!.mesh);
            if (mesh === undefined) continue;
            delete geometry.node;
            geometry.mesh = meshes.get(mesh);
          }
          to.extensions = { ...to.extensions, [PHYSICS]: ext };
        }

        // The holders went last, so their nodes are the last ones.
        for (let i = 0; i < meshOnly.size; i++) written.pop();
        for (const list of out.scenes as Json[]) list.nodes = list.nodes.filter((i: number) => i < written.length);

        for (const name of [SHAPES, PHYSICS]) {
          if (!source.extensions?.[name]) continue;
          out.extensions = { ...out.extensions, [name]: structuredClone(source.extensions[name]) };
        }
        const used = new Set<string>([...(out.extensionsUsed ?? []), ...(source.extensionsUsed ?? []).filter((n: string) => n === SHAPES || n === PHYSICS)]);
        if (used.size) out.extensionsUsed = [...used];
        for (const name of used) writer.extensionsUsed[name] = true;
      },
    };
  };
  return exportObject(scene, plugin, { onlyVisible: false });
}
