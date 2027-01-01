import type { Mesh, Object3D, SkinnedMesh, Texture } from "three";
import type { KhrParsedAsset } from "./schema.js";

type Disposable = { dispose?: () => void };
type DisposableSceneInput = Object3D | Pick<KhrParsedAsset, "scene" | "bodies">;

/** Dispose every geometry, material, texture and skeleton under the given scenes or parsed assets, once each. */
export function disposeSceneResources(roots: DisposableSceneInput | readonly DisposableSceneInput[]): void {
  const list = new Set<Object3D>();
  for (const entry of Array.isArray(roots) ? roots : [roots]) {
    if ("bodies" in entry) {
      list.add(entry.scene);
      for (const body of entry.bodies) list.add(body.object);
    } else list.add(entry);
  }
  const resources = new Set<Disposable>();
  const visited = new WeakSet<object>();
  const collectTextures = (value: unknown): void => {
    if (!value || typeof value !== "object" || visited.has(value)) return;
    visited.add(value);
    if ((value as Texture).isTexture) return void resources.add(value as Texture);
    const proto = Object.getPrototypeOf(value);
    if (Array.isArray(value) || proto === Object.prototype || proto === null) Object.values(value).forEach(collectTextures);
  };
  for (const root of list) {
    root.traverse((child) => {
      const { geometry, material } = child as Mesh;
      if (geometry) resources.add(geometry);
      for (const mat of Array.isArray(material) ? material : material ? [material] : []) {
        if (resources.has(mat)) continue;
        resources.add(mat);
        Object.values(mat).forEach(collectTextures);
      }
      const { skeleton } = child as SkinnedMesh;
      if (skeleton) resources.add(skeleton);
    });
  }
  for (const resource of resources) resource.dispose?.();
}
