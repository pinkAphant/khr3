import type { DirectionalLight, Object3D } from "three";
import { clone } from "three/addons/utils/SkeletonUtils.js";

/**
 * `SkeletonUtils.clone`, keeping what it loses: a glTF light's target is a child of the light, and cloning gives
 * the copy a detached second target instead, which turns the light.
 */
export function cloneTree<T extends Object3D>(source: T): T {
  const copy = clone(source) as T;
  const relink = (from: Object3D, to: Object3D) => {
    const { target } = from as DirectionalLight;
    const index = target ? from.children.indexOf(target) : -1;
    if (index >= 0) (to as DirectionalLight).target = to.children[index]!;
    from.children.forEach((child, i) => relink(child, to.children[i]!));
  };
  relink(source, copy);
  return copy;
}
