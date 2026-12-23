import * as THREE from 'three';
import { countBufferGeometryTriangles } from './clip.js';

/** Returns true when a texture belongs to a module-level shared CAD cache and must not be freed per-instance. */
export function isSharedCachedTexture(texture: THREE.Texture): boolean {
  const ud = texture.userData;
  return Boolean(
    ud &&
      (ud.sharedCadTexture === true ||
        ud.sharedCadCache === true ||
        ud.sharedWheelCache === true ||
        ud._cadProceduralGrain === true),
  );
}

/** Detach cache-owned material maps before releasing an independently owned bundle. */
export function clearSharedCachedTextures(material: THREE.Material): void {
  for (const [key, value] of Object.entries(material)) {
    if (value?.isTexture && isSharedCachedTexture(value)) Reflect.set(material, key, null);
  }
}

/**
 * Disposes a deduplicated list of Three.js materials and their owned (non-shared-cache) textures,
 * including textures nested inside ShaderMaterial uniforms.
 */
export function disposeMaterialResources(materials: readonly THREE.Material[], disposeTextures = true): void {
  const materialSet = new Set<THREE.Material>();
  const textureSet = new Set<THREE.Texture>();
  const visited = new WeakSet<object>();

  const visitTexture = (value: unknown): void => {
    if (!value || typeof value !== 'object') return;
    if ((value as THREE.Texture).isTexture) {
      const texture = value as THREE.Texture;
      if (!textureSet.has(texture)) {
        textureSet.add(texture);
        if (!isSharedCachedTexture(texture)) {
          texture.dispose();
        }
      }
      return;
    }
    if (visited.has(value)) return;
    visited.add(value);
    if (Array.isArray(value)) {
      value.forEach(visitTexture);
      return;
    }
    if ('value' in value) {
      visitTexture((value as { value: unknown }).value);
    }
    const prototype = Object.getPrototypeOf(value);
    if (prototype === Object.prototype || prototype === null) {
      Object.values(value).forEach(visitTexture);
    }
  };

  for (const material of materials) {
    if (!material || materialSet.has(material)) continue;
    materialSet.add(material);
    if (disposeTextures) {
      Object.values(material).forEach(visitTexture);
      if ('uniforms' in material && material.uniforms && typeof material.uniforms === 'object') {
        Object.values(material.uniforms as Record<string, unknown>).forEach(visitTexture);
      }
    }
    material.dispose();
  }
}

/**
 * Disposes every BufferGeometry (including `userData.khrOriginalGeometry`), Material,
 * and owned non-shared Texture under `root`. Safe on `null`/`undefined`.
 */
export function disposeObjectTree(
  root: THREE.Object3D | null | undefined,
  options: { disposeTextures?: boolean } = {},
): void {
  if (!root) return;
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();

  root.traverse((child) => {
    if (child instanceof THREE.InstancedMesh) child.dispose();
    const renderable = child as THREE.Mesh;
    if (renderable.geometry instanceof THREE.BufferGeometry) {
      geometries.add(renderable.geometry);
    }
    const original = renderable.userData?.khrOriginalGeometry as THREE.BufferGeometry | undefined;
    if (original instanceof THREE.BufferGeometry) {
      geometries.add(original);
    }
    if (Array.isArray(renderable.material)) {
      for (const m of renderable.material) {
        if (m instanceof THREE.Material) materials.add(m);
      }
    } else if (renderable.material instanceof THREE.Material) {
      materials.add(renderable.material);
    }
  });

  geometries.forEach((geometry) => geometry.dispose());
  disposeMaterialResources([...materials], options.disposeTextures ?? true);
}

/** Count the active copies of a mesh, independent of its visibility. */
export function countMeshTriangles(mesh: THREE.Mesh): number {
  return countBufferGeometryTriangles(mesh.geometry) * (mesh instanceof THREE.InstancedMesh ? mesh.count : 1);
}

/** Count visible triangle instances, including visibility inherited above the supplied subtree. */
export function countObjectTriangles(root: THREE.Object3D): number {
  for (let parent = root.parent; parent; parent = parent.parent) {
    if (!parent.visible) return 0;
  }
  let total = 0;
  root.traverseVisible((object) => {
    if (object instanceof THREE.Mesh) total += countMeshTriangles(object);
  });
  return total;
}
