import * as THREE from "three";

export const HIDDEN_COLLIDER_MATERIAL = new THREE.MeshBasicMaterial({ visible: false });

/**
 * Stops collider-only meshes from drawing. The node stays visible so a re-export still writes it
 * (`GLTFExporter` skips invisible objects).
 */
export function hideColliderOnly(object: THREE.Object3D): void {
    if (object.userData.khrColliderOnly !== true && object.userData.colliderOnly !== true) return;
    object.traverse((child) => {
        if ((child as THREE.Mesh).isMesh) (child as THREE.Mesh).material = HIDDEN_COLLIDER_MATERIAL;
    });
}
