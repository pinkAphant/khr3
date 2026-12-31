import React, { useLayoutEffect, useRef } from "react";
import type * as THREE from "three";
import {
    captureSubtreeOrigins,
    claimBundleMount,
    registerMountedSubtree,
    releaseBundleMount,
    restoreSubtreeOrigin,
    type SubtreeOrigin,
} from "@khr3/core/bundle";
import type { KhrAssetBundle } from "@khr3/core/bundle";

export function BundleSceneHost({ bundle, owner }: { bundle: KhrAssetBundle; owner: string }): React.JSX.Element {
    const hostRef = useRef<THREE.Group | null>(null);
    useLayoutEffect(() => {
        const host = hostRef.current;
        if (!host)
            return;
        claimBundleMount(bundle, owner);
        host.add(bundle.scene);
        return () => {
            if (bundle.scene.parent === host)
                host.remove(bundle.scene);
            releaseBundleMount(bundle);
        };
    }, [bundle, owner]);
    return <group ref={hostRef} />;
}

export function MountSubtreeSlot({
    object,
    position,
    quaternion,
    origin,
}: {
    object: THREE.Object3D;
    position: [number, number, number];
    quaternion: [number, number, number, number];
    origin?: SubtreeOrigin;
}): React.JSX.Element {
    const slotRef = useRef<THREE.Group | null>(null);
    useLayoutEffect(() => {
        const slot = slotRef.current;
        if (!slot)
            return;
        const snap = origin ?? captureSubtreeOrigins([object]).get(object)!;
        if (snap.origParent)
            snap.origParent.remove(object);
        object.position.set(0, 0, 0);
        object.quaternion.set(0, 0, 0, 1);
        object.scale.copy(snap.worldScale);
        slot.add(object);
        const untrack = registerMountedSubtree(snap.ownerScene, () => {
            const p = object.position.clone(), q = object.quaternion.clone(), s = object.scale.clone();
            if (object.parent === slot)
                slot.remove(object);
            restoreSubtreeOrigin(object, snap);
            return () => {
                if (snap.origParent)
                    snap.origParent.remove(object);
                object.position.copy(p);
                object.quaternion.copy(q);
                object.scale.copy(s);
                slot.add(object);
            };
        });
        return () => {
            untrack();
            if (object.parent === slot)
                slot.remove(object);
            restoreSubtreeOrigin(object, snap);
        };
    }, [object, origin]);
    return <group ref={slotRef} position={position} quaternion={quaternion} />;
}
