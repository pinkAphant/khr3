import * as THREE from "three";
import { ConvexGeometry } from "three/examples/jsm/geometries/ConvexGeometry.js";
import { patchGlbJsonChunk } from "./export.js";
import { exportVehicleGlb, wheelExtras, type VehicleExportNode } from "./vehicleGlb.js";
import { type KolmoAssetBundle, type KolmoBodySpec } from "./bundle.js";
import { exportJointKind, type KhrColliderSpec } from "./khr/index.js";

function prepareExportGeometries(root: THREE.Object3D): {
    restore: () => void;
} {
    const geoCloneMap = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();
    const restoredMeshes: { mesh: THREE.Mesh; origGeo: THREE.BufferGeometry }[] = [];

    root.traverse((obj) => {
        if (!(obj instanceof THREE.Mesh) || !obj.geometry) return;
        const origGeo = obj.geometry;
        const needsClean =
            Boolean(origGeo.getAttribute("_cadBary")) ||
            Boolean(origGeo.getAttribute("_cadEdge")) ||
            !origGeo.getAttribute("normal");
        if (!needsClean) return;

        let cloned = geoCloneMap.get(origGeo);
        if (!cloned) {
            const next: THREE.BufferGeometry = origGeo.clone();
            if (next.getAttribute("_cadBary")) next.deleteAttribute("_cadBary");
            if (next.getAttribute("_cadEdge")) next.deleteAttribute("_cadEdge");
            if (!next.getAttribute("normal")) next.computeVertexNormals();
            geoCloneMap.set(origGeo, next);
            cloned = next;
        }
        restoredMeshes.push({ mesh: obj, origGeo });
        obj.geometry = cloned;
    });

    return {
        restore: () => {
            for (const entry of restoredMeshes) {
                entry.mesh.geometry = entry.origGeo;
            }
            for (const cloned of geoCloneMap.values()) {
                cloned.dispose();
            }
        },
    };
}

function exportMotion(body: KolmoBodySpec): NonNullable<VehicleExportNode["motion"]> {
    // Core omits undefined motion fields, leaving unprovided mass properties to Rapier.
    return {
        isKinematic: body.isKinematic,
        mass: body.mass,
        gravityFactor: body.gravityFactor,
        linearVelocity: body.linearVelocity,
        angularVelocity: body.angularVelocity,
        centerOfMass: body.centerOfMass,
        inertiaDiagonal: body.inertiaDiagonal,
        inertiaOrientation: body.inertiaOrientation,
    };
}

function buildColliderMaterialProps(col: KhrColliderSpec) {
    const { friction, staticFriction, dynamicFriction, restitution, frictionCombine, restitutionCombine } = col;
    return { friction, staticFriction, dynamicFriction, restitution, frictionCombine, restitutionCombine };
}

/**
 * Exports a normalized vehicle assembly to glTF 2.0
 * carrying `KHR_physics_rigid_bodies`, `KHR_implicit_shapes`, wheel, and thruster metadata.
 * Restores the caller's live `bundle.scene` geometries and child graph in `finally`.
 */
export async function exportVehicleAssembly(
    bundle: KolmoAssetBundle,
    extraNodes: readonly VehicleExportNode[] = [],
): Promise<ArrayBuffer> {
    const geoSwap = prepareExportGeometries(bundle.scene);
    const tempColNodes: THREE.Object3D[] = [];
    const colliderMeshes = new Map<string, THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>>();

    try {
        const usedNames = new Set<string>();
        bundle.scene.traverse((obj) => {
            if (obj.name) usedNames.add(obj.name);
        });
        const allocUniqueName = (base: string): string => {
            let candidate = base;
            let suffix = 1;
            while (usedNames.has(candidate)) {
                candidate = `${base}_${suffix++}`;
            }
            usedNames.add(candidate);
            return candidate;
        };

        const exportNodes: VehicleExportNode[] = [...extraNodes];

        const pushColliderNode = (
            body: KolmoBodySpec,
            col: KhrColliderSpec,
            idx: number,
        ): void => {
            const matProps = buildColliderMaterialProps(col);
            if (col.shape.type === "convexHull" || col.shape.type === "trimesh") {
                const shape = col.shape;
                let nodeName = shape.meshNodeName;
                // Displacement cells and imported physics-only meshes have no
                // visible counterpart. Give KHR3 a mesh to serialize, then keep
                // the mesh reference on the collider alone, as Marina does.
                if (!(bundle.scene.getObjectByName(nodeName) instanceof THREE.Mesh)) {
                    nodeName = allocUniqueName(nodeName || `${body.nodeName}_Col_${idx}`);
                    const geometry = shape.type === "trimesh"
                        ? new THREE.BufferGeometry()
                            .setAttribute("position", new THREE.BufferAttribute(shape.vertices, 3))
                            .setIndex(new THREE.BufferAttribute(shape.indices, 1))
                        : new ConvexGeometry(Array.from({ length: shape.vertices.length / 3 },
                            (_, i) => new THREE.Vector3().fromArray(shape.vertices, i * 3)));
                    const mesh = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({ colorWrite: false, depthWrite: false }));
                    mesh.name = nodeName;
                    mesh.position.fromArray(col.localPosition);
                    mesh.quaternion.fromArray(col.localQuaternion);
                    colliderMeshes.set(nodeName, mesh);
                    body.object.add(mesh);
                }
                exportNodes.push({
                    nodeName,
                    collider: {
                        meshNodeName: nodeName,
                        convexHull: col.shape.type === "convexHull",
                        ...matProps,
                    },
                });
                return;
            }
            const colName = allocUniqueName(`${body.nodeName}_Col_${idx}`);
            const colNode = new THREE.Object3D();
            colNode.name = colName;
            colNode.position.fromArray(col.localPosition);
            colNode.quaternion.fromArray(col.localQuaternion);
            body.object.add(colNode);
            tempColNodes.push(colNode);
            exportNodes.push({
                nodeName: colName,
                collider: {
                    shape: col.shape,
                    ...matProps,
                },
            });
        };

        for (const b of bundle.bodies) {
            if (b.joint === null) {
                b.colliders.forEach((col, idx) => pushColliderNode(b, col, idx));
                exportNodes.push({
                    nodeName: b.nodeName,
                    motion: exportMotion(b),
                    extras: { role: b.role ?? "chassis" },
                });
            } else {
                const firstCol = b.colliders[0];
                const isFirstImplicit =
                    Boolean(firstCol) &&
                    firstCol!.shape.type !== "convexHull" &&
                    firstCol!.shape.type !== "trimesh";
                const hasColOffset =
                    Boolean(firstCol) &&
                    Math.hypot(firstCol!.localPosition[0], firstCol!.localPosition[1], firstCol!.localPosition[2]) > 1e-5;
                const hasColQuat =
                    Boolean(firstCol) &&
                    1 - Math.abs(firstCol!.localQuaternion[3]) > 1e-5;
                const inlineFirstCollider = isFirstImplicit && !hasColOffset && !hasColQuat;

                const isFixed = b.joint.kind === "fixed";
                exportNodes.push({
                    nodeName: b.nodeName,
                    motion: exportMotion(b),
                    ...(inlineFirstCollider && firstCol && firstCol.shape.type !== "convexHull" && firstCol.shape.type !== "trimesh"
                        ? {
                              collider: {
                                  shape: firstCol.shape,
                                  ...buildColliderMaterialProps(firstCol),
                              },
                          }
                        : {}),
                    joint: {
                        connectedNodeName: b.joint.connectedNodeName,
                        kind: exportJointKind(b.joint.kind, b.nodeName),
                        axis: b.joint.axis,
                        limits: b.joint.limits,
                        enableCollision: b.joint.enableCollision,
                        limitDamping: b.joint.limitDamping,
                        limitStiffness: b.joint.limitStiffness,
                        drive: isFixed ? null : b.joint.drive,
                    },
                    extras: {
                        role: b.role,
                        ...(b.breakaway ? { breakaway: b.breakaway } : {}),
                    },
                });
                b.colliders.forEach((col, idx) => {
                    if (idx === 0 && inlineFirstCollider) return;
                    pushColliderNode(b, col, idx);
                });
            }
        }

        for (const sensor of bundle.triggers ?? []) {
            const { shape } = sensor;
            exportNodes.push({
                nodeName: sensor.nodeName,
                trigger: shape.type === "trimesh" || shape.type === "convexHull"
                    ? { meshNodeName: shape.meshNodeName, convexHull: shape.type === "convexHull" }
                    : { shape },
            });
        }

        for (const w of bundle.wheels) {
            exportNodes.push({
                nodeName: w.nodeName,
                extras: { ecctrl: { ...wheelExtras.parse(w), id: w.nodeName, driveWheel: w.drive, brakeWheel: w.brake } },
                wheel: {
                    radius: w.radius,
                    width: w.width,
                    steering: w.steer,
                    propulsion: w.drive,
                    ...(w.steer && w.steerInvert ? { currentSteeringRatio: -1 } : {}),
                    maxSteeringAngle: w.maxSteeringAngle,
                    suspensionStiffness: w.springK,
                    suspensionDampingCompression: w.dampingC,
                    suspensionDampingRebound: w.dampingC,
                    suspensionTravel: w.travel,
                    maxForce: !w.brake ? 0 : w.maxBrakeTorque === undefined ? undefined : w.maxBrakeTorque / w.radius,
                },
            });
        }

        for (const p of bundle.propellers) {
            const thrusterExtras: Record<string, unknown> = {
                id: p.nodeName,
                ...(p.torqueRatio !== undefined ? { torqueRatio: p.torqueRatio } : {}),
                ...(p.invertThrust !== undefined ? { invertThrust: p.invertThrust } : {}),
                ...(p.invertTorque !== undefined ? { invertTorque: p.invertTorque } : {}),
                ...(p.spinVisual !== undefined ? { spinVisual: p.spinVisual } : {}),
                ...(p.boostMultiplier !== undefined ? { boostMultiplier: p.boostMultiplier } : {}),
                ...(p.idleSpin !== undefined ? { idleSpin: p.idleSpin } : {}),
            };
            exportNodes.push({
                nodeName: p.nodeName,
                thruster: { maxForce: p.maxThrust, ...(p.maxGimbalAngle !== undefined ? { maxGimbalAngle: p.maxGimbalAngle } : {}) },
                extras: { ecctrl: thrusterExtras },
            });
        }

        bundle.scene.updateMatrixWorld(true);

        const sceneExtras: Record<string, unknown> = {
            ...(bundle.tune ? { tune: bundle.tune } : {}),
            ...(bundle.scene.userData.kolmogorovGene !== undefined
                ? { kolmogorovGene: bundle.scene.userData.kolmogorovGene }
                : {}),
            ...(bundle.scene.userData.kolmogorovArchetype !== undefined
                ? { kolmogorovArchetype: bundle.scene.userData.kolmogorovArchetype }
                : {}),
            ...(Object.keys(bundle.sockets).length > 0 ? { ikSockets: bundle.sockets } : {}),
            ...(Object.keys(bundle.socketPoses).length > 0 ? { ikSocketPoses: bundle.socketPoses } : {}),
            ...(bundle.droneTune ? { droneTune: bundle.droneTune } : {}),
            ...(bundle.flightTune ? { flightTune: bundle.flightTune } : {}),
        };

        const bytes = await exportVehicleGlb(
            bundle.scene,
            exportNodes,
            Object.keys(sceneExtras).length > 0 ? sceneExtras : undefined,
        );
        if (!colliderMeshes.size) return bytes;
        // A `geometry.node` collider reads the node's own mesh, so keep it and mark it as never drawn.
        return patchGlbJsonChunk(bytes, gltf => {
            for (const node of gltf.nodes ?? []) {
                if (node.name && colliderMeshes.has(node.name)) node.extras = { ...node.extras, kolmoColliderOnly: true };
            }
        });
    } finally {
        for (const mesh of colliderMeshes.values()) {
            mesh.removeFromParent();
            mesh.geometry.dispose();
            mesh.material.dispose();
        }
        for (const node of tempColNodes) {
            node.removeFromParent();
        }
        geoSwap.restore();
        bundle.scene.updateMatrixWorld(true);
    }
}


export async function exportKhrBundleToGlb(bundle: KolmoAssetBundle): Promise<Uint8Array> {
    return new Uint8Array(await exportVehicleAssembly(bundle));
}
